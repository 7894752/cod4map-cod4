/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "cmdlib.h"
#include "mathlib.h"
#include "polylib.h"
#include "bspfile.h"
#include "../src/universal/com_math.h"
#include "../src/universal/com_convexhull.h"
#include "primarylights_region.h"
#include <new>
#include <stddef.h>

enum { HULL_KDOP_AXIS_COUNT = 9, HULL_AXIS_LIMIT = 17, HULL_CANDIDATE_DIR_LIMIT = 1024 };
enum { HULL_POINT_LIMIT_TOTAL = 5440, HULL_POINT_LIMIT_FACE = 136, CONVEX_HULL_POINT_LIMIT = 64, HULL_PLANE_LIMIT = 34 };

static float s_minHullVolumeFraction = 0.999f;

struct LightRegionHullWork
{
	unsigned int axisCount;
	DiskLightRegionAxis axis[HULL_AXIS_LIMIT];
};

struct LightRegionHullPoint
{
	vec3_t xyz;
	unsigned int planeIndex[3];
};

static const vec3_t s_kdopNormals[26] =
{
	{ 1.0f, 0.0f, 0.0f },
	{ -1.0f, 0.0f, 0.0f },
	{ 0.0f, 1.0f, 0.0f },
	{ 0.0f, -1.0f, 0.0f },
	{ 0.0f, 0.0f, 1.0f },
	{ 0.0f, 0.0f, -1.0f },
	{ 0.707106769f, 0.707106769f, 0.0f },
	{ -0.707106769f, -0.707106769f, 0.0f },
	{ 0.707106769f, -0.707106769f, 0.0f },
	{ -0.707106769f, 0.707106769f, 0.0f },
	{ 0.707106769f, 0.0f, 0.707106769f },
	{ -0.707106769f, 0.0f, -0.707106769f },
	{ 0.707106769f, 0.0f, -0.707106769f },
	{ -0.707106769f, 0.0f, 0.707106769f },
	{ 0.0f, 0.707106769f, 0.707106769f },
	{ 0.0f, -0.707106769f, -0.707106769f },
	{ 0.0f, 0.707106769f, -0.707106769f },
	{ 0.0f, -0.707106769f, 0.707106769f },
	{ 0.577350259f, 0.577350259f, 0.577350259f },
	{ -0.577350259f, -0.577350259f, -0.577350259f },
	{ 0.577350259f, 0.577350259f, -0.577350259f },
	{ -0.577350259f, -0.577350259f, 0.577350259f },
	{ 0.577350259f, -0.577350259f, 0.577350259f },
	{ -0.577350259f, 0.577350259f, -0.577350259f },
	{ 0.577350259f, -0.577350259f, -0.577350259f },
	{ -0.577350259f, 0.577350259f, 0.577350259f },
};

static LightRegionFace *AllocLightRegionFace();
static void SetLightRegionFaceCone( LightRegionFace *face );
static bool UpdateLightRegionFaceCone( LightRegionFace *face, const vec3_t testDir, const vec3_t *pointDirs, unsigned int pointCount, float *cosHalfFovMin, float *cosHalfFovMax );
static void SortLightRegionFaces_r( LightRegionFace **faces );
static bool LightRegionFaceLess( const LightRegionFace *a, const LightRegionFace *b );
static LightRegionFace **ClipLightRegionFace( const LightRegionFace *caster, LightRegionFace **face );
static LightRegionFace **ClipLightRegionFaceToCone( const vec3_t dir, float sinHalfFov, float cosHalfFov, LightRegionFace **facePtr );
static LightRegionFace **ClipLightRegionFaceToPlane( const vec4_t plane, LightRegionFace **facePtr );
static unsigned int InitLightRegionHullAxes( DiskLightRegionAxis *axes, unsigned int axisCount );
static unsigned int AddLightRegionHullAxis( const vec3_t dir, DiskLightRegionAxis *axes, unsigned int axisCount );
static unsigned int AddLightRegionOpeningAxes( const LightRegionFace *opening, DiskLightRegionAxis *axes, unsigned int axisCount );
static unsigned int AddLightRegionLightAxes( const LightRegionSource *light, DiskLightRegionAxis *axes, unsigned int axisCount );
static int IntersectLightRegionSlabs( const DiskLightRegionAxis *axes, unsigned int i0, unsigned int i1, unsigned int i2, vec3_t *points );
static bool PointInLightRegionAxes( const DiskLightRegionAxis *axes, unsigned int axisCount, const vec3_t point );

#line 1 "..\\common\\primarylights_region.cpp"
void FreeLightRegionFaces( LightRegionFace *faces )
{
	LightRegionFace *face;
	while ( faces )
	{
		face = faces;
		faces = faces->next;
		FreeLightRegionFace( face );
	}
}

void FreeLightRegionFace( LightRegionFace *face )
{
	if ( face->w ) FreeWinding( face->w );
	delete face;
}

void AddLightRegionWinding( LightRegionFace **faces, LightRegionSource *light, winding_t *w, int singleSided, drawsurf_s *ds )
{
	winding_t *translated, *newWinding;
	vec4_t plane;
	vec3_t delta, clipNormal;
	float distanceSq, distance;
	unsigned int ptIdx;
	translated = AllocWinding( w->ptCount );
	translated->ptCount = w->ptCount;
	for ( ptIdx = 0; ptIdx < w->ptCount; ptIdx++ )
		Vec3Sub( w->pts[ptIdx], light->origin, translated->pts[ptIdx] );
	if ( !WindingPlaneFromPoints( translated, plane ) || I_fabs( plane[3] ) < EQUAL_EPSILON )
	{
		FreeWinding( translated );
		return;
	}
	if ( plane[3] > 0 )
	{
		if ( singleSided )
		{
			FreeWinding( translated );
			return;
		}
		Vec4Negate( plane, plane );
		newWinding = ReverseWinding( translated );
		FreeWinding( translated );
		translated = newWinding;
	}
	for ( ptIdx = 0; ptIdx < w->ptCount; ptIdx++ )
	{
		Vec3Sub( light->origin, w->pts[ptIdx], delta );
		distanceSq = Vec3LengthSq( delta );
		if ( distanceSq <= (float)(light->radius * light->radius) ) continue;
		distance = I_sqrt( distanceSq );
		Vec3Scale( delta, 1.0f / distance, clipNormal );
		ChopWindingInPlace( &translated, clipNormal, -light->radius, ON_EPSILON );
		if ( !translated ) return;
	}
	AddLightRegionFace( faces, translated, plane, singleSided, ds );
}

void AddLightRegionFace( LightRegionFace **faces, winding_t *w, const vec4_t plane, int singleSided, drawsurf_s *ds )
{
	LightRegionFace *face;
	face = AllocLightRegionFace();
	face->ds = ds;
	face->singleSided = singleSided;
	face->w = w;
	Vec4Copy( plane, face->plane );
	face->next = *faces;
	*faces = face;
	SetLightRegionFaceCone( face );
}

static LightRegionFace *AllocLightRegionFace()
{
	LightRegionFace *face;
	face = new (std::nothrow) LightRegionFace;
	if ( !face ) Error( "Out of memory" );
	return face;
}

static void SetLightRegionFaceCone( LightRegionFace *face )
{
	winding_t *w;
	vec3_t delta[MAX_POINTS_ON_WINDING];
	vec3_t vert, testDir;
	float cosHalfFovMin, cosHalfFovMax, x, d, y, step;
	unsigned int pointIndex, iterations;
#line 162
	assert( face->w );
	assertMsg( face->w->ptCount <= MAX_POINTS_ON_WINDING, "%i, %i", face->w->ptCount, MAX_POINTS_ON_WINDING );
	w = face->w;
	Vec3Clear( vert );
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		Vec3NormalizeTo( w->pts[pointIndex], delta[pointIndex] );
		Vec3Add( delta[pointIndex], vert, vert );
	}
	Vec3NormalizeTo( vert, testDir );
	face->cosHalfFov = -2;
	UpdateLightRegionFaceCone( face, testDir, delta, w->ptCount, &cosHalfFovMin, &cosHalfFovMax );
#line 176
	sanityCheckMsg( face->cosHalfFov > -1.0f, "%g, %g", face->cosHalfFov, -1.0f );
	if ( face->cosHalfFov >= 0.98f ) return;
	Vec3Negate( face->plane, testDir );
	UpdateLightRegionFaceCone( face, testDir, delta, w->ptCount, &cosHalfFovMin, &cosHalfFovMax );
#line 182
	assertWithFloat( cosHalfFovMin > 0.0f, cosHalfFovMin );
	if ( face->cosHalfFov >= 0.98f ) return;
	iterations = 0;
	step = 0.0625f;
	for ( ;; )
	{
		iterations++;
#line 191
		assert( iterations < 10000 );
		d = step * 0.5f * (cosHalfFovMax - cosHalfFovMin) + cosHalfFovMin;
		Vec3Negate( face->dir, vert );
		for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
		{
			y = -Vec3Dot( delta[pointIndex], face->dir );
			if ( y <= d ) Vec3Mad( vert, step, delta[pointIndex], vert );
		}
		Vec3NormalizeTo( vert, testDir );
		x = face->cosHalfFov;
#line 204
		assert( !Vec3Compare( face->dir, testDir ) );
		if ( !UpdateLightRegionFaceCone( face, testDir, delta, w->ptCount, &cosHalfFovMin, &cosHalfFovMax ) ) break;
		if ( face->cosHalfFov < x + 0.0001f ) break;
	}
#line 212
	assertMsg( face->cosHalfFov > 0.0f, "%g, %g", face->cosHalfFov, 0.0f );
}

static bool UpdateLightRegionFaceCone( LightRegionFace *face, const vec3_t testDir, const vec3_t *pointDirs, unsigned int pointCount, float *cosHalfFovMin, float *cosHalfFovMax )
{
	float dot;
	unsigned int pointIndex;
	*cosHalfFovMin = 1;
	*cosHalfFovMax = -1;
	for ( pointIndex = 0; pointIndex < pointCount; pointIndex++ )
	{
		dot = Vec3Dot( pointDirs[pointIndex], testDir );
		if ( *cosHalfFovMin > dot ) *cosHalfFovMin = dot;
		if ( *cosHalfFovMax < dot ) *cosHalfFovMax = dot;
	}
	if ( face->cosHalfFov >= *cosHalfFovMin ) return false;
	face->cosHalfFov = *cosHalfFovMin;
	Vec3Negate( testDir, face->dir );
	return true;
}

void AddLightRegionBoundaryFaces( LightRegionFace **faces, LightRegionSource *light )
{
	vec3_t lo, maxs;
	vec4_t plane;
	winding_t *w;
	unsigned int planeIndex, clipIndex;
	Vec3Set( lo, -light->radius, -light->radius, -light->radius );
	Vec3Set( maxs, light->radius, light->radius, light->radius );
	for ( planeIndex = 0; planeIndex < ARRAY_COUNT( s_kdopNormals ); planeIndex++ )
	{
		Vec3Copy( s_kdopNormals[planeIndex], plane );
		plane[3] = -light->radius;
		w = WindingForPlaneAndBounds( plane, lo, maxs );
		for ( clipIndex = 6; clipIndex < ARRAY_COUNT( s_kdopNormals ); clipIndex++ )
		{
			if ( clipIndex == planeIndex ) continue;
#line 305
			assert( w );
			ChopWindingInPlace( &w, s_kdopNormals[clipIndex], -light->radius, ON_EPSILON );
		}
		assert( w );
		AddLightRegionFace( faces, w, plane, true, NULL );
	}
}

static LightRegionFace *CopyLightRegionFaces( LightRegionFace *faces )
{
	LightRegionFace *copy;
	LightRegionFace **tail;
	tail = &copy;
	for ( LightRegionFace *face = faces; face; face = face->next )
	{
		*tail = AllocLightRegionFace();
		**tail = *face;
		(*tail)->w = CopyWinding( face->w );
		tail = &(*tail)->next;
	}
	*tail = NULL;
	return copy;
}

static void SortLightRegionFaces( LightRegionFace **faces )
{
	if ( !*faces || !(*faces)->next ) return;
	SortLightRegionFaces_r( faces );
}

static void SortLightRegionFaces_r( LightRegionFace **faces )
{
	LightRegionFace *heads[2], *runs[2];
	LightRegionFace **tail;
	int side;
	heads[0] = NULL;
	heads[1] = NULL;
	side = 0;
	runs[side] = *faces;
	while ( runs[side] )
	{
		runs[1 - side] = runs[side]->next;
		runs[side]->next = heads[side];
		heads[side] = runs[side];
		side = 1 - side;
	}
	if ( heads[0]->next )
	{
		SortLightRegionFaces_r( &heads[0] );
		if ( heads[1]->next ) SortLightRegionFaces_r( &heads[1] );
	}
	runs[0] = heads[0];
	runs[1] = heads[1];
	tail = faces;
	side = !LightRegionFaceLess( runs[0], runs[1] );
	for ( ;; )
	{
		do
		{
			*tail = runs[side];
			tail = &(*tail)->next;
			runs[side] = *tail;
			if ( !runs[side] )
			{
				*tail = runs[1 - side];
				return;
			}
		} while ( !LightRegionFaceLess( runs[1 - side], runs[side] ) );
		side = 1 - side;
	}
}

static bool LightRegionFaceLess( const LightRegionFace *a, const LightRegionFace *b )
{
	return a->cosHalfFov < b->cosHalfFov;
}

static void ClipLightRegionFacesByList( LightRegionFace *casters, LightRegionFace **faces )
{
	LightRegionFace *caster;
	LightRegionFace **face;
	for ( caster = casters; caster; caster = caster->next )
	{
		face = faces;
		while ( *face ) face = ClipLightRegionFace( caster, face );
	}
}

static LightRegionFace **ClipLightRegionFace( const LightRegionFace *caster, LightRegionFace **facePtr )
{
	LightRegionFace *e, *b;
	winding_t *front, *back, *right;
	winding_t *t[MAX_POINTS_ON_WINDING + 1];
	winding_t *casterWinding;
	vec3_t vert;
	float x;
	unsigned int pointIndex, previousIndex;
	int planeIndex;
	SideClassification side;
	e = *facePtr;
	x = Vec3Dot( caster->dir, e->dir );
	if ( x < CosOfSumOfArcCos( caster->cosHalfFov, e->cosHalfFov ) - EQUAL_EPSILON ) return &e->next;
	side = ClipWindingEpsilonInPlace( e->w, caster->plane, caster->plane[3], 0.01f, &front, &back );
	if ( side == SIDE_FRONT || side == SIDE_ON ) return &e->next;
	if ( side == SIDE_BACK )
	{
		right = e->w;
		planeIndex = 0;
	}
	else
	{
#line 412
		sanityCheck( side == SIDE_CROSS );
		right = back;
		t[0] = front;
		planeIndex = 1;
	}
	casterWinding = caster->w;
#line 419
	assertMsg( casterWinding->ptCount <= MAX_POINTS_ON_WINDING, "%i, %i", casterWinding->ptCount, MAX_POINTS_ON_WINDING );
	previousIndex = casterWinding->ptCount - 1;
	for ( pointIndex = 0; pointIndex < casterWinding->ptCount; previousIndex = pointIndex, pointIndex++ )
	{
		Vec3Cross( casterWinding->pts[pointIndex], casterWinding->pts[previousIndex], vert );
		if ( Vec3Normalize( vert ) == 0 ) continue;
		side = ClipWindingEpsilonInPlace( right, vert, 0, 0.01f, &t[planeIndex], &back );
		if ( side == SIDE_BACK ) continue;
		if ( right != e->w ) FreeWinding( right );
		if ( side != SIDE_CROSS )
		{
			while ( planeIndex ) FreeWinding( t[--planeIndex] );
			return &e->next;
		}
		right = back;
		if ( WindingMinimumWidth( t[planeIndex], e->plane ) < 0.02f * 1.0005f ) FreeWinding( t[planeIndex] );
		else planeIndex++;
	}
	if ( right != e->w ) FreeWinding( right );
	*facePtr = e->next;
	while ( planeIndex )
	{
		planeIndex--;
		b = AllocLightRegionFace();
		b->next = *facePtr;
		*facePtr = b;
		facePtr = &b->next;
		b->ds = e->ds;
		b->w = t[planeIndex];
		Vec4Copy( e->plane, b->plane );
		SetLightRegionFaceCone( b );
	}
	FreeLightRegionFace( e );
	return facePtr;
}

void ClipLightRegionFacesByOpaqueFaces( LightRegionFace **faces )
{
	LightRegionFace *caster, *casters;
	LightRegionFace **faceList, **face;
	casters = CopyLightRegionFaces( *faces );
	faceList = faces;
	for ( caster = casters; caster; caster = caster->next )
	{
		if ( !caster->singleSided ) continue;
		face = faceList;
		while ( *face ) face = ClipLightRegionFace( caster, face );
	}
	FreeLightRegionFaces( casters );
}

static void ClipLightRegionFacesToCone( LightRegionFace **faces, const vec3_t dir, float cosHalfFov )
{
	LightRegionFace **face;
	float sinHalfFov;
	sinHalfFov = I_sqrt( 1.0f - cosHalfFov * cosHalfFov );
	face = faces;
	while ( *face ) face = ClipLightRegionFaceToCone( dir, sinHalfFov, cosHalfFov, face );
}

static LightRegionFace **ClipLightRegionFaceToCone( const vec3_t dir, float sinHalfFov, float cosHalfFov, LightRegionFace **facePtr )
{
	LightRegionFace *face;
	winding_t *w;
	vec3_t perpendicular, coneSide;
	float product, pointDp, perpendicularLength;
	unsigned int pointIndex;
	face = *facePtr;
	product = Vec3Dot( face->dir, dir );
	if ( product < CosOfSumOfArcCos( face->cosHalfFov, cosHalfFov ) )
	{
		*facePtr = face->next;
		FreeLightRegionFace( face );
		return facePtr;
	}
	if ( cosHalfFov < CosOfSumOfArcCos( face->cosHalfFov, product ) )
	{
		facePtr = &face->next;
		return facePtr;
	}
	w = CopyWinding( face->w );
	for ( pointIndex = 0; pointIndex < face->w->ptCount; pointIndex++ )
	{
		pointDp = Vec3Dot( face->w->pts[pointIndex], dir );
		Vec3Mad( face->w->pts[pointIndex], -pointDp, dir, perpendicular );
		perpendicularLength = Vec3Length( perpendicular );
		float coneDistance = pointDp * sinHalfFov + perpendicularLength * cosHalfFov;
		if ( coneDistance <= 0.0 ) continue;
		Vec3ScaleMad( -sinHalfFov, dir, -cosHalfFov / perpendicularLength, perpendicular, coneSide );
		ChopWindingInPlace( &w, coneSide, 0, ON_EPSILON );
		if ( !w )
		{
			*facePtr = face->next;
			FreeLightRegionFace( face );
			return facePtr;
		}
	}
	FreeWinding( face->w );
	face->w = w;
	facePtr = &face->next;
	return facePtr;
}

static void ClipLightRegionFacesToPlane( LightRegionFace **faces, const vec4_t plane )
{
	LightRegionFace **face;
	face = faces;
	while ( *face ) face = ClipLightRegionFaceToPlane( plane, face );
}

static LightRegionFace **ClipLightRegionFaceToPlane( const vec4_t plane, LightRegionFace **facePtr )
{
	LightRegionFace *face;
	face = *facePtr;
	ChopWindingInPlace( &face->w, plane, plane[3], 0.01f );
	if ( !face->w )
	{
		*facePtr = face->next;
		FreeLightRegionFace( face );
	}
	else facePtr = &face->next;
	return facePtr;
}

static LightRegionFace *MergeLightRegionOpening( LightRegionFace *faces )
{
	vec2_t verts[2][CONVEX_HULL_POINT_LIMIT];
	int x, y, zPos;
	unsigned int input, j, total, pointNum;
	LightRegionFace *face;
	winding_t *w;
	vec4_t plane;
	if ( !faces || !faces->next ) return faces;
	Vec3ProjectionCoords( faces->plane, &x, &y );
	input = 0;
	j = 1;
	total = 0;
	for ( face = faces; face; face = face->next )
	{
		for ( pointNum = 0; pointNum < face->w->ptCount; pointNum++ )
		{
			Vec2Set( verts[input][total], face->w->pts[pointNum][x], face->w->pts[pointNum][y] );
			total++;
			if ( total == CONVEX_HULL_POINT_LIMIT )
			{
				total = Com_ConvexHull( verts[input], total, verts[j] );
				if ( total == CONVEX_HULL_POINT_LIMIT ) Error( "Too many vertices on convex hull of partially occluded primary light portal" );
				j = 1 - j;
				input = 1 - input;
			}
		}
	}
	total = Com_ConvexHull( verts[input], total, verts[j] );
	w = AllocWinding( total );
	w->ptCount = total;
	zPos = 3 - x - y;
	for ( pointNum = 0; pointNum < total; pointNum++ )
	{
		w->pts[pointNum][x] = verts[j][pointNum][0];
		w->pts[pointNum][y] = verts[j][pointNum][1];
		w->pts[pointNum][zPos] = (faces->plane[3] - (verts[j][pointNum][0] * faces->plane[x] + verts[j][pointNum][1] * faces->plane[y])) / faces->plane[zPos];
	}
	if ( !WindingPlaneFromPoints( w, plane ) )
	{
		FreeLightRegionFaces( faces );
		FreeWinding( w );
		return NULL;
	}
	FreeLightRegionFaces( faces->next );
	faces->next = NULL;
	FreeWinding( faces->w );
	if ( Vec3Dot( plane, faces->plane ) < 0 )
	{
		faces->w = ReverseWinding( w );
		FreeWinding( w );
	}
	else faces->w = w;
	return faces;
}

static void ClipLightRegionFacesToLight( LightRegionFace **faces, const LightRegionSource *light )
{
	vec4_t plane;
	if ( light->type == GFX_LIGHT_TYPE_OMNI || light->cosHalfFov <= -1.0f ) return;
	if ( light->cosHalfFov >= 0 )
		ClipLightRegionFacesToCone( faces, light->dir, light->cosHalfFov );
	else
	{
		Vec3Copy( light->dir, plane );
		plane[3] = light->cosHalfFov * light->radius;
		ClipLightRegionFacesToPlane( faces, plane );
	}
}

static void ClipLightRegionFacesToOpening( LightRegionFace **faces, const LightRegionFace *opening )
{
	vec4_t plane;
	unsigned int pointIndex, previousIndex;
	Vec4Negate( opening->plane, plane );
	ClipLightRegionFacesToPlane( faces, plane );
	previousIndex = opening->w->ptCount - 1;
	for ( pointIndex = 0; pointIndex < opening->w->ptCount; previousIndex = pointIndex, pointIndex++ )
	{
		Vec3Cross( opening->w->pts[previousIndex], opening->w->pts[pointIndex], plane );
		Vec3Normalize( plane );
		plane[3] = Vec3Dot( opening->w->pts[pointIndex], plane );
		ClipLightRegionFacesToPlane( faces, plane );
	}
}

static unsigned int CollectLightRegionHullPoints( const DiskLightRegionAxis *axes, unsigned int axisCount, LightRegionHullPoint *points )
{
	vec3_t corners[8];
	unsigned int hullPointCount, i0, j, i2, corner;
	hullPointCount = 0;
	for ( i2 = 2; i2 < axisCount; i2++ )
	{
		for ( j = 1; j < i2; j++ )
		{
			for ( i0 = 0; i0 < j; i0++ )
			{
				if ( !IntersectLightRegionSlabs( axes, i0, j, i2, corners ) ) continue;
				for ( corner = 0; corner < 8; corner++ )
				{
					if ( !PointInLightRegionAxes( axes, axisCount, corners[corner] ) ) continue;
#line 860
					bcassert( hullPointCount, HULL_POINT_LIMIT_TOTAL );
					Vec3Copy( corners[corner], points[hullPointCount].xyz );
					points[hullPointCount].planeIndex[0] = 2 * i0 + (corner & 1);
					points[hullPointCount].planeIndex[1] = 2 * j + ((corner >> 1) & 1);
					points[hullPointCount].planeIndex[2] = 2 * i2 + ((corner >> 2) & 1);
					hullPointCount++;
				}
			}
		}
	}
	return hullPointCount;
}

static int IntersectLightRegionSlabs( const DiskLightRegionAxis *axes, unsigned int i0, unsigned int i1, unsigned int i2, vec3_t *points )
{
	double term0, tB, term2, determinant, t;
	double inverseMat[3][3];
	double distAOff, distBValue, dist2;
	unsigned int corner;
	term0 = axes[i0].dir[0] * (axes[i1].dir[1] * axes[i2].dir[2] - axes[i2].dir[1] * axes[i1].dir[2]);
	tB = axes[i1].dir[0] * (axes[i2].dir[1] * axes[i0].dir[2] - axes[i0].dir[1] * axes[i2].dir[2]);
	term2 = axes[i2].dir[0] * (axes[i0].dir[1] * axes[i1].dir[2] - axes[i1].dir[1] * axes[i0].dir[2]);
	determinant = term0 + tB + term2;
	if ( fabs( determinant ) < EQUAL_EPSILON ) return 0;
	t = 1.0 / determinant;
	inverseMat[0][0] = (axes[i1].dir[1] * axes[i2].dir[2] - axes[i2].dir[1] * axes[i1].dir[2]) * t;
	inverseMat[0][1] = (axes[i2].dir[1] * axes[i0].dir[2] - axes[i0].dir[1] * axes[i2].dir[2]) * t;
	inverseMat[0][2] = (axes[i0].dir[1] * axes[i1].dir[2] - axes[i1].dir[1] * axes[i0].dir[2]) * t;
	inverseMat[1][0] = (axes[i1].dir[2] * axes[i2].dir[0] - axes[i2].dir[2] * axes[i1].dir[0]) * t;
	inverseMat[1][1] = (axes[i2].dir[2] * axes[i0].dir[0] - axes[i0].dir[2] * axes[i2].dir[0]) * t;
	inverseMat[1][2] = (axes[i0].dir[2] * axes[i1].dir[0] - axes[i1].dir[2] * axes[i0].dir[0]) * t;
	inverseMat[2][0] = (axes[i1].dir[0] * axes[i2].dir[1] - axes[i2].dir[0] * axes[i1].dir[1]) * t;
	inverseMat[2][1] = (axes[i2].dir[0] * axes[i0].dir[1] - axes[i0].dir[0] * axes[i2].dir[1]) * t;
	inverseMat[2][2] = (axes[i0].dir[0] * axes[i1].dir[1] - axes[i1].dir[0] * axes[i0].dir[1]) * t;
	for ( corner = 0; corner < 8; corner++ )
	{
		distAOff = axes[i0].midPoint + axes[i0].halfSize * (corner & 1 ? 1.0f : -1.0f);
		distBValue = axes[i1].midPoint + axes[i1].halfSize * (corner & 2 ? 1.0f : -1.0f);
		dist2 = axes[i2].midPoint + axes[i2].halfSize * (corner & 4 ? 1.0f : -1.0f);
		points[corner][0] = distAOff * inverseMat[0][0] + distBValue * inverseMat[0][1] + dist2 * inverseMat[0][2];
		points[corner][1] = distAOff * inverseMat[1][0] + distBValue * inverseMat[1][1] + dist2 * inverseMat[1][2];
		points[corner][2] = distAOff * inverseMat[2][0] + distBValue * inverseMat[2][1] + dist2 * inverseMat[2][2];
	}
	return 1;
}

static bool PointInLightRegionAxes( const DiskLightRegionAxis *axes, unsigned int axisCount, const vec3_t point )
{
	unsigned int axisIndex;
	for ( axisIndex = 0; axisIndex < axisCount; axisIndex++ )
	{
		float distance = I_fabs( Vec3Dot( axes[axisIndex].dir, point ) - axes[axisIndex].midPoint ) - axes[axisIndex].halfSize;
		if ( distance > EQUAL_EPSILON ) return false;
	}
	return true;
}

static unsigned int CollectLightRegionFacePoints( unsigned int planeIndex, const LightRegionHullPoint *points, unsigned int pointCount, vec3_t *facePoints )
{
	unsigned int ptCount, pointIndex;
	const unsigned int *planeTable;
	ptCount = 0;
	for ( pointIndex = 0; pointIndex < pointCount; pointIndex++ )
	{
		planeTable = points[pointIndex].planeIndex;
		if ( planeTable[0] == planeIndex || planeTable[1] == planeIndex || planeTable[2] == planeIndex )
		{
#line 887
			bcassert( ptCount, HULL_POINT_LIMIT_FACE );
			Vec3Copy( points[pointIndex].xyz, facePoints[ptCount] );
			ptCount++;
		}
	}
	return ptCount;
}

static winding_t *BuildLightRegionFaceWinding( const vec3_t normal, vec3_t *points, unsigned int pointCount )
{
	unsigned int subPtCount[2];
	winding_t *w[2];
	if ( pointCount > CONVEX_HULL_POINT_LIMIT )
	{
		subPtCount[0] = pointCount / 2;
		subPtCount[1] = pointCount - subPtCount[0];
		w[0] = BuildLightRegionFaceWinding( normal, points, subPtCount[0] );
		w[1] = BuildLightRegionFaceWinding( normal, points + subPtCount[0], subPtCount[1] );
		if ( !w[0] ) return w[1];
		if ( !w[1] ) return w[0];
#line 913
		assertMsg( w[0]->ptCount <= subPtCount[0], "%i, %i", w[0]->ptCount, subPtCount[0] );
		assertMsg( w[1]->ptCount <= subPtCount[1], "%i, %i", w[1]->ptCount, subPtCount[1] );
		assertMsg( w[0]->ptCount + w[1]->ptCount <= CONVEX_HULL_POINT_LIMIT, "%i, %i", w[0]->ptCount + w[1]->ptCount, CONVEX_HULL_POINT_LIMIT );
		memcpy( points, w[0]->pts, w[0]->ptCount * sizeof( points[0] ) );
		memcpy( points + w[0]->ptCount, w[1]->pts, w[1]->ptCount * sizeof( points[0] ) );
		pointCount = w[0]->ptCount + w[1]->ptCount;
		FreeWinding( w[0] );
		FreeWinding( w[1] );
	}
	return WindingFromPoints( normal, points, pointCount );
}

static unsigned int BuildLightRegionHullWindings( const DiskLightRegionAxis *axes, unsigned int axisCount, winding_t **windings )
{
	LightRegionHullPoint verts[HULL_POINT_LIMIT_TOTAL];
	vec3_t facePoints[HULL_POINT_LIMIT_FACE];
	vec3_t normal;
	unsigned int pointCnt, facePointNum, windingCount, plNum, planeCount;
	pointCnt = CollectLightRegionHullPoints( axes, axisCount, verts );
	windingCount = 0;
	planeCount = axisCount * 2;
	for ( plNum = 0; plNum < planeCount; plNum++ )
	{
		facePointNum = CollectLightRegionFacePoints( plNum, verts, pointCnt, facePoints );
		if ( facePointNum < 3 ) continue;
		if ( plNum & 1 ) Vec3Negate( axes[plNum >> 1].dir, normal );
		else Vec3Copy( axes[plNum >> 1].dir, normal );
		windings[windingCount] = BuildLightRegionFaceWinding( normal, facePoints, facePointNum );
		if ( windings[windingCount] ) windingCount++;
	}
	return windingCount;
}

static float LightRegionWindingVolume( winding_t **windings, unsigned int windingCount )
{
	vec3_t mean;
	vec4_t pl;
	unsigned int windingIndex, ptIdx, numPoints;
	float volumeSumVal, faceArea, planeDist;
	Vec3Clear( mean );
	numPoints = 0;
	for ( windingIndex = 0; windingIndex < windingCount; windingIndex++ )
	{
		numPoints += windings[windingIndex]->ptCount;
		for ( ptIdx = 0; ptIdx < windings[windingIndex]->ptCount; ptIdx++ )
			Vec3Add( windings[windingIndex]->pts[ptIdx], mean, mean );
	}
	Vec3Scale( mean, 1.0f / numPoints, mean );
	volumeSumVal = 0;
	for ( windingIndex = 0; windingIndex < windingCount; windingIndex++ )
	{
		faceArea = WindingPlaneArea( windings[windingIndex], pl );
		planeDist = Vec3Dot( mean, pl ) - pl[3];
		volumeSumVal += faceArea * planeDist;
	}
	return volumeSumVal / 3.0f;
}

static float LightRegionHullVolume( const DiskLightRegionAxis *axes, unsigned int axisCount )
{
	winding_t *polys[HULL_PLANE_LIMIT];
	unsigned int windTotal, windingIndex;
	float volume;
	windTotal = BuildLightRegionHullWindings( axes, axisCount, polys );
	volume = LightRegionWindingVolume( polys, windTotal );
	for ( windingIndex = 0; windingIndex < windTotal; windingIndex++ ) FreeWinding( polys[windingIndex] );
	return volume;
}

static void LightRegionProjectionBounds( LightRegionFace *faces, const LightRegionFace *opening, const vec3_t dir, float *minDist, float *maxDist )
{
	winding_t *w;
	float minVal, high, valB;
	unsigned int pointIndex;
	LightRegionFace *face;
	if ( !opening )
	{
		minVal = 0;
		high = 0;
	}
	else
	{
		w = opening->w;
		minVal = Vec3Dot( w->pts[0], dir );
		high = minVal;
		for ( pointIndex = 1; pointIndex < w->ptCount; pointIndex++ )
		{
			valB = Vec3Dot( w->pts[pointIndex], dir );
			if ( minVal > valB ) minVal = valB;
			else if ( high < valB ) high = valB;
		}
	}
	for ( face = faces; face; face = face->next )
	{
		w = face->w;
		for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
		{
			valB = Vec3Dot( w->pts[pointIndex], dir );
			if ( minVal > valB ) minVal = valB;
			else if ( high < valB ) high = valB;
		}
	}
	*minDist = minVal;
	*maxDist = high;
}

static unsigned int CollectLightRegionHullAxes( LightRegionFace *faces, const LightRegionFace *opening, const LightRegionSource *light, DiskLightRegionAxis *axes )
{
	unsigned int axisCount;
	axisCount = InitLightRegionHullAxes( axes, 0 );
	for ( LightRegionFace *face = faces; face; face = face->next )
	{
		vec4_t plane;
		WindingPlaneFromPoints( face->w, plane );
		if ( plane[3] > 0 ) continue;
		axisCount = AddLightRegionHullAxis( plane, axes, axisCount );
	}
	if ( opening ) return AddLightRegionOpeningAxes( opening, axes, axisCount );
	else return AddLightRegionLightAxes( light, axes, axisCount );
}

static unsigned int AddLightRegionHullAxis( const vec3_t dir, DiskLightRegionAxis *axes, unsigned int axisCount )
{
	unsigned int axisIndex;
	for ( axisIndex = 0; axisIndex < axisCount; axisIndex++ )
		if ( I_fabs( Vec3Dot( dir, axes[axisIndex].dir ) ) > 0.98f ) return axisCount;
#line 1019
	bcassert( axisCount, HULL_CANDIDATE_DIR_LIMIT );
	Vec3Copy( dir, axes[axisCount].dir );
	return axisCount + 1;
}

static unsigned int AddLightRegionOpeningAxes( const LightRegionFace *opening, DiskLightRegionAxis *axes, unsigned int axisCount )
{
	vec3_t dir;
	unsigned int pointIndex, previousIndex;
	Vec3Negate( opening->plane, dir );
	axisCount = AddLightRegionHullAxis( dir, axes, axisCount );
	previousIndex = opening->w->ptCount - 1;
	for ( pointIndex = 0; pointIndex < opening->w->ptCount; previousIndex = pointIndex, pointIndex++ )
	{
		Vec3Cross( opening->w->pts[previousIndex], opening->w->pts[pointIndex], dir );
		Vec3Normalize( dir );
		axisCount = AddLightRegionHullAxis( dir, axes, axisCount );
	}
	return axisCount;
}

static unsigned int AddLightRegionLightAxes( const LightRegionSource *light, DiskLightRegionAxis *axes, unsigned int axisCount )
{
	float radius, d, sine, span;
	vec3_t axisDir, delta, normal, mins, localPos, midPos;
	unsigned int j;
	if ( light->type == GFX_LIGHT_TYPE_OMNI ) return axisCount;
	axisCount = AddLightRegionHullAxis( light->dir, axes, axisCount );
	if ( light->cosHalfFov < 0.1f ) return axisCount;
	radius = cos( (float)(M_PI / 8.0f) ) * (light->cosHalfFov / sqrt( 1.0f - light->cosHalfFov * light->cosHalfFov ));
	Vec3Scale( light->dir, -radius, axisDir );
	Vec3Basis_RightHanded( light->dir, delta, normal );
	d = -M_PI / 8.0f;
	FastSinCos( d, &sine, &span );
	Vec3MadMad( axisDir, span, delta, sine, normal, mins );
	for ( j = 0; j < 8; j++ )
	{
		Vec3Copy( mins, localPos );
		d = (j + 0.5f) * (M_PI / 4.0f);
		FastSinCos( d, &sine, &span );
		Vec3MadMad( axisDir, span, delta, sine, normal, mins );
		Vec3Cross( mins, localPos, midPos );
		Vec3Normalize( midPos );
		axisCount = AddLightRegionHullAxis( midPos, axes, axisCount );
	}
	return axisCount;
}

static unsigned int InitLightRegionHullAxes( DiskLightRegionAxis *axes, unsigned int axisCount )
{
	unsigned int kdopIter;
#line 1097
	assert( axisCount == 0 );
	for ( kdopIter = 0; kdopIter < ARRAY_COUNT( s_kdopNormals ); kdopIter += 2 )
	{
#line 1101
		sanityCheck( Vec3Dot( s_kdopNormals[kdopIter], s_kdopNormals[kdopIter + 1] ) <= -0.99999f );
		Vec3Copy( s_kdopNormals[kdopIter], axes[axisCount].dir );
		axisCount++;
	}
	return axisCount;
}

static unsigned int SelectLightRegionHullAxis( LightRegionHullWork *work, const DiskLightRegionAxis *candidates, unsigned int candidateCount )
{
	float volumeVal, bestVolume, tryVolume;
	unsigned int bestIndex, axisNo;
	volumeVal = LightRegionHullVolume( work->axis, work->axisCount );
	bestIndex = candidateCount;
	bestVolume = volumeVal * s_minHullVolumeFraction;
	for ( axisNo = 0; axisNo < candidateCount; axisNo++ )
	{
		work->axis[work->axisCount] = candidates[axisNo];
		tryVolume = LightRegionHullVolume( work->axis, work->axisCount + 1 );
		if ( bestVolume > tryVolume )
		{
			bestVolume = tryVolume;
			bestIndex = axisNo;
		}
	}
	return bestIndex;
}

static void BuildLightRegionHullWork( LightRegionFace *faces, const LightRegionFace *opening, const LightRegionSource *light, LightRegionHullWork *work )
{
	DiskLightRegionAxis hullCands[HULL_CANDIDATE_DIR_LIMIT];
	unsigned int axisCount, axisNum, selectedAxis, limit;
	float minDist, maxDist;
	if ( !faces )
	{
		work->axisCount = 0;
		return;
	}
	axisCount = CollectLightRegionHullAxes( faces, opening, light, hullCands );
#line 1179
	assert( axisCount >= HULL_KDOP_AXIS_COUNT );
	for ( axisNum = 0; axisNum < axisCount; axisNum++ )
	{
		LightRegionProjectionBounds( faces, opening, hullCands[axisNum].dir, &minDist, &maxDist );
		hullCands[axisNum].midPoint = (maxDist + minDist) * 0.5f;
		hullCands[axisNum].halfSize = (maxDist - minDist) * 0.5f;
	}
	memcpy( work->axis, hullCands, HULL_KDOP_AXIS_COUNT * sizeof( hullCands[0] ) );
	work->axisCount = HULL_KDOP_AXIS_COUNT;
	limit = I_min( HULL_AXIS_LIMIT, axisCount );
	axisCount -= HULL_KDOP_AXIS_COUNT;
	memcpy( hullCands, &hullCands[axisCount], HULL_KDOP_AXIS_COUNT * sizeof( hullCands[0] ) );
	while ( work->axisCount != limit )
	{
		selectedAxis = SelectLightRegionHullAxis( work, hullCands, axisCount );
		if ( selectedAxis == axisCount ) break;
		work->axis[work->axisCount] = hullCands[selectedAxis];
		work->axisCount++;
		axisCount--;
		hullCands[selectedAxis] = hullCands[axisCount];
	}
}

static LightRegionHull *AllocLightRegionHull( const LightRegionHullWork *work )
{
	LightRegionHull *hull;
	unsigned int axisIndex;
	hull = (LightRegionHull *)malloc( offsetof( LightRegionHull, axis ) + (work->axisCount - HULL_KDOP_AXIS_COUNT) * sizeof( work->axis[0] ) );
	if ( !hull ) Error( "Out of memory" );
	for ( axisIndex = 0; axisIndex < 3; axisIndex++ )
	{
		hull->kdopMidPoint[axisIndex] = work->axis[axisIndex].midPoint;
		hull->kdopHalfSize[axisIndex] = work->axis[axisIndex].halfSize;
	}
	for ( ; axisIndex < HULL_KDOP_AXIS_COUNT; axisIndex++ )
	{
		hull->kdopMidPoint[axisIndex] = work->axis[axisIndex].midPoint / 0.70710677f;
		hull->kdopHalfSize[axisIndex] = work->axis[axisIndex].halfSize / 0.70710677f;
	}
	hull->axisCount = work->axisCount - HULL_KDOP_AXIS_COUNT;
	memcpy( hull->axis, &work->axis[HULL_KDOP_AXIS_COUNT], hull->axisCount * sizeof( hull->axis[0] ) );
	return hull;
}

unsigned int BuildLightRegionHulls( LightRegionFace **faces, LightRegionSource *light, unsigned int hullLimit, LightRegionHull **hulls )
{
	LightRegionFace *p, *c, *opening;
	LightRegionFace **facePtr;
	LightRegionHullWork work;
	unsigned int item;
	unsigned int j;
#line 1249
	assert( hullLimit >= 1 );
	j = 0;
	SortLightRegionFaces( faces );
	p = CopyLightRegionFaces( *faces );
	ClipLightRegionFacesByList( *faces, &p );
	ClipLightRegionFacesToLight( &p, light );
	BuildLightRegionHullWork( p, NULL, light, &work );
	FreeLightRegionFaces( p );
	if ( !work.axisCount ) item = 0;
	else
	{
		hulls[0] = AllocLightRegionHull( &work );
		item = 1;
	}
	facePtr = faces;
	while ( *facePtr )
	{
		if ( (*facePtr)->singleSided )
		{
			facePtr = &(*facePtr)->next;
			continue;
		}
		c = *facePtr;
		*facePtr = c->next;
		c->next = NULL;
		ClipLightRegionFacesByList( *faces, &c );
		ClipLightRegionFacesToLight( &c, light );
		opening = MergeLightRegionOpening( c );
		if ( !opening ) continue;
		p = CopyLightRegionFaces( *faces );
		ClipLightRegionFacesByList( *faces, &p );
		ClipLightRegionFacesToOpening( &p, opening );
		BuildLightRegionHullWork( p, opening, light, &work );
		FreeLightRegionFaces( p );
		FreeLightRegionFace( opening );
		if ( !work.axisCount ) continue;
		if ( item == hullLimit ) Error( "More than %i convex regions affected by primary light at %g %g %g\n", hullLimit, light->origin[0], light->origin[1], light->origin[2] );
		hulls[item] = AllocLightRegionHull( &work );
		item++;
	}
	return item;
}

unsigned int GetLightRegionHullPlaneCount( const LightRegionHull *hull )
{
	return 2 * hull->axisCount + 2 * HULL_KDOP_AXIS_COUNT;
}

void GetLightRegionHullPlane( const LightRegionHull *hull, unsigned int planeIndex, vec4_t plane )
{
	unsigned int kdopIndex, axisIndex;
	kdopIndex = planeIndex >> 1;
	if ( kdopIndex >= HULL_KDOP_AXIS_COUNT )
	{
		axisIndex = kdopIndex - HULL_KDOP_AXIS_COUNT;
#line 1322
		bcassert( axisIndex, hull->axisCount );
		if ( planeIndex & 1 )
		{
			Vec3Negate( hull->axis[axisIndex].dir, plane );
			plane[3] = -hull->axis[axisIndex].midPoint - hull->axis[axisIndex].halfSize;
		}
		else
		{
			Vec3Copy( hull->axis[axisIndex].dir, plane );
			plane[3] = hull->axis[axisIndex].midPoint - hull->axis[axisIndex].halfSize;
		}
	}
	else
	{
		Vec3Copy( s_kdopNormals[planeIndex], plane );
		if ( planeIndex & 1 ) plane[3] = -hull->kdopMidPoint[kdopIndex] - hull->kdopHalfSize[kdopIndex];
		else plane[3] = hull->kdopMidPoint[kdopIndex] - hull->kdopHalfSize[kdopIndex];
		if ( kdopIndex >= 3 ) plane[3] *= 0.70710677f;
	}
}

unsigned int GetLightRegionHullWindings( const LightRegionHull *hull, winding_t **windings )
{
	DiskLightRegionAxis axisSet[HULL_AXIS_LIMIT];
	unsigned int axisIndex;
	for ( axisIndex = 0; axisIndex < 3; axisIndex++ )
	{
		Vec3Copy( s_kdopNormals[2 * axisIndex], axisSet[axisIndex].dir );
		axisSet[axisIndex].midPoint = hull->kdopMidPoint[axisIndex];
		axisSet[axisIndex].halfSize = hull->kdopHalfSize[axisIndex];
	}
	for ( axisIndex = 3; axisIndex < HULL_KDOP_AXIS_COUNT; axisIndex++ )
	{
		Vec3Copy( s_kdopNormals[2 * axisIndex], axisSet[axisIndex].dir );
		axisSet[axisIndex].midPoint = hull->kdopMidPoint[axisIndex] * 0.70710677f;
		axisSet[axisIndex].halfSize = hull->kdopHalfSize[axisIndex] * 0.70710677f;
	}
	for ( axisIndex = 0; axisIndex < hull->axisCount; axisIndex++ )
		axisSet[axisIndex + HULL_KDOP_AXIS_COUNT] = hull->axis[axisIndex];
	return BuildLightRegionHullWindings( axisSet, hull->axisCount + HULL_KDOP_AXIS_COUNT, windings );
}
