/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "../common/cmdlib.h"
#include "../common/mathlib.h"
#include "../src/universal/com_vector.h"
#include "../src/universal/com_math.h"
#include "qbsp.h"
#include "../src/universal/assertive.h"
#include <float.h>

// Triangulate concave triangle-surface windings by ear clipping.
// Insert self t-junctions and remove degenerate spikes before clipping;
// untangle crossing edges if no ear can be clipped.

#define SELF_TJUNC_EPSILON	0.1225f
#define MAX_SELF_TJUNCS		16384

struct selfTJunc_t
{
	int			edgeIndex;		// the vertex that starts the split edge
	float		dist;			// distance along the edge
	int			vertIndex;		// the vertex inserted into the edge
};

// a 2D edge line of an ear triangle
struct triSide_t
{
	double		normal[2];
	double		dist;
	double		alongDist;
	double		length;
	double		height;			// distance of the opposite vertex
};

enum
{
	TRI_CLIP_EAR_FORBIDDING_COINCIDENT,
	TRI_CLIP_EAR_ALLOWING_COINCIDENT
};

struct triCtrl_t
{
	int			command;
	float		epsilon;
};

// ear clipping passes, tried in order until one finds an ear
static const triCtrl_t triCtrl[] =
{
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 2.0f },
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 0.5f },
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 0.125f },
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 0.01f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 2.0f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 0.5f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 0.125f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 0.01f },
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 0.0005f },
	{ TRI_CLIP_EAR_FORBIDDING_COINCIDENT, 0.0f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 0.0005f },
	{ TRI_CLIP_EAR_ALLOWING_COINCIDENT, 0.0f }
};

static int selfTJuncCount;
static int degenerateCount;

static int tesselationCount;

int GetTrisTransientMode( void );
void SetTrisTransientMode( int mode, qboolean keepTransients );
#include "../common/q_shared.h"
#include "tris.h"

typedef void (*emitTriCallback_t)( const winding_t *w, const winding_t *wOrig, const triSurfProps_t *props, int i0, int i1, int i2, int visGroupIndex );
struct triangulationWork_t
{
	bool ownsWinding;
	winding_t *w;
	winding_t *wOrig;
	triSurfProps_t *props;
	int axisX;
	int axisY;
	int visGroupIndex;
	unsigned int ptCount;
	int indices[MAX_POINTS_ON_CONCAVE_WINDING];
	emitTriCallback_t emitTri;
};

static double TriangleMinAngleCosine( double length0, double length1, double length2 );
static bool EarIsValid( const winding_t *w, int prev, int ear, int next, int x, int y, bool allowCoincident, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 );
static bool PointPairsCoincident2D( const winding_t *w, int x, int y, int i0, int i1, int j0, int j1 );
static int SegmentsIntersect2D( const float *a0, const float *a1, const float *b0, const float *b1, int axisX, int axisY, vec3_t mid, float *fracA, float *fracB );
extern "C" void TestTesselation( void );
static void EmitTestTri( const winding_t *w, const winding_t *wOrig, const triSurfProps_t *props, int i0, int i1, int i2, int visGroupIndex );
void PreprocessTriSurfForTesselation( triSurf_t *surf );
static float PointCornerDistance( const winding_t *w, unsigned int i, int axisX, int axisY );
static bool UntangleTriSurf( triangulationWork_t *work, winding_t *w, float epsilon );
static bool SetupEarSides( const float *v0, const float *v1, const float *v2, int x, int y, float epsilon, triSide_t *side0, triSide_t *side1, triSide_t *side2 );
static bool PointOutsideSide( const triSide_t *side, const float *v, int x, int y );
static bool PointsOutsideTriSides( const float *v0, const float *v1, int x, int y, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 );
static bool PointOutsideTriSides( const float *v, int x, int y, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 );
static bool PointBehindSide( const triSide_t *side, const float *v, int x, int y );
static void EmitTriSurfEar( triangulationWork_t *work, unsigned int ear );
static void RemoveTriSurfVert( triangulationWork_t *work, unsigned int vertIndex );

#line 1 ".\\tris_tesselate.cpp"
/*
=============
SignedDistanceAlongSide
=============
*/
double SignedDistanceAlongSide( const triSide_t *side, const float *v, int x, int y )
{
	return v[x] * side->normal[1] - v[y] * side->normal[0] - side->alongDist;
}

double SignedDistanceFromSide( const triSide_t *side, const float *v, int x, int y )
{
	return v[x] * side->normal[0] + v[y] * side->normal[1] - side->dist;
}

static int CompareSelfTJuncs( const void *a, const void *b )
{
	const selfTJunc_t *tjunc0 = (const selfTJunc_t *)a;
	const selfTJunc_t *tjunc1 = (const selfTJunc_t *)b;
	if ( tjunc0->edgeIndex != tjunc1->edgeIndex )
		return tjunc0->edgeIndex - tjunc1->edgeIndex;
	if ( tjunc0->dist < tjunc1->dist )
		return -1;
	else
		return 1;
}

static void InsertSelfTJuncs( const selfTJunc_t *tjuncs, unsigned int tjuncCount, winding_t **w )
{
#line 95
	assert( w );
	assert( *w );
	winding_t *newPoly = AllocWinding( (*w)->ptCount + tjuncCount );
	unsigned int newCount = 0;
	unsigned int tjuncIndex = 0;
	unsigned int i;
	unsigned int vertexIndex;
	for ( i = 0; i < (*w)->ptCount; i++ )
	{
		Vec3Copy( (*w)->pts[i], newPoly->pts[newCount] );
		newCount++;
		while ( tjuncIndex < tjuncCount && tjuncs[tjuncIndex].edgeIndex == i )
		{
			if ( !tjuncIndex || tjuncs[tjuncIndex - 1].edgeIndex != i || tjuncs[tjuncIndex].dist - tjuncs[tjuncIndex - 1].dist > EQUAL_EPSILON )
			{
				vertexIndex = tjuncs[tjuncIndex].vertIndex;
				Vec3Copy( (*w)->pts[vertexIndex], newPoly->pts[newCount] );
				newCount++;
			}
			tjuncIndex++;
		}
	}
	newPoly->ptCount = newCount;
	FreeWinding( *w );
	*w = newPoly;
}

static void RemoveDegenerateWorkTris( triangulationWork_t *work )
{
	unsigned int i, im1, im2;
restart:
	im2 = work->ptCount - 2;
	im1 = work->ptCount - 1;
	for ( i = 0; i < work->ptCount; )
	{
		if ( !Vec3Compare( work->w->pts[work->indices[im2]], work->w->pts[work->indices[i]] ) )
		{
			im2 = im1;
			im1 = i;
			i++;
			continue;
		}
		work->ptCount -= 2;
		degenerateCount++;
		if ( work->ptCount < 3 )
		{
			degenerateCount++;
			return;
		}
		if ( im1 == work->ptCount )
		{
		}
		else if ( im2 == work->ptCount )
		{
		}
		else if ( !im1 )
			memmove( work->indices, work->indices + 2, work->ptCount * sizeof( work->indices[0] ) );
		else
		{
#line 253
			assert( work->ptCount + 2 - i > 0 );
			assert( im2 < i );
			memmove( work->indices + im2, work->indices + i, (work->ptCount - im2) * sizeof( work->indices[0] ) );
		}
		goto restart;
	}
}

static void FindSelfTJuncs( winding_t **w, winding_t **wOrig, const float *normal )
{
	selfTJunc_t tjuncs[MAX_SELF_TJUNCS];
	int tjuncCount;
	int axisANo, curAxisVIdx;
	unsigned int previous, idxIndex, step, k;
	vec2_t dir;
	float length, startAlong, curStartPerp, perpOffset, along, cornerDist;
	Vec3ProjectionCoords( normal, &axisANo, &curAxisVIdx );
	tjuncCount = 0;
	previous = (*w)->ptCount - 1;
	for ( idxIndex = 0; idxIndex < (*w)->ptCount; previous = idxIndex, idxIndex++ )
	{
		dir[0] = (*w)->pts[idxIndex][axisANo] - (*w)->pts[previous][axisANo];
		dir[1] = (*w)->pts[idxIndex][curAxisVIdx] - (*w)->pts[previous][curAxisVIdx];
		length = Vec2Normalize( dir );
		startAlong = dir[0] * (*w)->pts[previous][axisANo] + dir[1] * (*w)->pts[previous][curAxisVIdx];
		curStartPerp = dir[1] * (*w)->pts[previous][axisANo] - dir[0] * (*w)->pts[previous][curAxisVIdx];
		for ( step = 1; step < (*w)->ptCount - 1; step++ )
		{
			k = (idxIndex + step) % (*w)->ptCount;
			perpOffset = I_fabs( dir[1] * (*w)->pts[k][axisANo] - dir[0] * (*w)->pts[k][curAxisVIdx] - curStartPerp );
			if ( perpOffset >= SELF_TJUNC_EPSILON )
				continue;
			along = dir[0] * (*w)->pts[k][axisANo] + dir[1] * (*w)->pts[k][curAxisVIdx] - startAlong;
			if ( along <= SELF_TJUNC_EPSILON * 0.5f || length - SELF_TJUNC_EPSILON * 0.5f <= along )
				continue;
			cornerDist = PointCornerDistance( *w, k, axisANo, curAxisVIdx );
			if ( perpOffset > cornerDist * 2 )
				continue;
			tjuncs[tjuncCount].edgeIndex = previous;
			tjuncs[tjuncCount].dist = along;
			tjuncs[tjuncCount].vertIndex = k;
			tjuncCount++;
		}
	}
	if ( tjuncCount )
	{
		selfTJuncCount += tjuncCount;
		if ( tjuncCount > 1 )
			qsort( tjuncs, tjuncCount, sizeof( *tjuncs ), CompareSelfTJuncs );
		InsertSelfTJuncs( tjuncs, tjuncCount, w );
		if ( wOrig )
			InsertSelfTJuncs( tjuncs, tjuncCount, wOrig );
	}
}

static float PointCornerDistance( const winding_t *w, unsigned int i, int axisX, int axisY )
{
	unsigned int prev = (i == 0 ? w->ptCount : i) - 1;
	unsigned int next = (i + 1 == w->ptCount) ? 0 : i + 1;
	vec2_t dir;
	dir[0] = w->pts[next][axisX] - w->pts[prev][axisX];
	dir[1] = w->pts[next][axisY] - w->pts[prev][axisY];
	Vec2Normalize( dir );
	float perpBaseLen = dir[1] * w->pts[prev][axisX] - dir[0] * w->pts[prev][axisY];
	float perpOffset = dir[1] * w->pts[i][axisX] - dir[0] * w->pts[i][axisY] - perpBaseLen;
	return I_fabs( perpOffset );
}

static void RemoveDegenerateTris( winding_t *w, winding_t *wOrig )
{
	unsigned int i, im1, im2;
restart:
	im2 = w->ptCount - 2;
	im1 = w->ptCount - 1;
	for ( i = 0; i < w->ptCount; )
	{
		if ( !Vec3Compare( w->pts[im2], w->pts[i] ) )
		{
			im2 = im1;
			im1 = i;
			i++;
			continue;
		}
		w->ptCount -= 2;
		if ( wOrig )
			wOrig->ptCount -= 2;
		degenerateCount++;
		if ( w->ptCount < 3 )
		{
			degenerateCount++;
			return;
		}
		if ( im1 == w->ptCount )
		{
		}
		else if ( im2 == w->ptCount )
		{
		}
		else if ( !im1 )
		{
			memmove( w->pts[0], w->pts[2], w->ptCount * sizeof( vec3_t ) );
			if ( wOrig )
				memmove( wOrig->pts[0], wOrig->pts[2], wOrig->ptCount * sizeof( vec3_t ) );
		}
		else
		{
#line 312
			assert( w->ptCount + 2 - i > 0 );
			assert( im2 < i );
			memmove( w->pts[im2], w->pts[i], (w->ptCount - im2) * sizeof( vec3_t ) );
			if ( wOrig )
				memmove( wOrig->pts[im2], wOrig->pts[i], (wOrig->ptCount - im2) * sizeof( vec3_t ) );
		}
		goto restart;
	}
}

static void SetupSide( const float *v0, const float *v1, int x, int y, triSide_t *side )
{
	double	scale;

	side->normal[0] = v0[y] - v1[y];
	side->normal[1] = v1[x] - v0[x];
	side->length = sqrt( side->normal[0] * side->normal[0] + side->normal[1] * side->normal[1] );
	if ( side->length > 0 )
	{
		scale = 1.0 / side->length;
		side->normal[0] *= scale;
		side->normal[1] *= scale;
	}

	side->dist = v0[x] * side->normal[0] + v0[y] * side->normal[1];
	side->alongDist = v0[x] * side->normal[1] - v0[y] * side->normal[0];
#line 520
	assert( fabs( SignedDistanceAlongSide( side, v1, x, y ) - side->length ) < EQUAL_EPSILON );
}

static bool ClipTriSurfEar( triangulationWork_t *work )
{
	triSide_t triSide0, tSide1, tSideEar;
	unsigned int ctrlIndex, prev, iter, turn;
	int earIdx;
	float epsilon;
	bool allowCoincident;
	double angleCos, bestCos;
	const float *p0, *vEar, *p2;
	winding_t *wCopy;
	earIdx = -1;
	bestCos = FLT_MAX;
	for ( ;; )
	{
		for ( ctrlIndex = 0; ctrlIndex < ARRAY_COUNT( triCtrl ); ctrlIndex++ )
		{
#line 718
			sanityCheck( triCtrl[ctrlIndex].command == TRI_CLIP_EAR_FORBIDDING_COINCIDENT || triCtrl[ctrlIndex].command == TRI_CLIP_EAR_ALLOWING_COINCIDENT );
			allowCoincident = triCtrl[ctrlIndex].command == TRI_CLIP_EAR_ALLOWING_COINCIDENT;
			epsilon = triCtrl[ctrlIndex].epsilon;
			prev = work->ptCount - 2;
			iter = prev + 1;
			for ( turn = 0; turn < work->ptCount; prev = iter, iter = turn, turn++ )
			{
				p0 = work->w->pts[work->indices[prev]];
				vEar = work->w->pts[work->indices[iter]];
				p2 = work->w->pts[work->indices[turn]];
				if ( !SetupEarSides( p0, vEar, p2, work->axisX, work->axisY, epsilon, &triSide0, &tSide1, &tSideEar ) )
					continue;
				angleCos = TriangleMinAngleCosine( triSide0.length, tSide1.length, tSideEar.length );
				if ( angleCos >= bestCos )
					continue;
				if ( !EarIsValid( work->w, work->indices[prev], work->indices[iter], work->indices[turn], work->axisX, work->axisY, allowCoincident, &triSide0, &tSide1, &tSideEar ) )
					continue;
				bestCos = angleCos;
				earIdx = iter;
			}
			if ( earIdx != -1 )
			{
				EmitTriSurfEar( work, earIdx );
				return true;
			}
		}
		wCopy = CopyWinding( work->w );
		if ( !UntangleTriSurf( work, wCopy, 0.1f ) && !UntangleTriSurf( work, wCopy, 0.01f ) && !UntangleTriSurf( work, wCopy, 0.001f ) )
		{
			FreeWinding( wCopy );
			return false;
		}
	}
}

static void SaveTestTriSurf( const triSurf_t *surf )
{
	FILE *f = fopen( "winding.bin", "wb" );
	if ( !f )
		return;
	fwrite( surf->props->plane, sizeof( surf->props->plane ), 1, f );
	fwrite( &surf->w->ptCount, sizeof( surf->w->ptCount ), 1, f );
	fwrite( surf->w->pts, sizeof( vec3_t ), surf->w->ptCount, f );
	fwrite( surf->transient.wOrig->pts, sizeof( vec3_t ), surf->w->ptCount, f );
	fclose( f );
}

static triSurf_t *LoadTestTriSurf( void )
{
	FILE *dst;
	triSurfProps_t *props;
	int numpoints;
	winding_t *w;
	winding_t *wOrig;
	triSurf_t *surf;
	dst = fopen( "winding.bin", "rb" );
	if ( !dst )
		return NULL;
	props = new triSurfProps_t;
	fread( props->plane, sizeof( props->plane ), 1, dst );
	fread( &numpoints, sizeof( numpoints ), 1, dst );
	w = AllocWinding( numpoints );
	w->ptCount = numpoints;
	wOrig = AllocWinding( numpoints );
	wOrig->ptCount = numpoints;
	fread( w->pts, sizeof( vec3_t ), numpoints, dst );
	fread( wOrig->pts, sizeof( vec3_t ), numpoints, dst );
	fclose( dst );
	surf = new triSurf_t;
	memset( surf, 0, sizeof( *surf ) );
	surf->props = props;
	surf->w = w;
	surf->transient.wOrig = wOrig;
	return surf;
}

extern "C" void TestTesselation( void )
{
	triSurf_t *surf = LoadTestTriSurf();
	if ( surf )
	{
		SetTrisTransientMode( TRIS_TRANSIENT_WORIG, qtrue );
		PreprocessTriSurfForTesselation( surf );
		TesselateTriSurf( surf, CELLNUM_UNKNOWN, EmitTestTri );
		SetTrisTransientMode( TRIS_TRANSIENT_NONE, qtrue );
	}
}

static void EmitTestTri( const winding_t *w, const winding_t *wOrig, const triSurfProps_t *props, int i0, int i1, int i2, int visGroupIndex )
{
}

void TesselationError( const triSurf_t *surf )
{
	SaveTestTriSurf( surf );
	Error( "code bug: triangulation failed!\nInclude 'winding.bin' from the cod2map directory in your bug report.\n" );
}

void PreprocessTriSurfForTesselation( triSurf_t *surf )
{
	if ( surf->w->ptCount == 3 )
		return;
	if ( GetTrisTransientMode() == TRIS_TRANSIENT_WORIG )
	{
		FindSelfTJuncs( &surf->w, &surf->transient.wOrig, surf->props->plane );
		RemoveDegenerateTris( surf->w, surf->transient.wOrig );
	}
	else
	{
		FindSelfTJuncs( &surf->w, NULL, surf->props->plane );
		RemoveDegenerateTris( surf->w, NULL );
	}
}

bool TesselateTriSurf( triSurf_t *surf, int visGroupIndex, emitTriCallback_t emitTri )
{
	triangulationWork_t work;
	vec4_t plane;
	unsigned int idx;
	tesselationCount++;
#line 869
	assert( visGroupIndex == CELLNUM_UNKNOWN || (visGroupIndex >= 0 && visGroupIndex < numCells + numCullGroups) );
	work.ownsWinding = false;
	work.w = surf->w;
	work.props = surf->props;
	work.visGroupIndex = visGroupIndex;
	if ( GetTrisTransientMode() == TRIS_TRANSIENT_WORIG )
		work.wOrig = surf->transient.wOrig;
	else
		work.wOrig = NULL;
	if ( work.w->ptCount == 3 )
	{
		emitTri( work.w, work.wOrig, work.props, 0, 1, 2, work.visGroupIndex );
		return true;
	}
	if ( !WindingPlaneFromPoints( work.w, plane ) )
		return true;
	Vec3ProjectionCoords( plane, &work.axisX, &work.axisY );
	work.ptCount = work.w->ptCount;
	for ( idx = 0; idx < work.ptCount; idx++ )
		work.indices[idx] = idx;
	work.emitTri = emitTri;
	while ( work.ptCount > 3 )
	{
		if ( !ClipTriSurfEar( &work ) )
			return false;
	}
	if ( work.ptCount == 3 )
		emitTri( work.w, work.wOrig, work.props, work.indices[0], work.indices[1], work.indices[2], work.visGroupIndex );
	if ( work.ownsWinding )
	{
#line 940
		assert( work.w != surf->w && (work.wOrig == NULL || work.wOrig != surf->transient.wOrig) );
		FreeWinding( work.w );
		if ( work.wOrig )
			FreeWinding( work.wOrig );
	}
	return true;
}

static bool UntangleTriSurf( triangulationWork_t *work, winding_t *w, float epsilon )
{
	float e = epsilon * epsilon;
	bool hitSome = false;
	unsigned int k = w->ptCount - 1;
	unsigned int subIndex, turn, rank, cornerIndex, j[2];
	vec3_t crossing;
	float tA, tB, d, r;
	int item, slot;
	winding_t *l;
	for ( subIndex = 0; subIndex < w->ptCount; k = subIndex, subIndex++ )
	{
		for ( turn = 2; turn < w->ptCount - 2; turn++ )
		{
			rank = (k + turn) % w->ptCount;
			cornerIndex = (rank + 1) % w->ptCount;
			item = SegmentsIntersect2D( w->pts[k], w->pts[subIndex], w->pts[rank], w->pts[cornerIndex], work->axisX, work->axisY, crossing, &tA, &tB );
			if ( item != 1 )
				continue;
			j[0] = tA < 0.5f ? k : subIndex;
			d = Vec3DistanceSq( w->pts[j[0]], crossing );
			if ( d < e )
				continue;
			j[1] = tB < 0.5f ? rank : cornerIndex;
			r = Vec3DistanceSq( w->pts[j[1]], crossing );
			if ( r < e )
				continue;
			hitSome = true;
			slot = r < d;
			Vec3Copy( crossing, w->pts[j[slot]] );
		}
	}
	if ( !hitSome )
		return false;
	if ( work->wOrig )
	{
		l = CopyWinding( work->wOrig );
		FindSelfTJuncs( &w, &l, work->props->plane );
		if ( work->ownsWinding )
		{
			FreeWinding( work->w );
			FreeWinding( work->wOrig );
		}
		work->w = w;
		work->wOrig = l;
		work->ownsWinding = true;
	}
	else
	{
		FindSelfTJuncs( &w, NULL, work->props->plane );
		if ( work->ownsWinding )
			FreeWinding( work->w );
		work->w = w;
		work->ownsWinding = true;
	}
	return true;
}

static int SegmentsIntersect2D( const float *a0, const float *a1, const float *b0, const float *b1, int axisX, int axisY, vec3_t mid, float *fracA, float *fracB )
{
	vec3_t	point;
	vec3_t	midPos;
	vec3_t	edge;
	vec3_t	pos;
	float	sideB0;
	float	edgeDist;
	float	d;
	float	t;

	Vec3Sub( a1, a0, point );
	sideB0 = (b0[axisX] - a0[axisX]) * point[axisY] - (b0[axisY] - a0[axisY]) * point[axisX];
	edgeDist = (b1[axisX] - a0[axisX]) * point[axisY] - (b1[axisY] - a0[axisY]) * point[axisX];
	if ( sideB0 <= -0.001f && edgeDist <= -0.001f )
		return 0;
	if ( sideB0 >= 0.001f && edgeDist >= 0.001f )
		return 0;
	Vec3Sub( b1, b0, midPos );
	d = (a0[axisX] - b0[axisX]) * midPos[axisY] - (a0[axisY] - b0[axisY]) * midPos[axisX];
	t = (a1[axisX] - b0[axisX]) * midPos[axisY] - (a1[axisY] - b0[axisY]) * midPos[axisX];
	if ( d <= -0.001f && t <= -0.001f )
		return 0;
	if ( d >= 0.001f && t >= 0.001f )
		return 0;
	if ( sideB0 * sideB0 < 1.0f / 256 && edgeDist * edgeDist < 1.0f / 256 && d * d < 1.0f / 256 && t * t < 1.0f / 256 )
		return 2;
	*fracA = d / (d - t);
	*fracB = sideB0 / (sideB0 - edgeDist);
	Vec3Lerp( a0, a1, *fracA, edge );
	Vec3Lerp( b0, b1, *fracB, pos );
	Vec3Avg( edge, pos, mid );
	return 1;
}

static double TriangleMinAngleCosine( double length0, double length1, double length2 )
{
	if ( length0 < length1 )
	{
		if ( length0 < length2 )
			return (length1 * length1 + length2 * length2 - length0 * length0) * 0.5 / (length1 * length2);
	}
	else if ( length1 < length2 )
	{
		return (length0 * length0 + length2 * length2 - length1 * length1) * 0.5 / (length0 * length2);
	}
	return (length0 * length0 + length1 * length1 - length2 * length2) * 0.5 / (length0 * length1);
}

static bool SetupEarSides( const float *v0, const float *v1, const float *v2, int x, int y, float epsilon, triSide_t *side0, triSide_t *side1, triSide_t *side2 )
{
	SetupSide( v0, v2, x, y, side0 );
	side0->height = SignedDistanceFromSide( side0, v1, x, y );
	if ( side0->height < epsilon )
		return false;
	SetupSide( v2, v1, x, y, side1 );
	side1->height = SignedDistanceFromSide( side1, v0, x, y );
	if ( side1->height < epsilon )
		return false;
	SetupSide( v1, v0, x, y, side2 );
	side2->height = SignedDistanceFromSide( side2, v2, x, y );
	if ( side2->height < epsilon )
		return false;
	side0->dist -= epsilon;
	side1->dist -= epsilon;
	side2->dist -= epsilon;
	side0->height += 2 * epsilon;
	side1->height += 2 * epsilon;
	side2->height += 2 * epsilon;
	return true;
}

static bool EarIsValid( const winding_t *w, int prev, int ear, int next, int x, int y, bool allowCoincident, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 )
{
	int		scanPrev;
	int		scan;
	int		scanNext;

	scanPrev = next;
	scan = (scanPrev + 1) % w->ptCount;
	scanNext = (scanPrev + 2) % w->ptCount;
	for ( ; scan != prev; scanPrev = scan, scan = scanNext, scanNext = (scanNext + 1) % w->ptCount )
	{
		if ( PointOutsideSide( side0, w->pts[scan], x, y ) )
			continue;
		if ( PointOutsideSide( side1, w->pts[scan], x, y ) )
			continue;
		if ( PointOutsideSide( side2, w->pts[scan], x, y ) )
			continue;
		if ( w->pts[scan][x] == w->pts[prev][x] && w->pts[scan][y] == w->pts[prev][y] )
		{
			if ( !PointsOutsideTriSides( w->pts[scanPrev], w->pts[scanNext], x, y, side0, side2, side1 ) )
				return false;
			if ( !allowCoincident && PointPairsCoincident2D( w, x, y, scanPrev, scanNext, (prev + w->ptCount - 1) % w->ptCount, ear ) )
				return false;
			continue;
		}
		if ( w->pts[scan][x] == w->pts[ear][x] && w->pts[scan][y] == w->pts[ear][y] )
		{
			if ( !PointsOutsideTriSides( w->pts[scanPrev], w->pts[scanNext], x, y, side2, side1, side0 ) )
				return false;
			if ( !allowCoincident && PointPairsCoincident2D( w, x, y, scanPrev, scanNext, prev, next ) )
				return false;
			continue;
		}
		if ( w->pts[scan][x] == w->pts[next][x] && w->pts[scan][y] == w->pts[next][y] )
		{
			if ( !PointsOutsideTriSides( w->pts[scanPrev], w->pts[scanNext], x, y, side1, side0, side2 ) )
				return false;
			if ( !allowCoincident && PointPairsCoincident2D( w, x, y, scanPrev, scanNext, ear, (next + 1) % w->ptCount ) )
				return false;
			continue;
		}
		return false;
	}
	return true;
}

static bool PointOutsideSide( const triSide_t *side, const float *v, int x, int y )
{
	double dist = SignedDistanceFromSide( side, v, x, y );
	if ( dist < 0 )
		return true;
	if ( dist > side->height )
		return true;
	return false;
}

static bool PointsOutsideTriSides( const float *v0, const float *v1, int x, int y, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 )
{
	if ( !PointOutsideTriSides( v0, x, y, side0, side1, side2 ) )
		return false;
	if ( !PointOutsideTriSides( v1, x, y, side0, side1, side2 ) )
		return false;
	return true;
}

static bool PointOutsideTriSides( const float *v, int x, int y, const triSide_t *side0, const triSide_t *side1, const triSide_t *side2 )
{
	if ( PointBehindSide( side0, v, x, y ) )
		return true;
	if ( PointBehindSide( side1, v, x, y ) )
		return true;
	if ( PointBehindSide( side2, v, x, y ) )
		return false;
	return true;
}

static bool PointBehindSide( const triSide_t *side, const float *v, int x, int y )
{
	double dist = SignedDistanceFromSide( side, v, x, y );
	if ( dist < 0 )
		return true;
	return false;
}

static bool PointPairsCoincident2D( const winding_t *w, int x, int y, int i0, int i1, int j0, int j1 )
{
	if ( w->pts[i0][x] != w->pts[j1][x] || w->pts[i0][y] != w->pts[j1][y] )
		return false;
	if ( w->pts[i1][x] != w->pts[j0][x] || w->pts[i1][y] != w->pts[j0][y] )
		return false;
	return true;
}

static void EmitTriSurfEar( triangulationWork_t *work, unsigned int ear )
{
	unsigned int j = (ear + 1) % work->ptCount;
	unsigned int prev = (ear + work->ptCount - 1) % work->ptCount;
	work->emitTri( work->w, work->wOrig, work->props, work->indices[prev], work->indices[ear], work->indices[j], work->visGroupIndex );
	RemoveTriSurfVert( work, ear );
	if ( ear != work->ptCount )
	{
		j--;
		if ( !ear )
			prev--;
	}
	unsigned int beforePrev = (prev + work->ptCount - 1) % work->ptCount;
	unsigned int afterNext = (j + 1) % work->ptCount;
	if ( Vec3Compare( work->w->pts[work->indices[prev]], work->w->pts[work->indices[afterNext]] ) || Vec3Compare( work->w->pts[work->indices[beforePrev]], work->w->pts[work->indices[j]] ) )
		RemoveDegenerateWorkTris( work );
}

static void RemoveTriSurfVert( triangulationWork_t *work, unsigned int vertIndex )
{
	work->ptCount--;
	if ( vertIndex != work->ptCount )
		memmove( work->indices + vertIndex, work->indices + vertIndex + 1, (work->ptCount - vertIndex) * sizeof( work->indices[0] ) );
}
