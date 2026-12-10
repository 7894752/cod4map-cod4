/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "../common/cmdlib.h"
#include "../common/mathlib.h"
#include "../common/q_shared.h"
#include "../src/universal/com_math.h"
#include "../src/universal/com_vector.h"
#include "../src/universal/assertive.h"
#include "qbsp.h"
#include "materials.h"
#include "tris.h"
#include <new>

enum
{
	CASTS_SUN_SHADOW_DENIED = 1,
	CASTS_SUN_SHADOW_CONFIRMED = 3
};

#define MATERIAL_CASTS_SHADOW 2
#define SUN_SHADOW_TRACE_LENGTH 16384.0f

bool GridTreeLineOfSight( const vec3_t start, const vec3_t end, void *context, bool (*callback)( const triSurf_t *surf, const vec3_t start, const vec3_t end, void *context ) );

void SetTriSurfSunShadow( triSurf_t *surf, byte castsSunShadow );
static void SetSubmodelSunShadowCasters( void );
static void FindSurfaceSunShadowCasters( mapDrawSurface_t *ds, const vec3_t sunDirection );
static bool SunShadowTracePoint( const vec3_t xyz, const vec3_t normal );
static bool SunShadowTraceSurface( const triSurf_t *surf, const vec3_t start, const vec3_t end, void *context );
static bool TriangleMayCastSunShadow( const vec3_t xyz0, const vec3_t xyz1, const vec3_t xyz2, const vec3_t sunDirection );

#line 1 ".\\tris_sunshadow.cpp"
/*
=============
ConfirmTriSurfSunShadow
=============
*/
void ConfirmTriSurfSunShadow( triSurf_t *surf )
{
	SetTriSurfSunShadow( surf, CASTS_SUN_SHADOW_CONFIRMED );
}

/*
=============
SetTriSurfSunShadow
=============
*/
void SetTriSurfSunShadow( triSurf_t *surf, byte castsSunShadow )
{
	triSurfProps_t *props;
	triPropsLink_t *link;

	props = surf->props;
	if ( props->coalesceChain )
	{
#line 42
		assert( props->ds == props->coalesceChain->props->ds );
		for ( link = props->coalesceChain; link; link = link->next )
			link->props->ds->shadowFlags = castsSunShadow;
	}
	else
		props->ds->shadowFlags = castsSunShadow;
}

/*
=============
CastsSunShadow
=============
*/
bool CastsSunShadow( byte castsSunShadow )
{
#line 118
	assertWithInt( castsSunShadow == CASTS_SUN_SHADOW_CONFIRMED || castsSunShadow == CASTS_SUN_SHADOW_DENIED, castsSunShadow );
	return castsSunShadow == CASTS_SUN_SHADOW_CONFIRMED;
}

/*
=============
FindSunShadowCasters
=============
*/
void FindSunShadowCasters( void )
{
	vec3_t sunAngles;
	vec3_t sunDirection;
	mapDrawSurface_t *ds;
	int drawSurfIndex;

	if ( entity_num )
		SetSubmodelSunShadowCasters();
	else
	{
		GetVectorForKey( &entities[0], "sundirection", sunAngles );
		AngleVectors( sunAngles, sunDirection, NULL, NULL );
		for ( drawSurfIndex = 0; drawSurfIndex < numMapDrawSurfs; drawSurfIndex++ )
		{
			ds = &mapDrawSurfs[drawSurfIndex];
			if ( ds->triangleSoup )
				FindSurfaceSunShadowCasters( ds, sunDirection );
			else
				ds->shadowFlags = CASTS_SUN_SHADOW_CONFIRMED;
		}
	}
}

/*
=============
SetSubmodelSunShadowCasters
=============
*/
static void SetSubmodelSunShadowCasters( void )
{
	int drawSurfIndex;

	for ( drawSurfIndex = entities[entity_num].firstDrawSurf; drawSurfIndex < numMapDrawSurfs; drawSurfIndex++ )
		mapDrawSurfs[drawSurfIndex].shadowFlags = CASTS_SUN_SHADOW_CONFIRMED;
}

/*
=============
FindSurfaceSunShadowCasters
=============
*/
static void FindSurfaceSunShadowCasters( mapDrawSurface_t *ds, const vec3_t sunDirection )
{
	const drawVert_t *pos0;
	const drawVert_t *pos1;
	const drawVert_t *pos2;
	int cornerIndex;
	int triIdx;

	ds->shadowFlags = CASTS_SUN_SHADOW_CONFIRMED;
	for ( cornerIndex = 0; cornerIndex < ds->vertCount; cornerIndex++ )
	{
		if ( ds->verts[cornerIndex].normal[2] < 0.5f )
			return;
	}
	for ( triIdx = 0; triIdx < ds->u.triSoup.indexCount; triIdx += 3 )
	{
		pos0 = &ds->verts[ds->u.triSoup.indexes[triIdx]];
		pos1 = &ds->verts[ds->u.triSoup.indexes[triIdx + 1]];
		pos2 = &ds->verts[ds->u.triSoup.indexes[triIdx + 2]];
		if ( TriangleMayCastSunShadow( pos0->xyz, pos1->xyz, pos2->xyz, sunDirection ) )
			return;
	}
	for ( cornerIndex = 0; cornerIndex < ds->vertCount; cornerIndex++ )
	{
		if ( !SunShadowTracePoint( ds->verts[cornerIndex].xyz, ds->verts[cornerIndex].normal ) )
			return;
	}
	ds->shadowFlags = CASTS_SUN_SHADOW_DENIED;
}

/*
=============
SunShadowTracePoint
=============
*/
static bool SunShadowTracePoint( const vec3_t xyz, const vec3_t normal )
{
	vec3_t end;
	vec3_t start;

	Vec2Mad( xyz, 0.5f, normal, start );
	start[2] = xyz[2] - 0.5f;
	Vec3Copy( start, end );
	end[2] -= SUN_SHADOW_TRACE_LENGTH;
	return GridTreeLineOfSight( start, end, NULL, SunShadowTraceSurface );
}

/*
=============
SunShadowTraceSurface
=============
*/
static bool SunShadowTraceSurface( const triSurf_t *surf, const vec3_t start, const vec3_t end, void *context )
{
	vec3_t point;
	float dist0;
	float fraction;
	const float *plane;
	float endDist;

	if ( !(surf->props->ds->mtlTex->info.gameFlags & MATERIAL_CASTS_SHADOW) )
		return true;
	plane = surf->props->plane;
	dist0 = Vec3Dot( start, plane ) - plane[3];
	endDist = Vec3Dot( end, plane ) - plane[3];
	if ( dist0 * endDist >= 0 )
		return true;
	fraction = dist0 / (dist0 - endDist);
	Vec3Lerp( start, end, fraction, point );
	if ( !WindingContainsCoplanarPointEpsilon( surf->w->pts, surf->w->ptCount, plane, point, 0.01f ) )
		return true;
	return false;
}

/*
=============
TriangleMayCastSunShadow
=============
*/
static bool TriangleMayCastSunShadow( const vec3_t xyz0, const vec3_t xyz1, const vec3_t xyz2, const vec3_t sunDirection )
{
	vec4_t plane;
	float dot;

	if ( !PlaneFromPoints( plane, xyz0, xyz1, xyz2 ) )
		return false;
	dot = Vec3Dot( plane, sunDirection );
	if ( dot > 0.01f )
		return false;
	return true;
}
