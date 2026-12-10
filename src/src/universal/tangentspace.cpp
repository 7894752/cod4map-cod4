/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#include "com_math.h"
#include "../../common/mathlib.h"
#include "assertive.h"
#include "tangentspace.h"

#include <math.h>

static float *TangentSpace_Vertex( float *base, int stride, int index );
void TangentSpace_TriangleTangents( const float *xyz0, const float *xyz1, const float *xyz2, const float *st0, const float *st1, const float *st2, vec3_t tangent, vec3_t binormal );
static void TangentSpace_CalcTriangleTangents( const TangentSpaceSources *sources, int i0, int i1, int i2, vec3_t tangent, vec3_t binormal );
static void TangentSpace_AddWeighted( float weight, const vec3_t dir, float *base, int stride, int index );
static float TangentSpace_AngleBetween( const vec3_t a, const vec3_t b );
static void TangentSpace_CornerAngles( const TangentSpaceSources *sources, int i0, int i1, int i2, vec3_t angles );
void CalculateTangentSpace( const TangentSpaceSources *sources, int vertCount, const unsigned short *indices, int indexCount );

static float *TangentSpace_Vertex( float *base, int stride, int index )
{
	return (float *)( (char *)base + index * stride );
}

void TangentSpace_TriangleTangents( const float *xyz0, const float *xyz1, const float *xyz2, const float *st0,
	const float *st1, const float *st2, vec3_t tangent, vec3_t binormal )
{
	float dx, dt1, ds2, dv2;
	float dx1, dx2, dy, y2, dzA, dz2;

	dx = st1[0] - st0[0];
	ds2 = st2[0] - st0[0];
	dt1 = st1[1] - st0[1];
	dv2 = st2[1] - st0[1];
	if ( dx * dv2 < ds2 * dt1 )
	{
		dx1 = xyz1[0] - xyz0[0];
		dx2 = xyz2[0] - xyz0[0];
		tangent[0] = dx2 * dt1 - dx1 * dv2;
		binormal[0] = dx1 * ds2 - dx2 * dx;
		dy = xyz1[1] - xyz0[1];
		y2 = xyz2[1] - xyz0[1];
		tangent[1] = y2 * dt1 - dy * dv2;
		binormal[1] = dy * ds2 - y2 * dx;
		dzA = xyz1[2] - xyz0[2];
		dz2 = xyz2[2] - xyz0[2];
		tangent[2] = dt1 * dz2 - dv2 * dzA;
		binormal[2] = ds2 * dzA - dx * dz2;
	}
	else
	{
		dx1 = xyz1[0] - xyz0[0];
		dx2 = xyz2[0] - xyz0[0];
		tangent[0] = dx1 * dv2 - dx2 * dt1;
		binormal[0] = dx2 * dx - dx1 * ds2;
		dy = xyz1[1] - xyz0[1];
		y2 = xyz2[1] - xyz0[1];
		tangent[1] = dy * dv2 - y2 * dt1;
		binormal[1] = y2 * dx - dy * ds2;
		dzA = xyz1[2] - xyz0[2];
		dz2 = xyz2[2] - xyz0[2];
		tangent[2] = dv2 * dzA - dt1 * dz2;
		binormal[2] = dx * dz2 - ds2 * dzA;
	}
	Vec3Normalize( tangent );
	Vec3Normalize( binormal );
}

static void TangentSpace_AddWeighted( float weight, const vec3_t dir, float *base, int stride, int index )
{
	float *v;

	v = TangentSpace_Vertex( base, stride, index );
	Vec3Mad( v, weight, dir, v );
}

static void TangentSpace_CalcTriangleTangents( const TangentSpaceSources *sources, int i0, int i1, int i2, vec3_t tangent,
	vec3_t binormal )
{
	const float *st0;
	const float *st1;
	const float *st2;
	const float *xyz0;
	const float *xyz1;
	const float *xyz2;

	st0 = TangentSpace_Vertex( sources->st, sources->stStride, i0 );
	st1 = TangentSpace_Vertex( sources->st, sources->stStride, i1 );
	st2 = TangentSpace_Vertex( sources->st, sources->stStride, i2 );
	xyz0 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i0 );
	xyz1 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i1 );
	xyz2 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i2 );
	TangentSpace_TriangleTangents( xyz0, xyz1, xyz2, st0, st1, st2, tangent, binormal );
}

static float TangentSpace_AngleBetween( const vec3_t a, const vec3_t b )
{
	float cosine;

	cosine = Vec3Dot( a, b );
	if ( cosine <= -1.0f )
		return -M_PI;
	if ( cosine >= 1.0f )
		return M_PI;
	return acos( cosine );
}

static void TangentSpace_CornerAngles( const TangentSpaceSources *sources, int i0, int i1, int i2, vec3_t angles )
{
	vec3_t edgeOne, edge1, edgeC;
	const float *xyz0;
	const float *xyz1;
	const float *xyz2;

	xyz0 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i0 );
	xyz1 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i1 );
	xyz2 = TangentSpace_Vertex( sources->xyz, sources->xyzStride, i2 );
	Vec3Sub( xyz0, xyz1, edgeC );
	Vec3Sub( xyz1, xyz2, edgeOne );
	Vec3Sub( xyz2, xyz0, edge1 );
	Vec3Normalize( edgeC );
	Vec3Normalize( edgeOne );
	Vec3Normalize( edge1 );
	angles[0] = TangentSpace_AngleBetween( edge1, edgeC );
	angles[1] = TangentSpace_AngleBetween( edgeC, edgeOne );
	angles[2] = TangentSpace_AngleBetween( edgeOne, edge1 );
}

void CalculateTangentSpace( const TangentSpaceSources *sources, int vertCount, const unsigned short *indices,
	int indexCount )
{
	int axisIndex;
	int cornerIndex;
	vec3_t tanDir;
	vec3_t binormalTmp;
	vec3_t faceAngles;
	float span[MAX_TANGENT_SPACE_VERTS];
	float *tangent;
	float *vertBinormalCur;
	const float *normal;

#line 161
	assert( sources );
	assert( indices );
	assert( vertCount <= MAX_TANGENT_SPACE_VERTS );

	for ( axisIndex = 0; axisIndex < vertCount; axisIndex++ )
	{
		Vec3Clear( TangentSpace_Vertex( sources->tangent, sources->tangentStride, axisIndex ) );
		Vec3Clear( TangentSpace_Vertex( sources->binormal, sources->binormalStride, axisIndex ) );
	}
	memset( span, 0, vertCount * sizeof( span[0] ) );

	for ( cornerIndex = 0; cornerIndex < indexCount; cornerIndex += 3 )
	{
		int i0 = indices[cornerIndex + 0];
		int i1 = indices[cornerIndex + 1];
		int i2 = indices[cornerIndex + 2];
#line 180
		assert( i0 >= 0 && i0 < vertCount );
		assert( i1 >= 0 && i1 < vertCount );
		assert( i2 >= 0 && i2 < vertCount );
		TangentSpace_CalcTriangleTangents( sources, i0, i1, i2, tanDir, binormalTmp );
		TangentSpace_CornerAngles( sources, i0, i1, i2, faceAngles );
		TangentSpace_AddWeighted( faceAngles[0], tanDir, sources->tangent, sources->tangentStride, i0 );
		TangentSpace_AddWeighted( faceAngles[1], tanDir, sources->tangent, sources->tangentStride, i1 );
		TangentSpace_AddWeighted( faceAngles[2], tanDir, sources->tangent, sources->tangentStride, i2 );
		TangentSpace_AddWeighted( faceAngles[0], binormalTmp, sources->binormal, sources->binormalStride, i0 );
		TangentSpace_AddWeighted( faceAngles[1], binormalTmp, sources->binormal, sources->binormalStride, i1 );
		TangentSpace_AddWeighted( faceAngles[2], binormalTmp, sources->binormal, sources->binormalStride, i2 );
	}

	tangent = sources->tangent;
	vertBinormalCur = sources->binormal;
	normal = sources->normal;
	for ( axisIndex = 0; axisIndex < vertCount; axisIndex++ )
	{
		Vec3Mad( tangent, -Vec3Dot( tangent, normal ), normal, tangent );
		if ( Vec3Normalize( tangent ) < 0.001f )
		{
			Vec3Cross( vertBinormalCur, normal, tangent );
			if ( Vec3Normalize( tangent ) < 0.001f )
				PerpendicularVector( normal, tangent );
		}
		Vec3Cross( normal, tangent, binormalTmp );
		if ( Vec3Dot( binormalTmp, vertBinormalCur ) < 0 )
			Vec3Negate( binormalTmp, vertBinormalCur );
		else
			Vec3Copy( binormalTmp, vertBinormalCur );
		tangent = (float *)( (char *)tangent + sources->tangentStride );
		vertBinormalCur = (float *)( (char *)vertBinormalCur + sources->binormalStride );
		normal = (const float *)( (const char *)normal + sources->normalStride );
	}
}
