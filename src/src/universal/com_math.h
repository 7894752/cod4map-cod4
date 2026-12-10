/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#line 8
#ifndef COM_MATH_H
#define COM_MATH_H

#include "q_shared.h"
#include "assertive.h"

__inline int IS_NAN( float x )
{
	union
	{
		float fValue;
		int iValue;
	} u;

	u.fValue = x;
	return (u.iValue & 0x7f800000) == 0x7f800000;
}

__inline float I_fsel( float comparand, float valGE, float valLT )
{
	return comparand >= 0 ? valGE : valLT;
}

__inline float I_fabs( float val )
{
	return (float)fabs( val );
}

__inline float I_sqrt( float val )
{
	return (float)sqrt( val );
}

inline float CosOfSumOfArcCos( float cos0, float cos1 )
{
	float sin0Sq = 1.0f - cos0 * cos0;
	float sin1Sq = 1.0f - cos1 * cos1;
	return cos0 * cos1 - I_sqrt( sin0Sq * sin1Sq );
}

__inline float I_fsign( float val )
{
	return I_fsel( val, 1.0f, -1.0f );
}

__inline float I_fmin( float x, float y )
{
	return I_fsel( y - x, x, y );
}

__inline float I_fmax( float x, float y )
{
	return I_fsel( x - y, x, y );
}

__inline float I_fclamp( float val, float min, float max )
{
	return I_fsel( min - val, min, I_fsel( val - max, max, val ) );
}

__inline void FastSinCos( float radians, float *sinOut, float *cosOut ) {
	__asm {
		push eax
		push ecx
		fld radians
		fsincos
		mov ecx, cosOut
		mov eax, sinOut
		fstp dword ptr [ecx]
		fstp dword ptr [eax]
		pop ecx
		pop eax
	}
}

__inline void FastSinCosDouble( double radians, double *sinOut, double *cosOut ) {
	__asm {
		push eax
		push ecx
		fld radians
		fsincos
		mov ecx, cosOut
		mov eax, sinOut
		fstp qword ptr [ecx]
		fstp qword ptr [eax]
		pop ecx
		pop eax
	}
}

inline int FloatAsInt( const float *f )
{
	return *(const int *)f;
}

inline float IntAsFloat( int i )
{
	return *(float *)&i;
}

#include "com_vector.h"

#define assertVec4NotNaN( v ) assert( !IS_NAN((v)[0]) && !IS_NAN((v)[1]) && !IS_NAN((v)[2]) && !IS_NAN((v)[3]) )
#define assertVec3NotNaN( v ) assert( !IS_NAN((v)[0]) && !IS_NAN((v)[1]) && !IS_NAN((v)[2]) )

typedef struct cplane_s
{
	vec3_t normal;
	float dist;
	byte type;
	byte signbits;
	byte pad[2];
} cplane_t;

extern const vec2_t vec2_origin;
extern const vec3_t vec3_origin;
extern const vec4_t vec4_origin;
extern const float identityMatrix44[4][4];

int VecNCompareCustomEpsilon( const float *v0, const float *v1, float epsilon, int coordCount );
float Vec3DistanceSq( const vec3_t p1, const vec3_t p2 );
float Vec3DistanceSqToSegment( const vec3_t point, const vec3_t start, const vec3_t dir, float length );
void Vec3Cross( const vec3_t v1, const vec3_t v2, vec3_t cross );
int Vec3MajorAxis( const vec3_t dir );
void Vec3ProjectionCoords( const vec3_t dir, int *xCoord, int *yCoord );
vec_t Vec3Normalize( vec3_t v );
float Vec2Normalize( float v[2] );
float Vec4Normalize( vec4_t v );
float Vec3NormalizeTo( const vec3_t v, vec3_t out );
void MakeNormalVectors( const vec3_t forward, vec3_t right, vec3_t up );
void AngleVectors( const vec3_t angles, vec3_t forward, vec3_t right, vec3_t up );
void PerpendicularVector( const vec3_t src, vec3_t dst );
void ProjectPointOntoVector( const vec3_t point, const vec3_t start, const vec3_t end, vec3_t vProj );
float PointToLineDistSq( const vec3_t point, const vec3_t start, const vec3_t end );
float PointToLineDistSq2D( const vec2_t point, const vec2_t start, const vec2_t end );
float PointToLineDistSqUsingDir( const vec3_t pt, const vec3_t start, const vec3_t dir );
void PointOnLineClosestToPoint( const vec3_t pt, const vec3_t start, const vec3_t dir, vec3_t result );
float PointToBoxDistSq( const vec3_t point, const vec3_t mins, const vec3_t maxs );
void ClosestApproachOfTwoLines( const vec3_t p1, const vec3_t dir1, const vec3_t p2, const vec3_t dir2, float *s, float *t );
void MatrixIdentity33( float out[3][3] );
void MatrixIdentity44( float out[4][4] );
void MatrixSet44( float out[4][4], const vec3_t origin, const vec3_t axis[3], float scale );
void MatrixMultiply( float in1[3][3], float in2[3][3], float out[3][3] );
void MatrixMultiplyEquals( const float left[3][3], float inout[3][3] );
void MatrixMultiply34( const float in1[3][4], const float in2[3][4], float out[3][4] );
void MatrixMultiply43( const float in1[4][3], const float in2[4][3], float out[4][3] );
void MatrixMultiply44( const float in1[4][4], const float in2[4][4], float out[4][4] );
void MatrixTranspose( const float in[3][3], float out[3][3] );
void MatrixTranspose44( const float in[4][4], float out[4][4] );
void MatrixInverse( const float in[3][3], float out[3][3] );
void MatrixInverse44( const float *mat, float *dst );
void MatrixInverseOrthogonal43( const float in[4][3], float out[4][3] );
void MatrixTransformVector( const vec3_t in1, const float in2[3][3], vec3_t out );
void MatrixTransformVector44( const vec4_t vec, const float mat[4][4], vec4_t out );
void FinitePerspectiveMatrix( float mtx[4][4], float tanHalfFovX, float tanHalfFovY, float zNear, float zFar );
void InfinitePerspectiveMatrix( float mtx[4][4], float tanHalfFovX, float tanHalfFovY, float zNear );
void OrthographicMatrix( float mtx[4][4], float width, float height, float depth );
void MatrixForViewer( float mtx[4][4], const vec3_t origin, const vec3_t axis[3] );
void YawVectors2D( const float yaw, vec2_t forward, vec2_t right );
void ClearBounds( vec3_t mins, vec3_t maxs );
bool IsClearedBounds( const vec3_t mins, const vec3_t maxs );
void ClearBounds2D( vec2_t mins, vec2_t maxs );
void AddPointToBounds( const vec3_t v, vec3_t mins, vec3_t maxs );
void AddPointToBounds2D( const vec2_t v, vec2_t mins, vec2_t maxs );
int PointInBounds( const vec3_t v, const vec3_t mins, const vec3_t maxs );
int PointInBounds2D( const vec2_t v, const vec2_t mins, const vec2_t maxs );
int BoundsOverlap( const vec3_t mins0, const vec3_t maxs0, const vec3_t mins1, const vec3_t maxs1 );
int BoundsOverlap2D( const vec2_t mins0, const vec2_t maxs0, const vec2_t mins1, const vec2_t maxs1 );
int BoundsOverlapEpsilon( const vec3_t mins0, const vec3_t maxs0, const vec3_t mins1, const vec3_t maxs1, float epsilon );
int BoundsOverlapEpsilon2D( const vec2_t mins0, const vec2_t maxs0, const vec2_t mins1, const vec2_t maxs1, float epsilon );
void ExpandBounds( const vec3_t addedmins, const vec3_t addedmaxs, vec3_t mins, vec3_t maxs );
void ExpandBounds2D( const vec2_t mins, const vec2_t maxs, vec2_t outMins, vec2_t outMaxs );
void GetRotatedBounds( const vec3_t bounds[2], const vec3_t origin, const vec3_t axis[3], vec3_t outBounds[2] );
void ExpandRotatedBounds( const vec3_t bounds[2], const vec3_t origin, const vec3_t axis[3], vec3_t outBounds[2] );
void AxisCopy( vec3_t in[3], vec3_t out[3] );
void AxisTranspose( const vec3_t in[3], vec3_t out[3] );
void AxisTransformVector( const vec3_t axis[3], float x, float y, float z, vec3_t out );
void AnglesToAxis( const vec3_t angles, vec3_t axis[3] );
void NearestPitchAndYawOnPlane( const vec3_t angles, const vec3_t normal, vec3_t result );
void AnglesToQuat( const vec3_t angles, vec4_t quat );
void YawToAxis( float yaw, vec3_t axis[3] );
void AxisToAngles( const vec3_t axis[3], vec3_t angles );
void AxisToSignedAngles( const vec3_t axis[3], vec3_t angles );
int IntersectPlanes( const float *plane[3], vec3_t xyz );
void SnapPointToIntersectingPlanes( const float *planes[3], vec3_t xyz, float snapGrid, float snapEpsilon );
void SnapPointToPlanes( const float (*planes)[4], int planeCount, vec3_t xyz, float snapGrid, float snapEpsilon );
int ProjectedWindingSegmentFractionToEdge( const vec3_t verts[], int vertCount, int x, int y, const vec3_t point, const vec3_t centroid, float *fracToEdge );
int ProjectedWindingContainsCoplanarPoint( const vec3_t verts[], int vertCount, int x, int y, const vec3_t point );
int ProjectedWindingContainsCoplanarPointEpsilon( const vec3_t verts[], int vertCount, int x, int y, const vec3_t point, float epsilon );
int PlaneFromPoints( vec4_t plane, const vec3_t v0, const vec3_t v1, const vec3_t v2 );
void SetPlaneSignbits( struct cplane_s *out );
int BoxOnPlaneSide( const vec3_t emins, const vec3_t emaxs, const struct cplane_s *p );
vec_t Q_rint( vec_t in );
void SinCosDeg( float angle, float *s, float *c );
float FudgeFloat( float f, int lsbError, int lsbCount );
float SnapFloat( float f, float granularity, float epsilon );

bool CullBoxFromCone( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, const vec3_t boxCenter, const vec3_t boxHalfSize );
bool CullBoxFromConicSectionOfSphere( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, float radius, const vec3_t boxCenter, const vec3_t boxHalfSize );
bool CullSphereFromCone( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, const vec3_t sphereCenter, float radius );
bool CullBoxFromSphere( const vec3_t sphereOrg, float radius, const vec3_t boxCenter, const vec3_t boxHalfSize );
float DistanceFromConeToPoint( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, const vec3_t point );

float DistanceFromConicSectionOfSphereToPoint( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, float radius, const vec3_t point );
void ClosestPointOnConicSectionOfSphereToPoint( const vec3_t coneOrg, const vec3_t coneDir, float cosHalfFov, float radius, const vec3_t point, vec3_t closestPoint );

float AngleNormalize360( const float angle );

float RadiusFromBoundsSq( const vec3_t mins, const vec3_t maxs );
float RadiusFromBounds2DSq( const vec2_t mins, const vec2_t maxs );

#line 1 "c:\\trees\\cod3-pc\\cod3-modtools\\cod3src\\src\\universal\\com_math.h"
__inline void MatrixTransformVector( const vec3_t in1, const float in2[3][3], vec3_t out )
{
#line 716
	assert( in1 != out );
	out[0] = in1[0] * in2[0][0] + in1[1] * in2[1][0] + in1[2] * in2[2][0];
	out[1] = in1[0] * in2[0][1] + in1[1] * in2[1][1] + in1[2] * in2[2][1];
	out[2] = in1[0] * in2[0][2] + in1[1] * in2[1][2] + in1[2] * in2[2][2];
}

__inline float AngleNormalize180( float angle )
{
	float normalized;

	normalized = angle * (1.0f / 360.0f);
	return (normalized - floor( normalized + 0.5f )) * 360.0f;
}

__inline float AngleSubtract( float a1, float a2 )
{
	return AngleNormalize180( a1 - a2 );
}

#line 1 "c:\\trees\\cod3-pc\\cod3-modtools\\cod3src\\src\\universal\\com_math.h"
void UnitQuatToAxis( const vec4_t quat, vec3_t axis[3] );
void UnitQuatToForward( const vec4_t quat, vec3_t forward );
void QuatSlerp( const vec4_t from, const vec4_t to, float frac, vec4_t result );

__inline void QuatMultiply( const vec4_t in1, const vec4_t in2, vec4_t out ) {
#line 732
	assert( in1 != out );
	assert( in2 != out );
	out[0] = in1[0] * in2[3] + in1[3] * in2[0] + in1[2] * in2[1] - in1[1] * in2[2];
	out[1] = in1[1] * in2[3] - in1[2] * in2[0] + in1[3] * in2[1] + in1[0] * in2[2];
	out[2] = in1[2] * in2[3] + in1[1] * in2[0] - in1[0] * in2[1] + in1[3] * in2[2];
	out[3] = in1[3] * in2[3] - in1[0] * in2[0] - in1[1] * in2[1] - in1[2] * in2[2];
}

float BoundsVolume( const vec3_t mins, const vec3_t maxs );
void AxisTransformVec3( const vec3_t axes[3], const vec3_t vec, vec3_t out );
void Vec3Basis_LeftHanded( const vec3_t forward, vec3_t right, vec3_t up );
void Vec3Basis_RightHanded( const vec3_t forward, vec3_t left, vec3_t up );
void UnitQuatToAngles( const vec4_t quat, vec3_t angles );
void QuatLerp( const vec4_t qa, const vec4_t qb, float frac, vec4_t out );

void AxisToQuat( const vec3_t mat[3], vec4_t out );

/*
=============
I_max
=============
*/
__inline int I_max( int x, int y )
{
	return x >= y ? x : y;
}

/*
=============
I_min
=============
*/
__inline int I_min( int x, int y )
{
	return y >= x ? x : y;
}

/*
=============
WindingContainsCoplanarPointEpsilon
=============
*/
__inline int WindingContainsCoplanarPointEpsilon( const vec3_t *points, int pointCount, const vec3_t normal, const vec3_t point, float epsilon )
{
	int x, y;

	Vec3ProjectionCoords( normal, &x, &y );
	return ProjectedWindingContainsCoplanarPointEpsilon( points, pointCount, x, y, point, epsilon );
}

#include "../../common/q_round.h"

__inline unsigned char ByteFromFloatColor( float from )
{
	return I_max( 0, I_min( 255, FastRound( from * 255.0 ) ) );
}

__inline void Byte4PackVertexColor( const vec4_t from, unsigned char to[4] )
{
	to[2] = ByteFromFloatColor( from[0] );
	to[1] = ByteFromFloatColor( from[1] );
	to[0] = ByteFromFloatColor( from[2] );
	to[3] = ByteFromFloatColor( from[3] );
}

#endif
