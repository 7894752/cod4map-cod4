/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "../common/cmdlib.h"
#include "../common/mathlib.h"
#include "../src/universal/com_math.h"
#include "qbsp.h"
#include "../common/q_shared.h"
#include "../src/universal/assertive.h"
#include "../common/q_round.h"

// Remove triangle-surface t-junctions by collecting points on edge lines
// in distance order and inserting points that lie strictly inside each edge.
// Lines are indexed by direction or by a per-axis grid for axial edges.

#define	MAX_TJUNC_POINTS				0x40000
#define	MAX_EDGE_LINES					0x10000
#define	TJUNC_GRID_SIZE					128
#define	TJUNC_DIR_SIZE					8

enum
{
	TJUNC_POINT_FORWARD		= 1,
	TJUNC_POINT_BACKWARD	= 2,
	TJUNC_POINT_DEGENERATE	= 4
};

#include "tris.h"

struct TJuncPoint
{
	float				dist;
	vec3_t				xyz;
	int					flags;
	TJuncPoint			*prev;
	TJuncPoint			*next;
};

struct TJuncLine
{
	vec4_t				planes[2];
	vec3_t				dir;
	vec3_t				origin;
	float				epsilonSq;
	TJuncLine			*gridNext;
	TJuncLine			*dirNext;
	TJuncPoint			points;
};

struct TJuncMemory
{
	TJuncLine lines[MAX_EDGE_LINES];
	TJuncLine *grid[3][TJUNC_GRID_SIZE][TJUNC_GRID_SIZE];
	TJuncPoint points[MAX_TJUNC_POINTS];
	TJuncLine *dirLines[3][TJUNC_DIR_SIZE][TJUNC_DIR_SIZE];
};
struct TJuncGlobals
{
	TJuncMemory *mem;
	bool useGrid;
	int lineCount;
	int ptCount;
	vec3_t mins;
	vec3_t maxs;
	float epsilonSq;
	float dirSearchLengthSq;
};
static TJuncGlobals tjuncGlob;
static void ClearTJuncHash( void );
void ResetTJunc( void );
static void ClearTJuncPoints( void );
static void MergeTJuncPoint( const vec3_t xyz, int flags, const TJuncLine *line, TJuncPoint *point );
static void AddTJuncPoint( const vec3_t xyz, float dist, int flags, TJuncLine *line );
static void AddTJuncLinePoints( const vec3_t start, const vec3_t end, TJuncLine *line, float epsilonSq );
static TJuncLine **TJuncGridCell( const vec3_t xyz, int axis );
static void TJuncDirCoords( const vec3_t dir, int *face, int *s, int *t );
static void AddTJuncLine( const vec3_t start, const vec3_t end, int gridAxis, float epsilonSq );
static float FindTJuncLineInDirCell( const vec3_t start, const vec3_t end, int face, int s, int t, float bestDistSq, TJuncLine **bestLine );
static TJuncLine *FindTJuncLineByDir( const vec3_t start, const vec3_t end, const vec3_t dir, float bestDistSq );
static TJuncLine *FindTJuncLineBruteForce( const vec3_t start, const vec3_t end, float bestDistSq );
static TJuncLine *FindTJuncLineNoGrid( const vec3_t start, const vec3_t end, const vec3_t dir, float bestDistSq );
static TJuncLine *FindTJuncLineInGrid( const vec3_t start, const vec3_t end, int gridAxis, float bestDistSq );
static TJuncLine *FindTJuncLine( const vec3_t start, const vec3_t end, int gridAxis, float *epsilonSq );
static int TJuncEdgeGridAxis( const vec3_t start, const vec3_t end );
static void AddTriSurfsTJuncEdges( triSurf_t **surfs, int surfCount );
void FixTriSurfTJunctions( triSurf_t *surf );
static void RemoveTriSurfDuplicatePoints( triSurf_t *surf );
static void FixTJunctionsInBounds_r( const vec3_t mins, const vec3_t maxs, void (*callback)( triSurf_t *surf ) );
static void AddWindingTJuncEdges( const winding_t *w );
static void RemoveWindingDuplicatePoints( winding_t *w );

#line 1 ".\\tris_tjunc.cpp"
/*
=============
InitTJunc
=============
*/

void InitTJunc( void )
{
#line 93
	assert( tjuncGlob.mem == NULL );
	tjuncGlob.mem = (TJuncMemory *)malloc( sizeof( *tjuncGlob.mem ) );
	if ( !tjuncGlob.mem )
		Error( "Out of memory" );
	memset( tjuncGlob.mem, 0, sizeof( *tjuncGlob.mem ) );
}

void ShutdownTJunc( void )
{
	free( tjuncGlob.mem );
	tjuncGlob.mem = NULL;
}

void AddTriSurfTJuncEdges( triSurf_t *surf )
{
	AddWindingTJuncEdges( surf->w );
	for ( int holeIndex = 0; holeIndex < surf->holeCount; holeIndex++ )
		AddWindingTJuncEdges( surf->holes[holeIndex] );
}

static void AddTJuncEdge( const vec3_t start, const vec3_t end )
{
	int			axis;
	TJuncLine	*line;
	float		epsilonSq;

	axis = TJuncEdgeGridAxis( start, end );
	line = FindTJuncLine( start, end, axis, &epsilonSq );
	if ( !line )
		AddTJuncLine( start, end, axis, epsilonSq );
	else
		AddTJuncLinePoints( start, end, line, epsilonSq );
}

static void AddTJuncLinePoints( const vec3_t start, const vec3_t end, TJuncLine *line, float epsilonSq )
{
	float	dist[2];
	float	delta;
	int		flags;

	dist[0] = Vec3Dot( start, line->dir );
	dist[1] = Vec3Dot( end, line->dir );
	delta = dist[1] - dist[0];
	if ( delta * delta < epsilonSq )
		flags = TJUNC_POINT_DEGENERATE;
	else if ( delta < 0 )
		flags = TJUNC_POINT_BACKWARD;
	else
		flags = TJUNC_POINT_FORWARD;
	if ( line->epsilonSq > epsilonSq )
		line->epsilonSq = epsilonSq;
	AddTJuncPoint( start, dist[0], flags, line );
	AddTJuncPoint( end, dist[1], flags, line );
}

static void AddTJuncPoint( const vec3_t xyz, float dist, int flags, TJuncLine *line )
{
	TJuncPoint	*point;
	TJuncPoint	*insert;
	float		delta;

	if ( tjuncGlob.ptCount == MAX_TJUNC_POINTS )
		Error( "MAX_TJUNC_POINTS" );
	point = &tjuncGlob.mem->points[tjuncGlob.ptCount];
	point->dist = dist;
	Vec3Copy( xyz, point->xyz );
	point->flags = flags;
	for ( insert = line->points.next; insert != &line->points; insert = insert->next )
	{
		delta = insert->dist - point->dist;
		if ( delta * delta < line->epsilonSq )
		{
			MergeTJuncPoint( xyz, flags, line, insert );
			return;
		}
		if ( point->dist < insert->dist )
			break;
	}
	tjuncGlob.ptCount++;
	point->prev = insert->prev;
	point->next = insert;
	insert->prev->next = point;
	insert->prev = point;
}

static void MergeTJuncPoint( const vec3_t xyz, int flags, const TJuncLine *line, TJuncPoint *point )
{
	vec2_t oldDist, newOffsets;
	point->flags |= flags;
	oldDist[0] = Vec3Dot( point->xyz, line->planes[0] ) - line->planes[0][3];
	oldDist[1] = Vec3Dot( point->xyz, line->planes[1] ) - line->planes[1][3];
	newOffsets[0] = Vec3Dot( xyz, line->planes[0] ) - line->planes[0][3];
	newOffsets[1] = Vec3Dot( xyz, line->planes[1] ) - line->planes[1][3];
	if ( Vec2LengthSq( oldDist ) > Vec2LengthSq( newOffsets ) )
		Vec3Copy( xyz, point->xyz );
}

static void AddTJuncLine( const vec3_t start, const vec3_t end, int gridAxis, float epsilonSq )
{
	TJuncLine	*line;
	vec3_t		delta;
	int			face;
	int			s;
	int			t;
	TJuncLine	**bin;

	if ( tjuncGlob.lineCount == MAX_EDGE_LINES )
		Error( "MAX_EDGE_LINES" );
	line = &tjuncGlob.mem->lines[tjuncGlob.lineCount];
	Vec3Sub( end, start, delta );
	if ( Vec3NormalizeTo( delta, line->dir ) == 0 )
		return;
	Vec3Copy( start, line->origin );
	Vec3Basis_LeftHanded( line->dir, line->planes[0], line->planes[1] );
	line->planes[0][3] = Vec3Dot( start, line->planes[0] );
	line->planes[1][3] = Vec3Dot( start, line->planes[1] );
	line->points.prev = &line->points;
	line->epsilonSq = epsilonSq;
	line->points.next = &line->points;
	TJuncDirCoords( delta, &face, &s, &t );
	s >>= 1;
	t >>= 1;
	line->dirNext = tjuncGlob.mem->dirLines[face][t][s];
	tjuncGlob.mem->dirLines[face][t][s] = line;
	AddTJuncLinePoints( start, end, line, epsilonSq );
	tjuncGlob.lineCount++;
	if ( gridAxis >= 0 )
	{
		bin = TJuncGridCell( start, gridAxis );
		line->gridNext = *bin;
		*bin = line;
	}
}

static TJuncLine **TJuncGridCell( const vec3_t xyz, int axis )
{
	int		axis0;
	int		axis1;
	int		s;
	int		col;

	axis0 = ~axis & 1;
	axis1 = ~axis & 2;
	s = FastFloor( ( xyz[axis0] - tjuncGlob.mins[axis0] ) / ( tjuncGlob.maxs[axis0] - tjuncGlob.mins[axis0] + 1.0f ) * TJUNC_GRID_SIZE );
	if ( s < 0 )
		s = 0;
	else if ( s > TJUNC_GRID_SIZE - 1 )
		s = TJUNC_GRID_SIZE - 1;
	col = FastFloor( ( xyz[axis1] - tjuncGlob.mins[axis1] ) / ( tjuncGlob.maxs[axis1] - tjuncGlob.mins[axis1] + 1.0f ) * TJUNC_GRID_SIZE );
	if ( col < 0 )
		col = 0;
	else if ( col > TJUNC_GRID_SIZE - 1 )
		col = TJUNC_GRID_SIZE - 1;
	return &tjuncGlob.mem->grid[axis][col][s];
}

static void TJuncDirCoords( const vec3_t dir, int *face, int *s, int *t )
{
	int		axis;

	axis = Vec3MajorAxis( dir );
	*s = FastFloor( ( dir[~axis & 1] / dir[axis] + 1.0f ) * 7.99999f );
	*t = FastFloor( ( dir[~axis & 2] / dir[axis] + 1.0f ) * 7.99999f );
	*face = axis;
}

static float TJuncLineDistSq( const TJuncLine *line, const vec3_t start, const vec3_t end, float maxDistSq )
{
	float distSq[4];
	float dist;
	float maxDist;
	unsigned int distIndex;

	dist = Vec3Dot( start, line->planes[0] ) - line->planes[0][3];
	distSq[0] = dist * dist;
	if ( distSq[0] > maxDistSq )
		return distSq[0];
	dist = Vec3Dot( start, line->planes[1] ) - line->planes[1][3];
	distSq[1] = dist * dist;
	if ( distSq[1] > maxDistSq )
		return distSq[1];
	dist = Vec3Dot( end, line->planes[0] ) - line->planes[0][3];
	distSq[2] = dist * dist;
	if ( distSq[2] > maxDistSq )
		return distSq[2];
	dist = Vec3Dot( end, line->planes[1] ) - line->planes[1][3];
	distSq[3] = dist * dist;
	if ( distSq[3] > maxDistSq )
		return distSq[3];
	maxDist = distSq[0];
	for ( distIndex = 1; distIndex < sizeof(distSq) / sizeof(distSq[0]); distIndex++ )
	{
		if ( maxDist < distSq[distIndex] )
			maxDist = distSq[distIndex];
	}
	return maxDist;
}

static TJuncLine *TJuncDirCellLines( int face, int s, int t )
{
	if ( s == -1 )
	{
		if ( face == 0 )
			return TJuncDirCellLines( 1, 0, TJUNC_DIR_SIZE - 1 - t );
		if ( face == 1 )
			return TJuncDirCellLines( 0, 0, TJUNC_DIR_SIZE - 1 - t );
		return TJuncDirCellLines( 1, TJUNC_DIR_SIZE - 1 - t, 0 );
	}
	if ( s == TJUNC_DIR_SIZE )
	{
		if ( face == 0 )
			return TJuncDirCellLines( 1, TJUNC_DIR_SIZE - 1, t );
		if ( face == 1 )
			return TJuncDirCellLines( 0, TJUNC_DIR_SIZE - 1, t );
		return TJuncDirCellLines( 1, t, TJUNC_DIR_SIZE - 1 );
	}
	if ( t == -1 )
	{
		if ( face == 0 )
			return TJuncDirCellLines( 2, TJUNC_DIR_SIZE - 1 - s, 0 );
		if ( face == 1 )
			return TJuncDirCellLines( 2, 0, TJUNC_DIR_SIZE - 1 - s );
		return TJuncDirCellLines( 0, TJUNC_DIR_SIZE - 1 - s, 0 );
	}
	if ( t == TJUNC_DIR_SIZE )
	{
		if ( face == 0 )
			return TJuncDirCellLines( 2, s, TJUNC_DIR_SIZE - 1 );
		if ( face == 1 )
			return TJuncDirCellLines( 2, TJUNC_DIR_SIZE - 1, s );
		return TJuncDirCellLines( 0, s, TJUNC_DIR_SIZE - 1 );
	}
#line 382
	assertWithInt( face >= 0 && face < 3, face );
	assertWithInt( s >= 0 && s < TJUNC_DIR_SIZE, s );
	assertWithInt( t >= 0 && t < TJUNC_DIR_SIZE, t );
	return tjuncGlob.mem->dirLines[face][t][s];
}

static TJuncLine *FindTJuncLine( const vec3_t start, const vec3_t end, int gridAxis, float *epsilonSq )
{
	vec3_t delta;
	float maxEpsilonSq;
	float lengthSq;

	Vec3Sub( start, end, delta );
	lengthSq = Vec3LengthSq( delta );
	maxEpsilonSq = tjuncGlob.epsilonSq;
	if ( maxEpsilonSq > lengthSq * 0.25f )
		maxEpsilonSq = lengthSq * 0.25f;
#line 504
	assert( epsilonSq );
	*epsilonSq = maxEpsilonSq;
	if ( gridAxis < 0 )
		return FindTJuncLineNoGrid( start, end, delta, maxEpsilonSq );
	else
		return FindTJuncLineInGrid( start, end, gridAxis, maxEpsilonSq );
}

static void AddWindingTJuncEdges( const winding_t *w )
{
#line 562
	assert( w );
	int j = w->ptCount - 1;
	int i;
	for ( i = 0; i < w->ptCount; j = i, i++ )
		AddTJuncEdge( w->pts[j], w->pts[i] );
}

static TJuncLine *FindTJuncLineNoGrid( const vec3_t start, const vec3_t end, const vec3_t dir, float bestDistSq )
{
	if ( Vec3LengthSq( dir ) > tjuncGlob.dirSearchLengthSq )
		return FindTJuncLineByDir( start, end, dir, bestDistSq );
	return FindTJuncLineBruteForce( start, end, bestDistSq );
}

static TJuncLine *FindTJuncLineByDir( const vec3_t start, const vec3_t end, const vec3_t dir, float bestDistSq )
{
	int face;
	int s;
	int t;
	int ds;
	int dt;
	TJuncLine *bestLine;

	TJuncDirCoords( dir, &face, &s, &t );
	s = (s + 1) >> 1;
	t = (t + 1) >> 1;
	bestLine = NULL;
	for ( dt = -1; dt != 1; dt++ )
	{
		for ( ds = -1; ds != 1; ds++ )
			bestDistSq = FindTJuncLineInDirCell( start, end, face, s + ds, t + dt, bestDistSq, &bestLine );
	}
	return bestLine;
}

static float FindTJuncLineInDirCell( const vec3_t start, const vec3_t end, int face, int s, int t, float bestDistSq, TJuncLine **bestLine )
{
	TJuncLine *line;
	float distSq;

	line = TJuncDirCellLines( face, s, t );
	while ( line )
	{
		distSq = TJuncLineDistSq( line, start, end, bestDistSq );
		if ( bestDistSq > distSq )
		{
			bestDistSq = distSq;
			*bestLine = line;
		}
		line = line->dirNext;
	}
	return bestDistSq;
}

static TJuncLine *FindTJuncLineBruteForce( const vec3_t start, const vec3_t end, float bestDistSq )
{
	TJuncLine *bestLine;
	int lineIndex;
	float distSq;

	bestLine = NULL;
	for ( lineIndex = 0; lineIndex < tjuncGlob.lineCount; lineIndex++ )
	{
		distSq = TJuncLineDistSq( &tjuncGlob.mem->lines[lineIndex], start, end, bestDistSq );
		if ( bestDistSq > distSq )
		{
			bestDistSq = distSq;
			bestLine = &tjuncGlob.mem->lines[lineIndex];
		}
	}
	return bestLine;
}

static TJuncLine *FindTJuncLineInGrid( const vec3_t start, const vec3_t end, int gridAxis, float bestDistSq )
{
	TJuncLine *bestLine;
	TJuncLine **bin;
	TJuncLine *line;
	float distSq;

	bestLine = NULL;
	bin = TJuncGridCell( start, gridAxis );
	line = *bin;
	while ( line )
	{
		distSq = TJuncLineDistSq( line, start, end, bestDistSq );
		if ( bestDistSq > distSq )
		{
			bestDistSq = distSq;
			bestLine = line;
		}
		line = line->gridNext;
	}
	return bestLine;
}

static int TJuncEdgeGridAxis( const vec3_t start, const vec3_t end )
{
	vec3_t delta;
	int axisBits;

	if ( !tjuncGlob.useGrid )
		return -1;
	Vec3Sub( start, end, delta );
	axisBits = delta[0] * delta[0] > tjuncGlob.epsilonSq * 0.25f ? 1 : 0;
	axisBits |= delta[1] * delta[1] > tjuncGlob.epsilonSq * 0.25f ? 2 : 0;
	axisBits |= delta[2] * delta[2] > tjuncGlob.epsilonSq * 0.25f ? 4 : 0;
	switch ( axisBits )
	{
	case 1:
		return 0;
	case 2:
		return 1;
	case 4:
		return 2;
	default:
		return -1;
	}
}

static void FixWindingTJunctions( winding_t **inout, const vec4_t plane )
{
	vec3_t			outPoints[MAX_POINTS_ON_CONCAVE_WINDING];
	winding_t		*w;
	int				i;
	int				axis;
	int				j;
	TJuncLine		*line;
	float			epsilonSq;
	float			epsilon;
	float			dv;
	float			u;
	TJuncPoint		*ptr;
	float			planeDist;
	const float		*head;
	const float		*fp;

#line 605
	assert( inout );
	assert( *inout );
	w = *inout;
	j = 0;
	for ( i = 0; i < w->ptCount; i++ )
	{
		if ( j == MAX_POINTS_ON_CONCAVE_WINDING )
			Error( "MAX_POINTS_ON_CONCAVE_WINDING" );
		Vec3Copy( w->pts[i], outPoints[j] );
		j++;
		head = w->pts[i];
		fp = w->pts[(i + 1) % w->ptCount];
		axis = TJuncEdgeGridAxis( head, fp );
		line = FindTJuncLine( head, fp, axis, &epsilonSq );
		if ( !line )
			continue;
		if ( line->epsilonSq > epsilonSq )
			line->epsilonSq = epsilonSq;
		epsilon = sqrt( line->epsilonSq );
		dv = Vec3Dot( head, line->dir );
		u = Vec3Dot( fp, line->dir );
		if ( dv < u )
			ptr = line->points.next;
		else
			ptr = line->points.prev;
		while ( ptr != &line->points )
		{
			if ( dv < u )
			{
				if ( ptr->dist > u - epsilon )
					break;
			}
			else
			{
				if ( ptr->dist < u + epsilon )
					break;
			}
			if ( ( dv < u && ptr->dist > dv + epsilon ) || ( dv > u && ptr->dist < dv - epsilon ) )
			{
				planeDist = Vec3Dot( ptr->xyz, plane ) - plane[3];
				if ( planeDist > -epsilon && planeDist < epsilon )
				{
					if ( j == MAX_POINTS_ON_CONCAVE_WINDING )
						Error( "MAX_POINTS_ON_CONCAVE_WINDING" );
					Vec3Copy( ptr->xyz, outPoints[j] );
					j++;
				}
			}
			if ( dv < u )
				ptr = ptr->next;
			else
				ptr = ptr->prev;
		}
	}
#line 669
	assert( j >= w->ptCount );
	if ( j > w->ptCount )
	{
		FreeWinding( w );
		w = AllocWinding( j );
		w->ptCount = j;
		memcpy( w->pts, outPoints, w->ptCount * sizeof( vec3_t ) );
		*inout = w;
	}
}

void FixTJunctions( triSurf_t **surfs, int surfCount, triSurf_t *extraSurf )
{
	int		surfIndex;

#line 695
	assert( tjuncGlob.mem );
	assert( tjuncGlob.lineCount == 0 );
	assert( tjuncGlob.ptCount == 0 );
	if ( extraSurf )
		AddTriSurfTJuncEdges( extraSurf );
	AddTriSurfsTJuncEdges( surfs, surfCount );
	ClearTJuncPoints();
	if ( extraSurf )
		AddTriSurfTJuncEdges( extraSurf );
	AddTriSurfsTJuncEdges( surfs, surfCount );
	for ( surfIndex = 0; surfIndex < surfCount; surfIndex++ )
		FixTriSurfTJunctions( surfs[surfIndex] );
	ResetTJunc();
}

void ResetTJunc( void )
{
	tjuncGlob.lineCount = 0;
	tjuncGlob.ptCount = 0;
	ClearTJuncHash();
}

static void ClearTJuncHash( void )
{
	if ( tjuncGlob.useGrid )
		memset( tjuncGlob.mem->grid, 0, sizeof( tjuncGlob.mem->grid ) );
	memset( tjuncGlob.mem->dirLines, 0, sizeof( tjuncGlob.mem->dirLines ) );
}

static void ClearTJuncPoints( void )
{
	for ( int lineIndex = 0; lineIndex < tjuncGlob.lineCount; lineIndex++ )
	{
		tjuncGlob.mem->lines[lineIndex].points.next = &tjuncGlob.mem->lines[lineIndex].points;
		tjuncGlob.mem->lines[lineIndex].points.prev = &tjuncGlob.mem->lines[lineIndex].points;
	}
	tjuncGlob.ptCount = 0;
}

static void AddTriSurfsTJuncEdges( triSurf_t **surfs, int surfCount )
{
	int		surfIndex;

	for ( surfIndex = 0; surfIndex < surfCount; surfIndex++ )
		AddTriSurfTJuncEdges( surfs[surfIndex] );
}

void FixTriSurfTJunctions( triSurf_t *surf )
{
	FixWindingTJunctions( &surf->w, surf->props->plane );
	for ( int holeIndex = 0; holeIndex < surf->holeCount; holeIndex++ )
		FixWindingTJunctions( &surf->holes[holeIndex], surf->props->plane );
}

static void FixTriSurf( triSurf_t *surf )
{
	FixTriSurfTJunctions( surf );
	RemoveTriSurfDuplicatePoints( surf );
}

static void RemoveTriSurfDuplicatePoints( triSurf_t *surf )
{
	RemoveWindingDuplicatePoints( surf->w );
	for ( int holeIndex = 0; holeIndex < surf->holeCount; holeIndex++ )
		RemoveWindingDuplicatePoints( surf->holes[holeIndex] );
}

static void RemoveWindingDuplicatePoints( winding_t *w )
{
	int i, next;
#line 727
	assert( w );
	assertWithInt( w->ptCount > 0 && w->ptCount < MAX_POINTS_ON_CONCAVE_WINDING, w->ptCount );
	for ( i = 0; i < w->ptCount; )
	{
		next = (i + 1) % w->ptCount;
		if ( Vec3CompareEpsilon( w->pts[i], w->pts[next] ) )
		{
			if ( !next )
				i--;
			else
				memmove( w->pts[i], w->pts[next], (w->ptCount - next) * sizeof( vec3_t ) );
			w->ptCount--;
		}
		else
			i++;
	}
}

void FixTJunctionsInBounds( const vec3_t mins, const vec3_t maxs )
{
#line 835
	assert( tjuncGlob.mem );
	FixTJunctionsInBounds_r( mins, maxs, FixTriSurf );
}

static void FixTJunctionsInBounds_r( const vec3_t mins, const vec3_t maxs, void (*callback)( triSurf_t *surf ) )
{
	int		maxCount;
	int		count;
	vec3_t	center;		// the bounds size, then the split point
	int		octantIndex;
	vec3_t	childMins;
	vec3_t	childMaxsPtr;

	Vec3Sub( maxs, mins, center );
	if ( center[0] >= 8 || center[1] >= 8 || center[2] >= 8 )
		maxCount = 256;
	else
		maxCount = 0x7FFFFFFF;
	count = CountTriSurfsInBounds( mins, maxs, maxCount );
	if ( count <= 1 )
		return;
	if ( count > maxCount )
	{
		Vec3Add( mins, maxs, center );
		Vec3Scale( center, 0.5f, center );
		for ( octantIndex = 0; octantIndex < 8; octantIndex++ )
		{
			if ( octantIndex & 1 )
			{
				childMins[0] = mins[0];
				childMaxsPtr[0] = center[0];
			}
			else
			{
				childMins[0] = center[0];
				childMaxsPtr[0] = maxs[0];
			}
			if ( octantIndex & 2 )
			{
				childMins[1] = mins[1];
				childMaxsPtr[1] = center[1];
			}
			else
			{
				childMins[1] = center[1];
				childMaxsPtr[1] = maxs[1];
			}
			if ( octantIndex & 4 )
			{
				childMins[2] = mins[2];
				childMaxsPtr[2] = center[2];
			}
			else
			{
				childMins[2] = center[2];
				childMaxsPtr[2] = maxs[2];
			}
			FixTJunctionsInBounds_r( childMins, childMaxsPtr, callback );
		}
		return;
	}
	ForEachTriSurfInBounds( mins, maxs, AddTriSurfTJuncEdges );
	ForEachTriSurfInBounds( mins, maxs, callback );
	ResetTJunc();
}

void LinkDrawTriSurfListIntoGridTree( triSurf_t *list )
{
	triSurf_t *surf;
	for ( surf = list; surf; surf = surf->visGroupNext )
	{
		if ( surf->props->noDraw )
			continue;
		LinkTriSurfIntoGridTree( surf );
	}
}

void SetTJuncBounds( const vec3_t mins, const vec3_t maxs )
{
	Vec3Copy( mins, tjuncGlob.mins );
	Vec3Copy( maxs, tjuncGlob.maxs );
}

void SetTJuncEpsilon( float epsilon )
{
	float	dirSearchLength;

	tjuncGlob.epsilonSq = epsilon * epsilon;
	dirSearchLength = epsilon * 23.0f;
	tjuncGlob.dirSearchLengthSq = dirSearchLength * dirSearchLength;
}

void SetTJuncUseGrid( bool useGrid )
{
	tjuncGlob.useGrid = useGrid;
}

/*
=============
ForEachTJuncPointOnEdge
=============
*/
// Not called by this tool.
static void ForEachTJuncPointOnEdge( const vec3_t start, const vec3_t end, void (*callback)( const vec3_t xyz, const void *auxData, int flags, int direction ) )
{
	TJuncLine	*line;
	float		epsilonSq;
	float		epsilon;
	float		startDist;
	float		endDist;
	TJuncPoint	*point;

	line = FindTJuncLine( start, end, TJuncEdgeGridAxis( start, end ), &epsilonSq );
	if ( !line )
		return;
	if ( line->epsilonSq > epsilonSq )
		line->epsilonSq = epsilonSq;
	epsilon = sqrt( line->epsilonSq );
	startDist = Vec3Dot( line->dir, start );
	endDist = Vec3Dot( end, line->dir );
	if ( startDist < endDist )
	{
		for ( point = line->points.next; point != &line->points && point->dist <= endDist + epsilon; point = point->next )
		{
			if ( point->dist > startDist - epsilon )
				callback( point->xyz, NULL, point->flags, TJUNC_POINT_FORWARD );
		}
	}
	else
	{
		for ( point = line->points.prev; point != &line->points && point->dist >= endDist - epsilon; point = point->prev )
		{
			if ( point->dist < startDist + epsilon )
				callback( point->xyz, NULL, point->flags, TJUNC_POINT_BACKWARD );
		}
	}
}

/*
=============
LinkTriSurfListIntoGridTree
=============
*/
// Not called by this tool.
static void LinkTriSurfListIntoGridTree( triSurf_t *list )
{
	triSurf_t	*surf;

	for ( surf = list; surf; surf = surf->visGroupNext )
		LinkTriSurfIntoGridTree( surf );
}
