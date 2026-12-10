/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#include "../common/cmdlib.h"
#include "../common/mathlib.h"
#include "../src/universal/com_math.h"
#include "qbsp.h"
extern const vec4_t colorLuminance = { 0.299f, 0.587f, 0.114f, 0.0f };
#include "../common/q_shared.h"
#include "../src/universal/assertive.h"

#include <limits.h>
#include <crtdbg.h>

static int collNodeLimit = INT_MAX;

#define	MAX_COLLISION_TRIS			MAX_MAP_COLLISIONTRIS
#define	MAX_COLLISION_VERTS			MAX_MAP_COLLISIONVERTS
#define	MAX_COLLISION_EDGES			( 3 * MAX_COLLISION_TRIS )
#define	MAX_COLLISION_PARTITIONS	0x20000
#define	COLLISION_EDGE_HASH_SIZE	1024

enum
{
	SUBDIVIDE_FAILURE_ALLOWED,
	SUBDIVIDE_FAILURE_FORCE_SPLIT
};

struct CollisionVert
{
	int partitionId;
	vec3_t xyz;
};

struct CollisionEdge
{
	int useCount;
	qboolean isWalkable;
	int isInterior;
	int isBorder;
	int contents;
	float normalZ;
	int vertIndex[2];
	int oppositeVert;
	CollisionEdge *hashNext;
};

struct CollisionPartitionSplit
{
	float	sideMins[2];
	float	sideMaxs[2];
	int		sideCount[2];
	int		unusedCount;
};

static struct
{
	bool			initialized;
	int				firstTri;
	int				maxTris;
	int				triCount;
	collisionTri_t	*tris;
	int				firstVert;
	int				maxVerts;
	int				vertCount;
	CollisionVert	*verts;
	int				firstEdge;
	int				maxEdges;
	int				edgeCount;
	int				interiorEdgeCount;
	CollisionEdge	*edges;
	CollisionEdge	*edgeHash[COLLISION_EDGE_HASH_SIZE];
	int				firstPartition;
	int				maxPartitions;
	int				partitionCount;
	collisionPartition_t	*partitions;
	int				minPartitionTris;
	vec3_t			maxPartitionSize;
	float			maxPartitionSplitRatio;
	int duplicateTriCount;
	int hashRejectCount;
	int contentsRejectCount;
	int vertsRejectCount;
} collGlob;

void CollVec_ComputeTrianglePlanes( const float *p0, const float *p1, const float *p2, const float *normal, float *plane1, float *plane2 );

static void TriArrayBounds( const collisionTri_t *triArray, int triCount, vec3_t mins, vec3_t maxs );

static int SubdivideTriArray( collisionTri_t *triArray, int triCount, int axis, int failureMode );
static void GetAxisOrder( const vec3_t size, int order[3] );
static int PartitionTriArray( collisionTri_t *triArray, int triCount );

static collisionTri_t *AllocCollisionTri( void )
{
	if ( collGlob.triCount == collGlob.maxTris )
		Error( "max curve/terrain collision triangles (%i) exceeded\n", collGlob.maxTris );
	collGlob.triCount++;
	return &collGlob.tris[collGlob.triCount - 1];
}

static bool IsEdgeInterior( CollisionEdge *edge, int contents, const vec4_t plane )
{
	float	dist;
	float	distSq[2];

	if ( edge->contents != contents )
	{
		edge->contents = 0;
		edge->isBorder = qtrue;
		return false;
	}
	if ( edge->isBorder )
		return false;
	dist = Vec3Dot( plane, collGlob.verts[edge->oppositeVert].xyz ) - plane[3];
	if ( dist <= 0 )
		return false;
	distSq[0] = Vec3DistanceSq( collGlob.verts[edge->vertIndex[0]].xyz, collGlob.verts[edge->oppositeVert].xyz );
	distSq[1] = Vec3DistanceSq( collGlob.verts[edge->vertIndex[1]].xyz, collGlob.verts[edge->oppositeVert].xyz );
	if ( dist * dist < I_fmax( distSq[0], distSq[1] ) * 0.0000000064f )
		return false;
	return true;
}

static int CollisionEdgeHash( int vertIndex0, int vertIndex1 )
{
	return ( ( vertIndex0 + 31337 ) * ( vertIndex1 + 31337 ) ) & ( COLLISION_EDGE_HASH_SIZE - 1 );
}

static unsigned short AddCollisionVert( const vec3_t xyz )
{
	int vertIndex;
	CollisionVert *vert;
	unsigned short returnIndex;

	vertIndex = collGlob.firstVert;
	vert = &collGlob.verts[vertIndex];
	for ( ; vertIndex < collGlob.vertCount; vertIndex++, vert++ )
	{
		if ( Vec3Compare( xyz, vert->xyz ) )
		{
			returnIndex = (unsigned short)vertIndex;
#line 122
			assertWithInt( returnIndex == vertIndex, vertIndex );
			return returnIndex;
		}
	}
	if ( collGlob.vertCount == collGlob.maxVerts )
		Error( "max curvenn/terrain collision vertices (%i) exceeded\n", collGlob.maxVerts );
	collGlob.vertCount++;
	vert->partitionId = 0;
	Vec3Copy( xyz, vert->xyz );
	returnIndex = (unsigned short)vertIndex;
#line 137
	assertWithInt( returnIndex == vertIndex, vertIndex );
	return returnIndex;
}

static int AddCollisionEdge( int vertIndex0, int vertIndex1, int oppositeVert, int contents, const vec4_t plane )
{
	int				h;
	CollisionEdge	*edge;
	bool			reversed;
	bool			sameFlag;

	h = CollisionEdgeHash( vertIndex0, vertIndex1 );
	for ( edge = collGlob.edgeHash[h]; edge; edge = edge->hashNext )
	{
		reversed = vertIndex0 == edge->vertIndex[1] && vertIndex1 == edge->vertIndex[0];
		sameFlag = vertIndex0 == edge->vertIndex[0] && vertIndex1 == edge->vertIndex[1];
		if ( sameFlag || reversed )
		{
			edge->useCount++;
			if ( edge->useCount == 2 )
			{
				edge->isInterior = IsEdgeInterior( edge, contents, plane );
				if ( !edge->isInterior )
				{
					if ( !edge->isBorder && plane[2] * edge->normalZ <= 0 && plane[2] != edge->normalZ )
						edge->isBorder = qtrue;
					if ( edge->isBorder && edge->normalZ * edge->normalZ < plane[2] * plane[2] )
					{
						edge->oppositeVert = oppositeVert;
					}
				}
			}
			else
			{
#line 221
				sanityCheck( edge->useCount >= 3 );
				edge->isInterior = qfalse;
				edge->isBorder = qtrue;
			}
			if ( !edge->isWalkable && plane[2] >= 0.7f )
				edge->isWalkable = qtrue;
			return edge - collGlob.edges;
		}
	}

	if ( collGlob.edgeCount == collGlob.maxEdges )
		Error( "max curve/terrain collision edges (%i) exceeded\n", collGlob.maxEdges );
	edge = &collGlob.edges[collGlob.edgeCount++];
	edge->hashNext = collGlob.edgeHash[h];
	collGlob.edgeHash[h] = edge;
	edge->useCount = 1;
	edge->isWalkable = plane[2] >= 0.7f;
	edge->isBorder = qfalse;
	edge->isInterior = qfalse;
	edge->contents = contents;
	edge->normalZ = plane[2];
	edge->vertIndex[0] = vertIndex0;
	edge->vertIndex[1] = vertIndex1;
	edge->oppositeVert = oppositeVert;

	return edge - collGlob.edges;
}

static unsigned int CollisionTriHash( const unsigned short *vertIndices )
{
	int minIndex;
	int maxIndex;
	minIndex = I_min( I_min( vertIndices[0], vertIndices[1] ), vertIndices[2] );
	maxIndex = I_max( I_max( vertIndices[0], vertIndices[1] ), vertIndices[2] );
	return vertIndices[0] + vertIndices[1] + vertIndices[2] + ( minIndex << 8 ) + ( maxIndex << 16 );
}

static bool CollisionTriIndicesEqual( const unsigned short *a, const unsigned short *b )
{
	if ( a[0] == b[0] )
		return a[1] == b[1] && a[2] == b[2];
	if ( a[1] == b[1] )
		return a[2] == b[2] && a[0] == b[0];
	if ( a[2] == b[2] )
		return a[0] == b[0] && a[1] == b[1];
	return false;
}

static bool FindDuplicateCollisionTri( const unsigned short *vertIndices, unsigned int hash, unsigned char alpha, mapDrawSurface_t *ds )
{
	int triIndex;
	collisionTri_t *tri;
	for ( triIndex = 0; triIndex < collGlob.triCount; triIndex++ )
	{
		tri = &collGlob.tris[triIndex];
		if ( tri->hash != hash )
		{
			collGlob.hashRejectCount++;
			continue;
		}
		if ( tri->ds->contents != ds->contents )
		{
			collGlob.contentsRejectCount++;
			continue;
		}
		if ( !CollisionTriIndicesEqual( tri->vertIndices, vertIndices ) )
		{
			collGlob.vertsRejectCount++;
			continue;
		}
		collGlob.duplicateTriCount++;
		if ( MaterialHasHigherPriority( ds->mtlTex, tri->ds->mtlTex ) )
		{
			if ( tri->alpha < 128 )
			{
				tri->ds = ds;
				tri->alpha = alpha;
			}
		}
		else if ( alpha >= 128 )
		{
			tri->ds = ds;
			tri->alpha = alpha;
		}
		return true;
	}
	return false;
}

static void AddCollisionTri( const vec3_t v0, const vec3_t v1, const vec3_t v2, unsigned char alpha, mapDrawSurface_t *ds )
{
	vec4_t			plane;
	collisionTri_t	*tri;
	int oldVertCount;
	unsigned short vertIndices[3];
	unsigned int hash;

#line 341
	assert( ds->contents != CONTENTS_NONE );
	if ( !PlaneFromPoints( plane, v0, v1, v2 ) )
		return;
	oldVertCount = collGlob.vertCount;
	vertIndices[0] = AddCollisionVert( v0 );
	vertIndices[1] = AddCollisionVert( v1 );
	vertIndices[2] = AddCollisionVert( v2 );
	hash = CollisionTriHash( vertIndices );
	if ( oldVertCount == collGlob.vertCount && FindDuplicateCollisionTri( vertIndices, hash, alpha, ds ) )
		return;
	tri = AllocCollisionTri();
	Vec3Copy( v0, tri->mins );
	Vec3Copy( v0, tri->maxs );
	AddPointToBounds( v1, tri->mins, tri->maxs );
	AddPointToBounds( v2, tri->mins, tri->maxs );
	tri->ds = ds;
	tri->partitionId = 0;
	Vec4Copy( plane, tri->plane );
	CollVec_ComputeTrianglePlanes( v0, v1, v2, plane, tri->svec, tri->tvec );
	tri->alpha = alpha;
	tri->hash = hash;
	tri->vertIndices[0] = vertIndices[0];
	tri->vertIndices[1] = vertIndices[1];
	tri->vertIndices[2] = vertIndices[2];
#line 375
	assert( Vec3Compare( collGlob.verts[tri->vertIndices[0]].xyz, v0 ) );
	assert( Vec3Compare( collGlob.verts[tri->vertIndices[1]].xyz, v1 ) );
	assert( Vec3Compare( collGlob.verts[tri->vertIndices[2]].xyz, v2 ) );
	tri->edgeIndices[0] = AddCollisionEdge( tri->vertIndices[1], tri->vertIndices[2], tri->vertIndices[0], tri->ds->contents, plane );
	tri->edgeIndices[1] = AddCollisionEdge( tri->vertIndices[2], tri->vertIndices[0], tri->vertIndices[1], tri->ds->contents, plane );
	tri->edgeIndices[2] = AddCollisionEdge( tri->vertIndices[0], tri->vertIndices[1], tri->vertIndices[2], tri->ds->contents, plane );
}

static void AddPatchCollision( mapDrawSurface_t *ds )
{
	mesh_t	cur;
	mesh_t	*mat;
	mesh_t	*slab;
	int		x, offset;
	int		idx, surfIdx, cIdx, zIdx;

	cur.width = ds->u.patch.width;
	cur.height = ds->u.patch.height;
	cur.verts = ds->verts;
	mat = SubdivideMesh( cur, (float)ds->u.patch.subdivisions, 999.0f, NULL, NULL );
	PutMeshOnCurve( *mat );
	slab = RemoveLinearMeshColumnsRows( mat, NULL, NULL );
	FreeMesh( mat );
	for ( x = 0; x < slab->width - 1; x++ )
	{
		for ( offset = 0; offset < slab->height - 1; offset++ )
		{
			idx = x + offset * slab->width;
			surfIdx = idx + 1;
			cIdx = idx + slab->width;
			zIdx = cIdx + 1;
			AddCollisionTri( slab->verts[cIdx].xyz, slab->verts[zIdx].xyz, slab->verts[surfIdx].xyz, 255, ds );
			AddCollisionTri( slab->verts[surfIdx].xyz, slab->verts[idx].xyz, slab->verts[cIdx].xyz, 255, ds );
		}
	}
	FreeMesh( slab );
}

static void AddTriangleSoupCollision( mapDrawSurface_t *ds )
{
	int idx;
	int i0, i1, i2;
	unsigned char alpha;
	for ( idx = 0; idx < ds->u.triSoup.indexCount; idx += 3 )
	{
		i0 = ds->u.triSoup.indexes[idx];
		i1 = ds->u.triSoup.indexes[idx + 1];
		i2 = ds->u.triSoup.indexes[idx + 2];
		if ( ( ds->mtlTex->info.toolFlags & 0x70 ) == 0x10 )
			alpha = 255;
		else
		{
			alpha = ( ds->verts[i0].color[3] + ds->verts[i1].color[3] + ds->verts[i2].color[3] + 2 ) / 3;
			if ( !alpha )
				continue;
		}
		AddCollisionTri( ds->verts[i0].xyz, ds->verts[i1].xyz, ds->verts[i2].xyz, alpha, ds );
	}
}

static void BeginCollision( void )
{
	if ( collGlob.initialized )
	{
		collGlob.firstTri = collGlob.triCount;
		collGlob.firstVert = collGlob.vertCount;
		collGlob.firstEdge = collGlob.edgeCount;
		collGlob.firstPartition = collGlob.partitionCount;
		return;
	}
	collGlob.initialized = true;
	collGlob.firstTri = 0;
	collGlob.maxTris = MAX_COLLISION_TRIS;
	collGlob.triCount = 0;
	collGlob.tris = new collisionTri_t[collGlob.maxTris];
	collGlob.firstVert = 0;
	collGlob.maxVerts = MAX_COLLISION_VERTS;
	collGlob.vertCount = 0;
	collGlob.verts = new CollisionVert[collGlob.maxVerts];
	collGlob.maxEdges = MAX_COLLISION_EDGES;
	collGlob.edgeCount = 0;
	collGlob.edges = new CollisionEdge[collGlob.maxEdges];
	memset( collGlob.edgeHash, 0, sizeof( collGlob.edgeHash ) );
	collGlob.firstPartition = 0;
	collGlob.maxPartitions = MAX_COLLISION_PARTITIONS;
	collGlob.partitionCount = 0;
	collGlob.partitions = new collisionPartition_t[collGlob.maxPartitions];
	collGlob.minPartitionTris = 5;
	Vec3Set( collGlob.maxPartitionSize, 64.0f, 64.0f, 64.0f );
	collGlob.maxPartitionSplitRatio = 0.5f;
}

static void AddCollisionSurfaces( entity_t *entity )
{
	int					i;
	mapDrawSurface_t	*desc;

	for ( i = entity->firstDrawSurf; i < numMapDrawSurfs; i++ )
	{
		desc = &mapDrawSurfs[i];
		if ( !desc->vertCount )
			continue;
		if ( !desc->contents )
			continue;
		if ( desc->contents & CONTENTS_NONCOLLIDING )
			continue;
		if ( desc->patch )
			AddPatchCollision( desc );
		else if ( desc->triangleSoup )
			AddTriangleSoupCollision( desc );
	}

}

static void AssignTriPartitionIds( void )
{
	int				triIndex;
	int				freeTri;
	int				partitionId;
	bool			grewFlag;
	collisionTri_t	*tri;
	CollisionVert	*verts[3];

	freeTri = collGlob.firstTri;
	partitionId = collGlob.partitionCount + 1;
	for ( ;; )
	{
		tri = &collGlob.tris[freeTri];
		verts[0] = &collGlob.verts[tri->vertIndices[0]];
		verts[1] = &collGlob.verts[tri->vertIndices[1]];
		verts[2] = &collGlob.verts[tri->vertIndices[2]];
#line 496
		sanityCheck( verts[0]->partitionId == 0 );
		sanityCheck( verts[1]->partitionId == 0 );
		sanityCheck( verts[2]->partitionId == 0 );

		verts[0]->partitionId = partitionId;
		verts[1]->partitionId = partitionId;
		verts[2]->partitionId = partitionId;

		do
		{
			grewFlag = false;
			triIndex = freeTri;
			freeTri = -1;

			sanityCheck( collGlob.tris[triIndex].partitionId == 0 );
			tri = &collGlob.tris[triIndex];
			for ( ; triIndex < collGlob.triCount; triIndex++, tri++ )
			{
				if ( tri->partitionId )
					continue;
				verts[0] = &collGlob.verts[tri->vertIndices[0]];
				verts[1] = &collGlob.verts[tri->vertIndices[1]];
				verts[2] = &collGlob.verts[tri->vertIndices[2]];
				sanityCheck( verts[0]->partitionId == 0 || verts[0]->partitionId == partitionId );
				sanityCheck( verts[1]->partitionId == 0 || verts[1]->partitionId == partitionId );
				sanityCheck( verts[2]->partitionId == 0 || verts[2]->partitionId == partitionId );
				if ( verts[0]->partitionId || verts[1]->partitionId || verts[2]->partitionId )
				{
					if ( !verts[0]->partitionId )
					{
						verts[0]->partitionId = partitionId;
						grewFlag = true;
					}
					if ( !verts[1]->partitionId )
					{
						verts[1]->partitionId = partitionId;
						grewFlag = true;
					}
					if ( !verts[2]->partitionId )
					{
						verts[2]->partitionId = partitionId;
						grewFlag = true;
					}
					tri->partitionId = partitionId;
				}
				else if ( freeTri < 0 )
				{
					freeTri = triIndex;
				}
			}
			if ( freeTri < 0 )
			{
				collGlob.partitionCount = partitionId;
				return;
			}
		}
		while ( grewFlag );
		partitionId++;
	}
}

static int CompareTrisByMaterial( const void *e0, const void *e1 )
{
	const collisionTri_t	*tri0;
	const collisionTri_t	*tri1;
	int						diff;

	tri0 = (const collisionTri_t *)e0;
	tri1 = (const collisionTri_t *)e1;
	assert( tri0->ds );
	assert( tri1->ds );
	diff = tri0->ds->contents - tri1->ds->contents;
	if ( diff )
		return diff;

	assert( tri0->ds->mtlTex );
	assert( tri1->ds->mtlTex );
	diff = tri0->ds->mtlTex->info.surfaceFlags - tri1->ds->mtlTex->info.surfaceFlags;
	return diff;
}

static void SortTrisByMaterial( collisionTri_t *triArray, int triCount )
{
	int		triIndex;
	int		partitionId;
	int		groupSize;
	collisionTri_t *t;

#line 586
	assert( triArray );
	assert( triCount );
	qsort( triArray, triCount, sizeof( collisionTri_t ), CompareTrisByMaterial );
	partitionId = triArray[0].partitionId;
	groupSize = 0;
	for ( triIndex = 0, t = triArray; triIndex < triCount - 1; triIndex++, t++ )
	{
		if ( t[0].ds->contents != t[1].ds->contents
			|| t[0].ds->mtlTex->info.surfaceFlags != t[1].ds->mtlTex->info.surfaceFlags )
		{
			partitionId = ++collGlob.partitionCount;
			groupSize = 0;
		}
		t[1].partitionId = partitionId;
		groupSize++;
	}
}

static void SubdivideTriPartition_r( collisionTri_t *triArray, int triCount )
{
	int		splitCount;

	if ( triCount < 2 * collGlob.minPartitionTris )
		return;
	splitCount = PartitionTriArray( triArray, triCount );
	if ( splitCount )
	{
		SubdivideTriPartition_r( triArray, splitCount );
		SubdivideTriPartition_r( triArray + splitCount, triCount - splitCount );
	}
}

static int PartitionTriArray( collisionTri_t *triArray, int triCount )
{
	vec3_t		mins, boundsMax;
	vec3_t		extentArray;
	vec3_t		excess;
	int			sortedAxes[3];
	int			axisIndex;
	int			splitCount;
	bool		tooManyTris;

	TriArrayBounds( triArray, triCount, mins, boundsMax );
	Vec3Sub( boundsMax, mins, extentArray );
	Vec3Sub( extentArray, collGlob.maxPartitionSize, excess );
	tooManyTris = triCount != (unsigned char)triCount;
	if ( !tooManyTris && excess[0] < 0 && excess[1] < 0 && excess[2] < 0 )
		return 0;
	GetAxisOrder( excess, sortedAxes );
	for ( axisIndex = 0; axisIndex < 3 && excess[sortedAxes[axisIndex]] > 0; axisIndex++ )
	{
		splitCount = SubdivideTriArray( triArray, triCount, sortedAxes[axisIndex], SUBDIVIDE_FAILURE_ALLOWED );
		if ( splitCount )
			return splitCount;
	}
	if ( tooManyTris )
		return SubdivideTriArray( triArray, triCount, sortedAxes[0], SUBDIVIDE_FAILURE_FORCE_SPLIT );
	else
		return 0;
}

static void TriArrayBounds( const collisionTri_t *triArray, int triCount, vec3_t mins, vec3_t maxs )
{
	int		triIndex;

	Vec3Copy( triArray[0].mins, mins );
	Vec3Copy( triArray[0].maxs, maxs );
	for ( triIndex = 1; triIndex < triCount; triIndex++ )
		ExpandBounds( triArray[triIndex].mins, triArray[triIndex].maxs, mins, maxs );
}

static void SwapCollisionTris( collisionTri_t *tri0, collisionTri_t *tri1 )
{
	collisionTri_t	temp;

	if ( tri0 != tri1 )
	{
		temp = *tri0;
		*tri0 = *tri1;
		*tri1 = temp;
	}
}

static void AssignTriToPartitionSide( collisionTri_t *tri, int sideIndex, CollisionPartitionSplit *partition, collisionTri_t *triArray, int axis )
{
#line 635
	assert( tri );
	assert( triArray );
	assert( axis >= 0 && axis < 3 );
	assert( partition );
	assert( partition->unusedCount > 0 );

	if ( partition->sideMins[sideIndex] > tri->mins[axis] )
		partition->sideMins[sideIndex] = tri->mins[axis];
	if ( partition->sideMaxs[sideIndex] < tri->maxs[axis] )
		partition->sideMaxs[sideIndex] = tri->maxs[axis];

	assert( sideIndex == 0 || sideIndex == 1 );
	{
		collisionTri_t *destTri = &triArray[partition->sideCount[0] + sideIndex * ( partition->unusedCount - 1 )];
		SwapCollisionTris( destTri, tri );
	}
	partition->unusedCount--;
	partition->sideCount[sideIndex]++;
}

static int SubdivideTriArray( collisionTri_t *triArray, int triCount, int axis, int failureMode )
{
	CollisionPartitionSplit	partition =
	{
		{ MAX_WORLD_COORD, MAX_WORLD_COORD },
		{ MIN_WORLD_COORD, MIN_WORLD_COORD },
		{ 0, 0 },
		triCount
	};
	collisionTri_t	*tri;
	collisionTri_t	*closestPtr;
	int				triIndex;
	float			overlap;
	float			t;

	while ( partition.unusedCount )
	{
		closestPtr = &triArray[partition.sideCount[0]];
		if ( partition.sideCount[0] > partition.sideCount[1] || partition.sideMaxs[0] - partition.sideMins[0] > partition.sideMaxs[1] - partition.sideMins[1] )
		{
			for ( triIndex = 1, tri = &triArray[partition.sideCount[0] + 1]; triIndex < partition.unusedCount; triIndex++, tri++ )
			{
				if ( closestPtr->mins[axis] < tri->mins[axis] )
					closestPtr = tri;
			}
			AssignTriToPartitionSide( closestPtr, 1, &partition, triArray, axis );
			for ( triIndex = 0, tri = &triArray[partition.sideCount[0] + partition.unusedCount - 1]; triIndex < partition.unusedCount; )
			{
#line 690
				sanityCheck( partition.sideMins[1] >= tri->mins[axis] );
				if ( partition.sideMins[1] == tri->mins[axis] )
					AssignTriToPartitionSide( tri, 1, &partition, triArray, axis );
				else
					triIndex++;
				tri--;
				sanityCheck( tri == &triArray[partition.sideCount[0] + partition.unusedCount - 1 - triIndex] );
			}
		}

		else
		{
			for ( triIndex = 1, tri = &triArray[partition.sideCount[0] + 1]; triIndex < partition.unusedCount; triIndex++, tri++ )
			{
				if ( closestPtr->maxs[axis] > tri->maxs[axis] )
					closestPtr = tri;
			}
			AssignTriToPartitionSide( closestPtr, 0, &partition, triArray, axis );
			for ( triIndex = 0, tri = &triArray[partition.sideCount[0]]; triIndex < partition.unusedCount; )
			{
#line 712
				sanityCheck( partition.sideMaxs[0] <= tri->maxs[axis] );
				if ( partition.sideMaxs[0] == tri->maxs[axis] )
					AssignTriToPartitionSide( tri, 0, &partition, triArray, axis );
				else
					triIndex++;
				tri++;
				sanityCheck( tri == &triArray[partition.sideCount[0] + triIndex] );
			}
		}
	}

	if ( failureMode == SUBDIVIDE_FAILURE_FORCE_SPLIT )
	{
		if ( !partition.sideCount[0] || !partition.sideCount[1] )
		{
			partition.sideCount[0] = triCount / 2;
			partition.sideCount[1] = triCount - partition.sideCount[0];
		}
	}
	else
	{
		assert( failureMode == SUBDIVIDE_FAILURE_ALLOWED );
		if ( !partition.sideCount[0] || !partition.sideCount[1] )
			return 0;
		overlap = partition.sideMaxs[0] - partition.sideMins[1];
		if ( overlap > 0 )
		{
			t = partition.sideMaxs[1] - partition.sideMins[0];
			if ( overlap > t * collGlob.maxPartitionSplitRatio )
				return 0;
		}
	}

	collGlob.partitionCount++;
	for ( triIndex = 0, tri = triArray; triIndex < partition.sideCount[0]; triIndex++, tri++ )
		tri->partitionId = collGlob.partitionCount;
	return partition.sideCount[0];
}

static void GetAxisOrder( const vec3_t size, int order[3] )
{
	order[0] = 0;
	order[1] = 1;
	order[2] = 2;
	if ( size[1] > size[0] )
	{
		order[1] = order[0];
		order[0] = 1;
	}
	if ( size[2] > size[order[0]] )
	{
		order[2] = order[1];
		order[1] = order[0];
		order[0] = 2;
	}
	else if ( size[2] > size[order[1]] )
	{
		order[2] = order[1];
		order[1] = 2;
	}
}

static void FinishTriPartition( collisionTri_t *triArray, int triCount )
{
	collisionPartition_t	*partition;

	partition = &collGlob.partitions[triArray->partitionId - 1];
	partition->tris = triArray;
	partition->triCount = triCount;
	TriArrayBounds( triArray, triCount, partition->mins, partition->maxs );
	partition->index = partition - collGlob.partitions;
}

static void ForEachTriPartition( void (*callback)( collisionTri_t *triArray, int triCount ) )
{
	int				triIndex;
	int				nextTriIndex;
	collisionTri_t	*tr;

	for ( triIndex = collGlob.firstTri; triIndex < collGlob.triCount; triIndex = nextTriIndex )
	{
		tr = &collGlob.tris[triIndex];
		nextTriIndex = triIndex + 1;
		while ( nextTriIndex < collGlob.triCount && tr->partitionId == collGlob.tris[nextTriIndex].partitionId )
			nextTriIndex++;
		callback( tr, nextTriIndex - triIndex );
	}
}

static int CompareTrisByPartitionId( const void *e0, const void *e1 )
{
	return ((const collisionTri_t *)e0)->partitionId - ((const collisionTri_t *)e1)->partitionId;
}

static void SortTrisByPartitionId( void )
{
	collisionTri_t *tris;
	int triCount;
	tris = &collGlob.tris[collGlob.firstTri];
	triCount = collGlob.triCount - collGlob.firstTri;
	qsort( tris, triCount, sizeof( collisionTri_t ), CompareTrisByPartitionId );
}

static int FilterPartitionWindingIntoTree_r( winding_t *w, int partitionIndex, node_t *node )
{
	winding_t		*front, *back;
	plane_t			*plane;
	drawSurfRef_t	*ref;
	int				nNum;

#line 893
	assert( w );
	if ( node->planenum != PLANENUM_LEAF )
	{
		plane = &mapplanes[node->planenum];
		ClipWindingEpsilon( w, plane->normal, plane->dist, ON_EPSILON, &front, &back, qtrue );
		assert( front != w );
		assert( back != w );
		FreeWinding( w );
		nNum = 0;
		if ( front )
			nNum += FilterPartitionWindingIntoTree_r( front, partitionIndex, node->children[0] );
		if ( back )
			nNum += FilterPartitionWindingIntoTree_r( back, partitionIndex, node->children[1] );
		return nNum;
	}

	FreeWinding( w );
	if ( node->opaque == 1 )
		return 0;
	for ( ref = node->collisionSurfReferences; ref; ref = ref->nextRef )
	{
		if ( ref->outputNumber == partitionIndex )
			return 0;
	}
	ref = new drawSurfRef_t;
	ref->outputNumber = partitionIndex;
	ref->nextRef = node->collisionSurfReferences;
	node->collisionSurfReferences = ref;
	return 1;
}

static void BuildTriPartitions( void )
{
	AssignTriPartitionIds();
	SortTrisByPartitionId();
	ForEachTriPartition( SortTrisByMaterial );
	ForEachTriPartition( SubdivideTriPartition_r );
	ForEachTriPartition( FinishTriPartition );
}

static void FilterPartitionsIntoTree( node_t *headnode )
{
	int						partitionIndex;
	collisionPartition_t	*partition;
	int						triIndex;
	collisionTri_t			*tri;
	winding_t				*w;

	for ( partitionIndex = collGlob.firstPartition; partitionIndex < collGlob.partitionCount; partitionIndex++ )
	{
		partition = &collGlob.partitions[partitionIndex];
		for ( triIndex = 0, tri = partition->tris; triIndex < partition->triCount; triIndex++, tri++ )
		{
			w = AllocWinding( 3 );
			w->ptCount = 3;
			Vec3Copy( collGlob.verts[tri->vertIndices[0]].xyz, w->pts[0] );
			Vec3Copy( collGlob.verts[tri->vertIndices[1]].xyz, w->pts[1] );
			Vec3Copy( collGlob.verts[tri->vertIndices[2]].xyz, w->pts[2] );
			FilterPartitionWindingIntoTree_r( w, partitionIndex, headnode );
		}
	}
}

static float CollideBoxListSplitPosition( collideBox_t *list, int listCount, int axis )
{
	float splitPos;
	int localCount;
	collideBox_t *aabb;
#line 980
	assert( listCount > 0 );
	localCount = 0;
	splitPos = 0;
	aabb = list;
	while ( aabb )
	{
		splitPos += ( aabb->mins[axis] + aabb->maxs[axis] ) / 2.0;
		aabb = aabb->nextSibling;
		localCount++;
	}
#line 993
	assert( localCount == listCount );
	return splitPos / listCount;
}

static int CollideBoxListSplitScore( collideBox_t *list, int listCount, int axis, float splitPos )
{
	int rightCount;
	collideBox_t *aabb;
	int leftCount;
#line 1005
	assert( listCount > 0 );
	leftCount = 0;
	rightCount = 0;
	aabb = list;
	while ( aabb )
	{
		if ( aabb->mins[axis] > splitPos ) rightCount++;
		else if ( aabb->maxs[axis] < splitPos ) leftCount++;
		aabb = aabb->nextSibling;
	}
	if ( rightCount < leftCount ) return rightCount;
	else return leftCount;
}

static int ScoreCollideBoxListSplit( collideBox_t *list, int listCount, int axis, float *splitPos )
{
#line 1030
	bcassert( axis, 3 );
	*splitPos = CollideBoxListSplitPosition( list, listCount, axis );
	return CollideBoxListSplitScore( list, listCount, axis, *splitPos );
}

static bool FindCollideBoxListSplit( collideBox_t *list, int listCount, int *splitAxis, float *splitPos )
{
	int score;
	int axis;
	float pt;
	int bestScore;
	if ( listCount < collNodeLimit ) return false;
	bestScore = INT_MIN;
	for ( axis = 0; axis < 3; axis++ )
	{
		score = ScoreCollideBoxListSplit( list, listCount, axis, &pt );
		if ( score > bestScore )
		{
			bestScore = score;
			*splitAxis = axis;
			*splitPos = pt;
		}
	}
	if ( bestScore <= 0 ) return false;
#line 1062
	bcassert( *splitAxis, 3 );
	return true;
}

static void PrependCollideBox( collideBox_t **aabbList, int *listCount, collideBox_t *aabb )
{
#line 1069
	assert( aabb );
	assert( !aabb->nextSibling );
	aabb->nextSibling = *aabbList;
	*aabbList = aabb;
	(*listCount)++;
}

static void SplitCollideBoxList( collideBox_t **list, int *listCount, collideBox_t **listRight, int *listCountRight, int axis, float splitPos )
{
	collideBox_t *lt;
	collideBox_t *next;
	collideBox_t *aabb;
	int listCountLeft;
#line 1085
	assert( listCount > 0 );
	lt = NULL;
	listCountLeft = 0;
	aabb = *list;
	while ( aabb )
	{
#line 1093
		assert( !aabb->firstChild );
		next = aabb->nextSibling;
		aabb->nextSibling = NULL;
		if ( ( aabb->mins[axis] + aabb->maxs[axis] ) / 2.0 < splitPos )
			PrependCollideBox( &lt, &listCountLeft, aabb );
		else
			PrependCollideBox( listRight, listCountRight, aabb );
		aabb = next;
	}
#line 1106
	assert( (*listCount) == listCountLeft + *listCountRight );
	*list = lt;
	*listCount = listCountLeft;
}

static void AppendCollideBoxList( collideBox_t *aabbList, collideBox_t *list )
{
	collideBox_t *aabb;
#line 1117
	assert( aabbList );
	aabb = aabbList;
	while ( aabb->nextSibling ) aabb = aabb->nextSibling;
#line 1124
	assert( !aabb->nextSibling );
	aabb->nextSibling = list;
}

static collideBox_t *GroupCollideBoxList( collideBox_t *list )
{
	collideBox_t *child;
	collideBox_t *box;
	box = new collideBox_t;
	box->partition = NULL;
	box->firstChild = list;
	box->nextSibling = NULL;
	ClearBounds( box->mins, box->maxs );
	for ( child = list; child; child = child->nextSibling )
		ExpandBounds( child->mins, child->maxs, box->mins, box->maxs );
	return box;
}

static collideBox_t *CollideBoxForList( collideBox_t *list, int listCount )
{
	int axis;
	float splitPt;
	collideBox_t *rightPtr;
	int rightCount;
	if ( listCount == 1 ) return list;
	if ( FindCollideBoxListSplit( list, listCount, &axis, &splitPt ) )
	{
		rightPtr = NULL;
		rightCount = 0;
		SplitCollideBoxList( &list, &listCount, &rightPtr, &rightCount, axis, splitPt );
#line 1166
		assert( listCount > 0 );
		assert( rightCount > 0 );
		list = CollideBoxForList( list, listCount );
		rightPtr = CollideBoxForList( rightPtr, rightCount );
		if ( listCount + rightCount < collNodeLimit )
		{
			AppendCollideBoxList( list, rightPtr );
			listCount += rightCount;
		}
		else
		{
			list = GroupCollideBoxList( list );
			rightPtr = GroupCollideBoxList( rightPtr );
			AppendCollideBoxList( list, rightPtr );
		}
	}
	return GroupCollideBoxList( list );
}

static int ComparePartitionMaterials( const collisionPartition_t *partition0, const collisionPartition_t *partition1 )
{
	int		diff;

	diff = partition0->tris->ds->contents - partition1->tris->ds->contents;
	if ( diff )
		return diff;
	diff = partition0->tris->ds->mtlTex->info.surfaceFlags - partition1->tris->ds->mtlTex->info.surfaceFlags;
	return diff;
}

static int ComparePartitionsByMaterial( const void *e0, const void *e1 )
{
	const collisionPartition_t	*partition0;
	const collisionPartition_t	*part1;

	partition0 = *(const collisionPartition_t **)e0;
	part1 = *(const collisionPartition_t **)e1;
	return ComparePartitionMaterials( partition0, part1 );
}

static collideBox_t *AllocCollideBox( collisionPartition_t *partition, collideBox_t *next )
{
	collideBox_t	*box;

	box = new collideBox_t;
	Vec3Copy( partition->mins, box->mins );
	Vec3Copy( partition->maxs, box->maxs );
	box->partition = partition;
	box->firstChild = NULL;
	box->nextSibling = next;
	return box;
}

static void BuildLeafCollideBoxes( node_t *leaf )
{
	collisionPartition_t	*partitionArray[MAX_COLLISION_PARTITIONS];
	int						partitionCount;
	drawSurfRef_t			*ref;
	int						partitionIndexFirst;
	int						idx;
	collideBox_t			*boxGroup;
	collisionPartition_t	*firstPart;
	collisionPartition_t	*otherPartition;

#line 1235
	assert( leaf->planenum == PLANENUM_LEAF );
	if ( !leaf->collisionSurfReferences )
		return;

	partitionCount = 0;
	for ( ref = leaf->collisionSurfReferences; ref; ref = ref->nextRef )
	{
		partitionArray[partitionCount++] = &collGlob.partitions[ref->outputNumber];
	}

	qsort( partitionArray, partitionCount, sizeof( partitionArray[0] ), ComparePartitionsByMaterial );

	for ( partitionIndexFirst = 0; partitionIndexFirst < partitionCount; partitionIndexFirst = idx )
	{
		firstPart = partitionArray[partitionIndexFirst];
		boxGroup = AllocCollideBox( firstPart, NULL );
		for ( idx = partitionIndexFirst + 1; idx < partitionCount; idx++ )
		{
			otherPartition = partitionArray[idx];
			if ( ComparePartitionMaterials( otherPartition, firstPart ) )
			{
				break;
			}
			boxGroup = AllocCollideBox( otherPartition, boxGroup );
		}

#line 1260
		sanityCheck( leaf->collideBoxList == NULL || partitionIndexFirst != 0 );
		boxGroup = CollideBoxForList( boxGroup, idx - partitionIndexFirst );
		boxGroup->nextSibling = leaf->collideBoxList;
		leaf->collideBoxList = boxGroup;
	}
}

static void BuildCollideBoxes_r( node_t *node )
{
#line 1272
	assert( node );
	if ( node->planenum != PLANENUM_LEAF )
	{
		BuildCollideBoxes_r( node->children[0] );
		BuildCollideBoxes_r( node->children[1] );
	}
	else
	{
		BuildLeafCollideBoxes( node );
	}
}

static void EmitCollisionVerts( void )
{
	int vertIndex;
	CollisionVert *vert;
	vec3_t *out;
	for ( vertIndex = collGlob.firstVert; vertIndex < collGlob.vertCount; vertIndex++ )
	{
		vert = &collGlob.verts[vertIndex];
		if ( collisionVertCount == MAX_MAP_COLLISIONVERTS )
			Error( "MAX_MAP_COLLISIONVERTS (%i) exceeded", MAX_MAP_COLLISIONVERTS );
		out = &collisionVerts[collisionVertCount];
		Vec3Copy( vert->xyz, *out );
		collisionVertCount++;
	}
}

static void EmitCollisionEdgeWalkability( const CollisionEdge *edge, int triIndex, int edgeIndex )
{
	int index;
	if ( !edge->isWalkable )
		return;
	index = triIndex * 3 + edgeIndex;
	collisionTriEdgeIsWalkable[index >> 3] |= 1 << ( index & 7 );
}

static void EmitCollisionTris( collisionTri_t *tris, int triCount )
{
	int triIndex;
	unsigned short *dst;
	collisionTri_t *tri;
	for ( triIndex = 0, tri = tris; triIndex < triCount; triIndex++, tri++ )
	{
		if ( collisionTriCount == MAX_MAP_COLLISIONTRIS )
			Error( "MAX_MAP_COLLISIONTRIS (%i) exceeded", MAX_MAP_COLLISIONTRIS );
		dst = &collisionTris[3 * collisionTriCount];
		dst[0] = tri->vertIndices[0];
		dst[1] = tri->vertIndices[1];
		dst[2] = tri->vertIndices[2];
		EmitCollisionEdgeWalkability( &collGlob.edges[tri->edgeIndices[0]], collisionTriCount, 0 );
		EmitCollisionEdgeWalkability( &collGlob.edges[tri->edgeIndices[1]], collisionTriCount, 1 );
		EmitCollisionEdgeWalkability( &collGlob.edges[tri->edgeIndices[2]], collisionTriCount, 2 );
		collisionTriCount++;
	}
}

static unsigned char EmitCollisionBorders( collisionTri_t *tris, int triCount )
{
	int triIndex;
	int edgeIndex;
	collisionTri_t *e;
	CollisionEdge *c;
	dcollisionBorder_t *border;
	float t;
	const float *l;
	unsigned char front;
	const float *m;
	const float *v1;
	vec3_t edgeA;
	front = 0;
	for ( triIndex = 0, e = tris; triIndex < triCount; triIndex++, e++ )
	{
		for ( edgeIndex = 0; edgeIndex < 3; edgeIndex++ )
		{
			c = &collGlob.edges[e->edgeIndices[edgeIndex]];
			if ( c->isInterior || !c->isBorder )
				continue;
			if ( c->contents )
				c->isBorder = qfalse;
			if ( collisionBorderCount == MAX_MAP_COLLISIONBORDERS )
				Error( "MAX_MAP_COLLISIONBORDERS (%i) exceeded", MAX_MAP_COLLISIONBORDERS );
			border = &collisionBorders[collisionBorderCount];
			m = collGlob.verts[c->vertIndex[0]].xyz;
			v1 = collGlob.verts[c->vertIndex[1]].xyz;
			Vec3Sub( v1, m, edgeA );
			border->distEq[0] = -edgeA[1];
			border->distEq[1] = edgeA[0];
			t = Vec2Normalize( border->distEq );
			if ( t == 0 )
				continue;
			border->distEq[2] = Vec2Dot( border->distEq, m );
			if ( Vec2Dot( border->distEq, collGlob.verts[c->oppositeVert].xyz ) - border->distEq[2] < 0 )
			{
				l = m;
				border->zSlope = edgeA[2] / t;
			}
			else
			{
				Vec3Negate( border->distEq, border->distEq );
				l = v1;
				border->zSlope = -edgeA[2] / t;
			}
			border->zBase = l[2];
			border->start = border->distEq[1] * l[0] - border->distEq[0] * l[1];
			border->length = t;
			collisionBorderCount++;
			front++;
		}
	}
	return front;
}

static void EmitCollisionPartitions( void )
{
	int						partitionIndex;
	collisionPartition_t	*partition;
	dcollisionPartition_t	*diskPartition;

	for ( partitionIndex = collGlob.firstPartition; partitionIndex < collGlob.partitionCount; partitionIndex++ )
	{
		if ( collisionPartCount == MAX_MAP_COLLISIONPARTITIONS )
			Error( "MAX_MAP_COLLISIONPARTITIONS (%i) exceeded", MAX_MAP_COLLISIONPARTITIONS );
		partition = &collGlob.partitions[partitionIndex];
		diskPartition = &collisionParts[collisionPartCount];
		diskPartition->checkStamp = 0;
		diskPartition->triCount = partition->triCount;
#line 1413
		assert( diskPartition->triCount == partition->triCount );
		diskPartition->firstTri = collisionTriCount;
		diskPartition->firstBorder = collisionBorderCount;
		EmitCollisionTris( partition->tris, partition->triCount );
		diskPartition->borderCount = EmitCollisionBorders( partition->tris, partition->triCount );
		collisionPartCount++;
	}
}

static void EmitCollision( void )
{
	EmitCollisionVerts();
	EmitCollisionPartitions();
}

void FilterCollisionSurfsIntoTree( entity_t *entity, tree_t *tree )
{
	if ( !entity_num )
		printf( "\nbuilding curve/terrain collision...\n" );
	BeginCollision();
	AddCollisionSurfaces( entity );
	if ( collGlob.triCount != collGlob.firstTri )
	{
		BuildTriPartitions();
		FilterPartitionsIntoTree( tree->headnode );
		BuildCollideBoxes_r( tree->headnode );
		EmitCollision();
	}
}

void ReadCollisionNodeLimit( entity_t *ent )
{
	const char *value;
	value = ValueForKey( ent, "coll_node_limit" );
#line 1455
	assert( value );
	if ( value[0] && value[0] != '0' ) collNodeLimit = atoi( value );
}
