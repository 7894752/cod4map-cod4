/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#include "../common/q_round.h"
#include "qbsp.h"
#include "../common/q_shared.h"
#include "../src/universal/q_parse.h"
#include "../src/universal/assertive.h"
#include "terrain_surface.h"

extern int map_entity_num;

void WriteTerrainSurfaceToPolyFile( terrainSurface_t *terrain );
int LightmapPixelExtent( float mins, float maxs );

#define	MAX_TERRAIN_GROUP_INDEXES	0x4000
#define	MAX_TERRAIN_GROUP_VERTS		4096
#define	MAX_TERRAIN_PATCHES			1024
#define	MAX_TERRAIN_SPLITS			32
#define	PATCH_ST_EPSILON			( 0.01f * 0.001f )

void ParseLayer( const char **data_p, char *value );
int ParsePatchSmoothingGroup( const char **data_p );

static void RecenterPatchTexCoords( mapDrawSurface_t *ds );
static void SubdivideTerrain( entity_t *entity, drawVert_t *verts, int vertCount, unsigned short *indexes, int triCount, parseMesh_t *patch );

void PrintCtrl( vec3_t ctrl[9] ) {
	int		i, j;

	for ( i = 0 ; i < 3 ; i++ ) {
		for ( j = 0 ; j < 3 ; j++ ) {
			_printf("(%5.2f %5.2f %5.2f) ", ctrl[i*3+j][0], ctrl[i*3+j][1], ctrl[i*3+j][2] );
		}
		_printf("\n");
	}
}

static void *AllocStackOrHeap( int count, void *buffer, int capacity, int elementSize ) {
	if ( count <= capacity ) {
		return buffer;
	}
	else {
		return malloc( count * elementSize );
	}
}

static void FreeStackOrHeap( void *buffer, void *stackBuffer ) {
	if ( buffer != stackBuffer ) {
		free( buffer );
	}
}

void ConvertPatchColorToAlpha( parseMesh_t *patch ) {
	int vertexIdx, count;
	if ( ( patch->toolFlags & 0x70 ) != 0x60 ) return;
	count = patch->mesh.width * patch->mesh.height;
	for ( vertexIdx = 0; vertexIdx < count; vertexIdx++ ) {
		if ( patch->mesh.verts[vertexIdx].color[3] != 255 ) return;
	}
	for ( vertexIdx = 0; vertexIdx < count; vertexIdx++ ) {
		patch->mesh.verts[vertexIdx].color[3] = ( patch->mesh.verts[vertexIdx].color[0] + patch->mesh.verts[vertexIdx].color[1] + patch->mesh.verts[vertexIdx].color[2] ) / 3;
		patch->mesh.verts[vertexIdx].color[0] = 255;
		patch->mesh.verts[vertexIdx].color[1] = 255;
		patch->mesh.verts[vertexIdx].color[2] = 255;
	}
}

static int ParsePatchVert( const char **data_p, const orientation_t *orient, float scale, drawVert_t *patchVert ) {
	vec3_t	xyz;
	int		flags;
	const char	*token;

#line 146
	assert( patchVert );

	Com_MatchToken( data_p, "v", qfalse );
	xyz[0] = Com_ParseFloatOnLine( data_p );
	xyz[1] = Com_ParseFloatOnLine( data_p );
	xyz[2] = Com_ParseFloatOnLine( data_p );
	ScaledOrientationPosToWorldPos( orient, scale, xyz, patchVert->xyz );

	token = Com_Parse( data_p );
	if ( !strcmp( token, "c" ) ) {
		patchVert->color[2] = Com_ParseIntOnLine( data_p );
		patchVert->color[1] = Com_ParseIntOnLine( data_p );
		patchVert->color[0] = Com_ParseIntOnLine( data_p );
		patchVert->color[3] = Com_ParseIntOnLine( data_p );
	} else {
		Com_UngetToken();
		Byte4SetNativeColor( patchVert->color, 255, 255, 255, 255 );
	}

	Com_MatchToken( data_p, "t", qfalse );
	patchVert->st[0] = Com_ParseFloatOnLine( data_p ) * ( 1.0f / 1024 );
	patchVert->st[1] = Com_ParseFloatOnLine( data_p ) * ( 1.0f / 1024 );
	patchVert->lightmap[0] = Com_ParseFloatOnLine( data_p ) * ( 1.0f / 1024 ) * sampleScale;
	patchVert->lightmap[1] = Com_ParseFloatOnLine( data_p ) * ( 1.0f / 1024 ) * sampleScale;

	token = Com_Parse( data_p );
	if ( !strcmp( token, "f" ) ) {
		flags = Com_ParseIntOnLine( data_p );
	} else {
		flags = 0;
		Com_UngetToken();
	}
	return flags;
}

static void AveragePatchVertexPositions( drawVert_t *verts, unsigned int vertCount ) {
	unsigned int vertIter, scanIter, root;
	unsigned int vertMap[MAX_PATCH_SIZE * MAX_PATCH_SIZE];
	unsigned int vertSizes[MAX_PATCH_SIZE * MAX_PATCH_SIZE];
	vec3_t positions[MAX_PATCH_SIZE * MAX_PATCH_SIZE];
	for ( vertIter = 0; vertIter < vertCount; vertIter++ ) {
		vertMap[vertIter] = vertIter;
		vertSizes[vertIter] = 1;
		Vec3Copy( verts[vertIter].xyz, positions[vertIter] );
		for ( scanIter = 0; scanIter < vertIter; scanIter++ ) {
			root = vertMap[scanIter];
			if ( Vec3CompareCustomEpsilon( verts[root].xyz, verts[vertIter].xyz, 0.01f ) ) {
				vertMap[vertIter] = root;
				vertSizes[root]++;
				Vec3Add( positions[vertIter], positions[root], positions[root] );
			}
		}
	}
	for ( vertIter = 0; vertIter < vertCount; vertIter++ ) {
#line 242
		assertMsg( vertMap[vertIter] <= vertIter, "%i, %i", vertMap[vertIter], vertIter );
		if ( vertMap[vertIter] == vertIter ) {
			if ( vertSizes[vertIter] == 1 ) continue;
			positions[vertIter][0] /= vertSizes[vertIter];
			positions[vertIter][1] /= vertSizes[vertIter];
			positions[vertIter][2] /= vertSizes[vertIter];
		}
		Vec3Copy( positions[vertMap[vertIter]], verts[vertIter].xyz );
	}
}

void ParsePatch( const char **data_p, bool isTerrain, const orientation_t *orient, float scale, int mapName, int prefabFlags ) {
	int			pos, jNum;
	int vert;
	int			contentMask, toolFlags;
	int cullGroup;
	const char *token;
	char layerStr[1024];
	parseMesh_t	*pm;
	char		curMatName[MAX_QPATH];
	char		lmapName[MAX_QPATH];
	mesh_t		m;

	Com_MatchToken( data_p, "{", qfalse );
	ParseLayer( data_p, layerStr );
	contentMask = ParseContentsFlags( data_p );
	toolFlags = ParseToolFlags( data_p );

	Com_SetSpaceDelimited( qtrue );
	token = Com_Parse( data_p );
	strcpy( curMatName, token );
	token = Com_Parse( data_p );
	strcpy( lmapName, token );
	Com_SetSpaceDelimited( qfalse );

	cullGroup = ParsePatchSmoothingGroup( data_p );
	m.width = Com_ParseInt( data_p );
	m.height = Com_ParseInt( data_p );
	Com_ParseInt( data_p );
	m.patchSubdivisions = Com_ParseInt( data_p );
	if ( m.width < 0 || m.width > MAX_PATCH_SIZE || m.height < 0 || m.height > MAX_PATCH_SIZE ) {
		Error( "ParsePatch: bad size %i x %i", m.width, m.height );
	}

	m.verts = (drawVert_t *)malloc( m.width * m.height * sizeof( *m.verts ) );
	m.terrainFlags = (int *)malloc( m.width * m.height * sizeof( *m.terrainFlags ) );
	for ( pos = 0 ; pos < m.width ; pos++ ) {
		Com_MatchToken( data_p, "(", qfalse );
		for ( jNum = 0 ; jNum < m.height ; jNum++ ) {
			vert = jNum * m.width + pos;
			m.terrainFlags[vert] = ParsePatchVert( data_p, orient, scale, &m.verts[vert] );
		}
		Com_MatchToken( data_p, ")", qfalse );
	}

	Com_MatchToken( data_p, "}", qfalse );
	Com_MatchToken( data_p, "}", qfalse );

	if ( noCurveBrushes ) {
		return;
	}

	AveragePatchVertexPositions( m.verts, m.width * m.height );
	pm = (parseMesh_t *)malloc( sizeof( *pm ) );
	memset( pm, 0, sizeof( *pm ) );
	pm->lightmapPlaneNum = -1;
	pm->shaderInfo = LoadMaterial( curMatName, 4 )->material;
	pm->lightmapInfo = LoadMaterial( lmapName, 4 )->material;
	pm->cullgroup = cullGroup;
	pm->mesh = m;
	pm->isTerrain = isTerrain;
	pm->entitynum = map_entity_num - 1;
	pm->brushnum = entitySourceBrushes;
	pm->mapName = mapName;

	pm->contents = pm->shaderInfo->info.contents;
	if ( contentMask & ( CONTENTS_CLIPSHOT | CONTENTS_MISSILECLIP ) ) {
		pm->contents &= ~( CONTENTS_DETAIL | CONTENTS_SOLID );
	}
	if ( contentMask & CONTENTS_CLIPSHOT ) {
		pm->contents |= CONTENTS_CLIPSHOT;
	}
	if ( contentMask & CONTENTS_MISSILECLIP ) {
		pm->contents |= CONTENTS_MISSILECLIP;
	}
	if ( contentMask & CONTENTS_NONCOLLIDING ) {
		pm->contents |= CONTENTS_NONCOLLIDING;
	}
	pm->toolFlags = toolFlags | pm->shaderInfo->info.toolFlags;

	ConvertPatchColorToAlpha( pm );
	pm->next = mapent->patches;
	mapent->patches = pm;
}

static mapDrawSurface_t *DrawSurfaceForTerrain( terrainSurface_t *terrain, parseMesh_t *patch ) {
	mapDrawSurface_t	*ds;
	int					i;

	ds = AllocDrawSurf();
	ds->entitynum = patch->entitynum;
	ds->brushnum = patch->brushnum;
	ds->mapName = patch->mapName;
	ds->mtlTex = terrain->shaderInfo;
	ds->lightmapInfo = terrain->lightmapInfo;
	ds->contents = terrain->contents;
	ds->toolFlags = terrain->toolFlags;
	ds->cullgroup = terrain->cullgroup;
	ds->patch = false;
	ds->triangleSoup = true;

	ds->u.triSoup.indexCount = terrain->numIndexes;
	ds->u.triSoup.indexes = (int *)malloc( ds->u.triSoup.indexCount * sizeof( *ds->u.triSoup.indexes ) );
	for ( i = 0 ; i < ds->u.triSoup.indexCount ; i++ ) {
		ds->u.triSoup.indexes[i] = terrain->indexes[i];
	}

	ds->vertCount = terrain->numVerts;
	ds->verts = (drawVert_t *)malloc( ds->vertCount * sizeof( *ds->verts ) );
	memcpy( ds->verts, terrain->verts, ds->vertCount * sizeof( *ds->verts ) );

	RecenterPatchTexCoords( ds );

	ds->lightmapPlaneNum = terrain->lightmapPlaneNum;

	return ds;
}

static void RecenterPatchTexCoords( mapDrawSurface_t *ds ) {
	float	mins[2], maxs[2];
	int		i;

	if ( ds && ds->mtlTex && ( ds->mtlTex->info.toolFlags & 0x80 ) ) {

		mins[0] = ds->verts[0].st[0];
		mins[1] = ds->verts[0].st[1];
		maxs[0] = ds->verts[0].st[0];
		maxs[1] = ds->verts[0].st[1];
		for ( i = 1 ; i < ds->vertCount ; i++ ) {
			if ( mins[0] > ds->verts[i].st[0] ) {
				mins[0] = ds->verts[i].st[0];
			} else if ( maxs[0] < ds->verts[i].st[0] ) {
				maxs[0] = ds->verts[i].st[0];
			}
			if ( mins[1] > ds->verts[i].st[1] ) {
				mins[1] = ds->verts[i].st[1];
			} else if ( maxs[1] < ds->verts[i].st[1] ) {
				maxs[1] = ds->verts[i].st[1];
			}
		}

		mins[0] = FastFloor( ( mins[0] + maxs[0] ) * 0.5f );
		mins[1] = FastFloor( ( mins[1] + maxs[1] ) * 0.5f );
		for ( i = 0 ; i < ds->vertCount ; i++ ) {
			ds->verts[i].st[0] -= mins[0];
			ds->verts[i].st[1] -= mins[1];
		}
	}
}

static void ExpandBoundsByEpsilon( float epsilon, vec3_t mins, vec3_t maxs ) {
	mins[0] -= epsilon;
	mins[1] -= epsilon;
	mins[2] -= epsilon;
	maxs[0] += epsilon;
	maxs[1] += epsilon;
	maxs[2] += epsilon;
}

static int FindPatchDrawVert( const drawVert_t *vertex, drawVert_t *verts, int *vertCount ) {
	int		i;

	for ( i = 0 ; i < *vertCount ; i++ ) {
		if ( !Vec3CompareEpsilon( verts[i].xyz, vertex->xyz ) ) {
			continue;
		}
		if ( fabs( verts[i].st[0] - vertex->st[0] ) > PATCH_ST_EPSILON ) {
			continue;
		}
		if ( fabs( verts[i].st[1] - vertex->st[1] ) > PATCH_ST_EPSILON ) {
			continue;
		}
		return i;
	}

#line 383
	assert( i == *vertCount );
	( *vertCount )++;
	verts[i] = *vertex;
	Vec3Clear( verts[i].normal );
	return i;
}

static void AddPatchTriangle( unsigned short *indexes, int *triCount, drawVert_t *verts,
							 unsigned short a, unsigned short b, unsigned short c ) {
	vec4_t	plane;
	int		triBase;

	if ( a == b || b == c || c == a ) {
		return;
	}
	if ( !PlaneFromPoints( plane, verts[a].xyz, verts[b].xyz, verts[c].xyz ) ) {
		return;
	}

	Vec3Add( verts[a].normal, plane, verts[a].normal );
	Vec3Add( verts[b].normal, plane, verts[b].normal );
	Vec3Add( verts[c].normal, plane, verts[c].normal );

	triBase = *triCount * 3;
	indexes[triBase + 0] = a;
	indexes[triBase + 1] = b;
	indexes[triBase + 2] = c;
	( *triCount )++;
}

static void TriangulatePatch( parseMesh_t *patch, int *triCount, int *vertCount, drawVert_t *verts, unsigned short *indexes ) {
	unsigned short	vertexMap[MAX_EXPANDED_AXIS * MAX_EXPANDED_AXIS];
	int				rowNo, xNum, base, thisVertCount, nextRow;
	int nextColumn, thisDiagPos;
	int vertIter;

	*triCount = 0;
	*vertCount = 0;
	thisVertCount = patch->mesh.width * patch->mesh.height;
	for ( vertIter = 0 ; vertIter < thisVertCount ; vertIter++ ) {
		vertexMap[vertIter] = FindPatchDrawVert( &patch->mesh.verts[vertIter], verts, vertCount );
	}

	for ( rowNo = 0 ; rowNo < patch->mesh.height - 1 ; rowNo++ ) {
		for ( xNum = 0 ; xNum < patch->mesh.width - 1 ; xNum++ ) {
			base = rowNo * patch->mesh.width + xNum;
			nextRow = base + patch->mesh.width;
			nextColumn = base + 1;
			thisDiagPos = nextRow + 1;
			if ( patch->mesh.terrainFlags[base] & 1 ) {
				AddPatchTriangle( indexes, triCount, verts, vertexMap[base], vertexMap[thisDiagPos], vertexMap[nextColumn] );
				AddPatchTriangle( indexes, triCount, verts, vertexMap[thisDiagPos], vertexMap[base], vertexMap[nextRow] );
			} else {
				AddPatchTriangle( indexes, triCount, verts, vertexMap[nextRow], vertexMap[nextColumn], vertexMap[base] );
				AddPatchTriangle( indexes, triCount, verts, vertexMap[nextColumn], vertexMap[nextRow], vertexMap[thisDiagPos] );
			}
		}
	}

	for ( vertIter = 0 ; vertIter < *vertCount ; vertIter++ ) {
		Vec3Normalize( verts[vertIter].normal );
	}
}

static void EmitTerrainPatchGroup( entity_t *entity, parseMesh_t **patches, int patchCount ) {
	unsigned short	indexBuf[MAX_TERRAIN_GROUP_INDEXES];
	drawVert_t		k[MAX_TERRAIN_GROUP_VERTS];
	unsigned short	*l;
	drawVert_t		*c;
	unsigned short item[MAX_TERRAIN_GROUP_INDEXES];
	unsigned short *triangles;
	int				pass, j, cornerIndex, slot;

	j = 0;
	cornerIndex = 0;
	for ( slot = 0 ; slot < patchCount ; slot++ ) {
		j += ( patches[slot]->mesh.width - 1 ) * ( patches[slot]->mesh.height - 1 ) * 2;
		cornerIndex += patches[slot]->mesh.width * patches[slot]->mesh.height;
	}

	triangles = (unsigned short *)AllocStackOrHeap( j, item, MAX_TERRAIN_GROUP_INDEXES, sizeof( item[0] ) );
	l = (unsigned short *)AllocStackOrHeap( 3 * j, indexBuf, MAX_TERRAIN_GROUP_INDEXES, sizeof( indexBuf[0] ) );
	c = (drawVert_t *)AllocStackOrHeap( cornerIndex, k, MAX_TERRAIN_GROUP_VERTS, sizeof( k[0] ) );
	for ( slot = 0 ; slot < patchCount ; slot++ ) {
		TriangulatePatch( patches[slot], &j, &cornerIndex, c, l );
		SubdivideTerrain( entity, c, cornerIndex, l, j, patches[slot] );
	}
	FreeStackOrHeap( l, indexBuf );
	FreeStackOrHeap( c, k );
}

static void SubdivideTerrain( entity_t *entity, drawVert_t *verts, int vertCount, unsigned short *indexes, int triCount, parseMesh_t *patch ) {
	vec3_t				mins, bounds, size;
	vec2_t				lmapMins, lmapMaxs;
	int					i;
	int					lmapWide, lmapHeight;
	int					axisIndex, splitCount;
	int					idx;
	unsigned short		*vertRemap[MAX_TERRAIN_SPLITS];
	unsigned short		*leaf[MAX_TERRAIN_SPLITS];
	drawVert_t			*splitVertices[MAX_TERRAIN_SPLITS];
	unsigned short		pointIndex[MAX_TERRAIN_SPLITS];
	unsigned short		splitVertCount[MAX_TERRAIN_SPLITS];
	terrainSurface_t	*l;

	ClearBounds( mins, bounds );
	ClearBounds2D( lmapMins, lmapMaxs );
	for ( i = 0 ; i < vertCount ; i++ ) {
		AddPointToBounds( verts[i].xyz, mins, bounds );
		AddPointToBounds2D( verts[i].lightmap, lmapMins, lmapMaxs );
	}
	ExpandBoundsByEpsilon( 0.1f, mins, bounds );
	Vec3Sub( bounds, mins, size );

	lmapWide = LightmapPixelExtent( lmapMins[0], lmapMaxs[0] );
	lmapHeight = LightmapPixelExtent( lmapMins[1], lmapMaxs[1] );
	splitCount = 0;
	axisIndex = 0;
	if ( patch->shaderInfo->info.gameFlags & 2 ) {
		if ( lmapWide > LIGHTMAP_SIZE || lmapHeight > LIGHTMAP_SIZE ) {
			axisIndex = Vec3MajorAxis( size );
			splitCount = ceil( I_max( lmapWide, lmapHeight ) * ( 1.0f / ( LIGHTMAP_SIZE - 40 ) ) );
		}
	}
	if ( splitCount ) {
	float splitStep, centroid;
#line 573
	assert( splitCount >= 2 );
	splitStep = splitCount / size[axisIndex];
	assert( splitStep > 0 );

	if ( (unsigned)splitCount > MAX_TERRAIN_SPLITS ) {
		Error( "Terrain mesh using material %s exceeded maximum lightmap splits (%i > %i)\nThis probably means the terrain has lightmap density set way too high.\nLook around (%g %g %g)\n", Material_GetName( patch->shaderInfo ), splitCount, MAX_TERRAIN_SPLITS, verts[vertCount / 2].xyz[0], verts[vertCount / 2].xyz[1], verts[vertCount / 2].xyz[2] );
	}

	for ( i = 0 ; i < splitCount ; i++ ) {
		leaf[i] = (unsigned short *)malloc( triCount * 3 * sizeof( *indexes ) );
		splitVertices[i] = (drawVert_t *)malloc( vertCount * sizeof( *verts ) );
		vertRemap[i] = (unsigned short *)malloc( vertCount * sizeof( *vertRemap[i] ) );
		memset( vertRemap[i], -1, vertCount * sizeof( *vertRemap[i] ) );
		splitVertCount[i] = 0;
		pointIndex[i] = 0;
	}

	idx = 0;

	for ( i = 0 ; i < triCount ; i++ ) {
		int grid;
		unsigned short i0, i1, i2;
		i0 = indexes[i * 3 + 0];
		i1 = indexes[i * 3 + 1];
		i2 = indexes[i * 3 + 2];

		centroid = ( verts[i0].xyz[axisIndex] + verts[i1].xyz[axisIndex] + verts[i2].xyz[axisIndex] ) / 3.0f;
		grid = floor( ( centroid - mins[axisIndex] ) * splitStep );

		vassert( grid >= 0 && grid < splitCount, "%s", va( "%g %g %g -> %i", centroid, mins[axisIndex], splitStep, grid ) );

		assert( i0 < vertCount );
		assert( i1 < vertCount );
		assert( i2 < vertCount );

		if ( vertRemap[grid][i0] == 0xffff ) {
			vertRemap[grid][i0] = splitVertCount[grid];
			splitVertices[grid][vertRemap[grid][i0]] = verts[i0];
			splitVertCount[grid]++;
		}

		if ( vertRemap[grid][i1] == 0xffff ) {
			vertRemap[grid][i1] = splitVertCount[grid];
			splitVertices[grid][vertRemap[grid][i1]] = verts[i1];
			splitVertCount[grid]++;
		}

		if ( vertRemap[grid][i2] == 0xffff ) {
			vertRemap[grid][i2] = splitVertCount[grid];
			splitVertices[grid][vertRemap[grid][i2]] = verts[i2];
			splitVertCount[grid]++;
		}

#line 629
		assert( splitVertCount[grid] <= vertCount );

		leaf[grid][3 * pointIndex[grid] + 0] = vertRemap[grid][i0];
		leaf[grid][3 * pointIndex[grid] + 1] = vertRemap[grid][i1];
		leaf[grid][3 * pointIndex[grid] + 2] = vertRemap[grid][i2];
		if ( !pointIndex[grid] ) {
			idx++;
		}
		pointIndex[grid]++;
	}

	for ( i = 0 ; i < splitCount ; i++ ) {
		if ( idx > 1 && splitVertCount[i] > 0 ) {
			SubdivideTerrain( entity, splitVertices[i], splitVertCount[i], leaf[i], pointIndex[i], patch );
		}
		free( leaf[i] );
		free( splitVertices[i] );
		free( vertRemap[i] );
	}
	if ( idx > 1 ) {
		return;
	}
	}

	l = (terrainSurface_t *)malloc( sizeof( *l ) );
	l->next = entity->terrainSurfaces;
	entity->terrainSurfaces = l;
	l->shaderInfo = patch->shaderInfo;
	l->lightmapInfo = patch->lightmapInfo;
	l->contents = patch->contents;
	l->toolFlags = patch->toolFlags;
	l->cullgroup = patch->cullgroup;
	l->lightmapPlaneNum = patch->lightmapPlaneNum;
	l->numVerts = vertCount;
	l->verts = (drawVert_t *)malloc( l->numVerts * sizeof( *l->verts ) );
	memcpy( l->verts, verts, l->numVerts * sizeof( *l->verts ) );
	l->numIndexes = 3 * triCount;
	l->indexes = (unsigned short *)malloc( l->numIndexes * sizeof( *l->indexes ) );
	memcpy( l->indexes, indexes, l->numIndexes * sizeof( *l->indexes ) );

	if ( ( l->shaderInfo->info.surfaceFlags & SURF_NODRAW ) && !( l->shaderInfo->info.surfaceFlags & SURF_NOCASTSHADOW ) ) {
		WriteTerrainSurfaceToPolyFile( l );
	}
	DrawSurfaceForTerrain( l, patch );
}

static int PatchGroupCompare( const void *a, const void *b ) {
	const parseMesh_t	*pm1, *mesh2;

	pm1 = *(const parseMesh_t **)a;
	mesh2 = *(const parseMesh_t **)b;
	if ( pm1->contents != mesh2->contents ) {
		return pm1->contents - mesh2->contents;
	}
	if ( pm1->toolFlags != mesh2->toolFlags ) {
		return pm1->toolFlags - mesh2->toolFlags;
	}
	if ( pm1->shaderInfo != mesh2->shaderInfo ) {
		return pm1->shaderInfo - mesh2->shaderInfo;
	}
	if ( pm1->lightmapInfo != mesh2->lightmapInfo ) {
		return pm1->lightmapInfo - mesh2->lightmapInfo;
	}
	return pm1->lightmapPlaneNum - mesh2->lightmapPlaneNum;
}

void ProcessTerrainPatches( entity_t *entity ) {
	parseMesh_t	*curNode[MAX_TERRAIN_PATCHES];
	parseMesh_t	**curFace;
	parseMesh_t	*mtl;
	int			terrainCount, i, groupStart, num;

	terrainCount = 0;
	for ( mtl = entity->patches ; mtl ; mtl = mtl->next ) {
		if ( !mtl->isTerrain ) continue;
		terrainCount++;
	}
#line 781
	assert( terrainCount >= 0 );
	if ( !terrainCount ) {
		return;
	}

	curFace = (parseMesh_t **)AllocStackOrHeap( terrainCount, curNode, MAX_TERRAIN_PATCHES, sizeof( curNode[0] ) );
	terrainCount = 0;
	for ( mtl = entity->patches ; mtl ; mtl = mtl->next ) {
		if ( !mtl->isTerrain ) continue;
		curFace[terrainCount] = mtl;
		terrainCount++;
	}
	qsort( curFace, terrainCount, sizeof( curFace[0] ), PatchGroupCompare );

	groupStart = 0;
	num = 1;
	for ( i = 1 ; i < terrainCount ; i++ ) {
		if ( PatchGroupCompare( &curFace[i - 1], &curFace[i] ) ) {
			EmitTerrainPatchGroup( entity, &curFace[groupStart], num );
			groupStart = i;
			num = 1;
		} else {
			num++;
		}
	}
	EmitTerrainPatchGroup( entity, &curFace[groupStart], num );
	FreeStackOrHeap( curFace, curNode );
}

void PatchMapDrawSurfs( entity_t *e ) {
	parseMesh_t *pm;
	mapDrawSurface_t *ds;
	int patchCount;
	qprintf( "----- PatchMapDrawSurfs -----\n" );
	patchCount = 0;
	for ( pm = e->patches; pm; pm = pm->next ) {
		if ( pm->isTerrain ) continue;
		ds = DrawSurfaceForMesh( pm );
		ds->mtlTex = pm->shaderInfo;
		ds->lightmapInfo = pm->lightmapInfo;
		ds->contents = pm->contents;
		ds->toolFlags = pm->toolFlags;
		RecenterPatchTexCoords( ds );
		patchCount++;
	}
	qprintf( "%5i patches\n", patchCount );
}

mapDrawSurface_t *DrawSurfaceForMesh( parseMesh_t *pm ) {
	mapDrawSurface_t	*ds;
	int				i, j;
	mesh_t			*m;
	mesh_t			*copy;
	vec4_t			plane;
	bool		ok;

	m = &pm->mesh;

	// to make valid normals for patches with degenerate edges,
	// we need to make a copy of the mesh and put the aproximating
	// points onto the curve
	copy = CopyMesh( m );
	PutMeshOnCurve( *copy );
	MakeMeshNormals( copy );
	for ( j = 0 ; j < m->width ; j++ ) {
		for ( i = 0 ; i < m->height ; i++ ) {
			Vec3Copy( copy->verts[i*m->width+j].normal, m->verts[i*m->width+j].normal );
		}
	}
	ok = GuessMeshPlane( copy, plane ) != 0;
	FreeMesh( copy );

	ds = AllocDrawSurf();
	ds->entitynum = pm->entitynum;
	ds->brushnum = pm->brushnum;
	ds->mapName = pm->mapName;
	ds->contents = pm->contents;
	ds->toolFlags = pm->toolFlags;

	ds->cullgroup = pm->cullgroup;
	ds->patch = true;
	ds->triangleSoup = false;
	ds->u.patch.subdivisions = m->patchSubdivisions;
	ds->u.patch.width = m->width;
	ds->u.patch.height = m->height;
	ds->vertCount = ds->u.patch.width * ds->u.patch.height;
	ds->verts = (drawVert_t *)malloc( ds->vertCount * sizeof( *ds->verts ) );
	memcpy( ds->verts, m->verts, ds->vertCount * sizeof( *ds->verts ) );

	ds->lightmapPlaneNum = pm->lightmapPlaneNum;

	return ds;
}
