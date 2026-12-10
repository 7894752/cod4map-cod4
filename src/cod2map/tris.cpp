/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "qbsp.h"
#include "tris.h"
#include "materials.h"
#include "../common/q_round.h"
#include "../src/universal/aabbtree.h"
#include "../src/universal/tangentspace.h"
#include "../src/universal/com_math.h"
#include <new>
#include <algorithm>
#include <limits.h>
#include <float.h>
#include <windows.h>
#include <d3dx9.h>

#define TRIS_MAX_CELL_LISTS 3072
#define MAX_MAP_LAYERED_MATERIALS 1224
#define MAX_MAP_TRIANGLES 655360
#define MAX_MAP_VERTEXES (3 * MAX_MAP_TRIANGLES)

#include "tris_layered.h"

struct triGroup_t
{
	int firstTri;
	int triCount;
	vec3_t mins;
	vec3_t maxs;
	vec3_t extents;
};

struct sortedTri_t
{
	int vertIndex[3];
	triRecord_t *tri;
};

#define MAX_TRI_SUBGROUPS 0x10000
#define MAX_TRI_GROUP_MERGE_TRIS 32

struct AssemblyVertex
{
	vec3_t xyz;
	vec3_t normal;
	byte color[4];
	vec2_t texCoord;
	vec2_t lmapCoord;
	vec3_t binormal;
	vec3_t tangent;
};

struct LayeredVertexData
{
	vec2_t texCoord[MTL_LAYER_LIMIT - 1];
	vec3_t binormal[MTL_NORMAL_LAYER_LIMIT - 1];
	vec3_t tangent[MTL_NORMAL_LAYER_LIMIT - 1];
};

struct AssemblyContext
{
	int type;
	const char *name;
	unsigned int maxVertCount;
	unsigned int vertCount;
	AssemblyVertex *verts;
	LayeredVertexData *vertLayerData;
	unsigned int diskVertCount;
	DiskGfxVertex *diskVerts;
	unsigned int diskVertLayerDataUsed;
	byte *diskVertLayerData;
	unsigned int maxIndexCount;
	unsigned int indexCount;
	unsigned short *indices;
	unsigned int triCount;
	DiskTriangleSoup *tris;
	unsigned int aabbCount;
	DiskGfxAabbTree *aabbTrees;
	DiskGfxCullGroup *cullGroupBounds;
};

struct AssemblyGlobals
{
	AssemblyVertex simpleVerts[MAX_MAP_DRAW_VERTS];
	int reserved[2];
	AssemblyContext contexts[2];
};
static AssemblyGlobals simpleVerts;

struct TriGlobals
{
	int transientMode;
	int lyrMtlCount;
	LayeredMaterialDesc lyrMtlDesc[MAX_MAP_LAYERED_MATERIALS];
	vec3_t cellBounds[TRIS_MAX_CELL_LISTS][2];
	triSurf_t *cellSurfs[TRIS_MAX_CELL_LISTS];
	triSurfProps_t *propsList;
	int surfCount;
	triRecord_t tris[MAX_MAP_TRIANGLES];
	triVert_t verts[MAX_MAP_VERTEXES];
	int triCount;
	int vertCount;
	const int *indexMap;
	int originalVertCount;
	AssemblyVertex layeredVerts[MAX_MAP_LAYERED_DRAW_VERTS];
	LayeredVertexData layeredVertData[MAX_MAP_LAYERED_DRAW_VERTS];
	int unmergeableVertCount;
	int reserved;
	int degenerateTriCount;
};

TriGlobals triGlob = { 0 };
static bool s_compareSunShadowFlags = true;
float warnLayerArea = 0.0f;
float smoothAngle = 0.01f;
int warnLayerUses = 1;
static double trisStepStartTime;

// Functions defined in other units of the tool
void AddTriSurfLightmapGroups( triSurf_t *list );
void AllocGridTree();
void AssignTriSurfLightmaps();
void AssignTriSurfPrimaryLights( triSurf_t *surf );
void BeginConcaveMerge( int surfLimit, bool (*GroupableCallback)( const triSurf_t *, const triSurf_t * ), int holeMode );
void BuildGridTreeSurfaceLists();
bool CastsSunShadow( byte castsSunShadow );
void ClearCoalescedSurfPropsHash();
winding_t *ClipWindingHullToOpaqueBrushes( winding_t *w, const mapDrawSurface_t *skipSurface, const vec3_t normal );
void ConfirmTriSurfSunShadow( triSurf_t *surf );
void ConvertTriSurfToLayered( triSurf_t *surf );
triPropsLink_t *CopyTriPropsLinkChain( const triPropsLink_t *chain );
void EmitCellPortalsAndOccluders( entity_t *entity, node_t *headnode );
void EndConcaveMerge();
void FindSunShadowCasters();
void FinishTriSurfLightmapGroups();
void FreeGridTree();
const float *GetMergedVert( int index );
triSurf_t *GroupTriSurfsForLightmaps( triSurf_t *list, const vec3_t mins, const vec3_t maxs );
bool HasSunPrimaryLight();
void InitTJunc();
int LightmapPixelExtent( float minCoord, float maxCoord );
void LinkLightmapSurfsInBounds( triSurf_t *list, const vec3_t mins, const vec3_t maxs );
void MergeTriSurfListIntoConcave( triSurf_t **visGroupList, const vec3_t mins, const vec3_t maxs, int (*mergeCallback)( triSurf_t **, intWinding_t **, int, triSurf_t *, intWinding_t *, bool ) );
void PreprocessTriSurfForTesselation( triSurf_t *surf );
void PrintMapError( int type, const vec3_t pos, const vec3_t normal, int mapIndex, int entitynum, int brushnum, const char *fmt, ... );
void PrintWindingMapError( int type, winding_t *w, int mapIndex, int entitynum, int brushnum, const char *fmt, ... );
void SetTJuncBounds( const vec3_t mins, const vec3_t maxs );
void ShutdownTJunc();
void SnapMergedVerts( float *baseVert, unsigned int vertStride, int vertCount, int originalVertCount, const int *indexMap );
int SnapWindingToMergedVerts( int firstVertIndex, int pointCount, const int *vertRemap, int *snappedWinding );
bool SurfaceHasLightmap( const triSurfProps_t *props );
void TetherTriSurfHoles( triSurf_t *surf, bool isSelected );
int TriPropsLinkCount( const triPropsLink_t *chain );
bool WindingHasUnoccludedFragment( winding_t *w );
void WindingLightmapBounds( const vec4_t lmapVecs[2], const winding_t *w, vec2_t bounds[2] );

static AssemblyContext *assembleTrisContext = NULL;
extern float subdivisions;

#define REORDER_INDEX_LIMIT 0x80000

struct triSurfReorder_t
{
	DiskTriangleSoup *triSurf;
	LayeredMaterialDesc *lyrMtlDesc;
	int firstVertex;
	int lastVertex;
};

struct triSoup_t
{
	unsigned short materialIndex;
	byte reflectionProbeIndex;
	byte lmapIndex;
	byte primaryLightIndex;
	byte castsSunShadow;
	LayeredMaterialDesc *lyrMtlDesc;
	unsigned int firstVert;
	unsigned int vertCount;
	unsigned int indexCount;
	unsigned int firstIndex;
};

struct ReorderGlobals
{
	unsigned int *newVertIndex;
	DWORD *remapArray;
	unsigned int *mapArray;
	int *indices;
	unsigned short *optimizedIndices;
};

static ReorderGlobals reorderGlob;
extern qboolean reorderTris;

#define MAX_AABB_TREE_LEAF_SURFACES 16
#define MAX_AABB_TREE_STACK_ITEMS 0x8000

#define MAX_SOUP_VERTS 0x154A
#define MAX_SOUP_INDICES 0x180
#define MAX_SOUP_PARTITION_INDICES 0x7FC0

#define MAX_SOUP_MERGE_VERTS 0x20000

extern unsigned char cellCullGroupBits[MAX_MAP_CELLS * MAX_MAP_CULLGROUPS / 8];

extern float sampleScale;

__inline unsigned int CountLeadingZeros( int val )
{
	static const unsigned int zeroBitIndex = 63;
	__asm
	{
		bsr eax, val
		cmovz eax, zeroBitIndex
		xor eax, 31
	}
}

struct ConcaveTriSurfPolicy
{
	static inline int KeepFragments( triSurf_t **, intWinding_t **, int surfCount, triSurf_t *, intWinding_t * );
	static inline bool SurfsMergeable( const triSurf_t *surf0, const triSurf_t *surf1 );
	static inline bool CanMergeWindings( const triSurf_t *surf0, const triSurf_t *surf1, const intWinding_t *w0, const intWinding_t *w1, int, int, int );
};
template <typename Policy>
static int MergeConcaveTriSurfAt( triSurf_t **surfs, intWinding_t **windings, int surfCount, int surfIndex, bool );
template <typename Policy>
static int MergeConcaveTriSurfs( triSurf_t **surfs, intWinding_t **windings, int surfCount, triSurf_t *baseSurf, intWinding_t *baseWinding, bool mergePass );

// File-local functions
static void ApplyTriangleUVOffsets( AssemblyContext *context, unsigned int firstVert, const unsigned short *indices, const LayeredMaterialDesc *lyrMtlDesc, unsigned int tri, const int *uOffset, const int *vOffset );
static bool CheckTriangleUVCompatibility( const AssemblyContext *context, unsigned int firstVert, const unsigned short *indices, const LayeredMaterialDesc *lyrMtlDesc, int lightmapNum, unsigned int tri, unsigned int neighborTri, int *uOffset, int *vOffset );
static bool CoalesceChainsMatch( const triPropsLink_t *chain0, const triPropsLink_t *chain1, const winding_t *w );
static void CombineLayeredTriRecords( const int *indexMap );
static int CompareReorderTriSurfs( const void *elem0, const void *elem1 );
static int CompareSortedTris( const void *elem0, const void *elem1 );
static int __cdecl CompareTriVertRemaps( const void *elem0, const void *elem1 );
static bool ConcaveTriSurfsGroupable( const triSurf_t *surf0, const triSurf_t *surf1 );
static int CopyVertexLayerTangentFrame( AssemblyContext *context, const vec3_t tangent, const vec3_t binormal, const vec3_t layerTangent, const vec3_t layerBinormal, int vertexLayerData );
static void EmitTriSurfVerts( const winding_t *w, const triSurfProps_t *props );
static void EmitTriVertsFromChain( const winding_t *w, const winding_t *wOrig, int i0, int i1, int i2, int visGroupIndex, const triSurfProps_t *props, const triPropsLink_t *chain, const vec4_t plane );
static byte EncodeTangentDot( float value );
static void EvaluateTriVertexColor( const vec4_t colorVecs[4], const vec3_t xyz, byte color[4] );
static bool FindTriSurfSplitPlane( const winding_t *w, const triSurfProps_t *props, vec4_t split );
static void GetIntWindingTexBounds( const intWinding_t *w, const triSurfProps_t *props, vec2_t mins, vec2_t maxs );
static int GetMergedTextureExtentLimit( int );
static int GetMergedTextureHeight( const triSurfProps_t *props );
static int GetMergedTextureWidth( const triSurfProps_t *props );
static byte GetTriLayerBlendWeight( const mapDrawSurface_t *ds, const byte color[4] );
static bool GetTriMaterialLiteral( const MaterialRaw *material, const char *name, vec4_t literal );
static void GetTriVertexColor( const mapDrawSurface_t *ds, const byte materialColor[4], byte alpha, byte color[4] );
static void GetWindingTexDimensions( const winding_t *w, const triSurfProps_t *props, int dimensions[2] );
static void ImproveAnswer( const double originalMatrix[3][3], const double matrix[3][3], const int permutation[3], const double originalVector[3], double solution[3] );
static void InitAssemblyContext( int type, const char *name, unsigned int maxIndexCount, unsigned int maxVertCount, AssemblyVertex *verts, LayeredVertexData *vertLayerData, byte *diskVertLayerData );
static bool IntWindingTexSpanTooLarge( const intWinding_t *w0, const intWinding_t *w1, const triSurfProps_t *props );
static unsigned int LabelSoupTriGroups( const AssemblyContext *context, const triSoup_t *soup, unsigned short *groupIds );
static bool LayeredMaterialNeedsUVAlignment( const LayeredMaterialDesc *lyrMtlDesc );
static void LUBackSubstitution( const double matrix[3][3], const int permutation[3], double vector[3] );
static unsigned short MapSplitVert( unsigned short vertIndex, unsigned int side, unsigned short **remap, const AssemblyVertex *verts, const LayeredVertexData *layerData, AssemblyVertex **vertexBuffers, LayeredVertexData **layerBuffers, unsigned int *vertCount );
static bool MatchTexCoords( const vec2_t st0, const vec2_t st1, unsigned int width, unsigned int height );
static bool MatchTexCoordsWithOffset( const vec2_t st0, const vec2_t st1, const MaterialRaw *material, int *uOffset, int *vOffset );
static bool MaterialTexCoordsMatch( const vec2_t st0, const vec2_t st1, const MaterialRaw *material );
static void MergeVertRemapClasses( int keepVert, int dropVert, int *vertRemap );
static void PartitionSoup_r( AssemblyContext *context, triSoup_t *soup, bool tryGroupSplit );
static bool PatchTrianglesCanMerge( const mapDrawSurface_t *ds, winding_t *const w[2], const vec4_t plane[2], const vec4_t texVecs[2][2], const vec4_t lmapVecs[2][2], const vec4_t colorVecs[2][4] );
static void PublishAssemblyContext( const AssemblyContext *context );
static void RecenterTextureVectorOffsets( vec4_t texVecs[2] );
static void ReplaceTriGroupId( unsigned short *groupIds, unsigned int count, unsigned short oldId, unsigned short newId );
static void ReplaceTriSurfListHead( triSurf_t *from, triSurf_t *to );
static void SelectSurfaceTextureTriangle( const drawVert_t *verts, int numVerts, const vec3_t normal, float dist, vec3_t positions[3], vec2_t texCoords[3], vec2_t lmapCoords[3] );
static void SortAxesByExtent( const vec3_t extents, int axes[3] );
static bool SortedTrisShareEdge( const int *tri0, const int *tri1 );
static float TexCoordDelta( const vec3_t xyz, const float *vecs0, const float *vecs1 );
static bool TexCoordsMatchAtPoint( const vec3_t xyz, const float *vecs0, const float *vecs1, int texSize, float epsilon, float wrapShift );
static float TexCoordWrapShift( const vec3_t xyz, const float *vecs0, const float *vecs1 );
static bool TexVecsEquivalent( const winding_t *w, const float *vecs0, const float *vecs1, float texSize );
static bool TexVecsEquivalentOnWindings( const winding_t *w0, const winding_t *w1, const float *vecs0, const float *vecs1, float texSize );
static bool TexVecsMatchAtPoint( const vec3_t xyz, const float *vecs0, const float *vecs1, float epsilon );
static bool TrianglesShareEdge( const AssemblyContext *context, const triSoup_t *soup, unsigned int tri0, unsigned int tri1 );
static void Tris_EmitWinding( tree_t *tree, winding_t *w, triSurfProps_t *props, const mapDrawSurface_t *ds, bool debug );
static void TrisAllocGridTree();
static void TrisEdgePlane( const vec3_t p0, const vec3_t p1, const vec3_t normal, vec4_t plane );
static void TrisFreeGridTree();
static int TrisGetCellListCount();
static bool TriVertexMatchesVectors( const MaterialRaw *material, const drawVert_t *vert, const vec4_t texVecs[2], const vec4_t lmapVecs[2], const vec4_t colorVecs[4] );
static bool WindingProjectionExceedsSpan( const winding_t *w, const vec3_t direction, float scale, float maxSpan );

static void BuildLayeredMaterialName( const MaterialRaw *const *materials, int layerCount, char *name )
{
	int layerIndex, materialIndex;
	unsigned int nameLen;
	if ( layerCount == 1 )
	{
		strcpy( name, Material_GetName( materials[0] ) );
		return;
	}
	name[0] = '*';
	nameLen = 1;
	for ( layerIndex = 0; layerIndex < layerCount; layerIndex++ )
	{
		materialIndex = EmitShader( materials[layerIndex], materials[layerIndex]->info.contents );
		nameLen += sprintf( name + nameLen, "%i", materialIndex );
		if ( Material_HasNormalMap( materials[layerIndex] ) ) name[nameLen++] = 'n';
		if ( layerIndex + 1 != layerCount ) name[nameLen++] = '_';
	}
#line 268
	assert( nameLen < MAX_QPATH );
	name[nameLen] = '\0';
}

#line 1 ".\\tris.cpp"
int GetLayeredMaterialDescIndex( const LayeredMaterialDesc *lyrMtlDesc )
{
	int index;
	index = lyrMtlDesc - triGlob.lyrMtlDesc;
#line 278
	bcassert( index, ARRAY_COUNT( triGlob.lyrMtlDesc ) );
	return index;
}

static LayeredMaterialDesc *GetLayeredMaterialDesc( const MaterialRaw *const *materials, int layerCount )
{
	char name[MAX_QPATH];
	LayeredMaterialDesc *top;
	const MaterialRaw *defaultMaterial;
	int materialIndex, lyrMtlDescIndex, layerIndex;
	BuildLayeredMaterialName( materials, layerCount, name );
	for ( lyrMtlDescIndex = 0; lyrMtlDescIndex < triGlob.lyrMtlCount; lyrMtlDescIndex++ )
	{
		top = &triGlob.lyrMtlDesc[lyrMtlDescIndex];
		if ( !strcmp( name, top->name ) ) return top;
	}
	materialIndex = EmitShader( name, materials[0]->info.surfaceFlags, materials[0]->info.contents );
	if ( strcmp( dshaders[materialIndex].material, name ) )
	{
#line 304
		assert( layerCount != 1 || strcmp( name, MATERIAL_DEFAULT_NAME ) );
		assertWithString( !strcmp( dshaders[materialIndex].material, "$default" ), dshaders[materialIndex].material );
		defaultMaterial = LoadMaterial( MATERIAL_DEFAULT_NAME, 4 )->material;
		return GetLayeredMaterialDesc( &defaultMaterial, 1 );
	}
	if ( triGlob.lyrMtlCount == MAX_MAP_LAYERED_MATERIALS )
	{
		PrintMaterialList();
		Error( "MAX_MAP_LAYERED_MATERIALS (%i) exceeded -- too many unique materials and/or unique combinations of layered materials\n", MAX_MAP_LAYERED_MATERIALS );
	}
#line 316
	sanityCheck( lyrMtlDescIndex == triGlob.lyrMtlCount );
	triGlob.lyrMtlCount++;
	top = &triGlob.lyrMtlDesc[lyrMtlDescIndex];
	strcpy( top->name, name );
	top->materialIndex = truncate_cast<short>( materialIndex );
	top->layerCount = truncate_cast<byte>( layerCount );
	top->normalMapCount = 0;
	for ( layerIndex = 0; layerIndex < layerCount; layerIndex++ )
	{
		top->mtlRaw[layerIndex] = materials[layerIndex];
		if ( Material_HasNormalMap( materials[layerIndex] ) )
		{
			top->normalMapLayers[top->normalMapCount] = truncate_cast<byte>( layerIndex );
			top->normalMapCount++;
		}
	}
	top->area = 0;
	top->useCount = 0;
	top->refPoints = NULL;
	return top;
}

static LayeredMaterialDesc *FindLayeredMaterialDescByName( const char *name )
{
	int descIndex;
	for ( descIndex = 0; descIndex < triGlob.lyrMtlCount; descIndex++ )
	{
		if ( !strcmp( name, triGlob.lyrMtlDesc[descIndex].name ) )
			return &triGlob.lyrMtlDesc[descIndex];
	}
#line 351
	sanityCheckFail( "inconceivable" );
	return NULL;
}

void ValidateTriLmapCoords( const winding_t *w, const triSurfProps_t *props )
{
	unsigned int pointIndex;
	vec2_t lmapCoord;
	if ( !w ) return;
	if ( props->lmapIndex == LIGHTMAP_NONE ) return;
#line 366
	bcassert( props->lmapIndex, LIGHTMAP_NONE );
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		lmapCoord[0] = Vec3Dot( props->lmapVecs[0], w->pts[pointIndex] ) + props->lmapVecs[0][3];
		lmapCoord[1] = Vec3Dot( props->lmapVecs[1], w->pts[pointIndex] ) + props->lmapVecs[1][3];
#line 372
		assertWithFloat( lmapCoord[0] >= -0.01f / ((1024 < 512) ? 1024 : 512) && lmapCoord[0] <= 1 + 0.01f / ((1024 < 512) ? 1024 : 512), lmapCoord[0] );
		assertWithFloat( lmapCoord[1] >= -0.01f / ((1024 < 512) ? 1024 : 512) && lmapCoord[1] <= 1 + 0.01f / ((1024 < 512) ? 1024 : 512), lmapCoord[1] );
	}
}

int GetTrisTransientMode()
{
	return triGlob.transientMode;
}

void SetTrisTransientMode( int mode, qboolean keepTransients )
{
	int cellIndex;
#line 396
	assert( mode == TRIS_TRANSIENT_NONE || triGlob.transientMode == TRIS_TRANSIENT_NONE );
	triGlob.transientMode = mode;
	if ( !keepTransients )
	{
		for ( cellIndex = 0; cellIndex < TrisGetCellListCount(); cellIndex++ )
		{
			for ( triSurf_t *surf = triGlob.cellSurfs[cellIndex]; surf; surf = surf->visGroupNext )
				surf->transient.wOrig = NULL;
		}
	}
}

static int TrisGetCellListCount()
{
	return entity_num > 0 ? 1 : numCells + numCullGroups;
}

void ClipTriWindingEpsilon( winding_t *in, winding_t *original, const vec3_t planeNormal, float planeDist, float epsilon, winding_t **front, winding_t **back )
{
	double dists[MAX_POINTS_ON_WINDING + 4];
	SideClassification sides[MAX_POINTS_ON_WINDING + 4];
	int counts[SIDE_CROSS + 1];
	vec3_t mid;
	float d, dMax, maxDist, eps01, axialPlaneOffset;
	double dot;
	unsigned int ptIndex, axisCur, maxPts;
	int axialPlaneAxis;
	const float *p0, *p1;
	winding_t *f, *b;
	bool exactAxialPlane;
#line 432
	assert( in );
	assert( planeNormal );
	assert( Vec3LengthSq( planeNormal ) > 0 );
	assert( front );
	assert( back );
	*front = NULL;
	*back = NULL;
	eps01 = epsilon * 0.01f;
	WindingDistanceBounds( in, planeNormal, planeDist, &d, &dMax );
	if ( dMax <= eps01 )
	{
		*back = CopyWinding( in );
		return;
	}
	if ( d >= -eps01 )
	{
		*front = CopyWinding( in );
		return;
	}
	if ( dMax < epsilon && d < dMax * -3.0f )
	{
		maxDist = WindingMaxPlaneDistance( original, planeNormal, planeDist );
		if ( dMax <= maxDist * 0.25f )
		{
			*back = CopyWinding( in );
			return;
		}
		epsilon = I_fmin( maxDist * 0.25f, epsilon );
	}
	if ( d > -epsilon && dMax > d * -3.0f )
	{
		maxDist = WindingMaxPlaneDistance( original, planeNormal, planeDist );
		if ( d >= maxDist * -0.25f )
		{
			*front = CopyWinding( in );
			return;
		}
		epsilon = I_fmin( epsilon, maxDist * 0.25f );
	}
	epsilon = I_fmin( epsilon, (dMax - d) * 0.125f );
	counts[SIDE_FRONT] = 0;
	counts[SIDE_BACK] = 0;
	counts[SIDE_ON] = 0;
	for ( ptIndex = 0; ptIndex < in->ptCount; ptIndex++ )
	{
		dot = Vec3Dot( in->pts[ptIndex], planeNormal ) - planeDist;
		dists[ptIndex] = dot;
		if ( dot > epsilon ) sides[ptIndex] = SIDE_FRONT;
		else if ( dot < -epsilon ) sides[ptIndex] = SIDE_BACK;
		else sides[ptIndex] = SIDE_ON;
		counts[sides[ptIndex]]++;
	}
	sides[ptIndex] = sides[0];
	dists[ptIndex] = dists[0];
#line 494
	assert( counts[SIDE_FRONT] );
	assert( counts[SIDE_BACK] );
	exactAxialPlane = true;
	axialPlaneAxis = -1;
	axialPlaneOffset = 0;
	for ( axisCur = 0; axisCur < 3; axisCur++ )
	{
		if ( planeNormal[axisCur] == 1 )
		{
			axialPlaneAxis = axisCur;
			axialPlaneOffset = planeDist;
		}
		else if ( planeNormal[axisCur] == -1 )
		{
			axialPlaneAxis = axisCur;
			axialPlaneOffset = -planeDist;
		}
		else if ( planeNormal[axisCur] != 0 )
		{
			exactAxialPlane = false;
			break;
		}
	}
#line 522
	assertWithInt( !exactAxialPlane || (axialPlaneAxis >= 0 && axialPlaneAxis < 3), axialPlaneAxis );
	maxPts = in->ptCount + 4;
	f = AllocWinding( maxPts );
	b = AllocWinding( maxPts );
	for ( ptIndex = 0; ptIndex < in->ptCount; ptIndex++ )
	{
		p0 = in->pts[ptIndex];
		if ( sides[ptIndex] == SIDE_ON )
		{
			Vec3Copy( p0, f->pts[f->ptCount] );
			Vec3Copy( p0, b->pts[b->ptCount] );
			f->ptCount++;
			b->ptCount++;
			continue;
		}
		if ( sides[ptIndex] == SIDE_FRONT )
		{
			Vec3Copy( p0, f->pts[f->ptCount] );
			f->ptCount++;
		}
		if ( sides[ptIndex] == SIDE_BACK )
		{
			Vec3Copy( p0, b->pts[b->ptCount] );
			b->ptCount++;
		}
		if ( sides[ptIndex + 1] == SIDE_ON || sides[ptIndex + 1] == sides[ptIndex] ) continue;
		p1 = in->pts[(ptIndex + 1) % in->ptCount];
		for ( axisCur = 0; axisCur < 3; axisCur++ )
			mid[axisCur] = (p1[axisCur] * dists[ptIndex] - p0[axisCur] * dists[ptIndex + 1]) / (dists[ptIndex] - dists[ptIndex + 1]);
		if ( exactAxialPlane ) mid[axialPlaneAxis] = axialPlaneOffset;
		Vec3Copy( mid, f->pts[f->ptCount] );
		Vec3Copy( mid, b->pts[b->ptCount] );
		f->ptCount++;
		b->ptCount++;
	}
#line 570
	assertMsg( f->ptCount <= maxPts, "%i, %i", f->ptCount, maxPts );
	assertMsg( b->ptCount <= maxPts, "%i, %i", b->ptCount, maxPts );
	assertWithInt( f->ptCount <= 1024, f->ptCount );
	assertWithInt( b->ptCount <= 1024, b->ptCount );
	*front = f;
	*back = b;
}

int GetTriSurfCount()
{
	return triGlob.surfCount;
}

void ForEachTriSurf( void (*callback)( triSurf_t *surf, bool selected ), triSurf_t *selectedSurf )
{
	int cellIdx, total;
	triSurf_t *surf, *next;
	total = TrisGetCellListCount();
	for ( cellIdx = 0; cellIdx < total; cellIdx++ )
	{
		for ( surf = triGlob.cellSurfs[cellIdx]; surf; surf = next )
		{
			next = surf->visGroupNext;
			callback( surf, surf == selectedSurf );
		}
	}
}

triSurf_t *AllocTriSurf( winding_t *w, triSurfProps_t *props )
{
	triSurf_t *surf;
	surf = new triSurf_t;
	memset( surf, 0, sizeof( *surf ) );
	surf->w = w;
	surf->props = props;
	triGlob.surfCount++;
	return surf;
}

triSurf_t *CopyTriSurf( const triSurf_t *surf )
{
	winding_t *w;
	triSurf_t *copy;
	w = CopyWinding( surf->w );
	copy = AllocTriSurf( w, surf->props );
	Vec3Copy( surf->mins, copy->mins );
	Vec3Copy( surf->maxs, copy->maxs );
#line 629
	sanityCheck( surf->holeCount == 0 );
	return copy;
}

static void GetWindingTexBounds( const winding_t *w, const triSurfProps_t *props, vec2_t mins, vec2_t maxs )
{
	vec2_t st;
#line 639
	assert( props->coalesceChain == NULL );
	ClearBounds2D( mins, maxs );
	for ( unsigned int pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		st[0] = Vec3Dot( w->pts[pointIndex], props->texVecs[0] ) + props->texVecs[0][3];
		st[1] = Vec3Dot( w->pts[pointIndex], props->texVecs[1] ) + props->texVecs[1][3];
		AddPointToBounds2D( st, mins, maxs );
	}
}

static triSurf_t *AddTriSurfToList( winding_t *w, triSurfProps_t *props, triSurf_t **listHead )
{
	triSurf_t *surf;
#line 688
	assert( listHead );
	surf = AllocTriSurf( w, props );
	surf->visGroupPrev = NULL;
	surf->visGroupNext = *listHead;
	if ( surf->visGroupNext ) surf->visGroupNext->visGroupPrev = surf;
	*listHead = surf;
	return surf;
}

static void SplitTriSurf_r( triSurf_t *surf, triSurf_t **listHead )
{
	triSurfProps_t *props;
	vec4_t splitPlane;
	winding_t *front;
	winding_t *back;
	triSurf_t *frontSurf;
	triSurf_t *backSurf;
	props = surf->props;
	if ( !FindTriSurfSplitPlane( surf->w, props, splitPlane ) ) return;
	ClipWindingEpsilon( surf->w, splitPlane, splitPlane[3], 0.1f, &front, &back, false );
#line 781
	assert( front );
	assert( back );
	FreeTriSurf( surf );
	frontSurf = AddTriSurfToList( front, props, listHead );
	SplitTriSurf_r( frontSurf, listHead );
	backSurf = AddTriSurfToList( back, props, listHead );
	SplitTriSurf_r( backSurf, listHead );
}

void UnlinkTriSurf( triSurf_t *surf, triSurf_t **listHead )
{
#line 795
	assert( surf );
	if ( surf->visGroupPrev ) surf->visGroupPrev->visGroupNext = surf->visGroupNext;
	else if ( listHead ) *listHead = surf->visGroupNext;
	if ( surf->visGroupNext ) surf->visGroupNext->visGroupPrev = surf->visGroupPrev;
	surf->visGroupPrev = NULL;
	surf->visGroupNext = NULL;
	UnlinkTriSurfFromGridTree( surf );
}

void FreeTriSurf( triSurf_t *surf )
{
	int holeIndex;
	if ( surf->visGroupNext ) surf->visGroupNext->visGroupPrev = surf->visGroupPrev;
	if ( surf->visGroupPrev ) surf->visGroupPrev->visGroupNext = surf->visGroupNext;
	else ReplaceTriSurfListHead( surf, surf->visGroupNext );
	if ( surf->w ) FreeWinding( surf->w );
	if ( triGlob.transientMode == TRIS_TRANSIENT_WORIG && surf->transient.wOrig ) FreeWinding( surf->transient.wOrig );
	if ( surf->holeCount )
	{
		for ( holeIndex = 0; holeIndex < surf->holeCount; holeIndex++ ) FreeWinding( surf->holes[holeIndex] );
		delete[] surf->holes;
	}
	delete surf;
	triGlob.surfCount--;
}

static void ReplaceTriSurfListHead( triSurf_t *from, triSurf_t *to )
{
	int cellIdx, cellCount;
	cellCount = TrisGetCellListCount();
	for ( cellIdx = 0; cellIdx < cellCount; cellIdx++ )
	{
		if ( triGlob.cellSurfs[cellIdx] == from )
		{
			triGlob.cellSurfs[cellIdx] = to;
			break;
		}
	}
}

triSurf_t *InsertTriSurfAfter( FixedWinding *fw, triSurfProps_t *props, triSurf_t *prev )
{
	winding_t *w;
	triSurf_t *surf;
#line 866
	assert( prev );
	w = FixedToWinding( fw );
	surf = AllocTriSurf( w, props );
	surf->fw = fw;
	surf->visGroupPrev = prev;
	surf->visGroupNext = prev->visGroupNext;
	prev->visGroupNext = surf;
	if ( surf->visGroupNext ) surf->visGroupNext->visGroupPrev = surf;
	return surf;
}

void FreeTriSurfProps()
{
	triPropsLink_t *chain;
	ClearCoalescedSurfPropsHash();
	while ( triGlob.propsList )
	{
		triSurfProps_t *next = triGlob.propsList->next;
		while ( triGlob.propsList->coalesceChain )
		{
			chain = triGlob.propsList->coalesceChain->next;
			delete triGlob.propsList->coalesceChain;
			triGlob.propsList->coalesceChain = chain;
		}
		delete triGlob.propsList;
		triGlob.propsList = next;
	}
}

bool TriPlanesMatch( const vec4_t plane0, const vec4_t plane1 )
{
	if ( Vec3Dot( plane0, plane1 ) < 0.999f ) return false;
	if ( fabs( plane0[3] - plane1[3] ) > 0.001f ) return false;
	return true;
}

bool TriSurfPropsMatch( const triSurfProps_t *props0, const triSurfProps_t *props1, const winding_t *w )
{
	unsigned int pointIdx;
	float dist;
	vec2_t wrapShift;
	if ( props0 == props1 ) return true;
	if ( props0->coalesceChain && props1->coalesceChain ) return CoalesceChainsMatch( props0->coalesceChain, props1->coalesceChain, w );
	if ( props0->coalesceChain || props1->coalesceChain ) return false;
	if ( props0->ds->mtlTex != props1->ds->mtlTex ) return false;
	if ( props0->ds->reflectionProbeIndex != props1->ds->reflectionProbeIndex ) return false;
	if ( props0->ds->primaryLightIndex != props1->ds->primaryLightIndex ) return false;
	if ( props0->lmapIndex != props1->lmapIndex ) return false;
	if ( props0->noDraw != props1->noDraw ) return false;
	if ( props0->twoSided != props1->twoSided ) return false;
	if ( s_compareSunShadowFlags && props0->ds->shadowFlags != props1->ds->shadowFlags ) return false;
	if ( Vec3Dot( props0->plane, props1->plane ) < 0.9f ) return false;
	if ( !(props1->ds->mtlTex->info.toolFlags & 0x80) ) Vec2Clear( wrapShift );
	else
	{
		wrapShift[0] = TexCoordWrapShift( w->pts[0], props0->texVecs[0], props1->texVecs[0] );
		wrapShift[1] = TexCoordWrapShift( w->pts[0], props0->texVecs[1], props1->texVecs[1] );
	}
	for ( pointIdx = 0; pointIdx < w->ptCount; pointIdx++ )
	{
		dist = Vec3Dot( w->pts[pointIdx], props1->plane ) - props1->plane[3];
		if ( dist * dist > 0.0001f ) return false;
		dist = Vec3Dot( w->pts[pointIdx], props0->plane ) - props0->plane[3];
		if ( dist * dist > 0.0001f ) return false;
		if ( !TexCoordsMatchAtPoint( w->pts[pointIdx], props0->texVecs[0], props1->texVecs[0], props1->ds->mtlTex->info.width, 0.5f, wrapShift[0] ) ) return false;
		if ( !TexCoordsMatchAtPoint( w->pts[pointIdx], props0->texVecs[1], props1->texVecs[1], props1->ds->mtlTex->info.height, 0.5f, wrapShift[1] ) ) return false;
		if ( props1->ds->mtlTex->info.gameFlags & 2 )
		{
			if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->lmapVecs[0], props1->lmapVecs[0], 1.0f / (1 << 20) ) ) return false;
			if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->lmapVecs[1], props1->lmapVecs[1], 1.0f / (1 << 20) ) ) return false;
		}
		if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->colorVecs[0], props1->colorVecs[0], 0.25f ) ) return false;
		if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->colorVecs[1], props1->colorVecs[1], 0.25f ) ) return false;
		if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->colorVecs[2], props1->colorVecs[2], 0.25f ) ) return false;
		if ( !TexVecsMatchAtPoint( w->pts[pointIdx], props0->colorVecs[3], props1->colorVecs[3], 0.25f ) ) return false;
	}
	return true;
}

static bool TexVecsMatchAtPoint( const vec3_t xyz, const float *vecs0, const float *vecs1, float epsilon )
{
	float delta;
	delta = Vec3Dot( xyz, vecs0 ) + vecs0[3];
	delta -= Vec3Dot( xyz, vecs1 ) + vecs1[3];
	if ( delta * delta <= epsilon ) return true;
	return false;
}

static float TexCoordWrapShift( const vec3_t xyz, const float *vecs0, const float *vecs1 )
{
	float delta;
	delta = TexCoordDelta( xyz, vecs0, vecs1 );
	return floor( delta + 0.5f );
}

static float TexCoordDelta( const vec3_t xyz, const float *vecs0, const float *vecs1 )
{
	float value0, value1, delta;
	value0 = Vec3Dot( xyz, vecs0 ) + vecs0[3];
	value1 = Vec3Dot( xyz, vecs1 ) + vecs1[3];
	delta = value0 - value1;
	return delta;
}

static bool TexCoordsMatchAtPoint( const vec3_t xyz, const float *vecs0, const float *vecs1, int texSize, float epsilon, float wrapShift )
{
	float dv, distance;
	dv = TexCoordDelta( xyz, vecs0, vecs1 ) - wrapShift;
	distance = fabs( dv ) * texSize;
	if ( distance <= epsilon ) return true;
	return false;
}

static bool CoalesceChainsMatch( const triPropsLink_t *chain0, const triPropsLink_t *chain1, const winding_t *w )
{
	int linkCount, rank;
	bool keep[64];
	const triPropsLink_t *link0, *map;
	linkCount = TriPropsLinkCount( chain0 );
	if ( linkCount != TriPropsLinkCount( chain1 ) ) return false;
	if ( linkCount > ARRAY_COUNT( keep ) ) return false;
	memset( keep, 0, sizeof( keep ) );
	for ( link0 = chain0; link0; link0 = link0->next )
	{
		for ( map = chain1, rank = 0; map; map = map->next, rank++ )
		{
			if ( keep[rank] ) continue;
			if ( TriSurfPropsMatch( link0->props, map->props, w ) )
			{
				keep[rank] = true;
				goto matchedLink;
			}
		}
		return false;
matchedLink:
		;
	}
	return true;
}

int TriPropsLinkCount( const triPropsLink_t *chain )
{
	int count;
	count = 0;
	while ( chain )
	{
		chain = chain->next;
		count++;
	}
	return count;
}

bool TriSurfPropsMatch( const triSurfProps_t *props0, const triSurfProps_t *props1, const FixedWinding *fw )
{
	winding_t *w;
	bool result;
	w = FixedToWinding( fw );
	result = TriSurfPropsMatch( props0, props1, w );
	FreeWinding( w );
	return result;
}

static void FilterTriWindingIntoTree( winding_t *w, triSurfProps_t *props, node_t *node, bool debug )
{
	plane_t *split;
	int side;
	winding_t *back;
	vec3_t normal;
	for ( ;; )
	{
		if ( node->cellnum != CELLNUM_UNKNOWN )
		{
			if ( node->cellnum != CELLNUM_SOLID )
			{
#line 894
				sanityCheckWithInt( node->cellnum >= 0, node->cellnum );
				AddTriSurfToList( w, props, &triGlob.cellSurfs[node->cellnum] );
			}
			else FreeWinding( w );
			return;
		}
#line 908
		assert( node->planenum != PLANENUM_LEAF );
		split = &mapplanes[node->planenum];
		side = WindingOnPlaneSide( w, split->normal, split->dist );
		if ( side == SIDE_ON )
		{
			if ( Vec3Dot( props->plane, split->normal ) > 0.0 ) side = SIDE_FRONT;
			else side = SIDE_BACK;
		}
		if ( side == SIDE_CROSS )
		{
			back = CopyWinding( w );
			Vec3Negate( split->normal, normal );
			ChopWindingInPlace( &back, normal, -split->dist, 0.1f );
			ChopWindingInPlace( &w, split->normal, split->dist, 0.1f );
			FilterTriWindingIntoTree( back, props, node->children[SIDE_BACK], debug );
			node = node->children[SIDE_FRONT];
		}
		else node = node->children[side];
	}
}

static void GetTriMaterialVertexColor( const mapDrawSurface_t *ds, byte color[4] )
{
	vec4_t colorTint;
	if ( GetTriMaterialLiteral( ds->mtlTex, "colorTint", colorTint ) )
		Byte4PackVertexColor( colorTint, color );
	else
		Byte4PackVertexColor( colorWhite, color );
}

static void EmitLayeredTriVerts( const winding_t *w, const winding_t *wOrig, int i0, int i1, int i2, int visGroupIndex, const triSurfProps_t *props, const triPropsLink_t *chain, LayeredMaterialDesc *desc, const vec4_t plane )
{
	int normalMapIndex;
	const triPropsLink_t *link;
	byte lmapIndex;
	int primaryLightIndex;
	const vec4_t *lmVecsPtr;
	float tcVecs[MTL_LAYER_LIMIT][2][4];
	byte vcBytes[4];
	byte reflectionProbeIndex;
	triVert_t *vertsPtr;
	byte weight[MTL_LAYER_LIMIT];
	int vertIndex;
	int layerIndex;
	if ( triGlob.triCount >= MAX_MAP_TRIANGLES )
		Error( "MAX_MAP_TRIANGLES (%i) exceeded\n", MAX_MAP_TRIANGLES );
	if ( triGlob.vertCount + 3 > MAX_MAP_VERTEXES )
		Error( "MAX_MAP_VERTEXES (%i) exceeded\n", MAX_MAP_VERTEXES );
	reflectionProbeIndex = 0;
	lmapIndex = props->lmapIndex;
	lmVecsPtr = props->lmapVecs;
	for ( layerIndex = 0, link = chain; layerIndex < desc->layerCount; layerIndex++, link = link->next )
	{
		Vec4Copy( link->props->texVecs[0], tcVecs[layerIndex][0] );
		Vec4Copy( link->props->texVecs[1], tcVecs[layerIndex][1] );
		if ( !(link->props->ds->mtlTex->info.toolFlags & 0x80) )
		{
			tcVecs[layerIndex][0][3] -= FastFloor( tcVecs[layerIndex][0][3] );
			tcVecs[layerIndex][1][3] -= FastFloor( tcVecs[layerIndex][1][3] );
		}
		if ( !reflectionProbeIndex ) reflectionProbeIndex = link->props->ds->reflectionProbeIndex;
	}
	vertsPtr = &triGlob.verts[triGlob.vertCount];
	Vec3Copy( wOrig->pts[i0], vertsPtr[0].xyz );
	Vec3Copy( wOrig->pts[i1], vertsPtr[1].xyz );
	Vec3Copy( wOrig->pts[i2], vertsPtr[2].xyz );
	for ( vertIndex = 0; vertIndex < 3; vertIndex++ )
	{
		Byte4SetRgba( weight, 255, 255, 255, 255 );
		for ( layerIndex = 0, link = chain; layerIndex < desc->layerCount; layerIndex++, link = link->next )
		{
			vertsPtr[vertIndex].st[layerIndex][0] = Vec3Dot( vertsPtr[vertIndex].xyz, tcVecs[layerIndex][0] ) + tcVecs[layerIndex][0][3];
			vertsPtr[vertIndex].st[layerIndex][1] = Vec3Dot( vertsPtr[vertIndex].xyz, tcVecs[layerIndex][1] ) + tcVecs[layerIndex][1][3];
			EvaluateTriVertexColor( link->props->colorVecs, vertsPtr[vertIndex].xyz, vcBytes );
			weight[layerIndex] = GetTriLayerBlendWeight( link->props->ds, vcBytes );
		}
		Byte4CopyRgbaToVertexColor( &weight[I_max( 0, desc->layerCount - 4 )], vertsPtr[vertIndex].color );
		vertsPtr[vertIndex].lmap[0] = Vec3Dot( vertsPtr[vertIndex].xyz, lmVecsPtr[0] ) + lmVecsPtr[0][3];
		vertsPtr[vertIndex].lmap[1] = Vec3Dot( vertsPtr[vertIndex].xyz, lmVecsPtr[1] ) + lmVecsPtr[1][3];
		Vec3Copy( plane, vertsPtr[vertIndex].normal );
		vertsPtr[vertIndex].smoothingGroup = chain->props->ds->cullgroup;
		if ( vertsPtr[vertIndex].lmap[0] < 0 ) vertsPtr[vertIndex].lmap[0] = 0;
		else if ( vertsPtr[vertIndex].lmap[0] > 1 ) vertsPtr[vertIndex].lmap[0] = 1;
		if ( vertsPtr[vertIndex].lmap[1] < 0 ) vertsPtr[vertIndex].lmap[1] = 0;
		else if ( vertsPtr[vertIndex].lmap[1] > 1 ) vertsPtr[vertIndex].lmap[1] = 1;
	}
	Vec3Copy( w->pts[i0], vertsPtr[0].xyz );
	Vec3Copy( w->pts[i1], vertsPtr[1].xyz );
	Vec3Copy( w->pts[i2], vertsPtr[2].xyz );
	primaryLightIndex = props->ds->primaryLightIndex;
	if ( primaryLightIndex == 256 ) primaryLightIndex = 0;
#line 1071
	assertWithInt( (primaryLightIndex >= 0 && primaryLightIndex < primaryLightCount) || primaryLightIndex == 0, primaryLightIndex );
	triGlob.tris[triGlob.triCount].visGroupIndex = visGroupIndex;
	triGlob.tris[triGlob.triCount].lmapIndex = lmapIndex;
	triGlob.tris[triGlob.triCount].reflectionProbeIndex = reflectionProbeIndex;
	triGlob.tris[triGlob.triCount].primaryLightIndex = primaryLightIndex;
	triGlob.tris[triGlob.triCount].castsSunShadow = props->ds->shadowFlags;
	triGlob.tris[triGlob.triCount].lyrMtlDesc = desc;
	triGlob.tris[triGlob.triCount].vertIndex[0] = triGlob.vertCount;
	triGlob.tris[triGlob.triCount].vertIndex[1] = triGlob.vertCount + 1;
	triGlob.tris[triGlob.triCount].vertIndex[2] = triGlob.vertCount + 2;
	for ( normalMapIndex = 0; normalMapIndex < desc->normalMapCount; normalMapIndex++ )
	{
		layerIndex = desc->normalMapLayers[normalMapIndex];
		Vec3Copy( tcVecs[layerIndex][0], triGlob.tris[triGlob.triCount].texVecs[layerIndex][0] );
		Vec3Copy( tcVecs[layerIndex][1], triGlob.tris[triGlob.triCount].texVecs[layerIndex][1] );
	}
	triGlob.triCount++;
	triGlob.vertCount += 3;
}

static void EmitTriVerts( const winding_t *w, const winding_t *wOrig, int i0, int i1, int i2, int visGroupIndex, const triSurfProps_t *props, const triSurfProps_t *texProps, const vec4_t plane )
{
	float texVecs[2][4];
	triVert_t *vert;
	int vertexIdx;
	int primaryLightIndex;
	if ( triGlob.triCount >= MAX_MAP_TRIANGLES )
		Error( "MAX_MAP_TRIANGLES (%i) exceeded\n", MAX_MAP_TRIANGLES );
	if ( triGlob.vertCount + 3 > MAX_MAP_VERTEXES )
		Error( "MAX_MAP_VERTEXES (%i) exceeded\n", MAX_MAP_VERTEXES );
	Vec4Copy( texProps->texVecs[0], texVecs[0] );
	Vec4Copy( texProps->texVecs[1], texVecs[1] );
	if ( !(texProps->ds->mtlTex->info.toolFlags & 0x80) )
	{
		texVecs[0][3] -= FastFloor( texVecs[0][3] );
		texVecs[1][3] -= FastFloor( texVecs[1][3] );
	}
	vert = &triGlob.verts[triGlob.vertCount];
	Vec3Copy( wOrig->pts[i0], vert[0].xyz );
	Vec3Copy( wOrig->pts[i1], vert[1].xyz );
	Vec3Copy( wOrig->pts[i2], vert[2].xyz );
	for ( vertexIdx = 0; vertexIdx < 3; vertexIdx++ )
	{
		vert[vertexIdx].st[0][0] = Vec3Dot( vert[vertexIdx].xyz, texVecs[0] ) + texVecs[0][3];
		vert[vertexIdx].st[0][1] = Vec3Dot( vert[vertexIdx].xyz, texVecs[1] ) + texVecs[1][3];
		vert[vertexIdx].lmap[0] = Vec3Dot( vert[vertexIdx].xyz, props->lmapVecs[0] ) + props->lmapVecs[0][3];
		vert[vertexIdx].lmap[1] = Vec3Dot( vert[vertexIdx].xyz, props->lmapVecs[1] ) + props->lmapVecs[1][3];
		Vec3Copy( plane, vert[vertexIdx].normal );
		vert[vertexIdx].smoothingGroup = texProps->ds->cullgroup;
		EvaluateTriVertexColor( texProps->colorVecs, vert[vertexIdx].xyz, vert[vertexIdx].color );
		if ( vert[vertexIdx].lmap[0] < 0 ) vert[vertexIdx].lmap[0] = 0;
		else if ( vert[vertexIdx].lmap[0] > 1 ) vert[vertexIdx].lmap[0] = 1;
		if ( vert[vertexIdx].lmap[1] < 0 ) vert[vertexIdx].lmap[1] = 0;
		else if ( vert[vertexIdx].lmap[1] > 1 ) vert[vertexIdx].lmap[1] = 1;
	}
	Vec3Copy( w->pts[i0], vert[0].xyz );
	Vec3Copy( w->pts[i1], vert[1].xyz );
	Vec3Copy( w->pts[i2], vert[2].xyz );
	primaryLightIndex = props->ds->primaryLightIndex;
	if ( primaryLightIndex == 256 ) primaryLightIndex = 0;
#line 1148
	assertWithInt( (primaryLightIndex >= 0 && primaryLightIndex < primaryLightCount) || primaryLightIndex == 0, primaryLightIndex );
	triGlob.tris[triGlob.triCount].visGroupIndex = visGroupIndex;
	triGlob.tris[triGlob.triCount].lmapIndex = props->lmapIndex;
	triGlob.tris[triGlob.triCount].reflectionProbeIndex = texProps->ds->reflectionProbeIndex;
	triGlob.tris[triGlob.triCount].primaryLightIndex = primaryLightIndex;
	triGlob.tris[triGlob.triCount].castsSunShadow = props->ds->shadowFlags;
	triGlob.tris[triGlob.triCount].lyrMtlDesc = GetLayeredMaterialDesc( &texProps->ds->mtlTex, 1 );
	triGlob.tris[triGlob.triCount].vertIndex[0] = triGlob.vertCount;
	triGlob.tris[triGlob.triCount].vertIndex[1] = triGlob.vertCount + 1;
	triGlob.tris[triGlob.triCount].vertIndex[2] = triGlob.vertCount + 2;
	Vec3Copy( texVecs[0], triGlob.tris[triGlob.triCount].texVecs[0][0] );
	Vec3Copy( texVecs[1], triGlob.tris[triGlob.triCount].texVecs[0][1] );
	triGlob.triCount++;
	triGlob.vertCount += 3;
}

static const triPropsLink_t *EmitTriMaterialChain( const winding_t *w, const winding_t *wOrig, int i0, int i1, int i2, int visGroupIndex, const triSurfProps_t *props, const triPropsLink_t *chain, bool allowSpecialBlend, const vec4_t plane )
{
	MaterialRaw *lmapInfo;
	const MaterialRaw *materials[MTL_LAYER_LIMIT];
	const triPropsLink_t *chains[MTL_LAYER_LIMIT];
	const triPropsLink_t *link;
	int layerCount;
	int limit;
	LayeredMaterialDesc *description;
	if ( assembleTrisContext->type == 1 )
	{
		EmitTriVerts( w, wOrig, i0, i1, i2, visGroupIndex, props, chain->props, plane );
		return chain->next;
	}
#line 1184
	assert( chain->props->coalesceChain == NULL );
	lmapInfo = chain->props->ds->lightmapInfo;
	for ( link = chain, layerCount = 0; link && layerCount < MTL_LAYER_LIMIT && link->props->ds->lightmapInfo == lmapInfo; link = link->next, layerCount++ )
	{
		materials[layerCount] = link->props->ds->mtlTex;
		chains[layerCount] = link->next;
	}
	limit = Material_GetLayerLimit( materials, layerCount, allowSpecialBlend );
	if ( limit == 1 )
	{
		EmitTriVerts( w, wOrig, i0, i1, i2, visGroupIndex, props, chain->props, plane );
		return chains[0];
	}
	description = GetLayeredMaterialDesc( materials, limit );
	EmitLayeredTriVerts( w, wOrig, i0, i1, i2, visGroupIndex, props, chain, description, plane );
	return chains[limit - 1];
}

static void EmitTesselatedTri( const winding_t *w, const winding_t *wOrig, const triSurfProps_t *props, int i0, int i1, int i2, int visGroupIndex )
{
	vec4_t plane;
#line 1222
	assert( w );
	assert( wOrig );
	assert( props );
	if ( !PlaneFromPoints( plane, w->pts[i0], w->pts[i1], w->pts[i2] ) ) return;
	if ( props->coalesceChain )
		EmitTriVertsFromChain( w, wOrig, i0, i1, i2, visGroupIndex, props, props->coalesceChain, plane );
	else
		EmitTriVerts( w, wOrig, i0, i1, i2, visGroupIndex, props, props, plane );
}

static triSurfProps_t *AllocTriSurfPropsForDrawSurf( const vec4_t plane, mapDrawSurface_t *ds, const vec4_t texVecs[2], const vec4_t lmapVecs[2], const vec4_t colorVecs[4] )
{
	triSurfProps_t *props;
#line 1463
	assert( plane );
	assert( ds );
	assert( texVecs );
	assert( lmapVecs );
	assert( colorVecs );
	assert( ds->reflectionProbeIndex != REFLECTION_PROBE_INVALID );
	props = new triSurfProps_t;
	props->ds = ds;
	props->lyrMtlDescIndex = -1;
	props->lmapIndex = LIGHTMAP_NONE;
	props->gridSize = ds->mtlTex->info.tessSize;
	if ( props->gridSize == 0.0 ) props->gridSize = subdivisions;
	props->twoSided = true;
	props->noDraw = (ds->mtlTex->info.surfaceFlags & SURF_NODRAW) ? 1 : 0;
	Vec4Copy( plane, props->plane );
	Vec4Copy( texVecs[0], props->texVecs[0] );
	Vec4Copy( texVecs[1], props->texVecs[1] );
	Vec4Copy( lmapVecs[0], props->lmapVecs[0] );
	Vec4Copy( lmapVecs[1], props->lmapVecs[1] );
	Vec4Copy( colorVecs[0], props->colorVecs[0] );
	Vec4Copy( colorVecs[1], props->colorVecs[1] );
	Vec4Copy( colorVecs[2], props->colorVecs[2] );
	Vec4Copy( colorVecs[3], props->colorVecs[3] );
	props->coalesceChain = NULL;
	props->next = triGlob.propsList;
	triGlob.propsList = props;
	if ( !(ds->mtlTex->info.toolFlags & 0x80) )
	{
		props->texVecs[0][3] -= FastFloor( props->texVecs[0][3] );
		props->texVecs[1][3] -= FastFloor( props->texVecs[1][3] );
	}
	return props;
}

triSurfProps_t *CopyTriSurfProps( const triSurfProps_t *props )
{
	triSurfProps_t *copy;
#line 1508
	assert( props );
	copy = new triSurfProps_t;
	if ( !copy ) Error( "Out of memory: couldn't allocate %i bytes for surface properties\n", sizeof( *copy ) );
	*copy = *props;
	copy->coalesceChain = CopyTriPropsLinkChain( props->coalesceChain );
	copy->next = triGlob.propsList;
	triGlob.propsList = copy;
	return copy;
}

static bool LUDecomposition( double a[3][3], int permutation[3] )
{
	int		j;
	double	scaling[3];
	int		k;
	double	sum;
	double	biggest;
	double	temp;
	int		row;
	double	pivotInv;
	int		best;
	double	swapVal;

	for ( row = 0; row < 3; row++ )
	{
		biggest = 0.0;
		for ( j = 0; j < 3; j++ )
		{
			temp = fabs( a[row][j] );
			if ( biggest < temp )
				biggest = temp;
		}
		if ( biggest == 0.0 )
			return false;
		scaling[row] = 1.0 / biggest;
	}
	best = 0;
	for ( j = 0; ; )
	{
		for ( row = 0; row < j; row++ )
		{
			sum = a[row][j];
			for ( k = 0; k < row; k++ )
				sum -= a[row][k] * a[k][j];
			a[row][j] = sum;
		}
		biggest = 0.0;
		for ( row = j; row < 3; row++ )
		{
			sum = a[row][j];
			for ( k = 0; k < j; k++ )
				sum -= a[row][k] * a[k][j];
			a[row][j] = sum;
			temp = fabs( sum ) * scaling[row];
			if ( biggest < temp )
			{
				biggest = temp;
				best = row;
			}
		}
		if ( a[best][j] == 0.0 )
			return false;
		if ( j != best )
		{
			for ( k = 0; k < 3; k++ )
			{
				swapVal = a[best][k];
				a[best][k] = a[j][k];
				a[j][k] = swapVal;
			}
			scaling[best] = scaling[j];
		}
		permutation[j] = best;
		if ( j == 2 )
			return true;
		pivotInv = 1.0 / a[j][j];
		for ( row = j + 1; row < 3; row++ )
			a[row][j] *= pivotInv;
		j++;
	}
}

static void SolveEquations( const double originalMatrix[3][3], const double matrix[3][3], const int permutation[3], float x, float y, float z, float solution[4], int xIndex, int yIndex, int zIndex )
{
	double	vector[3];
	double	originalVector[3];

	if ( x == y && x == z )
	{
		solution[0] = 0;
		solution[1] = 0;
		solution[2] = 0;
		solution[3] = x;
		return;
	}
	vector[0] = x;
	vector[1] = y;
	vector[2] = z;
	originalVector[0] = x;
	originalVector[1] = y;
	originalVector[2] = z;
	LUBackSubstitution( matrix, permutation, vector );
	ImproveAnswer( originalMatrix, matrix, permutation, originalVector, vector );
	solution[xIndex] = (float)vector[0];
	solution[yIndex] = (float)vector[1];
	solution[zIndex] = 0.0f;
	solution[3] = (float)vector[2];
}

static void LUBackSubstitution( const double matrix[3][3], const int permutation[3], double vector[3] )
{
	int		nonzero;
	int		row;
	int		c;
	double	sum;

	nonzero = -1;
	for ( row = 0; row < 3; row++ )
	{
		sum = vector[permutation[row]];
		vector[permutation[row]] = vector[row];
		if ( nonzero >= 0 )
		{
			for ( c = nonzero; c <= row - 1; c++ )
				sum -= matrix[row][c] * vector[c];
		}
		else if ( sum != 0.0 )
		{
			nonzero = row;
		}
		vector[row] = sum;
	}
	for ( row = 2; row >= 0; row-- )
	{
		sum = vector[row];
		for ( c = row + 1; c < 3; c++ )
			sum -= matrix[row][c] * vector[c];
		vector[row] = sum / matrix[row][row];
	}
}

static void ImproveAnswer( const double originalMatrix[3][3], const double matrix[3][3], const int permutation[3], const double originalVector[3], double solution[3] )
{
	double residList[3];
	int rowIndex;
	int column;
	for ( rowIndex = 0; rowIndex < 3; rowIndex++ )
	{
		residList[rowIndex] = -originalVector[rowIndex];
		for ( column = 0; column < 3; column++ ) residList[rowIndex] += originalMatrix[rowIndex][column] * solution[column];
	}
	LUBackSubstitution( matrix, permutation, residList );
	for ( rowIndex = 0; rowIndex < 3; rowIndex++ ) solution[rowIndex] -= residList[rowIndex];
}

#line 1664
static int NextEntityWithTriSurfs( const AssemblyContext *context, int entityIndex );
// Not called by this tool; only its assertion messages end up in the binary.
static int FindWindingCell_r( winding_t *w, const triSurfProps_t *props, node_t *node )
{
	plane_t			*plane;
	int				side;
	winding_t		*chopped;
	int				frontCell;
	int				backCell;
	vec3_t			backNormal;

	if ( node->cellnum != CELLNUM_UNKNOWN )
		return node->cellnum;
	assert( node->planenum != PLANENUM_LEAF );
	plane = &mapplanes[node->planenum];
	side = WindingOnPlaneSide( w, plane->normal, plane->dist );

	if ( side == SIDE_ON )
	{
		if ( DotProduct( props->plane, plane->normal ) > 0 )
			side = SIDE_FRONT;
		else
			side = SIDE_BACK;
	}

	if ( side == SIDE_FRONT )
		return FindWindingCell_r( w, props, node->children[0] );
	if ( side == SIDE_BACK )
		return FindWindingCell_r( w, props, node->children[1] );

	assert( side == SIDE_CROSS );
	chopped = CopyWinding( w );
	ChopWindingInPlace( &chopped, plane->normal, plane->dist, 0.1f );
	frontCell = FindWindingCell_r( chopped, props, node->children[0] );
	FreeWinding( chopped );
	if ( frontCell == CELLNUM_UNKNOWN )
		return CELLNUM_UNKNOWN;
	chopped = CopyWinding( w );
	Vec3Negate( plane->normal, backNormal );
	ChopWindingInPlace( &chopped, backNormal, -plane->dist, 0.1f );
	backCell = FindWindingCell_r( chopped, props, node->children[1] );
	FreeWinding( chopped );
	if ( frontCell != backCell && backCell != CELLNUM_SOLID )
	{
		if ( frontCell == CELLNUM_SOLID )
			return backCell;
		return CELLNUM_UNKNOWN;
	}
	return frontCell;
}

static bool AddTriSurfToReorder( const AssemblyContext *context, const DiskTriangleSoup *triSurf, int *indices, unsigned int *indexCount, unsigned int *vertCount );
static void PrintTriTriangleError( int type, const mapDrawSurface_t *ds, const float *triPositions, const char *message )
{
	winding_t w;
	w.ptCount = 3;
	Vec3Copy( triPositions, w.pts[0] );
	Vec3Copy( triPositions + 3, w.pts[1] );
	Vec3Copy( triPositions + 6, w.pts[2] );
	PrintWindingMapError( type, &w, ds->mapName, ds->entitynum, ds->brushnum, "%s", message );
}

static void PrintTriSurfPropsError( int type, triSurf_t *surf, const mapDrawSurface_t *ds, const char *message )
{
	PrintWindingMapError( type, surf->w, ds->mapName, ds->entitynum, ds->brushnum, "%s", message );
}

static void PrintTriSurfError( int type, triSurf_t *surf, const char *message )
{
	const triPropsLink_t *chain;
	const mapDrawSurface_t *ds;
	if ( surf->props->coalesceChain )
	{
		chain = surf->props->coalesceChain;
		for ( ;; )
		{
#line 1883
			assert( chain );
			if ( SurfaceHasLightmap( chain->props ) )
			{
				ds = chain->props->ds;
				break;
			}
			chain = chain->next;
		}
	}
	else
	{
		assert( SurfaceHasLightmap( surf->props ) );
		ds = surf->props->ds;
	}
	PrintWindingMapError( type, surf->w, ds->mapName, ds->entitynum, ds->brushnum, "%s", message );
}

static bool ValidateTriSurfTextureScale( triSurf_t *surf, const triSurfProps_t *props )
{
	int axis;
	float length[2];
	for ( axis = 0; axis < 2; axis++ )
	{
		length[axis] = Vec3Length( props->texVecs[axis] );
		if ( length[axis] > 1.001f )
		{
			PrintTriSurfPropsError( 0, surf, props->ds, "Texture repeats too many times." );
			return false;
		}
	}
	return true;
}

static bool ValidateTriSurfLightmapProjection( triSurf_t *surf, const vec4_t lmapVecs[2] )
{
	int axis;
	float len[2];
	vec3_t normal;
	float d;
	for ( axis = 0; axis < 2; axis++ )
	{
		len[axis] = Vec3Length( lmapVecs[axis] );
		if ( len[axis] == 0.0 )
		{
			PrintTriSurfError( 0, surf, "Lightmap coordinates don't change in at least one direction; try the LMAP or NATURAL buttons in the surface dialog." );
			return false;
		}
		if ( len[axis] > 1.001f / LIGHTMAP_SIZE && WindingProjectionExceedsSpan( surf->w, lmapVecs[axis], LIGHTMAP_SIZE, 2.0f ) )
		{
			PrintTriSurfError( 0, surf, "Lightmap uses more than one pixel per inch." );
			return false;
		}
	}
	Vec3Cross( lmapVecs[0], lmapVecs[1], normal );
	d = Vec3Dot( normal, surf->props->plane );
	if ( I_fabs( d ) < (float)(len[0] * 0.001f * len[1]) )
	{
		PrintTriSurfError( 0, surf, "Lightmap coordinates are degenerate; try the LMAP or NATURAL buttons in the surface dialog." );
		return false;
	}
	return true;
}

static bool GetTriMaterialLiteral( const MaterialRaw *material, const char *name, vec4_t literal )
{
	const MaterialLiteralDefRaw *table;
	const char *literalString;
	unsigned int literalNum;
	table = Material_GetLiteralTable( material );
	for ( literalNum = 0; literalNum < material->literalCount; literalNum++ )
	{
		literalString = Material_GetString( material, table[literalNum].nameOffset );
		if ( !strcmp( literalString, name ) )
		{
			Vec4Copy( table[literalNum].literal, literal );
			return true;
		}
	}
	return false;
}

static void Tris_EmitWindingAsDrawSurf( tree_t *tree, winding_t *w, const vec4_t plane, mapDrawSurface_t *ds, const vec4_t texVecs[2], const vec4_t lmapVecs[2], const vec4_t colorVecs[4] )
{
	bool debug;
	triSurfProps_t *props;
	if ( (ds->mtlTex->info.toolFlags & 0x70) != 0x10 && Vec4Compare( colorVecs[3], vec4_origin ) ) return;
	debug = false;
	w = ClipWindingHullToOpaqueBrushes( w, ds, plane );
	if ( !w ) return;
	props = AllocTriSurfPropsForDrawSurf( plane, ds, texVecs, lmapVecs, colorVecs );
	Tris_EmitWinding( tree, w, props, ds, debug );
}

static void Tris_EmitWinding( tree_t *tree, winding_t *w, triSurfProps_t *props, const mapDrawSurface_t *ds, bool debug )
{
	if ( ds->lightmapPlaneNum >= 0 )
		AddTriSurfToList( w, props, &triGlob.cellSurfs[numCells + ds->lightmapPlaneNum] );
	else if ( entity_num > 0 )
		AddTriSurfToList( w, props, &triGlob.cellSurfs[0] );
	else
		FilterTriWindingIntoTree( w, props, tree->headnode, debug );
}

static bool DeriveTextureVectors( const mapDrawSurface_t *ds, const float *planeNormal, const float *triPositions, const float *texCoords, float texVecs[2][4], const float *lmapCoords, float lmapVecs[2][4], const byte *colors, float colorVecs[4][4] )
{
	int		dropIndex;
	int		axis0;
	int		vAxisIdx;
	double	matrix[3][3];
	double	factor[3][3];
	int		permutation[3];

	dropIndex = 0;
	if ( fabs( planeNormal[1] ) > fabs( planeNormal[0] ) )
		dropIndex = 1;
	if ( fabs( planeNormal[2] ) > fabs( planeNormal[dropIndex] ) )
		dropIndex = 2;
	axis0 = ~dropIndex & 1;
	vAxisIdx = ~dropIndex & 2;
	matrix[0][0] = triPositions[axis0];
	matrix[0][1] = triPositions[vAxisIdx];
	matrix[0][2] = 1.0;
	matrix[1][0] = triPositions[axis0 + 3];
	matrix[1][1] = triPositions[vAxisIdx + 3];
	matrix[1][2] = 1.0;
	matrix[2][0] = triPositions[axis0 + 6];
	matrix[2][1] = triPositions[vAxisIdx + 6];
	matrix[2][2] = 1.0;
	memcpy( factor, matrix, sizeof( factor ) );
	if ( !LUDecomposition( factor, permutation ) )
	{
		PrintTriTriangleError( 0, ds, triPositions, "Degenerate triangle (ie, point or line)." );
		return false;
	}
	if ( texCoords )
	{
		SolveEquations( matrix, factor, permutation, texCoords[0], texCoords[2], texCoords[4], texVecs[0], axis0, vAxisIdx, dropIndex );
		SolveEquations( matrix, factor, permutation, texCoords[1], texCoords[3], texCoords[5], texVecs[1], axis0, vAxisIdx, dropIndex );
	}
	if ( lmapCoords )
	{
		SolveEquations( matrix, factor, permutation, lmapCoords[0], lmapCoords[2], lmapCoords[4], lmapVecs[0], axis0, vAxisIdx, dropIndex );
		SolveEquations( matrix, factor, permutation, lmapCoords[1], lmapCoords[3], lmapCoords[5], lmapVecs[1], axis0, vAxisIdx, dropIndex );
	}
	if ( colors )
	{
		SolveEquations( matrix, factor, permutation, colors[0], colors[4], colors[8], colorVecs[0], axis0, vAxisIdx, dropIndex );
		SolveEquations( matrix, factor, permutation, colors[1], colors[5], colors[9], colorVecs[1], axis0, vAxisIdx, dropIndex );
		SolveEquations( matrix, factor, permutation, colors[2], colors[6], colors[10], colorVecs[2], axis0, vAxisIdx, dropIndex );
		SolveEquations( matrix, factor, permutation, colors[3], colors[7], colors[11], colorVecs[3], axis0, vAxisIdx, dropIndex );
	}
	return true;
}

static void ValidateTriSurf( triSurf_t *surf, bool selected )
{
	const triPropsLink_t *chain;
	vec2_t bounds[2];
	int width;
	int height;
	if ( surf->props->coalesceChain )
	{
		for ( chain = surf->props->coalesceChain; chain; chain = chain->next )
		{
			if ( !ValidateTriSurfTextureScale( surf, chain->props ) )
			{
				FreeTriSurf( surf );
				return;
			}
		}
	}
	else if ( !ValidateTriSurfTextureScale( surf, surf->props ) )
	{
		FreeTriSurf( surf );
		return;
	}
	if ( !SurfaceHasLightmap( surf->props ) ) return;
	if ( !ValidateTriSurfLightmapProjection( surf, surf->props->lmapVecs ) )
	{
		FreeTriSurf( surf );
		return;
	}
	WindingLightmapBounds( surf->props->lmapVecs, surf->w, bounds );
	width = LightmapPixelExtent( bounds[0][0], bounds[1][0] );
	height = LightmapPixelExtent( bounds[0][1], bounds[1][1] );
	if ( width > LIGHTMAP_SIZE || height > LIGHTMAP_SIZE )
	{
		PrintTriSurfError( 0, surf, va( "Lightmap for surface needs to be %ix%i, which is larger than %ix%i; try multiplying sampleScale by at least %.1lf", width, height, LIGHTMAP_SIZE, LIGHTMAP_SIZE, ceil( (float)( I_fmax( width * (1.0 / LIGHTMAP_SIZE), height * (1.0 / LIGHTMAP_SIZE) ) * 10.0 / sampleScale ) ) * 0.1f ) );
		FreeTriSurf( surf );
	}
}

bool PointIsOnWindingPlane( const vec3_t point, const winding_t *w, const vec4_t plane )
{
	vec4_t pl;
	float epsilon;
#line 2368
	assert( w );
	assert( w->ptCount == 3 );
	epsilon = 0.025f;
	if ( I_fabs( Vec3Dot( plane, point ) - plane[3] ) > epsilon ) return false;
	TrisEdgePlane( w->pts[0], w->pts[1], plane, pl );
	if ( Vec3Dot( pl, point ) - pl[3] < -epsilon ) return false;
	TrisEdgePlane( w->pts[1], w->pts[2], plane, pl );
	if ( Vec3Dot( pl, point ) - pl[3] > epsilon ) return false;
	TrisEdgePlane( w->pts[2], w->pts[0], plane, pl );
	if ( Vec3Dot( pl, point ) - pl[3] > epsilon ) return false;
	return true;
}

static void TrisEdgePlane( const vec3_t p0, const vec3_t p1, const vec3_t normal, vec4_t plane )
{
	vec3_t delta;
	Vec3Sub( p1, p0, delta );
	Vec3Cross( normal, delta, plane );
	Vec3Normalize( plane );
	plane[3] = Vec3Dot( plane, p0 );
}

static void Tris_FindPatchWindings( mapDrawSurface_t *ds, tree_t *tree )
{
	int			m;
	mesh_t		*tessellatedMesh;
	int			vertIdx2;
	vec4_t		triPlane[2];
	vec2_t		lightmapCoords[3];
	float		lmapVecs[2][2][4];
	float		texVecs[2][2][4];
	float		colorVecs[2][4][4];
	vec2_t		st[3];
	int			vertIdx0;
	byte		surfaceColor[4];
	bool		failed;
	mesh_t		base;
	int			vertIdx1;
	int			column;
	mesh_t		*mesh;
	byte		vertColors[3][4];
	winding_t	*w[2];

	base.width = ds->u.patch.width;
	base.height = ds->u.patch.height;
	base.verts = ds->verts;
	tessellatedMesh = SubdivideMesh( base, ds->u.patch.subdivisions, 999.0f, NULL, NULL );
	PutMeshOnCurve( *tessellatedMesh );
	mesh = RemoveLinearMeshColumnsRows( tessellatedMesh, NULL, NULL );
	FreeMesh( tessellatedMesh );
	GetTriMaterialVertexColor( ds, surfaceColor );
	for ( column = 0; column < mesh->width - 1; column++ )
	{
		for ( m = 0; m < mesh->height - 1; m++ )
		{
			w[0] = AllocWinding( 4 );
			w[0]->ptCount = 3;
			vertIdx0 = ( m + 1 ) * mesh->width + column;
			vertIdx1 = ( m + 1 ) * mesh->width + column + 1;
			vertIdx2 = m * mesh->width + column + 1;
			Vec3Copy( mesh->verts[vertIdx0].xyz, w[0]->pts[0] );
			Vec2Copy( mesh->verts[vertIdx0].st, st[0] );
			Vec2Copy( mesh->verts[vertIdx0].lightmap, lightmapCoords[0] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx0].color[3], vertColors[0] );
			Vec3Copy( mesh->verts[vertIdx1].xyz, w[0]->pts[1] );
			Vec2Copy( mesh->verts[vertIdx1].st, st[1] );
			Vec2Copy( mesh->verts[vertIdx1].lightmap, lightmapCoords[1] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx1].color[3], vertColors[1] );
			Vec3Copy( mesh->verts[vertIdx2].xyz, w[0]->pts[2] );
			Vec2Copy( mesh->verts[vertIdx2].st, st[2] );
			Vec2Copy( mesh->verts[vertIdx2].lightmap, lightmapCoords[2] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx2].color[3], vertColors[2] );
			failed = !PlaneFromPoints( triPlane[0], w[0]->pts[0], w[0]->pts[1], w[0]->pts[2] );
			if ( failed || !DeriveTextureVectors( ds, triPlane[0], w[0]->pts[0], st[0], texVecs[0], lightmapCoords[0], lmapVecs[0], vertColors[0], colorVecs[0] ) )
			{
				FreeWinding( w[0] );
				w[0] = NULL;
			}
			else RecenterTextureVectorOffsets( lmapVecs[0] );

			w[1] = AllocWinding( 3 );
			w[1]->ptCount = 3;
			vertIdx0 = m * mesh->width + column + 1;
			vertIdx1 = m * mesh->width + column;
			vertIdx2 = ( m + 1 ) * mesh->width + column;
			Vec3Copy( mesh->verts[vertIdx0].xyz, w[1]->pts[0] );
			Vec2Copy( mesh->verts[vertIdx0].st, st[0] );
			Vec2Copy( mesh->verts[vertIdx0].lightmap, lightmapCoords[0] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx0].color[3], vertColors[0] );
			Vec3Copy( mesh->verts[vertIdx1].xyz, w[1]->pts[1] );
			Vec2Copy( mesh->verts[vertIdx1].st, st[1] );
			Vec2Copy( mesh->verts[vertIdx1].lightmap, lightmapCoords[1] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx1].color[3], vertColors[1] );
			Vec3Copy( mesh->verts[vertIdx2].xyz, w[1]->pts[2] );
			Vec2Copy( mesh->verts[vertIdx2].st, st[2] );
			Vec2Copy( mesh->verts[vertIdx2].lightmap, lightmapCoords[2] );
			GetTriVertexColor( ds, surfaceColor, mesh->verts[vertIdx2].color[3], vertColors[2] );
			failed = !PlaneFromPoints( triPlane[1], w[1]->pts[0], w[1]->pts[1], w[1]->pts[2] );
			if ( failed || !DeriveTextureVectors( ds, triPlane[1], w[1]->pts[0], st[0], texVecs[1], lightmapCoords[0], lmapVecs[1], vertColors[0], colorVecs[1] ) )
			{
				FreeWinding( w[1] );
				w[1] = NULL;
			}
			else RecenterTextureVectorOffsets( lmapVecs[1] );

			if ( w[0] && w[1] && PatchTrianglesCanMerge( ds, w, triPlane, texVecs, lmapVecs, colorVecs ) )
			{
				Vec3Copy( w[1]->pts[1], w[0]->pts[3] );
				w[0]->ptCount = 4;
				FreeWinding( w[1] );
				w[1] = NULL;
			}
			if ( w[0] ) Tris_EmitWindingAsDrawSurf( tree, w[0], triPlane[0], ds, texVecs[0], lmapVecs[0], colorVecs[0] );
			if ( w[1] ) Tris_EmitWindingAsDrawSurf( tree, w[1], triPlane[1], ds, texVecs[1], lmapVecs[1], colorVecs[1] );
		}
	}
	FreeMesh( mesh );
}

static void RecenterTextureVectorOffsets( vec4_t texVecs[2] )
{
	texVecs[0][3] -= floor( (float)(texVecs[0][3] * 512.0) ) * (1.0 / 512);
	texVecs[1][3] -= floor( (float)(texVecs[1][3] * 512.0) ) * (1.0 / 512);
}

static bool PatchTrianglesCanMerge( const mapDrawSurface_t *ds, winding_t *const w[2], const vec4_t plane[2], const vec4_t texVecs[2][2], const vec4_t lmapVecs[2][2], const vec4_t colorVecs[2][4] )
{
	if ( !WindingsSharePlane( w[0], plane[0], plane[0][3], w[1], plane[1], plane[1][3] ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], texVecs[0][0], texVecs[1][0], ds->mtlTex->info.width ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], texVecs[0][1], texVecs[1][1], ds->mtlTex->info.height ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], lmapVecs[0][0], lmapVecs[1][0], LIGHTMAP_SIZE ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], lmapVecs[0][1], lmapVecs[1][1], LIGHTMAP_SIZE ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], colorVecs[0][0], colorVecs[1][0], 1.0f / 255 ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], colorVecs[0][1], colorVecs[1][1], 1.0f / 255 ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], colorVecs[0][2], colorVecs[1][2], 1.0f / 255 ) ) return false;
	if ( !TexVecsEquivalentOnWindings( w[0], w[1], colorVecs[0][3], colorVecs[1][3], 1.0f / 255 ) ) return false;
	return true;
}

static bool TexVecsEquivalentOnWindings( const winding_t *w0, const winding_t *w1, const float *vecs0, const float *vecs1, float texSize )
{
	return TexVecsEquivalent( w0, vecs0, vecs1, texSize ) && TexVecsEquivalent( w1, vecs0, vecs1, texSize );
}

static bool TexVecsEquivalent( const winding_t *w, const float *vecs0, const float *vecs1, float texSize )
{
	int		pointIndex;
	float	len[2];
	float	score;

	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		len[0] = Vec3Dot( w->pts[pointIndex], vecs0 ) + vecs0[3];
		len[1] = Vec3Dot( w->pts[pointIndex], vecs1 ) + vecs1[3];
		score = I_fabs( len[1] - len[0] );
		if ( score * texSize > 0.001f )
			return false;
	}
	return true;
}

static void GetTriVertexColor( const mapDrawSurface_t *ds, const byte materialColor[4], byte alpha, byte color[4] )
{
	if ( (ds->toolFlags & 0x70) == 0x60 )
	{
		color[2] = (materialColor[2] * alpha + 127) / 255;
		color[1] = (materialColor[1] * alpha + 127) / 255;
		color[0] = (materialColor[0] * alpha + 127) / 255;
		color[3] = 255;
	}
	else
	{
		Byte4Copy( materialColor, color );
		color[3] = alpha;
	}
}

static void Tris_FindIndexedMeshWindings( mapDrawSurface_t *ds, tree_t *tree )
{
	int i;
	int m;
	int pIdx;
	winding_t *w;
	byte cur[4];
	byte sIdx[3][4];
	vec2_t st[3];
	vec2_t midPt[3];
	vec4_t plane;
	vec4_t texVecs[2];
	vec4_t lmapVecs[2];
	vec4_t colorVecs[4];
	GetTriMaterialVertexColor( ds, cur );
	for ( i = 0; i < ds->u.triSoup.indexCount; i += 3 )
	{
		w = AllocWinding( 4 );
		w->ptCount = 3;
		for ( m = 0; m < 3; m++ )
		{
			pIdx = ds->u.triSoup.indexes[i + m];
			Vec3Copy( ds->verts[pIdx].xyz, w->pts[m] );
			Vec2Copy( ds->verts[pIdx].st, st[m] );
			Vec2Copy( ds->verts[pIdx].lightmap, midPt[m] );
			GetTriVertexColor( ds, cur, ds->verts[pIdx].color[3], sIdx[m] );
		}
		if ( !PlaneFromPoints( plane, w->pts[0], w->pts[1], w->pts[2] ) )
		{
			FreeWinding( w );
			continue;
		}
		if ( !DeriveTextureVectors( ds, plane, w->pts[0], st[0], texVecs, midPt[0], lmapVecs, sIdx[0], colorVecs ) )
		{
			FreeWinding( w );
			continue;
		}
		if ( i + 3 < ds->u.triSoup.indexCount && ds->u.triSoup.indexes[i] == ds->u.triSoup.indexes[i + 4] && ds->u.triSoup.indexes[i + 1] == ds->u.triSoup.indexes[i + 3] )
		{
			pIdx = ds->u.triSoup.indexes[i + 5];
			if ( PointIsOnWindingPlane( ds->verts[pIdx].xyz, w, plane ) && TriVertexMatchesVectors( ds->mtlTex, &ds->verts[pIdx], texVecs, lmapVecs, colorVecs ) )
			{
				Vec3Copy( w->pts[2], w->pts[3] );
				Vec3Copy( w->pts[1], w->pts[2] );
				Vec3Copy( ds->verts[pIdx].xyz, w->pts[1] );
				w->ptCount = 4;
				i += 3;
			}
		}
		RecenterTextureVectorOffsets( lmapVecs );
		Tris_EmitWindingAsDrawSurf( tree, w, plane, ds, texVecs, lmapVecs, colorVecs );
	}
}

static bool TriVertexMatchesVectors( const MaterialRaw *material, const drawVert_t *vert, const vec4_t texVecs[2], const vec4_t lmapVecs[2], const vec4_t colorVecs[4] )
{
	float value;
	int colorNo;
	value = Vec3Dot( vert->xyz, texVecs[0] ) + texVecs[0][3];
	if ( I_fabs( value - vert->st[0] ) * material->info.width > 0.25 ) return false;
	value = Vec3Dot( vert->xyz, texVecs[1] ) + texVecs[1][3];
	if ( I_fabs( value - vert->st[1] ) * material->info.height > 0.25 ) return false;
	value = Vec3Dot( vert->xyz, lmapVecs[0] ) + lmapVecs[0][3];
	if ( I_fabs( value - vert->lightmap[0] ) > 0.25 / LIGHTMAP_SIZE ) return false;
	value = Vec3Dot( vert->xyz, lmapVecs[1] ) + lmapVecs[1][3];
	if ( I_fabs( value - vert->lightmap[1] ) > 0.25 / LIGHTMAP_SIZE ) return false;
	for ( colorNo = 0; colorNo < 4; colorNo++ )
	{
		value = Vec3Dot( vert->xyz, colorVecs[colorNo] ) + colorVecs[colorNo][3];
		if ( FastRound( value ) != vert->color[colorNo] ) return false;
	}
	return true;
}

static void Tris_WindingFromBrushSide( mapDrawSurface_t *ds, tree_t *tree )
{
	winding_t *w;
	int vertIndex;
	vec4_t plane;
	vec4_t texVecs[2];
	vec4_t lmapVecs[2];
	vec4_t colorVecs[4];
	vec3_t points[3];
	vec2_t st[3];
	vec2_t lightmapCoords[3];
	byte rgba[4];
	w = AllocWinding( ds->vertCount );
	w->ptCount = ds->vertCount;
	for ( vertIndex = 0; vertIndex < ds->vertCount; vertIndex++ ) Vec3Copy( ds->verts[vertIndex].xyz, w->pts[vertIndex] );
	Vec3Copy( mapplanes[ds->u.brush.side->planenum].normal, plane );
	plane[3] = mapplanes[ds->u.brush.side->planenum].dist;
	for ( vertIndex = 0; vertIndex < ds->vertCount; vertIndex++ )
	{
#line 2516
		assertMsg( I_fabs( Vec3Dot( plane, w->pts[vertIndex] ) - plane[3] ) <= ON_EPSILON * 0.5f, "%g, %g", I_fabs( Vec3Dot( plane, w->pts[vertIndex] ) - plane[3] ), ON_EPSILON * 0.5f );
	}
	Vec4Copy( ds->u.brush.side->vecs[0], texVecs[0] );
	texVecs[0][3] -= FastRound( Vec3Dot( texVecs[0], ds->verts[0].xyz ) + texVecs[0][3] - ds->verts[0].st[0] );
	Vec4Copy( ds->u.brush.side->vecs[1], texVecs[1] );
	texVecs[1][3] -= FastRound( Vec3Dot( texVecs[1], ds->verts[0].xyz ) + texVecs[1][3] - ds->verts[0].st[1] );
	if ( ds->mtlTex->info.gameFlags & 2 )
	{
		SelectSurfaceTextureTriangle( ds->verts, ds->vertCount, plane, plane[3], points, st, lightmapCoords );
		if ( !DeriveTextureVectors( ds, plane, points[0], NULL, NULL, lightmapCoords[0], lmapVecs, NULL, NULL ) ) return;
		RecenterTextureVectorOffsets( lmapVecs );
	}
	else
	{
		memset( lmapVecs[0], 0, sizeof( lmapVecs[0] ) );
		memset( lmapVecs[1], 0, sizeof( lmapVecs[1] ) );
	}
	memset( colorVecs, 0, sizeof( colorVecs ) );
	GetTriMaterialVertexColor( ds, rgba );
	colorVecs[0][3] = rgba[0];
	colorVecs[1][3] = rgba[1];
	colorVecs[2][3] = rgba[2];
	colorVecs[3][3] = rgba[3];
	Tris_EmitWindingAsDrawSurf( tree, w, plane, ds, texVecs, lmapVecs, colorVecs );
}

static bool WindingProjectionExceedsSpan( const winding_t *w, const vec3_t direction, float scale, float maxSpan )
{
	float minDot;
	float maxValue;
	unsigned int pointIndex;
	float val;
	minDot = FLT_MAX;
	maxValue = -FLT_MAX;
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		val = Vec3Dot( direction, w->pts[pointIndex] );
		if ( minDot > val ) minDot = val;
		if ( maxValue < val ) maxValue = val;
	}
	if ( (maxValue - minDot) * scale > maxSpan + 0.001f )
		return true;
	return false;
}

static void Tris_FindWindings( const entity_t *entity, tree_t *tree )
{
	int listCount;
	int surfIdx;
	mapDrawSurface_t *ds;
	listCount = TrisGetCellListCount();
	memset( triGlob.cellSurfs, 0, listCount * sizeof( triGlob.cellSurfs[0] ) );
	for ( surfIdx = entity->firstDrawSurf; surfIdx < numMapDrawSurfs; surfIdx++ )
	{
		ds = &mapDrawSurfs[surfIdx];
		if ( !ds->vertCount ) continue;
#line 2565
		assert( ds->mtlTex );
		assert( ds->reflectionProbeIndex != REFLECTION_PROBE_INVALID );
		if ( ds->patch ) Tris_FindPatchWindings( ds, tree );
		else if ( ds->triangleSoup ) Tris_FindIndexedMeshWindings( ds, tree );
		else Tris_WindingFromBrushSide( ds, tree );
	}
}

static void SelectSurfaceTextureTriangle( const drawVert_t *verts, int numVerts, const vec3_t normal, float dist, vec3_t positions[3], vec2_t texCoords[3], vec2_t lmapCoords[3] )
{
	int		i;
	int		j;
	int		k;
	int		selI;
	int		jBest;
	int		kBest;
	float	bestCost;
	float	area;
	vec3_t	edgeOne;
	vec3_t	edgeB;
	vec3_t	cross;
	float	ofs;

	selI = 0;
	jBest = 0;
	kBest = 0;
	bestCost = 0;
	for ( k = 2; k < numVerts; k++ )
	{
		for ( j = 1; j < k; j++ )
		{
			Vec3Sub( verts[k].xyz, verts[j].xyz, edgeOne );
			for ( i = 0; i < j; i++ )
			{
				Vec3Sub( verts[i].xyz, verts[j].xyz, edgeB );
				Vec3Cross( edgeB, edgeOne, cross );
				area = Vec3Dot( cross, normal );
				if ( area > bestCost )
				{
					bestCost = area;
					selI = i;
					jBest = j;
					kBest = k;
				}
			}
		}
	}

	ofs = dist - Vec3Dot( verts[selI].xyz, normal );
	Vec3Mad( verts[selI].xyz, ofs, normal, positions[0] );
	Vec3Copy( verts[selI].xyz, positions[0] );
	Vec2Copy( verts[selI].st, texCoords[0] );
	Vec2Copy( verts[selI].lightmap, lmapCoords[0] );
	ofs = dist - Vec3Dot( verts[jBest].xyz, normal );
	Vec3Mad( verts[jBest].xyz, ofs, normal, positions[1] );
	Vec3Copy( verts[jBest].xyz, positions[1] );
	Vec2Copy( verts[jBest].st, texCoords[1] );
	Vec2Copy( verts[jBest].lightmap, lmapCoords[1] );
	ofs = dist - Vec3Dot( verts[kBest].xyz, normal );
	Vec3Mad( verts[kBest].xyz, ofs, normal, positions[2] );
	Vec3Copy( verts[kBest].xyz, positions[2] );
	Vec2Copy( verts[kBest].st, texCoords[2] );
	Vec2Copy( verts[kBest].lightmap, lmapCoords[2] );
}

static void CoalesceAllTriSurfs()
{
	int listCount;
	int listNum;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ ) CoalesceTriSurfs( &triGlob.cellSurfs[listNum] );
}

static void RemoveOccludedTriSurfs()
{
	int listCount;
	int listNum;
	triSurf_t **listFirst;
	triSurf_t *surf;
	winding_t *w;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		listFirst = &triGlob.cellSurfs[listNum];
		while ( *listFirst )
		{
			surf = *listFirst;
			w = CopyWinding( surf->w );
			if ( WindingHasUnoccludedFragment( w ) ) listFirst = &surf->visGroupNext;
			else
			{
				*listFirst = surf->visGroupNext;
				FreeTriSurf( surf );
			}
		}
	}
}

static void SplitAllTriSurfs()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	triSurf_t *next;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = next )
		{
			next = surf->visGroupNext;
			SplitTriSurf_r( surf, &triGlob.cellSurfs[listNum] );
		}
	}
}

static bool FindTriSurfSplitPlane( const winding_t *w, const triSurfProps_t *props, vec4_t split )
{
	int span;
	const triPropsLink_t *chain;
	int uvDims[2];
	vec3_t mins;
	int splitAxis;
	int texOvershoot[2];
	int exponent;
	int gridSize;
	unsigned int pointIndex;
	vec3_t maxs;
	vec3_t lengths;
	float curDist;
	int axis;
	float nearestDist;
	float mid;
	if ( props->coalesceChain )
	{
		for ( chain = props->coalesceChain; chain; chain = chain->next )
			if ( FindTriSurfSplitPlane( w, chain->props, split ) ) return true;
		return false;
	}
	GetWindingTexDimensions( w, props, uvDims );
	texOvershoot[0] = uvDims[0] - 2 * GetMergedTextureWidth( props );
	texOvershoot[1] = uvDims[1] - 2 * GetMergedTextureHeight( props );
	if ( texOvershoot[0] <= 0 && texOvershoot[1] <= 0 ) return false;
	axis = texOvershoot[0] < texOvershoot[1];
	Vec3Copy( w->pts[0], mins );
	Vec3Copy( w->pts[0], maxs );
	for ( pointIndex = 1; pointIndex < w->ptCount; pointIndex++ ) AddPointToBounds( w->pts[pointIndex], mins, maxs );
	lengths[0] = (maxs[0] - mins[0]) * props->texVecs[axis][0];
	lengths[1] = (maxs[1] - mins[1]) * props->texVecs[axis][1];
	lengths[2] = (maxs[2] - mins[2]) * props->texVecs[axis][2];
	splitAxis = Vec3MajorAxis( lengths );
	mid = (mins[splitAxis] + maxs[splitAxis]) * 0.5;
	span = (int)(ceil( maxs[splitAxis] ) - floor( mins[splitAxis] ));
	exponent = 30 - CountLeadingZeros( span );
	gridSize = 1 << exponent;
	split[3] = ((int)mid + gridSize / 2) & ~(gridSize - 1);
	nearestDist = span * 0.25;
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		curDist = I_fabs( w->pts[pointIndex][splitAxis] - mid );
		if ( curDist < nearestDist )
		{
			nearestDist = curDist;
			split[3] = w->pts[pointIndex][splitAxis];
		}
	}
	Vec3Clear( split );
	split[splitAxis] = 1;
	return true;
}

static void GetWindingTexDimensions( const winding_t *w, const triSurfProps_t *props, int dimensions[2] )
{
	vec2_t mins;
	vec2_t maxs;
	GetWindingTexBounds( w, props, mins, maxs );
	dimensions[0] = (int)(ceil( maxs[0] ) - floor( mins[0] ));
	dimensions[1] = (int)(ceil( maxs[1] ) - floor( mins[1] ));
}

static int GetMergedTextureWidth( const triSurfProps_t *props )
{
	return GetMergedTextureExtentLimit( props->ds->mtlTex->info.width );
}

static int GetMergedTextureExtentLimit( int )
{
	// This tool uses one texture coordinate span limit for every image size.
	return 8192;
}

static int GetMergedTextureHeight( const triSurfProps_t *props )
{
	return GetMergedTextureExtentLimit( props->ds->mtlTex->info.height );
}

static void MergeAllTriSurfsIntoConcave()
{
	int m;
	int cellIdx;
	const float *mins;
	const float *maxs;
	BeginConcaveMerge( 0x40000, ConcaveTriSurfsGroupable, 1 );
	SetTrisTransientMode( TRIS_TRANSIENT_MERGE_CHECK_COUNT, qfalse );
	m = TrisGetCellListCount();
	for ( cellIdx = 0; cellIdx < m; cellIdx++ )
	{
		mins = triGlob.cellBounds[cellIdx][0];
		maxs = triGlob.cellBounds[cellIdx][1];
		MergeTriSurfListIntoConcave( &triGlob.cellSurfs[cellIdx], mins, maxs, MergeConcaveTriSurfs<ConcaveTriSurfPolicy> );
	}
	SetTrisTransientMode( TRIS_TRANSIENT_NONE, qtrue );
	EndConcaveMerge();
}

static bool ConcaveTriSurfsGroupable( const triSurf_t *surf0, const triSurf_t *surf1 )
{
	return TriSurfPropsMatch( surf0->props, surf1->props, surf1->w );
}

static void UpdateTriSurfBounds()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	vec3_t tol;
	listCount = TrisGetCellListCount();
	Vec3Set( tol, 0.2f, 0.2f, 0.2f );
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		ClearBounds( triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1] );
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
		{
			if ( surf->props->noDraw ) continue;
			WindingBounds( surf->w, surf->mins, surf->maxs );
			Vec3Sub( surf->mins, tol, surf->mins );
			Vec3Add( surf->maxs, tol, surf->maxs );
			ExpandBounds( surf->mins, surf->maxs, triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1] );
		}
	}
}

static void AssignAllTriSurfPrimaryLights()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
			AssignTriSurfPrimaryLights( surf );
}

static void ConfirmAllTriSurfSunShadow()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
			ConfirmTriSurfSunShadow( surf );
}

static void FindAllTriSurfSunShadowCasters()
{
	int listCount;
	int listNum;
	vec3_t minima;
	vec3_t maxs;
	listCount = TrisGetCellListCount();
	if ( !HasSunPrimaryLight() )
	{
		ConfirmAllTriSurfSunShadow();
		return;
	}
	ClearBounds( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
		ExpandBounds( triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1], minima, maxs );
	BuildGridTree( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
		LinkDrawTriSurfListIntoGridTree( triGlob.cellSurfs[listNum] );
	BuildGridTreeSurfaceLists();
	FindSunShadowCasters();
}

static void FixAllTriSurfTJunctions()
{
	int listCount;
	int listNum;
	vec3_t minima;
	vec3_t maxs;
	listCount = TrisGetCellListCount();
	ClearBounds( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
		ExpandBounds( triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1], minima, maxs );
	BuildGridTree( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
		LinkDrawTriSurfListIntoGridTree( triGlob.cellSurfs[listNum] );
	InitTJunc();
	SetTJuncEpsilon( 0.15f );
	SetTJuncUseGrid( true );
	FixTJunctionsInBounds( minima, maxs );
	SetTJuncEpsilon( 0.1f );
	ShutdownTJunc();
}

static void BuildTriSurfLightmapGroups()
{
	int listCount;
	int listNum;
	int otherItems;
	vec3_t minima;
	vec3_t maxs;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
		triGlob.cellSurfs[listNum] = GroupTriSurfsForLightmaps( triGlob.cellSurfs[listNum], triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1] );
	ClearBounds( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
		ExpandBounds( triGlob.cellBounds[listNum][0], triGlob.cellBounds[listNum][1], minima, maxs );
	BuildGridTree( minima, maxs );
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		for ( otherItems = 0; otherItems < listNum; otherItems++ )
			LinkLightmapSurfsInBounds( triGlob.cellSurfs[listNum], triGlob.cellBounds[otherItems][0], triGlob.cellBounds[otherItems][1] );
		AddTriSurfLightmapGroups( triGlob.cellSurfs[listNum] );
	}
	FinishTriSurfLightmapGroups();
}

static void CheckTriSurfLightmapAssignments()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
		{
			if ( surf->props->ds->mtlTex->info.gameFlags & 2 )
			{
#line 2921
				assert( surf->props->lmapIndex != LIGHTMAP_NONE );
			}
		}
	}
}

static bool TriSurfCanRemainUnlayered( const triSurf_t *surf )
{
	assert( surf->props->coalesceChain == NULL );
	if ( (surf->props->ds->mtlTex->info.toolFlags & 0x70) == 0x10 ) return true;
	if ( (surf->props->ds->mtlTex->info.toolFlags & 0x70) == 0x70 ) return false;
	if ( surf->props->ds->mtlTex->info.contents & 0x30 ) return true;
	if ( surf->props->ds->isCoalesced ) return false;
	return true;
}

static void AssembleTriangleRecords( AssemblyContext *context )
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
#line 3003
	assert( assembleTrisContext == NULL );
	assembleTrisContext = context;
	triGlob.triCount = 0;
	triGlob.vertCount = 0;
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
		{
			if ( !TesselateTriSurf( surf, listNum, EmitTesselatedTri ) ) TesselationError( surf );
		}
	}
	assembleTrisContext = NULL;
}

static void ConvertLayeredTriSurfs()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
		{
			if ( !surf->props->coalesceChain && !TriSurfCanRemainUnlayered( surf ) ) ConvertTriSurfToLayered( surf );
		}
	}
}

static void EmitCellTriSurfVerts()
{
	int listCount;
	int listNum;
	triSurf_t *surf;
	listCount = TrisGetCellListCount();
	triGlob.vertCount = 0;
	for ( listNum = 0; listNum < listCount; listNum++ )
		for ( surf = triGlob.cellSurfs[listNum]; surf; surf = surf->visGroupNext )
			EmitTriSurfVerts( surf->w, surf->props );
}

static void EmitTriSurfVerts( const winding_t *w, const triSurfProps_t *props )
{
	unsigned int pointIndex;
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		triVert_t *vert = &triGlob.verts[triGlob.vertCount++];
		Vec3Copy( w->pts[pointIndex], vert->xyz );
		Vec3Copy( w->pts[pointIndex], vert->snappedXyz );
	}
}

static int *BuildTriVertRemap()
{
	return MergeCloseVerts( triGlob.verts[0].xyz, 3, sizeof( triGlob.verts[0] ), triGlob.vertCount, 0.2f );
}

static void MergeCoincidentWindingVerts( int *vertRemap )
{
	int listCount;
	int rowIndex;
	triSurf_t *surf;
	int firstVertIndex;
	int brushIdx;
	int planeIndex;
	unsigned int patchIndex;
	unsigned int idx;
	vec2_t delta;
	listCount = TrisGetCellListCount();
	firstVertIndex = 0;
	for ( rowIndex = 0; rowIndex < listCount; rowIndex++ )
	{
		for ( surf = triGlob.cellSurfs[rowIndex]; surf; surf = surf->visGroupNext )
		{
			Vec3ProjectionCoords( surf->props->plane, &brushIdx, &planeIndex );
			for ( patchIndex = 0; patchIndex < surf->w->ptCount; patchIndex++ )
			{
				for ( idx = patchIndex + 1; idx < surf->w->ptCount; idx++ )
				{
					if ( vertRemap[firstVertIndex + patchIndex] != vertRemap[firstVertIndex + idx] )
					{
						delta[0] = triGlob.verts[firstVertIndex + patchIndex].xyz[brushIdx] - triGlob.verts[firstVertIndex + idx].xyz[brushIdx];
						delta[1] = triGlob.verts[firstVertIndex + patchIndex].xyz[planeIndex] - triGlob.verts[firstVertIndex + idx].xyz[planeIndex];
						if ( Vec2LengthSq( delta ) < 1.9083022e-6f )
							MergeVertRemapClasses( vertRemap[firstVertIndex + patchIndex], vertRemap[firstVertIndex + idx], vertRemap );
					}
				}
			}
			firstVertIndex += surf->w->ptCount;
		}
	}
#line 3138
	assert( firstVertIndex == triGlob.vertCount );
}

static void MergeVertRemapClasses( int keepVert, int dropVert, int *vertRemap )
{
	int vertIndex;
	if ( dropVert < keepVert )
	{
		vertIndex = keepVert;
		keepVert = dropVert;
		dropVert = vertIndex;
	}
	for ( vertIndex = dropVert; vertIndex < triGlob.vertCount; vertIndex++ )
		if ( vertRemap[vertIndex] == dropVert ) vertRemap[vertIndex] = keepVert;
}

static void SnapTriSurfWindings( const int *vertRemap )
{
	int snappedWinding[MAX_POINTS_ON_CONCAVE_WINDING];
	int listCount;
	int listNum;
	int firstVertIndex;
	int removedVertCount;
	triSurf_t **listFirst;
	triSurf_t *surf;
	int snappedNum;
	int ptIndex;
	listCount = TrisGetCellListCount();
#line 3155
	assert( GetTrisTransientMode() == TRIS_TRANSIENT_WORIG );
	firstVertIndex = 0;
	removedVertCount = 0;
	for ( listNum = 0; listNum < listCount; listNum++ )
	{
		listFirst = &triGlob.cellSurfs[listNum];
		for ( surf = *listFirst; surf; surf = *listFirst )
		{
#line 3164
			assert( surf->w->ptCount <= ARRAY_COUNT( snappedWinding ) );
			snappedNum = SnapWindingToMergedVerts( firstVertIndex, surf->w->ptCount, vertRemap, snappedWinding );
			surf->transient.wOrig = AllocWinding( snappedNum );
			for ( ptIndex = 0; ptIndex < snappedNum; ptIndex++ )
			{
				Vec3Copy( triGlob.verts[snappedWinding[ptIndex]].xyz, surf->w->pts[ptIndex] );
				Vec3Copy( triGlob.verts[snappedWinding[ptIndex]].snappedXyz, surf->transient.wOrig->pts[ptIndex] );
			}
			firstVertIndex += surf->w->ptCount;
			if ( snappedNum < 3 )
			{
				removedVertCount += surf->w->ptCount;
				*listFirst = surf->visGroupNext;
				FreeTriSurf( surf );
			}
			else
			{
				removedVertCount += surf->w->ptCount - snappedNum;
				surf->w->ptCount = snappedNum;
				surf->transient.wOrig->ptCount = snappedNum;
				listFirst = &surf->visGroupNext;
			}
		}
	}
#line 3191
	assert( firstVertIndex == triGlob.vertCount );
}

static void PreprocessAllTriSurfs()
{
	int cellCount;
	int faceIdx;
	triSurf_t **ptr;
	triSurf_t *surf;
	cellCount = TrisGetCellListCount();
	for ( faceIdx = 0; faceIdx < cellCount; faceIdx++ )
	{
		ptr = &triGlob.cellSurfs[faceIdx];
		for ( surf = *ptr; surf; surf = *ptr )
		{
			PreprocessTriSurfForTesselation( surf );
			if ( surf->w->ptCount >= 3 )
				ptr = &surf->visGroupNext;
			else
			{
				*ptr = surf->visGroupNext;
				if ( surf->visGroupNext )
					surf->visGroupNext->visGroupPrev = surf->visGroupPrev;
				FreeTriSurf( surf );
			}
		}
	}
}

static void FreeAllTriSurfs()
{
	int total;
	int cellIdx;
	triSurf_t *surf;
	triSurf_t *next;
	total = TrisGetCellListCount();
	for ( cellIdx = 0; cellIdx < total; cellIdx++ )
	{
		for ( surf = triGlob.cellSurfs[cellIdx]; surf; surf = next )
		{
			next = surf->visGroupNext;
			FreeTriSurf( surf );
		}
		triGlob.cellSurfs[cellIdx] = NULL;
	}
}

static void TrisEndStep()
{
	double elapsed;
	if ( trisStepStartTime != 0.0 )
	{
		elapsed = I_FloatTime() - trisStepStartTime;
		if ( elapsed >= 5.0 )
			_printf( "finished in %.0lf seconds\n", elapsed );
		trisStepStartTime = 0.0;
	}
}

static void TrisBeginStep( const char *description )
{
	if ( entity_num ) return;
	TrisEndStep();
	_printf( "%s...\n", description );
	trisStepStartTime = I_FloatTime();
}

static void Tris_TriangulateWindings( entity_t *entity, tree_t *tree )
{
	int *vertRemap;
	TrisAllocGridTree();
	TrisBeginStep( "\nfinding triangle windings" );
	Tris_FindWindings( entity, tree );
	UpdateTriSurfBounds();
	TrisBeginStep( "coalescing coincident windings" );
	CoalesceAllTriSurfs();
	TrisBeginStep( "removing occluded winding fragments" );
	RemoveOccludedTriSurfs();
	ForEachTriSurf( ValidateTriSurf, NULL );
	TrisBeginStep( "assigning primary lights" );
	UpdateTriSurfBounds();
	AssignAllTriSurfPrimaryLights();
	if ( !entity_num )
	{
		TrisBeginStep( "finding sun shadow casters" );
		FindAllTriSurfSunShadowCasters();
	}
	else ConfirmAllTriSurfSunShadow();
	TrisBeginStep( "splitting large windings" );
	SplitAllTriSurfs();
	TrisBeginStep( "merging into concave windings" );
	MergeAllTriSurfsIntoConcave();
	TrisBeginStep( "fixing t-junctions" );
	FixAllTriSurfTJunctions();
	TrisBeginStep( "tethering holes to their concave windings" );
	ForEachTriSurf( TetherTriSurfHoles, (triSurf_t *)0x2c152b08 ); // hard-coded debug check from the original source
	TrisBeginStep( "building lightmap groups" );
	SetTrisTransientMode( TRIS_TRANSIENT_LMAP, false );
	BuildTriSurfLightmapGroups();
	TrisBeginStep( "assigning lightmaps" );
	AssignTriSurfLightmaps();
	CheckTriSurfLightmapAssignments();
	SetTrisTransientMode( TRIS_TRANSIENT_NONE, true );
	TrisBeginStep( "finding index mapping and snapping vertices" );
	SetTrisTransientMode( TRIS_TRANSIENT_WORIG, true );
	EmitCellTriSurfVerts();
	vertRemap = BuildTriVertRemap();
	MergeCoincidentWindingVerts( vertRemap );
	SnapMergedVerts( triGlob.verts[0].xyz, sizeof( triGlob.verts[0] ), triGlob.vertCount, 0, vertRemap );
	SnapTriSurfWindings( vertRemap );
	FreeMergedVerts( vertRemap );
	TrisEndStep();
	ConvertLayeredTriSurfs();
	TrisFreeGridTree();
}

static void SmoothTriVertGroup( const int *sortedVerts, int vertCount )
{
	int vertIndex;
	int otherIndex;
	triVert_t *vert;
	vec3_t forcedMean;
	vec3_t smoothMean;
	for ( vertIndex = 0; vertIndex < vertCount; vertIndex++ )
	{
		vert = &triGlob.verts[sortedVerts[vertIndex]];
		if ( vert->smoothingGroup != 1 )
		{
			Vec3Copy( vert->normal, vert->smoothedNormal );
		}
		else
		{
			Vec3Clear( forcedMean );
			Vec3Clear( smoothMean );
			for ( otherIndex = 0; otherIndex < vertCount; otherIndex++ )
			{
				triVert_t *other = &triGlob.verts[sortedVerts[otherIndex]];
				if ( Vec3Dot( vert->normal, other->normal ) < smoothAngle ) continue;
				if ( other->smoothingGroup == 2 )
					Vec3Add( forcedMean, other->normal, forcedMean );
				else if ( other->smoothingGroup == 1 )
					Vec3Add( smoothMean, other->normal, smoothMean );
			}
			if ( Vec3LengthSq( forcedMean ) > 0.0 ) Vec3Copy( forcedMean, smoothMean );
#line 3340
			assert( Vec3LengthSq( smoothMean ) > 0.0f );
			Vec3Normalize( smoothMean );
			Vec3Copy( smoothMean, vert->smoothedNormal );
		}
	}
}

static void EvaluateTriVertexColor( const vec4_t colorVecs[4], const vec3_t xyz, byte color[4] )
{
	color[0] = max( 0, min( 255, FastRound( Vec3Dot( xyz, colorVecs[0] ) + colorVecs[0][3] ) ) );
	color[1] = max( 0, min( 255, FastRound( Vec3Dot( xyz, colorVecs[1] ) + colorVecs[1][3] ) ) );
	color[2] = max( 0, min( 255, FastRound( Vec3Dot( xyz, colorVecs[2] ) + colorVecs[2][3] ) ) );
	color[3] = max( 0, min( 255, FastRound( Vec3Dot( xyz, colorVecs[3] ) + colorVecs[3][3] ) ) );
}

static void EmitTriVertsFromChain( const winding_t *w, const winding_t *wOrig, int i0, int i1, int i2, int visGroupIndex, const triSurfProps_t *props, const triPropsLink_t *chain, const vec4_t plane )
{
	bool allowSpecialBlend = true;
	do
	{
		chain = EmitTriMaterialChain( w, wOrig, i0, i1, i2, visGroupIndex, props, chain, allowSpecialBlend, plane );
		allowSpecialBlend = false;
	} while ( chain );
}

static byte GetTriLayerBlendWeight( const mapDrawSurface_t *ds, const byte color[4] )
{
	byte materialColor[4];
	int materialSum;
	int colorAccum;
	if ( (ds->toolFlags & 0x70) != 0x60 ) return color[3];
	GetTriMaterialVertexColor( ds, materialColor );
	materialSum = materialColor[2] + materialColor[1] + materialColor[0];
	colorAccum = color[2] + color[1] + color[0];
	return (colorAccum * 255 + 127) / materialSum;
}

static void SmoothTriVertNormals( const int *indexMap )
{
	int vertIndex;
	int vertCount;
	int *sortedVerts;
	int endV;
	int thisIndexMap;
	for ( vertIndex = 0; vertIndex < triGlob.vertCount; vertIndex++ )
		Vec3Copy( triGlob.verts[vertIndex].normal, triGlob.verts[vertIndex].smoothedNormal );
	vertCount = triGlob.vertCount;
	sortedVerts = new int[vertCount];
	for ( vertIndex = 0; vertIndex < triGlob.vertCount; vertIndex++ ) sortedVerts[vertIndex] = vertIndex;
#line 3377
	sanityCheck( triGlob.indexMap == NULL );
	triGlob.indexMap = indexMap;
	qsort( sortedVerts, vertCount, sizeof( *sortedVerts ), CompareTriVertRemaps );
	triGlob.indexMap = NULL;
	for ( vertIndex = 0; vertIndex < vertCount; vertIndex = endV )
	{
		thisIndexMap = indexMap[sortedVerts[vertIndex]];
#line 3385
		assert( vertIndex == 0 || thisIndexMap > indexMap[sortedVerts[vertIndex - 1]] );
		for ( endV = vertIndex + 1; endV < vertCount; endV++ )
		{
			if ( indexMap[sortedVerts[endV]] != thisIndexMap ) break;
		}
		SmoothTriVertGroup( &sortedVerts[vertIndex], endV - vertIndex );
	}
	delete[] sortedVerts;
}

static int CompareTrisBySubgroup( const void *elem0, const void *elem1 )
{
	const triRecord_t *lhsTri, *tri1;
	lhsTri = (const triRecord_t *)elem0;
	tri1 = (const triRecord_t *)elem1;
	return lhsTri->triGroupId - tri1->triGroupId;
}

static void SortTriVertIndices( const int *from, int *to )
{
#line 3433
	assert( from );
	assert( to );
	assert( from != to );

	if ( from[0] < from[1] )
	{
		if ( from[0] < from[2] )
		{
			to[0] = from[0];
			if ( from[1] < from[2] )
			{
				to[1] = from[1];
				to[2] = from[2];
			}
			else
			{
				to[1] = from[2];
				to[2] = from[1];
			}
		}
		else
		{
			to[0] = from[2];
			to[1] = from[0];
			to[2] = from[1];
		}
	}
	else
	{
		if ( from[1] < from[2] )
		{
			to[0] = from[1];
			if ( from[0] < from[2] )
			{
				to[1] = from[0];
				to[2] = from[2];
			}
			else
			{
				to[1] = from[2];
				to[2] = from[0];
			}
		}
		else
		{
			to[0] = from[2];
			to[1] = from[1];
			to[2] = from[0];
		}
	}
}

unsigned short LabelAdjacentTris( triRecord_t *const *triLists, const int *triCounts, int listCount, const int *indexMap )
{
	sortedTri_t *sorted;
	int item[3];
	int count, j, triIndex, candTri, lowIdx, iter;
	unsigned short curGroupId, otherGroupId, nextLabelId, groupCount;
	count = 0;
	for ( j = 0; j < listCount; j++ ) count += triCounts[j];
#line 3564
	assert( count > 0 );
	sorted = new sortedTri_t[count];
	count = 0;
	for ( j = 0; j < listCount; j++ )
	{
		for ( triIndex = 0; triIndex < triCounts[j]; triIndex++ )
		{
			triLists[j][triIndex].triGroupId = 0;
			item[0] = indexMap[triLists[j][triIndex].vertIndex[0]];
			item[1] = indexMap[triLists[j][triIndex].vertIndex[1]];
			item[2] = indexMap[triLists[j][triIndex].vertIndex[2]];
			SortTriVertIndices( item, sorted[count].vertIndex );
			sorted[count].tri = &triLists[j][triIndex];
			count++;
		}
	}
	qsort( sorted, count, sizeof( sorted[0] ), CompareSortedTris );
	nextLabelId = 1;
	groupCount = 0;
	lowIdx = 0;
	for ( triIndex = 0; triIndex < count; triIndex++ )
	{
		while ( sorted[triIndex].vertIndex[1] > sorted[lowIdx].vertIndex[2] ) lowIdx++;
		curGroupId = sorted[triIndex].tri->triGroupId;
		for ( candTri = lowIdx; candTri < triIndex; candTri++ )
		{
			if ( sorted[candTri].tri->triGroupId == curGroupId ) continue;
			if ( !SortedTrisShareEdge( sorted[triIndex].vertIndex, sorted[candTri].vertIndex ) ) continue;
			otherGroupId = sorted[candTri].tri->triGroupId;
			if ( curGroupId )
			{
				for ( iter = 0; iter < triIndex; iter++ )
					if ( sorted[iter].tri->triGroupId == curGroupId ) sorted[iter].tri->triGroupId = otherGroupId;
				groupCount--;
			}
			sorted[triIndex].tri->triGroupId = otherGroupId;
			curGroupId = otherGroupId;
		}
		if ( !curGroupId )
		{
			if ( groupCount == MAX_TRI_SUBGROUPS - 1 ) Error( "MAX_TRI_SUBGROUPS" );
			sorted[triIndex].tri->triGroupId = nextLabelId++;
			groupCount++;
		}
	}
	delete[] sorted;
#line 3627
	assert( groupCount >= 1 );
	if ( groupCount > 1 )
	{
		for ( j = 0; j < listCount; j++ )
			qsort( triLists[j], triCounts[j], sizeof( triLists[j][0] ), CompareTrisBySubgroup );
	}
	return groupCount;
}

static bool SortedTrisShareEdge( const int *tri0, const int *tri1 )
{
	if ( tri0[2] == tri1[2] )
	{
		if ( tri0[0] == tri1[0] )
			return true;
		if ( tri0[1] == tri1[0] )
			return true;
		if ( tri0[0] == tri1[1] )
			return true;
		if ( tri0[1] == tri1[1] )
			return true;
		return false;
	}
	if ( tri0[2] == tri1[1] )
	{
		if ( tri0[0] == tri1[0] )
			return true;
		if ( tri0[1] == tri1[0] )
			return true;
		return false;
	}
	if ( tri0[1] == tri1[2] )
	{
		if ( tri0[0] == tri1[0] )
			return true;
		if ( tri0[0] == tri1[1] )
			return true;
		return false;
	}
	if ( tri0[1] == tri1[1] )
	{
		if ( tri0[0] == tri1[0] )
			return true;
		return false;
	}
	return false;
}

static int CompareSortedTris( const void *elem0, const void *elem1 )
{
	const sortedTri_t *tri0, *tri1;
	int diff;
	tri0 = (const sortedTri_t *)elem0;
	tri1 = (const sortedTri_t *)elem1;
	diff = tri0->vertIndex[0] - tri1->vertIndex[0];
	if ( !diff )
	{
		diff = tri0->vertIndex[1] - tri1->vertIndex[1];
		if ( !diff ) diff = tri0->vertIndex[2] - tri1->vertIndex[2];
	}
	return diff;
}

static void MergeTriGroups( triRecord_t *tris, int triCount, unsigned short firstGroup, unsigned short secondGroup, const vec3_t mins, const vec3_t maxs, const vec3_t extents, triGroup_t *group, int groupCount )
{
	int			groupIndex;
	int			triIndex;
	int			secondCount;
	int			firstTriEnd;
	triRecord_t	*saved;

#line 3646
	assert( tris );

#line 3647
	assert( firstGroup < secondGroup );

#line 3648
	assert( secondGroup < groupCount );

#line 3649
	assert( group[firstGroup].firstTri + group[firstGroup].triCount <= group[secondGroup].firstTri );

#line 3650
	assert( group[secondGroup].firstTri + group[secondGroup].triCount <= triCount );

#line 3651
	assert( mins );

#line 3652
	assert( maxs );

	for ( triIndex = group[secondGroup].firstTri; triIndex < group[secondGroup].firstTri + group[secondGroup].triCount; triIndex++ )
	{

#line 3656
		sanityCheck( tris[triIndex].triGroupId == secondGroup );
		tris[triIndex].triGroupId = firstGroup;
	}
	for ( ; triIndex < triCount; triIndex++ )
	{

#line 3661
		sanityCheck( tris[triIndex].triGroupId > secondGroup );
		tris[triIndex].triGroupId--;
	}

	secondCount = group[secondGroup].triCount;
	if ( secondGroup - firstGroup > 1 )
	{
		firstTriEnd = group[firstGroup].firstTri + group[firstGroup].triCount;
		saved = new triRecord_t[secondCount];
		memcpy( saved, &tris[group[secondGroup].firstTri], sizeof( triRecord_t ) * secondCount );
		memmove( &tris[firstTriEnd] + secondCount, &tris[firstTriEnd], sizeof( triRecord_t ) * ( group[secondGroup].firstTri - firstTriEnd ) );
		memcpy( &tris[firstTriEnd], saved, sizeof( triRecord_t ) * secondCount );
		delete[] saved;
		for ( groupIndex = firstGroup + 1; groupIndex < secondGroup; groupIndex++ )
			group[groupIndex].firstTri += secondCount;
	}
	for ( groupIndex = secondGroup; groupIndex + 1 < groupCount; groupIndex++ )
		group[groupIndex] = group[groupIndex + 1];
	group[firstGroup].triCount += secondCount;
	Vec3Copy( mins, group[firstGroup].mins );
	Vec3Copy( maxs, group[firstGroup].maxs );
	Vec3Copy( extents, group[firstGroup].extents );
}

static unsigned short MergeNearbyTriGroups( triRecord_t *tris, int triCount, unsigned short groupCount )
{
	unsigned short			low;
	int			end;
	unsigned short			b;
	vec3_t		curMins;
	vec3_t		size;
	vec3_t		newMaxs;
	int			groupStart;
	triGroup_t	group[MAX_TRI_SUBGROUPS - 1];
	unsigned short			groupId;
	int			i;
	int			axis;

	groupId = 0;
	for ( groupStart = 0; groupStart < triCount; groupStart = end )
	{
		ClearBounds( group[groupId].mins, group[groupId].maxs );
		group[groupId].firstTri = groupStart;
		for ( end = groupStart + 1; end < triCount && tris[end].triGroupId == tris[groupStart].triGroupId; end++ )
		{
			tris[end].triGroupId = groupId;
			AddPointToBounds( triGlob.verts[tris[end].vertIndex[0]].xyz, group[groupId].mins, group[groupId].maxs );
			AddPointToBounds( triGlob.verts[tris[end].vertIndex[1]].xyz, group[groupId].mins, group[groupId].maxs );
			AddPointToBounds( triGlob.verts[tris[end].vertIndex[2]].xyz, group[groupId].mins, group[groupId].maxs );
		}
		tris[groupStart].triGroupId = groupId;
		AddPointToBounds( triGlob.verts[tris[groupStart].vertIndex[0]].xyz, group[groupId].mins, group[groupId].maxs );
		AddPointToBounds( triGlob.verts[tris[groupStart].vertIndex[1]].xyz, group[groupId].mins, group[groupId].maxs );
		AddPointToBounds( triGlob.verts[tris[groupStart].vertIndex[2]].xyz, group[groupId].mins, group[groupId].maxs );
		Vec3Sub( group[groupId].maxs, group[groupId].mins, group[groupId].extents );
		group[groupId].triCount = end - groupStart;
		groupId++;
	}
#line 3726
	assert( groupId == groupCount );
	if ( groupCount == 1 ) return groupCount;

	do
	{
		i = groupCount;
		for ( low = groupCount - 2; low != USHRT_MAX; low-- )
		{
			for ( b = low + 1; b < groupCount; b++ )
			{
				if ( group[b].triCount + group[low].triCount > MAX_TRI_GROUP_MERGE_TRIS )
					continue;
				for ( axis = 0; axis < 3; axis++ )
				{
					curMins[axis] = min( group[b].mins[axis], group[low].mins[axis] );
					newMaxs[axis] = max( group[b].maxs[axis], group[low].maxs[axis] );
					size[axis] = newMaxs[axis] - curMins[axis];
					if ( size[axis] > group[low].extents[axis] + group[b].extents[axis] + 128.0f )
						break;
				}
				if ( axis < 3 )
					continue;
				MergeTriGroups( tris, triCount, low, b, curMins, newMaxs, size, group, groupCount );
				groupCount--;
				b = low;
			}
		}
	} while ( groupCount != i );
	return groupCount;
}

static void FormatLayeredMaterialNames( const LayeredMaterialDesc *desc, char *names )
{
	int layerIndex, nameLen;
	const char *name0, *secondName;
	nameLen = 0;
	for ( layerIndex = 0; layerIndex < desc->layerCount - 2; layerIndex++ )
	{
		name0 = Material_GetName( desc->mtlRaw[layerIndex] );
		nameLen += _snprintf( names + nameLen, 1024, "%s, ", name0 );
	}
	name0 = Material_GetName( desc->mtlRaw[desc->layerCount - 2] );
	secondName = Material_GetName( desc->mtlRaw[desc->layerCount - 1] );
	_snprintf( names + nameLen, 1024, "%s and %s", name0, secondName );
}

void DrawLayeredMaterialReferences()
{
	char names[1024];
	int prevVert, useIndex;
	LayeredMaterialDesc *left;
	LayeredMaterialRefPoint *mtl;
	for ( prevVert = 0; prevVert < triGlob.lyrMtlCount; prevVert++ )
	{
		left = &triGlob.lyrMtlDesc[prevVert];
		if ( !left->refPoints ) continue;
		FormatLayeredMaterialNames( left, names );
		useIndex = 0;
		for ( mtl = left->refPoints; mtl; mtl = mtl->next )
		{
			useIndex++;
			PrintMapError( 0, mtl->xyz, mtl->normal, 0, -1, -1, "use %i of %i for layered material combination %s", useIndex, left->useCount, names );
		}
	}
}

static float TriRecordNormalLength( const triVert_t *vert0, const triVert_t *vert1, const triVert_t *vert2, vec3_t normal )
{
	vec3_t delta0;
	vec3_t delta2;
	Vec3Sub( vert1->xyz, vert0->xyz, delta0 );
	Vec3Sub( vert2->xyz, vert0->xyz, delta2 );
	Vec3Cross( delta2, delta0, normal );
	return Vec3Length( normal );
}

static void FreeLayeredMaterialRefPoints( LayeredMaterialDesc *desc )
{
	LayeredMaterialRefPoint *point;
	while ( desc->refPoints )
	{
		point = desc->refPoints;
		desc->refPoints = point->next;
		delete point;
	}
}

static void AddLayeredMaterialRefPoints( LayeredMaterialDesc *desc, const vec3_t *xyz, const vec3_t *normals, int pointCount )
{
	int pointIndex;
	LayeredMaterialRefPoint *point;
	for ( pointIndex = 0; pointIndex < pointCount; pointIndex++ )
	{
		point = new LayeredMaterialRefPoint;
		if ( !point ) Error( "Out of memory for layered material ref pts" );
		Vec3Add( entities[entity_num].origin, xyz[pointIndex], point->xyz );
		Vec3Copy( normals[pointIndex], point->normal );
		point->next = desc->refPoints;
		desc->refPoints = point;
	}
}

static void RecordLayeredMaterialGroupAreas( triRecord_t *tris, int triCount, int groupCount )
{
	vec3_t refNormals[MAX_TRI_SUBGROUPS - 1];
	vec3_t centerArr[MAX_TRI_SUBGROUPS - 1];
	char names[1024];
	float areaSum;
	float groupArea;
	float best;
	float normalLength;
	vec3_t normal;
	const triVert_t *vert0;
	const triVert_t *tv1;
	const triVert_t *vert2;
	int idx;
	int groupIdx;
	areaSum = 0;
	idx = 0;
	for ( groupIdx = 0; groupIdx < groupCount; groupIdx++ )
	{
		groupArea = 0;
		best = 0;
		while ( idx < triCount && tris[idx].triGroupId == groupIdx )
		{
			vert0 = &triGlob.verts[tris[idx].vertIndex[0]];
			tv1 = &triGlob.verts[tris[idx].vertIndex[1]];
			vert2 = &triGlob.verts[tris[idx].vertIndex[2]];
			idx++;
			normalLength = TriRecordNormalLength( vert0, tv1, vert2, normal );
			groupArea += normalLength * 0.5;
			areaSum += normalLength * 0.5;
			if ( normalLength < best ) continue;
			best = normalLength;
			Vec3Scale( normal, 1.0f / normalLength, refNormals[groupIdx] );
			Vec3Add( vert0->xyz, tv1->xyz, centerArr[groupIdx] );
			Vec3Add( vert2->xyz, centerArr[groupIdx], centerArr[groupIdx] );
			Vec3Scale( centerArr[groupIdx], 1.0f / 3.0f, centerArr[groupIdx] );
		}
#line 3893
		assert( groupArea > 0.0f );
		if ( groupArea < warnLayerArea )
		{
			FormatLayeredMaterialNames( tris[0].lyrMtlDesc, names );
			PrintMapError( 0, centerArr[groupIdx], refNormals[groupIdx], 0, -1, -1, "little area used by layered material combination %s", names );
		}
	}
	tris[0].lyrMtlDesc->area += areaSum;
	tris[0].lyrMtlDesc->useCount += groupCount;
	if ( tris[0].lyrMtlDesc->useCount >= warnLayerUses )
		FreeLayeredMaterialRefPoints( tris[0].lyrMtlDesc );
	else
		AddLayeredMaterialRefPoints( tris[0].lyrMtlDesc, centerArr, refNormals, groupCount );
}

static void CopyToAssemblyVertex( AssemblyVertex *dest, LayeredVertexData *layerData, const triVert_t *vert, const LayeredMaterialDesc *lyrMtlDesc )
{
	unsigned int layerIndex;
#line 3972
	assertRange( lyrMtlDesc->layerCount, 1, MTL_LAYER_LIMIT );
	Vec3Copy( vert->xyz, dest->xyz );
	Vec3Copy( vert->smoothedNormal, dest->normal );
	Vec2Copy( vert->st[0], dest->texCoord );
	Vec2Copy( vert->lmap, dest->lmapCoord );
	Byte4Copy( vert->color, dest->color );
	for ( layerIndex = 1; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
		Vec2Copy( vert->st[layerIndex], layerData->texCoord[layerIndex - 1] );
}

static bool DrawVertsEquivalent( const AssemblyContext *context, unsigned int vertIndex0, unsigned int vertIndex1, const triRecord_t *tri0, const triRecord_t *tri1, int lightmapNum )
{
	unsigned int normalMapIndex;
	const LayeredVertexData *rhsLayers;
	const vec3_t *tv0;
	const vec3_t *texB;
	const LayeredVertexData *layerData0;
	const AssemblyVertex *lhs;
	unsigned int i;
	const AssemblyVertex *vert1;
	if ( tri0->lyrMtlDesc->layerCount != tri1->lyrMtlDesc->layerCount || tri0->lyrMtlDesc->normalMapCount != tri1->lyrMtlDesc->normalMapCount ) return false;
	lhs = &context->verts[vertIndex0];
	vert1 = &context->verts[vertIndex1];
	if ( !Vec3CompareEpsilon( lhs->xyz, vert1->xyz ) ) return false;
	if ( Vec3Dot( lhs->normal, vert1->normal ) < 0.999f ) return false;
	if ( !MaterialTexCoordsMatch( lhs->texCoord, vert1->texCoord, tri0->lyrMtlDesc->mtlRaw[0] ) ) return false;
	if ( lightmapNum != LIGHTMAP_NONE && !MatchTexCoords( lhs->lmapCoord, vert1->lmapCoord, 512, 512 ) ) return false;
	if ( lhs->color[0] != vert1->color[0] || lhs->color[1] != vert1->color[1]
		|| lhs->color[2] != vert1->color[2] || lhs->color[3] != vert1->color[3] ) return false;
	if ( tri0->lyrMtlDesc->layerCount > 1 )
	{
#line 4039
		assert( context->vertLayerData );
		layerData0 = &context->vertLayerData[vertIndex0];
		rhsLayers = &context->vertLayerData[vertIndex1];
		for ( i = 1; i < tri0->lyrMtlDesc->layerCount; i++ )
		{
			if ( !MaterialTexCoordsMatch( layerData0->texCoord[i - 1], rhsLayers->texCoord[i - 1], tri0->lyrMtlDesc->mtlRaw[i] ) ) return false;
		}
	}
	if ( tri0 != tri1 )
	{
		for ( normalMapIndex = 0; normalMapIndex < tri0->lyrMtlDesc->normalMapCount; normalMapIndex++ )
		{
			tv0 = tri0->texVecs[tri0->lyrMtlDesc->normalMapLayers[normalMapIndex]];
			texB = tri1->texVecs[tri1->lyrMtlDesc->normalMapLayers[normalMapIndex]];
			if ( Vec3Dot( tv0[0], texB[0] ) <= 0 )
			{
				triGlob.unmergeableVertCount++;
				return false;
			}
			if ( Vec3Dot( tv0[1], texB[1] ) <= 0 )
			{
				triGlob.unmergeableVertCount++;
				return false;
			}
		}
	}
	return true;
}

static void FilterTriWindingIntoCells( winding_t *w, const vec4_t plane, const triRecord_t *tri, node_t *node )
{
	winding_t *front;
	winding_t *back;
	plane_t *splitPlane;
	int bitIndex;
	if ( !w ) return;
	if ( node->cellnum != CELLNUM_UNKNOWN )
	{
		if ( node->cellnum >= 0 )
		{
			bitIndex = (tri->visGroupIndex - numCells) + (node->cellnum << 11);
			cellCullGroupBits[bitIndex >> 3] |= 1 << (bitIndex & 7);
		}
		FreeWinding( w );
		return;
	}
	splitPlane = &mapplanes[node->planenum];
	if ( Vec3Dot( plane, splitPlane->normal ) > 0.999f && fabs( plane[3] - splitPlane->dist ) < 0.001f )
	{
		FilterTriWindingIntoCells( w, plane, tri, node->children[0] );
		return;
	}
	if ( Vec3Dot( plane, splitPlane->normal ) < -0.999f && fabs( plane[3] + splitPlane->dist ) < 0.001f )
	{
		FilterTriWindingIntoCells( w, plane, tri, node->children[1] );
		return;
	}
	ClipWindingEpsilon( w, splitPlane->normal, splitPlane->dist, 0.1f, &front, &back, 0 );
	FilterTriWindingIntoCells( front, plane, tri, node->children[0] );
	FilterTriWindingIntoCells( back, plane, tri, node->children[1] );
	FreeWinding( w );
}

static unsigned int AddSoupVert( AssemblyContext *context, triSoup_t *soup, const triVert_t *vert )
{
	unsigned int localVertIndex;
	unsigned int vertIndex;
	localVertIndex = soup->vertCount;
	vertIndex = soup->firstVert + localVertIndex;
	if ( vertIndex == context->maxVertCount )
		Error( "MAX_MAP_DRAW_VERTS (%i) exceeded for %s geometry\n", context->maxVertCount, context->name );
	soup->vertCount++;
	CopyToAssemblyVertex( &context->verts[vertIndex], &context->vertLayerData[vertIndex], vert, soup->lyrMtlDesc );
	return localVertIndex;
}

static bool MatchVertWithUVOffset( const AssemblyContext *context, unsigned int vertIndex0, unsigned int vertIndex1, const LayeredMaterialDesc *lyrMtlDesc, int lightmapNum, int *uOffset, int *vOffset )
{
	const AssemblyVertex *vertFirst;
	const AssemblyVertex *vertTwo;
	const LayeredVertexData *layerData0;
	const LayeredVertexData *layerData1;
	unsigned int layerIndex;
	vertFirst = &context->verts[vertIndex0];
	vertTwo = &context->verts[vertIndex1];
	if ( !Vec3CompareEpsilon( vertFirst->xyz, vertTwo->xyz ) ) return false;
	if ( Vec3Dot( vertFirst->normal, vertTwo->normal ) < 0.999f ) return false;
	if ( lightmapNum != LIGHTMAP_NONE && !MatchTexCoords( vertFirst->lmapCoord, vertTwo->lmapCoord, 512, 512 ) ) return false;
	if ( vertFirst->color[0] != vertTwo->color[0] || vertFirst->color[1] != vertTwo->color[1]
		|| vertFirst->color[2] != vertTwo->color[2] || vertFirst->color[3] != vertTwo->color[3] ) return false;
	if ( !MatchTexCoordsWithOffset( vertFirst->texCoord, vertTwo->texCoord, lyrMtlDesc->mtlRaw[0], &uOffset[0], &vOffset[0] ) ) return false;
	if ( lyrMtlDesc->layerCount > 1 )
	{
#line 4137
		assert( context->vertLayerData );
		layerData0 = &context->vertLayerData[vertIndex0];
		layerData1 = &context->vertLayerData[vertIndex1];
		for ( layerIndex = 1; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
		{
			if ( !MatchTexCoordsWithOffset( layerData0->texCoord[layerIndex - 1], layerData1->texCoord[layerIndex - 1], lyrMtlDesc->mtlRaw[layerIndex], &uOffset[layerIndex], &vOffset[layerIndex] ) ) return false;
		}
	}
	return true;
}

static void BuildTriangleNeighbors( const AssemblyContext *context, unsigned int firstVert, unsigned int vertCount, const unsigned short *indices, unsigned int indexCount, int *neighbors )
{
	unsigned int		tri2;
	unsigned int		prevCorner;
	unsigned int		otherPrev;
	unsigned int		firstIndex;
	unsigned int		c2;
	unsigned int		i;

	const AssemblyVertex *vertices;
	memset( neighbors, -1, sizeof( neighbors[0] ) * indexCount );
	vertices = &context->verts[firstVert];
	for ( firstIndex = 3; firstIndex < indexCount; firstIndex += 3 )
	{
		for ( tri2 = 0; tri2 < firstIndex; tri2 += 3 )
		{
			for ( prevCorner = 2, i = 0; i < 3; prevCorner = i, i++ )
			{
				for ( otherPrev = 2, c2 = 0; c2 < 3; otherPrev = c2, c2++ )
				{
					if ( Vec3Compare( vertices[indices[firstIndex + prevCorner]].xyz, vertices[indices[tri2 + c2]].xyz )
						&& Vec3Compare( vertices[indices[firstIndex + i]].xyz, vertices[indices[tri2 + otherPrev]].xyz ) )
					{
						neighbors[firstIndex + prevCorner] = tri2;
						neighbors[tri2 + otherPrev] = firstIndex;
						goto nextPair;
					}
				}
			}
nextPair:
			;
		}
	}
}

static void AdjustTriangleUVs_r( AssemblyContext *context, unsigned int firstVert, const unsigned short *indices, unsigned int indexCount, const LayeredMaterialDesc *lyrMtlDesc, int lightmapNum, const int *neighbors, unsigned int i, bool *visited )
{
	unsigned int edgeIter;
	int other;
	int uOff[MTL_LAYER_LIMIT];
	int v[MTL_LAYER_LIMIT];
#line 4276
	bcassert( i, indexCount );
	assertWithInt( i % 3 == 0, i );
	visited[i] = true;
	for ( edgeIter = 0; edgeIter < 3; edgeIter++ )
	{
		other = neighbors[i + edgeIter];
		if ( other == -1 ) continue;
		if ( visited[other] ) continue;
		if ( !CheckTriangleUVCompatibility( context, firstVert, indices, lyrMtlDesc, lightmapNum, i, other, uOff, v ) ) continue;
		ApplyTriangleUVOffsets( context, firstVert, indices, lyrMtlDesc, other, uOff, v );
		AdjustTriangleUVs_r( context, firstVert, indices, indexCount, lyrMtlDesc, lightmapNum, neighbors, other, visited );
	}
}

static float ChooseTexCoordShift( float mins, float maxs, float offset, const float texCoordHalfLimit )
{
	float period;
	float shift;
	mins = FudgeFloat( mins, 2, 10 );
	maxs = FudgeFloat( maxs, 2, 10 );
	period = 2.0 * texCoordHalfLimit;
	shift = floor( (float)((mins - offset) / period) ) * period + offset + texCoordHalfLimit;
#line 4345
	assertMsg( mins - shift >= -texCoordHalfLimit - 0.01f / 1024, "%g, %g", (float)(mins - shift), (float)(-texCoordHalfLimit - 0.01f / 1024) );
	if ( maxs - shift <= texCoordHalfLimit ) return shift;
	shift += texCoordHalfLimit;
	if ( mins - shift >= -texCoordHalfLimit ) return shift;
	shift -= texCoordHalfLimit * 0.5f;
	if ( mins - shift >= -texCoordHalfLimit )
	{
		while ( maxs - shift > texCoordHalfLimit ) shift += 1.0f;
#line 4358
		assertMsg( mins - shift >= -texCoordHalfLimit - 0.01f / 1024, "%g, %g", (float)(mins - shift), (float)(-texCoordHalfLimit - 0.01f / 1024) );
	}
	else
	{
		while ( mins - shift < -texCoordHalfLimit ) shift -= 1.0f;
#line 4364
		assertMsg( maxs - shift <= texCoordHalfLimit + 0.01f / 1024, "%g, %g", (float)(maxs - shift), (float)(texCoordHalfLimit + 0.01f / 1024) );
	}
	return shift;
}

static bool TexCoordBoundsNeedTriangleShifts( const vec2_t mins, const vec2_t maxs, const vec2_t shift, const vec2_t texCoordHalfLimit )
{
	if ( mins[0] - shift[0] < -texCoordHalfLimit[0] ) return true;
	if ( mins[1] - shift[1] < -texCoordHalfLimit[1] ) return true;
	if ( maxs[0] - shift[0] > texCoordHalfLimit[0] ) return true;
	if ( maxs[1] - shift[1] > texCoordHalfLimit[1] ) return true;
	return false;
}

static void RecenterTriangleTexCoords( float *texCoords, unsigned int stride, unsigned int vertCount, const vec2_t offset, const vec2_t texCoordHalfLimit )
{
	vec2_t shift;
	vec2_t low;
	float *tc0;
	float *b;
	float *st2;
	vec2_t maxs;
	unsigned int vertIndex;
#line 4379
	assertWithInt( vertCount % 3 == 0, vertCount );
	for ( vertIndex = 0; vertIndex < vertCount; vertIndex += 3 )
	{
		tc0 = texCoords + vertIndex * stride;
		b = texCoords + (vertIndex + 1) * stride;
		st2 = texCoords + (vertIndex + 2) * stride;
		Vec2Copy( tc0, low );
		Vec2Copy( tc0, maxs );
		AddPointToBounds2D( b, low, maxs );
		AddPointToBounds2D( st2, low, maxs );
		shift[0] = ChooseTexCoordShift( low[0], maxs[0], offset[0], texCoordHalfLimit[0] );
		shift[1] = ChooseTexCoordShift( low[1], maxs[1], offset[1], texCoordHalfLimit[1] );
		Vec2Sub( tc0, shift, tc0 );
		Vec2Sub( b, shift, b );
		Vec2Sub( st2, shift, st2 );
	}
}

// Reporting counters are separate from the tessellation unit's local counters.
static int numSelfTJuncs;
static bool s_combineLayeredMaterials = true;

static void RecenterTexCoordStream( const MaterialRaw *material, float *texCoords, unsigned int stride, unsigned int vertCount )
{
	float *texCoord;
	vec2_t mins;
	vec2_t maxs;
	vec2_t texCoordHalfLimit;
	vec2_t shift;
	unsigned int vertIndex;
	texCoord = texCoords;
	Vec2Copy( texCoord, mins );
	Vec2Copy( texCoord, maxs );
	for ( vertIndex = 1; vertIndex < vertCount; vertIndex++ )
	{
		texCoord = texCoords + vertIndex * stride;
		AddPointToBounds2D( texCoord, mins, maxs );
	}
	texCoordHalfLimit[0] = GetMergedTextureExtentLimit( material->info.width );
	texCoordHalfLimit[1] = GetMergedTextureExtentLimit( material->info.height );
	shift[0] = floor( (maxs[0] + mins[0]) * 0.5f );
	shift[1] = floor( (maxs[1] + mins[1]) * 0.5f );
	if ( TexCoordBoundsNeedTriangleShifts( mins, maxs, shift, texCoordHalfLimit ) )
	{
		shift[0] = floor( mins[0] );
		shift[1] = floor( mins[1] );
		RecenterTriangleTexCoords( texCoords, stride, vertCount, shift, texCoordHalfLimit );
	}
	else
	{
		for ( vertIndex = 0; vertIndex < vertCount; vertIndex++ )
		{
			texCoord = texCoords + vertIndex * stride;
			Vec2Sub( texCoord, shift, texCoord );
#line 4437
			assertFloatRange( texCoord[0], -texCoordHalfLimit[0], +texCoordHalfLimit[0] );
			assertFloatRange( texCoord[1], -texCoordHalfLimit[1], +texCoordHalfLimit[1] );
		}
	}
}

static void AlignNeighborUVs( AssemblyContext *context, unsigned int firstVert, unsigned int vertCount, const unsigned short *indices, unsigned int indexCount, const LayeredMaterialDesc *lyrMtlDesc, int lightmapNum )
{
	int *neighborsPtr;
	bool *visited;
	unsigned int i;
	neighborsPtr = new int[indexCount];
	visited = new bool[indexCount];
	BuildTriangleNeighbors( context, firstVert, vertCount, indices, indexCount, neighborsPtr );
	memset( visited, 0, indexCount );
	for ( i = 0; i < indexCount; i += 3 )
	{
		if ( visited[i] )
			continue;
		AdjustTriangleUVs_r( context, firstVert, indices, indexCount, lyrMtlDesc, lightmapNum, neighborsPtr, i, visited );
	}
	delete[] visited;
	delete[] neighborsPtr;
}

static bool CheckTriangleUVCompatibility( const AssemblyContext *context, unsigned int firstVert, const unsigned short *indices, const LayeredMaterialDesc *lyrMtlDesc, int lightmapNum, unsigned int tri, unsigned int neighborTri, int *uOffset, int *vOffset )
{
	unsigned int groupIdx, j;
	int layerIndex;
	unsigned int maxIndex;
	unsigned int neighbor;
	int uOff[MTL_LAYER_LIMIT];
	int vOffArray[MTL_LAYER_LIMIT];
	bool setFlag;
	setFlag = false;
	for ( groupIdx = 0; groupIdx < 3; groupIdx++ )
	{
		maxIndex = firstVert + indices[tri + groupIdx];
		for ( j = 0; j < 3; j++ )
		{
			neighbor = firstVert + indices[neighborTri + j];
			if ( !Vec3Compare( context->verts[maxIndex].xyz, context->verts[neighbor].xyz ) ) continue;
			if ( !MatchVertWithUVOffset( context, maxIndex, neighbor, lyrMtlDesc, lightmapNum, uOff, vOffArray ) ) return false;
			if ( setFlag )
			{
				for ( layerIndex = 0; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
				{
					if ( uOffset[layerIndex] != uOff[layerIndex] || vOffset[layerIndex] != vOffArray[layerIndex] ) return false;
				}
			}
			else
			{
				for ( layerIndex = 0; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
				{
					uOffset[layerIndex] = uOff[layerIndex];
					vOffset[layerIndex] = vOffArray[layerIndex];
				}
				setFlag = true;
			}
		}
	}
	return true;
}

static bool MatchTexCoords( const vec2_t st0, const vec2_t st1, unsigned int width, unsigned int height )
{
	vec2_t delta;
	Vec2Sub( st1, st0, delta );
	delta[0] *= width;
	delta[1] *= height;
	if ( Vec2LengthSq( delta ) > 0.25f ) return false;
	return true;
}

static bool MatchTexCoordsWithOffset( const vec2_t st0, const vec2_t st1, const MaterialRaw *material, int *uOffset, int *vOffset )
{
	vec2_t delta;
	vec2_t shiftAmt;
	Vec2Sub( st1, st0, delta );
	shiftAmt[0] = floor( delta[0] + 0.5f );
	shiftAmt[1] = floor( delta[1] + 0.5f );
	*uOffset = (int)shiftAmt[0];
	*vOffset = (int)shiftAmt[1];
	delta[0] = (delta[0] - shiftAmt[0]) * material->info.width;
	delta[1] = (delta[1] - shiftAmt[1]) * material->info.height;
	if ( Vec2LengthSq( delta ) > 0.25f ) return false;
	return true;
}

static void ApplyTriangleUVOffsets( AssemblyContext *context, unsigned int firstVert, const unsigned short *indices, const LayeredMaterialDesc *lyrMtlDesc, unsigned int tri, const int *uOffset, const int *vOffset )
{
	unsigned int vertIndices[3];
	unsigned int corner;
	unsigned int layerIndex;
	for ( corner = 0; corner < 3; corner++ ) vertIndices[corner] = firstVert + indices[tri + corner];
	if ( !(lyrMtlDesc->mtlRaw[0]->info.toolFlags & 0x80) )
	{
		for ( corner = 0; corner < 3; corner++ )
		{
			context->verts[vertIndices[corner]].texCoord[0] -= uOffset[0];
			context->verts[vertIndices[corner]].texCoord[1] -= vOffset[0];
		}
	}
	for ( layerIndex = 1; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
	{
		if ( !(lyrMtlDesc->mtlRaw[layerIndex]->info.toolFlags & 0x80) )
		{
			for ( corner = 0; corner < 3; corner++ )
			{
				context->vertLayerData[vertIndices[corner]].texCoord[layerIndex - 1][0] -= uOffset[layerIndex];
				context->vertLayerData[vertIndices[corner]].texCoord[layerIndex - 1][1] -= vOffset[layerIndex];
			}
		}
	}
}

static void RecenterTexCoords( AssemblyContext *context, unsigned int firstVert, unsigned int vertCount, const LayeredMaterialDesc *lyrMtlDesc )
{
	unsigned int layerIndex;
	if ( !(lyrMtlDesc->mtlRaw[0]->info.toolFlags & 0x80) )
		RecenterTexCoordStream( lyrMtlDesc->mtlRaw[0], context->verts[firstVert].texCoord, sizeof( AssemblyVertex ) / sizeof( float ), vertCount );
	for ( layerIndex = 1; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
	{
		if ( !(lyrMtlDesc->mtlRaw[layerIndex]->info.toolFlags & 0x80) )
			RecenterTexCoordStream( lyrMtlDesc->mtlRaw[layerIndex], context->vertLayerData[firstVert].texCoord[layerIndex - 1], sizeof( LayeredVertexData ) / sizeof( float ), vertCount );
	}
}

static unsigned int MergeDuplicateVerts( AssemblyContext *context, unsigned int firstVert, unsigned int vertCount, unsigned short *indices, unsigned int indexCount, const triRecord_t *tris, int lightmapNum )
{
	int				vertTri[MAX_SOUP_MERGE_VERTS];
	unsigned short	vertNum;
	unsigned int	k;
	unsigned short	other;

	if ( vertCount > MAX_SOUP_MERGE_VERTS )
		Error( "MergeDuplicateVerts: %i vertices > %i\n", vertCount, MAX_SOUP_MERGE_VERTS );
	for ( other = 0, vertNum = 0; other < vertCount; other += 3, vertNum++ )
	{
		vertTri[other + 0] = vertNum;
		vertTri[other + 1] = vertNum;
		vertTri[other + 2] = vertNum;
	}
	for ( vertNum = 1; vertNum < vertCount; )
	{
		for ( other = 0; other < vertNum; other++ )
		{
			if ( DrawVertsEquivalent( context, firstVert + other, firstVert + vertNum, &tris[vertTri[other]], &tris[vertTri[vertNum]], lightmapNum ) )
			{
				vertCount--;
				context->verts[firstVert + vertNum] = context->verts[firstVert + vertCount];
				if ( context->vertLayerData ) context->vertLayerData[firstVert + vertNum] = context->vertLayerData[firstVert + vertCount];
				vertTri[vertNum] = vertTri[vertCount];
				for ( k = 0; k < indexCount; k++ )
				{
					if ( indices[k] == vertNum )
						indices[k] = other;
					else if ( indices[k] == vertCount )
						indices[k] = vertNum;
				}
				goto nextVert;
			}
		}
		vertNum++;
		nextVert:;
	}
	return vertCount;
}

static bool SplitSoupByGroups( AssemblyContext *context, const triSoup_t *soup )
{
	unsigned short *labelsList;
	unsigned int groupCount;
	AssemblyVertex *verts;
	LayeredVertexData *vertLayersBuf;
	unsigned short *indexCopyBuf;
	unsigned short *indexMap;
	unsigned int idxCountNum, groupId, triIndex, cornerIdx, vertIndex;
	triSoup_t subSoup;
	labelsList = new unsigned short[soup->indexCount / 3];
	groupCount = LabelSoupTriGroups( context, soup, labelsList );
#line 4626
	assert( groupCount >= 1 );
	if ( groupCount == 1 )
	{
		delete[] labelsList;
		return false;
	}
	verts = new AssemblyVertex[soup->vertCount];
	memcpy( verts, &context->verts[soup->firstVert], sizeof( AssemblyVertex ) * soup->vertCount );
	if ( context->vertLayerData )
	{
		vertLayersBuf = new LayeredVertexData[soup->vertCount];
		memcpy( vertLayersBuf, &context->vertLayerData[soup->firstVert], sizeof( LayeredVertexData ) * soup->vertCount );
	}
	else vertLayersBuf = NULL;
	indexCopyBuf = new unsigned short[soup->indexCount];
	memcpy( indexCopyBuf, &context->indices[soup->firstIndex], sizeof( unsigned short ) * soup->indexCount );
	indexMap = new unsigned short[soup->indexCount];
	idxCountNum = soup->indexCount;
	groupId = 0;
	while ( groupCount )
	{
		subSoup.materialIndex = soup->materialIndex;
		subSoup.reflectionProbeIndex = soup->reflectionProbeIndex;
		subSoup.primaryLightIndex = soup->primaryLightIndex;
		subSoup.lmapIndex = soup->lmapIndex;
		subSoup.castsSunShadow = soup->castsSunShadow;
		subSoup.firstIndex = context->indexCount;
		subSoup.indexCount = 0;
		subSoup.firstVert = context->vertCount;
		subSoup.vertCount = 0;
		memset( indexMap, -1, sizeof( unsigned short ) * idxCountNum );
		while ( !subSoup.indexCount )
		{
			groupId++;
			for ( triIndex = 0; triIndex < idxCountNum / 3; triIndex++ )
			{
				if ( labelsList[triIndex] != groupId ) continue;
				for ( cornerIdx = 0; cornerIdx < 3; cornerIdx++ )
				{
					vertIndex = indexCopyBuf[triIndex * 3 + cornerIdx];
					if ( indexMap[vertIndex] >= subSoup.indexCount )
					{
						context->verts[subSoup.firstVert + subSoup.vertCount] = verts[vertIndex];
						if ( vertLayersBuf ) context->vertLayerData[subSoup.firstVert + subSoup.vertCount] = vertLayersBuf[vertIndex];
						indexMap[vertIndex] = subSoup.vertCount;
#line 4681
						assertMsg( indexMap[vertIndex] == subSoup.vertCount, "%i, %i", indexMap[vertIndex], subSoup.vertCount );
						subSoup.vertCount++;
					}
					context->indices[subSoup.firstIndex + subSoup.indexCount++] = indexMap[vertIndex];
				}
			}
		}
		groupCount--;
		PartitionSoup_r( context, &subSoup, false );
	}
	// Native cod4map.exe omits delete[] layerData.
	delete[] indexMap;
	delete[] indexCopyBuf;
	delete[] verts;
	delete[] labelsList;
	return true;
}

static void ClassifyTriVertsByAxis( const AssemblyContext *context, const triSoup_t *soup, unsigned int axis, float splitValue, byte *isLess, byte *isGreater )
{
	unsigned int triIndex, cornerIdx, vertIndex;
	unsigned int curTally[2];
	byte areAnyLess;
	byte areAnyGreater;
	float dist;
	memset( isLess, 0, soup->vertCount );
	memset( isGreater, 0, soup->vertCount );
	curTally[0] = 0;
	curTally[1] = 0;
	for ( triIndex = 0; triIndex < soup->indexCount; triIndex += 3 )
	{
		areAnyLess = false;
		areAnyGreater = false;
		for ( cornerIdx = 0; cornerIdx < 3; cornerIdx++ )
		{
			vertIndex = context->indices[soup->firstIndex + triIndex + cornerIdx];
#line 4724
			assertWithInt( vertIndex >= 0 && vertIndex < soup->vertCount, vertIndex );
			dist = context->verts[soup->firstVert + vertIndex].xyz[axis] - splitValue;
			if ( dist < -0.001f ) areAnyLess = true;
			else if ( dist > 0.001f ) areAnyGreater = true;
		}
		if ( !areAnyLess && !areAnyGreater )
		{
			if ( curTally[0] < curTally[1] )
			{
				areAnyLess = true; areAnyGreater = false;
			}
			else
			{
				areAnyLess = false; areAnyGreater = true;
			}
		}
#line 4746
		assert( areAnyLess || areAnyGreater );
		curTally[0] += areAnyLess;
		curTally[1] += areAnyGreater;
		for ( cornerIdx = 0; cornerIdx < 3; cornerIdx++ )
		{
			isLess[context->indices[soup->firstIndex + triIndex + cornerIdx]] = isLess[context->indices[soup->firstIndex + triIndex + cornerIdx]] | areAnyLess;
			isGreater[context->indices[soup->firstIndex + triIndex + cornerIdx]] = isGreater[context->indices[soup->firstIndex + triIndex + cornerIdx]] | areAnyGreater;
		}
	}
}

static void SplitTrisByClassification( const AssemblyContext *context, const triSoup_t *soup, const byte *isLess, const byte *isGreater, unsigned short **remap, unsigned short **indexBuffers, unsigned int *indexCount, AssemblyVertex **vertexBuffers, LayeredVertexData **layerBuffers, unsigned int *vertCount )
{
	const AssemblyVertex *vertices;
	const LayeredVertexData *layerData;
	unsigned int triangleIndex;
	unsigned int cornerPt;
	unsigned short vertIndex;
	bool areAllLess;
	bool areAllGreater;
	vertices = &context->verts[soup->firstVert];
	layerData = context->vertLayerData ? &context->vertLayerData[soup->firstVert] : NULL;
	if ( !vertexBuffers )
	{
		vertCount[0] = soup->vertCount;
		vertCount[1] = soup->vertCount;
	}
	indexCount[0] = 0;
	indexCount[1] = 0;
	for ( triangleIndex = 0; triangleIndex < soup->indexCount; triangleIndex += 3 )
	{
		areAllLess = true;
		areAllGreater = true;
		for ( cornerPt = 0; cornerPt < 3; cornerPt++ )
		{
			if ( !isLess[context->indices[soup->firstIndex + triangleIndex + cornerPt]] ) areAllLess = false;
			if ( !isGreater[context->indices[soup->firstIndex + triangleIndex + cornerPt]] ) areAllGreater = false;
		}
#line 4806
		assert( areAllLess || areAllGreater );
		if ( areAllLess && areAllGreater )
		{
			if ( indexCount[0] < indexCount[1] ) areAllGreater = false;
			else areAllLess = false;
		}
		for ( cornerPt = 0; cornerPt < 3; cornerPt++ )
		{
			vertIndex = context->indices[soup->firstIndex + triangleIndex + cornerPt];
			if ( vertexBuffers ) vertIndex = MapSplitVert( vertIndex, areAllGreater, remap, vertices, layerData, vertexBuffers, layerBuffers, vertCount );
			indexBuffers[areAllGreater][indexCount[areAllGreater]] = vertIndex;
			indexCount[areAllGreater]++;
		}
	}
}

static unsigned int LabelSoupTriGroups( const AssemblyContext *context, const triSoup_t *soup, unsigned short *groupIds )
{
	unsigned short id;
	unsigned int groupCount;
	unsigned int triIndex;
	unsigned int otherIndex;
	id = 1;
	groupCount = 0;
	for ( triIndex = 0; triIndex < soup->indexCount / 3; triIndex++ )
	{
		groupIds[triIndex] = 0;
		for ( otherIndex = 0; otherIndex < triIndex; otherIndex++ )
		{
			if ( groupIds[triIndex] == groupIds[otherIndex] )
				continue;
			if ( !TrianglesShareEdge( context, soup, triIndex * 3, otherIndex * 3 ) )
				continue;
			if ( groupIds[triIndex] )
			{
				ReplaceTriGroupId( groupIds, triIndex, groupIds[triIndex], groupIds[otherIndex] );
				groupCount--;
			}
			groupIds[triIndex] = groupIds[otherIndex];
		}
		if ( !groupIds[triIndex] )
		{
			groupIds[triIndex] = id++;
			groupCount++;
		}
	}
	return groupCount;
}

static bool TrianglesShareEdge( const AssemblyContext *context, const triSoup_t *soup, unsigned int tri0, unsigned int tri1 )
{
	const AssemblyVertex *vertices;
	const unsigned short *vertIndexes;
	unsigned int i, b, a0, prevJ;
	vertices = &context->verts[soup->firstVert];
	vertIndexes = &context->indices[soup->firstIndex];
	for ( a0 = 2, i = 0; i < 3; a0 = i++ )
	{
		for ( prevJ = 2, b = 0; b < 3; prevJ = b++ )
		{
			if ( Vec3Compare( vertices[vertIndexes[tri0 + a0]].xyz, vertices[vertIndexes[tri1 + b]].xyz )
				&& Vec3Compare( vertices[vertIndexes[tri0 + i]].xyz, vertices[vertIndexes[tri1 + prevJ]].xyz ) ) return true;
		}
	}
	return false;
}

static void ReplaceTriGroupId( unsigned short *groupIds, unsigned int count, unsigned short oldId, unsigned short newId )
{
	unsigned int index;
	for ( index = 0; index < count; index++ )
	{
		if ( groupIds[index] == oldId ) groupIds[index] = newId;
	}
}

static bool SplitSoupOnAxis( AssemblyContext *context, triSoup_t *soup, int axis, float splitValue )
{
	unsigned int side;
	bool big;
	triSoup_t subSoup;
	LayeredVertexData *newLayerData[2];
	AssemblyVertex *splitVerts[2];
	unsigned int indexCount[2];
	unsigned short *splitIndices[2];
	bool ready;
	unsigned short *vertRemap[2];
	byte *negPtr;
	unsigned int vertCount[2];
	byte *positiveMask;
	big = soup->vertCount > MAX_SOUP_VERTS;
	for ( side = 0; side < 2; side++ )
	{
		splitVerts[side] = big ? new AssemblyVertex[soup->vertCount] : NULL;
		newLayerData[side] = big ? new LayeredVertexData[soup->vertCount] : NULL;
		splitIndices[side] = new unsigned short[soup->indexCount];
		vertRemap[side] = new unsigned short[soup->vertCount];
		vertCount[side] = 0;
		indexCount[side] = 0;
	}
	negPtr = new byte[soup->vertCount];
	positiveMask = new byte[soup->vertCount];
	ClassifyTriVertsByAxis( context, soup, axis, splitValue, negPtr, positiveMask );
	memset( vertRemap[0], -1, sizeof( unsigned short ) * soup->vertCount );
	memset( vertRemap[1], -1, sizeof( unsigned short ) * soup->vertCount );
	vertCount[0] = 0;
	vertCount[1] = 0;
	if ( big )
		SplitTrisByClassification( context, soup, negPtr, positiveMask, vertRemap, splitIndices, indexCount, splitVerts, newLayerData, vertCount );
	else
		SplitTrisByClassification( context, soup, negPtr, positiveMask, vertRemap, splitIndices, indexCount, NULL, NULL, vertCount );
	ready = indexCount[0] && indexCount[1];
	if ( ready )
	{
#line 4868
		assert( vertCount[0] );
		assert( vertCount[1] );
		assert( vertCount[0] + vertCount[1] >= soup->vertCount );
		subSoup.materialIndex = soup->materialIndex;
		subSoup.reflectionProbeIndex = soup->reflectionProbeIndex;
		subSoup.primaryLightIndex = soup->primaryLightIndex;
		subSoup.lmapIndex = soup->lmapIndex;
		subSoup.castsSunShadow = soup->castsSunShadow;
		for ( side = 0; side < 2; side++ )
		{
			if ( big )
			{
				subSoup.firstVert = context->vertCount;
				subSoup.vertCount = vertCount[side];
				memcpy( &context->verts[subSoup.firstVert], splitVerts[side], sizeof( AssemblyVertex ) * subSoup.vertCount );
				if ( context->vertLayerData ) memcpy( &context->vertLayerData[subSoup.firstVert], newLayerData[side], sizeof( LayeredVertexData ) * subSoup.vertCount );
			}
			else
			{
				subSoup.firstVert = soup->firstVert;
				subSoup.vertCount = soup->vertCount;
			}
			subSoup.firstIndex = context->indexCount;
			subSoup.indexCount = indexCount[side];
			memcpy( &context->indices[subSoup.firstIndex], splitIndices[side], sizeof( unsigned short ) * subSoup.indexCount );
			PartitionSoup_r( context, &subSoup, false );
#line 4896
			sanityCheck( context->vertCount >= subSoup.firstVert + subSoup.vertCount );
			sanityCheck( context->indexCount == subSoup.firstIndex + subSoup.indexCount );
		}
	}
	delete[] positiveMask;
	delete[] negPtr;
	for ( side = 0; side < 2; side++ )
	{
		delete[] vertRemap[side];
		delete[] splitIndices[side];
		delete[] newLayerData[side];
		delete[] splitVerts[side];
	}
	return ready;
}

static unsigned short MapSplitVert( unsigned short vertIndex, unsigned int side, unsigned short **remap, const AssemblyVertex *verts, const LayeredVertexData *layerData, AssemblyVertex **vertexBuffers, LayeredVertexData **layerBuffers, unsigned int *vertCount )
{
	if ( remap[side][vertIndex] >= vertCount[side] )
	{
		remap[side][vertIndex] = vertCount[side];
		vertexBuffers[side][vertCount[side]] = verts[vertIndex];
		if ( layerData ) layerBuffers[side][vertCount[side]] = layerData[vertIndex];
		vertCount[side]++;
	}
	return remap[side][vertIndex];
}

static void EmitSoup( AssemblyContext *context, const triSoup_t *soup )
{
	DiskTriangleSoup *tris;
#line 4919
	assert( soup->vertCount );
	assert( soup->indexCount );
	assertWithInt( (soup->primaryLightIndex >= 0 && soup->primaryLightIndex < primaryLightCount) || soup->primaryLightIndex == 0, soup->primaryLightIndex );
	if ( context->triCount == MAX_MAP_TRIANGLE_SURFS ) Error( "MAX_MAP_TRIANGLE_SURFS" );
	tris = &context->tris[context->triCount];
	context->triCount++;
	tris->materialIndex = soup->materialIndex;
	tris->reflectionProbeIndex = soup->reflectionProbeIndex;
#line 4930
	sanityCheck( tris->reflectionProbeIndex == soup->reflectionProbeIndex );
	tris->primaryLightIndex = soup->primaryLightIndex;
	sanityCheckMsg( tris->primaryLightIndex == soup->primaryLightIndex, "%i, %i", tris->primaryLightIndex, soup->primaryLightIndex );
	tris->lightmapIndex = soup->lmapIndex;
	sanityCheck( tris->lightmapIndex == soup->lmapIndex );
	tris->firstVertex = soup->firstVert;
	tris->vertexCount = truncate_cast<unsigned short>( soup->vertCount );
	tris->indexCount = truncate_cast<unsigned short>( soup->indexCount );
	tris->firstIndex = soup->firstIndex;
	tris->castsSunShadow = CastsSunShadow( soup->castsSunShadow );
	context->indexCount += tris->indexCount;
#line 4942
	sanityCheck( context->vertCount == tris->firstVertex || context->vertCount == tris->firstVertex + tris->vertexCount );
	context->vertCount = tris->firstVertex + tris->vertexCount;
	if ( context->vertCount > context->maxVertCount )
		Error( "MAX_MAP_DRAW_VERTS (%i) exceeded for %s geometry\n", context->maxVertCount, context->name );
}

static unsigned int PrepareTriSoupVertices( AssemblyContext *context, unsigned int firstVert, unsigned int vertCount, unsigned short *indices, unsigned int indexCount, const triRecord_t *tris, int lightmapNum )
{
	if ( LayeredMaterialNeedsUVAlignment( tris[0].lyrMtlDesc ) )
	{
		AlignNeighborUVs( context, firstVert, vertCount, indices, indexCount, tris[0].lyrMtlDesc, lightmapNum );
		RecenterTexCoords( context, firstVert, vertCount, tris[0].lyrMtlDesc );
	}
	return MergeDuplicateVerts( context, firstVert, vertCount, indices, indexCount, tris, lightmapNum );
}

static bool MaterialTexCoordsMatch( const vec2_t st0, const vec2_t st1, const MaterialRaw *material )
{
	return MatchTexCoords( st0, st1, material->info.width, material->info.height );
}

static bool LayeredMaterialNeedsUVAlignment( const LayeredMaterialDesc *lyrMtlDesc )
{
	unsigned int layerIndex;
	for ( layerIndex = 0; layerIndex < lyrMtlDesc->layerCount; layerIndex++ )
	{
		if ( !(lyrMtlDesc->mtlRaw[layerIndex]->info.toolFlags & 0x80) ) return true;
	}
	return false;
}

static void PartitionSoup_r( AssemblyContext *context, triSoup_t *soup, bool tryGroupSplit )
{
	vec3_t mins;
	vec3_t maxs;
	vec3_t halfExtents;
	int axisPair[3];
	unsigned int pos;
	unsigned int axisNum;
	int axis;
	if ( soup->vertCount <= MAX_SOUP_VERTS && soup->indexCount <= MAX_SOUP_INDICES )
	{
		EmitSoup( context, soup );
		return;
	}
	if ( tryGroupSplit && SplitSoupByGroups( context, soup ) ) return;
	ClearBounds( mins, maxs );
	for ( pos = 0; pos < soup->indexCount; pos++ )
		AddPointToBounds( context->verts[soup->firstVert + context->indices[soup->firstIndex + pos]].xyz, mins, maxs );
	Vec3Sub( maxs, mins, halfExtents );
	SortAxesByExtent( halfExtents, axisPair );
	for ( axisNum = 0; axisNum < 3; axisNum++ )
	{
		axis = axisPair[axisNum];
		if ( SplitSoupOnAxis( context, soup, axis, (maxs[axis] + mins[axis]) * 0.5 ) ) return;
	}
	if ( soup->vertCount > MAX_SOUP_VERTS || soup->indexCount > MAX_SOUP_PARTITION_INDICES )
		Error( "couldn't partition large draw surface on any axis" );
	EmitSoup( context, soup );
}

static void ClusterTriRecords( triRecord_t *tris, int triCount, const int *indexMap )
{
	unsigned short groupCount;
	groupCount = LabelAdjacentTris( &tris, &triCount, 1, indexMap );
	groupCount = MergeNearbyTriGroups( tris, triCount, groupCount );
	if ( tris[0].lyrMtlDesc->layerCount > 1 )
		RecordLayeredMaterialGroupAreas( tris, triCount, groupCount );
}

static void EmitSoupFromRecords( AssemblyContext *context, triRecord_t *tris, int triCount, tree_t *tree )
{
	TangentSpaceSources tsSources;
	int contents;
	triSoup_t soup;
	vec4_t plane;
	int normalMapIndex;
	int sflags;
	triRecord_t *record;
	int stop;
	triRecord_t *firstTri;
	int cullGroupIndex;
	int layerIndex;
	int first;
	winding_t *w;
	tsSources.xyzStride = sizeof( AssemblyVertex );
	tsSources.normalStride = sizeof( AssemblyVertex );
	if ( context->indexCount + 3 * triCount > context->maxIndexCount )
		Error( "MAX_MAP_DRAW_INDICES (%i) exceeded for %s geometry", context->maxIndexCount, context->name );
	for ( first = 0; first < triCount; first = stop )
	{
		firstTri = &tris[first];
#line 5066
		assert( firstTri->reflectionProbeIndex != REFLECTION_PROBE_INVALID );
		sflags = firstTri->lyrMtlDesc->mtlRaw[0]->info.surfaceFlags;
		contents = firstTri->lyrMtlDesc->mtlRaw[0]->info.contents;
		soup.materialIndex = firstTri->lyrMtlDesc->materialIndex;
		soup.reflectionProbeIndex = firstTri->reflectionProbeIndex;
#line 5072
		sanityCheck( soup.reflectionProbeIndex == firstTri->reflectionProbeIndex );
		soup.primaryLightIndex = firstTri->primaryLightIndex;
		sanityCheck( soup.primaryLightIndex == firstTri->primaryLightIndex );
		soup.lmapIndex = firstTri->lmapIndex;
		soup.lyrMtlDesc = firstTri->lyrMtlDesc;
		soup.firstVert = context->vertCount;
		soup.vertCount = 0;
		soup.firstIndex = context->indexCount;
		soup.indexCount = 0;
		soup.castsSunShadow = firstTri->castsSunShadow;
		for ( stop = first; stop < triCount && tris[stop].triGroupId == firstTri->triGroupId; stop++ )
		{
			record = &tris[stop];
			if ( soup.castsSunShadow < record->castsSunShadow ) soup.castsSunShadow = record->castsSunShadow;
			context->indices[soup.firstIndex + soup.indexCount++] = AddSoupVert( context, &soup, &triGlob.verts[record->vertIndex[0]] );
			context->indices[soup.firstIndex + soup.indexCount++] = AddSoupVert( context, &soup, &triGlob.verts[record->vertIndex[1]] );
			context->indices[soup.firstIndex + soup.indexCount++] = AddSoupVert( context, &soup, &triGlob.verts[record->vertIndex[2]] );
			if ( entity_num ) continue;
			cullGroupIndex = firstTri->visGroupIndex - numCells;
			if ( cullGroupIndex < 0 ) continue;
			w = AllocWinding( 3 );
			w->ptCount = 3;
			Vec3Copy( triGlob.verts[record->vertIndex[0]].xyz, w->pts[0] );
			Vec3Copy( triGlob.verts[record->vertIndex[1]].xyz, w->pts[1] );
			Vec3Copy( triGlob.verts[record->vertIndex[2]].xyz, w->pts[2] );
			AddPointToBounds( w->pts[0], context->cullGroupBounds[cullGroupIndex].mins, context->cullGroupBounds[cullGroupIndex].maxs );
			AddPointToBounds( w->pts[1], context->cullGroupBounds[cullGroupIndex].mins, context->cullGroupBounds[cullGroupIndex].maxs );
			AddPointToBounds( w->pts[2], context->cullGroupBounds[cullGroupIndex].mins, context->cullGroupBounds[cullGroupIndex].maxs );
			PlaneFromPoints( plane, w->pts[0], w->pts[1], w->pts[2] );
			FilterTriWindingIntoCells( w, plane, record, tree->headnode );
		}
#line 5115
		assert( soup.vertCount > 0 );
		soup.vertCount = PrepareTriSoupVertices( context, soup.firstVert, soup.vertCount, &context->indices[soup.firstIndex], soup.indexCount, firstTri, firstTri->lmapIndex );
		assert( soup.vertCount > 0 );
		tsSources.xyz = context->verts[soup.firstVert].xyz;
		tsSources.normal = context->verts[soup.firstVert].normal;
		if ( !soup.lyrMtlDesc->normalMapCount )
		{
			tsSources.stStride = sizeof( AssemblyVertex );
			tsSources.tangentStride = sizeof( AssemblyVertex );
			tsSources.binormalStride = sizeof( AssemblyVertex );
			tsSources.st = context->verts[soup.firstVert].texCoord;
			tsSources.tangent = context->verts[soup.firstVert].tangent;
			tsSources.binormal = context->verts[soup.firstVert].binormal;
			CalculateTangentSpace( &tsSources, soup.vertCount, &context->indices[soup.firstIndex], soup.indexCount );
		}
		else
		{
			layerIndex = soup.lyrMtlDesc->normalMapLayers[0];
			if ( !layerIndex )
			{
				tsSources.st = context->verts[soup.firstVert].texCoord;
				tsSources.stStride = sizeof( AssemblyVertex );
			}
			else
			{
				tsSources.st = context->vertLayerData[soup.firstVert].texCoord[layerIndex - 1];
				tsSources.stStride = sizeof( LayeredVertexData );
			}
			tsSources.tangent = context->verts[soup.firstVert].tangent;
			tsSources.binormal = context->verts[soup.firstVert].binormal;
			tsSources.tangentStride = sizeof( AssemblyVertex );
			tsSources.binormalStride = sizeof( AssemblyVertex );
			CalculateTangentSpace( &tsSources, soup.vertCount, &context->indices[soup.firstIndex], soup.indexCount );
			tsSources.stStride = sizeof( LayeredVertexData );
			tsSources.tangentStride = sizeof( LayeredVertexData );
			tsSources.binormalStride = sizeof( LayeredVertexData );
			for ( normalMapIndex = 1; normalMapIndex < soup.lyrMtlDesc->normalMapCount; normalMapIndex++ )
			{
				layerIndex = soup.lyrMtlDesc->normalMapLayers[normalMapIndex];
#line 5158
				assert( layerIndex > 0 );
				tsSources.st = context->vertLayerData[soup.firstVert].texCoord[layerIndex - 1];
				tsSources.tangent = context->vertLayerData[soup.firstVert].tangent[normalMapIndex - 1];
				tsSources.binormal = context->vertLayerData[soup.firstVert].binormal[normalMapIndex - 1];
				CalculateTangentSpace( &tsSources, soup.vertCount, &context->indices[soup.firstIndex], soup.indexCount );
			}
		}
		PartitionSoup_r( context, &soup, true );
	}
}

static void SortAxesByExtent( const vec3_t extents, int axes[3] )
{
	if ( extents[0] <= extents[1] )
	{
		if ( extents[1] <= extents[2] )
		{
			axes[0] = 0; axes[1] = 1; axes[2] = 2;
		}
		else if ( extents[0] <= extents[2] )
		{
			axes[0] = 0; axes[1] = 2; axes[2] = 1;
		}
		else
		{
			axes[0] = 2; axes[1] = 0; axes[2] = 1;
		}
	}
	else
	{
		if ( extents[0] <= extents[2] )
		{
			axes[0] = 1; axes[1] = 0; axes[2] = 2;
		}
		else if ( extents[1] <= extents[2] )
		{
			axes[0] = 1; axes[1] = 2; axes[2] = 0;
		}
		else
		{
			axes[0] = 2; axes[1] = 1; axes[2] = 0;
		}
	}
}

static void BuildCellAabbTree( AssemblyContext *context )
{
	GenericAabbTreeOptions options;
	unsigned int itemIdxCur;
	int vertIndex;
	int nodeCount;
	int nPos;
	unsigned int firstSurface;
	DiskGfxAabbTree *node;
	const DiskTriangleSoup *soup;
	vec3_t bounds[2][MAX_AABB_TREE_STACK_ITEMS];
	node = &context->aabbTrees[context->aabbCount];
	if ( node->surfaceCount <= MAX_AABB_TREE_LEAF_SURFACES )
	{
		node->childCount = 0;
		context->aabbCount++;
		return;
	}
	options.items = &context->tris[node->firstSurface];
	options.itemCount = node->surfaceCount;
	options.itemSize = sizeof( DiskTriangleSoup );
	options.reorderBounds = 0;
	if ( node->surfaceCount <= ARRAY_COUNT( bounds[0] ) )
	{
		options.mins = bounds[0];
		options.maxs = bounds[1];
	}
	else
	{
		options.mins = new vec3_t[node->surfaceCount];
		options.maxs = new vec3_t[node->surfaceCount];
	}
	options.nodes = new GenericAabbTree[MAX_MAP_AABB_TREES];
	options.maxNodes = MAX_MAP_AABB_TREES;
	options.minItemsPerLeaf = 4;
	options.maxLeafItems = MAX_AABB_TREE_LEAF_SURFACES;
	for ( itemIdxCur = 0; itemIdxCur < node->surfaceCount; itemIdxCur++ )
	{
		soup = &context->tris[node->firstSurface + itemIdxCur];
		ClearBounds( options.mins[itemIdxCur], options.maxs[itemIdxCur] );
		for ( vertIndex = 0; vertIndex < soup->vertexCount; vertIndex++ )
			AddPointToBounds( context->verts[soup->firstVertex + vertIndex].xyz, options.mins[itemIdxCur], options.maxs[itemIdxCur] );
	}
	nodeCount = BuildAabbTree( &options );
	if ( nodeCount + context->aabbCount > MAX_MAP_AABB_TREES )
		Error( "MAX_MAP_AABB_TREES (%i) exceeded\n", MAX_MAP_AABB_TREES );
	firstSurface = node->firstSurface;
	for ( nPos = 0; nPos < nodeCount; nPos++ )
	{
		node = &context->aabbTrees[context->aabbCount];
		context->aabbCount++;
		node->firstSurface = options.nodes[nPos].firstItem + firstSurface;
		node->surfaceCount = options.nodes[nPos].itemCount;
		node->childCount = options.nodes[nPos].childCount;
	}
	delete[] options.nodes;
	if ( options.mins != bounds[0] )
	{
		delete[] options.mins;
		delete[] options.maxs;
	}
}

static int __cdecl CompareTriVertRemaps( const void *elem0, const void *elem1 )
{
	int vertIndex0;
	int vert1;
	int idx0;
	int idx1;
	vertIndex0 = *(const int *)elem0;
	vert1 = *(const int *)elem1;
	idx0 = triGlob.indexMap[vertIndex0];
	idx1 = triGlob.indexMap[vert1];
	return idx0 - idx1;
}

static bool CompareTrisForSoups( const triRecord_t &tri0, const triRecord_t tri1 )
{
	if ( tri0.visGroupIndex != tri1.visGroupIndex )
		return tri0.visGroupIndex < tri1.visGroupIndex;
	if ( tri0.lyrMtlDesc != tri1.lyrMtlDesc )
		return tri0.lyrMtlDesc < tri1.lyrMtlDesc;
	if ( tri0.reflectionProbeIndex != tri1.reflectionProbeIndex )
		return tri0.reflectionProbeIndex < tri1.reflectionProbeIndex;
	if ( tri0.primaryLightIndex != tri1.primaryLightIndex )
		return tri0.primaryLightIndex < tri1.primaryLightIndex;
	if ( tri0.lmapIndex != tri1.lmapIndex )
		return tri0.lmapIndex < tri1.lmapIndex;
	if ( !s_compareSunShadowFlags )
		return false;
	return tri0.castsSunShadow < tri1.castsSunShadow;
}

static void EmitTriSoups( AssemblyContext *context, tree_t *tree, const int *indexMap )
{
	int i;
	int j;
	int cellIndex;
	int cullGroupIndex;
	int visGroupIndex;
	bool ready;
	if ( !entity_num )
	{
		memset( cellCullGroupBits, 0, sizeof( cellCullGroupBits ) );
		for ( i = 0; i < numCullGroups; i++ )
			ClearBounds( context->cullGroupBounds[i].mins, context->cullGroupBounds[i].maxs );
		for ( cellIndex = 0; cellIndex < numCells; cellIndex++ )
			dcells[cellIndex].aabbTreeIndex[context->type] = 0x8000;
	}
	std::sort( triGlob.tris, triGlob.tris + triGlob.triCount, CompareTrisForSoups );
	cellIndex = -1;
	cullGroupIndex = -1;
	visGroupIndex = -1;
	ready = false;
	for ( i = 0; i < triGlob.triCount; i = j )
	{
		for ( j = i + 1; j < triGlob.triCount && j - i < 0x5555; j++ )
		{
			if ( CompareTrisForSoups( triGlob.tris[i], triGlob.tris[j] ) ) break;
		}
		if ( (triGlob.tris[i].lyrMtlDesc->mtlRaw[0]->info.surfaceFlags & (SURF_NODRAW | SURF_NOCASTSHADOW)) == (SURF_NODRAW | SURF_NOCASTSHADOW) ) continue;
#line 5293
		assert( j - i >= 1 );
		if ( !entity_num && visGroupIndex != triGlob.tris[i].visGroupIndex )
		{
			visGroupIndex = triGlob.tris[i].visGroupIndex;
#line 5300
			assert( triGlob.tris[i].visGroupIndex >= 0 );
			if ( visGroupIndex < numCells )
			{
				cellIndex = visGroupIndex;
				cullGroupIndex = -1;
				if ( ready ) BuildCellAabbTree( context );
				dcells[cellIndex].aabbTreeIndex[context->type] = context->aabbCount;
				context->aabbTrees[context->aabbCount].firstSurface = context->triCount;
				context->aabbTrees[context->aabbCount].surfaceCount = 0;
				context->aabbTrees[context->aabbCount].childCount = 0;
				ready = true;
			}
			else
			{
				if ( ready ) BuildCellAabbTree( context );
				ready = false;
				cellIndex = -1;
				cullGroupIndex = visGroupIndex - numCells;
				context->cullGroupBounds[cullGroupIndex].firstSurface = context->triCount;
				context->cullGroupBounds[cullGroupIndex].surfaceCount = 0;
			}
		}
		ClusterTriRecords( &triGlob.tris[i], j - i, indexMap );
		EmitSoupFromRecords( context, &triGlob.tris[i], j - i, tree );
		if ( !entity_num )
		{
			if ( triGlob.tris[i].visGroupIndex < numCells )
			{
				DiskGfxAabbTree *aabbTree = &context->aabbTrees[dcells[triGlob.tris[i].visGroupIndex].aabbTreeIndex[context->type]];
				aabbTree->surfaceCount = context->triCount - aabbTree->firstSurface;
			}
			else
			{
				DiskGfxCullGroup *cullGroup = &context->cullGroupBounds[triGlob.tris[i].visGroupIndex - numCells];
				cullGroup->surfaceCount = context->triCount - cullGroup->firstSurface;
			}
		}
	}
	if ( ready ) BuildCellAabbTree( context );
	if ( !entity_num )
	{
		for ( cellIndex = 0; cellIndex < numCells; cellIndex++ )
		{
			if ( dcells[cellIndex].aabbTreeIndex[context->type] != 0x8000 ) continue;
			dcells[cellIndex].aabbTreeIndex[context->type] = truncate_cast< unsigned short >( context->aabbCount );
			context->aabbTrees[context->aabbCount].firstSurface = 0;
			context->aabbTrees[context->aabbCount].surfaceCount = 0;
			context->aabbTrees[context->aabbCount].childCount = 0;
			BuildCellAabbTree( context );
		}
	}
}

static void TrisAllocGridTree()
{
	AllocGridTree();
}

static void TrisFreeGridTree()
{
	FreeGridTree();
}

static void EmitGeometry( int trisType, entity_t *e, tree_t *tree )
{
	AssemblyContext *context;
	int *indexMap;
	context = &simpleVerts.contexts[trisType];
#line 5390
	assert( GetTrisTransientMode() == TRIS_TRANSIENT_WORIG );
	TrisBeginStep( "triangulating all windings" );
	AssembleTriangleRecords( context );
	if ( !entity_num ) _printf( "%i self-tjunctions fixed\n%i degenerate tris removed\n", numSelfTJuncs, triGlob.degenerateTriCount );
	TrisBeginStep( "smoothing normals" );
	indexMap = BuildTriVertRemap();
	SmoothTriVertNormals( indexMap );
	TrisEndStep();
	std::sort( triGlob.tris, triGlob.tris + triGlob.triCount, CompareTrisForSoups );
	TrisBeginStep( "emitting triangles" );
	if ( trisType == 0 && s_combineLayeredMaterials )
	{
		TrisBeginStep( "combining layered materials" );
		CombineLayeredTriRecords( indexMap );
	}
#line 5418
	sanityCheckMsg( e->firstTriSurf[trisType] == context->triCount, "%i, %i", e->firstTriSurf[trisType], context->triCount );
	EmitTriSoups( context, tree, indexMap );
	if ( e->firstTriSurf[trisType] == context->triCount ) e->firstTriSurf[trisType] = 0;
	FreeMergedVerts( indexMap );
}

void EmitDrawSurfaces( entity_t *entity, tree_t *tree )
{
	entity->firstTriSurf[TRIS_TYPE_SIMPLE] = simpleVerts.contexts[TRIS_TYPE_SIMPLE].triCount;
	entity->firstTriSurf[TRIS_TYPE_LAYERED] = simpleVerts.contexts[TRIS_TYPE_LAYERED].triCount;
	if ( entity->firstDrawSurf == numMapDrawSurfs ) return;
	SetTJuncBounds( tree->mins, tree->maxs );
	Tris_TriangulateWindings( entity, tree );
	PreprocessAllTriSurfs();
	EmitGeometry( TRIS_TYPE_SIMPLE, entity, tree );
	EmitGeometry( TRIS_TYPE_LAYERED, entity, tree );
	FreeAllTriSurfs();
	SetTrisTransientMode( TRIS_TRANSIENT_NONE, true );
	PublishAssemblyContext( &simpleVerts.contexts[TRIS_TYPE_LAYERED] );
	PublishAssemblyContext( &simpleVerts.contexts[TRIS_TYPE_SIMPLE] );
	if ( !entity_num )
	{
		_printf( "%i vertices couldn't be merged because the textures point different ways\n", triGlob.unmergeableVertCount );
		TrisBeginStep( "emitting cells and portals" );
		EmitCellPortalsAndOccluders( entity, tree->headnode );
	}
	TrisEndStep();
	FreeTriSurfProps();
}

static void CombineLayeredTriRecords( const int *indexMap )
{
	int j;
	int visGroupIndex;
	for ( int i = 0; i < triGlob.triCount; i = j )
	{
		visGroupIndex = triGlob.tris[i].visGroupIndex;
		j = i + 1;
		while ( j < triGlob.triCount && triGlob.tris[j].visGroupIndex == visGroupIndex ) j++;
		MergeLayeredTriRecords( &triGlob.tris[i], j - i, triGlob.verts, indexMap );
	}
}

static void PublishAssemblyContext( const AssemblyContext *context )
{
	diskVertCount[context->type] = context->diskVertCount;
	drawIndexCount[context->type] = context->indexCount;
	diskTriSoupCount[context->type] = context->triCount;
	diskAabbTreeCount[context->type] = context->aabbCount;
	if ( context->type == TRIS_TYPE_LAYERED )
		diskVertLayerDataUsed = context->diskVertLayerDataUsed;
}

static int CopyVertexLayerTexCoords( AssemblyContext *context, const vec2_t texCoords, int vertexLayerData )
{
#line 5536
	assert( !IS_NAN(texCoords[0]) );
	assert( !IS_NAN(texCoords[1]) );
	memcpy( context->diskVertLayerData + vertexLayerData, texCoords, sizeof( vec2_t ) );
	return vertexLayerData + sizeof( vec2_t );
}

static void CopyReorderedVertex( AssemblyContext *context, unsigned int sourceIndex, unsigned int destIndex, int vertexLayerData, const LayeredMaterialDesc *lyrMtlDesc )
{
	unsigned int axisIndex;
	unsigned int normalMapIndex;
	const float *tangent;
	const float *bn;
	const float *material;
	const float *link;
#line 5569
	vassert( Vec3IsNormalized( context->verts[sourceIndex].normal ), "%s", va( "(%g %g %g) len %g", context->verts[sourceIndex].normal[0], context->verts[sourceIndex].normal[1], context->verts[sourceIndex].normal[2], Vec3Length( context->verts[sourceIndex].normal ) ) );
	vassert( Vec3IsNormalized( context->verts[sourceIndex].binormal ), "%s", va( "(%g %g %g) len %g", context->verts[sourceIndex].binormal[0], context->verts[sourceIndex].binormal[1], context->verts[sourceIndex].binormal[2], Vec3Length( context->verts[sourceIndex].binormal ) ) );
	vassert( Vec3IsNormalized( context->verts[sourceIndex].tangent ), "%s", va( "(%g %g %g) len %g", context->verts[sourceIndex].tangent[0], context->verts[sourceIndex].tangent[1], context->verts[sourceIndex].tangent[2], Vec3Length( context->verts[sourceIndex].tangent ) ) );
	assertFloatRange( context->verts[sourceIndex].lmapCoord[0], 0.0f, 1.0f );
	assertFloatRange( context->verts[sourceIndex].lmapCoord[1], 0.0f, 1.0f );
#line 5575
	assertVec3NotNaN( context->verts[sourceIndex].xyz );
	assertVec3NotNaN( context->verts[sourceIndex].normal );
	assertVec3NotNaN( context->verts[sourceIndex].binormal );
	assertVec3NotNaN( context->verts[sourceIndex].tangent );
	assert( !IS_NAN(context->verts[sourceIndex].texCoord[0]) );
	assert( !IS_NAN(context->verts[sourceIndex].texCoord[1]) );
	assert( !IS_NAN(context->verts[sourceIndex].lmapCoord[0]) );
	assert( !IS_NAN(context->verts[sourceIndex].lmapCoord[1]) );
	Vec3Copy( context->verts[sourceIndex].xyz, context->diskVerts[destIndex].xyz );
	Vec3Copy( context->verts[sourceIndex].normal, context->diskVerts[destIndex].normal );
	Byte4Copy( context->verts[sourceIndex].color, context->diskVerts[destIndex].color );
	Vec2Copy( context->verts[sourceIndex].texCoord, context->diskVerts[destIndex].texCoord );
	Vec2Copy( context->verts[sourceIndex].lmapCoord, context->diskVerts[destIndex].lmapCoord );
	Vec3Copy( context->verts[sourceIndex].binormal, context->diskVerts[destIndex].binormal );
	Vec3Copy( context->verts[sourceIndex].tangent, context->diskVerts[destIndex].tangent );
	if ( lyrMtlDesc->layerCount == 1 ) return;
	for ( axisIndex = 1; axisIndex < lyrMtlDesc->layerCount; axisIndex++ )
		vertexLayerData = CopyVertexLayerTexCoords( context, context->vertLayerData[sourceIndex].texCoord[axisIndex - 1], vertexLayerData );
	for ( normalMapIndex = 1; normalMapIndex < lyrMtlDesc->normalMapCount; normalMapIndex++ )
	{
		tangent = context->verts[sourceIndex].tangent;
		bn = context->verts[sourceIndex].binormal;
		material = context->vertLayerData[sourceIndex].tangent[normalMapIndex - 1];
		link = context->vertLayerData[sourceIndex].binormal[normalMapIndex - 1];
		vertexLayerData = CopyVertexLayerTangentFrame( context, tangent, bn, material, link, vertexLayerData );
	}
}

static int CopyVertexLayerTangentFrame( AssemblyContext *context, const vec3_t tangent, const vec3_t binormal, const vec3_t layerTangent, const vec3_t layerBinormal, int vertexLayerData )
{
	context->diskVertLayerData[vertexLayerData + 0] = EncodeTangentDot( Vec3Dot( layerTangent, tangent ) );
	context->diskVertLayerData[vertexLayerData + 1] = EncodeTangentDot( Vec3Dot( layerBinormal, tangent ) );
	context->diskVertLayerData[vertexLayerData + 2] = EncodeTangentDot( Vec3Dot( layerTangent, binormal ) );
	context->diskVertLayerData[vertexLayerData + 3] = EncodeTangentDot( Vec3Dot( layerBinormal, binormal ) );
	return vertexLayerData + 4;
}

static byte EncodeTangentDot( float value )
{
	return (byte)(I_fclamp( value, -1.0f, 1.0f ) * 127.5 + 128.0);
}

static bool AddTriSurfToReorder( const AssemblyContext *context, const DiskTriangleSoup *triSurf, int *indices, unsigned int *indexCount, unsigned int *vertCount )
{
	unsigned int indexOffset;
	unsigned int vertIndex;
	unsigned int newIndexCount;
	unsigned int totalVertCount;
	newIndexCount = *indexCount;
	totalVertCount = *vertCount;
	for ( indexOffset = 0; indexOffset < triSurf->indexCount; indexOffset++ )
	{
		vertIndex = triSurf->firstVertex + context->indices[triSurf->firstIndex + indexOffset];
#line 5625
		assert( vertIndex >= 0 );
		if ( reorderGlob.newVertIndex[vertIndex] == UINT_MAX )
		{
			if ( totalVertCount >= USHRT_MAX )
			{
				for ( vertIndex = 0; vertIndex < context->vertCount; vertIndex++ )
				{
					if ( reorderGlob.newVertIndex[vertIndex] >= *vertCount )
						reorderGlob.newVertIndex[vertIndex] = UINT_MAX;
				}
				return false;
			}
			reorderGlob.newVertIndex[vertIndex] = truncate_cast<unsigned short>( totalVertCount );
			totalVertCount++;
		}
		indices[newIndexCount] = reorderGlob.newVertIndex[vertIndex];
		newIndexCount++;
	}
	*indexCount = newIndexCount;
	*vertCount = totalVertCount;
	return true;
}

static unsigned int ReorderTriSurfs( AssemblyContext *context, triSurfReorder_t *reorderList, unsigned int reorderCount )
{
	unsigned int usedCount, reorderIndex, indexCount, newVertCount;
	unsigned int newFirstVertex, vertexLayerData, perVertexLayerDataSize;
	unsigned int firstIndex, surfIndexCount, indexOffset, vertIndex, offset, cornerIndex, k;
	DiskTriangleSoup *triSurf;
#line 5668
	assert( reorderList );
	assert( reorderCount > 0 );
	memset( reorderGlob.newVertIndex, -1, context->vertCount * sizeof( reorderGlob.newVertIndex[0] ) );
	newVertCount = 0;
	indexCount = 0;
	for ( reorderIndex = 0; reorderIndex < reorderCount; reorderIndex++ )
	{
		triSurf = reorderList[reorderIndex].triSurf;
#line 5678
		assert( triSurf );
		if ( indexCount + triSurf->indexCount > REORDER_INDEX_LIMIT ) break;
		if ( !AddTriSurfToReorder( context, triSurf, reorderGlob.indices, &indexCount, &newVertCount ) ) break;
	}
	usedCount = reorderIndex;
	if ( !usedCount ) Error( "No valid vertex groups.  This is a code bug.\n" );
	if ( reorderTris )
	{
		firstIndex = 0;
		for ( reorderIndex = 0; reorderIndex < usedCount; reorderIndex++ )
		{
			surfIndexCount = reorderList[reorderIndex].triSurf->indexCount;
#line 5694
			bcassert( firstIndex + surfIndexCount, REORDER_INDEX_LIMIT );
			D3DXOptimizeFaces( &reorderGlob.indices[firstIndex], surfIndexCount / 3, newVertCount, TRUE, reorderGlob.remapArray );
			for ( offset = 0; offset * 3 < surfIndexCount; offset++ )
			{
				reorderGlob.optimizedIndices[firstIndex + offset * 3 + 0] = truncate_cast<unsigned short>( reorderGlob.indices[firstIndex + reorderGlob.remapArray[offset] * 3 + 0] );
				reorderGlob.optimizedIndices[firstIndex + offset * 3 + 1] = truncate_cast<unsigned short>( reorderGlob.indices[firstIndex + reorderGlob.remapArray[offset] * 3 + 1] );
				reorderGlob.optimizedIndices[firstIndex + offset * 3 + 2] = truncate_cast<unsigned short>( reorderGlob.indices[firstIndex + reorderGlob.remapArray[offset] * 3 + 2] );
			}
			firstIndex += surfIndexCount;
		}
		D3DXOptimizeVertices( reorderGlob.optimizedIndices, indexCount / 3, newVertCount, FALSE, reorderGlob.remapArray );
	}
	else
	{
		for ( indexOffset = 0; indexOffset < indexCount; indexOffset++ )
			reorderGlob.remapArray[indexOffset] = truncate_cast<unsigned short>( indexOffset );
	}
	for ( vertIndex = 0; vertIndex < newVertCount; vertIndex++ )
		reorderGlob.mapArray[reorderGlob.remapArray[vertIndex]] = vertIndex;
	newFirstVertex = context->diskVertCount;
	vertexLayerData = context->diskVertLayerDataUsed;
	perVertexLayerDataSize = (reorderList[0].lyrMtlDesc->layerCount - 1) * sizeof( vec2_t );
	perVertexLayerDataSize += 4 * I_max( 0, reorderList[0].lyrMtlDesc->normalMapCount - 1 );
	for ( vertIndex = 0; vertIndex < context->vertCount; vertIndex++ )
	{
		if ( reorderGlob.newVertIndex[vertIndex] == UINT_MAX ) continue;
#line 5727
		bcsanityCheck( reorderGlob.newVertIndex[vertIndex], newVertCount );
		bcsanityCheck( reorderGlob.mapArray[reorderGlob.newVertIndex[vertIndex]], newVertCount );
		cornerIndex = reorderGlob.mapArray[reorderGlob.newVertIndex[vertIndex]];
		CopyReorderedVertex( context, vertIndex, newFirstVertex + cornerIndex, vertexLayerData + perVertexLayerDataSize * cornerIndex, reorderList[0].lyrMtlDesc );
		context->diskVertCount++;
		context->diskVertLayerDataUsed += perVertexLayerDataSize;
	}
	sanityCheck( context->diskVertCount == newFirstVertex + newVertCount );
	sanityCheck( context->diskVertLayerDataUsed == vertexLayerData + perVertexLayerDataSize * newVertCount );
	if ( !perVertexLayerDataSize ) vertexLayerData = 0;
	k = 0;
	for ( reorderIndex = 0; reorderIndex < usedCount; reorderIndex++ )
	{
		triSurf = reorderList[reorderIndex].triSurf;
		for ( indexOffset = 0; indexOffset < triSurf->indexCount; indexOffset++ )
		{
			context->indices[triSurf->firstIndex + indexOffset] = truncate_cast<unsigned short>( reorderGlob.mapArray[reorderGlob.optimizedIndices[k]] );
			k++;
		}
		triSurf->firstVertexLayerData = vertexLayerData;
		triSurf->firstVertex = newFirstVertex;
		triSurf->vertexCount = truncate_cast<unsigned short>( newVertCount );
#line 5751
		assertMsg( triSurf->firstVertex + triSurf->vertexCount == context->diskVertCount, "%i, %i", triSurf->firstVertex + triSurf->vertexCount, context->diskVertCount );
	}
	return usedCount;
}

static int RemapMaterialByName( int *materialRemap, int materialIndex, int remapCount )
{
	int otherIndex;
	for ( otherIndex = 0; otherIndex < materialIndex; otherIndex++ )
	{
		if ( !stricmp( dshaders[otherIndex].material, dshaders[materialIndex].material ) )
		{
			materialRemap[materialIndex] = materialRemap[otherIndex];
			return remapCount;
		}
	}
	materialRemap[materialIndex] = remapCount;
	return remapCount + 1;
}

static void ReorderEntityTriSurfs( AssemblyContext *context, int entityIndex, triSurfReorder_t *reorderList, unsigned int reorderCount )
{
	unsigned int reorderIndex;
	unsigned int usedCount;
#line 5784
	assert( reorderList );
	assert( reorderCount > 0 );
	qsort( reorderList, reorderCount, sizeof( reorderList[0] ), CompareReorderTriSurfs );
	for ( reorderIndex = 0; reorderIndex < reorderCount; reorderIndex += usedCount )
	{
		usedCount = ReorderTriSurfs( context, &reorderList[reorderIndex], reorderCount - reorderIndex );
#line 5792
		assert( usedCount > 0 );
		assert( reorderIndex + usedCount <= reorderCount );
		if ( entityIndex && usedCount != reorderCount )
			Error( "brush model entity %i uses more than 65536 vertices of material '%s'", entityIndex, dshaders[reorderList[0].triSurf->materialIndex].material );
	}
}

static int CompareReorderTriSurfs( const void *elem0, const void *elem1 )
{
	const triSurfReorder_t *reorder0;
	const triSurfReorder_t *reorder1;
	int diff;
	reorder0 = (const triSurfReorder_t *)elem0;
	reorder1 = (const triSurfReorder_t *)elem1;
	diff = reorder0->firstVertex - reorder1->firstVertex;
	if ( diff ) return diff;
	diff = reorder1->lastVertex - reorder0->lastVertex;
	if ( diff ) return diff;
	return 0;
}

static int NextEntityWithTriSurfs( const AssemblyContext *context, int entityIndex )
{
	int entityIndexNext;
	entityIndexNext = entityIndex + 1;
	while ( entityIndexNext != num_entities && !entities[entityIndexNext].firstTriSurf[context->type] )
		entityIndexNext++;
#line 5808
	assert( entityIndexNext == num_entities || entities[entityIndexNext].firstTriSurf[context->type] > entities[entityIndex].firstTriSurf[context->type] );
	return entityIndexNext;
}

// Optimize triangle soup vertices for the vertex cache per material and brush
// model entity, then copy them into diskGfxVertices.
static void ReorderTriangleSurfaces( AssemblyContext *context )
{
	int mtlRemapArray[MAX_MAP_MATERIALS];
	triSurfReorder_t reorderList[MAX_MAP_TRIANGLE_SURFS];
	int materialIndex, remapCount;
	unsigned int reorderCount;
	int entityIndex, entityIndexNext;
	unsigned int triangleSurfIdx;
	DiskTriangleSoup *triSurf;
	int indexOffset;
#line 5827
	assertWithInt( context->triCount <= MAX_MAP_TRIANGLE_SURFS, context->triCount );
	reorderGlob.newVertIndex = new unsigned int[context->vertCount];
	reorderGlob.remapArray = new DWORD[REORDER_INDEX_LIMIT];
	reorderGlob.mapArray = new unsigned int[REORDER_INDEX_LIMIT];
	reorderGlob.indices = new int[REORDER_INDEX_LIMIT];
	reorderGlob.optimizedIndices = new unsigned short[REORDER_INDEX_LIMIT];
	remapCount = 0;
	for ( materialIndex = 0; materialIndex < numShaders; materialIndex++ )
		remapCount = RemapMaterialByName( mtlRemapArray, materialIndex, remapCount );
	remapCount = 0;
	for ( materialIndex = 0; materialIndex < numShaders; materialIndex++ )
	{
		if ( mtlRemapArray[materialIndex] != remapCount ) continue;
		remapCount++;
		entityIndex = 0;
		entityIndexNext = NextEntityWithTriSurfs( context, entityIndex );
		reorderCount = 0;
		for ( triangleSurfIdx = 0, triSurf = context->tris; triangleSurfIdx < context->triCount; triangleSurfIdx++, triSurf++ )
		{
			if ( entityIndexNext != num_entities && entities[entityIndexNext].firstTriSurf[context->type] == triangleSurfIdx )
			{
				if ( reorderCount )
				{
					ReorderEntityTriSurfs( context, entityIndex, reorderList, reorderCount );
					reorderCount = 0;
				}
				entityIndex = entityIndexNext;
				entityIndexNext = NextEntityWithTriSurfs( context, entityIndex );
			}
			if ( mtlRemapArray[triSurf->materialIndex] != mtlRemapArray[materialIndex] ) continue;
#line 5865
			assert( triSurf->indexCount > 0 );
			reorderList[reorderCount].triSurf = triSurf;
			reorderList[reorderCount].lyrMtlDesc = FindLayeredMaterialDescByName( dshaders[triSurf->materialIndex].material );
			reorderList[reorderCount].firstVertex = context->indices[triSurf->firstIndex];
			reorderList[reorderCount].lastVertex = context->indices[triSurf->firstIndex];
			for ( indexOffset = 1; indexOffset < triSurf->indexCount; indexOffset++ )
			{
				if ( reorderList[reorderCount].firstVertex > context->indices[triSurf->firstIndex + indexOffset] )
					reorderList[reorderCount].firstVertex = context->indices[triSurf->firstIndex + indexOffset];
				else if ( reorderList[reorderCount].lastVertex < context->indices[triSurf->firstIndex + indexOffset] )
					reorderList[reorderCount].lastVertex = context->indices[triSurf->firstIndex + indexOffset];
			}
			assertMsg( reorderList[reorderCount].firstVertex < reorderList[reorderCount].lastVertex, "%i, %i", reorderList[reorderCount].firstVertex, reorderList[reorderCount].lastVertex );
			bcassert( reorderList[reorderCount].lastVertex, triSurf->vertexCount );
			reorderList[reorderCount].firstVertex += triSurf->firstVertex;
			reorderList[reorderCount].lastVertex += triSurf->firstVertex;
			reorderCount++;
		}
		if ( reorderCount ) ReorderEntityTriSurfs( context, entityIndex, reorderList, reorderCount );
	}
	delete[] reorderGlob.newVertIndex;
	delete[] reorderGlob.remapArray;
	delete[] reorderGlob.mapArray;
	delete[] reorderGlob.indices;
	delete[] reorderGlob.optimizedIndices;
}

void BeginTriangleSurfaces()
{
	InitAssemblyContext( TRIS_TYPE_LAYERED, "layered", MAX_MAP_LAYERED_DRAW_INDICES, MAX_MAP_LAYERED_DRAW_VERTS, triGlob.layeredVerts, triGlob.layeredVertData, diskVertLayerData );
	InitAssemblyContext( TRIS_TYPE_SIMPLE, "unlayered", MAX_MAP_DRAW_INDICES, MAX_MAP_DRAW_VERTS, simpleVerts.simpleVerts, NULL, NULL );
}

static void InitAssemblyContext( int type, const char *name, unsigned int maxIndexCount, unsigned int maxVertCount, AssemblyVertex *verts, LayeredVertexData *vertLayerData, byte *diskVertLayerData )
{
	simpleVerts.contexts[type].type = type;
	simpleVerts.contexts[type].name = name;
	simpleVerts.contexts[type].maxVertCount = maxVertCount;
	simpleVerts.contexts[type].vertCount = 0;
	simpleVerts.contexts[type].verts = verts;
	simpleVerts.contexts[type].vertLayerData = vertLayerData;
	simpleVerts.contexts[type].diskVertCount = 0;
	simpleVerts.contexts[type].diskVerts = diskGfxVertices[type];
	simpleVerts.contexts[type].diskVertLayerDataUsed = 0;
	simpleVerts.contexts[type].diskVertLayerData = diskVertLayerData;
	simpleVerts.contexts[type].maxIndexCount = maxIndexCount;
	simpleVerts.contexts[type].indexCount = 0;
	simpleVerts.contexts[type].indices = drawIndexes[type];
	simpleVerts.contexts[type].triCount = 0;
	simpleVerts.contexts[type].tris = diskTriSoups[type];
	simpleVerts.contexts[type].aabbCount = 0;
	simpleVerts.contexts[type].aabbTrees = diskAabbTrees[type];
	simpleVerts.contexts[type].cullGroupBounds = cullGroups[type];
}

void OptimizeTriangleSurfaces()
{
	ReorderTriangleSurfaces( &simpleVerts.contexts[TRIS_TYPE_LAYERED] );
	ReorderTriangleSurfaces( &simpleVerts.contexts[TRIS_TYPE_SIMPLE] );
	PublishAssemblyContext( &simpleVerts.contexts[TRIS_TYPE_LAYERED] );
	PublishAssemblyContext( &simpleVerts.contexts[TRIS_TYPE_SIMPLE] );
}

template <typename Policy>
static int MergeConcaveTriSurfs( triSurf_t **surfs, intWinding_t **windings, int surfCount, triSurf_t *baseSurf, intWinding_t *baseWinding, bool mergePass )
{
	int prevCount;
	int index;
	do
	{
		prevCount = surfCount;
		for ( index = 0; index < surfCount; index++ )
			surfCount = MergeConcaveTriSurfAt<Policy>( surfs, windings, surfCount, index, mergePass );
	} while ( prevCount != surfCount );
	return Policy::KeepFragments( surfs, windings, surfCount, baseSurf, baseWinding );
}

template <typename Policy>
static int MergeConcaveTriSurfAt( triSurf_t **surfs, intWinding_t **windings, int surfCount, int surfIndex, bool )
{
	intWinding_t	*w0;
	intWinding_t	*w1;
	intWinding_t	*combinedWinding;
	triSurf_t		*surf;
	triSurfProps_t *props;
	int				sIdx;
	int				cIdx;
	int				srcIdx;
	int				dupCount;
	int				endIdx;

	w0 = windings[surfIndex];
	for ( sIdx = surfIndex + 1; sIdx < surfCount; sIdx++ )
	{
		w1 = windings[sIdx];
		if ( !Policy::SurfsMergeable( surfs[surfIndex], surfs[sIdx] ) )
			continue;
		dupCount = FindSharedIntWindingRun( w0, w1, &cIdx, &srcIdx );
		if ( !dupCount )
			continue;
		if ( !Policy::CanMergeWindings( surfs[surfIndex], surfs[sIdx], w0, w1, cIdx, srcIdx, dupCount ) )
			continue;
		if ( dupCount == w0->ptCount )
		{
			surf = surfs[surfIndex];
			surfs[surfIndex] = surfs[sIdx];
			surfs[sIdx] = surf;
			windings[surfIndex] = w1;
			windings[sIdx] = w0;
			w0 = windings[surfIndex];
			w1 = windings[sIdx];
			endIdx = (cIdx + dupCount - 1) % w1->ptCount;
			cIdx = (srcIdx + w0->ptCount - (dupCount - 1)) % w0->ptCount;
			srcIdx = endIdx;
		}
		if ( surfs[surfIndex]->props->ds->shadowFlags < surfs[sIdx]->props->ds->shadowFlags )
		{
			props = surfs[surfIndex]->props;
			surfs[surfIndex]->props = surfs[sIdx]->props;
			surfs[sIdx]->props = props;
		}
		if ( dupCount == w1->ptCount )
		{
			RemoveIntWindingRun( w0, cIdx, dupCount );
			FreeTriSurf( surfs[sIdx] );
			FreeIntWinding( w1 );
			surfCount--;
			memmove( &surfs[sIdx], &surfs[sIdx + 1], (surfCount - sIdx) * sizeof( surfs[0] ) );
			memmove( &windings[sIdx], &windings[sIdx + 1], (surfCount - sIdx) * sizeof( windings[0] ) );
			windings[surfCount] = NULL;
		}
		else
		{
			combinedWinding = MergeIntWindings( w0, w1, surfIndex, sIdx, cIdx, srcIdx, dupCount );
			ExpandBounds( surfs[sIdx]->mins, surfs[sIdx]->maxs, surfs[surfIndex]->mins, surfs[surfIndex]->maxs );
			FreeTriSurf( surfs[sIdx] );
			memmove( &surfs[sIdx], &surfs[sIdx + 1], (surfCount - (sIdx + 1)) * sizeof( surfs[0] ) );
			FreeIntWinding( w0 );
			FreeIntWinding( w1 );
			w0 = combinedWinding;
			windings[surfIndex] = w0;
			surfCount--;
			memmove( &windings[sIdx], &windings[sIdx + 1], (surfCount - sIdx) * sizeof( windings[0] ) );
			windings[surfCount] = NULL;
		}
		sIdx = surfIndex;
	}
	return surfCount;
}

static bool TriSurfsShareGridCell( const triSurf_t *surf0, const triSurf_t *surf1, float gridSize, int axis )
{
	int min0Num, min1, hiCell0, max1Num;
	min0Num = FastFloor( (surf0->mins[axis] + 0.002f) / gridSize );
	min1 = FastFloor( (surf1->mins[axis] + 0.002f) / gridSize );
	if ( min0Num != min1 ) return false;
	hiCell0 = FastCeil( (surf0->maxs[axis] - 0.002f) / gridSize );
	max1Num = FastCeil( (surf1->maxs[axis] - 0.002f) / gridSize );
	if ( hiCell0 != max1Num ) return false;
	return true;
}

static bool LinkedIntWindingTexSpanTooLarge( const intWinding_t *w0, const intWinding_t *w1, const triSurfProps_t *props )
{
	const triPropsLink_t *link;
	if ( props->coalesceChain )
	{
		for ( link = props->coalesceChain; link; link = link->next )
		{
			if ( IntWindingTexSpanTooLarge( w0, w1, link->props ) ) return true;
		}
		return false;
	}
	else
	{
		return IntWindingTexSpanTooLarge( w0, w1, props );
	}
}

static bool IntWindingTexSpanTooLarge( const intWinding_t *w0, const intWinding_t *w1, const triSurfProps_t *props )
{
	vec2_t mins;
	vec2_t maxs;
	int width;
	int height;
	ClearBounds2D( mins, maxs );
	GetIntWindingTexBounds( w0, props, mins, maxs );
	GetIntWindingTexBounds( w1, props, mins, maxs );
	width = (int)(ceil( maxs[0] ) - floor( mins[0] ));
	if ( width > 2 * GetMergedTextureWidth( props ) ) return true;
	height = (int)(ceil( maxs[1] ) - floor( mins[1] ));
	if ( height > 2 * GetMergedTextureHeight( props ) ) return true;
	return false;
}

static void GetIntWindingTexBounds( const intWinding_t *w, const triSurfProps_t *props, vec2_t mins, vec2_t maxs )
{
	int pointIndex;
	vec2_t st;
	const float *xyz;
	for ( pointIndex = 0; pointIndex < w->ptCount; pointIndex++ )
	{
		xyz = GetMergedVert( w->pts[pointIndex] );
		st[0] = Vec3Dot( xyz, props->texVecs[0] ) + props->texVecs[0][3];
		st[1] = Vec3Dot( xyz, props->texVecs[1] ) + props->texVecs[1][3];
		AddPointToBounds2D( st, mins, maxs );
	}
}

inline int ConcaveTriSurfPolicy::KeepFragments( triSurf_t **, intWinding_t **, int surfCount, triSurf_t *, intWinding_t * )
{
	// This merge path keeps the merged set without further fragmentation.
	return surfCount;
}

inline bool ConcaveTriSurfPolicy::SurfsMergeable( const triSurf_t *surf0, const triSurf_t *surf1 )
{
	float gridSize;
	if ( !BoundsOverlap( surf0->mins, surf0->maxs, surf1->mins, surf1->maxs ) ) return false;
	gridSize = surf0->props->gridSize;
	if ( gridSize != 0 )
	{
		if ( !TriSurfsShareGridCell( surf0, surf1, gridSize, 0 ) ) return false;
		if ( !TriSurfsShareGridCell( surf0, surf1, gridSize, 1 ) ) return false;
		if ( !TriSurfsShareGridCell( surf0, surf1, gridSize, 2 ) ) return false;
	}
	return true;
}

inline bool ConcaveTriSurfPolicy::CanMergeWindings( const triSurf_t *surf0, const triSurf_t *surf1, const intWinding_t *w0, const intWinding_t *w1, int, int, int )
{
	if ( LinkedIntWindingTexSpanTooLarge( w0, w1, surf0->props ) ) return false;
	if ( LinkedIntWindingTexSpanTooLarge( w1, w0, surf1->props ) ) return false;
	return true;
}
