/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "qbsp.h"
#include "tris.h"
#include "../src/universal/aabbtree.h"
#include "../common/primarylights_region.h"
#include "../common/poly2d.h"
#include <new>

enum { PRIMARY_LIGHT_NONE = 0, PRIMARY_LIGHT_UNASSIGNED = 256 };

struct PrimaryLightSurfaceTree
{
	vec3_t midPoint;
	vec3_t halfSize;
	mapDrawSurface_t *surfaces;
	int surfaceCount;
	PrimaryLightSurfaceTree *children;
	int childCount;
};

struct PrimaryLightTrace
{
	vec3_t midPoint;
	vec3_t halfDelta;
	vec3_t absHalfDelta;
};

struct PrimaryLightSampleWork
{
	triSurf_t *surf;
	vec3_t origin;
	vec3_t sAxis;
	vec3_t tAxis;
	bool enabled[MAX_MAP_PRIMARY_LIGHTS];
	mapDrawSurface_t *lastHit[MAX_MAP_PRIMARY_LIGHTS];
};

struct PrimaryLightRegion
{
	unsigned int hullCount;
	LightRegionHull *hulls[MAX_HULLS_PER_LIGHT];
};

static int savedPrimaryLightCount;
static PrimaryLightSurfaceTree *primaryLightSurfaceTree;
static PrimaryLightRegion s_lightRegion[MAX_MAP_PRIMARY_LIGHTS];
static DiskPrimaryLight savedPrimaryLights[MAX_MAP_PRIMARY_LIGHTS];

int IntForKey( const entity_t *ent, const char *key );
void DeleteKey( entity_t *ent, const char *key );
const entity_t *FindEntityByKeyValue( const entity_t *ents, int entCount, const char *key, const char *value );
void PrintMapError( int type, const vec3_t pos, const vec3_t normal, int mapIndex, int entitynum, int brushnum, const char *fmt, ... );

static bool TraceIntersectsDrawSurface( const PrimaryLightTrace *trace, mapDrawSurface_t *ds );
static bool TraceIntersectsTriangleSoup( const PrimaryLightTrace *trace, mapDrawSurface_t *ds );
static bool TraceIntersectsTriangle( const PrimaryLightTrace *trace, const vec3_t p0, const vec3_t p1, const vec3_t p2 );
static bool TraceIntersectsPatch( const PrimaryLightTrace *trace, mapDrawSurface_t *ds );
static bool TraceIntersectsBrushSurface( const PrimaryLightTrace *trace, mapDrawSurface_t *ds );
static mapDrawSurface_t *TracePrimaryLight_r( PrimaryLightSurfaceTree *node, PrimaryLightTrace *trace );
static bool TraceIntersectsBox( PrimaryLightTrace *trace, vec3_t midPoint, vec3_t halfSize );
static void SamplePrimaryLights( float area, const vec2_t st, const vec2_t coords[], int vertCount, void *context, int areaIndex );
static bool AssignSurfacePrimaryLight( triSurf_t *surf, const vec3_t point, int lightIndex );
static mapDrawSurface_t *TraceToPrimaryLight( const DiskPrimaryLight *light, const vec3_t point, mapDrawSurface_t *lastHit );
static bool PrimaryLightAffectsPoint( const DiskPrimaryLight *light, const vec3_t point );
static bool PrimaryLightAffectsSurface( int lightIndex, const triSurf_t *surf );
static bool CullWindingFromLightRegion( winding_t *w, const vec3_t midPoint, const vec3_t halfSize, const vec3_t origin, const PrimaryLightRegion *region );
static bool CullWindingFromLightRegionHull( winding_t *w, const vec3_t midPoint, const vec3_t halfSize, const vec3_t origin, const LightRegionHull *hull );
static bool CullWindingOnAxis( winding_t *w, float x, float y, float z, float origin, float midPoint, float halfSize );
static float GetPrimaryLightCosHalfFov( const DiskPrimaryLight *light );
static void AddPrimaryLightPatchFaces( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces );
static void AddPrimaryLightTriangleSoupFaces( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces );
static void AddPrimaryLightBrushFace( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces );
static unsigned int CollectPrimaryLightSurface( LightRegionSource *light, int surfaceIndex, const vec3_t midPoint, const vec3_t halfSize, unsigned int count, mapDrawSurface_t **surfaces );
static void PrimaryLightSurfaceBounds( int surfaceIndex, vec3_t midPoint, vec3_t halfSize );

bool Material_AllowsShadowCasting( const MaterialRaw *material );

bool PointIsOnWindingPlane( const vec3_t point, const winding_t *w, const vec4_t plane );

static float PrimaryLightGammaToLinear( float value )
{
	return pow( value, 2.2f );
}

static float PrimaryLightLinearToGamma( float value )
{
	return pow( value, 1.0f / 2.2f );
}

static bool PrimaryLightLess( const DiskPrimaryLight *a, const DiskPrimaryLight *b )
{
	int cmpNum, axis;
	if ( a->type != b->type )
		return a->type < b->type;
	cmpNum = I_strcmp( a->defName, b->defName );
	if ( cmpNum )
		return cmpNum < 0;
	if ( a->type != GFX_LIGHT_TYPE_DIR )
	{
		for ( axis = 0; axis < 3; axis++ )
			if ( a->origin[axis] != b->origin[axis] )
				return a->origin[axis] < b->origin[axis];
		if ( a->radius != b->radius ) return a->radius < b->radius;
		if ( a->cosHalfFovOuter != b->cosHalfFovOuter ) return a->cosHalfFovOuter < b->cosHalfFovOuter;
		if ( a->cosHalfFovInner != b->cosHalfFovInner ) return a->cosHalfFovInner < b->cosHalfFovInner;
		if ( a->type == GFX_LIGHT_TYPE_SPOT && a->exponent != b->exponent ) return a->exponent < b->exponent;
	}
	for ( axis = 0; axis < 3; axis++ )
		if ( a->dir[axis] != b->dir[axis] )
			return a->dir[axis] < b->dir[axis];
	return false;
}

static void ParseSunPrimaryLight()
{
	const char *value;
	int enabledNo, colorIdx;
	float sunLum, ambientPct, diffuseFraction, diffuseWeight, directFrac;
	float ambientLevelVal, diffuseLevel, directIntensity;
	vec3_t sunRGB, diffuseColor, ambientColor, sunAngles;
	DiskPrimaryLight *lightRef;

	value = ValueForKey( &entities[0], "sunIsPrimaryLight" );
	if ( sscanf( value, "%i", &enabledNo ) == 1 && !enabledNo )
		return;
	sunLum = FloatForKey( &entities[0], "sunlight" );
	GetVectorForKey( &entities[0], "suncolor", sunRGB );
	if ( ColorNormalize( sunRGB, sunRGB ) == 0 ) Vec3Clear( sunRGB );
	diffuseFraction = FloatForKey( &entities[0], "diffusefraction" );
	GetVectorForKey( &entities[0], "sundiffusecolor", diffuseColor );
	if ( ColorNormalize( diffuseColor, diffuseColor ) == 0 ) Vec3Clear( diffuseColor );
	ambientPct = FloatForKey( &entities[0], "ambient" );
	GetVectorForKey( &entities[0], "_color", ambientColor );
	if ( ColorNormalize( ambientColor, ambientColor ) == 0 ) Vec3Clear( ambientColor );
	if ( ambientPct > sunLum )
	{
		printf( "WARNING: ambient %g > sunlight %g, increasing sunlight to match ambient\n", ambientPct, sunLum );
		sunLum = ambientPct;
	}
	if ( diffuseFraction < 0 || diffuseFraction > 1 )
	{
		printf( "WARNING: clamping diffuseFraction %g to the range [0, 1]\n", diffuseFraction );
		diffuseFraction = I_fclamp( diffuseFraction, 0.0f, 1.0f );
	}
	diffuseWeight = (sunLum - ambientPct) * diffuseFraction;
	directFrac = sunLum - ambientPct - diffuseWeight;
	for ( colorIdx = 0; colorIdx < 3; colorIdx++ )
	{
		ambientLevelVal = ambientColor[colorIdx] * ambientPct;
		diffuseLevel = diffuseColor[colorIdx] * diffuseWeight;
		directIntensity = sunRGB[colorIdx] * directFrac;
		ambientColor[colorIdx] = PrimaryLightGammaToLinear( ambientLevelVal );
		if ( directIntensity + diffuseLevel == 0 )
		{
			diffuseColor[colorIdx] = 0;
			sunRGB[colorIdx] = 0;
		}
		else
		{
			diffuseColor[colorIdx] = (PrimaryLightGammaToLinear( directIntensity + diffuseLevel + ambientLevelVal ) - ambientColor[colorIdx]) * diffuseLevel / (directIntensity + diffuseLevel);
			sunRGB[colorIdx] = (PrimaryLightGammaToLinear( directIntensity + diffuseLevel + ambientLevelVal ) - ambientColor[colorIdx]) * directIntensity / (directIntensity + diffuseLevel);
		}
	}
	lightRef = &primaryLights[primaryLightCount];
	primaryLightCount++;
	memset( lightRef, 0, sizeof( *lightRef ) );
	lightRef->type = GFX_LIGHT_TYPE_DIR;
	lightRef->color[0] = PrimaryLightLinearToGamma( sunRGB[0] );
	lightRef->color[1] = PrimaryLightLinearToGamma( sunRGB[1] );
	lightRef->color[2] = PrimaryLightLinearToGamma( sunRGB[2] );
	GetVectorForKey( &entities[0], "sundirection", sunAngles );
	AngleVectors( sunAngles, lightRef->dir, NULL, NULL );
}

static void RejectPrimaryLight( entity_t *entity, const vec3_t dir, const char *reason )
{
	PrintMapError( 0, entity->origin, dir, entity->mapFileIndex, entity->entitynum, 0, "%s", reason );
	SetKeyValue( entity, "intensity", "0" );
}

#line 1 ".\\primarylights.cpp"
void ParsePrimaryLights()
{
	DiskPrimaryLight newLight;
	entity_t *entity;
	const entity_t *b;
	const char *cls, *l, *leaf;
	int lightEntIndex[MAX_MAP_PRIMARY_LIGHTS];
	int step, prevIndex, cornerIndex, k, lightType;
	vec3_t color;
	float span, factor, len, fraction, d;
	char strBuf[16];

	primaryLightCount = 0;
	memset( &primaryLights[0], 0, sizeof( primaryLights[0] ) );
#line 256
	sanityCheck( primaryLights[0].type == GFX_LIGHT_TYPE_NONE );
	primaryLightCount++;
	ParseSunPrimaryLight();
	for ( step = 1; step < num_entities; step++ )
	{
		entity = &entities[step];
		cls = ValueForKey( entity, "classname" );
		if ( strcmp( cls, "light" ) )
			continue;
		DeleteKey( entity, "pl#" );
		prevIndex = IntForKey( entity, "spawnflags" );
		if ( !(prevIndex & 3) )
			continue;
		l = ValueForKey( entity, "target" );
		if ( !l[0] )
		{
			RejectPrimaryLight( entity, NULL, "ignoring primary light without a 'target' key" );
			continue;
		}
		b = FindEntityByKeyValue( entities, num_entities, "targetname", l );
		if ( !b )
		{
			RejectPrimaryLight( entity, NULL, va( "ignoring primary light because target '%s' is missing", l ) );
			continue;
		}
		if ( primaryLightCount >= MAX_MAP_PRIMARY_LIGHTS )
		{
			RejectPrimaryLight( entity, NULL, va( "ignoring primary light because max primary lights (%i) exceeded", MAX_MAP_PRIMARY_LIGHTS ) );
			continue;
		}
		leaf = ValueForKey( entity, "def" );
		if ( !leaf[0] )
			leaf = "light_point_linear";
		if ( strlen( leaf ) >= sizeof( newLight.defName ) )
		{
			RejectPrimaryLight( entity, NULL, va( "ignoring primary light because def name %s is longer than %i characters", leaf, sizeof( newLight.defName ) - 1 ) );
			continue;
		}
		strcpy( newLight.defName, leaf );
		Vec3Copy( entity->origin, newLight.origin );
		Vec3Sub( entity->origin, b->origin, newLight.dir );
		span = Vec3LengthSq( newLight.dir );
		Vec3Normalize( newLight.dir );
		newLight.radius = FloatForKey( entity, "radius" );
		if ( newLight.radius <= 0 )
		{
			RejectPrimaryLight( entity, newLight.dir, va( "ignoring primary light with invalid radius %g", newLight.radius ) );
			continue;
		}
		factor = FloatForKey( entity, "fov_outer" );
		if ( factor == 0 )
		{
			newLight.cosHalfFovOuter = I_sqrt( span / (span + 4096.0f) );
			factor = acos( newLight.cosHalfFovOuter ) * (180.0f / M_PI);
		}
		else
		{
			newLight.cosHalfFovOuter = cos( (float)(factor * (M_PI / 180.0f) * 0.5f) );
			if ( newLight.cosHalfFovOuter <= 0 )
			{
				RejectPrimaryLight( entity, newLight.dir, "ignoring primary light with fov_outer >= 180 degrees" );
				continue;
			}
		}
		GetVectorForKey( entity, "_color", color );
		ColorNormalize( color, color );
		fraction = FloatForKey( entity, "intensity" );
		Vec3Scale( color, fraction, newLight.color );
		if ( prevIndex & 2 )
		{
			newLight.type = GFX_LIGHT_TYPE_SPOT;
			len = FloatForKey( entity, "fov_inner" );
			newLight.cosHalfFovInner = cos( (float)(len * (M_PI / 180.0f) * 0.5f) );
			if ( newLight.cosHalfFovInner < newLight.cosHalfFovOuter )
			{
				RejectPrimaryLight( entity, newLight.dir, "ignoring primary spotlight because fov_inner > fov_outer" );
				continue;
			}
			newLight.exponent = IntForKey( entity, "exponent" );
		}
		else
		{
			newLight.type = GFX_LIGHT_TYPE_OMNI;
			len = FloatForKey( entity, "fov_inner" );
			newLight.cosHalfFovInner = cos( (float)(len * (M_PI / 180.0f) * 0.5f) );
			if ( newLight.cosHalfFovInner < newLight.cosHalfFovOuter )
				newLight.cosHalfFovInner = newLight.cosHalfFovOuter * 0.75f + 0.25f;
			newLight.exponent = 0;
		}
		if ( prevIndex & 4 )
		{
			newLight.translationLimit = FloatForKey( entity, "maxmove" );
			d = FloatForKey( entity, "maxturn" );
			d = I_fclamp( d, 0.0f, 180.0f );
			newLight.rotationLimit = cos( (float)(d * (M_PI / 180.0f)) );
		}
		else
		{
			newLight.translationLimit = 0;
			newLight.rotationLimit = 1;
		}
		newLight.canUseShadowMap = false;
		if ( !(prevIndex & 8) )
		{
			if ( newLight.cosHalfFovOuter > 0.499f )
				newLight.canUseShadowMap = true;
			else
			{
				RejectPrimaryLight( entity, newLight.dir, "ignoring primary light because PRIMARY_NOSHADOWMAP is not checked and fov_outer > 120" );
				continue;
			}
		}
		for ( cornerIndex = primaryLightCount; cornerIndex - 1 > 0 && PrimaryLightLess( &newLight, &primaryLights[cornerIndex - 1] ); cornerIndex-- )
		{
			primaryLights[cornerIndex] = primaryLights[cornerIndex - 1];
			lightEntIndex[cornerIndex] = lightEntIndex[cornerIndex - 1];
		}
		primaryLights[cornerIndex] = newLight;
		lightEntIndex[cornerIndex] = step;
		primaryLightCount++;
	}
#line 398
	sanityCheck( primaryLightCount > 0 );
	sanityCheck( primaryLights[PRIMARY_LIGHT_NONE].type == GFX_LIGHT_TYPE_NONE );
	for ( k = 0; k < primaryLightCount; k++ )
	{
		lightType = primaryLights[k].type;
		if ( lightType == GFX_LIGHT_TYPE_NONE || lightType == GFX_LIGHT_TYPE_DIR )
			continue;
#line 406
		sanityCheckWithInt( lightType == GFX_LIGHT_TYPE_OMNI || lightType == GFX_LIGHT_TYPE_SPOT, lightType );
		step = lightEntIndex[k];
#line 409
		if ( step >= 1 && step <= num_entities - 1 ) {} else MyAssertHandler( __FILE__, __LINE__, 1, "entNum not in [1, num_entities - 1]\n\t%i not in [%i, %i]", step, 1, num_entities - 1 );
		entity = &entities[step];
		prevIndex = IntForKey( entity, "spawnflags" );
		if ( !(prevIndex & 4) )
			continue;
		itoa( k, strBuf, 10 );
		SetKeyValue( entity, "pl#", strBuf );
	}
}

bool HasSunPrimaryLight()
{
#line 424
	assert( primaryLightCount > 0 );
	return primaryLightCount > 1 && primaryLights[1].type == GFX_LIGHT_TYPE_DIR;
}

void AssignPrimaryLights()
{
	GenericAabbTreeOptions options;
	int surfEnd, pointIndex, vertIndex, nodeCount, firstSurface, sampleIndex;
	int nodeIndex;
	vec3_t mins, maxs;
#line 442
	assert( entity_num == 0 );
	assert( entities[0].firstDrawSurf == 0 );
	for ( surfEnd = 0; surfEnd < numMapDrawSurfs; surfEnd++ )
	{
		if ( (mapDrawSurfs[surfEnd].mtlTex->info.toolFlags & 0x70) != 0x10 ) break;
		if ( mapDrawSurfs[surfEnd].mtlTex->info.surfaceFlags & 0x40004 ) break;
	}
	if ( !surfEnd ) Error( "ERROR: Map must have at least one visible non-sky surface\n" );
	options.items = mapDrawSurfs;
	options.itemSize = sizeof( mapDrawSurfs[0] );
	options.itemCount = surfEnd;
	options.reorderBounds = true;
	options.mins = new (std::nothrow) vec3_t[surfEnd];
	options.maxs = new (std::nothrow) vec3_t[surfEnd];
	if ( !options.mins || !options.maxs ) Error( "ERROR: out of memory" );
	for ( pointIndex = 0; pointIndex < surfEnd; pointIndex++ )
	{
		ClearBounds( options.mins[pointIndex], options.maxs[pointIndex] );
		for ( vertIndex = 0; vertIndex < mapDrawSurfs[pointIndex].vertCount; vertIndex++ )
			AddPointToBounds( mapDrawSurfs[pointIndex].verts[vertIndex].xyz, options.mins[pointIndex], options.maxs[pointIndex] );
	}
	options.maxNodes = surfEnd;
	options.nodes = new (std::nothrow) GenericAabbTree[options.maxNodes];
	if ( !options.nodes ) Error( "ERROR: out of memory" );
	options.minItemsPerLeaf = 2;
	options.maxLeafItems = 4;
	nodeCount = BuildAabbTree( &options );
	primaryLightSurfaceTree = new (std::nothrow) PrimaryLightSurfaceTree[nodeCount];
	if ( !primaryLightSurfaceTree ) Error( "ERROR: out of memory" );
	for ( nodeIndex = 0; nodeIndex < nodeCount; nodeIndex++ )
	{
		firstSurface = options.nodes[nodeIndex].firstItem;
		Vec3Copy( options.mins[firstSurface], mins );
		Vec3Copy( options.maxs[firstSurface], maxs );
		for ( sampleIndex = 0; sampleIndex < options.nodes[nodeIndex].itemCount; sampleIndex++ )
			ExpandBounds( options.mins[firstSurface + sampleIndex], options.maxs[firstSurface + sampleIndex], mins, maxs );
		Vec3Avg( mins, maxs, primaryLightSurfaceTree[nodeIndex].midPoint );
		Vec3Sub( maxs, primaryLightSurfaceTree[nodeIndex].midPoint, primaryLightSurfaceTree[nodeIndex].halfSize );
		primaryLightSurfaceTree[nodeIndex].surfaces = &mapDrawSurfs[options.nodes[nodeIndex].firstItem];
		primaryLightSurfaceTree[nodeIndex].surfaceCount = options.nodes[nodeIndex].itemCount;
		primaryLightSurfaceTree[nodeIndex].children = &primaryLightSurfaceTree[options.nodes[nodeIndex].firstChild];
		primaryLightSurfaceTree[nodeIndex].childCount = options.nodes[nodeIndex].childCount;
	}
	delete[] options.nodes;
	delete[] options.maxs;
	delete[] options.mins;
}

mapDrawSurface_t *TracePrimaryLight( const vec3_t start, const vec3_t end, mapDrawSurface_t *lastHit )
{
	PrimaryLightTrace trace;
	Vec3Avg( start, end, trace.midPoint );
	Vec3Sub( trace.midPoint, start, trace.halfDelta );
	trace.absHalfDelta[0] = I_fabs( trace.halfDelta[0] );
	trace.absHalfDelta[1] = I_fabs( trace.halfDelta[1] );
	trace.absHalfDelta[2] = I_fabs( trace.halfDelta[2] );
	if ( lastHit && TraceIntersectsDrawSurface( &trace, lastHit ) ) return lastHit;
	return TracePrimaryLight_r( primaryLightSurfaceTree, &trace );
}

static bool TraceIntersectsDrawSurface( const PrimaryLightTrace *trace, mapDrawSurface_t *ds )
{
	if ( ds->triangleSoup ) return TraceIntersectsTriangleSoup( trace, ds );
	if ( ds->patch ) return TraceIntersectsPatch( trace, ds );
	return TraceIntersectsBrushSurface( trace, ds );
}

static bool TraceIntersectsTriangleSoup( const PrimaryLightTrace *trace, mapDrawSurface_t *ds )
{
	int index;
	const float *p0Ptr, *p1, *p2Ptr;
	for ( index = 0; index < ds->u.triSoup.indexCount; index += 3 )
	{
		p0Ptr = ds->verts[ds->u.triSoup.indexes[index]].xyz;
		p1 = ds->verts[ds->u.triSoup.indexes[index + 1]].xyz;
		p2Ptr = ds->verts[ds->u.triSoup.indexes[index + 2]].xyz;
		if ( TraceIntersectsTriangle( trace, p0Ptr, p1, p2Ptr ) ) return true;
	}
	return false;
}

static bool TraceIntersectsTriangle( const PrimaryLightTrace *trace, const vec3_t p0, const vec3_t p1, const vec3_t p2 )
{
	vec3_t start, point, edge2, edge, right, cross;
	float s, height, u, d;
	Vec3Sub( trace->midPoint, trace->halfDelta, start );
	Vec3Sub( p0, p1, point );
	Vec3Sub( p0, p2, edge2 );
	Vec3Cross( edge2, point, edge );
	s = Vec3Dot( trace->halfDelta, edge );
	height = 1;
	if ( s >= 0 )
	{
		s = -s;
		height = -1;
	}
	Vec3Sub( p0, trace->midPoint, right );
	float t = Vec3Dot( right, edge );
	if ( I_fabs( t ) >= -s ) return false;
	Vec3Cross( trace->halfDelta, right, cross );
	u = Vec3Dot( cross, point );
	u *= height;
	if ( u > 0 || u < s ) return false;
	d = Vec3Dot( cross, edge2 );
	d *= height;
	if ( d < 0 || u - d < s ) return false;
	return true;
}

static bool TraceIntersectsPatch( const PrimaryLightTrace *trace, mapDrawSurface_t *ds )
{
	mesh_t input, *subdivided, *curFace;
	int x, cutIdx, sideIdx, zIdx, yCoord;
	input.width = ds->u.patch.width;
	input.height = ds->u.patch.height;
	input.verts = ds->verts;
	subdivided = SubdivideMesh( input, ds->u.patch.subdivisions, 999.0f, NULL, NULL );
	PutMeshOnCurve( *subdivided );
	curFace = RemoveLinearMeshColumnsRows( subdivided, NULL, NULL );
	FreeMesh( subdivided );
	for ( x = 0; x < curFace->width - 1; x++ )
	{
		for ( cutIdx = 0; cutIdx < curFace->height - 1; cutIdx++ )
		{
			sideIdx = (cutIdx + 1) * curFace->width + x;
			zIdx = (cutIdx + 1) * curFace->width + x + 1;
			yCoord = cutIdx * curFace->width + x + 1;
			if ( TraceIntersectsTriangle( trace, curFace->verts[sideIdx].xyz, curFace->verts[zIdx].xyz, curFace->verts[yCoord].xyz ) )
			{
				FreeMesh( curFace );
				return true;
			}
			sideIdx = cutIdx * curFace->width + x + 1;
			zIdx = cutIdx * curFace->width + x;
			yCoord = (cutIdx + 1) * curFace->width + x;
			if ( TraceIntersectsTriangle( trace, curFace->verts[sideIdx].xyz, curFace->verts[zIdx].xyz, curFace->verts[yCoord].xyz ) )
			{
				FreeMesh( curFace );
				return true;
			}
		}
	}
	FreeMesh( curFace );
	return false;
}

static bool TraceIntersectsBrushSurface( const PrimaryLightTrace *trace, mapDrawSurface_t *ds )
{
	int vertIndex;
	for ( vertIndex = 2; vertIndex < ds->vertCount; vertIndex++ )
		if ( TraceIntersectsTriangle( trace, ds->verts[0].xyz, ds->verts[vertIndex - 1].xyz, ds->verts[vertIndex].xyz ) ) return true;
	return false;
}

static mapDrawSurface_t *TracePrimaryLight_r( PrimaryLightSurfaceTree *node, PrimaryLightTrace *trace )
{
	mapDrawSurface_t *surface;
	int surfaceIndex;
	if ( !node->childCount )
	{
		for ( surfaceIndex = 0; surfaceIndex < node->surfaceCount; surfaceIndex++ )
		{
			surface = &node->surfaces[surfaceIndex];
			if ( TraceIntersectsDrawSurface( trace, surface ) ) return surface;
		}
		return NULL;
	}
	for ( int childIndex = 0; childIndex < node->childCount; childIndex++ )
	{
		if ( !TraceIntersectsBox( trace, node->midPoint, node->halfSize ) ) continue;
		surface = TracePrimaryLight_r( &node->children[childIndex], trace );
		if ( surface ) return surface;
	}
	return NULL;
}

static bool TraceIntersectsBox( PrimaryLightTrace *trace, vec3_t midPoint, vec3_t halfSize )
{
	vec3_t delta;
	delta[0] = trace->midPoint[0] - midPoint[0];
	if ( I_fabs( delta[0] ) > trace->absHalfDelta[0] + halfSize[0] ) return false;
	delta[1] = trace->midPoint[1] - midPoint[1];
	if ( I_fabs( delta[1] ) > trace->absHalfDelta[1] + halfSize[1] ) return false;
	delta[2] = trace->midPoint[2] - midPoint[2];
	if ( I_fabs( delta[2] ) > trace->absHalfDelta[2] + halfSize[2] ) return false;
	if ( I_fabs( trace->halfDelta[1] * delta[2] - trace->halfDelta[2] * delta[1] ) > halfSize[1] * trace->absHalfDelta[2] + halfSize[2] * trace->absHalfDelta[1] ) return false;
	if ( I_fabs( trace->halfDelta[2] * delta[0] - trace->halfDelta[0] * delta[2] ) > halfSize[2] * trace->absHalfDelta[0] + halfSize[0] * trace->absHalfDelta[2] ) return false;
	if ( I_fabs( trace->halfDelta[0] * delta[1] - trace->halfDelta[1] * delta[0] ) > halfSize[0] * trace->absHalfDelta[1] + halfSize[1] * trace->absHalfDelta[0] ) return false;
	return true;
}

void AssignTriSurfPrimaryLights( triSurf_t *surf )
{
	vec2_t pointList[4][MAX_VERTS_PER_POLY + 4];
	vec2_t minCorner, maxs;
	PrimaryLightSampleWork work;
	unsigned int pointIndex;
	int lightIndex, widthCount, height;
	float lmapDensityValue, step, leftVal, minLine;
	if ( !(surf->props->ds->mtlTex->info.gameFlags & 2) ) return;
	if ( !surf->props->ds->primaryLightIndex ) return;
	ProjectWindingTextureCoords( surf->w, surf->props->lmapVecs, pointList[0] );
	ClearBounds2D( minCorner, maxs );
	for ( pointIndex = 0; pointIndex < surf->w->ptCount; pointIndex++ )
		AddPointToBounds2D( pointList[0][pointIndex], minCorner, maxs );
	lmapDensityValue = 1.0f;
	step = 1.0f / lmapDensityValue;
	leftVal = floorf( minCorner[0] * lmapDensityValue );
	minLine = floorf( minCorner[1] * lmapDensityValue );
	widthCount = ceilf( maxs[0] * lmapDensityValue ) - leftVal;
	height = ceilf( maxs[1] * lmapDensityValue ) - minLine;
	memset( &work, 0, sizeof( work ) );
	work.surf = surf;
	InvertTextureProjection( surf->props->plane, surf->props->lmapVecs, work.sAxis, work.tAxis, work.origin );
	Vec3Add( work.origin, entities[entity_num].origin, work.origin );
	for ( lightIndex = 1; lightIndex < primaryLightCount; lightIndex++ )
	{
		if ( surf->props->ds->primaryLightIndex != lightIndex && PrimaryLightAffectsSurface( lightIndex, surf ) )
			work.enabled[lightIndex] = true;
	}
	ForEach2dArea( pointList, surf->w->ptCount, widthCount, height, leftVal * step, minLine * step, step, step, SamplePrimaryLights, &work );
}

static void SamplePrimaryLights( float area, const vec2_t st, const vec2_t coords[], int vertCount, void *context, int areaIndex )
{
	PrimaryLightSampleWork *work;
	mapDrawSurface_t *ds;
	vec3_t worldPoint;
	int lightIndex;
	work = (PrimaryLightSampleWork *)context;
	ds = work->surf->props->ds;
	if ( !ds->primaryLightIndex ) return;
	Vec3MadMad( work->origin, st[0], work->sAxis, st[1], work->tAxis, worldPoint );
	Vec3Mad( worldPoint, 0.1f, work->surf->props->plane, worldPoint );
	for ( lightIndex = 0; lightIndex < primaryLightCount; lightIndex++ )
	{
		if ( !work->enabled[lightIndex] ) continue;
		if ( !PrimaryLightAffectsPoint( &primaryLights[lightIndex], worldPoint ) ) continue;
		work->lastHit[lightIndex] = TraceToPrimaryLight( &primaryLights[lightIndex], worldPoint, work->lastHit[lightIndex] );
		if ( !work->lastHit[lightIndex] )
		{
			work->enabled[lightIndex] = false;
			if ( !AssignSurfacePrimaryLight( work->surf, worldPoint, lightIndex ) ) break;
		}
	}
}

static const char *DescribePrimaryLight( int primaryLightIndex )
{
	const DiskPrimaryLight *lt;
	const char *type;
#line 734
	assert( primaryLightIndex != PRIMARY_LIGHT_NONE );
	lt = &primaryLights[primaryLightIndex];
	if ( lt->type == GFX_LIGHT_TYPE_DIR ) return "sun";
	if ( lt->type == GFX_LIGHT_TYPE_SPOT )
		type = "spotlight";
	else
		type = "point light";
	return va( "%s at %.0f %.0f %.0f", type, lt->origin[0], lt->origin[1], lt->origin[2] );
}

static bool AssignSurfacePrimaryLight( triSurf_t *surf, const vec3_t point, int lightIndex )
{
	mapDrawSurface_t *ds;
	int prevLight;
	ds = surf->props->ds;
	prevLight = ds->primaryLightIndex;
	if ( ds->primaryLightIndex == PRIMARY_LIGHT_UNASSIGNED ) ds->primaryLightIndex = lightIndex;
	if ( prevLight == PRIMARY_LIGHT_UNASSIGNED || prevLight == lightIndex ) return true;
	PrintMapError( 0, point, surf->props->plane, ds->mapName, ds->entitynum, ds->brushnum, "Surface '%s' is affected by more than one primary light: %s and %s", Material_GetName( ds->mtlTex ), DescribePrimaryLight( prevLight ), DescribePrimaryLight( lightIndex ) );
	ds->primaryLightIndex = PRIMARY_LIGHT_NONE;
	return false;
}

static mapDrawSurface_t *TraceToPrimaryLight( const DiskPrimaryLight *light, const vec3_t point, mapDrawSurface_t *lastHit )
{
	vec3_t end;
	if ( light->type == GFX_LIGHT_TYPE_DIR )
	{
		Vec3Mad( point, 262144.0f, light->dir, end );
		return TracePrimaryLight( point, end, lastHit );
	}
	else
		return TracePrimaryLight( point, light->origin, lastHit );
}

static bool PrimaryLightAffectsPoint( const DiskPrimaryLight *light, const vec3_t point )
{
	vec3_t delta;
	float distanceSq, radius, dot, fovCos;
	if ( light->type == GFX_LIGHT_TYPE_DIR ) return true;
	Vec3Sub( light->origin, point, delta );
	distanceSq = Vec3LengthSq( delta );
	radius = light->radius + light->translationLimit;
	if ( distanceSq > radius * radius ) return false;
	if ( light->type == GFX_LIGHT_TYPE_OMNI ) return true;
	if ( light->rotationLimit == 1 )
	{
		dot = Vec3Dot( delta, light->dir );
		if ( dot < 0 ) return false;
		if ( dot * dot < light->cosHalfFovOuter * light->cosHalfFovOuter * distanceSq ) return false;
		return true;
	}
	if ( light->rotationLimit <= -light->cosHalfFovOuter ) return true;
	fovCos = CosOfSumOfArcCos( light->cosHalfFovOuter, light->rotationLimit );
	dot = Vec3Dot( delta, light->dir );
	float dist = I_sqrt( distanceSq );
	if ( dot < fovCos * dist ) return false;
	return true;
}

static bool PrimaryLightAffectsSurface( int lightIndex, const triSurf_t *surf )
{
	DiskPrimaryLight *light;
	vec3_t localOrigin, midPos, halfLength;
	float distance, cosHalfAngle, planeLen;
	light = &primaryLights[lightIndex];
	if ( light->type == GFX_LIGHT_TYPE_DIR ) return Vec3Dot( light->dir, surf->props->plane ) > 0;
	Vec3Sub( light->origin, entities[entity_num].origin, localOrigin );
	distance = Vec3Dot( localOrigin, surf->props->plane ) - surf->props->plane[3];
	if ( distance < 0 || distance > light->radius ) return false;
	if ( light->type == GFX_LIGHT_TYPE_OMNI )
	{
		if ( PointToBoxDistSq( localOrigin, surf->mins, surf->maxs ) > (float)(light->radius * light->radius) ) return false;
		Vec3Avg( surf->mins, surf->maxs, midPos );
		Vec3Sub( midPos, surf->mins, halfLength );
	}
	else
	{
#line 999
		sanityCheckMsg( light->type == GFX_LIGHT_TYPE_SPOT, "%i, %i", light->type, GFX_LIGHT_TYPE_SPOT );
		cosHalfAngle = GetPrimaryLightCosHalfFov( light );
		if ( cosHalfAngle > 0 )
		{
			Vec3Avg( surf->mins, surf->maxs, midPos );
			Vec3Sub( midPos, surf->mins, halfLength );
			if ( CullBoxFromConicSectionOfSphere( localOrigin, light->dir, cosHalfAngle, light->radius, midPos, halfLength ) ) return false;
		}
		else
		{
			if ( PointToBoxDistSq( localOrigin, surf->mins, surf->maxs ) > (float)(light->radius * light->radius) ) return false;
			planeLen = Vec3Dot( light->origin, light->dir ) - cosHalfAngle * light->radius;
			if ( !WindingOnPlaneSide( surf->w, light->dir, planeLen ) ) return false;
			Vec3Avg( surf->mins, surf->maxs, midPos );
			Vec3Sub( midPos, surf->mins, halfLength );
		}
	}
	Vec3Sub( midPos, localOrigin, midPos );
	if ( CullWindingFromLightRegion( surf->w, midPos, halfLength, localOrigin, &s_lightRegion[lightIndex] ) ) return false;
	return true;
}

static bool CullWindingFromLightRegion( winding_t *w, const vec3_t midPoint, const vec3_t halfSize, const vec3_t origin, const PrimaryLightRegion *region )
{
	unsigned int hullIndex;
	for ( hullIndex = 0; hullIndex < region->hullCount; hullIndex++ )
		if ( !CullWindingFromLightRegionHull( w, midPoint, halfSize, origin, region->hulls[hullIndex] ) ) return false;
	return true;
}

static bool CullWindingFromLightRegionHull( winding_t *w, const vec3_t midPoint, const vec3_t halfSize, const vec3_t origin, const LightRegionHull *hull )
{
	float projectedPt, projectedLen, minDist, maxDist, delta;
	unsigned int axisIndex;
	if ( I_fabs( hull->kdopMidPoint[0] - midPoint[0] ) >= hull->kdopHalfSize[0] + halfSize[0] + (double)ON_EPSILON ) return true;
	if ( I_fabs( hull->kdopMidPoint[1] - midPoint[1] ) >= hull->kdopHalfSize[1] + halfSize[1] + (double)ON_EPSILON ) return true;
	if ( I_fabs( hull->kdopMidPoint[2] - midPoint[2] ) >= hull->kdopHalfSize[2] + halfSize[2] + (double)ON_EPSILON ) return true;
	projectedLen = halfSize[0] + halfSize[1];
	projectedPt = midPoint[0] + midPoint[1];
	if ( I_fabs( hull->kdopMidPoint[3] - projectedPt ) >= hull->kdopHalfSize[3] + projectedLen + (double)ON_EPSILON ) return true;
	projectedPt = midPoint[0] - midPoint[1];
	if ( I_fabs( hull->kdopMidPoint[4] - projectedPt ) >= hull->kdopHalfSize[4] + projectedLen + (double)ON_EPSILON ) return true;
	projectedLen = halfSize[0] + halfSize[2];
	projectedPt = midPoint[0] + midPoint[2];
	if ( I_fabs( hull->kdopMidPoint[5] - projectedPt ) >= hull->kdopHalfSize[5] + projectedLen + (double)ON_EPSILON ) return true;
	projectedPt = midPoint[0] - midPoint[2];
	if ( I_fabs( hull->kdopMidPoint[6] - projectedPt ) >= hull->kdopHalfSize[6] + projectedLen + (double)ON_EPSILON ) return true;
	projectedLen = halfSize[1] + halfSize[2];
	projectedPt = midPoint[1] + midPoint[2];
	if ( I_fabs( hull->kdopMidPoint[7] - projectedPt ) >= hull->kdopHalfSize[7] + projectedLen + (double)ON_EPSILON ) return true;
	projectedPt = midPoint[1] - midPoint[2];
	if ( I_fabs( hull->kdopMidPoint[8] - projectedPt ) >= hull->kdopHalfSize[8] + projectedLen + (double)ON_EPSILON ) return true;
	for ( axisIndex = 0; axisIndex < hull->axisCount; axisIndex++ )
	{
		delta = Vec3Dot( hull->axis[axisIndex].dir, origin );
		WindingDistanceBounds( w, hull->axis[axisIndex].dir, delta, &minDist, &maxDist );
		projectedPt = (maxDist + minDist) * 0.5f;
		projectedLen = (maxDist - minDist) * 0.5f;
		if ( I_fabs( hull->axis[axisIndex].midPoint - projectedPt ) >= hull->axis[axisIndex].halfSize + projectedLen + (double)ON_EPSILON ) return true;
	}
	if ( CullWindingOnAxis( w, 1, 1, 0, origin[0] + origin[1], hull->kdopMidPoint[3], hull->kdopHalfSize[3] + ON_EPSILON ) ) return true;
	if ( CullWindingOnAxis( w, 1, -1, 0, origin[0] - origin[1], hull->kdopMidPoint[4], hull->kdopHalfSize[4] + ON_EPSILON ) ) return true;
	if ( CullWindingOnAxis( w, 1, 0, 1, origin[0] + origin[2], hull->kdopMidPoint[5], hull->kdopHalfSize[5] + ON_EPSILON ) ) return true;
	if ( CullWindingOnAxis( w, 1, 0, -1, origin[0] - origin[2], hull->kdopMidPoint[6], hull->kdopHalfSize[6] + ON_EPSILON ) ) return true;
	if ( CullWindingOnAxis( w, 0, 1, 1, origin[1] + origin[2], hull->kdopMidPoint[7], hull->kdopHalfSize[7] + ON_EPSILON ) ) return true;
	if ( CullWindingOnAxis( w, 0, 1, -1, origin[1] - origin[2], hull->kdopMidPoint[8], hull->kdopHalfSize[8] + ON_EPSILON ) ) return true;
	return false;
}

static bool CullWindingOnAxis( winding_t *w, float x, float y, float z, float origin, float midPoint, float halfSize )
{
	vec3_t dir;
	float minDist, maxDist, midPos, windingSize;
	Vec3Set( dir, x, y, z );
	WindingDistanceBounds( w, dir, origin, &minDist, &maxDist );
	midPos = (maxDist + minDist) * 0.5f;
	windingSize = (maxDist - minDist) * 0.5f;
	if ( I_fabs( midPoint - midPos ) >= (float)(halfSize + windingSize) ) return true;
	return false;
}

static float GetPrimaryLightCosHalfFov( const DiskPrimaryLight *light )
{
	if ( light->rotationLimit == 1 ) return light->cosHalfFovOuter;
	if ( light->rotationLimit <= -light->cosHalfFovOuter ) return -1;
	return CosOfSumOfArcCos( light->cosHalfFovOuter, light->cosHalfFovInner );
}

void SavePrimaryLights()
{
	savedPrimaryLightCount = primaryLightCount;
	memcpy( savedPrimaryLights, primaryLights, primaryLightCount * sizeof( primaryLights[0] ) );
}

void CheckPrimaryLightChanges()
{
	const DiskPrimaryLight *oldLight, *newLight;
	int errorCount;
	if ( savedPrimaryLightCount != primaryLightCount ) Error( "ERROR: Primary light count changed from %i to %i.  You cannot use '-onlyents' if you add or remove primary lights.\n", savedPrimaryLightCount, primaryLightCount );
	errorCount = 0;
	for ( int lightIndex = 0; lightIndex < primaryLightCount; lightIndex++ )
	{
		oldLight = &savedPrimaryLights[lightIndex];
		newLight = &primaryLights[lightIndex];
		if ( oldLight->type != newLight->type )
		{
			_printf( "ERROR: Primary light %i changed types\n", lightIndex );
			errorCount++;
		}
		else if ( newLight->type == GFX_LIGHT_TYPE_DIR || newLight->type == GFX_LIGHT_TYPE_OMNI )
		{
			if ( !Vec3Compare( oldLight->origin, newLight->origin ) )
			{
				_printf( "ERROR: Primary light %i moved from (%g %g %g) to (%g %g %g)\n", lightIndex, oldLight->origin[0], oldLight->origin[1], oldLight->origin[2], newLight->origin[0], newLight->origin[1], newLight->origin[2] );
				errorCount++;
			}
			if ( oldLight->radius < newLight->radius )
			{
				_printf( "ERROR: Primary light %i radius increased from %g to %g\n", lightIndex, oldLight->radius, newLight->radius );
				errorCount++;
			}
			if ( oldLight->cosHalfFovOuter > newLight->cosHalfFovOuter )
			{
				_printf( "ERROR: Primary light %i fov_outer increased from %g to %g\n", lightIndex, 2.0 * acos( oldLight->cosHalfFovOuter ) * (180.0f / M_PI), 2.0 * acos( newLight->cosHalfFovOuter ) * (180.0f / M_PI) );
				errorCount++;
			}
			if ( newLight->type == GFX_LIGHT_TYPE_DIR && oldLight->rotationLimit < newLight->rotationLimit )
			{
				_printf( "ERROR: Primary light %i maxturn increased from %g to %g\n", lightIndex, oldLight->rotationLimit, newLight->rotationLimit );
				errorCount++;
			}
		}
		if ( !Vec3Compare( oldLight->dir, newLight->dir ) )
		{
			_printf( "ERROR: Primary light %i changed direction from (%g %g %g) to (%g %g %g)\n", lightIndex, oldLight->dir[0], oldLight->dir[1], oldLight->dir[2], newLight->dir[0], newLight->dir[1], newLight->dir[2] );
			errorCount++;
		}
	}
	if ( errorCount ) Error( "Canceling -onlyents compile due to %i primary light errors\n", errorCount );
}

static LightRegionFace *BuildPrimaryLightFaces( LightRegionSource *light, mapDrawSurface_t **surfaces, unsigned int count )
{
	LightRegionFace *faces;
	unsigned int surfaceIndex;
	int singleSided;
	faces = NULL;
	for ( surfaceIndex = 0; surfaceIndex < count; surfaceIndex++ )
	{
		singleSided = !(surfaces[surfaceIndex]->mtlTex->info.toolFlags & 0x2000);
		if ( surfaces[surfaceIndex]->patch ) AddPrimaryLightPatchFaces( light, surfaces[surfaceIndex], singleSided, &faces );
		else if ( surfaces[surfaceIndex]->triangleSoup ) AddPrimaryLightTriangleSoupFaces( light, surfaces[surfaceIndex], singleSided, &faces );
		else AddPrimaryLightBrushFace( light, surfaces[surfaceIndex], singleSided, &faces );
	}
	return faces;
}

static void AddPrimaryLightPatchFaces( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces )
{
	mesh_t input, *item, *slab;
	winding_t *first, *curFace;
	vec4_t edge, vec0;
	int x, j, sideIdx, zIdx, rIdx;
	int firstValid, hit;
	input.width = ds->u.patch.width;
	input.height = ds->u.patch.height;
	input.verts = ds->verts;
	item = SubdivideMesh( input, ds->u.patch.subdivisions, 999.0f, NULL, NULL );
	PutMeshOnCurve( *item );
	slab = RemoveLinearMeshColumnsRows( item, NULL, NULL );
	FreeMesh( item );
	first = AllocWinding( 4 );
	curFace = AllocWinding( 3 );
	for ( x = 0; x < slab->width - 1; x++ )
	{
		for ( j = 0; j < slab->height - 1; j++ )
		{
			sideIdx = (j + 1) * slab->width + x;
			zIdx = (j + 1) * slab->width + x + 1;
			rIdx = j * slab->width + x + 1;
			firstValid = PlaneFromPoints( edge, slab->verts[sideIdx].xyz, slab->verts[zIdx].xyz, slab->verts[rIdx].xyz );
			if ( firstValid )
			{
				first->ptCount = 3;
				Vec3Copy( slab->verts[sideIdx].xyz, first->pts[0] );
				Vec3Copy( slab->verts[zIdx].xyz, first->pts[1] );
				Vec3Copy( slab->verts[rIdx].xyz, first->pts[2] );
			}
			sideIdx = j * slab->width + x + 1;
			zIdx = j * slab->width + x;
			rIdx = (j + 1) * slab->width + x;
			hit = PlaneFromPoints( vec0, slab->verts[sideIdx].xyz, slab->verts[zIdx].xyz, slab->verts[rIdx].xyz );
			if ( hit )
			{
				curFace->ptCount = 3;
				Vec3Copy( slab->verts[sideIdx].xyz, curFace->pts[0] );
				Vec3Copy( slab->verts[zIdx].xyz, curFace->pts[1] );
				Vec3Copy( slab->verts[rIdx].xyz, curFace->pts[2] );
			}
			if ( firstValid && hit && WindingsSharePlane( first, edge, edge[3], curFace, vec0, vec0[3] ) )
			{
				Vec3Copy( curFace->pts[1], first->pts[3] );
				first->ptCount = 4;
				hit = false;
			}
			if ( firstValid ) AddLightRegionWinding( faces, light, first, singleSided, ds );
			if ( hit ) AddLightRegionWinding( faces, light, curFace, singleSided, ds );
		}
	}
	FreeWinding( first );
	FreeWinding( curFace );
	FreeMesh( slab );
}

static void AddPrimaryLightTriangleSoupFaces( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces )
{
	winding_t *w;
	int index, vertexIndex;
	vec4_t plane;
	w = AllocWinding( 4 );
	for ( index = 0; index < ds->u.triSoup.indexCount; index += 3 )
	{
		w->ptCount = 3;
		for ( int corner = 0; corner < 3; corner++ )
		{
			vertexIndex = ds->u.triSoup.indexes[index + corner];
			Vec3Copy( ds->verts[vertexIndex].xyz, w->pts[corner] );
		}
		if ( !PlaneFromPoints( plane, w->pts[0], w->pts[1], w->pts[2] ) ) continue;
		if ( index + 3 < ds->u.triSoup.indexCount && ds->u.triSoup.indexes[index] == ds->u.triSoup.indexes[index + 4] && ds->u.triSoup.indexes[index + 1] == ds->u.triSoup.indexes[index + 3] )
		{
			vertexIndex = ds->u.triSoup.indexes[index + 5];
			if ( PointIsOnWindingPlane( ds->verts[vertexIndex].xyz, w, plane ) )
			{
				Vec3Copy( w->pts[2], w->pts[3] );
				Vec3Copy( w->pts[1], w->pts[2] );
				Vec3Copy( ds->verts[vertexIndex].xyz, w->pts[1] );
				w->ptCount = 4;
				index += 3;
			}
		}
		AddLightRegionWinding( faces, light, w, singleSided, ds );
	}
	FreeWinding( w );
}

static void AddPrimaryLightBrushFace( LightRegionSource *light, mapDrawSurface_t *ds, int singleSided, LightRegionFace **faces )
{
#line 1265
	assert( ds->u.brush.side );
	assert( ds->u.brush.side->winding );
	AddLightRegionWinding( faces, light, ds->u.brush.side->winding, singleSided, ds );
}

static unsigned int CollectPrimaryLightSurfaces( LightRegionSource *light, int surfaceCount, int extraCount, const int *extraSurfaces, const vec3_t *midPoints, const vec3_t *halfSizes, mapDrawSurface_t **surfaces )
{
	unsigned int count;
	int surfIdx, extrasIndex;
	count = 0;
	for ( surfIdx = 0; surfIdx < surfaceCount; surfIdx++ )
		count = CollectPrimaryLightSurface( light, surfIdx, midPoints[surfIdx], halfSizes[surfIdx], count, surfaces );
	for ( extrasIndex = 0; extrasIndex < extraCount; extrasIndex++ )
		count = CollectPrimaryLightSurface( light, extraSurfaces[extrasIndex], midPoints[surfaceCount + extrasIndex], halfSizes[surfaceCount + extrasIndex], count, surfaces );
	return count;
}

static unsigned int CollectPrimaryLightSurface( LightRegionSource *light, int surfaceIndex, const vec3_t midPoint, const vec3_t halfSize, unsigned int count, mapDrawSurface_t **surfaces )
{
	if ( light->type == GFX_LIGHT_TYPE_OMNI || light->cosHalfFov < 0 )
	{
		if ( CullBoxFromSphere( light->origin, light->radius, midPoint, halfSize ) ) return count;
	}
	else
	{
		if ( CullBoxFromConicSectionOfSphere( light->origin, light->dir, light->cosHalfFov, light->radius, midPoint, halfSize ) ) return count;
	}
	surfaces[count] = &mapDrawSurfs[surfaceIndex];
	return count + 1;
}

static void EmitLightRegions()
{
	int lightIndex;
	const DiskPrimaryLight *light;
	LightRegionHull *hull;
	for ( lightIndex = 0; lightIndex < primaryLightCount; lightIndex++ )
	{
#line 1336
		sanityCheckMsg( lightRegionCount == lightIndex, "%i, %i", lightRegionCount, lightIndex );
		light = &primaryLights[lightIndex];
		if ( light->type == GFX_LIGHT_TYPE_NONE || light->type == GFX_LIGHT_TYPE_DIR )
		{
			lightRegions[lightRegionCount++] = 0;
			continue;
		}
		lightRegions[lightRegionCount++] = truncate_cast<byte>( s_lightRegion[lightIndex].hullCount );
#line 1349
		assertMsg( s_lightRegion[lightIndex].hullCount <= MAX_HULLS_PER_LIGHT, "%i, %i", s_lightRegion[lightIndex].hullCount, MAX_HULLS_PER_LIGHT );
		for ( unsigned int hullIndex = 0; hullIndex < s_lightRegion[lightIndex].hullCount; hullIndex++ )
		{
			hull = s_lightRegion[lightIndex].hulls[hullIndex];
			memcpy( lightRegionHulls[lightRegionHullCount].kdopMidPoint, hull->kdopMidPoint, sizeof( hull->kdopMidPoint ) );
			memcpy( lightRegionHulls[lightRegionHullCount].kdopHalfSize, hull->kdopHalfSize, sizeof( hull->kdopHalfSize ) );
			lightRegionHulls[lightRegionHullCount].axisCount = hull->axisCount;
			lightRegionHullCount++;
			memcpy( &lightRegionAxes[lightRegionAxisCount], hull->axis, sizeof( hull->axis[0] ) * hull->axisCount );
			lightRegionAxisCount += hull->axisCount;
		}
	}
}

void BuildLightRegions()
{
	int nonSkyCount, xIdx, nVerts, yCoord;
	int *curFace;
	mapDrawSurface_t **back;
	vec3_t *vec, *halfSizes;
	int cIdx, lightIndex;
	unsigned int affectingCount;
	LightRegionSource sIdx;
	LightRegionFace *faces;
#line 1402
	assert( entity_num == 0 );
	assert( entities[0].firstDrawSurf == 0 );
	for ( nonSkyCount = 0; nonSkyCount < numMapDrawSurfs; nonSkyCount++ )
	{
		if ( (mapDrawSurfs[nonSkyCount].mtlTex->info.toolFlags & 0x70) != 0x10 ) break;
		if ( mapDrawSurfs[nonSkyCount].mtlTex->info.surfaceFlags & 0x40004 ) break;
	}
	if ( !nonSkyCount ) Error( "ERROR: Map must have at least one visible non-sky surface\n" );
	nVerts = 0;
	for ( xIdx = nonSkyCount; xIdx < numMapDrawSurfs; xIdx++ )
		if ( Material_AllowsShadowCasting( mapDrawSurfs[xIdx].mtlTex ) ) nVerts++;
	if ( !nVerts ) curFace = NULL;
	else
	{
		curFace = new (std::nothrow) int[nVerts];
		if ( !curFace ) Error( "ERROR: out of memory" );
		nVerts = 0;
		for ( xIdx = nonSkyCount; xIdx < numMapDrawSurfs; xIdx++ )
			if ( Material_AllowsShadowCasting( mapDrawSurfs[xIdx].mtlTex ) ) curFace[nVerts++] = xIdx;
	}
	back = new (std::nothrow) mapDrawSurface_t *[nonSkyCount + nVerts];
	vec = new (std::nothrow) vec3_t[nonSkyCount + nVerts];
	halfSizes = new (std::nothrow) vec3_t[nonSkyCount + nVerts];
	if ( !back || !vec || !halfSizes ) Error( "ERROR: out of memory" );
	for ( xIdx = 0; xIdx < nonSkyCount; xIdx++ )
		PrimaryLightSurfaceBounds( xIdx, vec[xIdx], halfSizes[xIdx] );
	for ( yCoord = 0; yCoord < nVerts; yCoord++ )
		PrimaryLightSurfaceBounds( curFace[yCoord], vec[nonSkyCount + yCoord], halfSizes[nonSkyCount + yCoord] );
	cIdx = (HasSunPrimaryLight() != 0) + 1;
	for ( lightIndex = cIdx; lightIndex < primaryLightCount; lightIndex++ )
	{
		Vec3Copy( primaryLights[lightIndex].origin, sIdx.origin );
		Vec3Copy( primaryLights[lightIndex].dir, sIdx.dir );
		sIdx.cosHalfFov = GetPrimaryLightCosHalfFov( &primaryLights[lightIndex] );
		sIdx.radius = primaryLights[lightIndex].radius;
		sIdx.type = primaryLights[lightIndex].type;
		affectingCount = CollectPrimaryLightSurfaces( &sIdx, nonSkyCount, nVerts, curFace, vec, halfSizes, back );
		faces = BuildPrimaryLightFaces( &sIdx, back, affectingCount );
		AddLightRegionBoundaryFaces( &faces, &sIdx );
		s_lightRegion[lightIndex].hullCount = BuildLightRegionHulls( &faces, &sIdx, MAX_HULLS_PER_LIGHT, s_lightRegion[lightIndex].hulls );
#line 1469
		assertMsg( s_lightRegion[lightIndex].hullCount <= MAX_HULLS_PER_LIGHT, "%i, %i", s_lightRegion[lightIndex].hullCount, MAX_HULLS_PER_LIGHT );
		FreeLightRegionFaces( faces );
	}
	delete[] back;
	delete[] vec;
	delete[] halfSizes;
	if ( curFace ) delete[] curFace;
	EmitLightRegions();
}

static void PrimaryLightSurfaceBounds( int surfaceIndex, vec3_t midPoint, vec3_t halfSize )
{
	vec3_t mins, maxs;
	int vertIndex;
	ClearBounds( mins, maxs );
	for ( vertIndex = 0; vertIndex < mapDrawSurfs[surfaceIndex].vertCount; vertIndex++ )
		AddPointToBounds( mapDrawSurfs[surfaceIndex].verts[vertIndex].xyz, mins, maxs );
	Vec3Avg( mins, maxs, midPoint );
	Vec3Sub( midPoint, mins, halfSize );
}
