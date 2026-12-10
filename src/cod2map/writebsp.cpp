/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "qbsp.h"
#include "plane_remap.h"
#include "../src/universal/assertive.h"
#include "../common/targetplatform.h"
#include "../common/brush_edges.h"
#include "../common/q_round.h"

bool MapHasErrors( void );
void BeginTriangleSurfaces( void );
void Phys_ComputeMassProperties( const float *mins, const float *maxs,
	bool (*isBoxInSolid)( const float *, const float *, void * ), void *userData,
	float *centerOfMass, float *momentsOfInertia, float *productsOfInertia );
static bool EntityContainsBox( const float *origin, const float *halfSize, void *userData );

/*
=============
EmitShader
=============
*/
int EmitShader( const char *shader, int surfaceFlags, int contents )
{
	int i;
	if ( !shader ) shader = "$default";
	for ( i = 0; i < numShaders; i++ )
		if ( surfaceFlags == dshaders[i].surfaceFlags && contents == dshaders[i].contentFlags
				&& !I_stricmp( shader, dshaders[i].material ) )
			return i;
	if ( numShaders == MAX_MAP_MATERIALS - 1 )
	{
		PrintMaterialList();
		printf( "MAX_MAP_MATERIALS (%i) reached -- too many unique materials used in the map.\n", MAX_MAP_MATERIALS );
		printf( "Using 'weaponclip' in Radiant also turns one material into two." );
		printf( "All remaining materials will get turned into the default material." );
		shader = "$default";
		contents = CONTENTS_SOLID;
	}
	else if ( numShaders == MAX_MAP_MATERIALS ) return MAX_MAP_MATERIALS - 1;
	numShaders++;
	strcpy( dshaders[i].material, shader );
	strlwr( dshaders[i].material );
	dshaders[i].surfaceFlags = surfaceFlags;
	dshaders[i].contentFlags = contents;
	return i;
}

/*
=============
EmitShader
=============
*/
int EmitShader( const MaterialRaw *mtlRaw, int contents )
{
	const char *shader;
	if ( !mtlRaw )
	{
		mtlRaw = LoadMaterial( "default", 4 )->material;
#line 59
		assert( mtlRaw );
	}
	shader = Material_GetName( mtlRaw );
	return EmitShader( shader, mtlRaw->info.surfaceFlags, contents );
}

/*
=============
EmitPlanes
=============
*/
void EmitPlanes( void )
{
	int i;
	int *planeMap;
	dplane_t *dp;
	plane_t *mp;
	planeMap = (int *)malloc( nummapplanes * sizeof( *planeMap ) );
	mp = mapplanes;
	for ( i = 0; i < nummapplanes; i++, mp++ )
	{
		if ( !mapplanes[i].used ) { planeMap[i] = -1; continue; }
		if ( numplanes == MAX_MAP_PLANES ) Error( "MAX_MAP_PLANES (%i)", MAX_MAP_PLANES );
		planeMap[i] = numplanes;
		dp = &dplanes[numplanes];
		Vec3Copy( mp->normal, dp->normal );
		dp->dist = mp->dist;
		numplanes++;
	}
	RemapNodePlanes( planeMap );
	RemapBrushPlanes( planeMap );
	RemapPortalPlanes( planeMap );
	free( planeMap );
}

/*
=============
EmitCollisionAabbs_r
=============
*/
static int EmitCollisionAabbs_r( collideBox_t *boxList )
{
	int count;
	collideBox_t *box;
	mapDrawSurface_t *ds;
	CollisionAabbTree *base, *p;
	base = &collisionAabbs[collisionAabbCount];
	for ( box = boxList, count = 0; box; box = box->nextSibling, count++ )
	{
		if ( collisionAabbCount == MAX_MAP_COLLISIONAABBS ) Error( "MAX_MAP_COLLISIONAABBS (%i) exceeded", MAX_MAP_COLLISIONAABBS );
		p = &collisionAabbs[collisionAabbCount];
		Vec3Avg( box->mins, box->maxs, p->origin );
		Vec3Sub( box->maxs, p->origin, p->halfSize );
		collisionAabbCount++;
	}
	for ( box = boxList, p = base; box; box = box->nextSibling, p++ )
	{
		if ( box->firstChild )
		{
			p->u.firstChildIndex = collisionAabbCount;
			p->childCount = EmitCollisionAabbs_r( box->firstChild );
			p->materialIndex = collisionAabbs[p->u.firstChildIndex].materialIndex;
		}
		else
		{
			p->u.partitionIndex = box->partition->index;
			p->childCount = 0;
			ds = box->partition->tris->ds;
			p->materialIndex = EmitShader( ds->mtlTex, ds->contents );
		}
	}
	return count;
}

/*
=============
EmitLeaf
=============
*/
static void EmitLeaf( node_t *node )
{
	DiskLeaf *leaf;
	bspbrush_t *b;
	if ( numleafs >= MAX_MAP_LEAFS ) Error( "MAX_MAP_LEAFS" );
	leaf = &dleafs[numleafs];
	numleafs++;
	leaf->cluster = node->cluster;
	leaf->cellIndex = node->cellnum;
	leaf->firstLeafBrush = numleafbrushes;
	for ( b = node->brushlist; b; b = b->next )
	{
		if ( b->noBspOutput || b->original->noBspOutput ) continue;
		if ( numleafbrushes >= MAX_MAP_LEAFBRUSHES ) Error( "MAX_MAP_LEAFBRUSHES" );
		dleafbrushes[numleafbrushes] = b->original->outputNumber;
		numleafbrushes++;
	}
	leaf->leafBrushCount = numleafbrushes - leaf->firstLeafBrush;
	if ( node->opaque == 1 ) { leaf->firstCollAabbIndex = 0; leaf->collAabbCount = 0; }
	else { leaf->firstCollAabbIndex = collisionAabbCount; leaf->collAabbCount = EmitCollisionAabbs_r( node->collideBoxList ); }
}

/*
=============
EmitDrawNode_r
=============
*/
int EmitDrawNode_r( node_t *node )
{
	dnode_t *n;
	int i;
	if ( node->planenum == PLANENUM_LEAF ) { EmitLeaf( node ); return -numleafs; }
	if ( numnodes == MAX_MAP_NODES ) Error( "MAX_MAP_NODES" );
	n = &dnodes[numnodes];
	numnodes++;
	n->mins[0] = floor( node->mins[0] );
	n->mins[1] = floor( node->mins[1] );
	n->mins[2] = floor( node->mins[2] );
	n->maxs[0] = ceil( node->maxs[0] );
	n->maxs[1] = ceil( node->maxs[1] );
	n->maxs[2] = ceil( node->maxs[2] );
	if ( node->planenum & 1 ) Error( "WriteDrawNodes_r: odd planenum" );
	n->planeNum = node->planenum;
	mapplanes[n->planeNum].used = qtrue;
	for ( i = 0; i < 2; i++ )
		n->children[i] = EmitDrawNode_r( node->children[i] );
	return n - dnodes;
}

static int EmitCollisionAabbs_r( collideBox_t *boxList );
/*
=============
RemapNodePlanes
=============
*/
void RemapNodePlanes( const int *planeMap )
{
	int i;
	for ( i = 0; i < numnodes; i++ )
	{
		if ( dnodes[i].planeNum < 0 ) continue;
#line 247
		assert( dnodes[i].planeNum >= 0 && dnodes[i].planeNum < nummapplanes );
		assert( planeMap[dnodes[i].planeNum] >= 0 && planeMap[dnodes[i].planeNum] < numplanes );
		dnodes[i].planeNum = planeMap[dnodes[i].planeNum];
	}
}

/*
=============
SetModelNumbers
=============
*/
void SetModelNumbers( void )
{
	int models, i;
	char value[10];
	entity_t *ent;
	const char *classname;
	models = 1;
	for ( i = 1; i < num_entities; i++ )
	{
		ent = &entities[i];
		if ( !ent->brushes && !ent->patches ) continue;
		classname = ValueForKey( ent, "classname" );
		if ( !strncmp( classname, "dyn_", 4 ) ) continue;
		if ( models == 1023 ) Error( "Error: Too many non dyn entity brush models.  Max is [%d]\n", 1023 );
		sprintf( value, "*%i", models );
		SetKeyValue( ent, "model", value );
		models++;
	}
	for ( i = 1; i < num_entities; i++ )
	{
		ent = &entities[i];
		classname = ValueForKey( ent, "classname" );
		if ( strncmp( classname, "dyn_", 4 ) ) continue;
		if ( ent->brushes || ent->patches )
		{
			if ( models == MAX_MAP_MODELS ) Error( "Error: Too many dyn entity brush models.  Max is [%d]\n", MAX_MAP_MODELS );
			sprintf( value, "*%i", models );
			SetKeyValue( ent, "model", value );
			models++;
		}
		if ( ent->physicsBrushes )
		{
			if ( models == MAX_MAP_MODELS ) Error( "Error: Too many dyn entity brush models.  Max is [%d]\n", MAX_MAP_MODELS );
			sprintf( value, "*%i", models );
			SetKeyValue( ent, "physicsmodel", value );
			models++;
		}
	}
}

/*
=============
SetEntityPhysicsInertia
=============
*/
static void SetEntityPhysicsInertia( entity_t *ent )
{
	vec3_t momentsOfInertia, maxs, centerOfMass, lowerArray, productsOfInertia;
	bspbrush_t *b;
	ClearBounds( lowerArray, maxs );
	for ( b = ent->physicsBrushes ? ent->physicsBrushes : ent->brushes; b; b = b->next )
	{
		if ( !b->sideCount ) continue;
		AddPointToBounds( b->mins, lowerArray, maxs );
		AddPointToBounds( b->maxs, lowerArray, maxs );
	}
	Phys_ComputeMassProperties( lowerArray, maxs, EntityContainsBox, ent, centerOfMass, momentsOfInertia, productsOfInertia );
	SetKeyValue( ent, "centerofmass", va( "%g %g %g", centerOfMass[0], centerOfMass[1], centerOfMass[2] ) );
	SetKeyValue( ent, "momofinertia", va( "%g %g %g", momentsOfInertia[0], momentsOfInertia[1], momentsOfInertia[2] ) );
	SetKeyValue( ent, "prodofinertia", va( "%g %g %g", productsOfInertia[0], productsOfInertia[1], productsOfInertia[2] ) );
}

/*
=============
EntityContainsBox
=============
*/
static bool EntityContainsBox( const float *origin, const float *halfSize, void *userData )
{
	unsigned int i;
	float boxRadius, distance;
	bspbrush_t *b;
	plane_t *plane;
	for ( b = static_cast<const entity_t *>(userData)->physicsBrushes ? static_cast<const entity_t *>(userData)->physicsBrushes : static_cast<const entity_t *>(userData)->brushes; b; b = b->next )
	{
		if ( !b->sideCount ) continue;
		for ( i = 0; i < b->sideCount; i++ )
		{
			plane = &mapplanes[b->sides[i].planenum];
			boxRadius = fabs( plane->normal[0] * halfSize[0] ) + fabs( plane->normal[1] * halfSize[1] ) + fabs( plane->normal[2] * halfSize[2] );
			distance = Vec3Dot( origin, plane->normal ) - plane->dist - boxRadius;
			if ( distance > 0.1f ) break;
		}
		if ( i == b->sideCount ) return true;
	}
	return false;
}

/*
=============
SetPhysicsInertia
=============
*/
void SetPhysicsInertia( void )
{
	entity_t *curE;
	int i;
	const char *classname;
	for ( i = 1; i < num_entities; i++ )
	{
		curE = &entities[i];
		if ( !curE->brushes && !curE->physicsBrushes ) continue;
		classname = ValueForKey( curE, "classname" );
		if ( strncmp( classname, "dyn_", 4 ) ) continue;
		SetEntityPhysicsInertia( curE );
	}
}

/*
=============
CheckBrushCount
=============
*/
static void CheckBrushCount( void )
{
	int i, brushCount;
	brushCount = 0;
	for ( i = 0; i < num_entities; i++ )
	{
		brushCount += CountBrushList( entities[i].brushes );
		brushCount += CountBrushList( entities[i].physicsBrushes );
	}
#line 456
	assert( brushCount == numbrushes );
}

/*
=============
BeginBSPFile
=============
*/
void BeginBSPFile( void )
{
	diskBrushModelCount = 0;
	numnodes = 0;
	numbrushsides = 0;
	numbrushedges = 0;
	numleafsurfaces = 0;
	numleafbrushes = 0;
	numleafs = 1;
	BeginTriangleSurfaces();
}

static void CheckBrushCount( void );
/*
=============
EndBSPFile
=============
*/
void EndBSPFile( void )
{
	char path[1024];
	EmitPlanes();
	UnparseEntities();
	OptimizeTriangleSurfaces();
	CheckBrushCount();
	if ( MapHasErrors() ) Error( "\nNot writing map due to errors\n" );
	sprintf( path, "%s%s", source, GetBspExtension() );
	_printf( "Writing %s\n", path );
#line 480
	assert( targetPlatform != PLATFORM_VOID );
	WriteBSPFile( path );
}

/*
=============
RemapBrushPlanes
=============
*/
void RemapBrushPlanes( const int *planeMap )
{
	int i, j;
	dbrushside_t *cp;
	dbrush_t *db;
#line 499
	assert( planeMap );
	cp = dbrushsides;
	for ( i = 0; i < numbrushes; i++ )
	{
		db = &dbrushes[i];
		cp += 6;
		for ( j = 6; j < db->numSides; j++ )
		{
#line 508
			assert( cp->u.planeNum >= 0 && cp->u.planeNum < nummapplanes );
			assert( planeMap[cp->u.planeNum] >= 0 && planeMap[cp->u.planeNum] < numplanes );
			cp->u.planeNum = planeMap[cp->u.planeNum];
			cp++;
		}
	}
}

/*
=============
EmitBrushes
=============
*/
static void EmitBrushes( bspbrush_t *brushes )
{
	dbrush_t *db;
	int firstSide;
	int diskSideIndex;
	dbrushside_t *cp;
	unsigned int memSideIndex;
	bspbrush_t *b;
	int edgeIndex;
	plane_t *plane;
	for ( b = brushes; b; b = b->next )
	{
		if ( b->noBspOutput || b->original->noBspOutput ) continue;
#line 532
		assert( b->collisionSideCount >= 6 );
		if ( numbrushes == MAX_MAP_BRUSHES ) Error( "MAX_MAP_BRUSHES" );
		b->outputNumber = numbrushes;
		db = &dbrushes[numbrushes];
		numbrushes++;
		db->materialNum = EmitShader( b->contentShader, b->contents );
#line 542
		assertWithInt( dshaders[db->materialNum].contentFlags & ~((1 << 2) | (1 << 29)), dshaders[db->materialNum].contentFlags );
		firstSide = numbrushsides;
		db->numSides = 0;
		for ( memSideIndex = 0; memSideIndex < b->collisionSideCount; memSideIndex++ )
		{
			if ( numbrushsides == MAX_MAP_BRUSHSIDES ) Error( "MAX_MAP_BRUSHSIDES " );
			cp = &dbrushsides[numbrushsides];
			diskSideIndex = numbrushsides - firstSide;
			plane = &mapplanes[b->collisionSides[memSideIndex].planenum];
			db->numSides++;
			numbrushsides++;
			if ( diskSideIndex < 6 )
			{
#line 559
				assert( plane->normal[diskSideIndex >> 1] == (diskSideIndex & 1) ? 1 : -1 );
				if ( diskSideIndex & 1 ) cp->u.planeDist = plane->dist;
				else cp->u.planeDist = -plane->dist;
			}
			else { plane->used = qtrue; cp->u.planeNum = b->collisionSides[memSideIndex].planenum; }
			cp->shaderNum = EmitShader( b->collisionSides[memSideIndex].shaderInfo, b->contents );
			if ( b->collisionSides[memSideIndex].adjacencyWinding )
			{
				dbrushsideEdgeCounts[numbrushsides-1] = b->collisionSides[memSideIndex].adjacencyWinding->numsides;
#line 574
				assert( dbrushsideEdgeCounts[numbrushsides-1] == b->collisionSides[memSideIndex].adjacencyWinding->numsides );
				for ( edgeIndex = 0; edgeIndex < dbrushsideEdgeCounts[numbrushsides-1]; edgeIndex++ )
				{
					if ( numbrushedges == MAX_MAP_BRUSHEDGES ) Error( "MAX_MAP_BRUSHEDGES" );
					dbrushedges[numbrushedges] = b->collisionSides[memSideIndex].adjacencyWinding->sides[edgeIndex];
					if ( dbrushedges[numbrushedges] != b->collisionSides[memSideIndex].adjacencyWinding->sides[edgeIndex] ) Error( "MAX_EDGES_PER_SIDE" );
#line 582
					assertMsg( dbrushedges[numbrushedges] < b->collisionSideCount, "%i, %i", dbrushedges[numbrushedges], b->collisionSideCount );
					numbrushedges++;
				}
			}
			else dbrushsideEdgeCounts[numbrushsides-1] = 0;
		}
#line 589
		assert( db->numSides >= 6 );
	}
}

/*
=============
BrushModelForEntity
=============
*/
static int BrushModelForEntity( unsigned int entIndex )
{
	entity_t *ent;
	int brushModelIndex;
	const char *modelName;
#line 601
	bcassert( entIndex, MAX_MAP_ENTITIES );
	if ( entIndex == 0 ) return 0;
	ent = &entities[entIndex];
#line 608
	assert( ent->brushes || ent->patches );
	modelName = ValueForKey( ent, "model" );
#line 611
	assert( modelName );
	assert( modelName[0] == '*' );
	brushModelIndex = atoi( modelName + 1 );
#line 615
	bcassert( brushModelIndex, MAX_MAP_MODELS );
	return brushModelIndex;
}

/*
=============
PhysicsModelForEntity
=============
*/
static int PhysicsModelForEntity( unsigned int entIndex )
{
	entity_t *ent;
	int brushModelIndex;
	const char *modelName;
#line 626
	bcassert( entIndex, MAX_MAP_ENTITIES );
	if ( entIndex == 0 ) return 0;
	ent = &entities[entIndex];
#line 633
	assert( ent->physicsBrushes );
	modelName = ValueForKey( ent, "physicsmodel" );
#line 636
	assert( modelName );
	assert( modelName[0] == '*' );
	brushModelIndex = atoi( modelName + 1 );
#line 640
	bcassert( brushModelIndex, MAX_MAP_MODELS );
	return brushModelIndex;
}

/*
=============
BeginModel
=============
*/
static void BeginModel( DiskModel *mod, bspbrush_t *brushes, parseMesh_t *patches )
{
	parseMesh_t *p;
	int i;
	vec3_t maxs;
	bspbrush_t *b;
	unsigned int domain;
	vec3_t mins;
	ClearBounds( mins, maxs );
	for ( b = brushes; b; b = b->next )
	{
		if ( !b->sideCount ) continue;
		ExpandBounds( b->mins, b->maxs, mins, maxs );
	}
	for ( p = patches; p; p = p->next )
		for ( i = 0; i < p->mesh.width * p->mesh.height; i++ ) AddPointToBounds( p->mesh.verts[i].xyz, mins, maxs );
	Vec3Copy( mins, mod->mins );
	Vec3Copy( maxs, mod->maxs );
	for ( domain = 0; domain < 2; domain++ ) mod->firstTriSoup[domain] = truncate_cast<unsigned short>( diskTriSoupCount[domain] );
	mod->firstSurface = collisionAabbCount;
	mod->firstBrush = numbrushes;
}

/*
=============
BeginBrushModel
=============
*/
void BeginBrushModel( void )
{
	int brushModelIdx;
	entity_t *ent;
	DiskModel *mod;
#line 685
	assert( diskBrushModelCount < MAX_MAP_MODELS );
	brushModelIdx = BrushModelForEntity( entity_num );
	mod = &diskBrushModels[brushModelIdx];
	ent = &entities[entity_num];
	BeginModel( mod, ent->brushes, ent->patches );
}

/*
=============
BeginPhysicsModel
=============
*/
void BeginPhysicsModel( void )
{
	int brushModelIdx;
	entity_t *ent;
	DiskModel *mod;
#line 700
	assert( diskBrushModelCount < MAX_MAP_MODELS );
	brushModelIdx = PhysicsModelForEntity( entity_num );
	mod = &diskBrushModels[brushModelIdx];
	ent = &entities[entity_num];
	BeginModel( mod, ent->physicsBrushes, NULL );
}

/*
=============
EndModel
=============
*/
static void EndModel( DiskModel *mod, bspbrush_t *brushes, node_t *headnode )
{
	DiskLeaf *endLeaf;
	bool anyTriSoups, allTriSoups;
	unsigned int listType;
	endLeaf = &dleafs[numleafs];
	EmitBrushes( brushes );
	if ( headnode ) EmitDrawNode_r( headnode );
	anyTriSoups = false;
	allTriSoups = true;
	for ( listType = 0; listType < 2; listType++ )
	{
		mod->triSoupCount[listType] = truncate_cast<unsigned short>( diskTriSoupCount[listType] - mod->firstTriSoup[listType] );
		if ( mod->triSoupCount[listType] ) anyTriSoups = true;
		else allTriSoups = false;
	}
#line 732
	assert( anyTriSoups == allTriSoups );
	mod->numSurfaces = endLeaf->collAabbCount;
	mod->numBrushes = numbrushes - mod->firstBrush;
	if ( mod->numSurfaces || mod->numBrushes || anyTriSoups ) diskBrushModelCount++;
	else printf( "Ignoring empty brush model entity\nMap %s entity %i\n", GetMapName( entities[entity_num].mapFileIndex ), entities[entity_num].entitynum );
}

/*
=============
EndBrushModel
=============
*/
void EndBrushModel( node_t *headnode )
{
	int brushModelIndex;
	qprintf( "--- EndBrushModel ---\n" );
	brushModelIndex = BrushModelForEntity( entity_num );
	EndModel( &diskBrushModels[brushModelIndex], entities[entity_num].brushes, headnode );
}

/*
=============
EndPhysicsModel
=============
*/
void EndPhysicsModel( node_t *headnode )
{
	int brushModelIndex;
	qprintf( "--- EndPhysicsModel ---\n" );
	brushModelIndex = PhysicsModelForEntity( entity_num );
	EndModel( &diskBrushModels[brushModelIndex], entities[entity_num].brushes, NULL );
}
