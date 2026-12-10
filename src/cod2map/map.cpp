/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "qbsp.h"
#include "../common/q_shared.h"
#include "../common/texturevecs.h"
#include "../common/brush_edges.h"
#include "../common/cmdlib_path.h"
#include "../src/universal/q_parse.h"
#include "../src/universal/assertive.h"

#include <windows.h>

extern "C" char *ExpandPath( const char *path );
void Com_StripExtension( const char *in, char *out );
extern qboolean displayCollMapWarnings;
extern qboolean staticModelCollMaps;
int IntForKey( const entity_t *ent, const char *key );
void ReadReflectionColorCorrection( entity_t *ent );
void ReadReflectionIgnorePortals( entity_t *ent );
void ReadCollisionNodeLimit( entity_t *ent );
void ReadMapBlockSize( entity_t *ent );
void AddReflectionProbe( entity_t *ent );
void SortMaterials( void );
extern "C" void UpdatePrefabColors( epair_t *epairs, int prefabIndex, const char *key );
void OrientationConcatenate( const orientation_t *a, const orientation_t *b, orientation_t *out );
void ScaledOrientationPlaneToWorldPlane( const orientation_t *orient, float scale, const vec4_t plane, vec4_t out );
void ParseBrushSmoothing( const char **data_p, char *value );
void ParsePatchSmoothing( const char **data_p, char *value );
void ParseLayer( const char **data_p, char *value );
void SkipMapHeader( const char **data_p );

__inline void Vec3CrossWithUp( const vec3_t v, vec3_t out ) {
	Vec3Set( out, v[1], -v[0], 0 );
}

struct sourceMap_t {
	const char *name;
	vec3_t origin;
	vec3_t angles;
	float scale;
};
static sourceMap_t s_mapInfo[32768];
static int mapCount;
static FILE *gridFile;
static FILE *g_gridFile;
extern char source[1024];

#define PLANE_HASHES	1024
#define	NORMAL_EPSILON	0.0000001
#define	DIST_EPSILON	0.001

float sampleScale = 1.0f;

plane_t		*planehash[PLANE_HASHES];
plane_t		mapplanes[MAX_MAP_PLANES_COMPILE];
int			nummapplanes;

vec3_t		map_mins, map_maxs;

int			numMapPatches;
int			c_boxbevels;
int			c_edgebevels;
int			c_areaportals;
int			c_detail;
int			c_structural;

bspbrush_t	*buildBrush;

int			entitySourceBrushes;
int			map_entity_num;
entity_t	*mapent;

void FreeBrushInternals( bspbrush_t *brushes );

#define CONTENTS_CLIP_MASK	( CONTENTS_MISSILECLIP | CONTENTS_VEHICLECLIP | CONTENTS_AI_NOSIGHT | CONTENTS_CLIPSHOT | CONTENTS_PLAYERCLIP | CONTENTS_MONSTERCLIP )

enum {
	TEST_EXPAND_NONE,
	TEST_EXPAND_PLAYER,
	TEST_EXPAND_POINT
};

extern int	testExpand;

int		BrushOnPlaneSide( bspbrush_t *brush, const vec3_t normal, float dist, float epsilon );
bspbrush_t	*CopyBrushCollisionSides( bspbrush_t *brush );

void ParsePatch( const char **data_p, bool isTerrain, const orientation_t *orient, float scale, int mapName, int prefabFlags );

static qboolean ParseMapEntity( const char **data_p, const orientation_t *orient, float scale, int mapName, int prefabIndex, int prefabFlags );

static bool IsFirstMapName( int mapIndex );
static qboolean SnapVector( vec3_t normal );
static void RemoveSidesWithoutWindings( void );
static int ParseSmoothing( const char *name );
static void GridFileName( char *filename, const char *extension );
static void CloseGridFile( FILE *file, const char *extension );
static void WriteGridPoint( FILE *file, const unsigned short *point );

static int AddSourceMap( const char *sourceMapName, const vec3_t origin, const vec3_t angles, float scale ) {
#line 70
	assert( sourceMapName );
	assert( origin );
	assert( angles );
	if ( mapCount == 32768 ) return mapCount;
	s_mapInfo[mapCount].name = sourceMapName;
	Vec3Copy( origin, s_mapInfo[mapCount].origin );
	Vec3Copy( angles, s_mapInfo[mapCount].angles );
	s_mapInfo[mapCount].scale = scale;
	mapCount++;
	return mapCount - 1;
}

const char *GetMapName( int mapIndex ) {
	if ( mapIndex < mapCount ) return s_mapInfo[mapIndex].name;
	return "(unknown map; ran out of room for map names)";
}

static bool GetMapFileTime( const char *name, FILETIME *time ) {
	HANDLE file;
	const char *srcPath;
	BOOL result;
	file = CreateFileA( name, FILE_READ_ATTRIBUTES, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL );
	if ( file == INVALID_HANDLE_VALUE ) {
		srcPath = ExpandPath( va( "..\\map_source\\%s", name ) );
		file = CreateFileA( srcPath, FILE_READ_ATTRIBUTES, FILE_SHARE_READ, NULL, OPEN_EXISTING, 0, NULL );
		if ( file == INVALID_HANDLE_VALUE ) return false;
	}
	result = GetFileTime( file, NULL, NULL, time );
	CloseHandle( file );
	return result != 0;
}

void CheckSourceMapTimes( const char *name ) {
	FILETIME fileTime, sourceTime;
	int iterNo;
	if ( !GetMapFileTime( name, &fileTime ) ) return;
	for ( iterNo = 0; iterNo < mapCount; iterNo++ ) {
		if ( !IsFirstMapName( iterNo ) ) continue;
		if ( !GetMapFileTime( s_mapInfo[iterNo].name, &sourceTime ) ) continue;
		if ( CompareFileTime( &fileTime, &sourceTime ) < 0 ) printf( "Newer source map: %s\n", s_mapInfo[iterNo].name );
	}
}

static bool IsFirstMapName( int mapIndex ) {
	int i;
	for ( i = 0; i < mapIndex; i++ ) {
		if ( !strcmp( s_mapInfo[i].name, s_mapInfo[mapIndex].name ) ) return false;
	}
	return true;
}

void GetMapOrientation( int mapIndex, orientation_t *orient, float *scale ) {
	if ( mapIndex < mapCount ) {
		Vec3Copy( s_mapInfo[mapIndex].origin, orient->origin );
		AnglesToAxis( s_mapInfo[mapIndex].angles, orient->axis );
		*scale = s_mapInfo[mapIndex].scale;
	} else {
		Vec3Clear( orient->origin );
		AnglesToAxis( vec3_origin, orient->axis );
		*scale = 1.0f;
	}
}

qboolean PlaneEqual( plane_t *p, vec3_t normal, vec_t dist )
{
	if ( fabs(p->normal[0] - normal[0]) < NORMAL_EPSILON
		&& fabs(p->normal[1] - normal[1]) < NORMAL_EPSILON
		&& fabs(p->normal[2] - normal[2]) < NORMAL_EPSILON
		&& fabs(p->dist - dist) < DIST_EPSILON )
		return qtrue;
	return qfalse;
}

void	AddPlaneToHash (plane_t *p)
{
	int		hash;

	hash = (int)fabs(p->dist) / 8;
	hash &= (PLANE_HASHES-1);

	p->hash_chain = planehash[hash];
	planehash[hash] = p;
}

int CreateNewFloatPlane (vec3_t normal, vec_t dist)
{
	plane_t	*p, temp;

	#line 228
	assert( Vec3IsNormalized( normal ) );

	// create a new plane
	if (nummapplanes+2 > MAX_MAP_PLANES_COMPILE)
		Error ("MAX_MAP_PLANES_COMPILE (%i)", MAX_MAP_PLANES_COMPILE);

	p = &mapplanes[nummapplanes];
	Vec3Copy (normal, p->normal);
	p->dist = dist;

	p->type = (p+1)->type =
		(p->normal[0] == 1.0 || p->normal[0] == -1.0) ? PLANE_X :
	(p->normal[1] == 1.0 || p->normal[1] == -1.0) ? PLANE_Y :
	(p->normal[2] == 1.0 || p->normal[2] == -1.0) ? PLANE_Z : PLANE_NON_AXIAL;

	Vec3Sub (vec3_origin, normal, (p+1)->normal);
	(p+1)->dist = -dist;

	nummapplanes += 2;

	// Always put axial planes facing positive first.
	if (p->type < PLANE_NON_AXIAL)
	{
		if (p->normal[0] < 0 || p->normal[1] < 0 || p->normal[2] < 0)
		{
			// flip order
			temp = *p;
			*p = *(p+1);
			*(p+1) = temp;

			AddPlaneToHash (p);
			AddPlaneToHash (p+1);
			return nummapplanes - 1;
		}
	}

	AddPlaneToHash (p);
	AddPlaneToHash (p+1);
	return nummapplanes - 2;
}

void	SnapPlane( vec3_t normal, vec_t *dist ) {
	SnapVector( normal );

	if ( fabs( *dist - Q_rint( *dist ) ) < DIST_EPSILON ) {
		*dist = Q_rint( *dist );
	}
}

static qboolean SnapVector( vec3_t normal ) {
	int		i;

	for ( i = 0 ; i < 3 ; i++ )
	{
		if ( fabs(normal[i] - 1.0f) < NORMAL_EPSILON )
		{
			Vec3Clear (normal);
			normal[i] = 1;
			return qtrue;
		}
		if ( fabs(normal[i] - -1.0f) < NORMAL_EPSILON )
		{
			Vec3Clear (normal);
			normal[i] = -1;
			return qtrue;
		}
	}
	return qfalse;
}

int		FindFloatPlane( vec3_t normal, vec_t dist ) {
	int		i;
	plane_t	*p;
	int		hash, h;

	SnapPlane( normal, &dist );
	hash = (int)(fabs(dist) / 8);
	hash &= (PLANE_HASHES-1);

	// search the border bins as well
	for ( i = -1 ; i <= 1 ; i++ ) {
		h = (hash+i)&(PLANE_HASHES-1);
		for ( p = planehash[h] ; p ; p = p->hash_chain ) {
			if ( PlaneEqual( p, normal, dist ) ) {
				return p - mapplanes;
			}
		}
	}

	return CreateNewFloatPlane( normal, dist );
}

int MapPlaneFromPoints( vec3_t p0, vec3_t p1, vec3_t p2 ) {
	vec3_t	t1, t2, normal;
	vec_t	dist;

	Vec3Sub( p0, p1, t1 );
	Vec3Sub( p2, p1, t2 );
	Vec3Cross( t1, t2, normal );
	Vec3Normalize( normal );

	dist = Vec3Dot( p0, normal );

	return FindFloatPlane( normal, dist );
}

void SetBrushContents( bspbrush_t *b ) {
	int			contents, sideContents;
	unsigned int	i;
	side_t		*s;
	int			allContents;
	qboolean	mixed;
	int			allFlags;

	s = &b->sides[0];
	contents = s->contents;
	b->contentShader = s->shaderInfo;
	mixed = qfalse;

	allFlags = s->surfaceFlags;
	allContents = s->contents;

	for ( i = 1 ; i < b->sideCount ; i++, s++ ) {
		s = &b->sides[i];

		if ( !s->shaderInfo ) {
			continue;
		}

		sideContents = s->contents;
		if ( sideContents != contents ) {
			mixed = qtrue;
		}

		allFlags |= s->surfaceFlags;
		allContents |= s->contents;
	}

	if ( mixed ) {
		qprintf( "Map %s, Entity %i, Brush %i: mixed face contents\n", GetMapName( b->mapInfoIndex ), b->entitynum, b->brushnum );
	}

	if ( ( contents & CONTENTS_DETAIL ) && ( contents & CONTENTS_STRUCTURAL ) ) {
		_printf( "Entity %i, Brush %i: mixed CONTENTS_DETAIL and CONTENTS_STRUCTURAL\n", num_entities - 1, entitySourceBrushes );
		contents &= ~CONTENTS_DETAIL;
	}

	// the fulldetail flag will cause detail brushes to be
	// treated like normal brushes
	if ( fulldetail ) {
		contents &= ~CONTENTS_DETAIL;
	}

	// all translucent brushes that aren't specirically made structural will
	// be detail
	if ( ( contents & CONTENTS_TRANSLUCENT ) && !( contents & CONTENTS_STRUCTURAL ) ) {
		contents |= CONTENTS_DETAIL;
	}

	if ( allContents & CONTENTS_ORIGIN ) {
		contents |= CONTENTS_ORIGIN;
	}

	if ( contents & CONTENTS_DETAIL ) {
		c_detail++;
		b->detail = qtrue;
	} else {
		c_structural++;
		b->detail = qfalse;
	}

	b->portal = ( allFlags & SURF_PORTAL ) != 0;

	b->isOpaque = ( contents & CONTENTS_TRANSLUCENT ) == 0;

	b->noBspOutput = qfalse;
	if ( contents & CONTENTS_NONCOLLIDING ) {
		b->noBspOutput = qtrue;
	} else if ( !b->isOpaque ) {
		const int ignoredFlags = SURF_NODAMAGE | SURF_NOIMPACT | SURF_NOMARKS | SURF_NOLIGHTMAP | SURF_NOSTEPS;
		if ( ( allFlags & ~ignoredFlags ) == ( SURF_PORTAL | SURF_NONSOLID | SURF_NODRAW ) ) {
			b->noBspOutput = qtrue;

		}
	}

	b->contents = contents;
}

static MaterialRaw *BevelShaderForNormal( const vec3_t normal ) {
	int				i;
	float			dot, bestDot;
	MaterialRaw	*shader;

	shader = NULL;
	bestDot = 0;
	for ( i = 0 ; i < buildBrush->sideCount ; i++ ) {
		if ( !buildBrush->sides[i].shaderInfo ) {
			continue;
		}
		dot = Vec3Dot( mapplanes[buildBrush->sides[i].planenum].normal, normal );
		if ( bestDot < dot ) {
			bestDot = dot;
			shader = buildBrush->sides[i].shaderInfo;
		}
	}
	return shader;
}

static void AddEdgeBevels( void ) {
	int			i, edgeIndex[2];
	int			planeIndex;
	float		slantDistance;
	winding_t	*w;
	side_t		*side;
	side_t		*h;
	vec3_t		edgeUnitVec, edgeNormal;
	int			slantPlaneNum;
	unsigned int existingIndex;

	// test the non-axial plane edges
	for ( i = 6 ; i < buildBrush->sideCount ; i++ ) {
		side = &buildBrush->sides[i];
		w = side->winding;
		if ( !w ) {
			continue;
		}
		for ( edgeIndex[0] = w->ptCount - 1, edgeIndex[1] = 0;
			edgeIndex[1] < w->ptCount; edgeIndex[0] = edgeIndex[1]++ ) {
			Vec3Sub( w->pts[edgeIndex[1]], w->pts[edgeIndex[0]], edgeUnitVec );
			if ( Vec3Normalize( edgeUnitVec ) < 0.5f ) {
				continue;
			}
			if ( SnapVector( edgeUnitVec ) ) {
				continue;	// axial
			}
			if ( edgeUnitVec[2] > 0.866f || edgeUnitVec[2] < -0.866f ) {
				continue;
			}

			// try the two possible slanted planes through this edge
			Vec3CrossWithUp( edgeUnitVec, edgeNormal );
			Vec3Normalize( edgeNormal );
			for ( planeIndex = 0 ; planeIndex < 2 ; planeIndex++ ) {
				Vec3Negate( edgeNormal, edgeNormal );
				slantDistance = Vec3Dot( w->pts[edgeIndex[0]], edgeNormal );
				SnapPlane( edgeNormal, &slantDistance );

				// if all the points on all the sides are
				// behind this plane, it is a proper edge bevel
				if ( BrushOnPlaneSide( buildBrush, edgeNormal, slantDistance, 0.5f ) != SIDE_BACK ) {
					continue;
				}

				// add this plane
				if ( buildBrush->sideCount == MAX_BUILD_SIDES ) {
					Error( "MAX_BUILD_SIDES" );
				}
				slantPlaneNum = FindFloatPlane( edgeNormal, slantDistance );
				for ( existingIndex = 0; existingIndex < (unsigned int)buildBrush->sideCount; existingIndex++ ) {
					if ( buildBrush->sides[existingIndex].planenum == slantPlaneNum ) {
						break;
					}
				}
				if ( existingIndex < (unsigned int)buildBrush->sideCount ) {
					continue;
				}
				h = &buildBrush->sides[buildBrush->sideCount];
				buildBrush->sideCount++;
				memset( h, 0, sizeof( *h ) );
				h->planenum = slantPlaneNum;
				h->contents = buildBrush->sides[0].contents;
				h->bevel = qtrue;
				h->shaderInfo = BevelShaderForNormal( edgeNormal );
				c_edgebevels++;
			}
		}
	}
}

void AddBrushBevels( void ) {
	side_t	*s;
	int		i, order;
	side_t	sidetemp;
	int		dir, axis;
	vec3_t	normal;
	float	dist;

	//
	// add the axial planes
	//
	order = 0;
	for ( axis = 0 ; axis < 3 ; axis++ ) {
		for ( dir = -1 ; dir <= 1 ; dir += 2, order++ ) {
			// see if the plane is allready present
			for ( i = 0, s = buildBrush->sides ; i < buildBrush->sideCount ; i++, s++ ) {
				if ( mapplanes[s->planenum].normal[axis] == dir ) {
					break;
				}
			}

			if ( i == buildBrush->sideCount ) {
				// add a new side
				if ( buildBrush->sideCount == MAX_BUILD_SIDES ) {
					Error( "MAX_BUILD_SIDES" );
				}
				memset( s, 0, sizeof( *s ) );
				Vec3Clear( normal );
				normal[axis] = dir;
				if ( dir == 1 ) {
					dist = buildBrush->maxs[axis];
				} else {
					dist = -buildBrush->mins[axis];
				}
				buildBrush->sideCount++;
				s->planenum = FindFloatPlane( normal, dist );
				s->contents = buildBrush->sides[0].contents;
				s->bevel = qtrue;
				s->shaderInfo = BevelShaderForNormal( normal );
				c_boxbevels++;
			}

			// if the plane is not in it canonical order, swap it
			if ( i != order ) {
				sidetemp = buildBrush->sides[order];
				buildBrush->sides[order] = buildBrush->sides[i];
				buildBrush->sides[i] = sidetemp;
			}
		}
	}

	//
	// add the edge bevels
	//
	AddEdgeBevels();
}

int ParseBrushSmoothingGroup( const char **data_p ) {
	char name[1024];
	ParseBrushSmoothing( data_p, name );
	return ParseSmoothing( name );
}

static bspbrush_t *FinishBrush( int mapInfoIndex ) {
	bspbrush_t *b;
	unsigned int i;
	if ( !CreateBrushWindings( buildBrush ) ) {
		FreeBrushInternals( buildBrush );
		return NULL;
	}
	if ( buildBrush->contents & CONTENTS_CLIP_MASK ) {
		buildBrush->detail = qtrue;
		c_detail++;
	}
	if ( buildBrush->contentShader->info.toolFlags & TOOL_ORIGIN ) {
		char string[32];
		vec3_t origin;
		if ( buildBrush->entitynum == 0 ) {
			Error( "Map %s, Entity %i, Brush %i: origin brushes not allowed in world\n",
				GetMapName( mapInfoIndex ), buildBrush->entitynum, buildBrush->brushnum );
			return NULL;
		}
		Vec3Avg( buildBrush->mins, buildBrush->maxs, origin );
		origin[0] = floor( (float)(origin[0] + 0.5) );
		origin[1] = floor( (float)(origin[1] + 0.5) );
		origin[2] = floor( (float)(origin[2] + 0.5) );
		sprintf( string, "%.0f %.0f %.0f", origin[0], origin[1], origin[2] );
		SetKeyValue( &entities[num_entities - 1], "origin", string );
		Vec3Copy( origin, entities[num_entities - 1].origin );
		FreeBrushInternals( buildBrush );
		return NULL;
	}
	RemoveSidesWithoutWindings();
	AddBrushBevels();
	b = CopyBrush( buildBrush );
	for ( i = 0; i < buildBrush->sideCount; i++ ) {
		if ( buildBrush->sides[i].winding ) {
			FreeWinding( buildBrush->sides[i].winding );
			buildBrush->sides[i].winding = NULL;
		}
		if ( buildBrush->sides[i].adjacencyWinding ) {
			FreeAdjacencyWinding( buildBrush->sides[i].adjacencyWinding );
			buildBrush->sides[i].adjacencyWinding = NULL;
		}
	}
#line 744
	assertMsg( b->entitynum == map_entity_num - 1, "%i, %i", b->entitynum, map_entity_num - 1 );
	assertMsg( b->brushnum == entitySourceBrushes, "%i, %i", b->brushnum, entitySourceBrushes );
	assertMsg( b->mapInfoIndex == mapInfoIndex, "%i, %i", b->mapInfoIndex, mapInfoIndex );
	b->original = b;
	b->next = mapent->brushes;
	mapent->brushes = b;
	return b;
}

static MaterialRaw *ParseSideMaterial( const char **data_p, int mapName, const vec4_t plane,
	const orientation_t *orient, float orientScale, float texScale, float vecs[2][4] ) {
	const char		*token;
	MaterialRaw	*mtlRaw;
	float			scale[2];
	float			shift[2];
	float			rotate;
	float			skew;
	float			mappingVecs[2][4];

	Com_SetSpaceDelimited( qtrue );
	token = Com_ParseOnLine( data_p );
	Com_SetSpaceDelimited( qfalse );
	mtlRaw = LoadMaterial( token, 4 )->material;
	bool grayLightmap = !strcmp( token, "lightmap_gray" );

	scale[0] = Com_ParseFloatOnLine( data_p );
	scale[1] = Com_ParseFloatOnLine( data_p );
	shift[0] = Com_ParseFloatOnLine( data_p );
	shift[1] = Com_ParseFloatOnLine( data_p );
	rotate = Com_ParseFloatOnLine( data_p );
	skew = Com_ParseFloatOnLine( data_p );

	if ( scale[0] == 0 || scale[1] == 0 ) {
		Error( "Map %s, Entity %i, Brush %i:  Material with 0 texture scale.\nOpen and re-save '%s' from Radiant to fix this.",
			GetMapName( mapName ), map_entity_num - 1, entitySourceBrushes, GetMapName( mapName ) );
	}

	if ( grayLightmap ) {
		shift[0] = 0;
		shift[1] = 0;
		rotate -= (float)(floor( (rotate + 45.0) / 90.0 ) * 90.0);
		scale[0] = I_fabs( scale[0] );
		scale[1] = I_fabs( scale[1] );
	}
	QuakeTextureVecs( plane, scale, shift, rotate, skew, mappingVecs );

	mappingVecs[0][3] = -mappingVecs[0][3];
	ScaledOrientationPlaneToWorldPlane( orient, orientScale, mappingVecs[0], vecs[0] );
	vecs[0][3] = -vecs[0][3];
	Vec4Scale( vecs[0], texScale / orientScale, vecs[0] );

	mappingVecs[1][3] = -mappingVecs[1][3];
	ScaledOrientationPlaneToWorldPlane( orient, orientScale, mappingVecs[1], vecs[1] );
	vecs[1][3] = -vecs[1][3];
	Vec4Scale( vecs[1], texScale / orientScale, vecs[1] );

	return mtlRaw;
}

static const char *smoothingNames[] = {
	"smoothing_hard", "smoothing_smooth", "smoothing_smooth_other"
};

static int ParseSmoothing( const char *name ) {
	int i;
	for ( i = 0; i != 3; i++ ) {
		if ( !stricmp( name, smoothingNames[i] ) ) return i;
	}
	Error( "ParseSmoothing(): Unknown smoothing name '%s'", name );
	return 0;
}

int ParsePatchSmoothingGroup( const char **data_p ) {
	char name[1024];
	ParsePatchSmoothing( data_p, name );
	return ParseSmoothing( name );
}

static void RemoveSidesWithoutWindings( void ) {
	int		i, j;

	j = 0;
	for ( i = 0 ; i < buildBrush->sideCount ; i++ ) {
		if ( !buildBrush->sides[i].winding ) {
			continue;
		}
		if ( j != i ) {
			buildBrush->sides[j] = buildBrush->sides[i];
		}
		j++;
	}
	buildBrush->sideCount = j;
}

static void ParseRawBrush( const char **data_p, const orientation_t *orient, float brushScale, int mapName ) {
	side_t		*side;
	vec3_t		planepts[3];
	vec4_t		plane;
	vec4_t		worldPlane;
	int			contents;
	int			toolFlags;
	const char	*token;
	int			planenum;

#line 870
	assert( brushScale * brushScale > EQUAL_EPSILON * EQUAL_EPSILON );

	buildBrush->sideCount = 0;
	buildBrush->detail = qfalse;

	char layerIndex[1024];
	ParseLayer( data_p, layerIndex );
	contents = ParseContentsFlags( data_p );
	toolFlags = ParseToolFlags( data_p );

	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !token[0] ) {
			break;
		}
		if ( !strcmp( token, "}" ) ) {
			break;
		}
		Com_UngetToken();

		if ( buildBrush->sideCount == MAX_BUILD_SIDES ) {
			Error( "MAX_BUILD_SIDES (%i) -- brush too complex", buildBrush->sideCount );
		}

		// read the three point plane definition
		Com_Parse1DMatrix( data_p, 3, planepts[0] );
		Com_Parse1DMatrix( data_p, 3, planepts[1] );
		Com_Parse1DMatrix( data_p, 3, planepts[2] );

		if ( !PlaneFromPoints( plane, planepts[0], planepts[1], planepts[2] ) ) {
			Com_SkipRestOfLine( data_p );
			continue;
		}
		side = &buildBrush->sides[ buildBrush->sideCount ];
		memset( side, 0, sizeof( *side ) );
		buildBrush->sideCount++;

		ScaledOrientationPlaneToWorldPlane( orient, brushScale, plane, worldPlane );
		planenum = FindFloatPlane( worldPlane, worldPlane[3] );
		side->planenum = planenum;

		side->shaderInfo = ParseSideMaterial( data_p, mapName, plane, orient, brushScale, 1.0f, side->vecs );
		side->lightmapInfo = ParseSideMaterial( data_p, mapName, plane, orient, brushScale, sampleScale, side->lightmapVecs );

		side->cullgroup = ParseBrushSmoothingGroup( data_p );
		side->contents = side->shaderInfo->info.contents;
		if ( contents & CONTENTS_DETAIL ) {
			side->contents |= CONTENTS_DETAIL;
		}
		if ( contents & CONTENTS_NONCOLLIDING ) {
			side->contents |= CONTENTS_NONCOLLIDING;
		}
		if ( contents & ( CONTENTS_CLIPSHOT | CONTENTS_MISSILECLIP ) ) {
			side->contents &= ~( CONTENTS_DETAIL | CONTENTS_SOLID );
		}
		if ( contents & CONTENTS_CLIPSHOT ) {
			side->contents |= CONTENTS_CLIPSHOT;
		}
		if ( contents & CONTENTS_MISSILECLIP ) {
			side->contents |= CONTENTS_MISSILECLIP;
		}
		side->surfaceFlags = side->shaderInfo->info.surfaceFlags;
		side->toolFlags = side->shaderInfo->info.toolFlags;
		side->toolFlags |= toolFlags;
	}
}

qboolean RemoveDuplicateBrushPlanes( bspbrush_t * b ) {
	unsigned int	i, j, k;
	side_t		*sides;

	sides = b->sides;

	for ( i = 1 ; i < b->sideCount ; i++ ) {

		// check for a degenerate plane
		if ( sides[i].planenum == -1) {
			_printf ("Map %s, Entity %i, Brush %i: degenerate plane\n"
				, GetMapName( b->mapInfoIndex ), b->entitynum, b->brushnum);
			// remove it
			for ( k = i + 1 ; k < b->sideCount ; k++ ) {
				sides[k-1] = sides[k];
			}
			b->sideCount--;
			i--;
			continue;
		}

		// check for duplication and mirroring
		for ( j = 0 ; j < i ; j++ ) {
			if ( sides[i].planenum == sides[j].planenum ) {
				// remove the second duplicate
				for ( k = i + 1 ; k < b->sideCount ; k++ ) {
					sides[k-1] = sides[k];
				}
				b->sideCount--;
				i--;
				break;
			}

			if ( sides[i].planenum == (sides[j].planenum ^ 1) ) {
				// mirror plane, brush is invalid
				_printf ("Map %s, Entity %i, Brush %i: mirrored plane\n"
					, GetMapName( b->mapInfoIndex ), b->entitynum, b->brushnum);
				return qfalse;
			}
		}
	}
	return qtrue;
}

void OpenGridFiles( void ) {
	char filename[256];
	GridFileName( filename, ".grid_auto" );
	gridFile = fopen( filename, "wb" );
	GridFileName( filename, ".grid_not" );
	g_gridFile = fopen( filename, "wb" );
}

static void GridFileName( char *filename, const char *extension ) {
	strcpy( filename, source );
	Com_StripExtension( filename, filename );
	strcat( filename, extension );
}

void CloseGridFiles( void ) {
	CloseGridFile( gridFile, ".grid_auto" );
	CloseGridFile( g_gridFile, ".grid_not" );
}

static void CloseGridFile( FILE *file, const char *extension ) {
	char fname[256];
	long size;
	if ( !file ) return;
	size = ftell( file );
	fclose( file );
	file = NULL;
	if ( !size ) {
		GridFileName( fname, extension );
		remove( fname );
	}
}

void MoveBrushesToWorld( entity_t *ent, int cullGroup ) {
	bspbrush_t	*b, *next;
	parseMesh_t	*pm;

	for ( b = ent->brushes ; b ; b = next ) {
		next = b->next;
		b->cullgroup = cullGroup;
		b->next = entities[0].brushes;
		entities[0].brushes = b;
	}
	ent->brushes = NULL;

	if ( ent->patches ) {
		for ( pm = ent->patches ; pm->next ; pm = pm->next ) {
			pm->lightmapPlaneNum = cullGroup;
		}
		pm->lightmapPlaneNum = cullGroup;
		pm->next = entities[0].patches;
		entities[0].patches = ent->patches;
		ent->patches = NULL;
	}
}

static bool ProcessLightGridBrush( bspbrush_t *brush ) {
	bool haveVolumeFlag = false;
	bool isSkyFlag = false;
	unsigned int iIndex;
	side_t *side;
	const char *matName;
	FILE *file;
	unsigned short mins[3], maxs[3], coordList[3];
	vec3_t cellCoords;

	for ( iIndex = 0; iIndex < brush->sideCount; iIndex++ ) {
		side = &brush->sides[iIndex];
		if ( side->bevel ) continue;
		matName = Material_GetName( side->shaderInfo );
		if ( !strcmp( matName, "lightgrid_volume" ) ) haveVolumeFlag = true;
		else if ( !strcmp( matName, "lightgrid_sky" ) ) isSkyFlag = true;
		else return false;
	}
	if ( !CreateBrushWindings( brush ) ) {
		FreeBrushInternals( brush );
		return true;
	}
	if ( haveVolumeFlag && isSkyFlag ) {
		printf( "Map %s, Entity %i, Brush %i: mixed lightgrid materials", GetMapName( brush->mapInfoIndex ), brush->entitynum, brush->brushnum );
		FreeBrushInternals( brush );
		return true;
	}
	file = haveVolumeFlag ? gridFile : g_gridFile;
	mins[0] = (unsigned short)ceil( (float)((brush->mins[0] - -131072.0) * (1.0 / 32.0)) );
	mins[1] = (unsigned short)ceil( (float)((brush->mins[1] - -131072.0) * (1.0 / 32.0)) );
	mins[2] = (unsigned short)ceil( (float)((brush->mins[2] - -131072.0) * (1.0 / 64.0)) );
	maxs[0] = (unsigned short)floor( (float)((brush->maxs[0] - -131072.0) * (1.0 / 32.0)) );
	maxs[1] = (unsigned short)floor( (float)((brush->maxs[1] - -131072.0) * (1.0 / 32.0)) );
	maxs[2] = (unsigned short)floor( (float)((brush->maxs[2] - -131072.0) * (1.0 / 64.0)) );
	for ( coordList[2] = mins[2]; coordList[2] <= maxs[2]; coordList[2]++ ) {
		cellCoords[2] = (coordList[2] << 6) - 131072;
		for ( coordList[1] = mins[1]; coordList[1] <= maxs[1]; coordList[1]++ ) {
			cellCoords[1] = (coordList[1] << 5) - 131072;
			for ( coordList[0] = mins[0]; coordList[0] <= maxs[0]; coordList[0]++ ) {
				cellCoords[0] = (coordList[0] << 5) - 131072;
				if ( BrushContainsPoint( brush, cellCoords ) ) WriteGridPoint( file, coordList );
			}
		}
	}
	FreeBrushInternals( brush );
	return true;
}

static void ParseBrush( const char **data_p, const orientation_t *orient, float scale, int mapName, int prefabFlags ) {
	ParseRawBrush( data_p, orient, scale, mapName );

	buildBrush->portalareas[0] = -1;
	buildBrush->portalareas[1] = -1;
	buildBrush->entitynum = map_entity_num - 1;
	buildBrush->brushnum = entitySourceBrushes;
	buildBrush->mapInfoIndex = mapName;

	if ( !RemoveDuplicateBrushPlanes( buildBrush ) ) {
		return;
	}

	if ( ProcessLightGridBrush( buildBrush ) ) return;

	SetBrushContents( buildBrush );

	// allow detail brushes to be removed
	if ( nodetail && ( buildBrush->contents & CONTENTS_DETAIL ) ) {
		return;
	}

	// allow water brushes to be removed
	if ( nowater && ( buildBrush->contents & CONTENTS_WATER ) ) {
		return;
	}

	if ( prefabFlags & 1 ) {
		int clipTotal = 0;
		unsigned int sideIndex;
		const char *name;
		for ( sideIndex = 0; sideIndex < buildBrush->sideCount; sideIndex++ ) {
			name = Material_GetName( buildBrush->sides[sideIndex].shaderInfo );
			if ( !strncmp( name, "clip", 4 ) ) clipTotal++;
		}
		if ( clipTotal ) return;
	}
	FinishBrush( mapName );
}

void ExtractPhysicsBrushes( entity_t *mapent ) {
	bspbrush_t **prev;
	bspbrush_t *brush, *next;
#line 1216
	assert( mapent );
	assert( mapent->physicsBrushes == 0 );
	prev = &mapent->brushes;
	for ( brush = mapent->brushes; brush; brush = next ) {
		next = brush->next;
		if ( brush->contentShader->info.toolFlags & 0x400 ) {
			*prev = next;
			brush->next = mapent->physicsBrushes;
			mapent->physicsBrushes = brush;
		} else {
			prev = &brush->next;
		}
	}
}

void SetEntityOriginToBounds( entity_t *ent ) {
	bspbrush_t *b;
	parseMesh_t *patchPtr;
	int i, num;
	vec3_t mins, maxs, origin;
	char string[32];
#line 1251
	assert( ent );
	ClearBounds( mins, maxs );
	for ( b = ent->brushes; b; b = b->next ) {
		if ( !b->sideCount ) continue;
		AddPointToBounds( b->mins, mins, maxs );
		AddPointToBounds( b->maxs, mins, maxs );
	}
	for ( patchPtr = ent->patches; patchPtr; patchPtr = patchPtr->next ) {
		num = patchPtr->mesh.width * patchPtr->mesh.height;
		for ( i = 0; i < num; i++ ) AddPointToBounds( patchPtr->mesh.verts[i].xyz, mins, maxs );
	}
	Vec3Avg( mins, maxs, origin );
	origin[0] = floor( (float)(origin[0] + 0.5) );
	origin[1] = floor( (float)(origin[1] + 0.5) );
	origin[2] = floor( (float)(origin[2] + 0.5) );
	sprintf( string, "%.0f %.0f %.0f", origin[0], origin[1], origin[2] );
	SetKeyValue( ent, "origin", string );
	Vec3Copy( origin, ent->origin );
}

void AdjustBrushesForOrigin( entity_t *ent ) {
	bspbrush_t	*b;
	int			idx;
	int			i;
	side_t		*s;
	vec_t		newdist;
	parseMesh_t	*p;

#line 1299
	assert( ent );
	assert( ent->brushes || ent->patches );

	for ( b = ent->brushes ; b ; b = b->next ) {
		for ( idx = 0 ; idx < b->sideCount ; idx++ ) {
			s = &b->sides[idx];
			newdist = mapplanes[s->planenum].dist - Vec3Dot( mapplanes[s->planenum].normal, ent->origin );
			s->planenum = FindFloatPlane( mapplanes[s->planenum].normal, newdist );
			if ( s->winding ) {
				FreeWinding( s->winding );
				s->winding = NULL;
			}
			s->vecs[0][3] += Vec3Dot( ent->origin, s->vecs[0] );
			s->vecs[1][3] += Vec3Dot( ent->origin, s->vecs[1] );
			s->lightmapVecs[0][3] += Vec3Dot( ent->origin, s->lightmapVecs[0] );
			s->lightmapVecs[1][3] += Vec3Dot( ent->origin, s->lightmapVecs[1] );
		}
		CreateBrushWindings( b );
	}

	for ( p = ent->patches ; p ; p = p->next ) {
		for ( i = 0 ; i < p->mesh.width * p->mesh.height ; i++ ) {
			Vec3Sub( p->mesh.verts[i].xyz, ent->origin, p->mesh.verts[i].xyz );
		}
	}
}

void SkipMapEntityProperties( const char **data_p, bool ignore ) {
	const char *token;
	char key[1024];
	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !*data_p ) break;
		if ( token[0] == '{' ) break;
		if ( !token ) break;
		strcpy( key, token );
		token = Com_ParseOnLine( data_p );
		if ( ignore ) continue;
	}
	Com_UngetToken();
}

static void ParseMapFile( const char *filename, const char *sourceMapName, char *buffer, const orientation_t *orient, float scale, int prefabIndex, int prefabFlags ) {
	vec3_t v0;
	AxisToAngles( orient->axis, v0 );
	int sourceMapIndex = AddSourceMap( sourceMapName, orient->origin, v0, scale );
	const char	*data;
	const char	*token;
	int			oldEntNum;

	data = (const char *)buffer;
	token = Com_Parse( &data );
	if ( strcmp( token, "iwmap" ) ) {
		Error( "'%s' is missing 'iwmap' version specification\n", filename );
	}
	token = Com_Parse( &data );
	if ( atoi( token ) != 4 ) {
		Error( "'%s' is version '%s'; should be version '%i'\n", filename, token, 4 );
	}

	SkipMapHeader( &data );
	oldEntNum = map_entity_num;
	map_entity_num = 0;
	while ( ParseMapEntity( &data, orient, scale, sourceMapIndex, prefabIndex, prefabFlags ) ) {
	}
	map_entity_num = oldEntNum;
}

static void LoadPrefab( const char *prefabName, const orientation_t *or, float scale, int prefabIndex, int prefabFlags ) {
	char	filename[1024];
	void	*m;
	int length;

#line 1400
	assert( prefabName );
	assert( or );

	strcpy( filename, ExpandPath( va( "map_source\\%s", prefabName ) ) );
	length = LoadFile( filename, &m );
	if ( length < 0 ) {
		printf( "ERROR: Prefab '%s' not found\n", prefabName );
		return;
	}
	ParseMapFile( filename, strdup( prefabName ), (char *)m, or, scale, prefabIndex, prefabFlags );
	free( m );
}

static qboolean ParseMapEntity( const char **data_p, const orientation_t *orient, float scale, int mapName, int prefabIndex, int prefabFlags ) {
	epair_t			*e;
	const char		*token;
	const char		*classname;
	const char		*prefabExploderStr;
	const char		*modelName;
	const char		*targetname;
	const char		*target;
	entity_t		*entSaved;
	orientation_t	cur;
	orientation_t	offset;
	float factor;
	vec3_t			angles;

	token = Com_Parse( data_p );
	if ( !token[0] ) {
		return qfalse;
	}

	if ( strcmp( token, "{" ) ) {
		Error( "ParseEntity: { not found, found %s on line %d - last entity was at: <%4.2f, %4.2f, %4.2f>...",
			token, Com_GetCurrentParseLine(), entities[num_entities].origin[0], entities[num_entities].origin[1], entities[num_entities].origin[2] );
	}

	if ( num_entities == MAX_MAP_ENTITIES ) {
		Error( "num_entities == MAX_MAP_ENTITIES" );
	}

	entitySourceBrushes = 0;
	mapent = &entities[num_entities];
	memset( mapent, 0, sizeof( *mapent ) );
	mapent->entitynum = map_entity_num;
	mapent->mapFileIndex = mapName;
	map_entity_num++;
	num_entities++;

	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !token[0] ) {
			Error( "ParseEntity: EOF without closing brace" );
		}
		if ( !strcmp( token, "}" ) ) {
			break;
		}

		if ( !strcmp( token, "{" ) ) {
			token = Com_Parse( data_p );
			if ( !token[0] ) {
				break;
			}

			if ( !strcmp( token, "curve" ) ) {
				numMapPatches++;
				ParsePatch( data_p, false, orient, scale, mapName, prefabFlags );
			} else if ( !strcmp( token, "mesh" ) ) {
				numMapPatches++;
				ParsePatch( data_p, true, orient, scale, mapName, prefabFlags );
			} else if ( !strcmp( token, "physics_cylinder" ) ) {
				Error( "cannot have physics cylinders in a level map" );
			} else if ( !strcmp( token, "physics_box" ) ) {
				Error( "cannot have physics boxes in a level map" );
			} else {
				Com_UngetToken();
				ParseBrush( data_p, orient, scale, mapName, prefabFlags );
			}
			entitySourceBrushes++;
		} else {
			e = ParseEpair( (char *)token, data_p );
			e->next = mapent->epairs;
			mapent->epairs = e;
		}
	}

	classname = ValueForKey( mapent, "classname" );
	if ( !strcmp( classname, "func_cullgroup" ) ) {
		SetKeyValue( mapent, "classname", "func_group" );
		classname = ValueForKey( mapent, "classname" );
	}
	if ( strcmp( classname, "func_group" ) ) {
		if ( mapent->origin[0] || mapent->origin[1] || mapent->origin[2] ) {
			if ( !mapent->brushes && !mapent->patches ) {
				Error( "Map %s, Entity %i, Brush 0, Origin %f %f %f: Model is an origin brush only",
					GetMapName( mapName ), map_entity_num - 1, mapent->origin[0], mapent->origin[1], mapent->origin[2] );
			} else AdjustBrushesForOrigin( mapent );
		} else if ( strcmp( classname, "worldspawn" ) && (mapent->brushes || mapent->patches) ) {
#line 1528
			assert( num_entities != 1 );
			SetEntityOriginToBounds( mapent );
			AdjustBrushesForOrigin( mapent );
		}
	}

	if ( !mapent->brushes && !mapent->patches && !mapent->terrainSurfaces ) {
#line 1538
		assert( EPairList_HasKey( mapent->epairs, "origin" ) || !strcmp( classname, "worldspawn" ) || !strcmp( classname, "func_group" ) );
		GetVectorForKey( mapent, "origin", cur.origin );
		GetVectorForKey( mapent, "angles", angles );
		AnglesToAxis( angles, cur.axis );
		OrientationConcatenate( &cur, orient, &offset );
		AxisToAngles( offset.axis, angles );
		Vec3Copy( offset.origin, mapent->origin );
		factor = scale;
		SetKeyValue( mapent, "origin", va( "%g %g %g", mapent->origin[0], mapent->origin[1], mapent->origin[2] ) );
		if ( !Vec3Compare( angles, vec3_origin ) || ValueForKey( mapent, "angles" )[0] ) {
			SetKeyValue( mapent, "angles", va( "%g %g %g", angles[0], angles[1], angles[2] ) );
		}
	} else {
		offset = *orient;
		factor = scale;
	}

	if ( !strcmp( classname, "group_info" ) ) {
		num_entities--;
		return qtrue;
	}

	if ( !stricmp( classname, "worldspawn" ) ) {
		ReadReflectionColorCorrection( mapent );
		ReadReflectionIgnorePortals( mapent );
		ReadCollisionNodeLimit( mapent );
		ReadMapBlockSize( mapent );
	}

	if ( !strcmp( classname, "func_group" ) || ( !strcmp( classname, "worldspawn" ) && num_entities > 1 ) ) {
		MoveBrushesToWorld( mapent, -1 );
		num_entities--;
		return qtrue;
	}

	if ( !strcmp( classname, "reflection_probe" ) ) {
		AddReflectionProbe( mapent );
		num_entities--;
		return qtrue;
	}

	if ( !strcmp( classname, "misc_prefab" ) ) {
		modelName = ValueForKey( mapent, "model" );
		if ( !modelName[0] ) {
			Error( "misc_prefab at (%g %g %g) has no model", mapent->origin[0], mapent->origin[1], mapent->origin[2] );
		}
		num_entities--;
		if ( IntForKey( mapent, "spawnflags" ) & 1 ) prefabFlags |= 1;
		entSaved = mapent;
		LoadPrefab( modelName, &offset, factor, num_entities, prefabFlags );
		mapent = entSaved;
	}

	if ( prefabIndex != -1 ) {
		targetname = ValueForKey( mapent, "targetname" );
		if ( !strncmp( targetname, "auto", 4 ) ) {
			targetname = va( "pf%i_%s", prefabIndex, targetname );
			SetKeyValue( mapent, "targetname", targetname );
		}
		target = ValueForKey( mapent, "target" );
		if ( !strncmp( target, "auto", 4 ) ) {
			target = va( "pf%i_%s", prefabIndex, target );
			SetKeyValue( mapent, "target", target );
		}
		target = ValueForKey( mapent, "target" );
		if ( !strncmp( target, "auto", 4 ) ) {
			target = va( "pf%i_%s", prefabIndex, target );
			SetKeyValue( mapent, "target", target );
		}
		prefabExploderStr = ValueForKey( mapent, "script_exploder" );
		if ( prefabExploderStr[0] ) {
			prefabExploderStr = va( "%i%s", prefabIndex, prefabExploderStr );
			SetKeyValue( mapent, "script_exploder", prefabExploderStr );
		}
	}

	UpdatePrefabColors( mapent->epairs, prefabIndex, "script_color_allies" );
	UpdatePrefabColors( mapent->epairs, prefabIndex, "script_color_axis" );
	ExtractPhysicsBrushes( mapent );

	return qtrue;
}

static qboolean ParseCollMapEntity( int mapName, const char **data_p, const vec3_t origin, const vec3_t angles, float scale ) {
	epair_t			*e;
	const char		*token;
	orientation_t	orient;

	token = Com_Parse( data_p );
	if ( !token[0] ) {
		return qfalse;
	}

	if ( strcmp( token, "{" ) ) {
		Error( "ParseCollMapEntity: { not found, found %s on line %d", token, Com_GetCurrentParseLine() );
	}

	if ( num_entities == MAX_MAP_ENTITIES ) {
		Error( "num_entities == MAX_MAP_ENTITIES" );
	}

	entitySourceBrushes = 0;
	mapent = &entities[num_entities];
	memset( mapent, 0, sizeof( *mapent ) );

	AnglesToAxis( angles, orient.axis );
	Vec3Copy( origin, orient.origin );

	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !token[0] ) {
			Error( "ParseEntity: EOF without closing brace" );
		}
		if ( !strcmp( token, "}" ) ) {
			break;
		}

		if ( !strcmp( token, "{" ) ) {
			token = Com_Parse( data_p );
			if ( !token[0] ) {
				break;
			}

			if ( !strcmp( token, "curve" ) ) {
				numMapPatches++;
				Error( "cannot have curves in collision maps" );
			} else if ( !strcmp( token, "mesh" ) ) {
				numMapPatches++;
				Error( "cannot have patch terrain in collision maps" );
			} else if ( !strcmp( token, "physics_cylinder" ) ) {
				Error( "cannot have physics cylinders in collision maps" );
			} else if ( !strcmp( token, "physics_box" ) ) {
				Error( "cannot have physics boxes in collision maps" );
			} else {
				Com_UngetToken();
				ParseBrush( data_p, &orient, scale, mapName, 0 );
			}
			entitySourceBrushes++;
		} else {
			e = ParseEpair( (char *)token, data_p );
			e->next = mapent->epairs;
			mapent->epairs = e;
		}
	}

	MoveBrushesToWorld( mapent, -1 );
	return qtrue;
}

static void LoadModelCollMap( const char *collmapPath, const char *modelName, const vec3_t origin, const vec3_t angles, float scale ) {
	void		*buffer;
	const char	*data;
	const char	*token;
	int sourceMapIndex = AddSourceMap( collmapPath, origin, angles, scale );

	int fileLength = LoadFile( collmapPath, &buffer );
	if ( fileLength < 0 ) {
		if ( displayCollMapWarnings ) _printf( "WARNING: No collision map file for misc_model \"%s\"\n", modelName );
		return;
	}

	BeginMapParse( collmapPath );
	data = (const char *)buffer;
	token = Com_Parse( &data );
	if ( strcmp( token, "iwmap" ) ) {
		Error( "collmap '%s' is missing 'iwmap' version specification\n", collmapPath );
	}
	token = Com_Parse( &data );
	if ( atoi( token ) != 4 ) {
		Error( "collmap '%s' is version '%s'; should be version '%i'\n", collmapPath, token, 4 );
	}
	SkipMapHeader( &data );
	while ( ParseCollMapEntity( sourceMapIndex, &data, origin, angles, scale ) ) {
	}
	EndMapParse();
	free( buffer );
}

void ProcessMapModels( void ) {
	int entityNumber;
	entity_t *entity;
	const char *miscModelPath;
	char name[1024], path[1024];
	vec3_t origin, angles;
	float scale;
	for ( entityNumber = 1; entityNumber < num_entities; entityNumber++ ) {
		entity = &entities[entityNumber];
		if ( I_stricmp( "misc_model", ValueForKey( entity, "classname" ) ) ) continue;
		miscModelPath = ValueForKey( entity, "model" );
		if ( !miscModelPath[0] ) continue;
		ExtractFileName( miscModelPath, name );
		sprintf( path, "%s/%s.map", ExpandPath( "../collmaps" ), name );
		GetVectorForKey( entity, "origin", origin );
		GetVectorForKey( entity, "angles", angles );
		scale = FloatForKey( entity, "modelscale" );
		if ( scale <= 0.001f ) scale = 1.0f;
		LoadModelCollMap( path, miscModelPath, origin, angles, scale );
	}
}

static void WriteGridPoint( FILE *file, const unsigned short *point ) {
	if ( file ) fwrite( point, 2, 3, file );
}

static int ParseVehicleCollMap( const char **data_p, const char *vehicleName, int mapName ) {
	const char		*token;
	orientation_t	orient;

	token = Com_Parse( data_p );
	if ( strcmp( token, "iwmap" ) ) {
		Error( "'%s' is missing 'iwmap' version specification\n", GetMapName( mapName ) );
	}
	token = Com_Parse( data_p );
	if ( atoi( token ) != 4 ) {
		Error( "'%s' is version '%s'; should be version '%i'\n", GetMapName( mapName ), token, 4 );
	}

	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !token[0] ) {
			return 0;
		}
		if ( strcmp( token, "{" ) ) {
			Com_SkipRestOfLine( data_p );
		} else {
			break;
		}
	}
	if ( strcmp( token, "{" ) ) {
		Error( "ParseVehicleCollMap: { not found, found %s on line %d", token, Com_GetCurrentParseLine() );
	}

	if ( num_entities == MAX_MAP_ENTITIES ) {
		Error( "num_entities == MAX_MAP_ENTITIES" );
	}

	entitySourceBrushes = 0;
	mapent = &entities[num_entities];
	memset( mapent, 0, sizeof( *mapent ) );
	map_entity_num++;
	num_entities++;

	Vec3Set( orient.origin, 0, 0, 0 );
	Vec3Set( orient.axis[0], 1, 0, 0 );
	Vec3Set( orient.axis[1], 0, 1, 0 );
	Vec3Set( orient.axis[2], 0, 0, 1 );
	float brushScale = 1.0f;

	for ( ;; ) {
		token = Com_Parse( data_p );
		if ( !token[0] ) {
			Error( "ParseVehicleCollMap: EOF without closing brace" );
		}
		if ( !strcmp( token, "}" ) ) {
			break;
		}

		if ( !strcmp( token, "{" ) ) {
			token = Com_Parse( data_p );
			if ( !token[0] ) {
				break;
			}

			if ( !strcmp( token, "curve" ) ) {
				Error( "cannot have curves in collision maps" );
			} else if ( !strcmp( token, "mesh" ) ) {
				Error( "cannot have patch terrain in collision maps" );
			} else if ( !strcmp( token, "physics_cylinder" ) ) {
				Error( "cannot have physics cylinders in collision maps" );
			} else if ( !strcmp( token, "physics_box" ) ) {
				Error( "cannot have physics boxes in collision maps" );
			} else {
				Com_UngetToken();
				ParseBrush( data_p, &orient, brushScale, mapName, 0 );
			}
			entitySourceBrushes++;
		} else {
			ParseEpair( (char *)token, data_p );
		}
	}

	SetKeyValue( &entities[num_entities - 1], "targetname", vehicleName );
	SetKeyValue( &entities[num_entities - 1], "classname", "script_vehicle_collmap" );
	return 1;
}

void ProcessVehicleCollisionMaps( void ) {
	int			idx, entityIndex;
	entity_t	*l;
	const char	*r;
	char		collName[1024];
	char		path[1024];
	void		*modelFileData;
	const char	*data;
	int mapName;
	const char *m;

	for ( idx = 1 ; idx < num_entities ; idx++ ) {
		l = &entities[idx];
		m = ValueForKey( l, "classname" );
		if ( I_stricmp( "script_vehicle", m ) && I_stricmp( "script_vehicle_mp", m ) ) {
			continue;
		}
		r = ValueForKey( l, "model" );
		if ( !r[0] ) {
			continue;
		}
		ExtractFileName( r, collName );
		sprintf( path, "%s%s.map", ExpandPath( "../collmaps/" ), collName );
		for ( entityIndex = 0 ; entityIndex < num_entities ; entityIndex++ ) {
			if ( idx == entityIndex ) {
				continue;
			}
			if ( I_stricmp( "script_vehicle_collmap", ValueForKey( &entities[entityIndex], "classname" ) ) ) {
				continue;
			}
			if ( !I_stricmp( r, ValueForKey( &entities[entityIndex], "targetname" ) ) ) {
				break;
			}
		}
		if ( entityIndex != num_entities ) {
			continue;
		}
		if ( LoadFile( path, &modelFileData ) < 0 ) {
			_printf( "WARNING: No collision map file for script_vehicle \"%s\"\n", collName );
			continue;
		}
		mapName = AddSourceMap( path, vec3_origin, vec3_origin, 1.0f );
		BeginMapParse( path );
		data = (const char *)modelFileData;
		ParseVehicleCollMap( &data, r, mapName );
		EndMapParse();
	}
}

void LoadMapFile( char *filename ) {
	bspbrush_t		*b;
	void			*dataPtr;
	orientation_t	orient;
	int fileLength;

	qprintf( "--- LoadMapFile ---\n" );
	_printf( "Loading map file %s\n", filename );

	fileLength = LoadFile( filename, &dataPtr );
	if ( fileLength < 0 ) {
		Error( "file '%s' not found\n", filename );
	}
	BeginMapParse( filename );

	num_entities = 0;
	numMapDrawSurfs = 0;
	c_detail = 0;

	buildBrush = AllocBrush( MAX_BUILD_SIDES );

	Vec3Set( orient.origin, 0, 0, 0 );
	Vec3Set( orient.axis[0], 1, 0, 0 );
	Vec3Set( orient.axis[1], 0, 1, 0 );
	Vec3Set( orient.axis[2], 0, 0, 1 );
	ParseMapFile( filename, strdup( filename ), (char *)dataPtr, &orient, 1.0f, -1, 0 );

	if ( staticModelCollMaps ) ProcessMapModels();
	ProcessVehicleCollisionMaps();

	ClearBounds( map_mins, map_maxs );
	for ( b = entities[0].brushes ; b ; b = b->next ) {
		AddPointToBounds( b->mins, map_mins, map_maxs );
		AddPointToBounds( b->maxs, map_mins, map_maxs );
	}

	qprintf( "%5i total world brushes\n", CountBrushList( entities[0].brushes ) );
	qprintf( "%5i detail brushes\n", c_detail );
	qprintf( "%5i patches\n", numMapPatches );
	qprintf( "%5i boxbevels\n", c_boxbevels );
	qprintf( "%5i edgebevels\n", c_edgebevels );
	qprintf( "%5i entities\n", num_entities );
	qprintf( "%5i planes\n", nummapplanes );
	qprintf( "%5i areaportals\n", c_areaportals );
	qprintf( "size: %5.0f,%5.0f,%5.0f to %5.0f,%5.0f,%5.0f\n", map_mins[0], map_mins[1], map_mins[2],
		map_maxs[0], map_maxs[1], map_maxs[2] );

	EndMapParse();
	SortMaterials();
}

void TestExpandBrushes( void ) {
	side_t		*s;
	int			i;
	bspbrush_t	*brush, *list, *copy;
	vec_t		expandedDistance;
	plane_t		*plane;
	float		expandXY, offsetZ;

	if ( testExpand == TEST_EXPAND_PLAYER ) {
		expandXY = 15;
		offsetZ = 20;
	} else {
#line 2100
		assertWithInt( testExpand == TEST_EXPAND_POINT, testExpand );
		expandXY = 0;
		offsetZ = 0;
	}

	list = NULL;

	for ( brush = entities[0].brushes ; brush ; brush = brush->next ) {
		copy = CopyBrushCollisionSides( brush );
		copy->next = list;
		list = copy;

		// expand all the planes
		for ( i = 0 ; i < copy->sideCount ; i++ ) {
			s = copy->sides + i;
			plane = &mapplanes[s->planenum];
			expandedDistance = plane->dist + expandXY + fabs( plane->normal[2] * offsetZ );
			s->planenum = FindFloatPlane( plane->normal, expandedDistance );
		}
	}

	WriteBspBrushMap( "expanded.map", list );

	Error( "can't proceed after writing expanded.map" );
}
