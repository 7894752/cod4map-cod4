/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "qbsp.h"
#include "terrain_surface.h"
#include "../common/q_round.h"

extern void CheckWindingPlane( winding_t *w, vec3_t normal, vec_t dist );
extern float subdivisions;

mapDrawSurface_t mapDrawSurfs[MAX_MAP_DRAW_SURFS];
int numMapDrawSurfs;
FILE *debugPolyFile;

static int CompareDrawSurfs( const void *a, const void *b );
static void SubdivideDrawSurf( mapDrawSurface_t *ds, winding_t *w, float subdivisions );

/*
=============
SortDrawSurfs
=============
*/
void SortDrawSurfs( void )
{
	entity_t *e = &entities[entity_num];
	if ( e->firstDrawSurf == numMapDrawSurfs )
		return;
	qsort( mapDrawSurfs + e->firstDrawSurf, numMapDrawSurfs - e->firstDrawSurf, sizeof( mapDrawSurfs[0] ), CompareDrawSurfs );
}

/*
=============
CompareDrawSurfs
=============
*/
static int CompareDrawSurfs( const void *a, const void *b )
{
	const mapDrawSurface_t *ds[2];
	bool isOpaque[2];
	bool castsShadow[2];
	bool isSky[2];
	vec3_t mins[2], maxs[2];
	int surfNo, vertIndex, axis;
	ds[0] = (const mapDrawSurface_t *)a;
	ds[1] = (const mapDrawSurface_t *)b;
	isOpaque[0] = ( ds[0]->mtlTex->info.toolFlags & 0x70 ) == 0x10;
	isOpaque[1] = ( ds[1]->mtlTex->info.toolFlags & 0x70 ) == 0x10;
	if ( isOpaque[0] != isOpaque[1] )
		return isOpaque[0] ? -1 : 1;
	castsShadow[0] = !( ds[0]->mtlTex->info.surfaceFlags & SURF_NOCASTSHADOW );
	castsShadow[1] = !( ds[1]->mtlTex->info.surfaceFlags & SURF_NOCASTSHADOW );
	if ( castsShadow[0] != castsShadow[1] )
		return castsShadow[0] ? -1 : 1;
	isSky[0] = ( ds[0]->mtlTex->info.surfaceFlags & SURF_SKY ) != 0;
	isSky[1] = ( ds[1]->mtlTex->info.surfaceFlags & SURF_SKY ) != 0;
	if ( isSky[0] != isSky[1] )
		return isSky[0] ? 1 : -1;
	if ( ds[0]->patch != ds[1]->patch )
		return ds[0]->patch ? 1 : -1;
	if ( ds[0]->triangleSoup != ds[1]->triangleSoup )
		return ds[0]->triangleSoup ? 1 : -1;
	if ( ds[0]->vertCount != ds[1]->vertCount )
		return ds[0]->vertCount - ds[1]->vertCount;
	for ( surfNo = 0; surfNo < 2; surfNo++ )
	{
		ClearBounds( mins[surfNo], maxs[surfNo] );
		for ( vertIndex = 0; vertIndex < ds[surfNo]->vertCount; vertIndex++ )
			AddPointToBounds( ds[surfNo]->verts[vertIndex].xyz, mins[surfNo], maxs[surfNo] );
	}
	for ( axis = 0; axis < 3; axis++ )
	{
		if ( mins[0][axis] < mins[1][axis] ) return -1;
		if ( mins[0][axis] > mins[1][axis] ) return 1;
		if ( maxs[0][axis] < maxs[1][axis] ) return -1;
		if ( maxs[0][axis] > maxs[1][axis] ) return 1;
	}
	if ( ds[0]->mtlTex != ds[1]->mtlTex )
		return MaterialHasHigherPriority( ds[0]->mtlTex, ds[1]->mtlTex ) ? -1 : 1;
	if ( ds[0]->entitynum != ds[1]->entitynum )
		return ds[0]->entitynum != ds[1]->entitynum;
	return ds[0]->brushnum - ds[1]->brushnum;
}

/*
=============
AllocDrawSurf
=============
*/
mapDrawSurface_t *AllocDrawSurf( void )
{
	mapDrawSurface_t *ds;
	if ( numMapDrawSurfs >= MAX_MAP_DRAW_SURFS )
		Error( "MAX_MAP_DRAW_SURFS" );
	ds = &mapDrawSurfs[numMapDrawSurfs];
	numMapDrawSurfs++;
	ds->reflectionProbeIndex = REFLECTION_PROBE_INVALID;
	ds->primaryLightIndex = 256;
	return ds;
}
/*
=============
DrawSurfaceForSide
=============
*/
mapDrawSurface_t *DrawSurfaceForSide( side_t *s, winding_t *w, int mapName, int entitynum, int brushnum, int lightmapPlaneNum ) {
	mapDrawSurface_t	*ds;
	drawVert_t		*dv;
	int					ptIndex;
	vec2_t				mins, maxs;

	if ( w->ptCount > 64 ) {
		Error( "DrawSurfaceForSide: w->ptCount = %i", w->ptCount );
	}

	ds = AllocDrawSurf();

	ds->entitynum = entitynum;
	ds->brushnum = brushnum;
	ds->mapName = mapName;
	ds->patch = false;
	ds->triangleSoup = false;
	ds->mtlTex = s->shaderInfo;
	ds->lightmapInfo = s->lightmapInfo;
	ds->contents = s->contents;
	ds->toolFlags = s->toolFlags;
	ds->cullgroup = s->cullgroup;
	ds->u.brush.side = s;
	ds->lightmapPlaneNum = lightmapPlaneNum;
	ds->vertCount = w->ptCount;
	ds->verts = (drawVert_t *)malloc( ds->vertCount * sizeof( *ds->verts ) );
	memset( ds->verts, 0, ds->vertCount * sizeof( *ds->verts ) );

	mins[0] = mins[1] = 99999;
	maxs[0] = maxs[1] = -99999;

	for ( ptIndex = 0 ; ptIndex < w->ptCount ; ptIndex++ ) {
		dv = ds->verts + ptIndex;

		Vec3Copy( w->pts[ptIndex], dv->xyz );
		Vec3Copy( mapplanes[s->planenum].normal, dv->normal );

		dv->st[0] = s->vecs[0][3] + Vec3Dot( s->vecs[0], dv->xyz );
		dv->st[1] = s->vecs[1][3] + Vec3Dot( s->vecs[1], dv->xyz );
		AddPointToBounds2D( dv->st, mins, maxs );

		dv->lightmap[0] = s->lightmapVecs[0][3] + Vec3Dot( s->lightmapVecs[0], dv->xyz );
		dv->lightmap[1] = s->lightmapVecs[1][3] + Vec3Dot( s->lightmapVecs[1], dv->xyz );
	}

	if ( ds->mtlTex->info.toolFlags & 0x80 ) {
		mins[0] = FastFloor( ( mins[0] + maxs[0] ) * 0.5f );
		mins[1] = FastFloor( ( mins[1] + maxs[1] ) * 0.5f );
		for ( ptIndex = 0 ; ptIndex < w->ptCount ; ptIndex++ ) {
			dv = ds->verts + ptIndex;
			dv->st[0] -= mins[0];
			dv->st[1] -= mins[1];
		}
	}

	return ds;
}

/*
=============
OpenPolyFile
=============
*/
void OpenPolyFile( void ) {
	char	filename[256];

	sprintf( filename, "%s%s", source, GetPolyExtension() );
	debugPolyFile = fopen( filename, "wt" );
}

/*
=============
ClosePolyFile
=============
*/
void ClosePolyFile( void ) {
	if ( debugPolyFile ) {
		fclose( debugPolyFile );
		debugPolyFile = NULL;
	}
}

/*
=============
WriteSideToPolyFile
=============
*/
void WriteSideToPolyFile( side_t *side, winding_t *w ) {
	MaterialRaw	*si;
	int		pointIdx;
	float	s, t;

	if ( debugPolyFile ) {
		si = side->shaderInfo;

		fprintf( debugPolyFile, "%s\n", Material_GetName( si ) );
		fprintf( debugPolyFile, "%i\n", w->ptCount );
		for ( pointIdx = 0 ; pointIdx < w->ptCount ; pointIdx++ ) {
			s = Vec3Dot( w->pts[pointIdx], side->vecs[0] ) + side->vecs[0][3];
			t = Vec3Dot( w->pts[pointIdx], side->vecs[1] ) + side->vecs[1][3];
			fprintf( debugPolyFile, "( %g %g %g %g %g )\n", w->pts[pointIdx][0], w->pts[pointIdx][1], w->pts[pointIdx][2], s, t );
		}
	}
}

/*
=============
WriteTerrainSurfaceToPolyFile
=============
*/
void WriteTerrainSurfaceToPolyFile( terrainSurface_t *terrain ) {
	int			i;

	if ( debugPolyFile ) {
		const char *shader = Material_GetName( terrain->shaderInfo );
		for ( i = 0 ; i < terrain->numIndexes ; i++ ) {
			if ( i % 3 == 0 ) {
				fprintf( debugPolyFile, "%s\n", shader );
				fprintf( debugPolyFile, "3\n" );
			}

			int vertexIndex = terrain->indexes[i];
			fprintf( debugPolyFile, "( %g %g %g %g %g )\n",
				terrain->verts[vertexIndex].xyz[0], terrain->verts[vertexIndex].xyz[1],
				terrain->verts[vertexIndex].xyz[2], terrain->verts[vertexIndex].st[0],
				terrain->verts[vertexIndex].st[1] );
		}
	}
}

/*
=============
SubdivideDrawSurf
=============
*/
static void SubdivideDrawSurf( mapDrawSurface_t *ds, winding_t *w, float subdivisions ) {
	unsigned int	axis;
	vec3_t			bounds[2];
	const float		epsilon = 0.1f;
	int				subFloor, subCeil;
	winding_t		*frontWinding, *backWinding;
	mapDrawSurface_t	*newds;

	if ( !w ) {
		return;
	}
	if ( w->ptCount < 3 ) {
		Error( "SubdivideDrawSurf: Bad w->ptCount" );
	}

	WindingBounds( w, bounds[0], bounds[1] );
	for ( axis = 0 ; axis < 3 ; axis++ ) {
		vec3_t planePoint = { 0, 0, 0 };
		vec3_t planeNormal = { 0, 0, 0 };
		float d;

		subFloor = floor( bounds[0][axis] / subdivisions ) * subdivisions;
		subCeil = ceil( bounds[1][axis] / subdivisions ) * subdivisions;

		planePoint[axis] = subFloor + subdivisions;
		planeNormal[axis] = -1;

		d = Vec3Dot( planePoint, planeNormal );

		// subdivide if necessary
		if ( subCeil - subFloor > subdivisions ) {
			// gets the next subdivision
			ClipWindingEpsilon( w, planeNormal, d, epsilon, &frontWinding, &backWinding, qfalse );
			if ( !frontWinding ) {
				w = backWinding;
			} else if ( !backWinding ) {
				w = frontWinding;
			} else {
				SubdivideDrawSurf( ds, frontWinding, subdivisions );
				SubdivideDrawSurf( ds, backWinding, subdivisions );

				return;
			}
		}
	}

	// emit this surface
	CheckWindingPlane( w, mapplanes[ds->u.brush.side->planenum].normal, mapplanes[ds->u.brush.side->planenum].dist );
	newds = DrawSurfaceForSide( ds->u.brush.side, w, ds->mapName, ds->entitynum, ds->brushnum, ds->lightmapPlaneNum );
}

/*
=============
WindingFromDrawSurf
=============
*/
static winding_t *WindingFromDrawSurf( mapDrawSurface_t *ds ) {
	winding_t	*w;
	int			i;

	w = AllocWinding( ds->vertCount );
	w->ptCount = ds->vertCount;
	for ( i = 0 ; i < ds->vertCount ; i++ ) {
		Vec3Copy( ds->verts[i].xyz, w->pts[i] );
	}
	return w;
}

/*
=============
SubdivideDrawSurfs
=============
*/
void SubdivideDrawSurfs( entity_t *e, tree_t *tree ) {
	int					i;
	mapDrawSurface_t	*ds;
	int					numBaseDrawSurfs;
	winding_t			*w;
	float				subdivision;
	MaterialRaw		*si;

	qprintf( "----- SubdivideDrawSurfs -----\n");
	numBaseDrawSurfs = numMapDrawSurfs;
	for ( i = e->firstDrawSurf ; i < numBaseDrawSurfs ; i++ ) {
		ds = &mapDrawSurfs[i];

		// only subdivide brush sides, not patches or misc_models
		if ( ds->patch || ds->triangleSoup ) {
			continue;
		}

		// check subdivision for shader
		si = ds->u.brush.side->shaderInfo;
		if ( !si ) {
			continue;
		}

		subdivision = si->info.tessSize;
		if ( !subdivision ) {
			if ( !subdivisions )
				continue;
			subdivision = subdivisions;
		}

		w = WindingFromDrawSurf( ds );
		ds->vertCount = 0;
		SubdivideDrawSurf( ds, w, subdivision );
	}
}
