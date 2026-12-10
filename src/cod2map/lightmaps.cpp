/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include "../src/universal/com_math.h"
#include "../common/q_round.h"
#include "../src/universal/assertive.h"
#include "../common/byte4copy.h"
#include "qbsp.h"

typedef struct lightmapBlock_s {
	int lightmapNum;
	int x, y;
	int width, height;
	struct lightmapBlock_s *next, *prev;
} lightmapBlock_t;

typedef struct lightmapRef_s {
	struct lightmapRef_s *next;
	int lightmapNum;
} lightmapRef_t;

static lightmapRef_t *allowedLmapList = NULL;
int numLightmaps = 0;
bool debugLightmaps = false;
static lightmapBlock_t *g_lmapBlocks = NULL;

static lightmapBlock_t *AllocLightmapBlock( void );
static __inline void FreeLightmapBlock( lightmapBlock_t *block );
static void MergeLightmapBlock( lightmapBlock_t *block );
static void SplitLightmapBlock( lightmapBlock_t *block, int w, int h );
static qboolean AllocBestFitBlock( int w, int h, int *lightmapNum, int *x, int *y, qboolean *rotated, lightmapRef_t *allowed );
void PrepareNewLightmap( void );
static void DebugLightmapRect( int lightmapNum, int x, int y, int w, int h, qboolean rotated );

static lightmapBlock_t *AllocLightmapBlock( void )
{
	lightmapBlock_t *block;
	block = new lightmapBlock_t;
	if ( !block )
		Error( "Out of memory" );
	return block;
}

void AddLightmapBlock( int lightmapNum, int x, int y, int width, int height )
{
	lightmapBlock_t *block;
	block = AllocLightmapBlock();
	block->lightmapNum = lightmapNum;
	block->x = x;
	block->y = y;
	block->width = width;
	block->height = height;
	block->prev = NULL;
	block->next = g_lmapBlocks;
#line 88
	assert( g_lmapBlocks );
	g_lmapBlocks->prev = block;
	g_lmapBlocks = block;
}

qboolean AllocLightmapRectangle( int w, int h, int *lightmapNum, int *x, int *y, qboolean *rotated ) {
	if ( !AllocBestFitBlock( w, h, lightmapNum, x, y, rotated, allowedLmapList ) ) {
		if ( !allowedLmapList || !AllocBestFitBlock( w, h, lightmapNum, x, y, rotated, NULL ) ) {
			PrepareNewLightmap();
			if ( !AllocBestFitBlock( w, h, lightmapNum, x, y, rotated, NULL ) ) {
				return qfalse;
			}
		}
	}
	if ( debugLightmaps )
		DebugLightmapRect( *lightmapNum, *x, *y, w, h, *rotated );
	return qtrue;
}

static qboolean AllocBestFitBlock( int w, int h, int *lightmapNum, int *x,
	int *y, qboolean *rotated, lightmapRef_t *allowed ) {
	lightmapBlock_t	*block, *bestBlk;
	lightmapRef_t	*endIter;
	int				smallSide, remainder, testArea, dxVal, dy, saved, flipIdx;
	int candidateArea;
	qboolean		rotFlag;

	smallSide = 0;
	remainder = 0;
	testArea = 0;
	rotFlag = qfalse;
	bestBlk = NULL;

	for ( flipIdx = 0 ; flipIdx < 2 ; flipIdx++ ) {
		for ( block = g_lmapBlocks ; block ; block = block->next ) {
			if ( allowed ) {
				for ( endIter = allowed ; endIter ; endIter = endIter->next ) {
					if ( block->lightmapNum == allowed->lightmapNum ) {
						break;
					}
				}
				if ( !endIter ) {
					continue;
				}
			}
			if ( block->width == w && block->height == h ) {
				*lightmapNum = block->lightmapNum;
				*x = block->x;
				*y = block->y;
				*rotated = flipIdx == 1;
				FreeLightmapBlock( block );
				return qtrue;
			}
			if ( block->width == w && block->height > h ) {
				if ( !bestBlk || smallSide > 0 || remainder < block->height - h ) {
					bestBlk = block;
					smallSide = 0;
					remainder = block->height - h;
					rotFlag = flipIdx == 1;
				}
				continue;
			}
			if ( block->height == h && block->width > w ) {
				if ( !bestBlk || smallSide > 0 || remainder < block->width - w ) {
					bestBlk = block;
					smallSide = 0;
					remainder = block->width - w;
					rotFlag = flipIdx == 1;
				}
				continue;
			}
			if ( block->width > w && block->height > h ) {
				dxVal = block->width - w;
				dy = block->height - h;
				candidateArea = I_min( dxVal * block->height, dy * block->width );
				if ( !bestBlk || ( smallSide > 0 && testArea > candidateArea ) ) {
					bestBlk = block;
					smallSide = I_min( dxVal, dy );
					remainder = dxVal + dy - smallSide;
					testArea = candidateArea;
					rotFlag = flipIdx == 1;
				}
			}
		}
		if ( w == h ) {
			break;
		}
		saved = h;
		h = w;
		w = saved;
	}
	if ( bestBlk ) {
		*lightmapNum = bestBlk->lightmapNum;
		*x = bestBlk->x;
		*y = bestBlk->y;
		*rotated = rotFlag;
		if ( rotFlag ) {
			saved = h;
			h = w;
			w = saved;
		}
		SplitLightmapBlock( bestBlk, w, h );
		return qtrue;
	}
	return qfalse;
}

static __inline void FreeLightmapBlock( lightmapBlock_t *block ) {
	if ( block->prev ) {
		block->prev->next = block->next;
	}
	if ( block->next ) {
		block->next->prev = block->prev;
	}
	if ( g_lmapBlocks == block ) {
		g_lmapBlocks = block->next;
	}
	delete block;
}

static void SplitLightmapBlock( lightmapBlock_t *block, int w, int h )
{
	lightmapBlock_t *newBlock = NULL;
	if ( w == block->width )
	{
		block->y += h;
		block->height -= h;
		if ( block->height <= 2 )
		{
			FreeLightmapBlock( block );
			return;
		}
	}
	else if ( h == block->height )
	{
		block->x += w;
		block->width -= w;
		if ( block->width <= 2 )
		{
			FreeLightmapBlock( block );
			return;
		}
	}
	else
	{
		if ( block->width * h < block->height * w )
		{
			block->y += h;
			block->height -= h;
			if ( block->width - w > 2 )
			{
				newBlock = AllocLightmapBlock();
				newBlock->x = block->x + w;
				newBlock->y = block->y - h;
				newBlock->width = block->width - w;
				newBlock->height = h;
			}
		}
		else
		{
			block->x += w;
			block->width -= w;
			if ( block->height - h > 2 )
			{
				newBlock = AllocLightmapBlock();
				newBlock->x = block->x - w;
				newBlock->y = block->y + h;
				newBlock->width = w;
				newBlock->height = block->height - h;
			}
		}
	}
	if ( newBlock )
	{
		newBlock->lightmapNum = block->lightmapNum;
		newBlock->prev = block;
		newBlock->next = block->next;
		if ( block->next )
			block->next->prev = newBlock;
		block->next = newBlock;
		MergeLightmapBlock( newBlock );
	}
	MergeLightmapBlock( block );
}

static void MergeLightmapBlock( lightmapBlock_t *block )
{
	lightmapBlock_t *otherBlock;
restart:
	for ( otherBlock = g_lmapBlocks; otherBlock; otherBlock = otherBlock->next )
	{
		if ( block->lightmapNum != otherBlock->lightmapNum )
			continue;
		if ( block == otherBlock )
			continue;
		if ( block->x == otherBlock->x )
		{
#line 109
			assert( block->y != otherBlock->y );
			if ( block->width == otherBlock->width )
			{
				if ( block->y == otherBlock->y + otherBlock->height )
				{
					otherBlock->height += block->height;
					FreeLightmapBlock( block );
					block = otherBlock;
					goto restart;
				}
				else if ( block->y + block->height == otherBlock->y )
				{
					block->height += otherBlock->height;
					FreeLightmapBlock( otherBlock );
					goto restart;
				}
			}
		}
		else if ( block->y == otherBlock->y && block->height == otherBlock->height )
		{
			if ( block->x == otherBlock->x + otherBlock->width )
			{
				otherBlock->width += block->width;
				FreeLightmapBlock( block );
				block = otherBlock;
				goto restart;
			}
			else if ( block->x + block->width == otherBlock->x )
			{
				block->width += otherBlock->width;
				FreeLightmapBlock( otherBlock );
				goto restart;
			}
		}
	}
}

void PrepareNewLightmap( void )
{
	lightmapBlock_t *block;
	block = AllocLightmapBlock();
	block->lightmapNum = numLightmaps;
	block->x = 0;
	block->y = 1;
	block->width = LIGHTMAP_SIZE;
	block->height = LIGHTMAP_SIZE - 1;
	block->next = g_lmapBlocks;
	block->prev = NULL;
	if ( g_lmapBlocks )
		g_lmapBlocks->prev = block;
	g_lmapBlocks = block;
	if ( debugLightmaps )
		numLightBytes += LIGHTMAP_SIZE * LIGHTMAP_SIZE * 4 * 3;
	numLightmaps++;
	if ( numLightmaps * (LIGHTMAP_SIZE * LIGHTMAP_SIZE * 4 * 3) > MAX_MAP_LIGHTBYTES )
		Error( "MAX_MAP_LIGHTBYTES (%g MB) exceeded... more than %i lightmaps used\n", MAX_MAP_LIGHTBYTES / (1024.0 * 1024.0), numLightmaps - 1 );
}

static void DebugLightmapRect( int lightmapNum, int x, int y, int w, int h, qboolean rotated )
{
	int xMax, endY;
	byte colors[2][4];
	int row, xIdx;
	byte *pixel;
	if ( rotated )
	{
		xMax = x + h;
		endY = y + w;
	}
	else
	{
		xMax = x + w;
		endY = y + h;
	}
	colors[0][0] = rand() * 128 / (RAND_MAX + 1) + 64;
	colors[0][1] = rand() * 128 / (RAND_MAX + 1) + 64;
	colors[0][2] = rand() * 128 / (RAND_MAX + 1) + 64;
	colors[0][3] = 128;
	colors[1][0] = colors[0][0] * 4 / 5;
	colors[1][1] = colors[0][1] * 4 / 5;
	colors[1][2] = colors[0][2] * 4 / 5;
	colors[1][3] = 128;
	for ( row = y; row < endY; row++ )
	{
		for ( xIdx = x; xIdx < xMax; xIdx++ )
		{
			pixel = &lightBytes[lightmapNum * (LIGHTMAP_SIZE * LIGHTMAP_SIZE * 4 * 3) + (row * LIGHTMAP_SIZE + xIdx) * 4];
#line 442
			assert( pixel[0] == 0 );
			Byte4Copy( colors[(xIdx + row) & 1], pixel );
			pixel = &lightBytes[lightmapNum * (LIGHTMAP_SIZE * LIGHTMAP_SIZE * 4 * 3) + ((row + LIGHTMAP_SIZE) * LIGHTMAP_SIZE + xIdx) * 4];
#line 446
			assert( pixel[0] == 0 );
			Byte4Copy( colors[(xIdx + row) & 1], pixel );
		}
	}
}

void AddAllowedLightmap( int lightmapNum ) {
	lightmapRef_t	*ref;

	for ( ref = allowedLmapList ; ref ; ref = ref->next ) {
		if ( ref->lightmapNum == lightmapNum ) {
			return;
		}
	}
	ref = new lightmapRef_t;
	ref->lightmapNum = lightmapNum;
	ref->next = allowedLmapList;
	allowedLmapList = ref;
}

int FreeAllowedLightmaps( void ) {
	lightmapRef_t	*next;
	int				count;

	count = 0;
	while ( allowedLmapList ) {
		next = allowedLmapList->next;
		delete allowedLmapList;
		allowedLmapList = next;
		count++;
	}
	return count;
}

int LightmapMinPixel( float coord ) {
	return floor( coord * LIGHTMAP_SIZE - 0.5f );
}

int LightmapMaxPixel( float coord ) {
	return ceil( coord * LIGHTMAP_SIZE + 0.5f );
}

int LightmapPixelExtent( float mins, float maxs ) {
	return LightmapMaxPixel( maxs ) + 1 - LightmapMinPixel( mins );
}
