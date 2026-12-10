/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#ifndef SURFACEFLAGS_H
#define SURFACEFLAGS_H

#define CONTENTS_NONE 0
#define CONTENTS_SOLID			1
#define SURF_SKY 0x4
#define SURF_NODRAW				0x80
#define SURF_NOCASTSHADOW		0x40000

#define SURF_PORTAL				( 1 << 31 )

#define SURF_TYPE_SHIFT 20
#define SURF_TYPE_MASK 0x01F00000
#define SURF_TYPECOUNT 29
#define SURF_TYPEINDEX( x ) ( (byte)( ( (x) & SURF_TYPE_MASK ) >> SURF_TYPE_SHIFT ) )

#define CONTENTS_NONCOLLIDING	0x0004
#define CONTENTS_MISSILECLIP		0x0080
#define CONTENTS_CLIPSHOT			0x2000
#define CONTENTS_WATER 0x20
#define CONTENTS_VEHICLECLIP 0x200
#define CONTENTS_AI_NOSIGHT 0x1000
#define CONTENTS_PLAYERCLIP 0x10000
#define CONTENTS_MONSTERCLIP 0x20000
#define CONTENTS_ORIGIN 0x1000000
#define CONTENTS_STRUCTURAL 0x10000000
#define CONTENTS_TRANSLUCENT 0x20000000
#define TOOL_ORIGIN 4
#define SURF_NODAMAGE 1
#define SURF_NOIMPACT 0x10
#define SURF_NOMARKS 0x20
#define SURF_NOLIGHTMAP 0x400
#define SURF_NOSTEPS 0x2000
#define SURF_NONSOLID 0x4000
#define CONTENTS_DETAIL			0x8000000

struct infoParm_t
{
	char *name;
	int clearSolid;
	int surfaceFlags;
	int contents;
	int toolFlags;
};

extern "C" infoParm_t infoParms[];

int Com_SurfaceTypeFromName( const char *name );
const char *Com_SurfaceTypeToName( int iTypeIndex );

#endif
