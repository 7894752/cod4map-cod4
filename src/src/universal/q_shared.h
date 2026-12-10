/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/

#ifndef Q_SHARED_H
#define Q_SHARED_H
#include <stdio.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

#include "../../common/q_shared.h"
enum errorParm_t
{
	ERR_FATAL = 0,
	ERR_DROP = 1,
	ERR_SERVERDISCONNECT = 2,
	ERR_DISCONNECT = 3,
	ERR_SCRIPT = 4,
	ERR_SCRIPT_DROP = 5,
	ERR_LOCALIZATION = 6,
	ERR_MAPLOADERRORSUMMARY = 7
};
enum { CON_CHANNEL_ERROR = 1, CON_CHANNEL_FILES = 10, CON_CHANNEL_SYSTEM = 16, CON_CHANNEL_PARSERSCRIPT = 23 };
#define MAX_INFO_STRING 1024
#define MAX_TOKEN_CHARS 1024
#define Q_IsColorString( s ) ( (s) && (s)[0] == '^' && (s)[1] && (s)[1] != '^' && (s)[1] >= '0' && (s)[1] <= '9' )

struct orientation_t
{
	vec3_t origin;
	vec3_t axis[3];
};

extern const vec4_t colorBlack;
extern const vec4_t colorRed;
extern const vec4_t colorGreen;
extern const vec4_t colorLtGreen;
extern const vec4_t colorBlue;
extern const vec4_t colorLtBlue;
extern const vec4_t colorYellow;
extern const vec4_t colorLtYellow;
extern const vec4_t colorMdYellow;
extern const vec4_t colorMagenta;
extern const vec4_t colorCyan;
extern const vec4_t colorLtCyan;
extern const vec4_t colorMdCyan;
extern const vec4_t colorDkCyan;
extern const vec4_t colorWhite;
extern const vec4_t colorLtGrey;
extern const vec4_t colorMdGrey;
extern const vec4_t colorDkGrey;
extern const vec4_t colorOrange;
extern const vec4_t colorLtOrange;
extern const vec4_t colorWhiteFaded;
extern const vec4_t colorGreenFaded;
extern const vec4_t colorRedFaded;
extern const orientation_t orIdentity;

void Com_PrintWarning( int channel, const char *fmt, ... );
void Com_PrintError( int channel, const char *fmt, ... );
void Com_Printf( int channel, const char *fmt, ... );
void Com_Error( errorParm_t code, const char *fmt, ... );
int Com_sprintf( char *dest, int size, const char *fmt, ... );
void I_strncpyz( char *dest, const char *src, int destsize );
void I_strncat( char *dest, int size, const char *src );
int I_strnicmp( const char *s0, const char *s1, int n );
int I_strncmp( const char *s0, const char *s1, int n );
int I_stricmp( const char *s0, const char *s1 );
int I_strcmp( const char *s0, const char *s1 );
char *va( const char *format, ... );
const char *I_stristr( const char *s0, const char *substr );
void Com_Memset( void *dest, int val, int count );
void Com_Prefetch( const void *s, const unsigned int bytes );

/*
=============
I_strlen
=============
*/
inline unsigned int I_strlen( const char *s )
{
	return strlen( s );
}

int LittleLong_Util( int value );
int CanKeepStringPointer( const char *string );
void ScaledOrientationPosToWorldPos( const orientation_t *orient, float scale, const vec3_t pos, vec3_t out );

__inline void Byte4SetNativeColor( unsigned char color[4], unsigned char r, unsigned char g, unsigned char b, unsigned char a ) {
	unsigned int packed = ( r << 16 ) | ( g << 8 ) | b | ( a << 24 );
	*(unsigned int *)color = packed;
}

#endif
