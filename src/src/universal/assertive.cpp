/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#include <windows.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "assertive.h"
#include "q_shared.h"

#line 16
bool QuitOnError();

enum AssertOccurance
{
	ASSERT_FIRST_OCCURANCE,
	ASSERT_RECURSIVE_OCCURANCE,
};

struct AddressInfo
{
	unsigned address;
	char moduleName[64];
	char bestFunction[64];
	char bestFunctionFilename[64];
	unsigned bestFunctionAddress;
	char bestLineFilename[64];
	unsigned bestLineAddress;
	unsigned bestLineNumber;
};

static char lineBuffer[256] = { 0 };
static char *startOfStackTrace = NULL;
static int lineBufferSize = 0;
static char modulePath[MAX_PATH] = { 0 };
static int nextLine = 0;
static AddressInfo g_assertAddress[32] = { 0 };
static char assertMessage[4096] = { 0 };
static int g_assertAddressCount = 0;

int alwaysfails = 0;
static bool shouldQuitOnError = false;
static int inAssert = 0;
static void ( *AssertCallback )( const char *message ) = NULL;

void FixWindowsDesktop()
{
	HWND hwndDesktop;
	HDC hdc;
	WORD ramp[3][256];
	WORD i;

	ChangeDisplaySettingsA( NULL, 0 );
	hwndDesktop = GetDesktopWindow();
	hdc = GetDC( hwndDesktop );
	for ( i = 0; i < 256; i++ )
	{
		ramp[0][i] = 257 * i;
		ramp[1][i] = 257 * i;
		ramp[2][i] = 257 * i;
	}
	SetDeviceGammaRamp( hdc, ramp );
	ReleaseDC( hwndDesktop, hdc );
}

#line 71
/*
=============
ParseError
=============
*/
static void ParseError( const char *msg )
{
	MessageBoxA( GetActiveWindow(), msg, ".map parse error", MB_ICONERROR );
}

/*
=============
ReadLine
=============
*/
static bool ReadLine( FILE *fp )
{
	int i;
	bool overflow;

restart:
	overflow = false;
	lineBufferSize -= nextLine;
	memmove( lineBuffer, lineBuffer + nextLine, lineBufferSize );
	nextLine = 0;
retry:
	lineBufferSize += fread( lineBuffer + lineBufferSize, 1, sizeof( lineBuffer ) - lineBufferSize - 1, fp );
	lineBuffer[lineBufferSize] = 0;
	if ( !lineBufferSize )
		return false;
	for ( i = 0; i < lineBufferSize; i++ )
	{
		if ( lineBuffer[i] == '\n' )
		{
			lineBuffer[i] = 0;
			if ( lineBuffer[i + 1] == '\r' )
				nextLine = i + 2;
			else
				nextLine = i + 1;
			if ( overflow )
				goto restart;
			return true;
		}
	}
	overflow = true;
	lineBufferSize = 0;
	goto retry;
}

/*
=============
SkipLines
=============
*/
static bool SkipLines( int lineCount, FILE *fp, bool warn )
{
	int i;

	for ( i = 0; i < lineCount; i++ )
	{
		if ( !ReadLine( fp ) )
			return false;
	}
	return true;
}

/*
=============
ParseMapFile
=============
*/
static bool ParseMapFile( FILE *fp, unsigned baseAddress, const char *mapName )
{
	unsigned loadAddress;
	unsigned group, offset, address;
	unsigned baseEndAddress;
	unsigned relAddress;
	char function[1024];
	char filenameBuffer[1024];
	const char *filenameSubStr;
	int i, j, readCount;
	int lineNumber[4], lineGroup[4], lineOffset[4];
	AddressInfo *addressInfo;
	const char *filename;
	char *funcName, *atChar;

	do
	{
		if ( !ReadLine( fp ) )
			return false;
	} while ( sscanf( lineBuffer, " Preferred load address is %x\r\n", &loadAddress ) != 1 );
	if ( !SkipLines( 2, fp, true ) )
		return false;

	baseEndAddress = 0;
	for ( ;; )
	{
		if ( !ReadLine( fp ) )
			return false;
		if ( !lineBuffer[0] )
			break;
		if ( sscanf( lineBuffer, "%x:%x %xH %s %s", &group, &offset, &address, function, filenameBuffer ) != 5 )
		{
			ParseError( "Unknown line format in the segments section" );
			return false;
		}
		if ( group == 1 )
		{
			unsigned endAddress = offset + address + baseAddress + 0x1000;
			if ( baseEndAddress < endAddress )
				baseEndAddress = endAddress;
		}
	}
	for ( j = 0; j < g_assertAddressCount; j++ )
	{
		addressInfo = &g_assertAddress[j];
		if ( addressInfo->address < baseAddress || addressInfo->address >= baseEndAddress )
			continue;
		I_strncpyz( addressInfo->moduleName, mapName, sizeof( addressInfo->moduleName ) );
	}

	do
	{
		if ( !ReadLine( fp ) )
			return false;
	} while ( !strstr( lineBuffer, "Publics by Value" ) );
	if ( !SkipLines( 1, fp, true ) )
		return false;
	for ( ;; )
	{
		if ( !ReadLine( fp ) )
			return false;
		if ( !lineBuffer[0] )
			break;
		if ( sscanf( lineBuffer, "%x:%x %s %x", &group, &offset, function, &address ) != 4 )
		{
			ParseError( "Unknown line format in the public symbols section" );
			return false;
		}
		filenameSubStr = strrchr( lineBuffer, ' ' );
		if ( !filenameSubStr || sscanf( filenameSubStr + 1, "%s", filenameBuffer ) != 1 )
		{
			ParseError( "Couldn't parse file name in the public symbols section" );
			return false;
		}
		relAddress = address;
		for ( j = 0; j < g_assertAddressCount; j++ )
		{
			addressInfo = &g_assertAddress[j];
			if ( addressInfo->address < baseAddress || addressInfo->address >= baseEndAddress )
				continue;
			if ( relAddress <= addressInfo->address &&
				( !addressInfo->bestFunction[0] || addressInfo->bestFunctionAddress < relAddress ) )
			{
				addressInfo->bestFunctionAddress = relAddress;
				funcName = function;
				if ( *funcName == '_' || *funcName == '?' )
					funcName++;
				I_strncpyz( addressInfo->bestFunction, funcName, sizeof( addressInfo->bestFunction ) );
				atChar = strchr( addressInfo->bestFunction, '@' );
				if ( atChar )
					*atChar = 0;
				filename = strrchr( filenameBuffer, '\\' );
				if ( filename )
					filename++;
				else
					filename = filenameBuffer;
				I_strncpyz( addressInfo->bestFunctionFilename, filename, sizeof( addressInfo->bestFunctionFilename ) );
			}
		}
	}

	if ( !SkipLines( 2, fp, true ) )
		return false;
	if ( !ReadLine( fp ) )
		return false;
	if ( !strcmp( lineBuffer, " Static symbols\r" ) )
	{
		if ( !SkipLines( 1, fp, true ) )
			return false;
		for ( ;; )
		{
			if ( !ReadLine( fp ) )
				break;
			if ( !lineBuffer[0] )
				break;
			if ( sscanf( lineBuffer, "%x:%x %s %x", &group, &offset, function, &address ) != 4 )
			{
				ParseError( "Unknown line format in the static symbols section" );
				return false;
			}
			filenameSubStr = strrchr( lineBuffer, ' ' );
			if ( !filenameSubStr || sscanf( filenameSubStr + 1, "%s", filenameBuffer ) != 1 )
			{
				ParseError( "Couldn't parse file name in the static symbols section" );
				return false;
			}
			relAddress = address;
			for ( j = 0; j < g_assertAddressCount; j++ )
			{
				addressInfo = &g_assertAddress[j];
				if ( addressInfo->address < baseAddress || addressInfo->address >= baseEndAddress )
					continue;
				if ( relAddress <= addressInfo->address &&
					( !addressInfo->bestFunction[0] || addressInfo->bestFunctionAddress < relAddress ) )
				{
					addressInfo->bestFunctionAddress = relAddress;
					funcName = function;
					if ( *funcName == '_' || *funcName == '?' )
						funcName++;
					I_strncpyz( addressInfo->bestFunction, funcName, sizeof( addressInfo->bestFunction ) );
					atChar = strchr( addressInfo->bestFunction, '@' );
					if ( atChar )
						*atChar = 0;
					filename = strrchr( filenameBuffer, '\\' );
					if ( filename )
						filename++;
					else
						filename = filenameBuffer;
					I_strncpyz( addressInfo->bestFunctionFilename, filename, sizeof( addressInfo->bestFunctionFilename ) );
				}
			}
		}
	}
	for ( ;; )
	{
		char *pszNameStart;
		char *pszNameStop;
		if ( !ReadLine( fp ) )
			break;
		if ( strncmp( lineBuffer, "Line numbers for ", 17 ) )
		{
			ParseError( "Expected line number section" );
			return false;
		}
		pszNameStart = strchr( lineBuffer, '(' );
		if ( !pszNameStart )
		{
			ParseError( "Couldn't find '(' for the name of the source file in line number section" );
			return false;
		}
		pszNameStop = strchr( pszNameStart, ')' );
		if ( !pszNameStop )
		{
			ParseError( "Couldn't find ')' for the name of the source file in line number section" );
			return false;
		}
		strncpy( filenameBuffer, pszNameStart + 1, pszNameStop - pszNameStart - 1 );
		filenameBuffer[pszNameStop - pszNameStart - 1] = 0;
		filenameSubStr = filenameBuffer;
		if ( !SkipLines( 1, fp, true ) )
			return false;
		for ( ;; )
		{
			if ( !ReadLine( fp ) )
				break;
			if ( !lineBuffer[0] )
				break;
			readCount = sscanf( lineBuffer, "%i %x:%x %i %x:%x %i %x:%x %i %x:%x\r\n",
				&lineNumber[0], &lineGroup[0], &lineOffset[0],
				&lineNumber[1], &lineGroup[1], &lineOffset[1],
				&lineNumber[2], &lineGroup[2], &lineOffset[2],
				&lineNumber[3], &lineGroup[3], &lineOffset[3] );
			if ( readCount % 3 || readCount / 3 <= 0 )
			{
				ParseError( "unknown line format in the line number section" );
				return false;
			}
			for ( i = 0; i * 3 < readCount; i++ )
			{
				relAddress = lineOffset[i] + baseAddress + 0x1000;
				for ( j = 0; j < g_assertAddressCount; j++ )
				{
					addressInfo = &g_assertAddress[j];
					if ( addressInfo->address < baseAddress || addressInfo->address >= baseEndAddress )
						continue;
					if ( relAddress <= addressInfo->address &&
						( !addressInfo->bestLineFilename[0] || addressInfo->bestLineAddress < relAddress ) )
					{
						addressInfo->bestLineAddress = relAddress;
						addressInfo->bestLineNumber = lineNumber[i];
						filename = strrchr( filenameSubStr, '\\' );
						if ( filename )
							filename++;
						else
							filename = filenameSubStr;
						I_strncpyz( addressInfo->bestLineFilename, filename, sizeof( addressInfo->bestLineFilename ) );
					}
				}
			}
		}
	}
	return true;
}
/*
=============
GetModuleBase
=============
*/
static unsigned GetModuleBase( const char *name )
{
	char moduleName[MAX_PATH];
	int nameLength;
	int nameIndex;
	HMODULE moduleHandle;

	nameLength = strlen( name );
	for ( nameIndex = nameLength - 1; nameIndex >= 0; nameIndex-- )
	{
		if ( name[nameIndex] == '.' || name[nameIndex] == '/' || name[nameIndex] == '\\' )
			break;
	}
	if ( nameIndex >= 0 && name[nameIndex] == '.' )
		nameLength = nameIndex;
	memcpy( moduleName, name, nameLength );
	strcpy( moduleName + nameLength, ".exe" );
	moduleHandle = GetModuleHandleA( moduleName );
	if ( moduleHandle )
		return (unsigned)moduleHandle;
	strcpy( moduleName + nameLength, ".dll" );
	moduleHandle = GetModuleHandleA( moduleName );
	return (unsigned)moduleHandle;
}

/*
=============
LoadMapFilesForDir
=============
*/
static void LoadMapFilesForDir( const char *dir )
{
	WIN32_FIND_DATAA wfd;
	char mapName[2048];
	HANDLE h;
	char searchSpec[2048];
	unsigned base;
	FILE *fp;

	if ( *dir )
		sprintf( searchSpec, "%s\\*.map", dir );
	else
		strcpy( searchSpec, "*.map" );
	h = FindFirstFileA( searchSpec, &wfd );
	if ( h != INVALID_HANDLE_VALUE )
	{
		do
		{
			base = GetModuleBase( wfd.cFileName );
			if ( !base )
				continue;
			fp = fopen( wfd.cFileName, "rb" );
			if ( fp )
			{
				strcpy( mapName, wfd.cFileName );
				mapName[strlen( mapName ) - 4] = 0;
				ParseMapFile( fp, base, mapName );
				fclose( fp );
			}
		} while ( FindNextFileA( h, &wfd ) );
		FindClose( h );
	}
}

/*
=============
LoadMapFiles
=============
*/
static int LoadMapFiles( char *msg )
{
	char *curPos;
	AddressInfo *addressInfo;
	int j;

	LoadMapFilesForDir( "" );
	curPos = msg;
	for ( j = 0; j < g_assertAddressCount; j++ )
	{
		addressInfo = &g_assertAddress[j];
		if ( !addressInfo->moduleName[0] )
			continue;
		curPos += sprintf( curPos, "%s:    ", addressInfo->moduleName );
		if ( addressInfo->bestLineFilename[0] )
			curPos += sprintf( curPos, "%s        ...%s, line %i", addressInfo->bestFunction, addressInfo->bestLineFilename, addressInfo->bestLineNumber );
		else if ( addressInfo->bestFunction[0] )
			curPos += sprintf( curPos, "%s        ...%s, address %x", addressInfo->bestFunction, addressInfo->bestFunctionFilename, addressInfo->address );
		else
			curPos += sprintf( curPos, "%s, address %x", addressInfo->bestFunction, addressInfo->address );
		curPos += sprintf( curPos, "\n" );
	}
	return curPos - msg;
}

/*
=============
DoStackTrace
=============
*/
int DoStackTrace( char *msg, int skipCount, int type )
{
	unsigned *frame;
	unsigned retAddr;
	unsigned frameAddress;
	bool quit;
	int i;
	int frameGap;

	memset( g_assertAddress, 0, sizeof( g_assertAddress ) );
	g_assertAddressCount = 0;
	__asm mov frame, ebp
	quit = false;
	for ( i = 0; i < skipCount + 32; i++ )
	{
		__asm
		{
			mov ecx, frame
			mov frameAddress, ecx
		}
		if ( frameAddress <= 0x400 )
			break;
		__asm
		{
			mov eax, [ecx]
			mov frame, eax
			mov eax, [ecx + 4]
			mov retAddr, eax
		}
		if ( i >= skipCount )
		{
			g_assertAddress[g_assertAddressCount].address = retAddr - 5;
			g_assertAddressCount++;
			if ( !frame )
				break;
			frameGap = (int)DoStackTrace - (int)frame;
			if ( frameGap < -0x1400000 || frameGap > 0x1400000 )
				break;
		}
	}
	return LoadMapFiles( msg );
}

void RestoreWindow()
{
}

void SetAssertCallbackHandler( void ( *AssertCallbackFunc )( const char *message ) )
{
	AssertCallback = AssertCallbackFunc;
}

static void CopyMessageToClipboard()
{
	if ( OpenClipboard( GetDesktopWindow() ) )
	{
		EmptyClipboard();
		HGLOBAL global = GlobalAlloc( GMEM_MOVEABLE, strlen( assertMessage ) + 1 );
		if ( global )
		{
			char *text = (char *)GlobalLock( global );
			if ( text )
			{
				strcpy( text, assertMessage );
				GlobalUnlock( global );
				SetClipboardData( CF_TEXT, global );
			}
		}
		CloseClipboard();
	}
}

static bool AssertNotify( int type, AssertOccurance occurance )
{
	const char *title;

	if ( AssertCallback )
		AssertCallback( assertMessage );
	switch ( type )
	{
	case 0:
		title = "ASSERTION FAILURE... (this text is on the clipboard)";
		break;
	case 1:
		title = "SANITY CHECK FAILURE... (this text is on the clipboard)";
		break;
	default:
		title = "INTERNAL ERROR";
		break;
	}
	switch ( MessageBoxA( GetActiveWindow(), assertMessage, title,
		MB_ABORTRETRYIGNORE | MB_ICONERROR | MB_DEFBUTTON2 | MB_TASKMODAL | MB_SETFOREGROUND ) )
	{
	case IDABORT:
		if ( occurance == ASSERT_RECURSIVE_OCCURANCE )
			return true;
		ExitProcess( -1 );
		break;
	case IDIGNORE:
		return false;
	default:
		return true;
	}
}

static void BuildAssertMessage( const char *expr, const char *filename, int line,
	int type, int skipLevels, char *message )
{
	char unknown[] = "<unknown>";
	char *end;

	if ( !filename )
		filename = unknown;
	if ( !expr )
		expr = unknown;
	if ( !GetModuleFileNameA( 0, modulePath, sizeof( modulePath ) ) )
		strcpy( modulePath, "<unknown application>" );
	end = message;
	end += sprintf( end, "Expression:\n    %s\n\nModule:    %s\nFile:    %s\nLine:    %d\n\n", expr, modulePath, filename, line );
	DoStackTrace( end, skipLevels + 1, type );
}

void MyAssertHandler( const char *filename, int line, int type, const char *fmt, ... )
{
	static int lastAssertType;
	static char message[1024];
	va_list vargs;
	bool shouldBreak;

	va_start( vargs, fmt );
	_vsnprintf( message, sizeof( message ), fmt, vargs );
	message[sizeof( message ) - 1] = 0;
	va_end( vargs );
	if ( inAssert )
	{
		CopyMessageToClipboard();
		AssertNotify( lastAssertType, ASSERT_RECURSIVE_OCCURANCE );
		BuildAssertMessage( message, filename, line, type, 1, assertMessage );
		if ( inAssert == 1 )
		{
			inAssert = 2;
			Com_Printf( CON_CHANNEL_SYSTEM, "ASSERTBEGIN - ( Recursive assert )---------------------------------------------\n" );
			Com_Printf( CON_CHANNEL_SYSTEM, assertMessage );
			Com_Printf( CON_CHANNEL_SYSTEM, "ASSERTEND - ( Recursive assert ) ----------------------------------------------\n\n" );
		}
		exit( -1 );
	}
	lastAssertType = type;
	inAssert = 1;
	BuildAssertMessage( message, filename, line, type, 1, assertMessage );
	Com_Printf( CON_CHANNEL_SYSTEM, "ASSERTBEGIN -------------------------------------------------------------------\n" );
	Com_Printf( CON_CHANNEL_SYSTEM, "%s", assertMessage );
	Com_Printf( CON_CHANNEL_SYSTEM, "ASSERTEND ---------------------------------------------------------------------\n" );
	if ( QuitOnError() )
		ExitProcess( -1 );
	CopyMessageToClipboard();
	shouldBreak = AssertNotify( type, ASSERT_FIRST_OCCURANCE );
	inAssert = 0;
	if ( shouldBreak )
		DebugBreak();
}

void RefreshQuitOnErrorCondition()
{
	shouldQuitOnError = false;
}

bool QuitOnError()
{
	RefreshQuitOnErrorCondition();
	return shouldQuitOnError;
}

void OutOfMemory( const char *file, int line )
{
	Com_Printf( CON_CHANNEL_SYSTEM, "Out of memory: filename '%s', line %d\n", file, line );
	exit( -1 );
}

// Weapon state names.
static const char *WeaponStateNames[] =
{
	"WEAPON_READY",
	"WEAPON_RAISING",
	"WEAPON_RAISING_ALTSWITCH",
	"WEAPON_DROPPING",
	"WEAPON_DROPPING_QUICK",
	"WEAPON_FIRING",
	"WEAPON_RECHAMBERING",
	"WEAPON_RELOADING",
	"WEAPON_RELOADING_INTERUPT",
	"WEAPON_RELOAD_START",
	"WEAPON_RELOAD_START_INTERUPT",
	"WEAPON_RELOAD_END",
	"WEAPON_MELEE_INIT",
	"WEAPON_MELEE_FIRE",
	"WEAPON_MELEE_END",
	"WEAPON_OFFHAND_INIT",
	"WEAPON_OFFHAND_PREPARE",
	"WEAPON_OFFHAND_HOLD",
	"WEAPON_OFFHAND_START",
	"WEAPON_OFFHAND",
	"WEAPON_OFFHAND_END",
	"WEAPON_DETONATING",
	"WEAPON_SPRINT_RAISE",
	"WEAPON_SPRINT_LOOP",
	"WEAPON_SPRINT_DROP",
	"WEAPON_NIGHTVISION_WEAR",
	"WEAPON_NIGHTVISION_REMOVE",
};
