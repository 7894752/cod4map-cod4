/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - four-byte copy helper.
===========================================================================
*/

#ifndef BYTE4COPY_H
#define BYTE4COPY_H

/*
=============
Byte4Copy
=============
*/
inline void Byte4Copy( const unsigned char from[4], unsigned char to[4] )
{
	*(int *)to = *(const int *)from;
}

#endif
