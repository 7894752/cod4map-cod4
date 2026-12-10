/*
===========================================================================
cod4map (Call of Duty 4 tools, 2008) - source reconstruction.
===========================================================================
*/
#ifndef COM_CONVEXHULL_H
#define COM_CONVEXHULL_H

unsigned int Com_ConvexHull( float points[][2], unsigned int pointCount, float hull[][2] );
unsigned int Com_ConvexHullOrder( float points[][2], unsigned int pointOrder[], unsigned int pointCount, unsigned int hullOrder[] );

#endif
