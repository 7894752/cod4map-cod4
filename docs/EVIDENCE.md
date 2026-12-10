# Evidence

The reconstruction is checked against one binary, the original `cod4map.exe` (Call of Duty 4 mod tools, linked 2007-11-28,
1,257,472 bytes). Everything else below informed names, types, file organisation and code shape; none of it replaced the comparison
with the image.

## The original program

- Machine code, relocations, data, imports and the Rich header: the compiler (Visual C++ 2005, 14.00.50727), the linker version,
  the flags (`/Od`, `/MTd`, `/GS`, `/Zi`, no function-level linking) and the import libraries.
- Strings in the binary: assertion texts with expressions, source paths (`.\tris.cpp`, `..\common\bspfile.cpp`,
  `c:\trees\cod3-pc\cod3-modtools\cod3src\...`) and line numbers, console messages and option names. Assertion strings fix expression
  spelling and file names; their line numbers are reproduced with `#line` directives.
- The debug directory: the PDB path `c:\trees\cod3-pc\cod3-modtools\public\bin\cod4map.pdb`.

## Published source

- id Software: Quake III Arena (`q3map`, `common`, `qcommon`) and the Return to Castle Wolfenstein and Wolfenstein: Enemy Territory
  source releases. The tool library, the BSP, portal and visibility code and the shared engine code descend from them; where the
  binary agrees, their text is kept as published.
- zlib 1.1.4, minizip (unzip 0.15) and the Open Dynamics Engine.

## Other builds of the same code family

- The Call of Duty 4 Xbox 360 debug builds (2007), whose PDB files and link maps name the shared engine code, its types and
  members, and give the order of the object files.
- The Call of Duty: Black Ops dedicated server symbol files, which name later versions of the same shared files.
- The Call of Duty 2 version of this tool, the predecessor of this program.
