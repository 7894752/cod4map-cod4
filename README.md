# cod4map — Call of Duty 4: Modern Warfare Map Compiler (Byte-Identical Source)

Compiles with Visual C++ 2005 (8.0) to the exact bytes of the original `cod4map.exe`, with the metadata stamp described below.

A source reconstruction of `cod4map.exe`, the map compiler (brush and patch processing, BSP tree, portals and visibility, triangle
surfaces and their tessellation, merging and collision data, shadow and light-grid input, lightmap layout and the output files) that
shipped with the Call of Duty 4: Modern Warfare mod tools (linked 2007-11-28). The source is written so that Microsoft Visual C++ 2005
reproduces the original machine code and layout.

This project is not affiliated with or endorsed by Activision, Infinity Ward, id Software, ZeniMax or Microsoft.
"Call of Duty" and "Quake" are trademarks of their respective owners and are used here only to describe what the code is.
No game data, no original binary and no Microsoft software is part of this repository.

## Status

- **81 of 81** translation units compile and link into the image; every function of the image is identical to the original in code,
  relocations and data.
- The program links normally. The build then sets the recorded link-time stamp fields (PE time stamp, debug directory time stamp,
  CodeView GUID and age, and the PE checksum derived from them). The result is **byte-identical** to the original: 1,257,472 bytes,
  SHA-256 `cee66388a6f43a97bbd7dbda2ea39f50a9c0ba2def396ed4927f6546829f1cb4`. Code, data, imports, layout and the Rich header come
  from compilation and linking; the stamp changes only the metadata fields.
- Byte identity proves the compiled image, not the source text: where several spellings compile to the same bytes, the choice among
  them is not evidence about the original.

Details: [docs/KNOWN_DIFFERENCES.md](docs/KNOWN_DIFFERENCES.md). The C/C++ runtime, zlib, minizip and the ODE subset are accounted for
separately from the project count.

## Requirements

- Windows and Python 3.9 or later (standard library only).
- Visual C++ 2005: `cl.exe` 14.00.50727.762 and `link.exe` 8.00.50727.762, with its static debug runtime.
- Windows Server 2003 R2 Platform SDK (March 2006): headers, import libraries and `mt.exe`.
- DirectX SDK (June 2007): headers and `d3dx9.lib`.
- Every tool and library file the build uses is SHA-256 pinned in `build/cod4map.json`; other versions are refused.
- The original image contains the path `C:\Program Files\Microsoft Visual Studio 8\VC\include\xdebug`, so the build needs the compiler
  headers at that path. If the folder is missing, the build creates a directory junction there for the length of the run and removes
  it afterwards; that needs a prompt that may write to `C:\Program Files`.

## Build

```bat
python -I build\build.py --vc <VC folder> --sdk <Platform SDK folder> --dxsdk <DirectX SDK folder>
```

The three folders can also be given as the environment variables `COD4MAP_VC`, `COD4MAP_SDK` and `COD4MAP_DXSDK`. The defaults are
`C:\Program Files\Microsoft Visual Studio 8\VC`, `C:\Program Files\Microsoft Platform SDK` and
`C:\Program Files\Microsoft DirectX SDK (June 2007)`. The build runs from any working directory and any location of the repository.
It compiles the 81 units listed in `build/cod4map.json` (about fifteen seconds), links them, embeds the manifest, sets the stamp
fields and prints the SHA-256 of `build/out/cod4map.exe`; the last line is `IDENTICAL to the original image` when the file equals the
original. It never runs the resulting program. `build/out/` also receives the compiler and linker logs, the link map and the PDB.

## Binaries

This repository contains no executables. The program it rebuilds is the original `cod4map.exe` from the Call of Duty 4 mod tools;
if you just need the tool, use the official mod tools.

## How the match is established

Each function is compiled with the original compiler and measured flags. Its instruction bytes, relocation targets, jump tables and
C++ exception-handling contributions must agree with the original. The complete linked image is then compared byte for byte,
including headers, data, imports and padding. The per-function checks used private tooling; the standalone build needs only the
source in `src/` and the manifest in `build/cod4map.json`. Where several spellings give identical bytes, the choice among them is not
evidence about the original source.

## Repository layout

```
src/        the reconstruction (cod2map/ the map compiler, common/ shared tool code, libs/ command line and file helpers,
            src/ engine code: universal, qcommon, win32, xanim and the ODE subset, third_party/ zlib 1.1.4 and minizip 0.15)
build/      build.py, cod4map.json (units, flags, link line, pinned tool chain, recorded stamp values)
docs/       known differences, evidence, inferred names
COPYING     GPLv3 with id Software's additional terms
THIRD_PARTY_NOTICES.md
```

## License

GPL-3.0-or-later with the additional terms id Software applied to its Wolfenstein source releases: see [COPYING](COPYING). Files that
carry id Software's original Quake III Arena header keep it (GPL version 2 or, at your option, any later version), which is used
here under version 3. Third-party code (zlib, minizip, the Open Dynamics Engine subset) is under its own terms: see
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## Credits

- Reconstruction by Jane.
- Published by Rose.

Evidence and sources (details in [EVIDENCE.md](docs/EVIDENCE.md) and [INFERRED_NAMES.md](docs/INFERRED_NAMES.md)):

- id Software: Quake III Arena and the Return to Castle Wolfenstein and Wolfenstein: Enemy Territory source releases, the base of
  the engine family.
- Jean-loup Gailly and Mark Adler (zlib 1.1.4), Gilles Vollant (minizip), Russell L. Smith (Open Dynamics Engine).
- Function and variable names come from strings in the binary, the published sources above and the symbol tables, link maps and
  debug information of other builds of the same game family, wherever the compiled image agrees; the rest are descriptive.

## Ports

This repository is the byte-identical reference build and stays that way. Ports to x64, to modern compilers or to other
platforms are welcome as forks; the hope is that someone takes this on.
