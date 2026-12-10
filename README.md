# cod4map

A source reconstruction of `cod4map.exe`, the map compiler of the Call of Duty 4 mod tools (32-bit Windows console program, linked
2007-11-28). It turns a `.map` file into the BSP: brush and patch processing, portals and visibility, triangle surfaces and their
tessellation, merging and collision data, shadow and light-grid input, lightmap layout and the output files. The source is written
so that Visual C++ 2005 reproduces the original program.

This project is not affiliated with or endorsed by Activision, Infinity Ward, id Software, ZeniMax or Microsoft.
"Call of Duty" and "Quake" are trademarks of their respective owners and are used here only to describe what the code is.
No game data, no original binary and no Microsoft software is part of this repository.

## Status

- **81 of 81** translation units compile and link into the image.
- Every function of the image is identical to the original in code, relocations and data; the whole image is compared, not a sample.
- The linked image is **byte-identical** to the original `cod4map.exe` (1,257,472 bytes), SHA-256
  `cee66388a6f43a97bbd7dbda2ea39f50a9c0ba2def396ed4927f6546829f1cb4`, once the link-time stamp fields (PE time stamp, debug
  directory time stamp, CodeView GUID and age) and the PE checksum derived from them are set to the recorded values. Everything else,
  including the Rich header, comes from compiling and linking.
- Byte identity proves the compiled image, not the source text: where several spellings compile to the same bytes, the spelling is
  not evidence about the original. See [docs/KNOWN_DIFFERENCES.md](docs/KNOWN_DIFFERENCES.md) and
  [docs/INFERRED_NAMES.md](docs/INFERRED_NAMES.md).

## Requirements

- Windows and Python 3.9 or later (standard library only).
- Visual C++ 2005 (VC8) with the compiler `cl.exe` 14.00.50727.762 and `link.exe` 8.00.50727.762, and its static debug runtime.
- Windows Server 2003 R2 Platform SDK (March 2006): headers, import libraries and `mt.exe`.
- DirectX SDK (June 2007): headers and `d3dx9.lib`.
- Every tool and library file the build uses is SHA-256 pinned in `build/cod4map.json`; other versions are refused.
- The original image contains the path `C:\Program Files\Microsoft Visual Studio 8\VC\include\xdebug`, so the build needs the compiler
  headers at that path. If the folder is missing, the build creates a directory junction there for the length of the run and removes
  it afterwards; that needs a prompt that may write to `C:\Program Files`.

## Building

```bat
python -I build\build.py --vc <VC folder> --sdk <Platform SDK folder> --dxsdk <DirectX SDK folder>
```

The three folders can also be given as the environment variables `COD4MAP_VC`, `COD4MAP_SDK` and `COD4MAP_DXSDK`. The defaults are
`C:\Program Files\Microsoft Visual Studio 8\VC`, `C:\Program Files\Microsoft Platform SDK` and
`C:\Program Files\Microsoft DirectX SDK (June 2007)`.

The build runs from any working directory and any location of the repository. It compiles the 81 units listed in `build/cod4map.json`
(about fifteen seconds), links them, embeds the manifest, sets the stamp fields and prints the SHA-256 of `build/out/cod4map.exe`.
The last line is `IDENTICAL to the original image` when the file equals the original. The program is never run. `build/out/` also
receives the compiler and linker logs, the link map and the PDB.

## Layout

```text
src/        the reconstruction
            cod2map/     the map compiler (map parsing, brushes, BSP, portals, visibility, triangle surfaces, lightmaps, output)
            common/      shared tool code (windings, BSP file I/O, primary lights, texture vectors, threads)
            libs/        command line and file helper library
            src/         engine-side shared code (universal, qcommon, win32, xanim) and the ODE subset
            third_party/ zlib 1.1.4 and minizip 0.15 with the studio's changes
build/      build.py and cod4map.json (units, flags, link line, pinned tool chain, recorded stamp values)
docs/       known differences, evidence, inferred names
```

## Third-party code

zlib 1.1.4, minizip 0.15 and the subset of the Open Dynamics Engine used for mass and matrix code keep their own licences and
headers; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Files derived from the id Software Quake III Arena, Return to Castle
Wolfenstein and Wolfenstein: Enemy Territory sources keep their original headers.

## License

See `COPYING` and `THIRD_PARTY_NOTICES.md`.

## Credits

- Reconstruction by Jane.
- Published by Rose.
