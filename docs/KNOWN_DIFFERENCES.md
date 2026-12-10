# Known differences and limits

The stamped image has **zero differing, added or missing bytes** compared with the original `cod4map.exe` from the Call of Duty 4
mod tools: **1,257,472 bytes**, SHA-256 `cee66388a6f43a97bbd7dbda2ea39f50a9c0ba2def396ed4927f6546829f1cb4`. All 81 of 81 translation
units, and with them every function, agree with the original in instruction bytes, relocations and data.

## Metadata that changes with each link

A fresh link writes a new time stamp and CodeView identity. `build/build.py` sets these fields to the values of the original image,
which are recorded in `build/cod4map.json`, and recomputes the PE checksum over the result:

| Field | Original value |
| --- | --- |
| COFF time stamp and debug directory time stamp | `0x474DC80A` (2007-11-28 19:56:58 UTC) |
| CodeView (RSDS) GUID | `260b9eaf-da2b-4770-99ab-5ba1101f7ffd` |
| PDB age | 4 |
| PE checksum | `0x00135E60`, computed over the stamped image |

The original PDB path, `c:\trees\cod3-pc\cod3-modtools\public\bin\cod4map.pdb`, is given to the linker (`/PDBALTPATH`). Headers,
sections, instructions, constants, initialised data, imports, padding and the Rich header otherwise come from ordinary compilation and
linking; the build never patches code or data.

## What is a choice

- With `/Od`, Visual C++ 2005 lays out local variables in an order that depends on their names. For 205 functions the local variable
  names are therefore the set of natural names that reproduces the original frame; where the original names are unknown they are
  choices, not recovered names. They are listed in [INFERRED_NAMES.md](INFERRED_NAMES.md). In a minority of these functions (mostly
  in the triangle-surface code) the layout rule leaves so few spellings that a local variable keeps a short or only loosely
  descriptive name; each such name was checked by compiling and comparing the unit.
- A few unreferenced structure members and file-level variables have no surviving name and are named by role.
- Functions that the original program contains but nothing calls (dead code) are reconstructions of plausible code and are marked in
  the source with a comment saying so.
- Where several spellings compile to identical bytes, the spelling in the source is one of them; it is not a claim about the
  original text.

- `GetRotatedBounds` (`src/universal/com_math.cpp`) selects the minimum or maximum bound by adding a byte offset (0 or
  `sizeof( vec3_t )`) to the bounds pointer. The compiled function computes `offset = sign set ? 12 : 0` once per axis element and
  then addresses `base + offset` and `base + 12 - offset`. Seven natural spellings were compiled and compared (nested loop with a
  `lo`/`hi` pointer pair, a `side` index into `baseBounds[2]`, flat float indexing with an offset of 0 or 3, and unrolled variants of
  each); all of them change the instruction bytes. The byte-offset spelling is the only one found that reproduces the original code.

## Repeating the comparison

```text
python -I build\build.py --vc <VC folder> --sdk <Platform SDK folder> --dxsdk <DirectX SDK folder>
```

The build prints the SHA-256 of the stamped image and compares it with the value above. To see which bytes a link changes, compare
`build/out/cod4map_unstamped.exe` with any other build of the same sources: only the fields in the table differ.
