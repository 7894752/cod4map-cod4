# Inferred names

The binary carries no symbol table. A name is taken from the strongest witness available, in this order:

1. **Published source.** Functions, types and variables that descend from Quake III Arena, Return to Castle Wolfenstein /
   Enemy Territory, zlib or minizip keep the published spelling.
2. **Strings in `cod4map.exe`.** Assertion texts name variables, members and expressions; error and progress messages name
   routines; assertion paths give the file names.
3. **Symbols of related original builds.** The Call of Duty 4 Xbox 360 debug builds (2007) carry a PDB and link map with
   function, type and member names for the shared engine code; the Black Ops dedicated server PDB names later versions of the same
   files; the Call of Duty 2 tools, whose source is public, show the earlier form of the map compiler.
4. **Descriptive names.** Code without any surviving witness is named after what it does, in the style of the surrounding
   Quake / Call of Duty code.

A spelling found in a sibling build is evidence for the name, not proof that this binary used it.

## Names chosen without evidence

| Name | Unit | Role |
| --- | --- | --- |
| `g_gridFile` | `cod2map/map.cpp` | lightgrid_sky output FILE* |
| `mapCount` | `cod2map/map.cpp` | loaded source map count |
| `gridFile` | `cod2map/map.cpp` | lightgrid_volume output FILE* |
| `s_mapInfo` | `cod2map/map.cpp` | loaded source map info table |
| `simpleVerts` | `cod2map/tris.cpp` | AssemblyGlobals (simpleVerts + contexts[2]) |
| `numSelfTJuncs` | `cod2map/tris.cpp` | self-tjunction counter printed in EmitGeometry |
| `AssemblyGlobals::reserved` | `cod2map/tris.cpp` | 8-byte unreferenced gap between simpleVerts and contexts[2] in AssemblyGlobals |
| `TriGlobals::reserved` | `cod2map/tris.cpp` | 4-byte unreferenced field between unmergeableVertCount and degenerateTriCount; the sibling CoD2 tool has a field at the same place |

## Local variable names that follow the compiler frame

Visual C++ 2005 with `/Od` allocates stack slots for locals in the order of a hash of their names. For the functions below the
original local names are not recoverable; the names in the source are natural choices (in the style of the surrounding code)
that give the original frame layout. Names that a PDB provides are used as they are. Functions by unit:

- `cod2map/brush.cpp`: `AddBevelSide`, `AddBrushPoint`, `AddCapsulePoint`, `AllocBrush`, `BrushContainsPoints`, `BrushOnPlaneSide`, `BrushToPoints`, `ClipBrush`, `CopyBrush`, `CopyBrushCollisionSides`, `CreateBrushCollisionWindings`, `CreateBrushWindings`, `CullSidePoints`, `RemoveRedundantCollisionSides`, `RemoveTinyBrushSides`, `SplitBrush`, `WindingIsTiny`
- `cod2map/brush_sides.cpp`: `ClipBrushSides`, `ClipWindingAgainstOpaqueBrush`, `ClipWindingToOpaqueBrushes`, `WindingHasUnoccludedFragment`
- `cod2map/bsp.cpp`: `Bspinfo`, `PrintSlowEntity`, `ProcessModels`, `ProcessWorldModel`
- `cod2map/collision.cpp`: `AddCollisionSurfaces`, `ComparePartitionsByMaterial`, `EmitCollisionTris`, `FindCollideBoxListSplit`, `ForEachTriPartition`, `PartitionTriArray`
- `cod2map/errors.cpp`: `PrintMapError`
- `cod2map/facebsp.cpp`: `SelectSplitPlaneNumSweep`
- `cod2map/fixedpoint.cpp`: `FixedTriangleCross`, `FixedWindingDistanceBounds`
- `cod2map/leakfile.cpp`: `FloodLeakDistance_r`
- `cod2map/lightmaps.cpp`: `AllocBestFitBlock`, `DebugLightmapRect`
- `cod2map/map.cpp`: `BevelShaderForNormal`, `CheckSourceMapTimes`, `CloseGridFile`, `GetMapFileTime`, `ParseBrush`, `ParseSideMaterial`, `ProcessLightGridBrush`
- `cod2map/map_parse.c`: `UpdatePrefabColors`
- `cod2map/map_reflection_probe.cpp`: `AddReflectionProbe`, `BestReflectionNeighbor`, `ClosestReflectionProbe`, `DebugReflectionProbePixels`, `FillEmptyCellReflectionProbes`, `ReflectionPortalArea`, `ReflectionProbeForVertices`, `ReflectionTriangleArea`
- `cod2map/materials.cpp`: `LoadMaterial`, `Material_FindLayeredTechniqueSet`, `Material_GetLayerLimit`, `ReadTechniqueName`
- `cod2map/mesh.c`: `GuessMeshPlane`
- `cod2map/patch.cpp`: `AveragePatchVertexPositions`, `ConvertPatchColorToAlpha`, `ParsePatch`, `PatchGroupCompare`, `TriangulatePatch`
- `cod2map/portals.cpp`: `CellPortalPlaneForLeaf`, `WriteDebugPortalBrush`
- `cod2map/primarylights.cpp`: `AssignSurfacePrimaryLight`, `AssignTriSurfPrimaryLights`, `CollectPrimaryLightSurfaces`, `CullWindingFromLightRegionHull`, `DescribePrimaryLight`, `ParseSunPrimaryLight`, `PrimaryLightAffectsPoint`, `PrimaryLightLess`, `PrimaryLightSurfaceBounds`
- `cod2map/surface.cpp`: `CompareDrawSurfs`, `DrawSurfaceForSide`, `WriteSideToPolyFile`
- `cod2map/tris.cpp`: `AdjustTriangleUVs_r`, `ApplyTriangleUVOffsets`, `BuildTriSurfLightmapGroups`, `CheckTriangleUVCompatibility`, `ClassifyTriVertsByAxis`, `CoalesceAllTriSurfs`, `CompareTriVertRemaps`, `CompareTrisBySubgroup`, `DeriveTextureVectors`, `EmitTriVerts`, `FindAllTriSurfSunShadowCasters`, `FixAllTriSurfTJunctions`, `FormatLayeredMaterialNames`, `GetTriLayerBlendWeight`, `ImproveAnswer`, `LUBackSubstitution`, `LabelSoupTriGroups`, `MatchTexCoordsWithOffset`, `MatchVertWithUVOffset`, `MergeConcaveTriSurfs`, `PartitionSoup_r`, `PointIsOnWindingPlane`, `ReplaceTriSurfListHead`, `SelectSurfaceTextureTriangle`, `SplitTriSurf_r`, `TexCoordsMatchAtPoint`, `TriRecordNormalLength`, `TriSurfsShareGridCell`, `TriVertexMatchesVectors`, `Tris_FindWindings`, `Tris_WindingFromBrushSide`, `WindingProjectionExceedsSpan`
- `cod2map/tris_coalesce.cpp`: `BuildCoalesceTree_r`, `CanMergeCoalesceSurfs`, `ChopCoalesceSurf`
- `cod2map/tris_combinelayers.cpp`: `CanCombineTriDescriptors`, `CompareTriDescPairs`, `CountTriGroup`, `MergeLayeredTriRecords`
- `cod2map/tris_gridtree.cpp`: `BuildGridTree_r`
- `cod2map/tris_lightmap.cpp`: `CollectLightmapPlanePoints`, `CompareMaterialLightmapCosts`, `FindLightmapReclaimRectangle`, `FinishTriSurfLightmapGroups`, `LightmapProjectedEdgesConflict`, `LightmapSurfsConflict`, `MarkLightmapBoundsUsed`, `ReclaimUnusedLightmapSpace`, `SortLightmapSurfList`, `SortMaterialLightmapSurfs`, `TryMergeClippedLightmapSurfs`, `TryMergeCoplanarLightmapSurfs`, `TryMergeLightmapSurfPair`, `ValidateLightmapShift`
- `cod2map/tris_mergeconcave.cpp`: `CanRemoveWindingPoint`, `CompareTriSurfsForMerge`, `EdgeCrossesWinding`, `RemoveTriSurfNotches`, `SegmentsCross2D`, `SimplifyMergedTriSurf`
- `cod2map/tris_mergeverts.cpp`: `HashVert`, `SnapWindingToMergedVerts`
- `cod2map/tris_sunshadow.cpp`: `FindSurfaceSunShadowCasters`, `SunShadowTraceSurface`, `WindingContainsCoplanarPointEpsilon`
- `cod2map/tris_tesselate.cpp`: `FindSelfTJuncs`, `PointCornerDistance`, `TesselateTriSurf`
- `cod2map/tris_tjunc.cpp`: `AddTJuncEdge`, `AddTJuncLine`, `FindTJuncLineInGrid`, `FixTJunctionsInBounds_r`, `MergeTJuncPoint`, `TJuncGridCell`, `TJuncLineDistSq`
- `cod2map/visflow.cpp`: `BasePortalVis`
- `cod2map/writebsp.cpp`: `BeginBrushModel`, `BeginPhysicsModel`, `EndModel`, `EntityContainsBox`, `SetPhysicsInertia`
- `common/bspfile.cpp`: `CopyLeafsLump_Version14`, `PrintLumpUsage`, `WriteBSPFile`
- `common/poly2d.cpp`: `Split2dPolyAlongAxis`
- `common/polylib.cpp`: `ColinearEdge`, `ColinearEdge2D`, `PointsBehindPlane`, `PointsInFrontOfPlane`, `RemoveColinearPoints`, `WindingContainsAnyPoint`, `WindingContainsWinding`, `WindingEdgeSeparates`, `WindingFromPoints`, `WindingIsOnPlane`, `WindingMinimumWidth`
- `common/primarylights_region.cpp`: `AddLightRegionWinding`, `BuildLightRegionHullWindings`, `BuildLightRegionHullWork`, `ClipLightRegionFaceToCone`, `CollectLightRegionFacePoints`, `CollectLightRegionHullPoints`, `GetLightRegionHullWindings`, `IntersectLightRegionSlabs`, `LightRegionHullVolume`, `LightRegionWindingVolume`, `SelectLightRegionHullAxis`
- `common/texturevecs.cpp`: `QuakeTextureVecs`
- `libs/cmdlib/cmdlib.cpp`: `ReplaceDirectoryInPath`, `SetQdirFromPath`
- `src/physics/ode/src/matrix.cpp`: `dFactorCholesky3`, `dInvertPDMatrix3`, `dSolveCholesky3`
- `src/universal/assertive.cpp`: `DoStackTrace`
- `src/universal/com_files.cpp`: `FS_MakeReadOnly`, `FS_NormalizeGameDir`
- `src/universal/com_math.cpp`: `ClosestApproachOfTwoLines`, `ClosestPointOnConicSectionOfSphereToPoint`, `DistanceFromConeToPoint`, `DistanceFromConicSectionOfSphereToPoint`, `ProjectedWindingSegmentFractionToEdge`, `QuatEigenTrace`, `UniformPointsInCircle`, `UniformPointsOnHemisphere`, `UniformPointsOnSphere`
- `src/universal/tangentspace.cpp`: `TangentSpace_CornerAngles`
- `src/win32/win_shared.cpp`: `Sys_RemoveDirTree`
