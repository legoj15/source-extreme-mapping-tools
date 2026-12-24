#ifndef VISIBILITY_GPU_H
#define VISIBILITY_GPU_H

#include "raytrace_shared.h"

//-----------------------------------------------------------------------------
// Visibility matrix structures (vismat.cpp, docs/vrad_visibility_matrix.md)
// Shared between Host (C++) and Device (CUDA/OptiX)
//-----------------------------------------------------------------------------

// What the walk down the patch trees reads of a CPatch, packed: the walk is
// mostly cache misses, and a CPatch is 288 bytes. The kernel makes its rays
// from the same array.
struct GPUVisPatch {
  float3_t origin;
  float area;
  float3_t normal;
  float planeDist;
  int child1;        // index into g_Patches, -1 = none
  int child2;        // index into g_Patches, -1 = none
  int ndxNextParent; // index into g_Patches, -1 = none
  int faceNumber;
};

// One ray of the matrix: does the shooter see the receiver?
struct GPUPatchPair {
  int shooter;
  int receiver;
};

#endif // VISIBILITY_GPU_H
