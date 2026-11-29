//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose: drawn, opaque world geometry (detail faces and displacements) as
//          conservative occluders in the portal flow (-occluders, issue #98).
//          The rules and the proofs are in docs/vvis_occluders.md.
//
//=============================================================================//
#ifndef VVIS_OCCLUDERS_H
#define VVIS_OCCLUDERS_H
#pragma once

// vis.h has no include guard, so this header does not include it: the
// files that use it include vis.h first.
struct visvec_t;

// -occluders: set by the command line; Occluders_Init turns it off again when
// the BSP holds nothing it can use.
extern bool g_bOccluders;

// Builds the occluder tables from the loaded BSP (faces, displacements, leaves,
// materials through the game's file system) and the loaded portal file. Call
// after LoadPortals. dumpPath (may be NULL) gets the list of the faces used, for
// .agents/scripts/vvis_occluder_check.py.
void Occluders_Init(const char *dumpPath);

// True when drawn opaque geometry blocks, in both directions, every straight
// line that crosses the source window S, the window W on the portal into
// `cluster` and then the target window T on a portal out of `cluster`, so the
// flow need not mark T or go on past it. W is S itself on the first step out
// of the base portal's cluster. Thread safe, and a pure function of its
// arguments: the result never depends on the order or the thread.
bool Occluders_Block(int cluster, const visvec_t *S, int ns, const visvec_t *W,
                     int nw, const visvec_t *T, int nt);

// Prints how many target windows the occluders dropped in the last flow.
void Occluders_Report(void);

#endif // VVIS_OCCLUDERS_H
