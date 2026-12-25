//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose:
//
// $NoKeywords: $
//
//=============================================================================//
// vis.c

#include "byteswap.h"
#include "collisionutils.h"
#include "ilaunchabledll.h"
#include "loadcmdline.h"
#include "pacifier.h"
#include "stdlib.h"
#include "threads.h"
#include "tier0/icommandline.h"
#include "tier1/strtools.h"
#include "tools_minidump.h"
#include "vis.h"
#include "occluders.h"
#include <cmath>
#include <float.h>
#include <windows.h>

int g_numportals;
int portalclusters;

char inbase[32];

portal_t *portals;
leaf_t *leafs;

byte *uncompressedvis;

byte *vismap, *vismap_p, *vismap_end; // past visfile
int originalvismapsize;

int leafbytes; // (portalclusters+63)>>3
int leaflongs;

int portalbytes, portallongs;

bool fastvis;
bool nosort;

// The merged-window flow (mergeflow.cpp) is the default. -nomergeflow selects
// the exact flow (flow.cpp), which is kept as the reference the default is
// tested against.
bool g_bMergeFlow = true;
int g_nMergeStates = 4;
// The flow option the user typed (the last one), or NULL
static const char *s_pszFlowOption = NULL;
static bool s_bMergeStatesGiven = false;

// -occluders (issue #98, occluders.cpp) reads materials through the game's
// file system, so it needs -game (or -vproject) on the command line.
static bool s_bGameGiven = false;
static char s_szOccluderDump[1024] = "";

// True when the merged-window flow computes the portal visibility: always,
// except with -nomergeflow, with -fast (no flow runs) and with -trace (it runs
// the exact flow on one cluster).
static bool MergeFlowActive(void) {
  return g_bMergeFlow && !fastvis && g_TraceClusterStart < 0;
}

int totalvis;

portal_t *sorted_portals[MAX_MAP_PORTALS * 2];

bool g_bUseRadius = false;
double g_VisRadius = 4096.0f * 4096.0f;

bool g_bLowPriority = false;

//=============================================================================

// The portal geometry is double (vis.h, issue #89). PlaneFromWinding and
// SetPortalSphere compute it with the floating-point model pinned, as flow.cpp
// does. mergeflow.cpp copies each portal's plane and sphere from here.
#pragma float_control(precise, on, push)
#pragma fp_contract(off)

// The plane of a portal's winding, from its first three points as stock does.
// Returns false, with a zero plane, when neither those nor the whole polygon
// give a normal (a winding with all its points on one line).
//
// VBSP now and then writes a portal whose first two points coincide or whose
// first three lie on one line (3 portals in the 11 maps measured for issue
// #110, one of them 930 by 300 units). Stock's formula gives those no normal,
// and a portal without one is closed both ways: BasePortalVis finds nothing in
// front of it and nothing behind it. Such a winding takes the normal of the
// whole polygon instead, the sum of its fan's cross products, which points the
// same way as stock's. The test is on the cross product's length, so one too
// small to have a length (components under about 1e-162, far below what a
// portal file's six decimals can produce) takes the same path; stock's formula
// would have left it a near-zero normal.
bool PlaneFromWinding(winding_t *w, plane_t *plane) {
  const visvec_t &p0 = w->points[0], &p1 = w->points[1], &p2 = w->points[2];
  visvec_t v1 = {p2.x - p1.x, p2.y - p1.y, p2.z - p1.z};
  visvec_t v2 = {p0.x - p1.x, p0.y - p1.y, p0.z - p1.z};
  visvec_t n = {v2.y * v1.z - v2.z * v1.y, v2.z * v1.x - v2.x * v1.z,
                v2.x * v1.y - v2.y * v1.x};
  double radius = sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
  if (radius == 0) {
    for (int i = 1; i + 1 < w->numpoints; i++) {
      const visvec_t &a = w->points[i + 1], &b = w->points[i];
      visvec_t u = {a.x - p0.x, a.y - p0.y, a.z - p0.z};
      visvec_t v = {b.x - p0.x, b.y - p0.y, b.z - p0.z};
      n.x += u.y * v.z - u.z * v.y;
      n.y += u.z * v.x - u.x * v.z;
      n.z += u.x * v.y - u.y * v.x;
    }
    radius = sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
  }
  // Keeps a winding without area from dividing by zero; far too small to bias
  // a real normal.
  double iradius = 1.0 / (radius + DBL_EPSILON);
  plane->normal.x = n.x * iradius;
  plane->normal.y = n.y * iradius;
  plane->normal.z = n.z * iradius;
  plane->dist = p0.x * plane->normal.x + p0.y * plane->normal.y +
                p0.z * plane->normal.z;
  return radius != 0;
}

void SetPortalSphere(portal_t *p) {
  winding_t *w = p->winding;
  visvec_t total = {0, 0, 0};
  for (int i = 0; i < w->numpoints; i++) {
    total.x += w->points[i].x;
    total.y += w->points[i].y;
    total.z += w->points[i].z;
  }
  for (int i = 0; i < 3; i++)
    total[i] /= w->numpoints;

  double bestr = 0;
  for (int i = 0; i < w->numpoints; i++) {
    double dx = w->points[i].x - total.x, dy = w->points[i].y - total.y,
           dz = w->points[i].z - total.z;
    double r = sqrt(dx * dx + dy * dy + dz * dz);
    if (r > bestr)
      bestr = r;
  }
  p->origin = total;
  p->radius = bestr;
}

#pragma float_control(pop)

/*
==================
NewWinding
==================
*/
winding_t *NewWinding(int points) {
  winding_t *w;
  int size;

  if (points > MAX_POINTS_ON_WINDING)
    Error("NewWinding: %i points, max %d", points, MAX_POINTS_ON_WINDING);

  size = (int)(&((winding_t *)0)->points[points]);
  w = (winding_t *)malloc(size);
  memset(w, 0, size);

  return w;
}

//=============================================================================

/*
=============
SortPortals

Sorts the portals from the least complex, so the later ones can reuse
the earlier information.
=============
*/
int PComp(const void *a, const void *b) {
  const portal_t *pa = *(portal_t **)a, *pb = *(portal_t **)b;
  if (pa->nummightsee != pb->nummightsee)
    return pa->nummightsee < pb->nummightsee ? -1 : 1;
  // Equal counts go in file order. qsort is not stable and the flow's result
  // depends on the order (see RunPortalFlowMT), so without this the PVS was
  // only the same from one C runtime to the next by luck.
  return pa < pb ? -1 : (pa > pb ? 1 : 0);
}

// -trace: the portals out of the start cluster, in the order they are flowed.
// Returns how many.
int BuildTracePortals(int clusterStart) {
  leaf_t *leaf = &leafs[clusterStart];
  int count = leaf->portals.Count();
  for (int i = 0; i < count; i++) {
    sorted_portals[i] = leaf->portals[i];
  }
  return count;
}

void SortPortals(void) {
  int i;

  for (i = 0; i < g_numportals * 2; i++)
    sorted_portals[i] = &portals[i];

  // The merged-window flow orders its own work, and nummightsee is 0 there (it
  // skips BasePortalVis).
  if (nosort || MergeFlowActive())
    return;
  qsort(sorted_portals, g_numportals * 2, sizeof(sorted_portals[0]), PComp);

  int ties = 0;
  for (i = 1; i < g_numportals * 2; i++) {
    if (sorted_portals[i]->nummightsee == sorted_portals[i - 1]->nummightsee)
      ties++;
  }
  qprintf("SortPortals: %d of %d portals share a might-see count with the one "
          "before them (those go in file order)\n",
          ties, g_numportals * 2);
}

/*
==============
LeafVectorFromPortalVector
==============
*/
int LeafVectorFromPortalVector(byte *portalbits, byte *leafbits) {
  int i;
  portal_t *p;
  int c_leafs;

  memset(leafbits, 0, leafbytes);

  for (i = 0; i < g_numportals * 2; i++) {
    if (CheckBit(portalbits, i)) {
      p = portals + i;
      SetBit(leafbits, p->leaf);
    }
  }

  c_leafs = CountBits(leafbits, portalclusters);

  return c_leafs;
}

/*
===============
ClusterMerge

Merges the portal visibility for a leaf
===============
*/
void ClusterMerge(int clusternum) {
  leaf_t *leaf;
  //	byte		portalvector[MAX_PORTALS/8];
  byte portalvector[MAX_PORTALS / 4]; // 4 because portal bytes is * 2
  byte uncompressed[MAX_MAP_LEAFS / 8];
  int i, j;
  int numvis;
  portal_t *p;
  int pnum;

  // OR together all the portalvis bits

  memset(portalvector, 0, portalbytes);
  leaf = &leafs[clusternum];
  for (i = 0; i < leaf->portals.Count(); i++) {
    p = leaf->portals[i];
    if (p->status != stat_done)
      Error("portal not done %d %p %p\n", i, p, portals);
    for (j = 0; j < portallongs; j++)
      ((long *)portalvector)[j] |= ((long *)p->portalvis)[j];
    pnum = p - portals;
    SetBit(portalvector, pnum);
  }

  // convert portal bits to leaf bits
  numvis = LeafVectorFromPortalVector(portalvector, uncompressed);

#if 0
	// func_viscluster makes this happen all the time because it allows a non-convex set of portals
	// My analysis says this is ok, but it does make this check for errors in vis kind of useless
	if ( CheckBit( uncompressed, clusternum ) )
		Warning("WARNING: Cluster portals saw into cluster\n");
#endif

  SetBit(uncompressed, clusternum);
  numvis++; // count the leaf itself

  // save uncompressed for PHS calculation
  memcpy(uncompressedvis + clusternum * leafbytes, uncompressed, leafbytes);

  qprintf("cluster %4i : %4i visible\n", clusternum, numvis);
  totalvis += numvis;
}

static int CompressAndCrosscheckClusterVis(int clusternum) {
  int optimized = 0;
  byte compressed[MAX_MAP_LEAFS / 8];
  //
  // compress the bit string
  //
  byte *uncompressed = uncompressedvis + clusternum * leafbytes;
  for (int i = 0; i < portalclusters; i++) {
    if (i == clusternum)
      continue;

    if (CheckBit(uncompressed, i)) {
      byte *other = uncompressedvis + i * leafbytes;
      if (!CheckBit(other, clusternum)) {
        ClearBit(uncompressed, i);
        optimized++;
      }
    }
  }
  int numbytes = CompressVis(uncompressed, compressed);

  byte *dest = vismap_p;
  vismap_p += numbytes;

  if (vismap_p > vismap_end)
    Error("Vismap expansion overflow");

  dvis->bitofs[clusternum][DVIS_PVS] = dest - vismap;

  memcpy(dest, compressed, numbytes);

  // check vis data
  DecompressVis(vismap + dvis->bitofs[clusternum][DVIS_PVS], compressed);

  return optimized;
}

/*
==================
RunPortalFlowMTPath

VVIS's portal flow: RunPortalFlowMT, the stock flow split across all threads,
with its geometry in double (issue #89). It writes its own one-thread PVS at
any thread count; that is no longer Valve's float VVIS bit for bit.
==================
*/
static void RunPortalFlowMTPath(void) {
  int numPortals = g_numportals * 2;

  double t0 = Plat_FloatTime();
  RunPortalFlowMT(numPortals);
  double t1 = Plat_FloatTime();

  long long total = 0;
  for (int i = 0; i < numPortals; i++) {
    total += CountBits(portals[i].portalvis, numPortals);
  }

  Msg("PortalFlow: %lld visible portal pairs (%.1fs)\n", total, t1 - t0);

  int deepest;
  long long peakStack, stackReserve;
  GetPortalFlowDepth(&deepest, &peakStack, &stackReserve);
  qprintf("PortalFlow: deepest chain %d portals, %.1f MB of a thread's %d MB "
          "stack used\n",
          deepest, peakStack / (1024.0 * 1024.0), (int)(stackReserve >> 20));
  qprintf("PortalFlow: %lld branches run by threads with no work item left\n",
          GetPortalFlowTailBranches());
  qprintf("PortalFlow: %lld branches run for an earlier portal by threads "
          "waiting on a later one\n",
          GetPortalFlowEarlierBranches());
}

/*
==================
RunMergeFlowPath

The merged-window flow in mergeflow.cpp writes the same portalvis rows
RunPortalFlowMTPath does.
==================
*/
static void RunMergeFlowPath(void) {
  int numPortals = g_numportals * 2;
  long long guards = 0, rects = 0;

  double t0 = Plat_FloatTime();
  RunMergeFlow(g_nMergeStates, &guards, &rects);
  double t1 = Plat_FloatTime();

  long long total = 0;
  for (int i = 0; i < numPortals; i++) {
    total += CountBits(portals[i].portalvis, numPortals);
  }

  Msg("MergeFlow (%d states): %lld visible portal pairs (%.1fs)\n",
      g_nMergeStates, total, t1 - t0);
  if (guards || rects) {
    Msg("MergeFlow: %lld guard firings, %lld rectangle fallbacks\n", guards,
        rects);
  }
}

/*
==================
CalcPortalVis
==================
*/
void CalcPortalVis(void) {
  int i;

  // fastvis just uses mightsee for a very loose bound
  if (fastvis) {
    for (i = 0; i < g_numportals * 2; i++) {
      portals[i].portalvis = portals[i].portalflood;
      portals[i].status = stat_done;
    }
    return;
  }

  if (MergeFlowActive())
    RunMergeFlowPath();
  else
    RunPortalFlowMTPath();
  if (g_bOccluders)
    Occluders_Report();
}

void CalcVisTrace(void) {
  RunThreadsOnIndividual(g_numportals * 2, true, BasePortalVis);
  // Only the one-way portals out of the start cluster are flowed, by the same
  // recursion as the PVS. The chain dumped is the first one found, so it can
  // differ between runs unless -threads 1 is given.
  RunPortalFlowMT(BuildTracePortals(g_TraceClusterStart));
}

/*
==================
AllocMergePortalVis

The merged-window flow floods in double on its own and never reads
portalfront or portalflood, so the BasePortalVis pass (O(N^2) time, about
2 * N^2 / 8 bytes for those two rows) is skipped. All that is needed is the
final row per portal, which the flow overwrites. portalfront and portalflood
stay NULL; SortPortals does not sort for this flow, and ClusterMerge reads only
portalvis and status.
==================
*/
static void AllocMergePortalVis(void) {
  for (int i = 0; i < g_numportals * 2; i++) {
    portals[i].portalvis = (byte *)calloc(1, portalbytes);
    if (!portals[i].portalvis)
      Error("Out of memory allocating the visibility row of portal %d\n", i);
  }
}

/*
==================
CalcVis
==================
*/
void CalcVis(void) {
  int i;

  if (MergeFlowActive()) {
    AllocMergePortalVis();
  } else {
    RunThreadsOnIndividual(g_numportals * 2, true, BasePortalVis);
  }

  SortPortals();

  CalcPortalVis();

  //
  // assemble the leaf vis lists by oring the portal lists
  //
  for (i = 0; i < portalclusters; i++) {
    ClusterMerge(i);
  }

  int count = 0;
  // Now crosscheck each leaf's vis and compress
  for (i = 0; i < portalclusters; i++) {
    count += CompressAndCrosscheckClusterVis(i);
  }

  Msg("Optimized: %d visible clusters (%.2f%%)\n", count,
      count * 100.0 / totalvis);
  Msg("Total clusters visible: %i\n", totalvis);
  Msg("Average clusters visible: %i\n", totalvis / portalclusters);
}

/*
============
LoadPortals
============
*/
void LoadPortals(char *name) {
  int i, j;
  portal_t *p;
  leaf_t *l;
  char magic[80];
  int numpoints;
  winding_t *w;
  int leafnums[2];
  plane_t plane;
  int numNoArea = 0;

  FILE *f;

  f = fopen(name, "r");

  if (!f)
    Error("LoadPortals: couldn't read %s\n", name);

  if (fscanf(f, "%79s\n%i\n%i\n", magic, &portalclusters, &g_numportals) != 3)
    Error("LoadPortals %s: failed to read header", name);
  if (stricmp(magic, PORTALFILE))
    Error("LoadPortals %s: not a portal file", name);

  Msg("%4i portalclusters\n", portalclusters);
  Msg("%4i numportals\n", g_numportals);

  if (g_numportals * 2 >= MAX_PORTALS) {
    Error("The map overflows the max portal count (%d of max %d)!\n",
          g_numportals, MAX_PORTALS / 2);
  }

  // these counts should take advantage of 64 bit systems automatically
  leafbytes = ((portalclusters + 63) & ~63) >> 3;
  leaflongs = leafbytes / sizeof(long);

  portalbytes = ((g_numportals * 2 + 63) & ~63) >> 3;
  portallongs = portalbytes / sizeof(long);

  // each file portal is split into two memory portals
  portals = (portal_t *)malloc(2 * g_numportals * sizeof(portal_t));
  memset(portals, 0, 2 * g_numportals * sizeof(portal_t));

  leafs = (leaf_t *)malloc(portalclusters * sizeof(leaf_t));
  memset(leafs, 0, portalclusters * sizeof(leaf_t));

  originalvismapsize = portalclusters * leafbytes;
  uncompressedvis = (byte *)malloc(originalvismapsize);

  vismap = vismap_p = dvisdata;
  dvis->numclusters = portalclusters;
  vismap_p = (byte *)&dvis->bitofs[portalclusters];

  vismap_end = vismap + MAX_MAP_VISIBILITY;

  for (i = 0, p = portals; i < g_numportals; i++) {
    if (fscanf(f, "%i %i %i ", &numpoints, &leafnums[0], &leafnums[1]) != 3)
      Error("LoadPortals: reading portal %i", i);
    if (numpoints > MAX_POINTS_ON_WINDING)
      Error("LoadPortals: portal %i has too many points", i);
    if (numpoints < 3)
      Error("LoadPortals: portal %i has %i points; a portal needs at least 3",
            i, numpoints);
    // >=: a cluster index equal to the count would index one past leafs
    if ((unsigned)leafnums[0] >= (unsigned)portalclusters ||
        (unsigned)leafnums[1] >= (unsigned)portalclusters)
      Error("LoadPortals: reading portal %i", i);

    w = p->winding = NewWinding(numpoints);
    w->numpoints = numpoints;

    for (j = 0; j < numpoints; j++) {
      double v[3];
      int k;

      // the windings keep the parsed doubles, unrounded (issue #89)
      if (fscanf(f, "(%lf %lf %lf ) ", &v[0], &v[1], &v[2]) != 3)
        Error("LoadPortals: reading portal %i", i);
      for (k = 0; k < 3; k++)
        w->points[j][k] = v[k];
    }
    fscanf(f, "\n");

    // calc plane
    if (!PlaneFromWinding(w, &plane)) {
      if (++numNoArea <= 5)
        Warning("WARNING: portal %i between clusters %i and %i has no area; "
                "nothing is seen through it\n",
                i, leafnums[0], leafnums[1]);
    }

    // create forward portal
    l = &leafs[leafnums[0]];
    l->portals.AddToTail(p);

    p->winding = w;
    p->plane.normal.x = -plane.normal.x;
    p->plane.normal.y = -plane.normal.y;
    p->plane.normal.z = -plane.normal.z;
    p->plane.dist = -plane.dist;
    p->leaf = leafnums[1];
    SetPortalSphere(p);
    p++;

    // create backwards portal
    l = &leafs[leafnums[1]];
    l->portals.AddToTail(p);

    p->winding = NewWinding(w->numpoints);
    p->winding->numpoints = w->numpoints;
    for (j = 0; j < w->numpoints; j++) {
      p->winding->points[j] = w->points[w->numpoints - 1 - j];
    }

    p->plane = plane;
    p->leaf = leafnums[0];
    SetPortalSphere(p);
    p++;
  }
  if (numNoArea > 5)
    Warning("WARNING: %i portals have no area\n", numNoArea);

  fclose(f);
}

/*
================
CalcPAS

Calculate the PAS (Potentially Audible Set)
by ORing together all the PVS visible from a leaf
================
*/
void CalcPAS(void) {
  int i, j, k, l, index;
  int bitbyte;
  long *dest, *src;
  byte *scan;
  int count;
  byte uncompressed[MAX_MAP_LEAFS / 8];
  byte compressed[MAX_MAP_LEAFS / 8];

  Msg("Building PAS...\n");

  count = 0;
  for (i = 0; i < portalclusters; i++) {
    scan = uncompressedvis + i * leafbytes;
    memcpy(uncompressed, scan, leafbytes);
    for (j = 0; j < leafbytes; j++) {
      bitbyte = scan[j];
      if (!bitbyte)
        continue;
      for (k = 0; k < 8; k++) {
        if (!(bitbyte & (1 << k)))
          continue;
        // OR this pvs row into the phs
        index = ((j << 3) + k);
        if (index >= portalclusters)
          Error("Bad bit in PVS"); // pad bits should be 0
        src = (long *)(uncompressedvis + index * leafbytes);
        dest = (long *)uncompressed;
        for (l = 0; l < leaflongs; l++)
          ((long *)uncompressed)[l] |= src[l];
      }
    }
    for (j = 0; j < portalclusters; j++) {
      if (CheckBit(uncompressed, j)) {
        count++;
      }
    }

    //
    // compress the bit string
    //
    j = CompressVis(uncompressed, compressed);

    dest = (long *)vismap_p;
    vismap_p += j;

    if (vismap_p > vismap_end)
      Error("Vismap expansion overflow");

    dvis->bitofs[i][DVIS_PAS] = (byte *)dest - vismap;

    memcpy(dest, compressed, j);
  }

  Msg("Average clusters audible: %i\n", count / portalclusters);
}

static void GetBoundsForFace(int faceID, Vector &faceMin, Vector &faceMax) {
  ClearBounds(faceMin, faceMax);
  dface_t *pFace = &dfaces[faceID];
  int i;
  for (i = pFace->firstedge; i < pFace->firstedge + pFace->numedges; i++) {
    int edgeID = dsurfedges[i];
    if (edgeID < 0) {
      edgeID = -edgeID;
    }
    dedge_t *pEdge = &dedges[edgeID];
    dvertex_t *pVert0 = &dvertexes[pEdge->v[0]];
    dvertex_t *pVert1 = &dvertexes[pEdge->v[1]];
    AddPointToBounds(pVert0->point, faceMin, faceMax);
    AddPointToBounds(pVert1->point, faceMin, faceMax);
  }
}

// FIXME: should stick this in mathlib
static float GetMinDistanceBetweenBoundingBoxes(const Vector &min1,
                                                const Vector &max1,
                                                const Vector &min2,
                                                const Vector &max2) {
  if (IsBoxIntersectingBox(min1, max1, min2, max2)) {
    return 0.0f;
  }

  Vector axisDist;
  int i;
  for (i = 0; i < 3; i++) {
    if (min1[i] <= max2[i] && max1[i] >= min2[i]) {
      // the intersection in this dimension.
      axisDist[i] = 0.0f;
    } else {
      float dist1, dist2;
      dist1 = min1[i] - max2[i];
      dist2 = min2[i] - max1[i];
      axisDist[i] = dist1 > dist2 ? dist1 : dist2;
      Assert(axisDist[i] > 0.0f);
    }
  }

  float mag = axisDist.Length();
  Assert(mag > 0.0f);
  return mag;
}

static float CalcDistanceFromLeafToWater(int leafNum) {
  byte uncompressed[MAX_MAP_LEAFS / 8];

  int j, k;

  // If we know that this one doesn't see a water surface then don't bother
  // doing anything.
  if (((dleafs[leafNum].contents & CONTENTS_TESTFOGVOLUME) == 0) &&
      (dleafs[leafNum].leafWaterDataID == -1))
    return 65535; // FIXME: make a define for this.

  // First get the vis data..
  int cluster = dleafs[leafNum].cluster;
  if (cluster < 0)
    return 65535; // FIXME: make a define for this.

  DecompressVis(&dvisdata[dvis->bitofs[cluster][DVIS_PVS]], uncompressed);

  float minDist = 65535.0f; // FIXME: make a define for this.

  Vector leafMin, leafMax;

  leafMin[0] = (float)dleafs[leafNum].mins[0];
  leafMin[1] = (float)dleafs[leafNum].mins[1];
  leafMin[2] = (float)dleafs[leafNum].mins[2];
  leafMax[0] = (float)dleafs[leafNum].maxs[0];
  leafMax[1] = (float)dleafs[leafNum].maxs[1];
  leafMax[2] = (float)dleafs[leafNum].maxs[2];

  /*
          CUtlVector<listplane_t> temp;

          // build a convex solid out of the planes so that we can get at the
     triangles. for( j = dleafs[i].firstleafbrush; j < dleafs[i].firstleafbrush
     + dleafs[i].numleafbrushes; j++ )
          {
                  dbrush_t *pBrush = &dbrushes[j];
                  for( k = pBrush->firstside; k < pBrush->firstside +
     pBrush->numsides; k++ )
                  {
                          dbrushside_t *pside = dbrushsides + k;
                          dplane_t *pplane = dplanes + pside->planenum;
                          AddListPlane( &temp, pplane->normal[0],
     pplane->normal[1], pplane->normal[2], pplane->dist );
                  }
                  CPhysConvex *pConvex = physcollision->ConvexFromPlanes( (float
     *)temp.Base(), temp.Count(), VPHYSICS_MERGE ); ConvertConvexToCollide(
     &pConvex, temp.RemoveAll();
          }
  */

  // Iterate over all potentially visible clusters from this leaf
  for (j = 0; j < dvis->numclusters; ++j) {
    // Don't need to bother if this is the same as the current cluster
    if (j == cluster)
      continue;

    // If the cluster isn't in our current pvs, then get out of here.
    if (!CheckBit(uncompressed, j))
      continue;

    // Found a visible cluster, now iterate over all leaves
    // inside that cluster
    for (k = 0; k < g_ClusterLeaves[j].leafCount; ++k) {
      int nClusterLeaf = g_ClusterLeaves[j].leafs[k];

      // Don't bother testing the ones that don't see a water boundary.
      if (((dleafs[nClusterLeaf].contents & CONTENTS_TESTFOGVOLUME) == 0) &&
          (dleafs[nClusterLeaf].leafWaterDataID == -1))
        continue;

      // Find the minimum distance between each surface on the boundary of the
      // leaf that we have the pvs for and each water surface in the leaf that
      // we are testing.
      int nFirstFaceID = dleafs[nClusterLeaf].firstleafface;
      for (int leafFaceID = 0; leafFaceID < dleafs[nClusterLeaf].numleaffaces;
           ++leafFaceID) {
        int faceID = dleaffaces[nFirstFaceID + leafFaceID];
        dface_t *pFace = &dfaces[faceID];
        if (pFace->texinfo == -1)
          continue;

        texinfo_t *pTexInfo = &texinfo[pFace->texinfo];
        if (pTexInfo->flags & SURF_WARP) {
          // Woo hoo!!!  We found a water face.
          // compare the bounding box of the face with the bounding
          // box of the leaf that we are looking from and see
          // what the closest distance is.
          // FIXME: this could be a face/face distance between the water
          // face and the bounding volume of the leaf.

          // Get the bounding box of the face
          Vector faceMin, faceMax;
          GetBoundsForFace(faceID, faceMin, faceMax);
          float dist = GetMinDistanceBetweenBoundingBoxes(leafMin, leafMax,
                                                          faceMin, faceMax);
          if (dist < minDist) {
            minDist = dist;
          }
        }
      }
    }
  }
  return minDist;
}

static void CalcDistanceFromLeavesToWater(void) {
  int i;
  for (i = 0; i < numleafs; i++) {
    g_LeafMinDistToWater[i] = (unsigned short)CalcDistanceFromLeafToWater(i);
  }
}

//-----------------------------------------------------------------------------
// Using the PVS, compute the visible fog volumes from each leaf
//-----------------------------------------------------------------------------
static void CalcVisibleFogVolumes() {
  byte uncompressed[MAX_MAP_LEAFS / 8];

  int i, j, k;

  // Clear the contents flags for water testing
  for (i = 0; i < numleafs; ++i) {
    dleafs[i].contents &= ~CONTENTS_TESTFOGVOLUME;
    g_LeafMinDistToWater[i] = 65535;
  }

  for (i = 0; i < numleafs; ++i) {
    // If we've already discovered that this leaf needs testing,
    // no need to go through the work again...
    if (dleafs[i].contents & CONTENTS_TESTFOGVOLUME) {
      Assert((dleafs[i].contents & (CONTENTS_SLIME | CONTENTS_WATER)) == 0);
      continue;
    }

    // Don't bother checking fog volumes from solid leaves
    if (dleafs[i].contents & CONTENTS_SOLID)
      continue;

    // Look only for leaves which are visible from leaves that have fluid in
    // them.
    if (dleafs[i].leafWaterDataID == -1)
      continue;

    // Don't bother about looking from CONTENTS_SLIME; we're not going to treat
    // that as interesting. because slime is opaque
    if (dleafs[i].contents & CONTENTS_SLIME)
      continue;

    // First get the vis data..
    int cluster = dleafs[i].cluster;
    if (cluster < 0)
      continue;

    DecompressVis(&dvisdata[dvis->bitofs[cluster][DVIS_PVS]], uncompressed);

    // Iterate over all potentially visible clusters from this leaf
    for (j = 0; j < dvis->numclusters; ++j) {
      // Don't need to bother if this is the same as the current cluster
      if (j == cluster)
        continue;

      if (!CheckBit(uncompressed, j))
        continue;

      // Found a visible cluster, now iterate over all leaves
      // inside that cluster
      for (k = 0; k < g_ClusterLeaves[j].leafCount; ++k) {
        int nClusterLeaf = g_ClusterLeaves[j].leafs[k];

        // Don't bother checking fog volumes from solid leaves
        if (dleafs[nClusterLeaf].contents & CONTENTS_SOLID)
          continue;

        // Don't bother checking from any leaf that's got fluid in it
        if (dleafs[nClusterLeaf].leafWaterDataID != -1)
          continue;

        // Here, we've found a case where a non-liquid leaf is visible from a
        // liquid leaf So, in this case, we have to do the expensive test during
        // rendering.
        dleafs[nClusterLeaf].contents |= CONTENTS_TESTFOGVOLUME;
      }
    }
  }
}

//-----------------------------------------------------------------------------
// Compute the bounding box, excluding 3D skybox + skybox, add it to keyvalues
//-----------------------------------------------------------------------------
float DetermineVisRadius() {
  float flRadius = -1;

  // Check the max vis range to determine the vis radius
  for (int i = 0; i < num_entities; ++i) {
    char *pEntity = ValueForKey(&entities[i], "classname");
    if (!stricmp(pEntity, "env_fog_controller")) {
      flRadius = FloatForKey(&entities[i], "farz");
      if (flRadius == 0.0f)
        flRadius = -1.0f;
      break;
    }
  }

  return flRadius;
}

void MarkLeavesAsRadial() {
  for (int i = 0; i < numleafs; i++) {
    dleafs[i].flags |= LEAF_FLAGS_RADIAL;
  }
}

// The value of the option at argv[i], which it steps past. The last argument
// is the map, so an option there has no value.
static const char *OptionValue(int argc, char **argv, int &i) {
  if (i + 1 >= argc)
    Error("VVIS: %s needs a value\n", argv[i]);
  return argv[++i];
}

// The VMPI options an old compile config could pass to VVIS, so they keep
// parsing now the VMPI code is gone. These are the names in
// src/utils/vmpi/vmpi_parameters.h plus -mpi itself and the two read elsewhere
// in that directory (-mpi_NoScheduler, -mpi_ListParams). A name that only looks
// like one (-mpiXYZ) is an unknown option, and only the ones that took a value
// swallow the next word. Left out: -mpi_file, -mpi_filebase (VMPI added them to
// a worker's own command line) and -mpi_PatchWorkers, -mpi_PatchVersion,
// -mpi_PatchDirectory (they went with -PatchHost, which VVIS never accepted).
struct MpiOption {
  const char *name;
  bool takesValue;
};

static const MpiOption s_MpiOptions[] = {
    {"-mpi", false},
    {"-mpi_Worker", true},
    {"-mpi_Port", true},
    {"-mpi_Graphics", false},
    {"-mpi_Retry", false},
    {"-mpi_AutoRestart", false},
    {"-mpi_TrackEvents", false},
    {"-mpi_ShowDistributeWorkStats", false},
    {"-mpi_TimingWait", false},
    {"-mpi_WorkerCount", true},
    {"-mpi_AutoLocalWorker", false},
    {"-mpi_FileTransmitRate", true},
    {"-mpi_Verbose", true},
    {"-mpi_NoMasterWorkerThreads", false},
    {"-mpi_SDKMode", false},
    {"-mpi_UseSDKDistributor", false},
    {"-mpi_UseDefaultDistributor", false},
    {"-mpi_NoTimeout", false},
    {"-mpi_DontSetThreadPriorities", false},
    {"-mpi_GroupPackets", false},
    {"-mpi_Stats", false},
    {"-mpi_Stats_TextOutput", false},
    {"-mpi_pw", true},
    {"-mpi_CalcShuffleCRC", false},
    {"-mpi_Job_Watch", false},
    {"-mpi_Local", false},
    {"-mpi_NoScheduler", false},
    {"-mpi_ListParams", false},
};

static const MpiOption *FindMpiOption(const char *arg) {
  for (const MpiOption &option : s_MpiOptions) {
    if (!Q_stricmp(arg, option.name))
      return &option;
  }
  return NULL;
}

int ParseCommandLine(int argc, char **argv) {
  int i;
  for (i = 1; i < argc; i++) {
    if (!Q_stricmp(argv[i], "-threads")) {
      numthreads = atoi(OptionValue(argc, argv, i));
      // -1 is ThreadSetDefault's "not set": one thread per processor
      if (numthreads < 1 && numthreads != -1)
        Error("VVIS: -threads must be at least 1 (got \"%s\")\n", argv[i]);
    } else if (!Q_stricmp(argv[i], "-fast")) {
      Msg("fastvis = true\n");
      fastvis = true;
    } else if (!Q_stricmp(argv[i], "-mergeflow")) {
      Msg("mergeflow = true\n");
      g_bMergeFlow = true;
      s_pszFlowOption = "-mergeflow";
    } else if (!Q_stricmp(argv[i], "-nomergeflow")) {
      Msg("mergeflow = false\n");
      g_bMergeFlow = false;
      s_pszFlowOption = "-nomergeflow";
    } else if (!Q_stricmp(argv[i], "-mergestates")) {
      g_nMergeStates = atoi(OptionValue(argc, argv, i));
      s_bMergeStatesGiven = true;
      if (g_nMergeStates < 1)
        Error("VVIS: -mergestates must be at least 1 (got \"%s\")\n",
              argv[i]);
    } else if (!Q_stricmp(argv[i], "-occluders")) {
      Msg("occluders = true\n");
      g_bOccluders = true;
    } else if (!Q_stricmp(argv[i], "-occluderdump")) {
      V_strncpy(s_szOccluderDump, OptionValue(argc, argv, i),
                sizeof(s_szOccluderDump));
    } else if (!Q_stricmp(argv[i], "-v") || !Q_stricmp(argv[i], "-verbose")) {
      Msg("verbose = true\n");
      verbose = true;
    } else if (!Q_stricmp(argv[i], "-radius_override")) {
      // The radius is squared below, so 0 (what atof gave a typo or an empty
      // value) culls every portal pair past distance 0 and leaves a visibility
      // lump with next to nothing in it. Refuse anything that is not a
      // positive number: text, trailing text, 0, a negative, NaN, infinity,
      // or a value so small or large that its square is 0 or infinite.
      const char *value = OptionValue(argc, argv, i);
      char *end = NULL;
      double radius = strtod(value, &end);
      if (end == value || *end != '\0' || !std::isfinite(radius * radius) ||
          radius <= 0.0 || radius * radius <= 0.0)
        Error("VVIS: -radius_override must be a positive number (got \"%s\")\n",
              value);
      g_bUseRadius = true;
      g_VisRadius = radius;
      Msg("Vis Radius = %4.2f\n", g_VisRadius);
      g_VisRadius =
          g_VisRadius * g_VisRadius; // so distance check can be squared
    } else if (!Q_stricmp(argv[i], "-trace")) {
      if (i + 2 >= argc)
        Error("VVIS: -trace needs a start cluster and an end cluster\n");
      g_TraceClusterStart = atoi(argv[++i]);
      g_TraceClusterStop = atoi(argv[++i]);
      Msg("Tracing vis from cluster %d to %d\n", g_TraceClusterStart,
          g_TraceClusterStop);
    } else if (!Q_stricmp(argv[i], "-nosort")) {
      Msg("nosort = true\n");
      nosort = true;
    } else if (!Q_stricmp(argv[i], "-tmpin"))
      strcpy(inbase, "/tmp");
    else if (!Q_stricmp(argv[i], "-low")) {
      g_bLowPriority = true;
    } else if (!Q_stricmp(argv[i], "-FullMinidumps")) {
      EnableFullMinidumps(true);
    } else if (!Q_stricmp(argv[i], CMDLINEOPTION_NOVCONFIG)) {
    } else if (!Q_stricmp(argv[i], "-vproject") ||
               !Q_stricmp(argv[i], "-game") ||
               !Q_stricmp(argv[i], "-binroot")) {
      if (Q_stricmp(argv[i], "-binroot"))
        s_bGameGiven = true;
      ++i;
    } else if (!Q_stricmp(argv[i], "-allowdebug") ||
               !Q_stricmp(argv[i], "-steam")) {
      // nothing to do here, but don't bail on this option
    }
    else if (!Q_stricmp(argv[i], "-cuda")) {
      // Still parsed so old compile configs keep running. VVIS has no GPU
      // path, and the flow -cuda once selected is the only one.
      Warning("VVIS: -cuda is obsolete and ignored (VVIS does not use the "
              "GPU).\n");
    } else if (const MpiOption *mpi = FindMpiOption(argv[i])) {
      // Still parsed, like -cuda: the distributed (VMPI) path is gone, and an
      // old compile config that passes one of these should not fail the vis
      // stage for it.
      Warning("VVIS: %s is obsolete and ignored (VVIS no longer distributes "
              "work over VMPI).\n",
              argv[i]);
      if (mpi->takesValue) {
        // The value is the next word whatever it starts with (-mpi_Verbose -1),
        // and the map still follows it.
        if (i + 2 >= argc)
          Error("VVIS: %s needs a value\n", argv[i]);
        i++;
      }
    } else if (argv[i][0] == '-') {
      Warning("VVIS: Unknown option \"%s\"\n\n", argv[i]);
      i = 100000; // force it to print the usage
      break;
    } else
      break;
  }
  return i;
}

void PrintCommandLine(int argc, char **argv) {
  Warning("Command line: ");
  for (int z = 0; z < argc; z++) {
    Warning("\"%s\" ", argv[z]);
  }
  Warning("\n\n");
}

void PrintUsage(int argc, char **argv) {
  PrintCommandLine(argc, argv);

  Warning(
      "usage  : vvis [options...] bspfile\n"
      "example: vvis -fast c:\\hl2\\hl2\\maps\\test\n"
      "\n"
      "Common options:\n"
      "\n"
      "  -v (or -verbose): Turn on verbose output.\n"
      "  -fast           : Only do first quick pass on vis calculations.\n"
      "  -nomergeflow    : Use the exact portal flow, which follows every chain "
      "of portals\n"
      "                    as stock vvis does, instead of the merged-window flow "
      "(the\n"
      "                    default, -mergeflow). It marks up to about 1 percent "
      "less as\n"
      "                    visible but may never finish on large open maps.\n"
      "  -mergestates <N>: Merge down to at most N window pairs per portal "
      "(default 4;\n"
      "                    more is tighter and slower).\n"
      "  -occluders      : Let drawn opaque detail faces and displacements hide "
      "clusters\n"
      "                    (needs -game for the materials). Experimental.\n"
      "  -occluderdump <file>: With -occluders, write the faces it used.\n"
      "  -low            : Run as an idle-priority process.\n"
      "\n"
      "  -vproject <directory> : Override the VPROJECT environment variable.\n"
      "  -game <directory>     : Same as -vproject.\n"
      "  -binroot <directory>  : Overrides the base binary path (to find "
      "the \"bin\\x64\" folder).\n"
      "\n"
      "Other options:\n"
      "  -novconfig      : Don't bring up graphical UI on vproject errors.\n"
      "  -radius_override <R>: Force a vis radius (a positive number),\n"
      "                    regardless of whether an env_fog_controller "
      "specifies one.\n"
      "  -threads <N>    : Control the number of threads vvis uses (defaults "
      "to the\n"
      "                    number of processors on your machine).\n"
      "  -nosort         : With -nomergeflow, flow the portals in file order "
      "instead of\n"
      "                    simplest first (the sort is an optimization).\n"
      "  -tmpin          : Make portals come from \\tmp\\<mapname>.\n"
      "  -trace <start cluster> <end cluster> : Writes a linefile that traces "
      "the vis\n"
      "                    from one cluster to another for debugging map vis. "
      "Add\n"
      "                    -threads 1 for the same chain on every run.\n"
      "  -FullMinidumps  : Write large minidumps on crash.\n"
      "\n"
  );
}

int RunVVis(int argc, char **argv) {
  char portalfile[1024];
  char source[1024];
  char mapFile[1024];
  double start, end;

  Msg("Valve Software - vvis.exe (%s)\n", __DATE__);

  verbose = false;

  CmdLib_InitFileSystem(argv[argc - 1]);

  // XXX(johns): Somewhat preserving legacy behavior here to avoid changing tool
  // behavior, there's no specific rhyme
  //             or reason to this. We get just the base name we were passed,
  //             discarding any directory or extension information. We then
  //             ExpandPath() it (prepends qdir), and tack on .bsp for
  //             the file access parts.
  // MapNameFromArg rather than V_FileBase, which would also cut a dotted
  // name ("stem.lmopt_x") at its last dot and vis the wrong BSP.
  MapNameFromArg(argv[argc - 1], mapFile, sizeof(mapFile));
  V_strncpy(mapFile, ExpandPath(mapFile), sizeof(mapFile));
  V_strncat(mapFile, ".bsp", sizeof(mapFile));

  // Source is just the mapfile without an extension at this point...
  V_strncpy(source, mapFile, sizeof(mapFile));
  source[V_strlen(source) - 4] = '\0'; // drop the ".bsp" added above

  LoadCmdLineFromFile(argc, argv, source, "vvis");
  int i = ParseCommandLine(argc, argv);

  if (i != argc - 1) {
    PrintUsage(argc, argv);
    DeleteCmdLine(argc, argv);
    CmdLib_Exit(1);
  }

  start = Plat_FloatTime();

  // Setup the logfile.
  char logFile[512];
  _snprintf(logFile, sizeof(logFile), "%s.log", source);
  SetSpewFunctionLogFile(logFile);

  // After the log file is set up, so the notes land in it. Each says why a flag
  // the user typed does nothing.
  if (s_pszFlowOption && fastvis)
    Warning("VVIS: %s is ignored: -fast skips the portal flow.\n",
            s_pszFlowOption);
  if (s_pszFlowOption && g_bMergeFlow && g_TraceClusterStart >= 0)
    Warning("VVIS: -mergeflow is ignored: -trace runs the exact portal "
            "flow.\n");
  if (s_bMergeStatesGiven && !MergeFlowActive())
    Warning("VVIS: -mergestates is ignored with -nomergeflow, -fast and "
            "-trace.\n");
  if (nosort && MergeFlowActive())
    Warning("VVIS: -nosort is ignored without -nomergeflow.\n");
  if (g_bOccluders && fastvis) {
    Warning("VVIS: -occluders is ignored: -fast skips the portal flow.\n");
    g_bOccluders = false;
  }
  if (g_bOccluders && !s_bGameGiven)
    Error("VVIS: -occluders needs -game <dir>: it reads the materials to "
          "tell opaque faces from see-through ones.\n");
  if (s_szOccluderDump[0] && !g_bOccluders)
    Warning("VVIS: -occluderdump is ignored without -occluders.\n");

  // Run in the background?
  if (g_bLowPriority) {
    SetLowPriority();
  }

  ThreadSetDefault();

  Msg("reading %s\n", mapFile);
  LoadBSPFile(mapFile);
  if (numnodes == 0 || numfaces == 0)
    Error("Empty map");
  ParseEntities();

  // Check the VMF for a vis radius
  if (!g_bUseRadius) {
    float flRadius = DetermineVisRadius();
    if (flRadius > 0.0f) {
      g_bUseRadius = true;
      g_VisRadius = flRadius * flRadius;
    }
  }

  if (g_bUseRadius) {
    MarkLeavesAsRadial();
  }

  if (inbase[0] == 0) {
    strcpy(portalfile, source);
  } else {
    sprintf(portalfile, "%s%s", inbase, argv[i]);
    Q_StripExtension(portalfile, portalfile, sizeof(portalfile));
  }
  strcat(portalfile, ".prt");

  Msg("reading %s\n", portalfile);
  LoadPortals(portalfile);

  if (g_bOccluders)
    Occluders_Init(s_szOccluderDump);

  // don't write out results when simply doing a trace
  if (g_TraceClusterStart < 0) {
    CalcVis();
    CalcPAS();

    // We need a mapping from cluster to leaves, since the PVS
    // deals with clusters for both CalcVisibleFogVolumes and
    BuildClusterTable();

    CalcVisibleFogVolumes();
    CalcDistanceFromLeavesToWater();

    visdatasize = vismap_p - dvisdata;
    Msg("visdatasize:%i  compressed from %i\n", visdatasize,
        originalvismapsize * 2);

    Msg("writing %s\n", mapFile);
    WriteBSPFile(mapFile);
  } else {
    if (g_TraceClusterStart < 0 || g_TraceClusterStart >= portalclusters ||
        g_TraceClusterStop < 0 || g_TraceClusterStop >= portalclusters) {
      Error("Invalid cluster trace: %d to %d, valid range is 0 to %d\n",
            g_TraceClusterStart, g_TraceClusterStop, portalclusters - 1);
    }
    CalcVisTrace();
    WritePortalTrace(source);
  }

  end = Plat_FloatTime();

  char str[512];
  GetHourMinuteSecondsString((int)(end - start), str, sizeof(str));
  Msg("%s elapsed\n", str);

  ReleasePakFileLumps();
  DeleteCmdLine(argc, argv);
  CmdLib_Cleanup();
  return 0;
}

/*
===========
main
===========
*/
int main(int argc, char **argv) {
  CommandLine()->CreateCmdLine(argc, argv);

  MathLib_Init(2.2f, 2.2f, 0.0f, 1.0f, false, false, false, false);
  InstallAllocationFunctions();
  InstallSpewFunction();

  // Install an exception handler.
  SetupDefaultToolsMinidumpHandler();

  return RunVVis(argc, argv);
}

// When VVIS is used as a DLL, this is used to get it going.
class CVVisDLL : public ILaunchableDLL {
public:
  virtual int main(int argc, char **argv) { return ::main(argc, argv); }
};

EXPOSE_SINGLE_INTERFACE(CVVisDLL, ILaunchableDLL,
                        LAUNCHABLE_DLL_INTERFACE_VERSION);
