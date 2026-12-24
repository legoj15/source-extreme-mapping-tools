//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose:
//
// $NoKeywords: $
//
//=============================================================================//

#ifdef MPI
#include "vmpi.h"
#endif
#include "vrad.h"
#include <psapi.h>
#pragma comment(lib, "psapi.lib")

static void PrintCommitCharge(const char *label) {
  PROCESS_MEMORY_COUNTERS_EX pmc = {};
  pmc.cb = sizeof(pmc);
  if (GetProcessMemoryInfo(GetCurrentProcess(), (PROCESS_MEMORY_COUNTERS *)&pmc,
                           sizeof(pmc))) {
    double commitMB = (double)pmc.PrivateUsage / (1024.0 * 1024.0);
    double wsMB = (double)pmc.WorkingSetSize / (1024.0 * 1024.0);
    Msg("  [MEM] %s: Commit=%.0f MB, WorkingSet=%.0f MB\n", label, commitMB,
        wsMB);
  }
}

#ifdef MPI
#include "messbuf.h"
static MessageBuffer mb;
#endif

/*
===================================================================

VISIBILITY MATRIX

Determine which patches can see each other
Use the PVS to accelerate if available
===================================================================
*/

#define TEST_EPSILON 0.1
#define PLANE_TEST_EPSILON                                                     \
  0.01 // patch must be this much in front of the plane to be considered "in
       // front"
#define PATCH_FACE_OFFSET                                                      \
  0.1 // push patch origins off from the face by this amount to avoid self
      // collisions

// Seconds of each worker, summed for the profile. What is not in the other two
// is the walk (with the rays of the CPU path, which traces as it walks).
struct VisProfile_t {
  double total;
  double gpuWait;   // for a slot, for the GPU
  double transfers; // MakeTransfer, MakeScales
  int64 rays;
};
static VisProfile_t s_visProfile[MAX_TOOL_THREADS];

// g_Patches packed for the walk and the kernel, for the time of BuildVisMatrix
static CUtlVector<GPUVisPatch> s_visPatches;
static const GPUVisPatch *s_pVisPatches = NULL;

// x*x, then two fused steps: what the compiler made of the walk's and the
// ray's dot products, written out so that it stays so. Another order makes
// other pairs, and the kernel must make the same ray.
static FORCEINLINE float VisDot(const float3_t &a, const float3_t &b) {
  __m128 r = _mm_mul_ss(_mm_load_ss(&a.x), _mm_load_ss(&b.x));
  r = _mm_fmadd_ss(_mm_load_ss(&a.y), _mm_load_ss(&b.y), r);
  r = _mm_fmadd_ss(_mm_load_ss(&a.z), _mm_load_ss(&b.z), r);
  return _mm_cvtss_f32(r);
}

static FORCEINLINE float VisDistSqr(const float3_t &a, const float3_t &b) {
  const float3_t d = {a.x - b.x, a.y - b.y, a.z - b.z};
  return VisDot(d, d);
}

static FORCEINLINE bool InFrontOf(const float3_t &point,
                                  const GPUVisPatch &plane) {
  return (double)VisDot(point, plane.normal) >
         (double)plane.planeDist + PLANE_TEST_EPSILON;
}

#ifdef VRAD_RTX_CUDA_SUPPORT
// Pairs a worker collects before it traces them. Constant: neither the memory
// at hand nor the thread count may decide anything but the speed.
static const int VIS_BATCH_PAIRS = 1000000;

// The GPU slots no worker holds. With fewer slots than workers a worker waits
// here for one; with none the rays are made on the host (TraceOnHostRays).
static int s_nVisSlots = 0;
static CUtlVector<int> s_freeVisSlots;
static SRWLOCK s_visSlotLock = SRWLOCK_INIT;
static CONDITION_VARIABLE s_visSlotFreed = CONDITION_VARIABLE_INIT;

static int AcquireVisSlot() {
  AcquireSRWLockExclusive(&s_visSlotLock);
  while (s_freeVisSlots.Count() == 0)
    SleepConditionVariableSRW(&s_visSlotFreed, &s_visSlotLock, INFINITE, 0);
  int slot = s_freeVisSlots.Tail();
  s_freeVisSlots.Remove(s_freeVisSlots.Count() - 1);
  ReleaseSRWLockExclusive(&s_visSlotLock);
  return slot;
}

static void ReleaseVisSlot(int slot) {
  AcquireSRWLockExclusive(&s_visSlotLock);
  s_freeVisSlots.AddToTail(slot);
  ReleaseSRWLockExclusive(&s_visSlotLock);
  WakeConditionVariable(&s_visSlotFreed);
}

// The host's version of __raygen__patch_visibility: the same bits. Strict, or
// the compiler may fold the two offsets into the subtraction.
#pragma float_control(precise, on, push)
#pragma fp_contract(off)
static void MakeHostRays(const GPUPatchPair *pairs, int count, RayBatch *rays) {
  for (int i = 0; i < count; i++) {
    const GPUVisPatch &from = s_pVisPatches[pairs[i].shooter];
    const GPUVisPatch &to = s_pVisPatches[pairs[i].receiver];
    RayBatch &ray = rays[i];

    // SDK 2013 behavior: offset BOTH shooter and receiver by 1.0 * normal
    ray.origin.x = from.origin.x + from.normal.x;
    ray.origin.y = from.origin.y + from.normal.y;
    ray.origin.z = from.origin.z + from.normal.z;
    const float endX = to.origin.x + to.normal.x;
    const float endY = to.origin.y + to.normal.y;
    const float endZ = to.origin.z + to.normal.z;
    ray.direction.x = endX - ray.origin.x;
    ray.direction.y = endY - ray.origin.y;
    ray.direction.z = endZ - ray.origin.z;

    const float len = sqrtf(VisDot(ray.direction, ray.direction));
    ray.tmax = 0.0f; // a ray this short hits nothing
    if (len > 1e-4f) {
      const float invLen = 1.0f / len;
      ray.direction.x *= invLen;
      ray.direction.y *= invLen;
      ray.direction.z *= invLen;
      ray.tmax = len;
    }
    ray.tmin = 0.0f;
    ray.skip_id = -1;
  }
}
#pragma float_control(pop)
#endif

// One worker's: takes the pairs of the walk in order, finds out which see each
// other, and makes their transfers in that order.
class CTransferMaker {
public:
  CTransferMaker(transfer_t *all_transfers, int iThread);
  ~CTransferMaker();

  // Tests one pair. The pairs of a patch come together, then PatchDone.
  FORCEINLINE void TestMakeTransfer(int ndxShooter, int ndxReceiver) {
#ifdef VRAD_RTX_CUDA_SUPPORT
    if (g_bUseGPU) {
      if (m_nPairs == m_nPairCapacity)
        StartBatch();
      m_pPairs[m_nPairs].shooter = ndxShooter;
      m_pPairs[m_nPairs].receiver = ndxReceiver;
      ++m_nPairs;
      return;
    }
#endif
    // SDK 2013 behavior: offset BOTH shooter and receiver by 1.0 * normal
    const GPUVisPatch &from = s_pVisPatches[ndxShooter];
    const GPUVisPatch &to = s_pVisPatches[ndxReceiver];
    Vector start(from.origin.x + from.normal.x, from.origin.y + from.normal.y,
                 from.origin.z + from.normal.z);
    Vector stop(to.origin.x + to.normal.x, to.origin.y + to.normal.y,
                to.origin.z + to.normal.z);
    g_RtEnv.AddToRayStream(m_RayStream, start, stop, &m_pResults[m_nTests]);
    m_pShooterPatches[m_nTests] = ndxShooter;
    m_pRecieverPatches[m_nTests] = ndxReceiver;
    ++m_nTests;
  }

  void PatchDone(int patchnum);
  void Finish(); // after the last patch

  // FAST VISITATION: Use patch IDs to avoid memset(0) every row
  int *m_faceTestedPatch;
  int *m_dispTestedPatch;

private:
  transfer_t *m_AllTransfers;
  VisProfile_t &m_Profile;

#ifdef VRAD_RTX_CUDA_SUPPORT
  void StartBatch();
  void FlushBatch();
  const unsigned char *TraceOnHostRays();

  // The batch: in the slot's pinned buffer, or in m_hostPairs without slots.
  // It may end in the middle of a patch.
  GPUPatchPair *m_pPairs;
  int m_nPairs;
  int m_nPairCapacity; // 0 between batches
  int m_iSlot;
  struct DonePatch_t {
    int patch;
    int endPair; // its pairs in the batch end before this one
  };
  CUtlVector<DonePatch_t> m_donePatches;

  CUtlVector<GPUPatchPair> m_hostPairs;
  CUtlVector<RayBatch> m_hostRays;
  CUtlVector<RayResult> m_hostResults;
  CUtlVector<unsigned char> m_hostVisible;
#endif

  int m_nTests;
  RayTracingSingleResult *m_pResults;
  int *m_pShooterPatches;
  int *m_pRecieverPatches;
  // with -textureshadows the stream's rays take the alpha test of the props
  // (the GPU's any-hit program always does); declared before the stream that
  // uses it
  IStreamTransparentCallback *m_pCoverage;
  RayStream m_RayStream;
};

CTransferMaker::CTransferMaker(transfer_t *all_transfers, int iThread)
    : m_AllTransfers(all_transfers), m_Profile(s_visProfile[iThread]),
#ifdef VRAD_RTX_CUDA_SUPPORT
      m_pPairs(NULL), m_nPairs(0), m_nPairCapacity(0), m_iSlot(-1),
#endif
      m_nTests(0),
      m_pCoverage(g_bTextureShadows ? CreatePatchVisibilityCoverage() : NULL),
      m_RayStream(m_pCoverage) {
  m_pResults = (RayTracingSingleResult *)calloc(
      1, MAX_PATCHES * sizeof(RayTracingSingleResult));
  m_pShooterPatches = (int *)calloc(1, MAX_PATCHES * sizeof(int));
  m_pRecieverPatches = (int *)calloc(1, MAX_PATCHES * sizeof(int));

  m_faceTestedPatch = (int *)malloc(numfaces * sizeof(int));
  m_dispTestedPatch = (int *)malloc(numfaces * sizeof(int));
  for (int i = 0; i < numfaces; i++) {
    m_faceTestedPatch[i] = -1;
    m_dispTestedPatch[i] = -1;
  }
}

CTransferMaker::~CTransferMaker() {
  delete m_pCoverage;
  free(m_pResults);
  free(m_pShooterPatches);
  free(m_pRecieverPatches);
  free(m_faceTestedPatch);
  free(m_dispTestedPatch);
}

void CTransferMaker::PatchDone(int patchnum) {
#ifdef VRAD_RTX_CUDA_SUPPORT
  if (g_bUseGPU) {
    DonePatch_t done = {patchnum, m_nPairs};
    m_donePatches.AddToTail(done);
    return;
  }
#endif
  g_RtEnv.FinishRayStream(m_RayStream);
  m_Profile.rays += m_nTests;

  double start = Plat_FloatTime();
  for (int i = 0; i < m_nTests; i++) {
    // Visible if: no hit found, or hit is at/beyond endpoint (matching
    // Reference SDK), and with -textureshadows the transparent triangles on
    // the way have not covered the ray (coverage 1, as on the GPU)
    if ((m_pResults[i].HitID == -1 ||
         m_pResults[i].HitDistance >= m_pResults[i].ray_length) &&
        m_pResults[i].coverage < 1.0f) {
      MakeTransfer(m_pShooterPatches[i], m_pRecieverPatches[i], m_AllTransfers);
    }
  }
  m_nTests = 0;
  MakeScales(patchnum, m_AllTransfers);
  m_Profile.transfers += Plat_FloatTime() - start;
}

void CTransferMaker::Finish() {
#ifdef VRAD_RTX_CUDA_SUPPORT
  FlushBatch();
#endif
}

#ifdef VRAD_RTX_CUDA_SUPPORT
void CTransferMaker::StartBatch() {
  FlushBatch();

  if (s_nVisSlots > 0) {
    double start = Plat_FloatTime();
    m_iSlot = AcquireVisSlot();
    m_Profile.gpuWait += Plat_FloatTime() - start;
    m_pPairs = RayTraceOptiX::VisSlotPairs(m_iSlot);
  } else {
    m_hostPairs.SetCount(VIS_BATCH_PAIRS);
    m_pPairs = m_hostPairs.Base();
  }
  m_nPairCapacity = VIS_BATCH_PAIRS;
}

const unsigned char *CTransferMaker::TraceOnHostRays() {
  m_hostRays.SetCount(VIS_BATCH_PAIRS);
  m_hostResults.SetCount(VIS_BATCH_PAIRS);
  m_hostVisible.SetCount(VIS_BATCH_PAIRS);
  MakeHostRays(m_pPairs, m_nPairs, m_hostRays.Base());
  if (!RayTraceOptiX::TraceBatch(m_hostRays.Base(), m_hostResults.Base(),
                                 m_nPairs))
    Error("Visibility matrix: the GPU trace failed\n");
  // Visible if: no hit found, or hit is at/beyond endpoint
  for (int i = 0; i < m_nPairs; i++)
    m_hostVisible[i] = m_hostResults[i].hit_id == -1 ||
                       m_hostResults[i].hit_t >= m_hostRays[i].tmax;
  return m_hostVisible.Base();
}

// Traces the batch and makes its transfers. m_AllTransfers holds the list of
// one patch at a time, so the pairs are taken in order and a patch's list is
// closed (MakeScales) before the next patch's first pair.
void CTransferMaker::FlushBatch() {
  double start = Plat_FloatTime();
  const unsigned char *pVisible = NULL;
  if (m_nPairs > 0)
    pVisible = m_iSlot >= 0 ? RayTraceOptiX::TraceVisSlot(m_iSlot, m_nPairs)
                            : TraceOnHostRays();
  double traced = Plat_FloatTime();

  int i = 0;
  for (int k = 0; k < m_donePatches.Count(); k++) {
    for (; i < m_donePatches[k].endPair; i++) {
      if (pVisible[i])
        MakeTransfer(m_pPairs[i].shooter, m_pPairs[i].receiver, m_AllTransfers);
    }
    MakeScales(m_donePatches[k].patch, m_AllTransfers);
  }
  // the first pairs of a patch that goes on in the next batch
  for (; i < m_nPairs; i++) {
    if (pVisible[i])
      MakeTransfer(m_pPairs[i].shooter, m_pPairs[i].receiver, m_AllTransfers);
  }

  m_Profile.rays += m_nPairs;
  m_Profile.gpuWait += traced - start;
  m_Profile.transfers += Plat_FloatTime() - traced;

  m_donePatches.RemoveAll();
  if (m_iSlot >= 0)
    ReleaseVisSlot(m_iSlot);
  m_iSlot = -1;
  m_pPairs = NULL;
  m_nPairs = m_nPairCapacity = 0;
}
#endif

dleaf_t *PointInLeaf(int iNode, Vector const &point) {
  if (iNode < 0)
    return &dleafs[(-1 - iNode)];

  dnode_t *node = &dnodes[iNode];
  dplane_t *plane = &dplanes[node->planenum];

  float dist = DotProduct(point, plane->normal) - plane->dist;
  if (dist > TEST_EPSILON) {
    return PointInLeaf(node->children[0], point);
  } else if (dist < -TEST_EPSILON) {
    return PointInLeaf(node->children[1], point);
  } else {
    dleaf_t *pTest = PointInLeaf(node->children[0], point);
    if (pTest->cluster != -1)
      return pTest;

    return PointInLeaf(node->children[1], point);
  }
}

int ClusterFromPoint(Vector const &point) {
  dleaf_t *leaf = PointInLeaf(0, point);

  return leaf->cluster;
}

void PvsForOrigin(Vector &org, byte *pvs) {
  int visofs;
  int cluster;

  if (!visdatasize) {
    memset(pvs, 255, (dvis->numclusters + 7) / 8);
    return;
  }

  cluster = ClusterFromPoint(org);
  if (cluster < 0) {
    visofs = -1;
  } else {
    visofs = dvis->bitofs[cluster][DVIS_PVS];
  }

  if (visofs == -1)
    Error("visofs == -1");

  DecompressVis(&dvisdata[visofs], pvs);
}

static void TestPatchToPatch(int ndxPatch1, int ndxPatch2,
                             CTransferMaker &transferMaker) {
  const GPUVisPatch &patch = s_pVisPatches[ndxPatch1];

  while (ndxPatch2 != g_Patches.InvalidIndex()) {
    const GPUVisPatch &patch2 = s_pVisPatches[ndxPatch2];

    // check to see if we should use a child node instead
    // SQRT( 1/4 )
    // FIXME: should be based on form-factor (ie. include visible angle, etc)
    if (patch2.child1 != g_Patches.InvalidIndex() &&
        (double)VisDistSqr(patch.origin, patch2.origin) * 0.0625 <
            (double)patch2.area) {
      TestPatchToPatch(ndxPatch1, patch2.child1, transferMaker);
      ndxPatch2 = patch2.child2;
      continue;
    }

    // check vis between patch and patch2
    // if v2 is not behind light plane
    //  && v2 is visible from v1
    if (InFrontOf(patch2.origin, patch))
      transferMaker.TestMakeTransfer(ndxPatch1, ndxPatch2);
    return;
  }
}

/*
==============
TestPatchToFace

Tests the patch against all patches in the face
==============
*/
static void TestPatchToFace(int patchnum, int facenum,
                            CTransferMaker &transferMaker) {
  int ndxPatch2 = faceParents.Element(facenum);
  if (ndxPatch2 == g_Patches.InvalidIndex())
    return;

  // if emitter is behind that face plane, skip all patches
  if (!InFrontOf(s_pVisPatches[patchnum].origin, s_pVisPatches[ndxPatch2]))
    return;

  // we need to do a real test
  for (; ndxPatch2 != g_Patches.InvalidIndex();
       ndxPatch2 = s_pVisPatches[ndxPatch2].ndxNextParent)
    TestPatchToPatch(patchnum, ndxPatch2, transferMaker);
}

struct ClusterDispList_t {
  CUtlVector<int> dispFaces;
};

static CUtlVector<ClusterDispList_t> g_ClusterDispFaces;

//-----------------------------------------------------------------------------
// Helps us find all displacements associated with a particular cluster
//-----------------------------------------------------------------------------
void AddDispsToClusterTable(void) {
  g_ClusterDispFaces.SetCount(g_ClusterLeaves.Count());

  //
  // add displacement faces to the cluster table
  //
  for (int ndxFace = 0; ndxFace < numfaces; ndxFace++) {
    // search for displacement faces
    if (g_pFaces[ndxFace].dispinfo == -1)
      continue;

    //
    // get the clusters associated with the face
    //
    if (g_FacePatches.Element(ndxFace) != g_FacePatches.InvalidIndex()) {
      CPatch *pNextPatch = NULL;
      for (CPatch *pPatch = &g_Patches.Element(g_FacePatches.Element(ndxFace));
           pPatch; pPatch = pNextPatch) {
        // next patch
        pNextPatch = NULL;
        if (pPatch->ndxNext != g_Patches.InvalidIndex()) {
          pNextPatch = &g_Patches.Element(pPatch->ndxNext);
        }

        if (pPatch->clusterNumber != g_Patches.InvalidIndex()) {
          int ndxDisp =
              g_ClusterDispFaces[pPatch->clusterNumber].dispFaces.Find(ndxFace);
          if (ndxDisp == -1) {
            ndxDisp =
                g_ClusterDispFaces[pPatch->clusterNumber].dispFaces.AddToTail();
            g_ClusterDispFaces[pPatch->clusterNumber].dispFaces[ndxDisp] =
                ndxFace;
          }
        }
      }
    }
  }
}

//-----------------------------------------------------------------------------
// Static prop patch cluster table (ported from CSGO)
//-----------------------------------------------------------------------------
struct ClusterPatchList_t {
  CUtlVector<int> patches;
};

static CUtlVector<ClusterPatchList_t> g_ClusterStaticPropPatches;

void AddStaticPropPatchesToClusterTable(void) {
  g_ClusterStaticPropPatches.SetCount(g_ClusterLeaves.Count());

  for (int i = 0; i < g_Patches.Count(); i++) {
    const CPatch &patch = g_Patches[i];
    if (patch.faceNumber >= 0 || patch.clusterNumber < 0) {
      continue;
    }

    g_ClusterStaticPropPatches[patch.clusterNumber].patches.AddToTail(i);
  }
}

/*
==============
BuildVisRow

Tests a single patch against everything in its PVS
==============
*/
static void BuildVisRow(int patchnum, const byte *pvs,
                        CTransferMaker &transferMaker) {
  int j, k, l, leafIndex;
  dleaf_t *leaf;
  const int faceNumber = s_pVisPatches[patchnum].faceNumber;

  for (j = 0; j < dvis->numclusters; j++) {
    if (!(pvs[(j) >> 3] & (1 << ((j) & 7)))) {
      continue; // not in pvs
    }

    for (leafIndex = 0; leafIndex < g_ClusterLeaves[j].leafCount; leafIndex++) {
      leaf = dleafs + g_ClusterLeaves[j].leafs[leafIndex];

      for (k = 0; k < leaf->numleaffaces; k++) {
        l = dleaffaces[leaf->firstleafface + k];
        // faces can be marksurfed by multiple leaves, but
        // don't bother testing again
        if (transferMaker.m_faceTestedPatch[l] == patchnum) {
          continue;
        }
        transferMaker.m_faceTestedPatch[l] = patchnum;

        // don't check patches on the same face
        if (faceNumber == l)
          continue;
        TestPatchToFace(patchnum, l, transferMaker);
      }
    }

    int dispCount = g_ClusterDispFaces[j].dispFaces.Size();
    for (int ndxDisp = 0; ndxDisp < dispCount; ndxDisp++) {
      int ndxFace = g_ClusterDispFaces[j].dispFaces[ndxDisp];
      if (transferMaker.m_dispTestedPatch[ndxFace] == patchnum)
        continue;

      transferMaker.m_dispTestedPatch[ndxFace] = patchnum;

      // don't check patches on the same face
      if (faceNumber == ndxFace)
        continue;

      TestPatchToFace(patchnum, ndxFace, transferMaker);
    }

    // Test static prop patches in this cluster
    if (g_bStaticPropBounce && j < g_ClusterStaticPropPatches.Count()) {
      int staticPropPatchCount = g_ClusterStaticPropPatches[j].patches.Count();
      for (int i = 0; i < staticPropPatchCount; i++) {
        int nPatchIdx = g_ClusterStaticPropPatches[j].patches[i];
        if (nPatchIdx != patchnum) {
          TestPatchToPatch(patchnum, nPatchIdx, transferMaker);
        }
      }
    }
  }
}

// The workers' unit: a run of one cluster's patches. A whole cluster is too
// much, one with many patches kept a single worker busy after the others were
// done. A patch's list does not depend on who makes it.
struct VisWork_t {
  int cluster;
  int firstPatch; // the rest by ndxNextClusterChild
  int numPatches;
};
static const int VIS_WORK_PATCHES = 32;
static CUtlVector<VisWork_t> s_visWork;

static void BuildVisWork() {
  s_visWork.RemoveAll();
  for (int c = 0; c < dvis->numclusters; c++) {
    int count = 0;
    for (int patchnum = clusterChildren.Element(c);
         patchnum != g_Patches.InvalidIndex();
         patchnum = g_Patches.Element(patchnum).ndxNextClusterChild) {
      if (count++ % VIS_WORK_PATCHES == 0) {
        VisWork_t work = {c, patchnum, 0};
        s_visWork.AddToTail(work);
      }
      s_visWork.Tail().numPatches++;
    }
  }
}

/*
===========
BuildVisLeafs

  This is run by multiple threads
===========
*/
static void BuildVisLeafs(int threadnum, void *pUserData) {
  double start = Plat_FloatTime();
  transfer_t *transfers =
      (transfer_t *)calloc(1, MAX_PATCHES * sizeof(transfer_t));
  CTransferMaker transferMaker(transfers, threadnum);
  byte pvs[(MAX_MAP_CLUSTERS + 7) / 8];

  int pvsCluster = -1;
  int iWork;
  while ((iWork = GetThreadWork()) != -1) {
    const VisWork_t &work = s_visWork[iWork];
    if (work.cluster != pvsCluster)
      DecompressVis(&dvisdata[dvis->bitofs[work.cluster][DVIS_PVS]], pvs);
    pvsCluster = work.cluster;

    int patchnum = work.firstPatch;
    for (int i = 0; i < work.numPatches; i++) {
      BuildVisRow(patchnum, pvs, transferMaker);
      transferMaker.PatchDone(patchnum);
      patchnum = g_Patches.Element(patchnum).ndxNextClusterChild;
    }
  }
  transferMaker.Finish();

  free(transfers);
  s_visProfile[threadnum].total += Plat_FloatTime() - start;
}

static void BuildVisPatches() {
  s_visPatches.SetCount(g_Patches.Count());
  for (int i = 0; i < g_Patches.Count(); i++) {
    const CPatch &src = g_Patches[i];
    GPUVisPatch &dst = s_visPatches[i];
    dst.origin = {src.origin.x, src.origin.y, src.origin.z};
    dst.area = src.area;
    dst.normal = {src.normal.x, src.normal.y, src.normal.z};
    dst.planeDist = src.planeDist;
    dst.child1 = src.child1;
    dst.child2 = src.child2;
    dst.ndxNextParent = src.ndxNextParent;
    dst.faceNumber = src.faceNumber;
  }
  s_pVisPatches = s_visPatches.Base();
}

#ifdef VRAD_RTX_CUDA_SUPPORT
// One slot per worker, or as many as the memory gives. VRAD_VIS_SLOTS=N
// (environment, off unless set) allows at most N, 0 = rays made on the host:
// the transfers must not depend on it.
static void CreateVisSlots() {
  // no more slots than there are pieces of work
  int maxSlots = min(min(numthreads, MAX_TOOL_THREADS), s_visWork.Count());
  if (const char *pLimit = getenv("VRAD_VIS_SLOTS"))
    maxSlots = min(maxSlots, atoi(pLimit));

  s_nVisSlots = RayTraceOptiX::CreateVisSlots(
      s_pVisPatches, s_visPatches.Count(), VIS_BATCH_PAIRS, maxSlots);
  s_freeVisSlots.RemoveAll();
  for (int i = s_nVisSlots - 1; i >= 0; i--)
    s_freeVisSlots.AddToTail(i);

  if (s_nVisSlots > 0)
    Msg("  Visibility rays made on the GPU: %d slots for %d threads\n",
        s_nVisSlots, numthreads);
  else
    Msg("  Visibility rays made on the host (no GPU slots)\n");
}
#endif

/*
==============
BuildVisMatrix
==============
*/
void BuildVisMatrix(void) {
  double flStart = Plat_FloatTime();

  PrintCommitCharge("BuildVisMatrix START");

  BuildVisPatches();
  BuildVisWork();
#ifdef VRAD_RTX_CUDA_SUPPORT
  if (g_bUseGPU)
    CreateVisSlots();
#endif
  double flSetup = Plat_FloatTime() - flStart;

#ifdef MPI
  if (g_bUseMPI) {
    RunMPIBuildVisLeafs();
  } else
#endif
  {
    Msg("  Launching BuildVisLeafs threads (%d clusters)...\n",
        dvis->numclusters);
    PrintCommitCharge("Before RunThreadsOn");
    RunThreadsOn(s_visWork.Count(), true, BuildVisLeafs);
    PrintCommitCharge("After RunThreadsOn");
  }

#ifdef VRAD_RTX_CUDA_SUPPORT
  if (g_bUseGPU)
    RayTraceOptiX::FreeVisSlots();
  s_nVisSlots = 0;
  s_freeVisSlots.Purge();
#endif
  s_visPatches.Purge();
  s_pVisPatches = NULL;
  s_visWork.Purge();

  double flWall = Plat_FloatTime() - flStart;
  g_flVisMatrixTime = flWall;

  uint64 total_transfers = 0;
  for (int i = 0; i < g_Patches.Count(); i++) {
    total_transfers += g_Patches[i].numtransfers;
  }
  Msg("BuildVisMatrix complete. Total transfers: %llu\n", total_transfers);

  VisProfile_t sum = {};
  for (int t = 0; t < MAX_TOOL_THREADS; t++) {
    sum.total += s_visProfile[t].total;
    sum.gpuWait += s_visProfile[t].gpuWait;
    sum.transfers += s_visProfile[t].transfers;
    sum.rays += s_visProfile[t].rays;
  }
  g_TotalRaysTraced += sum.rays;

  Msg("\nVisibility Matrix Profile:\n");
  Msg("  Total Rays Traced:      %lld\n", g_TotalRaysTraced);
  Msg("  Phase Wall Clock:       %.2f s (%.2f s of it setup)\n", flWall,
      flSetup);
  Msg("  Thread seconds, summed over %d threads:\n", numthreads);
  Msg("    %s %.2f s\n", g_bUseGPU ? "- Walk:              " : "- Walk and rays:     ",
      sum.total - sum.gpuWait - sum.transfers);
  if (g_bUseGPU)
    Msg("    - GPU wait:            %.2f s\n", sum.gpuWait);
  Msg("    - Transfers:           %.2f s\n", sum.transfers);
}

void FreeVisMatrix(void) {}
