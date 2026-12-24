// #204: hands the transfer lists of one -both pass to the next. The lists and
// their table stay in the pass's private heap, which outlives the DLL.
#include "vrad.h"
#include "pacifier.h"
#include "tier1/checksum_md5.h"
#include "vismat_reuse.h"
#include <psapi.h>

extern volatile long long total_transfer;
extern volatile int max_transfer;
qboolean IsSky(dface_t *f);
void HashShadowTextures(MD5Context_t *ctx); // vradstaticprops.cpp

namespace {

struct KeptList_t {
  transfer_t *transfers;
  int numtransfers;
};

// This pass's, made in VisReuse_Take.
MD5Value_t s_fingerprint;

// NULL under another host or an older launcher: no reuse.
VisHandover *Handover() {
  typedef VisHandover *(*Fn)();
  Fn fn = (Fn)GetProcAddress(GetModuleHandle(NULL), VIS_HANDOVER_EXPORT);
  VisHandover *block = fn ? fn() : NULL;
  if (!block || block->size != sizeof(VisHandover) ||
      block->version != VIS_HANDOVER_VERSION)
    return NULL;
  return block;
}

// MD5 fed value by value: whole structs would bring padding and pointers in.
struct Hasher {
  MD5Context_t ctx;
  Hasher() { MD5Init(&ctx); }
  void Add(const void *p, size_t bytes) {
    MD5Update(&ctx, (const unsigned char *)p, (unsigned int)bytes);
  }
  template <class T> void Put(const T &value) { Add(&value, sizeof(value)); }
};

// The long arrays are hashed in chunks on the worker threads, and the chunks'
// digests in order.
const int kChunkItems = 1 << 14;
void (*s_hashItem)(Hasher &h, int i);
int s_numItems;
CUtlVector<MD5Value_t> s_chunks;

void HashChunk(int iThread, int iChunk) {
  Hasher h;
  const int end = min(s_numItems, (iChunk + 1) * kChunkItems);
  for (int i = iChunk * kChunkItems; i < end; i++)
    s_hashItem(h, i);
  MD5Final(s_chunks[iChunk].bits, &h.ctx);
}

void HashItems(Hasher &h, int count, void (*item)(Hasher &, int)) {
  h.Put(count);
  s_hashItem = item;
  s_numItems = count;
  s_chunks.SetCount((count + kChunkItems - 1) / kChunkItems);
  SuppressPacifier(true); // its ticks are drawn even with showpacifier off
  RunThreadsOnIndividual(s_chunks.Count(), false, HashChunk);
  SuppressPacifier(false);
  h.Add(s_chunks.Base(), s_chunks.Count() * sizeof(MD5Value_t));
  s_chunks.Purge();
}

// What the walk and the form factor read of a patch.
void HashPatch(Hasher &h, int i) {
  const CPatch &p = g_Patches[i];
  h.Put(p.origin);
  h.Put(p.normal);
  h.Put(p.planeDist);
  h.Put(p.area);
  h.Put(p.faceNumber);
  h.Put(p.clusterNumber);
  h.Put(p.child1);
  h.Put(p.child2);
  h.Put(p.ndxNext);
  h.Put(p.ndxNextParent);
  h.Put(p.ndxNextClusterChild);
  const int points = p.winding ? p.winding->numpoints : 0;
  h.Put(points);
  if (points)
    h.Add(p.winding->p, points * sizeof(Vector));
}

void HashTriangle(Hasher &h, int i) {
  // field by field: m_unused0 is never written
  const TriIntersectData_t &t =
      g_RtEnv.OptimizedTriangleList[i].m_Data.m_IntersectData;
  h.Put(t.m_flNx);
  h.Put(t.m_flNy);
  h.Put(t.m_flNz);
  h.Put(t.m_flD);
  h.Put(t.m_nTriangleID);
  h.Put(t.m_ProjectedEdgeEquations);
  h.Put(t.m_nCoordSelect0);
  h.Put(t.m_nCoordSelect1);
  h.Put(t.m_nFlags);
  // the OptiX scene and the CPU edge test are made from the vertices
  h.Add(&g_RtEnv.TriangleVertices[i * 3], 3 * sizeof(Vector));
  if (i < g_RtEnv.TriangleMaterials.Count())
    h.Put(g_RtEnv.TriangleMaterials[i]);
}

// Everything that decides the transfer lists. A new input of the walk, the rays
// or the form factor belongs here: lights.rad can make LDR and HDR differ.
void Fingerprint(MD5Value_t &digest) {
  Hasher h;

  // settings that steer the rays
  h.Put(g_bUseGPU);
  h.Put(g_bTextureShadows);
  h.Put(g_bBackfaceWTShadowCull);
  h.Put(g_bFrontfaceWTShadowCull);
  h.Put(g_bStaticPropBounce);

  HashItems(h, g_Patches.Count(), HashPatch);

  // faces: the patch trees, sky receivers, displacements
  h.Put(numfaces);
  for (int f = 0; f < numfaces; f++) {
    h.Put(faceParents[f]);
    h.Put(g_FacePatches[f]);
    h.Put(IsSky(&g_pFaces[f]));
    h.Put(g_pFaces[f].dispinfo);
  }

  // vis data and what each cluster holds
  h.Put(dvis->numclusters);
  h.Add(dvisdata, visdatasize);
  h.Put(g_ClusterLeaves.Count());
  for (int c = 0; c < g_ClusterLeaves.Count(); c++) {
    h.Put(clusterChildren[c]);
    h.Put(g_ClusterLeaves[c].leafCount);
    for (int i = 0; i < g_ClusterLeaves[c].leafCount; i++) {
      const dleaf_t &leaf = dleafs[g_ClusterLeaves[c].leafs[i]];
      h.Put(g_ClusterLeaves[c].leafs[i]);
      h.Put(leaf.firstleafface);
      h.Put(leaf.numleaffaces);
      h.Add(&dleaffaces[leaf.firstleafface],
            leaf.numleaffaces * sizeof(dleaffaces[0]));
    }
  }

  // the ray scene, and the CPU tracer's tree over it
  h.Put(g_RtEnv.TriangleMaterials.Count());
  HashItems(h, g_RtEnv.OptimizedTriangleList.Count(), HashTriangle);
  h.Put(g_RtEnv.m_MinBound);
  h.Put(g_RtEnv.m_MaxBound);
  COMPILE_TIME_ASSERT(sizeof(CacheOptimizedKDNode) == 8);
  h.Add(g_RtEnv.OptimizedKDTree.Base(),
        g_RtEnv.OptimizedKDTree.Count() * sizeof(CacheOptimizedKDNode));
  h.Add(g_RtEnv.TriangleIndexList.Base(),
        g_RtEnv.TriangleIndexList.Count() * sizeof(int32));
  if (g_bTextureShadows)
    HashShadowTextures(&h.ctx);

  MD5Final(digest.bits, &h.ctx);
}

} // namespace

bool VisReuse_PassFollows() {
  VisHandover *block = Handover();
  return block && block->passFollows;
}

bool VisReuse_Take(void **pHeap) {
  VisHandover *block = Handover();
  // the fingerprint is made only when a pass will use it
  if (!block || (!block->heap && !block->passFollows))
    return false;
  Fingerprint(s_fingerprint);
  if (!block->heap)
    return false;

  HANDLE heap = (HANDLE)block->heap;
  KeptList_t *table = (KeptList_t *)block->table;
  const bool same = block->numPatches == g_Patches.Count() &&
                    !memcmp(block->fingerprint, s_fingerprint.bits,
                            sizeof(block->fingerprint));
  block->heap = NULL;
  block->table = NULL;
  block->numPatches = 0;
  if (!same) {
    HeapDestroy(heap);
    Msg("Visibility matrix: the patches, ray scene or settings differ from "
        "the LDR pass's, building it again\n");
    return false;
  }

  for (int i = 0; i < g_Patches.Count(); i++) {
    g_Patches[i].transfers = table[i].transfers;
    g_Patches[i].numtransfers = table[i].numtransfers;
    total_transfer += table[i].numtransfers;
    if (table[i].numtransfers > max_transfer)
      max_transfer = table[i].numtransfers;
  }
  HeapFree(heap, 0, table);
  *pHeap = heap;
  Msg("Visibility matrix: reused from the LDR pass (%lld transfers)\n",
      total_transfer);
  return true;
}

// Whether the next pass can still allocate all this one did with the lists kept.
// If it could not, an allocation that failed there would send it down another
// path (the CPU supersampler, say), and the light would depend on the memory.
static bool RoomToKeep(unsigned long long bytes, const MEMORYSTATUSEX &mem) {
  PROCESS_MEMORY_COUNTERS_EX pmc = {};
  pmc.cb = sizeof(pmc);
  if (!GetProcessMemoryInfo(GetCurrentProcess(),
                            (PROCESS_MEMORY_COUNTERS *)&pmc, sizeof(pmc)))
    return false;
  // Commit: free now + what this pass gives back (all it holds but the lists)
  // >= this pass's peak. The next pass holds the lists until its own CSR upload,
  // which this peak covers; the lists are in the peak too, so this errs on the
  // side of not keeping them.
  if (mem.ullAvailPageFile + pmc.PrivateUsage < pmc.PeakPagefileUsage + bytes)
    return false;
  return mem.ullAvailPhys >= bytes; // or paging costs more than it saves
}

bool VisReuse_Keep(void *heap) {
  VisHandover *block = Handover();
  if (!block || !block->passFollows || !heap)
    return false;

  // Keeping the lists only saves time: a machine short of memory does without.
  const unsigned long long bytes =
      (unsigned long long)total_transfer * sizeof(transfer_t);
  const bool bOff = getenv("VRAD_NO_VIS_REUSE") != NULL;
  MEMORYSTATUSEX mem = {sizeof(mem)};
  KeptList_t *table = NULL;
  if (GlobalMemoryStatusEx(&mem) && !bOff && RoomToKeep(bytes, mem))
    table = (KeptList_t *)HeapAlloc((HANDLE)heap, 0,
                                    g_Patches.Count() * sizeof(KeptList_t));
  if (!table) {
    Msg("Visibility matrix: not kept for the HDR pass (%.0f MB of lists, "
        "%.0f MB of RAM and %.0f MB of commit free%s)\n",
        bytes / (1024.0 * 1024.0), mem.ullAvailPhys / (1024.0 * 1024.0),
        mem.ullAvailPageFile / (1024.0 * 1024.0),
        bOff ? ", VRAD_NO_VIS_REUSE set" : "");
    return false;
  }

  // numtransfers stays, as in FreeTransferLists
  for (int i = 0; i < g_Patches.Count(); i++) {
    table[i].transfers = g_Patches[i].transfers;
    table[i].numtransfers = g_Patches[i].numtransfers;
    g_Patches[i].transfers = NULL;
  }
  block->heap = heap;
  block->table = table;
  block->numPatches = g_Patches.Count();
  memcpy(block->fingerprint, s_fingerprint.bits, sizeof(block->fingerprint));
  Msg("Visibility matrix: %.1f MB of transfer lists kept for the HDR pass\n",
      bytes / (1024.0 * 1024.0));
  return true;
}
