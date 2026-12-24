// #204: -both runs the VRAD DLL twice in one process, for LDR and then HDR.
// The HDR pass takes the LDR pass's transfer lists when everything they are
// made from is the same (docs/vrad_visibility_matrix.md).
#ifndef VISMAT_REUSE_H
#define VISMAT_REUSE_H

// What outlives the DLL: vrad_rtx.exe owns this block and exports it. The
// launcher includes this header, so plain types only.
struct VisHandover {
  int size;        // sizeof(VisHandover): launcher and DLL must agree
  int version;     // VIS_HANDOVER_VERSION
  int passFollows; // the launcher sets it before each pass
  // Left by the DLL for the next pass; heap is NULL when there is nothing.
  void *heap;  // private Win32 heap holding the lists and the table
  void *table; // in heap: each patch's list
  int numPatches;
  unsigned char fingerprint[16]; // of what the lists were made from
};

#define VIS_HANDOVER_VERSION 1
#define VIS_HANDOVER_EXPORT "VRadVisHandover" // VisHandover *VRadVisHandover()

// The DLL's side (vismat_reuse.cpp).
// True: the earlier pass's lists are now this pass's, in *pHeap.
bool VisReuse_Take(void **pHeap);
bool VisReuse_PassFollows();
// True: the heap of this pass's lists now belongs to the next pass.
bool VisReuse_Keep(void *heap);

#endif // VISMAT_REUSE_H
