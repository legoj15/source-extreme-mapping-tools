//========= bspwalk: native BSP walker (docs/bsp_walker_rebuild.md) ==========//
//
// Purpose: plain types shared by the host (MSVC) and the OptiX kernels
//          (bw_arcs.cu, bw_fan.cu; nvcc). No includes, no C++ beyond POD structs.
//
//=============================================================================//

#ifndef BW_ARC_TYPES_H
#define BW_ARC_TYPES_H

#define BW_MESH_STAND	0
#define BW_MESH_CROUCH	1
#define BW_MESH_VIS		2	// #14 tier B: the shrunk opaque solid brushes (sight occluders)
#define BW_MESH_COUNT	3

// Consecutive chords overlap by this much (units) at each interior joint, so a
// face crossed exactly at a joint is strictly inside one of the two rays.
#define BW_ARC_JOINT_OVERLAP	( 1.0f / 64.0f )

// One ballistic feet-point arc, in float for the GPU. Before tKick the height
// is oz + vz t - g0 t^2 / 2 with g0 = gravity + dg0 (dg0 is 0 except inside a
// trigger_push, where g0 = gravity - push z speed may be negative); at tKick
// (an air jump or leaving a push, 0 = none) the vertical speed is reset to
// vzKick and gravity is the plain one. XY moves at (vx, vy) throughout. The arc
// is traced as nSeg[0] equal chords over [0, tKick] (or [0, tEnd] without a
// kick) and nSeg[1] over [tKick, tEnd]; the host picks the counts so every
// chord stays within the sagitta bound of the parabola. A straight segment a -> b
// is the arc o = a, v = b - a, dg0 = -gravity, tEnd = 1, nSeg = { 1, 0 } (tier B
// visibility rays, bw_vis.cpp).
struct BwArc
{
	float ox, oy, oz;
	float vx, vy, vz;
	float tKick, vzKick;
	float dg0;
	float tEnd;
	unsigned short nSeg[2];
	unsigned int mesh;		// BW_MESH_*
};

struct BwArcLaunchParams
{
	const BwArc *arcs;
	unsigned char *blocked;			// out: 1 when the arc hits its mesh
	unsigned int numArcs;
	float gravity;
	unsigned long long gas[BW_MESH_COUNT];	// OptixTraversableHandle per mesh

	// The #35 sweep (__raygen__sweep, same module): thread (r, i) pairs eye
	// sweepIdx[i] with the sample at place sweepRayBase + r of the slot (the face's
	// samples in bw_vis.cpp's confirmation order, BwVis_ConfirmOrder: ray index =
	// sample index, #196; a slot of the face pass's stage D goes on with them in tile
	// order, #176, BwVis_SweepPlaceSample), and traces the segment on BW_MESH_VIS
	// exactly as a zero-gravity arc of one chord. Any clear pair sets *sweepClear.
	const float *eyes;				// xyz per eye: of the uploaded block, or the slot's own (#176)
	const unsigned int *sweepIdx;	// this launch's eyes (indices into 'eyes')
	const double *sweepSamples;		// per place of the slot: p xyz, n xyz
	unsigned int *sweepClear;		// out: 1 when some pair is clear (in: 0)
	// #114: when sweepOut is set, every clear pair is listed (i * sweepRays + r, r local to the launch) up to
	// sweepOutCap, *sweepOutCount counting them all (past the cap: the list is incomplete),
	// and a clear pair does not stop the launch; with one-way occluders the CPU then tests
	// only the listed pairs against them
	unsigned long long *sweepOut;
	unsigned int *sweepOutCount;	// in: 0
	unsigned int sweepOutCap;
	unsigned int sweepEyes, sweepRays, sweepNumSamples;
	unsigned int sweepRayBase;		// the launch's ray r is place sweepRayBase + r (a launch covers a range of them)
	unsigned int sweepTwoSided;		// 1: no back-face test of the sample
	unsigned long long sweepKey;	// face index << 32 (the drop audit's hash key)
	// #141: when listing with sweepDirGas set, a clear pair is traced again against the one-way
	// occluders' hulls (sweepDirGas, hit group record 1: __anyhit__sweepdir), and one that
	// BwSweepDirSure (bw_sweepdir.h) finds surely blocked by an occluder it meets is dropped: not
	// listed, counted in *sweepDropped. Per triangle its occluder (sweepDirPrim); per occluder its
	// planes by plane index, sweepDirOfs[o] .. sweepDirOfs[o + 1] (plane a: sweepDirPlanes[4 * a ..
	// 4 * a + 3], n xyz and d of bw_vis.cpp s_DirPlanes), and per plane index sweepDirSure and
	// sweepDirCellOfs, the offset of its cell tree in sweepDirCells (#176).
	unsigned long long sweepDirGas;	// OptixTraversableHandle, 0: no filter
	const unsigned int *sweepDirPrim;
	const double *sweepDirPlanes;
	const unsigned char *sweepDirSure;
	const unsigned int *sweepDirOfs;
	const unsigned int *sweepDirCellOfs;
	const double *sweepDirCells;
	unsigned long long *sweepDropped;	// in: 0
	// #176, BSPWALK_DEBUG: nonzero, a dropped pair whose hash (Mix64( sweepKey ^ pair )) is a
	// multiple of this is also listed, with BW_SWEEP_AUDIT_BIT set, for the CPU to re-check
	unsigned int sweepAudit;
};
// #176: the bit a listed pair carries when the filter dropped it (sweepAudit)
#define BW_SWEEP_AUDIT_BIT	( 1ull << 63 )

// The #14 tier B eye fan on the GPU (bw_fan.cu, its own module and pipeline).
// Launch (numRays, eyes in this batch): ray x of eye y finds its first occluder
// (closest hit on occGas, maxT when none; then the one-way occluders on their own
// GAS up to that distance, __anyhit__dir), then marks every face whose padded slab
// on faceGas it meets before that distance plus 'past', for an eye whose cluster's
// PVS holds one of the face's clusters.
struct BwFanLaunchParams
{
	const float *eyes;				// xyz per eye of this batch
	const float *dirs;				// xyz per fan direction
	const unsigned int *primFace;	// faceGas triangle -> face index
	const float *faceN;				// per face: the plane normal xyz and w = 1 to test the facing (one-sided)
	unsigned char *visible;			// per face: set to 1 when marked (in and out)
	float *tOut;					// -vischeck: the occluder distance per ray, ray-major per eye; or null
	unsigned int numRays;
	float maxT;						// no occluder: the ray runs this far
	float past;						// faces are marked up to the occluder distance plus this
	float facingTol;				// a one-sided face is marked while n . dir < this
	// Faces whose crossing region is unbounded (zero-area faces), tested in
	// the raygen program instead of as meshes. Per plate, in order: the face
	// index and the half-plane count h (both as uint bits), the plane n xyz and
	// d (n . x = d), then h half-planes m xyz and c (m . x <= c). A ray marks
	// the face when some point of it up to the occluder distance plus 'past'
	// is within 'pad' of the plane and of every half-plane.
	const float *plates;
	unsigned int numPlates;
	float pad;
	// The PVS gate (#77, bw_vis.cpp FanEyeMaySee): a ray marks a face only when its eye's
	// cluster's PVS holds one of the face's clusters. eyeCl per eye of this batch (-1: no
	// gate); per face its clusters faceCl[faceClOfs[f] .. faceClOfs[f + 1]) (none: no gate);
	// pvs: a row of pvsRowBytes per cluster.
	const int *eyeCl;
	const int *faceClOfs;
	const int *faceCl;
	const unsigned char *pvs;
	unsigned int pvsRowBytes;
	// The one-way occluders (#77, bw_vis.cpp FanOneWayMesh) on dirGas, traced up to the occGas
	// distance: a hit on occluder dirPrim[triangle] stops the ray only where bw_vis.cpp
	// NearestOccluder surely stops it, by dirSlop margins (__anyhit__dir). Per occluder its real
	// planes dirPlanes[dirOfs[o] .. dirOfs[o + 1]) (n xyz, d: 4 floats each) and dirDrawn per plane.
	const unsigned int *dirPrim;
	const float *dirPlanes;
	const unsigned char *dirDrawn;
	const unsigned int *dirOfs;
	float dirSlop;
	unsigned long long occGas, faceGas, dirGas;	// OptixTraversableHandle
};

#endif // BW_ARC_TYPES_H
