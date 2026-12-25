//========= bspwalk: native BSP walker (docs/bsp_walker_rebuild.md) ==========//
//
// Purpose: Stage 5 (#14), face visibility tiered by proof strength.
//
//          Tier A: a face none of whose leaves (dleaffaces, all of them) is in
//          the PVS of any eye cluster. Reflective faces (the Water shader,
//          func_reflective_glass) that stay visible add their own clusters to
//          the eye clusters, until nothing changes: a reflection is a second
//          camera, so its view joins the proof.
//
//          Tier B (CPU reference): occluders are the opaque solid brushes only
//          (CONTENTS_SOLID without WINDOW / GRATE / TRANSLUCENT / water; vbsp
//          already strips SOLID from any brush with a see-through material),
//          shrunk 1/32u. An eye fan marks every face its rays hit first; then
//          each face still unmarked is sampled (<= 4u grid, edges inset 1/16u)
//          and traced to eyes in clusters whose PVS holds it, one eye per
//          angular bin per 32u tile, and through each visible reflective face
//          to mirrored eyes. A face no ray reaches is tier B.
//
//=============================================================================//

#include "cmdlib.h"
#include "bsplib.h"
#include "bspflags.h"
#include "threads.h"
#include "filesystem_tools.h"
#include "tier0/platform.h"
#include "tier1/KeyValues.h"
#include "tier1/utlbuffer.h"
#include "bw_vis.h"
#include "bw_eyestore.h"
#include "bw_optix.h"
#include "bw_sweepdir.h"
#include <mutex>
#include "bw_hash.h"
#include "bw_util.h"
#include "bw_bvh.h"

#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <limits.h>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <unordered_set>

// Occluders are shrunk by OCC_SHRINK (bw_vis.h; the safe direction: more is visible).
// A ray crosses an occluder only when it runs at least this far inside it.
static const double OCC_DEPTH = 1e-6;
// Face samples: edges inset by this; lifted off the face by this.
static const double FACE_INSET = 1.0 / 16.0;
static const double FACE_LIFT = 1.0 / 256.0;
// Samples are grouped in cubes this big for the angular eye choice.
static const double FACE_TILE = 32.0;
// At most this many samples on one face; a larger face gets a coarser grid.
static const int FACE_MAX_SAMPLES = 1 << 18;
// A fan ray marks the faces it crosses up to this far past its first occluder.
static const double FAN_PAST = 0.05;
static const double FAN_MAX_T = 131072.0;
// At most this many candidate eyes per face go to the binned tiles (CapPositions
// thins them beyond): many times the eyes the finest bin level can use. Past it the
// confirmation still pairs every candidate (the candidate sweep, RunSweep).
static const int FACE_MAX_CANDIDATES = 1 << 16;
// Segments per GPU launch of the face and mirror passes: the arc path's ARC_GPU_BATCH
// (bw_arcs.cpp), a memory bound only.
static const int VIS_GPU_BATCH = 8 * 1024 * 1024;
// A mirror hit point may lie this far outside the reflective face (safe side).
static const double MIRROR_TOL = 1e-2;

const char *VisReasonName( int why )
{
	static const char *s_Names[WHY_COUNT] = { "pvs", "rays", "fan", "ray", "mirror", "brush_entity", "no_tierb", "bad_lump",
											  "no_eye", "solid_view" };
	return ( why >= 0 && why < WHY_COUNT ) ? s_Names[why] : "?";
}

//-----------------------------------------------------------------------------
// Small geometry
//-----------------------------------------------------------------------------
// The segment runs more than OCC_DEPTH inside the convex with every plane moved out by 'grow' (n . x <= d + grow; negative: in).
static bool SegmentCrossesConvexGrown( const dvec3 &a, const dvec3 &b, const DPlane *planes, int numPlanes, double grow )
{
	dvec3 d = b - a;
	double t0 = 0.0, t1 = 1.0;
	for ( int k = 0; k < numPlanes; k++ )
	{
		double denom = DDot( planes[k].n, d );
		double num = planes[k].d + grow - DDot( planes[k].n, a );
		if ( fabs( denom ) < 1e-300 )
		{
			if ( num <= 0 )
				return false;	// outside, or running along the face: touching is free
			continue;
		}
		double t = num / denom;
		if ( denom < 0 )
			t0 = MAX( t0, t );
		else
			t1 = MIN( t1, t );
		if ( t0 >= t1 )
			return false;
	}
	return ( t1 - t0 ) * DLength( d ) > OCC_DEPTH;
}

bool SegmentCrossesConvex( const dvec3 &a, const dvec3 &b, const DPlane *planes, int numPlanes )
{
	return SegmentCrossesConvexGrown( a, b, planes, numPlanes, 0.0 );
}

// Is p inside the convex with every plane moved out by 'grow'?
static inline bool PointNearConvex( const dvec3 &p, const DPlane *planes, int numPlanes, double grow )
{
	for ( int k = 0; k < numPlanes; k++ )
	{
		if ( DDot( planes[k].n, p ) > planes[k].d + grow )
			return false;
	}
	return true;
}

// The entry parameter of the ray o + t dir (t in [0, tMax]) into the convex,
// or -1 when it does not pass through it.
static double RayEnterConvex( const dvec3 &o, const dvec3 &dir, double tMax, const DPlane *planes, int numPlanes )
{
	double t0 = 0.0, t1 = tMax;
	for ( int k = 0; k < numPlanes; k++ )
	{
		double denom = DDot( planes[k].n, dir );
		double num = planes[k].d - DDot( planes[k].n, o );
		if ( fabs( denom ) < 1e-300 )
		{
			if ( num <= 0 )
				return -1;	// outside, or running along the face: touching is free
			continue;
		}
		double t = num / denom;
		if ( denom < 0 )
			t0 = MAX( t0, t );
		else
			t1 = MIN( t1, t );
		if ( t0 >= t1 )
			return -1;
	}
	return ( t1 - t0 ) > OCC_DEPTH ? t0 : -1;
}

dvec3 MirrorPoint( const dvec3 &e, const dvec3 &n, double d )
{
	return e - n * ( 2.0 * ( DDot( n, e ) - d ) );
}

dvec3 FibonacciDir( int i, int n )
{
	const double golden = 3.14159265358979323846 * ( 3.0 - sqrt( 5.0 ) );
	double z = 1.0 - ( 2.0 * i + 1.0 ) / n;
	double r = sqrt( MAX( 0.0, 1.0 - z * z ) );
	double phi = golden * i;
	return dvec3( r * cos( phi ), r * sin( phi ), z );
}

int OctBin( const dvec3 &dir, int bins )
{
	double s = fabs( dir.x ) + fabs( dir.y ) + fabs( dir.z );
	if ( !( s > 0 ) )
		return 0;
	double x = dir.x / s, y = dir.y / s;
	if ( dir.z < 0 )
	{
		double ox = ( 1.0 - fabs( y ) ) * ( x >= 0 ? 1.0 : -1.0 );
		double oy = ( 1.0 - fabs( x ) ) * ( y >= 0 ? 1.0 : -1.0 );
		x = ox;
		y = oy;
	}
	int u = (int)( ( x + 1.0 ) * 0.5 * bins ), v = (int)( ( y + 1.0 ) * 0.5 * bins );
	u = MAX( 0, MIN( bins - 1, u ) );
	v = MAX( 0, MIN( bins - 1, v ) );
	return u + v * bins;
}

//-----------------------------------------------------------------------------
// State
//-----------------------------------------------------------------------------
struct VisFace
{
	int model;
	dvec3 n;
	double d;
	DWinding w;				// world space
	const std::vector<dvec3> *tris;	// displacement render triangles (3 points each), CollisionWorld's
	dvec3 mins, maxs;
	bool reflective;
	bool twoSided;			// $nocull or water: no back-face culling
	bool disp;
	bool bad;				// lump data out of range (a rejected displacement): kept visible
};

static std::vector<VisFace> s_Faces;
static std::vector<int> s_FaceClOfs, s_FaceCl;		// face -> clusters (CSR, -1 excluded)
static std::vector<DPlane> s_OccPlanes;
static std::vector<int> s_OccOfs;
static Bvh s_OccBvh, s_FaceBvh;
// One-way occluders (#77): opaque world brushes with a nodraw side open to the map. The
// engine draws nothing on that side, so a segment entering there sees through the brush
// (its other sides face away); one entering through a drawn side from open space meets a
// drawn face (DirSegmentBlocks decides where). Their planes are shrunk like s_OccPlanes;
// s_DirDrawn says per plane whether its brush side is drawn. Not on the GPU face-pass mesh: a
// clear GPU segment is checked against them on the CPU (GpuAnyFree, SweepPairs); the GPU
// fan has them on a mesh of their own, decided per hit as NearestOccluder decides (FanOneWayMesh).
static std::vector<DPlane> s_DirPlanes;
static std::vector<unsigned char> s_DirDrawn;
// The fan's reading of s_DirDrawn (DirFanDrawnSides): also drawn where one opaque brush wholly
// covers a nodraw side.
static std::vector<unsigned char> s_DirFanDrawn;
static std::vector<int> s_DirOfs, s_DirSrc;			// s_DirSrc: the world brush of each
static Bvh s_DirBvh;
// Every world brush, unshrunk, when there are one-way occluders: a drawn side entered where
// another brush covers it emits no face there (DirSegmentBlocks' run walk and probe).
// s_BrushDrawn says per plane whether its brush side is drawn.
static std::vector<DPlane> s_BrushPlanes;
static std::vector<unsigned char> s_BrushDrawn;
static std::vector<int> s_BrushOfs;
// per brush of the table: opaque solid (OpaqueSolid), the only kind a run is made of
static std::vector<unsigned char> s_BrushRun;
static std::vector<int> s_BrushSrc;		// per brush of the table: its world brush (#141)
static Bvh s_BrushBvh;
static inline bool HasDirOccluders()
{
	return s_DirOfs.size() > 1;
}
// #134: the two-sided occluders' real (unshrunk) shapes, seam fillers left out, for the CPU
// re-check of a clear pair (RealBlocked). A segment clear of the OCC_SHRINK copies may still run up
// to OCC_SHRINK deep through a real brush: a grazing ray clipping an edge, nearly parallel to the
// face, that only the shrink lets through. The re-check holds every brush to its margin
// (RealMargin: REAL_SHRINK at map scale) instead, except one an end of the segment lies within
// REAL_NEAR of (the face's own brush, a wall the eye stands at, a mirror's): there the OCC_SHRINK
// copies alone decide, as before. It only ever blocks more, in two cases (#164): a segment that
// runs deeper than the margin through a brush the OCC_SHRINK copies treat as opaque (the graze
// above), and any segment through a brush thinner than 2 * OCC_SHRINK (1/16u) across some direction
// but thicker than about twice the margin. Such a brush's OCC_SHRINK copy is empty, so the shrunk
// test never blocked at it and the GPU face-pass mesh leaves it out (OccluderMesh: "a sliver
// thinner than the shrink"); the re-check makes it opaque to the face pass (not a brush reaching
// 65536u or more on some axis: its margin is OCC_SHRINK and the re-check skips it, see below).
// The engine draws those brushes, so that is right. The fan is not re-checked: a face it reaches
// through a graze or such a sliver stays visible (the safe side).
static std::vector<DPlane> s_RealPlanes;
static std::vector<int> s_RealOfs, s_RealSrc;		// s_RealSrc: as s_OccSrc
static Bvh s_RealBvh;
// The re-check's margin is per brush (RealMargin): REAL_SHRINK_ULPS float ulps at the brush's
// largest |coordinate| (brush planes and vertices, and the eye samples, are float data, so a
// clear graze can read as up to about an ulp deep), never below REAL_SHRINK and at most
// OCC_SHRINK, where the re-check cannot block for that brush (RealBlocked skips it: the shrunk
// copies alone decide, as before #134). An ulp is 1/1024u from 8192u, 1/512u from 16384u,
// 1/256u from 32768u and 1/128u from 65536u, so the margin is 1/256u while the brush's largest
// |coordinate| on any axis is below 16384u, 1/128u below 32768u, 1/64u below 65536u, and from
// 65536u the re-check is off for that brush (#164). The engine's own limit is 16384u
// (MAX_COORD_INTEGER), so on a map the engine can load every margin is 1/256u; the wider ones
// are for the tool's coordinate box, which reaches 131072u (EYE_BASE_HALFSIZE).
static const double REAL_SHRINK = 1.0 / 256.0;
static const double REAL_SHRINK_ULPS = 4.0;
static std::vector<double> s_RealMargin;	// per two-sided occluder (s_RealOfs)
static std::vector<double> s_DirMargin;		// per one-way occluder (s_DirOfs)
// A brush an end of the segment lies within this of (planes grown by it) is left to the
// OCC_SHRINK copies: the face sample is lifted FACE_LIFT off its own brush.
static const double REAL_NEAR = OCC_SHRINK;
static inline bool HasClearRecheck()
{
	return HasDirOccluders() || s_RealOfs.size() > 1;
}
// The re-check's margin for a brush with bounds mins .. maxs (see REAL_SHRINK_ULPS).
static double RealMargin( const dvec3 &mins, const dvec3 &maxs )
{
	double m = 0;
	for ( int a = 0; a < 3; a++ )
		m = MAX( m, MAX( fabs( mins[a] ), fabs( maxs[a] ) ) );
	if ( m <= 0 )
		return REAL_SHRINK;
	int e;
	frexp( m, &e );		// m = f 2^e, f in [0.5, 1): a float's ulp at m is 2^(e - 24)
	return MIN( OCC_SHRINK, MAX( REAL_SHRINK, REAL_SHRINK_ULPS * ldexp( 1.0, e - 24 ) ) );
}
// Per face, set by the ray passes. The fan pass has many threads testing and marking the same
// faces, so every access is a relaxed atomic: a face only ever goes from 0 to a reason, and a
// thread that misses a fresh mark repeats a test.
static std::unique_ptr< std::atomic<unsigned char>[] > s_Visible;
static inline int VisibleGet( int f )
{
	return s_Visible[f].load( std::memory_order_relaxed );
}
static inline void VisibleSet( int f, int v )
{
	s_Visible[f].store( (unsigned char)v, std::memory_order_relaxed );
}
// #149: per face, 1 once an eye other than an env_cubemap viewpoint has seen it (or a rule kept it
// visible untested, which says nothing about whose eye would see it), as relaxed as s_Visible. A
// cubemap viewpoint is an eye like any other for hiding, so s_Visible is set by any eye; a face
// visible but without this mark is cubemap_only. A face goes on being tested while only cubemap
// eyes have seen it (Settled): the fan's player eyes and the face pass's search for a player eye.
// That search only ever looks at faces already visible, so it never moves a hidden face (the tiers
// stay exactly what they were); faces outside tier B are marked at the start.
static std::unique_ptr< std::atomic<unsigned char>[] > s_Player;
static inline bool PlayerGet( int f )
{
	return s_Player[f].load( std::memory_order_relaxed ) != 0;
}
static inline void PlayerSet( int f )
{
	s_Player[f].store( 1, std::memory_order_relaxed );
}
static inline bool Settled( int f )
{
	return VisibleGet( f ) && PlayerGet( f );
}
static int s_nClusters, s_RowBytes;
static std::vector<unsigned char> s_Pvs;			// numClusters rows
static const EyeVolume *s_pEyes;
static const VisOptions *s_pVisOpts;
// The eye set (#39): its store, and its eyes in buckets. With vis data a bucket is a cluster
// (bucket c = cluster c: its runs, EyeClusterFacts), without one an eye tile that holds samples
// (one run, the whole tile). Per bucket its runs (CSR), how many eyes, and their float box.
static EyeStore *s_pStore;
// #39 stage C: the refinement level the face pass runs at (0: the eye set's spacing). At a level
// s_pStore is that level's store and s_PassFaces the faces still hidden.
static int s_RefineLevel;

// #196, off unless BSPWALK_PAIRSTATS is set (read once, at the start of the vis run): for every face,
// per refinement level and per kind (direct, through a mirror), the eyes, the (eye, sample) pairs an
// exhaustive confirmation has to make (every candidate eye with every confirm sample) and the pairs
// the confirmation passes that ran to the end without a clear pair did make (counted where they are
// handed out: ConfirmPairs' walk, the sweep kernel's launches). For a face that ends hidden the two
// must be equal; PairStatsReport prints both and the faces where they differ. Nothing here changes a
// tier or a ray.
#define PAIRSTATS_LEVELS ( EYE_MAX_REFINE + 1 )
static std::unique_ptr< std::atomic<long long>[] > s_PairStatsPairs, s_PairStatsEyes, s_PairStatsTraced;
static int s_PairStatsFaces;
static inline void PairStatsAdd( int fi, int mirror, long long eyes, long long samples, long long traced )
{
	if ( !s_PairStatsPairs )
		return;
	const size_t at = ( (size_t)s_RefineLevel * 2 + ( mirror >= 0 ? 1 : 0 ) ) * (size_t)s_PairStatsFaces + (size_t)fi;
	s_PairStatsPairs[at].fetch_add( eyes * samples, std::memory_order_relaxed );
	s_PairStatsEyes[at].fetch_add( eyes, std::memory_order_relaxed );
	s_PairStatsTraced[at].fetch_add( traced, std::memory_order_relaxed );
}
// The report, after the tiers are final: only the faces that end tier B count.
static void PairStatsReport( const VisResult &out, int nf )
{
	struct Bucket { long long faces, pairs; };
	Bucket byKind[2] = { { 0, 0 }, { 0, 0 } };
	Bucket bySamples[4] = { { 0, 0 }, { 0, 0 }, { 0, 0 }, { 0, 0 } };	// mean samples per eye: <= 24, <= 256, <= 4096, more
	long long levelPairs[PAIRSTATS_LEVELS] = { 0 }, levelEyes[PAIRSTATS_LEVELS] = { 0 };
	long long total = 0, eyes = 0, traced = 0;
	int faces = 0, short_ = 0, firstShort = -1;
	long long firstShortTraced = 0, firstShortPairs = 0;
	struct Top { long long pairs; int fi; };
	std::vector<Top> top;
	long long maxPass = 0, maxPassEyes = 0;
	int maxPassFace = -1, maxPassLevel = 0, maxPassKind = 0;
	const size_t row = (size_t)nf;
	for ( int f = 0; f < nf; f++ )
	{
		if ( out.tier[f] != TIER_B )
			continue;
		long long fp = 0, fe = 0, ft = 0, kp[2] = { 0, 0 };
		for ( int level = 0; level < PAIRSTATS_LEVELS; level++ )
		{
			for ( int kind = 0; kind < 2; kind++ )
			{
				const size_t at = ( (size_t)level * 2 + kind ) * row + (size_t)f;
				const long long p = s_PairStatsPairs[at].load( std::memory_order_relaxed );
				const long long e = s_PairStatsEyes[at].load( std::memory_order_relaxed );
				ft += s_PairStatsTraced[at].load( std::memory_order_relaxed );
				fp += p;
				fe += e;
				kp[kind] += p;
				levelPairs[level] += p;
				levelEyes[level] += e;
				if ( p > maxPass )
					maxPass = p, maxPassEyes = e, maxPassFace = f, maxPassLevel = level, maxPassKind = kind;
			}
		}
		if ( !fp && !ft )
			continue;
		faces++;
		total += fp;
		eyes += fe;
		traced += ft;
		if ( ft != fp )
		{
			if ( !short_++ )
				firstShort = f, firstShortTraced = ft, firstShortPairs = fp;
		}
		for ( int kind = 0; kind < 2; kind++ )
		{
			byKind[kind].faces += kp[kind] > 0;
			byKind[kind].pairs += kp[kind];
		}
		const double mean = (double)fp / (double)MAX( 1LL, fe );
		Bucket &b = bySamples[mean <= 24 ? 0 : mean <= 256 ? 1 : mean <= 4096 ? 2 : 3];
		b.faces++;
		b.pairs += fp;
		Top tp = { fp, f };
		top.push_back( tp );
	}
	std::sort( top.begin(), top.end(), []( const Top &a, const Top &b ) { return a.pairs != b.pairs ? a.pairs > b.pairs : a.fi < b.fi; } );
	Msg( "vis: pair stats (#196): %d faces end tier B after a confirmation ran to the end (%d direct, %d through a mirror)\n", faces,
		 (int)byKind[0].faces, (int)byKind[1].faces );
	Msg( "vis: pair stats: %lld candidate eyes confirmed; the confirmation traced %lld pairs for them, every eye with every sample is "
		 "%lld; direct %lld, through a mirror %lld\n", eyes, traced, total, byKind[0].pairs, byKind[1].pairs );
	if ( short_ )
		Msg( "vis: pair stats: %d of those faces traced another number of pairs than every eye with every sample (first: face %d, "
			 "%lld traced of %lld)\n", short_, firstShort, firstShortTraced, firstShortPairs );
	else
		Msg( "vis: pair stats: every one of those faces traced exactly every eye with every sample\n" );
	for ( int level = 0; level < PAIRSTATS_LEVELS; level++ )
	{
		if ( levelPairs[level] )
			Msg( "vis: pair stats: level %d: %lld eyes, %lld exhaustive pairs\n", level, levelEyes[level], levelPairs[level] );
	}
	static const char *names[4] = { "<= 24", "25..256", "257..4096", "> 4096" };
	for ( int k = 0; k < 4; k++ )
		Msg( "vis: pair stats: faces with %s samples (mean per eye): %lld, %lld exhaustive pairs\n", names[k], bySamples[k].faces,
			 bySamples[k].pairs );
	if ( maxPassFace >= 0 )
		Msg( "vis: pair stats: largest single pass: face %d at level %d%s: %lld eyes, %lld pairs (%.1f samples per eye)\n", maxPassFace,
			 maxPassLevel, maxPassKind ? " through a mirror" : "", maxPassEyes, maxPass, (double)maxPass / (double)MAX( 1LL, maxPassEyes ) );
	for ( size_t k = 0; k < top.size() && k < 5; k++ )
		Msg( "vis: pair stats: largest face #%d (all levels): face %d, %lld pairs\n", (int)k + 1, top[k].fi, top[k].pairs );
}
static std::vector<int> s_BucketOfs;
static std::vector<EyeRun> s_BucketRuns;
static std::vector<long long> s_BucketCount;
static std::vector<float> s_BucketBox;				// per bucket: its eyes' mins xyz, maxs xyz
static bool s_bBarePvs;				// vis data present: a bare cluster sees only its PVS (else it may see every face)
// real (not skybox-mapped) samples of viewpoint sources whose point is in a solid
// leaf (cluster -1, so no PVS row): a camera there draws every cluster, so a face it
// sees stays visible (SolidSeesFace, WHY_SOLIDVIEW). EyeVolume::solidEyes.
static std::vector<EyeSample> s_SolidEyes;
static std::vector< std::vector<int> > s_SolidSkip;	// per s_SolidEyes: the occluders that hold it
// At most this many (face sample, solid sample) segments per face and path in
// SolidSeesFace; past it the face stays visible untested.
static const long long SOLID_MAX_PAIRS = 1 << 20;
// An eye region counts as in front of a face only past this: the eye
// descent hands each side of a node plane the piece parts up to 1e-4 beyond it
// (bw_eyes EYE_SPLIT_EPS), so regions reach that far past faces on node planes.
// A sample counts as in front past 1e-6: an eye region reaching (1e-6, 1e-3]
// in front of a face whose samples are all behind it is accepted as hidden.
// The exact point hull of the parts is held to the same margin less HULL_SLACK
// (#155, RegionInFront): the hull's own reduction can sit that far inside.
static const double REGION_MARGIN = 1e-3;
static const FanEye *s_FanEyes;						// EyeVolume::fanEyes
static int s_nFanEyes;
static std::vector<int> s_Reflective;				// reflective faces that stay visible to tier A
// per s_Reflective: the mirror as traced, a copy of its face; a displacement's (one entry per
// reflection plane it may show, #78) carries that plane as n, d (BwVis_DispMirrorPairs)
static std::vector<VisFace> s_MirrorFace;
// per s_Reflective: the eyes in front of it that may see it (past the cap the thinned set), gathered
// when a face still hidden in front of it needs them (GatherMirrorEyes)
static std::vector< std::vector<dvec3> > s_MirrorEyes;
static std::vector< std::vector<long long> > s_MirrorIds;	// ... and their eye ids
static std::vector< std::vector<long long> > s_MirrorCube;	// ... the env_cubemap ones among those, sorted (#149)
// per s_Reflective: MIRROR_BARE when no ray test can speak for it (a bare eye cluster may
// see it, or its eye region is untestable), else MIRROR_SOLID when a viewpoint sample in
// solid lies in front of it (the mirror loop then traces through it from those samples), else
// MIRROR_TESTED (MirrorStatusPass)
enum { MIRROR_TESTED = 0, MIRROR_BARE = 1, MIRROR_SOLID = 2 };
static std::vector<unsigned char> s_MirrorBare;
static std::vector<int> s_PassFaces;
// per face: its candidates (or, for a mirror's face, the mirror's) passed the cap and were thinned.
// Set from the main thread, after a count pass; atomic as it always was. Not reset between the
// refinement levels (#39 stage C): vis.capped_faces counts the faces capped at any level, the union.
static std::vector< std::atomic<unsigned char> > s_FaceCapped;
static std::vector<unsigned char> s_MirrorCapped;	// per s_Reflective: s_MirrorEyes is a thinned set
// Per-thread counters, a row to a thread on its own cache lines (as bw_walk.cpp's PaddedInt):
// rows written by different threads must not share one.
struct alignas( 64 ) VisCounters
{
	long long rays[3];			// fan rays; face and mirror: VisStats::rayUnit
	long long check[5];			// -vischeck: segments, gpu-only blocked, cpu-only blocked, failed launches, unexplained
	double checkMaxDist;		// largest grazing distance of a disagreement
	int checkTiles;				// tile levels whose any-free outcome differs
	int confirmHits;			// faces ConfirmPairs found visible
	int sweptFaces;				// faces a candidate sweep ran for (their candidates, or a mirror's, passed the cap)
	int sweptVisible;			// ... of which it found a clear ray: the thinned set alone would have hidden them
	long long mirrorRuledOut;	// (face, mirror) paths the PVS rules out (MirrorRuledOut), not traced
	int sweptMirror;			// sweeps through a capped mirror (SweepThroughMirror), one per face and mirror
	// #177: faces marked a player's where the rule does not tell whose eye saw them (FaceMirrorOne):
	// by the sweep through a capped mirror, by a capped mirror's thinned picks, by a viewpoint in solid.
	// The two mirror *Cube ones count those whose mirror has a cubemap eye among its thinned picks
	// (s_MirrorCube is not empty). For the picks that is an upper bound of the finds a cubemap eye
	// made: the tiles pair picks only, and a pick behind the face, or a player's find beside a
	// cubemap pick, is counted all the same. For the sweep it is no bound: the sweep also pairs the
	// candidates that are not picks. The solid ones (#177 item 2) split by the eye's source:
	// claimedSolidView the faces the solid block gave a player (the player viewpoints in solid,
	// every source but an env_cubemap's, saw it or the verdict could not tell), claimedSolidViewCube
	// those it found seen by env_cubemap viewpoints in solid only (FaceSeenByAny: the face ends
	// cubemap_only unless a finer level finds a player eye for it; a "cannot tell" verdict
	// counts there too).
	int claimedMirrorSweep, claimedMirrorSweepCube, claimedMirrorPicks, claimedMirrorPicksCube;
	int claimedSolidView, claimedSolidViewCube;
	long long sweepEyes;		// eyes the candidate sweeps paired, and the kept eyes of the paired runs of a sweep through a capped mirror (some left unpaired by MirrorEyeMayPass)
	long long fanCheck[2];		// -vischeck with the GPU fan: rays compared, rays the GPU stopped short on
	double fanShort;			// the largest such shortfall
	long long sweepListed;		// clear pairs the sweep kernel listed for the CPU re-check (#114; stage D's too, #176)
	long long sweepDropped;		// ... and those its one-way filter dropped instead (#141)

	VisCounters() { memset( this, 0, sizeof( *this ) ); }
};
static VisCounters s_Counters[MAX_TOOL_THREADS + 1];
// GPU face / mirror passes (the arc kernel on BW_MESH_VIS, segments as zero-gravity arcs)
static bool s_bVisGpu, s_bVisCheck, s_bVisSim;
static float s_VisG;
static std::mutex s_GpuMutex;
// Set by the first failed launch: every later batch goes to the CPU without retrying.
static std::atomic<bool> s_bVisGpuOff;
static std::atomic<int> s_CheckReported;				// disagreements named in a Warning

//-----------------------------------------------------------------------------
// Phase reports for the tier B face pass. Each step of it that runs RunThreadsBatched (and so may
// draw a pacifier bar) is a phase: a name line before it, and after it a time line with what it did
// (the thread time its items took, segments and pairs traced, the GPU-clear groups the CPU
// re-checked and the thread time that took, the time spent in and waiting for GPU launches). While
// a phase runs, a watchdog thread prints a progress line about once a minute: the items finished of
// the step's total, the item running longest with its face, and the counts so far, so a long step
// never looks like a dead process (the bar is drawn as items are handed out, so it reaches its end
// while the last items still run). The counters are per thread, relaxed atomics: the watchdog reads
// them while the threads write.
//-----------------------------------------------------------------------------
struct alignas( 64 ) PhaseLive
{
	std::atomic<long long> gpuSegs;			// segments launched through the arc kernel (GpuAnyFree)
	std::atomic<long long> gpuClear;		// ... groups of them all clear on the GPU
	std::atomic<long long> recheckGroups;	// GPU-clear groups the CPU re-checked (ClearRecheckBlocked)
	std::atomic<long long> recheckSegs;		// ... their segments tested
	std::atomic<long long> recheckNs;		// thread time in those re-checks, DirFreeGroups' helpers included (ns)
	std::atomic<long long> sweepPairs;		// eye x ray pairs the sweep kernel tested
	std::atomic<long long> sweepListed;		// ... the clear pairs it listed for the CPU re-check
	std::atomic<long long> sweepDropped;	// ... and those its one-way filter dropped
	std::atomic<long long> gpuNs;			// thread time in GPU launches (s_GpuMutex held), ns
	std::atomic<long long> gpuWaitNs;		// thread time waiting for s_GpuMutex, ns
	std::atomic<long long> cpuSegs;			// segments traced on the CPU (-cpuvis, -visgpusim, a failed launch)
	std::atomic<long long> mirrorPaths;		// the mirror loop: (face, mirror) paths it traced through
	std::atomic<long long> mirrorPairs;		// ... sample-eye pairs it made for them (TestPair calls, before the window test)
	std::atomic<long long> mirrorNs;		// ... thread time in their binned tiles and confirmation pairs, ns
	std::atomic<long long> mirrorSweeps;	// ... sweeps through a capped mirror (SweepThroughMirror)
	std::atomic<long long> mirrorSweepNs;	// ... thread time in those, ns
	std::atomic<long long> mirrorSweepFed;	// ... eyes they kept
	std::atomic<long long> mirrorSweepOut;	// ... of those, the eyes left unpaired by their window (MirrorEyeMayPass)
	std::atomic<long long> mirrorDecideNs;	// ... thread time deciding runs by their box (MirrorRunDecide), ns
	std::atomic<long long> mirrorFrontNs;	// ... in the mirror's count cache, waiting for it included (MirrorFrontCountsOf)
	std::atomic<long long> mirrorEachEyes;	// ... eyes of skipped runs counted one by one (MirrorRunKept)
	std::atomic<long long> mirrorEachNs;	// ... and the time
	std::atomic<long long> mirrorReadEyes;	// ... eyes read in paired runs
	std::atomic<long long> mirrorReadNs;	// ... and the time (the pairs they make not included)
	std::atomic<long long> mirrorKnown;		// ... skipped runs that took the face's known count (the mirror count pass)
	std::atomic<long long> mirrorBoxPassed;	// ... paired runs passed unpinned by their kept chunk boxes
	std::atomic<int> face;					// the face the thread works on now, or -1
	std::atomic<long long> faceWork;		// ... its candidate eyes
	std::atomic<double> faceSince;			// ... since when
	PhaseLive()
		: gpuSegs( 0 ), gpuClear( 0 ), recheckGroups( 0 ), recheckSegs( 0 ), recheckNs( 0 ), sweepPairs( 0 ), sweepListed( 0 ),
		  sweepDropped( 0 ), gpuNs( 0 ), gpuWaitNs( 0 ), cpuSegs( 0 ), mirrorPaths( 0 ), mirrorPairs( 0 ), mirrorNs( 0 ),
		  mirrorSweeps( 0 ), mirrorSweepNs( 0 ), mirrorSweepFed( 0 ), mirrorSweepOut( 0 ), mirrorDecideNs( 0 ), mirrorFrontNs( 0 ),
		  mirrorEachEyes( 0 ), mirrorEachNs( 0 ), mirrorReadEyes( 0 ), mirrorReadNs( 0 ), mirrorKnown( 0 ), mirrorBoxPassed( 0 ), face( -1 ),
		  faceWork( 0 ), faceSince( 0.0 )
	{
	}
};
enum
{
	LIVE_GPU_SEGS,
	LIVE_GPU_CLEAR,
	LIVE_RECHECK_GROUPS,
	LIVE_RECHECK_SEGS,
	LIVE_RECHECK_NS,
	LIVE_SWEEP_PAIRS,
	LIVE_SWEEP_LISTED,
	LIVE_SWEEP_DROPPED,
	LIVE_GPU_NS,
	LIVE_GPU_WAIT_NS,
	LIVE_CPU_SEGS,
	LIVE_MIRROR_PATHS,
	LIVE_MIRROR_PAIRS,
	LIVE_MIRROR_NS,
	LIVE_MIRROR_SWEEPS,
	LIVE_MIRROR_SWEEP_NS,
	LIVE_MIRROR_SWEEP_FED,
	LIVE_MIRROR_SWEEP_OUT,
	LIVE_MIRROR_DECIDE_NS,
	LIVE_MIRROR_FRONT_NS,
	LIVE_MIRROR_EACH_EYES,
	LIVE_MIRROR_EACH_NS,
	LIVE_MIRROR_READ_EYES,
	LIVE_MIRROR_READ_NS,
	LIVE_MIRROR_KNOWN,
	LIVE_MIRROR_BOX_PASSED,
	LIVE_STORE_REGEN,		// the eye store's tile regenerations (not per thread: EyeStore::Stats)
	LIVE_STORE_GEN_US,		// ... and its generator time, us
	LIVE_COUNT
};
static PhaseLive s_Live[MAX_TOOL_THREADS + 1];
static inline PhaseLive &Live( int iThread )
{
	return s_Live[MIN( MAX( iThread, 0 ), MAX_TOOL_THREADS )];
}
static inline void LiveAdd( std::atomic<long long> &a, long long v )
{
	a.fetch_add( v, std::memory_order_relaxed );
}
static inline void LiveAddSeconds( std::atomic<long long> &a, double s )
{
	a.fetch_add( (long long)( s * 1e9 ), std::memory_order_relaxed );
}
static void LiveSum( long long out[LIVE_COUNT] )
{
	memset( out, 0, sizeof( long long ) * LIVE_COUNT );
	for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
	{
		const PhaseLive &l = s_Live[t];
		out[LIVE_GPU_SEGS] += l.gpuSegs.load( std::memory_order_relaxed );
		out[LIVE_GPU_CLEAR] += l.gpuClear.load( std::memory_order_relaxed );
		out[LIVE_RECHECK_GROUPS] += l.recheckGroups.load( std::memory_order_relaxed );
		out[LIVE_RECHECK_SEGS] += l.recheckSegs.load( std::memory_order_relaxed );
		out[LIVE_RECHECK_NS] += l.recheckNs.load( std::memory_order_relaxed );
		out[LIVE_SWEEP_PAIRS] += l.sweepPairs.load( std::memory_order_relaxed );
		out[LIVE_SWEEP_LISTED] += l.sweepListed.load( std::memory_order_relaxed );
		out[LIVE_SWEEP_DROPPED] += l.sweepDropped.load( std::memory_order_relaxed );
		out[LIVE_GPU_NS] += l.gpuNs.load( std::memory_order_relaxed );
		out[LIVE_GPU_WAIT_NS] += l.gpuWaitNs.load( std::memory_order_relaxed );
		out[LIVE_CPU_SEGS] += l.cpuSegs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_PATHS] += l.mirrorPaths.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_PAIRS] += l.mirrorPairs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_NS] += l.mirrorNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_SWEEPS] += l.mirrorSweeps.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_SWEEP_NS] += l.mirrorSweepNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_SWEEP_FED] += l.mirrorSweepFed.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_SWEEP_OUT] += l.mirrorSweepOut.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_DECIDE_NS] += l.mirrorDecideNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_FRONT_NS] += l.mirrorFrontNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_EACH_EYES] += l.mirrorEachEyes.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_EACH_NS] += l.mirrorEachNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_READ_EYES] += l.mirrorReadEyes.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_READ_NS] += l.mirrorReadNs.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_KNOWN] += l.mirrorKnown.load( std::memory_order_relaxed );
		out[LIVE_MIRROR_BOX_PASSED] += l.mirrorBoxPassed.load( std::memory_order_relaxed );
	}
	if ( s_pStore )
	{
		const EyeStoreStats st = s_pStore->Stats();
		out[LIVE_STORE_REGEN] = st.regenerations;
		out[LIVE_STORE_GEN_US] = (long long)( st.genSeconds * 1e6 );
	}
}

// The face a face-pass worker is on, for the watchdog's line (set for the item, cleared after).
struct LiveFace
{
	PhaseLive &l;
	LiveFace( int iThread, int fi, long long work ) : l( Live( iThread ) )
	{
		l.faceWork.store( work, std::memory_order_relaxed );
		l.faceSince.store( Plat_FloatTime(), std::memory_order_relaxed );
		l.face.store( fi, std::memory_order_relaxed );
	}
	~LiveFace() { l.face.store( -1, std::memory_order_relaxed ); }
	LiveFace( const LiveFace & ) = delete;
	LiveFace &operator=( const LiveFace & ) = delete;
};

// s_GpuMutex held for one launch, with the time waited for it and the time held counted.
struct GpuLaunchLock
{
	PhaseLive &l;
	std::unique_lock<std::mutex> lock;
	double t1;
	explicit GpuLaunchLock( int iThread ) : l( Live( iThread ) )
	{
		const double t0 = Plat_FloatTime();
		lock = std::unique_lock<std::mutex>( s_GpuMutex );
		t1 = Plat_FloatTime();
		LiveAddSeconds( l.gpuWaitNs, t1 - t0 );
	}
	~GpuLaunchLock() { LiveAddSeconds( l.gpuNs, Plat_FloatTime() - t1 ); }
	GpuLaunchLock( const GpuLaunchLock & ) = delete;
	GpuLaunchLock &operator=( const GpuLaunchLock & ) = delete;
};

static const double PHASE_REPORT_SECONDS = 60.0;
static std::mutex s_PhaseMutex;
static std::condition_variable s_PhaseCv;
static bool s_PhaseOn, s_WatchStop;
static char s_PhaseName[192];
static double s_PhaseT0, s_PhaseNext;
static long long s_PhaseBase[LIVE_COUNT];
static void ( *s_PhaseNote )( char *buf, size_t size );	// the phase's own progress words, or NULL
static std::thread s_Watchdog;
static int s_WatchUsers;

// Appends the counters of 'c' that are not zero.
static void PhaseCounts( char *buf, size_t size, const long long c[LIVE_COUNT] )
{
	size_t at = strlen( buf );
	auto add = [&]( const char *fmt, ... ) {
		if ( at + 1 >= size )
			return;
		va_list ap;
		va_start( ap, fmt );
		int n = Q_vsnprintf( buf + at, (int)( size - at ), fmt, ap );
		va_end( ap );
		if ( n > 0 )
			at = MIN( size - 1, at + (size_t)n );
	};
	if ( c[LIVE_GPU_SEGS] )
		add( "; %lld segments on the GPU, %lld groups clear there", c[LIVE_GPU_SEGS], c[LIVE_GPU_CLEAR] );
	if ( c[LIVE_SWEEP_PAIRS] )
		add( "; %lld sweep kernel pairs, %lld listed for the CPU re-check, %lld dropped by the one-way filter",
			 c[LIVE_SWEEP_PAIRS], c[LIVE_SWEEP_LISTED], c[LIVE_SWEEP_DROPPED] );
	if ( c[LIVE_RECHECK_GROUPS] )
		add( "; %lld GPU-clear groups re-checked on the CPU (%lld segments, %.1f thread-s)", c[LIVE_RECHECK_GROUPS],
			 c[LIVE_RECHECK_SEGS], c[LIVE_RECHECK_NS] * 1e-9 );
	if ( c[LIVE_CPU_SEGS] )
		add( "; %lld segments on the CPU", c[LIVE_CPU_SEGS] );
	if ( c[LIVE_MIRROR_PATHS] )
		add( "; %lld face-mirror paths, %lld pairs made for them (%.1f thread-s)", c[LIVE_MIRROR_PATHS], c[LIVE_MIRROR_PAIRS],
			 c[LIVE_MIRROR_NS] * 1e-9 );
	if ( c[LIVE_MIRROR_SWEEPS] )
		add( "; %lld sweeps through a capped mirror, %lld eyes kept, %lld of them left unpaired by the window (%.1f thread-s)",
			 c[LIVE_MIRROR_SWEEPS], c[LIVE_MIRROR_SWEEP_FED], c[LIVE_MIRROR_SWEEP_OUT], c[LIVE_MIRROR_SWEEP_NS] * 1e-9 );
	if ( c[LIVE_MIRROR_SWEEPS] )
		add( " [of that: runs decided by their box %.1f thread-s, the mirror's count cache %.1f thread-s, %lld eyes of skipped runs "
			 "counted one by one %.1f thread-s, %lld eyes read in paired runs %.1f thread-s]",
			 c[LIVE_MIRROR_DECIDE_NS] * 1e-9, c[LIVE_MIRROR_FRONT_NS] * 1e-9, c[LIVE_MIRROR_EACH_EYES], c[LIVE_MIRROR_EACH_NS] * 1e-9,
			 c[LIVE_MIRROR_READ_EYES], c[LIVE_MIRROR_READ_NS] * 1e-9 );
	if ( c[LIVE_MIRROR_SWEEPS] )
		add( " [%lld skipped runs took the face's known count, %lld paired runs passed unpinned by their kept boxes]",
			 c[LIVE_MIRROR_KNOWN], c[LIVE_MIRROR_BOX_PASSED] );
	if ( c[LIVE_STORE_REGEN] > 0 )
		add( "; %lld eye tiles made again after eviction", c[LIVE_STORE_REGEN] );
	if ( c[LIVE_STORE_GEN_US] > 0 )
		add( "; eye tile generator %.1f thread-s", c[LIVE_STORE_GEN_US] * 1e-6 );
	if ( c[LIVE_GPU_NS] || c[LIVE_GPU_WAIT_NS] )
		add( "; GPU launches %.1f thread-s, waiting for the GPU %.1f thread-s", c[LIVE_GPU_NS] * 1e-9, c[LIVE_GPU_WAIT_NS] * 1e-9 );
}

// The watchdog's progress line (s_PhaseMutex held). The longest item's face comes from its thread's
// PhaseLive row, never from s_Batch or s_Pending, which the main thread may be changing.
static void WatchdogLine()
{
	char line[2048];
	const double now = Plat_FloatTime();
	Q_snprintf( line, sizeof( line ), "%s: still running at %.0f s", s_PhaseName, now - s_PhaseT0 );
	BatchedProgress bp;
	if ( BatchedProgressGet( bp ) )
	{
		size_t at = strlen( line );
		Q_snprintf( line + at, (int)( sizeof( line ) - at ), "; this step %lld of %lld items done, %d in flight", bp.done, bp.total,
					bp.inFlight );
		if ( bp.oldestItem >= 0 )
		{
			at = strlen( line );
			Q_snprintf( line + at, (int)( sizeof( line ) - at ), ", the longest item %d on thread %d for %.0f s", bp.oldestItem,
						bp.oldestThread, bp.oldestAge );
			const PhaseLive &l = Live( bp.oldestThread );
			const int fi = l.face.load( std::memory_order_relaxed );
			if ( fi >= 0 )
			{
				at = strlen( line );
				Q_snprintf( line + at, (int)( sizeof( line ) - at ), " (face %d, %lld eyes)", fi,
							l.faceWork.load( std::memory_order_relaxed ) );
			}
		}
	}
	if ( s_PhaseNote )
	{
		size_t at = strlen( line );
		if ( at + 3 < sizeof( line ) )
		{
			line[at++] = ';';
			line[at++] = ' ';
			line[at] = 0;
			s_PhaseNote( line + at, sizeof( line ) - at );
		}
	}
	long long c[LIVE_COUNT];
	LiveSum( c );
	for ( int k = 0; k < LIVE_COUNT; k++ )
		c[k] -= s_PhaseBase[k];
	PhaseCounts( line, sizeof( line ), c );
	Msg( "%svis: %s\n", BatchedBarOpen() ? "\n" : "", line );
}

static void WatchdogMain()
{
	std::unique_lock<std::mutex> lock( s_PhaseMutex );
	while ( !s_WatchStop )
	{
		s_PhaseCv.wait_for( lock, std::chrono::seconds( 5 ) );
		if ( s_WatchStop )
			break;
		if ( s_PhaseOn && Plat_FloatTime() >= s_PhaseNext )
		{
			WatchdogLine();
			s_PhaseNext = Plat_FloatTime() + PHASE_REPORT_SECONDS;
		}
	}
}

// The watchdog runs while a PhaseWatch lives (RunVisibility, around the face pass).
struct PhaseWatch
{
	PhaseWatch()
	{
		std::lock_guard<std::mutex> lock( s_PhaseMutex );
		if ( s_WatchUsers++ == 0 )
		{
			s_WatchStop = false;
			s_Watchdog = std::thread( WatchdogMain );
		}
	}
	~PhaseWatch()
	{
		{
			std::lock_guard<std::mutex> lock( s_PhaseMutex );
			if ( --s_WatchUsers > 0 )
				return;
			s_WatchStop = true;
		}
		s_PhaseCv.notify_all();
		if ( s_Watchdog.joinable() )
			s_Watchdog.join();
	}
	PhaseWatch( const PhaseWatch & ) = delete;
	PhaseWatch &operator=( const PhaseWatch & ) = delete;
};

// A phase: the name line now, the time line at End or when it goes out of scope. 'note': the phase's
// own words for the watchdog's line, called on the watchdog thread. One phase at a time.
class VisPhase
{
public:
	VisPhase( void ( *note )( char *, size_t ), const char *fmt, ... )
	{
		char name[192];
		va_list ap;
		va_start( ap, fmt );
		Q_vsnprintf( name, sizeof( name ), fmt, ap );
		va_end( ap );
		Msg( "%svis: %s\n", BatchedBarTake() ? "\n" : "", name );
		BatchedBusyTake();
		long long base[LIVE_COUNT];
		LiveSum( base );
		std::lock_guard<std::mutex> lock( s_PhaseMutex );
		Q_strncpy( s_PhaseName, name, sizeof( s_PhaseName ) );
		memcpy( s_PhaseBase, base, sizeof( base ) );
		s_PhaseT0 = Plat_FloatTime();
		s_PhaseNext = s_PhaseT0 + PHASE_REPORT_SECONDS;
		s_PhaseNote = note;
		s_PhaseOn = true;
	}
	// The time line; 'fmt' adds the phase's own counts after the time (NULL: none).
	void End( const char *fmt = NULL, ... )
	{
		if ( m_bEnded )
			return;
		m_bEnded = true;
		char extra[512] = "";
		if ( fmt )
		{
			va_list ap;
			va_start( ap, fmt );
			Q_vsnprintf( extra, sizeof( extra ), fmt, ap );
			va_end( ap );
		}
		const double busy = BatchedBusyTake();
		long long c[LIVE_COUNT];
		LiveSum( c );
		char name[192], line[2048];
		double t0;
		{
			std::lock_guard<std::mutex> lock( s_PhaseMutex );
			s_PhaseOn = false;
			s_PhaseNote = NULL;
			for ( int k = 0; k < LIVE_COUNT; k++ )
				c[k] -= s_PhaseBase[k];
			Q_strncpy( name, s_PhaseName, sizeof( name ) );
			t0 = s_PhaseT0;
		}
		Q_snprintf( line, sizeof( line ), "%s: %.2f s%s%s; %.1f thread-s in items", name, Plat_FloatTime() - t0,
					extra[0] ? ", " : "", extra, busy );
		PhaseCounts( line, sizeof( line ), c );
		Msg( "%svis: %s\n", BatchedBarTake() ? "\n" : "", line );
	}
	~VisPhase() { End(); }
	VisPhase( const VisPhase & ) = delete;
	VisPhase &operator=( const VisPhase & ) = delete;

private:
	bool m_bEnded = false;
};
static int s_Batches;	// the face pass's batches so far (RunFacePass)
// The watchdog's words for the setup and sweep phases (main-thread figures, kept in atomics).
static std::atomic<long long> s_NoteSetup;
static std::atomic<int> s_NoteBlock, s_NoteBlocks, s_NoteOpen;
static void SetupNote( char *buf, size_t size )
{
	Q_snprintf( buf, (int)size, "%lld faces set up in this batch", s_NoteSetup.load() );
}
static void SweepNote( char *buf, size_t size )
{
	Q_snprintf( buf, (int)size, "block %d of %d, %d faces still pending", s_NoteBlock.load() + 1, s_NoteBlocks.load(),
				s_NoteOpen.load() );
}

// The phases' names: "face pass" at the eye set's spacing, "face pass level k" at a refinement level.
static const char *FacePassName()
{
	static char name[64];
	if ( s_RefineLevel > 0 )
		Q_snprintf( name, sizeof( name ), "face pass level %d", s_RefineLevel );
	else
		Q_strncpy( name, "face pass", sizeof( name ) );
	return name;
}

static inline bool PvsBit( int from, int to )
{
	return ( s_Pvs[(size_t)from * s_RowBytes + ( to >> 3 )] >> ( to & 7 ) ) & 1;
}

// The fan's PVS gate (#77): may a fan eye in cluster c see face fi at all? The engine draws
// a face only from a cluster whose PVS holds one of the face's clusters, which tier A and
// the face pass's candidate eyes already assume; a ray through a nodraw side can cross a
// face no such eye sees. No gate (true) for c < 0 (no cluster, or a skybox copy: the
// engine draws the 3D skybox with the sky_camera's PVS, not the copy's), without vis
// data, or for a face with no cluster. The GPU fan has the same gate (bw_fan.cu EyeMaySee).
static inline bool FanEyeMaySee( int c, int fi )
{
	if ( c < 0 || c >= s_nClusters || s_Pvs.empty() || s_FaceClOfs[fi] == s_FaceClOfs[fi + 1] )
		return true;
	for ( int k = s_FaceClOfs[fi]; k < s_FaceClOfs[fi + 1]; k++ )
	{
		if ( s_FaceCl[k] == c || PvsBit( c, s_FaceCl[k] ) )
			return true;
	}
	return false;
}

// The cluster FanEyeMaySee gates a fan eye by: -1 for a skybox copy.
static inline int FanGateCluster( const FanEye &e )
{
	return e.sky >= 0 ? -1 : e.cluster;
}

//-----------------------------------------------------------------------------
// -traceface: which pass marked a face, with the eye and the ray. A debugging
// aid: the passes append to a per-face log (any thread), RunVisibility prints it
// at the end. Fan rays are recorded by the CPU fan only (FanOne); the GPU fan
// marks faces without saying which ray did.
//-----------------------------------------------------------------------------
static std::vector<int> s_TraceSlot;				// per face: its log, or -1 (empty: no -traceface)
static std::vector<std::string> s_TraceLog;
static std::mutex s_TraceMutex;
struct TraceFanRay
{
	int face, eye, ray;		// the face, the eye sample, the ray of its fan
	dvec3 dir;
	double tOcc, tHit;		// the first occluder entry along the ray, and where it crosses the face (-1: displacement)
};
static std::vector<TraceFanRay> s_TraceFan;
// -traceface: an eye as the log and the JSON name it (#85): the fan's (id: its index in
// EyeVolume::fanEyes) or a face or mirror pass candidate's (id: its eye id)
struct TraceEyeInfo
{
	long long id;
	float x, y, z;
	int cluster, source, sky;
	int level;			// the refinement level whose store holds the eye (#39 stage C; the fan's: 0)
};
static std::vector<TraceEyeInfo> s_TraceSeen;		// per log: the eye the face was first seen from (id -1: none) (#85)
static std::vector<const char *> s_TraceSeenPass;	// ... and the pass that saw it
static std::vector< std::vector<dvec3> > s_TraceSeenPath;	// ... and the witness ray's points, from the eye to
															// the face (-tracejson; empty until the eye is named)
static std::vector<long long> s_TraceFanCount;		// per log: fan rays that crossed the face
static std::vector<long long> s_TraceFanGated;		// per log: of those, from eyes FanEyeMaySee turns away
static const int TRACE_KEEP_RAYS = 256;				// fan rays kept per face (the first few by eye are printed)
static const int TRACE_PRINT_RAYS = 4;
static const int TRACE_PRINT_BRUSHES = 12;			// brushes listed along one traced segment

static inline bool Traced( int fi )
{
	return !s_TraceSlot.empty() && s_TraceSlot[fi] >= 0;
}

static void TraceF( int fi, const char *fmt, ... )
{
	char buf[1024];
	va_list args;
	va_start( args, fmt );
	V_vsnprintf( buf, sizeof( buf ), fmt, args );
	va_end( args );
	std::lock_guard<std::mutex> lock( s_TraceMutex );
	s_TraceLog[s_TraceSlot[fi]] += buf;
}

static void TraceFanHit( int fi, int eye, int ray, const dvec3 &dir, double tOcc, double tHit, bool gated )
{
	std::lock_guard<std::mutex> lock( s_TraceMutex );
	int slot = s_TraceSlot[fi];
	if ( gated )
	{
		s_TraceFanGated[slot]++;
		return;
	}
	s_TraceFanCount[slot]++;
	if ( s_TraceFanCount[slot] > TRACE_KEEP_RAYS )
		return;
	TraceFanRay r;
	r.face = fi;
	r.eye = eye;
	r.ray = ray;
	r.dir = dir;
	r.tOcc = tOcc;
	r.tHit = tHit;
	s_TraceFan.push_back( r );
}

// -traceface: the first eye a traced face is seen from (#85; kept for the JSON).
// 'path' (or NULL): the witness ray's points for -tracejson, kept with the eye.
static void TraceSeen( int fi, const char *pass, const TraceEyeInfo &eye, const std::vector<dvec3> *path = NULL )
{
	std::lock_guard<std::mutex> lock( s_TraceMutex );
	int slot = s_TraceSlot[fi];
	if ( s_TraceSeen[slot].id >= 0 )
		return;
	s_TraceSeen[slot] = eye;
	s_TraceSeenPass[slot] = pass;
	s_TraceSeenPath[slot] = path ? *path : std::vector<dvec3>();
}

static TraceEyeInfo FanTraceInfo( int eye )
{
	const FanEye &e = s_FanEyes[eye];
	TraceEyeInfo w = { eye, e.x, e.y, e.z, e.cluster, e.source, e.sky, 0 };
	return w;
}

// An eye of the store by its id (-traceface only: it pins the eye's tile for the lookup).
static TraceEyeInfo SampleTraceInfo( long long id )
{
	const int tile = EyeIdTile( id ), i = EyeIdIndex( id );
	const EyeTileData &d = s_pStore->Pin( tile );
	TraceEyeInfo w = { id, d.xyz[(size_t)i * 3], d.xyz[(size_t)i * 3 + 1], d.xyz[(size_t)i * 3 + 2], d.ClusterOf( i ), d.source[i],
					   s_pStore->TileSky( tile ), s_RefineLevel };
	s_pStore->Unpin( tile );
	return w;
}

//-----------------------------------------------------------------------------
// Occlusion queries
//-----------------------------------------------------------------------------
// The full occluders alone (what the GPU face-pass mesh holds).
static bool SegmentBlockedFull( const dvec3 &a, const dvec3 &b )
{
	if ( s_OccBvh.nodes.empty() )
		return false;
	dvec3 d = b - a;
	dvec3 inv = SafeInv( d );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_OccBvh.nodes[stack[--sp]];
		if ( !SegBox( a, inv, 0.0, 1.0, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int o = s_OccBvh.items[i];
			if ( SegmentCrossesConvex( a, b, &s_OccPlanes[s_OccOfs[o]], s_OccOfs[o + 1] - s_OccOfs[o] ) )
				return true;
		}
	}
	return false;
}

// Nearest full occluder entry along the ray, FAN_MAX_T if none.
static double NearestFullOccluder( const dvec3 &o, const dvec3 &dir )
{
	double best = FAN_MAX_T;
	if ( s_OccBvh.nodes.empty() )
		return best;
	dvec3 inv = SafeInv( dir );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_OccBvh.nodes[stack[--sp]];
		if ( !SegBox( o, inv, 0.0, best, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int k = s_OccBvh.items[i];
			double t = RayEnterConvex( o, dir, best, &s_OccPlanes[s_OccOfs[k]], s_OccOfs[k + 1] - s_OccOfs[k] );
			if ( t >= 0 && t < best )
				best = t;
		}
	}
	return best;
}

// Is p inside (or within 'tol' of: 1e-3u by default) any world brush, unshrunk? With opaqueOnly,
// only the opaque solid ones (s_BrushRun) count.
static bool PointInAnyBrush( const dvec3 &p, bool opaqueOnly = false, double tol = 1e-3 )
{
	if ( s_BrushBvh.nodes.empty() )
		return false;
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_BrushBvh.nodes[stack[--sp]];
		if ( p.x < nd.mins.x - tol || p.y < nd.mins.y - tol || p.z < nd.mins.z - tol || p.x > nd.maxs.x + tol ||
			 p.y > nd.maxs.y + tol || p.z > nd.maxs.z + tol )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int b = s_BrushBvh.items[i];
			if ( opaqueOnly && !s_BrushRun[b] )
				continue;
			bool inside = true;
			for ( int k = s_BrushOfs[b]; k < s_BrushOfs[b + 1] && inside; k++ )
				inside = DDot( s_BrushPlanes[k].n, p ) <= s_BrushPlanes[k].d + tol;
			if ( inside )
				return true;
		}
	}
	return false;
}

// Where the ray v + t d first enters one-way occluder o's real (unshrunk) volume: the
// largest t over the planes it crosses inward, with the plane in *pPlane. *pDrawn is
// false when that side is nodraw, or when a nodraw side ties with it (an edge: the safe
// side), as the per-plane flags 'drawnFlags' (s_DirDrawn or the fan's s_DirFanDrawn) say.
// Returns -1 when v is inside or on the volume (a viewer there sees out through
// sides facing away from it) or the ray runs outside along a plane.
static double DirEntry( const dvec3 &v, const dvec3 &d, int o, const std::vector<unsigned char> &drawnFlags, bool *pDrawn,
						int *pPlane )
{
	const double len = DLength( d );
	const double tieT = len > 0 ? 1e-6 / len : 0.0;
	double t0 = -1e300;
	bool drawn = false;
	int plane = -1;
	for ( int k = s_DirOfs[o]; k < s_DirOfs[o + 1]; k++ )
	{
		const DPlane &pl = s_DirPlanes[k];
		double denom = DDot( pl.n, d );
		double num = pl.d + OCC_SHRINK - DDot( pl.n, v );	// >= 0: v on the inner side
		if ( fabs( denom ) < 1e-300 )
		{
			if ( num < 0 )
				return -1;
			continue;
		}
		if ( denom > 0 )
			continue;
		double t = num / denom;
		if ( t > t0 + tieT )
		{
			t0 = t;
			drawn = drawnFlags[k] != 0;
			plane = k;
		}
		else if ( t > t0 - tieT )
			drawn = drawn && drawnFlags[k];
	}
	if ( plane < 0 || t0 <= 0 )
		return -1;
	*pDrawn = drawn;
	*pPlane = plane;
	return t0;
}

// The most DirSegmentBlocks steps back along a grazing segment from where it enters solid.
static const double DIR_PROBE_BACK_MAX = 1.0;
// Brushes closer than this along a segment (abutting, up to float noise) are one solid run,
// and entry planes this close tie.
static const double DIR_RUN_GAP = 1e-3;
// The most brushes a run walk collects; more gives up (no block: the safe side).
static const int DIR_RUN_MAX_SPANS = 64;

// Where the line v + s u (s in length units, u unit) runs inside world brush b of the
// s_Brush table: [*pIn, *pOut]. False when it misses it.
static bool BrushSpan( const dvec3 &v, const dvec3 &u, int b, double *pIn, double *pOut )
{
	double in = -1e300, out = 1e300;
	for ( int k = s_BrushOfs[b]; k < s_BrushOfs[b + 1]; k++ )
	{
		const DPlane &pl = s_BrushPlanes[k];
		double c = DDot( pl.n, u );
		double num = pl.d - DDot( pl.n, v );
		if ( fabs( c ) < 1e-300 )
		{
			if ( num < 0 )
				return false;
			continue;
		}
		double s = num / c;
		if ( c < 0 )
			in = MAX( in, s );
		else
			out = MIN( out, s );
	}
	if ( in > out )
		return false;
	*pIn = in;
	*pOut = out;
	return true;
}

struct DirWhy	// -traceface: how DirSegmentBlocks decided
{
	bool crosses = false, viewerInSolid = false, overflow = false, drawn = false, inBrush = false;
	double t0 = -1, entry = 0, start = 0;
	int entering = 0, ties = 0, cluster = -1;
	int openNodraw = 0, coveredNodraw = 0;	// tied nodraw sides crossed in their face with open space beyond, and without
	int drawnHit = 0;						// tied drawn sides crossed in their face
	dvec3 q;
};

// The most sides of one brush DirSegmentBlocks tells apart at the run's start; a brush with more
// tied sides there counts each of its nodraw ones as open, those past the list too: any tied
// nodraw side then sees through, the rule before covered sides were told apart (the safe side).
static const int DIR_TIE_MAX = 16;

// How far outside a brush side's other planes the segment's point on the side may lie and still
// count as crossing the side inside its face (rounding of the crossing parameter).
static const double DIR_FACE_TOL = 1e-5;
// How far out from a nodraw side DirNodrawOpen looks for a brush covering it, and how close to that
// brush the point counts as in it.
static const double DIR_BEYOND = 1e-4;
static const double DIR_COVER_TOL = 1e-5;

// Does the segment's point x on side j of brush k (s_Brush planes) lie in that side's face: inside
// every other plane of the brush, within DIR_FACE_TOL? Of the sides tied where the segment enters
// the brush, those it crosses outside their face are ones it passes outside the brush (it crosses
// them before the plane it really enters through); only the ones it crosses in their face are
// sides it enters through (both at an exact edge).
static bool DirCrossedInFace( int k, int j, const dvec3 &x )
{
	for ( int m = s_BrushOfs[k]; m < s_BrushOfs[k + 1]; m++ )
	{
		if ( m != j && DDot( s_BrushPlanes[m].n, x ) > s_BrushPlanes[m].d + DIR_FACE_TOL )
			return false;
	}
	return true;
}

// Is there open space beyond nodraw side j of a world brush at x, where the segment crosses the
// side in its face? It is covered when the point DIR_BEYOND out from the side, at x, lies in an
// opaque brush or within DIR_COVER_TOL of one: a brush resting on the side there (on
// d1_trainstation_02 brush 73 on 74's nodraw top). A segment that reaches x from open space then
// came down the seam between that brush and this one's tied drawn side, both drawn in the engine;
// one that runs along the seam line itself crosses the side at the covering brush's own edge, hence
// the tolerance (f37). Anything else is open, a gap over the side wider than DIR_BEYOND + DIR_COVER_TOL, the strip
// a cover leaves along the side's edge (f38) and the void beyond it included (no face there either
// way): the lenient side.
static bool DirNodrawOpen( int j, const dvec3 &x )
{
	return !PointInAnyBrush( x + s_BrushPlanes[j].n * DIR_BEYOND, true, DIR_COVER_TOL );
}

// Does one-way occluder o block the view from v to p? Only when the segment runs more than
// OCC_DEPTH through its shrunk volume, and where it came into solid on its way there it
// came from open space through a drawn side. That entry is found by walking back from o's
// real entry through the world brushes the segment is inside without a gap (a run). Of the sides
// of each brush the run starts at that the segment crosses within DIR_RUN_GAP of the start (tied),
// those it crosses inside their own face (DirCrossedInFace; always the last one it crosses) are
// the ones it enters through: none of them may be a nodraw side with open space beyond it there
// (DirNodrawOpen), at least one must be drawn, and the point OCC_SHRINK outside the tied sides,
// back along the segment (at most DIR_PROBE_BACK_MAX), must lie in a leaf with a cluster and in no
// world brush. A run that starts at an open nodraw side sees through every brush in it: vbsp emits
// no face inside solid, so a drawn side another brush covers shows nothing. Where the void lies
// beyond a side, vbsp emits no face either. A run that reaches back to the viewer means it is in
// solid, and sees out.
// 'grow' moves the shrunk planes of the crossing test out (the #134 re-check passes
// OCC_SHRINK less the brush's margin, RealMargin); the rest is the same.
static bool DirSegmentBlocks( const dvec3 &v, const dvec3 &p, int o, DirWhy *why = NULL, double grow = 0.0 )
{
	DirWhy w;
	if ( !why )
		why = &w;
	why->crosses = SegmentCrossesConvexGrown( v, p, &s_DirPlanes[s_DirOfs[o]], s_DirOfs[o + 1] - s_DirOfs[o], grow );
	if ( !why->crosses )
		return false;
	const dvec3 d = p - v;
	bool drawn;
	int plane;
	why->t0 = DirEntry( v, d, o, s_DirDrawn, &drawn, &plane );
	if ( why->t0 < 0 )
		return false;
	const double len = DLength( d );
	const dvec3 u = d * ( 1.0 / len );
	const dvec3 inv = SafeInv( u );
	const double s0 = why->t0 * len;
	why->entry = s0;

	// the run: brushes met within 'reach' before s0, widened while the run reaches the window's edge
	int span[DIR_RUN_MAX_SPANS];
	double sIn[DIR_RUN_MAX_SPANS], sOut[DIR_RUN_MAX_SPANS];
	int n = 0;
	double start = s0;
	for ( double reach = DIR_PROBE_BACK_MAX;; reach *= 4 )
	{
		const double lo = MAX( 0.0, s0 - reach );
		n = 0;
		int stack[128];
		int sp = 0;
		stack[sp++] = 0;
		while ( sp )
		{
			const BvhNode &nd = s_BrushBvh.nodes[stack[--sp]];
			if ( !SegBox( v, inv, lo, s0 + DIR_RUN_GAP, nd.mins, nd.maxs ) )
				continue;
			if ( nd.left >= 0 )
			{
				if ( sp < 126 )
				{
					stack[sp++] = nd.left;
					stack[sp++] = nd.right;
				}
				continue;
			}
			for ( int i = nd.first; i < nd.first + nd.count; i++ )
			{
				double a, b;
				int k = s_BrushBvh.items[i];
				// a see-through brush (window, grate, water, ...) hides nothing behind it:
				// a run through it starts wherever the opaque brushes start
				if ( !s_BrushRun[k] )
					continue;
				if ( !BrushSpan( v, u, k, &a, &b ) || b < lo || a > s0 + DIR_RUN_GAP )
					continue;
				if ( n == DIR_RUN_MAX_SPANS )
				{
					why->overflow = true;
					return false;
				}
				span[n] = k;
				sIn[n] = a;
				sOut[n] = b;
				n++;
			}
		}
		start = s0;
		for ( bool grew = true; grew; )
		{
			grew = false;
			for ( int i = 0; i < n; i++ )
			{
				// a brush the segment is inside (not just touching) up to the run's start
				if ( sIn[i] < start - DIR_RUN_GAP && sOut[i] >= start - DIR_RUN_GAP && sOut[i] > sIn[i] )
				{
					start = sIn[i];
					grew = true;
				}
			}
		}
		if ( start <= DIR_RUN_GAP )
		{
			why->viewerInSolid = true;
			return false;
		}
		if ( lo <= 0 || start > lo + DIR_RUN_GAP )
			break;
	}
	why->start = start;

	// the sides crossed where the run starts, and the probe OCC_SHRINK outside each of
	// them: a probe barely outside an edge's other plane would land within
	// PointInAnyBrush's tolerance of a brush sharing that plane
	double back = 0;
	for ( int i = 0; i < n; i++ )
	{
		if ( fabs( sIn[i] - start ) >= DIR_RUN_GAP || sOut[i] < sIn[i] )
			continue;
		why->entering++;
		int k = span[i];
		int tied[DIR_TIE_MAX];
		double tiedS[DIR_TIE_MAX];
		int nt = 0, last = -1;
		bool many = false;
		for ( int j = s_BrushOfs[k]; j < s_BrushOfs[k + 1]; j++ )
		{
			const DPlane &pl = s_BrushPlanes[j];
			double c = -DDot( pl.n, u );
			if ( c <= 0 )
				continue;
			double sj = ( DDot( pl.n, v ) - pl.d ) / c;
			if ( start - sj < DIR_RUN_GAP )
			{
				why->ties++;
				if ( nt < DIR_TIE_MAX )
				{
					if ( last < 0 || sj > tiedS[last] )
						last = nt;
					tiedS[nt] = sj;
					tied[nt++] = j;
				}
				else
				{
					many = true;
					why->openNodraw += s_BrushDrawn[j] == 0;	// past the list: open, as below
				}
			}
			if ( start - sj < OCC_SHRINK )
				back = MAX( back, ( start - sj ) + OCC_SHRINK / c );
		}
		for ( int a = 0; a < nt; a++ )
		{
			const int j = tied[a];
			// past the list, every tied nodraw side is open: any one sees through (the rule before
			// sides were told apart by where the segment crosses them)
			const dvec3 x = v + u * tiedS[a];
			if ( many )
			{
				if ( !s_BrushDrawn[j] )
					why->openNodraw++;
				else if ( a == last || DirCrossedInFace( k, j, x ) )
					why->drawnHit++;	// a drawn side blocks only where it is crossed in its face
				continue;
			}
			if ( a != last && !DirCrossedInFace( k, j, x ) )
				continue;
			if ( s_BrushDrawn[j] )
				why->drawnHit++;
			else if ( DirNodrawOpen( j, x ) )
				why->openNodraw++;
			else
				why->coveredNodraw++;
		}
	}
	why->drawn = why->openNodraw == 0 && why->drawnHit > 0;
	if ( !why->drawn )
		return false;
	back = MIN( back, DIR_PROBE_BACK_MAX );
	why->q = back < start ? v + u * ( start - back ) : v;
	why->cluster = dleafs[PointLeaf( why->q )].cluster;
	if ( why->cluster < 0 )
		return false;
	why->inBrush = PointInAnyBrush( why->q );
	return !why->inBrush;
}

// #141 / #176: the sweep filter's tables on the host (SweepDirSureSides), in the layout
// bw_sweepdir.h reads: per s_DirPlanes entry its n xyz and d (s_DirPacked, 4 doubles), its sureness
// (s_DirSure: 0, BW_SWEEPDIR_SURE_SIDE or BW_SWEEPDIR_SURE_CELLS) and its cell tree's offset in
// s_DirCells (s_DirCellOfs); per occluder whether any side is sure (s_DirAnySure). Empty until
// SweepDirSetup runs.
static std::vector<double> s_DirPacked;
static std::vector<unsigned char> s_DirSure;
static std::vector<unsigned int> s_DirCellOfs;
static std::vector<double> s_DirCells;
static std::vector<unsigned char> s_DirAnySure;
// DirBlocked's fast path (#176); BSPWALK_DEBUG with BSPWALK_DIR_FAST=0 turns it off, to time it
static bool s_DirFast = true;

// Does BwSweepDirSure prove that DirSegmentBlocks( v, p, o ) blocks (grow 0: the same call)? Then
// that call needs no run walk. False without the filter's tables or a sure side of o.
static inline bool DirSureBlocks( const dvec3 &v, const dvec3 &p, int o )
{
	if ( (size_t)o >= s_DirAnySure.size() || !s_DirAnySure[o] )
		return false;
	const int a = s_DirOfs[o];
	return BwSweepDirSure( v.x, v.y, v.z, p.x, p.y, p.z, &s_DirPacked[4 * (size_t)a], &s_DirSure[a], &s_DirCellOfs[a],
						   s_DirCells.data(), (unsigned int)( s_DirOfs[o + 1] - a ) );
}

// Is the view from 'viewer' to p blocked by a one-way occluder? 'fast' (#176): an occluder for which
// BwSweepDirSure proves DirSegmentBlocks( viewer, p, o ) blocks (DirSureBlocks: sure implies blocks,
// bw_sweepdir.h) counts as blocking without the run walk; the answer is the same either way.
static bool DirBlocked( const dvec3 &viewer, const dvec3 &p, bool fast = true )
{
	if ( s_DirBvh.nodes.empty() )
		return false;
	fast = fast && s_DirFast;
	// The answer is whether any occluder blocks, so the one that blocked this thread's last
	// segment can go first: neighbouring segments of a face's sweep mostly end at the same
	// wall (#114), and that saves the walk to it. The set tested is the same.
	thread_local int lastBlocker = -1;
	if ( lastBlocker >= 0 && lastBlocker < (int)s_DirOfs.size() - 1 &&
		 ( ( fast && DirSureBlocks( viewer, p, lastBlocker ) ) || DirSegmentBlocks( viewer, p, lastBlocker ) ) )
		return true;
	dvec3 inv = SafeInv( p - viewer );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_DirBvh.nodes[stack[--sp]];
		if ( !SegBox( viewer, inv, 0.0, 1.0, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			const int o = s_DirBvh.items[i];
			if ( ( fast && DirSureBlocks( viewer, p, o ) ) || DirSegmentBlocks( viewer, p, o ) )
			{
				lastBlocker = o;
				return true;
			}
		}
	}
	return false;
}

// #134: does the segment a -> b, seen from b, run deeper than its margin (RealMargin) through a
// real occluder brush that neither end lies within REAL_NEAR of? The two-sided ones (s_Real*),
// then the one-way ones by DirSegmentBlocks' rule with their crossing test at the margin. A brush
// whose margin reached OCC_SHRINK is skipped (#164). *pSrc (-traceface): the blocking brush
// (s_OccSrc's convention), *pOneWay whether it is one-way, *pMargin its margin.
static bool RealBlocked( const dvec3 &a, const dvec3 &b, int *pSrc = NULL, bool *pOneWay = NULL, double *pMargin = NULL )
{
	int stack[128];
	int sp;
	if ( !s_RealBvh.nodes.empty() )
	{
		const dvec3 inv = SafeInv( b - a );
		sp = 0;
		stack[sp++] = 0;
		while ( sp )
		{
			const BvhNode &nd = s_RealBvh.nodes[stack[--sp]];
			if ( !SegBox( a, inv, 0.0, 1.0, nd.mins, nd.maxs ) )
				continue;
			if ( nd.left >= 0 )
			{
				if ( sp < 126 )
				{
					stack[sp++] = nd.left;
					stack[sp++] = nd.right;
				}
				continue;
			}
			for ( int i = nd.first; i < nd.first + nd.count; i++ )
			{
				const int o = s_RealBvh.items[i];
				const double margin = s_RealMargin[o];
				if ( margin >= OCC_SHRINK )
					continue;
				const DPlane *pl = &s_RealPlanes[s_RealOfs[o]];
				const int np = s_RealOfs[o + 1] - s_RealOfs[o];
				if ( !SegmentCrossesConvexGrown( a, b, pl, np, -margin ) || PointNearConvex( a, pl, np, REAL_NEAR ) ||
					 PointNearConvex( b, pl, np, REAL_NEAR ) )
					continue;
				if ( pSrc )
					*pSrc = s_RealSrc[o];
				if ( pOneWay )
					*pOneWay = false;
				if ( pMargin )
					*pMargin = margin;
				return true;
			}
		}
	}
	if ( s_DirBvh.nodes.empty() )
		return false;
	const dvec3 inv = SafeInv( a - b );
	sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_DirBvh.nodes[stack[--sp]];
		if ( !SegBox( b, inv, 0.0, 1.0, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			const int o = s_DirBvh.items[i];
			const double margin = s_DirMargin[o];
			if ( margin >= OCC_SHRINK )
				continue;
			const DPlane *pl = &s_DirPlanes[s_DirOfs[o]];
			const int np = s_DirOfs[o + 1] - s_DirOfs[o];
			// No DirSureBlocks fast path here (#176): its 'grow' differs from DirBlocked's call, and both
			// callers come here only after DirBlocked( b, a ) found no occluder blocking, so
			// DirSegmentBlocks( b, a, o ) did not block and BwSweepDirSure( b, a, o ) cannot be sure.
			// s_DirPlanes are shrunk by OCC_SHRINK
			if ( PointNearConvex( a, pl, np, OCC_SHRINK + REAL_NEAR ) || PointNearConvex( b, pl, np, OCC_SHRINK + REAL_NEAR ) ||
				 !DirSegmentBlocks( b, a, o, NULL, OCC_SHRINK - margin ) )
				continue;
			if ( pSrc )
				*pSrc = s_DirSrc[o];
			if ( pOneWay )
				*pOneWay = true;
			if ( pMargin )
				*pMargin = margin;
			return true;
		}
	}
	return false;
}

// What the CPU re-checks a segment clear of the full occluders (the GPU face-pass mesh) for,
// seen from b: the one-way occluders (DirBlocked), then the real brushes at their margin (#134).
static bool ClearRecheckBlocked( const dvec3 &a, const dvec3 &b )
{
	return DirBlocked( b, a ) || RealBlocked( a, b );
}

// Is the segment a -> b blocked, seen from b? Every face-pass segment ends at its viewer:
// the eye, the real eye behind a mirror, or the mirror point for the leg to the face. The
// one-way occluders depend on that direction.
static bool SegmentBlocked( const dvec3 &a, const dvec3 &b )
{
	return SegmentBlockedFull( a, b ) || ClearRecheckBlocked( a, b );
}

// Nearest occluder entry along the fan ray from eye o, FAN_MAX_T if none. A one-way
// occluder counts where the ray enters its real volume through a drawn side (s_DirFanDrawn:
// a nodraw side one opaque brush wholly covers counts as drawn, so a ray down the seam where
// that brush meets the occluder's drawn side stops, as DirSegmentBlocks' DirNodrawOpen has it);
// unlike DirSegmentBlocks there is no run walk or probe (the GPU fan cannot make them). That
// stops a ray early only where a covered or void-facing side is entered, and lets one
// through only where a drawn side of another brush comes first, or at an edge with a nodraw
// side that is open or covered only in part (no stop there; the faces it marks are only more
// visible). The face pass then decides: the fan only ever marks faces visible.
static double NearestOccluder( const dvec3 &o, const dvec3 &dir )
{
	double best = NearestFullOccluder( o, dir );
	if ( s_DirBvh.nodes.empty() )
		return best;
	dvec3 inv = SafeInv( dir );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_DirBvh.nodes[stack[--sp]];
		if ( !SegBox( o, inv, 0.0, best, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int k = s_DirBvh.items[i];
			double t = RayEnterConvex( o, dir, best, &s_DirPlanes[s_DirOfs[k]], s_DirOfs[k + 1] - s_DirOfs[k] );
			if ( t < 0 || t >= best )
				continue;
			bool drawn;
			int plane;
			if ( DirEntry( o, dir, k, s_DirFanDrawn, &drawn, &plane ) >= 0 && drawn )
				best = t;
		}
	}
	return best;
}

// Is p (on the plane with normal nrm) inside the convex winding w, within tol outward?
static bool InsideWinding( const DWinding &w, const dvec3 &nrm, const dvec3 &p, double tol )
{
	int n = (int)w.size();
	for ( int i = 0; i < n; i++ )
	{
		const dvec3 &a = w[i];
		const dvec3 &b = w[( i + 1 ) % n];
		dvec3 e = b - a;
		dvec3 m = DCross( e, nrm );	// outward when the winding is CCW about nrm
		double len = DLength( m );
		if ( len < 1e-12 )
			continue;
		if ( DDot( m, p - a ) > tol * len )
			return false;
	}
	return true;
}

// Is p (on the face's plane) inside the face's convex polygon, within tol outward?
static bool InsidePolygon( const VisFace &f, const dvec3 &p, double tol )
{
	return InsideWinding( f.w, f.n, p, tol );
}

static bool RayHitsTriangle( const dvec3 &o, const dvec3 &dir, double tMax, const dvec3 &a, const dvec3 &b,
							 const dvec3 &c )
{
	dvec3 e1 = b - a, e2 = c - a;
	dvec3 p = DCross( dir, e2 );
	double det = DDot( e1, p );
	if ( fabs( det ) < 1e-14 )
		return false;
	double inv = 1.0 / det;
	dvec3 s = o - a;
	double u = DDot( s, p ) * inv;
	if ( u < -1e-6 || u > 1 + 1e-6 )
		return false;
	dvec3 q = DCross( s, e1 );
	double v = DDot( dir, q ) * inv;
	if ( v < -1e-6 || u + v > 1 + 1e-6 )
		return false;
	double t = DDot( e2, q ) * inv;
	return t >= 0 && t <= tMax;
}

// Does the ray o + t dir, t in [0, tMax], cross face fi on its front side (either side of a
// two-sided face)? tHit: where, or -1 for a displacement.
static bool FanCrosses( int fi, const dvec3 &o, const dvec3 &dir, double tMax, double &tHit )
{
	const VisFace &f = s_Faces[fi];
	tHit = -1.0;
	if ( f.disp )
	{
		const std::vector<dvec3> &tris = *f.tris;
		for ( size_t k = 0; k + 2 < tris.size(); k += 3 )
		{
			if ( RayHitsTriangle( o, dir, tMax, tris[k], tris[k + 1], tris[k + 2] ) )
				return true;
		}
		return false;
	}
	double denom = DDot( f.n, dir );
	if ( denom >= 0 && !f.twoSided )
		return false;
	if ( fabs( denom ) < 1e-12 )
		return false;
	double t = ( f.d - DDot( f.n, o ) ) / denom;
	if ( t < 0 || t > tMax )
		return false;
	tHit = t;
	return InsidePolygon( f, o + dir * t, 1e-3 );
}

// Marks every face the ray o + t dir from eye sample 'eye' crosses for t in [0, tMax], front
// side (or either side of a two-sided face), that the eye's PVS holds (FanEyeMaySee). ray and
// tOcc only feed -traceface.
static void MarkFacesAlong( const dvec3 &o, const dvec3 &dir, double tMax, int eye, int ray, double tOcc )
{
	if ( s_FaceBvh.nodes.empty() )
		return;
	const int gateCl = FanGateCluster( s_FanEyes[eye] );
	// #149: a cubemap eye has nothing to add to a face any eye marked; a player eye has, to one only
	// cubemap eyes marked so far. Each mark is an OR over the eyes, so neither depends on the order.
	const bool cube = s_FanEyes[eye].source == EYESRC_CUBEMAP;
	dvec3 inv = SafeInv( dir );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_FaceBvh.nodes[stack[--sp]];
		if ( !SegBox( o, inv, 0.0, tMax, nd.mins - dvec3( 0.01, 0.01, 0.01 ), nd.maxs + dvec3( 0.01, 0.01, 0.01 ) ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int fi = s_FaceBvh.items[i];
			// a traced face is tested past its first mark, so every ray that crosses it is counted
			const bool traced = Traced( fi );
			if ( !traced && ( cube ? VisibleGet( fi ) != 0 : PlayerGet( fi ) ) )
				continue;
			double tHit;
			if ( !FanCrosses( fi, o, dir, tMax, tHit ) )
				continue;
			const bool see = FanEyeMaySee( gateCl, fi );
			if ( see && !VisibleGet( fi ) )
				VisibleSet( fi, WHY_FAN + 1 );
			if ( see && !cube && !PlayerGet( fi ) )
				PlayerSet( fi );
			if ( traced )
				TraceFanHit( fi, eye, ray, dir, tOcc, tHit, !see );
		}
	}
}

//-----------------------------------------------------------------------------
// Materials: the Water shader and $nocull. Cached per texdata.
//-----------------------------------------------------------------------------
struct MatInfo
{
	bool water, nocull;
};

// The VMTs that could not be read, each once, in the order met.
struct VmtMisses
{
	std::unordered_set<std::string> seen;
	std::vector<std::string> names;

	void Add( const char *pszName )
	{
		if ( seen.insert( pszName ).second )
			names.push_back( pszName );
	}
};

// materials/<name>.vmt from the map's own pakfile (LoadBSPFile loaded it), else
// from the game's search paths. The engine mounts the pakfile ahead of the game
// paths, so a packed material wins over a stock one of the same name.
static bool ReadVmtFile( const char *pszPath, CUtlBuffer &buf )
{
	CUtlBuffer packed;
	if ( ReadFileFromPak( GetPakFile(), pszPath, false, packed ) )
	{
		// into the caller's text buffer, as the file system fills it (the pak read
		// leaves 'packed' a binary buffer, which KeyValues cannot parse as text)
		buf.Put( packed.Base(), packed.TellPut() );
		return true;
	}
	return g_pFullFileSystem && g_pFullFileSystem->ReadFile( pszPath, NULL, buf );
}

static bool ReadVmt( const char *pszName, int depth, MatInfo &mi, VmtMisses &misses )
{
	char path[MAX_PATH];
	Q_snprintf( path, sizeof( path ), "materials/%s.vmt", pszName );
	Q_FixSlashes( path, '/' );
	CUtlBuffer buf( 0, 0, CUtlBuffer::TEXT_BUFFER );
	if ( !ReadVmtFile( path, buf ) )
	{
		misses.Add( pszName );
		return false;
	}
	KeyValues *kv = new KeyValues( "vmt" );
	bool ok = kv->LoadFromBuffer( path, buf );
	if ( !ok )
		misses.Add( pszName );
	else
	{
		const char *shader = kv->GetName();
		if ( !Q_stricmp( shader, "patch" ) )
		{
			const char *inc = kv->GetString( "include", "" );
			if ( inc[0] && depth < 4 )
			{
				char base[MAX_PATH];
				Q_strncpy( base, inc, sizeof( base ) );
				// "materials/x.vmt" -> "x"
				const char *p = base;
				if ( !Q_strnicmp( p, "materials/", 10 ) || !Q_strnicmp( p, "materials\\", 10 ) )
					p += 10;
				char stripped[MAX_PATH];
				Q_StripExtension( p, stripped, sizeof( stripped ) );
				ReadVmt( stripped, depth + 1, mi, misses );
			}
			for ( const char *sect : { "insert", "replace" } )
			{
				KeyValues *s = kv->FindKey( sect );
				if ( s && s->GetInt( "$nocull", 0 ) )
					mi.nocull = true;
			}
		}
		else
		{
			if ( Q_stristr( shader, "water" ) )
				mi.water = true;
			if ( kv->GetInt( "$nocull", 0 ) )
				mi.nocull = true;
		}
	}
	kv->deleteThis();
	return ok;
}

static void LoadMaterials( std::vector<MatInfo> &mats )
{
	mats.assign( numtexdata, MatInfo() );
	VmtMisses misses;
	for ( int i = 0; i < numtexdata; i++ )
	{
		MatInfo mi = { false, false };
		ReadVmt( TexDataStringTable_GetString( dtexdata[i].nameStringTableID ), 0, mi, misses );
		mats[i] = mi;
	}
	if ( misses.names.empty() )
		return;
	std::string first;
	for ( size_t k = 0; k < misses.names.size() && k < 3; k++ )
		first += ( k ? ", " : "" ) + misses.names[k];
	Warning( "bspwalk: %d material file(s) could not be read from the game's search paths or the map's pakfile, or do not "
			 "parse (%s%s); a Water shader or $nocull on them is not seen, so their faces are two-sided or reflective only "
			 "where the texinfo says so\n",
			 (int)misses.names.size(), first.c_str(), misses.names.size() > 3 ? ", ..." : "" );
}

//-----------------------------------------------------------------------------
// Faces
//-----------------------------------------------------------------------------
static void BuildFaces( const CollisionWorld &world, VisStats &st )
{
	int nf = numfaces;
	// CollectDisplacements ran in Stage 1: a displacement missing from its list would be sampled as a flat quad
	Assert( world.dispRenderTris.size() == (size_t)g_dispinfo.Count() );
	s_Faces.assign( nf, VisFace() );
	std::vector<int> faceModel( nf, 0 );
	for ( int m = 1; m < nummodels; m++ )
	{
		for ( int k = 0; k < dmodels[m].numfaces; k++ )
		{
			int f = dmodels[m].firstface + k;
			if ( f >= 0 && f < nf )
				faceModel[f] = m;
		}
	}

	// model -> entity transform: func_reflective_glass and friends sit at the
	// entity's origin, turned by its angles (as their collision brushes are)
	std::vector<DTransform> modelXf( nummodels );
	std::vector<unsigned char> modelGlass( nummodels, 0 );
	for ( int e = 0; e < num_entities; e++ )
	{
		const char *model = EntValue( &entities[e], "model" );
		if ( model[0] != '*' )
			continue;
		int m = atoi( model + 1 );
		if ( m <= 0 || m >= nummodels )
			continue;
		BrushEntityTransform( &entities[e], modelXf[m] );
		if ( !Q_stricmp( EntValue( &entities[e], "classname" ), "func_reflective_glass" ) )
			modelGlass[m] = 1;
	}

	std::vector<MatInfo> mats;
	LoadMaterials( mats );

	for ( int fi = 0; fi < nf; fi++ )
	{
		const dface_t &df = dfaces[fi];
		VisFace &f = s_Faces[fi];
		f.model = faceModel[fi];
		const bool planeOk = df.planenum < numplanes;	// unsigned short
		f.n = planeOk ? dvec3( dplanes[df.planenum].normal.x, dplanes[df.planenum].normal.y, dplanes[df.planenum].normal.z )
					  : dvec3( 0, 0, 0 );
		f.d = planeOk ? dplanes[df.planenum].dist : 0.0;
		// the plane and winding are in model space (the identity for the world)
		const DTransform &xf = modelXf[f.model];
		const dvec3 n0 = f.n;
		f.n = dvec3( xf.m[0][0] * n0.x + xf.m[0][1] * n0.y + xf.m[0][2] * n0.z,
					 xf.m[1][0] * n0.x + xf.m[1][1] * n0.y + xf.m[1][2] * n0.z,
					 xf.m[2][0] * n0.x + xf.m[2][1] * n0.y + xf.m[2][2] * n0.z );
		f.d += DDot( f.n, xf.origin );
		// a face whose lump data is out of range (bad plane, DispFaceProblem rejects
		// its displacement, fewer than 3 edges, or a bad edge index) is never evaluated
		f.bad = !planeOk || ( df.dispinfo >= 0 && DispFaceProblem( &df ) ) || df.firstedge < 0 || df.numedges < 3 ||
				df.firstedge > numsurfedges - df.numedges;
		for ( int k = 0; k < df.numedges && !f.bad; k++ )
		{
			int se = dsurfedges[df.firstedge + k];
			// range-check before negating: -INT_MIN overflows
			int vi = ( se > -numedges && se < numedges ) ? dedges[se < 0 ? -se : se].v[se < 0 ? 1 : 0] : -1;
			if ( vi < 0 || vi >= numvertexes )
			{
				f.bad = true;
				break;
			}
			const dvertex_t &v = dvertexes[vi];
			f.w.push_back( xf.Apply( dvec3( v.point.x, v.point.y, v.point.z ) ) );
		}
		if ( f.bad )
			f.w.clear();
		f.disp = !f.bad && df.dispinfo >= 0 && df.dispinfo < (int)world.dispRenderTris.size() && !world.dispRenderTris[df.dispinfo].empty();
		if ( f.disp )
			f.tris = &world.dispRenderTris[df.dispinfo];
		// windings come out either way round: make them CCW about n
		if ( f.w.size() >= 3 )
		{
			dvec3 an( 0, 0, 0 );
			for ( size_t k = 1; k + 1 < f.w.size(); k++ )
				an += DCross( f.w[k] - f.w[0], f.w[k + 1] - f.w[0] );
			if ( DDot( an, f.n ) < 0 )
				std::reverse( f.w.begin(), f.w.end() );
		}
		f.mins = dvec3( 1e300, 1e300, 1e300 );
		f.maxs = dvec3( -1e300, -1e300, -1e300 );
		const std::vector<dvec3> &pts = f.disp ? *f.tris : f.w;
		for ( size_t k = 0; k < pts.size(); k++ )
		{
			f.mins = DMin( f.mins, pts[k] );
			f.maxs = DMax( f.maxs, pts[k] );
		}
		int ti = df.texinfo;
		bool warp = false;
		MatInfo mi = { false, false };
		if ( ti >= 0 && ti < texinfo.Count() )
		{
			warp = ( texinfo[ti].flags & SURF_WARP ) != 0;
			int td = texinfo[ti].texdata;
			if ( td >= 0 && td < (int)mats.size() )
				mi = mats[td];
		}
		f.reflective = mi.water || warp || modelGlass[f.model];
		f.twoSided = mi.nocull || mi.water || warp;
		st.faces++;
		if ( f.model )
			st.entityFaces++;
		else
			st.worldFaces++;
		st.dispFaces += f.disp;
		st.badFaces += f.bad && !f.model;	// a bad brush entity face reports brush_entity
		st.reflective += f.reflective;
	}
}

static void BoxClusters( const dvec3 &mins, const dvec3 &maxs, std::vector<unsigned char> &bits )
{
	std::vector<DPlane> planes;
	for ( int a = 0; a < 3; a++ )
	{
		DPlane p;
		p.n = dvec3( 0, 0, 0 );
		p.n[a] = 1;
		p.d = maxs[a] + 0.5;
		planes.push_back( p );
		p.n[a] = -1;
		p.d = -( mins[a] - 0.5 );
		planes.push_back( p );
	}
	EyePiece box;
	if ( EyePolyFromPlanes( planes, box ) )
		PieceClusters( box, bits );
}

// BuildFaceClusters' per-face work: the clusters a face's bounds touch, into its own
// output, so the faces run on any thread.
static const std::vector<int> *s_pBoundedFaces;
static std::vector< std::vector<int> > *s_pBoundedClusters;
static std::vector<unsigned char> s_BoundedBits[MAX_TOOL_THREADS + 1];

static void FaceBoundsOne( int iThread, int item )
{
	const VisFace &f = s_Faces[( *s_pBoundedFaces )[item]];
	std::vector<unsigned char> &bits = s_BoundedBits[iThread];
	bits.assign( s_nClusters, 0 );
	BoxClusters( f.mins, f.maxs, bits );
	std::vector<int> &out = ( *s_pBoundedClusters )[item];
	for ( int c = 0; c < s_nClusters; c++ )
	{
		if ( bits[c] )
			out.push_back( c );
	}
}

static void BuildFaceClusters( VisStats &st )
{
	double tStart = Plat_FloatTime();
	int nf = numfaces;
	int badClusters = 0;
	std::vector< std::pair<int, int> > pairs;
	for ( int l = 0; l < numleafs; l++ )
	{
		const dleaf_t &lf = dleafs[l];
		for ( int k = 0; k < lf.numleaffaces; k++ )
		{
			int idx = lf.firstleafface + k;
			if ( idx < 0 || idx >= numleaffaces )
				continue;
			int f = dleaffaces[idx];
			if ( f >= 0 && f < nf )
				pairs.push_back( std::make_pair( f, (int)lf.cluster ) );
		}
	}
	std::sort( pairs.begin(), pairs.end() );
	pairs.erase( std::unique( pairs.begin(), pairs.end() ), pairs.end() );

	std::vector<unsigned char> listed( nf, 0 );
	for ( size_t i = 0; i < pairs.size(); i++ )
		listed[pairs[i].first] = 1;
	// world faces in no leaf list (displacements, detail faces): the leaves
	// their bounds touch, a superset
	double tBounds = Plat_FloatTime();
	std::vector<int> bounded;
	for ( int f = 0; f < nf; f++ )
	{
		// a brush entity's faces sit in its submodel's leaves, which have no
		// cluster: a reflective one takes the clusters its bounds touch
		if ( s_Faces[f].model ? !s_Faces[f].reflective : listed[f] )
			continue;
		st.faceNoLeaf += !s_Faces[f].model;
		bounded.push_back( f );
	}
	std::vector< std::vector<int> > boundedCl( bounded.size() );
	s_pBoundedFaces = &bounded;
	s_pBoundedClusters = &boundedCl;
	RunThreadsBatched( (int)bounded.size(), FaceBoundsOne );
	s_pBoundedFaces = NULL;
	s_pBoundedClusters = NULL;
	for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		std::vector<unsigned char>().swap( s_BoundedBits[t] );
	for ( size_t i = 0; i < bounded.size(); i++ )
	{
		for ( size_t k = 0; k < boundedCl[i].size(); k++ )
			pairs.push_back( std::make_pair( bounded[i], boundedCl[i][k] ) );
	}
	st.tFaceBounds = Plat_FloatTime() - tBounds;
	std::sort( pairs.begin(), pairs.end() );
	s_FaceClOfs.assign( nf + 1, 0 );
	s_FaceCl.clear();
	size_t k = 0;
	for ( int f = 0; f < nf; f++ )
	{
		s_FaceClOfs[f] = (int)s_FaceCl.size();
		for ( ; k < pairs.size() && pairs[k].first == f; k++ )
		{
			// -1 is a solid leaf; anything else outside the vis data's clusters would
			// index past the PVS rows and the eye cluster flags
			int c = pairs[k].second;
			if ( c >= 0 && c < s_nClusters )
				s_FaceCl.push_back( c );
			else if ( c != -1 )
				badClusters++;
		}
	}
	s_FaceClOfs[nf] = (int)s_FaceCl.size();
	if ( badClusters )
		Warning( "bspwalk: %d face-to-cluster entries name a cluster outside 0..%d (the leaf and vis lumps disagree); "
				 "skipped. A face left with no cluster is not called hidden by the PVS: the ray tier decides it\n",
				 badClusters, s_nClusters - 1 );
	st.tFaceClusters = Plat_FloatTime() - tStart;
}

//-----------------------------------------------------------------------------
// Occluders: opaque solid brushes of the world, and world-like func_brush.
//-----------------------------------------------------------------------------
bool OpaqueSolid( int b )
{
	int c = dbrushes[b].contents;
	return ( c & CONTENTS_SOLID ) &&
		   !( c & ( CONTENTS_WINDOW | CONTENTS_GRATE | CONTENTS_TRANSLUCENT | CONTENTS_WATER | CONTENTS_SLIME ) );
}

// Every non-bevel side nodraw (and none sky): the brush draws nothing, so what is
// behind it shows through.
static bool AllNodraw( int b )
{
	const dbrush_t &br = dbrushes[b];
	bool any = false;
	for ( int k = 0; k < br.numsides; k++ )
	{
		const dbrushside_t &s = dbrushsides[br.firstside + k];
		if ( BrushSideIsBevel( s.bevel ) )
			continue;
		int flags = ( s.texinfo >= 0 && s.texinfo < texinfo.Count() ) ? texinfo[s.texinfo].flags : 0;
		if ( !( flags & SURF_NODRAW ) || ( flags & SURF_SKY ) )
			return false;
		any = true;
	}
	return any;
}

// A nodraw side (and not sky) of a brush: vbsp emits no face for it.
static bool SideNodraw( const dbrushside_t &s )
{
	int flags = ( s.texinfo >= 0 && s.texinfo < texinfo.Count() ) ? texinfo[s.texinfo].flags : 0;
	return ( flags & SURF_NODRAW ) && !( flags & SURF_SKY );
}

static bool AnyNodraw( int b )
{
	const dbrush_t &br = dbrushes[b];
	for ( int k = 0; k < br.numsides; k++ )
	{
		const dbrushside_t &s = dbrushsides[br.firstside + k];
		if ( !BrushSideIsBevel( s.bevel ) && SideNodraw( s ) )
			return true;
	}
	return false;
}

// Does any part of the winding lie in a world leaf with a cluster (inside the map)?
static bool WindingInMap( int node, const DWinding &w )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		const dvec3 n( pl.normal );
		double lo = 1e300, hi = -1e300;
		for ( size_t i = 0; i < w.size(); i++ )
		{
			double d = DDot( n, w[i] ) - pl.dist;
			lo = MIN( lo, d );
			hi = MAX( hi, d );
		}
		const double eps = 1e-3;
		if ( lo >= -eps )
			node = dn.children[0];	// in front (or on the plane)
		else if ( hi <= eps )
			node = dn.children[1];
		else
		{
			DWinding front( w ), back( w );
			DChopWindingInPlace( front, n, pl.dist, eps );
			DChopWindingInPlace( back, -n, -pl.dist, eps );
			if ( front.size() >= 3 && WindingInMap( dn.children[0], front ) )
				return true;
			return back.size() >= 3 && WindingInMap( dn.children[1], back );
		}
	}
	return dleafs[-1 - node].cluster >= 0;
}

// A world brush with a nodraw side that borders the map's open space: a ray can
// enter the brush through that side, where the engine draws nothing, and the
// drawn side it leaves by faces away from the eye (back-face culled). Sides
// against another brush or the void are not open (they land in a solid leaf,
// cluster -1, 1/8u out).
static bool OpenNodrawSide( int b )
{
	const dbrush_t &br = dbrushes[b];
	DPlane planes[256];
	bool nodraw[256];
	int n = 0;
	for ( int k = 0; k < br.numsides; k++ )
	{
		const dbrushside_t &s = dbrushsides[br.firstside + k];
		if ( BrushSideIsBevel( s.bevel ) )
			continue;
		if ( n == ARRAYSIZE( planes ) )
			return true;					// too many sides to test: assume open (a one-way occluder at most)
		const dplane_t &pl = dplanes[s.planenum];
		planes[n].n = dvec3( pl.normal );
		planes[n].d = pl.dist;
		nodraw[n] = SideNodraw( s );
		n++;
	}
	DWinding w;
	for ( int i = 0; i < n; i++ )
	{
		if ( !nodraw[i] )
			continue;
		DBaseWindingForPlane( planes[i].n, planes[i].d, 131072.0, w );
		for ( int j = 0; j < n && w.size() >= 3; j++ )
		{
			// a second side on the same plane would chop the whole winding away
			// (no point strictly behind it): skip it
			if ( j == i || ( DDot( planes[i].n, planes[j].n ) > 1.0 - 1e-9 && fabs( planes[i].d - planes[j].d ) < 1e-3 ) )
				continue;
			DChopWindingInPlace( w, -planes[j].n, -planes[j].d, 1e-6 );
		}
		if ( w.size() < 3 )
			continue;
		for ( size_t k = 0; k < w.size(); k++ )
			w[k] += planes[i].n * 0.125;
		if ( WindingInMap( dmodels[0].headnode, w ) )
			return true;
	}
	return false;
}

// The source of each occluder (-traceface): the world brush index, -1 - the
// CollisionWorld convex of a func_brush, or OCC_SRC_SEAM for a seam filler.
static std::vector<int> s_OccSrc;
static const int OCC_SRC_SEAM = INT_MIN;
// The seam fillers are occluders s_FirstSeam on; filler i joins occluders s_SeamPairs[2i] and
// s_SeamPairs[2i + 1].
static int s_FirstSeam;
static std::vector<int> s_SeamPairs;

static void AddOccluder( const ConvexShape &shape, std::vector<dvec3> &mins, std::vector<dvec3> &maxs, int src )
{
	s_OccSrc.push_back( src );
	for ( size_t f = 0; f < shape.faces.size(); f++ )
	{
		DPlane p;
		p.n = shape.faceNormals[f];
		double d = -1e300;
		for ( size_t k = 0; k < shape.faces[f].size(); k++ )
			d = MAX( d, DDot( p.n, shape.verts[shape.faces[f][k]] ) );
		p.d = d - OCC_SHRINK;
		s_OccPlanes.push_back( p );
	}
	s_OccOfs.push_back( (int)s_OccPlanes.size() );
	mins.push_back( shape.mins );
	maxs.push_back( shape.maxs );
}

// #134: a two-sided occluder's real shape (s_RealPlanes), unshrunk.
static void AddRealOccluder( const ConvexShape &shape, std::vector<dvec3> &mins, std::vector<dvec3> &maxs, int src )
{
	s_RealSrc.push_back( src );
	s_RealMargin.push_back( RealMargin( shape.mins, shape.maxs ) );
	for ( size_t f = 0; f < shape.faces.size(); f++ )
	{
		DPlane p;
		p.n = shape.faceNormals[f];
		p.d = -1e300;
		for ( size_t k = 0; k < shape.faces[f].size(); k++ )
			p.d = MAX( p.d, DDot( p.n, shape.verts[shape.faces[f][k]] ) );
		s_RealPlanes.push_back( p );
	}
	s_RealOfs.push_back( (int)s_RealPlanes.size() );
	mins.push_back( shape.mins );
	maxs.push_back( shape.maxs );
}

// A brush side the engine draws on its plane: not nodraw, hint or skip (sky is drawn),
// and not translucent. Displacements need no test: vbsp drops a brush with a displacement
// side from the brush lump (map.cpp, HasDispInfo), and it never fills dbrushside_t's
// dispinfo (0 on every side), so that field cannot be read.
static bool SideDrawn( const dbrushside_t &s )
{
	int flags = ( s.texinfo >= 0 && s.texinfo < texinfo.Count() ) ? texinfo[s.texinfo].flags : 0;
	if ( flags & SURF_SKY )
		return true;
	return !( flags & ( SURF_NODRAW | SURF_HINT | SURF_SKIP | SURF_TRANS ) );
}

// Is brush b's shape plane n . x = d drawn? Only when every brush side on it is (a plane
// no side matches counts as nodraw: the safe side).
static bool ShapePlaneDrawn( int b, const dvec3 &n, double d )
{
	const dbrush_t &br = dbrushes[b];
	bool any = false, drawn = true;
	for ( int k = 0; k < br.numsides; k++ )
	{
		const dbrushside_t &bs = dbrushsides[br.firstside + k];
		if ( BrushSideIsBevel( bs.bevel ) )
			continue;
		const dplane_t &pl = dplanes[bs.planenum];
		if ( DDot( dvec3( pl.normal ), n ) > 1.0 - 1e-6 && fabs( pl.dist - d ) < 1e-2 )
		{
			any = true;
			drawn = drawn && SideDrawn( bs );
		}
	}
	return any && drawn;
}

// A one-way occluder (s_DirPlanes): the shape's planes shrunk as AddOccluder does, each
// with its ShapePlaneDrawn.
static void AddDirOccluder( int b, const ConvexShape &shape, std::vector<dvec3> &mins, std::vector<dvec3> &maxs )
{
	s_DirSrc.push_back( b );
	s_DirMargin.push_back( RealMargin( shape.mins, shape.maxs ) );
	for ( size_t f = 0; f < shape.faces.size(); f++ )
	{
		DPlane p;
		p.n = shape.faceNormals[f];
		double d = -1e300;
		for ( size_t k = 0; k < shape.faces[f].size(); k++ )
			d = MAX( d, DDot( p.n, shape.verts[shape.faces[f][k]] ) );
		s_DirDrawn.push_back( ShapePlaneDrawn( b, p.n, d ) );
		p.d = d - OCC_SHRINK;
		s_DirPlanes.push_back( p );
	}
	s_DirOfs.push_back( (int)s_DirPlanes.size() );
	mins.push_back( shape.mins );
	maxs.push_back( shape.maxs );
}

// World brush b as a row of the s_Brush tables (DirSegmentBlocks' run walk and cover test): its
// BuildBrushShape planes, unshrunk, each with its ShapePlaneDrawn. False (no row) when it does
// not close.
static bool AddBrushRow( int b, std::vector<dvec3> &mins, std::vector<dvec3> &maxs )
{
	ConvexShape shape;
	if ( !BuildBrushShape( b, shape ) )
		return false;
	for ( size_t f = 0; f < shape.faces.size(); f++ )
	{
		DPlane p;
		p.n = shape.faceNormals[f];
		p.d = -1e300;
		for ( size_t k = 0; k < shape.faces[f].size(); k++ )
			p.d = MAX( p.d, DDot( p.n, shape.verts[shape.faces[f][k]] ) );
		s_BrushPlanes.push_back( p );
		s_BrushDrawn.push_back( ShapePlaneDrawn( b, p.n, p.d ) );
	}
	s_BrushOfs.push_back( (int)s_BrushPlanes.size() );
	s_BrushRun.push_back( OpaqueSolid( b ) ? 1 : 0 );
	s_BrushSrc.push_back( b );
	mins.push_back( shape.mins );
	maxs.push_back( shape.maxs );
	return true;
}

//-----------------------------------------------------------------------------
// Seam fillers (#33, #40)
//
// Each occluder is shrunk on its own by OCC_SHRINK, so where two opaque brushes meet on a
// plane (a wall built of two brushes, a block standing on a floor or against a wall) their
// shrunk copies leave a 2 * OCC_SHRINK slot along it, and a segment lying in that slot passes
// through solid: fan rays hundreds of units long, and face rays grazing the face's own plane
// under a block that stands on it. A seam filler closes the slot: for two occluders with
// opposite sides on one plane, a prism over the region where both sides meet (inset from its
// edges), reaching SEAM_HALF into both brushes, past their shrunk copies.
//
// The rule every filler keeps (the safety invariant): it lies inside the union of the real,
// unshrunk occluder brushes, and at least OCC_SHRINK (less SEAM_TOL of rounding) from every
// point of that union's surface that faces air. A segment that enters a filler therefore runs
// through solid at least that deep and was never clear, while a segment that only touches or
// grazes an exposed surface (within OCC_SHRINK of it, what the shrunk copies already let
// through) never reaches one and stays as clear as before. It is checked, not assumed: the
// region R the filler stands on is clipped so that the column over each point of R, reaching
// h + OCC_SHRINK below the plane, lies inside the brush below, and the one reaching as far
// above inside the brush above (SeamColumn; then every vertex is tested against every plane of
// both brushes). The filler is R inset by OCC_SHRINK + SEAM_SLACK and h thick on each side, so a
// ball of radius OCC_SHRINK around any of its points stays inside those columns. Where the plane
// runs on past an edge of R into solid on both sides (a third brush below, a fourth above: a T
// or a cross of brushes), R is pushed out over that edge only after the piece it gains is shown
// to lie in one brush below and one above (SeamEdgePiece), so neighbouring fillers overlap
// there instead of leaving a tunnel along the edge. Anything the checks cannot prove (sloped
// neighbours that leave no room, a third brush that is not one convex on each side, sides whose
// planes do not match within SEAM_GAP) gets no filler and keeps its leak: the safe side.
//-----------------------------------------------------------------------------
// Opposite sides are one contact when the second lies at most SEAM_GAP beyond the first (float
// noise: abutting brushes share one BSP plane) or at most 2 * OCC_SHRINK into it (overlapping
// brushes whose shrunk copies still leave a slot).
static const double SEAM_GAP = 1e-4;
// Containment checks accept a point this far outside a plane (vertex rounding).
static const double SEAM_TOL = 1e-6;
// A filler's region is inset this much more than OCC_SHRINK from where it is proven, so
// rounding of the region's vertices cannot bring it nearer an exposed surface.
static const double SEAM_SLACK = 1.0 / 1024.0;
// Half-thicknesses tried, thickest first; a pass whose region is empty or whose column a
// brush plane cuts falls through to the next. 4 * OCC_SHRINK still covers the slot of the GPU
// fan's own copies (shrunk FAN_GPU_SHRINK more, filler included: a slot of 2 * (OCC_SHRINK +
// FAN_GPU_SHRINK) against 2 * (4 * OCC_SHRINK - FAN_GPU_SHRINK)); 2 * OCC_SHRINK, for brushes
// too thin for that, closes the CPU's slot only (the GPU fan's mesh then keeps a slot there,
// which only marks more).
static const double SEAM_HALF[2] = { 4.0 * OCC_SHRINK, 2.0 * OCC_SHRINK };
// How far an edge of a filler's region is pushed out where the plane runs on into solid on
// both sides: the filler then reaches 2 * OCC_SHRINK + SEAM_SLACK past the edge (OCC_SHRINK +
// SEAM_SLACK past it after the GPU fan's further shrink), past the neighbouring fillers' own
// inset, so they overlap.
static const double SEAM_EXTEND = 3.0 * OCC_SHRINK + 2.0 * SEAM_SLACK;
static const double SEAM_BASE = 131072.0;

// A line in the contact plane: t . x <= o (t unit, perpendicular to the plane's normal).
struct SeamLine
{
	dvec3 t;
	double o;
};

struct SeamBrush
{
	std::vector<DPlane> planes;		// real (unshrunk), one per face
	dvec3 mins, maxs;
};

// The constraints brush 'planes' puts on the contact plane n . x = c for the column from each
// point x to x + sgn * H * n (sgn -1: the brush below the plane, +1: above) to lie inside it.
// For a plane of normal m = n_k . n, x + s sgn n (s in [0, H]) is inside when n_k . x <=
// d_k - max(0, sgn m H); over the contact plane n_k . x = t_k . x + m c. Planes along n (no
// line) are left to SeamColumnFits.
static void SeamColumn( const std::vector<DPlane> &planes, const dvec3 &n, double c, double H, double sgn,
						std::vector<SeamLine> &lines )
{
	for ( size_t k = 0; k < planes.size(); k++ )
	{
		const DPlane &p = planes[k];
		double m = DDot( p.n, n );
		dvec3 t = p.n - n * m;
		double len = DLength( t );
		if ( len < 1e-12 )
			continue;
		SeamLine L;
		L.t = t * ( 1.0 / len );
		L.o = ( p.d - MAX( 0.0, sgn * m * H ) - m * c ) / len;
		lines.push_back( L );
	}
}

// Does the column from every point of w (on the contact plane) to it + sgn * H * n lie inside
// the brush? Both ends of every vertex's column against every plane: the region is convex
// and each constraint linear, so that is all of it.
static bool SeamColumnFits( const SeamBrush &b, const DWinding &w, const dvec3 &n, double H, double sgn )
{
	for ( size_t i = 0; i < w.size(); i++ )
	{
		const dvec3 top = w[i] + n * ( sgn * H );
		for ( size_t k = 0; k < b.planes.size(); k++ )
		{
			if ( DDot( b.planes[k].n, w[i] ) > b.planes[k].d + SEAM_TOL || DDot( b.planes[k].n, top ) > b.planes[k].d + SEAM_TOL )
				return false;
		}
	}
	return true;
}

// The polygon on the plane n . x = c inside every line moved out by off[j] (off NULL: none).
static bool SeamRegion( const dvec3 &n, double c, const std::vector<SeamLine> &lines, const double *off, double shift,
						DWinding &w )
{
	DBaseWindingForPlane( n, c, SEAM_BASE, w );
	for ( size_t j = 0; j < lines.size() && w.size() >= 3; j++ )
		DChopWindingInPlace( w, -lines[j].t, -( lines[j].o + ( off ? off[j] : 0.0 ) + shift ), 0.0 );
	return w.size() >= 3 && DWindingArea( w ) > 1e-9;
}

// Is there one brush whose planes hold the column from every point of w to it + sgn * H * n?
static bool SeamCovered( const std::vector<SeamBrush> &brushes, const Bvh &bvh, const DWinding &w, const dvec3 &n, double H,
						 double sgn )
{
	dvec3 lo( 1e300, 1e300, 1e300 ), hi( -1e300, -1e300, -1e300 );
	for ( size_t i = 0; i < w.size(); i++ )
	{
		const dvec3 top = w[i] + n * ( sgn * H );
		lo = DMin( lo, DMin( w[i], top ) );
		hi = DMax( hi, DMax( w[i], top ) );
	}
	if ( bvh.nodes.empty() )
		return false;
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = bvh.nodes[stack[--sp]];
		// a brush holding the box contains it: its box does too
		if ( nd.mins.x > lo.x + SEAM_TOL || nd.mins.y > lo.y + SEAM_TOL || nd.mins.z > lo.z + SEAM_TOL ||
			 nd.maxs.x < hi.x - SEAM_TOL || nd.maxs.y < hi.y - SEAM_TOL || nd.maxs.z < hi.z - SEAM_TOL )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			if ( SeamColumnFits( brushes[bvh.items[i]], w, n, H, sgn ) )
				return true;
		}
	}
	return false;
}

// The filler for brushes a (below: its side faces +n, on n . x = ca) and b (above: its side
// faces -n, on n . x = cb), or false when none can be proven (see the rule above).
// *pWhy names the way it ended (#115: why a contact gave no filler), the deepest point it
// reached: the caller counts one reason per contact, and no reason twice.
enum SeamFillerWhy
{
	SEAM_WHY_NONE = 0,		// a plane list was returned
	SEAM_WHY_NO_REGION,		// SeamRegion(n, c, lines, NULL, 0) was false on both passes: the two sides'
							// overlap, clipped by both brushes' column lines, left fewer than 3 points
							// or under 1e-9 of area at every half-thickness
	SEAM_WHY_NO_FIT,		// a pass had a region and SeamColumnFits refused it (the other pass had no
							// region, or was refused too): usually the thick pass has none and the
							// thin one is refused
	SEAM_WHY_NO_INSET,		// the region, inset OCC_SHRINK + SEAM_SLACK, came out empty
	SEAM_WHY_FEW_PLANES		// the plane list had fewer than the 5 a prism needs
};
static bool BuildSeamFiller( const std::vector<SeamBrush> &brushes, const Bvh &bvh, int a, int b, const dvec3 &n, double ca,
							 double cb, std::vector<DPlane> &out, bool *pExtended, SeamFillerWhy *pWhy )
{
	const double c = 0.5 * ( ca + cb );
	std::vector<SeamLine> lines;
	std::vector<double> ext;
	DWinding w, piece;
	bool anyRegion = false;		// some pass's lines left a region: the failure then is the fit, not the overlap
	for ( int pass = 0; pass < (int)ARRAYSIZE( SEAM_HALF ); pass++ )
	{
		const double h = SEAM_HALF[pass], H = h + OCC_SHRINK;
		lines.clear();
		SeamColumn( brushes[a].planes, n, c, H, -1.0, lines );
		SeamColumn( brushes[b].planes, n, c, H, 1.0, lines );
		// the sides do not meet at this thickness. A thinner column can still give a region:
		// a sloped side of either brush moves its line out as H shrinks (#115), so try thinner;
		// every later proof runs again on what that pass finds.
		if ( !SeamRegion( n, c, lines, NULL, 0.0, w ) )
			continue;
		anyRegion = true;
		if ( !SeamColumnFits( brushes[a], w, n, H, -1.0 ) || !SeamColumnFits( brushes[b], w, n, H, 1.0 ) )
			continue;		// a plane along n cuts the column (a brush thinner than H): try thinner
		// Push out each edge where the plane runs on into solid on both sides, one line at a
		// time: what the region gains is the part of it past that line's first place, proven
		// to lie in one brush below and one above before it is kept. A line that gains nothing
		// past rounding (another line makes the same edge, or it makes none) moves freely.
		ext.assign( lines.size(), 0.0 );
		bool extended = false;
		for ( size_t j = 0; j < lines.size(); j++ )
		{
			ext[j] = SEAM_EXTEND;
			if ( !SeamRegion( n, c, lines, ext.data(), 0.0, piece ) )
			{
				ext[j] = 0.0;
				continue;
			}
			DChopWindingInPlace( piece, lines[j].t, lines[j].o, 0.0 );	// the part past the edge
			double beyond = 0.0;
			for ( size_t i = 0; i < piece.size(); i++ )
				beyond = MAX( beyond, DDot( lines[j].t, piece[i] ) - lines[j].o );
			if ( piece.size() < 3 || beyond <= SEAM_TOL )
				continue;
			if ( SeamCovered( brushes, bvh, piece, n, H, -1.0 ) && SeamCovered( brushes, bvh, piece, n, H, 1.0 ) )
				extended = true;
			else
				ext[j] = 0.0;
		}
		// the filler: the proven region inset by OCC_SHRINK + SEAM_SLACK, h either side. A
		// region too small for the inset ends the pair (no thinner pass is tried for it: that
		// only gives fewer fillers, so fewer hidden faces)
		if ( !SeamRegion( n, c, lines, ext.data(), -( OCC_SHRINK + SEAM_SLACK ), w ) )
		{
			*pWhy = SEAM_WHY_NO_INSET;
			return false;
		}
		out.clear();
		for ( size_t j = 0; j < lines.size(); j++ )
		{
			// the lines the filler's polygon lies on (a line no vertex is near cuts nothing;
			// the loose test only ever keeps one more)
			const double o = lines[j].o + ext[j] - ( OCC_SHRINK + SEAM_SLACK );
			bool on = false;
			for ( size_t i = 0; i < w.size() && !on; i++ )
				on = DDot( lines[j].t, w[i] ) - o >= -1e-3;
			if ( !on )
				continue;
			DPlane p;
			p.n = lines[j].t;
			p.d = o;
			out.push_back( p );
		}
		DPlane cap;
		cap.n = n;
		cap.d = c + h;
		out.push_back( cap );
		cap.n = -n;
		cap.d = -( c - h );
		out.push_back( cap );
		*pExtended = extended;
		*pWhy = out.size() >= 5 ? SEAM_WHY_NONE : SEAM_WHY_FEW_PLANES;
		return out.size() >= 5;
	}
	// no pass got past its region or its column fit: the overlap never existed, or it did and
	// the fit refused it at every thickness (the gap between the sides may be wider than the
	// SEAM_TOL that test works with even though SEAM_GAP admitted the contact: #115)
	*pWhy = anyRegion ? SEAM_WHY_NO_FIT : SEAM_WHY_NO_REGION;
	return false;
}

// One face of an occluder, for the contact search.
struct SeamFace
{
	int brush;
	dvec3 n;		// the canonical normal of its plane (the face's own, or its opposite)
	double c;		// its plane: n . x = c
	bool up;		// its own normal is n (the brush lies below the plane)
	dvec3 mins, maxs;
};

int BwVis_SeamFillers( const std::vector<ConvexShape> &shapes, std::vector< std::vector<DPlane> > &fillers, int *pExtended,
					   std::vector<int> *pPairs, SeamNoFill *pNoFill )
{
	std::vector<SeamBrush> brushes( shapes.size() );
	std::vector<SeamFace> faces;
	std::vector<dvec3> mins, maxs;
	for ( size_t i = 0; i < shapes.size(); i++ )
	{
		const ConvexShape &s = shapes[i];
		SeamBrush &b = brushes[i];
		b.mins = s.mins;
		b.maxs = s.maxs;
		mins.push_back( s.mins );
		maxs.push_back( s.maxs );
		for ( size_t f = 0; f < s.faces.size(); f++ )
		{
			DPlane p;
			p.n = s.faceNormals[f];
			p.d = -1e300;
			SeamFace sf;
			sf.mins = dvec3( 1e300, 1e300, 1e300 );
			sf.maxs = dvec3( -1e300, -1e300, -1e300 );
			for ( size_t k = 0; k < s.faces[f].size(); k++ )
			{
				const dvec3 &v = s.verts[s.faces[f][k]];
				p.d = MAX( p.d, DDot( p.n, v ) );
				sf.mins = DMin( sf.mins, v );
				sf.maxs = DMax( sf.maxs, v );
			}
			b.planes.push_back( p );
			// canonical facing: the largest component positive
			int ax = fabs( p.n.x ) >= fabs( p.n.y ) && fabs( p.n.x ) >= fabs( p.n.z ) ? 0 : fabs( p.n.y ) >= fabs( p.n.z ) ? 1 : 2;
			sf.up = p.n[ax] > 0;
			sf.n = sf.up ? p.n : -p.n;
			sf.c = sf.up ? p.d : -p.d;
			sf.brush = (int)i;
			faces.push_back( sf );
		}
	}
	Bvh bvh;
	bvh.Build( mins, maxs );

	// bucket by exact normal (abutting brushes share one BSP plane, so their normals are exact
	// opposites) and plane distance in quarter units; a contact is looked up in its own bucket
	// and the next ones (a contact spans at most 2 * OCC_SHRINK + SEAM_GAP)
	struct Key
	{
		double nx, ny, nz;
		long long q;
		bool operator<( const Key &o ) const
		{
			if ( nx != o.nx )
				return nx < o.nx;
			if ( ny != o.ny )
				return ny < o.ny;
			if ( nz != o.nz )
				return nz < o.nz;
			return q < o.q;
		}
	};
	const double SEAM_BUCKET = 0.25;
	std::map< Key, std::vector<int> > buckets;
	for ( size_t i = 0; i < faces.size(); i++ )
	{
		Key k = { faces[i].n.x, faces[i].n.y, faces[i].n.z, (long long)floor( faces[i].c / SEAM_BUCKET ) };
		buckets[k].push_back( (int)i );
	}
	int contacts = 0, extended = 0;
	std::vector<DPlane> planes;
	for ( std::map< Key, std::vector<int> >::const_iterator it = buckets.begin(); it != buckets.end(); ++it )
	{
		for ( size_t u = 0; u < it->second.size(); u++ )
		{
			const SeamFace &fa = faces[it->second[u]];
			if ( !fa.up )
				continue;
			for ( long long dq = -1; dq <= 1; dq++ )
			{
				Key k = it->first;
				k.q += dq;
				std::map< Key, std::vector<int> >::const_iterator jt = buckets.find( k );
				if ( jt == buckets.end() )
					continue;
				for ( size_t v = 0; v < jt->second.size(); v++ )
				{
					const SeamFace &fb = faces[jt->second[v]];
					if ( fb.up || fb.brush == fa.brush )
						continue;
					// b's side at most SEAM_GAP beyond a's, at most 2 * OCC_SHRINK into it
					const double gap = fb.c - fa.c;
					if ( gap > SEAM_GAP || gap < -2.0 * OCC_SHRINK )
						continue;
					const double pad = 2.0 * OCC_SHRINK + SEAM_GAP;
					if ( fa.mins.x > fb.maxs.x + pad || fb.mins.x > fa.maxs.x + pad || fa.mins.y > fb.maxs.y + pad ||
						 fb.mins.y > fa.maxs.y + pad || fa.mins.z > fb.maxs.z + pad || fb.mins.z > fa.maxs.z + pad )
						continue;
					contacts++;
					bool ext = false;
					SeamFillerWhy why = SEAM_WHY_NONE;
					if ( BuildSeamFiller( brushes, bvh, fa.brush, fb.brush, fa.n, fa.c, fb.c, planes, &ext, &why ) )
					{
						fillers.push_back( planes );
						extended += ext;
						if ( pPairs )
						{
							pPairs->push_back( fa.brush );
							pPairs->push_back( fb.brush );
						}
					}
					else if ( pNoFill )
					{
						// the one reason this contact ended (#115). The noFit ones ask the review's
						// question: how wide a gap SEAM_GAP let in against SeamColumnFits's SEAM_TOL.
						if ( why == SEAM_WHY_NO_REGION )
							pNoFill->noRegion++;
						else if ( why == SEAM_WHY_NO_FIT )
						{
							pNoFill->noFit++;
							if ( gap > SEAM_TOL )
								pNoFill->noFitGap++;
						}
						else if ( why == SEAM_WHY_NO_INSET )
							pNoFill->noInset++;
						else
							pNoFill->fewPlanes++;
					}
				}
			}
		}
	}
	if ( pExtended )
		*pExtended = extended;
	return contacts;
}

void BwVis_SeamSkips( const std::vector<int> &pairs, int first, std::vector<int> &skip )
{
	const size_t held = skip.size();	// the occluders that hold the viewpoint (fillers among them too)
	for ( size_t i = 0; i * 2 + 1 < pairs.size(); i++ )
	{
		const int o = first + (int)i;
		if ( std::find( skip.begin(), skip.end(), o ) != skip.end() )
			continue;
		if ( std::find( skip.begin(), skip.begin() + held, pairs[i * 2] ) != skip.begin() + held ||
			 std::find( skip.begin(), skip.begin() + held, pairs[i * 2 + 1] ) != skip.begin() + held )
			skip.push_back( o );
	}
}

int BwVis_OccluderSolids( const CollisionWorld &world, const std::function<void( const ConvexShape &, int, bool )> &fn )
{
	int skipped = 0;
	std::vector<int> brushes;
	CollectModelBrushes( 0, brushes );
	std::vector<unsigned char> entOpaque;
	BrushEntitiesDrawnOpaque( entOpaque );
	ConvexShape shape;
	for ( size_t i = 0; i < brushes.size(); i++ )
	{
		int b = brushes[i];
		if ( !( dbrushes[b].contents & CONTENTS_SOLID ) )
			continue;
		if ( !OpaqueSolid( b ) || AllNodraw( b ) )
		{
			skipped++;
			continue;
		}
		if ( !BuildBrushShape( b, shape ) )
			continue;
		// a nodraw side open to the map: blocks only what enters through a drawn side (#77)
		fn( shape, b, OpenNodrawSide( b ) );
	}
	for ( size_t i = 0; i < world.convexes.size(); i++ )
	{
		const SourceConvex &sc = world.convexes[i];
		if ( sc.category != CAT_FUNC_BRUSH_SOLID )
			continue;
		// a func_brush occludes only when drawn opaque all game long, and not
		// through any nodraw side (its planes are in model space: no leaf test)
		bool drawn = sc.entityIndex >= 0 && sc.entityIndex < (int)entOpaque.size() && entOpaque[sc.entityIndex];
		if ( !drawn || !OpaqueSolid( sc.sourceIndex ) || AnyNodraw( sc.sourceIndex ) )
		{
			skipped++;
			continue;
		}
		fn( sc.shape, -1 - (int)i, false );
	}
	return skipped;
}

// Does brush b of the s_Brush table hold every point of 'pts' (within PointInAnyBrush's 1e-3u)?
static bool BrushHoldsAll( int b, const std::vector<dvec3> &pts )
{
	for ( size_t i = 0; i < pts.size(); i++ )
	{
		for ( int k = s_BrushOfs[b]; k < s_BrushOfs[b + 1]; k++ )
		{
			if ( DDot( s_BrushPlanes[k].n, pts[i] ) > s_BrushPlanes[k].d + 1e-3 )
				return false;
		}
	}
	return true;
}

// Fills s_DirFanDrawn (the fan's drawn flags, NearestOccluder and FanOneWayMesh): s_DirDrawn, and
// also every nodraw side of a one-way occluder that one opaque brush of the s_Brush table wholly
// covers: it holds the side's face and that face lifted OCC_SHRINK out (so the slab over it, being
// convex). A segment then reaches the side's inside only through that brush, and its edge only
// down the seam between that brush and the occluder's next side, where the engine shows the drawn
// faces on both sides. DirSegmentBlocks agrees: DirNodrawOpen finds that brush DIR_BEYOND out from
// every point of the side. A side several brushes cover together, or one brush only in part, stays
// nodraw (the fan lets the ray on: more marks; the face pass then decides).
// Returns the sides it flags.
static int DirFanDrawnSides()
{
	s_DirFanDrawn = s_DirDrawn;
	int covered = 0;
	ConvexShape cs;
	std::vector<DPlane> planes;
	std::vector<dvec3> pts;
	for ( size_t o = 0; o + 1 < s_DirOfs.size(); o++ )
	{
		const int first = s_DirOfs[o], last = s_DirOfs[o + 1];
		bool anyNodraw = false;
		for ( int k = first; k < last; k++ )
			anyNodraw = anyNodraw || !s_DirDrawn[k];
		if ( !anyNodraw )
			continue;
		planes.assign( s_DirPlanes.begin() + first, s_DirPlanes.begin() + last );
		for ( size_t k = 0; k < planes.size(); k++ )
			planes[k].d += OCC_SHRINK;		// the real hull
		if ( !ConvexFromPlanes( planes.data(), (int)planes.size(), cs ) )
			continue;
		for ( int k = first; k < last; k++ )
		{
			if ( s_DirDrawn[k] )
				continue;
			const dvec3 &n = s_DirPlanes[k].n;
			int face = -1;
			for ( size_t f = 0; f < cs.faces.size() && face < 0; f++ )
			{
				if ( DDot( cs.faceNormals[f], n ) > 1.0 - 1e-9 )
					face = (int)f;
			}
			if ( face < 0 )
				continue;
			pts.clear();
			dvec3 mins( 1e300, 1e300, 1e300 ), maxs( -1e300, -1e300, -1e300 );
			for ( size_t i = 0; i < cs.faces[face].size(); i++ )
			{
				const dvec3 &p = cs.verts[cs.faces[face][i]];
				pts.push_back( p );
				pts.push_back( p + n * OCC_SHRINK );
				mins = DMin( mins, DMin( p, p + n * OCC_SHRINK ) );
				maxs = DMax( maxs, DMax( p, p + n * OCC_SHRINK ) );
			}
			bool held = false;
			int stack[128];
			int sp = 0;
			stack[sp++] = 0;
			while ( sp && !held )
			{
				const BvhNode &nd = s_BrushBvh.nodes[stack[--sp]];
				if ( mins.x < nd.mins.x - 1e-3 || mins.y < nd.mins.y - 1e-3 || mins.z < nd.mins.z - 1e-3 ||
					 maxs.x > nd.maxs.x + 1e-3 || maxs.y > nd.maxs.y + 1e-3 || maxs.z > nd.maxs.z + 1e-3 )
					continue;	// a brush holding the points has its box round theirs, and so has every node over it
				if ( nd.left >= 0 )
				{
					if ( sp < 126 )
					{
						stack[sp++] = nd.left;
						stack[sp++] = nd.right;
					}
					continue;
				}
				for ( int i = nd.first; i < nd.first + nd.count && !held; i++ )
				{
					const int b = s_BrushBvh.items[i];
					held = s_BrushRun[b] && BrushHoldsAll( b, pts );
				}
			}
			if ( held )
			{
				s_DirFanDrawn[k] = 1;
				covered++;
			}
		}
	}
	return covered;
}

static void BuildOccluders( const CollisionWorld &world, VisStats &st )
{
	s_OccPlanes.clear();
	s_OccOfs.assign( 1, 0 );
	s_OccSrc.clear();
	s_SeamPairs.clear();
	s_DirPlanes.clear();
	s_DirDrawn.clear();
	s_DirFanDrawn.clear();
	s_DirOfs.assign( 1, 0 );
	s_DirSrc.clear();
	s_DirMargin.clear();
	s_RealPlanes.clear();
	s_RealOfs.assign( 1, 0 );
	s_RealSrc.clear();
	s_RealMargin.clear();
	s_BrushPlanes.clear();
	s_BrushDrawn.clear();
	s_BrushOfs.assign( 1, 0 );
	s_BrushRun.clear();
	s_BrushSrc.clear();
	std::vector<dvec3> mins, maxs, dirMins, dirMaxs, realMins, realMaxs;
	std::vector<ConvexShape> twoSided;	// the shapes of the two-sided occluders, for the seam fillers
	std::vector<int> brushes;
	CollectModelBrushes( 0, brushes );
	ConvexShape shape;
	st.occludersSkipped += BwVis_OccluderSolids( world, [&]( const ConvexShape &s, int src, bool oneWay ) {
		if ( oneWay )
			AddDirOccluder( src, s, dirMins, dirMaxs );
		else
		{
			AddOccluder( s, mins, maxs, src );
			AddRealOccluder( s, realMins, realMaxs, src );
			twoSided.push_back( s );
		}
	} );
	st.occluders = (int)mins.size();
	st.occludersOneWay = (int)dirMins.size();
	// Seam fillers between the two-sided occluders, after them in s_OccPlanes. They block
	// as any occluder does (the face pass, the fan, the GPU meshes, the solid-viewpoint
	// test), so they come from those alone: a one-way occluder sees through from its open
	// nodraw side, and a filler against one would block a view it lets through. Contacts
	// with a one-way occluder keep their slot (the safe side). twoSided[i] is occluder i
	// (AddOccluder adds one each, in the same order).
	{
		std::vector< std::vector<DPlane> > fill;
		std::vector<int> pairs;
		SeamNoFill noFill;
		st.seamContacts = BwVis_SeamFillers( twoSided, fill, &st.seamExtended, &pairs, &noFill );
		std::vector<ConvexShape>().swap( twoSided );
		s_FirstSeam = (int)s_OccSrc.size();
		for ( size_t i = 0; i < fill.size(); i++ )
		{
			if ( !ConvexFromPlanes( fill[i].data(), (int)fill[i].size(), shape ) )
			{
				st.seamNoConvex++;		// the contact's last chance to give an occluder (#115)
				continue;
			}
			s_OccSrc.push_back( OCC_SRC_SEAM );
			s_SeamPairs.push_back( pairs[i * 2] );
			s_SeamPairs.push_back( pairs[i * 2 + 1] );
			s_OccPlanes.insert( s_OccPlanes.end(), fill[i].begin(), fill[i].end() );
			s_OccOfs.push_back( (int)s_OccPlanes.size() );
			mins.push_back( shape.mins );
			maxs.push_back( shape.maxs );
			st.occludersSeam++;
		}
		st.seamNoRegion = noFill.noRegion;
		st.seamNoFit = noFill.noFit;
		st.seamNoFitGap = noFill.noFitGap;
		st.seamNoInset = noFill.noInset;
		st.seamFewPlanes = noFill.fewPlanes;
	}
	s_OccBvh.Build( mins, maxs );
	s_RealBvh.Build( realMins, realMaxs );
	s_DirBvh.Build( dirMins, dirMaxs );
	if ( dirMins.empty() )
		return;
	// every world brush, whatever its contents: DirSegmentBlocks asks whether a side is
	// covered, and any brush may cover one (more cover only shows more). Only the opaque
	// solid ones make a run (s_BrushRun): a run through a see-through brush that a drawn
	// side starts would block a view the player has through it.
	std::vector<dvec3> bMins, bMaxs;
	for ( size_t i = 0; i < brushes.size(); i++ )
		AddBrushRow( brushes[i], bMins, bMaxs );
	s_BrushBvh.Build( bMins, bMaxs );
	st.occludersOneWayCovered = DirFanDrawnSides();
}

// How deep the segment a -> b runs into the convex (planes n . x <= d): the max
// over t of min_k (d_k - n_k . x(t)), at parameter *pAt. Below zero it misses by
// about that. Concave in t, so a ternary search finds it.
static double GrazeConvex( const dvec3 &a, const dvec3 &b, const DPlane *planes, int numPlanes, double *pAt = NULL )
{
	const dvec3 d = b - a;
	auto depthAt = [&]( double t ) {
		dvec3 x = a + d * t;
		double m = 1e300;
		for ( int k = 0; k < numPlanes; k++ )
			m = MIN( m, planes[k].d - DDot( planes[k].n, x ) );
		return m;
	};
	double lo = 0.0, hi = 1.0;
	for ( int it = 0; it < 100; it++ )
	{
		double m1 = lo + ( hi - lo ) / 3, m2 = hi - ( hi - lo ) / 3;
		if ( depthAt( m1 ) < depthAt( m2 ) )
			lo = m1;
		else
			hi = m2;
	}
	if ( pAt )
		*pAt = 0.5 * ( lo + hi );
	return depthAt( 0.5 * ( lo + hi ) );
}

// -traceface: every world brush (model 0) with its real (unshrunk) planes, so a
// traced segment can list what it passes through or grazes, occluder or not.
struct TraceBrush
{
	int brush;
	std::vector<DPlane> planes;
	dvec3 mins, maxs;
};
static std::vector<TraceBrush> s_TraceBrushes;

static void TraceBuildBrushes()
{
	if ( !s_TraceBrushes.empty() )
		return;
	std::vector<int> brushes;
	CollectModelBrushes( 0, brushes );
	ConvexShape shape;
	for ( size_t i = 0; i < brushes.size(); i++ )
	{
		if ( !BuildBrushShape( brushes[i], shape ) )
			continue;
		TraceBrush tb;
		tb.brush = brushes[i];
		for ( size_t f = 0; f < shape.faces.size(); f++ )
		{
			DPlane p;
			p.n = shape.faceNormals[f];
			p.d = -1e300;
			for ( size_t k = 0; k < shape.faces[f].size(); k++ )
				p.d = MAX( p.d, DDot( p.n, shape.verts[shape.faces[f][k]] ) );
			tb.planes.push_back( p );
		}
		tb.mins = shape.mins;
		tb.maxs = shape.maxs;
		s_TraceBrushes.push_back( tb );
	}
}

// Why a world brush is or is not an occluder (BuildOccluders' rules).
static const char *TraceBrushRole( int b )
{
	for ( size_t o = 0; o < s_OccSrc.size(); o++ )
	{
		if ( s_OccSrc[o] == b )
			return "occluder";
	}
	for ( size_t o = 0; o < s_DirSrc.size(); o++ )
	{
		if ( s_DirSrc[o] == b )
		{
			// the drawn count shows at a glance whether the side matching worked
			static thread_local char buf[160];
			int drawn = 0;
			for ( int k = s_DirOfs[o]; k < s_DirOfs[o + 1]; k++ )
				drawn += s_DirDrawn[k] != 0;
			V_snprintf( buf, sizeof( buf ),
						"one-way occluder: a nodraw side open to the map, blocks through drawn sides (%d of %d planes drawn)",
						drawn, s_DirOfs[o + 1] - s_DirOfs[o] );
			return buf;
		}
	}
	if ( !( dbrushes[b].contents & CONTENTS_SOLID ) )
		return "not solid";
	if ( !OpaqueSolid( b ) )
		return "not occluder: see-through contents";
	if ( AllNodraw( b ) )
		return "not occluder: every side nodraw";
	if ( OpenNodrawSide( b ) )
		return "not occluder: a nodraw side open to the map, and no one-way shape";
	return "not occluder: no shape";
}

// -traceface: the occluder verdict on the segment a -> b, seen from b (SegmentBlocked's
// viewer), and the world brushes it passes within 1u of, deepest first: the real brush
// depth (above 0: it enters the brush) and the shrunk occluder's (above 1e-6: blocked).
// A segment that runs up to 1/32u into a real occluder passes its shrunk copy (#33); two
// abutting occluders each entered by less leave a 1/16u seam (#40).
static void TraceSegment( int fi, const char *what, const dvec3 &a, const dvec3 &b )
{
	TraceBuildBrushes();
	struct Near
	{
		double depth, at;
		int brush;
	};
	std::vector<Near> near;
	const dvec3 pad( 1, 1, 1 );
	const dvec3 lo = DMin( a, b ) - pad, hi = DMax( a, b ) + pad;
	for ( size_t i = 0; i < s_TraceBrushes.size(); i++ )
	{
		const TraceBrush &tb = s_TraceBrushes[i];
		if ( tb.mins.x > hi.x || tb.mins.y > hi.y || tb.mins.z > hi.z || tb.maxs.x < lo.x || tb.maxs.y < lo.y || tb.maxs.z < lo.z )
			continue;
		Near n;
		n.depth = GrazeConvex( a, b, tb.planes.data(), (int)tb.planes.size(), &n.at );
		n.brush = tb.brush;
		if ( n.depth > -1.0 )
			near.push_back( n );
	}
	std::sort( near.begin(), near.end(), []( const Near &x, const Near &y ) { return x.depth > y.depth; } );
	TraceF( fi, "    %s (%.4f %.4f %.4f) -> (%.4f %.4f %.4f), length %.4f: occluders %s it; %d world brush(es) within 1u\n",
			what, a.x, a.y, a.z, b.x, b.y, b.z, DLength( b - a ), SegmentBlocked( a, b ) ? "BLOCK" : "do not block",
			(int)near.size() );
	// a fan witness ray's segment (a face-pass clear segment has passed the re-check already)
	if ( !SegmentBlockedFull( a, b ) && !DirBlocked( b, a ) )
	{
		int src = 0;
		bool oneWay = false;
		double margin = 0;
		if ( RealBlocked( a, b, &src, &oneWay, &margin ) )
			TraceF( fi, "      only the re-check against the real brushes (#134) blocks it: %s %d runs deeper than %g into it\n",
					oneWay ? "one-way occluder, brush" : ( src >= 0 ? "brush" : "func_brush convex" ), src >= 0 ? src : -1 - src,
					margin );
	}
	for ( size_t k = 0; k < near.size() && (int)k < TRACE_PRINT_BRUSHES; k++ )
	{
		const Near &n = near[k];
		dvec3 x = a + ( b - a ) * n.at;
		TraceF( fi, "      brush %d (contents 0x%x, %s): depth %+.5f (shrunk %+.5f) at (%.4f %.4f %.4f)\n", n.brush,
				dbrushes[n.brush].contents, TraceBrushRole( n.brush ), n.depth, n.depth - OCC_SHRINK, x.x, x.y, x.z );
		for ( size_t o = 0; o < s_DirSrc.size(); o++ )
		{
			if ( s_DirSrc[o] != n.brush )
				continue;
			// the one-way verdict, seen from b (SegmentBlocked's viewer)
			DirWhy why;
			bool blocks = DirSegmentBlocks( b, a, (int)o, &why );
			if ( !why.crosses )
				TraceF( fi, "        one-way: no crossing deeper than %g of its shrunk volume\n", OCC_DEPTH );
			else if ( why.t0 < 0 )
				TraceF( fi, "        one-way: the viewer is inside or on it (sees out)\n" );
			else if ( why.overflow )
				TraceF( fi, "        one-way: more than %d brushes before its entry (gave up: not blocked)\n", DIR_RUN_MAX_SPANS );
			else if ( why.viewerInSolid )
				TraceF( fi, "        one-way: the solid run before its entry reaches back to the viewer (in solid: sees out)\n" );
			else if ( !why.drawn )
				TraceF( fi, "        one-way: entered at %.4f; the solid run starts %.4f before it, at %d brush(es) through %d side(s), "
						"%s: sees through\n", why.entry, why.entry - why.start, why.entering, why.ties,
						why.openNodraw > 0 ? "one crossed in its face a nodraw one with open space beyond it"
										   : "every one crossed in its face a nodraw side another brush covers" );
			else
				TraceF( fi, "        one-way: entered at %.4f; the solid run starts %.4f before it, at %d brush(es) through %d side(s), "
						"crossed in their face: %d drawn, %d nodraw another brush covers, none an open nodraw one; "
						"probe (%.4f %.4f %.4f) cluster %d%s: %s\n", why.entry, why.entry - why.start, why.entering, why.ties,
						why.drawnHit, why.coveredNodraw, why.q.x, why.q.y, why.q.z, why.cluster, why.inBrush ? ", inside a brush" : "",
						blocks ? "BLOCKS" : "sides covered or facing the void, no face there" );
		}
	}
}

// -traceface: an eye as text ('kind': "fan eye" or "eye sample").
static void TraceEye( int fi, const char *what, const char *kind, const TraceEyeInfo &e )
{
	char lv[48] = "";
	if ( e.level > 0 )
		V_snprintf( lv, sizeof( lv ), ", refinement level %d (%gu)", e.level, RefinedEyeSpacing( e.level ) );
	TraceF( fi, "    %s: %s %lld at (%.4f %.4f %.4f), source %s, cluster %d%s%s\n", what, kind, e.id, e.x, e.y, e.z,
			EyeSourceName( e.source ), e.cluster, e.sky >= 0 ? ", skybox copy" : "", lv );
}

//-----------------------------------------------------------------------------
// Face samples
//-----------------------------------------------------------------------------

// 2-D convex clip: keeps the part of poly with m . p <= c.
static void Clip2D( std::vector<dvec3> &poly, const dvec3 &m, double c )
{
	std::vector<dvec3> out;
	int n = (int)poly.size();
	for ( int i = 0; i < n; i++ )
	{
		const dvec3 &a = poly[i];
		const dvec3 &b = poly[( i + 1 ) % n];
		double da = DDot( m, a ) - c, db = DDot( m, b ) - c;
		if ( da <= 0 )
			out.push_back( a );
		if ( ( da < 0 && db > 0 ) || ( da > 0 && db < 0 ) )
			out.push_back( a + ( b - a ) * ( da / ( da - db ) ) );
	}
	poly.swap( out );
}

// The spacing a displacement is sampled at: sp, doubled until its triangles hold
// at most FACE_MAX_SAMPLES samples (the planar path's budget), or every triangle
// is a single step.
static double DispSpacing( const std::vector<dvec3> &tris, double sp )
{
	for ( ;; )
	{
		long long total = 0;
		bool coarsest = true;
		for ( size_t k = 0; k + 2 < tris.size(); k += 3 )
		{
			const dvec3 &a = tris[k], &b = tris[k + 1], &c = tris[k + 2];
			double len = MAX( DLength( b - a ), MAX( DLength( c - a ), DLength( c - b ) ) );
			long long steps = MAX( 1LL, (long long)ceil( len / sp ) );
			total += ( steps + 1 ) * ( steps + 2 ) / 2 + 1;	// the triangle lattice and its centroid
			coarsest = coarsest && steps == 1;
		}
		if ( total <= FACE_MAX_SAMPLES || coarsest )
			return sp;
		sp *= 2;
	}
}

// spUsed: the grid spacing the face got (faceSpacing, or coarser for a huge face).
static void SampleFace( const VisFace &f, std::vector<FaceSample> &out, double &spUsed )
{
	out.clear();
	double sp = s_pVisOpts->faceSpacing;
	spUsed = sp;
	if ( f.disp )
	{
		const std::vector<dvec3> &tris = *f.tris;
		sp = DispSpacing( tris, sp );
		spUsed = sp;
		for ( size_t k = 0; k + 2 < tris.size(); k += 3 )
		{
			const dvec3 &a = tris[k], &b = tris[k + 1], &c = tris[k + 2];
			dvec3 n = DCross( b - a, c - a );
			if ( DNormalize( n ) < 1e-12 )
				continue;
			if ( DDot( n, f.n ) < 0 )
				n = -n;
			double len = MAX( DLength( b - a ), MAX( DLength( c - a ), DLength( c - b ) ) );
			int steps = MAX( 1, (int)ceil( len / sp ) );
			for ( int i = 0; i <= steps; i++ )
			{
				for ( int j = 0; i + j <= steps; j++ )
				{
					double u = (double)i / steps, v = (double)j / steps;
					FaceSample s;
					s.p = a + ( b - a ) * u + ( c - a ) * v + n * FACE_LIFT;
					s.n = n;
					out.push_back( s );
				}
			}
			FaceSample s;
			s.p = ( a + b + c ) * ( 1.0 / 3.0 ) + n * FACE_LIFT;
			s.n = n;
			out.push_back( s );
		}
		return;
	}
	int n = (int)f.w.size();
	if ( n < 3 )
		return;
	dvec3 c( 0, 0, 0 );
	for ( int i = 0; i < n; i++ )
		c += f.w[i];
	c = c * ( 1.0 / n );
	std::vector<dvec3> in = f.w;
	for ( int i = 0; i < n; i++ )
	{
		dvec3 e = f.w[( i + 1 ) % n] - f.w[i];
		dvec3 m = DCross( e, f.n );
		if ( DNormalize( m ) < 1e-12 )
			continue;
		Clip2D( in, m, DDot( m, f.w[i] ) - FACE_INSET );
		if ( in.size() < 3 )
			break;
	}
	FaceSample s;
	s.n = f.n;
	s.p = c + f.n * FACE_LIFT;
	out.push_back( s );
	if ( in.size() < 3 )
		return;	// a sliver: its centroid only
	for ( size_t i = 0; i < in.size(); i++ )
	{
		s.p = in[i] + f.n * FACE_LIFT;
		out.push_back( s );
		s.p = ( in[i] + in[( i + 1 ) % in.size()] ) * 0.5 + f.n * FACE_LIFT;
		out.push_back( s );
	}
	dvec3 u = f.w[1] - f.w[0];
	DNormalize( u );
	dvec3 v = DCross( f.n, u );
	double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
	for ( size_t i = 0; i < in.size(); i++ )
	{
		double pu = DDot( in[i], u ), pv = DDot( in[i], v );
		u0 = MIN( u0, pu );
		u1 = MAX( u1, pu );
		v0 = MIN( v0, pv );
		v1 = MAX( v1, pv );
	}
	// a huge face gets a coarser grid
	while ( ( ( u1 - u0 ) / sp + 1 ) * ( ( v1 - v0 ) / sp + 1 ) > FACE_MAX_SAMPLES )
		sp *= 2;
	spUsed = sp;
	// The lattice starts at the inset polygon's minimum corner, not at multiples of sp: a thin
	// strip's own edge then carries a sample line wherever the face sits in the world.
	double w0 = DDot( f.w[0], f.n );
	const int nu = (int)floor( ( u1 - u0 ) / sp ), nv = (int)floor( ( v1 - v0 ) / sp );
	for ( int iu = 0; iu <= nu; iu++ )
	{
		const double pu = u0 + iu * sp;
		for ( int iv = 0; iv <= nv; iv++ )
		{
			const double pv = v0 + iv * sp;
			dvec3 p = u * pu + v * pv + f.n * w0;
			bool inside = true;
			int m = (int)in.size();
			for ( int i = 0; i < m && inside; i++ )
			{
				dvec3 e = in[( i + 1 ) % m] - in[i];
				dvec3 o = DCross( e, f.n );
				if ( DDot( o, p - in[i] ) > 1e-9 * DLength( o ) )
					inside = false;
			}
			if ( inside )
			{
				s.p = p + f.n * FACE_LIFT;
				out.push_back( s );
			}
		}
	}
}

//-----------------------------------------------------------------------------
// The passes
//-----------------------------------------------------------------------------
// CPU fan of eye s_FanEyes[s_FanFirst + item] (or s_FanOrder's). Under -vischeck with the GPU
// fan, s_FanGpuT holds the GPU's occluder distance of each ray of the batch.
static const float *s_FanGpuT;
static int s_FanFirst;
// The GPU fan's eye order (#149: the player eyes, then the cubemap eyes; FanGpu): batch place k is
// eye s_FanOrder[k]. Empty: eye k.
static std::vector<int> s_FanOrder;

static void FanOne( int iThread, int item )
{
	const int eye = s_FanOrder.empty() ? s_FanFirst + item : s_FanOrder[(size_t)s_FanFirst + item];
	const FanEye &e = s_FanEyes[eye];
	dvec3 o( e.x, e.y, e.z );
	int n = s_pVisOpts->fanRays;
	const float *gpuT = s_FanGpuT ? s_FanGpuT + (size_t)item * n : NULL;
	VisCounters &cnt = s_Counters[iThread];
	for ( int i = 0; i < n; i++ )
	{
		dvec3 dir = FibonacciDir( i, n );
		double t = NearestOccluder( o, dir );
		if ( gpuT )
		{
			// a ray the GPU stops short on may miss faces the CPU marks;
			// fan_cpu_only_faces is what tells whether any face was lost
			cnt.fanCheck[0]++;
			if ( gpuT[i] < t )
			{
				cnt.fanCheck[1]++;
				cnt.fanShort = MAX( cnt.fanShort, t - gpuT[i] );
			}
		}
		MarkFacesAlong( o, dir, t + FAN_PAST, eye, i, t );
	}
	cnt.rays[0] += n;
}

// -traceface with the GPU fan (#85): the GPU marks faces without saying which
// ray did, so the traced faces it marked (s_FanReplay) have their fan rays
// replayed on the CPU for the log: the CPU's occluders (NearestOccluder) and
// crossing test (FanCrosses), only on rays that reach one of those faces' boxes.
// Nothing is marked; the verdict stays the GPU's.
static std::vector<int> s_FanReplay;
static void FanReplayOne( int iThread, int item )
{
	const int eye = item;
	const FanEye &e = s_FanEyes[eye];
	const dvec3 o( e.x, e.y, e.z );
	const int gateCl = FanGateCluster( e );
	const int n = s_pVisOpts->fanRays;
	const dvec3 pad( 0.01, 0.01, 0.01 );
	for ( int i = 0; i < n; i++ )
	{
		const dvec3 dir = FibonacciDir( i, n );
		const dvec3 inv = SafeInv( dir );
		double t = -1.0;
		for ( size_t k = 0; k < s_FanReplay.size(); k++ )
		{
			const int fi = s_FanReplay[k];
			if ( !SegBox( o, inv, 0.0, FAN_MAX_T + FAN_PAST, s_Faces[fi].mins - pad, s_Faces[fi].maxs + pad ) )
				continue;
			if ( t < 0 )
				t = NearestOccluder( o, dir );
			double tHit;
			if ( FanCrosses( fi, o, dir, t + FAN_PAST, tHit ) )
				TraceFanHit( fi, eye, i, dir, t, tHit, !FanEyeMaySee( gateCl, fi ) );
		}
	}
}

// CapCandidateEyes' choice as positions into the list: runSize[r] eyes in run r,
// the runs one after another. 'pos' gets the kept positions, ascending. The gather
// pass (GatherTileOne) takes them while it reads the eyes, without listing every one first.
static void CapPositions( const std::vector<size_t> &runSize, int cap, std::vector<size_t> &pos )
{
	pos.clear();
	const size_t m = runSize.size();
	size_t n = 0;
	std::vector<size_t> start( m );
	for ( size_t r = 0; r < m; r++ )
	{
		start[r] = n;
		n += runSize[r];
	}
	if ( cap <= 0 || !m )
		return;
	if ( n <= (size_t)cap )
	{
		for ( size_t i = 0; i < n; i++ )
			pos.push_back( i );
		return;
	}
	pos.reserve( cap );
	if ( m > (size_t)cap )
	{
		// more clusters than eyes to keep: the middle eye of each of an even subset of the clusters
		for ( size_t j = 0; j < (size_t)cap; j++ )
		{
			size_t r = ( 2 * j + 1 ) * m / ( 2 * (size_t)cap );
			if ( runSize[r] )		// callers pass non-empty runs; an empty one has no middle eye
				pos.push_back( start[r] + runSize[r] / 2 );
		}
		return;
	}
	// Smallest cluster first, each takes the lesser of its eyes and an even split of what is
	// left: a small cluster keeps all it has, the big ones divide the rest, and every cluster
	// keeps at least one (cap >= m, and a split never falls below the first one).
	std::vector<size_t> order( m );
	for ( size_t r = 0; r < m; r++ )
		order[r] = r;
	std::sort( order.begin(), order.end(), [&]( size_t a, size_t b ) {
		return runSize[a] != runSize[b] ? runSize[a] < runSize[b] : a < b;
	} );
	std::vector<size_t> quota( m );
	size_t left = (size_t)cap;
	for ( size_t k = 0; k < m; k++ )
	{
		size_t q = MIN( runSize[order[k]], left / ( m - k ) );
		quota[order[k]] = q;
		left -= q;
	}
	for ( size_t r = 0; r < m; r++ )
	{
		// q evenly spaced eyes of the cluster, each in the middle of its stretch of the list
		const size_t size = runSize[r], q = quota[r];
		for ( size_t j = 0; j < q; j++ )
			pos.push_back( start[r] + ( 2 * j + 1 ) * size / ( 2 * q ) );
	}
}

void CapCandidateEyes( std::vector<int> &eyes, const std::vector<int> &runStart, int cap )
{
	const size_t n = eyes.size(), m = runStart.size();
	if ( cap <= 0 || n <= (size_t)cap || !m )
		return;
	std::vector<size_t> runSize( m ), pos;
	for ( size_t r = 0; r < m; r++ )
		runSize[r] = ( r + 1 < m ? (size_t)runStart[r + 1] : n ) - (size_t)runStart[r];
	CapPositions( runSize, cap, pos );
	std::vector<int> kept( pos.size() );
	for ( size_t k = 0; k < pos.size(); k++ )
		kept[k] = eyes[pos[k]];
	eyes.swap( kept );
}

// The GPU fan's meshes. Occluders: the CPU's, shrunk FAN_GPU_SHRINK more.
// Faces: each candidate face as a slab holding every point within FAN_GPU_PAD
// of the region the CPU's crossing test accepts (SlabOne). Both make the GPU
// mark more, never less: a ray that enters a CPU occluder at t runs at least
// FAN_GPU_SHRINK deeper before it meets the GPU's, and a ray that the CPU
// test accepts before t + FAN_PAST passes through the face's slab before that
// too. Float rounding (vertices, eye,
// direction and hit distance: under 0.01u at |coord| <= 16384 over the
// world's diagonal) stays well inside both margins. The margins cannot help a
// ray that starts inside a face's slab: it meets only the slab's far side,
// which may lie past the occluder when the ray runs nearly along the face
// toward an occluder standing in the slab (a corner). The host marks every
// face whose slab may hold a fan eye (FanEyeInSlab) instead.
// FAN_GPU_SHRINK: bw_vis.h
static const double FAN_GPU_PAD = 1.0 / 32.0;
// A face's crossing region is first cut from a square this far around the
// plane's centre (the point of the plane nearest the origin), past any point a
// fan ray reaches from an eye in the +-16384 world. A region with a corner
// still past FAN_UNBOUNDED from the origin was never cut back there: it is
// unbounded (a zero-area face), and no face of the map reaches that far.
static const double FAN_WORLD = 262144.0;
static const double FAN_UNBOUNDED = 131072.0;
// A point of a face's slab is within sqrt(3) * FAN_GPU_PAD of the region the
// CPU's test accepts: of its plane, and of each edge half-plane moved out by
// 1e-3. Twice the pad covers that, and 1/64u covers the float rounding of the
// slab's vertices and of the eye (under 0.01u).
static const double FAN_EYE_SLAB = 2.0 * FAN_GPU_PAD + 1.0 / 64.0;
// a one-sided face is marked while n . dir < this (the CPU: n . dir <= -1e-12)
static const float FAN_GPU_FACING = 1e-5f;
// rays per launch: short kernels, well under the display driver's watchdog
static const size_t FAN_GPU_LAUNCH_RAYS = (size_t)1 << 26;

// A convex as float vertices and fan-triangulated faces, appended to a mesh.
static void AppendConvex( const ConvexShape &cs, std::vector<float> &mv, std::vector<unsigned int> &mt )
{
	unsigned int base = (unsigned int)( mv.size() / 3 );
	for ( size_t k = 0; k < cs.verts.size(); k++ )
	{
		mv.push_back( (float)cs.verts[k].x );
		mv.push_back( (float)cs.verts[k].y );
		mv.push_back( (float)cs.verts[k].z );
	}
	for ( size_t q = 0; q < cs.faces.size(); q++ )
	{
		for ( size_t k = 1; k + 1 < cs.faces[q].size(); k++ )
		{
			mt.push_back( base + cs.faces[q][0] );
			mt.push_back( base + cs.faces[q][k] );
			mt.push_back( base + cs.faces[q][k + 1] );
		}
	}
}

// What the GPU canary needs of the occluder mesh: its bounds, and the middle and
// normal of its largest face.
struct VisCanary
{
	dvec3 mins, maxs;
	dvec3 centre, normal;
	double area;

	VisCanary() : mins( 1e300, 1e300, 1e300 ), maxs( -1e300, -1e300, -1e300 ), area( 0 ) {}

	void Add( const ConvexShape &cs )
	{
		mins = DMin( mins, cs.mins );
		maxs = DMax( maxs, cs.maxs );
		for ( size_t f = 0; f < cs.faces.size() && f < cs.faceNormals.size(); f++ )
		{
			const std::vector<int> &face = cs.faces[f];
			if ( face.size() < 3 )
				continue;
			dvec3 sum( 0, 0, 0 ), cross( 0, 0, 0 );
			for ( size_t k = 0; k < face.size(); k++ )
				sum += cs.verts[face[k]];
			for ( size_t k = 1; k + 1 < face.size(); k++ )
				cross += DCross( cs.verts[face[k]] - cs.verts[face[0]], cs.verts[face[k + 1]] - cs.verts[face[0]] );
			double a = 0.5 * DLength( cross );
			if ( a > area )
			{
				area = a;
				centre = sum * ( 1.0 / face.size() );	// strictly inside a convex polygon
				normal = cs.faceNormals[f];
			}
		}
	}
};

// The occluders as a triangle mesh, each convex rebuilt from its planes moved
// in by 'shrink'. 'canary', when given, collects every convex of the mesh.
static void OccluderMesh( double shrink, std::vector<float> &mv, std::vector<unsigned int> &mt, VisCanary *canary = NULL )
{
	ConvexShape cs;
	std::vector<DPlane> planes;
	for ( size_t o = 0; o + 1 < s_OccOfs.size(); o++ )
	{
		planes.assign( s_OccPlanes.begin() + s_OccOfs[o], s_OccPlanes.begin() + s_OccOfs[o + 1] );
		for ( size_t k = 0; k < planes.size(); k++ )
			planes[k].d -= shrink;
		if ( !ConvexFromPlanes( planes.data(), (int)planes.size(), cs ) )
			continue;	// a sliver thinner than the shrink: gone, which only shows more
		if ( canary )
			canary->Add( cs );
		AppendConvex( cs, mv, mt );
	}
}

// The GPU fan's one-way occluders (#77; BwFanOneWay): each hull shrunk by FAN_GPU_SHRINK past
// the CPU's, so a ray that stops at it stops no earlier than NearestOccluder stops it, with the
// occluder of each triangle and the occluder's real planes and drawn flags, from which
// bw_fan.cu __anyhit__dir decides as NearestOccluder does, letting a ray run on wherever float
// rounding (FAN_DIR_SLOP) could change the answer: the safe side (a face only the GPU marks).
static const float FAN_DIR_SLOP = 1.0f / 32.0f;
static void FanOneWayMesh( BwFanOneWay &out )
{
	ConvexShape cs;
	std::vector<DPlane> planes;
	out.ofs.push_back( 0 );
	for ( size_t o = 0; o + 1 < s_DirOfs.size(); o++ )
	{
		planes.assign( s_DirPlanes.begin() + s_DirOfs[o], s_DirPlanes.begin() + s_DirOfs[o + 1] );
		for ( size_t k = 0; k < planes.size(); k++ )
		{
			out.planes.push_back( (float)planes[k].n.x );
			out.planes.push_back( (float)planes[k].n.y );
			out.planes.push_back( (float)planes[k].n.z );
			out.planes.push_back( (float)( planes[k].d + OCC_SHRINK ) );
			out.drawn.push_back( s_DirFanDrawn[s_DirOfs[o] + k] );
			planes[k].d -= FAN_GPU_SHRINK;
		}
		out.ofs.push_back( (unsigned int)( out.drawn.size() ) );
		if ( !ConvexFromPlanes( planes.data(), (int)planes.size(), cs ) )
			continue;	// a sliver thinner than the shrink: gone, which only shows more
		unsigned int base = (unsigned int)( out.verts.size() / 3 );
		for ( size_t k = 0; k < cs.verts.size(); k++ )
		{
			out.verts.push_back( (float)cs.verts[k].x );
			out.verts.push_back( (float)cs.verts[k].y );
			out.verts.push_back( (float)cs.verts[k].z );
		}
		for ( size_t q = 0; q < cs.faces.size(); q++ )
		{
			const std::vector<int> &f = cs.faces[q];
			for ( size_t k = 1; k + 1 < f.size(); k++ )
			{
				out.tris.push_back( base + f[0] );
				out.tris.push_back( base + f[k] );
				out.tris.push_back( base + f[k + 1] );
				out.prim.push_back( (unsigned int)o );
			}
		}
	}
}

//-----------------------------------------------------------------------------
// #141: the candidate sweep's one-way occluder filter (bw_sweepdir.h)
//
// The sweep kernel drops a clear pair that BwSweepDirSure finds surely blocked by a one-way
// occluder whose hull it meets, entering through a side flagged sure here. BwSweepDirSure itself
// pins down the crossing and the entry (DirSegmentBlocks' crossing test and DirEntry); what is
// left of DirSegmentBlocks depends only on the brushes and leaves around the side, and holds for
// every pair BwSweepDirSure accepts through it when SweepDirSideSure says so:
//
// - Its entry point y lies on the side, at least BW_SWEEPDIR_INSET inside every other plane of
//   the occluder; the segment meets the side at a cosine c of at least BW_SWEEPDIR_MIN_COS and
//   the eye is at least BW_SWEEPDIR_MIN_DIST back along it.
// - The occluder's own brush in the s_Brush table (the same BuildBrushShape planes, unshrunk)
//   has only planes of the occluder, one of them the side, drawn. The line then enters that brush
//   at y (the run's start is the entry), the side ties there and is drawn, and no other plane of
//   the brush is crossed within OCC_SHRINK before y (they lie BW_SWEEPDIR_INSET behind it): the
//   probe lies OCC_SHRINK / c (at most 0.5u) back along the segment, at height OCC_SHRINK over
//   the side.
// - No other opaque brush comes within 1/64u of an entry point (the run cannot start earlier,
//   no other brush's side ties with the entry), and at most 60 meet the first run window (1u
//   back; DirSegmentBlocks gives up at 64). The eye lies past that window, so it neither ends
//   the run (viewer in solid) nor widens it.
// - The probe region (height 1/64 .. 1/16 over the side, 0.5u + 1/64 around the entry points)
//   meets no brush within PointInAnyBrush's 1e-3u, and every leaf it reaches has a cluster.
//
// Each region is a convex (SweepDirRegion) with every margin above it, and a brush is tested
// against it with its planes moved out by SWEEPDIR_GROW: a brush that truly meets the region then
// meets it in a solid piece that ConvexFromPlanes builds. Any test that cannot be decided leaves
// the side not sure: the kernel then lists the pair and the CPU re-tests it, as before.
//
// #176: a side that is not sure as a whole is cut into cells in its own plane, and the same
// region tests run per cell with the cell's four planes moved out by each region's own margin, so
// the argument above holds for every entry point inside a sure cell (bw_sweepdir.h has the proof
// and the cell layout; BwSweepDirInSureCell is the test).
//-----------------------------------------------------------------------------
// past PointInAnyBrush's 1e-3u, a solid margin for ConvexFromPlanes
static const double SWEEPDIR_GROW = 1e-3 + 1.0 / 128.0;
// DirSegmentBlocks gives up past DIR_RUN_MAX_SPANS brushes in a run window; a side whose first
// window may hold more than this is not sure
static const int SWEEPDIR_MAX_SPANS = DIR_RUN_MAX_SPANS - 4;
// #176: a side's cells are not cut along an axis they span this little of (units)...
static const double SWEEPDIR_CELL_MIN = 1.0;
// ... and a side gets at most this many cell tests; the cells left untested stay not sure
static const int SWEEPDIR_CELL_TESTS = 1024;

// A cell of a side (#176): its bounds along the side's unit vectors U and V, u0 u1 v0 v1. 'exact':
// its planes not moved out (SweepDirCellTest's look at what a smaller cell could pass).
struct SweepDirCell
{
	const dvec3 *U, *V;
	const double *b;
	bool exact;
};

// The convex around side k of one-way occluder o: height lo .. hi over the side's real plane
// (outward), and every other real plane of o moved in by 'in' (out when negative). With a cell, also
// its four side planes (U . x <= u1, -U . x <= -u0, the same for V), moved out by the region's margin
// over the entry points, the BW_SWEEPDIR_INSET - 'in' the other planes have (bw_sweepdir.h: per cell).
static void SweepDirRegion( int o, int k, double lo, double hi, double in, std::vector<DPlane> &out, const SweepDirCell *cell = NULL )
{
	out.clear();
	const DPlane &pk = s_DirPlanes[k];
	const double dk = pk.d + OCC_SHRINK;
	DPlane p;
	p.n = pk.n;
	p.d = dk + hi;
	out.push_back( p );
	p.n = -pk.n;
	p.d = -( dk + lo );
	out.push_back( p );
	for ( int j = s_DirOfs[o]; j < s_DirOfs[o + 1]; j++ )
	{
		if ( j == k )
			continue;
		p = s_DirPlanes[j];
		p.d += OCC_SHRINK - in;
		out.push_back( p );
	}
	if ( cell )
	{
		const double m = cell->exact ? 0.0 : BW_SWEEPDIR_INSET - in;
		p.n = *cell->U;
		p.d = cell->b[1] + m;
		out.push_back( p );
		p.n = -*cell->U;
		p.d = -cell->b[0] + m;
		out.push_back( p );
		p.n = *cell->V;
		p.d = cell->b[3] + m;
		out.push_back( p );
		p.n = -*cell->V;
		p.d = -cell->b[2] + m;
		out.push_back( p );
	}
}

// Does brush b of the s_Brush table, its planes moved out by SWEEPDIR_GROW, meet the convex 'region'?
static bool SweepDirBrushMeets( int b, const std::vector<DPlane> &region, std::vector<DPlane> &tmp, ConvexShape &cs )
{
	tmp = region;
	for ( int j = s_BrushOfs[b]; j < s_BrushOfs[b + 1]; j++ )
	{
		DPlane p = s_BrushPlanes[j];
		p.d += SWEEPDIR_GROW;
		tmp.push_back( p );
	}
	return ConvexFromPlanes( tmp.data(), (int)tmp.size(), cs );
}

// How many brushes of the s_Brush table (only the opaque ones with runOnly, never 'skip') meet the
// convex 'region' (box 'box'), counted up to 'most'.
static int SweepDirBrushCount( const std::vector<DPlane> &region, const ConvexShape &box, bool runOnly, int skip, int most )
{
	std::vector<DPlane> tmp;
	ConvexShape cs;
	const double g = SWEEPDIR_GROW + 1e-3;
	int count = 0;
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp && count < most )
	{
		const BvhNode &nd = s_BrushBvh.nodes[stack[--sp]];
		if ( box.mins.x > nd.maxs.x + g || box.mins.y > nd.maxs.y + g || box.mins.z > nd.maxs.z + g ||
			 box.maxs.x < nd.mins.x - g || box.maxs.y < nd.mins.y - g || box.maxs.z < nd.mins.z - g )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp >= 126 )
				return most;	// cannot tell: as many as can be
			stack[sp++] = nd.left;
			stack[sp++] = nd.right;
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count && count < most; i++ )
		{
			const int b = s_BrushBvh.items[i];
			if ( b == skip || ( runOnly && !s_BrushRun[b] ) )
				continue;
			if ( SweepDirBrushMeets( b, region, tmp, cs ) )
				count++;
		}
	}
	return count;
}

// Has every leaf of the world tree under 'node' that the convex 'cs' (its planes in 'planes')
// reaches a cluster? A node plane the convex is not clear of by 1e-3u (PointLeaf: front at
// d >= 0) sends both halves on, each cut by that plane moved 1e-3u past it; a half that will not
// build goes on whole (the safe side).
static bool SweepDirLeavesClustered( int node, std::vector<DPlane> &planes, const ConvexShape &cs )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		const dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		double lo = 1e300, hi = -1e300;
		for ( size_t v = 0; v < cs.verts.size(); v++ )
		{
			const double d = DDot( n, cs.verts[v] ) - pl.dist;
			lo = MIN( lo, d );
			hi = MAX( hi, d );
		}
		if ( lo >= 1e-3 )
		{
			node = dn.children[0];
			continue;
		}
		if ( hi <= -1e-3 )
		{
			node = dn.children[1];
			continue;
		}
		for ( int side = 0; side < 2; side++ )
		{
			DPlane cut;
			cut.n = side == 0 ? -n : n;			// front: n . x >= dist - 1e-3; back: n . x <= dist + 1e-3
			cut.d = ( side == 0 ? -pl.dist : pl.dist ) + 1e-3;
			planes.push_back( cut );
			ConvexShape half;
			const bool built = ConvexFromPlanes( planes.data(), (int)planes.size(), half );
			const bool ok = SweepDirLeavesClustered( dn.children[side], planes, built ? half : cs );
			planes.pop_back();
			if ( !ok )
				return false;
		}
		return true;
	}
	return dleafs[-1 - node].cluster >= 0;
}

// Has no leaf of the world tree under 'node' that the convex 'cs' reaches a cluster (#176: then no
// part of a cell's probe region can do better)? The same walk as SweepDirLeavesClustered.
static bool SweepDirLeavesUnclustered( int node, std::vector<DPlane> &planes, const ConvexShape &cs )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		const dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		double lo = 1e300, hi = -1e300;
		for ( size_t v = 0; v < cs.verts.size(); v++ )
		{
			const double d = DDot( n, cs.verts[v] ) - pl.dist;
			lo = MIN( lo, d );
			hi = MAX( hi, d );
		}
		if ( lo >= 1e-3 )
		{
			node = dn.children[0];
			continue;
		}
		if ( hi <= -1e-3 )
		{
			node = dn.children[1];
			continue;
		}
		for ( int side = 0; side < 2; side++ )
		{
			DPlane cut;
			cut.n = side == 0 ? -n : n;
			cut.d = ( side == 0 ? -pl.dist : pl.dist ) + 1e-3;
			planes.push_back( cut );
			ConvexShape half;
			const bool built = ConvexFromPlanes( planes.data(), (int)planes.size(), half );
			const bool none = SweepDirLeavesUnclustered( dn.children[side], planes, built ? half : cs );
			planes.pop_back();
			if ( !none )
				return false;
		}
		return true;
	}
	return dleafs[-1 - node].cluster < 0;
}

// Does side k of one-way occluder o (o's brush: bi in the s_Brush table) have what every entry
// through it needs from o's own brush: drawn, and that brush made of o's planes only (see above)?
static bool SweepDirSideDrawn( int o, int k, int bi )
{
	if ( !s_DirDrawn[k] || bi < 0 )
		return false;
	bool side = false;
	for ( int j = s_BrushOfs[bi]; j < s_BrushOfs[bi + 1]; j++ )
	{
		int m = -1;
		// the same BuildBrushShape planes; their normals come from float plane normals and are not of
		// unit length (n . n is about 1 - 1e-8 off the axes), so they are compared by component
		for ( int q = s_DirOfs[o]; q < s_DirOfs[o + 1] && m < 0; q++ )
		{
			const dvec3 dn = s_BrushPlanes[j].n - s_DirPlanes[q].n;
			if ( fabs( dn.x ) < 1e-12 && fabs( dn.y ) < 1e-12 && fabs( dn.z ) < 1e-12 &&
				 fabs( s_BrushPlanes[j].d - ( s_DirPlanes[q].d + OCC_SHRINK ) ) < 1e-9 )
				m = q;
		}
		if ( m < 0 )
			return false;
		if ( m == k )
		{
			if ( !s_BrushDrawn[j] )
				return false;
			side = true;
		}
	}
	return side;
}

// Does one brush of the s_Brush table (only the opaque ones with runOnly, never 'skip') hold every
// vertex of the convex 'cs' (within 1e-6u)? Then every nonempty part of cs meets that brush.
static bool SweepDirBrushHolds( const ConvexShape &cs, bool runOnly, int skip )
{
	if ( cs.verts.empty() )
		return false;
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_BrushBvh.nodes[stack[--sp]];
		if ( cs.mins.x < nd.mins.x || cs.mins.y < nd.mins.y || cs.mins.z < nd.mins.z || cs.maxs.x > nd.maxs.x ||
			 cs.maxs.y > nd.maxs.y || cs.maxs.z > nd.maxs.z )
			continue;	// a brush holding cs holds its box, and its node's box does
		if ( nd.left >= 0 )
		{
			if ( sp >= 126 )
				return false;	// cannot tell: no
			stack[sp++] = nd.left;
			stack[sp++] = nd.right;
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			const int b = s_BrushBvh.items[i];
			if ( b == skip || ( runOnly && !s_BrushRun[b] ) )
				continue;
			bool all = true;
			for ( int j = s_BrushOfs[b]; j < s_BrushOfs[b + 1] && all; j++ )
			{
				for ( size_t v = 0; v < cs.verts.size() && all; v++ )
					all = DDot( s_BrushPlanes[j].n, cs.verts[v] ) <= s_BrushPlanes[j].d + 1e-6;
			}
			if ( all )
				return true;
		}
	}
	return false;
}

enum
{
	SWEEPDIR_CELL_EMPTY,	// no entry point lies in the cell
	SWEEPDIR_CELL_FAILS,	// a region test fails (or cannot be decided)
	SWEEPDIR_CELL_DEAD,		// ... and so it does for every smaller cell in it: not worth cutting
	SWEEPDIR_CELL_SURE
};

// The region tests of side k of one-way occluder o (o's brush: bi) for the entry points in 'cell';
// see above, and bw_sweepdir.h for the cell's margins. The tests are numbered 1 (covered) to 4
// (leaves); those before 'from' are taken as passed: the caller's parent cell passed them, and each
// of this cell's regions lies inside the parent's (the same margins around a smaller cell), so the
// parent's verdict on its region holds for this one's. *pAt: the test that failed.
// A cell the covered, the probe or the leaf test fails because one brush holds (or only leaves
// without a cluster hold) the whole of what that test's region would be with the cell's planes not
// moved out is SWEEPDIR_CELL_DEAD: a smaller cell with entry points has that region nonempty and
// inside this one, so its own (larger) region fails there too. That only saves cutting; it never
// makes a cell sure.
static int SweepDirCellTest( int o, int k, int bi, const SweepDirCell *cell, int from, int *pAt )
{
	std::vector<DPlane> region;
	ConvexShape box, entry;
	const SweepDirCell exact = { cell->U, cell->V, cell->b, true };
	// the entry points: no pair can enter where this region is empty (the cell's planes are not
	// moved out here: their margin is BW_SWEEPDIR_INSET - BW_SWEEPDIR_INSET)
	SweepDirRegion( o, k, -1.0 / 64.0, 1.0 / 64.0, BW_SWEEPDIR_INSET, region, cell );
	if ( !ConvexFromPlanes( region.data(), (int)region.size(), entry ) )
		return SWEEPDIR_CELL_EMPTY;
	// 1: no other opaque brush within 1/64u of them
	*pAt = 1;
	if ( from <= 1 )
	{
		SweepDirRegion( o, k, -1.0 / 64.0, 1.0 / 64.0, BW_SWEEPDIR_INSET - 1.0 / 64.0, region, cell );
		if ( !ConvexFromPlanes( region.data(), (int)region.size(), box ) || SweepDirBrushCount( region, box, true, bi, 1 ) )
			return SweepDirBrushHolds( entry, true, bi ) ? SWEEPDIR_CELL_DEAD : SWEEPDIR_CELL_FAILS;
	}
	// 2: the first run window
	*pAt = 2;
	if ( from <= 2 )
	{
		SweepDirRegion( o, k, -1.0 / 64.0, 1.0 + 1.0 / 64.0, BW_SWEEPDIR_INSET - 1.0 - 1.0 / 64.0, region, cell );
		if ( !ConvexFromPlanes( region.data(), (int)region.size(), box ) ||
			 SweepDirBrushCount( region, box, true, -1, SWEEPDIR_MAX_SPANS + 1 ) > SWEEPDIR_MAX_SPANS )
			return SWEEPDIR_CELL_FAILS;
	}
	// 3: the probes in no brush
	*pAt = 3;
	SweepDirRegion( o, k, 1.0 / 64.0, 1.0 / 16.0, BW_SWEEPDIR_INSET - 0.5 - 1.0 / 64.0, region, cell );
	if ( !ConvexFromPlanes( region.data(), (int)region.size(), box ) )
		return SWEEPDIR_CELL_FAILS;
	std::vector<DPlane> inner;
	ConvexShape innerBox;
	SweepDirRegion( o, k, 1.0 / 64.0, 1.0 / 16.0, BW_SWEEPDIR_INSET - 0.5 - 1.0 / 64.0, inner, &exact );
	if ( from <= 3 && SweepDirBrushCount( region, box, false, -1, 1 ) )
		return ConvexFromPlanes( inner.data(), (int)inner.size(), innerBox ) && SweepDirBrushHolds( innerBox, false, -1 )
				   ? SWEEPDIR_CELL_DEAD : SWEEPDIR_CELL_FAILS;
	// 4: every leaf they reach has a cluster
	*pAt = 4;
	if ( SweepDirLeavesClustered( dmodels[0].headnode, region, box ) )
		return SWEEPDIR_CELL_SURE;
	return ConvexFromPlanes( inner.data(), (int)inner.size(), innerBox ) && SweepDirLeavesUnclustered( dmodels[0].headnode, inner, innerBox )
			   ? SWEEPDIR_CELL_DEAD : SWEEPDIR_CELL_FAILS;
}

// What side k of one-way occluder o (o's brush: bi in the s_Brush table) is (see above):
// BW_SWEEPDIR_SURE_SIDE when the region tests pass for all of its entry points, else
// BW_SWEEPDIR_SURE_CELLS when they pass for some cells of it (#176; 'tree' gets its cell tree in
// bw_sweepdir.h's layout), else 0. *pTests: the cell tests run; *pCut: true when the
// SWEEPDIR_CELL_TESTS budget left cells untested.
// s_DirCutCells: off on a run without the sweep kernel (SweepDirSetup), where only the whole-side
// proof is worth its cost: the host fast path then has the sides sure as a whole, as before #176.
static bool s_DirCutCells = true;
static int SweepDirSideSure( int o, int k, int bi, std::vector<double> &tree, int *pTests, bool *pCut )
{
	tree.clear();
	*pTests = 0;
	*pCut = false;
	if ( !SweepDirSideDrawn( o, k, bi ) )
		return 0;
	// the side's basis: unit vectors in its plane, from the axis least along its normal
	dvec3 n = s_DirPlanes[k].n;
	DNormalize( n );
	const dvec3 ax = fabs( n.x ) <= fabs( n.y ) && fabs( n.x ) <= fabs( n.z ) ? dvec3( 1, 0, 0 )
				   : fabs( n.y ) <= fabs( n.z ) ? dvec3( 0, 1, 0 ) : dvec3( 0, 0, 1 );
	dvec3 U = DCross( n, ax );
	DNormalize( U );
	dvec3 V = DCross( n, U );
	DNormalize( V );
	// the root: the bounds of the entry points' region (every entry point lies in it), with room
	// for BW_SWEEPDIR_EPS
	std::vector<DPlane> region;
	ConvexShape box;
	SweepDirRegion( o, k, -1.0 / 64.0, 1.0 / 64.0, BW_SWEEPDIR_INSET, region );
	if ( !ConvexFromPlanes( region.data(), (int)region.size(), box ) || box.verts.empty() )
		return 0;	// no pair can enter it, so it is not flagged
	struct Node
	{
		double b[4];
		int kids, first;
		bool sure;
		int from;	// the first region test it runs (SweepDirCellTest): the one its parent failed
	};
	std::vector<Node> nodes( 1 );
	Node &root = nodes[0];
	root.b[0] = root.b[2] = 1e300;
	root.b[1] = root.b[3] = -1e300;
	for ( size_t v = 0; v < box.verts.size(); v++ )
	{
		const double a = DDot( U, box.verts[v] ), c = DDot( V, box.verts[v] );
		root.b[0] = MIN( root.b[0], a - 1e-3 );
		root.b[1] = MAX( root.b[1], a + 1e-3 );
		root.b[2] = MIN( root.b[2], c - 1e-3 );
		root.b[3] = MAX( root.b[3], c + 1e-3 );
	}
	root.kids = 0;
	root.first = 0;
	root.sure = false;
	root.from = 1;
	// breadth first, so the budget goes to the large cells; children follow their parent
	bool anySure = false;
	for ( size_t i = 0; i < nodes.size(); i++ )
	{
		if ( *pTests >= SWEEPDIR_CELL_TESTS )
		{
			*pCut = true;
			break;	// this cell and those after it: leaves, not sure
		}
		double b[4];
		memcpy( b, nodes[i].b, sizeof( b ) );
		const SweepDirCell cell = { &U, &V, b, false };
		++*pTests;
		int at = 1;
		const int r = SweepDirCellTest( o, k, bi, &cell, nodes[i].from, &at );
		if ( r == SWEEPDIR_CELL_SURE )
		{
			if ( i == 0 )
				return BW_SWEEPDIR_SURE_SIDE;	// the whole side: no tree
			nodes[i].sure = anySure = true;
			continue;
		}
		if ( r == SWEEPDIR_CELL_EMPTY || r == SWEEPDIR_CELL_DEAD || !s_DirCutCells )
			continue;
		// cut it in two along each axis it spans more than SWEEPDIR_CELL_MIN of
		const bool cu = b[1] - b[0] > SWEEPDIR_CELL_MIN, cv = b[3] - b[2] > SWEEPDIR_CELL_MIN;
		if ( !cu && !cv )
			continue;
		const double mu = 0.5 * ( b[0] + b[1] ), mv = 0.5 * ( b[2] + b[3] );
		const int first = (int)nodes.size();
		for ( int q = 0; q < ( cu ? 2 : 1 ); q++ )
		{
			for ( int r2 = 0; r2 < ( cv ? 2 : 1 ); r2++ )
			{
				Node c;
				c.b[0] = cu ? ( q ? mu : b[0] ) : b[0];
				c.b[1] = cu ? ( q ? b[1] : mu ) : b[1];
				c.b[2] = cv ? ( r2 ? mv : b[2] ) : b[2];
				c.b[3] = cv ? ( r2 ? b[3] : mv ) : b[3];
				c.kids = 0;
				c.first = 0;
				c.sure = false;
				c.from = at;
				nodes.push_back( c );
			}
		}
		nodes[i].kids = (int)nodes.size() - first;
		nodes[i].first = first;
	}
	if ( !anySure )
		return 0;
	// the tree without the parts that hold no sure cell (children come after their parent, so one
	// pass back up marks them), written breadth first: a node's children next to one another
	std::vector<unsigned char> holds( nodes.size(), 0 );
	for ( size_t i = nodes.size(); i-- > 0; )
	{
		holds[i] = nodes[i].sure;
		for ( int q = 0; q < nodes[i].kids && !holds[i]; q++ )
			holds[i] = holds[nodes[i].first + q];
	}
	tree.push_back( U.x );
	tree.push_back( U.y );
	tree.push_back( U.z );
	tree.push_back( V.x );
	tree.push_back( V.y );
	tree.push_back( V.z );
	std::vector<int> order( 1, 0 );
	for ( size_t w = 0; w < order.size(); w++ )
	{
		const Node &nd = nodes[order[w]];
		for ( int q = 0; q < 4; q++ )
			tree.push_back( nd.b[q] );
		if ( nd.kids && holds[order[w]] )
		{
			tree.push_back( (double)nd.kids );
			tree.push_back( (double)order.size() );
			for ( int q = 0; q < nd.kids; q++ )
				order.push_back( nd.first + q );
		}
		else
		{
			tree.push_back( 0.0 );
			tree.push_back( nd.kids == 0 && nd.sure ? 1.0 : 0.0 );
		}
	}
	return BW_SWEEPDIR_SURE_CELLS;
}

// The filter's tally (SweepDirSureSides), for the setup message.
struct SweepDirTally
{
	int drawn = 0, sides = 0, cellSides = 0, cells = 0, nodes = 0, cut = 0;
	long long tests = 0;
};

// Works out the sure sides of every one-way occluder and the tables bw_sweepdir.h reads on the host
// (s_DirPacked, s_DirSure, s_DirCellOfs, s_DirCells, s_DirAnySure).
static void SweepDirSureSides( SweepDirTally *pTally = NULL )
{
	std::vector<int> table( MAX( numbrushes, 0 ), -1 );
	for ( size_t i = 0; i < s_BrushSrc.size(); i++ )
	{
		if ( s_BrushSrc[i] >= 0 && s_BrushSrc[i] < numbrushes )
			table[s_BrushSrc[i]] = (int)i;
	}
	const int numDir = (int)s_DirOfs.size() - 1;
	const size_t np = s_DirPlanes.size();
	s_DirSure.assign( np, 0 );
	std::vector< std::vector<double> > trees( np );
	std::vector<int> tests( np, 0 );
	std::vector<unsigned char> cut( np, 0 );
	std::atomic<int> next( 0 );
	auto work = [&]() {
		for ( int o; ( o = next.fetch_add( 1 ) ) < numDir; )
		{
			const int b = s_DirSrc[o];
			const int bi = ( b >= 0 && b < numbrushes ) ? table[b] : -1;
			for ( int k = s_DirOfs[o]; k < s_DirOfs[o + 1]; k++ )
			{
				bool c;
				s_DirSure[k] = (unsigned char)SweepDirSideSure( o, k, bi, trees[k], &tests[k], &c );
				cut[k] = c;
			}
		}
	};
	std::vector<std::thread> pool;
	const int helpers = MIN( numthreads, (int)std::thread::hardware_concurrency() ) - 1;
	try
	{
		for ( int h = 0; h < helpers; h++ )
			pool.emplace_back( work );
	}
	catch ( ... )
	{
	}
	work();
	for ( size_t h = 0; h < pool.size(); h++ )
		pool[h].join();
	// the tables, in plane order
	SweepDirTally tally;
	s_DirPacked.resize( 4 * np );
	s_DirCellOfs.assign( np, 0 );
	s_DirCells.clear();
	for ( size_t k = 0; k < np; k++ )
	{
		s_DirPacked[4 * k] = s_DirPlanes[k].n.x;
		s_DirPacked[4 * k + 1] = s_DirPlanes[k].n.y;
		s_DirPacked[4 * k + 2] = s_DirPlanes[k].n.z;
		s_DirPacked[4 * k + 3] = s_DirPlanes[k].d;
		tally.drawn += s_DirDrawn[k] != 0;
		tally.tests += tests[k];
		tally.cut += cut[k];
		if ( s_DirSure[k] == BW_SWEEPDIR_SURE_SIDE )
			tally.sides++;
		if ( s_DirSure[k] != BW_SWEEPDIR_SURE_CELLS )
			continue;
		s_DirCellOfs[k] = (unsigned int)s_DirCells.size();
		s_DirCells.insert( s_DirCells.end(), trees[k].begin(), trees[k].end() );
		tally.cellSides++;
		for ( size_t q = 6; q + BW_SWEEPDIR_CELL_DOUBLES <= trees[k].size(); q += BW_SWEEPDIR_CELL_DOUBLES )
		{
			tally.nodes++;
			tally.cells += trees[k][q + 4] == 0.0 && trees[k][q + 5] > 0.5;
		}
	}
	s_DirAnySure.assign( MAX( numDir, 0 ), 0 );
	for ( int o = 0; o < numDir; o++ )
	{
		for ( int k = s_DirOfs[o]; k < s_DirOfs[o + 1]; k++ )
			s_DirAnySure[o] |= s_DirSure[k] != 0;
	}
	if ( pTally )
		*pTally = tally;
}

// The filter's data in the layout the kernel reads (BwSweepOneWay), from the host tables;
// returns the occluders on the device (those with a sure side or cell).
static int SweepDirPack( BwSweepOneWay &dir )
{
	ConvexShape cs;
	std::vector<DPlane> planes;
	const int numDir = (int)s_DirOfs.size() - 1;
	int hulls = 0;
	dir.planes = s_DirPacked;
	dir.sure = s_DirSure;
	dir.cellOfs = s_DirCellOfs;
	dir.cells = s_DirCells;
	dir.ofs.assign( s_DirOfs.begin(), s_DirOfs.end() );
	for ( int o = 0; o < numDir; o++ )
	{
		if ( !s_DirAnySure[o] )
			continue;
		planes.assign( s_DirPlanes.begin() + s_DirOfs[o], s_DirPlanes.begin() + s_DirOfs[o + 1] );
		for ( size_t k = 0; k < planes.size(); k++ )
			planes[k].d += OCC_SHRINK;	// the real hull: a pair the filter can drop runs well inside it
		if ( !ConvexFromPlanes( planes.data(), (int)planes.size(), cs ) )
			continue;
		hulls++;
		const size_t first = dir.tris.size();
		AppendConvex( cs, dir.verts, dir.tris );
		for ( size_t q = first; q < dir.tris.size(); q += 3 )
			dir.prim.push_back( (unsigned int)o );
	}
	return hulls;
}

// Works out the sure sides and, with the sweep kernel, the sure cells (the host tables, which
// DirBlocked's fast path reads on every path) and, for the sweep kernel ('upload'), uploads the filter (BwOptix_SweepOneWay): every
// occluder with a sure side or cell, its real hull a mesh on the device. Without it the kernel lists
// every clear pair, as before.
static void SweepDirSetup( bool upload )
{
	if ( BW_SWEEPDIR_SHRINK != OCC_SHRINK )
		Error( "bspwalk: bw_sweepdir.h BW_SWEEPDIR_SHRINK differs from OCC_SHRINK\n" );
	const double t0 = Plat_FloatTime();
	SweepDirTally tally;
	s_DirCutCells = upload;
	SweepDirSureSides( &tally );
	s_DirCutCells = true;
	int hulls = 0;
	bool up = false;
	if ( upload )
	{
		BwSweepOneWay dir;
		hulls = SweepDirPack( dir );
		std::lock_guard<std::mutex> lock( s_GpuMutex );
		up = hulls > 0 && BwOptix_SweepOneWay( dir );
	}
	Msg( "vis: candidate sweep one-way filter (#141, #176): %d of %d drawn one-way occluder sides sure, %d more sure in part "
		 "(%d sure cells, %d tree nodes, %lld cell tests, %d sides cut short at %d tests), %d occluders on the device%s (%.2f s)\n",
		 tally.sides, tally.drawn, tally.cellSides, tally.cells, tally.nodes, tally.tests, tally.cut, SWEEPDIR_CELL_TESTS,
		 up ? hulls : 0, ( hulls > 0 && upload && !up ) ? " (the upload failed: no filter)" : upload ? "" : " (no sweep kernel: sides not cut into cells)",
		 Plat_FloatTime() - t0 );
}

// The filter's host tables (SweepDirSureSides), released: DirBlocked's fast path is off.
static void SweepDirTablesRelease()
{
	std::vector<double>().swap( s_DirPacked );
	std::vector<unsigned char>().swap( s_DirSure );
	std::vector<unsigned int>().swap( s_DirCellOfs );
	std::vector<double>().swap( s_DirCells );
	std::vector<unsigned char>().swap( s_DirAnySure );
}

// The #141 selftest's hooks (bw_vis.h): the tables from the caller's BSP lumps by the production
// builders (AddDirOccluder from BuildBrushShape, as BwVis_OccluderSolids' brush shapes; AddBrushRow;
// SweepDirSureSides; SweepDirPack), and the real rule on them.
static void SweepDirTestRelease()
{
	std::vector<DPlane>().swap( s_DirPlanes );
	std::vector<unsigned char>().swap( s_DirDrawn );
	SweepDirTablesRelease();
	std::vector<int>().swap( s_DirSrc );
	std::vector<double>().swap( s_DirMargin );
	s_DirOfs.assign( 1, 0 );
	s_DirBvh = Bvh();
	std::vector<DPlane>().swap( s_BrushPlanes );
	std::vector<unsigned char>().swap( s_BrushDrawn );
	std::vector<unsigned char>().swap( s_BrushRun );
	std::vector<int>().swap( s_BrushSrc );
	s_BrushOfs.assign( 1, 0 );
	s_BrushBvh = Bvh();
}

bool BwVis_SweepDirTestBegin( const std::vector<int> &brushes, const std::vector<int> &oneWay, BwSweepOneWay &dir )
{
	SweepDirTestRelease();
	dir = BwSweepOneWay();
	std::vector<dvec3> dirMins, dirMaxs, bMins, bMaxs;
	ConvexShape shape;
	for ( size_t i = 0; i < oneWay.size(); i++ )
	{
		if ( !BuildBrushShape( oneWay[i], shape ) )
			return false;
		AddDirOccluder( oneWay[i], shape, dirMins, dirMaxs );
	}
	for ( size_t i = 0; i < brushes.size(); i++ )
	{
		if ( !AddBrushRow( brushes[i], bMins, bMaxs ) )
			return false;
	}
	s_DirBvh.Build( dirMins, dirMaxs );
	s_BrushBvh.Build( bMins, bMaxs );
	SweepDirSureSides();
	SweepDirPack( dir );
	return true;
}

bool BwVis_SweepDirTestBlocks( const dvec3 &v, const dvec3 &p, int o )
{
	return DirSegmentBlocks( v, p, o );
}

bool BwVis_SweepDirTestBlocked( const dvec3 &v, const dvec3 &p, bool fast )
{
	return DirBlocked( v, p, fast );
}

void BwVis_SweepDirTestEnd()
{
	SweepDirTestRelease();
}

// Fan slabs per candidate face (s_SlabFaces[i]): local vertex and index lists,
// or a plate record (BwFanLaunchParams::plates) for a zero-area face, or
// s_SlabMark set when the face is marked without a ray.
static std::vector<int> s_SlabFaces;
static std::vector< std::vector<float> > s_SlabVerts;
static std::vector< std::vector<unsigned int> > s_SlabTris;
static std::vector< std::vector<float> > s_SlabPlate;
static std::vector<unsigned char> s_SlabMark;
// the bounds of each mesh slab's region (before the pad); mins > maxs for none
static std::vector<dvec3> s_SlabMins, s_SlabMaxs;

static void PushBits( std::vector<float> &v, unsigned int u )
{
	float x;
	memcpy( &x, &u, sizeof( x ) );
	v.push_back( x );
}

static void SlabOne( int iThread, int item )
{
	const VisFace &f = s_Faces[s_SlabFaces[item]];
	std::vector<float> &mv = s_SlabVerts[item];
	std::vector<unsigned int> &mt = s_SlabTris[item];
	ConvexShape cs;
	if ( !f.disp )
	{
		// The region the CPU's inside test (InsidePolygon) accepts: the face
		// plane cut by every edge whose outward normal is not degenerate, moved
		// out by its 1e-3u tolerance. The slab is the hull of that polygon's
		// corners moved by +-pad on every axis. A zero-area face (its points on
		// one point or one line: vbsp leaves a few, 161 on fightspace3) passes
		// the test on an unbounded strip or the whole plane. A slab for that
		// spans the map, and its triangles' boxes overlap every ray (161 such
		// slabs took fightspace3's fan from 14 s to 99 s), so it becomes a
		// plate: the plane and the same edge half-planes, which the raygen
		// program tests directly.
		DWinding w;
		DBaseWindingForPlane( f.n, f.d, FAN_WORLD, w );
		std::vector<float> halves;
		int n = (int)f.w.size();
		for ( int i = 0; i < n && w.size() >= 3; i++ )
		{
			dvec3 m = DCross( f.w[( i + 1 ) % n] - f.w[i], f.n );
			double len = DLength( m );
			if ( len < 1e-12 )
				continue;
			m = m * ( 1.0 / len );
			// keep m . x <= m . a + 1e-3
			double c = DDot( m, f.w[i] ) + 1e-3;
			DChopWindingInPlace( w, -m, -c, 0.0 );
			halves.push_back( (float)m.x );
			halves.push_back( (float)m.y );
			halves.push_back( (float)m.z );
			halves.push_back( (float)c );
		}
		if ( w.size() < 3 )
		{
			s_SlabMark[item] = 1;	// nothing to build a slab from: never lose the face
			return;
		}
		bool unbounded = false;
		for ( size_t k = 0; k < w.size() && !unbounded; k++ )
			unbounded = DLength( w[k] ) > FAN_UNBOUNDED;
		if ( unbounded )
		{
			std::vector<float> &pl = s_SlabPlate[item];
			PushBits( pl, (unsigned int)s_SlabFaces[item] );
			PushBits( pl, (unsigned int)( halves.size() / 4 ) );
			pl.push_back( (float)f.n.x );
			pl.push_back( (float)f.n.y );
			pl.push_back( (float)f.n.z );
			pl.push_back( (float)f.d );
			pl.insert( pl.end(), halves.begin(), halves.end() );
			return;
		}
		std::vector<dvec3> pts;
		for ( size_t k = 0; k < w.size(); k++ )
		{
			s_SlabMins[item] = DMin( s_SlabMins[item], w[k] );
			s_SlabMaxs[item] = DMax( s_SlabMaxs[item], w[k] );
			for ( int c = 0; c < 8; c++ )
			{
				pts.push_back( w[k] + dvec3( c & 1 ? FAN_GPU_PAD : -FAN_GPU_PAD, c & 2 ? FAN_GPU_PAD : -FAN_GPU_PAD,
											 c & 4 ? FAN_GPU_PAD : -FAN_GPU_PAD ) );
			}
		}
		if ( ConvexFromPoints( pts.data(), (int)pts.size(), cs ) )
			AppendConvex( cs, mv, mt );
		else
			s_SlabMark[item] = 1;	// nothing to build a slab from: never lose the face
		return;
	}
	// a displacement: each render triangle, whose CPU test (RayHitsTriangle)
	// has a barycentric tolerance of 1e-6 and skips degenerate triangles, as
	// the hull of its corners moved by +-pad on every axis
	const std::vector<dvec3> &tris = *f.tris;
	std::vector<dvec3> pts;
	for ( size_t g = 0; g + 2 < tris.size(); g += 3 )
	{
		pts.clear();
		for ( size_t k = 0; k < 3; k++ )
		{
			s_SlabMins[item] = DMin( s_SlabMins[item], tris[g + k] );
			s_SlabMaxs[item] = DMax( s_SlabMaxs[item], tris[g + k] );
			for ( int c = 0; c < 8; c++ )
			{
				pts.push_back( tris[g + k] + dvec3( c & 1 ? FAN_GPU_PAD : -FAN_GPU_PAD, c & 2 ? FAN_GPU_PAD : -FAN_GPU_PAD,
													  c & 4 ? FAN_GPU_PAD : -FAN_GPU_PAD ) );
			}
		}
		if ( ConvexFromPoints( pts.data(), (int)pts.size(), cs ) )
			AppendConvex( cs, mv, mt );
		else
			s_SlabMark[item] = 1;	// cannot happen for a padded triangle; never lose the face
	}
}

// Is p within m of triangle abc: of its plane and of each edge's half-plane?
// That holds every point of the triangle's slab (its corners moved by +-pad on
// every axis) when m >= sqrt(3) * pad. A degenerate triangle never passes the
// CPU's test; its box decides.
static bool NearTriangle( const dvec3 &p, const dvec3 &a, const dvec3 &b, const dvec3 &c, double m )
{
	dvec3 n = DCross( b - a, c - a );
	double len = DLength( n );
	if ( len < 1e-12 )
	{
		dvec3 lo = DMin( a, DMin( b, c ) ), hi = DMax( a, DMax( b, c ) );
		return p.x >= lo.x - m && p.y >= lo.y - m && p.z >= lo.z - m && p.x <= hi.x + m && p.y <= hi.y + m &&
			   p.z <= hi.z + m;
	}
	n = n * ( 1.0 / len );
	if ( fabs( DDot( n, p - a ) ) > m )
		return false;
	const dvec3 *v[3] = { &a, &b, &c };
	for ( int i = 0; i < 3; i++ )
	{
		const dvec3 &s = *v[i], &e = *v[( i + 1 ) % 3];
		dvec3 out = DCross( e - s, n );	// outward: the triangle winds counter-clockwise about n
		double ol = DLength( out );
		if ( ol > 0 && DDot( out, p - s ) / ol > m )
			return false;
	}
	return true;
}

// FanEyeInSlab: the slab items' BVH (boxes padded by FAN_EYE_SLAB) and the
// faces it marks. Many fan eyes test and mark the same face at once, so the marks
// are relaxed atomics, as s_Visible is.
static Bvh s_SlabBvh;
static std::unique_ptr< std::atomic<unsigned char>[] > s_FanInSlab;

// Marks every face whose slab may hold fan eye s_FanEyes[item] (see the GPU
// meshes' comment), a superset: within FAN_EYE_SLAB of the plane and of every
// edge's half-plane moved out by 1e-3, as the CPU's test (InsidePolygon) does.
static void FanEyeInSlab( int iThread, int item )
{
	if ( s_SlabBvh.nodes.empty() )
		return;
	const FanEye &e = s_FanEyes[item];
	dvec3 p( e.x, e.y, e.z );
	const double m = FAN_EYE_SLAB;
	// #149: bit 1 a player eye's slab mark, bit 2 a cubemap eye's; a face with bit 1 needs no more
	const unsigned char bit = e.source == EYESRC_CUBEMAP ? 2 : 1;
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_SlabBvh.nodes[stack[--sp]];
		if ( p.x < nd.mins.x || p.y < nd.mins.y || p.z < nd.mins.z || p.x > nd.maxs.x || p.y > nd.maxs.y || p.z > nd.maxs.z )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int fi = s_SlabFaces[s_SlabBvh.items[i]];
			const unsigned char had = s_FanInSlab[fi].load( std::memory_order_relaxed );
			if ( ( had & 1 ) || ( had & bit ) )
				continue;
			const VisFace &f = s_Faces[fi];
			bool in = false;
			if ( f.disp )
			{
				const std::vector<dvec3> &tris = *f.tris;
				for ( size_t k = 0; k + 2 < tris.size() && !in; k += 3 )
					in = NearTriangle( p, tris[k], tris[k + 1], tris[k + 2], m );
			}
			else
				in = fabs( DDot( f.n, p ) - f.d ) <= m && InsidePolygon( f, p, 1e-3 + m );
			if ( in )
				s_FanInSlab[fi].fetch_or( bit, std::memory_order_relaxed );
		}
	}
}

// The fan on the GPU (bw_fan.cu): every candidate face (s_Visible 0) it marks
// becomes WHY_FAN. With -vischeck the CPU fan runs too, batch by batch against
// the GPU's occluder distances, and its marks are kept. False when the GPU
// could not run it; s_Visible then holds no GPU mark (the caller runs the CPU
// fan, which repeats any CPU marks already made).
static bool FanGpu( VisStats &st, bool check )
{
	double t0 = Plat_FloatTime();
	int nf = (int)s_Faces.size();
	int n = s_pVisOpts->fanRays;
	std::vector<float> ov, fv;
	std::vector<unsigned int> ot, ft;
	OccluderMesh( FAN_GPU_SHRINK, ov, ot );
	BwFanOneWay dirMesh;
	FanOneWayMesh( dirMesh );

	// the GPU starts from a plain copy of the marks; nothing else runs during the copy
	std::vector<unsigned char> init( nf );
	for ( int f = 0; f < nf; f++ )
		init[f] = (unsigned char)VisibleGet( f );
	s_SlabFaces.clear();
	for ( int f = 0; f < nf; f++ )
	{
		if ( !init[f] )
			s_SlabFaces.push_back( f );
	}
	s_SlabVerts.assign( s_SlabFaces.size(), std::vector<float>() );
	s_SlabTris.assign( s_SlabFaces.size(), std::vector<unsigned int>() );
	s_SlabPlate.assign( s_SlabFaces.size(), std::vector<float>() );
	s_SlabMark.assign( s_SlabFaces.size(), 0 );
	s_SlabMins.assign( s_SlabFaces.size(), dvec3( 1e300, 1e300, 1e300 ) );
	s_SlabMaxs.assign( s_SlabFaces.size(), dvec3( -1e300, -1e300, -1e300 ) );
	RunThreadsBatched( (int)s_SlabFaces.size(), SlabOne );

	// faces whose slab may hold a fan eye: marked here (FanEyeInSlab)
	{
		std::vector<dvec3> bmins, bmaxs;
		std::vector<int> bItem;
		dvec3 g( FAN_EYE_SLAB + 1e-3, FAN_EYE_SLAB + 1e-3, FAN_EYE_SLAB + 1e-3 );
		for ( size_t i = 0; i < s_SlabFaces.size(); i++ )
		{
			if ( s_SlabMins[i].x > s_SlabMaxs[i].x )
				continue;	// no mesh slab: a plate (its test starts at the eye) or marked already
			bItem.push_back( (int)i );
			bmins.push_back( s_SlabMins[i] - g );
			bmaxs.push_back( s_SlabMaxs[i] + g );
		}
		s_SlabBvh.Build( bmins, bmaxs );
		for ( size_t i = 0; i < s_SlabBvh.items.size(); i++ )
			s_SlabBvh.items[i] = bItem[s_SlabBvh.items[i]];
		s_FanInSlab.reset( new std::atomic<unsigned char>[nf] );
		for ( int f = 0; f < nf; f++ )
			s_FanInSlab[f].store( 0, std::memory_order_relaxed );
		RunThreadsBatched( s_nFanEyes, FanEyeInSlab );
		s_SlabBvh = Bvh();
	}
	std::vector<unsigned char> markNoRay( nf, 0 );
	// #149: a mark without a ray is a player's when a player eye lies in the slab, or when the face has
	// no slab at all (degenerate: no eye was tested, so nothing says only a cubemap sees it)
	std::vector<unsigned char> noRayPlayer( nf, 0 );
	int degenerate = 0, inSlab = 0;
	for ( size_t i = 0; i < s_SlabFaces.size(); i++ )
	{
		if ( s_SlabMark[i] )
		{
			markNoRay[s_SlabFaces[i]] = 1;
			noRayPlayer[s_SlabFaces[i]] = 1;
			degenerate++;
		}
		else if ( const unsigned char bits = s_FanInSlab[s_SlabFaces[i]].load( std::memory_order_relaxed ) )
		{
			markNoRay[s_SlabFaces[i]] = 1;
			noRayPlayer[s_SlabFaces[i]] = bits & 1;
			inSlab++;
		}
	}
	s_FanInSlab.reset();
	std::vector<dvec3>().swap( s_SlabMins );
	std::vector<dvec3>().swap( s_SlabMaxs );
	// the GPU starts from these marks too, so it skips those faces
	std::vector<unsigned char> start( init );
	for ( int f = 0; f < nf; f++ )
		start[f] |= markNoRay[f];
	std::vector<unsigned int> prim;
	std::vector<float> plates;
	unsigned int numPlates = 0;
	for ( size_t i = 0; i < s_SlabFaces.size(); i++ )
	{
		if ( !s_SlabPlate[i].empty() )
		{
			plates.insert( plates.end(), s_SlabPlate[i].begin(), s_SlabPlate[i].end() );
			numPlates++;
		}
		unsigned int base = (unsigned int)( fv.size() / 3 );
		fv.insert( fv.end(), s_SlabVerts[i].begin(), s_SlabVerts[i].end() );
		for ( size_t k = 0; k < s_SlabTris[i].size(); k++ )
			ft.push_back( base + s_SlabTris[i][k] );
		prim.insert( prim.end(), s_SlabTris[i].size() / 3, (unsigned int)s_SlabFaces[i] );
	}
	std::vector< std::vector<float> >().swap( s_SlabVerts );
	std::vector< std::vector<unsigned int> >().swap( s_SlabTris );
	std::vector< std::vector<float> >().swap( s_SlabPlate );

	std::vector<float> faceN( (size_t)nf * 4 ), dirs( (size_t)n * 3 ), eyes( (size_t)s_nFanEyes * 3 );
	for ( int f = 0; f < nf; f++ )
	{
		const VisFace &vf = s_Faces[f];
		faceN[f * 4 + 0] = (float)vf.n.x;
		faceN[f * 4 + 1] = (float)vf.n.y;
		faceN[f * 4 + 2] = (float)vf.n.z;
		faceN[f * 4 + 3] = ( vf.twoSided || vf.disp ) ? 0.0f : 1.0f;
	}
	for ( int i = 0; i < n; i++ )
	{
		dvec3 d = FibonacciDir( i, n );
		dirs[i * 3 + 0] = (float)d.x;
		dirs[i * 3 + 1] = (float)d.y;
		dirs[i * 3 + 2] = (float)d.z;
	}
	// #149: the player eyes go first and the cubemap eyes after, so the marks read between the two
	// ranges are the player eyes' alone (the GPU names no eye per mark). The union over all of them,
	// what s_Visible gets, does not depend on the order.
	s_FanOrder.clear();
	for ( int pass = 0; pass < 2; pass++ )
	{
		for ( int i = 0; i < s_nFanEyes; i++ )
		{
			if ( ( s_FanEyes[i].source == EYESRC_CUBEMAP ) == ( pass == 1 ) )
				s_FanOrder.push_back( i );
		}
	}
	unsigned int nPlayer = 0;
	while ( nPlayer < (unsigned int)s_nFanEyes && s_FanEyes[s_FanOrder[nPlayer]].source != EYESRC_CUBEMAP )
		nPlayer++;
	for ( int k = 0; k < s_nFanEyes; k++ )
	{
		const FanEye &e = s_FanEyes[s_FanOrder[k]];
		eyes[k * 3 + 0] = e.x;
		eyes[k * 3 + 1] = e.y;
		eyes[k * 3 + 2] = e.z;
	}
	// the PVS gate, as FanEyeMaySee: no vis data leaves every eye ungated
	BwFanPvs pvs;
	pvs.eyeCl.assign( s_nFanEyes, -1 );
	pvs.faceClOfs = s_FaceClOfs;
	pvs.faceCl = s_FaceCl;
	pvs.rowBytes = (unsigned int)s_RowBytes;
	if ( !s_Pvs.empty() )
	{
		pvs.rows = s_Pvs;
		for ( int k = 0; k < s_nFanEyes; k++ )
		{
			int c = FanGateCluster( s_FanEyes[s_FanOrder[k]] );
			pvs.eyeCl[k] = c < s_nClusters ? c : -1;
		}
	}
	bool ok = BwOptix_FanSetup( ov, ot, fv, ft, prim, faceN, plates, numPlates, dirs, eyes, start, pvs, dirMesh );
	if ( !ok )
	{
		s_FanOrder.clear();
		return false;
	}
	double tSetup = Plat_FloatTime() - t0;

	unsigned int nEyes = (unsigned int)s_nFanEyes;
	unsigned int perLaunch = (unsigned int)MAX( (size_t)1, FAN_GPU_LAUNCH_RAYS / MAX( n, 1 ) );
	std::vector<float> tbuf;
	// the player eyes' marks, read when their range is done (#149)
	std::vector<unsigned char> gpuPlayer( nf, 0 );
	bool playerRead = false;
	for ( unsigned int first = 0; first < nEyes && ok; )
	{
		if ( first >= nPlayer && !playerRead )
		{
			ok = BwOptix_FanVisible( gpuPlayer.data() );
			playerRead = true;
			continue;
		}
		// a launch never spans both ranges
		unsigned int count = MIN( perLaunch, ( first < nPlayer ? nPlayer : nEyes ) - first );
		if ( check )
			tbuf.resize( (size_t)count * n );
		ok = BwOptix_FanTrace( first, count, (float)FAN_MAX_T, (float)( FAN_PAST + FAN_GPU_PAD ), FAN_GPU_FACING,
							   (float)FAN_GPU_PAD, FAN_DIR_SLOP, check ? tbuf.data() : NULL );
		if ( ok && !check )
			s_Counters[0].rays[0] += (long long)count * n;	// with -vischeck the CPU fan counts them
		if ( ok && check )
		{
			s_FanGpuT = tbuf.data();
			s_FanFirst = (int)first;
			RunThreadsBatched( (int)count, FanOne );
			s_FanGpuT = NULL;
			s_FanFirst = 0;
		}
		first += count;
	}
	std::vector<unsigned char> gpuVis( nf, 0 );
	ok = ok && BwOptix_FanVisible( gpuVis.data() );
	if ( ok && !playerRead )
		gpuPlayer = gpuVis;		// no cubemap eye: every mark is a player eye's
	BwOptix_FanFree();
	s_FanOrder.clear();
	if ( !ok )
	{
		// the CPU fan runs instead: forget the GPU's ray count and any -vischeck comparison
		for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		{
			s_Counters[t].rays[0] = 0;
			s_Counters[t].fanCheck[0] = s_Counters[t].fanCheck[1] = 0;
			s_Counters[t].fanShort = 0;
		}
		return false;
	}
	for ( int f = 0; f < nf; f++ )
	{
		if ( init[f] )
			continue;
		bool g = gpuVis[f] != 0 || markNoRay[f];
		if ( check )
		{
			// the CPU fan has marked s_Visible: it decides
			bool c = VisibleGet( f ) != 0;
			st.fanGpuOnlyFaces += g && !c;
			st.fanCpuOnlyFaces += c && !g;
		}
		else if ( g )
		{
			VisibleSet( f, WHY_FAN + 1 );
			// #149: the GPU skips a face marked without a ray (start), so its player read says nothing there
			if ( start[f] ? noRayPlayer[f] != 0 : gpuPlayer[f] != 0 )
				PlayerSet( f );
		}
	}
	if ( check )
	{
		// the CPU fan counted its rays too
		for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		{
			st.fanCheckRays += s_Counters[t].fanCheck[0];
			st.fanGpuShort += s_Counters[t].fanCheck[1];
			st.fanMaxShort = MAX( st.fanMaxShort, s_Counters[t].fanShort );
		}
	}
	// only now: a failed GPU fan reports no GPU meshes (the CPU fan ran)
	st.fanDegenerate = degenerate;
	st.fanEyeInSlab = inSlab;
	st.fanPlates = (int)numPlates;
	st.fanMeshTris = (long long)( ot.size() + ft.size() ) / 3;
	st.tFanSetup = tSetup;
	return true;
}

static inline bool EyeInFront( const VisFace &f, const EyeSample &e )
{
	return f.n.x * e.x + f.n.y * e.y + f.n.z * e.z > f.d + 1e-6;
}

// The per-eye back-face test against the plane n . x = d (a face's, or a candidate job's).
static inline bool EyeInFront( const dvec3 &n, double d, const float *e )
{
	return n.x * e[0] + n.y * e[1] + n.z * e[2] > d + 1e-6;
}

static inline bool EyeInFront( const VisFace &f, const float *e )
{
	return EyeInFront( f.n, f.d, e );
}

// Does a viewpoint sample in a solid leaf (s_SolidEyes) lie in front of the face
// (any such sample when !cull: a two-sided face or a displacement)? The cheap
// prefilter of SolidSeesFace.
static bool SolidViewInFront( const VisFace &f, bool cull )
{
	for ( size_t i = 0; i < s_SolidEyes.size(); i++ )
	{
		if ( !cull || EyeInFront( f, s_SolidEyes[i] ) )
			return true;
	}
	return false;
}

// The occluders that hold each solid viewpoint sample (s_SolidSkip). The engine
// draws from such a camera with its brush's sides facing away, so that brush
// hides nothing from it. Tested against the unshrunk planes.
static void FindSolidSkips()
{
	s_SolidSkip.assign( s_SolidEyes.size(), std::vector<int>() );
	for ( size_t i = 0; i < s_SolidEyes.size(); i++ )
	{
		const EyeSample &e = s_SolidEyes[i];
		dvec3 p( e.x, e.y, e.z );
		for ( int o = 0; o + 1 < (int)s_OccOfs.size(); o++ )
		{
			bool inside = true;
			for ( int k = s_OccOfs[o]; k < s_OccOfs[o + 1] && inside; k++ )
				inside = DDot( s_OccPlanes[k].n, p ) < s_OccPlanes[k].d + OCC_SHRINK;
			if ( inside )
				s_SolidSkip[i].push_back( o );
		}
		BwVis_SeamSkips( s_SeamPairs, s_FirstSeam, s_SolidSkip[i] );
	}
}

// The most SolidEntryBlocks steps back along a grazing segment to find the leaf
// an occluder is entered from. A probe still inside the brush reads solid, which
// keeps the face visible (the safe side).
static const double SOLID_ENTRY_BACK_MAX = 1.0;

bool BwVis_SolidEntryBlocks( const dvec3 &v, const dvec3 &p, const DPlane *planes, int numPlanes, BwSolidAtFn solidAt,
							 void *ctx )
{
	if ( !SegmentCrossesConvex( v, p, planes, numPlanes ) )
		return false;
	dvec3 d = p - v;
	double len = DLength( d );
	// where the segment enters it, coming from the viewer, and through which plane
	double t0 = 0.0;
	int kIn = -1;
	for ( int k = 0; k < numPlanes; k++ )
	{
		double den = DDot( planes[k].n, d );
		if ( den < -1e-300 )
		{
			double t = ( planes[k].d - DDot( planes[k].n, v ) ) / den;
			if ( t > t0 )
			{
				t0 = t;
				kIn = k;
			}
		}
	}
	// The probe sits OCC_SHRINK outside the brush's real side (the shrunk plane is
	// OCC_SHRINK inside it), so a solid sliver thicker than that still reads solid.
	// A viewer inside the occluder (no entry) probes its own point.
	dvec3 probe = v;
	if ( kIn >= 0 )
	{
		double cosv = -DDot( planes[kIn].n, d ) / len;
		double back = cosv > 1e-9 ? MIN( 2.0 * OCC_SHRINK / cosv, SOLID_ENTRY_BACK_MAX ) : SOLID_ENTRY_BACK_MAX;
		double tb = t0 - back / len;
		probe = tb > 0 ? v + d * tb : v;
	}
	return !solidAt( probe, ctx );	// entered from open space: through a drawn side
}

bool BwVis_SolidSegmentBlocked( const dvec3 &v, const dvec3 &p, const DPlane *planes, const int *ofs, const int *cand,
								int numCand, const std::vector<int> &skip, BwSolidAtFn solidAt, void *ctx )
{
	if ( DLength( p - v ) < 1e-9 )
		return false;
	for ( int i = 0; i < numCand; i++ )
	{
		int o = cand[i];
		if ( std::find( skip.begin(), skip.end(), o ) != skip.end() )
			continue;
		if ( BwVis_SolidEntryBlocks( v, p, &planes[ofs[o]], ofs[o + 1] - ofs[o], solidAt, ctx ) )
			return true;
	}
	return false;
}

static bool LeafSolidAt( const dvec3 &p, void * )
{
	return ( dleafs[PointLeaf( p )].contents & CONTENTS_SOLID ) != 0;
}

// Is the segment from viewer v to p blocked for a solid viewpoint sample whose
// containing occluders are 'skip'? BwVis_SolidSegmentBlocked over the occluder
// BVH, with the BSP's leaves for "solid": vbsp draws a brush side only toward
// open leaves, so a camera in a solid leaf sees through every side that faces
// another solid leaf (outside the sealed world, which vbsp fills solid, that is
// every outer wall; d1_trainstation_02 has two cameras there).
static bool SolidRayBlocked( const dvec3 &v, const dvec3 &p, const std::vector<int> &skip )
{
	if ( s_OccBvh.nodes.empty() )
		return false;
	dvec3 inv = SafeInv( p - v );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_OccBvh.nodes[stack[--sp]];
		if ( !SegBox( v, inv, 0.0, 1.0, nd.mins, nd.maxs ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		if ( BwVis_SolidSegmentBlocked( v, p, s_OccPlanes.data(), s_OccOfs.data(), &s_OccBvh.items[nd.first], nd.count,
										skip, LeafSolidAt, NULL ) )
			return true;
	}
	return false;
}

bool BwVis_SolidCamSees( const dvec3 &cam, const dvec3 &fn, double fd, bool twoSided, const FaceSample *samples,
						 int numSamples, const BwSolidMirror *mirror, BwSolidBlockedFn blocked, void *ctx, long long &pairs,
						 long long maxPairs )
{
	// the camera, or its image in the mirror, must be in front of the face
	const dvec3 eye = mirror ? MirrorPoint( cam, mirror->n, mirror->d ) : cam;
	if ( !twoSided && DDot( fn, eye ) <= fd + 1e-6 )
		return false;
	for ( int k = 0; k < numSamples; k++ )
	{
		const FaceSample &s = samples[k];
		dvec3 d = eye - s.p;
		if ( !twoSided && DDot( d, s.n ) <= 0 )
			continue;
		if ( ++pairs > maxPairs )
			return true;
		if ( !mirror )
		{
			if ( !blocked( cam, s.p, ctx ) )
				return true;
			continue;
		}
		if ( DDot( mirror->n, s.p ) <= mirror->d )
			continue;	// behind the mirror: not in its reflection
		double den = DDot( mirror->n, d );
		if ( fabs( den ) < 1e-12 )
			continue;
		double u = ( mirror->d - DDot( mirror->n, s.p ) ) / den;
		if ( u <= 0 || u >= 1 )
			continue;
		dvec3 q = s.p + d * u;
		// both legs by the camera's rule: the sample seen from Q, and Q from the camera
		if ( InsideWinding( *mirror->w, mirror->n, q, mirror->tol ) && !blocked( q, s.p, ctx ) &&
			 !blocked( cam, q, ctx ) )
			return true;
	}
	return false;
}

static bool SolidSkipBlocked( const dvec3 &v, const dvec3 &p, void *ctx )
{
	return SolidRayBlocked( v, p, *(const std::vector<int> *)ctx );
}

// Which of s_SolidEyes a SolidSeesFace call tests (#177 item 2): every solid viewpoint (tier A
// asks about all of them), or by source the player ones (everything but an env_cubemap, whose
// view is a reflection's capture, #149) or the env_cubemap ones (kept as viewpoints only under
// -keepcubemaps).
enum SolidEyeSubset
{
	SOLID_EYES_ALL = 0,		// every solid viewpoint (tier A's question)
	SOLID_EYES_PLAYER,		// the player viewpoints: source != EYESRC_CUBEMAP
	SOLID_EYES_CUBEMAP		// the env_cubemap ones: source == EYESRC_CUBEMAP (-keepcubemaps only)
};

// Is the solid eye's source in the subset SolidSeesFace was asked for (#177 item 2)?
static bool SolidEyeInSubset( const EyeSample &e, SolidEyeSubset subset )
{
	if ( subset == SOLID_EYES_ALL )
		return true;
	return ( e.source == EYESRC_CUBEMAP ) == ( subset == SOLID_EYES_CUBEMAP );
}

// Does a viewpoint sample in a solid leaf see the face (#76)? The engine model the
// fixture verifier uses: the sample is in front of the face (any sample for a
// two-sided face or a displacement; per face sample, as TestPair culls) and some
// segment from one of the face's samples to it is clear of the occluders, skipping
// those that hold the camera (s_SolidSkip); beyond the verifier, an occluder
// entered from a solid leaf does not block either (SolidRayBlocked). Through
// mirror R (mirror >= 0, an index into s_Reflective): the samples in front of R,
// the path face sample -> Q on R -> camera, Q inside R's polygon, both legs by the
// same rule, as TestPair traces a mirrored eye (BwVis_SolidCamSees). On the CPU:
// the solid samples are few. True as well when it cannot tell: no face samples, a
// displacement mirror, or past SOLID_MAX_PAIRS (camera sample, face sample) pairs.
// An eye outside 'subset' is skipped as if it were not there, and the "cannot tell" answers
// speak for a subset only while it holds an eye the face could be seen from -- one of its own,
// and for a mirror call one in front of that mirror (EyeInFront, as the loop tests): a subset
// that holds no such eye answers false, so a map whose only solid viewpoints are cubemaps gets
// no player find out of it. *pPairs, when given, is the pair count to go on from and gets the
// count this call reached: two calls for one path (the two lots of FaceMirrorOne) then share one
// SOLID_MAX_PAIRS budget, as all the solid eyes of a path always did.
static bool SolidSeesFace( const VisFace &f, const std::vector<FaceSample> &samples, int mirror,
						   SolidEyeSubset subset = SOLID_EYES_ALL, long long *pPairs = NULL )
{
	if ( samples.empty() && subset == SOLID_EYES_ALL )
		return true;
	BwSolidMirror m;
	const BwSolidMirror *pm = NULL;
	const VisFace *pR = NULL;
	if ( mirror >= 0 )
	{
		pR = &s_MirrorFace[mirror];
		m.n = pR->n;
		m.d = pR->d;
		m.w = &pR->w;
		m.tol = MIRROR_TOL;
		pm = &m;
	}
	long long ownPairs = 0;
	long long &pairs = pPairs ? *pPairs : ownPairs;
	for ( size_t i = 0; i < s_SolidEyes.size(); i++ )
	{
		const EyeSample &e = s_SolidEyes[i];
		if ( !SolidEyeInSubset( e, subset ) )
			continue;
		if ( pR && !EyeInFront( *pR, e ) )
			continue;
		// no face samples, and this subset does hold an eye the face could be seen from: it cannot
		// be tested, so the safe side keeps the face (the ALL subset answered before the loop)
		if ( samples.empty() )
			return true;
		// a displacement mirror's window is not a polygon on its plane (BwVis_DispMirrorPairs): a solid
		// viewpoint in front of the plane it shows keeps the face, untested (rare; the safe side)
		if ( pR && pR->disp )
			return true;
		if ( BwVis_SolidCamSees( dvec3( e.x, e.y, e.z ), f.n, f.d, f.twoSided || f.disp, samples.data(),
								 (int)samples.size(), pm, SolidSkipBlocked, &s_SolidSkip[i], pairs, SOLID_MAX_PAIRS ) )
			return true;
	}
	return false;
}

// Which eyes of bucket c pass the back-face test: 0 none, 1 all, 2 test each.
// The bucket's eye box decides most buckets without touching their eyes. The
// per-eye test is n . e > d + 1e-6. The box holds the exact min and max of the
// same float eye coordinates, and its dot products are computed in double in
// the same term order. Rounding is monotone, so every eye's value lies in
// [lo, hi] (the extremes sit at box corners, usually no eye's own value): 'all'
// means every eye passes and 'none' that none does, exactly as the per-eye
// test would answer. The extra 1e-6 either side
// ('all' above d + 2e-6, 'none' at or below d) is slack, not needed for that.
static int BucketSide( const dvec3 &pn, double pd, int c )
{
	const float *b = &s_BucketBox[(size_t)c * 6];
	double lo = 0, hi = 0;
	for ( int a = 0; a < 3; a++ )
	{
		double n = pn[a];
		lo += n * ( n > 0 ? b[a] : b[3 + a] );
		hi += n * ( n > 0 ? b[3 + a] : b[a] );
	}
	if ( lo > pd + 2e-6 )
		return 1;
	if ( hi <= pd )
		return 0;
	return 2;
}

static inline int BucketSide( const VisFace &f, int c )
{
	return BucketSide( f.n, f.d, c );
}

// Does eye cluster c's region (the k-DOP bound of its pieces' parts and samples, EyeBound)
// reach in front of the plane n . x = d? The k-DOP is the cheap first test; it overstates
// the hull of the parts it bounds (a cluster's k-DOP was measured 8.9u in front of a stair
// underside whose farthest real vertex was 22u behind it, #155), so a cluster that keeps
// its exact point hull (EyeStore::PartPoints, the hull of every point MarkRegion recorded:
// never more than HULL_SLACK inside the true one) is then tested on that: the reach must
// still pass REGION_MARGIN less the slack. A cluster whose point hull is inexact, or holds
// no points, answers from the k-DOP alone (the safe direction, more visible). c < 0:
// without vis data the buckets are eye tiles, not clusters, so the test is made once for
// all eyes against the bound of all pieces, for which no point set is kept (vbsp numbers
// clusters without vvis too, so the regions are not empty then).
static bool RegionInFront( const dvec3 &n, double d, int c )
{
	const EyeVolume &ev = *s_pEyes;
	bool noPvs = c < 0;
	if ( noPvs ? !ev.all.any : c >= s_pStore->NumClusters() )
		return false;
	const EyeBound &rb = noPvs ? ev.all : s_pStore->Facts( c ).region;
	if ( rb.Support( n, d + REGION_MARGIN ) <= d + REGION_MARGIN )
		return false;
	if ( noPvs || s_pStore->PartInexact( c ) )
		return true;
	const std::vector<dvec3> &pts = s_pStore->PartPoints( c );
	if ( pts.empty() )
		return true;
	double best = -1e300;
	for ( size_t i = 0; i < pts.size(); i++ )
		best = MAX( best, DDot( n, pts[i] ) - d );
	return best > REGION_MARGIN - HULL_SLACK;
}

static inline int BucketRunCount( int q )
{
	return s_BucketOfs[q + 1] - s_BucketOfs[q];
}

// -traceface: how far eye cluster c's region reaches past the plane n . x = d, by its
// box (what a box alone would have said), by the k-DOP bound the face pass uses,
// and the most any of the cluster's samples does ('sample', which the count pass
// measured: the region's true reach is between that and the bound when the samples
// include the piece vertices), and by its exact point hull (#155), whose say
// overrides the k-DOP's.
static void TraceRegion( int fi, const dvec3 &n, double d, int c, bool untestable, double sample )
{
	const EyeBound &rb = s_pStore->Facts( c ).region;
	double box = rb.BoxSupport( n ) - d, kdop = rb.Support( n ) - d;
	if ( box <= REGION_MARGIN && !untestable )
		return;
	char hull[48];
	if ( s_pStore->PartInexact( c ) )
		Q_strncpy( hull, "inexact", sizeof( hull ) );
	else if ( s_pStore->PartPoints( c ).empty() )
		Q_strncpy( hull, "none recorded", sizeof( hull ) );
	else
	{
		double best = -1e300;
		const std::vector<dvec3> &pts = s_pStore->PartPoints( c );
		for ( size_t i = 0; i < pts.size(); i++ )
			best = MAX( best, DDot( n, pts[i] ) - d );
		Q_snprintf( hull, sizeof( hull ), "%.3f", best );
	}
	TraceF( fi, "  face pass: eye cluster %d (%lld samples, none in front) has its region (%.2f %.2f %.2f) - (%.2f %.2f %.2f): "
				"%s; reach past the plane: box %.3f, k-DOP %.3f, point hull %s, best sample %.3f\n",
			c, s_BucketCount[c], rb.lo.x, rb.lo.y, rb.lo.z, rb.hi.x, rb.hi.y, rb.hi.z,
			untestable							 ? "in front, untestable (rays first; no_eye at the last level if they leave it hidden)"
			: kdop > REGION_MARGIN				 ? "the bound reaches in front but the point hull does not"
												 : "the box reaches in front but the k-DOP bound does not",
			box, kdop, hull, sample );
}

// A mirror's candidate eyes as CountCandidates finds them, for the sweep through a capped mirror
// (SweepThroughMirror, left face-major on purpose: see there): per eye bucket that holds one, its
// BucketSide answer and how many of its eyes pass. CandidateChunk walks them from a cursor, a chunk
// at a time, without listing them all. Both pin one tile at a time, only while they read it.
struct CandBucket
{
	int c, side;	// eye bucket, BucketSide (1: every eye passes, 2: test each)
	size_t pass;	// its eyes that pass
};
struct CandSet
{
	int fi;
	std::vector<CandBucket> buckets;
	size_t n;			// candidates in all
	size_t q;			// CandidateChunk's cursor: bucket ...
	int r, k;			// ... its run, and the place in the run
	CandSet() : fi( -1 ), n( 0 ), q( 0 ), r( 0 ), k( 0 ) {}
};

// The window sweep's buffers (MirrorWindowSweep, #140): per run its way, and one paired run's kept
// eyes (images, real eyes, ids), copied out of the store before they are paired.
struct MirrorSweepScratch
{
	std::vector<signed char> ways;
	std::vector<dvec3> img, via;
	std::vector<long long> ids;
	std::vector<unsigned long long> ranks;
};

// Fills cs (cursor at the start) with the candidates of face fi in the candidate order: the buckets
// that may see it (the PVS test of JobSetup), culled by its plane unless it is two-sided or a
// displacement ('front': always). The untestable-region rule is not needed here: the mirror's
// status has it (MirrorStatusPass). 'count' false (the window sweep, #140, which decides each run
// itself and reads no count): a bucket its box leaves undecided (side 2) is listed with pass 0
// instead of being counted eye by eye, so cs.n holds only the buckets whose eyes all pass.
static void CountCandidates( int fi, bool front, CandSet &cs, bool count = true )
{
	const VisFace &f = s_Faces[fi];
	int nB = (int)s_BucketCount.size();
	bool cull = front || ( !f.twoSided && !f.disp );
	cs.fi = fi;
	cs.buckets.clear();
	cs.n = 0;
	cs.q = 0;
	cs.r = 0;
	cs.k = 0;
	for ( int c = 0; c < nB; c++ )
	{
		if ( !s_BucketCount[c] )
			continue;
		// a face with no cluster (every leaf it lies in is cluster -1, or its clusters were out
		// of range) has no PVS row to match: as with no vis data, every eye cluster is a candidate
		if ( !s_Pvs.empty() && s_FaceClOfs[fi] < s_FaceClOfs[fi + 1] )
		{
			bool any = false;
			for ( int k = s_FaceClOfs[fi]; k < s_FaceClOfs[fi + 1] && !any; k++ )
				any = PvsBit( c, s_FaceCl[k] );
			if ( !any )
				continue;
		}
		CandBucket bk;
		bk.c = c;
		bk.side = cull ? BucketSide( f, c ) : 1;
		bk.pass = 0;
		if ( bk.side == 1 )
			bk.pass = (size_t)s_BucketCount[c];
		else if ( bk.side == 2 && !count )
		{
			cs.buckets.push_back( bk );
			continue;
		}
		else if ( bk.side == 2 )
		{
			for ( int r = 0; r < BucketRunCount( c ); r++ )
			{
				const EyeRun &run = s_BucketRuns[s_BucketOfs[c] + r];
				const float *e = &s_pStore->Pin( run.tile ).xyz[(size_t)run.start * 3];
				for ( int i = 0; i < run.count; i++, e += 3 )
					bk.pass += EyeInFront( f, e );
				s_pStore->Unpin( run.tile );
			}
		}
		if ( !bk.pass )
			continue;
		cs.buckets.push_back( bk );
		cs.n += bk.pass;
	}
}

// The next candidates of cs from its cursor, at most maxEyes, in list order (ids and
// positions); false when none are left. 'cube' (#149, may be NULL): per candidate, is it an
// env_cubemap eye.
static bool CandidateChunk( CandSet &cs, size_t maxEyes, std::vector<long long> &ids, std::vector<dvec3> &pts,
							std::vector<unsigned char> *cube = NULL )
{
	ids.clear();
	pts.clear();
	if ( cube )
		cube->clear();
	const VisFace &f = s_Faces[cs.fi];
	while ( cs.q < cs.buckets.size() && ids.size() < maxEyes )
	{
		const CandBucket &bk = cs.buckets[cs.q];
		if ( cs.r >= BucketRunCount( bk.c ) )
		{
			cs.q++;
			cs.r = 0;
			cs.k = 0;
			continue;
		}
		const EyeRun &run = s_BucketRuns[s_BucketOfs[bk.c] + cs.r];
		const EyeTileData &d = s_pStore->Pin( run.tile );
		const float *e = &d.xyz[(size_t)run.start * 3];
		const int n = run.count;
		for ( ; cs.k < n && ids.size() < maxEyes; cs.k++ )
		{
			const float *p = e + (size_t)cs.k * 3;
			if ( bk.side == 1 || EyeInFront( f, p ) )
			{
				ids.push_back( EyeId( run.tile, run.start + cs.k ) );
				pts.push_back( dvec3( p[0], p[1], p[2] ) );
				if ( cube )
					cube->push_back( d.source[(size_t)run.start + cs.k] == EYESRC_CUBEMAP );
			}
		}
		s_pStore->Unpin( run.tile );
		if ( cs.k >= n )
		{
			cs.r++;
			cs.k = 0;
		}
	}
	return !ids.empty();
}

struct TileEye
{
	dvec3 p;
	double dist2;
	dvec3 viaEye;	// mirror: the real eye
	long long id;	// the (real) eye's id in the store (-traceface)
	int at;			// its place in the list binned (the sweep kernel's eye index, #176)
};

// One eye per angular bin from c (the nearest not used yet); every unused one
// when they fit. The chosen ones are marked used. Returns the number left.
static int BinEyes( const dvec3 &c, const std::vector<dvec3> &pts, const std::vector<dvec3> *via, const std::vector<long long> &ids,
					int bins, std::vector<unsigned char> &used, int &unused, std::vector<TileEye> &out )
{
	out.clear();
	const size_t numBins = (size_t)bins * bins;
	if ( (size_t)unused <= numBins )
	{
		for ( size_t i = 0; i < pts.size(); i++ )
		{
			if ( used[i] )
				continue;
			used[i] = 1;
			TileEye te;
			te.p = pts[i];
			dvec3 d = pts[i] - c;
			te.dist2 = DDot( d, d );
			te.viaEye = via ? ( *via )[i] : pts[i];
			te.id = ids[i];
			te.at = (int)i;
			out.push_back( te );
		}
		unused = 0;
	}
	else
	{
		std::vector<int> best( numBins, -1 );
		std::vector<double> bestD( numBins, 1e300 );
		for ( size_t i = 0; i < pts.size(); i++ )
		{
			if ( used[i] )
				continue;
			dvec3 d = pts[i] - c;
			double d2 = DDot( d, d );
			int bin = OctBin( d, bins );
			if ( d2 < bestD[bin] )
			{
				bestD[bin] = d2;
				best[bin] = (int)i;
			}
		}
		for ( size_t b = 0; b < best.size(); b++ )
		{
			if ( best[b] < 0 )
				continue;
			used[best[b]] = 1;
			unused--;
			TileEye te;
			te.p = pts[best[b]];
			te.dist2 = bestD[b];
			te.viaEye = via ? ( *via )[best[b]] : pts[best[b]];
			te.id = ids[best[b]];
			te.at = best[b];
			out.push_back( te );
		}
	}
	std::sort( out.begin(), out.end(), []( const TileEye &a, const TileEye &b ) { return a.dist2 < b.dist2; } );
	return unused;
}

// FaceThread::stageSlot (#176): whether the face pass's stage D may send the face's pairs through the
// sweep kernel, and the state of the face's slot.
enum
{
	SLOT_OFF,		// not in stage D (FaceTraceOne)
	SLOT_WANTED,	// in stage D, nothing uploaded yet
	SLOT_UP,		// the face's eyes and samples are in slot iThread
	SLOT_FAILED		// the upload failed: the arc kernel for this face
};

struct FaceThread
{
	bool twoSided;		// the face being traced has no back side
	int facesWidened;	// faces whose grid SampleFace coarsened (summed into VisStats)
	double spacingMax;	// the widest grid any of them got
	std::vector<BwArc> arcs;			// GPU: this tile level's segments
	std::vector<VisSegment> segs;		// the same segments in double: what the CPU legs trace
	std::vector<unsigned char> blocked;
	std::vector<FaceSample> samples;	// the face's (PassFace::samples, lent for one step)
	CandSet sweep;						// SweepThroughMirror: the mirror's candidates
	std::vector<long long> chunk;		// SweepThroughMirror: one chunk of candidates (ids) ...
	std::vector<dvec3> chunkPts;		// ... and their positions
	// the block sweep (SweepBlockOne): per eye of a chunk its index in the block's upload, its position
	// (in the pinned block) and its id
	std::vector<unsigned int> chunkIdx;
	std::vector<const float *> chunkEye;
	std::vector<long long> chunkId;
	std::vector<unsigned long long> sweepPairs;	// the sweep kernel's clear pairs (#114)
	int stageSlot = SLOT_OFF;				// stage D's use of the sweep kernel (#176, SLOT_*)
	std::vector<unsigned int> stageIdx;		// ... a launch's eyes, indices into pts
	MirrorSweepScratch window;				// SweepThroughWindow: its buffers
	std::vector<size_t> dirGroups;		// DirFreeGroups: the groups clear on the GPU
	std::vector<dvec3> pts, via;		// the eyes a pass traces to (mirrored: the image, via the real eye)
	std::vector<long long> ids;			// ... and the (real) eyes' ids
	std::vector<TileEye> tileEyes;
	std::vector<unsigned char> used;
	std::vector< std::pair<long long, int> > tiles;
	std::vector<int> confirm;			// ConfirmPairs: the samples that can take part (ConfirmSamples)
	std::vector<int> order;				// ... the confirmation order over them (BwVis_ConfirmOrder: places in confirm)
	size_t orderFirst = 0;				// ... and the length of its first part
	bool checkOff = false;				// -vischeck: GpuAnyFree traces as without it (the confirmation past its first part)
	int trace = -1;						// -traceface: the face being traced, else -1
	const char *phase = "";				// -traceface: the step TestPair runs for (tiles, confirm, sweep)
	bool cpuReplay = false;				// -traceface: TestPair traces on the CPU, for the log only (#85)
	// #149: the search for a player eye. TestPair passes over the eyes in cubeIds (sorted: the
	// env_cubemap samples among the list's eyes), so the search makes exactly the pairs the all-eye
	// search makes less the cubemap eyes' (the bins and the confirmation order pick eyes by place, not by
	// result): it finds a clear pair whenever the all-eye search's first clear pair was a player's,
	// and goes on past one that was a cubemap's. Only the ray counters count its work.
	bool playerPass = false;
	std::vector<long long> cubeIds;
	std::vector<unsigned char> chunkCube;	// SweepThroughMirror's chunk: per candidate, an env_cubemap eye
	int mirrorItem = -1;					// FaceMirrorOne: the batch item, for its known counts (MirrorKnownFor)
};

// -traceface: names eye 'id' (the eye a clear pair reached) and keeps it as the face's
// seen-from eye. 'path': the witness ray's points for -tracejson.
static void TraceSeenEye( FaceThread &t, const char *pass, long long id, const std::vector<dvec3> &path )
{
	TraceEyeInfo info = SampleTraceInfo( id );
	TraceEye( t.trace, "seen from", "eye sample", info );
	TraceSeen( t.trace, pass, info, &path );
}
static FaceThread s_FaceThreads[MAX_TOOL_THREADS + 1];

// #149: an env_cubemap eye, which the search for a player eye passes over.
static inline bool PlayerSkips( const FaceThread &t, long long id )
{
	return t.playerPass && std::binary_search( t.cubeIds.begin(), t.cubeIds.end(), id );
}

static long long TileKey( const dvec3 &p )
{
	long long x = (long long)floor( p.x / FACE_TILE ) + ( 1 << 20 );
	long long y = (long long)floor( p.y / FACE_TILE ) + ( 1 << 20 );
	long long z = (long long)floor( p.z / FACE_TILE ) + ( 1 << 20 );
	return ( x << 42 ) | ( y << 21 ) | z;
}

void BwVis_EncodeSegment( BwArc &s, const dvec3 &a, const dvec3 &b, float gravity )
{
	s.ox = (float)a.x;
	s.oy = (float)a.y;
	s.oz = (float)a.z;
	s.vx = (float)( b.x - a.x );
	s.vy = (float)( b.y - a.y );
	s.vz = (float)( b.z - a.z );
	s.tKick = 0.0f;
	s.vzKick = 0.0f;
	s.dg0 = -gravity;	// gravity + dg0 = 0 exactly: a straight chord
	s.tEnd = 1.0f;
	s.nSeg[0] = 1;
	s.nSeg[1] = 0;
	s.mesh = BW_MESH_VIS;
}

bool BwVis_TraceSegmentsGpu( const std::vector<VisSegment> &segs, float gravity, std::vector<unsigned char> &blocked )
{
	blocked.assign( segs.size(), 1 );
	if ( segs.empty() )
		return true;
	std::vector<BwArc> arcs( segs.size() );
	for ( size_t i = 0; i < segs.size(); i++ )
		BwVis_EncodeSegment( arcs[i], segs[i].a, segs[i].b, gravity );
	std::lock_guard<std::mutex> lock( s_GpuMutex );
	return BwOptix_TraceArcs( arcs.data(), (unsigned int)arcs.size(), gravity, blocked.data() );
}

// Queues segment a -> b of this tile level: its float launch form, and the
// double endpoints the CPU legs (-visgpusim, a failed launch, -vischeck) trace,
// so they trace what -cpuvis traces.
static void PushSegment( FaceThread &t, const dvec3 &a, const dvec3 &b )
{
	BwArc s;
	BwVis_EncodeSegment( s, a, b, s_VisG );
	t.arcs.push_back( s );
	VisSegment seg = { a, b };
	t.segs.push_back( seg );
}

// How far the segment a -> b is from deciding the other way: the largest, over
// the occluders within 1u of it, of max over t of min_k (d_k - n_k . x(t)). Above
// zero it crosses that occluder by that depth, at or below it misses by about
// that. Concave in t, so a ternary search finds it. -1e300 when no occluder is
// near (a disagreement there is no rounding at all). The grazing distance of
// -arccheck, for a straight segment.
static double SegmentGraze( const dvec3 &a, const dvec3 &b )
{
	double best = -1e300;
	if ( s_OccBvh.nodes.empty() )
		return best;
	dvec3 d = b - a;
	dvec3 inv = SafeInv( d );
	const dvec3 pad( 1, 1, 1 );
	int stack[128];
	int sp = 0;
	stack[sp++] = 0;
	while ( sp )
	{
		const BvhNode &nd = s_OccBvh.nodes[stack[--sp]];
		if ( !SegBox( a, inv, 0.0, 1.0, nd.mins - pad, nd.maxs + pad ) )
			continue;
		if ( nd.left >= 0 )
		{
			if ( sp < 126 )
			{
				stack[sp++] = nd.left;
				stack[sp++] = nd.right;
			}
			continue;
		}
		for ( int i = nd.first; i < nd.first + nd.count; i++ )
		{
			int o = s_OccBvh.items[i];
			best = MAX( best, GrazeConvex( a, b, &s_OccPlanes[s_OccOfs[o]], s_OccOfs[o + 1] - s_OccOfs[o] ) );
		}
	}
	return best;
}

// A failed launch: counted, and the GPU is latched off so later batches go to
// the CPU without retrying (the arc path does the same).
static void GpuLaunchFailed( int iThread )
{
	s_Counters[iThread].check[3]++;
	if ( !s_bVisGpuOff.exchange( true ) )
		Warning( "bspwalk: GPU visibility launch failed; tier B face and mirror rays continue on the CPU\n" );
}

// Groups clear on the GPU that DirFreeGroups tests on helper threads, past this many:
// below it the thread start costs more than the tests (a DirBlocked test is a few us).
static const size_t DIR_PARALLEL_MIN = 4096;
// Groups a helper takes at a time.
static const size_t DIR_PARALLEL_BLOCK = 256;
// Helper threads running for all DirFreeGroups calls together: each call takes at most an even
// share of the budget (hardware threads - 1) among the calls large enough to use helpers that are
// running at that moment, and no more than is left of it, so face pass threads calling at once do
// not multiply it. A call that took the whole budget left every face that called after it on its
// own thread: the candidate sweep's faces of a block call at once, and on d1_trainstation_02 at 4u
// one face spent 2.5 s on its own thread while the others held the helpers (#39 stage B part 2b).
static std::atomic<int> s_DirHelpersBusy( 0 );
static std::atomic<int> s_DirCallers( 0 );

// Is some group of t.arcs (per consecutive segments), all clear on the GPU (t.blocked), also
// clear of the one-way occluders and of the real brushes at their margin (ClearRecheckBlocked,
// viewer at each segment's end)? The answer is an
// OR over the groups, so testing them in any order, on any number of threads, gives the same
// answer as one thread in order. Many GPU-clear groups (#114: behind one-way occluders the GPU
// sees through, d1_trainstation_02 under hl2 sent one face 40.8M segments, all of them blocked,
// 41 s on the one thread that held the face) are tested on helper threads as well; the face
// pass's own threads are mostly idle by then, waiting on that face.
static bool DirFreeGroups( int iThread, FaceThread &t, int per )
{
	const size_t n = t.segs.size();
	PhaseLive &live = Live( iThread );
	t.dirGroups.clear();
	for ( size_t g = 0; g + per <= n; g += per )
	{
		bool f = true;
		for ( int k = 0; k < per && f; k++ )
			f = !t.blocked[g + k];
		if ( f )
			t.dirGroups.push_back( g );
	}
	const std::vector<size_t> &groups = t.dirGroups;
	LiveAdd( live.gpuClear, (long long)groups.size() );
	// the counts: groups and segments tested, and the thread time (each helper adds its own)
	struct Tally
	{
		PhaseLive &l;
		long long groups = 0, segs = 0;
		double t0;
		explicit Tally( PhaseLive &pl ) : l( pl ), t0( Plat_FloatTime() ) {}
		~Tally()
		{
			LiveAdd( l.recheckGroups, groups );
			LiveAdd( l.recheckSegs, segs );
			LiveAddSeconds( l.recheckNs, Plat_FloatTime() - t0 );
		}
	};
	auto groupFree = [&]( size_t g, Tally &tally ) {
		tally.groups++;
		for ( int k = 0; k < per; k++ )
		{
			tally.segs++;
			if ( ClearRecheckBlocked( t.segs[g + k].a, t.segs[g + k].b ) )
				return false;
		}
		return true;
	};
	if ( groups.empty() )
		return false;
	const int budget = MIN( numthreads, (int)std::thread::hardware_concurrency() ) - 1;
	int helpers = 0;
	if ( groups.size() < DIR_PARALLEL_MIN || budget <= 0 )
	{
		Tally tally( live );
		for ( size_t i = 0; i < groups.size(); i++ )
		{
			if ( groupFree( groups[i], tally ) )
				return true;
		}
		return false;
	}
	struct Caller
	{
		Caller() { s_DirCallers.fetch_add( 1 ); }
		~Caller() { s_DirCallers.fetch_sub( 1 ); }
	} caller;
	// the even share (rounded up) of the budget among the calls running now, this one included
	const int callers = MAX( 1, s_DirCallers.load() );
	const int share = ( budget + callers - 1 ) / callers;
	int busy = s_DirHelpersBusy.load();
	do
		helpers = MIN( share, budget - busy );
	while ( helpers > 0 && !s_DirHelpersBusy.compare_exchange_weak( busy, busy + helpers ) );
	if ( helpers <= 0 )
	{
		Tally tally( live );
		for ( size_t i = 0; i < groups.size(); i++ )
		{
			if ( groupFree( groups[i], tally ) )
				return true;
		}
		return false;
	}
	std::atomic<size_t> next( 0 );
	std::atomic<bool> found( false );
	auto work = [&]() {
		Tally tally( live );
		for ( ;; )
		{
			if ( found.load( std::memory_order_relaxed ) )
				return;
			size_t a = next.fetch_add( DIR_PARALLEL_BLOCK );
			if ( a >= groups.size() )
				return;
			size_t b = MIN( groups.size(), a + DIR_PARALLEL_BLOCK );
			for ( size_t i = a; i < b; i++ )
			{
				if ( groupFree( groups[i], tally ) )
				{
					found = true;
					return;
				}
			}
		}
	};
	std::vector<std::thread> pool;
	try
	{
		pool.reserve( helpers );
		for ( int h = 0; h < helpers; h++ )
			pool.emplace_back( work );
	}
	catch ( ... )
	{
		// no more threads: this one and those started share the work
	}
	work();
	for ( size_t h = 0; h < pool.size(); h++ )
		pool[h].join();
	s_DirHelpersBusy.fetch_sub( helpers );
	return found.load();
}

// GPU: is some path of t.arcs (groups of 'per' consecutive segments, all of a
// group clear) free? With -vischeck the CPU traces the same segments in double,
// the answer follows it, and the disagreements are counted and, beyond float
// rounding, reported; not for a queue of the confirmation past its first part
// (t.checkOff, ConfirmPairs), which is traced as without -vischeck.
static bool GpuAnyFree( int iThread, FaceThread &t, int per )
{
	const bool check = s_bVisCheck && !t.checkOff;
	size_t n = t.arcs.size();
	bool launched = false;
	if ( !s_bVisSim && !s_bVisGpuOff.load( std::memory_order_relaxed ) )
	{
		t.blocked.assign( n, 1 );
		// slices of VIS_GPU_BATCH segments, each writing its answers at its own offset; one failed
		// slice sends the whole batch to the CPU
		launched = true;
		LiveAdd( Live( iThread ).gpuSegs, (long long)n );
		for ( size_t first = 0; first < n && launched; first += VIS_GPU_BATCH )
		{
			size_t k = MIN( (size_t)VIS_GPU_BATCH, n - first );
			GpuLaunchLock lock( iThread );
			launched = BwOptix_TraceArcs( t.arcs.data() + first, (unsigned int)k, s_VisG, t.blocked.data() + first );
		}
		if ( !launched )
			GpuLaunchFailed( iThread );
	}
	if ( !launched )
	{
		// -visgpusim, a failed launch or a latched-off GPU: the CPU reference on the
		// same double segments -cpuvis traces, up to the first clear group
		LiveAdd( Live( iThread ).cpuSegs, (long long)n );
		for ( size_t g = 0; g + per <= n; g += per )
		{
			bool f = true;
			for ( int k = 0; k < per && f; k++ )
				f = !SegmentBlocked( t.segs[g + k].a, t.segs[g + k].b );
			if ( f )
				return true;
		}
		return false;
	}
	// The mesh holds the full occluders only: a group clear on the GPU still has to pass the
	// one-way occluders and the real brushes at their margin (#134), on the CPU
	// (ClearRecheckBlocked; viewer at each segment's end, as SegmentBlocked)
	bool gpuFree = false, cpuFree = false;
	if ( !check && HasClearRecheck() )
		return DirFreeGroups( iThread, t, per );
	for ( size_t g = 0; g + per <= n && !( gpuFree && !check ); g += per )
	{
		bool f = true;
		for ( int k = 0; k < per; k++ )
			f = f && !t.blocked[g + k];
		for ( int k = 0; k < per && f && HasClearRecheck(); k++ )
			f = !ClearRecheckBlocked( t.segs[g + k].a, t.segs[g + k].b );
		gpuFree = gpuFree || f;
	}
	if ( !check )
		return gpuFree;
	for ( size_t g = 0; g + per <= n; g += per )
	{
		bool f = true;
		for ( int k = 0; k < per; k++ )
		{
			const VisSegment &sg = t.segs[g + k];
			// compared with what the mesh holds: the full occluders
			bool cb = SegmentBlockedFull( sg.a, sg.b );
			s_Counters[iThread].check[0]++;
			if ( ( t.blocked[g + k] != 0 ) != cb )
			{
				s_Counters[iThread].check[t.blocked[g + k] ? 1 : 2]++;
				double depth = SegmentGraze( sg.a, sg.b );
				// -1e300: no occluder within 1u, so no rounding explains it and there is no distance to report
				bool nearNone = depth < -1e299;
				double dist = fabs( depth );
				if ( !nearNone )
					s_Counters[iThread].checkMaxDist = MAX( s_Counters[iThread].checkMaxDist, dist );
				if ( nearNone || dist > VIS_FLOAT_BOUND )
				{
					s_Counters[iThread].check[4]++;
					if ( s_CheckReported++ < 8 )
					{
						char why[64];
						if ( nearNone )
							Q_strncpy( why, "no occluder within 1u", sizeof( why ) );
						else
							Q_snprintf( why, sizeof( why ), "grazing distance %.6f", depth );
						Warning( "bspwalk: vischeck: segment (%.3f %.3f %.3f) -> (%.3f %.3f %.3f) %s on the GPU, %s on the CPU, %s\n",
								 sg.a.x, sg.a.y, sg.a.z, sg.b.x, sg.b.y, sg.b.z, t.blocked[g + k] ? "blocked" : "free",
								 cb ? "blocked" : "free", why );
					}
				}
			}
			f = f && !cb && !ClearRecheckBlocked( sg.a, sg.b );
		}
		cpuFree = cpuFree || f;
	}
	if ( cpuFree != gpuFree )
		s_Counters[iThread].checkTiles++;
	return cpuFree;
}

// Pairs go to the GPU queue while the GPU path is on and no launch has failed.
static inline bool VisGpuQueue()
{
	return s_bVisGpu && !s_bVisGpuOff.load( std::memory_order_relaxed );
}

// Does o + t dir, t in [0, tMax], meet the box mins .. maxs grown by tol? 'enter' is the
// first t inside it, 0 for an o inside.
static bool RayEntersBox( const dvec3 &o, const dvec3 &dir, double tMax, const dvec3 &mins, const dvec3 &maxs, double tol,
						  double &enter )
{
	enter = 0.0;
	double t0 = 0.0, t1 = tMax;
	for ( int a = 0; a < 3; a++ )
	{
		double lo = mins[a] - tol, hi = maxs[a] + tol;
		if ( fabs( dir[a] ) < 1e-300 )
		{
			if ( o[a] < lo || o[a] > hi )
				return false;
			continue;
		}
		double ta = ( lo - o[a] ) / dir[a], tb = ( hi - o[a] ) / dir[a];
		if ( ta > tb )
			std::swap( ta, tb );
		t0 = MAX( t0, ta );
		t1 = MIN( t1, tb );
		if ( t0 > t1 )
			return false;
	}
	enter = t0;
	return true;
}

// A displacement mirror's window (#78) for face sample sp whose reflected path to the
// mirrored eye mirEye crosses the reflection plane at q (realEye: the real eye). The
// engine draws, at each pixel the displacement covers, the one reflection texture rendered
// about another surface's plane, looked up at that pixel's screen position: sp shows where
// the real eye's ray through q (on to sp's image) meets the displacement, wherever along it
// the displacement lies. That ray is pair 0. A third-party review read the lookup as the
// mirrored eye's line to sp instead (pair 1, where the segment sp -> mirEye meets the
// displacement); the two agree for a displacement in the plane and differ for one off it.
// Both are kept: a window is either ray meeting the render triangles' bounds grown by tol,
// so the pairs over-cover each reading (the safe side). Each pair is a scene leg and an eye
// leg (legs[2k], legs[2k + 1]), cut short where they enter the bounds (short of the surface:
// less tested, more seen); a leg that has no length (its end inside the bounds) gives way to
// the pair's other leg, so a pair is still two segments. Returns the pairs written (0: no
// window), or -1 when sp and the real eye both lie at the bounds: a window with nothing to
// trace, so seen.
int BwVis_DispMirrorPairs( const dvec3 &mins, const dvec3 &maxs, double tol, const dvec3 &sp, const dvec3 &q,
						   const dvec3 &mirEye, const dvec3 &realEye, VisSegment legs[4] )
{
	int n = 0;
	double enter;
	if ( RayEntersBox( realEye, q - realEye, 1e300, mins, maxs, tol, enter ) )
	{
		legs[0].a = sp;
		legs[0].b = q;
		legs[1] = legs[0];
		if ( enter > 1e-9 )
		{
			legs[1].a = realEye + ( q - realEye ) * enter;
			legs[1].b = realEye;
		}
		n = 1;
	}
	if ( RayEntersBox( sp, mirEye - sp, 1.0, mins, maxs, tol, enter ) )
	{
		// w: where sp's line to the mirrored eye enters the bounds; the real eye sees it along
		// realEye -> w, entering the bounds at or before w
		dvec3 w = sp + ( mirEye - sp ) * enter;
		double e2 = 1.0;
		if ( !RayEntersBox( realEye, w - realEye, 1.0, mins, maxs, tol, e2 ) )
			e2 = 1.0;	// w lies on the bounds, so only rounding misses: w itself
		VisSegment scene = { sp, w }, eye = { realEye + ( w - realEye ) * e2, realEye };
		bool sceneLen = enter > 1e-9, eyeLen = e2 > 1e-9;
		if ( !sceneLen && !eyeLen )
			return -1;	// sample and eye both at the bounds: nothing between them to block
		legs[n * 2] = sceneLen ? scene : eye;
		legs[n * 2 + 1] = eyeLen ? eye : scene;
		n++;
	}
	return n;
}

// One sample-to-eye pair (eye: the point traced to; viaEye: the real eye
// behind the mirror pR, or eye itself). On the GPU path its segments are
// queued in t.arcs / t.segs and the result is 0. Returns -1 when the pair cannot
// see (back side, behind the mirror, misses the mirror), 1 for a clear CPU ray.
static int TestPair( int iThread, FaceThread &t, const FaceSample &s, const dvec3 &eye, const dvec3 &viaEye,
					 const VisFace *pR, long long id )
{
	if ( PlayerSkips( t, id ) )
		return -1;	// #149: a cubemap eye, in the search for a player eye
	if ( pR && DDot( pR->n, s.p ) <= pR->d )
		return -1;	// behind the mirror: not in its reflection
	dvec3 d = eye - s.p;
	if ( !t.twoSided && DDot( d, s.n ) <= 0 )
		return -1;	// the sample's back side
	if ( !pR )
	{
		if ( VisGpuQueue() && !t.cpuReplay )
		{
			PushSegment( t, s.p, eye );
			return 0;
		}
		if ( !t.cpuReplay )
			s_Counters[iThread].rays[1]++;
		if ( SegmentBlocked( s.p, eye ) )
			return 0;
		if ( t.trace >= 0 )
		{
			TraceF( t.trace, "  face pass (%s): clear ray to the eye at (%.4f %.4f %.4f) (leaf cluster %d)\n", t.phase, eye.x,
					eye.y, eye.z, dleafs[PointLeaf( eye )].cluster );
			std::vector<dvec3> path;		// the witness ray: the eye, and the face sample it sees
			path.push_back( eye );
			path.push_back( s.p );
			TraceSeenEye( t, "face pass", id, path );
			TraceSegment( t.trace, "sample -> eye", s.p, eye );
		}
		return 1;
	}
	double den = DDot( pR->n, d );
	if ( fabs( den ) < 1e-12 )
		return -1;
	double u = ( pR->d - DDot( pR->n, s.p ) ) / den;
	if ( u <= 0 || u >= 1 )
		return -1;
	dvec3 q = s.p + d * u;
	// (sample leg, eye leg) pairs, any clear one a path: a face mirror's one, sample -> q -> eye;
	// a displacement's from BwVis_DispMirrorPairs
	VisSegment legs[4];
	int n = 1;
	if ( pR->disp )
	{
		n = BwVis_DispMirrorPairs( pR->mins, pR->maxs, MIRROR_TOL, s.p, q, eye, viaEye, legs );
		if ( n < 0 )
		{
			if ( t.trace >= 0 )
				TraceF( t.trace, "  mirror pass (%s): sample and eye (%.4f %.4f %.4f) both at the displacement's bounds\n",
						t.phase, viaEye.x, viaEye.y, viaEye.z );
			return 1;
		}
	}
	else
	{
		// a face mirror's window: q inside its polygon
		if ( !InsidePolygon( *pR, q, MIRROR_TOL ) )
			return -1;
		legs[0].a = s.p;
		legs[0].b = q;
		legs[1].a = q;
		legs[1].b = viaEye;
	}
	if ( n == 0 )
		return -1;
	if ( VisGpuQueue() && !t.cpuReplay )
	{
		for ( int k = 0; k < n * 2; k++ )
			PushSegment( t, legs[k].a, legs[k].b );
		return 0;
	}
	for ( int k = 0; k < n; k++ )
	{
		if ( !t.cpuReplay )
			s_Counters[iThread].rays[2]++;
		const VisSegment &ls = legs[k * 2], &le = legs[k * 2 + 1];
		if ( SegmentBlocked( ls.a, ls.b ) || SegmentBlocked( le.a, le.b ) )
			continue;
		if ( t.trace >= 0 )
		{
			TraceF( t.trace, "  mirror pass (%s): clear path to the eye at (%.4f %.4f %.4f) (leaf cluster %d) through the mirror at "
					"(%.4f %.4f %.4f), pair %d of %d\n", t.phase, viaEye.x, viaEye.y, viaEye.z, dleafs[PointLeaf( viaEye )].cluster,
					q.x, q.y, q.z, k + 1, n );
			// the witness path: the eye -> the legs' inner ends -> the face sample. Anchored at both
			// ends: a displacement pair with a zero-length leg repeats the other leg
			// (BwVis_DispMirrorPairs), so an inner end equal to the point before it, the eye or
			// the sample is dropped.
			std::vector<dvec3> path;
			path.push_back( viaEye );
			const dvec3 *inner[2] = { &le.a, &ls.b };
			for ( int m = 0; m < 2; m++ )
			{
				const dvec3 &v = *inner[m];
				if ( ( v.x == path.back().x && v.y == path.back().y && v.z == path.back().z ) ||
					 ( v.x == viaEye.x && v.y == viaEye.y && v.z == viaEye.z ) ||
					 ( v.x == s.p.x && v.y == s.p.y && v.z == s.p.z ) )
					continue;
				path.push_back( v );
			}
			path.push_back( s.p );
			TraceSeenEye( t, "mirror pass", id, path );
			TraceSegment( t.trace, "sample -> mirror", ls.a, ls.b );
			TraceSegment( t.trace, pR->disp ? "displacement bounds -> eye" : "mirror -> eye", le.a, le.b );
		}
		return 1;
	}
	return 0;
}

// Traces the queued pairs (GpuAnyFree: sliced launches, or the CPU on the same
// double segments after a failed launch, with -vischeck's comparison); true when
// one is clear. The queue is emptied.
static bool FlushPairs( int iThread, FaceThread &t, bool mirror )
{
	if ( t.arcs.empty() )
		return false;
	s_Counters[iThread].rays[mirror ? 2 : 1] += (long long)t.arcs.size();
	bool any = GpuAnyFree( iThread, t, mirror ? 2 : 1 );
	t.arcs.clear();
	t.segs.clear();
	return any;
}

static unsigned long long Mix64( unsigned long long x )
{
	x += 0x9e3779b97f4a7c15ULL;
	x = ( x ^ ( x >> 30 ) ) * 0xbf58476d1ce4e5b9ULL;
	x = ( x ^ ( x >> 27 ) ) * 0x94d049bb133111ebULL;
	return x ^ ( x >> 31 );
}

void BwVis_ConfirmOrder( size_t nS, std::vector<int> &order, size_t &first )
{
	order.clear();
	first = MIN( (size_t)VIS_CONFIRM_FIRST, nS );
	if ( nS <= first )
	{
		for ( size_t k = 0; k < nS; k++ )
			order.push_back( (int)k );
		return;
	}
	// nS > first: the spread picks are more than one apart, so distinct; then every other sample, ascending
	std::vector<unsigned char> picked( nS, 0 );
	for ( size_t j = 0; j < first; j++ )
	{
		const size_t k = (size_t)( ( 2 * (unsigned long long)j + 1 ) * (unsigned long long)nS / ( 2 * (unsigned long long)first ) );
		order.push_back( (int)k );
		picked[k] = 1;
	}
	for ( size_t k = 0; k < nS; k++ )
	{
		if ( !picked[k] )
			order.push_back( (int)k );
	}
}

void BwVis_SweepSlotSamples( const std::vector<FaceSample> &samples, const std::vector<int> &order,
							 const std::vector< std::pair<long long, int> > &tiles, std::vector<double> &out )
{
	const size_t n = order.size() + tiles.size();
	out.resize( n * 6 );
	for ( size_t j = 0; j < n; j++ )
	{
		const FaceSample &s = samples[BwVis_SweepPlaceSample( j, order, tiles )];
		double *o = &out[j * 6];
		o[0] = s.p.x, o[1] = s.p.y, o[2] = s.p.z, o[3] = s.n.x, o[4] = s.n.y, o[5] = s.n.z;
	}
}

int BwVis_SweepRange( int iThread, int slot, const unsigned int *idx, size_t n, size_t place0, size_t place1, size_t maxPairs,
					  bool twoSided, unsigned long long key, std::vector<unsigned long long> *list,
					  const std::function<bool( const BwSweepLaunch & )> &launched )
{
	for ( size_t r0 = place0; r0 < place1; r0 += maxPairs )
	{
		BwSweepLaunch l;
		l.place = r0;
		l.places = MIN( maxPairs, place1 - r0 );
		const size_t piece = MAX( (size_t)1, maxPairs / l.places );
		for ( size_t off = 0; off < n; off += piece )
		{
			l.at = off;
			l.eyes = MIN( piece, n - off );
			l.clear = l.overflow = false;
			l.dropped = 0;
			{
				GpuLaunchLock lock( iThread );
				if ( !BwOptix_SweepTrace( slot, idx + off, (unsigned int)l.eyes, (unsigned int)l.place, (unsigned int)l.places, twoSided,
										  key, l.clear, list, &l.overflow, &l.dropped ) )
					return BW_SWEEP_FAILED;
			}
			if ( launched( l ) )
				return BW_SWEEP_STOPPED;
		}
	}
	return BW_SWEEP_ALL;
}

// The samples a confirmation pairs eyes with (t.confirm): every sample of the
// face, or for a mirror pass those in front of the mirror; and their order (t.order, t.orderFirst).
static void ConfirmSamples( FaceThread &t, int mirror )
{
	const VisFace *pR = mirror >= 0 ? &s_MirrorFace[mirror] : NULL;
	t.confirm.clear();
	for ( size_t k = 0; k < t.samples.size(); k++ )
	{
		if ( !pR || DDot( pR->n, t.samples[k].p ) > pR->d )
			t.confirm.push_back( (int)k );
	}
	BwVis_ConfirmOrder( t.confirm.size(), t.order, t.orderFirst );
}

// The last word before a face is called hidden (#25): the binned tiles pick
// the nearest eye per direction, so an eye that sees the face through a gap
// past nearer, blocked eyes is never tried. Here every eye of t.pts (binned
// or not) is paired with every sample of t.confirm (ConfirmSamples: the whole
// face, or the part in front of the mirror for a mirror pass), so a face that
// one eye of the list sees through one sample cannot end hidden (#196: it used
// to get -eyeconfirm samples per eye, picked by a hash of the eye's rank). The
// pairs go in the confirmation order (BwVis_ConfirmEach: the first
// VIS_CONFIRM_FIRST samples with every eye, then the rest), which decides only
// where a seen face stops. True at the first clear ray.
// -vischeck compares the two paths on the first part only (the volume the confirmation had before
// #196: every pair past it would have it trace the whole confirmation on the CPU as well, as slow as
// -cpuvis); the rest is traced as without -vischeck (t.checkOff). 'firstOnly' (SweepChunk and
// ConfirmStage with -vischeck, whose sweep kernel takes the rest): the first part alone, its pairs added
// to *pTraced and not counted here.
static bool ConfirmPairs( int iThread, FaceThread &t, int mirror, int fi, bool firstOnly = false, long long *pTraced = NULL )
{
	const VisFace *pR = mirror >= 0 ? &s_MirrorFace[mirror] : NULL;
	const size_t nAll = t.confirm.size();
	if ( nAll == 0 || t.pts.empty() )
		return false;
	if ( t.order.size() != nAll )
		Error( "bspwalk: the confirmation order has %d samples, the confirmation %d\n", (int)t.order.size(), (int)nAll );
	const size_t nS = firstOnly ? t.orderFirst : nAll;	// the walk's places: [0, orderFirst) is its first part either way
	// early exits between flushes; GpuAnyFree slices each flush to VIS_GPU_BATCH
	const size_t FLUSH = 1 << 18;
	if ( pR )
		LiveAdd( Live( iThread ).mirrorPairs, (long long)t.pts.size() * (long long)nS );
	t.arcs.clear();
	t.segs.clear();
	long long traced = 0;
	const bool seen = BwVis_ConfirmEach(
		t.pts.size(), t.order.data(), t.orderFirst, nS,
		[&]( size_t i, size_t k ) -> bool {
			traced++;
			const dvec3 &viaEye = pR ? t.via[i] : t.pts[i];
			if ( TestPair( iThread, t, t.samples[t.confirm[k]], t.pts[i], viaEye, pR, t.ids[i] ) == 1 )
				return true;
			// a pair's segments are queued in one call: a flush never splits one
			return t.arcs.size() >= FLUSH && FlushPairs( iThread, t, pR != NULL );
		},
		// the end of a part: what is queued is traced before the next part's pairs; -vischeck compares
		// the first part's only
		[&]() -> bool {
			const bool any = FlushPairs( iThread, t, pR != NULL );
			t.checkOff = true;
			return any;
		} );
	t.checkOff = false;
	t.arcs.clear();
	t.segs.clear();
	if ( pTraced )
		*pTraced += traced;
	// #196: every pair made and none clear: the pairs counted against every eye with every sample
	if ( !seen && !t.cpuReplay && !firstOnly )
		PairStatsAdd( fi, mirror, (long long)t.pts.size(), (long long)nS, traced );
	return seen;
}

//-----------------------------------------------------------------------------
// The sweep kernel's pairs (__raygen__sweep, #35, #176): the candidate sweep's chunks (SweepChunk) and
// the face pass's stage D, its binned tile levels and its confirmation (FaceTraceOne's direct pass;
// mirror passes stay on the arc kernel). The kernel makes each pair's back-face test and segment as
// TestPair and the arc kernel do, and drops only pairs the CPU re-check surely blocks (#141), so the
// verdicts are theirs.
//-----------------------------------------------------------------------------
// The kernel's listed clear pairs are checked against the one-way occluders this many at a time.
static const size_t SWEEP_PAIR_WINDOW = 1 << 18;
// The most pairs (eyes x rays) one sweep kernel launch makes: within OptiX's launch size (2^30) and,
// with the CPU re-check on, under BW_SWEEP_OUT_CAP, so a launch's list of clear pairs is always whole.
static const size_t SWEEP_LAUNCH_PAIRS = (size_t)BW_SWEEP_OUT_CAP - 1;
// #176, BSPWALK_DEBUG with BSPWALK_DROP_AUDIT=N: about one in N of the pairs the sweep filter drops
// (BwOptix_SweepAudit) re-checked on the CPU without DirBlocked's fast path; one found free is a bug
// in the filter's proof (bw_sweepdir.h) and is named in a Warning
static unsigned int s_AuditEvery = 0;
static std::atomic<long long> s_AuditChecked( 0 ), s_AuditFree( 0 );
static std::atomic<int> s_AuditWarned( 0 );
static std::atomic<bool> s_bSlotWarned;		// a stage D slot upload failed: warned once a run

// The sample at a place of the slot a launch reads (BwVis_SweepPlaceSample). A direct pass's
// confirmation samples are every sample of the face, so t.order indexes t.samples.
static inline const FaceSample &SweepPlaceSample( const FaceThread &t, size_t place )
{
	return t.samples[BwVis_SweepPlaceSample( place, t.order, t.tiles )];
}

// #176, BSPWALK_DROP_AUDIT: re-checks the dropped pairs launch l listed (BW_SWEEP_AUDIT_BIT) as
// SweepPairs re-checks a listed pair, but with the real rule alone (no DirBlocked fast path, which takes
// the filter's word), and leaves only the other pairs in the list. eyeAt( i ): where the eye idx[i] is.
template <class EyeAt>
static void SweepAudit( int fi, FaceThread &t, const BwSweepLaunch &l, const EyeAt &eyeAt )
{
	size_t w = 0;
	long long checked = 0, found = 0;
	for ( size_t q = 0; q < t.sweepPairs.size(); q++ )
	{
		const unsigned long long pr = t.sweepPairs[q];
		if ( !( pr & BW_SWEEP_AUDIT_BIT ) )
		{
			t.sweepPairs[w++] = pr;
			continue;
		}
		size_t i, place;
		l.Decode( pr, i, place );
		const dvec3 a = SweepPlaceSample( t, place ).p, b = eyeAt( i );
		checked++;
		if ( !DirBlocked( b, a, false ) && !RealBlocked( a, b ) )
		{
			found++;
			if ( s_AuditWarned.fetch_add( 1 ) < 10 )
				Warning( "bspwalk: BSPWALK_DROP_AUDIT: face %d: a pair the sweep's one-way filter dropped is free on the CPU: eye "
						 "(%.6f %.6f %.6f), sample (%.6f %.6f %.6f) (#176)\n", fi, b.x, b.y, b.z, a.x, a.y, a.z );
		}
	}
	t.sweepPairs.resize( w );
	s_AuditChecked += checked;
	s_AuditFree += found;
}

enum { SWEEP_NONE, SWEEP_SEEN, SWEEP_UNDONE };
// The kernel over the places [j0, j1) of 'slot' with the eyes idx[0, n), eyeAt( i ) the position of
// idx[i] (BwVis_SweepRange). With something to re-check (HasClearRecheck: the one-way occluders, the
// real brushes at their margin) a launch lists its clear pairs and only they can be free.
// SWEEP_SEEN: a clear pair. SWEEP_NONE: every pair launched and none clear. SWEEP_UNDONE: a launch
// failed (the GPU is latched off) or a list overflowed, so not every pair is tested: the caller tests
// the same pairs another way. Adds the pairs launched to 'traced', and each eye of idx once to *pEyes
// (unless NULL), as its first launch reaches it.
template <class EyeAt>
static int SweepPairs( int iThread, FaceThread &t, int fi, int slot, const unsigned int *idx, size_t n, size_t j0, size_t j1,
					   const EyeAt &eyeAt, long long &traced, long long *pEyes )
{
	// The one-way filter (SweepDirSetup) leaves out of the list, and out of 'clear', only pairs the
	// re-check below surely blocks, and the answer is an OR over the pairs: the same with or without them,
	// in any order.
	const bool listing = HasClearRecheck();
	bool seen = false, overflow = false;
	const int ran = BwVis_SweepRange(
		iThread, slot, idx, n, j0, j1, SWEEP_LAUNCH_PAIRS, t.twoSided, (unsigned long long)fi << 32, listing ? &t.sweepPairs : NULL,
		[&]( const BwSweepLaunch &l ) -> bool {
			// not reached: a launch lists at most SWEEP_LAUNCH_PAIRS pairs, under the cap
			if ( l.overflow )
			{
				overflow = true;
				return true;
			}
			if ( listing && s_AuditEvery && !t.sweepPairs.empty() )
				SweepAudit( fi, t, l, eyeAt );
			const long long pairs = (long long)l.eyes * (long long)l.places;
			traced += pairs;
			s_Counters[iThread].rays[1] += pairs;
			if ( pEyes && l.place == j0 )
				*pEyes += (long long)l.eyes;
			s_Counters[iThread].sweepDropped += (long long)l.dropped;
			LiveAdd( Live( iThread ).sweepPairs, pairs );
			LiveAdd( Live( iThread ).sweepDropped, (long long)l.dropped );
			seen = l.clear;
			if ( !listing || !l.clear )
				return seen;
			s_Counters[iThread].sweepListed += (long long)t.sweepPairs.size();
			LiveAdd( Live( iThread ).sweepListed, (long long)t.sweepPairs.size() );
			// #114: the kernel listed its clear pairs; only they can be free, and only those the one-way
			// occluders let through are. A listed pair is an eye of the launch with a place of the slot, its
			// segment the one TestPair queues. A window at a time: the segments stay small and the first free
			// one ends the face. An OR over the pairs, so the windows give the answer the whole list does.
			seen = false;
			for ( size_t w = 0; w < t.sweepPairs.size() && !seen; w += SWEEP_PAIR_WINDOW )
			{
				const size_t wEnd = MIN( t.sweepPairs.size(), w + SWEEP_PAIR_WINDOW );
				t.segs.clear();
				for ( size_t q = w; q < wEnd; q++ )
				{
					size_t i, place;
					l.Decode( t.sweepPairs[q], i, place );
					VisSegment seg = { SweepPlaceSample( t, place ).p, eyeAt( i ) };
					t.segs.push_back( seg );
				}
				t.blocked.assign( t.segs.size(), 0 );
				seen = DirFreeGroups( iThread, t, 1 );
			}
			t.segs.clear();
			// FaceThread storage is static: a long list must not keep its memory for the run
			if ( t.sweepPairs.capacity() > SWEEP_PAIR_WINDOW )
				std::vector<unsigned long long>().swap( t.sweepPairs );
			return seen;
		} );
	if ( ran == BW_SWEEP_FAILED )
	{
		GpuLaunchFailed( iThread );
		return SWEEP_UNDONE;
	}
	return overflow ? SWEEP_UNDONE : seen ? SWEEP_SEEN : SWEEP_NONE;
}

// A direct pass's confirmation through the kernel, in BwVis_ConfirmEach's order: every eye with the
// first part of the samples, then every eye with the rest. With -vischeck the first part went through
// ConfirmPairs (compared): the rest only. *pEyes: the eyes of the first part's launches (SweepPairs).
template <class EyeAt>
static int SweepConfirmation( int iThread, FaceThread &t, int fi, int slot, const unsigned int *idx, size_t n, const EyeAt &eyeAt,
							  long long &traced, long long *pEyes )
{
	int r = SWEEP_NONE;
	for ( int part = s_bVisCheck ? 1 : 0; part < 2 && r == SWEEP_NONE; part++ )
	{
		r = SweepPairs( iThread, t, fi, slot, idx, n, part ? t.orderFirst : 0, part ? t.confirm.size() : t.orderFirst, eyeAt, traced,
						part ? NULL : pEyes );
	}
	return r;
}

// #176: may stage D send this face's pairs through the kernel now? On the face's first use it fills slot
// iThread: the candidate eyes (t.pts, float store positions, so the cast is exact) and the samples twice,
// in the confirmation order and then in tile order (BwVis_SweepSlotSamples). No outside FaceTraceOne, in
// the -traceface replay, under -cpuvis or -visgpusim, with the GPU latched off, and for a face whose
// slot cannot be uploaded: that one stays on the arc kernel (the GPU is not latched off).
static bool StageSlotReady( int iThread, FaceThread &t )
{
	if ( t.stageSlot == SLOT_OFF || t.cpuReplay || !VisGpuQueue() || s_bVisSim )
		return false;
	if ( t.stageSlot == SLOT_WANTED )
	{
		ConfirmSamples( t, -1 );
		std::vector<double> samples;
		BwVis_SweepSlotSamples( t.samples, t.order, t.tiles, samples );
		std::vector<float> eyes( t.pts.size() * 3 );
		for ( size_t i = 0; i < t.pts.size(); i++ )
		{
			for ( int a = 0; a < 3; a++ )
				eyes[i * 3 + a] = (float)t.pts[i][a];
		}
		bool ok;
		{
			GpuLaunchLock lock( iThread );
			ok = BwOptix_SweepSamples( iThread, samples.data(), (unsigned int)( samples.size() / 6 ) ) &&
				 BwOptix_SweepSlotEyes( iThread, eyes.data(), (unsigned int)t.pts.size() );
		}
		t.stageSlot = ok ? SLOT_UP : SLOT_FAILED;
		if ( !ok && !s_bSlotWarned.exchange( true ) )
			Warning( "bspwalk: the GPU cannot hold a face's eyes and samples; such faces trace through the arc kernel (slower)\n" );
	}
	return t.stageSlot == SLOT_UP;
}

// #176: the binned tile level t.tileEyes over the samples t.tiles[a .. b) through the kernel: the slot's
// tile places, with the level's eyes less the cubemap eyes of a search for a player eye (#149).
static int SweepTileLevel( int iThread, FaceThread &t, int fi, size_t a, size_t b )
{
	t.stageIdx.clear();
	for ( size_t e = 0; e < t.tileEyes.size(); e++ )
	{
		if ( !PlayerSkips( t, t.tileEyes[e].id ) )
			t.stageIdx.push_back( (unsigned int)t.tileEyes[e].at );
	}
	const size_t nS = t.samples.size();
	long long traced = 0;
	return SweepPairs( iThread, t, fi, iThread, t.stageIdx.data(), t.stageIdx.size(), BwVis_SweepTilePlace( nS, a ),
					   BwVis_SweepTilePlace( nS, b ), [&t]( size_t i ) { return t.pts[t.stageIdx[i]]; }, traced, NULL );
}

// #176: a direct pass's confirmation (ConfirmPairs' pairs): through the kernel when the face's slot is
// up (with -vischeck its first part through ConfirmPairs, compared, and the rest through the kernel, as
// SweepChunk does), else, or when a launch fails, ConfirmPairs. Neither path touches t.pts or t.ids.
static bool ConfirmStage( int iThread, FaceThread &t, int fi )
{
	if ( t.pts.empty() || !StageSlotReady( iThread, t ) )
		return ConfirmPairs( iThread, t, -1, fi );
	long long traced = 0;
	if ( s_bVisCheck && ConfirmPairs( iThread, t, -1, fi, true, &traced ) )
		return true;
	// every candidate, less the cubemap eyes in a search for a player eye (#149)
	t.stageIdx.clear();
	long long skipped = 0;
	for ( size_t i = 0; i < t.pts.size(); i++ )
	{
		if ( PlayerSkips( t, t.ids[i] ) )
			skipped++;
		else
			t.stageIdx.push_back( (unsigned int)i );
	}
	const int r = SweepConfirmation( iThread, t, fi, iThread, t.stageIdx.data(), t.stageIdx.size(),
									 [&t]( size_t i ) { return t.pts[t.stageIdx[i]]; }, traced, NULL );
	if ( r == SWEEP_UNDONE )
		return ConfirmPairs( iThread, t, -1, fi );
	if ( r == SWEEP_NONE )
	{
		// #196: the skipped eyes' pairs count as handed out, as ConfirmPairs counts them (its walk, or the
		// first part above, has counted theirs up to where the kernel starts)
		const size_t nS = t.confirm.size(), from = s_bVisCheck ? t.orderFirst : 0;
		PairStatsAdd( fi, -1, (long long)t.pts.size(), (long long)nS, traced + skipped * (long long)( nS - from ) );
	}
	return r == SWEEP_SEEN;
}

// Tests the samples tile by tile against the binned points; true at the first
// clear ray. A tile that finds none tries again with twice the bins over the
// eyes it has not tried, up to binLevels times. Then the confirmation, unless
// 'confirm' is false: t.pts is then a thinned set and the candidate sweep
// (RunSweep, SweepThroughMirror) confirms over every candidate instead. mirror >= 0: points are mirrored eyes behind
// s_Reflective[mirror], and the pairs go through the arc kernel (ConfirmPairs); else both the tile levels
// and the confirmation go through the sweep kernel (SweepTileLevel, ConfirmStage, #176) when
// StageSlotReady; with -vischeck the levels stay on the arc path.
static bool TraceTiles( int iThread, FaceThread &t, int mirror, int fi, bool confirm )
{
	// bspwalk.cpp clamps both options; the limits are repeated here because the shift below is
	// undefined for a level count past 63. Bins per axis stay within 1024 (bins * bins within
	// int): the doubled levels are trimmed to that, and the first level is at most VIS_MAX_BINS.
	int bins0 = MAX( 1, MIN( VIS_MAX_BINS, s_pVisOpts->bins ) );
	int levels = MAX( 1, MIN( VIS_MAX_BIN_LEVELS, s_pVisOpts->binLevels ) );
	while ( levels > 1 && ( (long long)bins0 << ( levels - 1 ) ) > 1024 )
		levels--;
	const VisFace *pR = mirror >= 0 ? &s_MirrorFace[mirror] : NULL;
	t.phase = "binned tiles";
	for ( size_t a = 0; a < t.tiles.size(); )
	{
		size_t b = a;
		dvec3 c( 0, 0, 0 );
		while ( b < t.tiles.size() && t.tiles[b].first == t.tiles[a].first )
		{
			c += t.samples[t.tiles[b].second].p;
			b++;
		}
		c = c * ( 1.0 / ( b - a ) );
		t.used.assign( t.pts.size(), 0 );
		int unused = (int)t.pts.size();
		for ( int level = 0; level < levels && unused > 0; level++ )
		{
			BinEyes( c, t.pts, mirror >= 0 ? &t.via : NULL, t.ids, bins0 << level, t.used, unused, t.tileEyes );
			// every pair of this tile level (GPU: in one launch)
			t.arcs.clear();
			t.segs.clear();
			if ( pR )
				LiveAdd( Live( iThread ).mirrorPairs, (long long)( b - a ) * (long long)t.tileEyes.size() );
			// #176: a direct pass's level through the sweep kernel; with -vischeck it stays on the arc path,
			// which compares. A level the kernel leaves undone (a failed launch) is tested below, pair for pair.
			if ( mirror < 0 && !s_bVisCheck && StageSlotReady( iThread, t ) )
			{
				const int r = SweepTileLevel( iThread, t, fi, a, b );
				if ( r == SWEEP_SEEN )
					return true;
				if ( r == SWEEP_NONE )
					continue;
			}
			for ( size_t k = a; k < b; k++ )
			{
				const FaceSample &s = t.samples[t.tiles[k].second];
				for ( size_t e = 0; e < t.tileEyes.size(); e++ )
				{
					if ( TestPair( iThread, t, s, t.tileEyes[e].p, t.tileEyes[e].viaEye, pR, t.tileEyes[e].id ) == 1 )
						return true;
				}
			}
			if ( FlushPairs( iThread, t, pR != NULL ) )
				return true;
		}
		a = b;
	}
	if ( !confirm )
		return false;
	t.phase = "confirmation pairs";
	ConfirmSamples( t, mirror );
	if ( !( mirror < 0 ? ConfirmStage( iThread, t, fi ) : ConfirmPairs( iThread, t, mirror, fi ) ) )
		return false;
	if ( !t.cpuReplay && !t.playerPass )
		s_Counters[iThread].confirmHits++;
	return true;
}

// Eyes per chunk of a candidate sweep (the block sweep's launches and ConfirmPairs calls, and the
// mirror sweep's CandidateChunk): memory stays bounded and a clear pair ends a face early.
static const size_t SWEEP_CHUNK = 1 << 18;

// #140: the sweep through a capped face mirror skips whole eye runs whose eyes' images cannot reach
// the face through the mirror's window, without changing a pair. Measured on fightspace3, the pairs
// it paired one by one were about 2.8e10 per batch, of which 26,860 queued a segment: nearly every
// one failed TestPair's window test (q inside the polygon grown by MIRROR_TOL). For a run to be
// skipped, every pair it could make has to fail that test. (Before #196 the hashed sample choice of
// every later eye also had to stay the same, which took the run's exact kept count for the ranks; the
// confirmation now pairs every eye with every sample, so the ranks below are only kept for -selftest's
// pair lists and nothing that decides a pair reads them.)
//
// The eyes a run keeps lie in its tile box (TileBox: the exact min and max of the tile's float
// samples, so it holds every eye of every run in the tile) and in front of the mirror. Eye tiles can
// be tall (fightspace3's span the map's height), so most of them cross a water plane; the box is cut
// to its part in front of the mirror before the image and window tests (MirrorFrontBox): along each
// axis whose normal component is not small, the plane's inequality bounds that coordinate by the
// box's range on the other two, widened outward by 1e-9 * (1 + |box| + |R.d|) / |n_a|, past the
// rounding of that bound; a kept eye's height over the plane is at least 1e-6 less its rounding, so
// it lies in the cut box. For a level plane only the height is bounded, so the cut box is the box's
// part above (or below) the plane, give or take that slack; a tilted one is cut on each axis it leans on.
//
// Why a skipped run holds no passing pair (MirrorWindowMayPass). A pair is a confirm sample s (in
// t.confirm, so in the box C of those samples) and a kept eye e of the run (in the cut box), traced
// to its image m. TestPair's q is where segment s-m crosses the plane R.n . x = R.d. The image of a
// box is the hull of its mirrored corners (reflection is affine), so s-m lies in the hull of V, the
// 8 corners of C and the 8 mirrored corners of the cut box, and q lies in that hull's cut by the
// plane. That cut is a convex polygon whose vertices are corners on the plane and the crossings of
// corner pairs on opposite sides. If all those points lie more than MIRROR_TOL past one edge line
// of the polygon (InsideWinding's test: the same edge normal, the same start point), so does all of
// the cut, so every q fails that edge and every pair is -1: nothing is queued and nothing is clear.
// Float against double: the eyes are floats, exact in double; everything else is double with
// rounding. The cut is taken as a slab |h| <= epsH, not the plane, so a corner whose side a rounded
// h gets wrong still counts (epsH is 1e8 times the rounding of h); a crossing made from two corners
// less than epsH apart in h is not computed (it lies on their segment, and both corners are then
// within 2 epsH of the plane and are kept as points themselves). The margin past the edge adds to
// MIRROR_TOL: 1e-3, plus 1e-7 of V's extent for a crossing's rounded position, plus 1e-12 * |V| *
// (1 + extent / denMin) for TestPair's own rounding of m and of q = s + (m - s) u, which grows as
// the pair grazes the mirror (|den| = h(s) + depth(m) >= denMin: the least height of a confirm
// sample over the mirror plus half the 1e-6 every kept eye is in front of it, the other half
// left for the rounding of that height and of the image's depth). Those factors are
// thousands of times the double rounding they cover, and the margin is far below a tile's size, so
// it costs no cull that matters.
//
// Why the kept count of a skipped run is exact (MirrorRunDecide). An eye is kept when it is a
// candidate (its bucket's BucketSide is 1, or EyeInFront of the mirror face), in front of the mirror
// (R.n . p > R.d + 1e-6) and, when the face culls, its image in front of the face. The first two are
// dot products of the plane normal with the float eye, summed in the same order as the per-eye test:
// rounding is monotone, so the tile box's lo and hi bound every eye's value (BucketSide's argument),
// and 'all' or 'none' from them is what each eye would answer. The image test is not one dot product
// (MirrorPoint first), so its bound, of the exact affine form f.n . e - 2 (f.n . R.n) (R.n . e - R.d)
// over the cut box (which holds every eye the first two keep), widens by 1e-10 * (1 + |box| + |R.d|
// + |f.d|), past a thousand times its rounding. A run any test decides 'none' keeps no eye. When the
// image test says 'all', the run keeps exactly the eyes that pass the first two: every eye when both
// say 'all', else the mirror's own count of them (MirrorFrontCountsOf: the same for every face, so
// counted once per mirror and eye store). Any other run is counted eye by eye with the old
// expressions (MirrorRunKept). The run's eyes then take the ranks they had: kept counts all eyes
// before them in the candidate order.
struct MirrorWindow
{
	bool none;					// no confirm sample: no run can make a pair
	dvec3 c[8];					// the corners of the box of the confirm samples
	std::vector<dvec3> a, m;	// per edge of the mirror's polygon with a normal: its start and InsideWinding's normal
	std::vector<double> len;	// ... and that normal's length
	double denMin;				// TestPair's |den| for any confirm sample and kept eye is at least this
	// The linear window test (MirrorLinBoxMayPass, MirrorLinEyeMayPass), valid when every corner of
	// the confirm box lies above the mirror plane (lin). Per edge e and corner i (8 per edge), on the
	// real eye p: L(p) = la . p + lb, and L(p) > lt says that corner's projection from p's image onto
	// the plane lies past edge e by the margin. Why: the comment above MirrorLinSetup.
	bool lin;
	double linBound;	// the forms' margins hold for an eye with every coordinate within this (MirrorLinSetup)
	std::vector<dvec3> la;
	std::vector<double> lb, lt;
};

// The window test of a kept eye's image m, or of a box of them, by linear forms (#176). TestPair's q
// for a confirm sample s and m is where segment s-m crosses the plane: the projection of s from m
// onto it. With every corner c_i of the confirm box C above the plane (height h_i > 0) and m below it
// (a kept eye is in front of the mirror, so its image is behind: h_m < 0), the projection of C from m
// is the hull of the corners' projections q_i, so every q lies past a window edge (normal m_e, start
// a_e, InsideWinding's) by the margin when every q_i does. With D_i = h_i - h_m > 0, q_i D_i =
// m h_i - c_i h_m, so
//   D_i (m_e . (q_i - a_e) - margin |m_e|) = m_e . m h_i - (m_e . c_i) h_m - K (h_i - h_m),
// K = m_e . a_e + margin |m_e|, is linear in m (h_m = R.n . m - R.d) and, through the reflection m =
// p - 2 (R.n . p - R.d) R.n, in the real eye p: L_i(p). An eye is never paired when, for some edge,
// every L_i(p) > 0: each of its pairs would fail TestPair's window test. A box of eyes: the least of a
// linear form over a box is at a corner, taken axis by axis. The margin is the hull test's (MIRROR_TOL,
// 1e-3, and TestPair's own rounding of m and of q, which grows as a pair grazes the plane), with the
// extent and magnitude bounded by 'world' (every eye's coordinates are within it) instead of a box's;
// L is compared with lt, 1e-10 of the sum of the magnitudes of its terms, a million times the double
// rounding of the forms and of their use. Against the hull test (MirrorHullMayPass) it needs no
// crossings: about 3 multiply-adds per corner and edge, where the hull test computes up to 128
// crossings (fightspace3: about 75 ns an eye in the sweep through a capped mirror, most of the time).
static void MirrorLinSetup( const VisFace &R, double world, MirrorWindow &mw )
{
	mw.lin = false;
	mw.la.clear();
	mw.lb.clear();
	mw.lt.clear();
	if ( mw.none )
		return;
	double hc[8], Mc = fabs( R.d );
	for ( int i = 0; i < 8; i++ )
	{
		hc[i] = DDot( R.n, mw.c[i] ) - R.d;
		Mc = MAX( Mc, MAX( fabs( mw.c[i].x ), MAX( fabs( mw.c[i].y ), fabs( mw.c[i].z ) ) ) );
	}
	for ( int i = 0; i < 8; i++ )
	{
		if ( hc[i] <= 1e-6 * ( 1.0 + Mc ) )
			return;	// a corner on or below the plane: the hull test only
	}
	// W bounds every coordinate of a sample, an eye and an image when the eye is within MAX(world, Mc);
	// an eye or box outside that (a tile the cached world did not see) takes the hull test instead
	mw.linBound = MAX( world, Mc );
	const double W = 3.0 * mw.linBound;
	const double margin = MIRROR_TOL + 1e-3 + 1e-12 * ( 1.0 + W ) * ( 1.0 + 2.0 * W / mw.denMin );
	const dvec3 &n = R.n;
	for ( size_t e = 0; e < mw.m.size(); e++ )
	{
		const dvec3 &me = mw.m[e];
		const double K = DDot( me, mw.a[e] ) + margin * mw.len[e];
		for ( int i = 0; i < 8; i++ )
		{
			const double mc = DDot( me, mw.c[i] );
			const dvec3 A = me * hc[i] + n * ( K - mc );
			const double B = ( mc - K ) * R.d - K * hc[i];
			const double an = DDot( A, n );
			const dvec3 Ap = A - n * ( 2.0 * an );
			const double Bp = B + 2.0 * R.d * an;
			const double mag = ( fabs( Ap.x ) + fabs( Ap.y ) + fabs( Ap.z ) + fabs( A.x ) + fabs( A.y ) + fabs( A.z ) ) * W + fabs( Bp ) +
							   fabs( B ) + fabs( K ) * ( fabs( hc[i] ) + W ) + fabs( mc ) * W;
			mw.la.push_back( Ap );
			mw.lb.push_back( Bp );
			mw.lt.push_back( 1e-10 * mag );
		}
	}
	mw.lin = true;
}

// May a pair of a confirm sample and a kept eye in the real-eye box b (min x y z, max x y z) be in the
// window? False only when, for some edge, every corner's form is past it over the whole box.
static bool MirrorLinBoxMayPass( const MirrorWindow &mw, const double *b )
{
	for ( int a = 0; a < 6; a++ )
	{
		if ( fabs( b[a] ) > mw.linBound )
			return true;	// outside the forms' bound: no claim
	}
	const size_t nE = mw.m.size();
	for ( size_t e = 0; e < nE; e++ )
	{
		bool past = true;
		for ( int i = 0; i < 8 && past; i++ )
		{
			const size_t k = e * 8 + i;
			const dvec3 &A = mw.la[k];
			double least = mw.lb[k];
			least += A.x * ( A.x > 0 ? b[0] : b[3] );
			least += A.y * ( A.y > 0 ? b[1] : b[4] );
			least += A.z * ( A.z > 0 ? b[2] : b[5] );
			past = least > mw.lt[k];
		}
		if ( past )
			return false;
	}
	return true;
}

// The same for one kept eye e. 'hint': the edge that last ruled an eye out, tried first (eyes in a
// chunk lie close together).
static bool MirrorLinEyeMayPass( const MirrorWindow &mw, const float *e, size_t &hint )
{
	const size_t nE = mw.m.size();
	const double x = e[0], y = e[1], z = e[2];
	if ( fabs( x ) > mw.linBound || fabs( y ) > mw.linBound || fabs( z ) > mw.linBound )
		return true;	// outside the forms' bound: no claim (the caller pairs it)
	for ( size_t t = 0; t < nE; t++ )
	{
		const size_t ed = ( hint + t ) % nE;
		bool past = true;
		for ( int i = 0; i < 8 && past; i++ )
		{
			const size_t k = ed * 8 + i;
			const dvec3 &A = mw.la[k];
			past = A.x * x + A.y * y + A.z * z + mw.lb[k] > mw.lt[k];
		}
		if ( past )
		{
			hint = ed;
			return false;
		}
	}
	return true;
}

// samples, confirm: t.samples and t.confirm (ConfirmSamples); world: every eye's coordinates are
// within it (MirrorLinSetup).
static void MirrorLinSetup( const VisFace &R, double world, MirrorWindow &mw );
static void MirrorWindowSetup( const std::vector<FaceSample> &samples, const std::vector<int> &confirm, const VisFace &R,
							   double world, MirrorWindow &mw )
{
	mw.none = confirm.empty();
	mw.lin = false;
	mw.a.clear();
	mw.m.clear();
	mw.len.clear();
	if ( mw.none )
		return;
	dvec3 lo( 1e300, 1e300, 1e300 ), hi( -1e300, -1e300, -1e300 );
	double hs = 1e300;
	for ( size_t k = 0; k < confirm.size(); k++ )
	{
		const dvec3 &p = samples[confirm[k]].p;
		lo = DMin( lo, p );
		hi = DMax( hi, p );
		hs = MIN( hs, DDot( R.n, p ) - R.d );
	}
	for ( int i = 0; i < 8; i++ )
		mw.c[i] = dvec3( ( i & 1 ) ? hi.x : lo.x, ( i & 2 ) ? hi.y : lo.y, ( i & 4 ) ? hi.z : lo.z );
	// a kept eye is more than 1e-6 in front by a rounded height; half of that is certain (#140)
	mw.denMin = MAX( hs, 0.0 ) + 0.5e-6;
	// the edges InsideWinding tests, the same expressions
	const int n = (int)R.w.size();
	for ( int i = 0; i < n; i++ )
	{
		const dvec3 &a = R.w[i];
		const dvec3 &b = R.w[( i + 1 ) % n];
		dvec3 m = DCross( b - a, R.n );
		double len = DLength( m );
		if ( len < 1e-12 )
			continue;
		mw.a.push_back( a );
		mw.m.push_back( m );
		mw.len.push_back( len );
	}
	MirrorLinSetup( R, world, mw );
}

// The test of MirrorWindowMayPass and MirrorEyeMayPass: v holds the 8 corners of the confirm
// samples' box, then nv - 8 points whose hull holds every image paired (8 mirrored box corners, or one
// image). False only when no pair of a confirm sample and such an image crosses the mirror's plane in
// its window (why: the #140 comment above MirrorWindow).
static bool MirrorHullMayPass( const MirrorWindow &mw, const VisFace &R, const dvec3 *v, int nv )
{
	double h[16];
	double M = fabs( R.d );
	dvec3 lo = v[0], hi = v[0];
	for ( int i = 0; i < nv; i++ )
	{
		h[i] = DDot( R.n, v[i] ) - R.d;
		lo = DMin( lo, v[i] );
		hi = DMax( hi, v[i] );
		M = MAX( M, MAX( fabs( v[i].x ), MAX( fabs( v[i].y ), fabs( v[i].z ) ) ) );
	}
	const double extent = DLength( hi - lo );
	const double epsH = 1e-7 * ( 1.0 + M );
	const double margin = MIRROR_TOL + 1e-3 + 1e-7 * extent + 1e-12 * ( 1.0 + M ) * ( 1.0 + extent / mw.denMin );
	// the vertices of the hull of v cut by the slab |h| <= epsH
	dvec3 x[16 + 2 * 64];
	int nx = 0;
	for ( int i = 0; i < nv; i++ )
	{
		if ( fabs( h[i] ) <= 2.0 * epsH )
			x[nx++] = v[i];
	}
	for ( int s = 0; s < 2; s++ )
	{
		const double L = s ? -epsH : epsH;
		for ( int i = 0; i < nv; i++ )
		{
			if ( h[i] <= L )
				continue;
			for ( int j = 0; j < nv; j++ )
			{
				if ( h[j] >= L || h[i] - h[j] < epsH )
					continue;
				x[nx++] = v[i] + ( v[j] - v[i] ) * ( ( h[i] - L ) / ( h[i] - h[j] ) );
			}
		}
	}
	if ( !nx )
		return false;
	for ( size_t e = 0; e < mw.m.size(); e++ )
	{
		double least = 1e300;
		for ( int k = 0; k < nx && least > margin; k++ )
			least = MIN( least, DDot( mw.m[e], x[k] - mw.a[e] ) / mw.len[e] );
		if ( least > margin )
			return false;
	}
	return true;
}

// Can a pair of a confirm sample and an eye in the box b (MirrorFrontBox) reach the face through mirror R's
// window? False only when none can (why: the #140 comment above MirrorWindow).
static bool MirrorWindowMayPass( const MirrorWindow &mw, const VisFace &R, const double *b )
{
	if ( mw.none )
		return false;
	if ( mw.lin )
		return MirrorLinBoxMayPass( mw, b );
	dvec3 v[16];
	for ( int i = 0; i < 8; i++ )
	{
		v[i] = mw.c[i];
		v[8 + i] = MirrorPoint( dvec3( b[( i & 1 ) ? 3 : 0], b[( i & 2 ) ? 4 : 1], b[( i & 4 ) ? 5 : 2] ), R.n, R.d );
	}
	return MirrorHullMayPass( mw, R, v, 16 );
}

// The same for one kept eye of a paired run, by its image img (MirrorEyeKept's, the point TestPair
// pairs): the box of the eyes shrunk to one point, so its image's hull is img itself. A paired run's
// box only says that some of its eyes may pair in the window; most do not (a tall eye tile crosses the
// whole cone of the window). An eye this says no for is not paired: each of its pairs would be -1 at
// TestPair's window test, before anything is queued (#176's mirror sweep: on fightspace3, 21 billion
// pairs a level, about 87 ns each, nearly all failing that test). It keeps its rank.
static bool MirrorEyeMayPass( const MirrorWindow &mw, const VisFace &R, const dvec3 &img )
{
	if ( mw.none )
		return false;
	dvec3 v[9];
	for ( int i = 0; i < 8; i++ )
		v[i] = mw.c[i];
	v[8] = img;
	return MirrorHullMayPass( mw, R, v, 9 );
}

// BucketSide's test on the box b (the same expressions, the same term order).
static int MirrorBoxSide( const dvec3 &pn, double pd, const float *b )
{
	double lo = 0, hi = 0;
	for ( int a = 0; a < 3; a++ )
	{
		double n = pn[a];
		lo += n * ( n > 0 ? b[a] : b[3 + a] );
		hi += n * ( n > 0 ? b[3 + a] : b[a] );
	}
	if ( lo > pd + 2e-6 )
		return 1;
	if ( hi <= pd )
		return 0;
	return 2;
}

// The tile box b cut to its part in front of mirror R (out: min x y z, max x y z), which holds every
// eye of b in front of it (the #140 comment above MirrorWindow). False when that part is empty.
static bool MirrorFrontBox( const VisFace &R, const float *b, double *out )
{
	double M = fabs( R.d );
	for ( int a = 0; a < 6; a++ )
	{
		out[a] = b[a];
		M = MAX( M, fabs( (double)b[a] ) );
	}
	const double slack = 1e-9 * ( 1.0 + M );
	for ( int a = 0; a < 3; a++ )
	{
		const double na = R.n[a];
		if ( fabs( na ) < 1e-3 )
			continue;
		// the most the other two axes can add to R.n . x
		double rest = 0;
		for ( int c = 0; c < 3; c++ )
		{
			if ( c != a )
				rest += MAX( R.n[c] * out[c], R.n[c] * out[3 + c] );
		}
		// R.n . x > R.d: na * x_a > R.d - rest
		const double bound = ( R.d - rest ) / na;
		if ( na > 0 )
			out[a] = MAX( out[a], bound - slack / na );
		else
			out[3 + a] = MIN( out[3 + a], bound - slack / na );
		if ( out[a] > out[3 + a] )
			return false;
	}
	return true;
}

// Which eyes in the box b have their image in mirror R in front of face f (f.n . m > f.d + 1e-6):
// 0 none, 1 all, 2 test each. The bound is of the exact affine form of the image's height, widened
// past the rounding of MirrorPoint and the dot product (the #140 comment above MirrorWindow).
static int MirrorImageBoxSide( const VisFace &f, const VisFace &R, const double *b )
{
	const double fr = DDot( f.n, R.n );
	const dvec3 w = f.n - R.n * ( 2.0 * fr );
	double lo = 2.0 * fr * R.d, hi = lo, mag = 0;
	for ( int a = 0; a < 3; a++ )
	{
		lo += w[a] * ( w[a] > 0 ? b[a] : b[3 + a] );
		hi += w[a] * ( w[a] > 0 ? b[3 + a] : b[a] );
		mag = MAX( mag, MAX( fabs( b[a] ), fabs( b[3 + a] ) ) );
	}
	const double err = 1e-10 * ( 1.0 + mag + fabs( R.d ) + fabs( f.d ) );
	if ( lo - err > f.d + 1e-6 )
		return 1;
	if ( hi + err <= f.d + 1e-6 )
		return 0;
	return 2;
}

// Does the eye e of a bucket whose BucketSide is 'side' pass the mirror's own tests, a candidate of
// face mirror R (fm: its face) in front of it? The old sweep's expressions (CandidateChunk's, then
// SweepThroughMirror's).
static inline bool MirrorEyeFront( int side, const float *e, const VisFace &fm, const VisFace &R )
{
	if ( side != 1 && !EyeInFront( fm, e ) )
		return false;
	const dvec3 p( e[0], e[1], e[2] );
	return !( DDot( R.n, p ) <= R.d + 1e-6 );
}

// ... and is it kept for face f, and where is its image? The old sweep's expressions.
static inline bool MirrorEyeKept( int side, const float *e, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull,
								  dvec3 &img )
{
	if ( !MirrorEyeFront( side, e, fm, R ) )
		return false;
	img = MirrorPoint( dvec3( e[0], e[1], e[2] ), R.n, R.d );
	// the old loop skipped on <= f.d + 1e-6: the same answer for every number, only NaN differs
	return !cull || DDot( f.n, img ) > f.d + 1e-6;
}

// How MirrorWindowSweep takes a run: by its box, keeping none of its eyes, every one, the
// mirror's count of those in front of it (MirrorFrontCountsOf), or counted eye by eye; or paired.
enum MirrorRunWay
{
	MIRROR_RUN_NONE,
	MIRROR_RUN_ALL,
	MIRROR_RUN_EACH,
	MIRROR_RUN_FRONT,
	MIRROR_RUN_PAIRED
};

// How the box b of a run of a bucket whose BucketSide is 'side' keeps its eyes, the window aside:
// MIRROR_RUN_NONE, ALL, FRONT (the mirror's count of those in front of it) or EACH (their images
// straddle the face's plane: counted per face). fb: b cut to its part in front of the mirror, set
// unless NONE. The value depends on the run's eyes and the planes of fm, R and f only, so every mirror
// whose planes are bitwise the same takes a run the same way (the mirror count pass, #140).
static int MirrorRunKind( int side, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull, const float *b, double *fb )
{
	const int cand = side == 1 ? 1 : MirrorBoxSide( fm.n, fm.d, b );
	const int front = MirrorBoxSide( R.n, R.d, b );
	if ( !cand || !front || !MirrorFrontBox( R, b, fb ) )
		return MIRROR_RUN_NONE;
	const int img = cull ? MirrorImageBoxSide( f, R, fb ) : 1;
	if ( !img )
		return MIRROR_RUN_NONE;
	if ( img == 2 )
		return MIRROR_RUN_EACH;
	return cand == 1 && front == 1 ? MIRROR_RUN_ALL : MIRROR_RUN_FRONT;
}

// A run of a bucket whose BucketSide is 'side', in the tile box b (NULL: no box, paired): its way
// (the #140 comment above MirrorWindow): MirrorRunKind's, or paired where the window may pass.
static int MirrorRunDecide( int side, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull, const float *b,
							const MirrorWindow &mw )
{
	if ( !b )
		return MIRROR_RUN_PAIRED;
	double fb[6];
	const int kind = MirrorRunKind( side, fm, R, f, cull, b, fb );
	if ( kind == MIRROR_RUN_NONE )
		return MIRROR_RUN_NONE;
	if ( MirrorWindowMayPass( mw, R, fb ) )
		return MIRROR_RUN_PAIRED;
	return kind;
}

// The eye runs a window sweep walks (#140): a face mirror's candidate buckets in the candidate order,
// each with its runs. StoreMirrorRuns reads the eye store through the mirror's CandSet; -selftest
// hands MirrorWindowSweep synthetic runs (BwVis_MirrorWindowSelftest), so that it tests the sweep
// itself, the mirror's count cache included.
class MirrorRuns
{
public:
	virtual ~MirrorRuns() {}
	virtual size_t Buckets() const = 0;				// the candidate buckets
	virtual int Side( size_t q ) const = 0;			// ... each one's BucketSide answer (1 or 2)
	virtual int Runs( size_t q ) const = 0;			// ... its runs
	virtual int Run( size_t q, int r ) const = 0;	// ... and its r-th run's index in the run list
	virtual size_t RunList() const = 0;				// the run list's length
	virtual int Count( int ri ) const = 0;			// a run's eyes
	virtual const float *Box( int ri ) const = 0;	// its tile's box (min x y z, max x y z); NULL when the tile has none
	virtual const float *Pin( int ri ) = 0;			// its eyes (x y z), valid until Unpin
	virtual void Unpin( int ri ) = 0;
	virtual long long Id( int ri, int i ) const = 0;	// its i-th eye's id
	virtual unsigned long long Store() const = 0;	// the store and the run list it reads: MirrorFrontCountsOf's key
	virtual const void *List() const = 0;
	// while the run is pinned: the chunk boxes of the eye list that holds it (EYE_BOX_SUPER and
	// EYE_BOX_CHUNK eyes each, EyeChunkBoxes) and the place of its first eye in that list
	virtual void Boxes( int ri, const float *&super, const float *&chunk, int &first ) const = 0;
	// pinned or not: the same boxes as Boxes (the store's, EyeStore::TileBoxes); false when there are none
	virtual bool ResidentBoxes( int ri, const float *&super, const float *&chunk, int &first ) const = 0;
};

class StoreMirrorRuns : public MirrorRuns
{
public:
	explicit StoreMirrorRuns( const CandSet &cs ) : m_cs( cs ) {}
	size_t Buckets() const { return m_cs.buckets.size(); }
	int Side( size_t q ) const { return m_cs.buckets[q].side; }
	int Runs( size_t q ) const { return BucketRunCount( m_cs.buckets[q].c ); }
	int Run( size_t q, int r ) const { return s_BucketOfs[m_cs.buckets[q].c] + r; }
	size_t RunList() const { return s_BucketRuns.size(); }
	int Count( int ri ) const { return s_BucketRuns[ri].count; }
	const float *Box( int ri ) const
	{
		// a tile not made yet has no box (it cannot be in a bucket, but its eyes are then paired)
		const int tile = s_BucketRuns[ri].tile;
		return s_pStore->TileCount( tile ) > 0 ? s_pStore->TileBox( tile ) : NULL;
	}
	const float *Pin( int ri )
	{
		const EyeRun &run = s_BucketRuns[ri];
		return &s_pStore->Pin( run.tile ).xyz[(size_t)run.start * 3];
	}
	void Unpin( int ri ) { s_pStore->Unpin( s_BucketRuns[ri].tile ); }
	long long Id( int ri, int i ) const { return EyeId( s_BucketRuns[ri].tile, s_BucketRuns[ri].start + i ); }
	unsigned long long Store() const { return s_pStore->Id(); }
	const void *List() const { return s_BucketRuns.data(); }
	void Boxes( int ri, const float *&super, const float *&chunk, int &first ) const
	{
		const EyeRun &run = s_BucketRuns[ri];
		const EyeTileData &d = s_pStore->Pinned( run.tile );
		super = d.superBox.data();
		chunk = d.chunkBox.data();
		first = run.start;
	}
	bool ResidentBoxes( int ri, const float *&super, const float *&chunk, int &first ) const
	{
		const EyeRun &run = s_BucketRuns[ri];
		first = run.start;
		return s_pStore->TileBoxes( run.tile, super, chunk );
	}

private:
	const CandSet &m_cs;
};

// The eyes a window sweep would read one by one (a run's kept count, the mirror's count cache, a
// paired run) are first decided by the boxes of the eye list's chunks that hold them (EyeTileData::
// superBox, chunkBox: EYE_BOX_SUPER, then EYE_BOX_CHUNK consecutive eyes, made with the tile), as a
// run is by its tile's box (MirrorRunDecide). A chunk's box is the exact min and max of its float
// eyes, so it holds every eye of the run's stretch in it (it may hold eyes of other runs too, which
// only loosens it), and the #140 argument holds for the stretch word for word; only a stretch its
// chunk's box leaves undecided is read eye by eye. A tile's eyes are in (x, y, z) order within a
// cluster group, so a chunk is a short stretch of lattice columns, thin where the tile's box is a
// whole column the map's height: a level mirror plane or the window's cone cuts few of them. Without
// the boxes every sweep through a capped mirror read every eye of every paired run, and the mirror's
// count every eye its plane's tiles hold: on fightspace3 at 8u, 6M eyes a sweep and 0.85 s a mirror,
// bound by the memory reads (#176).

// A run's eyes [a, b), with the boxes of the chunks of 'size' eyes that hold them: calls take( i0, i1,
// box ) for each stretch [i0, i1) of the run in one chunk.
template <class Take>
static void RunChunks( const float *boxes, int size, int first, int a, int b, Take take )
{
	while ( a < b )
	{
		const int k = ( first + a ) / size;
		const int end = MIN( b, ( k + 1 ) * size - first );
		take( a, end, &boxes[(size_t)k * 6] );
		a = end;
	}
}

// How the eyes in box b go for MirrorEyeKept (a bucket's BucketSide 'side'): MIRROR_RUN_NONE (none
// kept), MIRROR_RUN_ALL (all kept) or MIRROR_RUN_EACH (test each). MirrorRunDecide's tests.
static int MirrorKeptWay( int side, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull, const float *b )
{
	const int cand = side == 1 ? 1 : MirrorBoxSide( fm.n, fm.d, b );
	const int front = MirrorBoxSide( R.n, R.d, b );
	double fb[6];
	if ( !cand || !front || !MirrorFrontBox( R, b, fb ) )
		return MIRROR_RUN_NONE;
	const int img = cull ? MirrorImageBoxSide( f, R, fb ) : 1;
	if ( !img )
		return MIRROR_RUN_NONE;
	return img == 1 && cand == 1 && front == 1 ? MIRROR_RUN_ALL : MIRROR_RUN_EACH;
}

// The same for MirrorEyeFront.
static int MirrorFrontWay( int side, const VisFace &fm, const VisFace &R, const float *b )
{
	const int cand = side == 1 ? 1 : MirrorBoxSide( fm.n, fm.d, b );
	const int front = MirrorBoxSide( R.n, R.d, b );
	if ( !cand || !front )
		return MIRROR_RUN_NONE;
	return cand == 1 && front == 1 ? MIRROR_RUN_ALL : MIRROR_RUN_EACH;
}

// How many of the run's eyes [a, b) (e: its eyes, pinned) MirrorEyeKept keeps, by the EYE_BOX_CHUNK
// boxes.
static size_t MirrorStretchKept( int side, const float *e, const float *chunk, int first, int a, int b, const VisFace &fm,
								 const VisFace &R, const VisFace &f, bool cull )
{
	size_t kept = 0;
	RunChunks( chunk, EYE_BOX_CHUNK, first, a, b, [&]( int i0, int i1, const float *box ) {
		const int way = MirrorKeptWay( side, fm, R, f, cull, box );
		if ( way == MIRROR_RUN_ALL )
			kept += (size_t)( i1 - i0 );
		else if ( way == MIRROR_RUN_EACH )
		{
			dvec3 img;
			for ( int i = i0; i < i1; i++ )
				kept += MirrorEyeKept( side, e + (size_t)i * 3, fm, R, f, cull, img );
		}
	} );
	return kept;
}

// How many of a run's n eyes (e: its eyes, pinned; super, chunk, first: the boxes of the list that
// holds it, MirrorRuns::Boxes) MirrorEyeKept keeps.
static size_t MirrorEyesKeptIn( int side, const float *e, const float *super, const float *chunk, int first, int n,
								const VisFace &fm, const VisFace &R, const VisFace &f, bool cull )
{
	size_t kept = 0;
	RunChunks( super, EYE_BOX_SUPER, first, 0, n, [&]( int i0, int i1, const float *box ) {
		const int way = MirrorKeptWay( side, fm, R, f, cull, box );
		if ( way == MIRROR_RUN_ALL )
			kept += (size_t)( i1 - i0 );
		else if ( way == MIRROR_RUN_EACH )
			kept += MirrorStretchKept( side, e, chunk, first, i0, i1, fm, R, f, cull );
	} );
	return kept;
}

// How many of the eyes of run ri (pinned) MirrorEyeKept keeps.
static size_t MirrorEyesKept( MirrorRuns &runs, int side, int ri, const float *e, const VisFace &fm, const VisFace &R,
							  const VisFace &f, bool cull )
{
	const float *super, *chunk;
	int first;
	runs.Boxes( ri, super, chunk, first );
	return MirrorEyesKeptIn( side, e, super, chunk, first, runs.Count( ri ), fm, R, f, cull );
}

// How many of a run's n eyes (as MirrorEyesKeptIn) pass MirrorEyeFront.
static int MirrorEyesFrontIn( int side, const float *e, const float *super, const float *chunk, int first, int n, const VisFace &fm,
							  const VisFace &R )
{
	int kept = 0;
	RunChunks( super, EYE_BOX_SUPER, first, 0, n, [&]( int s0, int s1, const float *sbox ) {
		const int sway = MirrorFrontWay( side, fm, R, sbox );
		if ( sway == MIRROR_RUN_ALL )
			kept += s1 - s0;
		else if ( sway == MIRROR_RUN_EACH )
		{
			RunChunks( chunk, EYE_BOX_CHUNK, first, s0, s1, [&]( int i0, int i1, const float *box ) {
				const int way = MirrorFrontWay( side, fm, R, box );
				if ( way == MIRROR_RUN_ALL )
					kept += i1 - i0;
				else if ( way == MIRROR_RUN_EACH )
				{
					for ( int i = i0; i < i1; i++ )
						kept += MirrorEyeFront( side, e + (size_t)i * 3, fm, R );
				}
			} );
		}
	} );
	return kept;
}

// How many of the eyes of run ri (pinned) pass MirrorEyeFront.
static int MirrorEyesFront( MirrorRuns &runs, int side, int ri, const float *e, const VisFace &fm, const VisFace &R )
{
	const float *super, *chunk;
	int first;
	runs.Boxes( ri, super, chunk, first );
	return MirrorEyesFrontIn( side, e, super, chunk, first, runs.Count( ri ), fm, R );
}

static size_t MirrorRunKept( MirrorRuns &runs, int side, int ri, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull )
{
	const float *e = runs.Pin( ri );
	const size_t kept = MirrorEyesKept( runs, side, ri, e, fm, R, f, cull );
	runs.Unpin( ri );
	return kept;
}

// Per face mirror plane, the eyes of each candidate run that pass the mirror's own tests
// (MirrorEyeFront), for the runs whose box does not decide them: the kept count of a run whose images
// all lie in front of the face, the same for every face, so counted once per plane and eye store
// (#140). Every value in it is fixed by the run's eyes and the two planes MirrorEyeFront reads (the
// mirror's own face fm, whose plane also gives the run's bucket its BucketSide, and R): mirrors with
// bitwise the same planes share one entry (fightspace3's 900 water faces lie in a few planes, and each
// count read every eye column the plane cuts, about 0.85 s a mirror at 8u, the threads queueing on
// the lock of the mirror they had all reached). A mirror's runs are counted at its first use, under
// the entry's lock, where another mirror of the plane has not counted them already; a new store or
// run list (a refinement level) starts the entry again. A run left uncounted reads -1, and
// MirrorWindowSweep then counts its eyes itself. In the face pass the mirror count pass fills the
// entries of every capped mirror a face may sweep before the mirror loop, tile by tile (#140), so
// the fill here finds them counted.
struct MirrorFrontCounts
{
	std::mutex lock;
	unsigned long long store = 0;
	const void *runs = NULL;
	std::vector<int> n;				// per run of the run list: the count, -1 where it was not counted
	std::vector<int> mirrors;		// the mirrors whose runs are counted in n
	int index = -1;					// its place in s_FrontCounts
};
static std::mutex s_FrontCountsLock;
static std::vector< std::unique_ptr<MirrorFrontCounts> > s_FrontCounts;	// one per plane pair (s_FrontKeys)
static std::vector< std::array<unsigned long long, 8> > s_FrontKeys;

static MirrorFrontCounts &MirrorFrontCountsFor( const VisFace &fm, const VisFace &R )
{
	const double v[8] = { fm.n.x, fm.n.y, fm.n.z, fm.d, R.n.x, R.n.y, R.n.z, R.d };
	std::array<unsigned long long, 8> key;
	memcpy( key.data(), v, sizeof( v ) );
	std::lock_guard<std::mutex> lock( s_FrontCountsLock );
	for ( size_t i = 0; i < s_FrontKeys.size(); i++ )
	{
		if ( s_FrontKeys[i] == key )
			return *s_FrontCounts[i];
	}
	s_FrontKeys.push_back( key );
	s_FrontCounts.emplace_back( new MirrorFrontCounts );
	s_FrontCounts.back()->index = (int)s_FrontCounts.size() - 1;
	return *s_FrontCounts.back();
}

// mc.lock held: mc emptied when the store or the run list it counted is not this one.
static void MirrorFrontCountsFresh( MirrorFrontCounts &mc, unsigned long long store, const void *runs, size_t runList )
{
	if ( mc.store != store || mc.runs != runs || mc.n.size() != runList )
	{
		mc.store = store;
		mc.runs = runs;
		mc.n.assign( runList, -1 );
		mc.mirrors.clear();
	}
}

// Does mirror plane pair (fm, R) take its count of the run in box b (side: its bucket's BucketSide)?
// MirrorRunKind's FRONT and EACH boxes, for a face whose images all lie in front.
static inline bool MirrorFrontCounted( int side, const VisFace &fm, const VisFace &R, const float *b )
{
	const int cand = side == 1 ? 1 : MirrorBoxSide( fm.n, fm.d, b );
	const int front = MirrorBoxSide( R.n, R.d, b );
	return cand && front && !( cand == 1 && front == 1 );
}

// mc's counts for these runs (those of mirror 'mirror'), made if they are not. The reference is read
// after mc.lock is released: mc.n is only reassigned when the store or the run list changes, which is
// between refinement levels, never while a level's faces (every reader of it) run; a later mirror of
// the plane writes only entries still -1, never one a reader reads (every run of the reader's mirror
// was counted before its call returned); and mc itself stays put (s_FrontCounts holds it by pointer,
// so a growth of that list does not move it).
static const std::vector<int> &MirrorFrontCountsOf( MirrorFrontCounts &mc, int mirror, MirrorRuns &runs, const VisFace &fm,
													const VisFace &R )
{
	std::lock_guard<std::mutex> lock( mc.lock );
	MirrorFrontCountsFresh( mc, runs.Store(), runs.List(), runs.RunList() );
	if ( std::find( mc.mirrors.begin(), mc.mirrors.end(), mirror ) != mc.mirrors.end() )
		return mc.n;
	mc.mirrors.push_back( mirror );
	for ( size_t q = 0; q < runs.Buckets(); q++ )
	{
		const int side = runs.Side( q );
		for ( int r = 0; r < runs.Runs( q ); r++ )
		{
			const int ri = runs.Run( q, r );
			if ( mc.n[ri] >= 0 )
				continue;
			const float *b = runs.Box( ri );
			if ( !b || !MirrorFrontCounted( side, fm, R, b ) )
				continue;
			const float *e = runs.Pin( ri );
			const int n = MirrorEyesFront( runs, side, ri, e, fm, R );
			runs.Unpin( ri );
			mc.n[ri] = n;
		}
	}
	return mc.n;
}

// Where MirrorWindowSweep hands the kept eyes of a paired run: SweepThroughWindow's feed to
// ConfirmPairs, or -selftest's pair list.
class MirrorPairSink
{
public:
	virtual ~MirrorPairSink() {}
	// One run's kept eyes that may pair in the window (MirrorEyeMayPass), in the candidate order:
	// images, real eyes, ids and ranks (the rank counts every kept eye before it). True: a clear pair,
	// the sweep ends.
	virtual bool Eyes( const std::vector<dvec3> &img, const std::vector<dvec3> &via, const std::vector<long long> &ids,
					   const std::vector<unsigned long long> &ranks ) = 0;
};

// The kept counts the mirror count pass made for one face and mirror plane pair before the mirror loop
// (#140): per run whose box leaves its images straddling the face's plane (MirrorRunKind EACH), the
// eyes MirrorEyeKept keeps, a value of the run's eyes and the three planes only, so the same for every
// mirror of the pair. Runs ascending; a run not listed reads -1 (MirrorWindowSweep then counts it).
struct MirrorKnownKept
{
	const int *run = NULL, *count = NULL;
	size_t n = 0;
	int Kept( int ri ) const
	{
		const int *at = std::lower_bound( run, run + n, ri );
		return at != run + n && *at == ri ? count[at - run] : -1;
	}
};

// What MirrorWindowSweep did with the runs before the last paired one: skipped (all = by the box
// keeping every eye, counted = eye by eye, fronted = by the mirror's count, known = by the face's
// known count), and the eyes it paired.
struct MirrorWindowStats
{
	long long skipped = 0, all = 0, counted = 0, fronted = 0, known = 0, fed = 0;
	long long boxPassed = 0;	// paired runs none of whose kept chunk boxes pairs, passed unpinned with their kept count
	long long eyesOut = 0;	// of 'fed', the eyes left unpaired (by their chunk's box, RunChunks, or MirrorEyeMayPass)
	long long eachEyes = 0, readEyes = 0;	// eyes counted one by one in skipped runs, and read in paired ones
	long long chunkWays[MIRROR_RUN_PAIRED + 1] = {};	// the paired runs' stretches (both chunk sizes), by the way their box takes them
	double decideS = 0, frontS = 0, eachS = 0, readS = 0;	// the time in each part (the sink's not included)
};

// The window sweep (#140) of face f through face mirror R (fm: the mirror's own face; cull: f culls
// by its plane): the same eyes as the old chunked sweep, in the same order with the same ranks, minus
// the runs no pair of which can be in the window or whose box keeps no eye (MirrorRunDecide): every
// pair of theirs would have been -1, or there are none. A first pass decides each run by its box; the
// second hands the paired runs' kept eyes to 'sink', counting the kept eyes of the runs between them
// for the ranks (mc: the mirror's count cache; known, may be NULL: the face's known counts), and stops
// after the last run that pairs: the ranks after it are never read. A paired run's eyes are copied out
// and its tile unpinned before the sink sees them, as CandidateChunk copies a chunk out: the sink may
// flush pairs to the GPU, and a thread holds a pin only while it reads one run. A paired run none of
// whose chunk boxes the store keeps (EyeStore::TileBoxes) pairs is not pinned at all when its kept
// count is known without reading it (its box, mc or known): the pinned walk would decide every
// stretch by the same boxes and pair nothing, only count (#140: on fightspace3, where the tiles do
// not fit the cache at level 1, each such pin made a tile again).
static bool MirrorWindowSweep( MirrorRuns &runs, const VisFace &fm, const VisFace &R, const VisFace &f, bool cull,
							   const MirrorWindow &mw, MirrorFrontCounts &mc, const MirrorKnownKept *known, int mirror,
							   MirrorSweepScratch &s, MirrorPairSink &sink, MirrorWindowStats &st )
{
	// per run in the candidate order: its MirrorRunWay
	s.ways.clear();
	double tPart = Plat_FloatTime();
	size_t last = 0;	// one past the last run paired
	for ( size_t q = 0; q < runs.Buckets(); q++ )
	{
		for ( int r = 0; r < runs.Runs( q ); r++ )
		{
			const int way = MirrorRunDecide( runs.Side( q ), fm, R, f, cull, runs.Box( runs.Run( q, r ) ), mw );
			s.ways.push_back( (signed char)way );
			if ( way == MIRROR_RUN_PAIRED )
				last = s.ways.size();
		}
	}
	st.decideS += Plat_FloatTime() - tPart;
	// read without mc.lock: entries are written once, under the lock, before the call that returns them,
	// and mc.n is only reassigned when the store or run list changes, which is between refinement levels
	// (never while a level's faces run). Fetched at the first run that takes the mirror's count.
	const std::vector<int> *counts = NULL;
	auto frontCounts = [&]() -> const std::vector<int> & {
		if ( !counts )
		{
			const double t0 = Plat_FloatTime();
			counts = &MirrorFrontCountsOf( mc, mirror, runs, fm, R );
			st.frontS += Plat_FloatTime() - t0;
		}
		return *counts;
	};
	unsigned long long kept = 0;	// the eyes kept so far in the candidate order: the next one's rank
	size_t at = 0;
	for ( size_t q = 0; q < runs.Buckets() && at < last; q++ )
	{
		const int side = runs.Side( q );
		for ( int r = 0; r < runs.Runs( q ) && at < last; r++ )
		{
			const int ri = runs.Run( q, r );
			const int way = s.ways[at++];
			if ( way != MIRROR_RUN_PAIRED )
			{
				st.skipped++;
				if ( way == MIRROR_RUN_ALL )
				{
					st.all++;
					kept += (unsigned long long)runs.Count( ri );
				}
				else if ( way == MIRROR_RUN_FRONT && frontCounts()[ri] >= 0 )
				{
					st.fronted++;
					kept += (unsigned long long)frontCounts()[ri];
				}
				else if ( way == MIRROR_RUN_EACH && known && known->Kept( ri ) >= 0 )
				{
					st.known++;
					kept += (unsigned long long)known->Kept( ri );
				}
				else if ( way == MIRROR_RUN_EACH || way == MIRROR_RUN_FRONT )
				{
					st.counted++;
					const double t0 = Plat_FloatTime();
					kept += MirrorRunKept( runs, side, ri, fm, R, f, cull );
					st.eachS += Plat_FloatTime() - t0;
					st.eachEyes += runs.Count( ri );
				}
				continue;
			}
			const int n = runs.Count( ri );
			int rfirst;
			const float *rsuper, *rchunk;
			const float *rbox = runs.Box( ri );
			if ( rbox && runs.ResidentBoxes( ri, rsuper, rchunk, rfirst ) )
			{
				// the pinned walk below pairs eyes only in a 64-eye stretch whose box MirrorRunDecide pairs,
				// inside a 1024-eye stretch whose box it pairs: the same decisions on the same boxes
				bool pairs = false;
				for ( int s0 = 0; s0 < n && !pairs; )
				{
					const int ks = ( rfirst + s0 ) / EYE_BOX_SUPER;
					const int s1 = MIN( n, ( ks + 1 ) * EYE_BOX_SUPER - rfirst );
					if ( MirrorRunDecide( side, fm, R, f, cull, &rsuper[(size_t)ks * 6], mw ) == MIRROR_RUN_PAIRED )
					{
						for ( int c0 = s0; c0 < s1 && !pairs; )
						{
							const int kc = ( rfirst + c0 ) / EYE_BOX_CHUNK;
							pairs = MirrorRunDecide( side, fm, R, f, cull, &rchunk[(size_t)kc * 6], mw ) == MIRROR_RUN_PAIRED;
							c0 = MIN( s1, ( kc + 1 ) * EYE_BOX_CHUNK - rfirst );
						}
					}
					s0 = s1;
				}
				long long k = -1;
				if ( !pairs )
				{
					double fb[6];
					switch ( MirrorRunKind( side, fm, R, f, cull, rbox, fb ) )
					{
					case MIRROR_RUN_NONE:
						k = 0;
						break;
					case MIRROR_RUN_ALL:
						k = n;
						break;
					case MIRROR_RUN_FRONT:
						k = frontCounts()[ri];
						break;
					default:
						k = known ? known->Kept( ri ) : -1;
						break;
					}
				}
				if ( k >= 0 )
				{
					// every kept eye of the run takes its rank and none pairs, as in the walk below
					kept += (unsigned long long)k;
					st.eyesOut += k;
					st.fed += k;
					st.boxPassed++;
					continue;
				}
			}
			const double tRead = Plat_FloatTime();
			s.img.clear();
			s.via.clear();
			s.ids.clear();
			s.ranks.clear();
			const float *e0 = runs.Pin( ri );
			const unsigned long long kept0 = kept;
			const float *super, *chunk;
			int first;
			runs.Boxes( ri, super, chunk, first );
			// the run's stretches decided by their chunks' boxes as a run by its tile's (RunChunks): a
			// stretch no pair of which can be in the window is only counted, by the finer boxes
			RunChunks( super, EYE_BOX_SUPER, first, 0, n, [&]( int s0, int s1, const float *sbox ) {
				const int sway = MirrorRunDecide( side, fm, R, f, cull, sbox, mw );
				st.chunkWays[sway]++;
				if ( sway == MIRROR_RUN_NONE )
					return;
				if ( sway == MIRROR_RUN_ALL )
				{
					kept += (unsigned long long)( s1 - s0 );
					st.eyesOut += s1 - s0;
					return;
				}
				if ( sway != MIRROR_RUN_PAIRED )
				{
					const size_t k = MirrorStretchKept( side, e0, chunk, first, s0, s1, fm, R, f, cull );
					kept += (unsigned long long)k;
					st.eyesOut += (long long)k;
					return;
				}
				RunChunks( chunk, EYE_BOX_CHUNK, first, s0, s1, [&]( int c0, int c1, const float *cbox ) {
					const int cway = MirrorRunDecide( side, fm, R, f, cull, cbox, mw );
					st.chunkWays[cway]++;
					if ( cway == MIRROR_RUN_NONE )
						return;
					if ( cway == MIRROR_RUN_ALL )
					{
						kept += (unsigned long long)( c1 - c0 );
						st.eyesOut += c1 - c0;
						return;
					}
					const float *e = e0 + (size_t)c0 * 3;
					if ( cway != MIRROR_RUN_PAIRED )
					{
						const size_t k = MirrorStretchKept( side, e0, chunk, first, c0, c1, fm, R, f, cull );
						kept += (unsigned long long)k;
						st.eyesOut += (long long)k;
						return;
					}
					// a chunk whose box keeps every eye skips MirrorEyeKept's tests (its image is the same
					// MirrorPoint); with the linear test an eye ruled out needs no image at all
					const bool all = MirrorKeptWay( side, fm, R, f, cull, cbox ) == MIRROR_RUN_ALL;
					size_t hint = 0;
					for ( int i = c0; i < c1; i++, e += 3 )
					{
						dvec3 img;
						if ( !all && !MirrorEyeKept( side, e, fm, R, f, cull, img ) )
							continue;
						// every kept eye takes a rank, paired or not
						const unsigned long long rank = kept++;
						bool mayPass;
						if ( mw.lin )
							mayPass = MirrorLinEyeMayPass( mw, e, hint );
						else
						{
							if ( all )
								img = MirrorPoint( dvec3( e[0], e[1], e[2] ), R.n, R.d );
							mayPass = MirrorEyeMayPass( mw, R, img );
						}
						if ( !mayPass )
						{
							st.eyesOut++;
							continue;
						}
						if ( all && mw.lin )
							img = MirrorPoint( dvec3( e[0], e[1], e[2] ), R.n, R.d );
						s.img.push_back( img );
						s.via.push_back( dvec3( e[0], e[1], e[2] ) );
						s.ids.push_back( runs.Id( ri, i ) );
						s.ranks.push_back( rank );
					}
				} );
			} );
			runs.Unpin( ri );
			st.readS += Plat_FloatTime() - tRead;
			st.readEyes += n;
			st.fed += (long long)( kept - kept0 );
			if ( s.img.empty() )
				continue;
			if ( sink.Eyes( s.img, s.via, s.ids, s.ranks ) )
				return true;
		}
	}
	return false;
}

// SweepThroughWindow's sink: the eyes go to ConfirmPairs SWEEP_CHUNK at a time (t.pts, t.via, t.ids;
// the caller pairs what is left at the end). The ranks MirrorWindowSweep hands over are not needed:
// every eye is paired with every confirm sample (#196).
class ConfirmPairSink : public MirrorPairSink
{
public:
	ConfirmPairSink( int iThread, FaceThread &t, int mirror, int fi ) : m_iThread( iThread ), m_t( t ), m_mirror( mirror ), m_fi( fi ) {}
	bool Eyes( const std::vector<dvec3> &img, const std::vector<dvec3> &via, const std::vector<long long> &ids,
			   const std::vector<unsigned long long> & )
	{
		// #149: the search for a player eye leaves out the env_cubemap eyes. One call holds one run's
		// eyes, so one tile: its sources are read with one pin, released before any pair is flushed (a
		// thread holds a pin only while it reads). The pairs are the all-eye sweep's less the cubemap eyes'.
		m_cube.assign( img.size(), 0 );
		if ( m_t.playerPass && !ids.empty() )
		{
			const int tile = EyeIdTile( ids[0] );
			const EyeTileData &d = s_pStore->Pin( tile );
			for ( size_t i = 0; i < ids.size(); i++ )
				m_cube[i] = d.source[EyeIdIndex( ids[i] )] == EYESRC_CUBEMAP;
			s_pStore->Unpin( tile );
		}
		for ( size_t i = 0; i < img.size(); i++ )
		{
			if ( m_cube[i] )
				continue;
			m_t.pts.push_back( img[i] );
			m_t.via.push_back( via[i] );
			m_t.ids.push_back( ids[i] );
			if ( m_t.pts.size() < SWEEP_CHUNK )
				continue;
			const bool seen = ConfirmPairs( m_iThread, m_t, m_mirror, m_fi );
			m_t.pts.clear();
			m_t.via.clear();
			m_t.ids.clear();
			if ( seen )
				return true;
		}
		return false;
	}

private:
	std::vector<unsigned char> m_cube;
	int m_iThread;
	FaceThread &m_t;
	int m_mirror, m_fi;
};

// The largest coordinate magnitude of any eye of the current store (its made tiles' boxes): the
// 'world' of MirrorLinSetup. Worked out once per store; a tile made later (none is, once the face
// pass's tiles are made) would only be within the map's bounds, and is counted when the store changes.
static std::mutex s_WorldLock;
static unsigned long long s_WorldStore;
static double s_World;
static double StoreWorld()
{
	std::lock_guard<std::mutex> lock( s_WorldLock );
	if ( s_WorldStore == s_pStore->Id() )
		return s_World;
	double w = 0;
	for ( int tile = 0; tile < s_pStore->NumTiles(); tile++ )
	{
		if ( s_pStore->TileCount( tile ) <= 0 )
			continue;
		const float *b = s_pStore->TileBox( tile );
		for ( int a = 0; a < 6; a++ )
			w = MAX( w, fabs( (double)b[a] ) );
	}
	s_WorldStore = s_pStore->Id();
	s_World = w;
	return w;
}

static bool MirrorKnownFor( int item, int key, MirrorKnownKept &out );

// SweepThroughMirror for a face mirror (#140): MirrorWindowSweep over the mirror's candidates in the
// eye store, with the face's known counts of the mirror count pass.
static bool SweepThroughWindow( int iThread, FaceThread &t, int mirror, int fi )
{
	const VisFace &f = s_Faces[fi];
	const VisFace &R = s_MirrorFace[mirror];
	MirrorWindow mw;
	MirrorWindowSetup( t.samples, t.confirm, R, StoreWorld(), mw );
	StoreMirrorRuns runs( t.sweep );
	ConfirmPairSink sink( iThread, t, mirror, fi );
	MirrorWindowStats st;
	t.pts.clear();
	t.via.clear();
	t.ids.clear();
	const VisFace &fm = s_Faces[t.sweep.fi];
	MirrorFrontCounts &mc = MirrorFrontCountsFor( fm, R );
	MirrorKnownKept known;
	const bool haveKnown = MirrorKnownFor( t.mirrorItem, mc.index, known );
	bool seen = MirrorWindowSweep( runs, fm, R, f, !f.twoSided && !f.disp, mw, mc, haveKnown ? &known : NULL, mirror, t.window, sink,
								   st );
	if ( !seen && !t.pts.empty() )
		seen = ConfirmPairs( iThread, t, mirror, fi );
	PhaseLive &live = Live( iThread );
	LiveAdd( live.mirrorSweepOut, st.eyesOut );
	LiveAddSeconds( live.mirrorDecideNs, st.decideS );
	LiveAddSeconds( live.mirrorFrontNs, st.frontS );
	LiveAdd( live.mirrorEachEyes, st.eachEyes );
	LiveAddSeconds( live.mirrorEachNs, st.eachS );
	LiveAdd( live.mirrorReadEyes, st.readEyes );
	LiveAddSeconds( live.mirrorReadNs, st.readS );
	LiveAdd( live.mirrorKnown, st.known );
	LiveAdd( live.mirrorBoxPassed, st.boxPassed );
	// the eyes kept, paired or left out by MirrorEyeMayPass (the old sweep paired every one); #149: not the search for a player eye's
	if ( !t.playerPass )
		s_Counters[iThread].sweepEyes += st.fed;
	return seen;
}

// TestPair's tests of a face-mirror pair that answer -1 before anything is traced, the same
// expressions: -selftest's stand-in for ConfirmPairs, which needs the traced world
// (BwVis_MirrorWindowSelftest).
static bool MirrorPairInWindow( const FaceSample &s, const dvec3 &eye, const VisFace &R, bool twoSided )
{
	if ( DDot( R.n, s.p ) <= R.d )
		return false;
	dvec3 d = eye - s.p;
	if ( !twoSided && DDot( d, s.n ) <= 0 )
		return false;
	double den = DDot( R.n, d );
	if ( fabs( den ) < 1e-12 )
		return false;
	double u = ( R.d - DDot( R.n, s.p ) ) / den;
	if ( u <= 0 || u >= 1 )
		return false;
	return InsidePolygon( R, s.p + d * u, MIRROR_TOL );
}

// -selftest's eye runs: float eyes in a flat list, runs of them in tiles (a tile's box holds every eye
// of its runs, as TileBox does) and in buckets, of which the candidates are listed in order.
class SelftestMirrorRuns : public MirrorRuns
{
public:
	std::vector<float> e;			// the eyes, x y z
	std::vector<int> ofs;			// per run: its first eye (and one more entry: the end)
	std::vector<int> tile;			// per run: its tile
	std::vector<float> box;			// per tile: min x y z, max x y z
	std::vector<int> bucketOfs;		// per bucket: its first run (and one more entry: the end)
	std::vector<int> cand, side;	// the candidate buckets in order, and each one's BucketSide
	int pinned;						// runs pinned now
	SelftestMirrorRuns() : pinned( 0 ) {}
	size_t Buckets() const { return cand.size(); }
	int Side( size_t q ) const { return side[q]; }
	int Runs( size_t q ) const { return bucketOfs[cand[q] + 1] - bucketOfs[cand[q]]; }
	int Run( size_t q, int r ) const { return bucketOfs[cand[q]] + r; }
	size_t RunList() const { return tile.size(); }
	int Count( int ri ) const { return ofs[ri + 1] - ofs[ri]; }
	const float *Box( int ri ) const { return &box[(size_t)tile[ri] * 6]; }
	const float *Pin( int ri )
	{
		pinned++;
		return &e[(size_t)ofs[ri] * 3];
	}
	void Unpin( int ) { pinned--; }
	long long Id( int ri, int i ) const { return ofs[ri] + i; }
	unsigned long long Store() const { return 1; }
	const void *List() const { return this; }
	// the chunk boxes of the flat list (MakeBoxes, after the eyes are in): a chunk spans runs and tiles
	std::vector<float> superB, chunkB;
	void MakeBoxes()
	{
		EyeChunkBoxes( e.data(), (int)( e.size() / 3 ), EYE_BOX_SUPER, superB );
		EyeChunkBoxes( e.data(), (int)( e.size() / 3 ), EYE_BOX_CHUNK, chunkB );
	}
	void Boxes( int ri, const float *&super, const float *&chunk, int &first ) const
	{
		super = superB.data();
		chunk = chunkB.data();
		first = ofs[ri];
	}
	bool ResidentBoxes( int ri, const float *&super, const float *&chunk, int &first ) const
	{
		Boxes( ri, super, chunk, first );
		return true;
	}
};

// -selftest's sink: the pairs ConfirmPairs would make whose crossing is in the window (every confirm
// sample with every eye, #196), as (rank, sample) and the eye's id; and whether a run was still pinned
// when its eyes arrived.
class SelftestPairSink : public MirrorPairSink
{
public:
	SelftestPairSink( const SelftestMirrorRuns &runs, const std::vector<FaceSample> &samples, const std::vector<int> &confirm,
					  const VisFace &R, bool twoSided )
		: m_runs( runs ), m_samples( samples ), m_confirm( confirm ), m_R( R ), m_twoSided( twoSided ), pinned( false )
	{
	}
	bool Eyes( const std::vector<dvec3> &img, const std::vector<dvec3> &, const std::vector<long long> &ids,
			   const std::vector<unsigned long long> &ranks )
	{
		pinned |= m_runs.pinned != 0;
		for ( size_t i = 0; i < img.size(); i++ )
			Pair( ranks[i], img[i], ids[i] );
		return false;
	}
	void Pair( unsigned long long rank, const dvec3 &img, long long id )
	{
		for ( size_t k = 0; k < m_confirm.size(); k++ )
		{
			if ( MirrorPairInWindow( m_samples[m_confirm[k]], img, m_R, m_twoSided ) )
				pairs.push_back( std::make_pair( ( rank << 24 ) | (unsigned long long)k, id ) );
		}
	}
	std::vector< std::pair<unsigned long long, long long> > pairs;
	bool pinned;

private:
	const SelftestMirrorRuns &m_runs;
	const std::vector<FaceSample> &m_samples;
	const std::vector<int> &m_confirm;
	const VisFace &m_R;
	bool m_twoSided;
};

int BwVis_MirrorWindowSelftest( long long &skipped, long long &all, long long &counted, long long &fronted, long long &known,
								long long &boxPassed, long long &paired, long long &eyesOut, long long &chunksOut, int &linScenesOut )
{
	unsigned long long rng = 140;
	auto rnd = [&rng]( double lo, double hi ) {
		rng = Mix64( rng );
		return lo + ( hi - lo ) * (double)( rng >> 11 ) * ( 1.0 / 9007199254740992.0 );
	};
	int bad = 0;
	MirrorWindowStats st;
	paired = 0;
	int linScenes = 0;
	// scene 8: single eyes whose pairs cross the mirror plane just outside its edge, inside and
	// outside MIRROR_TOL (q at 100 + off): a cull that ignores the tolerance skips some of them
	static const double edgeOff[] = { -1, 0.001, 0.003, 0.005, 0.007, 0.009, 0.0095, 0.011, 0.015, 0.02, 0.05, 1 };
	const int nOff = (int)( sizeof( edgeOff ) / sizeof( edgeOff[0] ) );
	for ( int scene = 0; scene < 9; scene++ )
	{
		const bool edge = scene == 8;
		// the mirror: a rectangle about c, CCW about its normal, level in scenes 0-3, tilted after
		VisFace R = {};
		// the random draws are sequenced one per statement: in one expression their order is the
		// compiler's, and the scenes moved from build to build
		R.n = dvec3( 0, 0, 1 );
		if ( scene >= 4 )
		{
			R.n.x = rnd( -0.6, 0.6 );
			R.n.y = rnd( -0.6, 0.6 );
		}
		DNormalize( R.n );
		dvec3 c;
		c.x = rnd( -4000, 4000 );
		c.y = rnd( -4000, 4000 );
		c.z = rnd( -1000, 1000 );
		R.d = DDot( R.n, c );
		dvec3 u = DCross( R.n, fabs( R.n.x ) < 0.9 ? dvec3( 1, 0, 0 ) : dvec3( 0, 1, 0 ) );
		DNormalize( u );
		const dvec3 v = DCross( R.n, u );
		const double hu = rnd( 32, 512 );
		const double hv = rnd( 32, 512 );
		R.w.push_back( c - u * hu - v * hv );
		R.w.push_back( c + u * hu - v * hv );
		R.w.push_back( c + u * hu + v * hv );
		R.w.push_back( c - u * hu + v * hv );
		// the face: a square above the mirror facing anywhere, culling in even scenes; in scenes 6
		// and 7 its samples graze the mirror plane (TestPair's den near its least)
		VisFace f = {};
		f.twoSided = ( scene & 1 ) != 0;
		f.n.x = rnd( -1, 1 );
		f.n.y = rnd( -1, 1 );
		f.n.z = rnd( -1, 1 );
		DNormalize( f.n );
		const double lift = scene >= 6 ? rnd( 1e-3, 0.5 ) : rnd( 16, 400 );
		const double fcu = rnd( -2 * hu, 2 * hu );
		const double fcv = rnd( -2 * hv, 2 * hv );
		const dvec3 fc = c + R.n * lift + u * fcu + v * fcv;
		f.d = DDot( f.n, fc );
		dvec3 fu = DCross( f.n, fabs( f.n.x ) < 0.9 ? dvec3( 1, 0, 0 ) : dvec3( 0, 1, 0 ) );
		DNormalize( fu );
		const dvec3 fv = DCross( f.n, fu );
		const double fs = rnd( 8, 256 );
		std::vector<FaceSample> samples( 64 );
		std::vector<int> confirm;
		for ( size_t k = 0; k < samples.size(); k++ )
		{
			const double su = rnd( -fs, fs );
			const double sv = rnd( -fs, fs );
			samples[k].p = fc + fu * su + fv * sv + f.n * 0.1;
			samples[k].n = f.n;
			if ( DDot( R.n, samples[k].p ) > R.d )	// ConfirmSamples
				confirm.push_back( (int)k );
		}
		if ( edge )
		{
			// the mirror z = 0 over x, y -100..100; one sample at (0 0 100) facing down; an eye at
			// height 100 and x (or y) 2 (100 + off) has its image's pair cross z = 0 at 100 + off
			R.n = dvec3( 0, 0, 1 );
			R.d = 0;
			R.w.clear();
			R.w.push_back( dvec3( -100, -100, 0 ) );
			R.w.push_back( dvec3( 100, -100, 0 ) );
			R.w.push_back( dvec3( 100, 100, 0 ) );
			R.w.push_back( dvec3( -100, 100, 0 ) );
			f.twoSided = false;
			f.n = dvec3( 0, 0, -1 );
			f.d = -100;
			samples.assign( 1, FaceSample() );
			samples[0].p = dvec3( 0, 0, 100 );
			samples[0].n = f.n;
			confirm.assign( 1, 0 );
		}
		const bool cull = !f.twoSided;
		// the runs: float eyes in boxes about the mirror, many across its plane or the face's image;
		// the edge scene's are single eyes, each its own tile and bucket; the others share a tile with
		// up to two neighbours and a bucket with up to three
		SelftestMirrorRuns runs;
		std::vector<float> runBox;	// per run: the box of its own eyes
		runs.ofs.push_back( 0 );
		const int nRuns = edge ? 2 * nOff : 400;
		for ( int run = 0; run < nRuns; run++ )
		{
			const double x = edge ? 2 * ( 100 + edgeOff[run % nOff] ) : 0;
			dvec3 rc, half( 0, 0, 0 );
			if ( edge )
				rc = run < nOff ? dvec3( x, 0, 100 ) : dvec3( 0, x, 100 );
			else
			{
				const double ru = rnd( -5 * hu, 5 * hu );
				const double rv = rnd( -5 * hv, 5 * hv );
				const double rh = rnd( -300, 1200 );
				rc = c + u * ru + v * rv + R.n * rh;
				half.x = rnd( 1, 160 );
				half.y = rnd( 1, 160 );
				half.z = rnd( 1, 160 );
			}
			rng = Mix64( rng );
			const int n = edge ? 1 : 1 + (int)( rng % 200 );
			// scenes 2 and 3: each run starts and ends with a chunk's worth of eyes just above the mirror
			// plane, far past its side, which no window pair reaches: the chunk that holds a run's first
			// eye then holds no eye that pairs, while the run's own eyes may (#140: a paired run is passed
			// unpinned only when no chunk box of it pairs, its first chunk's or a later one's)
			const int pad = !edge && ( scene == 2 || scene == 3 ) ? EYE_BOX_CHUNK : 0;
			float b[6] = { FLT_MAX, FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX, -FLT_MAX };
			for ( int i = 0; i < n + 2 * pad; i++ )
			{
				dvec3 at = rc, spread = half;
				if ( i < pad || i >= n + pad )
				{
					const double fu = rnd( 0, 32 );
					const double fv = rnd( -hv, hv );
					at = c + u * ( 12 * hu + fu ) + v * fv + R.n * 2.0;
					spread = dvec3( 1, 1, 1 );
				}
				for ( int a = 0; a < 3; a++ )
				{
					float x = (float)( at[a] + rnd( -spread[a], spread[a] ) );
					runs.e.push_back( x );
					b[a] = MIN( b[a], x );
					b[3 + a] = MAX( b[3 + a], x );
				}
			}
			runs.ofs.push_back( (int)( runs.e.size() / 3 ) );
			runBox.insert( runBox.end(), b, b + 6 );
		}
		// group consecutive runs: tiles (their box is the union of their runs' boxes) and buckets
		// (a candidate unless the mirror's BucketSide of the union of its runs' boxes is 0)
		auto unite = [&runBox]( int a, int b, float *out ) {
			for ( int k = 0; k < 3; k++ )
			{
				out[k] = FLT_MAX;
				out[3 + k] = -FLT_MAX;
			}
			for ( int r = a; r < b; r++ )
			{
				for ( int k = 0; k < 3; k++ )
				{
					out[k] = MIN( out[k], runBox[(size_t)r * 6 + k] );
					out[3 + k] = MAX( out[3 + k], runBox[(size_t)r * 6 + 3 + k] );
				}
			}
		};
		for ( int a = 0; a < nRuns; )
		{
			rng = Mix64( rng );
			const int b = MIN( nRuns, a + ( edge ? 1 : 1 + (int)( rng % 3 ) ) );
			float tb[6];
			unite( a, b, tb );
			for ( int r = a; r < b; r++ )
				runs.tile.push_back( (int)( runs.box.size() / 6 ) );
			runs.box.insert( runs.box.end(), tb, tb + 6 );
			a = b;
		}
		for ( int a = 0; a < nRuns; )
		{
			rng = Mix64( rng );
			const int b = MIN( nRuns, a + ( edge ? 1 : 1 + (int)( rng % 4 ) ) );
			float bb[6];
			unite( a, b, bb );
			const int side = MirrorBoxSide( R.n, R.d, bb );
			if ( side )
			{
				runs.cand.push_back( (int)runs.bucketOfs.size() );
				runs.side.push_back( side );
			}
			runs.bucketOfs.push_back( a );
			a = b;
		}
		runs.bucketOfs.push_back( nRuns );
		runs.MakeBoxes();
		// the old sweep: CandidateChunk over the candidate buckets, then SweepThroughMirror's culls,
		// every kept eye paired
		SelftestPairSink oldPairs( runs, samples, confirm, R, f.twoSided );
		unsigned long long kept = 0;
		for ( size_t q = 0; q < runs.Buckets(); q++ )
		{
			for ( int r = 0; r < runs.Runs( q ); r++ )
			{
				const int ri = runs.Run( q, r );
				for ( int i = 0; i < runs.Count( ri ); i++ )
				{
					const float *pe = &runs.e[(size_t)( runs.ofs[ri] + i ) * 3];
					if ( !( runs.side[q] == 1 || EyeInFront( R, pe ) ) )
						continue;
					const dvec3 p( pe[0], pe[1], pe[2] );
					if ( DDot( R.n, p ) <= R.d + 1e-6 )
						continue;
					dvec3 m = MirrorPoint( p, R.n, R.d );
					if ( cull && DDot( f.n, m ) <= f.d + 1e-6 )
						continue;
					oldPairs.Pair( kept++, m, runs.Id( ri, i ) );
				}
			}
		}
		// the window sweep itself, with a count cache of its own
		MirrorWindow mw;
		double world = 0;
		for ( size_t k = 0; k < runs.box.size(); k++ )
			world = MAX( world, fabs( (double)runs.box[k] ) );
		MirrorWindowSetup( samples, confirm, R, world, mw );
		linScenes += mw.lin;
		MirrorFrontCounts mc;
		MirrorSweepScratch scratch;
		SelftestPairSink newPairs( runs, samples, confirm, R, f.twoSided );
		MirrorWindowSweep( runs, R, R, f, cull, mw, mc, NULL, 0, scratch, newPairs, st );
		// again with the face's known counts as the mirror count pass makes them (#140: MirrorItemOne's
		// runs, MirrorCountTileOne's count) and the count cache the first sweep filled
		std::vector<int> knownRun, knownCount;
		for ( size_t q = 0; q < runs.Buckets(); q++ )
		{
			for ( int r = 0; r < runs.Runs( q ); r++ )
			{
				const int ri = runs.Run( q, r );
				double fb[6];
				if ( MirrorRunKind( runs.Side( q ), R, R, f, cull, runs.Box( ri ), fb ) != MIRROR_RUN_EACH )
					continue;
				knownRun.push_back( ri );
				knownCount.push_back( (int)MirrorEyesKeptIn( runs.Side( q ), &runs.e[(size_t)runs.ofs[ri] * 3], runs.superB.data(),
															 runs.chunkB.data(), runs.ofs[ri], runs.Count( ri ), R, R, f, cull ) );
			}
		}
		MirrorKnownKept kk;
		kk.run = knownRun.data();
		kk.count = knownCount.data();
		kk.n = knownRun.size();
		SelftestPairSink knownPairs( runs, samples, confirm, R, f.twoSided );
		MirrorWindowSweep( runs, R, R, f, cull, mw, mc, &kk, 0, scratch, knownPairs, st );
		if ( oldPairs.pairs != newPairs.pairs || oldPairs.pairs != knownPairs.pairs || newPairs.pinned || knownPairs.pinned ||
			 runs.pinned )
			bad++;
		paired += (long long)oldPairs.pairs.size();
	}
	skipped = st.skipped;
	all = st.all;
	counted = st.counted;
	fronted = st.fronted;
	known = st.known;
	boxPassed = st.boxPassed;
	eyesOut = st.eyesOut;
	chunksOut = st.chunkWays[MIRROR_RUN_NONE] + st.chunkWays[MIRROR_RUN_ALL] + st.chunkWays[MIRROR_RUN_EACH] +
				st.chunkWays[MIRROR_RUN_FRONT];
	linScenesOut = linScenes;
	return bad;
}

// A face hidden so far in front of mirror r whose own candidates passed the cap (#35): the tiles
// binned the mirror's thinned set, so before the face can be tier B every candidate of the mirror
// goes through the confirmation pairs, counted again here (t.sweep) and read SWEEP_CHUNK at a time,
// mirrored and culled as the mirror loop culls s_MirrorEyes. True at the first clear ray. Left
// face-major (#39 stage B part 2b; it pins one tile at a time). Every chunk goes through ConfirmPairs
// (every kept eye with every confirm sample, its segments on the GPU path when there is one). A face mirror's
// sweep skips the eye runs that cannot reach the face through its window (SweepThroughWindow, #140);
// a displacement mirror's window is its bounds, tested pair by pair (BwVis_DispMirrorPairs), so it
// keeps the sweep below. #149: with t.playerPass set it is the search for a player eye, the same
// pairs less the env_cubemap eyes' (ConfirmPairSink leaves them out; here TestPair passes over them,
// t.cubeIds); only the ray counters count it.
static bool SweepThroughMirrorInner( int iThread, FaceThread &t, int mirror, int fi );
static bool SweepThroughMirror( int iThread, FaceThread &t, int mirror, int fi )
{
	const double t0 = Plat_FloatTime();
	const long long fed0 = s_Counters[iThread].sweepEyes;
	const bool seen = SweepThroughMirrorInner( iThread, t, mirror, fi );
	PhaseLive &l = Live( iThread );
	LiveAdd( l.mirrorSweeps, 1 );
	LiveAdd( l.mirrorSweepFed, s_Counters[iThread].sweepEyes - fed0 );
	LiveAddSeconds( l.mirrorSweepNs, Plat_FloatTime() - t0 );
	return seen;
}
static bool SweepThroughMirrorInner( int iThread, FaceThread &t, int mirror, int fi )
{
	const VisFace &f = s_Faces[fi];
	const VisFace *pR = &s_MirrorFace[mirror];
	// a displacement mirror's eyes are culled by the plane it shows, below, not its own
	CountCandidates( s_Reflective[mirror], !pR->disp, t.sweep, pR->disp );
	t.phase = "candidate sweep";
	ConfirmSamples( t, mirror );
	if ( !t.playerPass )
		s_Counters[iThread].sweptMirror++;
	if ( !pR->disp )
		return SweepThroughWindow( iThread, t, mirror, fi );
	const bool cull = !f.twoSided && !f.disp;
	while ( CandidateChunk( t.sweep, SWEEP_CHUNK, t.chunk, t.chunkPts, t.playerPass ? &t.chunkCube : NULL ) )
	{
		t.pts.clear();
		t.via.clear();
		t.ids.clear();
		if ( t.playerPass )
			t.cubeIds.clear();
		for ( size_t k = 0; k < t.chunk.size(); k++ )
		{
			const dvec3 &p = t.chunkPts[k];
			// as the mirror eyes and the mirror loop: in front of the mirror, and its image in front of the face
			if ( DDot( pR->n, p ) <= pR->d + 1e-6 )
				continue;
			dvec3 m = MirrorPoint( p, pR->n, pR->d );
			if ( cull && DDot( f.n, m ) <= f.d + 1e-6 )
				continue;
			t.pts.push_back( m );
			t.via.push_back( p );
			t.ids.push_back( t.chunk[k] );
			if ( t.playerPass && t.chunkCube[k] )
				t.cubeIds.push_back( t.chunk[k] );
		}
		if ( t.playerPass )
			std::sort( t.cubeIds.begin(), t.cubeIds.end() );
		else
			s_Counters[iThread].sweepEyes += (long long)t.pts.size();
		if ( !t.pts.empty() && ConfirmPairs( iThread, t, mirror, fi ) )
			return true;
	}
	return false;
}

static bool FaceInPvsOf( int fi, int c )
{
	for ( int k = s_FaceClOfs[fi]; k < s_FaceClOfs[fi + 1]; k++ )
	{
		if ( s_FaceCl[k] == c || PvsBit( c, s_FaceCl[k] ) )
			return true;
	}
	return false;
}

// May an eye cluster the lattice missed (no sample to ray test from) see the
// face: is one of the face's clusters in its PVS (or the cluster itself), with
// part of the cluster's eye region in front of the face's plane (any part for a
// two-sided face or a displacement)? The region is tested by RegionInFront: the
// k-DOP bound first, the cluster's exact point hull (#155) when it has one.
static bool BareMaySee( const VisFace &f, int fi, bool cull )
{
	const std::vector<int> &bare = s_pStore->BareClusters();
	for ( size_t i = 0; i < bare.size(); i++ )
	{
		if ( cull && !RegionInFront( f.n, f.d, bare[i] ) )
			continue;
		if ( !s_bBarePvs || FaceInPvsOf( fi, bare[i] ) )
			return true;
	}
	return false;
}

// Some part of face fi lies in front of reflective face R.
static bool InFrontOfMirror( const VisFace &f, const VisFace &R )
{
	const std::vector<dvec3> &pts = f.disp ? *f.tris : f.w;
	for ( size_t k = 0; k < pts.size(); k++ )
	{
		if ( DDot( R.n, pts[k] ) > R.d + 1e-6 )
			return true;
	}
	return false;
}

// Which (face, mirror) paths the PVS rules out (#140). The engine draws a reflection with the PVS of
// the player's own cluster (the SDK client's viewrender.cpp: the reflection view sets no visibility of its own), so a
// path eye -> mirror -> face needs an eye cluster whose PVS holds the mirror and the face. The mirror's
// own PVS alone would not do: VVIS takes a structural nodraw brush for solid, the engine and the rays
// see through it (f39). A face the mirror's PVS holds is traced whatever the eyes' PVS says, as tier
// A counts it (f17). So per mirror one row of the clusters a face may lie in: the PVS of the mirror's
// clusters and of every eye cluster that may see it. No row bit is missing for a mirror that is never
// ruled out: one with no cluster, a brush entity's (it can move), a displacement's (it shows the
// reflection about another surface's plane, #78). Empty without vis data. Only the traced paths ask:
// a bare mirror's rule and the viewpoints in solid, which have no PVS, stay as they were.
static std::vector<unsigned char> s_MirrorReach;	// s_Reflective.size() rows of s_RowBytes

static void MirrorReachOne( int, int r )
{
	const int fi = s_Reflective[r];
	unsigned char *reach = &s_MirrorReach[(size_t)r * s_RowBytes];
	if ( s_Faces[fi].disp || s_Faces[fi].model || s_FaceClOfs[fi] == s_FaceClOfs[fi + 1] )
	{
		memset( reach, 0xff, s_RowBytes );
		return;
	}
	auto add = [&]( int c ) {
		reach[c >> 3] |= (unsigned char)( 1 << ( c & 7 ) );
		for ( int b = 0; b < s_RowBytes; b++ )
			reach[b] |= s_Pvs[(size_t)c * s_RowBytes + b];
	};
	for ( int k = s_FaceClOfs[fi]; k < s_FaceClOfs[fi + 1]; k++ )
		add( s_FaceCl[k] );
	for ( int c = 0; c < s_nClusters; c++ )
	{
		if ( s_pEyes->clusters[c] && FaceInPvsOf( fi, c ) )
			add( c );
	}
}

static bool MirrorRuledOut( int fi, int r )
{
	if ( s_MirrorReach.empty() || s_FaceClOfs[fi] == s_FaceClOfs[fi + 1] )
		return false;
	const unsigned char *reach = &s_MirrorReach[(size_t)r * s_RowBytes];
	for ( int k = s_FaceClOfs[fi]; k < s_FaceClOfs[fi + 1]; k++ )
	{
		if ( ( reach[s_FaceCl[k] >> 3] >> ( s_FaceCl[k] & 7 ) ) & 1 )
			return false;
	}
	return true;
}

//-----------------------------------------------------------------------------
// Candidate jobs (#39 stage B part 2b). A job is something that needs candidate eyes: a face of
// the face pass, a mirror's status, or a mirror's eyes. Its buckets are the eye buckets that may
// see it (CountCandidates' PVS test), each with its BucketSide answer against the job's plane; a
// bucket's runs are its samples tile by tile. The candidate order is bucket ascending, run by run,
// index ascending, and an eye's rank is its place among the job's passing eyes in that order.
// Once every (job, run) knows how many of its eyes pass, every rank is known without walking
// anything in order (a run's first rank is a prefix sum), so the passes that read eye samples
// take the tiles in any order: each thread pins one tile, serves every job with a run in it, and
// unpins it. No loop over eye samples is job-major, and a tile is pinned only while it is read.
//-----------------------------------------------------------------------------
// Batches (faces, or mirror jobs) are closed once one of these is reached, so the buckets, runs,
// candidate lists and face samples the passes hold besides the eye cache are bounded by constants,
// never by the map or by free memory; the last group set up may pass a bound by one group. The
// mirror eyes are not under these bounds: every mirror a batch's hidden faces lie in front of is
// gathered at once and held through that batch's mirror loop (at most the cap's eyes a mirror, about
// 2 MB); MIRROR_EYE_BYTES only decides what is kept across batches (#140).
static const double JOB_RUN_BYTES = 512.0 * 1024 * 1024;		// buckets, runs and tile entries
static const double JOB_CAND_BYTES = 1024.0 * 1024 * 1024;		// candidate lists (an id and float xyz each)
static const double JOB_SAMPLE_BYTES = 1024.0 * 1024 * 1024;	// face samples, kept from setup to the mirror loop
static const int JOB_SETUP_GROUP = 64;							// jobs (faces) set up at a time
static const int FACE_BATCH_MAX = 8192;							// faces in a batch at most

struct JobRun
{
	long long first;		// the rank of its first passing eye (JobFinishOne)
	int run;				// index into s_BucketRuns
	int pass;				// its passing eyes (side 1: all of them; side 2: CountTileOne)
	int side;				// 1 every eye passes, 2 each is tested
};
struct JobBucket
{
	int c, side;			// the bucket and its BucketSide answer (1 when the job does not cull)
	int firstRun, numRuns;	// its runs in CandJob::runs: none for side 0 unless the job is traced
	long long pass;			// its passing eyes (JobFinishOne)
};
struct JobEntry				// one (job, run) a tile-major pass serves
{
	int job, jr;
};
struct CandJob
{
	int fi;					// the face whose clusters pick the buckets (a mirror's own face)
	int trace;				// -traceface: the log TraceRegion writes to, or -1
	DPlane plane;			// the back-face test: an eye passes when plane.n . e > plane.d + 1e-6
	bool cull;				// false: every eye of a bucket passes (side 1)
	bool gather;			// list the candidates (GatherTileOne)
	int planeId;			// jobs on one plane (bit for bit) share a run's count (CountTileOne)
	long long total;		// the eyes of its buckets, passing or not
	long long maySee;		// ... of the buckets whose side is not 0: at least the candidates
	std::vector<JobBucket> buckets;
	std::vector<JobRun> runs;
	std::vector<double> best;	// traced: per run, the most an eye reaches past the plane
	long long n;			// candidates (JobFinishOne)
	bool thinned;			// n > FACE_MAX_CANDIDATES: the list holds CapPositions' picks only
	bool untestable;		// CountCandidates' untestable-region rule holds
	std::vector<size_t> keep;	// thinned: the picks' ranks, ascending
	std::vector<long long> ids;	// the candidates (GatherTileOne): eye ids ...
	std::vector<float> xyz;		// ... and positions, in candidate order
	std::vector<unsigned char> cube;	// ... and 1 for an env_cubemap sample (#149; CandBytes leaves its byte out)
	CandJob()
		: fi( -1 ), trace( -1 ), cull( false ), gather( false ), planeId( 0 ), total( 0 ), maySee( 0 ), n( 0 ), thinned( false ),
		  untestable( false )
	{
		plane.n = dvec3( 0, 0, 0 );
		plane.d = 0;
	}
	// what JOB_RUN_BYTES counts
	double RunBytes() const
	{
		return (double)buckets.size() * sizeof( JobBucket ) + (double)runs.size() * ( sizeof( JobRun ) + sizeof( JobEntry ) ) +
			   (double)best.size() * sizeof( double );
	}
	// what JOB_CAND_BYTES counts: at most this many candidates are listed
	double CandBytes() const
	{
		return gather ? (double)MIN( maySee, (long long)FACE_MAX_CANDIDATES ) * ( sizeof( long long ) + 3 * sizeof( float ) ) : 0.0;
	}
};

// The job's buckets with their sides and runs, from the bucket boxes alone (no eye data).
static void JobSetup( CandJob &j )
{
	j.buckets.clear();
	j.runs.clear();
	j.best.clear();
	j.keep.clear();
	j.ids.clear();
	j.xyz.clear();
	j.cube.clear();
	j.total = j.maySee = j.n = 0;
	j.thinned = j.untestable = false;
	const int nB = (int)s_BucketCount.size();
	// a face with no cluster has no PVS row to match: as without vis data, every bucket may see it
	const bool pvs = !s_Pvs.empty() && s_FaceClOfs[j.fi] < s_FaceClOfs[j.fi + 1];
	for ( int c = 0; c < nB; c++ )
	{
		if ( !s_BucketCount[c] )
			continue;
		if ( pvs )
		{
			bool any = false;
			for ( int k = s_FaceClOfs[j.fi]; k < s_FaceClOfs[j.fi + 1] && !any; k++ )
				any = PvsBit( c, s_FaceCl[k] );
			if ( !any )
				continue;
		}
		JobBucket b;
		b.c = c;
		b.side = j.cull ? BucketSide( j.plane.n, j.plane.d, c ) : 1;
		b.firstRun = (int)j.runs.size();
		b.pass = 0;
		j.total += s_BucketCount[c];
		if ( b.side )
			j.maySee += s_BucketCount[c];
		// a traced job counts its side-0 buckets' eyes too (none passes, BucketSide's guarantee), for
		// the reach TraceRegion prints
		if ( b.side || j.trace >= 0 )
		{
			for ( int r = 0; r < BucketRunCount( c ); r++ )
			{
				JobRun jr;
				jr.first = 0;
				jr.run = s_BucketOfs[c] + r;
				jr.side = b.side == 1 ? 1 : 2;
				jr.pass = b.side == 1 ? s_BucketRuns[jr.run].count : 0;
				j.runs.push_back( jr );
			}
		}
		b.numRuns = (int)j.runs.size() - b.firstRun;
		j.buckets.push_back( b );
	}
	if ( j.trace >= 0 )
		j.best.assign( j.runs.size(), -1e300 );
}

// The jobs of the tile-major pass running, and its (job, run) entries grouped by tile (CSR).
static std::vector<CandJob *> s_PassJobs;
static std::vector<int> s_EntryOfs;			// per tile: its first entry; NumTiles() + 1 entries
static std::vector<JobEntry> s_Entries;
static std::vector<int> s_EntryTiles;		// the tiles with an entry, ascending

// Count pass (gather false): every run each job tests eye by eye (side 2). Gather pass: every run
// that adds to a job's list (passing eyes, and when thinned a pick among them).
static void BuildEntries( bool gather )
{
	const int nT = s_pStore->NumTiles();
	s_EntryOfs.assign( (size_t)nT + 1, 0 );
	auto want = [gather]( const CandJob &j, const JobRun &jr ) -> bool {
		if ( !gather )
			return jr.side == 2;
		if ( jr.pass <= 0 )
			return false;
		if ( !j.thinned )
			return true;
		std::vector<size_t>::const_iterator it = std::lower_bound( j.keep.begin(), j.keep.end(), (size_t)jr.first );
		return it != j.keep.end() && *it < (size_t)( jr.first + jr.pass );
	};
	for ( size_t q = 0; q < s_PassJobs.size(); q++ )
	{
		const CandJob &j = *s_PassJobs[q];
		if ( gather && !j.gather )
			continue;
		for ( size_t k = 0; k < j.runs.size(); k++ )
		{
			if ( want( j, j.runs[k] ) )
				s_EntryOfs[(size_t)s_BucketRuns[j.runs[k].run].tile + 1]++;
		}
	}
	for ( int t = 0; t < nT; t++ )
		s_EntryOfs[(size_t)t + 1] += s_EntryOfs[t];
	s_Entries.resize( (size_t)s_EntryOfs[nT] );
	std::vector<int> cur( s_EntryOfs.begin(), s_EntryOfs.end() - 1 );
	for ( size_t q = 0; q < s_PassJobs.size(); q++ )
	{
		const CandJob &j = *s_PassJobs[q];
		if ( gather && !j.gather )
			continue;
		for ( size_t k = 0; k < j.runs.size(); k++ )
		{
			if ( !want( j, j.runs[k] ) )
				continue;
			JobEntry e = { (int)q, (int)k };
			s_Entries[cur[s_BucketRuns[j.runs[k].run].tile]++] = e;
		}
	}
	s_EntryTiles.clear();
	for ( int t = 0; t < nT; t++ )
	{
		if ( s_EntryOfs[(size_t)t + 1] > s_EntryOfs[t] )
			s_EntryTiles.push_back( t );
	}
}

static void FreeEntries()
{
	std::vector<int>().swap( s_EntryOfs );
	std::vector<JobEntry>().swap( s_Entries );
	std::vector<int>().swap( s_EntryTiles );
}

// Jobs on one plane, bit for bit, get one plane id: their side-2 runs in a tile are counted once.
static void AssignPlaneIds()
{
	std::map< std::vector<unsigned long long>, int > ids;
	std::vector<unsigned long long> key( 4 );
	for ( size_t q = 0; q < s_PassJobs.size(); q++ )
	{
		CandJob &j = *s_PassJobs[q];
		const double v[4] = { j.plane.n.x, j.plane.n.y, j.plane.n.z, j.plane.d };
		memcpy( key.data(), v, sizeof( v ) );
		std::map< std::vector<unsigned long long>, int >::iterator it = ids.find( key );
		if ( it == ids.end() )
			it = ids.insert( std::make_pair( key, (int)ids.size() ) ).first;
		j.planeId = it->second;
	}
}

// Count pass, one tile: the passing eyes of every (job, side-2 run) in it (and for a traced job the
// most an eye reaches past its plane). The entries of one run and one plane share the count.
static void CountTileOne( int, int item )
{
	const int tile = s_EntryTiles[item];
	JobEntry *e = s_Entries.data() + s_EntryOfs[tile];
	const int m = s_EntryOfs[(size_t)tile + 1] - s_EntryOfs[tile];
	std::sort( e, e + m, []( const JobEntry &a, const JobEntry &b ) {
		const CandJob &ja = *s_PassJobs[a.job], &jb = *s_PassJobs[b.job];
		const int ra = ja.runs[a.jr].run, rb = jb.runs[b.jr].run;
		if ( ra != rb )
			return ra < rb;
		if ( ja.planeId != jb.planeId )
			return ja.planeId < jb.planeId;
		return a.job != b.job ? a.job < b.job : a.jr < b.jr;
	} );
	const EyeTileData &d = s_pStore->Pin( tile );
	for ( int a = 0; a < m; )
	{
		const CandJob &j0 = *s_PassJobs[e[a].job];
		const int run = j0.runs[e[a].jr].run, plane = j0.planeId;
		int b = a;
		bool traced = false;
		while ( b < m && s_PassJobs[e[b].job]->runs[e[b].jr].run == run && s_PassJobs[e[b].job]->planeId == plane )
		{
			traced = traced || s_PassJobs[e[b].job]->trace >= 0;
			b++;
		}
		const EyeRun &er = s_BucketRuns[run];
		const float *p = &d.xyz[(size_t)er.start * 3];
		const dvec3 &n = j0.plane.n;
		const double pd = j0.plane.d;
		int count = 0;
		double best = -1e300;
		if ( traced )
		{
			for ( int i = 0; i < er.count; i++, p += 3 )
			{
				count += EyeInFront( n, pd, p );
				best = MAX( best, n.x * p[0] + n.y * p[1] + n.z * p[2] - pd );
			}
		}
		else
		{
			for ( int i = 0; i < er.count; i++, p += 3 )
				count += EyeInFront( n, pd, p );
		}
		for ( int k = a; k < b; k++ )
		{
			CandJob &j = *s_PassJobs[e[k].job];
			j.runs[e[k].jr].pass = count;
			if ( j.trace >= 0 )
				j.best[e[k].jr] = best;
		}
		a = b;
	}
	s_pStore->Unpin( tile );
}

// After the count: per bucket its passing eyes, CountCandidates' untestable-region rule (in bucket
// order, with its -traceface lines), n, every run's first rank, and past the cap CapPositions'
// picks (a gather job only).
static void JobFinishOne( int, int item )
{
	CandJob &j = *s_PassJobs[item];
	const bool pvs = !s_Pvs.empty();
	j.n = 0;
	j.untestable = false;
	for ( size_t q = 0; q < j.buckets.size(); q++ )
	{
		JobBucket &b = j.buckets[q];
		long long pass = 0;
		if ( b.side == 1 )
			pass = s_BucketCount[b.c];
		else
		{
			for ( int k = 0; k < b.numRuns; k++ )
				pass += j.runs[(size_t)b.firstRun + k].pass;
		}
		b.pass = pass;
		if ( !pass )
		{
			// no sample in front: the bucket's pieces may still reach in front
			if ( j.cull && !j.untestable && pvs )
			{
				j.untestable = RegionInFront( j.plane.n, j.plane.d, b.c );
				if ( j.trace >= 0 && b.c < s_pStore->NumClusters() )
				{
					double best = -1e300;
					for ( int k = 0; k < b.numRuns; k++ )
						best = MAX( best, j.best[(size_t)b.firstRun + k] );
					TraceRegion( j.trace, j.plane.n, j.plane.d, b.c, j.untestable, best );
				}
			}
			continue;
		}
		j.n += pass;
	}
	if ( j.cull && j.n == 0 && !pvs )
		j.untestable = RegionInFront( j.plane.n, j.plane.d, -1 );	// no eye in front, the pieces may reach it
	long long rank = 0;
	for ( size_t q = 0; q < j.buckets.size(); q++ )
	{
		const JobBucket &b = j.buckets[q];
		if ( !b.pass )
			continue;
		for ( int k = 0; k < b.numRuns; k++ )
		{
			JobRun &jr = j.runs[(size_t)b.firstRun + k];
			jr.first = rank;
			rank += jr.pass;
		}
	}
	j.thinned = j.n > FACE_MAX_CANDIDATES;
	j.keep.clear();
	if ( j.thinned && j.gather )
	{
		// each bucket with a passing eye is one cluster run of CapCandidateEyes
		std::vector<size_t> runSize;
		for ( size_t q = 0; q < j.buckets.size(); q++ )
		{
			if ( j.buckets[q].pass )
				runSize.push_back( (size_t)j.buckets[q].pass );
		}
		CapPositions( runSize, FACE_MAX_CANDIDATES, j.keep );
	}
}

// The count pass over the jobs: tile by tile, then each job finished.
static void RunCount( std::vector<CandJob *> &jobs )
{
	s_PassJobs.swap( jobs );
	AssignPlaneIds();
	BuildEntries( false );
	RunThreadsBatched( (int)s_EntryTiles.size(), CountTileOne );
	FreeEntries();
	// a tile remade here (past the cache budget) left the generator's scratch, one per thread that made
	// one: freed now, so it never sits beside the next pass's buffers
	TrimEyeScratch();
	RunThreadsBatched( (int)s_PassJobs.size(), JobFinishOne );
	s_PassJobs.swap( jobs );
	s_PassJobs.clear();
}

// Jobs made by a callback and run in chunks (RunJobsChunked).
static void ( *s_JobMake )( int k, CandJob &j );
static std::vector<CandJob> s_ChunkJobs;
static int s_ChunkAt, s_ChunkBase;

static void JobMakeOne( int, int item )
{
	s_JobMake( s_ChunkBase + item, s_ChunkJobs[(size_t)s_ChunkAt + item] );
}

static void RunGather( std::vector<CandJob *> &jobs );

// Jobs 0 .. count-1, made by make(k, job) (JobSetup inside; any thread) JOB_SETUP_GROUP at a time and
// run in chunks within the batch bounds: the count pass, with 'gather' the gather pass, then
// done(k, job) on the main thread in order.
static void RunJobsChunked( int count, bool gather, void ( *make )( int, CandJob & ), void ( *done )( int, CandJob & ) )
{
	s_JobMake = make;
	int next = 0;
	while ( next < count )
	{
		s_ChunkJobs.clear();
		const int first = next;
		double runBytes = 0, candBytes = 0;
		while ( next < count && runBytes <= JOB_RUN_BYTES && candBytes <= JOB_CAND_BYTES )
		{
			const int k = MIN( JOB_SETUP_GROUP, count - next );
			const size_t at = s_ChunkJobs.size();
			s_ChunkJobs.resize( at + k );
			s_ChunkAt = (int)at;
			s_ChunkBase = next;
			BatchedQuiet( true );	// a bar per JOB_SETUP_GROUP jobs says nothing
			RunThreadsBatched( k, JobMakeOne );
			BatchedQuiet( false );
			for ( int i = 0; i < k; i++ )
			{
				runBytes += s_ChunkJobs[at + i].RunBytes();
				candBytes += s_ChunkJobs[at + i].CandBytes();
			}
			next += k;
		}
		std::vector<CandJob *> jobs;
		for ( size_t i = 0; i < s_ChunkJobs.size(); i++ )
			jobs.push_back( &s_ChunkJobs[i] );
		RunCount( jobs );
		if ( gather )
			RunGather( jobs );
		for ( size_t i = 0; i < s_ChunkJobs.size(); i++ )
			done( first + (int)i, s_ChunkJobs[i] );
	}
	std::vector<CandJob>().swap( s_ChunkJobs );
	s_JobMake = NULL;
}

// Gather pass, one tile: every listed candidate of every (job, run) entry in it, written at the
// place its rank gives (past the cap: the place of its pick). A side-1 run needs no plane test.
static void GatherTileOne( int, int item )
{
	const int tile = s_EntryTiles[item];
	const JobEntry *e = s_Entries.data() + s_EntryOfs[tile];
	const int m = s_EntryOfs[(size_t)tile + 1] - s_EntryOfs[tile];
	const EyeTileData &d = s_pStore->Pin( tile );
	for ( int a = 0; a < m; a++ )
	{
		CandJob &j = *s_PassJobs[e[a].job];
		const JobRun &jr = j.runs[e[a].jr];
		const EyeRun &er = s_BucketRuns[jr.run];
		const float *p = &d.xyz[(size_t)er.start * 3];
		const dvec3 &n = j.plane.n;
		const double pd = j.plane.d;
		if ( !j.thinned )
		{
			size_t pos = (size_t)jr.first;
			const size_t end = (size_t)( jr.first + jr.pass );
			for ( int i = 0; i < er.count; i++ )
			{
				const float *q = p + (size_t)i * 3;
				if ( jr.side == 2 && !EyeInFront( n, pd, q ) )
					continue;
				// checked before the write: one eye past the count pass's would land in the next run's place
				if ( pos == end )
					Error( "bspwalk: eye tile %d run gave more passing eyes on the gather pass than the %d of the count pass\n",
						   tile, jr.pass );
				j.ids[pos] = EyeId( tile, er.start + i );
				memcpy( &j.xyz[pos * 3], q, 3 * sizeof( float ) );
				j.cube[pos] = d.source[(size_t)er.start + i] == EYESRC_CUBEMAP;
				pos++;
			}
			if ( pos != end )
				Error( "bspwalk: eye tile %d run gave %lld passing eyes on the gather pass, %d on the count pass\n", tile,
					   (long long)pos - jr.first, jr.pass );
			continue;
		}
		const size_t lo = (size_t)jr.first, hi = (size_t)( jr.first + jr.pass );
		size_t k = std::lower_bound( j.keep.begin(), j.keep.end(), lo ) - j.keep.begin();
		const size_t kEnd = std::lower_bound( j.keep.begin(), j.keep.end(), hi ) - j.keep.begin();
		if ( jr.side == 1 )
		{
			for ( ; k < kEnd; k++ )
			{
				const int i = (int)( j.keep[k] - lo );
				j.ids[k] = EyeId( tile, er.start + i );
				memcpy( &j.xyz[k * 3], p + (size_t)i * 3, 3 * sizeof( float ) );
				j.cube[k] = d.source[(size_t)er.start + i] == EYESRC_CUBEMAP;
			}
			continue;
		}
		size_t jj = 0;	// place among the run's passing eyes
		for ( int i = 0; i < er.count && k < kEnd; i++ )
		{
			const float *q = p + (size_t)i * 3;
			if ( !EyeInFront( n, pd, q ) )
				continue;
			if ( lo + jj == j.keep[k] )
			{
				j.ids[k] = EyeId( tile, er.start + i );
				memcpy( &j.xyz[k * 3], q, 3 * sizeof( float ) );
				j.cube[k] = d.source[(size_t)er.start + i] == EYESRC_CUBEMAP;
				k++;
			}
			jj++;
		}
		if ( k != kEnd )
			Error( "bspwalk: eye tile %d run lost %d picks on the gather pass\n", tile, (int)( kEnd - k ) );
	}
	s_pStore->Unpin( tile );
}

// The gather pass over the jobs that list their candidates (CandJob::gather): their lists sized,
// then filled tile by tile.
static void RunGather( std::vector<CandJob *> &jobs )
{
	s_PassJobs.swap( jobs );
	for ( size_t q = 0; q < s_PassJobs.size(); q++ )
	{
		CandJob &j = *s_PassJobs[q];
		if ( !j.gather )
			continue;
		const size_t len = j.thinned ? j.keep.size() : (size_t)j.n;
		j.ids.assign( len, -1 );
		j.xyz.assign( len * 3, 0.0f );
		j.cube.assign( len, 0 );
	}
	BuildEntries( true );
	RunThreadsBatched( (int)s_EntryTiles.size(), GatherTileOne );
	FreeEntries();
	TrimEyeScratch();	// as RunCount
	s_PassJobs.swap( jobs );
	s_PassJobs.clear();
}

// Mirror status (#39 stage B part 2b): s_MirrorBare and s_MirrorCapped of every mirror a face of the
// face pass lies in front of, from counts alone, in one tile-major count pass before the face pass.
// Each is a pure function of the mirror (MirrorStatusDone has the rules), so working out more of
// them than the face pass reads changes no verdict.
static std::vector<unsigned char> s_MirrorStatus;	// per s_Reflective: its status is set
static std::vector<int> s_StatusMirrors;			// the mirrors MirrorStatusPass works out
static std::vector<unsigned char> s_MirrorNeed;

static void MirrorNeedOne( int, int r )
{
	const VisFace &R = s_MirrorFace[r];
	for ( size_t i = 0; i < s_PassFaces.size(); i++ )
	{
		const int fi = s_PassFaces[i];
		if ( fi != s_Reflective[r] && InFrontOfMirror( s_Faces[fi], R ) )
		{
			s_MirrorNeed[r] = 1;
			return;
		}
	}
}

// The status job: the eyes that may see the mirror, culled by the plane it shows (a displacement's
// candidates are not culled by their own plane: JobFinishOne's untestable rule on the plane it
// shows is what the status needs, and the count of every eye that may see it decides the cap).
static void MirrorStatusMake( int k, CandJob &j )
{
	const int r = s_StatusMirrors[k];
	const VisFace &R = s_MirrorFace[r];
	j.fi = s_Reflective[r];
	j.trace = !R.disp && Traced( j.fi ) ? j.fi : -1;
	j.plane.n = R.n;
	j.plane.d = R.d;
	j.cull = true;
	j.gather = false;
	JobSetup( j );
}

// MIRROR_BARE when a bare eye cluster may see the mirror from in front, or an eye region that may
// see it is untestable against the plane it shows (JobFinishOne's rule); else MIRROR_SOLID when a
// viewpoint sample in solid lies in front of it; else MIRROR_TESTED. Capped when more eyes may see
// it than the cap: those in front of it, or for a displacement every one (its candidates are not
// culled by its own plane).
static void MirrorStatusDone( int k, CandJob &j )
{
	const int r = s_StatusMirrors[k], f = s_Reflective[r];
	const VisFace &R = s_MirrorFace[r];
	unsigned char bare = BareMaySee( R, f, true ) || j.untestable ? MIRROR_BARE : MIRROR_TESTED;
	const bool capped = ( R.disp ? j.total : j.n ) > FACE_MAX_CANDIDATES;
	s_MirrorCapped[r] = capped;
	if ( capped )
		s_FaceCapped[f].store( 1, std::memory_order_relaxed );
	if ( bare == MIRROR_TESTED && SolidViewInFront( R, true ) )
		bare = MIRROR_SOLID;
	s_MirrorBare[r] = bare;
	s_MirrorStatus[r] = 1;
}

static void MirrorStatusPass()
{
	const int nR = (int)s_Reflective.size();
	VisPhase phase( NULL, "%s: mirror status (%d mirrors)", FacePassName(), nR );
	s_MirrorStatus.assign( nR, 0 );
	s_MirrorNeed.assign( nR, 0 );
	RunThreadsBatched( nR, MirrorNeedOne );
	s_StatusMirrors.clear();
	for ( int r = 0; r < nR; r++ )
	{
		if ( s_MirrorNeed[r] )
			s_StatusMirrors.push_back( r );
	}
	RunJobsChunked( (int)s_StatusMirrors.size(), false, MirrorStatusMake, MirrorStatusDone );
	std::vector<int>().swap( s_StatusMirrors );
	std::vector<unsigned char>().swap( s_MirrorNeed );
}

// Does face fi lie partly in front of a mirror that a bare eye cluster may see
// (s_MirrorBare MIRROR_BARE)? The mirror loop (FaceMirrorOne) keeps such a face visible with
// no ray test whenever the face's own rays all fail, so the face is visible
// whatever they find: deciding that first skips them. On fightspace3 one large
// face spent 148 s in direct rays that all failed before the mirror loop kept it
// visible this way. The face's reason is then no_eye where a clear ray would
// have made it ray; its tier is the same. A MIRROR_SOLID mirror is left to the
// mirror loop, which tries the rays first so that solid_view counts only the
// faces the rule keeps.
static bool InFrontOfBareMirror( int fi )
{
	for ( size_t r = 0; r < s_Reflective.size(); r++ )
	{
		if ( s_Reflective[r] == fi || !InFrontOfMirror( s_Faces[fi], s_MirrorFace[r] ) )
			continue;
		if ( !s_MirrorStatus[r] )
			Error( "bspwalk: mirror %d's status read before MirrorStatusPass set it\n", (int)r );
		if ( s_MirrorBare[r] == MIRROR_BARE )
			return true;
	}
	return false;
}

//-----------------------------------------------------------------------------
// The face pass (#39 stage B part 2b). The faces of s_PassFaces go in batches of consecutive faces,
// closed by the JOB_* bounds (BSPWALK_FACE_BATCH forces a smaller one, a test hook). Per batch:
//   A (FaceSetupOne, per face, no eye data): the bare-cluster and bare-mirror rules, the face's
//     samples, its job (buckets, sides, runs);
//   B (RunCount, tile-major): the passing eyes of every (face, side-2 run); per face then the
//     untestable-region rule (its exact point hull, #155), n, the thinning picks;
//   C (RunGather, tile-major): each face's candidate list, every passing eye or the picks;
//   D (FaceTraceOne, per face): the binned tiles, with the confirmation pairs unless thinned, on the
//     GPU through the sweep kernel with a slot of the face's eyes and samples per thread (#176);
//   E (RunSweep, block-major): the thinned faces D left hidden, every candidate paired;
//   F (GatherMirrorEyes, then FaceMirrorOne per face): the mirror loop and the viewpoints in solid;
//     then (#155) the untestable faces the rays left hidden, no_eye at the last refinement level
//     and left hidden for the next level's finer eyes at any level before it.
// Each face meets the rules in the order the one-face-at-a-time pass had them, with the same
// candidates, picks and pairs, so the same verdict; only the order of the work changed.
//-----------------------------------------------------------------------------
// A face of the face pass, from its setup to the end of its batch.
struct PassFace
{
	int fi;
	bool done;							// decided (VisibleSet called, or for playerOnly PlayerSet)
	bool swept;							// its candidates passed the cap: the candidate sweep pairs them all
	// #149: the face is visible already and only a player eye is searched for (the step's rays with
	// FaceThread::playerPass); no rule or verdict but PlayerSet is applied, and no counter but the
	// rays moves. cubeSeen: it came into the pass so (only cubemap eyes saw it at an earlier step or
	// level); playerOnly is also set when this pass's own rays first saw it with a cubemap eye among
	// the candidates (FaceSeenByAny).
	bool cubeSeen, playerOnly;
	int slot;							// the sweep: its GPU sample slot, or -1
	size_t cursor;						// the sweep: its next entry of byTile
	std::vector<FaceSample> samples;	// SampleFace's, kept to the mirror loop
	std::vector<int> byTile;			// the sweep: its runs (into job.runs) with a passing eye, by tile
	CandJob job;
	PassFace() : fi( -1 ), done( false ), swept( false ), cubeSeen( false ), playerOnly( false ), slot( -1 ), cursor( 0 ) {}
};
static std::vector<PassFace> s_Batch;
static size_t s_BatchAt;			// FaceSetupOne: the batch's first face of the group being set up

// Hands a face's samples to the thread's FaceThread (TestPair, TraceTiles and ConfirmPairs read
// t.samples) for one step, and takes them back.
struct FaceSamples
{
	FaceThread &t;
	PassFace &p;
	FaceSamples( FaceThread &ft, PassFace &pf ) : t( ft ), p( pf ) { t.samples.swap( p.samples ); }
	~FaceSamples() { t.samples.swap( p.samples ); }
	FaceSamples( const FaceSamples & ) = delete;
	FaceSamples &operator=( const FaceSamples & ) = delete;
};

// #176: stage D's face may use the sweep kernel while this lives (StageSlotReady fills the thread's
// slot on the first use); a later face fills it anew.
struct FaceStageSlot
{
	FaceThread &t;
	explicit FaceStageSlot( FaceThread &ft ) : t( ft ) { t.stageSlot = SLOT_WANTED; }
	~FaceStageSlot() { t.stageSlot = SLOT_OFF; }
	FaceStageSlot( const FaceStageSlot & ) = delete;
	FaceStageSlot &operator=( const FaceStageSlot & ) = delete;
};

// The face's verdict. Every caller's reason is a player's (#149): a clear pair the search for a player
// eye found or one with no cubemap eye to have come from, or a rule that keeps the face visible
// untested (no_eye, solid_view, a thinned list or a capped mirror, where a player eye can never be
// ruled out). A face visible already (playerOnly) keeps the reason it has.
static void FaceDecide( PassFace &p, int why )
{
	if ( !p.playerOnly )
		VisibleSet( p.fi, why + 1 );
	PlayerSet( p.fi );
	p.done = true;
}

// #149: the all-eye rays saw the face with an env_cubemap eye among the eyes they paired (which
// pair it was the GPU does not say), or the solid block found that only env_cubemap viewpoints
// in solid see it (#177 item 2): visible for that reason, and the search for a player eye
// goes on from here.
static void FaceSeenByAny( PassFace &p, int why )
{
	VisibleSet( p.fi, why + 1 );
	p.playerOnly = true;
}

// The face's samples grouped in FACE_TILE cubes (t.tiles), for TraceTiles.
static void FaceTiles( FaceThread &t )
{
	t.tiles.clear();
	for ( size_t i = 0; i < t.samples.size(); i++ )
		t.tiles.push_back( std::make_pair( TileKey( t.samples[i].p ), (int)i ) );
	std::sort( t.tiles.begin(), t.tiles.end() );
}

// BSPWALK_FACE_ONLY=<face>,<face>,...: a measuring hook, read once per run (RunFacePass), that sends
// only those faces through the face pass; every other face it would test is left as it is, so the
// tiers are wrong for them. For timing one face's steps on a map whose whole face pass takes hours.
static std::vector<int> s_FaceOnly;

// A: the rules that need no candidate, the samples and the job.
static void FaceSetupOne( int iThread, int item )
{
	PassFace &p = s_Batch[s_BatchAt + item];
	const int fi = p.fi;
	if ( Settled( fi ) || ( !s_FaceOnly.empty() && !std::binary_search( s_FaceOnly.begin(), s_FaceOnly.end(), fi ) ) )
	{
		p.done = true;
		return;
	}
	p.cubeSeen = p.playerOnly = VisibleGet( fi ) != 0;	// #149: only cubemap eyes have seen it so far
	LiveFace live( iThread, fi, 0 );
	FaceThread &t = s_FaceThreads[iThread];
	const VisFace &f = s_Faces[fi];
	const bool traced = Traced( fi );
	// No ray test is possible from an eye cluster without samples (a piece that only grazes a thin
	// leaf, missing every vertex and lattice point) that may see the face, or for a face without
	// samples: it stays visible. Clusters added for reflective faces are not eye piece clusters; the
	// mirror pass decides those. The first two tests need no samples, so they run before the face is
	// sampled.
	if ( BareMaySee( f, fi, !f.twoSided && !f.disp ) || InFrontOfBareMirror( fi ) )
	{
		if ( traced )
			TraceF( fi, "  face pass: no_eye: a bare eye cluster may see it, or it lies in front of a mirror one may see\n" );
		FaceDecide( p, WHY_NOEYE );
		return;
	}
	double spUsed;
	SampleFace( f, p.samples, spUsed );
	// a face here only for its player search (#149) is not counted: the widened-spacing figures
	// stay those of the faces the pass tested before the class existed
	if ( spUsed > s_pVisOpts->faceSpacing && !p.cubeSeen )
	{
		t.facesWidened++;
		t.spacingMax = MAX( t.spacingMax, spUsed );
	}
	if ( p.samples.empty() )
	{
		if ( traced )
			TraceF( fi, "  face pass: no_eye: no face sample\n" );
		FaceDecide( p, WHY_NOEYE );
		return;
	}
	// The eyes that may see the face: those in clusters whose PVS holds one of its clusters (all eyes
	// without vis data, or for a face with no cluster), in front of its plane unless it is two-sided
	// or a displacement. With vis data the samples of viewpoints in solid hold cluster -1, so they are
	// in no bucket and not candidates (SolidSeesFace decides for them); without vis data they are
	// bucketed with every other eye and are candidates too.
	CandJob &j = p.job;
	j.fi = fi;
	j.trace = traced ? fi : -1;
	j.plane.n = f.n;
	j.plane.d = f.d;
	j.cull = !f.twoSided && !f.disp;
	j.gather = true;
	JobSetup( j );
}

// #149, D for a face only cubemap eyes have seen so far: the binned tiles and the confirmation pairs
// over its candidates less the env_cubemap ones (t.cubeIds). Past the cap the list is a thinning: a
// clear pair of its player picks settles the face, but none settles nothing, so every candidate
// less the env_cubemap eyes then goes through the candidate sweep (E), as for a face still hidden
// (d1_trainstation_02's face 16625, the face the class was asked for, passes the cap at the 4u
// level: claimed as a player's untested there, it never came out cubemap_only). Found nothing: the
// mirror loop searches on.
static void FacePlayerSearch( int iThread, FaceThread &t, PassFace &p )
{
	const int fi = p.fi;
	if ( p.job.thinned )
	{
		t.playerPass = true;
		const bool pick = !t.pts.empty() && TraceTiles( iThread, t, -1, fi, false );
		t.playerPass = false;
		if ( pick )
		{
			if ( t.trace >= 0 )
				TraceF( fi, "  face pass: the search for a player eye found a clear pair among the thinned picks (player)\n" );
			FaceDecide( p, WHY_RAY );
			return;
		}
		p.swept = true;
		if ( t.trace >= 0 )
			TraceF( fi, "  face pass: its candidates passed the cap: every candidate but the env_cubemap eyes goes to the "
						"candidate sweep, for a player eye\n" );
		return;
	}
	t.playerPass = true;
	const bool seen = !t.pts.empty() && TraceTiles( iThread, t, -1, fi, true );
	t.playerPass = false;
	if ( t.trace >= 0 )
		TraceF( fi, "  face pass: the search for a player eye (the candidates less %d env_cubemap eye(s)) %s\n",
				(int)t.cubeIds.size(), seen ? "found a clear pair (player)" : "found none" );
	if ( seen )
		FaceDecide( p, WHY_RAY );
}

// D: the binned tiles over the face's candidates (all of them, or past the cap CapPositions' picks),
// with the confirmation pairs unless the list is thinned.
static void FaceTraceOne( int iThread, int item )
{
	PassFace &p = s_Batch[item];
	if ( p.done )
		return;
	const int fi = p.fi;
	FaceThread &t = s_FaceThreads[iThread];
	FaceSamples hold( t, p );
	FaceStageSlot stageSlot( t );
	LiveFace live( iThread, fi, (long long)p.job.ids.size() );
	t.trace = Traced( fi ) ? fi : -1;
	t.phase = "";
	// Displacement samples are not back-face culled: a folded displacement's triangles can face away
	// from its base face, so a sample normal forced to the base side would cull real front-side eyes.
	t.twoSided = s_Faces[fi].twoSided || s_Faces[fi].disp;
	FaceTiles( t );
	CandJob &j = p.job;
	const size_t n = j.ids.size();
	t.ids.assign( j.ids.begin(), j.ids.end() );
	t.pts.resize( n );
	for ( size_t k = 0; k < n; k++ )
		t.pts[k] = dvec3( j.xyz[k * 3], j.xyz[k * 3 + 1], j.xyz[k * 3 + 2] );
	// #149: the env_cubemap eyes among the candidates, for the search for a player eye
	t.cubeIds.clear();
	for ( size_t k = 0; k < n && k < j.cube.size(); k++ )
	{
		if ( j.cube[k] )
			t.cubeIds.push_back( t.ids[k] );
	}
	std::sort( t.cubeIds.begin(), t.cubeIds.end() );
	std::vector<long long>().swap( j.ids );
	std::vector<float>().swap( j.xyz );
	std::vector<unsigned char>().swap( j.cube );
	if ( t.trace >= 0 )
		TraceF( fi, "  face pass: %d samples, %d candidate eyes (%d env_cubemap)%s; GPU path: %s%s\n", (int)t.samples.size(),
				(int)t.ids.size(), (int)t.cubeIds.size(), j.thinned ? " (thinned past the cap)" : "",
				VisGpuQueue() ? "yes (pairs not named; -cpuvis names them)" : "no",
				p.playerOnly ? "; only cubemap eyes have seen it so far: a player eye is searched for" : "" );
	if ( p.playerOnly )
	{
		FacePlayerSearch( iThread, t, p );
		return;
	}
	if ( !t.pts.empty() && TraceTiles( iThread, t, -1, fi, !j.thinned ) )
	{
		if ( t.trace >= 0 )
		{
			TraceF( fi, "  face pass: ray (%s)\n", t.phase );
			if ( VisGpuQueue() )
			{
				// the GPU names no pair (#85): the same pairs again on the CPU, for the log only
				TraceF( fi, "  face pass: the same pairs replayed on the CPU for this log (the verdict is the GPU's):\n" );
				t.cpuReplay = true;
				const bool cpu = TraceTiles( iThread, t, -1, fi, !j.thinned );
				t.cpuReplay = false;
				t.arcs.clear();
				t.segs.clear();
				if ( !cpu )
					TraceF( fi, "  face pass: the CPU replay found no clear pair (the GPU's margins let one through)\n" );
			}
		}
		// #149: with an env_cubemap eye among the paired ones the clear pair may be its: search again
		// without them (past the cap: among the picks, then by the candidate sweep, FacePlayerSearch)
		if ( t.cubeIds.empty() )
		{
			FaceDecide( p, WHY_RAY );
			return;
		}
		FaceSeenByAny( p, WHY_RAY );
		FacePlayerSearch( iThread, t, p );
		return;
	}
	// Past the cap the tiles bin a thinned set; no face may be called hidden from that alone (#35):
	// every candidate then goes through the candidate sweep (E).
	if ( j.thinned )
	{
		p.swept = true;
		if ( t.trace >= 0 )
			TraceF( fi, "  face pass: no clear pair in the binned tiles (a thinned set): every candidate goes to the candidate "
						"sweep\n" );
	}
}

//-----------------------------------------------------------------------------
// E: the candidate sweep (#35), block-major. The faces the binned tiles left hidden whose
// candidates passed the cap: before such a face can be tier B every candidate goes through the
// confirmation pairs (ConfirmPairs' rule, #196: every candidate eye with every face sample). The eye
// tiles their candidates lie in are walked in tile order in blocks of at most SWEEP_BLOCK_EYES
// samples (or one larger tile); per block they are pinned once and, for the sweep kernel, uploaded
// once, and each pending face pairs its passing eyes of the block, SWEEP_CHUNK at a time, in their
// candidate order (JobRun::first and on). The verdict is an OR over a fixed set of pairs, so the
// order changes only where a face stops: at its first clear pair. Blocks in tile order and each
// face's work in a block on one thread keep the ray counters the same at any thread count. On the
// GPU path the sweep kernel (__raygen__sweep, SweepPairs) pairs on the device, 4 B an eye instead of
// 48 B a segment, as stage D's pairs do (#176); -cpuvis, -vischeck, -visgpusim, a failed launch or a device
// that cannot hold a block take the same blocks through ConfirmPairs (-vischeck: their first part only,
// the rest through the kernel, #196).
// #149: a face's eyes of a block go in two lots, the player eyes and then the env_cubemap eyes. A
// clear pair of the first lot is a player's and ends the face. A
// clear pair of the second makes a hidden face visible (FaceSeenByAny) and the sweep goes on through
// the blocks that follow for a player eye alone; a face only cubemap eyes had seen before the sweep
// (FacePlayerSearch) is swept that way from the start. The pairs are the same ones, so which faces
// end hidden is unchanged; a face found by a cubemap eye is swept further than it was.
//-----------------------------------------------------------------------------
// Samples per block: 48 MB of float positions to upload, the most the pinned block holds.
static const size_t SWEEP_BLOCK_EYES = (size_t)1 << 22;
static std::vector<PassFace *> s_Pending;
static std::vector<int> s_BlockTiles;		// the block's tiles, ascending (pinned by the main thread)
static std::vector<size_t> s_BlockOfs;		// ... each one's first sample in the block's upload (+ the total)
static bool s_BlockGpu;						// the block's eyes are on the device
static bool s_BlockCube;					// the block holds an env_cubemap eye (#149)
static int s_BlockIndex;
static bool s_SweepWarned;

// SweepEyes' fill: samples [first, first + count) of the block, its tiles one after another.
static void BlockEyeFill( void *, size_t first, size_t count, float *out )
{
	size_t k = std::upper_bound( s_BlockOfs.begin(), s_BlockOfs.end(), first ) - s_BlockOfs.begin() - 1;
	while ( count && k < s_BlockTiles.size() )
	{
		const EyeTileData &d = s_pStore->Pinned( s_BlockTiles[k] );
		const size_t at = first - s_BlockOfs[k];
		const size_t take = MIN( count, (size_t)d.Count() - at );
		memcpy( out, &d.xyz[at * 3], take * 3 * sizeof( float ) );
		out += take * 3;
		first += take;
		count -= take;
		k++;
	}
}

// One chunk of a face's sweep (t.chunkIdx, chunkEye, chunkId: each eye's index in the block's upload,
// its position and its id): every eye with every confirm sample (#196). True at a clear pair the CPU
// re-check (ClearRecheckBlocked: the one-way occluders, the real brushes at their margin) lets through.
static bool SweepChunk( int iThread, FaceThread &t, PassFace &p )
{
	const size_t n = t.chunkIdx.size();
	if ( !n )
		return false;
	const int fi = p.fi;
	const size_t nS = t.confirm.size();
	if ( s_BlockGpu && p.slot >= 0 && !s_bVisGpuOff.load( std::memory_order_relaxed ) )
	{
		// The pairs go in the confirmation order (SweepConfirmation): the places [0, orderFirst) of the
		// face's order with every eye of the chunk, then the rest, cut into launches of at most
		// SWEEP_LAUNCH_PAIRS pairs. #141: with the re-check on, a launch lists its clear pairs, and the list
		// is whole because a launch makes fewer pairs than BW_SWEEP_OUT_CAP; a longer list once sent the
		// whole chunk through ConfirmPairs below, whose re-check of every GPU-clear group has no device
		// filter. The answer is an OR over the pairs: the launches in order, up to the first one seen, give
		// the chunk's, however the chunk is cut.
		long long traced = 0;
		if ( s_bVisCheck )
		{
			// -vischeck compares the two paths on the first part (ConfirmPairs, through the arc kernel and
			// the CPU); the kernel takes the rest
			t.pts.resize( n );
			t.ids.assign( t.chunkId.begin(), t.chunkId.end() );
			for ( size_t i = 0; i < n; i++ )
				t.pts[i] = dvec3( t.chunkEye[i][0], t.chunkEye[i][1], t.chunkEye[i][2] );
			s_Counters[iThread].sweepEyes += (long long)n;
			if ( ConfirmPairs( iThread, t, -1, fi, true, &traced ) )
				return true;
		}
		// each eye counted once per chunk, at the first part's launches (above with -vischeck)
		const int r = SweepConfirmation( iThread, t, fi, p.slot, t.chunkIdx.data(), n,
										 [&t]( size_t i ) { return dvec3( t.chunkEye[i][0], t.chunkEye[i][1], t.chunkEye[i][2] ); },
										 traced, &s_Counters[iThread].sweepEyes );
		if ( r != SWEEP_UNDONE )
		{
			const bool seen = r == SWEEP_SEEN;
			if ( !seen )
				PairStatsAdd( fi, -1, (long long)n, (long long)nS, traced );	// #196: the chunk, as ConfirmPairs counts its own
			if ( seen && t.trace >= 0 )
			{
				// the kernel names no pair (#85): the chunk's pairs again on the CPU, for the log only
				TraceF( fi, "  face pass: candidate sweep block %d: the sweep kernel found a clear pair; the chunk's pairs "
							"replayed on the CPU for this log (the verdict is the GPU's):\n", s_BlockIndex );
				t.pts.resize( n );
				t.ids.assign( t.chunkId.begin(), t.chunkId.end() );
				for ( size_t i = 0; i < n; i++ )
					t.pts[i] = dvec3( t.chunkEye[i][0], t.chunkEye[i][1], t.chunkEye[i][2] );
				t.cpuReplay = true;
				const bool cpu = ConfirmPairs( iThread, t, -1, fi );
				t.cpuReplay = false;
				t.arcs.clear();
				t.segs.clear();
				if ( !cpu )
					TraceF( fi, "  face pass: the CPU replay found no clear pair (the GPU's margins let one through)\n" );
			}
			return seen;
		}
		// this chunk goes through ConfirmPairs (after a failed launch, it and the rest on the CPU)
	}
	t.pts.resize( n );
	t.ids.assign( t.chunkId.begin(), t.chunkId.end() );
	for ( size_t i = 0; i < n; i++ )
		t.pts[i] = dvec3( t.chunkEye[i][0], t.chunkEye[i][1], t.chunkEye[i][2] );
	s_Counters[iThread].sweepEyes += (long long)n;
	return ConfirmPairs( iThread, t, -1, fi );
}

static void SweepChunkClear( FaceThread &t )
{
	t.chunkIdx.clear();
	t.chunkEye.clear();
	t.chunkId.clear();
}

// E, one block, one pending face: its passing eyes of the block's tiles, in candidate order, a chunk at a time.
static void SweepBlockOne( int iThread, int item )
{
	PassFace &p = *s_Pending[item];
	if ( p.done )
		return;
	const int fi = p.fi;
	FaceThread &t = s_FaceThreads[iThread];
	FaceSamples hold( t, p );
	LiveFace live( iThread, fi, p.job.n );
	t.trace = Traced( fi ) ? fi : -1;
	t.phase = "candidate sweep";
	t.twoSided = s_Faces[fi].twoSided || s_Faces[fi].disp;
	ConfirmSamples( t, -1 );
	const CandJob &j = p.job;
	const int lastTile = s_BlockTiles.back();
	const size_t cursor0 = p.cursor;
	size_t blockEnd = cursor0;	// the cursor past the block's last run of the face (lot 0's walk reaches it)
	// lot 0: the block's player eyes; lot 1: its env_cubemap eyes, for a face nothing has seen yet (#149)
	for ( int lot = 0; lot < 2; lot++ )
	{
		if ( lot == 1 && ( p.playerOnly || !s_BlockCube ) )
			break;
		p.cursor = cursor0;
		SweepChunkClear( t );
		bool seen = false;
		while ( !seen && p.cursor < p.byTile.size() )
		{
			const JobRun &jr = j.runs[p.byTile[p.cursor]];
			const EyeRun &er = s_BucketRuns[jr.run];
			if ( er.tile > lastTile )
				break;
			p.cursor++;
			const size_t bt = std::lower_bound( s_BlockTiles.begin(), s_BlockTiles.end(), er.tile ) - s_BlockTiles.begin();
			if ( bt >= s_BlockTiles.size() || s_BlockTiles[bt] != er.tile )
				Error( "bspwalk: the candidate sweep's block lacks eye tile %d\n", er.tile );
			const EyeTileData &d = s_pStore->Pinned( er.tile );
			const float *e = &d.xyz[(size_t)er.start * 3];
			const unsigned char *src = &d.source[er.start];
			// the passing eyes are counted whichever lot they go to: the count pass's number for the run
			unsigned long long rank = (unsigned long long)jr.first;
			for ( int i = 0; i < er.count && !seen; i++, e += 3 )
			{
				if ( jr.side == 2 && !EyeInFront( j.plane.n, j.plane.d, e ) )
					continue;
				rank++;
				if ( ( src[i] == EYESRC_CUBEMAP ) != ( lot == 1 ) )
					continue;
				t.chunkIdx.push_back( (unsigned int)( s_BlockOfs[bt] + er.start + i ) );
				t.chunkEye.push_back( e );
				t.chunkId.push_back( EyeId( er.tile, er.start + i ) );
				if ( t.chunkIdx.size() >= SWEEP_CHUNK )
				{
					seen = SweepChunk( iThread, t, p );
					SweepChunkClear( t );
				}
			}
			if ( !seen && rank != (unsigned long long)( jr.first + jr.pass ) )
				Error( "bspwalk: eye tile %d run gave %lld passing eyes on the candidate sweep, %d on the count pass\n", er.tile,
					   (long long)( rank - jr.first ), jr.pass );
		}
		if ( !seen )
			seen = SweepChunk( iThread, t, p );
		SweepChunkClear( t );
		if ( lot == 0 && !seen )
			blockEnd = p.cursor;
		if ( !seen )
			continue;
		// a find stops the walk inside the block: the face, if it stays pending (lot 1), starts the next
		// block at its own runs, not at the rest of this one's (which the next block does not hold)
		p.cursor = blockEnd;
		if ( t.trace >= 0 )
			TraceF( fi, lot == 0 ?"  face pass: ray (candidate sweep, block %d%s)\n"
								 : "  face pass: ray (candidate sweep, block %d, from an env_cubemap eye%s)\n", s_BlockIndex,
					lot == 1 ? ": the sweep goes on for a player eye" : p.playerOnly ? ": a player eye" : "" );
		// the counters are the sweep's own finds: a face only cubemap eyes had seen before it moves none
		if ( !p.playerOnly )
		{
			s_Counters[iThread].sweptFaces++;
			s_Counters[iThread].sweptVisible++;
			s_Counters[iThread].confirmHits++;
		}
		if ( lot == 0 )
			FaceDecide( p, WHY_RAY );
		else
			FaceSeenByAny( p, WHY_RAY );	// visible; the blocks that follow look for a player eye alone
		return;
	}
}

static void RunSweep()
{
	s_Pending.clear();
	for ( size_t i = 0; i < s_Batch.size(); i++ )
	{
		if ( !s_Batch[i].done && s_Batch[i].swept )
			s_Pending.push_back( &s_Batch[i] );
	}
	if ( s_Pending.empty() )
		return;
	// BSPWALK_SWEEP_BLOCK=<samples>: a test hook, read once per run, that makes the blocks smaller, so
	// that a fixture's sweep takes several (the tiers must not depend on the blocks:
	// run_bspwalk_cache_tests.py). A block is never less than one tile.
	size_t blockEyes = SWEEP_BLOCK_EYES;
	if ( const char *env = getenv( "BSPWALK_SWEEP_BLOCK" ) )
	{
		if ( atoll( env ) > 0 )
			blockEyes = (size_t)atoll( env );
	}
	// the sweep kernel is the arc kernel's segments paired on the device: not with -visgpusim, which
	// simulates the arc kernel's segments. With -vischeck it takes the confirmation past its first part,
	// which -vischeck does not compare (#196); SweepChunk sends the first part through ConfirmPairs.
	const bool kernel = s_bVisGpu && !s_bVisSim && !s_bVisGpuOff.load();
	std::vector<int> tiles;
	std::vector<double> host;
	std::vector<int> order;
	for ( size_t q = 0; q < s_Pending.size(); q++ )
	{
		PassFace &p = *s_Pending[q];
		const CandJob &j = p.job;
		p.byTile.clear();
		p.cursor = 0;
		p.slot = -1;
		for ( size_t k = 0; k < j.runs.size(); k++ )
		{
			if ( j.runs[k].pass > 0 )
				p.byTile.push_back( (int)k );
		}
		std::sort( p.byTile.begin(), p.byTile.end(), [&j]( int a, int b ) {
			const int ta = s_BucketRuns[j.runs[a].run].tile, tb = s_BucketRuns[j.runs[b].run].tile;
			return ta != tb ? ta < tb : a < b;
		} );
		for ( size_t k = 0; k < p.byTile.size(); k++ )
			tiles.push_back( s_BucketRuns[j.runs[p.byTile[k]].run].tile );
		if ( kernel )
		{
			// the confirmation samples of a direct sweep are every sample of the face (ConfirmSamples),
			// uploaded in the confirmation order (#196), no tile order: the kernel's ray r of a launch with
			// ray base r0 is place r0 + r of it, as SweepPairs reads its listed pairs (SweepPlaceSample)
			size_t first = 0;
			BwVis_ConfirmOrder( p.samples.size(), order, first );
			BwVis_SweepSlotSamples( p.samples, order, std::vector< std::pair<long long, int> >(), host );
			std::lock_guard<std::mutex> lock( s_GpuMutex );
			if ( BwOptix_SweepSamples( (int)q, host.data(), (unsigned int)p.samples.size() ) )
				p.slot = (int)q;
		}
		if ( Traced( p.fi ) )
			TraceF( p.fi, "  face pass: candidate sweep: %lld candidates, block by block in tile order (%s)\n", j.n,
					p.slot >= 0 ? "the sweep kernel" : "ConfirmPairs" );
	}
	std::vector<double>().swap( host );
	std::sort( tiles.begin(), tiles.end() );
	tiles.erase( std::unique( tiles.begin(), tiles.end() ), tiles.end() );
	s_BlockIndex = 0;
	{
		// the blocks the loop below makes, for the phase's name and the watchdog
		int blocks = 0;
		for ( size_t a = 0; a < tiles.size(); blocks++ )
		{
			size_t b = a, eyes = 0;
			while ( b < tiles.size() && ( b == a || eyes + (size_t)s_pStore->TileCount( tiles[b] ) <= blockEyes ) )
				eyes += (size_t)s_pStore->TileCount( tiles[b++] );
			a = b;
		}
		s_NoteBlocks.store( blocks );
	}
	s_NoteBlock.store( 0 );
	s_NoteOpen.store( (int)s_Pending.size() );
	VisPhase phase( SweepNote, "%s batch %d: candidate sweep (%d faces, %d eye tiles in %d blocks, %s)", FacePassName(), s_Batches,
					(int)s_Pending.size(), (int)tiles.size(), s_NoteBlocks.load(), kernel ? "the sweep kernel" : "ConfirmPairs" );
	BatchedQuiet( true );	// a bar per block says nothing; the watchdog says which block it is on
	for ( size_t a = 0; a < tiles.size(); )
	{
		int nOpen = 0;
		for ( size_t q = 0; q < s_Pending.size(); q++ )
			nOpen += !s_Pending[q]->done;
		s_NoteOpen.store( nOpen );
		s_NoteBlock.store( s_BlockIndex );
		if ( !nOpen )
			break;
		size_t b = a, eyes = 0;
		while ( b < tiles.size() && ( b == a || eyes + (size_t)s_pStore->TileCount( tiles[b] ) <= blockEyes ) )
			eyes += (size_t)s_pStore->TileCount( tiles[b++] );
		s_BlockTiles.assign( tiles.begin() + a, tiles.begin() + b );
		s_BlockOfs.assign( 1, 0 );
		s_BlockCube = false;
		for ( size_t k = 0; k < s_BlockTiles.size(); k++ )
		{
			const EyeTileData &d = s_pStore->Pin( s_BlockTiles[k] );
			s_BlockOfs.push_back( s_BlockOfs.back() + (size_t)d.Count() );
			s_BlockCube = s_BlockCube ||
						  std::find( d.source.begin(), d.source.end(), (unsigned char)EYESRC_CUBEMAP ) != d.source.end();
		}
		s_BlockGpu = false;
		bool anySlot = false;
		for ( size_t q = 0; q < s_Pending.size() && !anySlot; q++ )
			anySlot = !s_Pending[q]->done && s_Pending[q]->slot >= 0;
		if ( anySlot && !s_bVisGpuOff.load() )
		{
			std::lock_guard<std::mutex> lock( s_GpuMutex );
			s_BlockGpu = BwOptix_SweepEyes( s_BlockOfs.back(), BlockEyeFill, NULL );
		}
		if ( anySlot && !s_BlockGpu && !s_SweepWarned )
		{
			s_SweepWarned = true;
			Warning( "bspwalk: the GPU cannot hold a candidate sweep block (%.0f eye samples); it traces through the arc kernel "
					 "instead (slower)\n", (double)s_BlockOfs.back() );
		}
		RunThreadsBatched( (int)s_Pending.size(), SweepBlockOne );
		for ( size_t k = 0; k < s_BlockTiles.size(); k++ )
			s_pStore->Unpin( s_BlockTiles[k] );
		TrimEyeScratch();	// as RunCount (the block's tiles were made on this thread)
		a = b;
		s_BlockIndex++;
	}
	BatchedQuiet( false );
	{
		int nOpen = 0;
		for ( size_t q = 0; q < s_Pending.size(); q++ )
			nOpen += !s_Pending[q]->done;
		phase.End( "%d blocks run, %d faces seen, %d still hidden", s_BlockIndex, (int)s_Pending.size() - nOpen, nOpen );
	}
	if ( kernel )
	{
		std::lock_guard<std::mutex> lock( s_GpuMutex );
		BwOptix_SweepFree();
	}
	for ( size_t q = 0; q < s_Pending.size(); q++ )
	{
		PassFace &p = *s_Pending[q];
		if ( !p.done && Traced( p.fi ) )
			TraceF( p.fi, "  face pass: the candidate sweep found no clear pair (%d blocks)\n", s_BlockIndex );
		std::vector<int>().swap( p.byTile );
	}
	s_Pending.clear();
	std::vector<int>().swap( s_BlockTiles );
	std::vector<size_t>().swap( s_BlockOfs );
}

//-----------------------------------------------------------------------------
// F: the mirror loop and the viewpoints in solid, for each face still hidden. Before it, the eyes
// of the mirrors those faces lie in front of (and may trace through) that are not gathered yet, as
// gather jobs (s_MirrorEyes, s_MirrorIds: the candidates, or past the cap the picks, in front of
// the mirror). Every mirror the batch needs is gathered in this one call and held through the
// batch's mirror loop, so the batch holds the eyes of all of them together (at most the cap's
// 65,536 a mirror, about 2 MB with their ids); no constant bounds that sum (#140). After the loop
// the eyes are kept for later batches while they total at most MIRROR_EYE_BYTES, else all dropped
// and gathered again when asked for.
//-----------------------------------------------------------------------------
static const double MIRROR_EYE_BYTES = 512.0 * 1024 * 1024;
static std::vector<unsigned char> s_MirrorGathered;	// per s_Reflective: s_MirrorEyes holds its eyes
static std::vector<int> s_GatherMirrors;

// The mirror's candidates: those in front of it, except a displacement's, which are every eye that
// may see it (culled below by the plane it shows), as the status counted them.
static void MirrorEyesMake( int k, CandJob &j )
{
	const int r = s_GatherMirrors[k];
	const VisFace &R = s_MirrorFace[r];
	j.fi = s_Reflective[r];
	j.trace = -1;
	j.plane.n = R.n;
	j.plane.d = R.d;
	j.cull = !R.disp;
	j.gather = true;
	JobSetup( j );
}

static void MirrorEyesDone( int k, CandJob &j )
{
	const int r = s_GatherMirrors[k];
	const VisFace &R = s_MirrorFace[r];
	if ( j.thinned != ( s_MirrorCapped[r] != 0 ) )
		Error( "bspwalk: mirror %d's eyes are %s, its status says %s\n", r, j.thinned ? "thinned" : "all", s_MirrorCapped[r] ? "capped" : "not" );
	std::vector<dvec3> &me = s_MirrorEyes[r];
	std::vector<long long> &mid = s_MirrorIds[r];
	std::vector<long long> &mc = s_MirrorCube[r];
	me.clear();
	mid.clear();
	mc.clear();
	for ( size_t q = 0; q < j.ids.size(); q++ )
	{
		const dvec3 p( j.xyz[q * 3], j.xyz[q * 3 + 1], j.xyz[q * 3 + 2] );
		if ( DDot( R.n, p ) > R.d + 1e-6 )
		{
			me.push_back( p );
			mid.push_back( j.ids[q] );
			if ( q < j.cube.size() && j.cube[q] )
				mc.push_back( j.ids[q] );
		}
	}
	std::sort( mc.begin(), mc.end() );
	s_MirrorGathered[r] = 1;
	std::vector<long long>().swap( j.ids );
	std::vector<float>().swap( j.xyz );
	std::vector<unsigned char>().swap( j.cube );
}

static void GatherMirrorEyes()
{
	const int nR = (int)s_Reflective.size();
	std::vector<unsigned char> need( nR, 0 );
	for ( size_t i = 0; i < s_Batch.size(); i++ )
	{
		const PassFace &p = s_Batch[i];
		if ( p.done )
			continue;
		for ( int r = 0; r < nR; r++ )
		{
			if ( need[r] || s_MirrorGathered[r] || s_Reflective[r] == p.fi || !InFrontOfMirror( s_Faces[p.fi], s_MirrorFace[r] ) )
				continue;
			if ( !s_MirrorStatus[r] )
				Error( "bspwalk: mirror %d's status read before MirrorStatusPass set it\n", r );
			// a bare mirror's faces were decided in A (InFrontOfBareMirror)
			need[r] = s_MirrorBare[r] != MIRROR_BARE && !MirrorRuledOut( p.fi, r );
		}
	}
	s_GatherMirrors.clear();
	for ( int r = 0; r < nR; r++ )
	{
		if ( need[r] )
			s_GatherMirrors.push_back( r );
	}
	RunJobsChunked( (int)s_GatherMirrors.size(), true, MirrorEyesMake, MirrorEyesDone );
	s_GatherMirrors.clear();
}

// F, one face still hidden: through each reflective face that stays visible, then the viewpoints in
// solid.
static void FaceMirrorOne( int iThread, int item )
{
	PassFace &p = s_Batch[item];
	if ( p.done )
		return;
	const int fi = p.fi;
	FaceThread &t = s_FaceThreads[iThread];
	FaceSamples hold( t, p );
	LiveFace live( iThread, fi, p.job.n );
	t.mirrorItem = item;
	t.trace = Traced( fi ) ? fi : -1;
	t.phase = "";
	t.twoSided = s_Faces[fi].twoSided || s_Faces[fi].disp;
	bool swept = p.swept;
	const VisFace &f = s_Faces[fi];
	bool tiled = false;
	for ( size_t r = 0; r < s_Reflective.size(); r++ )
	{
		if ( s_Reflective[r] == fi )
			continue;
		const VisFace &R = s_MirrorFace[r];
		// some part of the face must lie in front of the mirror
		if ( !InFrontOfMirror( f, R ) )
			continue;
		if ( s_MirrorBare[r] != MIRROR_BARE && MirrorRuledOut( fi, (int)r ) )
		{
			s_Counters[iThread].mirrorRuledOut++;
			if ( t.trace >= 0 )
				TraceF( fi, "  mirror pass: mirror face %d skipped: neither its PVS nor that of an eye that may see it holds this face\n", s_Reflective[r] );
			continue;
		}
		if ( s_MirrorBare[r] != MIRROR_BARE && !s_MirrorGathered[r] )
			Error( "bspwalk: mirror %d's eyes read before they were gathered\n", (int)r );
		// no gathered eye and nothing else to try: skip the mirror. A capped mirror goes on with an
		// empty list: its gathered eyes are only the thinned picks, which can all lie behind the plane
		// it shows (a displacement mirror) while other candidates are in front, so the sweep below
		// (SweepThroughMirror, every candidate) still applies
		if ( s_MirrorEyes[r].empty() && !s_MirrorBare[r] && !s_MirrorCapped[r] )
			continue;
		if ( s_MirrorBare[r] == MIRROR_BARE )
		{
			// a bare eye cluster may see the mirror: no ray test is possible
			if ( t.trace >= 0 )
				TraceF( fi, "  mirror pass: no_eye: it lies in front of mirror face %d, which no ray test can speak for\n",
						s_Reflective[r] );
			if ( !p.playerOnly )
				s_Counters[iThread].sweptFaces += swept;
			FaceDecide( p, WHY_NOEYE );
			return;
		}
		if ( !tiled )
		{
			FaceTiles( t );
			tiled = true;
		}
		t.pts.clear();
		t.via.clear();
		t.ids.clear();
		bool cull = !f.twoSided && !f.disp;
		const std::vector<dvec3> &me = s_MirrorEyes[r];
		const std::vector<long long> &mid = s_MirrorIds[r];
		for ( size_t k = 0; k < me.size(); k++ )
		{
			dvec3 m = MirrorPoint( me[k], R.n, R.d );
			if ( cull && DDot( f.n, m ) <= f.d + 1e-6 )
				continue;
			t.pts.push_back( m );
			t.via.push_back( me[k] );
			t.ids.push_back( mid[k] );
		}
		// #149: a face only cubemap eyes have seen searches this mirror's eyes less its env_cubemap ones
		t.cubeIds = s_MirrorCube[r];
		t.playerPass = p.playerOnly;
		const double tPath = Plat_FloatTime();
		const bool seenHere = !t.pts.empty() && TraceTiles( iThread, t, (int)r, fi, !s_MirrorCapped[r] );
		LiveAdd( Live( iThread ).mirrorPaths, 1 );
		LiveAddSeconds( Live( iThread ).mirrorNs, Plat_FloatTime() - tPath );
		t.playerPass = false;
		if ( seenHere && p.playerOnly )
		{
			if ( t.trace >= 0 )
				TraceF( fi, "  mirror pass: through mirror face %d, the search for a player eye found a clear pair (player)\n",
						s_Reflective[r] );
			FaceDecide( p, WHY_MIRROR );
			return;
		}
		if ( seenHere )
		{
			if ( t.trace >= 0 && VisGpuQueue() )
			{
				// as the face pass: the GPU names no pair (#85), so replay them on the CPU for the log
				TraceF( fi, "  mirror pass: mirror face %d's pairs replayed on the CPU for this log (the verdict is the GPU's):\n",
						s_Reflective[r] );
				t.cpuReplay = true;
				const bool cpu = TraceTiles( iThread, t, (int)r, fi, !s_MirrorCapped[r] );
				t.cpuReplay = false;
				t.arcs.clear();
				t.segs.clear();
				if ( !cpu )
					TraceF( fi, "  mirror pass: the CPU replay found no clear pair (the GPU's margins let one through)\n" );
			}
			s_Counters[iThread].sweptFaces += swept;
			// #149: with an env_cubemap eye among this mirror's the clear pair may be its: search the
			// mirror again without them, then the mirrors after it (those before it saw nothing with
			// every eye, so none can with fewer). A capped mirror's binned set is a thinning: a player's.
			if ( !s_MirrorCube[r].empty() && !s_MirrorCapped[r] )
			{
				FaceSeenByAny( p, WHY_MIRROR );
				t.playerPass = true;
				const bool player = TraceTiles( iThread, t, (int)r, fi, true );
				t.playerPass = false;
				if ( t.trace >= 0 )
					TraceF( fi, "  mirror pass: mirror face %d's eyes hold %d env_cubemap eye(s); the search for a player eye "
								"through it found %s\n", s_Reflective[r], (int)s_MirrorCube[r].size(), player ? "a clear pair (player)" : "none" );
				if ( player )
				{
					FaceDecide( p, WHY_MIRROR );
					return;
				}
				continue;
			}
			// #177: a capped mirror's binned set was the thinned picks, so the clear pair may be a
			// cubemap eye's among them (s_MirrorCube holds those picks' cubemap ids only)
			if ( s_MirrorCapped[r] )
			{
				s_Counters[iThread].claimedMirrorPicks++;
				s_Counters[iThread].claimedMirrorPicksCube += !s_MirrorCube[r].empty();
			}
			FaceDecide( p, WHY_MIRROR );
			return;
		}
		if ( !s_MirrorCapped[r] )
			continue;
		// #149: a face only env_cubemap eyes have seen sweeps every candidate of the capped mirror less
		// the cubemap eyes
		if ( p.playerOnly )
		{
			t.playerPass = true;
			const bool player = SweepThroughMirror( iThread, t, (int)r, fi );
			t.playerPass = false;
			if ( t.trace >= 0 )
				TraceF( fi, "  mirror pass: mirror face %d's candidates passed the cap: %s\n", s_Reflective[r],
						player ? "the sweep for a player eye found a clear pair (player)" : "the sweep for a player eye found none" );
			if ( player )
			{
				FaceDecide( p, WHY_MIRROR );
				return;
			}
			continue;
		}
		// the mirror's own candidates passed the cap: s_MirrorEyes[r] is its thinned set
		swept = true;
		if ( t.trace >= 0 )
			TraceF( fi, "  mirror pass: mirror face %d's candidates passed the cap: every one goes to the sweep through it\n",
					s_Reflective[r] );
		if ( SweepThroughMirror( iThread, t, (int)r, fi ) )
		{
			s_Counters[iThread].sweptFaces++;
			s_Counters[iThread].sweptVisible++;
			s_Counters[iThread].confirmHits++;
			// #177: the clear pair came from the mirror's whole candidate list, so the eye behind it is
			// not named; s_MirrorCube says whether a cubemap eye was among them (for a capped mirror,
			// among its thinned picks only)
			s_Counters[iThread].claimedMirrorSweep++;
			s_Counters[iThread].claimedMirrorSweepCube += !s_MirrorCube[r].empty();
			FaceDecide( p, WHY_MIRROR );
			return;
		}
	}
	if ( !p.playerOnly )
		s_Counters[iThread].sweptFaces += swept;
	// Every ray from the eye clusters failed. A viewpoint in a solid leaf that sees
	// the face, directly or through a mirror it shows in, still keeps it visible
	// (SolidSeesFace). Tested last so that solid_view marks only the faces this rule
	// keeps; tier A applied the direct test to the faces the PVS hid. Its samples do not
	// depend on the eye spacing, and a face at a refinement level already failed it at level
	// 0 (through the same mirrors: a mirror bare at level 0 left no face in front of it
	// hidden), so a level skips it (#39 stage C). The player viewpoints come first (#177
	// item 2: every source but an env_cubemap's, whose view is a reflection's capture, #149):
	// a find is a player's, as this rule always said. Only without one, and only while no
	// cubemap eye has seen the face yet (!p.playerOnly: one that has searches a player eye,
	// and another cubemap's find would tell it nothing new), the env_cubemap ones: a find
	// keeps the face visible without the player mark (FaceSeenByAny), so it ends cubemap_only
	// unless a finer level finds a player eye for it. A "cannot tell" verdict counts as a find
	// in both lots (the safe side). The two lots of a path (the direct view, each mirror) count
	// their pairs on one budget, as the solid eyes of a path always did: counted apart, a path
	// that passed the budget only over both lots would answer "not seen" twice and leave hidden
	// a face the single walk kept.
	if ( s_SolidEyes.empty() || s_RefineLevel > 0 )
		return;
	long long pairsDirect = 0;
	std::vector<long long> pairsMirror;		// one per mirror the player lot asked, in its order
	bool seen = SolidSeesFace( f, t.samples, -1, SOLID_EYES_PLAYER, &pairsDirect );
	for ( size_t r = 0; r < s_Reflective.size() && !seen; r++ )
	{
		if ( s_Reflective[r] == fi || !InFrontOfMirror( f, s_MirrorFace[r] ) )
			continue;
		if ( s_MirrorBare[r] == MIRROR_SOLID )
		{
			pairsMirror.push_back( 0 );
			seen = SolidSeesFace( f, t.samples, (int)r, SOLID_EYES_PLAYER, &pairsMirror.back() );
		}
	}
	if ( seen )
	{
		// #177: a player's viewpoint in solid saw it (or the verdict could not tell, which says
		// nothing about the eye: the safe side either way)
		s_Counters[iThread].claimedSolidView++;
		FaceDecide( p, WHY_SOLIDVIEW );
		if ( t.trace >= 0 )
			TraceF( fi, "  face pass: no ray from an eye cluster; a viewpoint in solid whose view is a player's sees it\n" );
		return;
	}
	bool cube = false;
	if ( !p.playerOnly )
	{
		cube = SolidSeesFace( f, t.samples, -1, SOLID_EYES_CUBEMAP, &pairsDirect );
		// the same mirrors in the same order as the player lot, which walked them all
		size_t k = 0;
		for ( size_t r = 0; r < s_Reflective.size() && !cube; r++ )
		{
			if ( s_Reflective[r] == fi || !InFrontOfMirror( f, s_MirrorFace[r] ) )
				continue;
			if ( s_MirrorBare[r] == MIRROR_SOLID )
			{
				long long *pPairs = k < pairsMirror.size() ? &pairsMirror[k] : NULL;
				k++;
				cube = SolidSeesFace( f, t.samples, (int)r, SOLID_EYES_CUBEMAP, pPairs );
			}
		}
		if ( cube )
		{
			// #177 item 2: only env_cubemap viewpoints in solid were found to see it (a "cannot
			// tell" counts here too): visible and not a player's, so the face ends cubemap_only
			// unless a finer level finds a player eye for it
			s_Counters[iThread].claimedSolidViewCube++;
			FaceSeenByAny( p, WHY_SOLIDVIEW );
		}
	}
	if ( t.trace >= 0 )
		TraceF( fi, "  face pass: no ray from an eye cluster; %s\n", cube ? "only env_cubemap viewpoints in solid see it"
				: p.playerOnly ? "no viewpoint in solid whose view is a player's sees it"
				: "no viewpoint in solid sees it" );
}

//-----------------------------------------------------------------------------
// The mirror count pass (#140). A sweep through a capped mirror (SweepThroughWindow) needs, for the
// ranks of the eyes it pairs, the kept count of every run it passes over that its box leaves undecided:
// the mirror's count of eyes in front of it (MirrorFrontCounts, one per mirror plane pair) or, where
// the images straddle the face's plane, a count per face (MirrorRunKind EACH). Both are values of the
// run's eyes and the planes alone, so one count serves every sweep of that face (or that plane pair)
// through any mirror of the pair: fightspace3's 900 water faces lie in a few planes. The face-major
// mirror loop counted them sweep by sweep, reading each run's tile when it came to it; past the cache
// budget (fightspace3 at level 1) every face and mirror made the evicted tiles again, and the mirror's
// count filled under its lock on one thread. This pass counts them before the loop, tile by tile: each
// tile pinned once, every (plane pair, run) and (face, plane pair, run) in it counted, in parallel. The
// sweeps then read the counts (MirrorKnownKept, MirrorFrontCountsOf finds its runs counted) and pin a
// tile only to pair its eyes. The counts are the ones the sweep would make itself, so every rank, pair
// and verdict is the same, and a run the pass did not count is counted by the sweep as before.
// The face counts are held for a group of the batch's faces at a time, MIRROR_COUNT_BYTES at most
// (one face's may pass it): the pass and the mirror loop run group by group.
//-----------------------------------------------------------------------------
static const double MIRROR_COUNT_BYTES = 256.0 * 1024 * 1024;

struct MirrorKeySet		// one mirror plane pair of the batch's capped mirrors
{
	MirrorFrontCounts *mc;
	int mirror;					// a mirror of the pair: its planes are the pair's
	std::vector<int> mirrors;	// the capped mirrors of the pair a sweep can go through
	std::vector<int> runs;		// the union of their candidate runs, ascending
	std::vector<signed char> side;	// ... each one's bucket's BucketSide (1 or 2)
};
struct MirrorCountEntry	// one count the pass makes
{
	int ri;			// the run
	int item;		// the batch item whose face count it is, -1 for the plane pair's count
	int at;			// ... its place in that item's lists
	short key;		// the plane pair (s_MirrorKeys)
	signed char side;
};
struct MirrorKnownSlot	// one face's known counts for one plane pair
{
	int key;		// MirrorFrontCounts::index
	size_t first, n;
};
static std::vector<MirrorKeySet> s_MirrorKeys;
static std::vector< std::vector<int> > s_ItemKeys;				// per batch item: its plane pairs (s_MirrorKeys), ascending
static std::vector< std::vector<MirrorKnownSlot> > s_KnownSlots;	// per batch item: its slots (one per plane pair with counts)
static std::vector< std::vector<int> > s_KnownRun, s_KnownCount;	// per batch item: its slots' runs and counts
static std::vector<long long> s_ItemCounts;						// per batch item: its face counts (the grouping)
static std::vector<int> s_MirrorGroup;							// the batch items of the group being run
static std::vector<int> s_McOfs, s_McTiles;						// the pass's entries by tile (CSR), the tiles with one
static std::vector<MirrorCountEntry> s_McEntries;

static bool MirrorKnownFor( int item, int key, MirrorKnownKept &out )
{
	if ( item < 0 || item >= (int)s_KnownSlots.size() )
		return false;
	const std::vector<MirrorKnownSlot> &slots = s_KnownSlots[item];
	for ( size_t k = 0; k < slots.size(); k++ )
	{
		if ( slots[k].key != key )
			continue;
		out.run = s_KnownRun[item].data() + slots[k].first;
		out.count = s_KnownCount[item].data() + slots[k].first;
		out.n = slots[k].n;
		return true;
	}
	return false;
}

// May face p's mirror loop sweep through capped mirror r (SweepThroughMirror's face-mirror branch)?
static inline bool MirrorSweepable( int r )
{
	return s_MirrorCapped[r] && s_MirrorBare[r] != MIRROR_BARE && !s_MirrorFace[r].disp;
}

// Per open batch item, by s_McStep: MC_KEYS, the plane pairs of the capped mirrors it lies in front of
// (s_ItemKeys); MC_COUNT (after MirrorKeyRuns), how many face counts it needs (s_ItemCounts: its keys'
// runs whose box is MirrorRunKind EACH for it; none for a face that does not cull); MC_LIST, its slots
// and runs, with their counts -1 until the pass reads the tiles.
enum { MC_KEYS, MC_COUNT, MC_LIST };
static int s_McStep;
static void MirrorItemOne( int, int item )
{
	const PassFace &p = s_Batch[item];
	std::vector<int> &keys = s_ItemKeys[item];
	if ( p.done )
		return;
	const bool list = s_McStep == MC_LIST;
	if ( s_McStep == MC_KEYS )
	{
		keys.clear();
		const VisFace &f = s_Faces[p.fi];
		for ( size_t k = 0; k < s_MirrorKeys.size(); k++ )
		{
			const MirrorKeySet &ks = s_MirrorKeys[k];
			for ( size_t i = 0; i < ks.mirrors.size(); i++ )
			{
				const int r = ks.mirrors[i];
				if ( s_Reflective[r] != p.fi && InFrontOfMirror( f, s_MirrorFace[r] ) && !MirrorRuledOut( p.fi, r ) )
				{
					keys.push_back( (int)k );
					break;
				}
			}
		}
		return;
	}
	const VisFace &f = s_Faces[p.fi];
	const bool cull = !f.twoSided && !f.disp;
	long long n = 0;
	for ( size_t q = 0; q < keys.size() && cull; q++ )
	{
		const MirrorKeySet &ks = s_MirrorKeys[keys[q]];
		const VisFace &fm = s_Faces[s_Reflective[ks.mirror]];
		const VisFace &R = s_MirrorFace[ks.mirror];
		MirrorKnownSlot slot = { ks.mc->index, list ? s_KnownRun[item].size() : 0, 0 };
		for ( size_t i = 0; i < ks.runs.size(); i++ )
		{
			const EyeRun &run = s_BucketRuns[ks.runs[i]];
			if ( s_pStore->TileCount( run.tile ) <= 0 )
				continue;
			double fb[6];
			if ( MirrorRunKind( ks.side[i], fm, R, f, cull, s_pStore->TileBox( run.tile ), fb ) != MIRROR_RUN_EACH )
				continue;
			n++;
			if ( list )
			{
				s_KnownRun[item].push_back( ks.runs[i] );
				slot.n++;
			}
		}
		if ( list && slot.n )
			s_KnownSlots[item].push_back( slot );
	}
	if ( list )
		s_KnownCount[item].assign( s_KnownRun[item].size(), -1 );
	else
		s_ItemCounts[item] = n;
}

// One tile of the pass: every count of an entry in it, the tile pinned once.
static void MirrorCountTileOne( int, int k )
{
	const int tile = s_McTiles[k];
	const EyeTileData &d = s_pStore->Pin( tile );
	for ( int e = s_McOfs[tile]; e < s_McOfs[(size_t)tile + 1]; e++ )
	{
		const MirrorCountEntry &en = s_McEntries[e];
		const MirrorKeySet &ks = s_MirrorKeys[en.key];
		const VisFace &fm = s_Faces[s_Reflective[ks.mirror]];
		const VisFace &R = s_MirrorFace[ks.mirror];
		const EyeRun &run = s_BucketRuns[en.ri];
		const float *eyes = &d.xyz[(size_t)run.start * 3];
		if ( en.item < 0 )
			ks.mc->n[en.ri] = MirrorEyesFrontIn( en.side, eyes, d.superBox.data(), d.chunkBox.data(), run.start, run.count, fm, R );
		else
		{
			const VisFace &f = s_Faces[s_Batch[en.item].fi];
			s_KnownCount[en.item][en.at] = (int)MirrorEyesKeptIn( en.side, eyes, d.superBox.data(), d.chunkBox.data(), run.start,
																 run.count, fm, R, f, !f.twoSided && !f.disp );
		}
	}
	s_pStore->Unpin( tile );
}

static void FaceMirrorOne( int iThread, int item );
static void FaceMirrorGroupOne( int iThread, int k )
{
	FaceMirrorOne( iThread, s_MirrorGroup[k] );
}

// The plane pairs of the capped mirrors a batch face may sweep through, each with the union of its
// mirrors' candidate runs (CountCandidates' list, the PVS test of the mirror's own face).
static void MirrorKeysBuild()
{
	s_MirrorKeys.clear();
	std::vector<int> local;		// per MirrorFrontCounts::index: its place in s_MirrorKeys, or -1
	for ( size_t r = 0; r < s_Reflective.size(); r++ )
	{
		if ( !MirrorSweepable( (int)r ) )
			continue;
		MirrorFrontCounts &mc = MirrorFrontCountsFor( s_Faces[s_Reflective[r]], s_MirrorFace[r] );
		if ( mc.index >= (int)local.size() )
			local.resize( (size_t)mc.index + 1, -1 );
		if ( local[mc.index] < 0 )
		{
			local[mc.index] = (int)s_MirrorKeys.size();
			s_MirrorKeys.push_back( MirrorKeySet() );
			s_MirrorKeys.back().mc = &mc;
			s_MirrorKeys.back().mirror = (int)r;
		}
		s_MirrorKeys[local[mc.index]].mirrors.push_back( (int)r );
	}
	if ( s_MirrorKeys.size() > 32767 )
		s_MirrorKeys.clear();	// MirrorCountEntry::key holds no more: the sweeps count for themselves
}

// The runs of each plane pair's mirrors, for the pairs some item uses.
static void MirrorKeyRuns()
{
	std::vector<unsigned char> used( s_MirrorKeys.size(), 0 );
	for ( size_t i = 0; i < s_ItemKeys.size(); i++ )
	{
		for ( size_t q = 0; q < s_ItemKeys[i].size(); q++ )
			used[s_ItemKeys[i][q]] = 1;
	}
	std::vector<signed char> mark;
	CandSet cs;
	for ( size_t k = 0; k < s_MirrorKeys.size(); k++ )
	{
		MirrorKeySet &ks = s_MirrorKeys[k];
		if ( !used[k] )
			continue;
		mark.assign( s_BucketRuns.size(), 0 );
		for ( size_t i = 0; i < ks.mirrors.size(); i++ )
		{
			CountCandidates( s_Reflective[ks.mirrors[i]], true, cs, false );
			for ( size_t q = 0; q < cs.buckets.size(); q++ )
			{
				for ( int r = 0; r < BucketRunCount( cs.buckets[q].c ); r++ )
					mark[(size_t)s_BucketOfs[cs.buckets[q].c] + r] = (signed char)cs.buckets[q].side;
			}
		}
		for ( size_t ri = 0; ri < mark.size(); ri++ )
		{
			if ( mark[ri] )
			{
				ks.runs.push_back( (int)ri );
				ks.side.push_back( mark[ri] );
			}
		}
	}
}

static void MirrorCountFree()
{
	std::vector<int>().swap( s_McOfs );
	std::vector<int>().swap( s_McTiles );
	std::vector<MirrorCountEntry>().swap( s_McEntries );
	for ( size_t i = 0; i < s_KnownSlots.size(); i++ )
	{
		std::vector<MirrorKnownSlot>().swap( s_KnownSlots[i] );
		std::vector<int>().swap( s_KnownRun[i] );
		std::vector<int>().swap( s_KnownCount[i] );
	}
}

// The pass for the items of s_MirrorGroup: their face counts and the plane pairs' counts not made yet.
static void MirrorCountPass( const char *pass, int group, int groups )
{
	long long faceCounts = 0;
	std::vector<unsigned char> used( s_MirrorKeys.size(), 0 );
	for ( size_t i = 0; i < s_MirrorGroup.size(); i++ )
	{
		faceCounts += s_ItemCounts[s_MirrorGroup[i]];
		for ( size_t q = 0; q < s_ItemKeys[s_MirrorGroup[i]].size(); q++ )
			used[s_ItemKeys[s_MirrorGroup[i]][q]] = 1;
	}
	int nKeys = 0;
	for ( size_t k = 0; k < used.size(); k++ )
		nKeys += used[k];
	if ( !nKeys )
		return;
	VisPhase ph( NULL, "%s batch %d: mirror counts (group %d of %d: %d faces, %d mirror plane pairs, %lld face counts)", pass, s_Batches,
				 group + 1, groups, (int)s_MirrorGroup.size(), nKeys, faceCounts );
	// the items' slots and runs (their counts -1 until the tiles are read)
	s_McStep = MC_LIST;
	RunThreadsBatched( (int)s_MirrorGroup.size(), []( int iThread, int k ) { MirrorItemOne( iThread, s_MirrorGroup[k] ); } );
	s_McEntries.clear();
	long long planeCounts = 0;
	for ( size_t k = 0; k < s_MirrorKeys.size(); k++ )
	{
		if ( !used[k] )
			continue;
		MirrorKeySet &ks = s_MirrorKeys[k];
		MirrorFrontCounts &mc = *ks.mc;
		const VisFace &fm = s_Faces[s_Reflective[ks.mirror]];
		const VisFace &R = s_MirrorFace[ks.mirror];
		std::lock_guard<std::mutex> lock( mc.lock );
		MirrorFrontCountsFresh( mc, s_pStore->Id(), s_BucketRuns.data(), s_BucketRuns.size() );
		for ( size_t i = 0; i < ks.runs.size(); i++ )
		{
			const int ri = ks.runs[i];
			const EyeRun &run = s_BucketRuns[ri];
			if ( mc.n[ri] >= 0 || s_pStore->TileCount( run.tile ) <= 0 ||
				 !MirrorFrontCounted( ks.side[i], fm, R, s_pStore->TileBox( run.tile ) ) )
				continue;
			MirrorCountEntry en = { ri, -1, 0, (short)k, ks.side[i] };
			s_McEntries.push_back( en );
			planeCounts++;
		}
	}
	for ( size_t i = 0; i < s_MirrorGroup.size(); i++ )
	{
		const int item = s_MirrorGroup[i];
		const std::vector<MirrorKnownSlot> &slots = s_KnownSlots[item];
		for ( size_t q = 0; q < slots.size(); q++ )
		{
			// the slot's pair in s_MirrorKeys and each run's side there
			int k = -1;
			for ( size_t j = 0; j < s_ItemKeys[item].size() && k < 0; j++ )
			{
				if ( s_MirrorKeys[s_ItemKeys[item][j]].mc->index == slots[q].key )
					k = s_ItemKeys[item][j];
			}
			const MirrorKeySet &ks = s_MirrorKeys[k];
			size_t at = 0;
			for ( size_t e = slots[q].first; e < slots[q].first + slots[q].n; e++ )
			{
				const int ri = s_KnownRun[item][e];
				while ( ks.runs[at] != ri )
					at++;
				MirrorCountEntry en = { ri, item, (int)e, (short)k, ks.side[at] };
				s_McEntries.push_back( en );
			}
		}
	}
	// by tile
	const int nT = s_pStore->NumTiles();
	s_McOfs.assign( (size_t)nT + 1, 0 );
	for ( size_t e = 0; e < s_McEntries.size(); e++ )
		s_McOfs[(size_t)s_BucketRuns[s_McEntries[e].ri].tile + 1]++;
	for ( int t = 0; t < nT; t++ )
		s_McOfs[(size_t)t + 1] += s_McOfs[t];
	{
		std::vector<MirrorCountEntry> sorted( s_McEntries.size() );
		std::vector<int> cur( s_McOfs.begin(), s_McOfs.end() - 1 );
		for ( size_t e = 0; e < s_McEntries.size(); e++ )
			sorted[cur[s_BucketRuns[s_McEntries[e].ri].tile]++] = s_McEntries[e];
		s_McEntries.swap( sorted );
	}
	s_McTiles.clear();
	for ( int t = 0; t < nT; t++ )
	{
		if ( s_McOfs[(size_t)t + 1] > s_McOfs[t] )
			s_McTiles.push_back( t );
	}
	RunThreadsBatched( (int)s_McTiles.size(), MirrorCountTileOne );
	TrimEyeScratch();
	ph.End( "%lld plane pair counts and %lld face counts made from %d eye tiles", planeCounts, faceCounts, (int)s_McTiles.size() );
	std::vector<int>().swap( s_McOfs );
	std::vector<int>().swap( s_McTiles );
	std::vector<MirrorCountEntry>().swap( s_McEntries );
}

// F: the mirror loop over the batch's open faces, in groups whose face counts fit MIRROR_COUNT_BYTES,
// each after its mirror count pass. Every face's mirror loop is its own (the counts are the sweeps'
// own values), so the grouping changes no verdict.
static void RunMirrorLoop( const char *pass )
{
	const int nItems = (int)s_Batch.size();
	MirrorKeysBuild();
	s_ItemKeys.assign( nItems, std::vector<int>() );
	s_ItemCounts.assign( nItems, 0 );
	s_KnownSlots.assign( nItems, std::vector<MirrorKnownSlot>() );
	s_KnownRun.assign( nItems, std::vector<int>() );
	s_KnownCount.assign( nItems, std::vector<int>() );
	if ( !s_MirrorKeys.empty() )
	{
		s_McStep = MC_KEYS;
		RunThreadsBatched( nItems, MirrorItemOne );
		MirrorKeyRuns();
		s_McStep = MC_COUNT;
		RunThreadsBatched( nItems, MirrorItemOne );
	}
	// the groups: consecutive open items
	std::vector<int> open, groupEnd;
	double bytes = 0;
	const double entryBytes = 2.0 * sizeof( int ) + sizeof( MirrorCountEntry );
	for ( int i = 0; i < nItems; i++ )
	{
		if ( s_Batch[i].done )
			continue;
		const double b = (double)s_ItemCounts[i] * entryBytes;
		if ( !open.empty() && bytes + b > MIRROR_COUNT_BYTES )
		{
			groupEnd.push_back( (int)open.size() );
			bytes = 0;
		}
		open.push_back( i );
		bytes += b;
	}
	groupEnd.push_back( (int)open.size() );
	const int groups = (int)groupEnd.size();
	for ( int g = 0, from = 0; g < groups; from = groupEnd[g], g++ )
	{
		s_MirrorGroup.assign( open.begin() + from, open.begin() + groupEnd[g] );
		MirrorCountPass( pass, g, groups );
		const int n = (int)s_MirrorGroup.size();
		VisPhase ph( NULL, "%s batch %d: mirrors and viewpoints in solid (%d faces%s)", pass, s_Batches, n,
					 groups > 1 ? ", a group" : "" );
		RunThreadsBatched( n, FaceMirrorGroupOne );
		int seen = 0;
		for ( int k = 0; k < n; k++ )
			seen += s_Batch[s_MirrorGroup[k]].done;
		ph.End( "%d faces seen", seen );
		MirrorCountFree();
	}
	s_MirrorKeys.clear();
	std::vector< std::vector<int> >().swap( s_ItemKeys );
	std::vector< std::vector<MirrorKnownSlot> >().swap( s_KnownSlots );
	std::vector< std::vector<int> >().swap( s_KnownRun );
	std::vector< std::vector<int> >().swap( s_KnownCount );
	std::vector<long long>().swap( s_ItemCounts );
	std::vector<int>().swap( s_MirrorGroup );
}

// The face pass's time by step, summed over the batches (the log line after it).
static double s_StepTime[6];
static int BatchOpen()
{
	int n = 0;
	for ( size_t i = 0; i < s_Batch.size(); i++ )
		n += !s_Batch[i].done;
	return n;
}

// #155: is the level the face pass runs at the last refinement level there will be?
// RunRefineLevels runs levels 1 to the lesser of opts.eyeRefine and EYE_MAX_REFINE,
// and only while the eye set's store exists; an untestable face is decided no_eye only
// at the last of them, since a level after it tests the face again with finer eyes.
static bool LastRefineLevel()
{
	return s_RefineLevel >= MIN( s_pVisOpts->eyeRefine, EYE_MAX_REFINE ) || !s_pEyes->store;
}

// One batch: B, C, D, E, F (A ran as its faces were added).
static void RunBatch()
{
	s_Batches++;
	const char *pass = FacePassName();
	double t = Plat_FloatTime(), t1;
	std::vector<CandJob *> jobs;
	for ( size_t i = 0; i < s_Batch.size(); i++ )
	{
		if ( !s_Batch[i].done )
			jobs.push_back( &s_Batch[i].job );
	}
	{
		VisPhase ph( NULL, "%s batch %d: count (%d faces)", pass, s_Batches, (int)jobs.size() );
		RunCount( jobs );
	}
	t1 = Plat_FloatTime(), s_StepTime[1] += t1 - t, t = t1;
	// An untestable face (an eye cluster that may see it has no sample in front of it
	// while its region reaches more than REGION_MARGIN in front, RegionInFront's exact
	// test: the lattice and the piece vertices can all lie behind a plane the pieces
	// cross by up to a spacing) goes through the ray steps like any other face (#155):
	// a ray that reaches it decides ray or mirror, and only a face they leave hidden
	// takes the no_eye verdict, below.
	jobs.clear();
	for ( size_t i = 0; i < s_Batch.size(); i++ )
	{
		PassFace &p = s_Batch[i];
		if ( p.done )
			continue;
		if ( p.job.thinned && !p.cubeSeen )		// #149: a search for a player eye moves no counter
			s_FaceCapped[p.fi].store( 1, std::memory_order_relaxed );
		jobs.push_back( &p.job );
	}
	{
		long long cands = 0;
		for ( size_t i = 0; i < jobs.size(); i++ )
			cands += jobs[i]->thinned ? (long long)jobs[i]->keep.size() : jobs[i]->n;
		VisPhase ph( NULL, "%s batch %d: gather (%d faces, %lld candidate eyes)", pass, s_Batches, (int)jobs.size(), cands );
		RunGather( jobs );
	}
	t1 = Plat_FloatTime(), s_StepTime[2] += t1 - t, t = t1;
	{
		const int open = BatchOpen();
		VisPhase ph( NULL, "%s batch %d: binned tiles (%d faces)", pass, s_Batches, open );
		RunThreadsBatched( (int)s_Batch.size(), FaceTraceOne );
		int swept = 0;
		for ( size_t i = 0; i < s_Batch.size(); i++ )
			swept += !s_Batch[i].done && s_Batch[i].swept;
		ph.End( "%d faces seen, %d left for the candidate sweep", open - BatchOpen(), swept );
	}
	t1 = Plat_FloatTime(), s_StepTime[3] += t1 - t, t = t1;
	RunSweep();
	t1 = Plat_FloatTime(), s_StepTime[4] += t1 - t, t = t1;
	{
		VisPhase ph( NULL, "%s batch %d: mirror eyes", pass, s_Batches );
		GatherMirrorEyes();
	}
	RunMirrorLoop( pass );
	// the untestable-region verdict, after every ray: a face still undecided whose
	// region rule fired keeps the face visible, at the last level that will run; a
	// level after it leaves the face hidden for that level's finer eyes to test again
	for ( size_t i = 0; i < s_Batch.size(); i++ )
	{
		PassFace &p = s_Batch[i];
		if ( p.done || !p.job.untestable )
			continue;
		if ( LastRefineLevel() )
		{
			if ( Traced( p.fi ) )
				TraceF( p.fi, "  face pass: no_eye: an eye cluster that may see it has its region in front but no sample there\n" );
			FaceDecide( p, WHY_NOEYE );
		}
		else if ( Traced( p.fi ) )
			TraceF( p.fi, "  face pass: untestable at level %d (an eye cluster that may see it has its region in front but no "
						 "sample there): left for refinement level %d\n", s_RefineLevel, s_RefineLevel + 1 );
	}
	s_StepTime[5] += Plat_FloatTime() - t;
	s_Batch.clear();
	double bytes = 0;
	for ( size_t r = 0; r < s_MirrorEyes.size(); r++ )
		bytes += (double)s_MirrorEyes[r].capacity() * sizeof( dvec3 ) + (double)s_MirrorIds[r].capacity() * sizeof( long long );
	if ( bytes > MIRROR_EYE_BYTES )
	{
		for ( size_t r = 0; r < s_MirrorEyes.size(); r++ )
		{
			std::vector<dvec3>().swap( s_MirrorEyes[r] );
			std::vector<long long>().swap( s_MirrorIds[r] );
			std::vector<long long>().swap( s_MirrorCube[r] );
		}
		std::fill( s_MirrorGathered.begin(), s_MirrorGathered.end(), (unsigned char)0 );
	}
}

static void RunFacePass()
{
	// BSPWALK_FACE_BATCH=<faces>: a test hook, read once per run, that caps the faces of a batch (the
	// tiers must not depend on the batch: run_bspwalk_cache_tests.py runs it at 1)
	int hook = 0;
	if ( const char *env = getenv( "BSPWALK_FACE_BATCH" ) )
		hook = MAX( 0, atoi( env ) );
	const size_t maxFaces = hook > 0 ? (size_t)hook : (size_t)FACE_BATCH_MAX;
	s_FaceOnly.clear();
	const char *faceOnly = getenv( "BSPWALK_FACE_ONLY" );
	if ( faceOnly && *faceOnly && !getenv( "BSPWALK_DEBUG" ) )
		Error( "bspwalk: BSPWALK_FACE_ONLY is set: it leaves every other face's tier untested; set BSPWALK_DEBUG=1 as well to measure with it, or unset it\n" );
	if ( const char *env = faceOnly )
	{
		for ( const char *c = env; *c; )
		{
			char *end;
			const long v = strtol( c, &end, 10 );
			if ( end == c )
			{
				c++;
				continue;
			}
			s_FaceOnly.push_back( (int)v );
			c = end;
		}
		std::sort( s_FaceOnly.begin(), s_FaceOnly.end() );
		if ( !s_FaceOnly.empty() )
			Warning( "bspwalk: BSPWALK_FACE_ONLY: only %d face(s) go through the face pass; the tiers of the others are not tested\n",
					 (int)s_FaceOnly.size() );
	}
	const size_t group = MIN( (size_t)JOB_SETUP_GROUP, maxFaces );
	const size_t nPass = s_PassFaces.size();
	if ( s_BucketOfs.empty() )
		Error( "bspwalk: the face pass ran with no candidate buckets (BuildBuckets not run, or the refinement levels freed them)\n" );
	s_MirrorGathered.assign( s_Reflective.size(), 0 );
	s_SweepWarned = false;
	memset( s_StepTime, 0, sizeof( s_StepTime ) );
	s_Batches = 0;
	size_t next = 0;
	while ( next < nPass )
	{
		s_Batch.clear();
		double runBytes = 0, candBytes = 0, sampleBytes = 0;
		s_NoteSetup.store( 0 );
		VisPhase setup( SetupNote, "%s batch %d: setup (from face %d of %d)", FacePassName(), s_Batches + 1, (int)next + 1,
						(int)nPass );
		BatchedQuiet( true );	// a bar per JOB_SETUP_GROUP faces says nothing
		while ( next < nPass && s_Batch.size() < maxFaces && runBytes <= JOB_RUN_BYTES && candBytes <= JOB_CAND_BYTES &&
				sampleBytes <= JOB_SAMPLE_BYTES )
		{
			const size_t at = s_Batch.size(), k = MIN( group, MIN( maxFaces - at, nPass - next ) );
			s_Batch.resize( at + k );
			for ( size_t i = 0; i < k; i++ )
				s_Batch[at + i].fi = s_PassFaces[next + i];
			s_BatchAt = at;
			const double ta = Plat_FloatTime();
			RunThreadsBatched( (int)k, FaceSetupOne );
			s_StepTime[0] += Plat_FloatTime() - ta;
			for ( size_t i = 0; i < k; i++ )
			{
				const PassFace &p = s_Batch[at + i];
				runBytes += p.job.RunBytes();
				candBytes += p.job.CandBytes();
				sampleBytes += (double)p.samples.size() * sizeof( FaceSample );
			}
			next += k;
			s_NoteSetup.store( (long long)s_Batch.size() );
		}
		BatchedQuiet( false );
		setup.End( "%d faces, %d decided by the rules that need no ray", (int)s_Batch.size(), (int)s_Batch.size() - BatchOpen() );
		RunBatch();
	}
	// #176: stage D's slots and the list buffers (RunSweep frees them only after a batch it swept)
	if ( s_bVisGpu && !s_bVisSim )
	{
		std::lock_guard<std::mutex> lock( s_GpuMutex );
		BwOptix_SweepFree();
	}
	std::vector<PassFace>().swap( s_Batch );
	std::vector<unsigned char>().swap( s_MirrorGathered );
	if ( nPass )
		Msg( "vis: face pass in %d batch(es): setup %.3f s, count %.3f, gather %.3f, binned tiles %.3f, candidate sweep %.3f, "
			 "mirrors and viewpoints in solid %.3f\n", s_Batches, s_StepTime[0], s_StepTime[1], s_StepTime[2], s_StepTime[3],
			 s_StepTime[4], s_StepTime[5] );
}

// Known answers for the GPU path, traced as the face pass encodes its segments: one
// through the middle of an occluder face must come back blocked, one above every
// occluder clear. Catches a kernel, mesh or encoding that blocks everything or
// nothing before it decides a face. True (nothing to test) with no usable face.
enum { CANARY_OK, CANARY_WRONG, CANARY_LAUNCH_FAILED };
static int VisGpuCanary( const VisCanary &c )
{
	if ( !( c.area > 0 ) )
		return CANARY_OK;
	std::vector<VisSegment> segs( 2 );
	segs[0].a = c.centre + c.normal * 4.0;
	segs[0].b = c.centre - c.normal * 4.0;
	segs[1].a = dvec3( c.mins.x - 64.0, c.mins.y - 64.0, c.maxs.z + 64.0 );
	segs[1].b = dvec3( c.maxs.x + 64.0, c.maxs.y + 64.0, c.maxs.z + 64.0 );
	std::vector<unsigned char> blocked;
	if ( !BwVis_TraceSegmentsGpu( segs, s_VisG, blocked ) || blocked.size() != 2 )
		return CANARY_LAUNCH_FAILED;
	return blocked[0] && !blocked[1] ? CANARY_OK : CANARY_WRONG;
}

// The candidate buckets of the store in s_pStore (#39). With vis data a bucket is an eye cluster: its
// runs, count and box from its facts (cluster -1, the samples of viewpoints in solid and the unplaced
// ones, is in no bucket; a cluster the face pass does not read was not computed and is an empty
// bucket, whose zero box nothing reads: a bucket with no eye is skipped before its box is looked at).
// Without vis data a bucket is an eye tile with samples, all of them (every cluster, -1 first): its
// box settles the back-face test for most eyes without a cube regrouping, and the order is the
// tiles' whatever the cache holds.
static void BuildBuckets( bool pvs )
{
	s_BucketOfs.assign( 1, 0 );
	s_BucketRuns.clear();
	s_BucketCount.clear();
	s_BucketBox.clear();
	if ( pvs )
	{
		static const float s_NoBox[6] = { 0, 0, 0, 0, 0, 0 };
		for ( int c = 0; c < s_pStore->NumClusters(); c++ )
		{
			const bool have = s_pStore->Computed( c );
			if ( have )
			{
				const EyeClusterFacts &fc = s_pStore->Facts( c );
				s_BucketRuns.insert( s_BucketRuns.end(), fc.runs.begin(), fc.runs.end() );
				s_BucketCount.push_back( fc.count );
				s_BucketBox.insert( s_BucketBox.end(), fc.box, fc.box + 6 );
			}
			else
			{
				s_BucketCount.push_back( 0 );
				s_BucketBox.insert( s_BucketBox.end(), s_NoBox, s_NoBox + 6 );
			}
			s_BucketOfs.push_back( (int)s_BucketRuns.size() );
		}
	}
	else
	{
		for ( int tile = 0; tile < s_pStore->NumTiles(); tile++ )
		{
			int n = s_pStore->TileCount( tile );
			if ( n <= 0 )
				continue;
			EyeRun run = { tile, 0, n };
			s_BucketRuns.push_back( run );
			s_BucketOfs.push_back( (int)s_BucketRuns.size() );
			s_BucketCount.push_back( n );
			const float *b = s_pStore->TileBox( tile );
			s_BucketBox.insert( s_BucketBox.end(), b, b + 6 );
		}
	}
}

// The eye clusters whose facts the face pass reads (#39), with vis data: the ones that can be a
// candidate of, or a bare cluster for, a face of the face pass or a reflective face (the mirror
// status and eye jobs read their candidates). Eye cluster c is one for face f when it is a piece cluster and f has no
// cluster (every eye cluster is then a candidate: JobSetup), or c is one of f's clusters, or
// the PVS row of c holds one of them (the tests of JobSetup, BareMaySee and FaceInPvsOf;
// RegionInFront and TraceRegion read the facts of clusters those two found). A superset costs
// tiles, never an answer: a cluster left out is one no face asks about. Needs s_PassFaces, s_Reflective,
// the face clusters and the PVS. At a refinement level (#39 stage C) only the mirrors a face of the
// pass lies in front of count: the status and eye jobs run for those alone (MirrorStatusPass,
// GatherMirrorEyes), so the level's finer tiles are made for no other mirror.
static void FacePassEyeClusters( std::vector<int> &needed )
{
	needed.clear();
	// the clusters of those faces as one more PVS row
	std::vector<unsigned char> faceCl( s_RowBytes, 0 );
	bool every = false;
	auto addFace = [&]( int f ) {
		if ( s_FaceClOfs[f] == s_FaceClOfs[f + 1] )
		{
			every = true;
			return;
		}
		for ( int k = s_FaceClOfs[f]; k < s_FaceClOfs[f + 1]; k++ )
			faceCl[s_FaceCl[k] >> 3] |= (unsigned char)( 1 << ( s_FaceCl[k] & 7 ) );
	};
	for ( size_t i = 0; i < s_PassFaces.size(); i++ )
		addFace( s_PassFaces[i] );
	for ( size_t r = 0; r < s_Reflective.size(); r++ )
	{
		bool front = s_RefineLevel == 0;
		for ( size_t i = 0; i < s_PassFaces.size() && !front; i++ )
			front = s_PassFaces[i] != s_Reflective[r] && InFrontOfMirror( s_Faces[s_PassFaces[i]], s_MirrorFace[r] );
		if ( front )
			addFace( s_Reflective[r] );
	}
	for ( int c = 0; c < s_pStore->NumClusters(); c++ )
	{
		if ( !s_pStore->PieceCluster( c ) )
			continue;
		bool need = every || ( ( faceCl[c >> 3] >> ( c & 7 ) ) & 1 );
		const unsigned char *row = &s_Pvs[(size_t)c * s_RowBytes];
		for ( int b = 0; !need && b < s_RowBytes; b++ )
			need = ( row[b] & faceCl[b] ) != 0;
		if ( need )
			needed.push_back( c );
	}
}

//-----------------------------------------------------------------------------
// Refinement levels (#39 stage C). The eye set is the shell of the lattice, not the full lattice:
// exact for sight lines wider than the spacing, weaker for a thin pencil of them, which a full
// lattice of spacing S hits about a L / S^3 times along a length L inside the eye volume and the
// shell about 2 a / S^2 times (a: its cross-section). Each halving of S gives the shell four times
// the hits. So after the face pass, the faces it left hidden (H) go through the face pass again at
// S / 2, then S / 4, ... (-eyerefine levels, default 2), each level's eye set made only for the
// clusters H's faces, and the mirrors they lie in front of, can be seen from. The levels run until
// -eyerefine is reached or H is empty (#39 stage D): a level that sees no face says little about the
// next (each halving gives the shell four times the hits on a thin pencil), so it does not stop them.
// A level only moves faces from hidden to visible, for the
// same reasons the face pass gives (ray, mirror, no_eye when a bare cluster or the untestable-region
// rule fires at that level); the fan and the viewpoints in solid are not redone. The untestable-region
// rule decides no_eye only at the last level that runs (#155): a face it fires on at an earlier level
// is left hidden there, so the next level's finer eyes test it again. One level's store
// at a time: the eye set's tiles are dropped before level 1, each level's store freed before the next.
// Afterwards s_pStore is the eye set's store again, and the state the levels built from their own
// stores is cleared rather than restored, so a later read fails loudly instead of using another
// level's data: the buckets (RunFacePass stops on empty ones), the mirror status (InFrontOfBareMirror
// and GatherMirrorEyes stop on an unset one) and the mirror eyes. Nothing reads them after the levels.
//-----------------------------------------------------------------------------
static void RunRefineLevels( const EyeVolume &eyes, const VisOptions &opts, VisResult &out, const std::vector<int> &traced )
{
	// hidden: the faces still hidden (the level's counts); open: those and the faces only cubemap eyes
	// have seen so far (#149), which a level searches for a player eye. A level decides each face on
	// its own, so the faces it is given beside the hidden ones change none of their verdicts.
	std::vector<int> hidden, open;
	for ( size_t i = 0; i < s_PassFaces.size(); i++ )
	{
		if ( !VisibleGet( s_PassFaces[i] ) )
			hidden.push_back( s_PassFaces[i] );
		if ( !Settled( s_PassFaces[i] ) )
			open.push_back( s_PassFaces[i] );
	}
	if ( opts.eyeRefine <= 0 || open.empty() || !eyes.store )
		return;
	EyeStore *const base = s_pStore;
	// the eye set's tiles are not read again here: free them before a level makes its own
	base->DropResident();
	std::unique_ptr<EyeStore> level;
	const double budget = opts.eyeCacheMB * 1024.0 * 1024.0;
	for ( int k = 1; k <= opts.eyeRefine && k <= EYE_MAX_REFINE && !open.empty(); k++ )
	{
		const double t0 = Plat_FloatTime();
		FreeRefinedEyeStore( level );
		level = MakeRefinedEyeStore( eyes, k, budget );
		s_pStore = level.get();
		s_RefineLevel = k;
		s_PassFaces = open;
		for ( size_t i = 0; i < traced.size(); i++ )
		{
			if ( std::binary_search( open.begin(), open.end(), traced[i] ) )
				TraceF( traced[i], "  refinement level %d (eyes %gu apart; %d faces still hidden):\n", k, RefinedEyeSpacing( k ),
						(int)hidden.size() );
		}
		{
			VisPhase phase( NULL, "%s: eye tiles (%d faces to test)", FacePassName(), (int)open.size() );
			if ( out.pvs )
			{
				std::vector<int> needed;
				FacePassEyeClusters( needed );
				s_pStore->ComputeFor( needed );
			}
			else
				s_pStore->ComputeAll();
			TrimEyeScratch();
		}
		BuildBuckets( out.pvs );
		// the mirror state is the level's: its status and eyes come from its store
		const size_t nR = s_Reflective.size();
		for ( size_t r = 0; r < nR; r++ )
		{
			std::vector<dvec3>().swap( s_MirrorEyes[r] );
			std::vector<long long>().swap( s_MirrorIds[r] );
			std::vector<long long>().swap( s_MirrorCube[r] );
		}
		s_MirrorBare.assign( nR, 0 );
		s_MirrorCapped.assign( nR, 0 );
		MirrorStatusPass();
		RunFacePass();
		std::vector<int> still, stillOpen;
		for ( size_t i = 0; i < hidden.size(); i++ )
		{
			if ( !VisibleGet( hidden[i] ) )
				still.push_back( hidden[i] );
		}
		for ( size_t i = 0; i < open.size(); i++ )
		{
			if ( !Settled( open[i] ) )
				stillOpen.push_back( open[i] );
		}
		const EyeStoreStats es = s_pStore->Stats();
		VisRefineLevel lv;
		lv.level = k;
		lv.spacing = RefinedEyeSpacing( k );
		lv.shell = EyeShellOn( lv.spacing );
		lv.facesIn = (int)hidden.size();
		lv.facesSeen = (int)( hidden.size() - still.size() );
		lv.clustersNeeded = s_pStore->NeededClusters();
		lv.tilesGenerated = es.tilesGenerated;
		lv.samples = es.samples;
		lv.unrecorded = es.unrecorded;
		lv.unplaced = es.unplaced;
		for ( size_t L = 0; L <= eyes.skyOrigins.size() && L < EYE_STATS_LAYERS; L++ )
			lv.occKept.push_back( es.occKept[L] );
		lv.seconds = Plat_FloatTime() - t0;
		out.refine.push_back( lv );
		Msg( "vis: refinement level %d (eyes %gu apart, shell %s): %d of %d hidden faces seen; %d eye clusters needed (%d with "
			 "no sample), %d tiles, %lld samples, peak %.1f MB resident; %.2f s\n", k, lv.spacing, lv.shell ? "on" : "off",
			 lv.facesSeen, lv.facesIn, lv.clustersNeeded,
			 (int)s_pStore->BareClusters().size(), lv.tilesGenerated, lv.samples, es.peakBytes / ( 1024.0 * 1024.0 ), lv.seconds );
		hidden.swap( still );
		open.swap( stillOpen );
	}
	s_pStore = base;
	s_RefineLevel = 0;
	FreeRefinedEyeStore( level );
	TrimEyeScratch();
	// the levels' buckets and mirror state are cleared, not restored (see above)
	std::vector<int>().swap( s_BucketOfs );
	std::vector<EyeRun>().swap( s_BucketRuns );
	std::vector<long long>().swap( s_BucketCount );
	std::vector<float>().swap( s_BucketBox );
	for ( size_t r = 0; r < s_Reflective.size(); r++ )
	{
		std::vector<dvec3>().swap( s_MirrorEyes[r] );
		std::vector<long long>().swap( s_MirrorIds[r] );
		std::vector<long long>().swap( s_MirrorCube[r] );
	}
	s_MirrorStatus.assign( s_Reflective.size(), 0 );
	s_MirrorGathered.assign( s_Reflective.size(), 0 );
}

void RunVisibility( const CollisionWorld &world, const PlayerProfile &profile, const WalkGraph &graph,
					const EyeVolume &eyes, const VisOptions &opts, VisResult &out )
{
	double t0 = Plat_FloatTime();
	out = VisResult();
	VisStats &st = out.stats;
	s_pEyes = &eyes;
	s_pVisOpts = &opts;
	int nf = numfaces;
	s_nClusters = (int)eyes.clusters.size();
	out.pvs = eyes.numClusters > 0;

	BuildFaces( world, st );
	BuildFaceClusters( st );
	out.tier.assign( nf, TIER_VISIBLE );
	out.why.assign( nf, WHY_RAY );
	out.cubemapOnly.clear();		// filled when tier B runs (#149)

	// -traceface: a log per traced face, printed at the end
	s_TraceSlot.clear();
	s_TraceLog.clear();
	s_TraceFan.clear();
	std::vector<int> traced;
	for ( size_t i = 0; i < opts.traceFaces.size(); i++ )
	{
		int f = opts.traceFaces[i];
		if ( f < 0 || f >= nf )
		{
			Warning( "bspwalk: -traceface %d is not a face of this BSP (0 to %d); ignored\n", f, nf - 1 );
			continue;
		}
		if ( s_TraceSlot.empty() )
			s_TraceSlot.assign( nf, -1 );
		if ( s_TraceSlot[f] >= 0 )
			continue;
		s_TraceSlot[f] = (int)s_TraceLog.size();
		s_TraceLog.push_back( std::string() );
		traced.push_back( f );
	}
	s_TraceFanCount.assign( s_TraceLog.size(), 0 );
	s_TraceFanGated.assign( s_TraceLog.size(), 0 );
	s_TraceSeen.assign( s_TraceLog.size(), TraceEyeInfo{ -1, 0, 0, 0, -1, 0, -1, 0 } );
	s_TraceSeenPass.assign( s_TraceLog.size(), "" );
	s_TraceSeenPath.assign( s_TraceLog.size(), std::vector<dvec3>() );

	// Real viewpoint samples in a solid leaf (cluster -1, so no PVS row): a camera there draws every
	// cluster, so the faces it sees stay visible in both tiers (SolidSeesFace, #76). They
	// add no eye cluster: one misplaced cubemap protects only what it faces.
	s_SolidEyes = eyes.solidEyes;
	s_pStore = eyes.store.get();
	s_RefineLevel = 0;
	st.solidEyes = (int)s_SolidEyes.size();
	std::vector<unsigned char> solidKeptA( nf, 0 );	// faces the PVS hid that a solid viewpoint kept
	// SolidSeesFace traces against the occluders: build them now when tier A needs them
	// (tier B then reuses them), even under -notierb.
	bool occBuilt = false;
	if ( !s_SolidEyes.empty() )
	{
		double to = Plat_FloatTime();
		BuildOccluders( world, st );
		st.tOccluders = Plat_FloatTime() - to;
		FindSolidSkips();
		occBuilt = true;
	}
	// Tier A's verdict per face for the viewpoints in solid, tested once (the reflective
	// step repeats its loop): -1 untested, 0 not seen, 1 seen. The cull is the face pass's.
	std::vector<signed char> solidSeen( nf, -1 );
	std::vector<FaceSample> solidSamples;
	auto solidSees = [&]( int f ) -> bool
	{
		if ( solidSeen[f] < 0 )
		{
			const VisFace &vf = s_Faces[f];
			bool seen = false;
			if ( !s_SolidEyes.empty() && SolidViewInFront( vf, !vf.twoSided && !vf.disp ) )
			{
				double spUsed;
				SampleFace( vf, solidSamples, spUsed );
				seen = SolidSeesFace( vf, solidSamples, -1 );
			}
			solidSeen[f] = seen ? 1 : 0;
		}
		return solidSeen[f] != 0;
	};

	//
	// Tier A
	//
	double ta = Plat_FloatTime();
	std::vector<unsigned char> eyeCl( eyes.clusters );
	s_Pvs.clear();
	if ( out.pvs )
	{
		s_RowBytes = ( s_nClusters + 7 ) >> 3;
		s_Pvs.assign( (size_t)s_nClusters * s_RowBytes, 0 );
		for ( int c = 0; c < s_nClusters; c++ )
		{
			int ofs = dvis->bitofs[c][DVIS_PVS];
			if ( ofs > 0 && ofs < visdatasize )
				DecompressVis( &dvisdata[ofs], &s_Pvs[(size_t)c * s_RowBytes] );
			else
				memset( &s_Pvs[(size_t)c * s_RowBytes], 0xff, s_RowBytes );	// no row: everything
		}
		// Reflective faces that stay visible see like eyes: iterate. 'seen' holds the clusters in
		// the PVS of an eye cluster, bit k at word k >> 6 (a PVS row's bit order read as little-endian
		// 64-bit words). It lasts across the passes: each ORs in only the rows of the clusters the
		// pass before added to eyeCl, which are 'fresh'.
		const int rowWords = ( s_RowBytes + 7 ) >> 3;
		std::vector<unsigned long long> seen( rowWords, 0 );
		auto isSeen = [&]( int k ) { return ( ( seen[k >> 6] >> ( k & 63 ) ) & 1 ) != 0; };
		std::vector<int> fresh;
		for ( int c = 0; c < s_nClusters; c++ )
		{
			if ( eyeCl[c] )
				fresh.push_back( c );
		}
		std::vector<unsigned char> reflAdded( nf, 0 );
		bool borrow = false;	// a reflective displacement was added
		for ( ;; )
		{
			for ( size_t i = 0; i < fresh.size(); i++ )
			{
				const int c = fresh[i];
				const unsigned char *row = &s_Pvs[(size_t)c * s_RowBytes];
				for ( int w = 0; w < rowWords; w++ )
				{
					// the last word may run past the row: take only the bytes there
					unsigned long long bits = 0;
					memcpy( &bits, row + w * 8, MIN( 8, s_RowBytes - w * 8 ) );
					seen[w] |= bits;
				}
				seen[c >> 6] |= 1ULL << ( c & 63 );
			}
			fresh.clear();
			bool borrowNew = false;
			for ( int f = 0; f < nf; f++ )
			{
				if ( !s_Faces[f].reflective || s_Faces[f].bad || reflAdded[f] )
					continue;
				bool vis = false;
				for ( int k = s_FaceClOfs[f]; k < s_FaceClOfs[f + 1] && !vis; k++ )
					vis = isSeen( s_FaceCl[k] );
				// a visible reflective displacement shows the reflection the engine renders for
				// another reflective face (#78, at the mirror setup below): every such face's
				// view joins, as if it were visible
				if ( !vis && borrow && !s_Faces[f].disp )
					vis = true;
				// a brush entity's mirror (func_reflective_glass) is never tier A
				// a solid viewpoint that sees it keeps it visible below, so it shows its reflection too
				if ( !vis && s_Faces[f].model == 0 )
					vis = solidSees( f );
				if ( !vis && s_Faces[f].model == 0 )
					continue;
				reflAdded[f] = 1;
				if ( s_Faces[f].disp && !borrow )
					borrow = borrowNew = true;
				// the reflection shows the 3D skybox too, drawn from the mirrored
				// camera's skybox copy: the face's bounds mapped into each skybox
				std::vector<unsigned char> sk( s_nClusters, 0 );
				for ( size_t k = 0; k < eyes.skyOrigins.size(); k++ )
				{
					double sc = 1.0 / eyes.skyScales[k];
					BoxClusters( eyes.skyOrigins[k] + s_Faces[f].mins * sc, eyes.skyOrigins[k] + s_Faces[f].maxs * sc, sk );
				}
				for ( int c = 0; c < s_nClusters; c++ )
				{
					if ( sk[c] && !eyeCl[c] )
					{
						eyeCl[c] = 1;
						st.reflectClusters++;
						fresh.push_back( c );
					}
				}
				for ( int k = s_FaceClOfs[f]; k < s_FaceClOfs[f + 1]; k++ )
				{
					if ( !eyeCl[s_FaceCl[k]] )
					{
						eyeCl[s_FaceCl[k]] = 1;
						st.reflectClusters++;
						fresh.push_back( s_FaceCl[k] );
					}
				}
			}
			// a displacement added this pass: one more, for the faces it borrows planes from
			if ( fresh.empty() && !borrowNew )
				break;
		}
		for ( int f = 0; f < nf; f++ )
		{
			if ( s_Faces[f].model || s_Faces[f].bad )
				continue;
			// No cluster to look up (a face in no leaf with a cluster, or whose clusters
			// were all out of range): "none of its clusters is seen" would hold vacuously
			// and call it hidden. The PVS proves nothing about it; the ray tier decides.
			if ( s_FaceClOfs[f] == s_FaceClOfs[f + 1] )
				continue;
			bool vis = false;
			for ( int k = s_FaceClOfs[f]; k < s_FaceClOfs[f + 1] && !vis; k++ )
				vis = isSeen( s_FaceCl[k] );
			// a viewpoint in solid draws every cluster: no PVS row speaks for what it sees
			if ( !vis && solidSees( f ) )
			{
				solidKeptA[f] = 1;
				out.why[f] = WHY_SOLIDVIEW;		// tier B may still find it visible by a ray
				st.solidViewPvs++;
				continue;
			}
			if ( !vis )
			{
				out.tier[f] = TIER_A;
				out.why[f] = WHY_PVS;
			}
		}
	}
	else
		Warning( "bspwalk: the BSP has no vis data (run vvis): tier A is empty, every face goes to the ray tier\n" );
	for ( int f = 0; f < nf; f++ )
	{
		if ( s_Faces[f].model || s_Faces[f].bad )
		{
			out.tier[f] = TIER_VISIBLE;
			out.why[f] = s_Faces[f].model ? WHY_ENTITY : WHY_BADLUMP;
		}
	}
	st.tTierA = Plat_FloatTime() - ta;
	for ( size_t i = 0; i < traced.size(); i++ )
	{
		const int f = traced[i];
		const VisFace &vf = s_Faces[f];
		dvec3 c( 0, 0, 0 );
		for ( size_t k = 0; k < vf.w.size(); k++ )
			c += vf.w[k];
		if ( !vf.w.empty() )
			c = c * ( 1.0 / vf.w.size() );
		TraceF( f, "  face: model %d%s%s%s%s, normal (%.4f %.4f %.4f), d %.4f, centre (%.2f %.2f %.2f), box (%.2f %.2f %.2f) - "
				"(%.2f %.2f %.2f); clusters", vf.model, vf.disp ? ", displacement" : "", vf.twoSided ? ", two-sided" : "",
				vf.reflective ? ", reflective" : "", vf.bad ? ", bad lump" : "", vf.n.x, vf.n.y, vf.n.z, vf.d, c.x, c.y, c.z,
				vf.mins.x, vf.mins.y, vf.mins.z, vf.maxs.x, vf.maxs.y, vf.maxs.z );
		for ( int k = s_FaceClOfs[f]; k < s_FaceClOfs[f + 1]; k++ )
			TraceF( f, " %d", s_FaceCl[k] );
		TraceF( f, "\n" );
		if ( vf.model || vf.bad || !out.pvs )
			continue;
		// the eye clusters whose PVS holds the face (the reflective step's clusters included)
		int seers = 0;
		std::string first;
		for ( int cl = 0; cl < s_nClusters; cl++ )
		{
			if ( !eyeCl[cl] || !FaceInPvsOf( f, cl ) )
				continue;
			if ( seers++ < 8 )
				first += " " + std::to_string( cl );
		}
		TraceF( f, "  tier A: %s; %d eye cluster(s) have it in their PVS%s%s\n",
				out.tier[f] == TIER_A ? "hidden by the PVS" : solidKeptA[f] ? "the PVS hides it, a viewpoint in solid sees it"
																			  : "in the PVS of an eye cluster",
				seers, seers ? ":" : "", first.c_str() );
	}

	//
	// Tier B
	//
	// A viewpoint in a solid leaf does not stop it: the ray tier's eyes (per cluster,
	// with their PVS) do not describe what that camera sees, so the face pass traces
	// from it for every face no other ray reaches (SolidSeesFace, WHY_SOLIDVIEW).
	const bool tierB = opts.tierB;
	st.tierBRan = tierB;
	s_Visible.reset( new std::atomic<unsigned char>[nf] );
	s_Player.reset( new std::atomic<unsigned char>[nf] );
	if ( tierB && getenv( "BSPWALK_PAIRSTATS" ) )
	{
		const size_t n = (size_t)PAIRSTATS_LEVELS * 2 * (size_t)nf;
		s_PairStatsFaces = nf;
		s_PairStatsPairs.reset( new std::atomic<long long>[n] );
		s_PairStatsEyes.reset( new std::atomic<long long>[n] );
		s_PairStatsTraced.reset( new std::atomic<long long>[n] );
		for ( size_t i = 0; i < n; i++ )
		{
			s_PairStatsPairs[i].store( 0, std::memory_order_relaxed );
			s_PairStatsEyes[i].store( 0, std::memory_order_relaxed );
			s_PairStatsTraced[i].store( 0, std::memory_order_relaxed );
		}
	}
	for ( int f = 0; f < nf; f++ )
	{
		VisibleSet( f, 0 );
		s_Player[f].store( 0, std::memory_order_relaxed );
	}
	if ( tierB )
	{
		// occluders_s is the build alone, in tier A or here
		if ( !occBuilt )
		{
			double to = Plat_FloatTime();
			BuildOccluders( world, st );
			st.tOccluders = Plat_FloatTime() - to;
		}
		if ( !traced.empty() )
			TraceBuildBrushes();	// before the worker threads trace segments
		// GPU path for the face and mirror passes: the occluders as one mesh
		s_bVisGpu = s_bVisCheck = false;
		s_bVisSim = opts.gpuSim;
		s_bVisGpuOff = false;
		s_bSlotWarned = false;
		s_CheckReported = 0;
		s_VisG = (float)profile.gravity;
		bool wantCheck = opts.check;
		if ( wantCheck && opts.gpuSim )
		{
			Warning( "bspwalk: -vischeck is ignored with -visgpusim: the simulator traces every segment on the CPU, so "
					 "there is no second path to compare\n" );
			wantCheck = false;
		}
		bool canaryFailed = false;
		int canaryLaunchFailures = 0;	// added once the counters are summed (they are reset below)
		if ( s_bVisSim )
		{
			s_bVisGpu = true;
			Msg( "vis: -visgpusim: GPU batching, each segment traced on the CPU\n" );
		}
		else if ( !opts.cpuOnly )
		{
			if ( BwOptix_Init() )
			{
				std::vector<float> mv;
				std::vector<unsigned int> mt;
				VisCanary canary;
				OccluderMesh( 0.0, mv, mt, &canary );
				st.meshTris = (int)( mt.size() / 3 );
				if ( mt.empty() || BwOptix_BuildMesh( BW_MESH_VIS, mv, mt ) )
				{
					s_bVisGpu = !mt.empty();
					s_bVisCheck = s_bVisGpu && wantCheck;
				}
				int canaryResult = s_bVisGpu ? VisGpuCanary( canary ) : CANARY_OK;
				if ( canaryResult == CANARY_WRONG )
					Warning( "bspwalk: the GPU visibility path failed its known-answer check (a segment through an occluder "
							 "face must be blocked, one above every occluder clear); tier B fan, face and mirror rays on the CPU\n" );
				else if ( canaryResult == CANARY_LAUNCH_FAILED )
				{
					Warning( "bspwalk: the GPU visibility known-answer launch failed; tier B fan, face and mirror rays on the CPU\n" );
					canaryLaunchFailures = 1;
				}
				if ( canaryResult != CANARY_OK )
				{
					s_bVisGpu = s_bVisCheck = false;
					canaryFailed = true;
				}
				if ( !s_bVisGpu )
					BwOptix_Shutdown();
			}
			if ( !s_bVisGpu && !canaryFailed && !s_OccOfs.empty() && s_OccOfs.size() > 1 )
				Warning( "bspwalk: no GPU visibility path (CUDA device, OptiX or bspwalk_arcs.ptx missing); the tier B fan and face rays run on the CPU\n" );
		}
		if ( wantCheck && !s_bVisGpu )
			Warning( "bspwalk: -vischeck did not run: there is no GPU visibility path to compare against; tier B is traced "
					 "on the CPU only\n" );
		// the sweep kernel's one-way filter (#141); the kernel runs only without -vischeck and -visgpusim.
		// A filter an earlier run in this process uploaded holds that map's hulls: it goes first, so a
		// map without one-way occluders (no setup) traces none.
		if ( s_bVisGpu )
		{
			std::lock_guard<std::mutex> lock( s_GpuMutex );
			BwOptix_SweepOneWayFree();
		}
		// #176: the host tables on every path (DirBlocked's fast path reads them), the upload only for
		// the sweep kernel
		SweepDirTablesRelease();
		s_DirFast = true;
		s_AuditEvery = 0;
		s_AuditChecked = 0;
		s_AuditFree = 0;
		s_AuditWarned = 0;
		{
			const char *fast = getenv( "BSPWALK_DIR_FAST" ), *audit = getenv( "BSPWALK_DROP_AUDIT" );
			const bool debug = getenv( "BSPWALK_DEBUG" ) && *getenv( "BSPWALK_DEBUG" );
			if ( ( ( fast && *fast ) || ( audit && *audit ) ) && !debug )
				Warning( "bspwalk: BSPWALK_DIR_FAST and BSPWALK_DROP_AUDIT are measuring aids, ignored without BSPWALK_DEBUG=1\n" );
			else if ( debug )
			{
				s_DirFast = !( fast && *fast && atoi( fast ) == 0 );
				// the audit re-checks what the sweep kernel dropped: nothing to audit without it
				s_AuditEvery = audit && atoi( audit ) > 0 && s_bVisGpu && !s_bVisSim ? (unsigned int)atoi( audit ) : 0;
			}
		}
		if ( HasDirOccluders() )
			SweepDirSetup( s_bVisGpu && !s_bVisSim );
		if ( s_bVisGpu )
		{
			std::lock_guard<std::mutex> lock( s_GpuMutex );
			BwOptix_SweepAudit( s_AuditEvery );
		}
		if ( !s_DirFast || s_AuditEvery )
			Msg( "vis: BSPWALK_DEBUG: DirBlocked's fast path %s; %s (#176)\n", s_DirFast ? "on" : "off (BSPWALK_DIR_FAST=0)",
				 s_AuditEvery ? "the sweep filter's dropped pairs are re-checked on the CPU (BSPWALK_DROP_AUDIT)" : "no dropped-pair re-check" );
		st.path = s_bVisSim ? "gpusim" : s_bVisGpu ? "gpu" : canaryFailed ? "cpu-fallback" : "cpu";
		st.rayUnit = s_bVisGpu ? "segments_launched" : "pairs_tested";
		for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
			s_Counters[t] = VisCounters();
		std::vector<dvec3> fmins, fmaxs;
		std::vector<int> faceIds;
		for ( int f = 0; f < nf; f++ )
		{
			if ( out.tier[f] != TIER_VISIBLE || s_Faces[f].model || s_Faces[f].bad )
				continue;
			faceIds.push_back( f );
			fmins.push_back( s_Faces[f].mins );
			fmaxs.push_back( s_Faces[f].maxs );
		}
		s_FaceBvh.Build( fmins, fmaxs );
		for ( size_t i = 0; i < s_FaceBvh.items.size(); i++ )
			s_FaceBvh.items[i] = faceIds[s_FaceBvh.items[i]];
		// faces already tier A never take a fan mark (nor are they searched for a player eye, #149)
		for ( int f = 0; f < nf; f++ )
		{
			if ( out.tier[f] != TIER_VISIBLE || s_Faces[f].model || s_Faces[f].bad )
			{
				VisibleSet( f, 1 );
				PlayerSet( f );
			}
		}
		s_bBarePvs = out.pvs;
		{
			std::vector< std::atomic<unsigned char> > capped( nf );
			for ( int f = 0; f < nf; f++ )
				capped[f].store( 0, std::memory_order_relaxed );
			s_FaceCapped.swap( capped );
		}
		// fan: one eye per fanSpacing cell
		double tf = Plat_FloatTime();
		s_FanEyes = eyes.fanEyes.data();
		s_nFanEyes = (int)eyes.fanEyes.size();
		s_FanGpuT = NULL;
		s_FanFirst = 0;
		// The GPU fan rides on the face pass's OptiX setup, so it runs only when that passed its
		// canary (not under -visgpusim). It marks s_Visible itself, after its launches, from the
		// main thread; s_FanEyes already holds one eye per fan cell of each sky camera's set.
		bool fanGpu = s_bVisGpu && !s_bVisSim && s_nFanEyes > 0 && opts.fanRays > 0;
		bool fanFailed = fanGpu && !FanGpu( st, s_bVisCheck );
		if ( fanFailed )
		{
			Warning( "bspwalk: the GPU fan failed (the error is above); the fan runs on the CPU\n" );
			fanGpu = false;
		}
		if ( !fanGpu )
			RunThreadsBatched( s_nFanEyes, FanOne );
		st.fanPath = fanGpu ? "gpu" : fanFailed ? "cpu-fallback" : "cpu";
		st.fanLaunchFailures = fanFailed ? 1 : 0;
		st.tFan = Plat_FloatTime() - tf;
		if ( !traced.empty() )
		{
			s_FanReplay.clear();
			for ( size_t i = 0; fanGpu && i < traced.size(); i++ )
			{
				if ( VisibleGet( traced[i] ) == WHY_FAN + 1 )
					s_FanReplay.push_back( traced[i] );
			}
			if ( !s_FanReplay.empty() )
				RunThreadsBatched( s_nFanEyes, FanReplayOne );
			std::sort( s_TraceFan.begin(), s_TraceFan.end(), []( const TraceFanRay &a, const TraceFanRay &b ) {
				return a.face != b.face ? a.face < b.face : a.eye != b.eye ? a.eye < b.eye : a.ray < b.ray;
			} );
			for ( size_t i = 0; i < traced.size(); i++ )
			{
				const int f = traced[i];
				if ( out.tier[f] != TIER_VISIBLE || s_Faces[f].model || s_Faces[f].bad )
					continue;
				const long long n = s_TraceFanCount[s_TraceSlot[f]];
				if ( fanGpu && VisibleGet( f ) != WHY_FAN + 1 )
				{
					TraceF( f, "  fan (GPU): did not mark it\n" );
					continue;
				}
				if ( fanGpu )
					TraceF( f, "  fan (GPU): marked it; its rays replayed on the CPU for this log (nothing marked):\n" );
				TraceF( f, "  fan (CPU, %d eyes x %d rays): %lld ray(s) crossed it from eyes whose cluster's PVS holds it, "
						"%lld more from eyes whose PVS does not (not marked)%s\n", s_nFanEyes, opts.fanRays, n,
						s_TraceFanGated[s_TraceSlot[f]], n ? "; the first by eye:" : fanGpu ? " (the GPU's wider margins marked it)" : "" );
				int printed = 0;
				for ( size_t k = 0; k < s_TraceFan.size() && printed < TRACE_PRINT_RAYS; k++ )
				{
					const TraceFanRay &r = s_TraceFan[k];
					if ( r.face != f )
						continue;
					const FanEye &e = s_FanEyes[r.eye];
					const dvec3 o( e.x, e.y, e.z );
					if ( !printed )
					{
						// the witness ray: the eye, and where it crosses the face (a
						// displacement has no one crossing point)
						std::vector<dvec3> path;
						path.push_back( o );
						if ( r.tHit >= 0 )
							path.push_back( o + r.dir * r.tHit );
						TraceSeen( f, "fan", FanTraceInfo( r.eye ), &path );
					}
					printed++;
					TraceEye( f, "fan ray from", "fan eye", FanTraceInfo( r.eye ) );
					// the occluder the ray enters first
					int occ = -1;
					for ( size_t q = 0; q + 1 < s_OccOfs.size(); q++ )
					{
						double tq = RayEnterConvex( o, r.dir, FAN_MAX_T, &s_OccPlanes[s_OccOfs[q]], s_OccOfs[q + 1] - s_OccOfs[q] );
						if ( tq >= 0 && fabs( tq - r.tOcc ) < 1e-9 )
						{
							occ = (int)q;
							break;
						}
					}
					// or the one-way occluder it enters through a drawn side (NearestOccluder)
					int dirOcc = -1;
					for ( size_t q = 0; occ < 0 && q + 1 < s_DirOfs.size(); q++ )
					{
						double tq = RayEnterConvex( o, r.dir, FAN_MAX_T, &s_DirPlanes[s_DirOfs[q]], s_DirOfs[q + 1] - s_DirOfs[q] );
						if ( tq >= 0 && fabs( tq - r.tOcc ) < 1e-9 )
						{
							dirOcc = (int)q;
							break;
						}
					}
					const double tHit = r.tHit >= 0 ? r.tHit : r.tOcc;
					const dvec3 hit = o + r.dir * tHit;
					VisTraceFanRay fr;		// -tracejson: the ray exactly as this log prints it
					fr.face = f;
					fr.ray = r.ray;
					fr.eye = r.eye;
					fr.source = EyeSourceName( e.source );
					fr.cluster = e.cluster;
					fr.sky = e.sky;
					fr.eyePos[0] = e.x;
					fr.eyePos[1] = e.y;
					fr.eyePos[2] = e.z;
					fr.dir = r.dir;
					fr.hasHit = r.tHit >= 0;
					fr.hit = o + r.dir * r.tHit;
					fr.tOcc = r.tOcc;
					out.traceFanRays.push_back( fr );
					TraceF( f, "      ray %d, direction (%.6f %.6f %.6f); first occluder entry at t %.4f (%s %d, %s %d); "
							"crosses the face at t %.4f (%.4f %.4f %.4f), %+.4fu from that entry (marks reach %.2fu past it); "
							"the eye cluster's PVS %s the face\n", r.ray, r.dir.x, r.dir.y, r.dir.z, r.tOcc,
							dirOcc >= 0 ? "one-way occluder" : "occluder", dirOcc >= 0 ? dirOcc : occ,
							occ >= 0 && s_OccSrc[occ] == OCC_SRC_SEAM ? "seam filler" : occ >= 0 && s_OccSrc[occ] < 0 ? "func_brush convex" : "brush",
							dirOcc >= 0 ? s_DirSrc[dirOcc] : occ >= 0 ? ( s_OccSrc[occ] == OCC_SRC_SEAM ? occ : s_OccSrc[occ] < 0 ? -1 - s_OccSrc[occ] : s_OccSrc[occ] ) : -1, tHit, hit.x, hit.y,
							hit.z, tHit - r.tOcc, FAN_PAST,
							!out.pvs || e.cluster < 0 ? "(no PVS row) may hold" : FaceInPvsOf( f, e.cluster ) ? "holds" : "does NOT hold" );
					// TraceSegment's viewer is its second point, and the fan's is the eye
					TraceSegment( f, "face -> eye", hit, o );
				}
			}
		}

		// mirrors: reflective faces still visible, and the eyes in front of each
		// that can see it
		double tm = Plat_FloatTime();
		s_Reflective.clear();
		s_MirrorFace.clear();
		// A displacement with a reflective material is no fog volume: vbsp drops its brush from
		// the world and never gives its face a water leaf (surfaceFogVolumeID -1). The client
		// renders one water reflection per view, about the visible fog volume's surface plane
		// (viewrender.cpp CAboveWaterView), or a func_reflective_glass plane
		// (CReflectiveGlassView), into the one texture every reflective Water material samples
		// in screen space. So a displacement shows the reflection about another surface's
		// plane through its own footprint (#78): which one the engine picks is in the engine
		// binary, so it is a mirror once per plane the engine can reflect about, with its
		// bounds for a window (BwVis_DispMirrorPairs). Those planes (tier A faces' too: the pick follows
		// the eye, not what is drawn): each fog volume's surface, facing up
		// (dleafwaterdata surfaceZ; AdjustView mirrors the view origin's z about it, and
		// CUnderWaterView renders refraction only), the up-facing planes of the other
		// reflective faces (a brush entity's water has no fog volume), and every plane of a
		// brush entity's reflective faces (func_reflective_glass). A world water face's
		// side or underside is no reflection plane.
		std::vector<DPlane> reflPlanes;
		std::vector<DPlane> cand;
		for ( int w = 0; w < numleafwaterdata; w++ )
		{
			DPlane p;
			p.n = dvec3( 0, 0, 1 );
			p.d = dleafwaterdata[w].surfaceZ;
			cand.push_back( p );
		}
		for ( int f = 0; f < nf; f++ )
		{
			const VisFace &vf = s_Faces[f];
			if ( !vf.reflective || vf.disp || vf.bad || vf.w.size() < 3 || ( !vf.model && vf.n.z < 1.0 - 1e-6 ) )
				continue;
			DPlane p;
			p.n = vf.n;
			p.d = vf.d;
			cand.push_back( p );
		}
		for ( size_t c = 0; c < cand.size(); c++ )
		{
			bool dup = false;
			for ( size_t k = 0; k < reflPlanes.size() && !dup; k++ )
				dup = DDot( reflPlanes[k].n, cand[c].n ) > 1.0 - 1e-9 && fabs( reflPlanes[k].d - cand[c].d ) < 1e-3;
			if ( !dup )
				reflPlanes.push_back( cand[c] );
		}
		for ( int f = 0; f < nf; f++ )
		{
			if ( !s_Faces[f].reflective || out.tier[f] == TIER_A || s_Faces[f].w.size() < 3 )
				continue;
			if ( !s_Faces[f].disp )
			{
				s_Reflective.push_back( f );
				s_MirrorFace.push_back( s_Faces[f] );
				continue;
			}
			st.dispMirrors++;
			for ( size_t k = 0; k < reflPlanes.size(); k++ )
			{
				s_Reflective.push_back( f );
				s_MirrorFace.push_back( s_Faces[f] );
				s_MirrorFace.back().n = reflPlanes[k].n;
				s_MirrorFace.back().d = reflPlanes[k].d;
			}
		}
		st.reflectPlanes = (int)reflPlanes.size();
		s_MirrorEyes.assign( s_Reflective.size(), std::vector<dvec3>() );
		s_MirrorIds.assign( s_Reflective.size(), std::vector<long long>() );
		s_MirrorCube.assign( s_Reflective.size(), std::vector<long long>() );
		s_MirrorBare.assign( s_Reflective.size(), 0 );
		s_MirrorCapped.assign( s_Reflective.size(), 0 );
		// The mirrors' status (bare, solid, capped) is worked out from counts alone, before the
		// face pass, for every mirror a face of the face pass lies in front of (MirrorStatusPass);
		// their eyes only when a face still hidden after its own rays needs them (#39 stage B
		// part 2b; before it, #50 set a mirror up in full the first time a face asked, one
		// thread each: 380 s of fightspace3's face pass). The status marks nothing; the only
		// trace is capped_faces, which lists every capped mirror it worked out.
		s_MirrorStatus.assign( s_Reflective.size(), 0 );
		s_MirrorReach.assign( out.pvs ? s_Reflective.size() * s_RowBytes : 0, 0 );
		if ( !s_MirrorReach.empty() )
			RunThreadsBatched( (int)s_Reflective.size(), MirrorReachOne );
		// the faces still hidden, and the faces only cubemap eyes have marked (#149: searched for a player eye)
		s_PassFaces.clear();
		for ( int f = 0; f < nf; f++ )
		{
			if ( !Settled( f ) )
				s_PassFaces.push_back( f );
		}
		st.tMirror = Plat_FloatTime() - tm;

		// The eye tiles the face pass reads (#39), made now that tier A, the fan and the list of
		// faces going to the face pass are known. With vis data that is the tiles of the clusters
		// FacePassEyeClusters names, without it every tile (the buckets are the tiles); no face to
		// test, no tile. The generator's scratch is freed after (TrimEyeScratch). The tiles are
		// made while the occluders and the GPU mesh exist; the face pass would make them on demand
		// otherwise, one thread each.
		double tTiles = Plat_FloatTime();
		PhaseWatch watch;	// the face pass's progress lines (VisPhase), from here to its end
		if ( !s_PassFaces.empty() )
		{
			VisPhase phase( NULL, "face pass: eye tiles (%d faces to test)", (int)s_PassFaces.size() );
			if ( out.pvs )
			{
				std::vector<int> needed;
				FacePassEyeClusters( needed );
				s_pStore->ComputeFor( needed );
			}
			else
				s_pStore->ComputeAll();
			TrimEyeScratch();
		}
		st.tEyeTiles = Plat_FloatTime() - tTiles;
		st.noEyeClusters = (int)s_pStore->BareClusters().size();
		BuildBuckets( out.pvs );

		// every mirror's status the face pass may read, before it (counted in the mirror setup time)
		double tms = Plat_FloatTime();
		MirrorStatusPass();
		st.tMirror += Plat_FloatTime() - tms;
		double tp = Plat_FloatTime();
		for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		{
			s_FaceThreads[t].facesWidened = 0;
			s_FaceThreads[t].spacingMax = 0;
		}
		RunFacePass();
		st.tFace = Plat_FloatTime() - tp;
		// the refinement levels (#39 stage C), on the faces the face pass left hidden; their rays
		// are counted in the totals below, the face sample widening only once (level 0's)
		{
			int widened = 0;
			double spMax = 0;
			for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
			{
				widened += s_FaceThreads[t].facesWidened;
				spMax = MAX( spMax, s_FaceThreads[t].spacingMax );
			}
			RunRefineLevels( eyes, opts, out, traced );
			for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
			{
				s_FaceThreads[t].facesWidened = t ? 0 : widened;
				s_FaceThreads[t].spacingMax = t ? 0 : spMax;
			}
		}

		for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		{
			st.facesWidened += s_FaceThreads[t].facesWidened;
			st.faceSpacingMax = MAX( st.faceSpacingMax, s_FaceThreads[t].spacingMax );
			const VisCounters &c = s_Counters[t];
			st.fanRays += c.rays[0];
			st.faceRays += c.rays[1];
			st.mirrorRays += c.rays[2];
			st.checkSegments += c.check[0];
			st.gpuOnlyBlocked += c.check[1];
			st.cpuOnlyBlocked += c.check[2];
			st.gpuLaunchFailures += c.check[3] + ( t == 0 ? canaryLaunchFailures : 0 );
			st.checkUnexplained += c.check[4];
			st.checkMaxDist = MAX( st.checkMaxDist, c.checkMaxDist );
			st.checkTileDiffer += c.checkTiles;
			st.visibleConfirm += c.confirmHits;	// the fan's -vischeck counters were summed by FanGpu
			st.sweptFaces += c.sweptFaces;
			st.sweptVisible += c.sweptVisible;
			st.sweptMirror += c.sweptMirror;
			st.mirrorRuledOut += c.mirrorRuledOut;
			st.claimedMirrorSweep += c.claimedMirrorSweep;
			st.claimedMirrorSweepCube += c.claimedMirrorSweepCube;
			st.claimedMirrorPicks += c.claimedMirrorPicks;
			st.claimedMirrorPicksCube += c.claimedMirrorPicksCube;
			st.claimedSolidView += c.claimedSolidView;
			st.claimedSolidViewCube += c.claimedSolidViewCube;
			st.sweepEyes += c.sweepEyes;
			st.sweepListed += c.sweepListed;
			st.sweepDropped += c.sweepDropped;
		}
		for ( int f = 0; f < nf; f++ )
			st.cappedFaces += s_FaceCapped[f].load( std::memory_order_relaxed );
		if ( st.gpuLaunchFailures )
		{
			// the batches from the first failure on ran on the CPU; a failed canary launch
			// sends every ray to the CPU, so the counts stay pairs
			st.path = "cpu-fallback";
			if ( st.gpuLaunchFailures > canaryLaunchFailures )
				st.rayUnit = "mixed";
		}
		if ( s_bVisGpu && !s_bVisSim )
			BwOptix_Shutdown();
		// -visgpusim traces its "GPU" segments on the CPU from the same float form the check then traces
		// again, so the two sides are one computation and the counters are always 0: say that, not a comparison
		if ( s_bVisCheck && s_bVisSim )
		{
			Msg( "vis: -vischeck with -visgpusim compares the CPU with itself (%lld segments): nothing to report\n",
				 st.checkSegments );
		}
		else if ( s_bVisCheck )
		{
			Msg( "vis: -vischeck: %lld segments on both paths, %lld blocked only on the GPU, %lld only on the CPU, max "
				 "grazing distance %.6f (float bound %.6f), %lld unexplained; %d tile levels decided differently (the "
				 "CPU's answer kept)\n",
				 st.checkSegments, st.gpuOnlyBlocked, st.cpuOnlyBlocked, st.checkMaxDist, VIS_FLOAT_BOUND,
				 st.checkUnexplained, st.checkTileDiffer );
		}
		if ( s_bVisCheck && !strcmp( st.fanPath, "gpu" ) )
			Msg( "vis: -vischeck fan: %lld rays on both paths, %lld stopped short only on the GPU (max %.4fu); faces marked "
				 "%d only on the GPU, %d only on the CPU (the CPU's marks kept; any only on the CPU fails the run)\n",
				 st.fanCheckRays, st.fanGpuShort, st.fanMaxShort, st.fanGpuOnlyFaces, st.fanCpuOnlyFaces );
		s_bVisGpu = s_bVisCheck = s_bVisSim = false;
		out.cubemapOnly.assign( nf, 0 );
		for ( int f = 0; f < nf; f++ )
		{
			if ( out.tier[f] != TIER_VISIBLE || s_Faces[f].model || s_Faces[f].bad )
				continue;
			int v = VisibleGet( f );
			if ( !v )
			{
				out.tier[f] = TIER_B;
				out.why[f] = WHY_RAYS;
				continue;
			}
			out.why[f] = (unsigned char)( v - 1 );
			// #149: visible, and every eye found to see it was an env_cubemap viewpoint
			if ( !PlayerGet( f ) )
			{
				out.cubemapOnly[f] = 1;
				st.cubemapOnly++;
			}
			st.visibleFan += v - 1 == WHY_FAN;
			st.visibleFace += v - 1 == WHY_RAY;
			st.visibleMirror += v - 1 == WHY_MIRROR;
			st.visibleNoEye += v - 1 == WHY_NOEYE;
			// the faces the PVS hid were counted by tier A (st.solidViewPvs)
			st.solidViewRays += v - 1 == WHY_SOLIDVIEW && !solidKeptA[f];
		}
	}
	else
	{
		for ( int f = 0; f < nf; f++ )
		{
			// a face the PVS hid keeps the reason a solid viewpoint gave it in tier A
			if ( out.tier[f] == TIER_VISIBLE && !s_Faces[f].model && !s_Faces[f].bad && !solidKeptA[f] )
				out.why[f] = WHY_NOTIERB;
		}
		if ( opts.check )
			Warning( "bspwalk: -vischeck did not run: there are no tier B ray passes (-notierb)\n" );
	}

	for ( int f = 0; f < nf; f++ )
	{
		st.tierA += out.tier[f] == TIER_A;
		st.tierB += out.tier[f] == TIER_B;
		st.visible += out.tier[f] == TIER_VISIBLE;
	}
	out.seenFrom.clear();
	out.traceLogs.clear();
	for ( size_t i = 0; i < traced.size(); i++ )
	{
		const int f = traced[i];
		const TraceEyeInfo &e = s_TraceSeen[s_TraceSlot[f]];
		if ( out.tier[f] == TIER_VISIBLE && e.id >= 0 )
		{
			VisSeenFrom w = { f, s_TraceSeenPass[s_TraceSlot[f]], e.id, { e.x, e.y, e.z }, e.cluster,
							  EyeSourceName( e.source ), e.level, e.sky };
			w.path = s_TraceSeenPath[s_TraceSlot[f]];
			out.seenFrom.push_back( w );
		}
		// -tracejson: the face's whole trace text, in the order it is printed below
		out.traceLogs.push_back( std::make_pair( f, s_TraceLog[s_TraceSlot[f]] ) );
		Msg( "trace face %d: tier %s, reason %s\n", f,
			 out.tier[f] == TIER_A ? "A" : out.tier[f] == TIER_B ? "B" : !out.cubemapOnly.empty() && out.cubemapOnly[f] ? "cubemap_only" : "visible",
			 VisReasonName( out.why[f] ) );
		// a line per Msg: tier0's spew buffer is a few KB, and a log past it printed nothing at all
		const std::string &log = s_TraceLog[s_TraceSlot[f]];
		for ( size_t a = 0; a < log.size(); )
		{
			size_t b = log.find( '\n', a );
			b = b == std::string::npos ? log.size() : b + 1;
			Msg( "%s", log.substr( a, b - a ).c_str() );
			a = b;
		}
	}
	st.tTotal = Plat_FloatTime() - t0;
	Msg( "vis: %d faces (%d world, %d brush entity, %d displacement, %d reflective); tier A %d, tier B %d, visible %d%s\n",
		 st.faces, st.worldFaces, st.entityFaces, st.dispFaces, st.reflective, st.tierA, st.tierB, st.visible,
		 out.pvs ? "" : " (no vis data: no tier A)" );
	if ( st.dispMirrors )
		Msg( "vis: %d visible reflective displacement(s), each a mirror about the %d plane(s) the engine may reflect about "
			 "(#78)\n", st.dispMirrors, st.reflectPlanes );
	if ( st.solidEyes )
		Msg( "vis: %d samples of viewpoints in solid kept visible %d faces the PVS hid and %d faces no ray reached "
			 "(solid_view)%s\n", st.solidEyes, st.solidViewPvs, st.solidViewRays, tierB ? "" : " (-notierb: no ray tier)" );
	if ( tierB )
	{
		Msg( "vis: fan on the %s%s, face and mirror passes on the %s%s\n", st.fanPath,
			 !strcmp( st.fanPath, "gpu" ) ? " (OptiX)" : " (reference)", st.path,
			 !strcmp( st.path, "gpu" ) ? " (OptiX)" : " (reference)" );
		// the GPU counts segments launched, the CPU pairs tested up to the first clear one: not comparable
		const char *unit = !strcmp( st.rayUnit, "segments_launched" ) ? "segments launched"
						 : !strcmp( st.rayUnit, "pairs_tested" )      ? "pairs tested"
																	  : "segments launched and pairs tested";
		Msg( "vis: %d occluders, %d one-way (a nodraw side open to the map; %d nodraw sides wholly covered by another brush, "
			 "drawn to the fan), %d solids left out (see-through or all nodraw), "
			 "%d seam fillers (%d contacts, %d reaching past an edge); "
			 "fan %d eyes x %d rays -> %d faces; face %s %lld -> %d, mirror %s %lld -> %d; %d reflective clusters added to tier A\n",
			 st.occluders, st.occludersOneWay, st.occludersOneWayCovered, st.occludersSkipped, st.occludersSeam, st.seamContacts,
			 st.seamExtended,
			 s_nFanEyes, opts.fanRays, st.visibleFan, unit, st.faceRays,
			 st.visibleFace, unit, st.mirrorRays, st.visibleMirror, st.reflectClusters );
		// why the contacts that gave no filler ended (#115): the counts below, with the fillers
		// built above, add up to the contact count
		if ( st.seamContacts > st.occludersSeam )
			Msg( "vis: %d seam contacts gave no filler: %d without a region to fill, %d refused by the column fit "
				 "(%d of them wider than the fit tolerance), %d with a region too small for its inset, %d with too "
				 "few planes, %d not convex\n",
				 st.seamContacts - st.occludersSeam, st.seamNoRegion, st.seamNoFit, st.seamNoFitGap, st.seamNoInset,
				 st.seamFewPlanes, st.seamNoConvex );
		if ( st.mirrorRuledOut )
			Msg( "vis: %lld face-mirror paths not traced: neither the mirror's PVS nor that of an eye that may see it holds the face (#140)\n", st.mirrorRuledOut );
		Msg( "vis: %d of the ray-visible faces first found by the confirmation (every candidate eye with every sample)\n",
			 st.visibleConfirm );
		Msg( "vis: %d faces kept visible with no ray test (%d of the eye clusters the face pass needed hold no eye sample)\n",
			 st.visibleNoEye, st.noEyeClusters );
		Msg( "vis: %d visible faces are cubemap_only: only env_cubemap viewpoints were found to see them (#149)\n",
			 st.cubemapOnly );
		if ( st.facesWidened )
			Warning( "bspwalk: %d faces were sampled coarser than -facespacing %gu (up to %gu; the per-face sample cap)\n",
					 st.facesWidened, opts.faceSpacing, st.faceSpacingMax );
		if ( st.cappedFaces )
			Msg( "vis: %d face(s) (mirrors included) had more than %d candidate eyes: the tiles binned an even share of "
				 "every eye cluster, then %d face(s) the tiles left hidden paired every candidate (%lld eyes) with "
				 "every confirmation sample, and %d of those were seen only that way (%d sweeps through a capped mirror)\n",
				 st.cappedFaces, FACE_MAX_CANDIDATES, st.sweptFaces, st.sweepEyes, st.sweptVisible, st.sweptMirror );
		Msg( "vis: faces a player's by a rule that does not tell whose eye (#177): %d through a capped mirror's sweep "
			 "(%d with a cubemap eye among its candidates), %d by a capped mirror's picks (%d with one); %d by a player's "
			 "viewpoint in solid, and %d more found seen only by env_cubemap viewpoints in solid (cubemap_only unless a "
			 "finer level finds a player eye)\n",
			 st.claimedMirrorSweep, st.claimedMirrorSweepCube, st.claimedMirrorPicks, st.claimedMirrorPicksCube,
			 st.claimedSolidView, st.claimedSolidViewCube );
		if ( st.sweepListed || st.sweepDropped )
			Msg( "vis: sweep kernel (binned tiles, confirmation and candidate sweep): %lld clear pairs listed for the CPU re-check, "
				 "%lld more dropped on the device as surely blocked by a one-way occluder (#141, #176)\n", st.sweepListed,
				 st.sweepDropped );
		if ( s_AuditEvery )
		{
			Msg( "vis: BSPWALK_DROP_AUDIT (#176): %lld of the pairs the sweep filter dropped re-checked on the CPU (about one in %u, "
				 "by hash), %lld free\n", s_AuditChecked.load(), s_AuditEvery, s_AuditFree.load() );
			if ( s_AuditFree.load() )
				Warning( "bspwalk: BSPWALK_DROP_AUDIT: %lld dropped pairs are free on the CPU: the sweep filter's proof is wrong "
						 "(bw_sweepdir.h, #176)\n", s_AuditFree.load() );
		}
	}
	if ( s_PairStatsPairs )
	{
		PairStatsReport( out, nf );
		s_PairStatsPairs.reset();
		s_PairStatsEyes.reset();
		s_PairStatsTraced.reset();
	}
	Msg( "vis timings (s): face clusters %.4f (leaf-less faces %.4f), eye tiles %.3f, tier A %.3f, occluders %.3f, fan %.3f "
		 "(GPU setup %.3f), mirror setup %.3f, face pass %.3f, total %.3f\n", st.tFaceClusters, st.tFaceBounds, st.tEyeTiles,
		 st.tTierA, st.tOccluders, st.tFan, st.tFanSetup, st.tMirror, st.tFace, st.tTotal );

	// Release everything this run left in the file statics, and the pointers to its arguments.
	std::vector<VisFace>().swap( s_Faces );
	std::vector<int>().swap( s_FaceClOfs );
	std::vector<int>().swap( s_FaceCl );
	std::vector<DPlane>().swap( s_OccPlanes );
	std::vector<int>().swap( s_OccOfs );
	std::vector<int>().swap( s_OccSrc );
	std::vector<int>().swap( s_SeamPairs );
	BwOptix_SweepOneWayFree();	// #141: the filter's hulls are this map's
	std::vector<DPlane>().swap( s_DirPlanes );
	std::vector<unsigned char>().swap( s_DirDrawn );
	std::vector<unsigned char>().swap( s_DirFanDrawn );
	SweepDirTablesRelease();
	std::vector<int>().swap( s_DirOfs );
	std::vector<int>().swap( s_DirSrc );
	std::vector<double>().swap( s_DirMargin );
	s_DirBvh = Bvh();
	std::vector<DPlane>().swap( s_RealPlanes );
	std::vector<int>().swap( s_RealOfs );
	std::vector<int>().swap( s_RealSrc );
	std::vector<double>().swap( s_RealMargin );
	s_RealBvh = Bvh();
	std::vector<DPlane>().swap( s_BrushPlanes );
	std::vector<unsigned char>().swap( s_BrushDrawn );
	std::vector<int>().swap( s_BrushOfs );
	std::vector<unsigned char>().swap( s_BrushRun );
	std::vector<int>().swap( s_BrushSrc );
	s_BrushBvh = Bvh();
	std::vector<int>().swap( s_TraceSlot );
	std::vector<std::string>().swap( s_TraceLog );
	std::vector<TraceFanRay>().swap( s_TraceFan );
	std::vector<long long>().swap( s_TraceFanCount );
	std::vector<long long>().swap( s_TraceFanGated );
	std::vector< std::vector<dvec3> >().swap( s_TraceSeenPath );
	std::vector<TraceBrush>().swap( s_TraceBrushes );
	s_OccBvh = Bvh();
	s_FaceBvh = Bvh();
	s_Visible.reset();
	s_Player.reset();
	std::vector<unsigned char>().swap( s_Pvs );
	std::vector<int>().swap( s_BucketOfs );
	std::vector<EyeRun>().swap( s_BucketRuns );
	std::vector<long long>().swap( s_BucketCount );
	std::vector<float>().swap( s_BucketBox );
	std::vector<EyeSample>().swap( s_SolidEyes );
	std::vector< std::vector<long long> >().swap( s_MirrorIds );
	std::vector< std::vector<long long> >().swap( s_MirrorCube );
	s_pStore = NULL;
	std::vector<int>().swap( s_SlabFaces );
	std::vector<unsigned char>().swap( s_SlabMark );
	s_FanEyes = NULL;
	s_nFanEyes = 0;
	std::vector<int>().swap( s_Reflective );
	std::vector<VisFace>().swap( s_MirrorFace );
	std::vector< std::vector<dvec3> >().swap( s_MirrorEyes );
	std::vector< std::vector<int> >().swap( s_SolidSkip );
	std::vector<unsigned char>().swap( s_MirrorBare );
	std::vector<unsigned char>().swap( s_MirrorCapped );
	std::vector<unsigned char>().swap( s_MirrorReach );
	std::vector< std::unique_ptr<MirrorFrontCounts> >().swap( s_FrontCounts );
	std::vector< std::array<unsigned long long, 8> >().swap( s_FrontKeys );
	std::vector<int>().swap( s_PassFaces );
	std::vector<unsigned char>().swap( s_MirrorStatus );
	std::vector< std::atomic<unsigned char> >().swap( s_FaceCapped );
	for ( int t = 0; t <= MAX_TOOL_THREADS; t++ )
		s_FaceThreads[t] = FaceThread();
	s_pEyes = NULL;
	s_pVisOpts = NULL;
	(void)profile;
	(void)graph;
}
