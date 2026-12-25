//========= bspwalk: native BSP walker (docs/bsp_walker_rebuild.md) ==========//
//
// Purpose: Stages 4 and 5 (#14): the eye volume, and face visibility tiered by
//          proof strength.
//
//          Stage 4 (bw_eyes.cpp). Where a player's eye can be, as convex
//          pieces in world space: the free crouch column over each reached
//          walkable polygon (feet up to max_jump_rise, or higher where a fall
//          from a ledge, ladder, seed or teleport arrival can pass over it)
//          moved up by the crouch eye height (and a stand column when the
//          profile needs one, and the dead-eye prism), water and ladder
//          volumes, the kept free arcs, mover ride sweeps, teleport arrivals
//          and the extra viewpoints (env_cubemap, point_camera,
//          point_viewcontrol and its moveto rail, -viewpoint). Flights between
//          already-reached floors are not in it (docs: accepted limitations). With a sky_camera every piece is
//          also mapped into the 3D skybox. Each piece is split down the BSP to
//          the leaves it touches (the eye clusters) and sampled for tier B.
//
//          Stage 5 (bw_vis.cpp). Tier A: a face none of whose leaves is in the
//          PVS of any eye cluster (reflective faces that stay visible add their
//          own clusters). Tier B: the CPU ray reference, an eye-driven fan and a
//          face-driven pass with angular binning and mirrored eyes, against
//          opaque solid brushes only.
//
//=============================================================================//

#ifndef BW_VIS_H
#define BW_VIS_H
#pragma once

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>
#include "bw_walk.h"
#include "bw_arc_types.h"
#include "bw_arcs.h"
#include "bw_cubemap.h"

// What put an eye piece into the volume (JSON "eyes.pieces").
enum EyeSource
{
	EYESRC_NODE = 0,		// free crouch column over a reached node polygon (slides included)
	EYESRC_WATER,			// reached water volume
	EYESRC_LADDER,			// reached ladder segment or ladder brush volume
	EYESRC_ARC,				// a traced free arc (node arc, special launch, trigger target)
	EYESRC_RIDE,			// a mover top swept between two linked poses
	EYESRC_TELEPORT,		// a triggered teleport's destination
	EYESRC_CUBEMAP,			// env_cubemap sample origin (lump 42) that passed the CheckCubemaps rules
	EYESRC_CAMERA,			// point_camera origin
	EYESRC_VIEWCONTROL,		// point_viewcontrol origin
	EYESRC_CLI,				// -viewpoint
	EYESRC_SKYCAMERA,		// sky_camera origin: the 3D skybox pass takes its PVS from there
	EYESRC_SURF,			// the free part of a surf flight off a surf lip (#26)
	EYESRC_COUNT
};
const char *EyeSourceName( int source );
// A camera the engine draws from (cubemap, point_camera, point_viewcontrol, -viewpoint, sky_camera).
bool IsViewpointSource( int source );

enum EyePieceKind
{
	EYE_POINT = 0,
	EYE_SEGMENT,
	EYE_POLY		// convex polyhedron: planes (n . x <= d) and its vertices
};

struct EyePiece
{
	int kind;
	int source;					// EyeSource
	std::vector<DPlane> planes;	// EYE_POLY
	std::vector<dvec3> verts;	// EYE_POLY: vertices; EYE_SEGMENT: the two ends; EYE_POINT: the point
	dvec3 mins, maxs;
	int sky = 0;				// 0: real; k + 1: the copy mapped into skybox k (kept pieces, -dumpobj)
	int viewpoint = -1;			// the camera a viewpoint piece belongs to (-1: not one); viewPart 0 is its
	int viewPart = 0;			// own point, 1 on a point_viewcontrol's rail segments in order
};

// A convex polyhedron from half-spaces (n . x <= d): its vertices and bounds.
// Drops planes that bound nothing. A plane whose own face winding is degenerate is
// still kept when it bounds the vertices' hull and no kept plane is its twin (#160 item 4), which keeps the set from
// describing a larger shape than the vertices where that plane is the bound (a clip
// of the piece, EyePolyClip, rebuilds from the planes alone); a bound an earlier call
// dropped is not recovered, the callers' backstops catch that. False when the set is
// empty or flat.
bool EyePolyFromPlanes( std::vector<DPlane> &planes, EyePiece &out );
// The convex hull of points as an EYE_POLY. False when the points are flat.
bool EyePolyFromPoints( const std::vector<dvec3> &pts, EyePiece &out );
// The part of a polyhedron on the back of (n, d) (n . x <= d). False when empty.
bool EyePolyClip( const EyePiece &in, const dvec3 &n, double d, EyePiece &out );
// EyePolyClip for a part of a piece: false too when the rebuilt part leaves the piece's box (1e-3u),
// which no part of it can. EyePolyClip rebuilds from planes alone, and a piece with no width (two
// planes facing each other on one line) is not bounded along that line by them (#187).
bool EyePolyClipWithin( const EyePiece &in, const dvec3 &n, double d, EyePiece &out );
// poly minus convex polytope q (planes n . x <= d): the convex pieces of poly
// outside q (a peel, one plane of q at a time). Appended to out.
void EyePolySubtract( const EyePiece &poly, const std::vector<DPlane> &q, std::vector<EyePiece> &out );
// The free crouch-feet column over a walkable polygon: the prism from its plane
// up by 'rise' (along z) minus, for every obstacle (each shrunk by 'shrink'),
// the part of the prism at or above some point of the obstacle inside the
// prism (the upward extrusion of obstacle n prism, which is exact because the
// prism is a union of vertical segments from its floor). An obstacle below the
// floor meets the prism nowhere, so it removes nothing. Pieces in feet space.
// Returns 1 when the column was cut into so many pieces that the rest of the
// obstacles were skipped (the pieces then over-reach), else 0.
int FeetColumn( const DWinding &poly, const DPlane &plane, double rise,
				const std::vector<const GrownPolytope *> &obstacles, double shrink, std::vector<EyePiece> &out );

// Eye samples for tier B, in world space (real or skybox-mapped), as the tile sampler makes them
// (the store keeps only the position, the source and the cluster: bw_eyestore.h).
struct EyeSample
{
	float x, y, z;
	int cluster;		// leaf cluster of the point (-1: solid or outside)
	int source;			// EyeSource
	int sky;			// -1: a real eye; k >= 0: the copy in sky camera k's 3D skybox (skyOrigins[k] + eye / skyScales[k])
	double ux, uy, uz;	// the position before rounding to float (the store's unrecorded-cluster rule, #39)
};

// A fan eye (#39): one per -fanspacing cell of each layer (the real eyes, and each sky camera's
// copies with cells 1/scale as wide), taken from the eye pieces sampled at the fan spacing
// (every vertex, a segment's points, the full lattice, no shell): of a cell's candidates the
// first in (x, y, z) order. With vis data a candidate in no cluster is left out.
struct FanEye
{
	float x, y, z;
	int cluster;		// leaf cluster of the point
	int sky;			// as EyeSample::sky
	int source;			// EyeSource
};

// The region of eye piece vertices that bw_vis asks "does it reach in front of this
// face's plane?" (CountCandidates, BareMaySee). A box overstates the reach along any
// direction off the axes: against a wall at 19 degrees to the grid a 400 x 128 region
// reached 13u past the plane it never gets near (d1_trainstation_02 faces 1159/1160,
// #77). So the bound is a k-DOP: the box (the six axis directions, in double) and the
// most d . v over the vertices for REGION_EXTRA more directions (RegionDir). Every
// support value is rounded up, so the hull of the recorded vertices (every piece part's,
// and for a side that does not clip, its vertices and band-edge crossings, which span
// that part; plus the cluster's samples), and so every eye position of the pieces,
// lies inside it.
// The k-DOP still overstates that hull (a cluster's k-DOP was measured 8.9u in front
// of a stair underside whose farthest real vertex was 22u behind it, #155), so beside
// it the eye store keeps each cluster's exact hull as the points themselves
// (EyeStore::PartPoints): the no_eye rules test the k-DOP first, as the cheap bound,
// and the points second (bw_vis.cpp RegionInFront).
enum { REGION_POINTS_HULL = 512, REGION_POINTS_MAX = 4096 };
// One point of a cluster's region point list (MarkRegion records into it, bw_eyes.cpp).
// Past REGION_POINTS_HULL the list is replaced by the vertices of its convex hull plus
// every point outside one of the hull's faces by more than 1e-9 (bw_eyes.cpp
// ReduceRegionPoints: quickhull's epsilon and a sliver's rounding can leave a hull
// inside the set, and the kept violators put those points back). A list no hull
// reduces (a flat or collinear set) is left to grow and the hull is tried again each
// time the list doubles, so a set it keeps failing on costs a bounded number of hull
// builds. A thread's list never gives up: only the merged one does (ReduceRegionPoints
// with 'final'), so a cluster is exact or not whatever the thread count.
void AddRegionPoint( std::vector<dvec3> &pts, const dvec3 &v );
// The reduction step (a thread's list from AddRegionPoint, or with 'final' the merged
// list: the threads' lists in thread order, sorted lexicographically by the caller, so
// the welded result does not depend on the order they came in): nothing under
// REGION_POINTS_HULL points, the hull's vertices and its violators past it, and with
// 'final' 'inexact' set and the list dropped past REGION_POINTS_MAX when no hull
// reduces it: the caller then answers from the k-DOP bound alone (the safe direction,
// more visible).
void ReduceRegionPoints( std::vector<dvec3> &pts, bool &inexact, bool final );
// How far below the true support a reduced set's support may sit: every dropped point
// lies inside every hull face to within 1e-9. Repeated reductions do not add up (each
// later hull holds the earlier one); at a hull edge of dihedral angle t the loss is
// 1e-9 / sin(t / 2), under this while t > about 2e-5 rad (0.001 degree): a sharper
// kink between recorded part vertices could lose up to about 1e-3. The test margin is
// lowered by it (bw_vis.cpp RegionInFront), the safe direction. The points MarkRegion
// receives have already been through the descent's own reduction (bw_eyes.cpp
// ReduceHullPoints, before #155): they define the region for the k-DOP and this set
// alike, so this set is exact to the region the k-DOP bounds, not to a finer one.
static const double HULL_SLACK = 1e-4;
enum { REGION_EXTRA = 28, REGION_DIRS = 6 + REGION_EXTRA };
// Unit direction i: 0..5 are +x -x +y -y +z -z (the box), 6.. the extra ones (the 12 edge
// diagonals, the 8 corner diagonals, 8 more across the xy plane at odd multiples of 22.5).
const dvec3 &RegionDir( int i );

struct EyeBound
{
	dvec3 lo, hi;					// the box
	float h[REGION_EXTRA];			// per extra direction: max d . v, rounded up (-FLT_MAX: no vertex yet)
	bool any;						// at least one vertex (Unbounded() counts)

	EyeBound();						// empty
	void Add( const dvec3 &v );
	void Merge( const EyeBound &o );
	void Unbounded();				// everything: the pieces' region was not recorded
	void AtOrigin();				// the single point (0, 0, 0)
	// An upper bound of n . x over the region, the least the k-DOP gives (a linear program
	// over the directions, never above the box's bound n . (corner of the box). Stops once
	// the bound is <= stopAt (a caller who only compares with stopAt); any value it returns
	// is still an upper bound. 'any' must be set.
	double Support( const dvec3 &n, double stopAt = -1e300 ) const;
	double BoxSupport( const dvec3 &n ) const;	// the box alone
};

class EyeStore;

// -eyeverify at one level (#39 stage D: level 0 and every refinement level up to -eyerefine)
struct EyeVerifyLevel
{
	int level;
	double spacing;			// its real eye spacing
	int tiles;				// tiles checked (every tile of the eye set)
	long long samples;		// their samples
	int differ;				// tiles whose samples differ from the brute-force set
	int rule;				// tiles whose cluster rule fails
	long long unplaced;		// samples in no eye cluster, rounded or not (TileSampleCluster; with vis data no eyes, #143)
	bool listMiss;			// a sample outside its cluster's tile list
};

struct EyeVolume
{
	std::vector<unsigned char> clusters;		// eye clusters (real and skybox-mapped): 1 per cluster
	std::vector<unsigned char> pieceClusters;	// the clusters the eye pieces touch, real and skybox-mapped
												// ('clusters' as merged from the threads)
	std::shared_ptr<EyeStore> store;			// tier B eye set, made tile by tile on demand (#39, bw_eyestore.h):
												// layer (real, then sky camera 0, 1, ...), tile x, tile y, then in
												// each tile by cluster and (x, y, z). Holds the region of each cluster
												// the face pass reads (the bound of its pieces' parts and samples, and
												// their exact point hull, #155) and the bare ones among them
	std::vector<EyeSample> solidEyes;			// real (not skybox-mapped) viewpoint samples in a solid leaf, in the
												// eye set's order, one per point (bw_vis s_SolidEyes)
	std::vector<FanEye> fanEyes;				// the fan's eyes, by layer and fan cell
	std::vector<EyePiece> keep;					// every piece, when kept for -dumpobj
	int pieces[EYESRC_COUNT];
	int mappedPieces;							// skybox copies
	int numClusters;							// clusters in the BSP's vis data (0: no vis)
	int eyeClusters;							// clusters set in 'clusters'
	int viewpoints;								// extra viewpoints added
	EyeBound all;								// bound of every eye piece (the region checked once without vis data);
												// all.any false: no piece
	bool sky;									// a sky_camera was found
	dvec3 skyOrigin;							// the first sky_camera (JSON)
	double skyScale;
	std::vector<dvec3> skyOrigins;				// every sky_camera: each maps every piece
	std::vector<double> skyScales;
	std::vector< std::pair<int, dvec3> > solidViews;	// viewpoints with a sample in a solid leaf, one per
												// camera: source and its first such sample, sorted (JSON
												// eyes.solid_viewpoints and solid_eye, the warning; the
												// engine draws every cluster from there, and bw_vis keeps the
												// faces those samples see visible, WHY_SOLIDVIEW)
	CubemapReport cubemaps;						// the verdict on every env_cubemap (bw_cubemap.h)
	double spacing;								// sample spacing in use (EyeOptions::spacing, as asked: nothing widens it)
	long long pathChords;						// arc and surf-flight chords made (pieces[arc] + pieces[surf], less push volumes)
	long long pathParts;						// their parts kept outside every real poly piece (#39)
	double pathLength, pathLengthKept;			// units: of the chords, of the kept parts
	bool shell;									// the shell rule was in force (spacing <= EYE_SHELL_MAX_SPACING)
	int tiles;									// tiles in the eye set (every layer)
	double tBuild;
	bool verified;								// -eyeverify ran (VerifyEyeTiles)
	int verifyTiles;							// ... tiles it checked
	long long verifySamples;					// ... their samples
	int verifyDiffer;							// ... tiles whose samples differ from the brute-force set, every level
	std::vector<EyeVerifyLevel> verifyLevels;	// ... per level, 0 to -eyerefine
	int keepSolids;								// occluder solids of the shell's keep rule (#39 stage D)
	double tKeepSolids;							// ... seconds to build them

	EyeVolume() : mappedPieces( 0 ), numClusters( 0 ), eyeClusters( 0 ), viewpoints( 0 ), sky( false ),
				  skyOrigin( 0, 0, 0 ), skyScale( 16 ), spacing( 16 ), pathChords( 0 ), pathParts( 0 ),
				  pathLength( 0 ), pathLengthKept( 0 ), shell( false ), tiles( 0 ), tBuild( 0 ), verified( false ),
				  verifyTiles( 0 ), verifySamples( 0 ), verifyDiffer( 0 ), keepSolids( 0 ), tKeepSolids( 0 )
	{
		memset( pieces, 0, sizeof( pieces ) );
	}
};

struct EyeOptions
{
	double spacing;						// tier B sample spacing (units): used as asked, nothing widens it
	bool keepPieces;					// keep every piece (for -dumpobj)
	double fanSpacing;					// VisOptions::fanSpacing: the fan eyes' cell (EyeVolume::fanEyes)
	double cacheMB;						// -eyecache: the eye store's byte budget in MB (a target: tiles in use stay)
	std::vector<dvec3> viewpoints;		// -viewpoint
	std::vector<dvec3> traceEyes;		// -traceeye: print the piece (and node) that emits a sample at each point
	CubemapOptions cubemaps;			// which env_cubemaps may be viewpoints

	EyeOptions() : spacing( 8 ), keepPieces( false ), fanSpacing( 64 ), cacheMB( 4096 ) {}
};

// -tracejson: one -traceeye piece as -traceeye names it on the console (bw_eyes.cpp
// TraceEyePiece), with the traced point's index among the command line's
// -traceeye points. The piece pass runs on many threads, so the records are
// gathered under a mutex and sorted before they are read.
struct EyeTracePiece
{
	int point;					// index into EyeOptions::traceEyes
	int source;					// EyeSource
	int node;					// a node or ride piece: its walk node, else -1
	int kind;					// EyePieceKind
	std::vector<dvec3> verts;
	dvec3 mins, maxs;
};
// Turn the recording of those records on (before BuildEyeVolume), and read them
// back sorted by (point, source, node, kind, then vertex coordinates).
void BwVis_SetTraceEyePieces( bool on );
void BwVis_GetTraceEyePieces( std::vector<EyeTracePiece> &out );

// Stage 4. Needs a flooded graph (FloodWalkGraph). The eye store it leaves reads the world, the
// profile, the graph and the options until FreeEyeVolume.
void BuildEyeVolume( const CollisionWorld &world, const PlayerProfile &profile, const WalkGraph &graph,
					 const EyeOptions &opts, EyeVolume &eyes );
// The eye store and what its tiles are made from (#39): after the last reader of the eye set.
void FreeEyeVolume( EyeVolume &eyes );
// -eyeverify (#39): every tile made as the store makes it and again from every piece with no
// spatial index must match, each tile's cluster rule must hold, and the tile of every sample must
// be in its cluster's list; at level 0 and at every refinement level up to 'levels' (-eyerefine),
// each at its own spacing with the keep rule in both (#39 stage D). It makes every tile, so it is
// the complete check of the tile lists and of the tiles. False on a mismatch; the counts are left in
// EyeVolume::verified and the verify fields.
bool VerifyEyeTiles( EyeVolume &eyes, int levels );
// The eye store's generation stats, a line after the visibility stage (what that stage made; it
// makes nothing itself).
void PrintEyeStoreStats( const EyeVolume &eyes );
// Frees the tile generator's scratch (it comes back on the next tile made). Main thread,
// while no tile is being made: after a bulk pass over the tiles.
void TrimEyeScratch();
// The leaf of a point (world BSP), and the clusters a piece touches (bits set
// in 'clusters', sized to the vis cluster count). Main or worker threads.
int PointLeaf( const dvec3 &p );
// Returns 1 when the piece touched a leaf with a cluster, | 2 when it touched a
// leaf without one (solid or outside the map).
int PieceClusters( const EyePiece &piece, std::vector<unsigned char> &clusters );
// Tier B samples of a piece (bw_eyes.cpp SamplePiece), exposed for -selftest.
void SampleEyePiece( const EyePiece &p, double spacing, std::vector<EyeSample> &out );
// Maps a piece into the 3D skybox: x -> origin + x / scale.
void SkyMapPiece( const EyePiece &in, const dvec3 &origin, double scale, EyePiece &out );

// Tier B tiles (#39). The samples are made one XY tile at a time: a square of
// EYE_TILE real units (EYE_TILE / scale in a sky camera's copy), tile index
// floor(x / side), floor(y / side) of the sample's float position. A lattice
// height inside the eye volume is dropped when the shell rule is on (EyeShellOn) and
// each of the 8 lattice lines around it holds it strictly inside one of its merged
// spans (the shell rule): a sight line to it leaves the volume through a shell sample
// within about a step. That holds only while nothing opaque stands inside the volume, so a
// height within one lattice step of an occluder solid's surface, inside or outside it, is
// never dropped (the keep rule's skin, #39 stage D; bw_eyes.cpp EyeOccluders).
#define EYE_TILE				256.0
#define EYE_SHELL_MAX_SPACING	16.0
// The one shell decision (#39): on when the real spacing of the level making the tile (its
// own: the base spacing at level 0, base / 2^k at refinement level k; never the sky layer's
// step) is at most EYE_SHELL_MAX_SPACING. Level 0 at 24u is a full lattice and its 12u level a shell.
inline bool EyeShellOn( double realSpacing )
{
	return realSpacing <= EYE_SHELL_MAX_SPACING;
}
// -eyerefine (#39 stage C): at most this many refinement levels, each at half the spacing of the
// one before (the faces still hidden after the face pass get finer eyes).
#define EYE_MAX_REFINE			4
// The tier B samples of 'pieces' (one layer: real, or every piece mapped into one
// skybox) whose float (x, y) lie in [x0, x1) x [y0, y1), sorted by (x, y, z) and
// deduplicated as an eye store tile is (#39). 'spacing' is the layer's lattice step and
// 'scale' the layer's (1 for the real layer, the sky camera's scale for its copy): the
// shell rule is EyeShellOn( spacing * scale ), the tile's own real spacing, as the
// generator decides it. 'sky' the samples' sky field. 'pieces' must hold every piece that reaches the rectangle grown by two
// lattice steps. 'coarser' > 0: the tile as refinement level 'coarser' over a base spacing
// of 2^coarser x 'spacing' makes it: each poly also gets the under-cover chords of the
// spacings 2, 4, ... 2^coarser x 'spacing' (#39 stage C). The sampler bw_eyes builds every
// tile with, less the cluster rule; exposed for -selftest. 'occluders' (or NULL): convex solids
// (planes n . x <= d) for the shell's keep rule (#39 stage D: a lattice height within a lattice
// step of one's surface, inside or out, is never dropped); '*occKept' gets the heights that rule
// kept and the shell rule drops.
void SampleEyeTile( const std::vector<EyePiece> &pieces, double spacing, double scale, int sky, double x0, double y0,
					double x1, double y1, std::vector<EyeSample> &out, int coarser = 0,
					const std::vector< std::vector<DPlane> > *occluders = NULL, long long *occKept = NULL );
// The parts of the path chord a -> b outside every EYE_POLY of 'polys' (each
// grown by EYE_TOUCH), as pairs of ends; parts shorter than EYE_SPLIT_EPS left
// out, a chord no piece reaches kept whole (#39). Exposed for -selftest.
void ClipEyeChord( const dvec3 &a, const dvec3 &b, const std::vector<EyePiece> &polys, std::vector<dvec3> &parts );

//-----------------------------------------------------------------------------
// Stage 5
//-----------------------------------------------------------------------------
enum FaceTier
{
	TIER_VISIBLE = 0,
	TIER_B,				// ray-sampled hidden
	TIER_A				// PVS-proven hidden
};

// Bounds of the user-settable tier B options (bspwalk.cpp clamps to them).
// Face candidates are capped at 65536 (bw_vis.cpp), so 256 bins per axis (65536
// bins) already take every candidate. The doubled bin levels stop at 1024 bins
// per axis whatever the level count; the level bound keeps the loop short.
#define VIS_MAX_BINS			256
#define VIS_MAX_BIN_LEVELS		8
// -facespacing: at most the design's 4u (a coarser lattice can step over a thin
// sight line); the floor keeps a typo from asking for billions of samples (a face
// is capped at 2^18 samples by widening the grid anyway).
#define VIS_MAX_FACE_SPACING	4.0
#define VIS_MIN_FACE_SPACING	0.25
// -fanspacing floor: a fan cell key packs 21 bits per axis around a 2^20 offset,
// so a cell must be at least 16384 / 2^20 = 1/64u wide; a skybox copy's cells
// shrink by its sky camera's scale, and 1u stays clear of that below scale 64. A
// larger scale only merges fan cells (fewer fan eyes; the ray passes still decide).
#define VIS_MIN_FAN_SPACING		1.0
// The confirmation (#25, exhaustive since #196): before a face the tiles left hidden can be tier B,
// every candidate eye is paired with every confirmation sample of the face. The first
// VIS_CONFIRM_FIRST of a face's samples in the confirmation order (BwVis_ConfirmOrder) are paired
// with every eye before the rest are: an order only, so that a face some eye sees usually stops
// early; no verdict depends on it.
#define VIS_CONFIRM_FIRST	24

struct VisOptions
{
	bool tierB;			// run the ray passes (-notierb: everything not tier A is visible)
	int fanRays;		// rays per fan eye
	double fanSpacing;	// fan eyes: one sample per this cell (units)
	double faceSpacing;	// face samples at most this far apart (units, default 4; the command line clamps it to
						// VIS_MIN_FACE_SPACING .. VIS_MAX_FACE_SPACING: a
						// larger value samples faces more coarsely and can hide a face a finer grid finds
						// visible; a face too big for FACE_MAX_SAMPLES gets a doubled grid anyway)
	int bins;			// angular bins per axis of the octahedral map (bins^2 eyes at most per sample tile)
						// (1 .. VIS_MAX_BINS: more bins than the face candidate cap changes nothing)
	int binLevels;		// a tile with no clear ray retries at 2x, 4x, ... the bins over untried eyes
						// (1 .. VIS_MAX_BIN_LEVELS)
	bool cpuOnly;		// -cpuvis: never try the GPU for the fan, face and mirror passes
	bool check;			// -vischeck: trace those passes on both paths, follow the CPU, report disagreements
						// beyond float rounding (not with gpuSim: there is no second path to compare)
	bool gpuSim;		// -visgpusim: the GPU path's batching, each segment traced on the CPU in double
	std::vector<int> traceFaces;	// -traceface: print which pass marked these faces, with the eye and ray
									// (fan rays and face-pass pairs only on the CPU paths: -cpuvis)
	int eyeRefine;		// -eyerefine: refinement levels for the faces the face pass left hidden, each at half
						// the eye spacing of the one before (0 .. EYE_MAX_REFINE; 0 off), #39 stage C
	double eyeCacheMB;	// a refinement level's eye store cache budget (EyeOptions::cacheMB)

	VisOptions(): tierB( true ), fanRays( 1024 ), fanSpacing( 64 ), faceSpacing( 4 ), bins( 32 ), binLevels( 2 ),
				   cpuOnly( false ), check( false ), gpuSim( false ), eyeRefine( 2 ), eyeCacheMB( 4096 ) {}
};

// One refinement level that ran (#39 stage C): the JSON's vis.refine entry and its console line.
struct VisRefineLevel
{
	int level;
	double spacing;				// its real eye spacing
	bool shell;					// the shell rule was on at that spacing (EyeShellOn)
	int facesIn;				// faces still hidden when it started
	int facesSeen;				// ... it found visible
	int clustersNeeded;			// eye clusters its face pass read
	int tilesGenerated;			// its tiles made (each once)
	long long samples;			// their samples
	long long unrecorded;		// their samples given the cluster of their unrounded position (EyeStoreStats)
	long long unplaced;			// ... in no eye cluster, rounded or not
	std::vector<long long> occKept;	// per layer (real, each sky camera): lattice heights the shell's keep rule kept
	double seconds;
};

struct VisStats
{
	int faces;
	int worldFaces, entityFaces, dispFaces, badFaces;
	int tierA, tierB, visible;
	int reflective;					// reflective faces (water shader, func_reflective_glass)
	int reflectClusters;			// clusters tier A added for visible reflective faces
	int dispMirrors, reflectPlanes;	// visible reflective displacements, each a mirror per reflection plane (#78)
	int occluders;					// opaque solid brushes
	int occludersSkipped;			// solid brushes left out: see-through material or contents, or every side nodraw
	int occludersOneWay;			// opaque world brushes with a nodraw side open to the map: they block only a
									// segment that enters through a drawn side from open space (#77)
	int occludersOneWayCovered;		// their nodraw sides one opaque brush wholly covers: drawn to the fan
	int seamContacts;				// pairs of two-sided occluders with opposite sides on one plane (#33, #40)
	int occludersSeam;				// seam fillers made for them (the rest could not be proven inside solid)
	int seamExtended;				// ... of which reach past an edge where a third brush continues the solid
	// Why a seam contact gave no filler (#115), one reason per contact: the deepest point the proof
	// reached, in BuildSeamFiller's own order and then the caller's ConvexFromPlanes. The reasons
	// are exhaustive, so seamNoRegion + seamNoFit + seamNoInset + seamFewPlanes + seamNoConvex +
	// occludersSeam == seamContacts. seamNoFitGap is not another reason but a subset of seamNoFit.
	int seamNoRegion;				// ... no region to fill at any half-thickness: both brushes' column
									// lines clip the contact plane to fewer than 3 points or under 1e-9 area
	int seamNoFit;					// ... a region at some thickness, and SeamColumnFits (SEAM_TOL) refused
									// every pass that had one
	int seamNoFitGap;				// ... of those, the gap between the two sides past SEAM_TOL: SEAM_GAP
									// admitted a contact wider than the tolerance the fit test works with
	int seamNoInset;				// ... the region, inset OCC_SHRINK + SEAM_SLACK, came out empty
	int seamFewPlanes;				// ... the plane list had fewer than the 5 a prism needs
	int seamNoConvex;				// ... ConvexFromPlanes failed on the plane list BuildSeamFiller returned
	int faceNoLeaf;					// world faces in no leaf list (leaves from their bounds)
	long long fanRays, faceRays, mirrorRays;
	const char *rayUnit;			// what faceRays and mirrorRays count: "segments_launched" on the GPU paths
									// (a mirror pair is two), "pairs_tested" on the CPU path (tests up to the
									// first clear one), "mixed" after a GPU fall-back. Not comparable across them.
	const char *path;				// face / mirror passes: "gpu", "cpu" (-cpuvis, or no GPU path), "gpusim"
									// (-visgpusim) or "cpu-fallback" (the GPU path was rejected or a launch failed)
	bool tierBRan;					// the ray passes ran (false: -notierb)
	int meshTris;					// occluder triangles on the GPU
	long long gpuLaunchFailures;	// face / mirror launches that failed (the canary's included): that batch and
									// every later one ran on the CPU
	int fanLaunchFailures;			// 1 when the GPU fan's setup or a launch failed and the CPU fan ran instead
	long long checkSegments, gpuOnlyBlocked, cpuOnlyBlocked;	// -vischeck, per segment
	long long checkUnexplained;		// -vischeck: disagreements beyond VIS_FLOAT_BOUND (exit 1)
	double checkMaxDist;			// -vischeck: largest grazing distance of a disagreement
	int checkTileDiffer;			// -vischeck: tile levels whose any-free outcome differs
	const char *fanPath;			// fan pass: "gpu", "cpu" (-cpuvis, -visgpusim, or no GPU path) or "cpu-fallback"
									// (the GPU fan failed to set up or launch; the CPU fan ran instead)
	long long fanMeshTris;			// GPU fan: occluder plus face slab triangles
	int fanDegenerate;				// GPU fan: faces no slab can be built for, marked without a ray
	int fanPlates;					// GPU fan: zero-area faces tested as plates (unbounded crossing region)
	int fanEyeInSlab;				// GPU fan: faces whose slab may hold a fan eye, marked without a ray
	long long fanCheckRays;			// -vischeck: fan rays traced on both paths
	long long fanGpuShort;			// -vischeck: rays whose GPU occluder distance is shorter than the CPU's
	double fanMaxShort;				// -vischeck: the largest such shortfall (units)
	int fanGpuOnlyFaces, fanCpuOnlyFaces;	// -vischeck: faces only the GPU fan / only the CPU fan marks (the latter exit 1)
	int visibleFan, visibleFace, visibleMirror;
	int cubemapOnly;				// visible faces no player eye was found to see, only env_cubemap viewpoints (#149;
									// VisResult::cubemapOnly): a part of 'visible', not of the other counts' sum
	int visibleConfirm;			// of visibleFace + visibleMirror: the first clear ray came from the confirmation pass
	int visibleNoEye;				// kept visible with no ray test (WHY_NOEYE)
	int noEyeClusters;				// eye clusters the pieces touch that hold no eye sample, among those the face pass needed
	int solidEyes;					// real (not skybox-mapped) viewpoint samples in a solid leaf: they keep the faces
									// they see visible (WHY_SOLIDVIEW); counted under -notierb too
	int solidViewPvs;				// faces the PVS hid that tier A kept visible: a solid viewpoint sample sees them
	int solidViewRays;				// faces tier A did not hide (in the PVS of the eye clusters, the clusters tier A
									// added for reflective faces included) that no ray from an eye cluster reached
									// and the face pass kept visible (WHY_SOLIDVIEW): a solid viewpoint sample sees
									// them, directly or through a mirror
	int facesWidened;				// faces sampled coarser than faceSpacing (the per-face sample cap)
	double faceSpacingMax;			// the widest spacing any face used (0: none widened)
	int cappedFaces;				// faces (mirrors included) whose candidate eyes passed the cap (65536, bw_vis.cpp): the
									// tiles bin a thinned set, then every candidate is swept (sweptFaces). A mirror counts
									// when its status was worked out (every mirror a face of the face pass lies in front of)
	int sweptFaces;					// faces the tiles left hidden whose candidates (or a mirror's) were all paired with
									// every confirmation sample (bw_vis.cpp RunSweep, block by block; SweepThroughMirror)
	int sweptVisible;				// ... of which the sweep found a clear ray: the thinned set alone would have hidden them
	long long mirrorRuledOut;		// (face, mirror) paths, over the refinement levels, the PVS ruled out (bw_vis.cpp MirrorRuledOut)
	int sweptMirror;				// sweeps through a capped mirror (one per face and mirror; bw_vis.cpp SweepThroughMirror)
	// #177: faces the face pass marked a player's by a rule that does not tell whose eye saw them
	// (bw_vis.cpp FaceMirrorOne): through a capped mirror's sweep (claimedMirrorSweep), by a capped
	// mirror's thinned picks (claimedMirrorPicks, the binned set), by a viewpoint in solid
	// (claimedSolidView, WHY_SOLIDVIEW: the player viewpoints there, every source but an
	// env_cubemap's). The two mirror *Cube ones: those whose mirror has a cubemap
	// eye among its thinned picks. claimedMirrorPicksCube is an upper bound of the finds a cubemap
	// eye made (the tiles pair picks only; a pick that never reached this face is counted too);
	// claimedMirrorSweepCube is no bound (the sweep pairs candidates that are not picks as well).
	// claimedSolidViewCube (#177 item 2): the faces the same solid block found seen only by
	// env_cubemap viewpoints in solid and left without the player mark: they end cubemap_only
	// unless a finer level finds a player eye for them, so this is an upper bound of those (a
	// "cannot tell" verdict counts there too).
	int claimedMirrorSweep, claimedMirrorSweepCube;
	int claimedMirrorPicks, claimedMirrorPicksCube;
	int claimedSolidView, claimedSolidViewCube;
	long long sweepEyes;			// eyes the candidate sweeps paired, and the kept eyes of a capped-mirror sweep's paired runs
	long long sweepListed;			// clear pairs the sweep kernel listed for the CPU re-check (#114; stage D's too, #176)
	long long sweepDropped;			// ... and those its one-way filter dropped as surely blocked instead (#141)
	double tFaceClusters;			// BuildFaceClusters, all of it
	double tFaceBounds;				// ... of which the faces with no leaf listing them (their bounds -> clusters)
	double tTierA, tOccluders, tFan, tMirror, tFace, tTotal;	// tOccluders: the occluder build alone; tMirror: the
																// mirror list and the mirror status pass before the face pass
	double tFanSetup;				// GPU fan: meshes and upload (inside tFan)
	double tEyeTiles;				// the eye tiles of the clusters the face pass reads made, and those clusters' facts (#39)

	VisStats()
	{
		memset( this, 0, sizeof( *this ) );
		path = "cpu";
		fanPath = "cpu";
		rayUnit = "pairs_tested";
	}
};

// -traceface (#85): an eye sample that sees a traced visible face, and the pass that found it
// ("fan", "face pass", "mirror pass"); written as the face's "seen_from" in the JSON. For a GPU
// verdict it is the first clear pair of the CPU replay, which need not be the ray the GPU found.
struct VisSeenFrom
{
	int face;
	const char *pass;
	long long eye;		// pass "fan": the index in EyeVolume::fanEyes; otherwise the eye sample's id
	float origin[3];
	int cluster;
	const char *source;	// EyeSourceName
	int level;			// the refinement level whose eye set holds the eye (0: the eye set's; eye ids are per level)
	int sky;			// -1: a real eye; k >= 0: the copy in sky camera k's 3D skybox (-tracejson)
	std::vector<dvec3> path;	// -tracejson: the witness ray's points, from the eye to the point on
								// the face (a mirrored path carries the mirror point too)
};

// -tracejson: one fan ray of a traced face's log, as the log prints it (the fan
// printing loop records the TRACE_PRINT_RAYS rays of each face, in its order).
struct VisTraceFanRay
{
	int face;
	int ray;			// the ray's index in its eye's fan
	long long eye;		// the fan eye's index in EyeVolume::fanEyes
	const char *source;	// EyeSourceName
	int cluster, sky;
	float eyePos[3];
	dvec3 dir;
	bool hasHit;		// the ray crosses the face at one point (a displacement: it does not)
	dvec3 hit;			// eye + dir * tHit
	double tOcc;		// the first occluder entry along the ray
};

struct VisResult
{
	std::vector<unsigned char> tier;	// per face
	std::vector<unsigned char> why;		// per face: VisReason
	// per face, 1 for a TIER_VISIBLE face that only env_cubemap viewpoints were found to see (#149; the
	// JSON's tier "cubemap_only"): a cubemap's view is a reflection's capture, never shown to the
	// player as it is, so lmoptimizer may give the face less lightmap. Any other eye (a player's, a
	// point_camera's, a point_viewcontrol's) or a rule that keeps a face visible untested (no_eye,
	// a thinned candidate list) leaves it 0; solid_view leaves it 0 when a player's viewpoint in
	// solid saw the face and 1 when only env_cubemap ones did (#177 item 2). Empty under -notierb.
	std::vector<unsigned char> cubemapOnly;
	bool pvs;							// the BSP has vis data (tier A ran)
	VisStats stats;
	std::vector<VisSeenFrom> seenFrom;	// -traceface: per traced visible face whose eye was named
	std::vector<VisRefineLevel> refine;	// the refinement levels that ran, in order (#39 stage C)
	std::vector< std::pair<int, std::string> > traceLogs;	// -tracejson: per traced face, its whole
															// trace text in the order it is printed
	std::vector<VisTraceFanRay> traceFanRays;	// -tracejson: the printed fan rays, in print order

	VisResult() : pvs( false ) {}
};

enum VisReason
{
	WHY_PVS = 0,		// tier A: no leaf in any eye cluster's PVS
	WHY_RAYS,			// tier B: every sampled ray blocked
	WHY_FAN,			// visible: hit by an eye fan ray
	WHY_RAY,			// visible: a clear face-to-eye ray
	WHY_MIRROR,			// visible: a clear ray through a reflective face
	WHY_ENTITY,			// visible: a brush entity face (not evaluated)
	WHY_NOTIERB,		// visible: in the PVS and -notierb
	WHY_BADLUMP,		// visible: the face's lump data is out of range (not evaluated)
	WHY_NOEYE,			// visible: kept visible because no ray test is possible (set in bw_vis.cpp's face pass):
						//  - the face has no sample point, or
						//  - it is in the PVS of a bare eye cluster (an eye piece cluster that holds no eye
						//    sample: the lattice missed it; with no vis data any bare cluster counts) and part
						//    of that cluster's eye region is in front of its plane (its k-DOP bound says so
						//    and its exact point hull, the recorded piece-part vertices, does too; a cluster
						//    whose point hull is inexact answers from the bound alone: #155), or
						//  - it is in the PVS of an eye cluster whose samples all lie behind it while that
						//    cluster's eye region reaches in front the same way (without vis data: no eye in
						//    front while the region bound of all pieces reaches it). The face's own rays are
						//    traced first and only a face they leave hidden takes this verdict, and only at
						//    the last refinement level: an earlier level leaves it hidden for the next
						//    level's finer eyes to test again (#155), or
						//  - a visible reflective face R it shows in (part of it lies in front of R) meets
						//    any of the conditions just above.
	WHY_SOLIDVIEW,		// visible: a viewpoint sample in a solid leaf (cluster -1: the engine draws every cluster
						//  from it) sees the face: it lies in front of it (any such sample for a two-sided face
						//  or a displacement) and a segment from it to one of the face's samples is clear of the
						//  occluders, skipping those that hold it and those entered from a solid leaf (the
						//  engine draws a brush side only toward open leaves); or
						//  it sees the face through a visible reflective face R it lies in front of, by the
						//  mirrored path (SolidSeesFace). Kept by tier A (the direct test) and by the face pass
						//  (both) when no ray from an eye cluster reached the face, and when it cannot tell (no
						//  face samples, or past SOLID_MAX_PAIRS segments) (#76).
	WHY_COUNT
};
const char *VisReasonName( int why );

void RunVisibility( const CollisionWorld &world, const PlayerProfile &profile, const WalkGraph &graph,
					const EyeVolume &eyes, const VisOptions &opts, VisResult &out );

// -vischeck: a GPU / CPU disagreement whose grazing distance is at most this is
// float rounding of the mesh and the ray, the same bound as -arccheck.
#define VIS_FLOAT_BOUND	ARC_FLOAT_BOUND

// A straight sight segment in double: the form the CPU tracer takes.
struct VisSegment
{
	dvec3 a, b;
};

// GPU face / mirror ray encoding (bw_vis.cpp), exposed for -selftest. A straight
// segment a -> b is launched as a zero-gravity arc of the arc kernel: o = a,
// v = b - a, dg0 = -gravity, tEnd = 1, one chord, mesh BW_MESH_VIS. 'gravity'
// must be the float later passed to BwOptix_TraceArcs; it cancels exactly. The
// endpoints are rounded to float here, so a GPU answer can differ from the
// double trace (SegmentCrossesConvex) for a segment grazing an occluder.
void BwVis_EncodeSegment( BwArc &out, const dvec3 &a, const dvec3 &b, float gravity );
// The confirmation's order (#196; bw_vis.cpp ConfirmPairs and the sweep kernel in bw_arcs.cu, which
// must agree): a permutation of the nS confirmation samples 0 .. nS - 1, in 'order', every sample
// exactly once. Its first 'first' entries (MIN( VIS_CONFIRM_FIRST, nS )) are spread evenly over the
// list (sample floor( (2j + 1) nS / (2 first) ) for j < first), the rest follow in ascending order.
// The sweep kernel's slot of a face starts with its samples in this order (BwVis_SweepPlaceSample).
void BwVis_ConfirmOrder( size_t nS, std::vector<int> &order, size_t &first );
// Every (eye, confirmation sample) pair of a confirmation, in its order: the places [0, first) of
// 'order' with eyes 0 .. eyes - 1, then passEnd(), then the places [first, nS) with every eye, then
// passEnd() again (when the second part is not empty). pair( i, k ) gets eye i and sample order[j];
// true from pair or passEnd stops the walk (a clear pair: the face is seen) and is returned. A false
// return means every eyes x nS pair was handed to 'pair'. ConfirmPairs and -selftest both walk it.
template <class Pair, class PassEnd>
inline bool BwVis_ConfirmEach( size_t eyes, const int *order, size_t first, size_t nS, Pair &&pair, PassEnd &&passEnd )
{
	for ( int part = 0; part < 2; part++ )
	{
		const size_t j0 = part ? first : 0, j1 = part ? nS : first;
		if ( j0 >= j1 )
			continue;
		for ( size_t i = 0; i < eyes; i++ )
		{
			for ( size_t j = j0; j < j1; j++ )
			{
				if ( pair( i, (size_t)order[j] ) )
					return true;
			}
		}
		if ( passEnd() )
			return true;
	}
	return false;
}
// Traces segs against the BW_MESH_VIS mesh in one launch (BwOptix_Init and
// BwOptix_BuildMesh( BW_MESH_VIS, ... ) first), serialized with the face pass's
// own launches. blocked[i] = 1 when segment i hits the mesh. False when the
// launch fails (blocked is then meaningless). RunVisibility's own known-answer
// check of the GPU path goes through this.
bool BwVis_TraceSegmentsGpu( const std::vector<VisSegment> &segs, float gravity, std::vector<unsigned char> &blocked );
// A displacement mirror's window (#78) for face sample sp, reflected path crossing the
// reflection plane at q (mirEye: the mirrored eye, realEye: the real one), the
// displacement's render triangles stood in for by mins .. maxs grown by tol: pair 0 when
// the real eye's ray through q meets the bounds, a further pair when the segment
// sp -> mirEye does. Each pair is a sample leg and an eye leg (legs[2k], legs[2k + 1]),
// any pair with both clear a path. Returns the pairs (0: no window), -1 for a window with
// nothing to trace. Exposed for -selftest.
int BwVis_DispMirrorPairs( const dvec3 &mins, const dvec3 &maxs, double tol, const dvec3 &sp, const dvec3 &q,
						   const dvec3 &mirEye, const dvec3 &realEye, VisSegment legs[4] );
// -selftest (#140): the window sweep through a capped face mirror (bw_vis.cpp MirrorWindowSweep, the
// code SweepThroughWindow runs, with its count cache MirrorFrontCountsOf) on synthetic float eye
// runs in tiles and buckets, against the old sweep that paired every kept eye: level and tilted
// mirrors, faces that cull or not, samples grazing the mirror, and single eyes whose pairs cross
// the plane just inside and outside MIRROR_TOL past an edge. Per scene the pairs in the window
// (rank, sample, eye id; every confirm sample with every kept eye, #196) must be the same in the same order, and no tile pinned while they
// are paired. ConfirmPairs and TestPair need the traced world, so the pairs stop at TestPair's
// window test (MirrorPairInWindow, its expressions). Returns the scenes that differ; skipped: runs
// left unpaired before the last paired one (their kept eyes still counted for the ranks), all: of
// them those whose box keeps every eye, counted: those counted eye by eye, fronted: those that take
// the mirror's count; known: those that take the face's known count (each scene is swept a second
// time with the counts the mirror count pass makes, #140, and the count cache the first sweep filled);
// boxPassed: paired runs passed unpinned because no chunk box of theirs pairs; paired: pairs in the
// window; eyesOut: kept eyes of paired runs left unpaired by a chunk's box (EYE_BOX_CHUNK and the
// 1024-eye chunks) or MirrorEyeMayPass; chunksOut: chunks of paired runs their box took without pairing
// (each must be > 0 for the test to cover its branches); linScenes: the scenes whose window test was
// the linear one (MirrorLinSetup), the others' the hull test.
int BwVis_MirrorWindowSelftest( long long &skipped, long long &all, long long &counted, long long &fronted, long long &known,
								long long &boxPassed, long long &paired, long long &eyesOut, long long &chunksOut, int &linScenes );

// A world brush that blocks sight: CONTENTS_SOLID without WINDOW / GRATE / TRANSLUCENT /
// water contents (bw_vis.cpp; bw_cubemap.cpp uses it for its rays).
bool OpaqueSolid( int brush );
// Every solid the tier B occluders are made of (bw_vis.cpp BuildOccluders; the eye shell's keep rule,
// #39 stage D, reads the same set): the opaque solid world brushes, each with 'oneWay' set when a
// nodraw side of it is open to the map (#77), and the world-like func_brush (src -1 - its
// CollisionWorld convex index; a world brush's src is its brush index), in that order, each with its
// real (unshrunk) shape. Returns the solids the rules leave out (see-through or all nodraw).
int BwVis_OccluderSolids( const CollisionWorld &world, const std::function<void( const ConvexShape &shape, int src, bool oneWay )> &fn );

// Ray helpers (bw_vis.cpp), exposed for -selftest.
// Does the open segment a -> b pass through the interior of the convex
// polytope (planes n . x <= d, already shrunk by the caller)? Touching is free.
bool SegmentCrossesConvex( const dvec3 &a, const dvec3 &b, const DPlane *planes, int numPlanes );
// The reflection of e in the plane (n, d).
dvec3 MirrorPoint( const dvec3 &e, const dvec3 &n, double d );

// Occluders are shrunk by this (the safe direction: more is visible).
static const double OCC_SHRINK = 1.0 / 32.0;
// The GPU fan's occluder meshes are shrunk this much more (bw_vis.cpp: float rounding
// there can then only mark more).
static const double FAN_GPU_SHRINK = 1.0 / 32.0;

// What a contact that gave no plane list ended on (#115), one reason per contact, in
// BuildSeamFiller's own order. noFitGap is a subset of noFit, not another reason. The caller
// adds its own reason (ConvexFromPlanes failing on a returned list, VisStats::seamNoConvex):
// these four, that one and the fillers built are the contact count.
struct SeamNoFill
{
	int noRegion;		// no region to fill at any half-thickness (the sides' overlap is empty)
	int noFit;			// a region at some thickness, and SeamColumnFits refused every pass that had one
	int noFitGap;		// ... of those, the gap between the two sides past SEAM_TOL
	int noInset;		// the region, inset OCC_SHRINK + SEAM_SLACK, came out empty
	int fewPlanes;		// the plane list had fewer than the 5 a prism needs

	SeamNoFill()
	{
		memset( this, 0, sizeof( *this ) );
	}
};

// Seam fillers (#33, #40; bw_vis.cpp, the rule they keep is there), exposed for -selftest: for
// the real (unshrunk) occluders 'shapes', appends to 'fillers' the convexes (planes n . x <= d,
// used as they are, not shrunk again) that close the slot their OCC_SHRINK copies leave where
// two of them meet on a plane. Returns the contacts found (pairs of opposite sides on one
// plane); *pExtended, when given, gets how many fillers reach past an edge of their contact,
// *pPairs the two shapes (indices into 'shapes') each filler joins, two ints per filler, and
// *pNoFill the reasons the other contacts gave none (#115).
int BwVis_SeamFillers( const std::vector<ConvexShape> &shapes, std::vector< std::vector<DPlane> > &fillers, int *pExtended,
					   std::vector<int> *pPairs = NULL, SeamNoFill *pNoFill = NULL );

// The seam fillers a viewpoint in solid (#76) skips besides the occluders that hold it ('skip'):
// filler i is occluder first + i and joins occluders pairs[2i] and pairs[2i + 1]; every filler
// that joins a skipped occluder is appended to 'skip' (its half inside that brush would block a
// view the skip lets through).
void BwVis_SeamSkips( const std::vector<int> &pairs, int first, std::vector<int> &skip );

// Viewpoints in solid (#76), exposed for -selftest. A camera in a solid leaf sees
// through every brush side that faces another solid leaf (vbsp draws a side only
// toward open leaves) and through the occluders that hold it.
struct FaceSample
{
	dvec3 p;		// lifted off the face
	dvec3 n;		// the surface normal there
};
// The sweep kernel's slot of a face's samples (__raygen__sweep reads a launch's ray r as place
// rayBase + r, #196): place j < nS holds sample order[j] of the confirmation order (BwVis_ConfirmOrder
// over the face's nS samples). Stage D's slot goes on (#176): place nS + k holds sample tiles[k].second
// of the face's tile order, so a binned tile, tiles[a .. b), is the places nS + a .. nS + b - 1.
inline size_t BwVis_SweepTilePlace( size_t nS, size_t k )
{
	return nS + k;
}
inline int BwVis_SweepPlaceSample( size_t place, const std::vector<int> &order, const std::vector< std::pair<long long, int> > &tiles )
{
	return place < order.size() ? order[place] : tiles[place - order.size()].second;
}
// That slot's upload (BwOptix_SweepSamples): p xyz, n xyz per place. 'tiles' empty: the confirmation
// order only (the candidate sweep's slots).
void BwVis_SweepSlotSamples( const std::vector<FaceSample> &samples, const std::vector<int> &order,
							 const std::vector< std::pair<long long, int> > &tiles, std::vector<double> &out );
// One launch of BwVis_SweepRange: the eyes idx[at, at + eyes) with the slot's places [place, place + places).
struct BwSweepLaunch
{
	size_t at, eyes, place, places;
	bool clear;						// some pair is clear (listing: and not dropped by the one-way filter)
	bool overflow;					// listing: more clear pairs than the list holds, and the list is empty
	unsigned long long dropped;		// listing: pairs the one-way filter dropped (#141)

	// A listed pair of this launch (the audit's bit ignored): the eye idx[i] and the slot's place p.
	void Decode( unsigned long long pair, size_t &i, size_t &p ) const
	{
		pair &= ~BW_SWEEP_AUDIT_BIT;
		i = at + (size_t)( pair / (unsigned long long)places );
		p = place + (size_t)( pair % (unsigned long long)places );
	}
};
enum
{
	BW_SWEEP_ALL,		// every pair launched
	BW_SWEEP_STOPPED,	// 'launched' stopped it
	BW_SWEEP_FAILED		// a launch failed: the pairs from there on are untested
};
// The sweep kernel over the places [place0, place1) of 'slot' with the eyes idx[0, n) (indices into the
// slot's own eyes, BwOptix_SweepSlotEyes, else the block's), cut into launches of at most maxPairs
// pairs: a range of places by a piece of the eyes, every pair in exactly one. With 'list' a launch
// lists its clear pairs there (BwSweepLaunch::Decode). 'launched' runs after each and returns true to
// stop. Takes s_GpuMutex per launch. -selftest drives it too.
int BwVis_SweepRange( int iThread, int slot, const unsigned int *idx, size_t n, size_t place0, size_t place1, size_t maxPairs,
					  bool twoSided, unsigned long long key, std::vector<unsigned long long> *list,
					  const std::function<bool( const BwSweepLaunch & )> &launched );
typedef bool ( *BwSolidAtFn )( const dvec3 &p, void *ctx );					// does p lie in a solid leaf?
typedef bool ( *BwSolidBlockedFn )( const dvec3 &v, const dvec3 &p, void *ctx );	// is viewer v -> p blocked?
struct BwSolidMirror
{
	dvec3 n;			// the mirror's plane (n . x = d), its front side +n
	double d;
	const DWinding *w;	// its polygon (CCW about n)
	double tol;			// how far outside the polygon Q may lie
};
// Does the convex occluder (planes n . x <= d, shrunk by OCC_SHRINK) block the
// segment from viewer v to p? Only when the segment crosses it and enters it, coming
// from v, from an open leaf: the leaf is probed OCC_SHRINK outside the real side
// (at most 1u back along a grazing segment); a viewer inside it probes its own point.
bool BwVis_SolidEntryBlocks( const dvec3 &v, const dvec3 &p, const DPlane *planes, int numPlanes, BwSolidAtFn solidAt,
							 void *ctx );
// BwVis_SolidEntryBlocks over the occluders listed in cand (occluder o is planes[ofs[o]]
// up to planes[ofs[o + 1]]), less those in skip (the ones that hold the camera).
bool BwVis_SolidSegmentBlocked( const dvec3 &v, const dvec3 &p, const DPlane *planes, const int *ofs, const int *cand,
								int numCand, const std::vector<int> &skip, BwSolidAtFn solidAt, void *ctx );
// Does camera cam see the face (plane fn . x = fd, front side +fn; twoSided: no
// back-face culls) at one of its samples? Directly when mirror is NULL, else by the
// path sample -> Q -> cam with Q on the mirror's plane inside its polygon (the camera
// must be in front of the mirror: the caller checks). Every segment goes through
// blocked( viewer, target ): the camera to a sample or Q, and Q to a sample. pairs
// counts the face samples tried (a mirrored sample's two legs count once); past maxPairs it gives up and answers true.
bool BwVis_SolidCamSees( const dvec3 &cam, const dvec3 &fn, double fd, bool twoSided, const FaceSample *samples,
						 int numSamples, const BwSolidMirror *mirror, BwSolidBlockedFn blocked, void *ctx, long long &pairs,
						 long long maxPairs );
// #141 selftest (bw_selftest.cpp TestSweepDir): the one-way occluder and brush tables built from the
// BSP lumps the caller filled (dbrushes, dbrushsides, dplanes, texinfo, numbrushes; dnodes, dleafs and
// dmodels[0] for the leaves) by the builders BuildOccluders uses, 'brushes' as the world's brushes
// and 'oneWay' as its one-way occluders, then the sure sides as SweepDirSetup works them out and the
// filter's data in the layout the kernel reads. False when a brush does not close. Then
// BwVis_SweepDirTestBlocks is DirSegmentBlocks( v, p, o ) and BwVis_SweepDirTestBlocked is
// DirBlocked( v, p, fast ) on those tables (viewer v; 'fast' its #176 fast path, BwSweepDirSure first);
// BwVis_SweepDirTestEnd releases them.
struct BwSweepOneWay;
bool BwVis_SweepDirTestBegin( const std::vector<int> &brushes, const std::vector<int> &oneWay, BwSweepOneWay &dir );
bool BwVis_SweepDirTestBlocks( const dvec3 &v, const dvec3 &p, int o );
bool BwVis_SweepDirTestBlocked( const dvec3 &v, const dvec3 &p, bool fast = false );
void BwVis_SweepDirTestEnd();
// Unit direction i of n on a Fibonacci sphere.
dvec3 FibonacciDir( int i, int n );
// Octahedral bin of a unit direction, 0 .. bins * bins - 1.
int OctBin( const dvec3 &dir, int bins );
// Thins a face's candidate eyes to at most 'cap'. The eyes are listed cluster by cluster:
// runStart[i] is where the i-th non-empty cluster's run begins (ascending, runs end where
// the next begins). Every cluster keeps at least one eye (while there are no more clusters
// than 'cap'; past that an even subset of the clusters keeps one each), and the rest of the
// budget is shared out evenly: a cluster with fewer eyes than its share keeps them all and
// the others split what is left. Within a cluster the kept eyes are evenly spaced in
// list order. Order is kept; nothing happens when the eyes already fit.
void CapCandidateEyes( std::vector<int> &eyes, const std::vector<int> &runStart, int cap );

#endif // BW_VIS_H
