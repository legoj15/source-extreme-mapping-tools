//========= bspwalk: native BSP walker (docs/bsp_walker_rebuild.md) ==========//
//
// Purpose: Stage 4 (#14), the eye volume. See bw_vis.h for the parts and
//          docs/bsp_walker_rebuild.md ("How #14 visibility works") for why each
//          holds every eye position the walker models (the reached nodes'
//          columns, raised by the fall columns, water, ladders, push volumes,
//          traced arcs, rides, teleports, the viewpoints). What it does not
//          model is listed there under "Accepted limitations (visibility)".
//
//=============================================================================//

#include "cmdlib.h"
#include "bsplib.h"
#include "threads.h"
#include "tier0/platform.h"
#include "bw_vis.h"
#include "bw_hash.h"
#include "bw_util.h"
#include "bw_eyestore.h"

#include <algorithm>
#include <atomic>
#include <float.h>
#include <limits.h>
#include <math.h>
#include <memory>
#include <mutex>
#include <string.h>

// Winding helpers: the same base size and chop epsilon as bw_grow.cpp.
static const double EYE_BASE_HALFSIZE = 131072.0;
static const double EYE_CHOP_EPS = 1e-9;
// Vertices closer than this are one.
static const double EYE_WELD = 1e-7;
// A plane separates two convexes when every vertex of one is at least this far
// outside it (strictly outside). A convex that only touches the plane (within
// this) is not separated by it and goes on to the exact clip, where touching
// removes nothing.
static const double EYE_TOUCH = 1e-6;
// BSP descent: a piece goes down one side of a node plane only when it is at
// least this far clear of the plane; nearer, each side gets the part of it
// within this of its half-space, so a piece part within rounding of a plane is
// never discarded.
static const double EYE_SPLIT_EPS = 1e-4;
static const double EYE_PI = 3.14159265358979323846;

// #160 item 4: how many dropped bounding planes EyePolyFromPlanes put back (a plane
// whose own winding was degenerate but that bounds the vertex hull) and how often the
// callers' sliver backstops fired (EyePolyClipWithin refusals, FeetColumn re-bounds
// and drops). Those paths run on the piece pass's worker threads, so these are
// atomics (relaxed: counts only), reset and printed per eye volume built.
static std::atomic<long long> s_EyePolyKept, s_EyeClipRefused, s_EyeFeetRebound, s_EyeFeetDropped;

const char *EyeSourceName( int source )
{
	static const char *s_Names[EYESRC_COUNT] = { "node", "water", "ladder", "arc", "ride", "teleport", "cubemap",
												 "point_camera", "point_viewcontrol", "cli", "sky_camera", "surf" };
	return ( source >= 0 && source < EYESRC_COUNT ) ? s_Names[source] : "?";
}

static void PieceBounds( EyePiece &p )
{
	p.mins = dvec3( 1e300, 1e300, 1e300 );
	p.maxs = dvec3( -1e300, -1e300, -1e300 );
	for ( size_t i = 0; i < p.verts.size(); i++ )
	{
		p.mins = DMin( p.mins, p.verts[i] );
		p.maxs = DMax( p.maxs, p.verts[i] );
	}
}

static void AddWelded( std::vector<dvec3> &verts, const dvec3 &v )
{
	for ( size_t i = 0; i < verts.size(); i++ )
	{
		dvec3 d = verts[i] - v;
		if ( fabs( d.x ) <= EYE_WELD && fabs( d.y ) <= EYE_WELD && fabs( d.z ) <= EYE_WELD )
			return;
	}
	verts.push_back( v );
}

// A plane whose own winding came back degenerate is dropped by EyePolyFromPlanes even
// when it bounds the piece's vertex hull, and without it the plane set can describe a
// larger shape than the vertices, so a later clip of the piece (EyePolyClip rebuilds
// from the planes alone) runs out far past them (#137: 44,000u; #187: 4,300u). A
// dropped plane that some welded vertex lies on (within EYE_WELD) and that holds every
// vertex on its inner side supports the hull, so it is one of its bounds: it goes back
// into 'kept' unless a plane already there is its twin. Keeping an input plane is
// always safe (the piece is the intersection of the input planes); it only takes the
// described shape back toward that intersection, whose corners the vertices are, and
// keeping one that was not needed costs a plane, nothing else.
// Twins are judged where it matters, at the vertices: the same facing (the cosine
// between the normals over 1 - 1e-9; the planes come from the BSP with normals a little
// off unit length, so the dot is divided by both lengths, and so are the distances) and
// the two planes within EYE_CHOP_EPS of each other at every vertex. Raw plane distances are not comparable between normals of different lengths
// (hence the division) nor between directions up to 4.5e-5 radians apart (hence the
// vertices), and a twin that is looser than the dropped plane must not stand in for it:
// of two twins the tighter (the one whose largest vertex distance is greater) is the
// one that stays, so candidates go tightest first and a candidate is passed over only
// for a twin at least as tight. Returns how many planes it added.
// This closes the sets whose bound was dropped in this call, not every loose set: a
// bound that an earlier call of a clip chain dropped is no longer among the planes, and
// the callers' backstops (EyePolyClipWithin's box check, FeetColumn's re-bound) still
// catch the runaway clip of such a set.
static int KeepSupportingPlanes( const std::vector<DPlane> &dropped, const std::vector<dvec3> &verts, std::vector<DPlane> &kept )
{
	std::vector<std::pair<double, size_t> > support;	// largest vertex distance over the normal's length, index in 'dropped'
	for ( size_t k = 0; k < dropped.size(); k++ )
	{
		const DPlane &p = dropped[k];
		double gap = -1e300;
		for ( size_t v = 0; v < verts.size() && gap <= EYE_WELD; v++ )
			gap = MAX( gap, DDot( p.n, verts[v] ) - p.d );
		const double lp = DLength( p.n );
		if ( gap <= EYE_WELD && gap >= -EYE_WELD && lp > 1e-12 )
			support.push_back( std::make_pair( gap / lp, k ) );
	}
	if ( support.size() > 1 )
		std::stable_sort( support.begin(), support.end(),
						  []( const std::pair<double, size_t> &a, const std::pair<double, size_t> &b ) { return a.first > b.first; } );
	int added = 0;
	for ( size_t s = 0; s < support.size(); s++ )
	{
		const DPlane &p = dropped[support[s].second];
		const double lp = DLength( p.n );
		const double gap = support[s].first;
		bool twin = false;
		for ( size_t q = 0; q < kept.size() && !twin; q++ )
		{
			const double lq = DLength( kept[q].n );
			if ( DDot( p.n, kept[q].n ) <= ( 1.0 - 1e-9 ) * lp * lq )
				continue;
			bool close = true;
			double qgap = -1e300;
			for ( size_t v = 0; v < verts.size() && close; v++ )
			{
				const double dp = ( DDot( p.n, verts[v] ) - p.d ) / lp, dq = ( DDot( kept[q].n, verts[v] ) - kept[q].d ) / lq;
				close = fabs( dp - dq ) <= EYE_CHOP_EPS;
				qgap = MAX( qgap, dq );
			}
			twin = close && gap <= qgap;
		}
		if ( !twin )
		{
			kept.push_back( p );
			added++;
		}
	}
	return added;
}

bool EyePolyFromPlanes( std::vector<DPlane> &planes, EyePiece &out )
{
	out.kind = EYE_POLY;
	out.verts.clear();
	std::vector<DPlane> kept, degenerate;
	kept.reserve( planes.size() );
	DWinding w;
	int n = (int)planes.size();
	int faces = 0;
	for ( int i = 0; i < n; i++ )
	{
		DBaseWindingForPlane( planes[i].n, planes[i].d, EYE_BASE_HALFSIZE, w );
		for ( int j = 0; j < n && !w.empty(); j++ )
		{
			if ( j == i )
				continue;
			// a later plane with the same facing that w lies on (within the
			// chop epsilon) is a duplicate of this one: it does not chop this
			// face away. The later plane's own face lies on this plane, so
			// this plane chops it to nothing (DChopWindingInPlace empties a
			// winding with no point in front) and it is dropped: one copy stays.
			// Chopping both would drop both and leave the piece open there.
			if ( j > i && DDot( planes[i].n, planes[j].n ) > 0 )
			{
				bool on = true;
				for ( size_t k = 0; k < w.size() && on; k++ )
					on = fabs( DDot( planes[j].n, w[k] ) - planes[j].d ) <= EYE_CHOP_EPS;
				if ( on )
					continue;
			}
			DChopWindingInPlace( w, -planes[j].n, -planes[j].d, EYE_CHOP_EPS );
		}
		// a plane that bounds anything stays, however small its face: dropping
		// the sides of a sliver would leave an unbounded slab
		if ( w.size() < 3 )
		{
			// its own face winding is degenerate; it may still bound the vertex
			// hull (a sliver's side), which KeepSupportingPlanes decides below
			degenerate.push_back( planes[i] );
			continue;
		}
		kept.push_back( planes[i] );
		faces += DWindingArea( w ) >= 1e-9;
		for ( size_t k = 0; k < w.size(); k++ )
			AddWelded( out.verts, w[k] );
	}
	PieceBounds( out );
	// open (a vertex out at the base winding) or flat: no piece
	bool open = false;
	for ( int a = 0; a < 3 && !out.verts.empty(); a++ )
		open = open || out.maxs[a] - out.mins[a] > EYE_BASE_HALFSIZE * 0.5;
	if ( faces < 4 || out.verts.size() < 4 || open )
	{
		out.verts.clear();
		out.planes.clear();
		return false;
	}
	// each winding above was chopped by every input plane, so the vertices lie inside
	// them (but for a split point the chop moved off its own face, #198); the planes of dropped windings that the vertices agree with within EYE_WELD
	// go back in (KeepSupportingPlanes). Other loose sets are left to the callers'
	// backstops (EyePolyClipWithin, FeetColumn). Counted per call, speculative calls too.
	const int nKept = KeepSupportingPlanes( degenerate, out.verts, kept );
	if ( nKept )
		s_EyePolyKept.fetch_add( nKept, std::memory_order_relaxed );
	out.planes.swap( kept );
	return true;
}

bool EyePolyFromPoints( const std::vector<dvec3> &pts, EyePiece &out )
{
	ConvexShape s;
	if ( !ConvexFromPoints( pts.data(), (int)pts.size(), s ) )
		return false;
	out.kind = EYE_POLY;
	out.planes.resize( s.faces.size() );
	for ( size_t f = 0; f < s.faces.size(); f++ )
	{
		out.planes[f].n = s.faceNormals[f];
		// the most outward vertex of the face, so float-flat faces stay outside
		double d = -1e300;
		for ( size_t k = 0; k < s.faces[f].size(); k++ )
			d = MAX( d, DDot( s.faceNormals[f], s.verts[s.faces[f][k]] ) );
		out.planes[f].d = d;
	}
	out.verts = s.verts;
	PieceBounds( out );
	return out.planes.size() >= 4;
}

bool EyePolyClip( const EyePiece &in, const dvec3 &n, double d, EyePiece &out )
{
	std::vector<DPlane> planes( in.planes );
	DPlane p;
	p.n = n;
	p.d = d;
	planes.push_back( p );
	out.source = in.source;
	return EyePolyFromPlanes( planes, out );
}

bool EyePolyClipWithin( const EyePiece &in, const dvec3 &n, double d, EyePiece &out )
{
	if ( !EyePolyClip( in, n, d, out ) )
		return false;
	const double tol = 1e-3;
	for ( int a = 0; a < 3; a++ )
	{
		if ( out.mins[a] < in.mins[a] - tol || out.maxs[a] > in.maxs[a] + tol )
		{
			s_EyeClipRefused.fetch_add( 1, std::memory_order_relaxed );
			return false;
		}
	}
	return true;
}

// Every vertex of 'verts' has n . x - d >= EYE_TOUCH: all strictly outside the
// half-space n . x <= d. A set that touches the plane is not all outside.
static bool AllOutside( const std::vector<dvec3> &verts, const dvec3 &n, double d )
{
	for ( size_t i = 0; i < verts.size(); i++ )
	{
		if ( DDot( n, verts[i] ) < d + EYE_TOUCH )
			return false;
	}
	return true;
}

static bool AllInside( const std::vector<dvec3> &verts, const dvec3 &n, double d )
{
	for ( size_t i = 0; i < verts.size(); i++ )
	{
		if ( DDot( n, verts[i] ) > d + EYE_TOUCH )
			return false;
	}
	return true;
}

void EyePolySubtract( const EyePiece &poly, const std::vector<DPlane> &q, std::vector<EyePiece> &out )
{
	// a separating plane of q: poly is entirely outside it
	for ( size_t k = 0; k < q.size(); k++ )
	{
		if ( AllOutside( poly.verts, q[k].n, q[k].d ) )
		{
			out.push_back( poly );
			return;
		}
	}
	EyePiece cur = poly, front, back;
	for ( size_t k = 0; k < q.size(); k++ )
	{
		if ( AllInside( cur.verts, q[k].n, q[k].d ) )
			continue;	// no part of cur in front of this plane
		if ( EyePolyClip( cur, -q[k].n, -q[k].d, front ) )
			out.push_back( front );
		if ( !EyePolyClip( cur, q[k].n, q[k].d, back ) )
			return;
		cur.planes.swap( back.planes );
		cur.verts.swap( back.verts );
		cur.mins = back.mins;
		cur.maxs = back.maxs;
	}
	// what is left lies inside q
}

// Do the shrunk polytope q and the convex piece p overlap with positive depth?
// A plane of either that has the other entirely outside separates them.
static bool MayOverlap( const GrownPolytope &q, double shrink, const EyePiece &p )
{
	if ( q.maxs.x < p.mins.x || q.mins.x > p.maxs.x || q.maxs.y < p.mins.y || q.mins.y > p.maxs.y ||
		 q.maxs.z < p.mins.z || q.mins.z > p.maxs.z )
		return false;
	for ( size_t k = 0; k < q.planes.size(); k++ )
	{
		if ( AllOutside( p.verts, q.planes[k].n, q.planes[k].d - shrink ) )
			return false;
	}
	// q's own vertices are outside its shrunk self, so they bound it from outside
	for ( size_t k = 0; k < p.planes.size(); k++ )
	{
		if ( AllOutside( q.verts, p.planes[k].n, p.planes[k].d ) )
			return false;
	}
	return true;
}

// A column cut into more pieces than this keeps the rest unclipped: that only
// over-reaches (eyes inside obstacles), and bounds the work per node.
static const size_t FEET_MAX_PIECES = 4096;

// Is the box of 'p' inside the box of 'prism', grown by 'tol'?
static bool InsideBox( const EyePiece &p, const EyePiece &prism, double tol )
{
	return p.mins.x >= prism.mins.x - tol && p.maxs.x <= prism.maxs.x + tol && p.mins.y >= prism.mins.y - tol &&
		   p.maxs.y <= prism.maxs.y + tol && p.mins.z >= prism.mins.z - tol && p.maxs.z <= prism.maxs.z + tol;
}

int FeetColumn( const DWinding &poly, const DPlane &plane, double rise,
				const std::vector<const GrownPolytope *> &obstacles, double shrink, std::vector<EyePiece> &out )
{
	int n = (int)poly.size();
	if ( n < 3 || !( plane.n.z > 0 ) )
		return 0;
	dvec3 c( 0, 0, 0 );
	for ( int i = 0; i < n; i++ )
		c += poly[i];
	c = c * ( 1.0 / n );

	std::vector<DPlane> planes;
	for ( int i = 0; i < n; i++ )
	{
		const dvec3 &a = poly[i];
		const dvec3 &b = poly[( i + 1 ) % n];
		dvec3 e = b - a;
		DPlane p;
		p.n = dvec3( e.y, -e.x, 0 );
		if ( DNormalize( p.n ) < 1e-12 )
			continue;
		p.d = DDot( p.n, a );
		if ( DDot( p.n, c ) > p.d )
		{
			p.n = -p.n;
			p.d = -p.d;
		}
		planes.push_back( p );
	}
	DPlane bottom, top;
	bottom.n = -plane.n;
	bottom.d = -plane.d;
	top.n = plane.n;
	top.d = plane.d + rise * plane.n.z;
	planes.push_back( bottom );
	planes.push_back( top );

	EyePiece prism;
	prism.source = EYESRC_NODE;
	if ( !EyePolyFromPlanes( planes, prism ) )
		return 0;
	// A near-zero-area sliver's side planes meet at slivers of angles, and the
	// prism can come back thousands of units long (d1_trainstation_02 node 51038,
	// #77). A prism is never wider than its floor: past the polygon's XY box it is
	// no piece, and the caller's sliver path (corner segments) covers the node.
	double pminx = poly[0].x, pmaxx = poly[0].x, pminy = poly[0].y, pmaxy = poly[0].y;
	for ( int i = 1; i < n; i++ )
	{
		pminx = MIN( pminx, poly[i].x );
		pmaxx = MAX( pmaxx, poly[i].x );
		pminy = MIN( pminy, poly[i].y );
		pmaxy = MAX( pmaxy, poly[i].y );
	}
	const double PRISM_BOX_TOL = 0.01;
	if ( prism.mins.x < pminx - PRISM_BOX_TOL || prism.maxs.x > pmaxx + PRISM_BOX_TOL || prism.mins.y < pminy - PRISM_BOX_TOL ||
		 prism.maxs.y > pmaxy + PRISM_BOX_TOL )
		return 0;

	std::vector<EyePiece> pieces( 1, prism ), next;
	std::vector<DPlane> both;
	std::vector<dvec3> ext;
	EyePiece meet, extr;
	double H = rise + 1.0;
	int capped = 0;
	for ( size_t o = 0; o < obstacles.size() && !pieces.empty(); o++ )
	{
		if ( pieces.size() > FEET_MAX_PIECES )
		{
			capped = 1;
			break;
		}
		const GrownPolytope &q = *obstacles[o];
		if ( !MayOverlap( q, shrink, prism ) )
			continue;
		both = prism.planes;
		for ( size_t k = 0; k < q.planes.size(); k++ )
		{
			DPlane s = q.planes[k];
			s.d -= shrink;
			both.push_back( s );
		}
		if ( !EyePolyFromPlanes( both, meet ) )
			continue;	// they only touch
		// the part of the prism at or above the obstacle: the upward extrusion of
		// (obstacle n prism), here up past the prism's top
		ext = meet.verts;
		for ( size_t k = 0; k < meet.verts.size(); k++ )
			ext.push_back( meet.verts[k] + dvec3( 0, 0, H ) );
		if ( !EyePolyFromPoints( ext, extr ) )
			continue;
		next.clear();
		for ( size_t p = 0; p < pieces.size(); p++ )
			EyePolySubtract( pieces[p], extr.planes, next );
		// Every piece is part of the prism, so its box lies inside the prism's. One that
		// does not is a numeric runaway (#137): two near-coincident planes of the
		// obstacle's extrusion leave a sliver slab, EyePolyFromPlanes drops a side plane
		// of the slab when it finds that face empty, and the next clip runs the slab out
		// thousands of units past the node (d1_trainstation_02 node 10554 to y -11602,
		// fightspace3 up to 44,000u). Cut it back to
		// the prism: a thin slab inside the prism only adds eyes (the safe
		// direction), and one with no volume left inside the prism is dropped (the callers
		// cover a column with no piece).
		size_t kept = 0;
		for ( size_t p = 0; p < next.size(); p++ )
		{
			if ( !InsideBox( next[p], prism, PRISM_BOX_TOL ) )
			{
				s_EyeFeetRebound.fetch_add( 1, std::memory_order_relaxed );
				both = next[p].planes;
				both.insert( both.end(), prism.planes.begin(), prism.planes.end() );
				EyePiece bounded;
				if ( !EyePolyFromPlanes( both, bounded ) || !InsideBox( bounded, prism, PRISM_BOX_TOL ) )
				{
					s_EyeFeetDropped.fetch_add( 1, std::memory_order_relaxed );
					continue;
				}
				bounded.source = next[p].source;
				next[p] = bounded;
			}
			if ( kept != p )
				next[kept] = next[p];
			kept++;
		}
		next.resize( kept );
		pieces.swap( next );
	}
	for ( size_t p = 0; p < pieces.size(); p++ )
	{
		pieces[p].source = EYESRC_NODE;
		out.push_back( pieces[p] );
	}
	return capped;
}

//-----------------------------------------------------------------------------
// BSP descent
//-----------------------------------------------------------------------------
int PointLeaf( const dvec3 &p )
{
	int node = dmodels[0].headnode;
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		double d = pl.normal.x * p.x + pl.normal.y * p.y + pl.normal.z * p.z - pl.dist;
		node = dn.children[d >= 0 ? 0 : 1];
	}
	return -1 - node;
}

static thread_local int t_LeafFlags;	// PieceClusters' return value, built by MarkLeaf
static thread_local std::vector<int> *t_pPieceCl;	// EmitPiece: every cluster MarkLeaf marks for the piece (repeats kept)

//-----------------------------------------------------------------------------
// EyeBound: the k-DOP of an eye region (bw_vis.h)
//-----------------------------------------------------------------------------
namespace {
struct RegionDirTable
{
	dvec3 d[REGION_DIRS];

	RegionDirTable()
	{
		int n = 0;
		d[n++] = dvec3( 1, 0, 0 );
		d[n++] = dvec3( -1, 0, 0 );
		d[n++] = dvec3( 0, 1, 0 );
		d[n++] = dvec3( 0, -1, 0 );
		d[n++] = dvec3( 0, 0, 1 );
		d[n++] = dvec3( 0, 0, -1 );
		const double s2 = sqrt( 0.5 ), s3 = sqrt( 1.0 / 3.0 );
		for ( int a = 0; a < 3; a++ )		// the 12 edge diagonals: xy, yz, zx
		{
			int b = ( a + 1 ) % 3;
			for ( int sa = -1; sa <= 1; sa += 2 )
			{
				for ( int sb = -1; sb <= 1; sb += 2 )
				{
					double v[3] = { 0, 0, 0 };
					v[a] = sa * s2;
					v[b] = sb * s2;
					d[n++] = dvec3( v[0], v[1], v[2] );
				}
			}
		}
		for ( int c = 0; c < 8; c++ )		// the 8 corner diagonals
			d[n++] = dvec3( ( c & 1 ) ? s3 : -s3, ( c & 2 ) ? s3 : -s3, ( c & 4 ) ? s3 : -s3 );
		for ( int j = 0; j < 8; j++ )		// across the xy plane at odd multiples of 22.5 degrees: most walls are vertical
		{
			double ang = ( 2 * j + 1 ) * EYE_PI / 8.0;
			d[n++] = dvec3( cos( ang ), sin( ang ), 0 );
		}
		if ( n != REGION_DIRS )
			Error( "bspwalk: eye region directions: built %d, expected %d\n", n, (int)REGION_DIRS );
	}
};
}

static const RegionDirTable &RegionDirs()
{
	static const RegionDirTable s_Table;
	return s_Table;
}

const dvec3 &RegionDir( int i )
{
	return RegionDirs().d[i];
}

// The smallest float at or above s.
static inline float RoundUpFloat( double s )
{
	float f = (float)s;
	if ( (double)f < s )
		f = nextafterf( f, FLT_MAX );
	return f;
}

EyeBound::EyeBound() : lo( 0, 0, 0 ), hi( 0, 0, 0 ), any( false )
{
	for ( int k = 0; k < REGION_EXTRA; k++ )
		h[k] = -FLT_MAX;
}

void EyeBound::Add( const dvec3 &v )
{
	lo = any ? DMin( lo, v ) : v;
	hi = any ? DMax( hi, v ) : v;
	any = true;
	const RegionDirTable &T = RegionDirs();
	for ( int k = 0; k < REGION_EXTRA; k++ )
	{
		const dvec3 &d = T.d[6 + k];
		double s = d.x * v.x + d.y * v.y + d.z * v.z;
		if ( s > (double)h[k] )
			h[k] = RoundUpFloat( s );
	}
}

void EyeBound::Merge( const EyeBound &o )
{
	if ( !o.any )
		return;
	if ( !any )
	{
		*this = o;
		return;
	}
	lo = DMin( lo, o.lo );
	hi = DMax( hi, o.hi );
	for ( int k = 0; k < REGION_EXTRA; k++ )
	{
		if ( o.h[k] > h[k] )
			h[k] = o.h[k];
	}
}

void EyeBound::Unbounded()
{
	lo = dvec3( -1e30, -1e30, -1e30 );
	hi = dvec3( 1e30, 1e30, 1e30 );
	for ( int k = 0; k < REGION_EXTRA; k++ )
		h[k] = 1e30f;
	any = true;
}

void EyeBound::AtOrigin()
{
	lo = hi = dvec3( 0, 0, 0 );
	for ( int k = 0; k < REGION_EXTRA; k++ )
		h[k] = 0.0f;
	any = true;
}

double EyeBound::BoxSupport( const dvec3 &n ) const
{
	return n.x * ( n.x > 0 ? hi.x : lo.x ) + n.y * ( n.y > 0 ? hi.y : lo.y ) + n.z * ( n.z > 0 ? hi.z : lo.z );
}

// The bound is the least of sum(w_i c_i) over the ways to write n = sum(w_i d_i) with
// every w_i >= 0, d_i the region directions and c_i their support values: for any
// point x of the region n . x = sum(w_i d_i . x) <= sum(w_i c_i). That is a linear
// program with three equality rows; the simplex below starts from the box's own
// decomposition (the signed axes, w = |n|), so the first answer is the box bound, and
// every basis it reaches is another valid decomposition, so stopping early (the pivot
// cap, a numerically odd basis) still returns a bound that holds.
static const int SUPPORT_MAX_PIVOTS = 96;

double EyeBound::Support( const dvec3 &n, double stopAt ) const
{
	double best = BoxSupport( n );
	if ( best <= stopAt || hi.x >= 1e29 )
		return best;
	const RegionDirTable &T = RegionDirs();
	double c[REGION_DIRS];
	c[0] = hi.x;
	c[1] = -lo.x;
	c[2] = hi.y;
	c[3] = -lo.y;
	c[4] = hi.z;
	c[5] = -lo.z;
	for ( int k = 0; k < REGION_EXTRA; k++ )
		c[6 + k] = h[k];
	// how far a vertex coordinate reaches: scales the rounding slack of a decomposition
	double M = MAX( MAX( MAX( fabs( lo.x ), fabs( hi.x ) ), MAX( fabs( lo.y ), fabs( hi.y ) ) ), MAX( fabs( lo.z ), fabs( hi.z ) ) );
	int basis[3] = { n.x >= 0 ? 0 : 1, n.y >= 0 ? 2 : 3, n.z >= 0 ? 4 : 5 };
	for ( int it = 0; it < SUPPORT_MAX_PIVOTS; it++ )
	{
		// basis columns a, b, e: the weights are n against the reciprocal vectors
		const dvec3 &a = T.d[basis[0]], &b = T.d[basis[1]], &e = T.d[basis[2]];
		const dvec3 rb = DCross( b, e ), re = DCross( e, a ), ra = DCross( a, b );
		double det = DDot( a, rb );
		if ( fabs( det ) < 1e-9 )
			break;
		double w[3] = { DDot( n, rb ) / det, DDot( n, re ) / det, DDot( n, ra ) / det };
		// this decomposition of n; a weight under 0 by rounding is cut to 0 and the
		// leftover r of n priced at the largest coordinate a vertex has
		double obj = 0;
		dvec3 r = n;
		bool valid = true;
		for ( int k = 0; k < 3; k++ )
		{
			if ( w[k] < 0 )
			{
				if ( w[k] < -1e-9 )
					valid = false;
				w[k] = 0;
			}
			obj += w[k] * c[basis[k]];
			r -= T.d[basis[k]] * w[k];
		}
		if ( !valid )
			break;
		double bound = obj + ( fabs( r.x ) + fabs( r.y ) + fabs( r.z ) ) * M + 1e-9;
		if ( bound < best )
			best = bound;
		if ( best <= stopAt )
			break;
		// the point y with d_i . y = c_i on the basis; the direction it violates most enters
		const dvec3 y = ( rb * c[basis[0]] + re * c[basis[1]] + ra * c[basis[2]] ) * ( 1.0 / det );
		int enter = -1;
		double worst = 1e-7;
		for ( int j = 0; j < REGION_DIRS; j++ )
		{
			if ( j == basis[0] || j == basis[1] || j == basis[2] )
				continue;
			double viol = DDot( T.d[j], y ) - c[j];
			if ( viol > worst )
			{
				worst = viol;
				enter = j;
			}
		}
		if ( enter < 0 )
			break;		// no direction is violated: this decomposition is the least
		const dvec3 &dj = T.d[enter];
		const double dl[3] = { DDot( dj, rb ) / det, DDot( dj, re ) / det, DDot( dj, ra ) / det };
		int leave = -1;
		double tMin = 1e300;
		for ( int k = 0; k < 3; k++ )
		{
			if ( dl[k] > 1e-9 && w[k] / dl[k] < tMin )
			{
				tMin = w[k] / dl[k];
				leave = k;
			}
		}
		if ( leave < 0 )
			break;
		basis[leave] = enter;
	}
	return best;
}

// #155: the lexicographic order of the merge (the threads' region point lists in
// thread order are sorted by it before the final reduction, so the welded result and
// the hull built from it do not depend on the thread schedule).
static bool RegionPointLess( const dvec3 &a, const dvec3 &b )
{
	if ( a.x != b.x )
		return a.x < b.x;
	if ( a.y != b.y )
		return a.y < b.y;
	return a.z < b.z;
}

// #155: the reduction of a cluster's region point list (bw_vis.h). The hull's vertices
// replace the list, together with every point that lies outside any of the hull's faces
// by more than HULL_OUTSIDE. Quickhull counts a point within its epsilon of a face as
// inside, and on a sliver a few 1e-6 thick its faces are decided by rounding noise and
// can lie units inside the set (measured: 10u on a 138u sliver), the unsafe direction:
// a shrunk region hides faces. A face test alone does not bound the loss either: a point
// a face misses by e sits up to e / sin(t / 2) outside the hull at an edge of dihedral
// angle t. Keeping the violators makes every dropped point satisfy every face to within
// 1e-9, so the kept set's support is never more than a hair below the true one; a set
// quickhull gets wrong just keeps more points. 'final' is the merged list (sorted by the
// caller): only it may give up and set 'inexact', so whether a cluster is exact does not
// depend on how the points were split between threads.
void ReduceRegionPoints( std::vector<dvec3> &pts, bool &inexact, bool final )
{
	if ( inexact )
	{
		std::vector<dvec3>().swap( pts );	// never read again: the k-DOP answers alone
		return;
	}
	if ( pts.size() <= REGION_POINTS_HULL )
		return;
	const double HULL_OUTSIDE = 1e-9;
	ConvexShape hull;
	if ( ConvexFromPoints( pts.data(), (int)pts.size(), hull ) && hull.verts.size() >= 4 &&
		 hull.faces.size() == hull.faceNormals.size() )
	{
		std::vector<dvec3> keep = hull.verts;	// ConvexFromPoints welds: every vertex is one a face uses
		for ( size_t i = 0; i < pts.size(); i++ )
		{
			bool outside = false;
			for ( size_t f = 0; f < hull.faces.size() && !outside; f++ )
				outside = hull.faces[f].empty() ||
						  DDot( pts[i] - hull.verts[hull.faces[f][0]], hull.faceNormals[f] ) > HULL_OUTSIDE;
			if ( outside )
				keep.push_back( pts[i] );
		}
		if ( keep.size() < pts.size() )
		{
			pts.swap( keep );
			return;
		}
	}
	// no hull (a flat or collinear set) or one that kept nothing out: the points stay,
	// every one of them, so the answer stays exact until the merged list's cap gives it up
	if ( final && pts.size() > REGION_POINTS_MAX )
	{
		inexact = true;
		std::vector<dvec3>().swap( pts );
	}
}

void AddRegionPoint( std::vector<dvec3> &pts, const dvec3 &v )
{
	pts.push_back( v );
	// the hull is built when the list passes the threshold and each time it doubles
	// past a reduction that failed, never per point past it
	const size_t n = pts.size();
	if ( n == (size_t)REGION_POINTS_HULL + 1 || ( n > REGION_POINTS_HULL && ( n & ( n - 1 ) ) == 0 ) )
	{
		bool inexact = false;
		ReduceRegionPoints( pts, inexact, false );
	}
}

// Per thread and cluster (EmitPiece points this at its EyeThread while it
// runs): the bound of every part of an eye piece the descent put in the cluster
// (a side that fails to build adds that side's vertices), so it holds every eye
// position the pieces give the cluster. An eye cluster with no lattice sample
// in it (a piece that only grazes a thin leaf) cannot be ray tested; its bound
// tells which faces it may still see (bw_vis BareMaySee), and the same bound
// catches a cluster whose samples all lie behind a face its pieces reach in
// front of (bw_vis JobFinishOne). The k-DOP is an over-bound of the hull of
// those parts (#77), so beside it the exact points are kept per cluster as well
// (#155): every vertex MarkRegion adds to the bound goes into the point list
// too, reduced to its hull vertices (AddRegionPoint), and the no_eye rules test
// the points when the bound fires (bw_vis RegionInFront).
static thread_local std::vector<EyeBound> *t_pRegion;
static thread_local std::vector< std::vector<dvec3> > *t_pRegionPts;

static inline void MarkRegion( int leaf, const dvec3 *v, size_t n )
{
	if ( !t_pRegion || !n )
		return;
	int c = dleafs[leaf].cluster;
	if ( c < 0 || c >= (int)t_pRegion->size() )
		return;
	EyeBound &r = ( *t_pRegion )[c];
	for ( size_t i = 0; i < n; i++ )
		r.Add( v[i] );
	std::vector<dvec3> &pts = ( *t_pRegionPts )[c];
	for ( size_t i = 0; i < n; i++ )
		AddRegionPoint( pts, v[i] );
}

static inline void MarkLeaf( int leaf, std::vector<unsigned char> &clusters )
{
	int c = dleafs[leaf].cluster;
	if ( c >= 0 && c < (int)clusters.size() )
	{
		clusters[c] = 1;
		t_LeafFlags |= 1;
		if ( t_pPieceCl )
			t_pPieceCl->push_back( c );
	}
	else
		t_LeafFlags |= 2;
}

// The part of a -> b where a value linear along it (va at a, vb at b) is >= 0.
static bool ClipSegment( dvec3 &a, dvec3 &b, double va, double vb )
{
	if ( va < 0 && vb < 0 )
		return false;
	dvec3 a0 = a, b0 = b;
	if ( va < 0 )
		a = a0 + ( b0 - a0 ) * ( va / ( va - vb ) );
	else if ( vb < 0 )
		b = a0 + ( b0 - a0 ) * ( va / ( va - vb ) );
	return true;
}

static void SegmentClusters( int node, dvec3 a, dvec3 b, std::vector<unsigned char> &clusters )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		double da = DDot( n, a ) - pl.dist, db = DDot( n, b ) - pl.dist;
		if ( da >= EYE_SPLIT_EPS && db >= EYE_SPLIT_EPS )
		{
			node = dn.children[0];
			continue;
		}
		if ( da <= -EYE_SPLIT_EPS && db <= -EYE_SPLIT_EPS )
		{
			node = dn.children[1];
			continue;
		}
		// the front gets the part at most EYE_SPLIT_EPS behind the plane, the
		// back the part at most that far in front: the band goes both ways
		dvec3 fa = a, fb = b;
		if ( ClipSegment( fa, fb, da + EYE_SPLIT_EPS, db + EYE_SPLIT_EPS ) )
			SegmentClusters( dn.children[0], fa, fb, clusters );
		if ( !ClipSegment( a, b, EYE_SPLIT_EPS - da, EYE_SPLIT_EPS - db ) )
			return;
		node = dn.children[1];
	}
	MarkLeaf( -1 - node, clusters );
	const dvec3 ends[2] = { a, b };
	MarkRegion( -1 - node, ends, 2 );
}

// Drops the points of a set that are not corners of its hull, and repeats of a point, so a
// point set split again and again (PointsClusters) stays the size of its hull instead of
// growing with every split. A flat set (every point within EYE_TOUCH of one plane) keeps the
// corners of its hull in that plane; any other set the vertices of ConvexFromPoints' hull
// when that hull is checked to hold every point within 1e-5 (far inside the EYE_SPLIT_EPS
// band and REGION_MARGIN), else the set as it is.
static void ReduceHullPoints( std::vector<dvec3> &pts )
{
	std::vector<dvec3> u;
	for ( size_t i = 0; i < pts.size(); i++ )
		AddWelded( u, pts[i] );
	pts.swap( u );
	if ( pts.size() <= 4 )
		return;
	// the plane through three far-apart points
	const dvec3 p0 = pts[0];
	size_t i1 = 0, i2 = 0;
	double best = 0;
	for ( size_t i = 1; i < pts.size(); i++ )
	{
		double l = DLength( pts[i] - p0 );
		if ( l > best )
		{
			best = l;
			i1 = i;
		}
	}
	if ( best <= EYE_WELD )
		return;
	const dvec3 ax = ( pts[i1] - p0 ) * ( 1.0 / best );
	best = 0;
	for ( size_t i = 1; i < pts.size(); i++ )
	{
		dvec3 q = pts[i] - p0;
		double l = DLength( q - ax * DDot( q, ax ) );
		if ( l > best )
		{
			best = l;
			i2 = i;
		}
	}
	if ( best <= EYE_WELD )
	{
		// collinear: the two ends
		size_t lo = 0, hi = 0;
		for ( size_t i = 1; i < pts.size(); i++ )
		{
			if ( DDot( pts[i] - p0, ax ) < DDot( pts[lo] - p0, ax ) )
				lo = i;
			if ( DDot( pts[i] - p0, ax ) > DDot( pts[hi] - p0, ax ) )
				hi = i;
		}
		dvec3 a = pts[lo], b = pts[hi];
		pts.clear();
		pts.push_back( a );
		pts.push_back( b );
		return;
	}
	dvec3 nrm = DCross( ax, pts[i2] - p0 );
	nrm = nrm * ( 1.0 / DLength( nrm ) );
	bool flat = true;
	for ( size_t i = 0; i < pts.size() && flat; i++ )
		flat = fabs( DDot( pts[i] - p0, nrm ) ) <= EYE_TOUCH;
	if ( !flat )
	{
		ConvexShape hull;
		if ( pts.size() > 8 && ConvexFromPoints( pts.data(), (int)pts.size(), hull ) && hull.verts.size() >= 4 )
		{
			// The hull is taken only when it is checked to hold every point within
			// HULL_KEEP: on a sliver a few 1e-6 thick, quickhull's own epsilon decides
			// its faces by rounding noise and the hull it returns can lie units inside
			// the set (measured: 10u on a 138u sliver), which would shrink a cluster's
			// eye region, the unsafe direction. A set that fails keeps all its points.
			const double HULL_KEEP = 1e-5;
			bool holds = hull.faceNormals.size() == hull.faces.size();
			for ( size_t f = 0; f < hull.faces.size() && holds; f++ )
			{
				if ( hull.faces[f].empty() )
				{
					holds = false;
					break;
				}
				const dvec3 &v0 = hull.verts[hull.faces[f][0]];
				for ( size_t i = 0; i < pts.size() && holds; i++ )
					holds = DDot( pts[i] - v0, hull.faceNormals[f] ) <= HULL_KEEP;
			}
			if ( holds )
				pts.swap( hull.verts );
		}
		return;
	}
	const dvec3 ay = DCross( nrm, ax );
	// monotone chain over (ax, ay) coordinates; collinear points on an edge are dropped
	std::vector<int> order( pts.size() );
	std::vector<double> cx( pts.size() ), cy( pts.size() );
	for ( size_t i = 0; i < pts.size(); i++ )
	{
		order[i] = (int)i;
		cx[i] = DDot( pts[i] - p0, ax );
		cy[i] = DDot( pts[i] - p0, ay );
	}
	std::sort( order.begin(), order.end(), [&]( int a, int b ) { return cx[a] != cx[b] ? cx[a] < cx[b] : cy[a] < cy[b]; } );
	auto turn = [&]( int o, int a, int b ) {
		return ( cx[a] - cx[o] ) * ( cy[b] - cy[o] ) - ( cy[a] - cy[o] ) * ( cx[b] - cx[o] );
	};
	std::vector<int> hull( 2 * order.size() );
	int k = 0;
	for ( size_t i = 0; i < order.size(); i++ )
	{
		while ( k >= 2 && turn( hull[k - 2], hull[k - 1], order[i] ) <= 0 )
			k--;
		hull[k++] = order[i];
	}
	for ( int i = (int)order.size() - 2, t = k + 1; i >= 0; i-- )
	{
		while ( k >= t && turn( hull[k - 2], hull[k - 1], order[i] ) <= 0 )
			k--;
		hull[k++] = order[i];
	}
	std::vector<dvec3> kept;
	for ( int i = 0; i + 1 < k; i++ )
		kept.push_back( pts[hull[i]] );
	if ( kept.size() >= 3 )
		pts.swap( kept );
}

// A piece part that EyePolyClip cannot build as a solid (a flat piece, such as an arc's
// vertical sheet, fails every clip; so does a sliver that only touches the band), as the
// points whose hull it is. The descent splits the set as PolyClusters splits a piece: each
// side gets its points within the band and, for every pair with one point on each side,
// where the segment between them crosses the band's edge; their hull is the hull's part on
// that side. So every leaf the part reaches gets its region, not only the leaves of its
// corners (a flat piece described by its corners alone left clusters with samples and no
// region: on d1_trainstation_02, eye cluster 624 with 688 samples kept its region at the
// origin, #77).
static void PointsClusters( int node, std::vector<dvec3> &pts, std::vector<unsigned char> &clusters )
{
	ReduceHullPoints( pts );
	if ( pts.empty() )
		return;
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		double lo = 1e300, hi = -1e300;
		for ( size_t i = 0; i < pts.size(); i++ )
		{
			double d = DDot( n, pts[i] ) - pl.dist;
			lo = MIN( lo, d );
			hi = MAX( hi, d );
		}
		if ( lo >= EYE_SPLIT_EPS )
		{
			node = dn.children[0];
			continue;
		}
		if ( hi <= -EYE_SPLIT_EPS )
		{
			node = dn.children[1];
			continue;
		}
		for ( int side = 0; side < 2; side++ )
		{
			const double edge = side == 0 ? -EYE_SPLIT_EPS : EYE_SPLIT_EPS;
			const double sgn = side == 0 ? 1.0 : -1.0;
			std::vector<dvec3> part;
			for ( size_t i = 0; i < pts.size(); i++ )
			{
				double di = sgn * ( DDot( n, pts[i] ) - pl.dist - edge );
				if ( di < 0 )
					continue;
				part.push_back( pts[i] );
				for ( size_t j = 0; j < pts.size(); j++ )
				{
					double dj = sgn * ( DDot( n, pts[j] ) - pl.dist - edge );
					if ( dj < 0 )
						part.push_back( pts[i] + ( pts[j] - pts[i] ) * ( di / ( di - dj ) ) );
				}
			}
			if ( !part.empty() )
				PointsClusters( dn.children[side], part, clusters );
		}
		return;
	}
	MarkLeaf( -1 - node, clusters );
	MarkRegion( -1 - node, &pts[0], pts.size() );
}

static void PolyClusters( int node, const EyePiece &p, std::vector<unsigned char> &clusters )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		double lo = 1e300, hi = -1e300;
		for ( size_t i = 0; i < p.verts.size(); i++ )
		{
			double d = DDot( n, p.verts[i] ) - pl.dist;
			lo = MIN( lo, d );
			hi = MAX( hi, d );
		}
		if ( lo >= EYE_SPLIT_EPS )
		{
			node = dn.children[0];
			continue;
		}
		if ( hi <= -EYE_SPLIT_EPS )
		{
			node = dn.children[1];
			continue;
		}
		// Split with the band both ways: the front gets the part at most
		// EYE_SPLIT_EPS behind the plane, the back the part at most that far in
		// front. A side that does not build (a flat piece, a sliver, or a piece
		// that only touches the band at an edge or corner) goes on as a point
		// set (PointsClusters): the piece's vertices on that side and, for every
		// pair of vertices one on each side, where the segment between them
		// crosses the band's edge. All lie in the piece's part on that side and
		// their hull is that part, so no eye position is lost from the region
		// bound and none is pushed into leaves the piece does not reach.
		for ( int side = 0; side < 2; side++ )
		{
			EyePiece part;
			// A clipped part lies inside the piece, so inside its box. EyePolyClipWithin refuses a part
			// that does not (EyePolyClip rebuilds it from the planes alone, and a piece with no width,
			// two of its planes facing each other on one line, as a column peeled down to a sheet has,
			// is not bounded along that line by its planes: on d1_trainstation_02 a 6u sheet over static
			// prop node 29219 gave a part out to x -6317, which put a far corner in eye cluster 7's
			// region with no sample there and, without this check, kept 58 faces visible untested, #187). Such a side goes on
			// as a point set like a side that does not build: that set is the piece's own vertices and
			// edge crossings, so no eye position is lost.
			bool ok = side == 0 ? EyePolyClipWithin( p, -n, -( (double)pl.dist - EYE_SPLIT_EPS ), part )
								: EyePolyClipWithin( p, n, (double)pl.dist + EYE_SPLIT_EPS, part );
			if ( ok )
			{
				PolyClusters( dn.children[side], part, clusters );
				continue;
			}
			// signed distance past the band's edge on this side: >= 0 inside
			const double edge = side == 0 ? -EYE_SPLIT_EPS : EYE_SPLIT_EPS;
			const double sgn = side == 0 ? 1.0 : -1.0;
			std::vector<dvec3> pts;
			for ( size_t i = 0; i < p.verts.size(); i++ )
			{
				double di = sgn * ( DDot( n, p.verts[i] ) - pl.dist - edge );
				if ( di < 0 )
					continue;
				pts.push_back( p.verts[i] );
				for ( size_t j = 0; j < p.verts.size(); j++ )
				{
					double dj = sgn * ( DDot( n, p.verts[j] ) - pl.dist - edge );
					if ( dj < 0 )
						pts.push_back( p.verts[i] + ( p.verts[j] - p.verts[i] ) * ( di / ( di - dj ) ) );
				}
			}
			if ( !pts.empty() )
				PointsClusters( dn.children[side], pts, clusters );
		}
		return;
	}
	MarkLeaf( -1 - node, clusters );
	if ( !p.verts.empty() )
		MarkRegion( -1 - node, &p.verts[0], p.verts.size() );
}

int PieceClusters( const EyePiece &piece, std::vector<unsigned char> &clusters )
{
	t_LeafFlags = 0;
	if ( clusters.empty() || piece.verts.empty() )
		return 0;
	int head = dmodels[0].headnode;
	if ( piece.kind == EYE_POINT )
	{
		int leaf = PointLeaf( piece.verts[0] );
		MarkLeaf( leaf, clusters );
		MarkRegion( leaf, &piece.verts[0], 1 );
	}
	else if ( piece.kind == EYE_SEGMENT )
		SegmentClusters( head, piece.verts[0], piece.verts[1], clusters );
	else
		PolyClusters( head, piece, clusters );
	return t_LeafFlags;
}

void SkyMapPiece( const EyePiece &in, const dvec3 &origin, double scale, EyePiece &out )
{
	out = in;
	double inv = 1.0 / scale;
	for ( size_t i = 0; i < out.verts.size(); i++ )
		out.verts[i] = origin + in.verts[i] * inv;
	// n . x <= d  ->  n . (o + x / s) <= n . o + d / s
	for ( size_t k = 0; k < out.planes.size(); k++ )
		out.planes[k].d = DDot( out.planes[k].n, origin ) + in.planes[k].d * inv;
	out.mins = origin + in.mins * inv;
	out.maxs = origin + in.maxs * inv;
}

static EyePiece Translated( const EyePiece &in, const dvec3 &t )
{
	EyePiece out = in;
	for ( size_t i = 0; i < out.verts.size(); i++ )
		out.verts[i] += t;
	for ( size_t k = 0; k < out.planes.size(); k++ )
		out.planes[k].d += DDot( out.planes[k].n, t );
	out.mins += t;
	out.maxs += t;
	return out;
}

static EyePiece PointPiece( const dvec3 &p, int source )
{
	EyePiece e;
	e.kind = EYE_POINT;
	e.source = source;
	e.verts.push_back( p );
	e.mins = e.maxs = p;
	return e;
}

static EyePiece SegmentPiece( const dvec3 &a, const dvec3 &b, int source )
{
	EyePiece e;
	e.kind = EYE_SEGMENT;
	e.source = source;
	e.verts.push_back( a );
	e.verts.push_back( b );
	PieceBounds( e );
	return e;
}

//-----------------------------------------------------------------------------
// Samples (tier B), made one XY tile at a time (#39). Off the lattice: every
// piece's vertices, a segment's points every 'spacing' from its first end, and
// the chord fallback of a poly the lattice under-covers. On the lattice (vertical
// lines 'spacing' apart, world-aligned, indexed by integer): each poly gives a
// line one closed span (ColumnSpan), the spans of a line are merged, and a merged
// span gives both its ends and every lattice height between them that is not
// interior (the shell rule, bw_vis.h EYE_SHELL_MAX_SPACING). The argument: extend
// the sight line from a face outside the eye volume through an eye inside it past
// the eye; if it leaves the volume before it meets an occluder, the point where it
// leaves sees the face too, and a boundary sample lies within a lattice step of it.
// That is as far as the argument goes: a pencil of sight lines narrower than the
// lattice step can pass between the samples, shell and skin alike, and is found only
// at a finer spacing (the refinement levels).
// That needs no occluder inside the eye volume (otherwise the extended line can end
// on one while every eye on it is interior): not true of a sky camera's copy (never
// carved against the skybox's brushes) or of a piece that reaches into or across an
// occluder. So the keep rule (EyeOccluders, #39 stage D) keeps a skin on both sides of
// every occluder solid's surface: a lattice height within one lattice step of the
// surface, inside or outside, is never dropped. Split the eye volume at the surface. For
// an eye outside the solid, the extended line ends where it leaves the volume or where it
// meets the solid: either a shell sample or the outer skin lies within a step of that
// point. For an eye inside the solid, the extended line stays in the solid until it leaves
// it through the surface, where the inner skin is; the face side of the line then enters
// the solid at the same point for the eye and for the skin sample, so the occluder test
// (two-sided or one-way) says the same of both. A height deeper than a step inside a solid
// is an interior point of the solid's own region and is dropped like any interior point
// (the plain shell or the cluster rule may still keep it).
//-----------------------------------------------------------------------------
// Float rounding moves a coordinate under 2^20 by less than this: a piece marks
// its tiles, and a tile gathers its pieces, this far past their bounds, so a
// sample whose float position crosses into the next tile is still made there.
static const double TILE_PAD = 1.0 / 16.0;

struct TileRect
{
	double x0, y0, x1, y1;		// [x0, x1) x [y0, y1), tested on a sample's float position
};

static inline bool InRect( const EyeSample &s, const TileRect &r )
{
	return s.x >= r.x0 && s.x < r.x1 && s.y >= r.y0 && s.y < r.y1;
}

static inline bool BoundsMeet( const dvec3 &mins, const dvec3 &maxs, const TileRect &r, double pad )
{
	return maxs.x >= r.x0 - pad && mins.x <= r.x1 + pad && maxs.y >= r.y0 - pad && mins.y <= r.y1 + pad;
}

static inline EyeSample MakeSample( const dvec3 &p, int source, int sky )
{
	EyeSample s;
	s.sky = sky;
	s.x = (float)p.x;
	s.y = (float)p.y;
	s.z = (float)p.z;
	s.cluster = -1;
	s.source = source;
	s.ux = p.x;
	s.uy = p.y;
	s.uz = p.z;
	return s;
}

static inline void PushIn( std::vector<EyeSample> &out, const dvec3 &p, int source, int sky, const TileRect &r )
{
	EyeSample s = MakeSample( p, source, sky );
	if ( InRect( s, r ) )
		out.push_back( s );
}

// The span of the vertical line through (x, y) across a polyhedron. A side plane
// misses by more than EYE_TOUCH, or a span inverted by more than that, before the
// line is off the piece (clip rounding must not drop a boundary line); a span
// inverted within it is the one point at its middle. False when the line misses.
// The span is kept inside the piece's box (its vertices' bounds, EYE_TOUCH wider), and a
// line off that box misses (#143). A sliver whose only planes are nearly parallel and
// nearly vertical (EyePolyFromPlanes drops the planes that bound nothing, and on a sheet
// 1e-6 thick that can be every plane but those) bounds z only through tilts of a few 1e-9:
// a line through its footprint, off its plane by a rounding hair, got a span reaching
// 560u past its vertices (d1_trainstation_02 at 2u: 112 samples 340u above the piece, in
// a cluster the piece's marking, from its vertices, rightly never touched). On any other
// piece the planes already keep the span in that box.
static bool ColumnSpan( const EyePiece &p, double x, double y, double &lo, double &hi )
{
	if ( x < p.mins.x - EYE_TOUCH || x > p.maxs.x + EYE_TOUCH || y < p.mins.y - EYE_TOUCH || y > p.maxs.y + EYE_TOUCH )
		return false;
	double zlo = p.mins.z - EYE_TOUCH, zhi = p.maxs.z + EYE_TOUCH;
	bool below = false, above = false;	// a plane bounds the line from below, from above
	for ( size_t k = 0; k < p.planes.size(); k++ )
	{
		const DPlane &pl = p.planes[k];
		double r = pl.d - pl.n.x * x - pl.n.y * y;
		if ( pl.n.z > 1e-9 )
		{
			zhi = MIN( zhi, r / pl.n.z );
			above = true;
		}
		else if ( pl.n.z < -1e-9 )
		{
			zlo = MAX( zlo, r / pl.n.z );
			below = true;
		}
		else if ( r < -EYE_TOUCH )
			return false;
	}
	if ( !below || !above || zlo > zhi + EYE_TOUCH )
		return false;
	if ( zlo >= zhi )
		lo = hi = 0.5 * ( zlo + zhi );
	else
	{
		lo = zlo;
		hi = zhi;
	}
	return true;
}

// The first lattice height above lo: the least k with k * spacing > lo.
static inline long long FirstAbove( double lo, double spacing )
{
	long long k = (long long)floor( lo / spacing );
	while ( k * spacing <= lo )
		k++;
	return k;
}

// The vertical line through (x, y) across a polyhedron with every point: both
// ends and every lattice height between (the under-cover fallback below).
static void SampleColumn( const EyePiece &p, double x, double y, double spacing, int sky, std::vector<EyeSample> &out )
{
	double lo, hi;
	if ( !ColumnSpan( p, x, y, lo, hi ) )
		return;
	out.push_back( MakeSample( dvec3( x, y, lo ), p.source, sky ) );
	for ( long long k = FirstAbove( lo, spacing ); k * spacing < hi; k++ )
		out.push_back( MakeSample( dvec3( x, y, k * spacing ), p.source, sky ) );
	if ( hi > lo )
		out.push_back( MakeSample( dvec3( x, y, hi ), p.source, sky ) );
}

// A segment's points every 'spacing' from a (b is a vertex, sampled apart), those
// whose float (x, y) lie in r and whose parameter lies in [tlo, thi]. Only the k
// whose points can reach r are visited; each point is a + d (k spacing / len)
// whichever tile asks.
static void SegmentSamples( const dvec3 &a, const dvec3 &b, int source, double spacing, int sky, const TileRect &r,
							std::vector<EyeSample> &out, double tlo = 0.0, double thi = 1.0 )
{
	dvec3 d = b - a;
	double len = DLength( d );
	long long steps = (long long)floor( len / spacing );
	if ( steps < 1 )
		return;
	double t0 = tlo, t1 = thi;
	const double lo[2] = { r.x0 - TILE_PAD, r.y0 - TILE_PAD }, hi[2] = { r.x1 + TILE_PAD, r.y1 + TILE_PAD };
	for ( int ax = 0; ax < 2; ax++ )
	{
		double o = ax ? a.y : a.x, e = ax ? d.y : d.x;
		if ( fabs( e ) < 1e-300 )
		{
			if ( o < lo[ax] || o > hi[ax] )
				return;
			continue;
		}
		double u = ( lo[ax] - o ) / e, v = ( hi[ax] - o ) / e;
		if ( u > v )
			std::swap( u, v );
		t0 = MAX( t0, u );
		t1 = MIN( t1, v );
		if ( t0 > t1 )
			return;
	}
	long long k0 = MAX( 1LL, (long long)floor( t0 * len / spacing ) - 1 );
	long long k1 = MIN( steps, (long long)ceil( t1 * len / spacing ) + 1 );
	for ( long long k = k0; k <= k1; k++ )
	{
		double t = k * spacing / len;
		if ( t < 1.0 && t >= tlo && t <= thi )
			PushIn( out, a + d * t, source, sky, r );
	}
}

// The two vertices of a piece farthest apart in XY (the first such pair), and that
// distance squared.
static double FarthestPairXY( const EyePiece &p, dvec3 &a, dvec3 &b )
{
	double best = -1;
	for ( size_t i = 0; i < p.verts.size(); i++ )
	{
		for ( size_t j = i + 1; j < p.verts.size(); j++ )
		{
			double dx = p.verts[j].x - p.verts[i].x, dy = p.verts[j].y - p.verts[i].y;
			if ( dx * dx + dy * dy > best )
			{
				best = dx * dx + dy * dy;
				a = p.verts[i];
				b = p.verts[j];
			}
		}
	}
	return best;
}

// A poly the lattice under-covers (narrower than the spacing, or a thin diagonal
// strip) also gets the chord between its two vertices farthest apart in XY
// (FarthestPairXY), sampled as columns (the footprint is convex, so the chord lies
// inside it). Returns that chord's step count, or 0 when the piece meets at least
// floor(len / spacing) + 1 lattice lines. The count is over the whole piece, not
// the tile's part of it, so every tile the piece reaches decides alike; it scans
// the piece's whole lattice box, so the piece pass works it out once per piece and
// layer and the tiles read it (#39). A refinement level (#39 stage C) gives a piece
// the chords of every coarser level as well, each sampled at the level's spacing
// (UnderCoverColumns): a piece under-covered at 8u can meet enough lattice lines at
// 4u, and its 8u chord columns must not be lost, or a cluster with a sample at 8u
// could have none at 4u.
static int UnderCoverSteps( const EyePiece &p, double spacing )
{
	dvec3 a, b;
	double best = FarthestPairXY( p, a, b );
	double len = best > 0 ? sqrt( best ) : 0;
	if ( len <= 0 )
		return 0;
	long long need = (long long)floor( len / spacing ) + 1, cols = 0;
	long long i0 = (long long)ceil( ( p.mins.x - EYE_TOUCH ) / spacing ), i1 = (long long)floor( ( p.maxs.x + EYE_TOUCH ) / spacing );
	long long j0 = (long long)ceil( ( p.mins.y - EYE_TOUCH ) / spacing ), j1 = (long long)floor( ( p.maxs.y + EYE_TOUCH ) / spacing );
	double lo, hi;
	for ( long long i = i0; i <= i1; i++ )
	{
		for ( long long j = j0; j <= j1; j++ )
		{
			if ( ColumnSpan( p, i * spacing, j * spacing, lo, hi ) && ++cols >= need )
				return 0;
		}
	}
	return (int)ceil( len / spacing );
}

// The under-cover chord of 'steps' steps (UnderCoverSteps; nothing for 0 or 1): its inner
// points, those whose float (x, y) lie in r, each as a column at 'spacing' (SampleColumn).
// The points are t = s / steps along the chord whatever the spacing, so a level reproduces a
// coarser level's columns exactly, with more heights in each.
static void UnderCoverColumns( const EyePiece &p, int steps, double spacing, int sky, const TileRect &r,
							   std::vector<EyeSample> &out )
{
	if ( steps <= 1 )
		return;
	dvec3 a, b;
	FarthestPairXY( p, a, b );
	for ( int s = 1; s < steps; s++ )
	{
		double t = (double)s / steps;
		double x = a.x + ( b.x - a.x ) * t, y = a.y + ( b.y - a.y ) * t;
		if ( InRect( MakeSample( dvec3( x, y, 0 ), 0, sky ), r ) )
			SampleColumn( p, x, y, spacing, sky, out );
	}
}

struct TileSpan
{
	long long i, j;		// the lattice line (i spacing, j spacing)
	double lo, hi;
	int source;
};

struct TileLine
{
	long long i, j;
	int first, count;	// its merged spans in TileScratch::spans
};

// A path chord a -> b that the poly pieces clip (in one layer), and the stretch
// [u0, u1] of it whose samples are wanted. Its samples are the chord's own (a, b
// and every 'spacing' from a, as the whole chord had them): no longer eyes of
// their own (its kept parts are sampled from their own ends), but candidates for
// SampleTilePieces' cluster rule.
struct SpareChord
{
	dvec3 a, b;
	double u0, u1;
	int source;
};

// A stretch [lo, hi] of lattice line 'line' (an index into TileScratch::lines) that lies within a
// lattice step of an occluder solid's surface (the keep rule's skin, EyeOccluders).
struct KeepSpan
{
	int line;
	double lo, hi;
};

// A sample as the store's generator packs it (TilePacker): its float position, source and the
// cluster it is kept under (TileSampleCluster): 20 bytes, where an EyeSample takes 48.
struct PackedSample
{
	float x, y, z;
	int cluster;
	int source;
};

// SampleTilePieces' scratch. A tile is made one strip of lattice columns at a time (#142), so the
// spans, lines, keep stretches and raw samples are one strip's; only the tile's output, the cluster
// rule's candidates (one per cluster, batched) and the per-piece lists are the whole tile's.
struct TileScratch
{
	std::vector<TileSpan> spans;		// the strip's
	std::vector<TileLine> lines;		// the strip's
	std::vector<EyeSample> raw;			// the strip's kept samples, then the cluster rule's additions
	std::vector<EyeSample> spare;		// the cluster rule's candidates (dropped samples) ...
	size_t spareDone;					// ... of which the first spareDone are compacted (CompactSpare)
	std::vector<int> kept;				// the clusters of the kept samples, sorted and unique
	std::vector<KeepSpan> keep;			// the strip's keep rule stretches, sorted by line, then lo
	std::vector<int> occCand;			// the occluder solids near the strip
	std::vector<int> use;				// the pieces that can add a sample to the tile
	std::vector<int> under;				// per piece of 'use' and level: UnderCoverSteps, -1 until worked out
	long long occKept;					// lattice heights the keep rule kept that the shell rule drops

	TileScratch() : spareDone( 0 ), occKept( 0 ) {}
};

//-----------------------------------------------------------------------------
// The keep rule (#39 stage D; the shell comment above has the argument): every solid that can
// block a tier B ray, two-sided or one-way (BwVis_OccluderSolids: what BuildOccluders takes), real
// and unshrunk, built once per run before the first tile and shared by every level and layer (one
// list in world coordinates: a sky camera's copy lies in the skybox's own world coordinates). A
// lattice height is kept when it lies within the tile's lattice step S of a solid's surface: inside
// the solid grown by S and not inside the solid shrunk by S (both by a rounding hair more than
// S, so a height exactly a step from the surface is kept on either side). Grown: tested per vertical line
// against the solid's face planes pushed out by S, and its box grown by S; each is a superset of
// the points within S of the solid (the box trims the long tips the pushed planes give a sharp
// edge), so the test keeps every height the rule asks for, and some more: the safe side. Shrunk: all
// planes pushed in by a hair more than S. A point of a convex solid lies at depth min over its
// faces of (d - n . x), so the shrunk solid is exactly the points deeper than S (the box planes are
// implied there): pushing in at an edge drops no point within S of the surface. A solid thinner
// than 2 S has no shrunk part and is kept whole. Not a box test alone: a box around a ramp or a
// slanted roof would keep every height in the air above it.
//-----------------------------------------------------------------------------
struct EyeOccluders
{
	std::vector<DPlane> planes;		// per solid: its face planes (unit normals), then its box's six
	std::vector<int> ofs;			// CSR into planes: solids + 1 entries
	std::vector<XYBox> box;			// per solid: its XY box
	std::vector<double> zlo, zhi;	// per solid: its z range
	CXYHash hash;

	EyeOccluders() : ofs( 1, 0 ) {}
	int Count() const { return (int)box.size(); }
	void Add( const ConvexShape &s )
	{
		for ( size_t f = 0; f < s.faces.size(); f++ )
		{
			if ( s.faces[f].empty() )
				continue;
			DPlane p;
			const double len = DLength( s.faceNormals[f] );
			if ( len <= 0 )
				continue;
			p.n = s.faceNormals[f] * ( 1.0 / len );
			p.d = -1e300;
			for ( size_t k = 0; k < s.faces[f].size(); k++ )
				p.d = MAX( p.d, DDot( p.n, s.verts[s.faces[f][k]] ) );
			planes.push_back( p );
		}
		const DPlane bx[6] = { { dvec3( 1, 0, 0 ), s.maxs.x },	{ dvec3( -1, 0, 0 ), -s.mins.x }, { dvec3( 0, 1, 0 ), s.maxs.y },
							   { dvec3( 0, -1, 0 ), -s.mins.y }, { dvec3( 0, 0, 1 ), s.maxs.z },  { dvec3( 0, 0, -1 ), -s.mins.z } };
		planes.insert( planes.end(), bx, bx + 6 );
		ofs.push_back( (int)planes.size() );
		XYBox b = { s.mins.x, s.mins.y, s.maxs.x, s.maxs.y };
		box.push_back( b );
		zlo.push_back( s.mins.z );
		zhi.push_back( s.maxs.z );
	}
	void Finish() { hash.Build( box, std::vector<unsigned char>( box.size(), 1 ) ); }

	// The stretch [lo, hi] of the vertical line through (x, y) inside solid o grown by 'grow'
	// (its planes pushed out by it; a negative 'grow' pushes them in); false when the line misses it.
	bool Column( int o, double x, double y, double grow, double &lo, double &hi ) const
	{
		double a = -1e300, b = 1e300;
		for ( int k = ofs[o]; k < ofs[o + 1]; k++ )
		{
			const DPlane &pl = planes[k];
			const double r = pl.d + grow - pl.n.x * x - pl.n.y * y;
			if ( pl.n.z > 1e-9 )
				b = MIN( b, r / pl.n.z );
			else if ( pl.n.z < -1e-9 )
				a = MAX( a, r / pl.n.z );
			else if ( r < 0 )
				return false;
		}
		if ( a > b )
			return false;
		lo = a;
		hi = b;
		return true;
	}
};
static EyeOccluders s_Occ;

// The dedupe order: of the samples at one point the one kept is a viewpoint's
// ahead of any other source, then the lowest source, then the least unrounded
// position (so which of two pieces' samples at one float point is kept never
// depends on the order the pieces came in). The viewpoint's being kept is what
// EyeVolume::solidEyes assumes (the viewpoint samples in solid, one per point).
static bool SampleOrder( const EyeSample &a, const EyeSample &b )
{
	if ( a.x != b.x )
		return a.x < b.x;
	if ( a.y != b.y )
		return a.y < b.y;
	if ( a.z != b.z )
		return a.z < b.z;
	bool va = IsViewpointSource( a.source ), vb = IsViewpointSource( b.source );
	if ( va != vb )
		return va;
	if ( a.source != b.source )
		return a.source < b.source;
	if ( a.ux != b.ux )
		return a.ux < b.ux;
	if ( a.uy != b.uy )
		return a.uy < b.uy;
	return a.uz < b.uz;
}

static int FindLine( const std::vector<TileLine> &lines, long long i, long long j )
{
	size_t lo = 0, hi = lines.size();
	while ( lo < hi )
	{
		size_t m = ( lo + hi ) / 2;
		if ( lines[m].i < i || ( lines[m].i == i && lines[m].j < j ) )
			lo = m + 1;
		else
			hi = m;
	}
	return lo < lines.size() && lines[lo].i == i && lines[lo].j == j ? (int)lo : -1;
}

// A merged span of line l holds z strictly inside.
static inline bool LineHolds( const TileScratch &ts, int l, double z )
{
	const TileLine &L = ts.lines[l];
	for ( int s = L.first; s < L.first + L.count; s++ )
	{
		const TileSpan &sp = ts.spans[s];
		if ( sp.lo >= z )
			return false;
		if ( z < sp.hi )
			return true;
	}
	return false;
}

static inline int SampleCluster( const EyeSample &s )
{
	return dleafs[PointLeaf( dvec3( s.x, s.y, s.z ) )].cluster;
}

// The cluster rule (SampleTilePieces) can only keep, per cluster, the first of the
// dropped samples in sample order, so the dropped samples are reduced to that one per
// cluster (with cluster -1 dropped) every SPARE_BATCH of them: a tall piece's interior
// lattice heights would otherwise all be held at once (on d1_trainstation_02 6M in one
// tile, 1 GB over 32 threads).
static const size_t SPARE_BATCH = 1 << 16;

static void CompactSpare( TileScratch &ts )
{
	std::vector<EyeSample> &sp = ts.spare;
	for ( size_t i = ts.spareDone; i < sp.size(); i++ )
		sp[i].cluster = SampleCluster( sp[i] );
	std::sort( sp.begin(), sp.end(), []( const EyeSample &a, const EyeSample &b ) {
		return a.cluster != b.cluster ? a.cluster < b.cluster : SampleOrder( a, b );
	} );
	size_t m = 0;
	for ( size_t i = 0; i < sp.size(); i++ )
	{
		if ( sp[i].cluster >= 0 && ( m == 0 || sp[m - 1].cluster != sp[i].cluster ) )
			sp[m++] = sp[i];
	}
	sp.resize( m );
	ts.spareDone = m;
}

static inline void SpareGrown( TileScratch &ts )
{
	if ( ts.spare.size() >= ts.spareDone + SPARE_BATCH )
		CompactSpare( ts );
}

// The leaf of lattice height k on the line (x, y), and its sample (the cluster rule reads the leaf of
// the float position, SampleCluster).
static inline int HeightLeaf( double x, double y, long long k, double spacing, int source, int sky, EyeSample &s )
{
	s = MakeSample( dvec3( x, y, k * spacing ), source, sky );
	return PointLeaf( dvec3( s.x, s.y, s.z ) );
}

// The cluster rule's candidates among the dropped interior heights k0..k1 of the lattice line (x, y)
// (#142): for each leaf the run passes through, its first height there, the only one of the run's
// heights in that leaf CompactSpare could keep (one line: same float x and y, so sample order is z
// order, and of two heights that round to one float z the smaller k). Listing every height (-eyeverify's reference does) keeps the same per
// cluster, without a sample per height: a tall piece's interior was most of a tile's PointLeaf
// calls and of its candidate sorting. Along one vertical line each leaf's heights are consecutive:
// PointLeaf takes a node's side from the sign of nx x + ny y + nz z - dist, which for a fixed float
// (x, y) is a monotone function of the float z (each rounded step is monotone, and the float z is
// monotone in k), so each node side is a run of heights and so is each leaf (an intersection of node
// sides). So a leaf at both ends of a stretch holds all of it, and a leaf change is found by a
// gallop and a bisection: a few PointLeaf calls per leaf crossed.
static void SpareRun( TileScratch &ts, double x, double y, long long k0, long long k1, double spacing, int source, int sky )
{
	EyeSample s, lastS, m, badS;
	const int last = HeightLeaf( x, y, k1, spacing, source, sky, lastS );
	long long k = k0;
	int leaf = last;
	s = lastS;
	if ( k0 < k1 )
		leaf = HeightLeaf( x, y, k0, spacing, source, sky, s );
	for ( ;; )
	{
		const int c = dleafs[leaf].cluster;
		if ( c >= 0 )
		{
			s.cluster = c;
			ts.spare.push_back( s );
		}
		if ( leaf == last )
			return;		// it holds the rest of the run
		// k..good in 'leaf', bad the first height known past it
		long long good = k, bad = k1;
		int badLeaf = last;
		badS = lastS;
		for ( long long step = 1; good + step < bad; step *= 2 )
		{
			const long long t = good + step;
			const int lt = HeightLeaf( x, y, t, spacing, source, sky, m );
			if ( lt != leaf )
			{
				bad = t;
				badLeaf = lt;
				badS = m;
				break;
			}
			good = t;
		}
		while ( bad - good > 1 )
		{
			const long long t = good + ( bad - good ) / 2;
			const int lt = HeightLeaf( x, y, t, spacing, source, sky, m );
			if ( lt == leaf )
				good = t;
			else
			{
				bad = t;
				badLeaf = lt;
				badS = m;
			}
		}
		k = bad;
		leaf = badLeaf;
		s = badS;
	}
}

// The lattice lines whose samples can lie in r (a float position in r: TILE_PAD past
// it), and with the shell rule the ring of lines around them, which the shell test
// reads (#39: one ring, and none without the shell).
static void TileLineRange( const TileRect &r, double spacing, bool shell, double &i0, double &i1, double &j0, double &j1 )
{
	const double ring = shell ? 1 : 0;
	i0 = floor( ( r.x0 - TILE_PAD ) / spacing ) - ring;
	i1 = ceil( ( r.x1 + TILE_PAD ) / spacing ) + ring;
	j0 = floor( ( r.y0 - TILE_PAD ) / spacing ) - ring;
	j1 = ceil( ( r.y1 + TILE_PAD ) / spacing ) + ring;
}

// A tile is made in strips of this many lattice columns (#142), each strip with its ring of columns
// for the shell test: a strip's spans, lines and raw samples are all that is held at once, so what a
// thread holds while it makes a tile no longer grows with the square of 1/spacing (d1_trainstation_02
// at 2u held 670 MB of raw samples and 86 MB of spans over 32 threads). The ring costs each strip two
// columns of ColumnSpan work more on each side (20 columns for its 16).
static const int TILE_STRIP_LINES = 16;

// Where SampleTilePieces hands a tile's samples instead of appending them to 'out' (#142): each
// strip's sorted samples in turn (each strip's all come after the one before's in sample order),
// then the cluster rule's additions, sorted, which fall anywhere among them (at no float point a
// strip's sample has). The store's generator packs them as they come (TilePacker), so no thread
// holds a tile's samples as EyeSamples.
struct TileSink
{
	virtual void Strip( const EyeSample *s, size_t n ) = 0;
	virtual void Late( const EyeSample *s, size_t n ) = 0;
};

// One strip of SampleTilePieces: the samples whose float x lies in [rs.x0, rs.x1) (rs is r's
// rows), sorted and deduplicated, appended to 'out'; the kept samples' clusters merged into ts.kept
// and the cluster rule's candidates added to ts.spare. Returns the samples made before the dedupe.
static size_t SampleTileStrip( const EyePiece *const *pieces, const SpareChord *spare, size_t nSpare, double spacing, bool shell,
							   bool clusters, int sky, const TileRect &rs, TileScratch &ts, std::vector<EyeSample> &out,
							   const int *under, int underStride, int coarser, const EyeOccluders *occ, bool reference, TileSink *sink )
{
	ts.spans.clear();
	ts.lines.clear();
	ts.raw.clear();
	double ci0, ci1, cj0, cj1;
	TileLineRange( rs, spacing, shell, ci0, ci1, cj0, cj1 );
	double lo, hi;
	for ( size_t u = 0; u < ts.use.size(); u++ )
	{
		const size_t k = ts.use[u];
		const EyePiece &p = *pieces[k];
		bool near = BoundsMeet( p.mins, p.maxs, rs, TILE_PAD );
		if ( near )
		{
			for ( size_t v = 0; v < p.verts.size(); v++ )
				PushIn( ts.raw, p.verts[v], p.source, sky, rs );
			if ( p.kind == EYE_SEGMENT )
				SegmentSamples( p.verts[0], p.verts[1], p.source, spacing, sky, rs, ts.raw );
		}
		if ( p.kind != EYE_POLY )
			continue;
		double i0 = MAX( ceil( ( p.mins.x - EYE_TOUCH ) / spacing ), ci0 ), i1 = MIN( floor( ( p.maxs.x + EYE_TOUCH ) / spacing ), ci1 );
		double j0 = MAX( ceil( ( p.mins.y - EYE_TOUCH ) / spacing ), cj0 ), j1 = MIN( floor( ( p.maxs.y + EYE_TOUCH ) / spacing ), cj1 );
		for ( long long i = (long long)i0; i0 <= i1 && i <= (long long)i1; i++ )
		{
			for ( long long j = (long long)j0; j0 <= j1 && j <= (long long)j1; j++ )
			{
				if ( !ColumnSpan( p, i * spacing, j * spacing, lo, hi ) )
					continue;
				TileSpan s;
				s.i = i;
				s.j = j;
				s.lo = lo;
				s.hi = hi;
				s.source = p.source;
				ts.spans.push_back( s );
			}
		}
		if ( !near )
			continue;
		if ( under )
		{
			for ( int c = 0; c < underStride; c++ )
				UnderCoverColumns( p, under[k * underStride + c], spacing, sky, rs, ts.raw );
		}
		else
		{
			// worked out once per piece and tile, not per strip
			for ( int c = 0; c <= coarser; c++ )
			{
				int &steps = ts.under[u * ( coarser + 1 ) + c];
				if ( steps < 0 )
					steps = UnderCoverSteps( p, ldexp( spacing, c ) );
				UnderCoverColumns( p, steps, spacing, sky, rs, ts.raw );
			}
		}
	}
	if ( clusters )
	{
		for ( size_t k = 0; k < nSpare; k++ )
		{
			const SpareChord &c = spare[k];
			if ( c.u0 <= 0 )
				PushIn( ts.spare, c.a, c.source, sky, rs );
			if ( c.u1 >= 1 )
				PushIn( ts.spare, c.b, c.source, sky, rs );
			SegmentSamples( c.a, c.b, c.source, spacing, sky, rs, ts.spare, c.u0, c.u1 );
			SpareGrown( ts );
		}
	}

	// merge the spans of each line (touching within EYE_TOUCH merges)
	std::vector<TileSpan> &sp = ts.spans;
	std::sort( sp.begin(), sp.end(), []( const TileSpan &a, const TileSpan &b ) {
		if ( a.i != b.i )
			return a.i < b.i;
		if ( a.j != b.j )
			return a.j < b.j;
		if ( a.lo != b.lo )
			return a.lo < b.lo;
		if ( a.hi != b.hi )
			return a.hi < b.hi;
		return a.source < b.source;
	} );
	size_t w = 0;
	for ( size_t s = 0; s < sp.size(); )
	{
		size_t e = s + 1;
		while ( e < sp.size() && sp[e].i == sp[s].i && sp[e].j == sp[s].j )
			e++;
		const double x = sp[s].i * spacing, y = sp[s].j * spacing;
		if ( clusters && InRect( MakeSample( dvec3( x, y, 0 ), 0, sky ), rs ) )
		{
			// every piece's own span ends: the merged span keeps only its own
			for ( size_t q = s; q < e; q++ )
			{
				ts.spare.push_back( MakeSample( dvec3( x, y, sp[q].lo ), sp[q].source, sky ) );
				ts.spare.push_back( MakeSample( dvec3( x, y, sp[q].hi ), sp[q].source, sky ) );
			}
			SpareGrown( ts );
		}
		TileLine L;
		L.i = sp[s].i;
		L.j = sp[s].j;
		L.first = (int)w;
		TileSpan cur = sp[s];
		for ( size_t q = s + 1; q < e; q++ )
		{
			if ( sp[q].lo <= cur.hi + EYE_TOUCH )
			{
				cur.hi = MAX( cur.hi, sp[q].hi );
				cur.source = MIN( cur.source, sp[q].source );
			}
			else
			{
				sp[w++] = cur;
				cur = sp[q];
			}
		}
		sp[w++] = cur;
		L.count = (int)w - L.first;
		ts.lines.push_back( L );
		s = e;
	}
	sp.resize( w );

	// the keep rule's stretches (EyeOccluders): each solid near the strip, grown by the step less
	// its part deeper than the step, on each of the strip's lines it can reach (a solid the strip's
	// z range rules out could only add stretches no lattice height of the strip lies in)
	ts.keep.clear();
	if ( shell && occ && occ->Count() && !sp.empty() )
	{
		double zmin = 1e300, zmax = -1e300;
		for ( size_t s = 0; s < sp.size(); s++ )
		{
			zmin = MIN( zmin, sp[s].lo );
			zmax = MAX( zmax, sp[s].hi );
		}
		double li0, li1, lj0, lj1;
		TileLineRange( rs, spacing, false, li0, li1, lj0, lj1 );
		// a hair past the step on both sides, so a height exactly a step deep, or exactly a step
		// out from a slanted face, stays kept whatever the rounding (the safe side)
		const double deep = spacing * ( 1.0 + 1e-9 ) + 1e-6;
		ts.occCand.clear();
		occ->hash.Query( li0 * spacing - deep, lj0 * spacing - deep, li1 * spacing + deep, lj1 * spacing + deep, ts.occCand );
		double klo, khi, slo, shi;
		for ( size_t c = 0; c < ts.occCand.size(); c++ )
		{
			const int o = ts.occCand[c];
			if ( occ->zlo[o] - deep > zmax || occ->zhi[o] + deep < zmin )
				continue;
			const XYBox &b = occ->box[o];
			const double i0 = MAX( ceil( ( b.x0 - deep ) / spacing ), li0 ), i1 = MIN( floor( ( b.x1 + deep ) / spacing ), li1 );
			const double j0 = MAX( ceil( ( b.y0 - deep ) / spacing ), lj0 ), j1 = MIN( floor( ( b.y1 + deep ) / spacing ), lj1 );
			for ( long long i = (long long)i0; i0 <= i1 && i <= (long long)i1; i++ )
			{
				for ( long long j = (long long)j0; j0 <= j1 && j <= (long long)j1; j++ )
				{
					const int l = FindLine( ts.lines, i, j );
					if ( l < 0 || !occ->Column( o, i * spacing, j * spacing, deep, klo, khi ) )
						continue;
					// the skin: the grown stretch less the shrunk one (none in a solid thinner than 2 steps)
					if ( occ->Column( o, i * spacing, j * spacing, -deep, slo, shi ) && slo < shi )
					{
						KeepSpan lower = { l, klo, slo }, upper = { l, shi, khi };
						ts.keep.push_back( lower );
						ts.keep.push_back( upper );
					}
					else
					{
						KeepSpan k = { l, klo, khi };
						ts.keep.push_back( k );
					}
				}
			}
		}
		std::sort( ts.keep.begin(), ts.keep.end(), []( const KeepSpan &a, const KeepSpan &b ) {
			return a.line != b.line ? a.line < b.line : a.lo < b.lo;
		} );
	}

	// each line in the strip: its merged spans' ends, and the lattice heights between them that
	// are not interior; the interior ones are the cluster rule's, as runs (SpareRun)
	static const int NB[8][2] = { { -1, -1 }, { -1, 0 }, { -1, 1 }, { 0, -1 }, { 0, 1 }, { 1, -1 }, { 1, 0 }, { 1, 1 } };
	size_t keepAt = 0;
	for ( size_t l = 0; l < ts.lines.size(); l++ )
	{
		const TileLine &L = ts.lines[l];
		const double x = L.i * spacing, y = L.j * spacing;
		// this line's keep stretches: [k0, k1) of ts.keep
		while ( keepAt < ts.keep.size() && ts.keep[keepAt].line < (int)l )
			keepAt++;
		const size_t k0 = keepAt;
		size_t k1 = k0;
		while ( k1 < ts.keep.size() && ts.keep[k1].line == (int)l )
			k1++;
		if ( !InRect( MakeSample( dvec3( x, y, 0 ), 0, sky ), rs ) )
			continue;
		int nb[8];
		bool ring = shell;
		for ( int m = 0; m < 8 && ring; m++ )
		{
			nb[m] = FindLine( ts.lines, L.i + NB[m][0], L.j + NB[m][1] );
			ring = nb[m] >= 0;
		}
		for ( int s = L.first; s < L.first + L.count; s++ )
		{
			const TileSpan &span = sp[s];
			ts.raw.push_back( MakeSample( dvec3( x, y, span.lo ), span.source, sky ) );
			if ( span.hi > span.lo )
				ts.raw.push_back( MakeSample( dvec3( x, y, span.hi ), span.source, sky ) );
			bool inRun = false;
			long long run0 = 0, run1 = 0;	// the run of dropped heights being gathered
			for ( long long k = FirstAbove( span.lo, spacing ); k * spacing < span.hi; k++ )
			{
				const double z = k * spacing;
				bool interior = ring;
				for ( int m = 0; m < 8 && interior; m++ )
					interior = LineHolds( ts, nb[m], z );
				// the keep rule: never dropped inside an occluder solid or within a step of one
				for ( size_t q = k0; q < k1 && interior; q++ )
				{
					if ( ts.keep[q].lo <= z && z <= ts.keep[q].hi )
					{
						interior = false;
						ts.occKept++;
					}
				}
				if ( !interior )
					ts.raw.push_back( MakeSample( dvec3( x, y, z ), span.source, sky ) );
				else if ( clusters && reference )
					ts.spare.push_back( MakeSample( dvec3( x, y, z ), span.source, sky ) );
				else if ( clusters )
				{
					if ( inRun && run1 == k - 1 )
						run1 = k;
					else
					{
						if ( inRun )
							SpareRun( ts, x, y, run0, run1, spacing, span.source, sky );
						inRun = true;
						run0 = run1 = k;
					}
				}
			}
			if ( inRun )
				SpareRun( ts, x, y, run0, run1, spacing, span.source, sky );
		}
		if ( clusters )
			SpareGrown( ts );
	}

	if ( clusters )
	{
		const size_t had = ts.kept.size();
		for ( size_t i = 0; i < ts.raw.size(); i++ )
		{
			ts.raw[i].cluster = SampleCluster( ts.raw[i] );
			ts.kept.push_back( ts.raw[i].cluster );
		}
		std::sort( ts.kept.begin() + had, ts.kept.end() );
		std::inplace_merge( ts.kept.begin(), ts.kept.begin() + had, ts.kept.end() );
		ts.kept.erase( std::unique( ts.kept.begin(), ts.kept.end() ), ts.kept.end() );
	}
	size_t made = ts.raw.size();
	std::sort( ts.raw.begin(), ts.raw.end(), SampleOrder );
	ts.raw.erase( std::unique( ts.raw.begin(), ts.raw.end(), []( const EyeSample &a, const EyeSample &b ) {
		return a.x == b.x && a.y == b.y && a.z == b.z;
	} ), ts.raw.end() );
	if ( sink )
		sink->Strip( ts.raw.data(), ts.raw.size() );
	else
		out.insert( out.end(), ts.raw.begin(), ts.raw.end() );
	return made;
}

// The samples of 'pieces' (one layer) whose float (x, y) lie in r, sorted and
// deduplicated, appended to 'out'. Every piece that reaches r's lattice lines
// (TileLineRange, EYE_TOUCH past them) or r itself (TILE_PAD past it) must be in
// 'pieces' (and every such clipped chord in 'spare'); others add nothing. A lattice
// sample's source is the lowest of the spans merged into its span (only
// viewpoints, which are never polys, need their own). 'under' gives each piece's
// UnderCoverSteps, 'underStride' of them per piece (a refinement level's: one per level
// up to it, #39 stage C); NULL: worked out here at this spacing and, with 'coarser' > 0,
// at 2, 4, ... 2^coarser times it too. Each chord is sampled at this spacing.
// 'clusters' (a BSP is loaded): no eye cluster is lost to the smaller set. The
// samples the full lattice and the whole chords had and this set drops (interior
// lattice heights, a piece's span ends inside a merged span, a clipped chord's
// own samples) can be the only ones in a cluster (a thin leaf no lattice line
// crosses), and bw_vis keeps visible every face a cluster with no sample may
// see. So for each cluster those reach in the tile and no kept sample of the
// tile does, the first of them in sample order is kept too (more eyes only keep
// more faces visible: the safe side). The kept samples get their leaf cluster here
// (of the float position). 'spareClusters' (or NULL): the clusters of every
// candidate the rule looked at, sorted, for -eyeverify. 'occ' (or NULL): the occluder solids of
// the keep rule (EyeOccluders), with the shell rule only; ts.occKept then counts the lattice
// heights it kept that the shell rule drops (before the dedupe). Returns the samples made
// before the dedupe.
// The tile is made in strips of columns (TILE_STRIP_LINES, #142); sample order is x first, so
// the strips' sorted samples, strip after strip, are the tile's. The cluster rule is the tile's:
// its kept clusters and candidates gather over the strips, and the few samples it adds are merged
// in at the end (each lies in a cluster no kept sample does, so at no kept sample's float point).
// 'reference' (-eyeverify's brute-force side): the whole tile as one strip and every dropped
// interior height listed as a candidate, the way the generator was before #142. 'sink' (or NULL):
// gets the samples instead of 'out' (TileSink).
static size_t SampleTilePieces( const EyePiece *const *pieces, size_t n, const SpareChord *spare, size_t nSpare,
								double spacing, bool shell, bool clusters, int sky, const TileRect &r, TileScratch &ts,
								std::vector<EyeSample> &out, const int *under = NULL, int underStride = 1, int coarser = 0,
								std::vector<int> *spareClusters = NULL, const EyeOccluders *occ = NULL, bool reference = false,
								TileSink *sink = NULL )
{
	ts.spare.clear();
	ts.spareDone = 0;
	ts.kept.clear();
	ts.occKept = 0;
	// the pieces that can add a sample (their lattice lines in the tile's range, or r within
	// TILE_PAD), and the x extent of everything that can: the strips cover that
	double ci0, ci1, cj0, cj1;
	TileLineRange( r, spacing, shell, ci0, ci1, cj0, cj1 );
	ts.use.clear();
	double xlo = 1e300, xhi = -1e300;
	for ( size_t k = 0; k < n; k++ )
	{
		const EyePiece &p = *pieces[k];
		bool use = BoundsMeet( p.mins, p.maxs, r, TILE_PAD );
		if ( !use && p.kind == EYE_POLY )
		{
			const double i0 = MAX( ceil( ( p.mins.x - EYE_TOUCH ) / spacing ), ci0 ), i1 = MIN( floor( ( p.maxs.x + EYE_TOUCH ) / spacing ), ci1 );
			const double j0 = MAX( ceil( ( p.mins.y - EYE_TOUCH ) / spacing ), cj0 ), j1 = MIN( floor( ( p.maxs.y + EYE_TOUCH ) / spacing ), cj1 );
			use = i0 <= i1 && j0 <= j1;
		}
		if ( !use )
			continue;
		ts.use.push_back( (int)k );
		xlo = MIN( xlo, p.mins.x );
		xhi = MAX( xhi, p.maxs.x );
	}
	if ( !under )
		ts.under.assign( ts.use.size() * ( coarser + 1 ), -1 );
	if ( clusters )
	{
		for ( size_t k = 0; k < nSpare; k++ )
		{
			const dvec3 d = spare[k].b - spare[k].a;
			const double xa = spare[k].a.x + d.x * spare[k].u0, xb = spare[k].a.x + d.x * spare[k].u1;
			xlo = MIN( xlo, MIN( xa, xb ) );
			xhi = MAX( xhi, MAX( xa, xb ) );
		}
	}
	// strip boundaries halfway between lattice columns, clamped to r: they split r's float x
	// range into consecutive half-open stretches, so every sample falls in exactly one strip
	int strips = 1;
	long long ia = 0;
	if ( !reference && xlo <= xhi )
	{
		const double a = MAX( r.x0, xlo - 1.0 ), b = MIN( r.x1, xhi + 1.0 );
		if ( a < b )
		{
			ia = (long long)floor( a / spacing );
			const long long ib = (long long)ceil( b / spacing );
			strips = (int)( ( ib - ia ) / TILE_STRIP_LINES + 1 );
		}
	}
	size_t made = 0;
	const size_t out0 = out.size();
	for ( int s = 0; s < strips; s++ )
	{
		TileRect rs = r;
		if ( s > 0 )
			rs.x0 = MIN( MAX( ( ia + (long long)s * TILE_STRIP_LINES - 0.5 ) * spacing, r.x0 ), r.x1 );
		if ( s < strips - 1 )
			rs.x1 = MIN( MAX( ( ia + (long long)( s + 1 ) * TILE_STRIP_LINES - 0.5 ) * spacing, r.x0 ), r.x1 );
		if ( rs.x0 >= rs.x1 )
			continue;
		made += SampleTileStrip( pieces, spare, nSpare, spacing, shell, clusters, sky, rs, ts, out, under, underStride, coarser, occ,
								 reference, sink );
	}

	if ( clusters )
	{
		// one dropped sample per cluster, ascending, each its cluster's first in sample order
		CompactSpare( ts );
		if ( spareClusters )
			spareClusters->clear();
		ts.raw.clear();
		for ( size_t i = 0; i < ts.spare.size(); i++ )
		{
			const EyeSample &s = ts.spare[i];
			if ( spareClusters )
				spareClusters->push_back( s.cluster );
			if ( !std::binary_search( ts.kept.begin(), ts.kept.end(), s.cluster ) )
				ts.raw.push_back( s );
		}
		made += ts.raw.size();
		// merged into the tile's sorted samples from the back (no two share a float point)
		std::sort( ts.raw.begin(), ts.raw.end(), SampleOrder );
		if ( sink )
		{
			sink->Late( ts.raw.data(), ts.raw.size() );
			return made;
		}
		const size_t nk = out.size() - out0, na = ts.raw.size();
		out.resize( out.size() + na );
		size_t i = nk, j = na, at = out0 + nk + na;
		while ( j > 0 )
		{
			if ( i > 0 && SampleOrder( ts.raw[j - 1], out[out0 + i - 1] ) )
				out[--at] = out[out0 + --i];
			else
				out[--at] = ts.raw[--j];
		}
	}
	return made;
}

void SampleEyeTile( const std::vector<EyePiece> &pieces, double spacing, double scale, int sky, double x0, double y0,
					double x1, double y1, std::vector<EyeSample> &out, int coarser,
					const std::vector< std::vector<DPlane> > *occluders, long long *occKept )
{
	std::vector<const EyePiece *> ptrs( pieces.size() );
	for ( size_t i = 0; i < pieces.size(); i++ )
		ptrs[i] = &pieces[i];
	TileRect r = { x0, y0, x1, y1 };
	TileScratch ts;
	EyeOccluders occ;
	if ( occluders )
	{
		ConvexShape s;
		for ( size_t i = 0; i < occluders->size(); i++ )
		{
			if ( ConvexFromPlanes( ( *occluders )[i].data(), (int)( *occluders )[i].size(), s ) )
				occ.Add( s );
		}
		occ.Finish();
	}
	SampleTilePieces( ptrs.data(), ptrs.size(), NULL, 0, spacing, EyeShellOn( spacing * scale ), false, sky, r, ts,
					  out, NULL, 1, coarser, NULL, occluders ? &occ : NULL );
	if ( occKept )
		*occKept = ts.occKept;
}

void SampleEyePiece( const EyePiece &p, double spacing, std::vector<EyeSample> &out )
{
	std::vector<EyePiece> one( 1, p );
	// scale 1: a real-layer tile, so the shell rule is decided by 'spacing' itself
	SampleEyeTile( one, spacing, 1.0, -1, -1e30, -1e30, 1e30, 1e30, out );
}

//-----------------------------------------------------------------------------
// Path chords (#39): an arc or surf-flight chord is kept only where it lies
// outside every real poly piece (each grown by EYE_TOUCH); inside one, the
// shell of that piece already holds every eye the chord would add.
//-----------------------------------------------------------------------------
// The parameter interval [t0, t1] of a -> b inside p grown by EYE_TOUCH
// (n . x <= d + EYE_TOUCH; a closed piece, so touching is inside). False when the
// chord misses it. Kept inside the piece's box as well, as ColumnSpan is (#143): a sliver's
// planes alone can reach hundreds of units past its vertices, and a chord part there would be
// dropped as inside the piece with no eye of the piece near it.
static bool ChordInside( const dvec3 &a, const dvec3 &b, const EyePiece &p, double &t0, double &t1 )
{
	dvec3 d = b - a;
	t0 = 0;
	t1 = 1;
	for ( int ax = 0; ax < 3; ax++ )
	{
		// a + d t within [mins - EYE_TOUCH, maxs + EYE_TOUCH] along the axis
		const double lo = p.mins[ax] - EYE_TOUCH, hi = p.maxs[ax] + EYE_TOUCH;
		if ( fabs( d[ax] ) < 1e-300 )
		{
			if ( a[ax] < lo || a[ax] > hi )
				return false;
			continue;
		}
		double u = ( lo - a[ax] ) / d[ax], v = ( hi - a[ax] ) / d[ax];
		if ( u > v )
			std::swap( u, v );
		t0 = MAX( t0, u );
		t1 = MIN( t1, v );
		if ( t0 > t1 )
			return false;
	}
	for ( size_t k = 0; k < p.planes.size(); k++ )
	{
		const DPlane &pl = p.planes[k];
		double num = pl.d + EYE_TOUCH - DDot( pl.n, a ), den = DDot( pl.n, d );
		if ( fabs( den ) < 1e-300 )
		{
			if ( num < 0 )
				return false;
			continue;
		}
		double t = num / den;
		if ( den > 0 )
			t1 = MIN( t1, t );
		else
			t0 = MAX( t0, t );
		if ( t0 > t1 )
			return false;
	}
	return true;
}

// The parts of a -> b outside the intervals (sorted by start; they merge where
// they meet), appended to 'parts' as pairs of ends; a part shorter than
// EYE_SPLIT_EPS is left out (both its ends lie on the volume). Returns the kept
// length.
static double ChordKeptParts( const dvec3 &a, const dvec3 &b, const std::pair<double, double> *iv, size_t n,
							  std::vector<dvec3> &parts )
{
	const dvec3 d = b - a;
	const double len = DLength( d );
	if ( !n )
	{
		parts.push_back( a );
		parts.push_back( b );
		return len;
	}
	double kept = 0, from = 0;
	size_t k = 0;
	while ( true )
	{
		double to = k < n ? iv[k].first : 1.0;
		if ( to > from && ( to - from ) * len >= EYE_SPLIT_EPS )
		{
			parts.push_back( from <= 0 ? a : a + d * from );
			parts.push_back( to >= 1 ? b : a + d * to );
			kept += ( to - from ) * len;
		}
		if ( k >= n )
			break;
		double end = iv[k].second;
		for ( k++; k < n && iv[k].first <= end; k++ )
			end = MAX( end, iv[k].second );
		from = end;
		if ( from >= 1 )
			break;
	}
	return kept;
}

void ClipEyeChord( const dvec3 &a, const dvec3 &b, const std::vector<EyePiece> &polys, std::vector<dvec3> &parts )
{
	std::vector< std::pair<double, double> > iv;
	double t0, t1;
	for ( size_t i = 0; i < polys.size(); i++ )
	{
		if ( polys[i].kind == EYE_POLY && ChordInside( a, b, polys[i], t0, t1 ) )
			iv.push_back( std::make_pair( t0, t1 ) );
	}
	std::sort( iv.begin(), iv.end() );
	parts.clear();
	ChordKeptParts( a, b, iv.data(), iv.size(), parts );
}

//-----------------------------------------------------------------------------
// Per-thread accumulation
//-----------------------------------------------------------------------------
// A viewpoint piece with a sample in a solid leaf: which camera (EyePiece::viewpoint),
// which of its pieces, and that sample.
struct SolidViewHit
{
	int viewpoint, part, source;
	dvec3 at;
};

// A path chord (#39): one EYE_SEGMENT of an eye curve along a free arc or a surf
// flight (ArcChordEyes' rule), before it is clipped to its parts outside the
// real poly pieces.
struct PathChord
{
	dvec3 a, b;
	int source;
};

// A real poly piece's hold on a path chord: the parameter interval inside it.
struct ChordHit
{
	int chord;
	double t0, t1;
};

// A segment or point the tiles sample (ladder segments, the kept path parts, the
// loose pieces), or a clipped path chord a -> b (SpareChord: its own samples only
// keep clusters).
enum { TILESEG_SEGMENT = 0, TILESEG_POINT, TILESEG_SPARE };
struct TileSeg
{
	dvec3 a, b;
	double u0, u1;
	int source;
	int kind;
};

// A tile of one layer: 0 the real one, k + 1 sky camera k's copy.
struct TileKey
{
	int layer, tx, ty;
	bool operator<( const TileKey &o ) const
	{
		if ( layer != o.layer )
			return layer < o.layer;
		if ( tx != o.tx )
			return tx < o.tx;
		return ty < o.ty;
	}
	bool operator==( const TileKey &o ) const { return layer == o.layer && tx == o.tx && ty == o.ty; }
};

// A fan eye candidate (#39): a piece's sample at the fan spacing, keyed by its fan cell
// ('set' 0 for the real layer, k + 1 for sky camera k's copies).
struct FanCand
{
	long long cell;
	int set;
	FanEye eye;
};

// The fan cell order, then within a cell the first sample in (x, y, z) order (a viewpoint's
// ahead of another source at one point, then the lowest source, as SampleOrder).
static bool FanCandLess( const FanCand &a, const FanCand &b )
{
	if ( a.set != b.set )
		return a.set < b.set;
	if ( a.cell != b.cell )
		return a.cell < b.cell;
	const FanEye &p = a.eye, &q = b.eye;
	if ( p.x != q.x )
		return p.x < q.x;
	if ( p.y != q.y )
		return p.y < q.y;
	if ( p.z != q.z )
		return p.z < q.z;
	bool vp = IsViewpointSource( p.source ), vq = IsViewpointSource( q.source );
	if ( vp != vq )
		return vp;
	return p.source < q.source;
}

// Sorted by FanCandLess, one candidate kept per cell.
static void CompactFanCands( std::vector<FanCand> &c )
{
	std::sort( c.begin(), c.end(), FanCandLess );
	c.erase( std::unique( c.begin(), c.end(), []( const FanCand &a, const FanCand &b ) {
		return a.set == b.set && a.cell == b.cell;
	} ), c.end() );
}

// A ride sweep (pass 0, item = node item) or special piece (pass 1, item =
// special item), kept for the tiles; one thread makes all of an item's, in order.
struct ListedPiece
{
	int pass, item;
	EyePiece piece;
	std::vector<int> under;		// per layer: its UnderCoverSteps (EmitPiece)
};

// A piece's cluster and one tile of the piece's layer it reaches (#39): the store finds a
// cluster's samples in the tiles listed for it.
struct ClusterTile
{
	int cluster;
	TileKey key;
	bool operator<( const ClusterTile &o ) const { return cluster != o.cluster ? cluster < o.cluster : key < o.key; }
	bool operator==( const ClusterTile &o ) const { return cluster == o.cluster && key == o.key; }
};

struct EyeThread
{
	std::vector<unsigned char> clusters;
	std::vector<EyeBound> region;		// per cluster, see MarkRegion (sized by the first piece it emits)
	std::vector< std::vector<dvec3> > regionPts;		// per cluster: the exact hull points beside it (#155)
	std::vector<EyePiece> keep;
	std::vector<int> cand, chordCand;
	std::vector<const GrownPolytope *> obs;
	std::vector<EyePiece> pieces, tmp, eye;
	std::vector<float> arcTimes;		// ArcChordTimes' chord end times
	int pieces_[EYESRC_COUNT];
	int mapped;
	std::vector<SolidViewHit> solidViews;				// viewpoint pieces with a sample in solid
	int cappedColumns;									// columns that hit FEET_MAX_PIECES
	EyeBound all;										// bound of every piece (skybox copies too)
	std::vector<ChordHit> chordHits;					// path chords inside this thread's real polys
	std::vector<ListedPiece> listed;					// ride sweeps and special pieces
	std::vector<TileKey> tileKeys;						// tiles its pieces reach (sorted and unique at times)
	size_t tileCompactAt;
	std::vector<EyeSample> viewSamples;					// a viewpoint piece's samples (the solid check)
	std::vector<FanCand> fanCands;						// fan eye candidates, one per cell at times (FanCandidates)
	size_t fanCompactAt;
	std::vector<EyeSample> fanSamples;					// a piece's samples at the fan spacing
	std::vector<int> floodStamp, floodQueue;			// FallFloodOne: per leaf the last launch that reached it; the flood
	std::vector<int> pieceCl;							// EmitPiece: the piece's clusters (t_pPieceCl)
	std::vector<ClusterTile> clTiles;					// (cluster, tile) of every piece (sorted and unique at times)
	size_t clTileCompactAt;
	std::vector<EyeSample> solidEyes;					// real viewpoint samples in a solid leaf
	std::vector<EyePiece> tilePieces;					// TileSamples: the pieces of the tile
	std::vector<int> tileFrom;							// ... where each came from: its walk node, or -2 - id of a listed
														// poly (s_TilePolys), or -1 (a segment or point)
	std::vector<const EyePiece *> tilePtrs;
	std::vector<int> tileUnder;							// ... their UnderCoverSteps
	std::vector<SpareChord> spare;						// ... the clipped path chords of the tile
	std::vector<EyeSample> tileOut;						// ... its samples (-eyeverify's reference side)
	std::vector<PackedSample> packed;					// GenerateTile: the tile's samples as they come (TilePacker)
	std::vector< std::pair<int, int> > groups;			// ... per cluster (ascending): its sample count, then its next slot
	TileScratch tile;
};

static EyeThread s_EyeThreads[MAX_TOOL_THREADS + 1];
static const CollisionWorld *s_pEyeWorld;
static const PlayerProfile *s_pEyeProfile;
static const WalkGraph *s_pEyeGraph;
static const EyeOptions *s_pEyeOpts;
static double s_EyeSpacing;					// the sample spacing in use (opts.spacing)
static EyeVolume *s_pEyeVol;
static ObstacleSet s_EyeCrouchObs, s_EyeStandObs;	// stand: built only for the stand column
static bool s_bStandColumn;					// the profile needs a stand column (see NodeEyesOne)
static std::vector<int> s_EyeNodes;			// reached nodes
static std::vector<double> s_EyeRise;		// per node: feet rise of its column
// Standing eyes get a column of their own when the crouch box raised to a
// standing eye (feet + eye_stand - eye_crouch) sticks out of the top of the
// stand box (eye_stand - eye_crouch > stand_height - crouch_height; tf: 23 >
// 20): a ceiling just over a standing player's head would cut the crouch column
// below that player's eye. Then this is eye_stand - eye_crouch (the stand
// column's rise is the crouch column's minus this, so both reach the same eye
// top); 0 when the crouch column holds every standing eye (hl2: 36 = 36).
static double s_EyeStandLift;
static std::vector<int> s_MoverIndex;		// (convex, pose) -> graph.movers index, by s_MoverKey
static std::vector<long long> s_MoverKey;
// #39: the path chords (free arcs, then surf flights, in graph order) and their
// XY index, alive while the poly passes record ChordHits
static std::vector<PathChord> s_PathChords;
static CXYHash s_PathHash;
// What the tiles are made from, besides the walk graph, s_EyeRise and the
// obstacle sets (stage B will generate tiles after BuildEyeVolume returns, so
// these are its inputs): the reached nodes by XY (s_NodeHash, by s_EyeNodes
// item; a tile rebuilds their pieces with NodePieces), the ride sweeps and
// special volumes (s_TilePolys), the segments and points (s_TileSegs), one XY
// index over both (s_TileHash: polys first), and the tiles any piece reaches.
static CXYHash s_NodeHash;
// per s_EyeNodes item: the XY box of its pieces, as NodePieces made them in the
// node pass. Taken from the pieces, not the polygon: a sliver's hull can reach
// far past its polygon (d1_trainstation_02 node 51774, a zero-width polygon,
// gives a 13500u piece), and a tile must rebuild every node piece that reaches
// it or its samples are lost (#39).
static std::vector<XYBox> s_NodeBox;
static std::vector<unsigned char> s_NodeUsed;	// the node made a piece
static std::vector< std::vector<int> > s_NodeUnder;	// per s_EyeNodes item: per piece (NodePieces order), per layer, its
													// UnderCoverSteps
static std::vector<EyePiece> s_TilePolys;
static std::vector<int> s_TilePolyUnder;	// per s_TilePolys piece, per layer: its UnderCoverSteps
static std::vector<TileSeg> s_TileSegs;
static CXYHash s_TileHash;
static std::vector<TileKey> s_Tiles;		// every tile any piece reaches, in canonical order: the store's tile ids
static int s_nLayers;						// 1 + sky cameras
static EyeStore *s_pEyeSetStore;					// the level-0 store (the eye set's, EyeVolume::store)
static std::atomic<int> s_UnrecordedWarned, s_UnplacedWarned;

// The tile generator's context (#39 stage C): a store's tiles are made at the spacing of its
// context. Level 0 is the eye set (s_EyeSpacing: -eyespacing);
// refinement level k halves it k times. The pieces, the tile table and the cluster tile lists
// do not depend on the spacing, so every level reads the same ones. Per poly piece and layer a
// level's tiles also need its UnderCoverSteps at the spacing of every level up to theirs
// (UnderCoverColumns): level 0's come from the piece pass (s_NodeUnder, s_TilePolyUnder), a
// finer level's are worked out the first time a tile needs them and kept ('under': a pure
// function of the piece and the spacing, so which thread computes one first changes nothing).
struct EyeGen
{
	int level;
	double spacing;		// the real lattice step: s_EyeSpacing / 2^level
	bool shell;			// EyeShellOn( spacing ): the level's own spacing decides
	EyeStore *store;	// the store whose tiles these are
	std::unique_ptr< std::atomic<int>[] > under;	// level >= 1: per entry (s_UnderOfs), -1 until worked out
	EyeGen() : level( 0 ), spacing( 0 ), shell( false ), store( NULL ) {}
};
static EyeGen s_Gen[EYE_MAX_REFINE + 1];
// The entries of EyeGen::under: per s_EyeNodes item its first (its pieces x s_nLayers follow, as in
// s_NodeUnder), then the s_TilePolys (as s_TilePolyUnder) from the last one on
static std::vector<size_t> s_UnderOfs;

// One finished eye piece: its clusters, its skybox copies, the tiles it reaches.
// A viewpoint in solid is a camera the engine draws from with no cluster: every
// cluster is then drawn (the view cluster -1 has no PVS). It adds no eye cluster:
// bw_vis keeps visible the faces its samples in solid see instead (#76), so one
// misplaced cubemap does not switch hiding off for the whole map. Skybox copies
// of the eye volume are not viewpoints in that sense: the 3D skybox pass takes
// its PVS from the sky_camera origin (added as a viewpoint), and copies that
// reach into the skybox room's solid are common (every CS:S map tried has them)
// without the real world showing in the skybox.
bool IsViewpointSource( int source )
{
	return source == EYESRC_CUBEMAP || source == EYESRC_CAMERA || source == EYESRC_VIEWCONTROL || source == EYESRC_CLI ||
		   source == EYESRC_SKYCAMERA;
}

// The side of a tile of layer 'layer' (0: the real one, k + 1: sky camera k's copy), in the layer's own
// coordinates: EYE_TILE real units, EYE_TILE / scale in a skybox copy. A sample belongs to the tile
// floor(x / side), floor(y / side) of its float position (MakeTileFrame, InRect).
static double LayerTileSide( const EyeVolume &ev, int layer )
{
	return layer ? EYE_TILE / ev.skyScales[layer - 1] : EYE_TILE;
}

// The tile coordinates (inclusive) of one layer, tile side 'side', whose rectangles meet the XY box
// [x0, x1] x [y0, y1] grown by 'pad'.
static void TileRange( double side, double x0, double y0, double x1, double y1, double pad, int &tx0, int &tx1, int &ty0, int &ty1 )
{
	tx0 = (int)floor( ( x0 - pad ) / side );
	tx1 = (int)floor( ( x1 + pad ) / side );
	ty0 = (int)floor( ( y0 - pad ) / side );
	ty1 = (int)floor( ( y1 + pad ) / side );
}

// The tiles of one layer (tile side 'side') that the bounds reach.
static void MarkTiles( EyeThread &t, int layer, double side, const dvec3 &mins, const dvec3 &maxs )
{
	int tx0, tx1, ty0, ty1;
	TileRange( side, mins.x, mins.y, maxs.x, maxs.y, TILE_PAD, tx0, tx1, ty0, ty1 );
	for ( int tx = tx0; tx <= tx1; tx++ )
	{
		for ( int ty = ty0; ty <= ty1; ty++ )
		{
			TileKey k = { layer, tx, ty };
			t.tileKeys.push_back( k );
		}
	}
	if ( t.tileKeys.size() >= t.tileCompactAt )
	{
		std::sort( t.tileKeys.begin(), t.tileKeys.end() );
		t.tileKeys.erase( std::unique( t.tileKeys.begin(), t.tileKeys.end() ), t.tileKeys.end() );
		t.tileCompactAt = MAX( (size_t)1 << 16, 2 * t.tileKeys.size() );
	}
	// every cluster the piece marked (t.pieceCl, from its PieceClusters call) lists these tiles
	std::sort( t.pieceCl.begin(), t.pieceCl.end() );
	t.pieceCl.erase( std::unique( t.pieceCl.begin(), t.pieceCl.end() ), t.pieceCl.end() );
	for ( size_t c = 0; c < t.pieceCl.size(); c++ )
	{
		for ( int tx = tx0; tx <= tx1; tx++ )
		{
			for ( int ty = ty0; ty <= ty1; ty++ )
			{
				ClusterTile k = { t.pieceCl[c], { layer, tx, ty } };
				t.clTiles.push_back( k );
			}
		}
	}
	t.pieceCl.clear();
	if ( t.clTiles.size() >= t.clTileCompactAt )
	{
		std::sort( t.clTiles.begin(), t.clTiles.end() );
		t.clTiles.erase( std::unique( t.clTiles.begin(), t.clTiles.end() ), t.clTiles.end() );
		t.clTileCompactAt = MAX( (size_t)1 << 16, 2 * t.clTiles.size() );
	}
}

// The fan eye candidates of one piece of one layer (#39): its samples at the layer's fan
// spacing 'fs' by the plain sampler (vertices, a segment's points, the full lattice, no
// shell), each with its leaf cluster; with vis data one in no cluster is left out. The fan
// cell key packs 21 bits per axis around 2^20 (VIS_MIN_FAN_SPACING keeps it in range).
static void FanCandidates( EyeThread &t, const EyePiece &p, int set, double fs, int sky )
{
	const TileRect everywhere = { -1e30, -1e30, 1e30, 1e30 };
	const EyePiece *pp = &p;
	t.fanSamples.clear();
	SampleTilePieces( &pp, 1, NULL, 0, fs, false, false, sky, everywhere, t.tile, t.fanSamples );
	const bool vis = s_pEyeVol->numClusters > 0;
	for ( size_t i = 0; i < t.fanSamples.size(); i++ )
	{
		const EyeSample &s = t.fanSamples[i];
		int c = SampleCluster( s );
		if ( c < 0 && vis )
			continue;
		long long x = (long long)floor( s.x / fs ) + ( 1 << 20 ), y = (long long)floor( s.y / fs ) + ( 1 << 20 ),
				  z = (long long)floor( s.z / fs ) + ( 1 << 20 );
		FanCand f;
		f.cell = ( x << 42 ) | ( y << 21 ) | z;
		f.set = set;
		f.eye.x = s.x;
		f.eye.y = s.y;
		f.eye.z = s.z;
		f.eye.cluster = c;
		f.eye.sky = sky;
		f.eye.source = s.source;
		t.fanCands.push_back( f );
	}
	if ( t.fanCands.size() >= t.fanCompactAt )
	{
		CompactFanCands( t.fanCands );
		t.fanCompactAt = MAX( (size_t)1 << 16, 2 * t.fanCands.size() );
	}
}

// The path chords a real poly piece holds, and where (#39).
static void RecordChordHits( EyeThread &t, const EyePiece &p )
{
	if ( s_PathChords.empty() )
		return;
	t.chordCand.clear();
	s_PathHash.Query( p.mins.x - EYE_TOUCH, p.mins.y - EYE_TOUCH, p.maxs.x + EYE_TOUCH, p.maxs.y + EYE_TOUCH, t.chordCand );
	for ( size_t k = 0; k < t.chordCand.size(); k++ )
	{
		const PathChord &c = s_PathChords[t.chordCand[k]];
		if ( MIN( c.a.x, c.b.x ) > p.maxs.x + EYE_TOUCH || MAX( c.a.x, c.b.x ) < p.mins.x - EYE_TOUCH ||
			 MIN( c.a.y, c.b.y ) > p.maxs.y + EYE_TOUCH || MAX( c.a.y, c.b.y ) < p.mins.y - EYE_TOUCH ||
			 MIN( c.a.z, c.b.z ) > p.maxs.z + EYE_TOUCH || MAX( c.a.z, c.b.z ) < p.mins.z - EYE_TOUCH )
			continue;
		ChordHit h;
		if ( ChordInside( c.a, c.b, p, h.t0, h.t1 ) )
		{
			h.chord = t.chordCand[k];
			t.chordHits.push_back( h );
		}
	}
}

static thread_local int t_EyeNode = -1;	// the walk node whose pieces NodeEyesOne is emitting (-traceeye), else -1

// -tracejson: the -traceeye pieces as records (EyeTracePiece, bw_vis.h), for the
// JSON writer. TraceEyePiece runs on the piece pass's many threads, so the store
// is a file static filled under its own mutex; the reader sorts it, so the file
// never depends on thread timing.
static bool s_bTraceEyePieces = false;
static std::mutex s_TraceEyeMutex;
static std::vector<EyeTracePiece> s_TraceEyePieces;

void BwVis_SetTraceEyePieces( bool on )
{
	s_bTraceEyePieces = on;
}

void BwVis_GetTraceEyePieces( std::vector<EyeTracePiece> &out )
{
	std::lock_guard<std::mutex> lock( s_TraceEyeMutex );
	out = s_TraceEyePieces;
	s_TraceEyePieces.clear();
	std::sort( out.begin(), out.end(), []( const EyeTracePiece &a, const EyeTracePiece &b ) {
		if ( a.point != b.point )
			return a.point < b.point;
		if ( a.source != b.source )
			return a.source < b.source;
		if ( a.node != b.node )
			return a.node < b.node;
		if ( a.kind != b.kind )
			return a.kind < b.kind;
		if ( a.verts.size() != b.verts.size() )
			return a.verts.size() < b.verts.size();
		for ( size_t k = 0; k < a.verts.size(); k++ )
		{
			if ( a.verts[k].x != b.verts[k].x )
				return a.verts[k].x < b.verts[k].x;
			if ( a.verts[k].y != b.verts[k].y )
				return a.verts[k].y < b.verts[k].y;
			if ( a.verts[k].z != b.verts[k].z )
				return a.verts[k].z < b.verts[k].z;
		}
		return a.mins.x != b.mins.x ? a.mins.x < b.mins.x : a.maxs.x < b.maxs.x;
	} );
}

// -traceeye: name a real piece that holds a traced point within 0.05u (log only): a poly
// around it (inside its planes and its box), a segment passing it, or a vertex (a point
// piece's included) at it. It names pieces, not samples: the samples are made per tile, not
// here, and whether one lies at the point depends on the spacing and the shell rule.
static void TraceEyePiece( const EyePiece &p )
{
	if ( s_pEyeOpts->traceEyes.empty() )
		return;
	for ( size_t e = 0; e < s_pEyeOpts->traceEyes.size(); e++ )
	{
		const dvec3 &q = s_pEyeOpts->traceEyes[e];
		const double tol = 0.05;
		bool hit = false;
		for ( size_t v = 0; v < p.verts.size() && !hit; v++ )
			hit = fabs( p.verts[v].x - q.x ) <= tol && fabs( p.verts[v].y - q.y ) <= tol && fabs( p.verts[v].z - q.z ) <= tol;
		if ( !hit && p.kind == EYE_SEGMENT && p.verts.size() == 2 )
		{
			const dvec3 ab = p.verts[1] - p.verts[0];
			const double L2 = DDot( ab, ab );
			double u = L2 > 0 ? DDot( q - p.verts[0], ab ) / L2 : 0;
			u = u < 0 ? 0 : ( u > 1 ? 1 : u );
			const dvec3 c = p.verts[0] + ab * u;
			hit = fabs( c.x - q.x ) <= tol && fabs( c.y - q.y ) <= tol && fabs( c.z - q.z ) <= tol;
		}
		// a poly: inside its box as well as its planes, as the tiles read it (a flat hull's planes
		// need not bound it across its flat axis; its box does)
		if ( !hit && p.kind == EYE_POLY && !p.planes.empty() )
		{
			hit = q.x >= p.mins.x - tol && q.x <= p.maxs.x + tol && q.y >= p.mins.y - tol && q.y <= p.maxs.y + tol &&
				  q.z >= p.mins.z - tol && q.z <= p.maxs.z + tol;
			for ( size_t k = 0; k < p.planes.size() && hit; k++ )
				hit = DDot( p.planes[k].n, q ) - p.planes[k].d <= tol * DLength( p.planes[k].n );
		}
		if ( !hit )
			continue;
		// The block goes out in as few Msg calls as its length allows: the piece pass runs on many
		// threads, and line-by-line calls let another thread's output land between the lines.
		const bool ofNode = p.source == EYESRC_NODE || p.source == EYESRC_RIDE;
		// -tracejson: the same piece as a record, beside the Msg text (the node as
		// -traceeye prints it, or -1 for a piece no node emits)
		if ( s_bTraceEyePieces )
		{
			std::lock_guard<std::mutex> lock( s_TraceEyeMutex );
			EyeTracePiece rec;
			rec.point = (int)e;
			rec.source = p.source;
			rec.node = ofNode ? t_EyeNode : -1;
			rec.kind = p.kind;
			rec.verts = p.verts;
			rec.mins = p.mins;
			rec.maxs = p.maxs;
			s_TraceEyePieces.push_back( rec );
		}
		std::string text;
		char line[512];
		Q_snprintf( line, sizeof( line ),
					"trace eye (%.3f %.3f %.3f): source %d, node %d, piece kind %d, %d verts, box (%.3f %.3f %.3f) - (%.3f %.3f %.3f)\n",
					q.x, q.y, q.z, p.source, ofNode ? t_EyeNode : -1, p.kind, (int)p.verts.size(), p.mins.x, p.mins.y, p.mins.z,
					p.maxs.x, p.maxs.y, p.maxs.z );
		text += line;
		for ( size_t v = 0; v < p.verts.size(); v++ )
		{
			Q_snprintf( line, sizeof( line ), "    v %.3f %.3f %.3f\n", p.verts[v].x, p.verts[v].y, p.verts[v].z );
			text += line;
			if ( text.size() > 2048 )
			{
				Msg( "%s", text.c_str() );
				text.clear();
			}
		}
		if ( ofNode && t_EyeNode >= 0 )
		{
			const WalkNode &wn = s_pEyeGraph->nodes[t_EyeNode];
			Q_snprintf( line, sizeof( line ), "    node plane %.17g %.17g %.17g %.17g, rise %.17g\n", wn.plane.n.x, wn.plane.n.y,
						wn.plane.n.z, wn.plane.d, s_EyeRise[t_EyeNode] );
			text += line;
			for ( size_t v = 0; v < wn.poly.size(); v++ )
			{
				Q_snprintf( line, sizeof( line ), "    node poly %.17g %.17g %.17g\n", wn.poly[v].x, wn.poly[v].y, wn.poly[v].z );
				text += line;
				if ( text.size() > 2048 )
				{
					Msg( "%s", text.c_str() );
					text.clear();
				}
			}
		}
		if ( !text.empty() )
			Msg( "%s", text.c_str() );
	}
}

// 'count': a kept path part is not counted (eyes.pieces counts the chords made). 'under'
// (or NULL): per layer, the piece's UnderCoverSteps at the layer's spacing (0 unless a poly).
static void EmitPiece( EyeThread &t, const EyePiece &p, bool count = true, int *under = NULL )
{
	const EyeVolume &ev = *s_pEyeVol;
	if ( t.region.empty() )
	{
		t.region.assign( t.clusters.size(), EyeBound() );
		t.regionPts.assign( t.clusters.size(), std::vector<dvec3>() );
	}
	t_pRegion = &t.region;
	t_pRegionPts = &t.regionPts;
	t_pPieceCl = &t.pieceCl;
	t.pieceCl.clear();
	PieceClusters( p, t.clusters );
	if ( under )
		under[0] = p.kind == EYE_POLY ? UnderCoverSteps( p, s_EyeSpacing ) : 0;
	if ( count )
		t.pieces_[p.source]++;
	for ( size_t i = 0; i < p.verts.size(); i++ )
		t.all.Add( p.verts[i] );
	TraceEyePiece( p );
	// A viewpoint with a sample in a solid leaf (cluster -1): bw_vis keys its rule for
	// viewpoints in solid off exactly those samples (s_SolidEyes), so the list names
	// every viewpoint that has one, not only those wholly in solid. One entry per
	// piece here (its first such sample); the gather keeps one per viewpoint.
	// Viewpoint pieces are points and segments: their samples are the tiles' own.
	// Every such sample goes to EyeVolume::solidEyes as well: they are the tile samples of a
	// viewpoint piece (its vertices and a segment's points), and the tiles' dedupe keeps a
	// viewpoint's sample at its point, so the gather's sort and dedupe give the samples of
	// viewpoints in solid of the whole eye set, in its order (#39).
	if ( IsViewpointSource( p.source ) )
	{
		const TileRect everywhere = { -1e30, -1e30, 1e30, 1e30 };
		t.viewSamples.clear();
		for ( size_t i = 0; i < p.verts.size(); i++ )
			PushIn( t.viewSamples, p.verts[i], p.source, -1, everywhere );
		if ( p.kind == EYE_SEGMENT )
			SegmentSamples( p.verts[0], p.verts[1], p.source, s_EyeSpacing, -1, everywhere, t.viewSamples );
		bool hit = false;
		for ( size_t i = 0; i < t.viewSamples.size(); i++ )
		{
			dvec3 at( t.viewSamples[i].x, t.viewSamples[i].y, t.viewSamples[i].z );
			if ( dleafs[PointLeaf( at )].cluster >= 0 )
				continue;
			t.solidEyes.push_back( t.viewSamples[i] );
			if ( hit )
				continue;
			hit = true;
			SolidViewHit h;
			h.viewpoint = p.viewpoint;
			h.part = p.viewPart;
			h.source = p.source;
			h.at = at;
			t.solidViews.push_back( h );
		}
	}
	if ( s_pEyeOpts->keepPieces )
		t.keep.push_back( p );
	if ( p.kind == EYE_POLY )
		RecordChordHits( t, p );
	MarkTiles( t, 0, LayerTileSide( ev, 0 ), p.mins, p.maxs );
	FanCandidates( t, p, 0, s_pEyeOpts->fanSpacing, -1 );
	for ( size_t k = 0; k < ev.skyOrigins.size(); k++ )
	{
		EyePiece m;
		SkyMapPiece( p, ev.skyOrigins[k], ev.skyScales[k], m );
		m.sky = (int)k + 1;
		t.pieceCl.clear();
		PieceClusters( m, t.clusters );
		if ( under )
			under[k + 1] = m.kind == EYE_POLY ? UnderCoverSteps( m, s_EyeSpacing / ev.skyScales[k] ) : 0;
		FanCandidates( t, m, (int)k + 1, s_pEyeOpts->fanSpacing / ev.skyScales[k], (int)k );
		t.mapped++;
		for ( size_t i = 0; i < m.verts.size(); i++ )
			t.all.Add( m.verts[i] );
		if ( s_pEyeOpts->keepPieces )
			t.keep.push_back( m );
		// a mapped piece is 1/scale the size, and so are its tiles
		MarkTiles( t, (int)k + 1, LayerTileSide( ev, (int)k + 1 ), m.mins, m.maxs );
	}
	t_pRegion = NULL;
	t_pRegionPts = NULL;
	t_pPieceCl = NULL;
}

// A piece the tiles need that no node rebuilds: a ride sweep or special piece.
static void EmitListed( EyeThread &t, int pass, int item, const EyePiece &p )
{
	ListedPiece lp;
	lp.under.assign( s_nLayers, 0 );
	EmitPiece( t, p, true, lp.under.data() );
	lp.pass = pass;
	lp.item = item;
	lp.piece = p;
	t.listed.push_back( lp );
}

// Obstacles of a posture whose boxes meet [mins, maxs].
static void QueryObstacles( EyeThread &t, const ObstacleSet &obs, const dvec3 &mins, const dvec3 &maxs )
{
	t.cand.clear();
	t.obs.clear();
	obs.hash.Query( mins.x, mins.y, maxs.x, maxs.y, t.cand );
	for ( size_t k = 0; k < t.cand.size(); k++ )
	{
		const GrownPolytope &q = ( *obs.polys )[t.cand[k]];
		if ( q.maxs.z < mins.z || q.mins.z > maxs.z )
			continue;
		t.obs.push_back( &q );
	}
}

static int MoverLookup( int convex, int pose )
{
	long long key = (long long)convex * 65536 + pose;
	std::vector<long long>::const_iterator it = std::lower_bound( s_MoverKey.begin(), s_MoverKey.end(), key );
	if ( it == s_MoverKey.end() || *it != key )
		return -1;
	return s_MoverIndex[it - s_MoverKey.begin()];
}

// x at pose p -> the same model point at pose q
static dvec3 PoseToPose( const DTransform &p, const DTransform &q, const dvec3 &x )
{
	dvec3 r = x - p.origin;
	// R^T r / scale
	dvec3 l( p.m[0][0] * r.x + p.m[1][0] * r.y + p.m[2][0] * r.z, p.m[0][1] * r.x + p.m[1][1] * r.y + p.m[2][1] * r.z,
			 p.m[0][2] * r.x + p.m[1][2] * r.y + p.m[2][2] * r.z );
	l = l * ( 1.0 / p.scale );
	return q.Apply( l );
}

// A hull of points that lie in a plane or on a line (a sliver's segments, or a
// sweep of them along their own plane) is thickened by this along each axis.
static const double EYE_FLAT_PAD = WALK_SHRINK;
// Ride sweeps of rotating movers: the swing is cut into equal steps, at most
// RIDE_MAX_STEPS, so that the chord between two steps' positions of the point
// farthest from the hinge strays at most RIDE_SAGITTA from its arc. The hull of
// the steps is then grown by the sagitta the steps actually leave (at most
// RIDE_SAGITTA unless the step cap binds), so it holds the whole swing.
static const double RIDE_SAGITTA = 1.0;
static const int RIDE_MAX_STEPS = 64;

// The hull of 'pts' as a piece, grown by 'pad' (every plane moved out by it,
// which holds every point within pad of the hull). A flat or collinear set is
// thickened by EYE_FLAT_PAD first. 'pts' may be extended.
static bool HullPiece( std::vector<dvec3> &pts, double pad, int source, EyePiece &out )
{
	if ( pts.empty() )
		return false;
	if ( !EyePolyFromPoints( pts, out ) )
	{
		size_t n = pts.size();
		for ( size_t i = 0; i < n; i++ )
		{
			pts.push_back( pts[i] + dvec3( EYE_FLAT_PAD, 0, 0 ) );
			pts.push_back( pts[i] + dvec3( 0, EYE_FLAT_PAD, 0 ) );
			pts.push_back( pts[i] + dvec3( 0, 0, EYE_FLAT_PAD ) );
		}
		if ( !EyePolyFromPoints( pts, out ) )
			return false;
	}
	if ( pad > 0 )
	{
		std::vector<DPlane> planes( out.planes );
		for ( size_t k = 0; k < planes.size(); k++ )
			planes[k].d += pad;
		EyePiece grown;
		if ( EyePolyFromPlanes( planes, grown ) )
			out = grown;
		else
		{
			// the hull's vertices moved to the corners of a cube of half size
			// pad: the cube holds the ball of radius pad
			std::vector<dvec3> cube;
			for ( size_t i = 0; i < out.verts.size(); i++ )
			{
				for ( int c = 0; c < 8; c++ )
					cube.push_back( out.verts[i] + dvec3( ( c & 1 ) ? pad : -pad, ( c & 2 ) ? pad : -pad, ( c & 4 ) ? pad : -pad ) );
			}
			if ( EyePolyFromPoints( cube, grown ) )
				out = grown;
		}
	}
	out.source = source;
	return true;
}

// The points whose hull holds 'verts' (at pose p, transform xp) carried with
// the mover through link (p, q) to pose q (xq): the two ends, and for a rotating
// mover the steps between them (MoverSweepPose, RIDE_SAGITTA). 'pad' gets how
// far the hull must be grown to hold the swing: 0 for a translation, whose sweep
// of a convex piece is exactly the hull of its two ends.
static void RideSweepPoints( const MoverEntity &me, int p, int q, const DTransform &xp, const DTransform &xq,
							 const std::vector<dvec3> &verts, std::vector<dvec3> &pts, double &pad )
{
	pts = verts;
	for ( size_t k = 0; k < verts.size(); k++ )
		pts.push_back( PoseToPose( xp, xq, verts[k] ) );
	pad = 0;
	if ( !me.rotating || p < 0 || q < 0 || p >= (int)me.poseAngles.size() || q >= (int)me.poseAngles.size() )
		return;
	// the hinge is on the axis, so no point is farther than this from the axis
	double rmax = 0;
	for ( size_t k = 0; k < verts.size(); k++ )
		rmax = MAX( rmax, DLength( verts[k] - me.hingeOrigin ) );
	// one angle changes, so the swing is one rotation by this much
	double swing = DLength( me.poseAngles[q] - me.poseAngles[p] ) * ( EYE_PI / 180.0 );
	if ( !( swing > 0 ) || !( rmax > 0 ) )
		return;
	int steps = 1;
	if ( rmax > RIDE_SAGITTA )
		steps = (int)ceil( swing / ( 2.0 * acos( 1.0 - RIDE_SAGITTA / rmax ) ) );
	steps = MAX( 1, MIN( steps, RIDE_MAX_STEPS ) );
	for ( int k = 1; k < steps; k++ )
	{
		DTransform xm = MoverSweepPose( me, p, q, (double)k / steps );
		for ( size_t i = 0; i < verts.size(); i++ )
			pts.push_back( PoseToPose( xp, xm, verts[i] ) );
	}
	// a vertex on its arc between two steps lies within r (1 - cos(step / 2))
	// of the chord between them; a piece point is a convex combination of the
	// vertices, so it lies within the largest of those of the hull
	double half = 0.5 * swing / steps;
	pad = half < 0.5 * EYE_PI ? rmax * ( 1.0 - cos( half ) ) : 2.0 * rmax;
}

static void RideSweep( EyeThread &t, int item, const MoverEntity &me, int p, int q, const DTransform &xp,
					   const DTransform &xq, const std::vector<dvec3> &verts )
{
	std::vector<dvec3> pts;
	double pad;
	RideSweepPoints( me, p, q, xp, xq, verts, pts, pad );
	EyePiece sw;
	if ( HullPiece( pts, pad, EYESRC_RIDE, sw ) )
		EmitListed( t, 0, item, sw );
}

// A node's eye pieces, all collected in t.eye (the ride sweep moves each):
// - the crouch-feet column raised by eye_crouch;
// - with s_EyeStandLift, the stand-feet column raised by eye_stand;
// - the dead view, eye_dead up to the crouch eye: that prism lies
//   inside the crouch box on the floor, so it needs no obstacle clip.
// The piece pass and every tile that needs the node build them with this, so
// both get the same pieces (#39). Returns the columns that hit FEET_MAX_PIECES.
// Every piece lies over the node's polygon, or within EYE_FLAT_PAD of it (a
// thickened hull): inside its XY box grown by that.
static int NodePieces( EyeThread &t, int ni )
{
	const WalkGraph &g = *s_pEyeGraph;
	const PlayerProfile &prof = *s_pEyeProfile;
	const WalkNode &node = g.nodes[ni];
	double rise = s_EyeRise[ni];
	t_EyeNode = ni;
	double dead = MIN( prof.eyeDead, prof.eyeCrouch );
	std::vector<const GrownPolytope *> none;
	int capped = 0;
	t.eye.clear();

	dvec3 mins = node.mins, maxs = node.maxs;
	maxs.z += rise;
	QueryObstacles( t, s_EyeCrouchObs, mins, maxs );
	t.pieces.clear();
	capped += FeetColumn( node.poly, node.plane, rise, t.obs, WALK_SHRINK, t.pieces );
	for ( size_t p = 0; p < t.pieces.size(); p++ )
		t.eye.push_back( Translated( t.pieces[p], dvec3( 0, 0, prof.eyeCrouch ) ) );

	double standRise = rise - s_EyeStandLift;
	if ( s_EyeStandLift > 0 && standRise > 0 )
	{
		maxs = node.maxs;
		maxs.z += standRise;
		QueryObstacles( t, s_EyeStandObs, mins, maxs );
		t.tmp.clear();
		capped += FeetColumn( node.poly, node.plane, standRise, t.obs, WALK_SHRINK, t.tmp );
		for ( size_t p = 0; p < t.tmp.size(); p++ )
			t.eye.push_back( Translated( t.tmp[p], dvec3( 0, 0, prof.eyeStand ) ) );
	}

	t.tmp.clear();
	if ( dead < prof.eyeCrouch )
		FeetColumn( node.poly, node.plane, prof.eyeCrouch - dead, none, WALK_SHRINK, t.tmp );
	for ( size_t p = 0; p < t.tmp.size(); p++ )
		t.eye.push_back( Translated( t.tmp[p], dvec3( 0, 0, dead ) ) );

	// No crouch column piece. Either (a) the prism did not build (a sliver
	// polygon: FeetColumn with no obstacles fails too), or (b) the obstacles
	// removed all of it (an underside within the build tolerance of the floor
	// all over the node).
	// (a): the hull of the polygon's vertical segments from the dead view up to
	// the column top, thickened when flat. It holds the corner segments, the
	// dead-view segments and the column over the sliver's edges, and it ignores
	// the obstacles (over-reach, the safe direction).
	// (b): the column's real eyes are the crouch eyes on the floor (there is no
	// room above them), and those are the dead-view prism's top face; a profile
	// with no dead-view prism (eye_crouch <= eye_dead) gets the crouch-eye
	// polygon instead.
	// Both cases also get the corner segments (below).
	if ( t.pieces.empty() )
	{
		t.tmp.clear();
		FeetColumn( node.poly, node.plane, rise, none, WALK_SHRINK, t.tmp );
		std::vector<dvec3> pts;
		bool sliver = t.tmp.empty();
		if ( sliver )
		{
			for ( size_t k = 0; k < node.poly.size(); k++ )
			{
				pts.push_back( node.poly[k] + dvec3( 0, 0, dead ) );
				pts.push_back( node.poly[k] + dvec3( 0, 0, prof.eyeCrouch + rise ) );
			}
		}
		else if ( !( dead < prof.eyeCrouch ) )
		{
			for ( size_t k = 0; k < node.poly.size(); k++ )
				pts.push_back( node.poly[k] + dvec3( 0, 0, prof.eyeCrouch ) );
		}
		EyePiece e;
		if ( HullPiece( pts, 0.0, EYESRC_NODE, e ) )
			t.eye.push_back( e );
		// Always also the corner segments, dead view to the top. A thin hull is
		// sampled only at its vertices (the grid misses it), so they are what puts
		// samples at every height along the column; and an empty column can also
		// come from a failed clip, not only from obstacles covering it all. They
		// only add eyes (over-reach, safe).
		for ( size_t k = 0; k < node.poly.size(); k++ )
			t.eye.push_back( SegmentPiece( node.poly[k] + dvec3( 0, 0, dead ),
										   node.poly[k] + dvec3( 0, 0, prof.eyeCrouch + rise ), EYESRC_NODE ) );
	}
	for ( size_t p = 0; p < t.eye.size(); p++ )
		t.eye[p].source = EYESRC_NODE;
	return capped;
}

static void NodeEyesOne( int iThread, int item )
{
	// -traceeye prints t_EyeNode (NodePieces sets it) with a node or ride piece: cleared when this
	// node is done, so no later piece on this thread can be printed with a stale node
	struct TraceNodeEnd
	{
		~TraceNodeEnd() { t_EyeNode = -1; }
	} traceNodeEnd;
	EyeThread &t = s_EyeThreads[iThread];
	const WalkGraph &g = *s_pEyeGraph;
	const PlayerProfile &prof = *s_pEyeProfile;
	int ni = s_EyeNodes[item];
	const WalkNode &node = g.nodes[ni];
	double rise = s_EyeRise[ni];
	double dead = MIN( prof.eyeDead, prof.eyeCrouch );
	t.cappedColumns += NodePieces( t, ni );
	XYBox box = { DBL_MAX, DBL_MAX, -DBL_MAX, -DBL_MAX };
	std::vector<int> &under = s_NodeUnder[item];
	under.assign( t.eye.size() * s_nLayers, 0 );
	for ( size_t p = 0; p < t.eye.size(); p++ )
	{
		EmitPiece( t, t.eye[p], true, &under[p * s_nLayers] );
		box.x0 = MIN( box.x0, t.eye[p].mins.x );
		box.y0 = MIN( box.y0, t.eye[p].mins.y );
		box.x1 = MAX( box.x1, t.eye[p].maxs.x );
		box.y1 = MAX( box.y1, t.eye[p].maxs.y );
	}
	s_NodeBox[item] = box;
	s_NodeUsed[item] = !t.eye.empty();

	// rides: every eye piece swept with its mover to every linked pose
	if ( node.category != CAT_TOPS_ONLY )
		return;
	const SourceConvex &sc = s_pEyeWorld->convexes[node.convex];
	int mi = MoverLookup( node.convex, node.pose );
	if ( mi < 0 )
		return;
	for ( size_t m = 0; m < g.moverEnts.size(); m++ )
	{
		const MoverEntity &me = g.moverEnts[m];
		if ( me.entity != sc.entityIndex )
			continue;
		for ( size_t l = 0; l < me.links.size(); l++ )
		{
			int other = -1;
			if ( me.links[l].first == node.pose )
				other = me.links[l].second;
			else if ( me.links[l].second == node.pose )
				other = me.links[l].first;
			int oi = other >= 0 ? MoverLookup( node.convex, other ) : -1;
			if ( oi < 0 )
				continue;
			const DTransform &xp = g.movers[mi].xf, &xq = g.movers[oi].xf;
			// The rider's feet move with the floor, but the eye stays world-up of
			// them. Sweeping an eye piece with the mover keeps it right only when the
			// world up does not tilt: a yaw-only change (yaw is the outermost Euler
			// rotation, about world z). A pitch or roll swing instead sweeps the floor
			// polygon and hangs the whole eye column (dead view to the top) world-up
			// off every swept point, ignoring obstacles (over-reach, safe).
			bool tilts = me.rotating && node.pose < (int)me.poseAngles.size() && other < (int)me.poseAngles.size() &&
						 ( fabs( me.poseAngles[other].x - me.poseAngles[node.pose].x ) > 1e-9 ||
						   fabs( me.poseAngles[other].z - me.poseAngles[node.pose].z ) > 1e-9 );
			if ( tilts )
			{
				// Only the feet rotate; the offset is a fixed world vector, so the
				// pad sized from the feet (their distance from the hinge) stays valid
				// after adding it: (hull + ball(pad)) + segment = hull(feet steps +
				// segment) + ball(pad). Do not sweep the raised points instead: that
				// rotates the offset, the very tilt this branch exists to avoid.
				std::vector<dvec3> feet, pts;
				double pad;
				RideSweepPoints( me, node.pose, other, xp, xq, node.poly, feet, pad );
				for ( size_t k = 0; k < feet.size(); k++ )
				{
					pts.push_back( feet[k] + dvec3( 0, 0, dead ) );
					pts.push_back( feet[k] + dvec3( 0, 0, prof.eyeCrouch + rise ) );
				}
				EyePiece sw;
				if ( HullPiece( pts, pad, EYESRC_RIDE, sw ) )
					EmitListed( t, 0, item, sw );
				continue;
			}
			for ( size_t p = 0; p < t.eye.size(); p++ )
				RideSweep( t, item, me, node.pose, other, xp, xq, t.eye[p].verts );
		}
	}
}

// Water, ladder-brush and teleport-arrival volumes: the hull of the volume
// raised by eye_dead, eye_crouch and eye_stand (a swimmer or climber may duck,
// or die there). Obstacles inside are not
// subtracted: an eye inside a lake bed only over-reaches (a solid leaf adds no
// cluster, and rays from inside an occluder are blocked at once), and
// subtracting every displacement triangle of a lake bed cut de_aztec's 12 water
// volumes into 293k pieces (120 s).
static void VolumeEyes( EyeThread &t, int item, const GrownPolytope &vol, int source )
{
	const PlayerProfile &prof = *s_pEyeProfile;
	EyePiece base;
	std::vector<DPlane> planes = vol.planes;
	if ( !EyePolyFromPlanes( planes, base ) )
		return;
	std::vector<dvec3> pts;
	for ( size_t k = 0; k < base.verts.size(); k++ )
	{
		pts.push_back( base.verts[k] + dvec3( 0, 0, MIN( prof.eyeDead, prof.eyeCrouch ) ) );
		pts.push_back( base.verts[k] + dvec3( 0, 0, prof.eyeCrouch ) );
		pts.push_back( base.verts[k] + dvec3( 0, 0, prof.eyeStand ) );
	}
	EyePiece hull;
	if ( EyePolyFromPoints( pts, hull ) )
	{
		hull.source = source;
		EmitListed( t, 1, item, hull );
	}
}

static std::vector<int> s_EyeSpecial;	// reached special vertices with volumes

static void SpecialEyesOne( int iThread, int item )
{
	EyeThread &t = s_EyeThreads[iThread];
	const SpecialVertex &v = s_pEyeGraph->special.verts[s_EyeSpecial[item]];
	const PlayerProfile &prof = *s_pEyeProfile;
	if ( v.kind == SPECIAL_WATER )
	{
		for ( size_t k = 0; k < v.volumes.size(); k++ )
			VolumeEyes( t, item, v.volumes[k], EYESRC_WATER );
	}
	else if ( v.kind == SPECIAL_LADDER_BRUSH )
	{
		for ( size_t k = 0; k < v.volumes.size(); k++ )
			VolumeEyes( t, item, v.volumes[k], EYESRC_LADDER );
	}
	else if ( v.kind == SPECIAL_PUSH )
	{
		// a push can hold a player in the air (a lift balancing gravity): its
		// whole touch volume, not only the traced flights through it
		for ( size_t k = 0; k < v.volumes.size(); k++ )
			VolumeEyes( t, item, v.volumes[k], EYESRC_ARC );
	}
	else if ( v.kind == SPECIAL_ARRIVAL )
	{
		// a landmark arrival: anywhere in the shifted touch region
		for ( size_t k = 0; k < v.volumes.size(); k++ )
			VolumeEyes( t, item, v.volumes[k], EYESRC_TELEPORT );
	}
	else if ( v.kind == SPECIAL_LADDER )
	{
		// the climber stands on the segment; it may duck, or die there
		EmitListed( t, 1, item, SegmentPiece( v.a + dvec3( 0, 0, prof.eyeStand ), v.b + dvec3( 0, 0, prof.eyeStand ), EYESRC_LADDER ) );
		EmitListed( t, 1, item, SegmentPiece( v.a + dvec3( 0, 0, prof.eyeCrouch ), v.b + dvec3( 0, 0, prof.eyeCrouch ), EYESRC_LADDER ) );
		double dead = MIN( prof.eyeDead, prof.eyeCrouch );
		if ( dead < prof.eyeCrouch )
			EmitListed( t, 1, item, SegmentPiece( v.a + dvec3( 0, 0, dead ), v.b + dvec3( 0, 0, dead ), EYESRC_LADDER ) );
	}
}

// Traced free arcs: one segment per chord at the crouch eye (every arc is
// traced crouched). Ducking or unducking in the air moves the feet by the hull
// difference and leaves the eye where it is, so a flight's eye curve is fixed
// at launch. The rule (#42): an arc gets further curves above its crouch curve
// where a player on it can have his eye, by its posture (WalkGraph::freeArcEye,
// set where the arc is made):
//  - ARC_EYE_LIFTED, a duck-jump (traced lifted by crouch_lift): its crouch curve
//    f + crouch_lift + eye_crouch is the standing jump's eye; only where
//    eye_stand - eye_crouch exceeds crouch_lift (tf: 23 against 20) is the
//    standing jump's eye above it, by the difference.
//  - ARC_EYE_STAND, an arc not lifted whose launch can be standing (a walk-off,
//    a surf arc, a push, catapult, ladder or teleport launch, a special's jump):
//    the stand eye, f + eye_stand.
//  - ARC_EYE_CROUCHED, a plain jump from the feet point, traced crouched: a
//    player standing can jump along that same path, so it gets the stand eye
//    f + eye_stand as well. Its lifted duck-jump twin does not stand in for that:
//    it is solved from crouch_lift higher to the same landing, so it is another
//    flight (time, speed and path), and this arc is kept both when that twin is
//    blocked and when it is merely not the pair's one kept arc. Whether a standing
//    box fits along it is not traced (every arc is traced crouched), so the stand
//    eye is emitted always: more eyes only keep more faces visible. In the air a
//    crouched box may unduck as well: the box grows down by crouch_lift, so its
//    eye is the crouch eye plus the gap above (if any).
// The chords are the tracer's own: nSeg[0] over [0, tKick] (or [0, tEnd]
// without a kick), nSeg[1] over [tKick, tEnd], so each stays within its sagitta bound.
static float ArcZ( const BwArc &a, float g, float t )
{
	float g0 = g + a.dg0;
	if ( a.tKick > 0.0f && t > a.tKick )
	{
		float zk = a.oz + a.vz * a.tKick - 0.5f * g0 * a.tKick * a.tKick;
		float u = t - a.tKick;
		return zk + a.vzKick * u - 0.5f * g * u * u;
	}
	return a.oz + a.vz * t - 0.5f * g0 * t * t;
}

// A free arc's further eye curves, by its posture (see above), as heights above
// the traced path into z; returns how many (0 to 2): the stand eye of an arc that
// may start standing or is a plain jump, and the unducking crouch box's gap above
// the crouch eye of a crouched or lifted one. Surf flights are eye paths already,
// one per eye (bw_arcs.cpp SurfFlights), and get none.
static int ArcStandEye( int posture, const PlayerProfile &prof, double z[2] )
{
	int n = 0;
	double gap = prof.eyeStand - prof.eyeCrouch - prof.crouchLift;
	if ( ( posture == ARC_EYE_STAND || posture == ARC_EYE_CROUCHED ) && prof.eyeStand > prof.eyeCrouch )
		z[n++] = prof.eyeStand;
	if ( posture != ARC_EYE_STAND && gap > 0 )
		z[n++] = prof.eyeCrouch + gap;	// a crouch box unducking in the air drops its feet by crouch_lift: its eye rises by the gap (tf 3u)
	return n;
}

// freeArcs[i]'s posture; an arc with none recorded may start standing (the safe side).
static int FreeArcPosture( const WalkGraph &g, size_t i )
{
	return i < g.freeArcEye.size() ? g.freeArcEye[i] : ARC_EYE_STAND;
}

// The tracer's chord end times: nSeg[0] over [0, tKick] (or [0, tEnd] without a
// kick), nSeg[1] over [tKick, tEnd]. Returns the chord count; tt[0] is 0.
static int ArcChordTimes( const BwArc &a, float tt[] )
{
	bool kick = a.tKick > 0.0f && a.tKick < a.tEnd;
	float t0[2] = { 0.0f, kick ? a.tKick : a.tEnd }, t1[2] = { kick ? a.tKick : a.tEnd, a.tEnd };
	int ns[2] = { MAX( 1, (int)a.nSeg[0] ), kick ? MAX( 1, (int)a.nSeg[1] ) : 0 };
	int n = 0;
	tt[0] = 0.0f;
	for ( int piece = 0; piece < 2; piece++ )
		for ( int k = 1; k <= ns[piece]; k++ )
			tt[++n] = k == ns[piece] ? t1[piece] : t0[piece] + ( t1[piece] - t0[piece] ) * (float)k / (float)ns[piece];
	return n;
}

// eyeZ: the eye height above the traced path (0 for a surf flight's eye path);
// posture >= 0 adds ArcStandEye's curves for it. Writes the arc's path chords,
// chord by chord and eye by eye, from 'out' on, and returns how many (with out
// NULL it only counts them).
static int ArcChordEyes( std::vector<float> &tt, const BwArc &a, double eyeZ, int source, int posture, PathChord *out )
{
	float g = (float)s_pEyeProfile->gravity;
	const PlayerProfile &prof = *s_pEyeProfile;
	dvec3 eyes[3] = { dvec3( 0, 0, eyeZ ), dvec3( 0, 0, 0 ), dvec3( 0, 0, 0 ) };
	int nEyes = 1;
	double extraZ[2];
	int extra = posture >= 0 ? ArcStandEye( posture, prof, extraZ ) : 0;
	for ( int e = 0; e < extra; e++ )
		eyes[nEyes++] = dvec3( 0, 0, extraZ[e] );
	tt.resize( (size_t)a.nSeg[0] + a.nSeg[1] + 3 );
	int n = ArcChordTimes( a, tt.data() );
	if ( !out )
		return n * nEyes;
	int w = 0;
	dvec3 prev( a.ox, a.oy, ArcZ( a, g, 0.0f ) );
	for ( int k = 1; k <= n; k++ )
	{
		dvec3 p( a.ox + a.vx * tt[k], a.oy + a.vy * tt[k], ArcZ( a, g, tt[k] ) );
		for ( int e = 0; e < nEyes; e++ )
		{
			out[w].a = prev + eyes[e];
			out[w].b = p + eyes[e];
			out[w].source = source;
			w++;
		}
		prev = p;
	}
	return w;
}

// Path item i: free arc i (crouch eye, its posture's curves), then the surf
// flights (bw_arcs.cpp SurfFlights: eye paths already, at either eye).
static int PathItemChords( std::vector<float> &tt, int item, PathChord *out )
{
	const WalkGraph &g = *s_pEyeGraph;
	int nFree = (int)g.freeArcs.size();
	if ( item < nFree )
		return ArcChordEyes( tt, g.freeArcs[item], s_pEyeProfile->eyeCrouch, EYESRC_ARC, FreeArcPosture( g, item ), out );
	return ArcChordEyes( tt, g.surfEyes[item - nFree], 0.0, EYESRC_SURF, -1, out );
}

static std::vector<size_t> s_PathFirst;		// per path item: its first chord in s_PathChords
static std::vector<TileSeg> s_PathParts;	// the chords' kept parts, and each clipped chord whole, in chord order

static void PathChordsOne( int iThread, int item )
{
	PathItemChords( s_EyeThreads[iThread].arcTimes, item, &s_PathChords[s_PathFirst[item]] );
}

static void PathPartsOne( int iThread, int item )
{
	const TileSeg &s = s_PathParts[item];
	if ( s.kind == TILESEG_SEGMENT )
		EmitPiece( s_EyeThreads[iThread], SegmentPiece( s.a, s.b, s.source ), false );
	else if ( s.kind == TILESEG_SPARE && !s_pEyeOpts->traceEyes.empty() )
		TraceEyePiece( SegmentPiece( s.a, s.b, s.source ) );	// a clipped chord: its samples stay cluster-rule candidates
}

static std::vector<EyePiece> s_EyeLoose;	// points and segments built on the main thread
static const int MAX_VIEW_RAIL = 256;		// path corners followed from a point_viewcontrol's moveto

static void LooseEyesOne( int iThread, int item )
{
	EmitPiece( s_EyeThreads[iThread], s_EyeLoose[item] );
}

static void RunEyePass( int count, ThreadWorkerFn fn )
{
	RunThreadsBatched( count, fn );
}

// A tile's layer geometry: the rectangle, the lattice step, and the skybox mapping.
struct TileFrame
{
	int L;					// layer: 0 real, k + 1 sky camera k
	double scale, sp;
	dvec3 origin;
	TileRect r;
	double gx0, gy0, gx1, gy1;	// what reaches the tile's lattice lines (TileLineRange), in the layer's coordinates
};

static void MakeTileFrame( int tile, const EyeGen &g, TileFrame &f )
{
	const EyeVolume &ev = *s_pEyeVol;
	const TileKey &key = s_Tiles[tile];
	f.L = key.layer;
	f.scale = f.L ? ev.skyScales[f.L - 1] : 1.0;
	f.origin = f.L ? ev.skyOrigins[f.L - 1] : dvec3( 0, 0, 0 );
	const double side = LayerTileSide( ev, f.L );
	f.sp = g.spacing / f.scale;
	TileRect r = { key.tx * side, key.ty * side, ( key.tx + 1 ) * side, ( key.ty + 1 ) * side };
	f.r = r;
	double i0, i1, j0, j1;
	TileLineRange( r, f.sp, g.shell, i0, i1, j0, j1 );
	const double grow = EYE_TOUCH + TILE_PAD;
	f.gx0 = MIN( i0 * f.sp, r.x0 ) - grow;
	f.gx1 = MAX( i1 * f.sp, r.x1 ) + grow;
	f.gy0 = MIN( j0 * f.sp, r.y0 ) - grow;
	f.gy1 = MAX( j1 * f.sp, r.y1 ) + grow;
}

static inline bool FrameMeets( const TileFrame &f, const dvec3 &mins, const dvec3 &maxs )
{
	return !( maxs.x < f.gx0 || mins.x > f.gx1 || maxs.y < f.gy0 || mins.y > f.gy1 );
}

// A clipped path chord in the frame's layer, or false when its wanted stretch misses the frame.
static bool FrameSpare( const TileFrame &f, const TileSeg &s, SpareChord &c )
{
	c.a = f.L ? f.origin + s.a * ( 1.0 / f.scale ) : s.a;
	c.b = f.L ? f.origin + s.b * ( 1.0 / f.scale ) : s.b;
	c.u0 = s.u0;
	c.u1 = s.u1;
	c.source = s.source;
	dvec3 p = c.a + ( c.b - c.a ) * c.u0, q = c.a + ( c.b - c.a ) * c.u1;
	return !( MAX( p.x, q.x ) < f.gx0 || MIN( p.x, q.x ) > f.gx1 || MAX( p.y, q.y ) < f.gy0 || MIN( p.y, q.y ) > f.gy1 );
}

// Level j's UnderCoverSteps of entry 'idx' (s_UnderOfs) for the piece m, in a layer of scale 'scale'.
static int LevelUnder( int j, size_t idx, const EyePiece &m, double scale )
{
	std::atomic<int> &a = s_Gen[j].under[idx];
	int v = a.load( std::memory_order_relaxed );
	if ( v < 0 )
	{
		v = UnderCoverSteps( m, s_Gen[j].spacing / scale );
		a.store( v, std::memory_order_relaxed );
	}
	return v;
}

// One tile's samples (#39), sorted by (x, y, z), each with the leaf cluster of its float
// position, handed to 'sink' (TileSink). The pieces are every piece of the piece pass that reaches the
// tile's lattice lines (TileLineRange) or the tile, in its layer: the reached nodes' pieces
// rebuilt by NodePieces, the listed polys and the segments and points, each mapped into the
// skybox for a sky layer. It reads only the tile and what the piece pass leaves (s_NodeHash,
// s_NodeBox, s_NodeUnder, s_TilePolys, s_TileSegs, s_TileHash, the graph, s_EyeRise, the
// obstacle sets), so a tile made again gives the same samples. Returns the samples made
// before the dedupe. 'g' gives the spacing (#39 stage C); at level k each poly carries k + 1
// under-cover step counts in t.tileUnder, one per level up to k (UnderCoverColumns).
static size_t TileSamples( EyeThread &t, int tile, const EyeGen &g, TileSink *sink )
{
	TileFrame f;
	MakeTileFrame( tile, g, f );
	const int L = f.L;
	// the frame in real coordinates, for the XY indexes
	const double rx0 = ( f.gx0 - f.origin.x ) * f.scale, rx1 = ( f.gx1 - f.origin.x ) * f.scale;
	const double ry0 = ( f.gy0 - f.origin.y ) * f.scale, ry1 = ( f.gy1 - f.origin.y ) * f.scale;
	std::vector<EyePiece> &pieces = t.tilePieces;
	pieces.clear();
	t.tileFrom.clear();
	int from = -1;		// the 'add' calls' origin (TileFrom)
	t.tileUnder.clear();
	t.spare.clear();
	// 'under': the piece's level-0 UnderCoverSteps in this layer; 'idx': its entry in a finer
	// level's EyeGen::under (s_UnderOfs), or -1 for a segment or point
	auto add = [&]( const EyePiece &p, int under, long long idx ) {
		if ( L )
		{
			pieces.push_back( EyePiece() );
			SkyMapPiece( p, f.origin, f.scale, pieces.back() );
		}
		else
			pieces.push_back( p );
		const EyePiece &m = pieces.back();
		if ( !FrameMeets( f, m.mins, m.maxs ) )
		{
			pieces.pop_back();
			return;
		}
		t.tileFrom.push_back( from );
		t.tileUnder.push_back( under );
		for ( int j = 1; j <= g.level; j++ )
			t.tileUnder.push_back( idx >= 0 && m.kind == EYE_POLY ? LevelUnder( j, (size_t)idx, m, f.scale ) : 0 );
	};

	t.chordCand.clear();
	s_NodeHash.Query( rx0, ry0, rx1, ry1, t.chordCand );
	for ( size_t k = 0; k < t.chordCand.size(); k++ )
	{
		const int item = t.chordCand[k];
		const XYBox &b = s_NodeBox[item];
		if ( b.x1 < rx0 || b.x0 > rx1 || b.y1 < ry0 || b.y0 > ry1 )
			continue;
		NodePieces( t, s_EyeNodes[item] );
		from = s_EyeNodes[item];
		const std::vector<int> &under = s_NodeUnder[item];
		if ( under.size() != t.eye.size() * s_nLayers )
			Error( "bspwalk: eye tile %d: node %d rebuilt %d pieces, the piece pass made %d\n", tile, s_EyeNodes[item],
				   (int)t.eye.size(), (int)( under.size() / s_nLayers ) );
		for ( size_t p = 0; p < t.eye.size(); p++ )
			add( t.eye[p], under[p * s_nLayers + L], g.level ? (long long)( s_UnderOfs[item] + p * s_nLayers + L ) : -1 );
	}
	t.chordCand.clear();
	s_TileHash.Query( rx0, ry0, rx1, ry1, t.chordCand );
	const int nPolys = (int)s_TilePolys.size();
	for ( size_t k = 0; k < t.chordCand.size(); k++ )
	{
		int id = t.chordCand[k];
		from = id < nPolys ? -2 - id : -1;
		if ( id < nPolys )
		{
			add( s_TilePolys[id], s_TilePolyUnder[(size_t)id * s_nLayers + L],
				 g.level ? (long long)( s_UnderOfs.back() + (size_t)id * s_nLayers + L ) : -1 );
			continue;
		}
		const TileSeg &s = s_TileSegs[id - nPolys];
		if ( s.kind != TILESEG_SPARE )
		{
			add( s.kind == TILESEG_POINT ? PointPiece( s.a, s.source ) : SegmentPiece( s.a, s.b, s.source ), 0, -1 );
			continue;
		}
		SpareChord c;
		if ( FrameSpare( f, s, c ) )
			t.spare.push_back( c );
	}

	t.tilePtrs.resize( pieces.size() );
	for ( size_t i = 0; i < pieces.size(); i++ )
		t.tilePtrs[i] = &pieces[i];
	t.tileOut.clear();
	return SampleTilePieces( t.tilePtrs.data(), t.tilePtrs.size(), t.spare.data(), t.spare.size(), f.sp, g.shell, true, L - 1,
							 f.r, t.tile, t.tileOut, t.tileUnder.data(), g.level + 1, 0, NULL, &s_Occ, false, sink );
}

// A sample of eye cluster c in tile 'tile' needs the tile in c's list (EyeStoreSetup::clTiles: BuildEyeVolume
// lists the tiles of the cluster's pieces and every tile that meets the XY box of one of its leaves, and the
// sample's point lies in a leaf of the cluster). A tile missing from the list would leave the sample out of
// the cluster's facts, so the face pass would never see that eye, and a face seen only from it would be called
// hidden. So a miss is told to the store (NoteListMiss, warned once): ComputeFor then stops trusting the lists,
// makes every tile and takes every cluster's facts from every tile. That covers every miss that is seen, and a
// miss is seen only in a tile that gets generated: a sample of a needed cluster in a tile no needed cluster's
// list names is never made, so never looked at. -eyeverify, which makes every tile, is the complete check and
// fails on any miss. No sample missed its list on the fixtures, d1_trainstation_02 at 8u and 4u, or
// fightspace3 at 8u.
static void CheckClusterTile( EyeStore &store, int tile, int c, const PackedSample &s )
{
	if ( store.TileInCluster( tile, c ) )
		return;
	if ( !store.NoteListMiss() )
		return;
	const TileKey &key = s_Tiles[tile];
	Warning( "bspwalk: eye tile %d (layer %d, tile %d %d) holds a sample at (%g %g %g) of eye cluster %d, and the cluster's "
			 "tile list lacks that tile (#39). Every eye tile is made instead of only those the face pass needs: slower, "
			 "the result is the same. Please report this map\n", tile, key.layer, key.tx, key.ty, s.x, s.y, s.z, c );
}

// The cluster a sample of tile 'tile' is kept under (#39). Its float position's leaf
// cluster, when that is -1 (solid: no eye cluster) or an eye cluster (EyeVolume::clusters,
// the clusters the pieces touch, which tier A used). Otherwise (rounding put it in a cluster
// no piece touches at all) the cluster of its unrounded position, a point of the piece that
// made it, when that is an eye cluster: counted ('unrecorded'). Neither: cluster -1,
// counted ('unplaced'); it is then no eye with vis data. Never a cluster outside
// EyeVolume::clusters: the eye clusters are the piece pass's, fixed before any tile exists,
// and tier A reads them; a tile made later cannot add one. The eager list before the store
// did add the rounded cluster (an over-reach by the float rounding, about 0.001u at 16384u).
// The eye is where its piece is, so the cluster of the unrounded position is the true one
// and no sight line is lost; 0 samples took either branch on the fixtures,
// d1_trainstation_02 at 8u and 4u, and fightspace3 at 8u (261.8M samples). Either way the
// tile must be in the kept cluster's list (CheckClusterTile, TilePacker::Finish).
// The first sample of a tile that took either branch (for the warning): its position, the
// cluster of its float position and of its unrounded one. The first in the tile's order, which is
// the least float position: the cluster rule's additions come after the strips (TileSink).
struct SampleClusterNote
{
	int unrecorded, unplaced;	// 0 until one is seen; then 1 and the fields below hold the first
	float ux[3], px[3];
	double pu[3];				// the first unplaced sample's unrounded position
	int rounded[2], unrounded[2], source[2];
	SampleClusterNote() : unrecorded( 0 ), unplaced( 0 ), pu(), source() {}
	void Note( int which, const EyeSample &s, int u )
	{
		int &seen = which ? unplaced : unrecorded;
		float *p = which ? px : ux;
		if ( seen && !( s.x < p[0] || ( s.x == p[0] && ( s.y < p[1] || ( s.y == p[1] && s.z < p[2] ) ) ) ) )
			return;
		seen = 1;
		p[0] = s.x;
		p[1] = s.y;
		p[2] = s.z;
		rounded[which] = s.cluster;
		unrounded[which] = u;
		source[which] = s.source;
		if ( which )
		{
			pu[0] = s.ux;
			pu[1] = s.uy;
			pu[2] = s.uz;
		}
	}
};

static int TileSampleCluster( EyeStore &store, const EyeSample &s, EyeTileData &out, SampleClusterNote *note )
{
	const int c = s.cluster;
	if ( c < 0 )
		return c;
	if ( c < store.NumClusters() && store.PieceCluster( c ) )
		return c;
	const int u = dleafs[PointLeaf( dvec3( s.ux, s.uy, s.uz ) )].cluster;
	if ( u >= 0 && u < store.NumClusters() && store.PieceCluster( u ) )
	{
		out.unrecorded++;
		if ( note )
			note->Note( 0, s, u );
		return u;
	}
	out.unplaced++;
	if ( note )
		note->Note( 1, s, u );
	return -1;
}

// A tile's samples as a stored tile (#142: packed as they come, TileSink): grouped by cluster
// (ascending, -1 first), each group in the tile's order. Each sample is packed when it arrives,
// with the cluster it is kept under (TileSampleCluster; 'note', or NULL, gets the first unrecorded
// and the first unplaced sample), so a thread holds the tile's samples as PackedSamples only.
// Finish checks the cluster tile lists in the tile's order and groups the samples (a stable
// counting sort by cluster).
struct TilePacker : TileSink
{
	EyeThread &t;
	int tile;
	EyeStore &store;
	EyeTileData &out;
	SampleClusterNote *note;

	TilePacker( EyeThread &t_, int tile_, EyeStore &store_, EyeTileData &out_, SampleClusterNote *note_ )
		: t( t_ ), tile( tile_ ), store( store_ ), out( out_ ), note( note_ )
	{
		t.packed.clear();
	}
	PackedSample Pack( const EyeSample &s )
	{
		PackedSample p;
		p.x = s.x;
		p.y = s.y;
		p.z = s.z;
		p.cluster = TileSampleCluster( store, s, out, note );
		p.source = s.source;
		return p;
	}
	virtual void Strip( const EyeSample *s, size_t n )
	{
		for ( size_t i = 0; i < n; i++ )
			t.packed.push_back( Pack( s[i] ) );
	}
	// merged in from the back: no addition shares a float point with a sample, so (x, y, z) orders them.
	// Finish groups by cluster and an addition is the only sample of its cluster, so where it sits
	// shows in the stored tile only when TileSampleCluster keeps it under another cluster (the
	// unrounded position's): appending here instead passes -eyeverify on every map there is
	virtual void Late( const EyeSample *s, size_t n )
	{
		std::vector<PackedSample> &smp = t.packed;
		size_t i = smp.size(), j = n, at = smp.size() + n;
		smp.resize( at );
		while ( j > 0 )
		{
			const EyeSample &a = s[j - 1];
			const PackedSample &b = smp[i > 0 ? i - 1 : 0];
			if ( i > 0 && ( a.x < b.x || ( a.x == b.x && ( a.y < b.y || ( a.y == b.y && a.z < b.z ) ) ) ) )
				smp[--at] = smp[--i];
			else
				smp[--at] = Pack( s[--j] );
		}
	}
	void Finish()
	{
		const std::vector<PackedSample> &smp = t.packed;
		const int n = (int)smp.size();
		out.occKept = t.tile.occKept;
		std::vector< std::pair<int, int> > &g = t.groups;
		g.clear();
		for ( int i = 0; i < n; i++ )
		{
			const int c = smp[i].cluster;
			if ( c >= 0 )
				CheckClusterTile( store, tile, c, smp[i] );
			std::vector< std::pair<int, int> >::iterator it =
				std::lower_bound( g.begin(), g.end(), std::make_pair( c, INT_MIN ) );
			if ( it == g.end() || it->first != c )
				it = g.insert( it, std::make_pair( c, 0 ) );
			it->second++;
		}
		out.groupCl.resize( g.size() );
		out.groupOfs.resize( g.size() + 1 );
		int at = 0;
		for ( size_t k = 0; k < g.size(); k++ )
		{
			out.groupCl[k] = g[k].first;
			out.groupOfs[k] = at;
			at += g[k].second;
			g[k].second = out.groupOfs[k];	// now the group's next slot
		}
		out.groupOfs[g.size()] = n;
		out.xyz.resize( (size_t)n * 3 );
		out.source.resize( n );
		for ( int i = 0; i < n; i++ )
		{
			const PackedSample &s = smp[i];
			const int k = std::lower_bound( g.begin(), g.end(), std::make_pair( s.cluster, INT_MIN ) )->second++;
			out.xyz[(size_t)k * 3] = s.x;
			out.xyz[(size_t)k * 3 + 1] = s.y;
			out.xyz[(size_t)k * 3 + 2] = s.z;
			out.source[k] = (unsigned char)s.source;
		}
	}
};

// The generator's scratch: a pool, one taken per tile being made (so at most one per
// thread making tiles at once), all freed by TrimEyeScratch while no tile is being made.
// Thread-local scratch would hold every worker's largest tile for the rest of the run.
static std::mutex s_GenPoolMutex;
static std::vector< std::unique_ptr<EyeThread> > s_GenAll;
static std::vector<EyeThread *> s_GenFree;

struct GenScratch
{
	EyeThread *t;
	GenScratch()
	{
		std::lock_guard<std::mutex> lock( s_GenPoolMutex );
		if ( s_GenFree.empty() )
		{
			s_GenAll.push_back( std::unique_ptr<EyeThread>( new EyeThread ) );
			t = s_GenAll.back().get();
		}
		else
		{
			t = s_GenFree.back();
			s_GenFree.pop_back();
		}
	}
	~GenScratch()
	{
		std::lock_guard<std::mutex> lock( s_GenPoolMutex );
		s_GenFree.push_back( t );
	}
};

void TrimEyeScratch()
{
	std::lock_guard<std::mutex> lock( s_GenPoolMutex );
	if ( s_GenFree.size() != s_GenAll.size() )
		Error( "bspwalk: TrimEyeScratch while an eye tile is being made\n" );
	s_GenFree.clear();
	s_GenAll.clear();
}

// How far point x lies outside piece p (0 or less: in it, or on it within rounding); a poly by its
// planes, which is how the sampler (ColumnSpan) decides.
static double PieceOutside( const EyePiece &p, const dvec3 &x )
{
	if ( p.kind == EYE_POINT )
		return DLength( x - p.verts[0] );
	if ( p.kind == EYE_SEGMENT )
	{
		const dvec3 d = p.verts[1] - p.verts[0];
		const double ll = DDot( d, d );
		double u = ll > 0 ? DDot( x - p.verts[0], d ) / ll : 0;
		u = MAX( 0.0, MIN( 1.0, u ) );
		return DLength( x - ( p.verts[0] + d * u ) );
	}
	double out = -1e300;
	for ( size_t k = 0; k < p.planes.size(); k++ )
	{
		const double l = DLength( p.planes[k].n );
		if ( l > 0 )
			out = MAX( out, ( DDot( p.planes[k].n, x ) - p.planes[k].d ) / l );
	}
	return out;
}

// The tile piece nearest an unplaced sample (#143), for the warning: the one the sample lies
// in or nearest outside of, where it came from (TileSamples' tileFrom) and whether the piece
// pass's marking of it (PieceClusters) gives cluster 'c'.
static void DescribeUnplaced( EyeThread &t, const dvec3 &x, int c, char *buf, size_t len )
{
	int best = -1;
	double bestOut = 1e300;
	for ( size_t i = 0; i < t.tilePieces.size(); i++ )
	{
		const double o = PieceOutside( t.tilePieces[i], x );
		if ( o < bestOut )
		{
			bestOut = o;
			best = (int)i;
		}
	}
	if ( best < 0 )
	{
		V_snprintf( buf, (int)len, "no piece in the tile" );
		return;
	}
	const EyePiece &p = t.tilePieces[best];
	std::vector<unsigned char> cl( s_pEyeVol->numClusters > 0 ? s_pEyeVol->numClusters : 1, 0 );
	PieceClusters( p, cl );
	int marked = 0;
	for ( size_t i = 0; i < cl.size(); i++ )
		marked += cl[i];
	const int from = best < (int)t.tileFrom.size() ? t.tileFrom[best] : -1;
	char where[64];
	if ( from >= 0 )
		V_snprintf( where, sizeof( where ), "walk node %d", from );
	else if ( from <= -2 )
		V_snprintf( where, sizeof( where ), "listed poly %d", -2 - from );
	else
		V_snprintf( where, sizeof( where ), "a listed segment or point" );
	// a poly's planes and vertices can disagree on a sliver (#143): how far the sample lies off the box too
	double offBox = 0;
	for ( int a = 0; a < 3; a++ )
		offBox = MAX( offBox, MAX( p.mins[a] - x[a], x[a] - p.maxs[a] ) );
	V_snprintf( buf, (int)len,
				"nearest piece: %s, source %s, from %s, %d vertices, box (%g %g %g)-(%g %g %g), the sample %g outside it "
				"(%g outside its box); its marking gives %d cluster(s), cluster %d %s",
				p.kind == EYE_POLY ? "poly" : p.kind == EYE_SEGMENT ? "segment" : "point", EyeSourceName( p.source ), where,
				(int)p.verts.size(), p.mins.x, p.mins.y, p.mins.z, p.maxs.x, p.maxs.y, p.maxs.z, bestOut, offBox, marked, c,
				c >= 0 && c < (int)cl.size() && cl[c] ? "among them" : "not among them" );
}

// The store's generator (EyeTileGenFn); 'ctx' is the store's EyeGen.
static void GenerateTile( void *ctx, int tile, EyeTileData &out )
{
	const EyeGen &g = *(const EyeGen *)ctx;
	GenScratch scratch;
	EyeThread &t = *scratch.t;
	SampleClusterNote note;
	TilePacker pack( t, tile, *g.store, out, &note );
	out.made = (long long)TileSamples( t, tile, g, &pack );
	pack.Finish();
	if ( out.unrecorded && !s_UnrecordedWarned.exchange( 1 ) )
		Warning( "bspwalk: eye tile %d (level %d) has %lld sample(s) whose float position lies in a cluster no eye piece touches; "
				 "they take the cluster of their unrounded position (the first: (%g %g %g), cluster %d rounded, %d unrounded; "
				 "eyes.unrecorded and vis.refine count them all)\n",
				 tile, g.level, out.unrecorded, note.ux[0], note.ux[1], note.ux[2], note.rounded[0], note.unrounded[0] );
	// with vis data a cluster -1 sample is in no bucket of the face pass; without, every sample of a
	// tile is in its tile's bucket (BuildBuckets), so it is still an eye there
	if ( out.unplaced && !s_UnplacedWarned.exchange( 1 ) )
	{
		char piece[512];
		DescribeUnplaced( t, dvec3( note.pu[0], note.pu[1], note.pu[2] ), note.unrounded[1], piece, sizeof( piece ) );
		Warning( "bspwalk: eye tile %d (level %d) has %lld sample(s) in no cluster an eye piece touches, rounded or not; they "
				 "are kept as cluster -1, %s (the first: (%g %g %g), cluster %d rounded, %d unrounded, source %s; %s; "
				 "eyes.unplaced and vis.refine count them all)\n",
				 tile, g.level, out.unplaced, s_pEyeVol->numClusters > 0 ? "not as eyes" : "still eyes (no vis data: every sample is one)",
				 note.px[0], note.px[1], note.px[2], note.rounded[1], note.unrounded[1], EyeSourceName( note.source[1] ), piece );
	}
}

//-----------------------------------------------------------------------------
// Fall columns. A player leaving a ledge (or a ladder, a seed or a teleport
// arrival) falls past every lower node within the XY distance it drifts
// before it lands, not only the one straight below. For a launch at feet
// height 'top', the crouch-feet height over a node at XY distance d is at most
// top + off + max over t' >= t of (vJ t' - g t'^2 / 2), with t = (d - half_width) / v
// the earliest it can get there (the jump apex while t is before it): v is max_ground_speed x reach_margin (the walk-off speed; the
// arc pass covers faster flights), vJ the jump speed and off the duck lift or
// the stand-to-crouch eye difference (baseRise = jump apex + off). With air
// jumps the jump part does not decay (it can be renewed in the air).
// A slide launch (without -exploits) never jumps, as the arc pass has it (a
// slide only launches walk-offs, from its slide level): its flight starts at
// the level with no upward speed, so the vJ t' term is left out and the bound
// is top + off - g t^2 / 2 (FallGain). The level is already the highest feet
// height the player reaches on the slide (an arc that put the player there
// is a jump whose apex is that level), so a jump added on top of it raised
// columns by up to a crouch jump past any flight: on d1_trainstation_02 a
// near-vertical prop face that only a jump's apex touches raised the columns
// 200u away to 188u over the floor under them.
//-----------------------------------------------------------------------------
// The drift radius ignores walls, so a launch is kept off nodes it cannot reach
// through the air at all (#38): the flight's hull centre moves through the
// non-solid leaves of the world BSP, from leaf to adjacent leaf, so it stays in
// one connected set of them (an air component) and only passes over a node
// whose own air is in that component. The column it would raise is the node's
// FeetColumn, cut at the first obstacle over the floor: every eye in it sits on
// a free vertical path up from the node, so in the node's component too. A
// portal between two leaves lies in each one's bounds (vbsp writes a leaf's
// bounds from its portals, truncated to shorts: grown by LEAF_PAD here) and on
// the other's cell, so joining each leaf to every leaf whose cell meets its grown
// bounds (BoxLeaves, a superset) merges at least every real link: the
// components are never split wrongly, only possibly merged. Solid leaves include
// vbsp's filled outside, which a walked player never enters (it is cut off from
// every entity by structural brushes). A point in solid has no component (-1)
// and prunes nothing. A non-solid world leaf whose bounds vbsp left empty takes
// its nearest bounded ancestor node's (vbsp writes a node's bounds from the
// portals round its whole cell, so they hold every leaf under it), or the
// world's: it is never left out of the links.
//
// Inside one component the drift radius still ignores walls, so each launch
// then floods the leaf links from where its flight starts, only into leaves a
// fall from it can reach (#38, FallFloodOne), and a node's column is raised only
// as high as the top of the highest flooded leaf over it. Why no flight the envelope
// covers is lost (the envelope's own premise stands: flights at the walk-off speed, as
// said above; the arc pass has the faster ones):
// - What is followed is the eye. It is inside the player's hull (the profile's
//   eye heights are under its hull heights, or the flood is not run), which
//   never overlaps a solid brush, so it is always in a non-solid leaf. Its path
//   is continuous but for a duck or unduck, which moves it straight up or down
//   inside the standing hull, through free space as well. A continuous path
//   through the leaves passes from each leaf to one sharing a point with it:
//   one of its links. So every leaf the eye passes is reached, as long as each
//   one passes the admission test below.
// - Admission (FallFloodAdmits) is the envelope above, read at the leaf's
//   lowest point and nearest XY point: at time t a flight's crouch feet (the eye
//   less eye_crouch) are at most top + off + the jump curve at t, and t is at
//   least the time to drift to the leaf. A leaf holding the eye at some time
//   holds a point at least that high that near, so it passes; a leaf only partly
//   inside the envelope passes. The test uses the grown bounds, a superset of
//   the cell, so only more leaves pass.
// - The flight starts with the eye over the launch, at most eye_stand above its
//   top: every non-solid leaf meeting that box seeds the flood, whatever the
//   envelope says. A launch whose box meets no non-solid leaf (a numerical
//   corner) is not flooded: it raises as before, with no cap.
// - A real eye over node B lies in a flooded leaf meeting the prism over B's
//   (grown) box, and that leaf's grown bounds reach above the eye: so capping
//   B's column at the highest such leaf top keeps every eye of every real
//   flight that the uncapped column held (the column is still also capped by
//   the envelope at B, as before). A raised node whose prism meets no non-solid
//   leaf keeps its uncapped column.
// Leaves are convex but can be tall: a flooded leaf counts whole, so precision
// stops at the leaf grain (an open street under one leaf up to the sky is
// flooded to its top). -exploits keeps the uncapped columns: its flights are
// faster than the walk-off speed the envelope uses.
static const double LEAF_PAD = 2.0;

struct FallLaunch
{
	XYBox box;
	double top;			// feet height
	int comp;			// air component, -1 when unknown
	int node;			// a rim launch: its node, whose component is looked up when first used; else -1
	dvec3 seedMins, seedMaxs;	// where its flight starts: the eye over it (#38 flood seeds)
	bool walkOff;		// a slide: no jump (FallGain); the flood's admission keeps the jump curve (a superset;
						// admitting by the walk-off curve instead changed no eye sample or face on d1, #188)
};

static std::vector<FallLaunch> s_FallLaunch;
static std::vector<int> s_LeafComp;		// per leaf: air component, -1 solid or unbounded
// per node: NodeComp, worked out by the first envelope thread that needs it (every
// thread gets the same value, so the race is benign); FALL_COMP_UNSET until then
static std::unique_ptr< std::atomic<int>[] > s_FallNodeComp;
static const int FALL_COMP_UNSET = INT_MIN;
static int NodeComp( const WalkNode &node );

static int FallNodeComp( int ni )
{
	int c = s_FallNodeComp[ni].load( std::memory_order_relaxed );
	if ( c == FALL_COMP_UNSET )
	{
		c = NodeComp( s_pEyeGraph->nodes[ni] );
		s_FallNodeComp[ni].store( c, std::memory_order_relaxed );
	}
	return c;
}
static int s_FallComps;
// Launches grouped by feet height in FALL_BAND bands, each with its own hash:
// a node queries a band with the reach of a fall from that band's highest
// launch down to it, not the map's tallest drop.
static const double FALL_BAND = 256.0;
struct FallBand
{
	CXYHash hash;
	std::vector<int> ids;	// band object -> s_FallLaunch index
	double maxTop = -1e300;
};
static std::vector<FallBand> s_FallBands;
static double s_FallOff, s_FallVJ, s_FallV;
static double s_FallExtra;		// air jumps: more time aloft
// FallEnvelopeOne reads and writes this per-node rise (s_EyeRise, or a scratch array), and with
// s_FallOnlyUnseeded counts only the launches the flood could not seed (#38)
static double *s_pFallRise;
static bool s_FallOnlyUnseeded;
static std::vector<unsigned char> s_FallUnseeded;	// per launch: no non-solid leaf meets its seed box

// The #38 leaf links: per world leaf, whether it is non-solid (s_FallLeafUse), its bounds grown
// by LEAF_PAD (s_FallLeafBox: x0 y0 z0 x1 y1 z1), and its links (CSR, both ways).
static std::vector<unsigned char> s_FallLeafUse;
static std::vector<double> s_FallLeafBox;
static std::vector<int> s_FallAdjStart, s_FallAdj;
static int s_FallLeafFallback;		// non-solid world leaves with no bounds of their own
// The raised nodes the flood may lower: their ids, each graph node's index among them (-1 if
// none), and per leaf the raised nodes whose prism meets it (CSR).
static std::vector<int> s_FallRaised;
static std::vector<int> s_FallLeafNodeStart, s_FallLeafNodes;
static std::vector< std::vector<int> > s_FallPrism;		// per raised node: the non-solid leaves its prism meets
static std::unique_ptr< std::atomic<double>[] > s_FallFloodRise;	// per raised node: the capped rise
static std::atomic<long long> s_FallFloodLeaves;		// leaves flooded, summed over launches
struct FallFloodStats
{
	int raised = 0;			// nodes FallEnvelopeOne raised
	int lowered = 0;		// ... the flood lowered
	int dropped = 0;		// ... back to the base rise
	int noPrism = 0;		// ... kept uncapped: no non-solid leaf over them
	int launches = 0, unseeded = 0;
	long long leaves = 0;
	double seconds = 0;		// the flood's share of the fall pass
};
static FallFloodStats s_FallFloodStats;

// How far launch L's flight is above its top tt seconds after it starts, at most (the 'max over
// t' >= t' term of the envelope above): the jump curve, its apex until the apex time; with air
// jumps the apex for good; a walk-off (a slide) only falls.
static double FallGain( const FallLaunch &L, double tt )
{
	const PlayerProfile &prof = *s_pEyeProfile;
	const double g = prof.gravity;
	if ( prof.airJumps > 0 )
		return prof.jumpApex * ( 1 + prof.airJumps );
	if ( L.walkOff )
		return -0.5 * g * tt * tt;
	return tt <= s_FallVJ / g ? prof.jumpApex : s_FallVJ * tt - 0.5 * g * tt * tt;
}

static double FallTimeTo( double drop )
{
	// time for a jump at vJ to come down 'drop' below its start
	double g = s_pEyeProfile->gravity;
	return ( s_FallVJ + sqrt( s_FallVJ * s_FallVJ + 2.0 * g * MAX( drop, 0.0 ) ) ) / g + s_FallExtra;
}

static void FallEnvelopeOne( int iThread, int item )
{
	EyeThread &t = s_EyeThreads[iThread];
	const PlayerProfile &prof = *s_pEyeProfile;
	int ni = s_EyeNodes[item];
	const WalkNode &B = s_pEyeGraph->nodes[ni];
	double rise = s_pFallRise[ni];
	double J = prof.jumpApex * ( 1 + prof.airJumps );
	int bComp = FallNodeComp( ni );
	// Only the maximum matters, so the work is pruned without changing it. A
	// launch raises B past 'rise' only while its feet are above B.z + rise - off
	// (the floor of what it can still add): its top must be above that less J,
	// and its flight must reach B before it falls below it. The bands go from
	// the highest down (a band's tops are all under the next one's), so the
	// rise found grows early and the rest stop at the first band too low.
	for ( int bi = (int)s_FallBands.size() - 1; bi >= 0; bi-- )
	{
		const FallBand &band = s_FallBands[bi];
		if ( band.ids.empty() )
			continue;	// no maxTop: it must not end the scan
		double floorZ = B.mins.z + rise - s_FallOff;
		if ( band.maxTop <= B.mins.z || band.maxTop <= floorZ - J )
			break;
		// with air jumps the gain does not decay: only landing ends it
		double cutZ = prof.airJumps > 0 ? B.mins.z : floorZ;
		double R = prof.halfWidth + s_FallV * FallTimeTo( band.maxTop - cutZ );
		t.cand.clear();
		band.hash.Query( B.mins.x - R, B.mins.y - R, B.maxs.x + R, B.maxs.y + R, t.cand );
		for ( size_t k = 0; k < t.cand.size(); k++ )
		{
			int li = band.ids[t.cand[k]];
			if ( s_FallOnlyUnseeded && !s_FallUnseeded[li] )
				continue;
			const FallLaunch &L = s_FallLaunch[li];
			if ( bComp >= 0 )
			{
				int lComp = L.node >= 0 ? FallNodeComp( L.node ) : L.comp;
				if ( lComp >= 0 && lComp != bComp )
					continue;	// no air path from the launch to B (#38)
			}
			floorZ = B.mins.z + rise - s_FallOff;
			cutZ = prof.airJumps > 0 ? B.mins.z : floorZ;
			if ( L.top <= B.mins.z || L.top <= floorZ - J )
				continue;
			double dx = MAX( 0.0, MAX( L.box.x0 - B.maxs.x, B.mins.x - L.box.x1 ) );
			double dy = MAX( 0.0, MAX( L.box.y0 - B.maxs.y, B.mins.y - L.box.y1 ) );
			double tt = MAX( 0.0, sqrt( dx * dx + dy * dy ) - prof.halfWidth ) / s_FallV;
			if ( tt > FallTimeTo( L.top - cutZ ) )
				continue;	// below what B already has (or landed) before it got there
			rise = MAX( rise, L.top + s_FallOff + FallGain( L, tt ) - B.mins.z );
		}
	}
	s_pFallRise[ni] = rise;
}

// The rise launch L gives node B with no wall in the way: FallEnvelopeOne's value without its
// prunes against the rise found so far (each of those only drops a value that cannot win),
// or -DBL_MAX when the flight never gets over B.
static double FallLaunchRise( const FallLaunch &L, const WalkNode &B )
{
	const PlayerProfile &prof = *s_pEyeProfile;
	if ( L.top <= B.mins.z )
		return -DBL_MAX;
	double dx = MAX( 0.0, MAX( L.box.x0 - B.maxs.x, B.mins.x - L.box.x1 ) );
	double dy = MAX( 0.0, MAX( L.box.y0 - B.maxs.y, B.mins.y - L.box.y1 ) );
	double tt = MAX( 0.0, sqrt( dx * dx + dy * dy ) - prof.halfWidth ) / s_FallV;
	if ( prof.airJumps > 0 && tt > FallTimeTo( L.top - B.mins.z ) )
		return -DBL_MAX;	// landed before it got there
	return L.top + s_FallOff + FallGain( L, tt ) - B.mins.z;
}

// Can launch L's flight have its eye in leaf l (see the #38 comment)? The leaf's lowest grown
// point and its nearest grown XY point to the launch box are tested against the envelope: the
// crouch feet under an eye there are box z0 - eye_crouch, and the flight is still that high when
// it gets there only if it gets there within FallTimeTo of that drop (a superset above the
// launch, where FallTimeTo clamps the drop to 0) and no higher than the launch top plus the
// duck lift and the jump apex (every renewed one, with air jumps).
static bool FallFloodAdmits( const FallLaunch &L, int l )
{
	const PlayerProfile &prof = *s_pEyeProfile;
	const double *b = &s_FallLeafBox[(size_t)l * 6];
	double feet = b[2] - prof.eyeCrouch;
	double J = prof.jumpApex * ( 1 + prof.airJumps );
	if ( feet > L.top + s_FallOff + J )
		return false;
	double dx = MAX( 0.0, MAX( L.box.x0 - b[3], b[0] - L.box.x1 ) );
	double dy = MAX( 0.0, MAX( L.box.y0 - b[4], b[1] - L.box.y1 ) );
	double tt = MAX( 0.0, sqrt( dx * dx + dy * dy ) - prof.halfWidth ) / s_FallV;
	return tt <= FallTimeTo( L.top + s_FallOff - feet );
}

static void AtomicMax( std::atomic<double> &a, double v )
{
	double cur = a.load( std::memory_order_relaxed );
	while ( v > cur && !a.compare_exchange_weak( cur, v, std::memory_order_relaxed ) )
		;
}

static void BoxLeaves( int node, const dvec3 &mins, const dvec3 &maxs, std::vector<int> &out );

// One launch's flood (#38; why no flight is lost is argued in the block above LEAF_PAD): the non-solid leaves its flight can reach, from its seed box
// through the leaf links, each admitted by FallFloodAdmits; then every raised node whose prism
// meets a flooded leaf gets the launch's rise, capped at that leaf's top (as an eye_crouch rise
// over the node's lowest point). The result is a maximum over launches and leaves, so neither
// the thread count nor the order changes it.
static void FallFloodOne( int iThread, int item )
{
	EyeThread &t = s_EyeThreads[iThread];
	const PlayerProfile &prof = *s_pEyeProfile;
	const FallLaunch &L = s_FallLaunch[item];
	if ( t.floodStamp.size() != (size_t)numleafs )
		t.floodStamp.assign( numleafs, -1 );
	t.floodQueue.clear();
	t.cand.clear();
	BoxLeaves( dmodels[0].headnode, L.seedMins, L.seedMaxs, t.cand );
	for ( size_t k = 0; k < t.cand.size(); k++ )
	{
		int m = t.cand[k];
		if ( m >= 0 && m < numleafs && s_FallLeafUse[m] && t.floodStamp[m] != item )
		{
			t.floodStamp[m] = item;
			t.floodQueue.push_back( m );
		}
	}
	if ( t.floodQueue.empty() )
	{
		s_FallUnseeded[item] = 1;
		return;
	}
	for ( size_t q = 0; q < t.floodQueue.size(); q++ )
	{
		int l = t.floodQueue[q];
		for ( int k = s_FallAdjStart[l]; k < s_FallAdjStart[l + 1]; k++ )
		{
			int m = s_FallAdj[k];
			if ( t.floodStamp[m] != item && FallFloodAdmits( L, m ) )
			{
				t.floodStamp[m] = item;
				t.floodQueue.push_back( m );
			}
		}
	}
	s_FallFloodLeaves.fetch_add( (long long)t.floodQueue.size(), std::memory_order_relaxed );
	const WalkGraph &g = *s_pEyeGraph;
	for ( size_t q = 0; q < t.floodQueue.size(); q++ )
	{
		int l = t.floodQueue[q];
		double top = s_FallLeafBox[(size_t)l * 6 + 5] - prof.eyeCrouch;
		for ( int k = s_FallLeafNodeStart[l]; k < s_FallLeafNodeStart[l + 1]; k++ )
		{
			int ri = s_FallLeafNodes[k];
			const WalkNode &B = g.nodes[s_FallRaised[ri]];
			double c = MIN( FallLaunchRise( L, B ), top - B.mins.z );
			if ( c > s_FallFloodRise[ri].load( std::memory_order_relaxed ) )
				AtomicMax( s_FallFloodRise[ri], c );
		}
	}
}

// The non-solid leaves the prism over a raised node meets: its XY box grown by the eye pieces'
// pad (EYE_FLAT_PAD) and LEAF_PAD, from its lowest point up past its uncapped column's top eye.
static void FallPrismOne( int iThread, int ri )
{
	EyeThread &t = s_EyeThreads[iThread];
	const PlayerProfile &prof = *s_pEyeProfile;
	int ni = s_FallRaised[ri];
	const WalkNode &B = s_pEyeGraph->nodes[ni];
	double pad = EYE_FLAT_PAD + LEAF_PAD;
	dvec3 mins( B.mins.x - pad, B.mins.y - pad, B.mins.z - LEAF_PAD );
	dvec3 maxs( B.maxs.x + pad, B.maxs.y + pad, B.maxs.z + s_EyeRise[ni] + MAX( prof.eyeCrouch, prof.eyeStand ) + LEAF_PAD );
	t.cand.clear();
	BoxLeaves( dmodels[0].headnode, mins, maxs, t.cand );
	std::vector<int> &out = s_FallPrism[ri];
	out.clear();
	for ( size_t k = 0; k < t.cand.size(); k++ )
	{
		int m = t.cand[k];
		if ( m >= 0 && m < numleafs && s_FallLeafUse[m] )
			out.push_back( m );
	}
}

// seed box: [x0 - grow, x1 + grow] x [y0 - grow, y1 + grow] x [z0, z1], grown by LEAF_PAD
static void AddFallLaunch( double x0, double y0, double x1, double y1, double top, int comp, int node,
						   double grow, double z0, double z1, bool walkOff = false )
{
	FallLaunch L;
	L.walkOff = walkOff;
	L.box.x0 = x0;
	L.box.y0 = y0;
	L.box.x1 = x1;
	L.box.y1 = y1;
	L.top = top;
	L.comp = comp;
	L.node = node;
	grow += LEAF_PAD;
	L.seedMins = dvec3( x0 - grow, y0 - grow, z0 - LEAF_PAD );
	L.seedMaxs = dvec3( x1 + grow, y1 + grow, z1 + LEAF_PAD );
	s_FallLaunch.push_back( L );
}

static int FindComp( std::vector<int> &parent, int a )
{
	while ( parent[a] != a )
	{
		parent[a] = parent[parent[a]];
		a = parent[a];
	}
	return a;
}

// Appends the leaves whose cells meet the box (touching counts) under BSP node 'node'.
static void BoxLeaves( int node, const dvec3 &mins, const dvec3 &maxs, std::vector<int> &out )
{
	while ( node >= 0 )
	{
		const dnode_t &dn = dnodes[node];
		const dplane_t &pl = dplanes[dn.planenum];
		dvec3 n( pl.normal.x, pl.normal.y, pl.normal.z );
		// the box's extent along the normal
		double lo = 0, hi = 0;
		lo += n.x >= 0 ? n.x * mins.x : n.x * maxs.x;
		hi += n.x >= 0 ? n.x * maxs.x : n.x * mins.x;
		lo += n.y >= 0 ? n.y * mins.y : n.y * maxs.y;
		hi += n.y >= 0 ? n.y * maxs.y : n.y * mins.y;
		lo += n.z >= 0 ? n.z * mins.z : n.z * maxs.z;
		hi += n.z >= 0 ? n.z * maxs.z : n.z * mins.z;
		bool front = hi >= pl.dist - 1e-3, back = lo <= pl.dist + 1e-3;
		if ( front && back )
		{
			BoxLeaves( dn.children[0], mins, maxs, out );
			node = dn.children[1];
		}
		else
			node = dn.children[front ? 0 : 1];
	}
	out.push_back( -1 - node );
}

// The leaf links (#38) and s_LeafComp: the non-solid leaves of the world tree, each linked to
// every non-solid leaf whose cell meets its grown bounds (see LEAF_PAD): every portal of a leaf
// lies in its bounds and on its neighbour's cell, so every real link is among them. A non-solid
// leaf with no bounds of its own takes its nearest bounded ancestor node's, or the world's.
static void BuildLeafGraph()
{
	s_LeafComp.assign( numleafs, -1 );
	s_FallLeafUse.assign( numleafs, 0 );
	s_FallLeafBox.assign( (size_t)numleafs * 6, 0.0 );
	s_FallLeafFallback = 0;
	// the world tree: each leaf's parent node (leaves of brush entity models are not in it)
	std::vector<int> leafParent( numleafs, -2 ), nodeParent( numnodes, -1 );
	std::vector<int> stack( 1, dmodels[0].headnode );
	while ( !stack.empty() )
	{
		int nd = stack.back();
		stack.pop_back();
		if ( nd < 0 || nd >= numnodes )
			continue;
		for ( int c = 0; c < 2; c++ )
		{
			int ch = dnodes[nd].children[c];
			if ( ch >= 0 )
			{
				if ( ch < numnodes )
				{
					nodeParent[ch] = nd;
					stack.push_back( ch );
				}
			}
			else if ( -1 - ch < numleafs )
				leafParent[-1 - ch] = nd;
		}
	}
	if ( dmodels[0].headnode < 0 && -1 - dmodels[0].headnode < numleafs )
		leafParent[-1 - dmodels[0].headnode] = -1;	// a world that is one leaf
	for ( int l = 0; l < numleafs; l++ )
	{
		const dleaf_t &lf = dleafs[l];
		if ( leafParent[l] == -2 || ( lf.contents & CONTENTS_SOLID ) )
			continue;
		s_FallLeafUse[l] = 1;
		double *b = &s_FallLeafBox[(size_t)l * 6];
		if ( lf.mins[0] <= lf.maxs[0] && lf.mins[1] <= lf.maxs[1] && lf.mins[2] <= lf.maxs[2] )
		{
			for ( int i = 0; i < 3; i++ )
			{
				b[i] = lf.mins[i] - LEAF_PAD;
				b[i + 3] = lf.maxs[i] + LEAF_PAD;
			}
			continue;
		}
		s_FallLeafFallback++;
		int nd = leafParent[l];
		while ( nd >= 0 && !( dnodes[nd].mins[0] <= dnodes[nd].maxs[0] && dnodes[nd].mins[1] <= dnodes[nd].maxs[1] &&
							  dnodes[nd].mins[2] <= dnodes[nd].maxs[2] ) )
			nd = nodeParent[nd];
		for ( int i = 0; i < 3; i++ )
		{
			b[i] = ( nd >= 0 ? (double)dnodes[nd].mins[i] : (double)dmodels[0].mins[i] ) - LEAF_PAD;
			b[i + 3] = ( nd >= 0 ? (double)dnodes[nd].maxs[i] : (double)dmodels[0].maxs[i] ) + LEAF_PAD;
		}
	}
	// links, both ways, then sorted and made unique per leaf
	std::vector< std::pair<int, int> > links;
	std::vector<int> cand;
	for ( int l = 0; l < numleafs; l++ )
	{
		if ( !s_FallLeafUse[l] )
			continue;
		const double *b = &s_FallLeafBox[(size_t)l * 6];
		cand.clear();
		BoxLeaves( dmodels[0].headnode, dvec3( b[0], b[1], b[2] ), dvec3( b[3], b[4], b[5] ), cand );
		for ( size_t k = 0; k < cand.size(); k++ )
		{
			int m = cand[k];
			if ( m < 0 || m >= numleafs || m == l || !s_FallLeafUse[m] )
				continue;
			links.push_back( std::make_pair( l, m ) );
			links.push_back( std::make_pair( m, l ) );
		}
	}
	std::sort( links.begin(), links.end() );
	links.erase( std::unique( links.begin(), links.end() ), links.end() );
	s_FallAdjStart.assign( numleafs + 1, 0 );
	s_FallAdj.resize( links.size() );
	for ( size_t k = 0; k < links.size(); k++ )
	{
		s_FallAdjStart[links[k].first + 1]++;
		s_FallAdj[k] = links[k].second;
	}
	for ( int l = 0; l < numleafs; l++ )
		s_FallAdjStart[l + 1] += s_FallAdjStart[l];
	std::vector< std::pair<int, int> >().swap( links );

	std::vector<int> parent( numleafs );
	for ( int l = 0; l < numleafs; l++ )
		parent[l] = l;
	for ( int l = 0; l < numleafs; l++ )
	{
		for ( int k = s_FallAdjStart[l]; k < s_FallAdjStart[l + 1]; k++ )
		{
			int ra = FindComp( parent, l ), rb = FindComp( parent, s_FallAdj[k] );
			if ( ra != rb )
				parent[MAX( ra, rb )] = MIN( ra, rb );
		}
	}
	s_FallComps = 0;
	std::vector<int> label( numleafs, -1 );
	for ( int l = 0; l < numleafs; l++ )
	{
		if ( !s_FallLeafUse[l] )
			continue;
		int r = FindComp( parent, l );
		if ( label[r] < 0 )
			label[r] = s_FallComps++;
		s_LeafComp[l] = label[r];
	}
}

static void FreeLeafGraph()
{
	std::vector<int>().swap( s_LeafComp );
	std::vector<unsigned char>().swap( s_FallLeafUse );
	std::vector<double>().swap( s_FallLeafBox );
	std::vector<int>().swap( s_FallAdjStart );
	std::vector<int>().swap( s_FallAdj );
	std::vector<int>().swap( s_FallRaised );
	std::vector<int>().swap( s_FallLeafNodeStart );
	std::vector<int>().swap( s_FallLeafNodes );
	std::vector< std::vector<int> >().swap( s_FallPrism );
	std::vector<unsigned char>().swap( s_FallUnseeded );
	s_FallFloodRise.reset();
	s_FallNodeComp.reset();
}

static int PointComp( const dvec3 &p )
{
	return s_LeafComp.empty() ? -1 : s_LeafComp[PointLeaf( p )];
}

// A node's air: its crouch hull centre over the middle of its (convex) polygon,
// where the crouch hull fits.
static int NodeComp( const WalkNode &node )
{
	int n = (int)node.poly.size();
	if ( n < 3 || !( node.plane.n.z > 0 ) )
		return -1;
	dvec3 c( 0, 0, 0 );
	for ( int i = 0; i < n; i++ )
		c += node.poly[i];
	c = c * ( 1.0 / n );
	c.z = node.Z( c.x, c.y ) + 0.5 * s_pEyeProfile->crouchHeight;
	return PointComp( c );
}

// The #38 flood over the columns FallEnvelopeOne raised (s_EyeRise; the bands are still built):
// each raised node's rise becomes the highest any launch's flood gives it, never more than it
// had, and never under baseRise.
static void FloodFallColumns( double baseRise )
{
	struct Timer
	{
		double t0 = Plat_FloatTime();
		~Timer() { s_FallFloodStats.seconds = Plat_FloatTime() - t0; }
	} timer;
	const WalkGraph &g = *s_pEyeGraph;
	int n = (int)g.nodes.size();
	s_FallRaised.clear();
	for ( size_t k = 0; k < s_EyeNodes.size(); k++ )
	{
		int ni = s_EyeNodes[k];
		if ( s_EyeRise[ni] > baseRise )
			s_FallRaised.push_back( ni );
	}
	int nr = (int)s_FallRaised.size();
	s_FallFloodStats.raised = nr;
	if ( nr == 0 )
		return;
	s_FallPrism.assign( nr, std::vector<int>() );
	RunThreadsBatched( nr, FallPrismOne );
	s_FallLeafNodeStart.assign( numleafs + 1, 0 );
	for ( int ri = 0; ri < nr; ri++ )
	{
		for ( size_t k = 0; k < s_FallPrism[ri].size(); k++ )
			s_FallLeafNodeStart[s_FallPrism[ri][k] + 1]++;
	}
	for ( int l = 0; l < numleafs; l++ )
		s_FallLeafNodeStart[l + 1] += s_FallLeafNodeStart[l];
	s_FallLeafNodes.resize( s_FallLeafNodeStart[numleafs] );
	{
		std::vector<int> at( s_FallLeafNodeStart.begin(), s_FallLeafNodeStart.end() - 1 );
		for ( int ri = 0; ri < nr; ri++ )
		{
			for ( size_t k = 0; k < s_FallPrism[ri].size(); k++ )
				s_FallLeafNodes[at[s_FallPrism[ri][k]]++] = ri;
		}
	}
	s_FallFloodRise.reset( new std::atomic<double>[nr] );
	for ( int ri = 0; ri < nr; ri++ )
		s_FallFloodRise[ri].store( baseRise, std::memory_order_relaxed );
	s_FallUnseeded.assign( s_FallLaunch.size(), 0 );
	s_FallFloodLeaves.store( 0, std::memory_order_relaxed );
	for ( int i = 0; i < MAX_TOOL_THREADS + 1; i++ )
		std::vector<int>().swap( s_EyeThreads[i].floodStamp );	// the stamps are launch indices: start clean
	RunThreadsBatched( (int)s_FallLaunch.size(), FallFloodOne );
	s_FallFloodStats.launches = (int)s_FallLaunch.size();
	s_FallFloodStats.leaves = s_FallFloodLeaves.load();
	for ( size_t k = 0; k < s_FallUnseeded.size(); k++ )
		s_FallFloodStats.unseeded += s_FallUnseeded[k];
	// launches with no seed: their uncapped rises, over every node
	std::vector<double> unseeded;
	if ( s_FallFloodStats.unseeded > 0 )
	{
		unseeded.assign( n, baseRise );
		s_pFallRise = unseeded.data();
		s_FallOnlyUnseeded = true;
		RunThreadsBatched( (int)s_EyeNodes.size(), FallEnvelopeOne );
		s_FallOnlyUnseeded = false;
		s_pFallRise = s_EyeRise.data();
	}
	for ( int ri = 0; ri < nr; ri++ )
	{
		int ni = s_FallRaised[ri];
		if ( s_FallPrism[ri].empty() )
		{
			s_FallFloodStats.noPrism++;
			continue;	// no non-solid leaf over it: keep the uncapped column
		}
		double r = s_FallFloodRise[ri].load( std::memory_order_relaxed );
		if ( !unseeded.empty() )
			r = MAX( r, unseeded[ni] );
		r = MIN( r, s_EyeRise[ni] );
		if ( r < s_EyeRise[ni] )
		{
			s_FallFloodStats.lowered++;
			if ( r <= baseRise )
				s_FallFloodStats.dropped++;
		}
		s_EyeRise[ni] = MAX( baseRise, r );
	}
}

// Raises s_EyeRise over every reached node a fall can pass over (s_EyeNodes set).
static void BuildFallColumns( const PlayerProfile &profile, const WalkGraph &graph, double baseRise )
{
	s_FallLaunch.clear();
	s_FallFloodStats = FallFloodStats();
	int n = (int)graph.nodes.size();
	BuildLeafGraph();
	s_FallNodeComp.reset( new std::atomic<int>[n] );
	for ( int i = 0; i < n; i++ )
		s_FallNodeComp[i].store( FALL_COMP_UNSET, std::memory_order_relaxed );
	// a point launch's air: its crouch hull centre
	dvec3 up( 0, 0, 0.5 * profile.crouchHeight );
	// the flood's seed boxes reach the eye over the launch (feet up to its top)
	double eyeTop = MAX( profile.eyeStand, profile.eyeCrouch );
	std::vector<unsigned char> rim( n, 0 );
	for ( size_t i = 0; i < graph.edges.size(); i++ )
	{
		const WalkEdge &e = graph.edges[i];
		// any descent: a jump off a step edge (a walk or slide edge down) drifts
		// over the lower floor at the launch height too
		if ( e.kind != EDGE_JUMP && graph.reached[e.a] && graph.reached[e.b] &&
			 graph.nodes[e.b].mins.z < graph.nodes[e.a].maxs.z )
			rim[e.a] = 1;
		// a walk edge is stored once and runs both ways
		if ( e.kind == EDGE_WALK && graph.reached[e.a] && graph.reached[e.b] &&
			 graph.nodes[e.a].mins.z < graph.nodes[e.b].maxs.z )
			rim[e.b] = 1;
	}
	for ( int i = 0; i < n; i++ )
	{
		if ( rim[i] )
		{
			const WalkNode &A = graph.nodes[i];
			// (#77) a slide launches falls from its slide top: the player is no
			// higher on it than the flood has shown. The other launchers below
			// (seeds, teleport destinations, ladders) are no slide node, so
			// their top stays their own. It never jumps (FallGain), as the arc
			// pass's walk-off arcs have it. A slide top can be under the slide's
			// bottom (one reached from a lower slide within a step keeps that
			// slide's level): the fall then starts at the bottom, as the arc
			// pass's NodeTop has it, since a player who steps onto the slide
			// can stand that high.
			double top = A.maxs.z;
			const bool walkOff = A.slide && !SlideClimbAllowed();
			if ( walkOff && i < (int)graph.slideTop.size() )
				top = MAX( (double)graph.slideTop[i], A.mins.z );	// under its bottom: at its bottom
			AddFallLaunch( A.mins.x, A.mins.y, A.maxs.x, A.maxs.y, top, -1, i, 0.0, A.mins.z, A.maxs.z + eyeTop, walkOff );
		}
	}
	for ( size_t i = 0; i < graph.seeds.size(); i++ )
	{
		const dvec3 &p = graph.seeds[i].point;
		AddFallLaunch( p.x, p.y, p.x, p.y, p.z, PointComp( p + up ), -1, 0.0, p.z, p.z + eyeTop );
	}
	const SpecialGraph &sg = graph.special;
	for ( size_t i = 0; i < sg.teleports.size(); i++ )
	{
		const TeleportReport &tr = sg.teleports[i];
		if ( tr.vertex < 0 || tr.vertex >= (int)sg.reached.size() || !sg.reached[tr.vertex] )
			continue;
		for ( size_t d = 0; d < tr.dests.size(); d++ )
		{
			const dvec3 &p = tr.dests[d].point;
			AddFallLaunch( p.x, p.y, p.x, p.y, p.z, PointComp( p + up ), -1, 0.0, p.z, p.z + eyeTop );
		}
	}
	for ( size_t v = 0; v < sg.verts.size(); v++ )
	{
		const SpecialVertex &sv = sg.verts[v];
		if ( sv.kind != SPECIAL_LADDER || v >= sg.reached.size() || !sg.reached[v] )
			continue;
		// a climber may let go anywhere on the ladder
		AddFallLaunch( MIN( sv.a.x, sv.b.x ), MIN( sv.a.y, sv.b.y ), MAX( sv.a.x, sv.b.x ), MAX( sv.a.y, sv.b.y ),
					   MAX( sv.a.z, sv.b.z ), PointComp( sv.a + up ), -1, profile.halfWidth, MIN( sv.a.z, sv.b.z ),
					   MAX( sv.a.z, sv.b.z ) + eyeTop );
	}
	for ( size_t v = 0; v < sg.verts.size(); v++ )
	{
		// a func_ladder climber may let go anywhere in its touch volume
		const SpecialVertex &sv = sg.verts[v];
		if ( sv.kind != SPECIAL_LADDER_BRUSH || v >= sg.reached.size() || !sg.reached[v] )
			continue;
		for ( size_t k = 0; k < sv.volumes.size(); k++ )
		{
			const GrownPolytope &gp = sv.volumes[k];
			if ( gp.IsValid() )
				AddFallLaunch( gp.mins.x, gp.mins.y, gp.maxs.x, gp.maxs.y, gp.maxs.z, -1, -1, 0.0, gp.mins.z,
							   gp.maxs.z + eyeTop );	// a volume: no component
		}
	}
	if ( s_FallLaunch.empty() || s_EyeNodes.empty() )
	{
		std::vector<FallLaunch>().swap( s_FallLaunch );
		FreeLeafGraph();
		return;
	}

	double J = profile.jumpApex * ( 1 + profile.airJumps );
	s_FallOff = MAX( 0.0, baseRise - J );
	s_FallVJ = sqrt( 2.0 * profile.gravity * profile.jumpApex );
	s_FallV = MAX( 1.0, profile.maxGroundSpeed * profile.reachMargin );
	// an air jump renews the climb: give its flight that much more time
	s_FallExtra = profile.airJumps * 2.0 * s_FallVJ / profile.gravity;
	double topMin = 1e300, topMax = -1e300;
	for ( size_t k = 0; k < s_FallLaunch.size(); k++ )
	{
		topMin = MIN( topMin, s_FallLaunch[k].top );
		topMax = MAX( topMax, s_FallLaunch[k].top );
	}
	int nBands = MIN( 4096, 1 + (int)floor( ( topMax - topMin ) / FALL_BAND ) );
	s_FallBands.assign( nBands, FallBand() );
	std::vector< std::vector<XYBox> > boxes( nBands );
	for ( size_t k = 0; k < s_FallLaunch.size(); k++ )
	{
		int b = MIN( nBands - 1, (int)floor( ( s_FallLaunch[k].top - topMin ) / FALL_BAND ) );
		FallBand &band = s_FallBands[b];
		band.maxTop = band.ids.empty() ? s_FallLaunch[k].top : MAX( band.maxTop, s_FallLaunch[k].top );
		band.ids.push_back( (int)k );
		boxes[b].push_back( s_FallLaunch[k].box );
	}
	for ( int b = 0; b < nBands; b++ )
		s_FallBands[b].hash.Build( boxes[b], std::vector<unsigned char>( boxes[b].size(), 1 ) );
	s_pFallRise = s_EyeRise.data();
	s_FallOnlyUnseeded = false;
	RunThreadsBatched( (int)s_EyeNodes.size(), FallEnvelopeOne );
	// the flood follows the eye, which is free only while it is inside the hull
	if ( !profile.exploits && profile.eyeStand < profile.standHeight && profile.eyeCrouch < profile.crouchHeight )
		FloodFallColumns( baseRise );
	std::vector<FallBand>().swap( s_FallBands );
	std::vector<FallLaunch>().swap( s_FallLaunch );
	FreeLeafGraph();
}

// The tiles of the table that can hold a sample of eye cluster c besides those its pieces reach
// (#39). A sample's cluster is the leaf cluster of its float position (or of its unrounded one,
// TileSampleCluster), so the point lies in a leaf of the cluster and in that leaf's box: every
// tile of the table whose rectangle, in its layer, meets the XY box of a leaf of the cluster
// grown by LEAF_PAD is listed for it. That rests on a leaf's stored box holding the leaf's
// cell: vbsp takes it over all of the leaf's portals (CalcNodeBounds, portals.cpp), and the
// portals close the cell on every side, toward solid leaves too; the box is then truncated
// to shorts, and a portal too small to keep is dropped, which LEAF_PAD covers. A leaf
// with no usable bounds lists every tile. Should the claim fail on some map, CheckClusterTile
// notices in any tile that gets generated and the store falls back to every tile; a miss in a
// tile no needed list names is never generated, so never noticed (-eyeverify, every tile, is the
// complete check). The tile coordinates are the generator's own
// (LayerTileSide, TileRange), so a sky layer's side is not worked out again here. Pairs are
// appended to 'out' (repeats kept, sorted and made unique now and then). Main thread.
static void LeafClusterTiles( const EyeVolume &ev, int nClusters, std::vector<ClusterTile> &out )
{
	// the table is in (layer, tx, ty) order: where each layer's tiles start
	std::vector<size_t> first( (size_t)s_nLayers + 1 );
	for ( int L = 0; L <= s_nLayers; L++ )
	{
		TileKey k = { L, INT_MIN, INT_MIN };
		first[L] = (size_t)( std::lower_bound( s_Tiles.begin(), s_Tiles.end(), k ) - s_Tiles.begin() );
	}
	size_t compactAt = MAX( (size_t)1 << 22, 2 * out.size() );
	for ( int l = 0; l < numleafs; l++ )
	{
		const dleaf_t &lf = dleafs[l];
		const int c = lf.cluster;
		if ( c < 0 || c >= nClusters || !ev.pieceClusters[c] )
			continue;
		const bool bounded = lf.mins[0] <= lf.maxs[0] && lf.mins[1] <= lf.maxs[1];
		for ( int L = 0; L < s_nLayers; L++ )
		{
			const size_t lo = first[L], hi = first[L + 1];
			if ( lo == hi )
				continue;
			int tx0 = s_Tiles[lo].tx, tx1 = s_Tiles[hi - 1].tx, ty0 = INT_MIN, ty1 = INT_MAX;
			if ( bounded )
			{
				int a0, a1, b0, b1;
				TileRange( LayerTileSide( ev, L ), lf.mins[0], lf.mins[1], lf.maxs[0], lf.maxs[1], LEAF_PAD, a0, a1, b0, b1 );
				tx0 = MAX( tx0, a0 );
				tx1 = MIN( tx1, a1 );
				ty0 = b0;
				ty1 = b1;
			}
			for ( int tx = tx0; tx <= tx1; tx++ )
			{
				const TileKey k = { L, tx, ty0 };
				size_t i = (size_t)( std::lower_bound( s_Tiles.begin() + lo, s_Tiles.begin() + hi, k ) - s_Tiles.begin() );
				for ( ; i < hi && s_Tiles[i].tx == tx && s_Tiles[i].ty <= ty1; i++ )
				{
					ClusterTile ct = { c, s_Tiles[i] };
					out.push_back( ct );
				}
			}
		}
		if ( out.size() >= compactAt )
		{
			std::sort( out.begin(), out.end() );
			out.erase( std::unique( out.begin(), out.end() ), out.end() );
			compactAt = MAX( (size_t)1 << 22, 2 * out.size() );
		}
	}
}

void BuildEyeVolume( const CollisionWorld &world, const PlayerProfile &profile, const WalkGraph &graph,
					 const EyeOptions &opts, EyeVolume &eyes )
{
	double t0 = Plat_FloatTime();
	eyes = EyeVolume();
	eyes.numClusters = ( visdatasize > 0 && dvis ) ? dvis->numclusters : 0;
	// without vis data the clusters still exist (leaf.cluster), sized from the leaves
	int nClusters = eyes.numClusters;
	if ( !nClusters )
	{
		for ( int i = 0; i < numleafs; i++ )
			nClusters = MAX( nClusters, dleafs[i].cluster + 1 );
	}

	// sky_camera: the 3D skybox is drawn from origin + eye / scale. Every one
	// counts (some maps switch cameras by area or at run time). The engine
	// reads scale as an integer (FIELD_INTEGER) and divides by it only when it
	// is positive: a missing, empty, zero or negative scale draws the skybox
	// 1:1 from origin + eye, so that is 1 here. The camera is kept either way
	// (the engine still draws the sky pass).
	for ( int e = 0; e < num_entities; e++ )
	{
		if ( Q_stricmp( EntValue( &entities[e], "classname" ), "sky_camera" ) )
			continue;
		const char *pszScale = EntValue( &entities[e], "scale" );
		double scale = atoi( pszScale );
		if ( !( scale > 0 ) )
		{
			dvec3 o = EntOrigin( &entities[e] );
			Warning( "bspwalk: sky_camera at (%.1f %.1f %.1f) has scale \"%s\": the engine draws its skybox 1:1, so "
					 "scale 1 is used\n", o.x, o.y, o.z, pszScale );
			scale = 1.0;
		}
		if ( !eyes.sky )
		{
			eyes.skyOrigin = EntOrigin( &entities[e] );
			eyes.skyScale = scale;
		}
		eyes.sky = true;
		eyes.skyOrigins.push_back( EntOrigin( &entities[e] ) );
		eyes.skyScales.push_back( scale );
	}

	s_pEyeWorld = &world;
	s_pEyeProfile = &profile;
	s_pEyeGraph = &graph;
	s_pEyeOpts = &opts;
	s_pEyeVol = &eyes;
	s_EyePolyKept.store( 0, std::memory_order_relaxed );
	s_EyeClipRefused.store( 0, std::memory_order_relaxed );
	s_EyeFeetRebound.store( 0, std::memory_order_relaxed );
	s_EyeFeetDropped.store( 0, std::memory_order_relaxed );
	s_EyeCrouchObs.Build( world, world.crouch );
	// a standing eye is a crouch eye of the crouch column only while
	// eye_stand - eye_crouch <= stand_height - crouch_height (NodeEyesOne);
	// past that (tf: 23 > 20) standing eyes get their own column
	s_bStandColumn = profile.eyeStand - profile.eyeCrouch > profile.standHeight - profile.crouchHeight + 1e-9;
	if ( s_bStandColumn )
	{
		s_EyeStandObs.Build( world, world.stand );
		Msg( "eyes: eye_stand - eye_crouch (%g) exceeds stand_height - crouch_height (%g): standing eyes get their own "
			 "column\n", profile.eyeStand - profile.eyeCrouch, profile.standHeight - profile.crouchHeight );
	}
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		EyeThread &t = s_EyeThreads[i];
		t.clusters.assign( nClusters, 0 );
		t.region.clear();
		t.regionPts.clear();
		t.keep.clear();
		memset( t.pieces_, 0, sizeof( t.pieces_ ) );
		t.mapped = 0;
		t.solidViews.clear();
		t.cappedColumns = 0;
		t.all = EyeBound();
		t.chordHits.clear();
		t.listed.clear();
		t.tileKeys.clear();
		t.tileCompactAt = (size_t)1 << 16;
		t.fanCands.clear();
		t.fanCompactAt = (size_t)1 << 16;
		t.pieceCl.clear();
		t.clTiles.clear();
		t.clTileCompactAt = (size_t)1 << 16;
		t.solidEyes.clear();
	}
	s_nLayers = 1 + (int)eyes.skyOrigins.size();

	// movers: (convex, pose) -> index
	std::vector< std::pair<long long, int> > mk;
	for ( size_t i = 0; i < graph.movers.size(); i++ )
		mk.push_back( std::make_pair( (long long)graph.movers[i].convex * 65536 + graph.movers[i].pose, (int)i ) );
	std::sort( mk.begin(), mk.end() );
	s_MoverKey.resize( mk.size() );
	s_MoverIndex.resize( mk.size() );
	for ( size_t i = 0; i < mk.size(); i++ )
	{
		s_MoverKey[i] = mk[i].first;
		s_MoverIndex[i] = mk[i].second;
	}

	// node columns: the crouch-feet rise is max_jump_rise, or the rise that puts
	// the crouch eye at a standing jump's eye when that is higher:
	// eye top = feet + eye_crouch + max(max_jump_rise, jump_apex (1 + air_jumps)
	// + eye_stand - eye_crouch). An in-air duck (feet up crouch_lift, eye at
	// eye_crouch) is a crouch box at most max_jump_rise up; a standing eye at
	// the (last air jump's) apex is the second term. Raised over every node a
	// fall can pass over (BuildFallColumns).
	int n = (int)graph.nodes.size();
	double baseRise = MAX( profile.maxJumpRise,
						   profile.jumpApex * ( 1 + profile.airJumps ) + profile.eyeStand - profile.eyeCrouch );
	s_EyeStandLift = 0;
	if ( profile.eyeStand - profile.eyeCrouch > profile.standHeight - profile.crouchHeight + 1e-9 )
		s_EyeStandLift = profile.eyeStand - profile.eyeCrouch;
	s_EyeRise.assign( n, baseRise );
	s_EyeNodes.clear();
	for ( int i = 0; i < n; i++ )
	{
		if ( graph.reached[i] )
			s_EyeNodes.push_back( i );
	}
	double tFall = Plat_FloatTime();
	BuildFallColumns( profile, graph, baseRise );
	int raised = 0;
	for ( size_t k = 0; k < s_EyeNodes.size(); k++ )
		raised += s_EyeRise[s_EyeNodes[k]] > baseRise;
	Msg( "eyes: fall columns raise %d of %d reached nodes (%d air components; %.2f s)\n", raised,
		 (int)s_EyeNodes.size(), s_FallComps,
		 Plat_FloatTime() - tFall );
	if ( s_FallFloodStats.launches > 0 )
		Msg( "eyes: fall flood (#38): %d launches flooded %lld leaves (%d unseeded, %d leaves without bounds); of %d "
			 "raised columns it lowered %d (%d to the base rise), %d kept with no leaf over them (%.2f s)\n",
			 s_FallFloodStats.launches, s_FallFloodStats.leaves, s_FallFloodStats.unseeded, s_FallLeafFallback,
			 s_FallFloodStats.raised, s_FallFloodStats.lowered, s_FallFloodStats.dropped, s_FallFloodStats.noPrism,
			 s_FallFloodStats.seconds );

	// water and ladders
	s_EyeSpecial.clear();
	const SpecialGraph &sg = graph.special;
	for ( size_t v = 0; v < sg.verts.size(); v++ )
	{
		int k = sg.verts[v].kind;
		if ( v < sg.reached.size() && sg.reached[v] &&
			 ( k == SPECIAL_WATER || k == SPECIAL_LADDER || k == SPECIAL_LADDER_BRUSH || k == SPECIAL_PUSH ||
			   ( k == SPECIAL_ARRIVAL && !sg.verts[v].volumes.empty() ) ) )
			s_EyeSpecial.push_back( (int)v );
	}

	// teleport destinations and the extra viewpoints
	s_EyeLoose.clear();
	for ( size_t i = 0; i < sg.teleports.size(); i++ )
	{
		const TeleportReport &tr = sg.teleports[i];
		if ( tr.vertex < 0 || tr.vertex >= (int)sg.reached.size() || !sg.reached[tr.vertex] )
			continue;
		for ( size_t d = 0; d < tr.dests.size(); d++ )
		{
			const dvec3 &p = tr.dests[d].point;
			s_EyeLoose.push_back( SegmentPiece( p + dvec3( 0, 0, MIN( profile.eyeDead, profile.eyeCrouch ) ),
												p + dvec3( 0, 0, profile.eyeStand ), EYESRC_TELEPORT ) );
		}
	}
	// viewpoints: each camera gets an id (EyePiece::viewpoint), shared by a
	// point_viewcontrol's rail pieces (part 1 on); part 0 starts a new camera
	int nView = 0;
	auto pushView = [&]( EyePiece piece, int part ) {
		piece.viewpoint = part ? nView - 1 : nView++;
		piece.viewPart = part;
		s_EyeLoose.push_back( piece );
	};
	// env_cubemaps: a camera inside a brush, or looking at a toolsnodraw face, is not a viewpoint (bw_cubemap.h)
	CheckCubemaps( opts.cubemaps, eyes.cubemaps );
	for ( size_t i = 0; i < eyes.cubemaps.list.size(); i++ )
	{
		const CubemapInfo &c = eyes.cubemaps.list[i];
		if ( c.status == CUBEMAP_OK )
			pushView( PointPiece( c.origin, EYESRC_CUBEMAP ), 0 );
	}
	for ( int e = 0; e < num_entities; e++ )
	{
		const char *cls = EntValue( &entities[e], "classname" );
		if ( !Q_stricmp( cls, "point_camera" ) )
			pushView( PointPiece( EntOrigin( &entities[e] ), EYESRC_CAMERA ), 0 );
		else if ( !Q_stricmp( cls, "point_viewcontrol" ) )
		{
			// the camera, and its moveto rail: straight from its origin to the
			// moveto corner, then corner to corner along the target links
			dvec3 prev = EntOrigin( &entities[e] );
			pushView( PointPiece( prev, EYESRC_VIEWCONTROL ), 0 );
			int part = 0;
			const char *moveto = EntValue( &entities[e], "moveto" );
			std::vector<int> seen;
			for ( int c = moveto[0] ? FindEntityByTargetname( moveto, -1 ) : -1;
				  c >= 0 && (int)seen.size() < MAX_VIEW_RAIL; c = FindEntityByTargetname( EntValue( &entities[c], "target" ), -1 ) )
			{
				const char *pc = EntValue( &entities[c], "classname" );
				if ( ( Q_stricmp( pc, "path_corner" ) && Q_stricmp( pc, "path_track" ) ) ||
					 std::find( seen.begin(), seen.end(), c ) != seen.end() )
					break;
				seen.push_back( c );
				dvec3 p = EntOrigin( &entities[c] );
				pushView( SegmentPiece( prev, p, EYESRC_VIEWCONTROL ), ++part );
				prev = p;
			}
		}
	}
	for ( size_t i = 0; i < opts.viewpoints.size(); i++ )
		pushView( PointPiece( opts.viewpoints[i], EYESRC_CLI ), 0 );
	for ( size_t k = 0; k < eyes.skyOrigins.size(); k++ )
		pushView( PointPiece( eyes.skyOrigins[k], EYESRC_SKYCAMERA ), 0 );
	for ( size_t i = 0; i < s_EyeLoose.size(); i++ )
	{
		int s = s_EyeLoose[i].source;
		eyes.viewpoints += IsViewpointSource( s );
	}

	// sample spacing: the requested one (#39), always. Nothing widens it: no sample cap, no free-memory
	// reading, no index limit (eye ids are 64 bit, bw_eyestore.h), so the eye set depends on the BSP, the
	// profile and the options alone. Two fixed caps remain in tier B, neither on the eye set:
	// FACE_MAX_CANDIDATES (bw_vis.cpp: past it a face's tiles bin a thinned set and the candidate sweep
	// pairs the rest) and SOLID_MAX_PAIRS (a viewpoint in solid: past it the face stays visible).
	s_EyeSpacing = opts.spacing;
	eyes.spacing = s_EyeSpacing;

	eyes.shell = EyeShellOn( s_EyeSpacing );

	// path chords (#39): every chord of every eye curve, in path order, indexed by
	// XY so that the real poly pieces record the stretches they hold
	{
		const int nFree = (int)graph.freeArcs.size(), nPath = nFree + (int)graph.surfEyes.size();
		s_PathFirst.assign( (size_t)nPath + 1, 0 );
		std::vector<float> tt;
		for ( int i = 0; i < nPath; i++ )
		{
			int c = PathItemChords( tt, i, NULL );
			s_PathFirst[i + 1] = s_PathFirst[i] + c;
			eyes.pieces[i < nFree ? EYESRC_ARC : EYESRC_SURF] += c;
		}
		if ( s_PathFirst[nPath] > (size_t)INT_MAX )
			Error( "bspwalk: %.0f path chords, more than an int indexes\n", (double)s_PathFirst[nPath] );
		s_PathChords.resize( s_PathFirst[nPath] );
		RunEyePass( nPath, PathChordsOne );
		std::vector<XYBox> boxes( s_PathChords.size() );
		for ( size_t i = 0; i < s_PathChords.size(); i++ )
		{
			const PathChord &c = s_PathChords[i];
			XYBox b = { MIN( c.a.x, c.b.x ), MIN( c.a.y, c.b.y ), MAX( c.a.x, c.b.x ), MAX( c.a.y, c.b.y ) };
			boxes[i] = b;
		}
		s_PathHash.Build( boxes, std::vector<unsigned char>( boxes.size(), 1 ) );
	}

	s_NodeBox.assign( s_EyeNodes.size(), XYBox() );
	s_NodeUsed.assign( s_EyeNodes.size(), 0 );
	s_NodeUnder.clear();
	s_NodeUnder.resize( s_EyeNodes.size() );
	RunEyePass( (int)s_EyeNodes.size(), NodeEyesOne );
	RunEyePass( (int)s_EyeSpecial.size(), SpecialEyesOne );

	// each chord's parts outside every real poly piece (#39): the stretches the
	// pieces recorded, sorted by chord (no thread order shows), merged, and the rest
	{
		std::vector<ChordHit> hits;
		size_t nHits = 0;
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
			nHits += s_EyeThreads[i].chordHits.size();
		hits.reserve( nHits );
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
		{
			std::vector<ChordHit> &h = s_EyeThreads[i].chordHits;
			hits.insert( hits.end(), h.begin(), h.end() );
			std::vector<ChordHit>().swap( h );
		}
		std::sort( hits.begin(), hits.end(), []( const ChordHit &a, const ChordHit &b ) {
			if ( a.chord != b.chord )
				return a.chord < b.chord;
			if ( a.t0 != b.t0 )
				return a.t0 < b.t0;
			return a.t1 < b.t1;
		} );
		s_PathParts.clear();
		std::vector< std::pair<double, double> > iv;
		std::vector<dvec3> ends;
		size_t h = 0;
		for ( size_t c = 0; c < s_PathChords.size(); c++ )
		{
			iv.clear();
			for ( ; h < hits.size() && hits[h].chord == (int)c; h++ )
				iv.push_back( std::make_pair( hits[h].t0, hits[h].t1 ) );
			const PathChord &pc = s_PathChords[c];
			ends.clear();
			eyes.pathLength += DLength( pc.b - pc.a );
			eyes.pathLengthKept += ChordKeptParts( pc.a, pc.b, iv.data(), iv.size(), ends );
			for ( size_t k = 0; k + 1 < ends.size(); k += 2 )
			{
				TileSeg s = { ends[k], ends[k + 1], 0.0, 1.0, pc.source, TILESEG_SEGMENT };
				s_PathParts.push_back( s );
				eyes.pathParts++;
			}
			// a clipped chord's own samples stay candidates for the tiles' cluster rule
			if ( !iv.empty() )
			{
				TileSeg s = { pc.a, pc.b, 0.0, 1.0, pc.source, TILESEG_SPARE };
				s_PathParts.push_back( s );
			}
		}
		eyes.pathChords = (long long)s_PathChords.size();
		std::vector<PathChord>().swap( s_PathChords );
		std::vector<size_t>().swap( s_PathFirst );
		s_PathHash = CXYHash();
	}
	RunEyePass( (int)s_PathParts.size(), PathPartsOne );
	RunEyePass( (int)s_EyeLoose.size(), LooseEyesOne );

	// gather
	std::vector<SolidViewHit> solidHits;
	std::vector<ListedPiece> listed;
	std::vector<TileKey> tileKeys;
	int capped = 0;
	eyes.clusters.assign( nClusters, 0 );
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		EyeThread &t = s_EyeThreads[i];
		for ( int c = 0; c < nClusters; c++ )
			eyes.clusters[c] |= t.clusters[c];
		if ( opts.keepPieces )
			eyes.keep.insert( eyes.keep.end(), t.keep.begin(), t.keep.end() );
		for ( int s = 0; s < EYESRC_COUNT; s++ )
			eyes.pieces[s] += t.pieces_[s];
		eyes.mappedPieces += t.mapped;
		solidHits.insert( solidHits.end(), t.solidViews.begin(), t.solidViews.end() );
		capped += t.cappedColumns;
		eyes.all.Merge( t.all );
		for ( size_t k = 0; k < t.listed.size(); k++ )
		{
			listed.push_back( ListedPiece() );
			std::swap( listed.back(), t.listed[k] );
		}
		tileKeys.insert( tileKeys.end(), t.tileKeys.begin(), t.tileKeys.end() );
		std::vector<EyePiece>().swap( t.keep );
		std::vector<EyePiece>().swap( t.pieces );
		std::vector<EyePiece>().swap( t.tmp );
		std::vector<EyePiece>().swap( t.eye );
		std::vector<ListedPiece>().swap( t.listed );
		std::vector<TileKey>().swap( t.tileKeys );
	}
	if ( capped )
		Msg( "eyes: %d node columns were cut into more than %d pieces; the rest of their obstacles were skipped "
			 "(those columns over-reach)\n", capped, (int)FEET_MAX_PIECES );
	// the fan eyes: of each cell's candidates over every thread the first in sample order, so
	// no thread order shows
	{
		std::vector<FanCand> fan;
		size_t nFan = 0;
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
			nFan += s_EyeThreads[i].fanCands.size();
		fan.reserve( nFan );
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
		{
			std::vector<FanCand> &f = s_EyeThreads[i].fanCands;
			fan.insert( fan.end(), f.begin(), f.end() );
			std::vector<FanCand>().swap( f );
			std::vector<EyeSample>().swap( s_EyeThreads[i].fanSamples );
		}
		CompactFanCands( fan );
		eyes.fanEyes.resize( fan.size() );
		for ( size_t i = 0; i < fan.size(); i++ )
			eyes.fanEyes[i] = fan[i].eye;
	}
	eyes.pieceClusters = eyes.clusters;
	// one entry per viewpoint (a point_viewcontrol's rail is several pieces): its
	// first piece with a sample in solid, whichever thread found which
	std::sort( solidHits.begin(), solidHits.end(), []( const SolidViewHit &a, const SolidViewHit &b ) {
		return a.viewpoint != b.viewpoint ? a.viewpoint < b.viewpoint : a.part < b.part;
	} );
	std::vector< std::pair<int, dvec3> > &solidViews = eyes.solidViews;
	solidViews.clear();
	for ( size_t i = 0; i < solidHits.size(); i++ )
	{
		if ( i == 0 || solidHits[i].viewpoint != solidHits[i - 1].viewpoint )
			solidViews.push_back( std::make_pair( solidHits[i].source, solidHits[i].at ) );
	}
	if ( !solidViews.empty() )
	{
		std::sort( solidViews.begin(), solidViews.end(), []( const std::pair<int, dvec3> &a, const std::pair<int, dvec3> &b ) {
			if ( a.first != b.first )
				return a.first < b.first;
			if ( a.second.x != b.second.x )
				return a.second.x < b.second.x;
			if ( a.second.y != b.second.y )
				return a.second.y < b.second.y;
			return a.second.z < b.second.z;
		} );
		// the JSON lists the same (eyes.solid_viewpoints); bspwalk_runner.py reads it from there
		Warning( "bspwalk: %d viewpoint(s) lie in a solid leaf; the engine draws every cluster from there and sees "
				 "through every brush side facing solid, so every face one of them sees stays visible (fewer faces "
				 "can be hidden). Move them into open space:\n", (int)solidViews.size() );
		for ( size_t i = 0; i < solidViews.size(); i++ )
			Warning( "  %s at (%.1f %.1f %.1f)\n", EyeSourceName( solidViews[i].first ), solidViews[i].second.x,
					 solidViews[i].second.y, solidViews[i].second.z );
	}
	for ( int c = 0; c < nClusters; c++ )
		eyes.eyeClusters += eyes.clusters[c];

	// The tier B eye store (#39). The tiles read the reached nodes by XY, the listed
	// pieces (in (pass, item) order: one thread made each item's, in order) and the
	// segments and points. Every tile any piece reaches is listed in canonical order
	// (layer: real, then sky camera 0, 1, ...; tx; ty), and each cluster lists the
	// tiles that can hold one of its samples: those of the pieces that touch it and
	// those that meet one of its leaves' boxes. No tile depends on another, so the store
	// makes any tile on demand, as often as its cache needs, and these inputs stay
	// until FreeEyeVolume.
	double tTiles = Plat_FloatTime();
	std::stable_sort( listed.begin(), listed.end(), []( const ListedPiece &a, const ListedPiece &b ) {
		return a.pass != b.pass ? a.pass < b.pass : a.item < b.item;
	} );
	s_TilePolys.clear();
	s_TilePolyUnder.clear();
	s_TileSegs.clear();
	for ( size_t k = 0; k < listed.size(); k++ )
	{
		EyePiece &p = listed[k].piece;
		if ( p.kind == EYE_POLY )
		{
			s_TilePolys.push_back( EyePiece() );
			std::swap( s_TilePolys.back(), p );
			s_TilePolyUnder.insert( s_TilePolyUnder.end(), listed[k].under.begin(), listed[k].under.end() );
		}
		else if ( p.kind == EYE_SEGMENT )
		{
			TileSeg s = { p.verts[0], p.verts[1], 0.0, 1.0, p.source, TILESEG_SEGMENT };
			s_TileSegs.push_back( s );
		}
	}
	std::vector<ListedPiece>().swap( listed );
	s_TileSegs.insert( s_TileSegs.end(), s_PathParts.begin(), s_PathParts.end() );
	std::vector<TileSeg>().swap( s_PathParts );
	for ( size_t i = 0; i < s_EyeLoose.size(); i++ )
	{
		const EyePiece &p = s_EyeLoose[i];
		bool point = p.kind == EYE_POINT;
		TileSeg s = { p.verts[0], point ? p.verts[0] : p.verts[1], 0.0, 1.0, p.source, point ? TILESEG_POINT : TILESEG_SEGMENT };
		s_TileSegs.push_back( s );
	}
	{
		std::vector<XYBox> boxes;
		boxes.reserve( s_TilePolys.size() + s_TileSegs.size() );
		for ( size_t i = 0; i < s_TilePolys.size(); i++ )
		{
			XYBox b = { s_TilePolys[i].mins.x, s_TilePolys[i].mins.y, s_TilePolys[i].maxs.x, s_TilePolys[i].maxs.y };
			boxes.push_back( b );
		}
		for ( size_t i = 0; i < s_TileSegs.size(); i++ )
		{
			const TileSeg &s = s_TileSegs[i];
			dvec3 a = s.a + ( s.b - s.a ) * s.u0, b = s.a + ( s.b - s.a ) * s.u1;
			XYBox box = { MIN( a.x, b.x ), MIN( a.y, b.y ), MAX( a.x, b.x ), MAX( a.y, b.y ) };
			boxes.push_back( box );
		}
		s_TileHash.Build( boxes, std::vector<unsigned char>( boxes.size(), 1 ) );
		s_NodeHash.Build( s_NodeBox, s_NodeUsed );
	}
	std::sort( tileKeys.begin(), tileKeys.end() );
	tileKeys.erase( std::unique( tileKeys.begin(), tileKeys.end() ), tileKeys.end() );
	s_Tiles.swap( tileKeys );
	std::vector<TileKey>().swap( tileKeys );
	if ( s_Tiles.size() > (size_t)EYE_STORE_MAX_TILES )
		Error( "bspwalk: %.0f eye tiles, more than the %d an eye id holds; raise -eyespacing\n", (double)s_Tiles.size(),
			   EYE_STORE_MAX_TILES );
	eyes.tiles = (int)s_Tiles.size();

	// the keep rule's occluder solids (EyeOccluders): the visibility stage's own set, built here
	// once, before any tile is made, and read by every level and by -eyeverify
	{
		double tOcc = Plat_FloatTime();
		s_Occ = EyeOccluders();
		BwVis_OccluderSolids( world, [&]( const ConvexShape &s, int, bool ) { s_Occ.Add( s ); } );
		s_Occ.Finish();
		eyes.keepSolids = s_Occ.Count();
		eyes.tKeepSolids = Plat_FloatTime() - tOcc;
	}

	EyeStoreSetup setup;
	setup.numTiles = (int)s_Tiles.size();
	setup.numClusters = nClusters;
	setup.tileSky.resize( s_Tiles.size() );
	for ( size_t i = 0; i < s_Tiles.size(); i++ )
		setup.tileSky[i] = s_Tiles[i].layer - 1;
	// Each cluster's tiles: every thread's (cluster, tile) pairs (the tiles the cluster's pieces
	// reach), and every tile of the table that meets the XY box of one of the cluster's leaves
	// (LeafClusterTiles), merged and mapped to tile ids. The union holds every tile a sample of
	// the cluster can lie in: the generator checks it for every sample (TileSampleCluster).
	size_t listPairsPieces = 0, listPairs = 0;
	double tLists = Plat_FloatTime();
	{
		std::vector<ClusterTile> all;
		size_t nAll = 0;
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
			nAll += s_EyeThreads[i].clTiles.size();
		all.reserve( nAll );
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
		{
			std::vector<ClusterTile> &c = s_EyeThreads[i].clTiles;
			all.insert( all.end(), c.begin(), c.end() );
			std::vector<ClusterTile>().swap( c );
		}
		std::sort( all.begin(), all.end() );
		all.erase( std::unique( all.begin(), all.end() ), all.end() );
		listPairsPieces = all.size();
		LeafClusterTiles( eyes, nClusters, all );
		std::sort( all.begin(), all.end() );
		all.erase( std::unique( all.begin(), all.end() ), all.end() );
		listPairs = all.size();
		setup.clTileOfs.assign( (size_t)nClusters + 1, 0 );
		setup.clTiles.resize( all.size() );
		for ( size_t i = 0; i < all.size(); i++ )
		{
			std::vector<TileKey>::const_iterator it = std::lower_bound( s_Tiles.begin(), s_Tiles.end(), all[i].key );
			if ( it == s_Tiles.end() || !( *it == all[i].key ) )
				Error( "bspwalk: an eye piece's tile (%d %d %d) is missing from the tile list\n", all[i].key.layer, all[i].key.tx,
					   all[i].key.ty );
			setup.clTiles[i] = (int)( it - s_Tiles.begin() );
			setup.clTileOfs[all[i].cluster + 1]++;
		}
		for ( int c = 0; c < nClusters; c++ )
			setup.clTileOfs[c + 1] += setup.clTileOfs[c];
	}
	tLists = Plat_FloatTime() - tLists;
	setup.pieceClusters = eyes.pieceClusters;
	// The piece parts' bound per cluster (MarkRegion). The store merges each cluster's samples
	// into it: the descent does not cut a flat piece (one with no thickness; it fails every
	// clip), so only its corners reach MarkRegion and the samples along it in the clusters
	// between lie outside the bound of the parts (on d1_trainstation_02, 120 samples outside
	// the box of the parts, 271 outside their k-DOP). A sample is an eye position, so the
	// region holds it, and with it the stretch between collinear samples.
	setup.partBound.assign( nClusters, EyeBound() );
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		const EyeThread &t = s_EyeThreads[i];
		for ( int c = 0; c < nClusters && c < (int)t.region.size(); c++ )
			setup.partBound[c].Merge( t.region[c] );
	}
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
		std::vector<EyeBound>().swap( s_EyeThreads[i].region );
	// The exact hull points beside the bounds (#155): the threads' lists merged in
	// thread order, sorted lexicographically and reduced once more, so the result does
	// not depend on the thread schedule. The samples are not part of it: the count pass
	// tests them one by one, and the region rule is only asked when no sample of the
	// cluster is in front.
	setup.partPts.assign( nClusters, std::vector<dvec3>() );
	setup.partInexact.assign( nClusters, 0 );
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		const EyeThread &t = s_EyeThreads[i];
		for ( int c = 0; c < nClusters && c < (int)t.regionPts.size(); c++ )
		{
			setup.partPts[c].insert( setup.partPts[c].end(), t.regionPts[c].begin(), t.regionPts[c].end() );
		}
	}
	for ( int c = 0; c < nClusters; c++ )
	{
		std::sort( setup.partPts[c].begin(), setup.partPts[c].end(), RegionPointLess );
		bool inexact = setup.partInexact[c] != 0;
		ReduceRegionPoints( setup.partPts[c], inexact, true );
		setup.partInexact[c] = inexact;
	}
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		std::vector< std::vector<dvec3> >().swap( s_EyeThreads[i].regionPts );
	}
	setup.budgetBytes = opts.cacheMB * 1024.0 * 1024.0;
	setup.gen = GenerateTile;
	for ( int k = 0; k <= EYE_MAX_REFINE; k++ )
		s_Gen[k] = EyeGen();
	s_Gen[0].spacing = s_EyeSpacing;
	s_Gen[0].shell = EyeShellOn( s_EyeSpacing );
	setup.ctx = &s_Gen[0];
	eyes.store.reset( new EyeStore( setup ) );
	s_pEyeSetStore = eyes.store.get();
	s_Gen[0].store = s_pEyeSetStore;
	s_UnrecordedWarned = 0;
	s_UnplacedWarned = 0;

	// the viewpoint samples in solid, in the eye set's order (the real layer's tiles by (tx,
	// ty), each by (x, y, z)), one per point: the one the tile's dedupe keeps
	{
		std::vector<EyeSample> &se = eyes.solidEyes;
		se.clear();
		for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
		{
			std::vector<EyeSample> &v = s_EyeThreads[i].solidEyes;
			se.insert( se.end(), v.begin(), v.end() );
			std::vector<EyeSample>().swap( v );
		}
		std::sort( se.begin(), se.end(), []( const EyeSample &a, const EyeSample &b ) {
			double ta = floor( a.x / EYE_TILE ), tb = floor( b.x / EYE_TILE );
			if ( ta != tb )
				return ta < tb;
			ta = floor( a.y / EYE_TILE );
			tb = floor( b.y / EYE_TILE );
			if ( ta != tb )
				return ta < tb;
			return SampleOrder( a, b );
		} );
		se.erase( std::unique( se.begin(), se.end(), []( const EyeSample &a, const EyeSample &b ) {
			return a.x == b.x && a.y == b.y && a.z == b.z;
		} ), se.end() );
	}
	tTiles = Plat_FloatTime() - tTiles;

	// scratch the piece pass leaves (the generator has its own, per thread)
	for ( int i = 0; i <= MAX_TOOL_THREADS; i++ )
	{
		EyeThread &t = s_EyeThreads[i];
		std::vector<EyePiece>().swap( t.tilePieces );
		std::vector<const EyePiece *>().swap( t.tilePtrs );
		std::vector<SpareChord>().swap( t.spare );
		t.tile = TileScratch();
		std::vector<EyeSample>().swap( t.viewSamples );
		std::vector<EyePiece>().swap( t.eye );
		std::vector<EyePiece>().swap( t.pieces );
		std::vector<EyePiece>().swap( t.tmp );
		std::vector<int>().swap( t.pieceCl );
	}
	std::vector<EyePiece>().swap( s_EyeLoose );
	eyes.tBuild = Plat_FloatTime() - t0;

	Msg( "eyes:" );
	for ( int s = 0; s < EYESRC_COUNT; s++ )
		Msg( " %s %d", EyeSourceName( s ), eyes.pieces[s] );
	// the dropped planes put back and the sliver backstop counts (#160 item 4), only when
	// one fired: a run none fired in prints the line exactly as it did before
	const long long nKept = s_EyePolyKept.load( std::memory_order_relaxed );
	const long long nRefused = s_EyeClipRefused.load( std::memory_order_relaxed );
	const long long nRebound = s_EyeFeetRebound.load( std::memory_order_relaxed );
	const long long nFeetDropped = s_EyeFeetDropped.load( std::memory_order_relaxed );
	char slivers[256];
	if ( nKept || nRefused || nRebound || nFeetDropped )
		Q_snprintf( slivers, sizeof( slivers ),
					"; %lld dropped bounding plane(s) kept, %lld clip part(s) refused, %lld feet piece(s) re-bound, %lld of "
					"them dropped",
					nKept, nRefused, nRebound, nFeetDropped );
	else
		slivers[0] = 0;
	Msg( " pieces%s; %d of %d clusters; %d viewpoints; samples at %gu, made per tile on demand; %.2f s%s\n",
		 eyes.sky ? " (and each mapped into the 3D skybox)" : "", eyes.eyeClusters, nClusters, eyes.viewpoints, s_EyeSpacing,
		 eyes.tBuild, slivers );
	Msg( "eyes: path chords %lld (%.0fu), %lld parts kept outside the poly pieces (%.0fu); shell %s (%d occluder solids for its "
		 "keep rule, %.2f s); %d tiles, %lld cluster-tile pairs (%lld from the pieces alone; the lists take %.2f s), a %.0f MB "
		 "cache (%.2f s)\n",
		 eyes.pathChords, eyes.pathLength, eyes.pathParts, eyes.pathLengthKept, eyes.shell ? "on" : "off (spacing over 16u)",
		 eyes.keepSolids, eyes.tKeepSolids, eyes.tiles, (long long)listPairs, (long long)listPairsPieces, tLists, opts.cacheMB,
		 tTiles );
	for ( size_t k = 0; k < eyes.skyOrigins.size(); k++ )
		Msg( "eyes: sky_camera at (%.1f %.1f %.1f), scale %g\n", eyes.skyOrigins[k].x, eyes.skyOrigins[k].y,
			 eyes.skyOrigins[k].z, eyes.skyScales[k] );
}

void PrintEyeStoreStats( const EyeVolume &eyes )
{
	EyeStore *store = eyes.store.get();
	if ( !store )
		return;
	// what the visibility stage made: the tiles of the clusters its face pass reads (nothing when no face got there)
	EyeStoreStats st = store->Stats();
	Msg( "eyes: %d of %d eye clusters needed by the face pass (%d of them with no sample), %d of %d tiles generated: %lld "
		 "samples (%.0f made); a %.0f MB cache: %lld tiles made again after eviction, peak %.1f MB resident; %.2f s "
		 "generating (summed over threads)\n",
		 store->NeededClusters(), eyes.eyeClusters, (int)store->BareClusters().size(), st.tilesGenerated, store->NumTiles(),
		 st.samples, (double)st.made, store->BudgetBytes() / ( 1024.0 * 1024.0 ), st.regenerations,
		 st.peakBytes / ( 1024.0 * 1024.0 ), st.genSeconds );
	if ( st.unrecorded || st.unplaced )
		Msg( "eyes: %lld sample(s) took the cluster of their unrounded position (their float position lies in a cluster no eye "
			 "piece touches), %lld were left in cluster -1 (no eye piece touches their cluster, rounded or not)\n",
			 st.unrecorded, st.unplaced );
}

std::unique_ptr<EyeStore> MakeRefinedEyeStore( const EyeVolume &eyes, int level, double budgetBytes )
{
	if ( level < 1 || level > EYE_MAX_REFINE || !eyes.store || eyes.store.get() != s_pEyeSetStore )
		Error( "bspwalk: refinement level %d asked for outside 1 to %d, or without the eye set's store\n", level, EYE_MAX_REFINE );
	if ( s_UnderOfs.empty() )
	{
		s_UnderOfs.assign( s_NodeUnder.size() + 1, 0 );
		for ( size_t i = 0; i < s_NodeUnder.size(); i++ )
			s_UnderOfs[i + 1] = s_UnderOfs[i] + s_NodeUnder[i].size();
	}
	const size_t entries = s_UnderOfs.back() + s_TilePolyUnder.size();
	for ( int j = 1; j <= level; j++ )
	{
		EyeGen &g = s_Gen[j];
		if ( g.under )
			continue;
		g.level = j;
		g.spacing = ldexp( s_EyeSpacing, -j );
		g.shell = EyeShellOn( g.spacing );
		g.under.reset( new std::atomic<int>[entries > 0 ? entries : 1] );
		for ( size_t i = 0; i < entries; i++ )
			g.under[i].store( -1, std::memory_order_relaxed );
	}
	EyeStoreSetup setup;
	eyes.store->CopySetup( setup );
	setup.budgetBytes = budgetBytes;
	setup.gen = GenerateTile;
	setup.ctx = &s_Gen[level];
	std::unique_ptr<EyeStore> store( new EyeStore( setup ) );
	s_Gen[level].store = store.get();
	return store;
}

void FreeRefinedEyeStore( std::unique_ptr<EyeStore> &store )
{
	if ( !store )
		return;
	// the level's context must not keep pointing at the freed store (#39 stage D)
	for ( int j = 1; j <= EYE_MAX_REFINE; j++ )
	{
		if ( s_Gen[j].store == store.get() )
			s_Gen[j].store = NULL;
	}
	store.reset();
}

double RefinedEyeSpacing( int level )
{
	return ldexp( s_EyeSpacing, -level );
}

// -eyeverify: every piece of each layer, mapped into it, and every clipped path chord.
static std::vector< std::vector<EyePiece> > s_VerifyPieces;
static std::vector< std::vector<SpareChord> > s_VerifySpare;
static std::atomic<int> s_VerifyDiffer, s_VerifyRule, s_VerifyReported;
static std::atomic<long long> s_VerifySamples, s_VerifyUnplaced;
static const EyeGen *s_pVerifyGen;		// the level being checked (#39 stage D: every level up to -eyerefine)
static EyeStore *s_pVerifyStore;		// ... and a store of that level, for the clusters and the tile lists

static bool SameTile( const EyeTileData &a, const EyeTileData &b )
{
	return a.xyz == b.xyz && a.source == b.source && a.groupCl == b.groupCl && a.groupOfs == b.groupOfs && a.made == b.made &&
		   a.unrecorded == b.unrecorded && a.unplaced == b.unplaced && a.occKept == b.occKept;
}

static void VerifyTileOne( int, int tile )
{
	GenScratch scratch;
	EyeThread &t = *scratch.t;
	const EyeGen &gen = *s_pVerifyGen;
	EyeStore &store = *s_pVerifyStore;
	EyeTileData a, b;
	TilePacker packA( t, tile, store, a, NULL );
	a.made = (long long)TileSamples( t, tile, gen, &packA );
	packA.Finish();
	TileFrame f;
	MakeTileFrame( tile, gen, f );
	const std::vector<EyePiece> &all = s_VerifyPieces[f.L];
	const std::vector<SpareChord> &spare = s_VerifySpare[f.L];
	t.tilePtrs.resize( all.size() );
	for ( size_t i = 0; i < all.size(); i++ )
		t.tilePtrs[i] = &all[i];
	t.tileOut.clear();
	std::vector<int> spareCl, kept;
	// at level k each poly gets the under-cover chords of every level up to k, worked out here
	// ('coarser' k), and the keep rule reads the same solids the tiles do. The reference way: the
	// whole tile at once and every dropped interior height listed for the cluster rule, so the
	// strips and the runs (#142) are checked against it on every tile
	b.made = (long long)SampleTilePieces( t.tilePtrs.data(), t.tilePtrs.size(), spare.data(), spare.size(), f.sp, gen.shell, true,
										  f.L - 1, f.r, t.tile, t.tileOut, NULL, 1, gen.level, &spareCl, &s_Occ, true );
	// the cluster rule's postcondition: every cluster one of the candidates it looked at lies in
	// has a kept sample of the tile (leaf clusters of the float positions, as the rule reads them)
	for ( size_t i = 0; i < t.tileOut.size(); i++ )
		kept.push_back( t.tileOut[i].cluster );
	std::sort( kept.begin(), kept.end() );
	int missing = 0;
	for ( size_t i = 0; i < spareCl.size(); i++ )
		missing += !std::binary_search( kept.begin(), kept.end(), spareCl[i] );
	TilePacker packB( t, tile, store, b, NULL );
	packB.Strip( t.tileOut.data(), t.tileOut.size() );
	packB.Finish();
	// and the store's: no sample takes a cluster tier A did not use (EyeVolume::clusters)
	for ( size_t g = 0; g < a.groupCl.size(); g++ )
		missing += a.groupCl[g] >= 0 && ( a.groupCl[g] >= store.NumClusters() || !store.PieceCluster( a.groupCl[g] ) );
	s_VerifySamples += a.Count();
	s_VerifyUnplaced += a.unplaced;
	const TileKey &key = s_Tiles[tile];
	bool differ = !SameTile( a, b );
	if ( differ )
		s_VerifyDiffer++;
	if ( missing )
		s_VerifyRule++;
	if ( ( differ || missing ) && s_VerifyReported++ < 20 )
		Warning( "bspwalk: -eyeverify: level %d, tile %d (layer %d, %d %d): %s%s%d samples (%lld made) from the tile's pieces, %d "
				 "(%lld made) from every piece; %d cluster(s) of the rule's candidates have no kept sample or are no eye cluster\n",
				 gen.level, tile, key.layer, key.tx, key.ty,
				 differ ? "the samples differ; " : "", missing ? "the cluster rule fails; " : "", a.Count(), a.made, b.Count(),
				 b.made, missing );
}

bool VerifyEyeTiles( EyeVolume &eyes, int levels )
{
	if ( !eyes.store )
		return true;
	double t0 = Plat_FloatTime();
	std::vector<EyePiece> real;
	{
		GenScratch scratch;
		EyeThread &t = *scratch.t;
		for ( size_t k = 0; k < s_EyeNodes.size(); k++ )
		{
			if ( !s_NodeUsed[k] )
				continue;
			NodePieces( t, s_EyeNodes[k] );
			real.insert( real.end(), t.eye.begin(), t.eye.end() );
		}
	}
	real.insert( real.end(), s_TilePolys.begin(), s_TilePolys.end() );
	std::vector<TileSeg> spareSegs;
	for ( size_t i = 0; i < s_TileSegs.size(); i++ )
	{
		const TileSeg &s = s_TileSegs[i];
		if ( s.kind == TILESEG_SPARE )
			spareSegs.push_back( s );
		else
			real.push_back( s.kind == TILESEG_POINT ? PointPiece( s.a, s.source ) : SegmentPiece( s.a, s.b, s.source ) );
	}
	s_VerifyPieces.assign( s_nLayers, std::vector<EyePiece>() );
	s_VerifySpare.assign( s_nLayers, std::vector<SpareChord>() );
	for ( int L = 0; L < s_nLayers; L++ )
	{
		TileFrame f;
		f.L = L;
		f.scale = L ? eyes.skyScales[L - 1] : 1.0;
		f.origin = L ? eyes.skyOrigins[L - 1] : dvec3( 0, 0, 0 );
		f.gx0 = f.gy0 = -1e300;
		f.gx1 = f.gy1 = 1e300;
		std::vector<EyePiece> &out = s_VerifyPieces[L];
		out.resize( real.size() );
		for ( size_t i = 0; i < real.size(); i++ )
		{
			if ( L )
				SkyMapPiece( real[i], f.origin, f.scale, out[i] );
			else
				out[i] = real[i];
		}
		for ( size_t i = 0; i < spareSegs.size(); i++ )
		{
			SpareChord c;
			FrameSpare( f, spareSegs[i], c );
			s_VerifySpare[L].push_back( c );
		}
	}
	// level 0 (the eye set) and every refinement level the face pass may run (#39 stage D), each
	// tile against the brute-force set at that level's spacing; a level's store gives the clusters
	// and the tile lists (a fresh one per level, so a list miss is that level's)
	levels = MAX( 0, MIN( levels, EYE_MAX_REFINE ) );
	bool ok = true;
	eyes.verifyLevels.clear();
	eyes.verifyDiffer = 0;
	for ( int k = 0; k <= levels; k++ )
	{
		const double tk = Plat_FloatTime();
		std::unique_ptr<EyeStore> level;
		if ( k )
			level = MakeRefinedEyeStore( eyes, k, 1024.0 * 1024.0 );
		s_pVerifyGen = &s_Gen[k];
		s_pVerifyStore = k ? level.get() : s_pEyeSetStore;
		s_VerifyDiffer = 0;
		s_VerifyRule = 0;
		s_VerifyReported = 0;
		s_VerifySamples = 0;
		s_VerifyUnplaced = 0;
		RunThreadsBatched( eyes.tiles, VerifyTileOne );
		TrimEyeScratch();
		// a sample outside its cluster's tile list (CheckClusterTile) fails the verify too
		EyeVerifyLevel v;
		v.level = k;
		v.spacing = RefinedEyeSpacing( k );
		v.tiles = eyes.tiles;
		v.samples = s_VerifySamples.load();
		v.differ = s_VerifyDiffer.load();
		v.rule = s_VerifyRule.load();
		v.listMiss = s_pVerifyStore->ListMiss();
		// a sample in no eye cluster is no eye with vis data (TileSampleCluster): its piece reaches a
		// cluster the piece pass did not mark, or the sample lies off its piece (#143); either way the
		// eye set is not the pieces'. Without vis data there are no eye clusters and every sample is an
		// eye (in its tile's bucket), so none is counted then.
		v.unplaced = s_pVerifyStore->NumClusters() > 0 ? s_VerifyUnplaced.load() : 0;
		const bool pass = !v.differ && !v.rule && !v.listMiss && !v.unplaced;
		ok = ok && pass;
		eyes.verifyLevels.push_back( v );
		eyes.verifyDiffer += v.differ;
		if ( !k )
		{
			eyes.verifyTiles = v.tiles;
			eyes.verifySamples = v.samples;
		}
		Msg( "eyeverify: level %d (eyes %gu apart): %d tiles, %lld samples, %d pieces per layer: %d tile(s) differ from the "
			 "brute-force set, %d break the cluster rule, %lld sample(s) in no eye cluster, the cluster tile lists are %s: %s (%.2f s)\n", k, v.spacing, v.tiles,
			 v.samples, (int)real.size(), v.differ, v.rule, v.unplaced, v.listMiss ? "INCOMPLETE" : "complete", pass ? "PASS" : "FAIL",
			 Plat_FloatTime() - tk );
		s_pVerifyGen = NULL;
		s_pVerifyStore = NULL;
		FreeRefinedEyeStore( level );
	}
	std::vector< std::vector<EyePiece> >().swap( s_VerifyPieces );
	std::vector< std::vector<SpareChord> >().swap( s_VerifySpare );
	eyes.verified = true;
	Msg( "eyeverify: %d level(s): %s (%.2f s)\n", levels + 1, ok ? "PASS" : "FAIL", Plat_FloatTime() - t0 );
	return ok;
}

void FreeEyeVolume( EyeVolume &eyes )
{
	eyes.store.reset();
	s_pEyeSetStore = NULL;
	for ( int k = 0; k <= EYE_MAX_REFINE; k++ )
		s_Gen[k] = EyeGen();
	std::vector<size_t>().swap( s_UnderOfs );
	s_NodeHash = CXYHash();
	std::vector<XYBox>().swap( s_NodeBox );
	std::vector<unsigned char>().swap( s_NodeUsed );
	std::vector< std::vector<int> >().swap( s_NodeUnder );
	s_TileHash = CXYHash();
	s_Occ = EyeOccluders();
	std::vector<EyePiece>().swap( s_TilePolys );
	std::vector<int>().swap( s_TilePolyUnder );
	std::vector<TileSeg>().swap( s_TileSegs );
	std::vector<TileKey>().swap( s_Tiles );
	s_EyeCrouchObs = ObstacleSet();
	s_EyeStandObs = ObstacleSet();
	s_bStandColumn = false;
	std::vector<int>().swap( s_EyeNodes );
	std::vector<double>().swap( s_EyeRise );
	TrimEyeScratch();
}
