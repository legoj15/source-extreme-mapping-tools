//========= bspwalk: native BSP walker (docs/bsp_walker_rebuild.md) ==========//
//
// Purpose: -selftest. Known-answer checks of the Minkowski grow routine and of
//          the Stage 2 polygon subtraction. Every grow answer here is derived
//          by hand from P (+) (-B), with
//          support_{-B}(n) = 16|nx| + 16|ny| + h*max(0,-nz).
//
//=============================================================================//

#include "cmdlib.h"
#include "bw_grow.h"
#include "bw_walk.h"
#include "bw_world.h"
#include "bw_arcs.h"
#include "bw_optix.h"
#include "bw_vis.h"
#include "bw_eyestore.h"
#include "bw_sweepdir.h"
#include "bsplib.h"
#include "bspflags.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <set>
#include <thread>

static int s_nFailures;
static int s_nChecks;
static int s_nGpuChecks;	// of s_nChecks, the ones that exist only with a GPU
static int s_nGpuSkipped;	// GPU-only arc checks left out because no GPU came up
static bool s_bVisGpuSkipped;	// TestVisGpu's device checks left out (no GPU); their number is not known then
static void TestVisGpuDevice( const float g );

static void Check( bool bOk, const char *pszWhat, ... )
{
	char buf[512];
	va_list marker;
	va_start( marker, pszWhat );
	Q_vsnprintf( buf, sizeof( buf ), pszWhat, marker );
	va_end( marker );

	s_nChecks++;
	if ( !bOk )
		s_nFailures++;
	Msg( "  [%s] %s\n", bOk ? "pass" : "FAIL", buf );
}

static bool Near( double a, double b, double tol = 1e-9 )
{
	return fabs( a - b ) <= tol;
}

// Is there a plane with this (unit) normal and offset?
static bool HasPlane( const GrownPolytope &p, const dvec3 &n, double d )
{
	for ( size_t i = 0; i < p.planes.size(); i++ )
	{
		if ( DDot( p.planes[i].n, n ) > 1.0 - 1e-9 && Near( p.planes[i].d, d, 1e-7 ) )
			return true;
	}
	return false;
}

static void AxialPlane( DPlane &p, int axis, double sign, double d )
{
	p.n = dvec3( 0, 0, 0 );
	p.n[axis] = sign;
	p.d = d;
}

// Builds a polytope straight from a plane list, for the verifier's negative test.
static void PolytopeFromPlanes( const std::vector<DPlane> &planes, GrownPolytope &out )
{
	ConvexShape s;
	ConvexFromPlanes( planes.data(), (int)planes.size(), s );
	out.planes = planes;
	out.verts = s.verts;
	out.faces = s.faces;
	out.mins = s.mins;
	out.maxs = s.maxs;
}

static void VerifyCheck( const ConvexShape &src, const PlayerHull &hull, const GrownPolytope &p, const char *pszName )
{
	char why[256] = "";
	bool ok = VerifyGrown( src, hull, p, why, sizeof( why ) );
	Check( ok, "%s: polytope equals hull of {v + c} (%s)", pszName, ok ? "ok" : why );
}

//-----------------------------------------------------------------------------
// (a) Axis-aligned 64^3 cube centred on the origin.
//-----------------------------------------------------------------------------
static void TestCube()
{
	Msg( "(a) cube [-32,32]^3\n" );
	DPlane planes[6];
	for ( int a = 0; a < 3; a++ )
	{
		AxialPlane( planes[a * 2 + 0], a, 1.0, 32.0 );
		AxialPlane( planes[a * 2 + 1], a, -1.0, 32.0 );
	}
	ConvexShape cube;
	Check( ConvexFromPlanes( planes, 6, cube ), "source cube builds from its 6 planes" );

	PlayerProfile prof;
	GrownPolytope stand;
	bool ok = GrowConvex( cube, prof.Stand(), stand );
	Check( ok, "stand grow succeeds" );
	Check( Near( stand.mins.x, -48 ) && Near( stand.mins.y, -48 ) && Near( stand.mins.z, -104 ) &&
		   Near( stand.maxs.x, 48 ) && Near( stand.maxs.y, 48 ) && Near( stand.maxs.z, 32 ),
		   "stand: bounds [-48,48]x[-48,48]x[-104,32] (got [%g,%g]x[%g,%g]x[%g,%g])",
		   stand.mins.x, stand.maxs.x, stand.mins.y, stand.maxs.y, stand.mins.z, stand.maxs.z );
	Check( HasPlane( stand, dvec3( 1, 0, 0 ), 48 ) && HasPlane( stand, dvec3( -1, 0, 0 ), 48 ) &&
		   HasPlane( stand, dvec3( 0, 1, 0 ), 48 ) && HasPlane( stand, dvec3( 0, -1, 0 ), 48 ) &&
		   HasPlane( stand, dvec3( 0, 0, 1 ), 32 ) && HasPlane( stand, dvec3( 0, 0, -1 ), 104 ),
		   "stand: planes +-X 48, +-Y 48, +Z 32, -Z 104" );
	Check( Near( PolytopeVolume( stand.verts, stand.faces ), 96.0 * 96.0 * 136.0, 1e-3 ),
		   "stand: volume 96*96*136 (got %.3f)", PolytopeVolume( stand.verts, stand.faces ) );
	VerifyCheck( cube, prof.Stand(), stand, "stand" );

	GrownPolytope crouch;
	ok = GrowConvex( cube, prof.Crouch(), crouch );
	Check( ok && Near( crouch.mins.z, -68 ) && Near( crouch.maxs.z, 32 ),
		   "crouch: z in [-68,32] (got [%g,%g])", crouch.mins.z, crouch.maxs.z );
	VerifyCheck( cube, prof.Crouch(), crouch, "crouch" );

	// Negative test for the verifier itself: drop the +Z facet and rebuild.
	// The result is unbounded upward (clipped only by the huge base winding),
	// so its vertices are not sum points and verification must fail.
	std::vector<DPlane> cut;
	for ( size_t i = 0; i < stand.planes.size(); i++ )
	{
		if ( stand.planes[i].n.z < 0.5 )
			cut.push_back( stand.planes[i] );
	}
	GrownPolytope broken;
	PolytopeFromPlanes( cut, broken );
	char why[256] = "";
	Check( !VerifyGrown( cube, prof.Stand(), broken, why, sizeof( why ) ),
		   "verifier rejects the cube sum with its +Z facet removed (%s)", why );
}

//-----------------------------------------------------------------------------
// The 45 degree ramp wedge used by (b): base [0,64]x[0,64] on z=0, rising
// along +X to z=64 at x=64. Rotated by yawDeg about Z.
//-----------------------------------------------------------------------------
static void BuildRamp( double yawDeg, ConvexShape &out, dvec3 &slopeN )
{
	const double r2 = sqrt( 0.5 );
	dvec3 localN[5] = { dvec3( 0, 0, -1 ), dvec3( 1, 0, 0 ), dvec3( 0, -1, 0 ), dvec3( 0, 1, 0 ), dvec3( -r2, 0, r2 ) };
	double localD[5] = { 0, 64, 0, 64, 0 };

	double c = cos( yawDeg * M_PI / 180.0 ), s = sin( yawDeg * M_PI / 180.0 );
	DPlane planes[5];
	for ( int i = 0; i < 5; i++ )
	{
		// a rotation about the origin preserves every plane offset d
		planes[i].n = dvec3( c * localN[i].x - s * localN[i].y, s * localN[i].x + c * localN[i].y, localN[i].z );
		planes[i].d = localD[i];
	}
	slopeN = planes[4].n;
	ConvexFromPlanes( planes, 5, out );
}

static void TestRamp()
{
	PlayerProfile prof;
	PlayerHull hull = prof.Stand();

	Msg( "(b1) 45-degree ramp, axis aligned\n" );
	{
		ConvexShape ramp;
		dvec3 sn;
		BuildRamp( 0.0, ramp, sn );

		GrownPolytope g;
		bool ok = GrowConvex( ramp, hull, g );
		Check( ok, "grow succeeds" );
		double expect = 16.0 * ( fabs( sn.x ) + fabs( sn.y ) ) + 72.0 * ( sn.z < 0 ? -sn.z : 0 );
		Check( HasPlane( g, sn, expect ), "slope plane offset = max n.v (0) + 16|nx| + 16|ny| + 72 max(0,-nz) = %.9f", expect );
		Check( HasPlane( g, dvec3( -1, 0, 0 ), 16 ) && HasPlane( g, dvec3( 0, 0, 1 ), 64 ),
			   "bevel -X at 16 (wedge's x=0 edge) and +Z at 64 (ridge)" );
		Check( HasPlane( g, dvec3( 1, 0, 0 ), 80 ) && HasPlane( g, dvec3( 0, 1, 0 ), 80 ) &&
			   HasPlane( g, dvec3( 0, -1, 0 ), 16 ) && HasPlane( g, dvec3( 0, 0, -1 ), 72 ),
			   "faces +X 80, +Y 80, -Y 16, -Z 72" );
		VerifyCheck( ramp, hull, g, "axis ramp" );
	}

	Msg( "(b2) 45-degree ramp, yawed 30 degrees\n" );
	{
		ConvexShape ramp;
		dvec3 sn;
		BuildRamp( 30.0, ramp, sn );
		GrownPolytope g;
		bool ok = GrowConvex( ramp, hull, g );
		Check( ok, "grow succeeds" );
		double expect = 16.0 * ( fabs( sn.x ) + fabs( sn.y ) ) + 72.0 * ( sn.z < 0 ? -sn.z : 0 );
		Check( HasPlane( g, sn, expect ), "slope plane offset = %.9f", expect );

		// The slope's side edge at y'=0 runs along D = (cos30, sin30, 1). D x (-X)
		// = (0, -1, 0.5): P attains its max (0) along that edge, -B along its
		// X edge (y=-16, z=0), so the face is edge (+) edge = 2-D: a true bevel.
		dvec3 bevel( 0, -1, 0.5 );
		DNormalize( bevel );
		double bevelD = 16.0 * fabs( bevel.y );
		Check( HasPlane( g, bevel, bevelD ), "edge x axis bevel n=(0,-0.894,0.447) at d=%.9f", bevelD );
		VerifyCheck( ramp, hull, g, "yawed ramp" );

		// Negative test for the verifier: drop that bevel (plane and face).
		// Every remaining vertex is still a sum point and every plane still
		// supports, so only the plane-corner check can notice.
		GrownPolytope cut = g;
		for ( size_t i = 0; i < cut.planes.size(); i++ )
		{
			if ( DDot( cut.planes[i].n, bevel ) > 1.0 - 1e-9 )
			{
				cut.planes.erase( cut.planes.begin() + i );
				cut.faces.erase( cut.faces.begin() + i );
				break;
			}
		}
		char why[256] = "";
		Check( cut.planes.size() + 1 == g.planes.size() && !VerifyGrown( ramp, hull, cut, why, sizeof( why ) ),
			   "verifier rejects the yawed ramp sum with that bevel removed (%s)", why );
	}
}

//-----------------------------------------------------------------------------
// (c) A single flat triangle grows into a closed polytope.
//-----------------------------------------------------------------------------
static void TestTriangle()
{
	PlayerProfile prof;
	Msg( "(c) flat triangles\n" );

	struct
	{
		const char *name;
		dvec3 a, b, c;
	} tris[2] =
	{
		{ "sloped", dvec3( 0, 0, 0 ), dvec3( 100, 0, 0 ), dvec3( 30, 50, 10 ) },
		{ "vertical sliver in x=0", dvec3( 0, 0, 0 ), dvec3( 0, 0, 50 ), dvec3( 0, 40, 0 ) },
	};

	for ( int t = 0; t < 2; t++ )
	{
		ConvexShape tri;
		Check( ConvexFromTriangle( tris[t].a, tris[t].b, tris[t].c, tri ) && tri.flat, "%s: flat source", tris[t].name );
		for ( int posture = 0; posture < 2; posture++ )
		{
			PlayerHull hull = posture ? prof.Crouch() : prof.Stand();
			const char *pn = posture ? "crouch" : "stand";
			GrownPolytope g;
			bool ok = GrowConvex( tri, hull, g );
			double vol = ok ? PolytopeVolume( g.verts, g.faces ) : 0;
			Check( ok && vol > 1.0, "%s %s: closed, volume %.1f > 0", tris[t].name, pn, vol );
			Check( ok && g.maxs.x - g.mins.x >= 32.0 - 1e-9 && g.maxs.y - g.mins.y >= 32.0 - 1e-9,
				   "%s %s: >= 32u wide in X and Y (%.3f x %.3f)", tris[t].name, pn, g.maxs.x - g.mins.x, g.maxs.y - g.mins.y );
			VerifyCheck( tri, hull, g, pn );
		}
	}
}

//-----------------------------------------------------------------------------
// (d) Stage 2: convex polygon minus convex polytope.
//-----------------------------------------------------------------------------
static void BoxPlanes( const dvec3 &mins, const dvec3 &maxs, std::vector<DPlane> &planes )
{
	planes.resize( 6 );
	for ( int a = 0; a < 3; a++ )
	{
		AxialPlane( planes[a * 2 + 0], a, 1.0, maxs[a] );
		AxialPlane( planes[a * 2 + 1], a, -1.0, -mins[a] );
	}
}

static void SquareZ0( double x0, double y0, double x1, double y1, DWinding &w )
{
	// CCW seen from above, as an up face is
	w.resize( 4 );
	w[0] = dvec3( x0, y0, 0 );
	w[1] = dvec3( x1, y0, 0 );
	w[2] = dvec3( x1, y1, 0 );
	w[3] = dvec3( x0, y1, 0 );
}

static double TotalArea( const std::vector<DWinding> &pieces )
{
	double a = 0;
	for ( size_t i = 0; i < pieces.size(); i++ )
		a += WalkPolyArea( pieces[i] );
	return a;
}

// Subtracts several polytopes in turn, as BuildWalkPolygons does.
static void SubtractAll( const DWinding &poly, const std::vector<const GrownPolytope *> &obstacles, double shrink,
						 std::vector<DWinding> &out )
{
	out.assign( 1, poly );
	for ( size_t k = 0; k < obstacles.size(); k++ )
	{
		std::vector<DWinding> next;
		for ( size_t i = 0; i < out.size(); i++ )
			SubtractPolytope( out[i], obstacles[k]->planes.data(), (int)obstacles[k]->planes.size(), shrink, next );
		out.swap( next );
	}
}

static void TestSubtract()
{
	Msg( "(d) walkable polygon minus polytope\n" );

	DWinding square;
	SquareZ0( 0, 0, 100, 100, square );
	std::vector<DPlane> box;
	BoxPlanes( dvec3( 50, 50, -10 ), dvec3( 150, 150, 10 ), box );

	// (d1) square [0,100]^2 minus the box [50,150]^2: the L-shape, 10000 - 50^2.
	std::vector<DWinding> pieces;
	bool cut = SubtractPolytope( square, box.data(), (int)box.size(), 0.0, pieces );
	bool outside = true;
	for ( size_t i = 0; i < pieces.size(); i++ )
	{
		dvec3 c( 0, 0, 0 );
		for ( size_t k = 0; k < pieces[i].size(); k++ )
			c += pieces[i][k];
		c = c * ( 1.0 / pieces[i].size() );
		outside = outside && ( c.x < 50 || c.y < 50 );
	}
	Check( cut && pieces.size() >= 2 && Near( TotalArea( pieces ), 7500.0, 1e-9 ) && outside,
		   "square minus overlapping box: L-shape area 7500 in >= 2 convex pieces, none inside (got %d pieces, %.9f)",
		   (int)pieces.size(), TotalArea( pieces ) );

	// The 1/32 shrink only ever gives back free space.
	pieces.clear();
	SubtractPolytope( square, box.data(), (int)box.size(), WALK_SHRINK, pieces );
	double expect = 10000.0 - ( 50.0 - WALK_SHRINK ) * ( 50.0 - WALK_SHRINK );
	Check( Near( TotalArea( pieces ), expect, 1e-9 ), "with the 1/32 shrink: area 10000 - (50 - 1/32)^2 = %.9f (got %.9f)",
		   expect, TotalArea( pieces ) );

	// A box that only touches the square's edge leaves it whole.
	BoxPlanes( dvec3( 100, 0, -10 ), dvec3( 200, 100, 10 ), box );
	pieces.clear();
	cut = SubtractPolytope( square, box.data(), (int)box.size(), 0.0, pieces );
	Check( !cut && pieces.size() == 1 && Near( TotalArea( pieces ), 10000.0, 1e-9 ),
		   "a box touching only the square's edge leaves it whole (cut %d, %d pieces)", (int)cut, (int)pieces.size() );

	// (d2) Two walls 32.01u apart, grown by the crouch hull: the floor between
	// them keeps a 0.01u sliver (0.01 + 2/32 with the shrink). Placed near
	// 13000u, where a float ulp is ~0.001u, so this needs double precision.
	PlayerProfile prof;
	ConvexShape wallA, wallB;
	std::vector<DPlane> pa, pb;
	BoxPlanes( dvec3( 11900, 12900, 0 ), dvec3( 12200, 13000, 96 ), pa );
	BoxPlanes( dvec3( 11900, 13032.01, 0 ), dvec3( 12200, 13100, 96 ), pb );
	ConvexFromPlanes( pa.data(), 6, wallA );
	ConvexFromPlanes( pb.data(), 6, wallB );
	GrownPolytope ga, gb;
	bool grown = GrowConvex( wallA, prof.Crouch(), ga ) && GrowConvex( wallB, prof.Crouch(), gb );
	std::vector<const GrownPolytope *> walls;
	walls.push_back( &ga );
	walls.push_back( &gb );

	DWinding floor;
	SquareZ0( 12000, 12950, 12128, 13080, floor );
	for ( int s = 0; s < 2; s++ )
	{
		double shrink = s ? WALK_SHRINK : 0.0;
		SubtractAll( floor, walls, shrink, pieces );
		double ylo = 1e300, yhi = -1e300;
		for ( size_t i = 0; i < pieces.size(); i++ )
		{
			for ( size_t k = 0; k < pieces[i].size(); k++ )
			{
				ylo = MIN( ylo, pieces[i][k].y );
				yhi = MAX( yhi, pieces[i][k].y );
			}
		}
		double width = 0.01 + 2.0 * shrink;
		Check( grown && !pieces.empty() && Near( ylo, 13016.0 - shrink, 1e-6 ) && Near( yhi, 13016.01 + shrink, 1e-6 ) &&
			   Near( TotalArea( pieces ), 128.0 * width, 1e-6 ),
			   "32.01u corridor, shrink %g: sliver y %.6f..%.6f, %.6fu wide, area %.6f (expect %.6f wide, area %.6f)",
			   shrink, ylo, yhi, yhi - ylo, TotalArea( pieces ), width, 128.0 * width );
	}
}

//-----------------------------------------------------------------------------
// (e) Stage 3: edges between two nodes are decided exactly along their shared
// boundary, not at its ends and midpoint.
//-----------------------------------------------------------------------------
static WalkNode MakeNode( const DWinding &poly, const dvec3 &n, double d )
{
	WalkNode w;
	w.poly = poly;	// CCW seen from above
	w.plane.n = n;
	w.plane.d = d;
	w.mins = dvec3( 1e300, 1e300, 1e300 );
	w.maxs = dvec3( -1e300, -1e300, -1e300 );
	for ( size_t k = 0; k < poly.size(); k++ )
	{
		w.mins = DMin( w.mins, poly[k] );
		w.maxs = DMax( w.maxs, poly[k] );
	}
	w.area = WalkPolyArea( poly );
	w.category = CAT_WORLD;
	w.convex = -1;
	w.pose = 0;
	w.standArea = 0;
	return w;
}

// The edges between nodes 0 and 1 of a two-node graph over the given
// crouch obstacles (category world), counted per kind and direction.
static void EdgesBetween( const WalkNode &A, const WalkNode &B, const std::vector<GrownPolytope> &obstacles, int counts[2][EDGE_KIND_COUNT] )
{
	CollisionWorld world;
	for ( size_t i = 0; i < obstacles.size(); i++ )
	{
		world.convexes.push_back( SourceConvex() );
		world.convexes.back().category = CAT_WORLD;
		world.convexes.back().entityIndex = -1;
		world.crouch.push_back( obstacles[i] );
		world.stand.push_back( obstacles[i] );
	}
	PlayerProfile prof;
	WalkGraph graph;
	BuildWalkPolygons( world, prof, graph );	// builds the obstacle sets
	graph.nodes.clear();
	graph.nodes.push_back( A );
	graph.nodes.push_back( B );
	BuildWalkEdges( world, prof, graph );
	memset( counts, 0, sizeof( int ) * 2 * EDGE_KIND_COUNT );
	for ( size_t e = 0; e < graph.edges.size(); e++ )
		counts[graph.edges[e].a == 0 ? 0 : 1][graph.edges[e].kind]++;
}

static void TestEdges()
{
	Msg( "(e) walk graph edges along a shared boundary\n" );
	int c[2][EDGE_KIND_COUNT];

	// (e1) Flat A (z = 0) meets slope B (z = 60 - 0.4x) along y = 100, x 0..400:
	// dz = 60 - 0.4x is within the 18u step only for x in [105, 195], strictly
	// between the samples x = 0, 200, 400 (dz 60, -20, -100).
	DWinding a, b;
	SquareZ0( 0, 0, 400, 100, a );
	b.resize( 4 );
	b[0] = dvec3( 0, 100, 60 );
	b[1] = dvec3( 400, 100, -100 );
	b[2] = dvec3( 400, 200, -100 );
	b[3] = dvec3( 0, 200, 60 );
	dvec3 slopeN( 0.4, 0, 1 );
	double len = DLength( slopeN );
	WalkNode A = MakeNode( a, dvec3( 0, 0, 1 ), 0.0 );
	WalkNode B = MakeNode( b, slopeN * ( 1.0 / len ), 60.0 / len );
	EdgesBetween( A, B, std::vector<GrownPolytope>(), c );
	Check( c[0][EDGE_WALK] + c[1][EDGE_WALK] == 1, "flat meets slope, step band only between samples: one walk edge (got %d walk, %d jump, %d drop)",
		   c[0][EDGE_WALK] + c[1][EDGE_WALK], c[0][EDGE_JUMP] + c[1][EDGE_JUMP], c[0][EDGE_DROP] + c[1][EDGE_DROP] );

	// (e2) Flat A (z = 0) under a ledge B (z = 100) along y = 100, x 0..400,
	// with obstacle slabs at z 40..60 over x [-50, 250] and [300, 450]: every
	// sample is blocked, the drop through the gap x (250, 300) is free.
	DWinding b2;
	b2.resize( 4 );
	b2[0] = dvec3( 0, 100, 100 );
	b2[1] = dvec3( 400, 100, 100 );
	b2[2] = dvec3( 400, 200, 100 );
	b2[3] = dvec3( 0, 200, 100 );
	WalkNode B2 = MakeNode( b2, dvec3( 0, 0, 1 ), 100.0 );
	std::vector<DPlane> planes;
	std::vector<GrownPolytope> slabs( 2 );
	BoxPlanes( dvec3( -50, 50, 40 ), dvec3( 250, 150, 60 ), planes );
	PolytopeFromPlanes( planes, slabs[0] );
	BoxPlanes( dvec3( 300, 50, 40 ), dvec3( 450, 150, 60 ), planes );
	PolytopeFromPlanes( planes, slabs[1] );
	EdgesBetween( A, B2, slabs, c );
	Check( c[1][EDGE_DROP] == 1 && c[0][EDGE_DROP] + c[0][EDGE_WALK] + c[1][EDGE_WALK] + c[0][EDGE_JUMP] + c[1][EDGE_JUMP] == 0,
		   "ledge 100u up, samples blocked, gap between slabs: one drop edge ledge -> floor and nothing else (got drop %d/%d, walk %d, jump %d)",
		   c[1][EDGE_DROP], c[0][EDGE_DROP], c[0][EDGE_WALK] + c[1][EDGE_WALK], c[0][EDGE_JUMP] + c[1][EDGE_JUMP] );

	// (e3) One slab over the whole boundary: no edge at all.
	BoxPlanes( dvec3( -50, 50, 40 ), dvec3( 450, 150, 60 ), planes );
	slabs.resize( 1 );
	PolytopeFromPlanes( planes, slabs[0] );
	EdgesBetween( A, B2, slabs, c );
	int total = 0;
	for ( int k = 0; k < EDGE_KIND_COUNT; k++ )
		total += c[0][k] + c[1][k];
	Check( total == 0, "ledge 100u up behind one slab over the whole boundary: no edge (got %d)", total );
}

//-----------------------------------------------------------------------------
// (f) Stage 3 arcs: the solver against hand-derived parabolas, then gaps
// between two synthetic platforms (HL2 profile: vz 160, g 600, crouch lift
// 36, the default air speed in force: intended_air_speed 400 x 1.15 = 460 u/s).
//-----------------------------------------------------------------------------
// A world of axis-aligned boxes, category world, grown for both postures.
static void BoxWorld( const std::vector< std::pair<dvec3, dvec3> > &boxes, const PlayerProfile &prof, CollisionWorld &world )
{
	world = CollisionWorld();
	for ( size_t i = 0; i < boxes.size(); i++ )
	{
		std::vector<DPlane> planes;
		BoxPlanes( boxes[i].first, boxes[i].second, planes );
		world.convexes.push_back( SourceConvex() );
		SourceConvex &sc = world.convexes.back();
		sc.category = CAT_WORLD;
		sc.entityIndex = -1;
		sc.sourceIndex = (int)i;
		sc.label[0] = sc.targetname[0] = 0;
		ConvexFromPlanes( planes.data(), (int)planes.size(), sc.shape );
		world.stand.push_back( GrownPolytope() );
		world.crouch.push_back( GrownPolytope() );
		GrowConvex( sc.shape, prof.Stand(), world.stand.back() );
		GrowConvex( sc.shape, prof.Crouch(), world.crouch.back() );
	}
}

// The crouch-grown top of box i as a node (what Stage 2 would make of it alone).
static WalkNode TopNode( const CollisionWorld &world, int i )
{
	const GrownPolytope &g = world.crouch[i];
	for ( size_t f = 0; f < g.faces.size(); f++ )
	{
		if ( g.planes[f].n.z < 0.99 )
			continue;
		DWinding w;
		for ( size_t k = 0; k < g.faces[f].size(); k++ )
			w.push_back( g.verts[g.faces[f][k]] );
		WalkNode n = MakeNode( w, g.planes[f].n, g.planes[f].d );
		n.convex = i;
		return n;
	}
	return WalkNode();
}

struct ArcCounts
{
	int arcs, free;
	bool gpu;		// the GPU path came up (CArcTracer::HasGpu)
	int gpuDiff;	// arcs the GPU decides differently from the CPU; -1: the GPU trace did not run or failed
};

static ArcCounts TraceGap( const std::vector< std::pair<dvec3, dvec3> > &boxes, const PlayerProfile &prof )
{
	CollisionWorld world;
	BoxWorld( boxes, prof, world );
	WalkNode A = TopNode( world, 0 ), B = TopNode( world, 1 );
	std::vector<ArcD> arcs;
	for ( int c = 0; c < ARC_COMBOS; c++ )
		PairArcs( A, B, prof, c, arcs );
	ArcCounts r = { (int)arcs.size(), 0, false, -1 };
	CArcTracer tracer;
	tracer.Init( world, prof, true );
	r.gpu = tracer.HasGpu();
	std::vector<unsigned char> cpu, gpu;
	tracer.TraceCpu( arcs, cpu );
	for ( size_t i = 0; i < cpu.size(); i++ )
		r.free += !cpu[i];
	if ( r.gpu && tracer.TraceGpu( arcs, gpu ) )
	{
		r.gpuDiff = 0;
		for ( size_t i = 0; i < gpu.size(); i++ )
			r.gpuDiff += gpu[i] != cpu[i];
	}
	tracer.Shutdown();
	return r;
}

// The GPU half of a gap check. It exists only when a GPU came up; then a trace
// that did not run (gpuDiff stays -1) is a failure, not a skipped check.
static void CheckGpuAgrees( const ArcCounts &c, const char *pszName )
{
	if ( !c.gpu )
	{
		s_nGpuSkipped++;
		return;
	}
	s_nGpuChecks++;
	if ( c.gpuDiff < 0 )
		Check( false, "%s: GPU agrees with the CPU on every arc (the GPU trace failed)", pszName );
	else
		Check( c.gpuDiff == 0, "%s: GPU agrees with the CPU on every arc (%d differ)", pszName, c.gpuDiff );
}

static void TestArcs()
{
	Msg( "(f) ballistic arcs\n" );
	PlayerProfile prof;
	const double vmax = prof.airSpeed * prof.reachMargin;

	// (f1) the solver: a flat jump over 64u lands at T = 2 vz / g = 0.5333 s, vx = 120;
	// a 100u walk-off drop over 100u takes sqrt(2 * 100 / 600) = 0.57735 s; a duck-jump
	// (feet lifted 36) back to the launch floor takes (160 + sqrt(160^2 + 2 * 600 * 36)) / 600.
	ArcD a;
	bool ok = SolveArcToPoint( dvec3( 0, 0, 0 ), 160.0, false, 600.0, dvec3( 64, 0, 0 ), vmax, BW_MESH_CROUCH, a );
	Check( ok && Near( a.tEnd, 160.0 / 300.0, 1e-12 ) && Near( a.vx, 120.0, 1e-9 ) && Near( a.vy, 0.0, 1e-12 ),
		   "flat jump over 64u: T 0.533333, vx 120 (got %s, T %.6f, vx %.6f)", ok ? "ok" : "none", a.tEnd, a.vx );
	ok = SolveArcToPoint( dvec3( 0, 0, 100 ), 0.0, false, 600.0, dvec3( 100, 0, 0 ), vmax, BW_MESH_CROUCH, a );
	Check( ok && Near( a.tEnd, sqrt( 1.0 / 3.0 ), 1e-12 ) && Near( a.vx, 100.0 / sqrt( 1.0 / 3.0 ), 1e-9 ),
		   "walk-off 100u down over 100u: T 0.577350 (got %s, T %.6f)", ok ? "ok" : "none", a.tEnd );
	double tDuck = ( 160.0 + sqrt( 160.0 * 160.0 + 2.0 * 600.0 * 36.0 ) ) / 600.0;
	ok = SolveArcToPoint( dvec3( 0, 0, 36 ), 160.0, false, 600.0, dvec3( 300, 0, 0 ), vmax, BW_MESH_CROUCH, a );
	Check( ok && Near( a.tEnd, tDuck, 1e-12 ) && Near( prof.arcAirtime, tDuck, 1e-12 ),
		   "duck-jump back to the launch floor: T %.6f, the profile's arc airtime (got T %.6f, airtime %.6f)", tDuck,
		   ok ? a.tEnd : -1.0, prof.arcAirtime );
	ok = SolveArcToPoint( dvec3( 0, 0, 0 ), 160.0, false, 600.0, dvec3( 64, 0, 22 ), vmax, BW_MESH_CROUCH, a );
	Check( !ok, "a landing 22u up is above the 21.33u apex of a plain jump: no arc" );
	ok = SolveArcToPoint( dvec3( 0, 0, 0 ), 160.0, false, 600.0, dvec3( 400, 0, 0 ), vmax, BW_MESH_CROUCH, a );
	Check( !ok, "a flat jump over 400u needs 750 u/s > %.0f: no arc", vmax );
	// every chord within the sagitta bound: sample the parabola against its chords
	ok = SolveArcToPoint( dvec3( 0, 0, 36 ), 160.0, false, 600.0, dvec3( 300, 0, 0 ), vmax, BW_MESH_CROUCH, a );
	double worst = 0;
	int segs = ok ? a.nSeg[0] + a.nSeg[1] : 0;
	for ( int s = 0; s < segs; s++ )
	{
		double t0 = a.tEnd * s / segs, t1 = a.tEnd * ( s + 1 ) / segs;
		dvec3 p = ArcPoint( a, 600.0, t0 ), q = ArcPoint( a, 600.0, t1 );
		for ( int k = 1; k < 64; k++ )
		{
			double u = k / 64.0;
			dvec3 m = ArcPoint( a, 600.0, t0 + u * ( t1 - t0 ) );
			worst = MAX( worst, fabs( m.z - ( p.z + u * ( q.z - p.z ) ) ) );
		}
	}
	Check( ok && segs >= 2 && worst <= ARC_SAGITTA + 1e-9, "duck-jump chords: %d chords, worst sagitta %.4f <= %g", segs,
		   worst, ARC_SAGITTA );

	// Two platforms with tops at z = 0, 512u deep in y; the gap is between the brushes.
	std::vector< std::pair<dvec3, dvec3> > boxes( 2 );
	boxes[0] = std::make_pair( dvec3( -512, -256, -64 ), dvec3( 0, 256, 0 ) );

	// (f2) the 96u gap (f04): free arcs exist
	boxes[1] = std::make_pair( dvec3( 96, -256, -64 ), dvec3( 608, 256, 0 ) );
	ArcCounts c = TraceGap( boxes, prof );
	Check( c.arcs > 0 && c.free > 0, "96u gap: free arcs (%d arcs, %d free)", c.arcs, c.free );
	CheckGpuAgrees( c, "96u gap" );

	// (f3) a gap just inside R (brush gap R - 8) is crossed; just beyond (R + 8)
	// every arc is rejected for speed. R = %.1f for hl2 (so 400u is crossable).
	double R = prof.arcReach;
	boxes[1] = std::make_pair( dvec3( R - 8, -256, -64 ), dvec3( R + 504, 256, 0 ) );
	c = TraceGap( boxes, prof );
	Check( c.arcs > 0 && c.free > 0, "gap R - 8 = %.1fu: free arcs (%d arcs, %d free)", R - 8, c.arcs, c.free );
	boxes[1] = std::make_pair( dvec3( R + 8, -256, -64 ), dvec3( R + 520, 256, 0 ) );
	c = TraceGap( boxes, prof );
	Check( c.arcs == 0, "gap R + 8 = %.1fu: every arc rejected for speed (%d arcs)", R + 8, c.arcs );

	// (f4) the 96u gap under a slab over the gap (brush x 32..64): bottom at z 30
	// (grown down to -6) blocks every arc; at z 120 (grown to 84, above the 57.3u
	// duck-jump apex) arcs pass.
	boxes[1] = std::make_pair( dvec3( 96, -256, -64 ), dvec3( 608, 256, 0 ) );
	boxes.push_back( std::make_pair( dvec3( 32, -256, 30 ), dvec3( 64, 256, 200 ) ) );
	c = TraceGap( boxes, prof );
	Check( c.arcs > 0 && c.free == 0, "96u gap, slab at z 30 over it: every arc blocked (%d arcs, %d free)", c.arcs, c.free );
	CheckGpuAgrees( c, "low slab" );
	boxes[2] = std::make_pair( dvec3( 32, -256, 120 ), dvec3( 64, 256, 200 ) );
	c = TraceGap( boxes, prof );
	Check( c.free > 0, "96u gap, slab at z 120: free arcs (%d arcs, %d free)", c.arcs, c.free );
	CheckGpuAgrees( c, "high slab" );
	if ( s_nGpuSkipped )
		Msg( "  (%d GPU checks skipped: no CUDA device / OptiX)\n", s_nGpuSkipped );
}

//-----------------------------------------------------------------------------
// (g) #13 phase B special movement: push velocity, push launch, train poses,
// ladder mount distance, water jump-out (HL2 profile).
//-----------------------------------------------------------------------------
static bool NearV( const dvec3 &a, const dvec3 &b, double tol )
{
	return fabs( a.x - b.x ) <= tol && fabs( a.y - b.y ) <= tol && fabs( a.z - b.z ) <= tol;
}

static void TestSpecial()
{
	Msg( "(g) special movement\n" );
	PlayerProfile prof;

	// (g1) trigger_push: pushdir angles through AngleVectors; speed 0 is 100
	dvec3 v = PushVelocity( "-90 0 0", 600 );
	Check( NearV( v, dvec3( 0, 0, 600 ), 1e-9 ), "pushdir -90 0 0 at 600: velocity (0 0 600) (got %.6f %.6f %.6f)", v.x, v.y, v.z );
	v = PushVelocity( "0 90 0", 0 );
	Check( NearV( v, dvec3( 0, 100, 0 ), 1e-9 ), "pushdir 0 90 0, speed 0: the default 100 along +y (got %.6f %.6f %.6f)", v.x,
		   v.y, v.z );

	// (g2) a plain launch (a push-once's impulse): leaving z 224 with vz 600, landing
	// 64u lower and 40u away takes T = (600 + sqrt(600^2 + 2 * 600 * 64)) / 600
	ArcD a;
	double T = ( 600.0 + sqrt( 600.0 * 600.0 + 2.0 * 600.0 * 64.0 ) ) / 600.0;
	bool ok = SolveArcBase( dvec3( 0, 0, 224 ), 600.0, 0.0, 0.0, 600.0, dvec3( 40, 0, 160 ), 736.0, BW_MESH_CROUCH, a );
	Check( ok && Near( a.tEnd, T, 1e-12 ) && Near( a.vx, 40.0 / T, 1e-9 ) && Near( a.vz, 600.0, 1e-12 ),
		   "push launch vz 600 from z 224 to 40u away at z 160: T %.6f, vx %.6f (got %s, T %.6f, vx %.6f)", T, 40.0 / T,
		   ok ? "ok" : "none", a.tEnd, a.vx );
	// a horizontal push of 300 u/s with no own speed: a 100u walk-off lands 300 T away, not 301 T
	double Tf = sqrt( 200.0 / 600.0 );
	ok = SolveArcBase( dvec3( 0, 0, 100 ), 0.0, 300.0, 0.0, 600.0, dvec3( 300.0 * Tf, 0, 0 ), 1e-9, BW_MESH_CROUCH, a );
	bool ok2 = SolveArcBase( dvec3( 0, 0, 100 ), 0.0, 300.0, 0.0, 600.0, dvec3( 301.0 * Tf, 0, 0 ), 1e-9, BW_MESH_CROUCH, a );
	Check( ok && !ok2, "300 u/s push, no own speed: a 100u drop lands at 300 T (%s), not 301 T (%s)", ok ? "yes" : "no",
		   ok2 ? "yes" : "no" );

	// (g2b) a continuous push of 900 straight up at gravity 600 (f14): inside, gravity
	// is -300, so from rest the player leaves the column top (z 224) after
	// sqrt(2 * 224 / 300) s at 300 times that, then lands 64u lower and 40u away
	double tUp = sqrt( 2.0 * 224.0 / 300.0 ), vUp = 300.0 * tUp;
	double tAll = tUp + ( vUp + sqrt( vUp * vUp + 2.0 * 600.0 * 64.0 ) ) / 600.0;
	ok = SolvePushArc( dvec3( 0, 0, 0 ), 0.0, -300.0, 224.0, 0.0, 0.0, 600.0, dvec3( 40, 0, 160 ), 736.0, BW_MESH_CROUCH, a );
	Check( ok && Near( a.tKick, tUp, 1e-9 ) && Near( a.vzKick, vUp, 1e-9 ) && Near( a.tEnd, tAll, 1e-9 ) &&
			   Near( ArcPoint( a, 600.0, tUp ).z, 224.0, 1e-9 ) && Near( ArcPoint( a, 600.0, tAll ).z, 160.0, 1e-9 ),
		   "lifting push 900 at gravity 600, from rest: exits z 224 at %.4f s, %.3f u/s, lands z 160 at %.4f s (got %s, "
		   "%.4f s, %.3f u/s, %.4f s)", tUp, vUp, tAll, ok ? "ok" : "none", a.tKick, a.vzKick, a.tEnd );
	// its chords: every point of the flight within ARC_SAGITTA / 2 of the raised chords
	double raise = ok ? ArcTraceRaise( a, 600.0 ) : 0.0, worst = 0.0;
	for ( int piece = 0; ok && piece < 2; piece++ )
	{
		int n = a.nSeg[piece];
		double ts = piece ? a.tKick : 0.0, te = piece ? a.tEnd : a.tKick;
		for ( int k = 0; k < n; k++ )
		{
			double t0 = ts + ( te - ts ) * k / n, t1 = ts + ( te - ts ) * ( k + 1 ) / n;
			dvec3 p = ArcPoint( a, 600.0, t0 ), q = ArcPoint( a, 600.0, t1 );
			for ( int j = 1; j < 64; j++ )
			{
				double u = j / 64.0;
				double z = ArcPoint( a, 600.0, t0 + u * ( t1 - t0 ) ).z;
				worst = MAX( worst, fabs( z - ( p.z + u * ( q.z - p.z ) + raise ) ) );
			}
		}
	}
	Check( ok && worst <= 0.5 * ARC_SAGITTA + 1e-9, "lifting push flight: worst distance to the raised chords %.4f <= %g "
		   "(raise %.4f)", worst, 0.5 * ARC_SAGITTA, raise );
	// the f14 negative control: a push of 300 (gravity 300 inside) never lifts a
	// duck-jump (feet at 36, vz 160) to the 160u ledge: not over the top, not from
	// the apex 78.7, not inside
	double apexW = 36.0 + 160.0 * 160.0 / 600.0;
	bool w0 = SolvePushArc( dvec3( 0, 0, 36 ), 160.0, 300.0, 224.0, 0.0, 0.0, 600.0, dvec3( 40, 0, 160 ), 736.0, BW_MESH_CROUCH, a );
	bool w1 = SolvePushArc( dvec3( 0, 0, 36 ), 160.0, 300.0, apexW, 0.0, 0.0, 600.0, dvec3( 40, 0, 160 ), 736.0, BW_MESH_CROUCH, a );
	bool w2 = SolvePushArc( dvec3( 0, 0, 36 ), 160.0, 300.0, -1e300, 0.0, 0.0, 600.0, dvec3( 40, 0, 160 ), 736.0, BW_MESH_CROUCH, a );
	Check( !w0 && !w1 && !w2, "weak push 300: no flight from a duck-jump to z 160 (top exit %s, apex exit %s, inside %s)",
		   w0 ? "yes" : "no", w1 ? "yes" : "no", w2 ? "yes" : "no" );

	// (g3) train poses: a tracktrain's origin goes to path + (0, 0, height); a
	// func_train's model centre goes to the corner
	v = TrackTrainTranslation( dvec3( 256, 256, 6 ), dvec3( 824, 256, 154 ), 10.0 );
	Check( NearV( v, dvec3( 568, 0, 158 ), 1e-9 ), "tracktrain at (824 256 154), height 10, from (256 256 6): moves (568 0 158) "
		   "(got %.3f %.3f %.3f)", v.x, v.y, v.z );
	v = FuncTrainTranslation( dvec3( 100, 0, 0 ), dvec3( 0, 0, 8 ), dvec3( 500, 0, 64 ) );
	Check( NearV( v, dvec3( 400, 0, 56 ), 1e-9 ), "func_train centre (0 0 8) to corner (500 0 64) from (100 0 0): moves (400 0 56) "
		   "(got %.3f %.3f %.3f)", v.x, v.y, v.z );

	// (g4) ladder mount: segment to polygon distance
	DWinding sq;
	SquareZ0( 0, 0, 100, 100, sq );
	double d = SegmentPolygonDistance( dvec3( 164, 50, 0 ), dvec3( 164, 50, 100 ), sq );
	Check( Near( d, 64.0, 1e-9 ), "vertical segment 64u beside a square: distance 64 (got %.6f)", d );
	d = SegmentPolygonDistance( dvec3( 50, 50, -10 ), dvec3( 50, 50, 10 ), sq );
	Check( Near( d, 0.0, 1e-12 ), "segment through the square: distance 0 (got %.6f)", d );
	d = SegmentPolygonDistance( dvec3( 50, 50, 30 ), dvec3( 60, 50, 40 ), sq );
	Check( Near( d, 30.0, 1e-9 ), "segment 30u above the square: distance 30 (got %.6f)", d );

	// (g5) water jump-out: a pool (water to z 0) between a ledge 57u above its surface
	// (within the 57.33u duck-jump rise) and one 58u above it: a jump edge from a
	// water surface node to the first ledge only
	std::vector< std::pair<dvec3, dvec3> > boxes( 3 );
	boxes[0] = std::make_pair( dvec3( 0, 0, -128 ), dvec3( 128, 128, 0 ) );		// water
	boxes[1] = std::make_pair( dvec3( 128, 0, -128 ), dvec3( 256, 128, 57 ) );		// ledge A
	boxes[2] = std::make_pair( dvec3( -128, 0, -128 ), dvec3( 0, 128, 58 ) );		// ledge B
	CollisionWorld world;
	BoxWorld( boxes, prof, world );
	world.convexes[0].category = CAT_WATER;
	WalkGraph graph;
	BuildWalkPolygons( world, prof, graph );
	BuildWalkEdges( world, prof, graph );
	int waterNodes = 0, toA = 0, toB = 0;
	for ( size_t i = 0; i < graph.nodes.size(); i++ )
		waterNodes += graph.nodes[i].category == CAT_WATER;
	for ( size_t e = 0; e < graph.edges.size(); e++ )
	{
		const WalkEdge &we = graph.edges[e];
		if ( graph.nodes[we.a].category != CAT_WATER || we.kind != EDGE_JUMP )
			continue;
		toA += graph.nodes[we.b].convex == 1;
		toB += graph.nodes[we.b].convex == 2;
	}
	Check( waterNodes > 0 && toA > 0 && toB == 0, "water jump-out: surface nodes %d, jump edges to the 57u ledge %d (want > 0), "
		   "to the 58u ledge %d (want 0)", waterNodes, toA, toB );
}

//-----------------------------------------------------------------------------
// (h) Visibility (#14): the feet column, polyhedron subtraction, the ray and
//     mirror helpers. Answers by hand.
//-----------------------------------------------------------------------------
static void VisBoxPlanes( const dvec3 &mins, const dvec3 &maxs, std::vector<DPlane> &out )
{
	out.clear();
	for ( int a = 0; a < 3; a++ )
	{
		DPlane p;
		AxialPlane( p, a, 1.0, maxs[a] );
		out.push_back( p );
		AxialPlane( p, a, -1.0, -mins[a] );
		out.push_back( p );
	}
}

// Seam fillers (#33, #40): boxes that meet the ways brushes do, as BuildOccluders sees them
// (each shrunk by OCC_SHRINK, then the fillers, used as they are).
//   A 0..10^3 and B on its +y side (y 10..20): a wall of two brushes, seam plane y = 10
//   C y 21..31 beside B: a real 1u slot (y 20..21), which no filler may close
//   D y -10..0, z 0..4 on A's -y side: a partial contact, A's face is exposed above z 4
//   F a floor (x -20..20, y 40..60, z -10..0) under W1 (x -20..0) and W2 (x 0..20), both y 48..52,
//     z 0..10: a T of three brushes, whose pairwise fillers alone leave a tunnel along y at x 0, z 0
//   Q1..Q4 x 100..110, y 0..10, z 0..10 cut at x 105 and z 5: four brushes meeting along a line
struct SeamScene
{
	std::vector<ConvexShape> shapes;
	std::vector< std::vector<DPlane> > occ;		// shrunk boxes, then the fillers
	std::vector< std::vector<DPlane> > fill;
	std::vector<int> pairs;		// the two boxes each filler joins
	int contacts, extended;
};

static void BuildSeamScene( SeamScene &s, bool withFill )
{
	static const double boxes[][6] = {
		{ 0, 0, 0, 10, 10, 10 },			// A
		{ 0, 10, 0, 10, 20, 10 },			// B
		{ 0, 21, 0, 10, 31, 10 },			// C
		{ 0, -10, 0, 10, 0, 4 },			// D
		{ -20, 40, -10, 20, 60, 0 },		// F
		{ -20, 48, 0, 0, 52, 10 },			// W1
		{ 0, 48, 0, 20, 52, 10 },			// W2
		{ 100, 0, 0, 105, 10, 5 },			// Q1
		{ 105, 0, 0, 110, 10, 5 },			// Q2
		{ 100, 0, 5, 105, 10, 10 },			// Q3
		{ 105, 0, 5, 110, 10, 10 },			// Q4
	};
	s.shapes.clear();
	s.occ.clear();
	s.fill.clear();
	s.pairs.clear();
	std::vector<DPlane> p;
	for ( size_t i = 0; i < ARRAYSIZE( boxes ); i++ )
	{
		VisBoxPlanes( dvec3( boxes[i][0], boxes[i][1], boxes[i][2] ), dvec3( boxes[i][3], boxes[i][4], boxes[i][5] ), p );
		ConvexShape cs;
		if ( !ConvexFromPlanes( p.data(), (int)p.size(), cs ) )
			continue;
		s.shapes.push_back( cs );
		for ( size_t k = 0; k < p.size(); k++ )
			p[k].d -= OCC_SHRINK;
		s.occ.push_back( p );
	}
	s.contacts = BwVis_SeamFillers( s.shapes, s.fill, &s.extended, &s.pairs );
	if ( withFill )
		s.occ.insert( s.occ.end(), s.fill.begin(), s.fill.end() );
}

// Segments with known answers in the scene.
struct SeamCase
{
	const char *what;
	dvec3 a, b;
	int want;		// 1 blocked, 0 clear
};
static const double SEAM_LIFT = 1.0 / 256.0;	// FACE_LIFT: the closest the passes get to a surface
static const SeamCase s_SeamCases[] = {
	{ "in the seam plane between A and B (y 10)",            dvec3( -5, 10, 5 ),            dvec3( 15, 10, 5 ),            1 },
	{ "in that plane, 1/64u off it",                           dvec3( -5, 10 + 1.0 / 64, 5 ), dvec3( 15, 10 + 1.0 / 64, 5 ), 1 },
	{ "grazing A's exposed top 1/256u above it",               dvec3( -5, 5, 10 + SEAM_LIFT ), dvec3( 15, 5, 10 + SEAM_LIFT ), 0 },
	{ "grazing the top 1/256u above, along the seam line",     dvec3( -5, 10, 10 + SEAM_LIFT ), dvec3( 15, 10, 10 + SEAM_LIFT ), 0 },
	{ "through the real 1u slot between B and C",              dvec3( -5, 20.5, 5 ),          dvec3( 15, 20.5, 5 ),          0 },
	{ "along B's face in the slot, 1/256u off it",             dvec3( -5, 20 + SEAM_LIFT, 5 ), dvec3( 15, 20 + SEAM_LIFT, 5 ), 0 },
	{ "in the A-D contact (y 0, z 2)",                         dvec3( -5, 0, 2 ),             dvec3( 15, 0, 2 ),             1 },
	{ "on A's face above D (y 0, z 7), exposed",               dvec3( -5, 0, 7 ),             dvec3( 15, 0, 7 ),             0 },
	{ "1/256u off A's face just above D's top (z 4 + 1/256)",  dvec3( -5, -SEAM_LIFT, 4 + SEAM_LIFT ), dvec3( 15, -SEAM_LIFT, 4 + SEAM_LIFT ), 0 },
	{ "in the W1-W2 seam plane (x 0)",                         dvec3( 0, 44, 5 ),             dvec3( 0, 56, 5 ),             1 },
	{ "along the T's edge under the W1-W2 seam (x 0, z 0)",    dvec3( 0, 44, 0 ),             dvec3( 0, 56, 0 ),             1 },
	{ "grazing the floor 1/256u above, under W1",              dvec3( -10, 44, SEAM_LIFT ),   dvec3( -10, 56, SEAM_LIFT ),   1 },
	{ "grazing the floor 1/256u above, beside the walls",      dvec3( -10, 41, SEAM_LIFT ),   dvec3( -10, 47, SEAM_LIFT ),   0 },
	{ "along the line where Q1..Q4 meet (x 105, z 5)",         dvec3( 105, -5, 5 ),           dvec3( 105, 15, 5 ),           1 },
};

static bool SeamBlocked( const std::vector< std::vector<DPlane> > &occ, const dvec3 &a, const dvec3 &b )
{
	for ( size_t o = 0; o < occ.size(); o++ )
	{
		if ( SegmentCrossesConvex( a, b, occ[o].data(), (int)occ[o].size() ) )
			return true;
	}
	return false;
}

// #115: a sloped side can leave the thick filler's column no region while the thinner one
// still has one. A x -12 * OCC_SHRINK..10 under B, whose +x side leans in (x + 3z <= 0): at the
// thick column's height (5 * OCC_SHRINK) B's line sits at x -15 * OCC_SHRINK, past A's edge, at
// the thin one's (3 * OCC_SHRINK) at x -9 * OCC_SHRINK. One filler must come of it, and grown by
// OCC_SHRINK it must still lie in A or B (the filler rule).
static void TestSeamSloped()
{
	std::vector<ConvexShape> shapes( 2 );
	std::vector<DPlane> pa, pb;
	VisBoxPlanes( dvec3( -12 * OCC_SHRINK, 0, -4 ), dvec3( 10, 10, 0 ), pa );
	VisBoxPlanes( dvec3( -10, 0, 0 ), dvec3( 10, 10, 2 ), pb );
	pb[0].n = dvec3( 1, 0, 3 ) * ( 1.0 / sqrt( 10.0 ) );	// VisBoxPlanes' first plane is +x
	pb[0].d = 0;
	bool built = ConvexFromPlanes( pa.data(), (int)pa.size(), shapes[0] ) && ConvexFromPlanes( pb.data(), (int)pb.size(), shapes[1] );
	std::vector< std::vector<DPlane> > fill;
	std::vector<int> pairs;
	int extended = 0;
	int contacts = built ? BwVis_SeamFillers( shapes, fill, &extended, &pairs ) : 0;
	int outside = 0;
	for ( size_t f = 0; f < fill.size(); f++ )
	{
		std::vector<DPlane> grown( fill[f] );
		for ( size_t k = 0; k < grown.size(); k++ )
			grown[k].d += OCC_SHRINK - 1e-5;
		ConvexShape g;
		if ( !ConvexFromPlanes( grown.data(), (int)grown.size(), g ) )
		{
			outside++;
			continue;
		}
		for ( size_t v = 0; v < g.verts.size(); v++ )
		{
			bool inA = true, inB = true;
			for ( size_t k = 0; k < pa.size(); k++ )
				inA = inA && DDot( pa[k].n, g.verts[v] ) <= pa[k].d + 1e-9;
			for ( size_t k = 0; k < pb.size(); k++ )
				inB = inB && DDot( pb[k].n, g.verts[v] ) <= pb[k].d + 1e-9;
			outside += !inA && !inB;
		}
	}
	Check( built && contacts == 1 && fill.size() == 1 && outside == 0,
		   "seam fillers: a sloped side (x + 3z <= 0) over a sliver of A: %d contact(s), %d filler(s) (want 1), %d grown corner(s) "
		   "outside A and B", contacts, (int)fill.size(), outside );
}

static void TestSeamFillers()
{
	SeamScene bare, s;
	BuildSeamScene( bare, false );
	BuildSeamScene( s, true );
	Check( !s.fill.empty() && s.extended >= 1,
		   "seam fillers: %d contacts, %d fillers, %d reaching past an edge", s.contacts, (int)s.fill.size(), s.extended );
	// without fillers the scene leaks (so the checks below measure something)
	Check( !SeamBlocked( bare.occ, s_SeamCases[0].a, s_SeamCases[0].b ) && !SeamBlocked( bare.occ, s_SeamCases[10].a, s_SeamCases[10].b ),
		   "seam fillers: without them a segment in the A-B seam plane and one along the T's edge pass the shrunk boxes" );
	for ( size_t i = 0; i < ARRAYSIZE( s_SeamCases ); i++ )
	{
		const SeamCase &c = s_SeamCases[i];
		bool blocked = SeamBlocked( s.occ, c.a, c.b );
		Check( blocked == ( c.want != 0 ), "seam fillers: segment %s is %s (want %s)", c.what, blocked ? "blocked" : "clear",
			   c.want ? "blocked" : "clear" );
	}
	// the GPU fan shrinks every occluder FAN_GPU_SHRINK more, fillers too: the seam stays closed
	{
		std::vector< std::vector<DPlane> > fan( s.occ );
		for ( size_t o = 0; o < fan.size(); o++ )
			for ( size_t k = 0; k < fan[o].size(); k++ )
				fan[o][k].d -= FAN_GPU_SHRINK;
		bool seam = SeamBlocked( fan, s_SeamCases[0].a, s_SeamCases[0].b );
		bool edge = SeamBlocked( fan, s_SeamCases[10].a, s_SeamCases[10].b );
		bool cross = SeamBlocked( fan, s_SeamCases[13].a, s_SeamCases[13].b );
		Check( seam && edge && cross, "seam fillers: after the GPU fan's further shrink the A-B seam (%s), the T's edge (%s) and the "
			   "four-brush line (%s) stay closed", seam ? "closed" : "open", edge ? "closed" : "open", cross ? "closed" : "open" );
	}
	// the rule: a filler grown by OCC_SHRINK (less rounding) still lies inside the boxes. Points
	// spread through each grown filler, each must be in some box.
	{
		int outside = 0, tested = 0;
		unsigned int rng = 12345u;
		for ( size_t f = 0; f < s.fill.size(); f++ )
		{
			std::vector<DPlane> grown( s.fill[f] );
			for ( size_t k = 0; k < grown.size(); k++ )
				grown[k].d += OCC_SHRINK - 1e-5;
			ConvexShape g;
			if ( !ConvexFromPlanes( grown.data(), (int)grown.size(), g ) )
			{
				outside++;
				continue;
			}
			for ( int k = 0; k < 400; k++ )
			{
				// a random convex combination of the grown filler's vertices, and the vertices themselves
				dvec3 p( 0, 0, 0 );
				if ( k < (int)g.verts.size() )
					p = g.verts[k];
				else
				{
					double sum = 0;
					for ( size_t v = 0; v < g.verts.size(); v++ )
					{
						rng = rng * 1664525u + 1013904223u;
						double w = ( rng >> 8 ) / 16777216.0;
						w = w * w * w * w;	// favour points near one vertex (the corners are where it would fail)
						p += g.verts[v] * w;
						sum += w;
					}
					p = p * ( 1.0 / sum );
				}
				tested++;
				bool in = false;
				for ( size_t b = 0; b < s.shapes.size() && !in; b++ )
				{
					in = p.x >= s.shapes[b].mins.x - 1e-9 && p.y >= s.shapes[b].mins.y - 1e-9 && p.z >= s.shapes[b].mins.z - 1e-9 &&
						 p.x <= s.shapes[b].maxs.x + 1e-9 && p.y <= s.shapes[b].maxs.y + 1e-9 && p.z <= s.shapes[b].maxs.z + 1e-9;
				}
				outside += !in;
			}
		}
		Check( outside == 0 && tested > 0, "seam fillers: every filler grown by OCC_SHRINK lies inside the boxes (%d of %d points outside)",
			   outside, tested );
	}
	// a viewpoint in solid (#76) inside A skips A; the A-B filler's half in A must go with it.
	// The segment runs inside A along the seam, 1/128u from it, and out past A's +x face into air.
	{
		Check( s.pairs.size() == s.fill.size() * 2 && s.occ.size() == s.shapes.size() + s.fill.size(),
			   "seam fillers: one pair of boxes per filler (%d ints for %d fillers)", (int)s.pairs.size(), (int)s.fill.size() );
		const dvec3 a( 5, 10 - 1.0 / 128, 5 ), b( 20, 10 - 1.0 / 128, 5 );
		std::vector<int> held( 1, 0 ), rule( held );
		BwVis_SeamSkips( s.pairs, (int)s.shapes.size(), rule );
		bool blockedHeld = false, blockedRule = false;
		for ( size_t o = 0; o < s.occ.size(); o++ )
		{
			if ( !SegmentCrossesConvex( a, b, s.occ[o].data(), (int)s.occ[o].size() ) )
				continue;
			blockedHeld |= std::find( held.begin(), held.end(), (int)o ) == held.end();
			blockedRule |= std::find( rule.begin(), rule.end(), (int)o ) == rule.end();
		}
		Check( blockedHeld && !blockedRule && rule.size() > held.size(),
			   "seam fillers: a camera in A skipping only A is %s along the A-B seam (want blocked); with the fillers that join A "
			   "skipped too (%d skipped) it is %s (want clear)", blockedHeld ? "blocked" : "clear", (int)rule.size(),
			   blockedRule ? "blocked" : "clear" );
	}
}

static bool InPieces( const std::vector<EyePiece> &pieces, const dvec3 &p )
{
	for ( size_t i = 0; i < pieces.size(); i++ )
	{
		bool in = true;
		for ( size_t k = 0; k < pieces[i].planes.size() && in; k++ )
			in = DDot( pieces[i].planes[k].n, p ) <= pieces[i].planes[k].d + 1e-9;
		if ( in )
			return true;
	}
	return false;
}

static double PiecesVolume( const std::vector<EyePiece> &pieces )
{
	double v = 0;
	for ( size_t i = 0; i < pieces.size(); i++ )
	{
		ConvexShape s;
		if ( !ConvexFromPoints( pieces[i].verts.data(), (int)pieces[i].verts.size(), s ) )
			continue;
		dvec3 c = s.verts[0];
		for ( size_t f = 0; f < s.faces.size(); f++ )
		{
			const std::vector<int> &fv = s.faces[f];
			for ( size_t k = 1; k + 1 < fv.size(); k++ )
				v += DDot( s.verts[fv[0]] - c, DCross( s.verts[fv[k]] - c, s.verts[fv[k + 1]] - c ) ) / 6.0;
		}
	}
	return v;
}

// Every vertex of every piece lies inside every one of its own planes. The
// volume checks rebuild a hull from the vertices, so they cannot see a piece
// whose plane list disagrees with its vertices.
static bool PiecesPlaneConsistent( const std::vector<EyePiece> &pieces, double eps = 1e-9 )
{
	for ( size_t i = 0; i < pieces.size(); i++ )
		for ( size_t v = 0; v < pieces[i].verts.size(); v++ )
			for ( size_t k = 0; k < pieces[i].planes.size(); k++ )
				if ( DDot( pieces[i].planes[k].n, pieces[i].verts[v] ) > pieces[i].planes[k].d + eps )
					return false;
	return true;
}

// #160 item 4, the other direction: no point that satisfies a piece's planes may lie
// beyond its vertices' box. A clip of the piece (EyePolyClip) rebuilds from the planes
// alone, so a plane set looser than the vertices -- a sliver's dropped side plane,
// #137/#187 -- runs such a clip thousands of units past them. The corners of the region the
// planes describe are found here by solving every three of them in double, with
// nothing shared with EyePolyFromPlanes; a box of half size 1e6 is added so that a region
// the planes leave open shows corners far out. Returns how far the farthest corner lies
// beyond the box of the piece's vertices (0: none does).
static double PlaneSetOvershoot( const EyePiece &p )
{
	std::vector<DPlane> P( p.planes );
	for ( int a = 0; a < 3; a++ )
	{
		for ( int sgn = -1; sgn <= 1; sgn += 2 )
		{
			DPlane b;
			b.n = dvec3( 0, 0, 0 );
			b.n[a] = sgn;
			b.d = 1e6;
			P.push_back( b );
		}
	}
	double worst = 0;
	const size_t n = P.size();
	for ( size_t i = 0; i < n; i++ )
	{
		for ( size_t j = i + 1; j < n; j++ )
		{
			for ( size_t k = j + 1; k < n; k++ )
			{
				const dvec3 bc = DCross( P[j].n, P[k].n );
				const double det = DDot( P[i].n, bc );
				if ( fabs( det ) < 1e-14 )
					continue;
				const dvec3 x = ( bc * P[i].d + DCross( P[k].n, P[i].n ) * P[j].d + DCross( P[i].n, P[j].n ) * P[k].d ) * ( 1.0 / det );
				bool corner = true;
				for ( size_t m = 0; m < n && corner; m++ )
					corner = DDot( P[m].n, x ) - P[m].d <= 1e-7 + 1e-12 * DLength( x );
				if ( !corner )
					continue;
				for ( int a = 0; a < 3; a++ )
					worst = MAX( worst, MAX( x[a] - p.maxs[a], p.mins[a] - x[a] ) );
			}
		}
	}
	return worst;
}

// h7b/h7c: the leaves for the viewpoint-in-solid checks (BwVis_SolidEntryBlocks). The
// occluder is the box 0..10 on every axis; ctx picks what else is solid:
// 0: x < 0 (a solid slab touching the box's -x side)
// 1: x < -2 (the slab, then a 2u open gap before the box)
// 2: x < -3, and the sliver -0.5 < x < 0 (a thin nodraw brush against the box)
// 3: nothing (an open leaf even inside the box)
// 4: the slab x < 0 below z = 20 only, plus the strip 11 < x < 13 between z 0 and 20
//    (the mirror check: a non-occluder solid in front of the leg-B blocker)
static bool SolidLeafTest( const dvec3 &p, void *ctx )
{
	int mode = (int)(intptr_t)ctx;
	bool inBox = p.x > 0 && p.x < 10 && p.y > 0 && p.y < 10 && p.z > 0 && p.z < 10;
	switch ( mode )
	{
	case 0: return p.x < 0 || inBox;
	case 1: return p.x < -2 || inBox;
	case 2: return p.x < -3 || ( p.x > -0.5 && p.x < 0 ) || inBox;
	case 4: return ( p.x < 0 && p.z < 20 ) || ( p.x > 11 && p.x < 13 && p.z > 0 && p.z < 20 );
	default: return false;
	}
}

struct SolidTestWorld
{
	std::vector<DPlane> planes;
	std::vector<int> ofs, all, skip;
	intptr_t mode;
};

static bool SolidTestBlocked( const dvec3 &v, const dvec3 &p, void *ctx )
{
	const SolidTestWorld &w = *(const SolidTestWorld *)ctx;
	return BwVis_SolidSegmentBlocked( v, p, w.planes.data(), w.ofs.data(), w.all.data(), (int)w.all.size(), w.skip,
									  SolidLeafTest, (void *)w.mode );
}

static void TestVis()
{
	Msg( "(h) visibility: feet column, subtraction, rays, mirrors\n" );
	std::vector<DPlane> planes;

	// h1: a 64x64 floor at z 0, column rise 57.33; a slab z 40..56 over x 0..32
	// (shrunk 1/32 by FeetColumn) cuts the left half down to z 40 - 1/32 only
	DWinding floor;
	floor.push_back( dvec3( 0, 0, 0 ) );
	floor.push_back( dvec3( 64, 0, 0 ) );
	floor.push_back( dvec3( 64, 64, 0 ) );
	floor.push_back( dvec3( 0, 64, 0 ) );
	DPlane fp;
	fp.n = dvec3( 0, 0, 1 );
	fp.d = 0;
	const double rise = 57.33, sh = 1.0 / 32.0;
	GrownPolytope slab, below, beside;
	VisBoxPlanes( dvec3( -16, -16, 40 ), dvec3( 32, 80, 56 ), planes );
	PolytopeFromPlanes( planes, slab );
	VisBoxPlanes( dvec3( -16, -16, -16 ), dvec3( 80, 80, 0 ), planes );	// the floor's own solid
	PolytopeFromPlanes( planes, below );
	VisBoxPlanes( dvec3( 64, -16, -16 ), dvec3( 96, 80, 200 ), planes );	// a wall touching the edge
	PolytopeFromPlanes( planes, beside );
	std::vector<const GrownPolytope *> obs;
	obs.push_back( &below );
	obs.push_back( &beside );
	std::vector<EyePiece> col;
	FeetColumn( floor, fp, rise, obs, sh, col );
	double v = PiecesVolume( col );
	Check( Near( v, 64.0 * 64.0 * rise, 1e-6 ), "column with only the floor's solid and a touching wall: the full prism, volume %.4f (want %.4f)",
		   v, 64.0 * 64.0 * rise );
	obs.push_back( &slab );
	col.clear();
	FeetColumn( floor, fp, rise, obs, sh, col );
	v = PiecesVolume( col );
	// shrunk, the slab spans x up to 32 - 1/32 from z 40 + 1/32: that strip of
	// the floor keeps the column below it, the rest the full rise
	double want = ( 32.0 - sh ) * 64.0 * ( 40.0 + sh ) + ( 32.0 + sh ) * 64.0 * rise;
	Check( Near( v, want, 1e-6 ), "slab z 40..56 over half the floor: volume %.4f (want %.4f)", v, want );
	Check( InPieces( col, dvec3( 16, 32, 30 ) ) && !InPieces( col, dvec3( 16, 32, 45 ) ) && !InPieces( col, dvec3( 16, 32, 56.5 ) ) &&
			   InPieces( col, dvec3( 48, 32, 50 ) ),
		   "under the slab the column stops at its bottom; nothing above it; the open half keeps its rise" );
	Check( PiecesPlaneConsistent( col ), "slab column: every piece's vertices satisfy its planes" );

	// h1s: a near-zero-area sliver (d1_trainstation_02 node 51038, a prop top: two
	// corners 1.3e-7u apart, 24u long, under 2e-7u wide). Its column must stay over
	// the sliver: on d1 it came back 13,500u long and put eyes inside brush 1295 (#77).
	{
		DWinding sl;
		sl.push_back( dvec3( -4614.43997935069, -3581.0839566302411, 7.5211448669433594 ) );
		sl.push_back( dvec3( -4614.4399792168506, -3581.0839566302411, 7.5211448669433594 ) );
		sl.push_back( dvec3( -4614.4399791408869, -3557.0931472679335, 7.5211448669433594 ) );
		DPlane sp;
		sp.n = dvec3( 0, 0, 1 );
		sp.d = 7.5211448669433594;
		std::vector<const GrownPolytope *> none;
		std::vector<EyePiece> sc;
		FeetColumn( sl, sp, 431.09798558553058, none, sh, sc );
		bool inside = true;
		for ( size_t p = 0; p < sc.size(); p++ )
			inside = inside && sc[p].mins.x > -4615.44 && sc[p].maxs.x < -4613.44 && sc[p].mins.y > -3582.09 &&
					 sc[p].maxs.y < -3556.09;
		// no piece at all: the caller's sliver path (corner segments) covers the node
		Check( inside && sc.empty(), "sliver floor: no column piece (%d), none past the sliver's XY box", (int)sc.size() );
	}

	// h1b: two overlapping obstacles, in both list orders: slab A (x -16..32,
	// z 40..56) and a lower slab B (x 16..48, z 30..50) that runs into it. Each
	// floor strip keeps the column up to the lowest obstacle above it.
	{
		GrownPolytope A, B;
		VisBoxPlanes( dvec3( -16, -16, 40 ), dvec3( 32, 80, 56 ), planes );
		PolytopeFromPlanes( planes, A );
		VisBoxPlanes( dvec3( 16, -16, 30 ), dvec3( 48, 80, 50 ), planes );
		PolytopeFromPlanes( planes, B );
		double owant = 64.0 * ( ( 16.0 + sh ) * ( 40.0 + sh ) + ( 32.0 - 2.0 * sh ) * ( 30.0 + sh ) + ( 16.0 + sh ) * rise );
		for ( int order = 0; order < 2; order++ )
		{
			std::vector<const GrownPolytope *> two;
			two.push_back( order ? &B : &A );
			two.push_back( order ? &A : &B );
			std::vector<EyePiece> oc;
			FeetColumn( floor, fp, rise, two, sh, oc );
			double ov = PiecesVolume( oc );
			Check( Near( ov, owant, 1e-6 ) && PiecesPlaneConsistent( oc ) && InPieces( oc, dvec3( 8, 32, 35 ) ) &&
					   !InPieces( oc, dvec3( 24, 32, 35 ) ) && InPieces( oc, dvec3( 24, 32, 25 ) ) && InPieces( oc, dvec3( 56, 32, 55 ) ),
				   "overlapping slabs, %s first: volume %.4f (want %.4f), %d pieces, planes consistent", order ? "B" : "A", ov, owant,
				   (int)oc.size() );
		}
	}

	// h2: a ceiling above the rise changes nothing; one at z 20 over all of it caps it
	GrownPolytope high, low;
	VisBoxPlanes( dvec3( -16, -16, 60 ), dvec3( 80, 80, 80 ), planes );
	PolytopeFromPlanes( planes, high );
	VisBoxPlanes( dvec3( -16, -16, 20 ), dvec3( 80, 80, 36 ), planes );
	PolytopeFromPlanes( planes, low );
	obs.assign( 1, &high );
	col.clear();
	FeetColumn( floor, fp, rise, obs, sh, col );
	Check( Near( PiecesVolume( col ), 64.0 * 64.0 * rise, 1e-6 ), "ceiling at z 60 (above the rise): the full prism" );
	obs.assign( 1, &low );
	col.clear();
	FeetColumn( floor, fp, rise, obs, sh, col );
	Check( Near( PiecesVolume( col ), 64.0 * 64.0 * ( 20.0 + sh ), 1e-6 ) && !InPieces( col, dvec3( 32, 32, 40 ) ),
		   "ceiling at z 20 over the floor: the column ends there, nothing past the ceiling (volume %.4f)", PiecesVolume( col ) );

	// h3: a sloped floor (n.z 0.8): the prism is the plane raised by 'rise' along z
	DWinding ramp;
	ramp.push_back( dvec3( 0, 0, 0 ) );
	ramp.push_back( dvec3( 64, 0, 48 ) );
	ramp.push_back( dvec3( 64, 64, 48 ) );
	ramp.push_back( dvec3( 0, 64, 0 ) );
	DPlane rp;
	rp.n = dvec3( -0.6, 0, 0.8 );
	rp.d = 0;
	obs.clear();
	col.clear();
	FeetColumn( ramp, rp, rise, obs, sh, col );
	Check( Near( PiecesVolume( col ), 64.0 * 64.0 * rise, 1e-6 ) && InPieces( col, dvec3( 32, 32, 24 + rise - 0.01 ) ) &&
			   !InPieces( col, dvec3( 32, 32, 24 + rise + 0.01 ) ),
		   "ramp n.z 0.8: the column's top is the ramp raised %.2fu along z", rise );

	// h4: polyhedron subtraction: a 10^3 cube minus a 5^3 corner cube
	EyePiece cube;
	VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), planes );
	bool ok = EyePolyFromPlanes( planes, cube );
	std::vector<DPlane> corner;
	VisBoxPlanes( dvec3( 5, 5, 5 ), dvec3( 20, 20, 20 ), corner );
	std::vector<EyePiece> rest;
	if ( ok )
		EyePolySubtract( cube, corner, rest );
	Check( ok && Near( PiecesVolume( rest ), 1000.0 - 125.0, 1e-6 ) && PiecesPlaneConsistent( rest ) && !InPieces( rest, dvec3( 7, 7, 7 ) ) && InPieces( rest, dvec3( 2, 7, 7 ) ),
		   "cube minus a corner cube: %d pieces, volume %.4f (want 875)", (int)rest.size(), PiecesVolume( rest ) );

	// h5: an open plane set is not a piece (a slab missing one side)
	VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), planes );
	planes.erase( planes.begin() );	// drop x <= 10
	EyePiece open;
	Check( !EyePolyFromPlanes( planes, open ), "a box missing its +x plane is open: no piece" );

	// h5b: a plane given twice (the front clip of a second obstacle whose face is
	// flush with the first's) is one side, not none: the piece keeps a bounded
	// plane set, so a later clip of it still builds
	VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), planes );
	planes.push_back( planes[4] );	// z <= 10 again
	EyePiece twice, half;
	ok = EyePolyFromPlanes( planes, twice );
	bool clipped = ok && EyePolyClip( twice, dvec3( 1, 0, 0 ), 5.0, half );
	Check( ok && clipped && Near( PiecesVolume( std::vector<EyePiece>( 1, half ) ), 500.0, 1e-6 ),
		   "a box with its +z plane twice keeps one of them; clipped at x 5: %s (want a 500 piece)",
		   clipped ? "builds" : "open" );
	// the same clip through EyePolyClipWithin (the eye-piece split's): a part inside the piece's box passes
	EyePiece within;
	Check( ok && EyePolyClipWithin( twice, dvec3( 1, 0, 0 ), 5.0, within ) &&
			   Near( PiecesVolume( std::vector<EyePiece>( 1, within ) ), 500.0, 1e-6 ),
		   "EyePolyClipWithin keeps a part inside its piece's box: the clipped cube is a 500 piece" );

	// h5d: the sheet of d1_trainstation_02 (#187): the column over static prop node 29219, peeled to no
	// width (planes 0 and 3 face each other on one line, normal (-0.26, 0.97, 0)), 5.7u by 1.5u by 112u.
	// The eye-piece split clipped it at z 111.9999, and EyePolyClip rebuilt a part from its planes alone
	// that ran out to x -6317.79, 4,300u from the sheet, into eye cluster 7's region (without the check, 58 faces kept
	// visible untested). The split's clip must refuse a part outside the piece's box.
	{
		static const double SP[4][4] = {
			{ -0.25890245604516798, 0.96590347253427966, 0, -128.01162298973816 },
			{ -0.026177297727990816, 5.7760387259423484e-08, -0.9996573158256068, -2.5911543070671996 },
			{ -0.0, -0.0, 1, 168.03125 },
			{ 0.25890245604639278, -0.96590347253395137, -0.0, 128.01162298703639 },
		};
		static const double SV[6][3] = {
			{ -2025.9361283451453, -675.56590650225326, 55.643716716830383 },
			{ -2020.1918010647603, -674.02619462537837, 55.49329429291538 },
			{ -2020.1918010647603, -674.02619462537837, 168.03125 },
			{ -2025.9361283451453, -675.56590650225326, 168.03125 },
			{ -2025.9360997913743, -675.56590650225326, 55.643715969108797 },
			{ -2025.9360997913741, -675.56590650225326, 168.03125 },
		};
		EyePiece sheet;
		sheet.kind = EYE_POLY;
		sheet.source = EYESRC_NODE;
		sheet.mins = dvec3( 1e300, 1e300, 1e300 );
		sheet.maxs = dvec3( -1e300, -1e300, -1e300 );
		for ( int i = 0; i < 4; i++ )
		{
			DPlane sp;
			sp.n = dvec3( SP[i][0], SP[i][1], SP[i][2] );
			sp.d = SP[i][3];
			sheet.planes.push_back( sp );
		}
		for ( int i = 0; i < 6; i++ )
		{
			const dvec3 v( SV[i][0], SV[i][1], SV[i][2] );
			sheet.verts.push_back( v );
			sheet.mins = DMin( sheet.mins, v );
			sheet.maxs = DMax( sheet.maxs, v );
		}
		// the unchecked clip must still build the far part, or the refusal below tests nothing
		EyePiece rawPart;
		const bool rawBuilt = EyePolyClip( sheet, dvec3( 0, 0, -1 ), -111.9999, rawPart );
		Check( rawBuilt && rawPart.mins.x < sheet.mins.x - 1e-3, "the 6u sheet clipped at z 111.9999 without the box check builds a part reaching x %.2f, past the piece's %.2f",
			   rawBuilt ? rawPart.mins.x : 0.0, sheet.mins.x );
		EyePiece sheetPart;
		const bool refused = !EyePolyClipWithin( sheet, dvec3( 0, 0, -1 ), -111.9999, sheetPart );
		Check( refused, "the 6u sheet clipped at z 111.9999: the part %.2f..%.2fu in x is outside the piece's box (%.2f..%.2f), so it is refused",
			   sheetPart.mins.x, sheetPart.maxs.x, sheet.mins.x, sheet.maxs.x );
	}

	// h5e (#160 item 4): a piece whose bounding plane is lost with its winding.
	// The half-space x >= 0 (given twice, as two obstacle faces in one plane
	// arrive) bounds the piece; a third plane sits 1e-4 behind it, tilted 1e-9 in
	// y. The chop by that plane puts a split point of the x >= 0 winding at
	// x -1e-4 (DChopWindingInPlace sets the coordinate to the plane distance for
	// a normal component of exactly 1, #198), the other copy of x >= 0 then
	// clears the winding, so EyePolyFromPlanes dropped both copies and handed back a
	// plane set whose only -x bound was the slanted side: a rebuild from the
	// planes alone (what EyePolyClip does) reached x -11.67 with every vertex at
	// x >= 0 (#137: 44,000u, #187: 4,300u on maps). The returned planes must hold
	// the region inside the vertices' box, and still hold a point of the input
	// region. This case rests on the #198 chop behaviour; h5f does not.
	{
		static const double h5e[8][4] = { { -1, 0, 0, 0 },	   { -1, 1e-9, 0, 0.0001 }, { -0.6, 0.8, 0, 7 }, { 1, 0, 0, 100 },
										  { -1, 0, 0, 0 },	   { 0, -1, 0, 0 },			{ 0, 0, 1, 100 },	 { 0, 0, -1, 0 } };
		std::vector<DPlane> planes;
		for ( int k = 0; k < 8; k++ )
		{
			DPlane pl;
			pl.n = dvec3( h5e[k][0], h5e[k][1], h5e[k][2] );
			pl.d = h5e[k][3];
			planes.push_back( pl );
		}
		EyePiece lost;
		ok = EyePolyFromPlanes( planes, lost );
		const double over = ok ? PlaneSetOvershoot( lost ) : 1e300;
		bool in = ok;
		for ( size_t k = 0; in && k < lost.planes.size(); k++ )
			in = DDot( lost.planes[k].n, dvec3( 50, 40, 50 ) ) <= lost.planes[k].d;
		Check( ok && in && PiecesPlaneConsistent( std::vector<EyePiece>( 1, lost ) ) && over <= 1e-6,
			   "a bound lost with its winding: no corner of the returned planes lies beyond the vertices' box (%.3g beyond, %d planes), "
			   "the input region's point (50, 40, 50) is inside them (%d)", over, (int)lost.planes.size(), (int)in );
	}
	// h5f (#160 item 4): the same loss with axial planes only, from coincident and nearly
	// coincident faces whose offsets differ by exactly the chop's epsilon (1e-9): y <= -1e-4 and y <= 1e-4 (twice),
	// z >= 0, z >= -1e-9 and z >= 1e-9 inside a 200u box. The tightest of those, z >= 1e-9,
	// must be the one that stays: (0, -50, 0) is outside the piece.
	{
		static const double h5f[14][4] = { { 0, 1, 0, 0.0001 }, { 0, 0, -1, 1e-9 }, { 0, 0, -1, 0 },  { 0, 1, 0, 0.0001 }, { -1, 0, 0, 100 },
										   { 0, 0, -1, -1e-9 }, { 0, 1, 0, -0.0001 }, { 0, 1, 0, 100 }, { -1, 0, 0, 100 },  { 1, 0, 0, 100 },
										   { 0, -1, 0, 100 },   { 0, 1, 0, 100 },		 { 0, 0, -1, 100 }, { 0, 0, 1, 100 } };
		std::vector<DPlane> planes;
		for ( int k = 0; k < 14; k++ )
		{
			DPlane pl;
			pl.n = dvec3( h5f[k][0], h5f[k][1], h5f[k][2] );
			pl.d = h5f[k][3];
			planes.push_back( pl );
		}
		EyePiece lost;
		ok = EyePolyFromPlanes( planes, lost );
		const double over = ok ? PlaneSetOvershoot( lost ) : 1e300;
		bool in = ok;
		for ( size_t k = 0; in && k < lost.planes.size(); k++ )
			in = DDot( lost.planes[k].n, dvec3( 0, -50, 50 ) ) <= lost.planes[k].d;
		bool below = false;
		for ( size_t k = 0; ok && !below && k < lost.planes.size(); k++ )
			below = DDot( lost.planes[k].n, dvec3( 0, -50, 0 ) ) > lost.planes[k].d;
		Check( ok && in && below && PiecesPlaneConsistent( std::vector<EyePiece>( 1, lost ) ) && over <= 1e-6, "a bound lost among coincident axial planes: no corner of the returned planes lies beyond the "
			   "vertices' box (%.3g beyond, %d planes), the input region's point (0, -50, 50) is inside them (%d), (0, -50, 0) outside (%d)", over,
			   (int)lost.planes.size(), (int)in, (int)below );
	}

	// h5c: the same through FeetColumn: two slabs with flush undersides at z 40
	// over the floor (x 16..48, then x 0..32), then a pillar through the column
	// under them at x 20..24 (all shrunk 1/32). The pieces under the slabs carry
	// the first slab's bottom plane when the second's is clipped, and the pillar
	// clips them again: nothing under the slabs may be lost (with both copies of
	// the plane dropped, 3 pieces and 140884.6 u^3 were left).
	{
		GrownPolytope A, B, C;
		VisBoxPlanes( dvec3( -16, -16, 40 ), dvec3( 32, 80, 56 ), planes );
		PolytopeFromPlanes( planes, A );
		VisBoxPlanes( dvec3( 16, -16, 40 ), dvec3( 48, 80, 70 ), planes );
		PolytopeFromPlanes( planes, B );
		VisBoxPlanes( dvec3( 20, -16, -16 ), dvec3( 24, 80, 200 ), planes );
		PolytopeFromPlanes( planes, C );
		std::vector<const GrownPolytope *> flush;
		flush.push_back( &B );
		flush.push_back( &A );
		flush.push_back( &C );
		std::vector<EyePiece> fc;
		FeetColumn( floor, fp, rise, flush, sh, fc );
		double fv = PiecesVolume( fc );
		double fwant = 64.0 * ( ( 48.0 - sh - ( 4.0 - 2.0 * sh ) ) * ( 40.0 + sh ) + ( 16.0 + sh ) * rise );
		Check( Near( fv, fwant, 1e-6 ) && PiecesPlaneConsistent( fc ) && InPieces( fc, dvec3( 8, 32, 20 ) ) && InPieces( fc, dvec3( 40, 32, 20 ) ) && !InPieces( fc, dvec3( 22, 32, 20 ) ),
			   "flush slab undersides then a pillar: volume %.4f (want %.4f), %d pieces", fv, fwant, (int)fc.size() );
	}

	// h9: tier B sampling of a piece (SampleEyePiece). Lattice columns 8u apart
	// with points at both ends of each column's span.
	{
		std::vector<EyeSample> s;
		std::set< std::pair<double, double> > cols;
		// h9a: a 32^2 box under a top sloped up along x (z = 16 + x / 4) whose +x
		// side sits 1e-9 inside x 32 (clip rounding): every column of the 5x5
		// lattice, the x 32 ones included, from z 0 to the top (24 at x 32)
		VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 32, 32, 16 ), planes );
		planes[0].d = 32.0 - 1e-9;	// x <= 32
		planes[4].n = dvec3( -0.25, 0, 1 );
		double len = DNormalize( planes[4].n );
		planes[4].d = 16.0 / len;
		EyePiece slope;
		ok = EyePolyFromPlanes( planes, slope );
		double zmax = -1e300;
		if ( ok )
			SampleEyePiece( slope, 8.0, s );
		for ( size_t i = 0; i < s.size(); i++ )
		{
			zmax = MAX( zmax, (double)s[i].z );
			if ( fmod( s[i].x, 8.0 ) == 0 && fmod( s[i].y, 8.0 ) == 0 && fabs( s[i].z ) < 1e-6 )
				cols.insert( std::make_pair( (double)s[i].x, (double)s[i].y ) );
		}
		Check( ok && cols.size() == 25 && Near( zmax, 24.0, 1e-4 ),
			   "sloped box, +x side 1e-9 inside the lattice line: %d of 25 columns, top %.4f (want 24)", (int)cols.size(), zmax );

		// h9b: a strip 2u wide between lattice lines (x 1..3, y 0..64): columns
		// along its length, none more than 8u apart, not just its 8 corners
		VisBoxPlanes( dvec3( 1, 0, 0 ), dvec3( 3, 64, 16 ), planes );
		EyePiece strip;
		ok = EyePolyFromPlanes( planes, strip );
		s.clear();
		if ( ok )
			SampleEyePiece( strip, 8.0, s );
		std::vector<double> ys;
		for ( size_t i = 0; i < s.size(); i++ )
			ys.push_back( s[i].y );
		std::sort( ys.begin(), ys.end() );
		double gap = ys.empty() ? 1e300 : ys[0];
		for ( size_t i = 1; i < ys.size(); i++ )
			gap = MAX( gap, ys[i] - ys[i - 1] );
		if ( !ys.empty() )
			gap = MAX( gap, 64.0 - ys.back() );
		Check( ok && gap <= 8.0 + 1e-6, "strip 2u wide between lattice lines: largest gap along it %.2f (want <= 8)", gap );

		// h9c: a wedge whose top meets the floor 1e-9 short of the lattice line x 16
		// (top z = 16 - x - 1e-9): the x 16 columns are a point each, not dropped
		VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 16, 16, 16 ), planes );
		planes[4].n = dvec3( 1, 0, 1 );
		len = DNormalize( planes[4].n );
		planes[4].d = ( 16.0 - 1e-9 ) / len;
		EyePiece wedge;
		ok = EyePolyFromPlanes( planes, wedge );
		s.clear();
		if ( ok )
			SampleEyePiece( wedge, 8.0, s );
		bool edge = false;
		for ( size_t i = 0; i < s.size(); i++ )
			edge = edge || ( s[i].x == 16.0f && s[i].y == 8.0f && fabs( s[i].z ) < 1e-6 );
		Check( ok && edge, "wedge closing 1e-9 short of x 16: a sample at (16 8 0) (%s)", edge ? "found" : "missing" );
	}

	// h6: segments against a convex: through, touching, ending on the face
	VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), planes );
	Check( SegmentCrossesConvex( dvec3( -5, 5, 5 ), dvec3( 15, 5, 5 ), planes.data(), (int)planes.size() ), "segment through a box crosses it" );
	Check( !SegmentCrossesConvex( dvec3( -5, 10, 5 ), dvec3( 15, 10, 5 ), planes.data(), (int)planes.size() ),
		   "segment along a face (y = 10) only touches" );
	Check( !SegmentCrossesConvex( dvec3( -5, 5, 5 ), dvec3( 0, 5, 5 ), planes.data(), (int)planes.size() ),
		   "segment ending on the face (x = 0) does not enter" );
	Check( !SegmentCrossesConvex( dvec3( -5, 12, 5 ), dvec3( 15, 12, 5 ), planes.data(), (int)planes.size() ), "segment beside the box misses" );

	// h6b: seam fillers (#33, #40): see SeamScene
	TestSeamFillers();
	TestSeamSloped();

	// h7: f16's mirror: eye (-32, 256, 64) in the water plane z = -192
	dvec3 m = MirrorPoint( dvec3( -32, 256, 64 ), dvec3( 0, 0, 1 ), -192 );
	Check( Near( m.x, -32 ) && Near( m.y, 256 ) && Near( m.z, -448 ), "mirror of (-32 256 64) in z = -192 is (-32 256 -448) (got %g %g %g)",
		   m.x, m.y, m.z );

	// h7a: a displacement mirror's window (#78) about the plane z = 0, eye (-50 0 10)
	// (mirrored: (-50 0 -10)), sample (50 0 190), so q = (-45 0 0). A flat displacement
	// raised to z 100 over x 0..100: the real eye's ray through q heads down and misses it,
	// the sample's segment to the mirrored eye enters it at (5.005 0 100.01); the one pair
	// runs sample -> there and eye -> where its line enters the bounds (z 99.99)
	{
		const double tol = 1e-2;
		dvec3 eye( -50, 0, 10 ), mir( -50, 0, -10 ), sp( 50, 0, 190 ), q( -45, 0, 0 );
		VisSegment legs[4];
		int n = BwVis_DispMirrorPairs( dvec3( 0, -50, 100 ), dvec3( 100, 50, 100 ), tol, sp, q, mir, eye, legs );
		Check( n == 1 && NearV( legs[0].a, sp, 1e-9 ) && NearV( legs[0].b, dvec3( 5.005, 0, 100.01 ), 1e-9 ) &&
				   NearV( legs[1].b, eye, 1e-9 ) && Near( legs[1].a.z, 99.99, 1e-9 ),
			   "raised displacement mirror: one window, by the mirrored eye's line (%d pairs, sample leg to %g %g %g, eye leg from "
			   "z %g)", n, n > 0 ? legs[0].b.x : 0.0, n > 0 ? legs[0].b.y : 0.0, n > 0 ? legs[0].b.z : 0.0, n > 0 ? legs[1].a.z : 0.0 );
		// the same displacement lowered into the plane (z 0, x -100..100): both lines cross it at
		// q, the real eye's pair first, sample -> q, then q's side of the bounds -> eye
		n = BwVis_DispMirrorPairs( dvec3( -100, -50, 0 ), dvec3( 100, 50, 0 ), tol, sp, q, mir, eye, legs );
		Check( n == 2 && NearV( legs[0].b, q, 1e-9 ) && NearV( legs[1].b, eye, 1e-9 ) && legs[1].a.z < tol + 1e-9,
			   "displacement in the plane: both windows, the real eye's through q first (%d pairs)", n );
		// raised over x 200..300 instead: neither line meets it, no window
		n = BwVis_DispMirrorPairs( dvec3( 200, -50, 100 ), dvec3( 300, 50, 100 ), tol, sp, q, mir, eye, legs );
		Check( n == 0, "displacement off both lines: no window (%d pairs)", n );
	}

	// h7a2: the window sweep a capped face mirror runs (MirrorWindowSweep, its count cache included)
	// skips eye runs by the window (#140) and, in the runs it pairs, the eyes no pair of which can be in
	// the window (MirrorEyeMayPass), and keeps every window pair the old sweep had, with every confirm
	// sample, on synthetic runs; the pairs stop at TestPair's window test
	{
		long long skipped = 0, all = 0, counted = 0, fronted = 0, known = 0, boxPassed = 0, paired = 0, eyesOut = 0, chunksOut = 0;
		int linScenes = 0;
		int bad = BwVis_MirrorWindowSelftest( skipped, all, counted, fronted, known, boxPassed, paired, eyesOut, chunksOut, linScenes );
		Check( bad == 0 && skipped > 0 && all > 0 && counted > 0 && fronted > 0 && known > 0 && boxPassed > 0 && paired > 0 &&
				   eyesOut > 0 && chunksOut > 0 && linScenes > 0 && linScenes < 9,
			   "mirror window sweep: the old sweep's window pairs (%d of 9 scenes differ; %lld runs skipped: %lld kept whole, %lld "
			   "counted, %lld by the mirror's count, %lld by the face's known count; %lld paired runs passed unpinned by their chunk boxes; "
			   "%lld eyes of paired runs left unpaired, %lld chunks of them by their box; %lld pairs in the window; %d of 9 scenes by the "
			   "linear window test, the others by the hull test)", bad, skipped, all, counted, fronted, known, boxPassed, eyesOut, chunksOut,
			   paired, linScenes );
	}

	// h7b: a camera in a solid leaf (#76) against the box occluder 0..10, shrunk by
	// OCC_SHRINK as BuildOccluders shrinks it. Entered from a solid leaf the box's
	// side is not drawn (vbsp): clear; entered from an open leaf: blocked.
	{
		std::vector<DPlane> box;
		VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), box );
		for ( size_t k = 0; k < box.size(); k++ )
			box[k].d -= OCC_SHRINK;
		const DPlane *bp = box.data();
		const int nb = (int)box.size();
		const dvec3 cam( -5, 5, 5 ), far( 15, 5, 5 ), slant( 15, 7, 6 );
		Check( !BwVis_SolidEntryBlocks( cam, far, bp, nb, SolidLeafTest, (void *)0 ),
			   "solid view: entering the box from the solid slab touching it is clear" );
		Check( BwVis_SolidEntryBlocks( cam, far, bp, nb, SolidLeafTest, (void *)1 ),
			   "solid view: entering the box across an open gap is blocked" );
		Check( !BwVis_SolidEntryBlocks( cam, slant, bp, nb, SolidLeafTest, (void *)0 ),
			   "solid view: a slanted segment entering from the touching slab is clear" );
		Check( !BwVis_SolidEntryBlocks( cam, far, bp, nb, SolidLeafTest, (void *)2 ),
			   "solid view: entering the box from a 0.5u solid sliver against it is clear" );
		Check( !BwVis_SolidEntryBlocks( cam, dvec3( -1, 5, 5 ), bp, nb, SolidLeafTest, (void *)1 ),
			   "solid view: a segment that stops short of the box is clear" );
		// the camera inside the box: skipped (it holds the camera) it is clear; not
		// skipped, with no solid leaf around it, it would block
		SolidTestWorld w;
		w.planes = box;
		w.ofs.push_back( 0 );
		w.ofs.push_back( nb );
		w.all.push_back( 0 );
		w.mode = 3;
		const dvec3 inside( 5, 5, 5 );
		Check( SolidTestBlocked( inside, far, &w ), "solid view: from inside an open-leaf box, not skipped, the box blocks" );
		w.skip.push_back( 0 );
		Check( !SolidTestBlocked( inside, far, &w ),
			   "solid view: from inside the box that holds the camera (skipped) it is clear" );
		w.skip.clear();

		// h7c: BwVis_SolidCamSees. Direct: the face x = 20 facing -x behind the box.
		FaceSample fs;
		fs.p = dvec3( 19.75, 5, 5 );
		fs.n = dvec3( -1, 0, 0 );
		long long pairs = 0;
		w.mode = 0;
		Check( BwVis_SolidCamSees( cam, dvec3( -1, 0, 0 ), -20, false, &fs, 1, NULL, SolidTestBlocked, &w, pairs, 1000 ),
			   "solid view: the camera in the slab sees the face behind the box (box entered from solid)" );
		w.mode = 1;
		pairs = 0;
		Check( !BwVis_SolidCamSees( cam, dvec3( -1, 0, 0 ), -20, false, &fs, 1, NULL, SolidTestBlocked, &w, pairs, 1000 ),
			   "solid view: across an open gap the box hides that face" );
		pairs = 0;
		Check( !BwVis_SolidCamSees( dvec3( 25, 5, 5 ), dvec3( -1, 0, 0 ), -20, false, &fs, 1, NULL, SolidTestBlocked, &w, pairs,
									1000 ),
			   "solid view: a camera behind the face does not see it" );

		// Mirrored, as f16: the mirror z = 0 (polygon x, y -50..50), the face the underside
		// z = 20 of a ledge (faces -z), its sample (20, 5, 19.75). The camera (-20, 5, 30)
		// is above the face's plane: not in front of it directly. Its image (-20, 5, -30)
		// is: the path sample -> Q -> camera crosses z = 0 at Q (4.12, 5, 0).
		DWinding mw;
		mw.push_back( dvec3( -50, -50, 0 ) );
		mw.push_back( dvec3( 50, -50, 0 ) );
		mw.push_back( dvec3( 50, 50, 0 ) );
		mw.push_back( dvec3( -50, 50, 0 ) );
		BwSolidMirror mir;
		mir.n = dvec3( 0, 0, 1 );
		mir.d = 0;
		mir.w = &mw;
		mir.tol = 1e-2;
		FaceSample us;
		us.p = dvec3( 20, 5, 19.75 );
		us.n = dvec3( 0, 0, -1 );
		const dvec3 mcam( -20, 5, 30 );
		SolidTestWorld open;
		open.ofs.push_back( 0 );
		open.mode = 3;
		pairs = 0;
		Check( !BwVis_SolidCamSees( mcam, dvec3( 0, 0, -1 ), -20, false, &us, 1, NULL, SolidTestBlocked, &open, pairs, 1000 ),
			   "solid view: the underside is not seen directly from above its plane" );
		pairs = 0;
		Check( BwVis_SolidCamSees( mcam, dvec3( 0, 0, -1 ), -20, false, &us, 1, &mir, SolidTestBlocked, &open, pairs, 1000 ),
			   "solid view: the underside is seen in the mirror" );
		// A blocker on leg B (Q -> sample): the box 13..15 x, 0..10 y, 0..20 z. From
		// an open leaf it hides the underside; entered from the solid strip 11..13 in
		// front of it (mode 4) it does not, on leg B as on leg A.
		SolidTestWorld legB;
		VisBoxPlanes( dvec3( 13, 0, 0 ), dvec3( 15, 10, 20 ), legB.planes );
		for ( size_t k = 0; k < legB.planes.size(); k++ )
			legB.planes[k].d -= OCC_SHRINK;
		legB.ofs.push_back( 0 );
		legB.ofs.push_back( (int)legB.planes.size() );
		legB.all.push_back( 0 );
		legB.mode = 3;
		pairs = 0;
		Check( !BwVis_SolidCamSees( mcam, dvec3( 0, 0, -1 ), -20, false, &us, 1, &mir, SolidTestBlocked, &legB, pairs, 1000 ),
			   "solid view: a drawn blocker between Q and the underside hides it in the mirror" );
		legB.mode = 4;
		pairs = 0;
		Check( BwVis_SolidCamSees( mcam, dvec3( 0, 0, -1 ), -20, false, &us, 1, &mir, SolidTestBlocked, &legB, pairs, 1000 ),
			   "solid view: that blocker entered from a solid leaf (no drawn side) does not hide it" );
	}

	// h8: the fan directions are unit, cover the sphere evenly (mean ~ 0), and
	// the octahedral bins tell the axes apart
	dvec3 mean( 0, 0, 0 );
	bool unit = true;
	for ( int i = 0; i < 1024; i++ )
	{
		dvec3 d = FibonacciDir( i, 1024 );
		unit = unit && Near( DLength( d ), 1.0, 1e-12 );
		mean += d;
	}
	mean = mean * ( 1.0 / 1024 );
	Check( unit && DLength( mean ) < 1e-2, "1024 Fibonacci directions: unit, mean length %.5f", DLength( mean ) );
	int bx = OctBin( dvec3( 1, 0, 0 ), 32 ), bnx = OctBin( dvec3( -1, 0, 0 ), 32 ), bz = OctBin( dvec3( 0, 0, 1 ), 32 ),
		bnz = OctBin( dvec3( 0, 0, -1 ), 32 ), by = OctBin( dvec3( 0, 1, 0 ), 32 );
	Check( bx != bnx && bz != bnz && bx != bz && by != bz && bnz >= 0 && bnz < 1024 && bx < 1024,
		   "octahedral bins of +x -x +y +z -z differ (%d %d %d %d %d)", bx, bnx, by, bz, bnz );

	// h9: the candidate cap. Runs of 10, 1000, 5000 and 40 eyes cut to 100: the 10 stay whole and the
	// rest share what is left evenly (30 each); a lone eye next to a huge run is not dropped
	{
		const int sizes[4] = { 10, 1000, 5000, 40 };
		std::vector<int> eyes, starts;
		for ( int r = 0; r < 4; r++ )
		{
			starts.push_back( (int)eyes.size() );
			for ( int k = 0; k < sizes[r]; k++ )
				eyes.push_back( (int)eyes.size() );
		}
		CapCandidateEyes( eyes, starts, 100 );
		int got[4] = { 0, 0, 0, 0 };
		bool ascending = true;
		for ( size_t i = 0; i < eyes.size(); i++ )
		{
			got[eyes[i] < 10 ? 0 : eyes[i] < 1010 ? 1 : eyes[i] < 6010 ? 2 : 3]++;
			ascending = ascending && ( i == 0 || eyes[i] > eyes[i - 1] );
		}
		Check( eyes.size() == 100 && got[0] == 10 && got[1] == 30 && got[2] == 30 && got[3] == 30 && ascending,
			   "cap 100 over runs of 10 / 1000 / 5000 / 40: kept %d / %d / %d / %d (want 10 / 30 / 30 / 30), in order",
			   got[0], got[1], got[2], got[3] );

		eyes.clear();
		starts.clear();
		const int sizes2[3] = { 1, 3, 100000 };
		for ( int r = 0; r < 3; r++ )
		{
			starts.push_back( (int)eyes.size() );
			for ( int k = 0; k < sizes2[r]; k++ )
				eyes.push_back( (int)eyes.size() );
		}
		CapCandidateEyes( eyes, starts, 10 );
		int got2[3] = { 0, 0, 0 };
		for ( size_t i = 0; i < eyes.size(); i++ )
			got2[eyes[i] < 1 ? 0 : eyes[i] < 4 ? 1 : 2]++;
		Check( eyes.size() == 10 && got2[0] == 1 && got2[1] == 3 && got2[2] == 6,
			   "cap 10 over runs of 1 / 3 / 100000: kept %d / %d / %d (want 1 / 3 / 6)", got2[0], got2[1], got2[2] );

		// more clusters than the cap: one eye from each of an even subset; and a list that fits is left alone
		eyes.clear();
		starts.clear();
		for ( int r = 0; r < 6; r++ )
		{
			starts.push_back( (int)eyes.size() );
			for ( int k = 0; k < 20; k++ )
				eyes.push_back( (int)eyes.size() );
		}
		std::vector<int> fits( eyes.begin(), eyes.begin() + 20 ), fitStart( 1, 0 );
		CapCandidateEyes( eyes, starts, 3 );
		CapCandidateEyes( fits, fitStart, 20 );
		bool distinct = eyes.size() == 3 && eyes[0] / 20 != eyes[1] / 20 && eyes[1] / 20 != eyes[2] / 20;
		Check( distinct && fits.size() == 20, "6 clusters, cap 3: %d eyes from distinct clusters; 20 eyes under a cap of 20 are all kept (%d)",
			   (int)eyes.size(), (int)fits.size() );
	}
}

//-----------------------------------------------------------------------------
// (i2) #141: the candidate sweep's one-way filter (bw_sweepdir.h BwSweepDirSure) against the
//      real rule. A one-way box occluder (its -z side nodraw) among brushes that make each of its
//      sides one of bw_vis.cpp SweepDirSideSure's cases: +x clear but for a lid on the box that
//      overhangs it by 0.5u at the top and a slab 0.2 .. 0.6u in front of part of it (sure); -x
//      facing the void (a leaf without a cluster from 0.02u out); +y under a window brush in part
//      (see-through, so a probe there lands in a brush); -y clear (sure); +z under the lid; -z
//      nodraw. A second one-way box has an opaque sheet 0.004u thick on part of its +x side, the
//      sheet's outer side nodraw: a run through it starts there and sees through, and only the
//      covered test (an opaque brush within 1/64u of the entry points) tells, since the sheet is
//      thinner than the probe region's floor. The BSP lumps are filled here and the tables built
//      from them by the production builders (BwVis_SweepDirTestBegin: AddDirOccluder, the brush
//      rows, SweepDirSideSure, the device layout). The host must prove +x and -y of the first box
//      sure and no other side, and every side of the second but +x and -z; and every pair
//      BwSweepDirSure calls sure must be blocked by DirSegmentBlocks and by DirBlocked on those
//      tables: random pairs around either box, grazes of the edges and a corner of +x (none of
//      which may be sure), pairs entering +x just under the lid's overhang at cosines on both sides
//      of BW_SWEEPDIR_MIN_COS, pairs entering under the slab, pairs entering through the sheet
//      (which the real rule does not block), and the bounds of the cosine, the eye distance and
//      the depth. Near the origin, near 16384u, and turned 0.3 rad about z; the planes are float,
//      as a BSP's (normals not of unit length off the axes).
//      #176, per cell: +y of the first box and +x (the sheet) and +z of the second (a block resting
//      on it) must be sure in part (cells of 0.98u here). The sheet's edges lie 0.0122u inside a
//      cell boundary (between SWEEPDIR_GROW and 1/64u from it): no entry within 1/64u of the sheet
//      may be sure, which fails when the covered test's cell planes are not moved out. The block's
//      +x edge lies 0.1u inside a cell boundary: no entry within 0.5u of it may be sure, and shallow
//      pairs from over the block entering there (probe in the block: not blocked by the real rule)
//      fail when the probe region's cell planes are not moved out. An entry 0.5e-6u inside a sure
//      cell of a hand-made tree must not be sure (BW_SWEEPDIR_EPS), 2e-6u inside must. DirBlocked's
//      fast path (BwSweepDirSure first) must answer as the real rule on every random pair.
//-----------------------------------------------------------------------------
struct SweepDirTestBox
{
	dvec3 lo, hi;			// along the box's axes, from its centre
	int contents;
	int nodraw;				// bit k: side k nodraw (k: +x -x +y -y +z -z)
};

static void TestSweepDir()
{
	Msg( "(i2) visibility: the candidate sweep's one-way filter (#141) against the real rule\n" );
	// the lump entries this test writes, put back at the end (the selftest runs without a map)
	const int NB = 7, NP = NB * 6 + 1;
	std::vector<dplane_t> keepPlanes( dplanes, dplanes + NP );
	std::vector<dbrush_t> keepBrushes( dbrushes, dbrushes + NB );
	std::vector<dbrushside_t> keepSides( dbrushsides, dbrushsides + NB * 6 );
	std::vector<dleaf_t> keepLeafs( dleafs, dleafs + 2 );
	const dnode_t keepNode = dnodes[0];
	const dmodel_t keepModel = dmodels[0];
	const int keepCounts[6] = { numplanes, numbrushes, numbrushsides, numnodes, numleafs, nummodels };
	const int texBase = texinfo.Count();
	texinfo_t ti;
	memset( &ti, 0, sizeof( ti ) );
	texinfo.AddToTail( ti );	// texBase: drawn
	ti.flags = SURF_NODRAW;
	texinfo.AddToTail( ti );	// texBase + 1: nodraw

	for ( int at = 0; at < 3; at++ )
	{
		const dvec3 c = at == 1 ? dvec3( 15000.5, -14000.25, 9000.125 ) : at == 2 ? dvec3( -6100.75, 5200.5, 300.25 ) : dvec3( 100, -50, 20 );
		const dvec3 h( 64, 32, 48 );
		// #176: the second box's cells are 62.752u / 64 = 0.9805u (the entry points' bounds,
		// +-31.375u, with 1e-3u of room); boundaries at -31.376 + 0.9805 k along +x's y and z, and at
		// 368.624 + 0.9805 k along +z's x
		const double SHEET_E = 15.688 - 0.0122, BLOCK_E = 399.9;
		const char *where = at == 1 ? "near 16384u" : at == 2 ? "turned 0.3 rad about z" : "near the origin";
		const double ang = at == 2 ? 0.3 : 0.0;
		const dvec3 axes[3] = { dvec3( (float)cos( ang ), (float)sin( ang ), 0 ), dvec3( (float)-sin( ang ), (float)cos( ang ), 0 ), dvec3( 0, 0, 1 ) };
		auto W = [&]( const dvec3 &l ) { return c + axes[0] * l.x + axes[1] * l.y + axes[2] * l.z; };
		const SweepDirTestBox boxes[NB] = {
			{ h * -1.0, h, CONTENTS_SOLID, 1 << 5 },																	// the one-way occluder
			{ dvec3( -h.x, -h.y, h.z ), dvec3( h.x + 0.5, h.y, h.z + 8 ), CONTENTS_SOLID, 0 },						// the lid
			{ dvec3( h.x + 0.2, -h.y * 0.5, -h.z * 0.5 ), dvec3( h.x + 0.6, h.y * 0.5, 0 ), CONTENTS_SOLID, 0 },		// the slab
			{ dvec3( -h.x * 0.5, h.y, -h.z * 0.5 ), dvec3( h.x * 0.5, h.y + 4, h.z * 0.5 ), CONTENTS_SOLID | CONTENTS_WINDOW, 0 },	// the window
			{ dvec3( 368, -32, -32 ), dvec3( 432, 32, 32 ), CONTENTS_SOLID, 1 << 5 },								// the second one-way box
			// the sheet on its +x side: its edges 0.0122u inside the cell boundaries at +-15.688 (see above)
			{ dvec3( 432, -SHEET_E, -SHEET_E ), dvec3( 432.004, SHEET_E, SHEET_E ), CONTENTS_SOLID, 1 << 0 },
			// the block resting on its +z side: its +x edge 0.1u inside the cell boundary at x = 400
			{ dvec3( 372, -20, 32 ), dvec3( BLOCK_E, 20, 40 ), CONTENTS_SOLID, 0 },
		};
		// the plane sgn * axes[a] . x = sgn * axes[a] . c + off, float as a BSP's
		auto setPlane = [&]( int i, int a, double sgn, double off ) {
			const dvec3 n = axes[a] * sgn;
			memset( &dplanes[i], 0, sizeof( dplanes[i] ) );
			dplanes[i].normal = Vector( (float)n.x, (float)n.y, (float)n.z );
			dplanes[i].dist = (float)( DDot( n, c ) + off );
		};
		for ( int b = 0; b < NB; b++ )
		{
			memset( &dbrushes[b], 0, sizeof( dbrushes[b] ) );
			dbrushes[b].firstside = b * 6;
			dbrushes[b].numsides = 6;
			dbrushes[b].contents = boxes[b].contents;
			for ( int k = 0; k < 6; k++ )
			{
				const int a = k / 2;
				setPlane( b * 6 + k, a, ( k & 1 ) ? -1.0 : 1.0, ( k & 1 ) ? -boxes[b].lo[a] : boxes[b].hi[a] );
				dbrushside_t &bs = dbrushsides[b * 6 + k];
				memset( &bs, 0, sizeof( bs ) );
				bs.planenum = (unsigned short)( b * 6 + k );
				bs.texinfo = (short)( texBase + ( ( boxes[b].nodraw >> k ) & 1 ) );
			}
		}
		// the leaves: one node, its plane 0.02u out from the box's -x side; beyond it (front) leaf 1,
		// no cluster (the void), behind it leaf 0, cluster 0
		setPlane( NP - 1, 0, -1.0, h.x + 0.02 );
		memset( &dnodes[0], 0, sizeof( dnodes[0] ) );
		dnodes[0].planenum = NP - 1;
		dnodes[0].children[0] = -2;
		dnodes[0].children[1] = -1;
		memset( &dleafs[0], 0, 2 * sizeof( dleafs[0] ) );
		dleafs[0].cluster = 0;
		dleafs[1].cluster = -1;
		dleafs[1].contents = CONTENTS_SOLID;
		memset( &dmodels[0], 0, sizeof( dmodels[0] ) );
		dmodels[0].headnode = 0;
		numplanes = NP;
		numbrushes = NB;
		numbrushsides = NB * 6;
		numnodes = 1;
		numleafs = 2;
		nummodels = MAX( nummodels, 1 );

		std::vector<int> all;
		for ( int b = 0; b < NB; b++ )
			all.push_back( b );
		BwSweepOneWay dir;
		std::vector<int> oneWay( 1, 0 );
		oneWay.push_back( 4 );
		const bool built = BwVis_SweepDirTestBegin( all, oneWay, dir );
		const bool six = dir.ofs.size() == 3 && dir.ofs[1] == 6 && dir.ofs[2] == 12 && dir.sure.size() == 12 && dir.cellOfs.size() == 12;
		int sureSide[2][6] = { { -1, -1, -1, -1, -1, -1 }, { -1, -1, -1, -1, -1, -1 } };
		int planeOf[2][6] = { { -1, -1, -1, -1, -1, -1 }, { -1, -1, -1, -1, -1, -1 } };
		for ( unsigned int q = 0; six && q < 12; q++ )
		{
			const dvec3 n( dir.planes[4 * q], dir.planes[4 * q + 1], dir.planes[4 * q + 2] );
			for ( int k = 0; k < 6; k++ )
			{
				if ( DDot( n, axes[k / 2] * ( ( k & 1 ) ? -1.0 : 1.0 ) ) > 0.999 )
				{
					sureSide[q / 6][k] = dir.sure[q];
					planeOf[q / 6][k] = (int)q;
				}
			}
		}
		const int *s0 = sureSide[0], *s1 = sureSide[1];
		const int A = BW_SWEEPDIR_SURE_SIDE, P = BW_SWEEPDIR_SURE_CELLS;
		Check( built && six && s0[0] == A && s0[1] == 0 && s0[2] == P && s0[3] == A && s0[4] == 0 && s0[5] == 0 && s1[0] == P && s1[1] == A &&
				   s1[2] == A && s1[3] == A && s1[4] == P && s1[5] == 0,
			   "%s: the host proves +x (clear but for the lid's overhang and the slab) and -y of the box sure (1), +y (window) in "
			   "part (2), not -x (void), +z (lid) or -z (nodraw): %d %d %d %d %d %d; of the second box -x, +y and -y sure, +x (the "
			   "sheet) and +z (the block) in part, not -z: %d %d %d %d %d %d",
			   where, s0[0], s0[1], s0[2], s0[3], s0[4], s0[5], s1[0], s1[1], s1[2], s1[3], s1[4], s1[5] );
		if ( !built || !six )
		{
			BwVis_SweepDirTestEnd();
			continue;
		}
		// one-way occluder o (0: the box, 1: the second box)
		auto isSure = [&]( const dvec3 &v, const dvec3 &p, int o ) {
			return BwSweepDirSure( v.x, v.y, v.z, p.x, p.y, p.z, dir.planes.data() + 4 * dir.ofs[o], dir.sure.data() + dir.ofs[o],
								   dir.cellOfs.data() + dir.ofs[o], dir.cells.data(), dir.ofs[o + 1] - dir.ofs[o] );
		};
		// the CPU's verdict on the pair, the eye v the viewer
		auto blocks = [&]( const dvec3 &v, const dvec3 &p, int o ) {
			return BwVis_SweepDirTestBlocks( v, p, o ) && BwVis_SweepDirTestBlocked( v, p );
		};
		unsigned int seed = 777u + at;
		auto frand = [&]() {
			seed = seed * 1664525u + 1013904223u;
			return ( seed >> 8 ) * ( 1.0 / 16777216.0 );
		};
		// random pairs: eyes around a box, samples in and around it, each pair tried on both occluders;
		// every fourth also through DirBlocked with and without its fast path
		int nSure[2] = { 0, 0 }, nBad[2] = { 0, 0 }, fastTried = 0, fastDiff = 0;
		for ( int i = 0; i < 500000; i++ )
		{
			const int around = i < 400000 ? 0 : 1;
			const dvec3 o = around ? dvec3( 400, 0, 0 ) : dvec3( 0, 0, 0 ), e = around ? dvec3( 32, 32, 32 ) : h;
			dvec3 v = W( o + dvec3( ( frand() - 0.5 ) * 8 * e.x, ( frand() - 0.5 ) * 8 * e.y, ( frand() - 0.5 ) * 8 * e.z ) );
			const dvec3 p = W( o + dvec3( ( frand() - 0.5 ) * 3 * e.x, ( frand() - 0.5 ) * 3 * e.y, ( frand() - 0.5 ) * 3 * e.z ) );
			v = dvec3( (float)v.x, (float)v.y, (float)v.z );	// an eye is a float sample
			if ( ( i & 3 ) == 0 )
			{
				fastTried++;
				fastDiff += BwVis_SweepDirTestBlocked( v, p, true ) != BwVis_SweepDirTestBlocked( v, p, false );
			}
			for ( int q = 0; q < 2; q++ )
			{
				if ( isSure( v, p, q ) )
				{
					nSure[q]++;
					nBad[q] += !blocks( v, p, q );
				}
			}
		}
		Check( nBad[0] == 0 && nBad[1] == 0 && nSure[0] > 10000 && nSure[1] > 10000, "%s: %d and %d random pairs called sure on the box "
			   "and the second box, every one blocked by DirSegmentBlocks and DirBlocked (%d and %d are not)", where, nSure[0], nSure[1],
			   nBad[0], nBad[1] );
		Check( fastDiff == 0 && fastTried > 100000, "%s: DirBlocked with its fast path answers as without it on %d random pairs (%d differ)",
			   where, fastTried, fastDiff );

		// 'shoot' enters side k (box-local) at y with cosine cs, the lateral part along 'lat', from
		// 'back' units away (the eye, float), ending 'deep' past y
		auto shoot = [&]( int k, const dvec3 &y, const dvec3 &lat, double cs, double back, double deep, dvec3 &v, dvec3 &p ) {
			dvec3 n( 0, 0, 0 );
			n[k / 2] = ( k & 1 ) ? -1.0 : 1.0;
			dvec3 u = n * -cs + lat * sqrt( MAX( 0.0, 1.0 - cs * cs ) );
			DNormalize( u );
			v = W( y - u * back );
			v = dvec3( (float)v.x, (float)v.y, (float)v.z );
			p = W( y + u * deep );
		};
		const dvec3 latY( 0, 1, 0 ), latZ( 0, 0, 1 ), latYZ( 0, 0.7071067811865476, 0.7071067811865476 );
		// grazes of side +x: entry points e from its +y edge and from its +y +z corner (under the lid)
		int edgeSure = 0, edgeTried = 0, edgeBad = 0;
		for ( int i = 0; i < 2000; i++ )
		{
			const double e = BW_SWEEPDIR_INSET * frand() * 0.99;
			const double cs = 0.2 + 0.8 * frand();
			dvec3 v, p;
			shoot( 0, dvec3( h.x, h.y - e, ( frand() - 0.5 ) * h.z ), ( i & 1 ) ? latY : latY * -1.0, cs, 10 + 50 * frand(), 20, v, p );
			edgeTried++;
			if ( isSure( v, p, 0 ) )
				edgeSure++, edgeBad += !blocks( v, p, 0 );
			shoot( 0, dvec3( h.x, h.y - e, h.z - e ), ( i & 1 ) ? latYZ : latYZ * -1.0, cs, 10 + 50 * frand(), 20, v, p );
			edgeTried++;
			if ( isSure( v, p, 0 ) )
				edgeSure++, edgeBad += !blocks( v, p, 0 );
		}
		Check( edgeSure == 0 && edgeBad == 0, "%s: %d pairs entering within BW_SWEEPDIR_INSET of an edge or a corner of the side: none "
			   "sure (%d are, %d of them not blocked)", where, edgeTried, edgeSure, edgeBad );
		// pairs from above entering +x 0.625 .. 0.75u under its top edge, where the lid overhangs it by
		// 0.5u: below BW_SWEEPDIR_MIN_COS the probe OCC_SHRINK / c back lands in the lid
		int lidSure = 0, lidBad = 0, lidShallow = 0;
		for ( int i = 0; i < 4000; i++ )
		{
			const double e = BW_SWEEPDIR_INSET + 0.125 * frand();
			const double cs = 0.02 + 0.18 * frand();
			dvec3 v, p;
			shoot( 0, dvec3( h.x, ( frand() - 0.5 ) * ( 2 * h.y - 4 ), h.z - e ), latZ * -1.0, cs, 10 + 50 * frand(), 20, v, p );
			if ( isSure( v, p, 0 ) )
			{
				lidSure++;
				// the eye is rounded to float: its true cosine can lie 1e-4 off the one it was aimed at
				lidShallow += cs < BW_SWEEPDIR_MIN_COS * 0.99;
				lidBad += !blocks( v, p, 0 );
			}
		}
		Check( lidBad == 0 && lidShallow == 0 && lidSure > 1000, "%s: pairs entering +x just under the lid's overhang at cosines "
			   "0.02 .. 0.2: %d sure, none aimed 1%% under BW_SWEEPDIR_MIN_COS (%d), every one blocked (%d are not)", where, lidSure, lidShallow,
			   lidBad );
		// pairs entering +x under the slab (0.2 .. 0.6u out), steep enough that a point 1u back lies in it
		int slabSure = 0, slabBad = 0;
		for ( int i = 0; i < 4000; i++ )
		{
			const double cs = 0.25 + 0.3 * frand();
			const double a = 6.283185307179586 * frand();
			dvec3 v, p;
			shoot( 0, dvec3( h.x, ( frand() - 0.5 ) * ( h.y - 4 ), -h.z * 0.5 + 2 + ( h.z * 0.5 - 4 ) * frand() ),
				   dvec3( 0, cos( a ), sin( a ) ), cs, 10 + 50 * frand(), 20, v, p );
			if ( isSure( v, p, 0 ) )
				slabSure++, slabBad += !blocks( v, p, 0 );
		}
		Check( slabBad == 0 && slabSure > 1000, "%s: pairs entering +x under the slab: %d sure, every one blocked (%d are not)", where,
			   slabSure, slabBad );
		// pairs entering the second box's +x side through the sheet: its outer side is nodraw, so the
		// real rule does not block them, and the host must not have called the side sure
		int sheetSure = 0, sheetBlocked = 0;
		for ( int i = 0; i < 2000; i++ )
		{
			const double a = 6.283185307179586 * frand();
			dvec3 v, p;
			shoot( 0, dvec3( 432.004, ( frand() - 0.5 ) * 30, ( frand() - 0.5 ) * 30 ), dvec3( 0, cos( a ), sin( a ) ), 0.1 + 0.9 * frand(),
				   10 + 50 * frand(), 20, v, p );
			sheetSure += isSure( v, p, 1 );
			sheetBlocked += blocks( v, p, 1 );
		}
		Check( sheetSure == 0 && sheetBlocked == 0, "%s: 2000 pairs entering the second box through the sheet: none blocked by the "
			   "real rule (%d are), none sure (%d are)", where, sheetBlocked, sheetSure );
		// #176: the second box's +x in part. Entries within 1/64u outside the sheet's +y and -z edges
		// (the covered test's margin), at any slope: none sure. Entries 2u and more out: some sure,
		// every one blocked.
		int marginSure = 0, farSure = 0, farBad = 0;
		for ( int i = 0; i < 4000; i++ )
		{
			const double a = 6.283185307179586 * frand();
			const double d = ( 1.0 / 64.0 ) * frand();
			const double t = ( frand() - 0.5 ) * 2 * ( SHEET_E - 1 );
			const double cs = 0.1 + 0.9 * frand(), back = 10 + 50 * frand();
			dvec3 v, p;
			shoot( 0, ( i & 1 ) ? dvec3( 432, SHEET_E + d, t ) : dvec3( 432, t, -SHEET_E - d ), dvec3( 0, cos( a ), sin( a ) ), cs, back, 20, v, p );
			marginSure += isSure( v, p, 1 );
			const double f = SHEET_E + 2 + ( 31 - SHEET_E - 2 ) * frand();
			shoot( 0, ( i & 1 ) ? dvec3( 432, f, t ) : dvec3( 432, t, -f ), dvec3( 0, cos( a ), sin( a ) ), cs, back, 20, v, p );
			if ( isSure( v, p, 1 ) )
				farSure++, farBad += !blocks( v, p, 1 );
		}
		Check( marginSure == 0 && farSure > 1000 && farBad == 0, "%s: the second box's +x in part: of 4000 pairs entering within 1/64u "
			   "outside the sheet none sure (%d are); of 4000 entering 2u and more out %d sure, every one blocked (%d are not)", where,
			   marginSure, farSure, farBad );
		// #176: the second box's +z in part. Shallow pairs from over the block (cosine just over
		// BW_SWEEPDIR_MIN_COS .. 0.3, heading +x) entering 0.1 .. 0.45u past its +x edge: for many the
		// probe lands in the block (the real rule does not block them); none may be sure. Entries 1.5u
		// and more past it: some sure, every one blocked.
		int probeSure = 0, probeOpen = 0, blockFar = 0, blockBad = 0;
		for ( int i = 0; i < 4000; i++ )
		{
			const double d = 0.1 + 0.35 * frand();
			const double cs = BW_SWEEPDIR_MIN_COS * 1.05 + ( 0.3 - BW_SWEEPDIR_MIN_COS * 1.05 ) * frand();
			const double yy = ( frand() - 0.5 ) * 36;
			dvec3 v, p;
			shoot( 4, dvec3( BLOCK_E + d, yy, 32 ), dvec3( 1, 0, 0 ), cs, 10 + 50 * frand(), 20, v, p );
			probeSure += isSure( v, p, 1 );
			probeOpen += !blocks( v, p, 1 );
			const double a = 6.283185307179586 * frand();
			shoot( 4, dvec3( BLOCK_E + 1.5 + ( 431 - BLOCK_E - 1.5 ) * frand(), ( frand() - 0.5 ) * 60, 32 ), dvec3( cos( a ), sin( a ), 0 ),
				   0.1 + 0.9 * frand(), 10 + 50 * frand(), 20, v, p );
			if ( isSure( v, p, 1 ) )
				blockFar++, blockBad += !blocks( v, p, 1 );
		}
		Check( probeSure == 0 && probeOpen > 500 && blockFar > 1000 && blockBad == 0, "%s: the second box's +z in part: of 4000 shallow "
			   "pairs entering 0.1 .. 0.45u past the block %d not blocked by the real rule, none sure (%d are); of 4000 entering 1.5u and "
			   "more past it %d sure, every one blocked (%d are not)", where, probeOpen, probeSure, blockFar, blockBad );
		// #176: BW_SWEEPDIR_EPS on the cells: +x of the box through a hand-made tree, two cells cut along
		// U just below the entry point, the upper one sure
		{
			dvec3 v, p;
			shoot( 0, dvec3( h.x, 0, 0 ), latZ, 0.8, 20, 20, v, p );
			const int kx = planeOf[0][0];
			const double *pl = &dir.planes[4 * ( kx < 0 ? 0 : kx )];	// kx < 0 fails the check below
			const dvec3 d = p - v;
			const double tE = ( pl[3] + BW_SWEEPDIR_SHRINK - ( pl[0] * v.x + pl[1] * v.y + pl[2] * v.z ) ) / ( pl[0] * d.x + pl[1] * d.y + pl[2] * d.z );
			const dvec3 y( v.x + d.x * tE, v.y + d.y * tE, v.z + d.z * tE );	// the entry as BwSweepDirSure has it
			const dvec3 U = axes[2], V = axes[1] * -1.0;
			const double a0 = U.x * y.x + U.y * y.y + U.z * y.z, b0 = V.x * y.x + V.y * y.y + V.z * y.z;
			auto throughCut = [&]( double below ) {
				BwSweepOneWay cut = dir;
				const double s = a0 - below;
				const double t[24] = { U.x, U.y, U.z, V.x, V.y, V.z, a0 - 10, a0 + 10, b0 - 10, b0 + 10, 2, 1,
									   a0 - 10, s, b0 - 10, b0 + 10, 0, 0, s, a0 + 10, b0 - 10, b0 + 10, 0, 1 };
				cut.sure[kx] = BW_SWEEPDIR_SURE_CELLS;
				cut.cellOfs[kx] = (unsigned int)cut.cells.size();
				cut.cells.insert( cut.cells.end(), t, t + 24 );
				return BwSweepDirSure( v.x, v.y, v.z, p.x, p.y, p.z, cut.planes.data() + 4 * cut.ofs[0], cut.sure.data() + cut.ofs[0],
									   cut.cellOfs.data() + cut.ofs[0], cut.cells.data(), cut.ofs[1] - cut.ofs[0] );
			};
			const bool whole = kx >= 0 && isSure( v, p, 0 );
			const bool inEps = kx >= 0 && !throughCut( 0.5e-6 ), past = kx >= 0 && throughCut( 2e-6 );
			Check( whole && inEps && past, "%s: an entry of +x (sure as a whole: %d) 0.5e-6u inside a hand-made sure cell is not sure "
				   "(%d), 2e-6u inside is (%d)", where, (int)whole, (int)inEps, (int)past );
		}
		// the bounds, at the centre of +x and of -y
		const dvec3 side0( h.x, 0, 0 );
		dvec3 v, p;
		shoot( 0, side0, latZ, BW_SWEEPDIR_MIN_COS * 0.99, 20, 20, v, p );
		const bool shallowOut = !isSure( v, p, 0 );
		shoot( 0, side0, latZ, BW_SWEEPDIR_MIN_COS * 1.05, 20, 20, v, p );
		const bool shallowIn = isSure( v, p, 0 ) && blocks( v, p, 0 );
		Check( shallowOut && shallowIn, "%s: the side's centre at a cosine just under BW_SWEEPDIR_MIN_COS is not sure (%d), just "
			   "over it is and is blocked (%d)", where, (int)shallowOut, (int)shallowIn );
		shoot( 0, side0, latZ, 0.8, BW_SWEEPDIR_MIN_DIST * 0.99, 20, v, p );
		const bool nearOut = !isSure( v, p, 0 );
		shoot( 0, side0, latZ, 0.8, BW_SWEEPDIR_MIN_DIST * 1.01 + 1e-3, 20, v, p );
		const bool nearIn = isSure( v, p, 0 ) && blocks( v, p, 0 );
		Check( nearOut && nearIn, "%s: an eye just inside BW_SWEEPDIR_MIN_DIST of the entry is not sure (%d), just outside is and "
			   "is blocked (%d)", where, (int)nearOut, (int)nearIn );
		// the filter's two crossing points end OCC_SHRINK / c + 2e-3 past the entry
		shoot( 0, side0, latZ, 1.0, 20, OCC_SHRINK + 1.5e-3, v, p );
		const bool shortOut = !isSure( v, p, 0 );
		shoot( 0, side0, latZ, 1.0, 20, OCC_SHRINK + 2.5e-3, v, p );
		const bool shortIn = isSure( v, p, 0 ) && blocks( v, p, 0 );
		Check( shortOut && shortIn, "%s: a segment ending 1.5e-3u past the shrunk side is not sure (%d), 2.5e-3u past it is and is "
			   "blocked (%d)", where, (int)shortOut, (int)shortIn );
		shoot( 5, dvec3( 0, 0, -h.z ), latY, 0.9, 20, 20, v, p );
		const bool notSure = !isSure( v, p, 0 ) && !blocks( v, p, 0 );
		shoot( 3, dvec3( 0, -h.y, 0 ), latZ, 0.9, 20, 20, v, p );
		const bool otherSure = isSure( v, p, 0 ) && blocks( v, p, 0 );
		Check( notSure && otherSure, "%s: a pair entering through the nodraw side is neither sure nor blocked (%d); one through the "
			   "centre of -y is sure and blocked (%d)", where, (int)notSure, (int)otherSure );
		BwVis_SweepDirTestEnd();
	}

	std::copy( keepPlanes.begin(), keepPlanes.end(), dplanes );
	std::copy( keepBrushes.begin(), keepBrushes.end(), dbrushes );
	std::copy( keepSides.begin(), keepSides.end(), dbrushsides );
	std::copy( keepLeafs.begin(), keepLeafs.end(), dleafs );
	dnodes[0] = keepNode;
	dmodels[0] = keepModel;
	numplanes = keepCounts[0];
	numbrushes = keepCounts[1];
	numbrushsides = keepCounts[2];
	numnodes = keepCounts[3];
	numleafs = keepCounts[4];
	nummodels = keepCounts[5];
	texinfo.RemoveMultiple( texBase, 2 );
}

//-----------------------------------------------------------------------------
// (i) Tier B's GPU segments against the CPU: the face and mirror passes launch a
//     straight segment as a zero-gravity arc of the arc kernel over BW_MESH_VIS,
//     the shrunk occluders as triangles. Two boxes stand in for the occluders.
//-----------------------------------------------------------------------------
static bool CpuSegmentBlocked( const std::vector< std::vector<DPlane> > &occ, const dvec3 &a, const dvec3 &b )
{
	for ( size_t o = 0; o < occ.size(); o++ )
	{
		if ( SegmentCrossesConvex( a, b, occ[o].data(), (int)occ[o].size() ) )
			return true;
	}
	return false;
}

// BwOptix_SweepEyes' fill from a vector of dvec3 (ctx): the xyz of eyes [first, first + count) as floats.
static void SweepFillEyes( void *ctx, size_t first, size_t count, float *out )
{
	const std::vector<dvec3> &e = *(const std::vector<dvec3> *)ctx;
	for ( size_t k = 0; k < count; k++ )
	{
		out[3 * k] = (float)e[first + k].x;
		out[3 * k + 1] = (float)e[first + k].y;
		out[3 * k + 2] = (float)e[first + k].z;
	}
}

// The sight mesh (BW_MESH_VIS) of convex occluders: their hulls' triangles.
static bool BuildVisMesh( const std::vector< std::vector<DPlane> > &occ )
{
	std::vector<float> mv;
	std::vector<unsigned int> mt;
	for ( size_t o = 0; o < occ.size(); o++ )
	{
		ConvexShape cs;
		if ( !ConvexFromPlanes( occ[o].data(), (int)occ[o].size(), cs ) )
			return false;
		const unsigned int base = (unsigned int)( mv.size() / 3 );
		for ( size_t k = 0; k < cs.verts.size(); k++ )
		{
			mv.push_back( (float)cs.verts[k].x );
			mv.push_back( (float)cs.verts[k].y );
			mv.push_back( (float)cs.verts[k].z );
		}
		for ( size_t f = 0; f < cs.faces.size(); f++ )
		{
			for ( size_t k = 1; k + 1 < cs.faces[f].size(); k++ )
			{
				mt.push_back( base + cs.faces[f][0] );
				mt.push_back( base + cs.faces[f][k] );
				mt.push_back( base + cs.faces[f][k + 1] );
			}
		}
	}
	return BwOptix_BuildMesh( BW_MESH_VIS, mv, mt );
}

// i3, #196: a face that exactly one eye sees through exactly one sample. A wall (x 0 to 1) with a
// 0.5u square hole about y = z = 0; 200 face samples 4u apart on the plane x = 50, facing the eyes;
// eyes on the plane x = -50: one at y = z = 0, which sees the sample at y = z = 0 through the hole and
// no other, and 18 more whose y is 2 mod 4 off the hole's, so that the hole's footprint on the face
// (about 0.5u either side of where their line through it lands) holds no sample: they see nothing.
// Before #196 the confirmation paired each eye with 24 of the 200 samples, picked by a hash of the
// eye's rank, and could miss the one clear pair. Now the walk ConfirmPairs makes (BwVis_ConfirmEach)
// must hand out every eye x sample pair exactly once and find exactly that pair on the CPU, and the
// sweep kernel, launched over both parts of the confirmation order as SweepChunk launches it, must list
// exactly it. The pair's sample is not in the order's first part (VIS_CONFIRM_FIRST spread picks), so
// a walk or a kernel that stops after the first part misses it too.
static void TestSweepPinhole( unsigned long long key )
{
	std::vector< std::vector<DPlane> > wall( 4 );
	const double h = 0.25, big = 100;
	VisBoxPlanes( dvec3( 0, -big, -big ), dvec3( 1, -h, big ), wall[0] );
	VisBoxPlanes( dvec3( 0, h, -big ), dvec3( 1, big, big ), wall[1] );
	VisBoxPlanes( dvec3( 0, -h, -big ), dvec3( 1, h, -h ), wall[2] );
	VisBoxPlanes( dvec3( 0, -h, h ), dvec3( 1, h, big ), wall[3] );
	if ( !BuildVisMesh( wall ) )
	{
		Check( false, "sweep kernel pinhole: the wall's sight mesh builds on the GPU" );
		return;
	}
	std::vector<dvec3> sp, sn;
	size_t pin = 0;
	for ( int i = 0; i < 20; i++ )
	{
		for ( int j = 0; j < 10; j++ )
		{
			const dvec3 p( 50, 4.0 * ( i - 10 ), 4.0 * ( j - 5 ) );
			if ( p.y == 0 && p.z == 0 )
				pin = sp.size();
			sp.push_back( p );
			sn.push_back( dvec3( -1, 0, 0 ) );
		}
	}
	std::vector<dvec3> eyes;
	size_t pinEye = 0;
	static const double offY[6] = { -10, -6, -2, 2, 6, 10 };
	for ( int a = 0; a < 6; a++ )
	{
		for ( int b = -1; b <= 1; b++ )
		{
			if ( a == 3 && b == 0 )
			{
				pinEye = eyes.size();
				eyes.push_back( dvec3( -50, 0, 0 ) );
			}
			eyes.push_back( dvec3( -50, offY[a], 4.0 * b ) );
		}
	}
	const size_t nS = sp.size(), nE = eyes.size();
	std::vector<int> order;
	size_t first = 0;
	BwVis_ConfirmOrder( nS, order, first );
	const size_t pinPlace = std::find( order.begin(), order.end(), (int)pin ) - order.begin();
	// the CPU: every pair the walk hands out, each counted, its clear ones as eye * nS + sample
	std::vector<unsigned char> handed( nE * nS, 0 );
	bool twice = false;
	std::vector<unsigned long long> cpuPairs;
	BwVis_ConfirmEach(
		nE, order.data(), first, nS,
		[&]( size_t i, size_t k ) -> bool {
			unsigned char &v = handed[i * nS + k];
			twice = twice || v != 0;
			v = 1;
			if ( DDot( eyes[i] - sp[k], sn[k] ) > 0 && !CpuSegmentBlocked( wall, sp[k], eyes[i] ) )
				cpuPairs.push_back( (unsigned long long)i * nS + k );
			return false;
		},
		[]() { return false; } );
	const bool every = !twice && std::find( handed.begin(), handed.end(), 0 ) == handed.end();
	const std::vector<unsigned long long> want( 1, (unsigned long long)pinEye * nS + pin );
	Check( every && pinPlace >= first && pinPlace < nS,
		   "sweep kernel pinhole: the confirmation walk hands out every one of the %d x %d pairs exactly once (the pinhole "
		   "sample at place %d of the order, past its first part of %d)", (int)nE, (int)nS, (int)pinPlace, (int)first );
	Check( cpuPairs == want, "sweep kernel pinhole: the CPU finds exactly the one clear pair, eye %d with sample %d (%d found)",
		   (int)pinEye, (int)pin, (int)cpuPairs.size() );
	// the kernel: the samples in the order, every eye in one launch per part, listing
	std::vector<double> samp;
	for ( size_t j = 0; j < nS; j++ )
	{
		const dvec3 &p = sp[order[j]], &n = sn[order[j]];
		double v[6] = { p.x, p.y, p.z, n.x, n.y, n.z };
		samp.insert( samp.end(), v, v + 6 );
	}
	std::vector<unsigned int> idx( nE );
	for ( size_t i = 0; i < nE; i++ )
		idx[i] = (unsigned int)i;
	bool ok = BwOptix_SweepEyes( nE, SweepFillEyes, (void *)&eyes ) && BwOptix_SweepSamples( 0, samp.data(), (unsigned int)nS );
	bool anyClear = false;
	std::vector<unsigned long long> gpuPairs, listed;
	for ( int part = 0; part < 2 && ok; part++ )
	{
		const unsigned int r0 = part ? (unsigned int)first : 0, r1 = part ? (unsigned int)nS : (unsigned int)first;
		bool clear = false, overflow = true;
		ok = BwOptix_SweepTrace( 0, idx.data(), (unsigned int)nE, r0, r1 - r0, false, key, clear, &listed, &overflow ) && !overflow;
		anyClear = anyClear || clear;
		for ( size_t q = 0; ok && q < listed.size(); q++ )
			gpuPairs.push_back( ( listed[q] / ( r1 - r0 ) ) * nS + (unsigned long long)order[r0 + listed[q] % ( r1 - r0 )] );
	}
	std::sort( gpuPairs.begin(), gpuPairs.end() );
	Check( ok && anyClear && gpuPairs == want, "sweep kernel pinhole: the kernel lists exactly the one clear pair (%d listed)",
		   (int)gpuPairs.size() );
	BwOptix_SweepFree();
}

// i3, #176: stage D's slot, with its own eyes and the face's samples twice (the confirmation order,
// then a tile order), launched through the production loop (BwVis_SweepRange) with launches small enough
// to cut both the places and the eyes. 'eyes', 'sp', 'sn': the i3 scene's; 'order' its confirmation order;
// 'cpuPairs' its clear pairs as eye * samples + sample. Entered with a block holding the eyes in reverse
// (eye i of the block is another one), so a launch that took the block's eyes lists other pairs.
static void TestSweepSlot( const std::vector<dvec3> &eyes, const std::vector<dvec3> &sp, const std::vector<dvec3> &sn,
						   const std::vector<int> &order, const std::vector<unsigned long long> &cpuPairs, unsigned long long key )
{
	const size_t nS = sp.size(), nE = eyes.size(), MAX_PAIRS = 12;
	std::vector<FaceSample> samples( nS );
	// a tile order that is not the confirmation order: by 4u cells of x
	std::vector< std::pair<long long, int> > tiles;
	for ( size_t k = 0; k < nS; k++ )
	{
		samples[k].p = sp[k];
		samples[k].n = sn[k];
		tiles.push_back( std::make_pair( (long long)floor( sp[k].x / 4 ), (int)k ) );
	}
	std::sort( tiles.begin(), tiles.end() );
	std::vector<double> host;
	BwVis_SweepSlotSamples( samples, order, tiles, host );
	std::vector<float> xyz( nE * 3 );
	SweepFillEyes( (void *)&eyes, 0, nE, xyz.data() );
	auto upload = [&]( bool own ) {
		return BwOptix_SweepSamples( 1, host.data(), (unsigned int)( host.size() / 6 ) ) &&
			   ( !own || BwOptix_SweepSlotEyes( 1, xyz.data(), (unsigned int)nE ) );
	};
	// the listed pairs of the places [j0, j1) with the eyes idx, as eye * nS + sample; false when a launch
	// failed, a pair was launched twice or never, a pair outside the launch was listed, or the range was not
	// cut both in its places and in its eyes
	auto range = [&]( const std::vector<unsigned int> &idx, size_t j0, size_t j1, std::vector<unsigned long long> &out ) {
		std::vector<int> made( idx.size() * ( j1 - j0 ), 0 );
		std::vector<unsigned long long> listed;
		bool sound = true, cutPlaces = false, cutEyes = false;
		const int ran = BwVis_SweepRange( 0, 1, idx.data(), idx.size(), j0, j1, MAX_PAIRS, false, key, &listed,
			[&]( const BwSweepLaunch &l ) {
				cutPlaces = cutPlaces || l.places < j1 - j0;
				cutEyes = cutEyes || l.eyes < idx.size();
				sound = sound && !l.overflow && l.clear == !listed.empty() && l.eyes * l.places <= MAX_PAIRS &&
						l.at + l.eyes <= idx.size() && l.place >= j0 && l.place + l.places <= j1;
				for ( size_t i = 0; sound && i < l.eyes; i++ )
				{
					for ( size_t p = 0; p < l.places; p++ )
						made[( l.at + i ) * ( j1 - j0 ) + ( l.place - j0 ) + p]++;
				}
				for ( size_t q = 0; sound && q < listed.size(); q++ )
				{
					size_t i, p;
					l.Decode( listed[q], i, p );
					sound = i >= l.at && i < l.at + l.eyes && p >= l.place && p < l.place + l.places;
					if ( sound )
						out.push_back( (unsigned long long)idx[i] * nS + (unsigned long long)BwVis_SweepPlaceSample( p, order, tiles ) );
				}
				return false;
			} );
		return ran == BW_SWEEP_ALL && sound && cutPlaces && cutEyes &&
			   std::count( made.begin(), made.end(), 1 ) == (ptrdiff_t)made.size();
	};
	std::vector<unsigned int> all;
	for ( size_t i = 0; i < nE; i++ )
		all.push_back( (unsigned int)i );
	const size_t first = MIN( (size_t)VIS_CONFIRM_FIRST, nS );
	std::vector<unsigned long long> got;
	// the whole confirmation: both parts of the order, every eye
	auto confirmation = [&]() {
		got.clear();
		const bool ok = range( all, 0, first, got ) && range( all, first, nS, got );
		std::sort( got.begin(), got.end() );
		return ok;
	};
	bool ok = upload( true ) && confirmation();
	Check( ok && got == cpuPairs, "sweep slot: its own eyes, the block holding them in reverse: every pair of the confirmation "
		   "launched once, the listed ones exactly the CPU's (%d listed, %d on the CPU)", (int)got.size(), (int)cpuPairs.size() );
	// a binned tile: tiles[a, b) of the tile order with two eyes in three
	const size_t a = 3, b = 31;
	std::vector<unsigned int> some;
	for ( size_t i = 0; i < nE; i++ )
	{
		if ( i % 3 )
			some.push_back( (unsigned int)i );
	}
	std::vector<unsigned long long> want;
	for ( size_t q = 0; q < cpuPairs.size(); q++ )
	{
		const size_t eye = (size_t)( cpuPairs[q] / nS ), sample = (size_t)( cpuPairs[q] % nS );
		for ( size_t k = a; k < b && eye % 3; k++ )
		{
			if ( (size_t)tiles[k].second == sample )
				want.push_back( cpuPairs[q] );
		}
	}
	got.clear();
	ok = upload( true ) && range( some, BwVis_SweepTilePlace( nS, a ), BwVis_SweepTilePlace( nS, b ), got );
	std::sort( got.begin(), got.end() );
	Check( ok && !want.empty() && got == want, "sweep slot: a tile's places (tile order %d to %d) with %d of the eyes: every pair "
		   "launched once, the listed ones exactly the CPU's (%d listed, %d on the CPU)", (int)a, (int)b, (int)some.size(),
		   (int)got.size(), (int)want.size() );
	// stage D's first batch has no block at all
	BwOptix_SweepFree();
	ok = upload( true ) && confirmation();
	Check( ok && got == cpuPairs, "sweep slot: its own eyes and no block: the listed pairs exactly the CPU's (%d listed, %d on "
		   "the CPU)", (int)got.size(), (int)cpuPairs.size() );
	// the candidate sweep reuses the slot: new samples put it back on the block's eyes (in reverse here)
	std::vector<dvec3> rev( eyes.rbegin(), eyes.rend() );
	ok = BwOptix_SweepEyes( nE, SweepFillEyes, (void *)&rev ) && upload( false ) && confirmation();
	for ( size_t q = 0; q < got.size(); q++ )
		got[q] = ( nE - 1 - got[q] / nS ) * nS + got[q] % nS;
	std::sort( got.begin(), got.end() );
	Check( ok && got == cpuPairs, "sweep slot: new samples put it back on the block's eyes (%d listed, %d on the CPU)",
		   (int)got.size(), (int)cpuPairs.size() );
}

static void TestVisGpu()
{
	Msg( "(i) visibility: GPU segments against the CPU\n" );
	const float g = 600.0f;
	// the encoding, which needs no GPU: the arc's height at t is oz + vz t - g0 t^2 / 2 with g0 =
	// g + dg0 = 0, so t = 0 and t = 1 are the two ends exactly and nothing curves in between
	{
		BwArc arc;
		dvec3 a( 12.5, -3.25, 40 ), b( -60, 77.125, 5.5 );
		BwVis_EncodeSegment( arc, a, b, g );
		const float g0 = g + arc.dg0;
		const float half = 0.5f;
		float zmid = arc.oz + arc.vz * half - 0.5f * g0 * half * half;
		Check( arc.ox == (float)a.x && arc.oy == (float)a.y && arc.oz == (float)a.z && arc.vx == (float)( b.x - a.x ) &&
				   arc.vy == (float)( b.y - a.y ) && arc.vz == (float)( b.z - a.z ) && g0 == 0.0f && arc.tEnd == 1.0f &&
				   arc.nSeg[0] == 1 && arc.nSeg[1] == 0 && arc.tKick == 0.0f && arc.mesh == BW_MESH_VIS &&
				   zmid == (float)( ( a.z + b.z ) * 0.5 ),
			   "a straight segment encodes as a zero-gravity arc of one chord on the sight mesh (mid height %g)", zmid );
	}

	if ( !BwOptix_Init() )
	{
		Msg( "  (GPU segment checks skipped: no CUDA device / OptiX)\n" );
		s_bVisGpuSkipped = true;
		return;
	}
	// every check from here on exists only with a GPU (#44)
	int before = s_nChecks;
	TestVisGpuDevice( g );
	s_nGpuChecks += s_nChecks - before;
}

// The device half of TestVisGpu: known-answer segments, the sweep kernel and the seam scene on the GPU.
static void TestVisGpuDevice( const float g )
{
	std::vector< std::vector<DPlane> > occ( 2 );
	VisBoxPlanes( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), occ[0] );
	VisBoxPlanes( dvec3( 40, -20, 0 ), dvec3( 60, 20, 30 ), occ[1] );
	std::vector<float> mv;
	std::vector<unsigned int> mt;
	for ( size_t o = 0; o < occ.size(); o++ )
	{
		ConvexShape cs;
		if ( !ConvexFromPlanes( occ[o].data(), (int)occ[o].size(), cs ) )
			continue;
		unsigned int base = (unsigned int)( mv.size() / 3 );
		for ( size_t k = 0; k < cs.verts.size(); k++ )
		{
			mv.push_back( (float)cs.verts[k].x );
			mv.push_back( (float)cs.verts[k].y );
			mv.push_back( (float)cs.verts[k].z );
		}
		for ( size_t f = 0; f < cs.faces.size(); f++ )
		{
			for ( size_t k = 1; k + 1 < cs.faces[f].size(); k++ )
			{
				mt.push_back( base + cs.faces[f][0] );
				mt.push_back( base + cs.faces[f][k] );
				mt.push_back( base + cs.faces[f][k + 1] );
			}
		}
	}
	if ( !BwOptix_BuildMesh( BW_MESH_VIS, mv, mt ) )
	{
		BwOptix_Shutdown();
		Check( false, "the sight mesh of two boxes builds on the GPU" );
		return;
	}

	// i1: known answers, each also compared with the CPU (SegmentCrossesConvex, what bw_vis traces on
	// -cpuvis). A segment that touches a surface exactly is free on the CPU, but the GPU decides it in
	// float along the triangle edges it meets, so those are only reported (below); the touching cases
	// asserted are the closest the passes get: FACE_LIFT (1/256u) off the surface, outside and inside.
	// Every coordinate is exact in float, so a disagreement is the encoding or the mesh, not rounding.
	const double lift = 1.0 / 256.0;
	struct Case
	{
		const char *what;
		dvec3 a, b;
		int want;		// 1 blocked, 0 clear
	};
	const Case cases[] = {
		{ "above both boxes",                   dvec3( -20, 5, 50 ),         dvec3( 80, 5, 50 ),          0 },
		{ "beside the first box (y 12)",        dvec3( -5, 12, 5 ),          dvec3( 15, 12, 5 ),          0 },
		{ "through the first box",              dvec3( -5, 5, 5 ),           dvec3( 15, 5, 5 ),           1 },
		{ "diagonally through the second",      dvec3( 30, -30, 15 ),        dvec3( 70, 30, 15 ),         1 },
		{ "through both boxes",                 dvec3( -5, 5, 5 ),           dvec3( 70, 5, 5 ),           1 },
		{ "from inside a box to outside",       dvec3( 5, 5, 5 ),            dvec3( 5, 5, 20 ),           1 },
		{ "along the top, 1/256u above",        dvec3( -5, 5, 10 + lift ),   dvec3( 15, 5, 10 + lift ),   0 },
		{ "along a side, 1/256u off",           dvec3( -5, 10 + lift, 5 ),   dvec3( 15, 10 + lift, 5 ),   0 },
		{ "along an edge, 1/256u off both",     dvec3( -5, 10 + lift, 10 + lift ), dvec3( 15, 10 + lift, 10 + lift ), 0 },
		{ "ending 1/256u short of a face",      dvec3( -5, 5, 5 ),           dvec3( -lift, 5, 5 ),        0 },
		{ "along the top, 1/256u inside it",    dvec3( -5, 5, 10 - lift ),   dvec3( 15, 5, 10 - lift ),   1 },
		{ "ending 1/256u inside a face",        dvec3( -5, 5, 5 ),           dvec3( lift, 5, 5 ),         1 },
	};
	// exact touches: along a face, along the top, along an edge, ending on a face; clear on the CPU
	const Case touches[] = {
		{ "along a side (y = 10)",              dvec3( -5, 10, 5 ),          dvec3( 15, 10, 5 ),          0 },
		{ "along the top (z = 10)",             dvec3( -5, 5, 10 ),          dvec3( 15, 5, 10 ),          0 },
		{ "along an edge (y = 10, z = 10)",     dvec3( -5, 10, 10 ),         dvec3( 15, 10, 10 ),         0 },
		{ "ending on a face (x = 0)",           dvec3( -5, 5, 5 ),           dvec3( 0, 5, 5 ),            0 },
	};
	std::vector<VisSegment> segs;
	for ( size_t i = 0; i < ARRAYSIZE( cases ); i++ )
	{
		VisSegment s = { cases[i].a, cases[i].b };
		segs.push_back( s );
	}
	for ( size_t i = 0; i < ARRAYSIZE( touches ); i++ )
	{
		VisSegment s = { touches[i].a, touches[i].b };
		segs.push_back( s );
	}
	std::vector<unsigned char> gpu;
	bool launched = BwVis_TraceSegmentsGpu( segs, g, gpu ) && gpu.size() == segs.size();
	Check( launched, "the known-answer segments launch on the GPU" );
	for ( size_t i = 0; i < ARRAYSIZE( cases ) && launched; i++ )
	{
		bool cpu = CpuSegmentBlocked( occ, cases[i].a, cases[i].b );
		Check( cpu == ( cases[i].want != 0 ) && ( gpu[i] != 0 ) == cpu, "segment %s: %s on the CPU, %s on the GPU (want %s)",
			   cases[i].what, cpu ? "blocked" : "clear", gpu[i] ? "blocked" : "clear", cases[i].want ? "blocked" : "clear" );
	}
	for ( size_t i = 0; i < ARRAYSIZE( touches ) && launched; i++ )
	{
		bool cpu = CpuSegmentBlocked( occ, touches[i].a, touches[i].b );
		bool gpuBlocked = gpu[ARRAYSIZE( cases ) + i] != 0;
		Check( !cpu, "segment %s touches a box: free on the CPU", touches[i].what );
		if ( gpuBlocked != cpu )
			Msg( "  (note: segment %s: %s on the GPU; an exact touch is decided in float, within the %g float bound)\n",
				 touches[i].what, gpuBlocked ? "blocked" : "clear", VIS_FLOAT_BOUND );
	}

	// i2: 4096 segments between random points of a box around both occluders (a fixed sequence;
	// every point outside both: the passes' samples and eyes are in free space, and a ray that never
	// meets a surface, both ends inside one box, is clear on the GPU but crosses the box on the CPU).
	// None grazes an occluder closely enough for float rounding to matter, so the two paths must
	// agree on every one.
	if ( launched )
	{
		unsigned int seed = 12345u;
		auto frand = [&]() {
			seed = seed * 1664525u + 1013904223u;
			return ( seed >> 8 ) * ( 1.0 / 16777216.0 );
		};
		auto point = [&]() {
			for ( ;; )
			{
				dvec3 p( -30 + 120 * frand(), -40 + 80 * frand(), -10 + 60 * frand() );
				bool inside = false;
				for ( size_t o = 0; o < occ.size() && !inside; o++ )
				{
					inside = true;
					for ( size_t k = 0; k < occ[o].size() && inside; k++ )
						inside = DDot( occ[o][k].n, p ) <= occ[o][k].d;
				}
				if ( !inside )
					return p;
			}
		};
		std::vector<VisSegment> rnd;
		for ( int i = 0; i < 4096; i++ )
		{
			VisSegment s;
			s.a = point();
			s.b = point();
			rnd.push_back( s );
		}
		std::vector<unsigned char> rg;
		bool ok = BwVis_TraceSegmentsGpu( rnd, g, rg ) && rg.size() == rnd.size();
		int differ = 0, blockedCount = 0;
		for ( size_t i = 0; ok && i < rnd.size(); i++ )
		{
			bool cpu = CpuSegmentBlocked( occ, rnd[i].a, rnd[i].b );
			differ += ( rg[i] != 0 ) != cpu;
			blockedCount += cpu;
		}
		// some segments of each answer, or the comparison proves little
		Check( ok && differ == 0 && blockedCount > 200 && blockedCount < 3900,
			   "4096 random segments: the GPU and the CPU agree on all (%d differ; %d blocked)", differ, blockedCount );
	}

	// i3: the #35 sweep kernel against the CPU (exhaustive since #196). 300 eyes (float, as eye
	// samples are) and 37 face samples with random normals (some eyes behind some samples), uploaded in
	// the confirmation order as RunSweep uploads them (BwVis_ConfirmOrder). The CPU side walks every
	// pair ConfirmPairs walks (BwVis_ConfirmEach: every eye with every sample) and traces it; the kernel,
	// launched per eye over both parts of the order as SweepChunk launches them, must give each eye the
	// same answer: the same samples, the same back-face test, the same segments. Then all 300 eyes in
	// one launch per part, listing the clear pairs: exactly the CPU's (pairs as eye and sample, a launch's
	// ray r being sample order[rayBase + r]). Then the same with the places cut at another point (the
	// ray base), and a new block holding the eyes in reverse: the same pairs.
	if ( launched )
	{
		unsigned int seed = 777u;
		auto frand = [&]() {
			seed = seed * 1664525u + 1013904223u;
			return ( seed >> 8 ) * ( 1.0 / 16777216.0 );
		};
		auto outside = [&]( const dvec3 &p ) {
			for ( size_t o = 0; o < occ.size(); o++ )
			{
				bool inside = true;
				for ( size_t k = 0; k < occ[o].size() && inside; k++ )
					inside = DDot( occ[o][k].n, p ) <= occ[o][k].d;
				if ( inside )
					return false;
			}
			return true;
		};
		std::vector<dvec3> eyes;
		while ( eyes.size() < 300 )
		{
			dvec3 p( (float)( -30 + 120 * frand() ), (float)( -40 + 80 * frand() ), (float)( -10 + 60 * frand() ) );
			if ( outside( p ) )
				eyes.push_back( p );
		}
		std::vector<dvec3> sp, sn;
		while ( sp.size() < 37 )
		{
			dvec3 p( 20 + 15 * frand(), -15 + 30 * frand(), 5 * frand() );
			if ( !outside( p ) )
				continue;
			dvec3 n( frand() - 0.5, frand() - 0.5, frand() - 0.5 );
			DNormalize( n );
			sp.push_back( p );
			sn.push_back( n );
		}
		const unsigned long long key = 41ULL << 32;
		std::vector<int> order;
		size_t first = 0;
		BwVis_ConfirmOrder( sp.size(), order, first );
		std::vector<double> samp;
		for ( size_t j = 0; j < order.size(); j++ )
		{
			const dvec3 &p = sp[order[j]], &n = sn[order[j]];
			double v[6] = { p.x, p.y, p.z, n.x, n.y, n.z };
			samp.insert( samp.end(), v, v + 6 );
		}
		const size_t nS = sp.size();
		bool ok = BwOptix_SweepEyes( eyes.size(), SweepFillEyes, (void *)&eyes ) &&
				  BwOptix_SweepSamples( 0, samp.data(), (unsigned int)nS );
		// the CPU: every pair of BwVis_ConfirmEach, its clear ones as eye * nS + sample
		int backPairs = 0;
		long long walked = 0;
		std::vector<unsigned char> cpuEye( eyes.size(), 0 );
		std::vector<unsigned long long> cpuPairs;
		BwVis_ConfirmEach(
			eyes.size(), order.data(), first, nS,
			[&]( size_t i, size_t k ) -> bool {
				walked++;
				if ( DDot( eyes[i] - sp[k], sn[k] ) <= 0 )
				{
					backPairs++;
					return false;
				}
				if ( !CpuSegmentBlocked( occ, sp[k], eyes[i] ) )
				{
					cpuEye[i] = 1;
					cpuPairs.push_back( (unsigned long long)i * nS + k );
				}
				return false;
			},
			[]() { return false; } );
		std::sort( cpuPairs.begin(), cpuPairs.end() );
		// the kernel, eye by eye, over the two parts of the order
		int differ = 0, clearEyes = 0;
		std::vector<unsigned int> all;
		for ( unsigned int i = 0; ok && i < eyes.size(); i++ )
		{
			bool gpuClear = false;
			for ( int part = 0; part < 2 && ok && !gpuClear; part++ )
			{
				const unsigned int r0 = part ? (unsigned int)first : 0, r1 = part ? (unsigned int)nS : (unsigned int)first;
				if ( r1 > r0 )
					ok = BwOptix_SweepTrace( 0, &i, 1, r0, r1 - r0, false, key, gpuClear );
			}
			differ += ok && gpuClear != ( cpuEye[i] != 0 );
			clearEyes += cpuEye[i];
			all.push_back( i );
		}
		// The agreement is the check; the scene only has to be non-degenerate (some eye clear, some blocked, some
		// pair back-facing) so that agreeing means something. Its exact counts are not pinned.
		Check( ok && differ == 0 && clearEyes >= 1 && clearEyes < (int)eyes.size() && backPairs >= 1 &&
				   walked == (long long)eyes.size() * (long long)nS,
			   "sweep kernel: %d eyes x %d confirmation samples (every pair) agree with the CPU eye by eye (%d differ; %d eyes "
			   "clear, %d pairs back-facing, %lld pairs walked)", (int)eyes.size(), (int)nS, differ, clearEyes, backPairs, walked );
		// #114: every eye in one launch per range of places, listing its clear pairs (the one-way occluder
		// path): the pairs listed, as (eye, sample), are exactly the CPU's
		auto listRanges = [&]( const std::vector<unsigned int> &idx, const std::vector<unsigned int> &cuts, bool reverse,
							   std::vector<unsigned long long> &out ) {
			out.clear();
			bool good = true;
			std::vector<unsigned long long> listed;
			for ( size_t c = 0; c + 1 < cuts.size() && good; c++ )
			{
				const unsigned int r0 = cuts[c], rays = cuts[c + 1] - cuts[c];
				bool clear = false, overflow = true;
				good = BwOptix_SweepTrace( 0, idx.data(), (unsigned int)idx.size(), r0, rays, false, key, clear, &listed, &overflow ) &&
					   !overflow && clear == !listed.empty();
				for ( size_t q = 0; good && q < listed.size(); q++ )
				{
					const size_t j = listed[q] / rays, place = r0 + listed[q] % rays;
					const size_t i = reverse ? idx.size() - 1 - j : j;
					out.push_back( (unsigned long long)i * nS + (unsigned long long)order[place] );
				}
			}
			std::sort( out.begin(), out.end() );
			return good;
		};
		std::vector<unsigned long long> listed;
		const std::vector<unsigned int> parts = { 0u, (unsigned int)first, (unsigned int)nS };
		bool okList = ok && listRanges( all, parts, false, listed );
		Check( okList && listed == cpuPairs, "sweep kernel: the listed clear pairs over the two parts of the order are exactly "
			   "the CPU's (%d listed, %d on the CPU)", (int)listed.size(), (int)cpuPairs.size() );
		const std::vector<unsigned int> odd = { 0u, 13u, (unsigned int)nS - 1, (unsigned int)nS };
		bool okOdd = okList && listRanges( all, odd, false, listed );
		Check( okOdd && listed == cpuPairs, "sweep kernel: the places cut at 13 and %d (the ray base) list the same pairs (%d "
			   "listed, %d on the CPU)", (int)nS - 1, (int)listed.size(), (int)cpuPairs.size() );
		// A new block: the eyes in reverse (launch eye j is eye 299 - j), slot 0 kept from before it
		std::vector<dvec3> rev( eyes.rbegin(), eyes.rend() );
		bool okRev = okOdd && BwOptix_SweepEyes( rev.size(), SweepFillEyes, (void *)&rev ) && listRanges( all, parts, true, listed );
		Check( okRev && listed == cpuPairs, "sweep kernel: a new block with the eyes in reverse lists the same clear pairs (%d "
			   "listed, %d on the CPU)", (int)listed.size(), (int)cpuPairs.size() );
		TestSweepSlot( eyes, sp, sn, order, cpuPairs, key );
		BwOptix_SweepFree();
		TestSweepPinhole( key );
	}

	// i4: the seam fillers on the sight mesh: the face pass's GPU mesh holds the shrunk occluders
	// and the fillers as they are (OccluderMesh( 0 )), so the seam scene's known answers hold there too
	{
		SeamScene s;
		BuildSeamScene( s, true );
		std::vector<float> sv;
		std::vector<unsigned int> st;
		for ( size_t o = 0; o < s.occ.size(); o++ )
		{
			ConvexShape cs;
			if ( !ConvexFromPlanes( s.occ[o].data(), (int)s.occ[o].size(), cs ) )
				continue;
			unsigned int base = (unsigned int)( sv.size() / 3 );
			for ( size_t k = 0; k < cs.verts.size(); k++ )
			{
				sv.push_back( (float)cs.verts[k].x );
				sv.push_back( (float)cs.verts[k].y );
				sv.push_back( (float)cs.verts[k].z );
			}
			for ( size_t f = 0; f < cs.faces.size(); f++ )
			{
				for ( size_t k = 1; k + 1 < cs.faces[f].size(); k++ )
				{
					st.push_back( base + cs.faces[f][0] );
					st.push_back( base + cs.faces[f][k] );
					st.push_back( base + cs.faces[f][k + 1] );
				}
			}
		}
		std::vector<VisSegment> segs;
		for ( size_t i = 0; i < ARRAYSIZE( s_SeamCases ); i++ )
		{
			VisSegment sg = { s_SeamCases[i].a, s_SeamCases[i].b };
			segs.push_back( sg );
		}
		std::vector<unsigned char> gpu;
		bool ok = BwOptix_BuildMesh( BW_MESH_VIS, sv, st ) && BwVis_TraceSegmentsGpu( segs, g, gpu ) && gpu.size() == segs.size();
		Check( ok, "the seam scene's sight mesh builds and its segments launch on the GPU" );
		for ( size_t i = 0; i < ARRAYSIZE( s_SeamCases ) && ok; i++ )
		{
			bool cpu = SeamBlocked( s.occ, s_SeamCases[i].a, s_SeamCases[i].b );
			Check( ( gpu[i] != 0 ) == cpu && cpu == ( s_SeamCases[i].want != 0 ), "seam segment %s: %s on the GPU, %s on the CPU (want %s)",
				   s_SeamCases[i].what, gpu[i] ? "blocked" : "clear", cpu ? "blocked" : "clear", s_SeamCases[i].want ? "blocked" : "clear" );
		}
	}
	BwOptix_Shutdown();
}

//-----------------------------------------------------------------------------
// The eye region bound (EyeBound, bw_vis.h): the k-DOP of the exact piece vertices,
// which the face pass asks how far it reaches in front of a plane.
//-----------------------------------------------------------------------------
static double RegionRand( unsigned &s )
{
	s = s * 1664525u + 1013904223u;
	return ( ( s >> 8 ) & 0xFFFFFF ) / 16777216.0;
}

// The least sum(w_i c_i) over n = sum(w_i d_i), w >= 0, by trying every basis of three
// directions: the linear program EyeBound::Support solves with a simplex, done the slow way.
static double RegionBruteSupport( const EyeBound &b, const dvec3 &n )
{
	double c[REGION_DIRS] = { b.hi.x, -b.lo.x, b.hi.y, -b.lo.y, b.hi.z, -b.lo.z };
	for ( int k = 0; k < REGION_EXTRA; k++ )
		c[6 + k] = b.h[k];
	double best = 1e300;
	for ( int i = 0; i < REGION_DIRS; i++ )
	{
		for ( int j = i + 1; j < REGION_DIRS; j++ )
		{
			for ( int k = j + 1; k < REGION_DIRS; k++ )
			{
				const dvec3 &a = RegionDir( i ), &bb = RegionDir( j ), &e = RegionDir( k );
				double det = DDot( a, DCross( bb, e ) );
				if ( fabs( det ) < 1e-6 )
					continue;
				double w0 = DDot( n, DCross( bb, e ) ) / det, w1 = DDot( n, DCross( e, a ) ) / det,
					   w2 = DDot( n, DCross( a, bb ) ) / det;
				if ( w0 < -1e-12 || w1 < -1e-12 || w2 < -1e-12 )
					continue;
				best = MIN( best, w0 * c[i] + w1 * c[j] + w2 * c[k] );
			}
		}
	}
	return best;
}

static void TestRegionBound()
{
	Msg( "eye region bound\n" );
	unsigned seed = 12345;
	int below = 0, aboveBox = 0, offLp = 0, tested = 0;
	for ( int shape = 0; shape < 6; shape++ )
	{
		for ( int rep = 0; rep < 20; rep++ )
		{
			// vertices of a region of this shape somewhere in +-4000
			dvec3 org( ( RegionRand( seed ) - 0.5 ) * 8000, ( RegionRand( seed ) - 0.5 ) * 8000, ( RegionRand( seed ) - 0.5 ) * 8000 );
			dvec3 ext( 8 + RegionRand( seed ) * 400, 8 + RegionRand( seed ) * 400, 8 + RegionRand( seed ) * 200 );
			double yaw = RegionRand( seed ) * 6.283185307179586;
			dvec3 ax( cos( yaw ), sin( yaw ), 0 ), ay( -sin( yaw ), cos( yaw ), 0 );
			int nv = shape == 4 ? 2 : shape == 5 ? 1 : 1 + (int)( RegionRand( seed ) * 12 );
			EyeBound b;
			std::vector<dvec3> pts;
			for ( int i = 0; i < nv; i++ )
			{
				double u = RegionRand( seed ), v = RegionRand( seed ), w = RegionRand( seed );
				dvec3 p = org;
				if ( shape == 0 )
					p += dvec3( u * ext.x, v * ext.y, w * ext.z );
				else if ( shape == 1 )
					p += dvec3( u * ext.x, v * ext.y, 0 );
				else if ( shape == 2 )		// a sliver along a yawed diagonal
					p += ax * ( u * ext.x ) + ay * ( v * 6 ) + dvec3( 0, 0, w * 8 );
				else if ( shape == 3 )
					p += ax * ( u * ext.x );
				else if ( shape == 4 )
					p += ax * ( i * ext.x );
				pts.push_back( p );
				b.Add( p );
			}
			for ( int t = 0; t < 40; t++ )
			{
				dvec3 n( RegionRand( seed ) * 2 - 1, RegionRand( seed ) * 2 - 1, RegionRand( seed ) * 2 - 1 );
				if ( t % 4 == 1 )
					n.z = 0;						// a vertical wall
				if ( t % 8 == 2 )
					n = dvec3( n.x > 0 ? 1 : -1, 0, 0 );		// on an axis
				if ( DNormalize( n ) < 1e-6 )
					continue;
				double trueMax = -1e300;
				for ( size_t i = 0; i < pts.size(); i++ )
					trueMax = MAX( trueMax, DDot( n, pts[i] ) );
				double box = b.BoxSupport( n ), kdop = b.Support( n ), brute = RegionBruteSupport( b, n );
				tested++;
				below += kdop < trueMax;
				aboveBox += kdop > box + 1e-9;
				offLp += fabs( kdop - brute ) > 1e-5;
			}
		}
	}
	Check( below == 0, "region bound: the bound is never below the true max of n . v over the vertices (%d random region/normal pairs: %d below)", tested, below );
	Check( aboveBox == 0, "region bound: never above the box's bound (%d above)", aboveBox );
	Check( offLp == 0, "region bound: the simplex equals the least over every basis of three directions (%d of %d differ by more than 1e-5)", offLp, tested );

	// A known answer: the vertices (0, 128, 0) and (400, 0, 0), against a wall facing 19 degrees off the
	// x axis. The hull reaches 0.9454 * 400 = 378.2 along it; the box adds the corner's y share, 41.7
	// more. The 22.5 degree direction brackets the wall normal with +x and gets within 0.5 of the truth.
	{
		EyeBound b;
		b.Add( dvec3( 0, 128, 0 ) );
		b.Add( dvec3( 400, 0, 0 ) );
		dvec3 n( 0.946, 0.326, 0 );
		DNormalize( n );
		double trueMax = MAX( DDot( n, dvec3( 0, 128, 0 ) ), DDot( n, dvec3( 400, 0, 0 ) ) );
		double box = b.BoxSupport( n ), kdop = b.Support( n );
		Check( box - trueMax > 40 && kdop >= trueMax && kdop - trueMax < 1.0,
			   "region bound: slanted wall over a diagonal region: true reach %.2f, box %.2f, k-DOP %.2f", trueMax, box, kdop );
		// stopping early still gives a bound that holds
		double early = b.Support( n, box - 1 );
		Check( early >= trueMax && early <= box && early <= box - 1, "region bound: stopAt returns a valid bound (%.2f)", early );
	}

	// Merging two bounds is the bound of the union, and the unbounded and origin regions answer as they should.
	{
		EyeBound a, b, whole;
		for ( int i = 0; i < 20; i++ )
		{
			dvec3 p( RegionRand( seed ) * 500 - 250, RegionRand( seed ) * 500 - 250, RegionRand( seed ) * 100 );
			( i < 9 ? a : b ).Add( p );
			whole.Add( p );
		}
		EyeBound m;
		m.Merge( a );
		m.Merge( EyeBound() );		// an empty one adds nothing
		m.Merge( b );
		bool same = m.any && m.lo.x == whole.lo.x && m.lo.y == whole.lo.y && m.lo.z == whole.lo.z && m.hi.x == whole.hi.x &&
					m.hi.y == whole.hi.y && m.hi.z == whole.hi.z;
		for ( int k = 0; k < REGION_EXTRA; k++ )
			same = same && m.h[k] == whole.h[k];
		Check( same, "region bound: merging two halves gives the bound of the whole" );
		EyeBound u, o;
		u.Unbounded();
		o.AtOrigin();
		dvec3 n( 0.6, -0.8, 0 );
		Check( u.Support( n ) > 1e29 && fabs( o.Support( n ) ) < 1e-6, "region bound: unbounded %g, origin %g", u.Support( n ), o.Support( n ) );
	}
}

// (h12) The exact region point hull (#155): the generator's reduction of a cluster's
// region point list. A deterministic pseudo-random cloud (several thousand points with
// many coplanar and duplicate ones and a flat subset) goes through the same path
// MarkRegion and the store's setup merge use (AddRegionPoint per point, then the
// lexicographic sort and ReduceRegionPoints of the merge), in two different orders: for
// 64 directions the reduced set's max n . p must equal the brute-force max over all
// points within HULL_SLACK, never fall below it by more than that, and both orders must
// agree. It breaks if the reduction drops an extreme point or depends on the order.
static void TestRegionPoints()
{
	Msg( "(h12) region point hull reduction (#155)\n" );
	unsigned seed = 155u;
	auto frand = [&]() {
		seed = seed * 1664525u + 1013904223u;
		return ( ( seed >> 8 ) & 0xFFFFFF ) * ( 1.0 / 16777216.0 );
	};
	std::vector<dvec3> cloud;
	for ( int i = 0; i < 3600; i++ )
	{
		dvec3 p( 300 + ( frand() - 0.5 ) * 800, -700 + ( frand() - 0.5 ) * 800, 200 + ( frand() - 0.5 ) * 400 );
		if ( i % 6 < 2 )
			p.z = 200;		// a coplanar subset, a third of the cloud
		cloud.push_back( p );
		if ( i % 6 == 3 )
			cloud.push_back( p );		// a duplicate point
	}
	// a flat run on its own: coplanar points past the reduction threshold by themselves
	for ( int i = 0; i < 600; i++ )
		cloud.push_back( dvec3( 300 + frand() * 800, -700 + frand() * 800, 200 ) );

	// the second order: every fourth point first, then the rest
	std::vector<size_t> order2;
	for ( size_t i = 0; i < cloud.size(); i += 4 )
		order2.push_back( i );
	for ( size_t i = 0; i < cloud.size(); i++ )
		if ( i % 4 )
			order2.push_back( i );

	std::vector<dvec3> red[2];
	bool inexact[2] = { false, false };
	for ( int o = 0; o < 2; o++ )
	{
		std::vector<dvec3> pts;
		for ( size_t i = 0; i < cloud.size(); i++ )
			AddRegionPoint( pts, o ? cloud[order2[i]] : cloud[i] );
		std::sort( pts.begin(), pts.end(), []( const dvec3 &a, const dvec3 &b ) {
			if ( a.x != b.x )
				return a.x < b.x;
			if ( a.y != b.y )
				return a.y < b.y;
			return a.z < b.z;
		} );
		ReduceRegionPoints( pts, inexact[o], true );
		red[o].swap( pts );
	}
	int lost = 0, over = 0, differ = 0;
	for ( int d = 0; d < 64; d++ )
	{
		const dvec3 n = FibonacciDir( d, 64 );
		double brute = -1e300, maxP[2] = { -1e300, -1e300 };
		for ( size_t i = 0; i < cloud.size(); i++ )
			brute = MAX( brute, DDot( n, cloud[i] ) );
		for ( int o = 0; o < 2; o++ )
			for ( size_t i = 0; i < red[o].size(); i++ )
				maxP[o] = MAX( maxP[o], DDot( n, red[o][i] ) );
		lost += maxP[0] < brute - HULL_SLACK || maxP[1] < brute - HULL_SLACK;
		over += maxP[0] > brute + HULL_SLACK || maxP[1] > brute + HULL_SLACK;
		differ += fabs( maxP[0] - maxP[1] ) > HULL_SLACK;
	}
	Check( !inexact[0] && !inexact[1] && red[0].size() <= (size_t)REGION_POINTS_HULL && red[1].size() <= (size_t)REGION_POINTS_HULL,
		   "region points: the cloud's %d points reduce to %d and %d hull vertices, both exact", (int)cloud.size(), (int)red[0].size(),
		   (int)red[1].size() );
	Check( lost == 0 && over == 0, "region points: 64 directions, the reduced max equals the brute-force one within %g "
		   "(%d below it, %d above)", HULL_SLACK, lost, over );
	Check( differ == 0, "region points: two orders give the same max per direction within %g (%d differ)", HULL_SLACK, differ );
}

// (e2) pixel walks (#87): MinWidthXY is a polygon's width, its least extent over its edge
// normals, not its box: a 1/32u strip at 45 degrees (a d1_trainstation_02 wall-top sliver) is
// 1/32 wide though its box is 16u; a 3-4-5 triangle's width is its altitude to the hypotenuse.
static void TestLedgeWidth()
{
	Msg( "(e2) walk node width\n" );
	const double w = 1.0 / 32.0, s = w / sqrt( 2.0 );
	double dx[4] = { 0.0, 16.0, 16.0 - s, -s }, dy[4] = { 0.0, 16.0, 16.0 + s, s };
	double diag = MinWidthXY( dx, dy, 4 );
	Check( Near( diag, w, 1e-12 ), "45-degree strip 1/32u across, box 16u: width %.9f (want %.9f)", diag, w );
	double tx[3] = { 0.0, 4.0, 0.0 }, ty[3] = { 0.0, 0.0, 3.0 };
	double tri = MinWidthXY( tx, ty, 3 );
	Check( Near( tri, 2.4, 1e-12 ), "3-4-5 triangle: width %.9f (want 2.4, the altitude to the hypotenuse)", tri );
}

// (e3) slide levels (#77): the first flood over a lattice of slides, K layers of two slides
// under one seed slide, every slide joined to both slides of the next layer (downhill, so each
// level a slide gets is its own top). A slide whose top is not a float rounds down when stored
// (WalkGraph::slideTop is a float), so a level compared against the double top looks raised
// every time a higher neighbour is processed: the slide is queued again, and the queue grows
// with the number of downhill paths, 2^K here (it reached 122 GB on fightspace3). Each slide's
// level is set once, so the BFS queues each slide once.
static void TestSlideFlood()
{
	Msg( "(e3) slide level flood\n" );
	const int layers = 20;
	PlayerProfile prof;
	WalkGraph graph;
	int roundDown = 0;
	// a top that is no float and rounds down to the float f: f plus a quarter of the gap to the next one
	struct Top
	{
		static double Of( float f ) { return (double)f + 0.25 * ( (double)nextafterf( f, 1e30f ) - (double)f ); }
	};
	std::vector<int> prev;
	for ( int k = 0; k <= layers; k++ )
	{
		std::vector<int> cur;
		for ( int j = 0; j < ( k ? 2 : 1 ); j++ )
		{
			WalkNode w;
			double top = Top::Of( 1000.0f - 8.0f * k - 4.0f * j );
			w.mins = dvec3( 0, 0, top - 8.0 );
			w.maxs = dvec3( 64, 64, top );
			w.area = 64.0 * 64.0;
			w.category = CAT_WORLD;
			w.convex = -1;
			w.pose = 0;
			w.standArea = 0;
			w.slide = 1;
			roundDown += (double)(float)top < top;
			cur.push_back( (int)graph.nodes.size() );
			graph.nodes.push_back( w );
		}
		for ( size_t a = 0; a < prev.size(); a++ )
		{
			for ( size_t b = 0; b < cur.size(); b++ )
			{
				WalkEdge e;
				e.a = prev[a];
				e.b = cur[b];
				e.kind = EDGE_SLIDE;
				graph.edges.push_back( e );
			}
		}
		prev = cur;
	}
	const int n = (int)graph.nodes.size();
	Check( roundDown == n, "slide lattice setup: %d of %d slide tops round down in a float (want all)", roundDown, n );
	bool was = SlideClimbAllowed();
	SetSlideClimb( false );
	size_t queued = FloodQueueEntriesForTest( graph, prof, 0 );
	SetSlideClimb( was );
	int reached = 0, levelsRight = 0;
	for ( int i = 0; i < n; i++ )
	{
		reached += graph.reached[i] != 0;
		levelsRight += graph.slideTop[i] == (float)graph.nodes[i].maxs.z;
	}
	Check( reached == n && levelsRight == n && queued <= (size_t)( 2 * n ),
		   "slide lattice, %d layers of two: %d of %d reached, %d at their own top, %zu queue entries (want all reached, "
		   "all at their top, at most %d entries)",
		   layers, reached, n, levelsRight, queued, 2 * n );
}

// (h10) the smaller tier B eye set (#39): path chords clipped to the part outside
// the poly pieces, the lattice kept only on the shell of the volume, and tiles
// that give the same samples however the area is cut. Answers by hand.
static bool EyeBox( const dvec3 &mins, const dvec3 &maxs, EyePiece &out )
{
	std::vector<DPlane> planes;
	VisBoxPlanes( mins, maxs, planes );
	out.source = EYESRC_NODE;
	return EyePolyFromPlanes( planes, out );
}

static bool SameEnds( const std::vector<dvec3> &parts, const double *want, int nParts, double tol )
{
	if ( (int)parts.size() != 2 * nParts )
		return false;
	for ( int i = 0; i < 2 * nParts; i++ )
	{
		if ( !Near( parts[i].x, want[3 * i], tol ) || !Near( parts[i].y, want[3 * i + 1], tol ) ||
			 !Near( parts[i].z, want[3 * i + 2], tol ) )
			return false;
	}
	return true;
}

static int CountAt( const std::vector<EyeSample> &s, double x, double y, double z )
{
	int n = 0;
	for ( size_t i = 0; i < s.size(); i++ )
		n += s[i].x == (float)x && s[i].y == (float)y && s[i].z == (float)z;
	return n;
}

static bool SampleLess( const EyeSample &a, const EyeSample &b )
{
	if ( a.x != b.x )
		return a.x < b.x;
	if ( a.y != b.y )
		return a.y < b.y;
	return a.z < b.z;
}

// The region generated tile by tile (side 'side') against the same region as one
// rectangle: equal sets, and no point twice in the tile-by-tile list.
static bool TilesMatch( const std::vector<EyePiece> &pieces, double sp, double scale, int sky, double side, int tx0,
						int ty0, int tx1, int ty1, int &nTiles, int &nWhole, int &nDup )
{
	std::vector<EyeSample> tiles, one, whole;
	for ( int tx = tx0; tx <= tx1; tx++ )
	{
		for ( int ty = ty0; ty <= ty1; ty++ )
		{
			one.clear();
			SampleEyeTile( pieces, sp, scale, sky, tx * side, ty * side, ( tx + 1 ) * side, ( ty + 1 ) * side, one );
			tiles.insert( tiles.end(), one.begin(), one.end() );
		}
	}
	SampleEyeTile( pieces, sp, scale, sky, tx0 * side, ty0 * side, ( tx1 + 1 ) * side, ( ty1 + 1 ) * side, whole );
	std::sort( tiles.begin(), tiles.end(), SampleLess );
	std::sort( whole.begin(), whole.end(), SampleLess );
	nDup = 0;
	for ( size_t i = 1; i < tiles.size(); i++ )
		nDup += !SampleLess( tiles[i - 1], tiles[i] );
	nTiles = (int)tiles.size();
	nWhole = (int)whole.size();
	bool same = tiles.size() == whole.size();
	for ( size_t i = 0; i < tiles.size() && same; i++ )
		same = !SampleLess( tiles[i], whole[i] ) && !SampleLess( whole[i], tiles[i] ) && tiles[i].source == whole[i].source &&
			   tiles[i].sky == whole[i].sky;
	return same && nDup == 0 && nTiles > 0;
}

static void TestEyeSet()
{
	Msg( "(h10) tier B eye set: chord clipping, shell, tiles (#39)\n" );
	const double tol = 1e-5;
	EyePiece A, B, C;
	std::vector<EyePiece> polys;
	std::vector<dvec3> parts;

	// c1: through a box [0,10]^3 along x: the parts before and after it
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 10, 10, 10 ), A );
	polys.assign( 1, A );
	ClipEyeChord( dvec3( -5, 5, 5 ), dvec3( 15, 5, 5 ), polys, parts );
	const double c1[] = { -5, 5, 5, 0, 5, 5, 10, 5, 5, 15, 5, 5 };
	Check( SameEnds( parts, c1, 2, tol ), "chord through a box: %d parts (want -5..0 and 10..15)", (int)parts.size() / 2 );

	// c2: through two boxes that abut at x 10: nothing kept between them
	EyeBox( dvec3( 10, 0, 0 ), dvec3( 20, 10, 10 ), B );
	polys.push_back( B );
	ClipEyeChord( dvec3( -5, 5, 5 ), dvec3( 25, 5, 5 ), polys, parts );
	const double c2[] = { -5, 5, 5, 0, 5, 5, 20, 5, 5, 25, 5, 5 };
	Check( SameEnds( parts, c2, 2, tol ), "chord through two abutting boxes: %d parts (want -5..0 and 20..25)",
		   (int)parts.size() / 2 );

	// c3: wholly inside, c4: wholly outside (kept exactly)
	ClipEyeChord( dvec3( 2, 3, 4 ), dvec3( 18, 7, 6 ), polys, parts );
	Check( parts.empty(), "chord inside two boxes: %d parts (want 0)", (int)parts.size() / 2 );
	ClipEyeChord( dvec3( -5, 20, 5 ), dvec3( 15, 21, 5 ), polys, parts );
	const double c4[] = { -5, 20, 5, 15, 21, 5 };
	Check( SameEnds( parts, c4, 1, 0.0 ), "chord clear of the boxes: kept whole (%d parts)", (int)parts.size() / 2 );

	// c5: lying on the face y 10 is inside the closed piece; 1e-5 off it (past
	// EYE_TOUCH) is outside and kept whole
	polys.assign( 1, A );
	ClipEyeChord( dvec3( -5, 10, 5 ), dvec3( 15, 10, 5 ), polys, parts );
	const double c5[] = { -5, 10, 5, 0, 10, 5, 10, 10, 5, 15, 10, 5 };
	Check( SameEnds( parts, c5, 2, tol ), "chord along a face: %d parts (want -5..0 and 10..15)", (int)parts.size() / 2 );
	ClipEyeChord( dvec3( -5, 10 + 1e-5, 5 ), dvec3( 15, 10 + 1e-5, 5 ), polys, parts );
	Check( parts.size() == 2, "chord 1e-5 off a face: kept whole (%d parts)", (int)parts.size() / 2 );

	// c6: a gap of 5e-5 between two boxes (under EYE_SPLIT_EPS): that part is dropped
	EyeBox( dvec3( 10.00005, 0, 0 ), dvec3( 20, 10, 10 ), C );
	polys.push_back( C );
	ClipEyeChord( dvec3( -5, 5, 5 ), dvec3( 25, 5, 5 ), polys, parts );
	Check( SameEnds( parts, c2, 2, tol ), "chord across a 5e-5 gap between boxes: %d parts (want 2, the gap dropped)",
		   (int)parts.size() / 2 );

	// s1: a box [0,64]^3 at 8u: 81 lattice lines, both ends of each (162); the
	// heights 8..56 only on the 32 rim lines (224); 386 in all. The full lattice
	// (above EYE_SHELL_MAX_SPACING) would be 81 x 9 = 729.
	std::vector<EyeSample> s;
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 64, 64, 64 ), A );
	polys.assign( 1, A );
	SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, s );
	int inner = CountAt( s, 32, 32, 32 ), rim = CountAt( s, 0, 32, 32 );
	Check( s.size() == 386 && !inner && rim == 1, "shell of a 64u box at 8u: %d samples (want 386), (32 32 32) %d (want 0), "
		   "(0 32 32) %d (want 1)", (int)s.size(), inner, rim );
	// the one-piece wrapper the h9 checks use must sample the same way (it once passed the
	// spacing as the layer scale, which switched the shell off)
	std::vector<EyeSample> sOne;
	SampleEyePiece( A, 8.0, sOne );
	Check( sOne.size() == s.size(), "SampleEyePiece of the same box: %d samples (want the shell's %d)", (int)sOne.size(),
		   (int)s.size() );

	// s2: an L of two overlapping boxes, [0,64]x[0,32] and [0,32]x[0,64], 64 high:
	// 65 lines (130 ends); 33 lines have all 8 neighbours in the L, the other 32
	// keep their 7 heights (224): 354. The inner corner's line (32 32) keeps them.
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 64, 32, 64 ), A );
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 32, 64, 64 ), B );
	polys.assign( 1, A );
	polys.push_back( B );
	s.clear();
	SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, s );
	int corner = 0, deep = 0;
	for ( int k = 1; k <= 7; k++ )
	{
		corner += CountAt( s, 32, 32, 8.0 * k );
		deep += CountAt( s, 16, 16, 8.0 * k );
	}
	Check( s.size() == 354 && corner == 7 && deep == 0, "shell of an L at 8u: %d samples (want 354), inner corner line %d "
		   "heights (want 7), (16 16) %d (want 0)", (int)s.size(), corner, deep );

	// s3: two boxes stacked on a shared face z 32: one interval per line, so no
	// sample at z 32 off the rim, and the same 386 as one box
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 64, 64, 32 ), A );
	EyeBox( dvec3( 0, 0, 32 ), dvec3( 64, 64, 64 ), B );
	polys.assign( 1, A );
	polys.push_back( B );
	s.clear();
	SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, s );
	int face = 0;
	for ( size_t i = 0; i < s.size(); i++ )
		face += s[i].z == 32.0f && s[i].x > 0.0f && s[i].x < 64.0f && s[i].y > 0.0f && s[i].y < 64.0f;
	Check( s.size() == 386 && face == 0, "two stacked boxes at 8u: %d samples (want 386), %d on the shared face off the rim "
		   "(want 0)", (int)s.size(), face );

	// s4: above EYE_SHELL_MAX_SPACING nothing is dropped: a 128u box at 32u is the
	// full 5 x 5 x 5 lattice
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 128, 128, 128 ), A );
	polys.assign( 1, A );
	s.clear();
	SampleEyeTile( polys, 32.0, 1.0, -1, -1024, -1024, 1024, 1024, s );
	Check( s.size() == 125, "128u box at 32u (shell off): %d samples (want 125)", (int)s.size() );

	// s5 (#39 stage D): the shell's keep rule, a skin of one step on both sides of an occluder's
	// surface. The 64u box of s1 at 8u with an occluder slab x 28..36 through it (8u thick, under
	// two steps: no part deeper than 8u, so all of it and 8u round it): the interior lines with
	// x 24, 32 and 40 (3 x 7 of them, y 8..56) keep their 7 heights, 147 more than the 386 of s1.
	// A slab x 12..52 (40u thick): the skin is x 4..20 and 44..60, so the lines x 8, 16, 48 and 56
	// keep theirs (196 more) and x 24..40, deeper than 8u inside, are dropped as interior. With no
	// occluder (and with one 9u clear of the box) the tile is s1's.
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 64, 64, 64 ), A );
	polys.assign( 1, A );
	{
		std::vector< std::vector<DPlane> > occ( 1 );
		VisBoxPlanes( dvec3( 28, -100, -100 ), dvec3( 36, 200, 200 ), occ[0] );
		long long kept = -1;
		s.clear();
		SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, s, 0, &occ, &kept );
		int at24 = 0, at40 = 0, at16 = 0;
		for ( int k = 1; k <= 7; k++ )
		{
			at24 += CountAt( s, 24, 32, 8.0 * k );
			at40 += CountAt( s, 40, 32, 8.0 * k );
			at16 += CountAt( s, 16, 32, 8.0 * k );
		}
		Check( s.size() == 533 && kept == 147 && at24 == 7 && at40 == 7 && at16 == 0,
			   "keep rule, a slab x 28..36 through the 64u box at 8u: %d samples (want 533), %lld kept by the rule (want 147), "
			   "line (24 32) %d heights, (40 32) %d (want 7 each), (16 32) %d (want 0)", (int)s.size(), kept, at24, at40, at16 );
		std::vector<EyeSample> thick;
		std::vector< std::vector<DPlane> > occThick( 1 );
		VisBoxPlanes( dvec3( 12, -100, -100 ), dvec3( 52, 200, 200 ), occThick[0] );
		long long keptThick = -1;
		SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, thick, 0, &occThick, &keptThick );
		int t8 = 0, t16 = 0, t24 = 0, t32 = 0, t40 = 0, t56 = 0;
		for ( int k = 1; k <= 7; k++ )
		{
			t8 += CountAt( thick, 8, 32, 8.0 * k );
			t16 += CountAt( thick, 16, 32, 8.0 * k );
			t24 += CountAt( thick, 24, 32, 8.0 * k );
			t32 += CountAt( thick, 32, 32, 8.0 * k );
			t40 += CountAt( thick, 40, 32, 8.0 * k );
			t56 += CountAt( thick, 56, 32, 8.0 * k );
		}
		Check( thick.size() == 582 && keptThick == 196 && t8 == 7 && t16 == 7 && t56 == 7 && !t24 && !t32 && !t40,
			   "keep rule, a slab x 12..52 (thicker than two steps): %d samples (want 582), %lld kept (want 196); "
			   "line (8 32) %d, (16 32) %d, (56 32) %d heights (want 7 each), (24 32) %d, (32 32) %d, (40 32) %d (want 0)",
			   (int)thick.size(), keptThick, t8, t16, t56, t24, t32, t40 );
		std::vector<EyeSample> none, clear;
		long long keptNone = -1, keptClear = -1;
		std::vector< std::vector<DPlane> > noOcc, far( 1 );
		VisBoxPlanes( dvec3( 73, -100, -100 ), dvec3( 80, 200, 200 ), far[0] );
		SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, none, 0, &noOcc, &keptNone );
		SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, clear, 0, &far, &keptClear );
		Check( none.size() == 386 && keptNone == 0 && clear.size() == 386 && keptClear == 0,
			   "keep rule with no occluder: %d samples, %lld kept (want 386, 0); a slab 9u off the box: %d, %lld (want 386, 0)",
			   (int)none.size(), keptNone, (int)clear.size(), keptClear );

		// a ramp under the box, z <= x / 4 - 4 over x 0..64 (top 12): its planes, not its box, decide.
		// Pushed out 8u along its unit normal the top is z <= x / 4 - 4 + 8 sqrt(17) / 4 = x / 4 + 4.25, so
		// height 8 is kept on the interior lines x 16..56 (6) and height 16 on x 48 and 56 (2): 7 rows of
		// y, 56 more than 386. Its box grown by 8u (z <= 20) would keep heights 8 and 16 on all 49 lines.
		std::vector< std::vector<DPlane> > ramp( 1 );
		const double len = sqrt( 1.0 + 1.0 / 16.0 );
		const DPlane rp[6] = { { dvec3( -1, 0, 0 ), 0 }, { dvec3( 1, 0, 0 ), 64 }, { dvec3( 0, -1, 0 ), 100 },
							   { dvec3( 0, 1, 0 ), 200 }, { dvec3( 0, 0, -1 ), 50 }, { dvec3( -0.25 / len, 0, 1 / len ), -4 / len } };
		ramp[0].assign( rp, rp + 6 );
		std::vector<EyeSample> sr;
		long long keptRamp = -1;
		SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, sr, 0, &ramp, &keptRamp );
		const int r8at8 = CountAt( sr, 8, 32, 8 ), r16at8 = CountAt( sr, 16, 32, 8 ), r40at16 = CountAt( sr, 40, 32, 16 ),
				  r48at16 = CountAt( sr, 48, 32, 16 );
		Check( sr.size() == 442 && keptRamp == 56 && !r8at8 && r16at8 == 1 && !r40at16 && r48at16 == 1,
			   "keep rule, a ramp under the 64u box: %d samples (want 442), %lld kept (want 56); (8 32 8) %d (16 32 8) %d "
			   "(40 32 16) %d (48 32 16) %d (want 0 1 0 1)", (int)sr.size(), keptRamp, r8at8, r16at8, r40at16, r48at16 );
	}

	// t1: a region over 5 x 3 tiles (two boxes, a sloped piece, a segment) gives the
	// same samples tile by tile as in one piece, real and mapped into a skybox
	std::vector<EyePiece> region;
	EyeBox( dvec3( -300, -100, 0 ), dvec3( 520, 300, 40 ), A );
	region.push_back( A );
	EyeBox( dvec3( 250, 250, 30 ), dvec3( 262.5, 263, 90 ), B );
	region.push_back( B );
	{
		std::vector<DPlane> planes;
		VisBoxPlanes( dvec3( -100, -60, 50 ), dvec3( 400, 200, 200 ), planes );
		planes[4].n = dvec3( -0.3, 0.2, 1 );
		double len = DNormalize( planes[4].n );
		planes[4].d = 120.0 / len;
		if ( EyePolyFromPlanes( planes, C ) )
		{
			C.source = EYESRC_RIDE;
			region.push_back( C );
		}
	}
	EyePiece seg;
	seg.kind = EYE_SEGMENT;
	seg.source = EYESRC_ARC;
	seg.verts.push_back( dvec3( -290, -90, 250 ) );
	seg.verts.push_back( dvec3( 510, 290, 270 ) );
	seg.mins = dvec3( -290, -90, 250 );
	seg.maxs = dvec3( 510, 290, 270 );
	region.push_back( seg );
	int nT, nW, nD;
	bool ok = TilesMatch( region, 8.0, 1.0, -1, EYE_TILE, -2, -1, 2, 1, nT, nW, nD );
	Check( ok, "real layer, 15 tiles: %d samples tile by tile, %d as one, %d repeated", nT, nW, nD );
	std::vector<EyePiece> mapped( region.size() );
	const dvec3 origin( 1000.25, -2000, 300 );
	for ( size_t i = 0; i < region.size(); i++ )
		SkyMapPiece( region[i], origin, 16.0, mapped[i] );
	ok = TilesMatch( mapped, 0.5, 16.0, 0, EYE_TILE / 16.0, 61, -126, 64, -124, nT, nW, nD );
	Check( ok, "sky layer (scale 16), 12 tiles: %d samples tile by tile, %d as one, %d repeated", nT, nW, nD );

	// r1 (#39 stage C): the 64u box at 4u, level 1 over 8u: 17 x 17 lines, both ends (578), the
	// heights 4..60 on the 64 rim lines (960): 1538, and for this box the 386 samples of s1 among
	// them. That is the box's case, not a rule: the interior test asks the 8 neighbour lines at the
	// level's own spacing, so a height the 8u shell keeps can be interior at 4u (the box
	// [11,21] x [-1,33] x [0,64]: the line (16 8) has no full ring at 8u and keeps (16 8 32); at 4u
	// all 8 neighbours hold 32 inside and it is dropped). What the bare-cluster rule relies on is
	// lattice containment (the 4u lattice holds the 8u lattice, r2) and the cluster rule.
	EyeBox( dvec3( 0, 0, 0 ), dvec3( 64, 64, 64 ), A );
	polys.assign( 1, A );
	std::vector<EyeSample> s8, s4;
	SampleEyeTile( polys, 8.0, 1.0, -1, -1024, -1024, 1024, 1024, s8 );
	SampleEyeTile( polys, 4.0, 1.0, -1, -1024, -1024, 1024, 1024, s4, 1 );
	int lost = 0;
	for ( size_t i = 0; i < s8.size(); i++ )
		lost += !CountAt( s4, s8[i].x, s8[i].y, s8[i].z );
	Check( s4.size() == 1538 && s8.size() == 386 && lost == 0, "64u box at 4u (level 1): %d samples (want 1538), %d of the %d at "
		   "8u missing (want 0)", (int)s4.size(), lost, (int)s8.size() );

	// r2: the region of t1 and a strip the 8u lattice misses (y 401 to 404.5: no 8u line, so its
	// under-cover chord's 7 columns), which meets 16 lines at 4u (enough: no chord of its own
	// there). Lattice containment: tile by tile every position of the 8u tile lies in the full
	// lattice of the level-1 tile at 4u. The full lattice is the one production makes where the
	// shell rule is off (EyeShellOn): here a sky layer of scale 16, steps 8 and 4 at real spacings
	// 128 and 64 (-eyespacing 128, level 1), so every candidate the shell rule may drop at 4u is
	// in. Without the 8u chord (coarser 0) the strip's 8u columns are missing, which the level's
	// chords keep. The level-1 tile of the real layer at 4u (shell on) made again is the same.
	EyePiece strip;
	EyeBox( dvec3( 0, 401, 0 ), dvec3( 60, 404.5, 40 ), strip );
	region.push_back( strip );
	int lostLevel = 0, lostPlain = 0, samples8 = 0, differ = 0;
	for ( int tx = -2; tx <= 2; tx++ )
	{
		for ( int ty = -1; ty <= 1; ty++ )
		{
			const double x0 = tx * EYE_TILE, y0 = ty * EYE_TILE, x1 = x0 + EYE_TILE, y1 = y0 + EYE_TILE;
			std::vector<EyeSample> c8, full, plain, again1, again2;
			SampleEyeTile( region, 8.0, 16.0, 0, x0, y0, x1, y1, c8 );
			SampleEyeTile( region, 4.0, 16.0, 0, x0, y0, x1, y1, full, 1 );
			SampleEyeTile( region, 4.0, 16.0, 0, x0, y0, x1, y1, plain, 0 );
			SampleEyeTile( region, 4.0, 1.0, -1, x0, y0, x1, y1, again1, 1 );
			SampleEyeTile( region, 4.0, 1.0, -1, x0, y0, x1, y1, again2, 1 );
			std::sort( full.begin(), full.end(), SampleLess );
			std::sort( plain.begin(), plain.end(), SampleLess );
			samples8 += (int)c8.size();
			for ( size_t i = 0; i < c8.size(); i++ )
			{
				lostLevel += !std::binary_search( full.begin(), full.end(), c8[i], SampleLess );
				lostPlain += !std::binary_search( plain.begin(), plain.end(), c8[i], SampleLess );
			}
			bool same = again1.size() == again2.size();
			for ( size_t i = 0; i < again1.size() && same; i++ )
				same = again1[i].x == again2[i].x && again1[i].y == again2[i].y && again1[i].z == again2[i].z &&
					   again1[i].source == again2[i].source;
			differ += !same;
		}
	}
	Check( lostLevel == 0 && lostPlain > 0 && differ == 0 && samples8 > 0, "level 1 over 8u, 15 tiles: %d of the %d samples at "
		   "8u missing from the full 4u lattice (want 0), %d without the 8u chords (want > 0), %d tiles differ when made again "
		   "(want 0)", lostLevel, samples8, lostPlain, differ );
}

// The eye store's test generator: tile t of a grid of EYE_TILE squares (tx0..,
// ty0.., 'cols' tiles a row) sampled from 'pieces' at 8u. A sample's cluster is
// 0 west of x 100 and 1 east of it, -1 above z 200; the tile is packed as the
// real generator packs one (groups ascending, -1 first, each in the tile's order).
struct StoreTestGen
{
	const std::vector<EyePiece> *pieces;
	int tx0, ty0, cols;
	std::atomic<int> gens[64];
	int slowTile;		// the generator waits 100 ms in this tile (-1: none)
};

static void StoreTestTile( void *ctx, int tile, EyeTileData &out )
{
	StoreTestGen &g = *(StoreTestGen *)ctx;
	g.gens[tile].fetch_add( 1 );
	if ( tile == g.slowTile )
		std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
	int tx = g.tx0 + tile % g.cols, ty = g.ty0 + tile / g.cols;
	std::vector<EyeSample> s;
	SampleEyeTile( *g.pieces, 8.0, 1.0, -1, tx * EYE_TILE, ty * EYE_TILE, ( tx + 1 ) * EYE_TILE, ( ty + 1 ) * EYE_TILE, s );
	std::vector< std::pair<int, int> > key( s.size() );
	for ( size_t i = 0; i < s.size(); i++ )
		key[i] = std::make_pair( s[i].z > 200.0f ? -1 : s[i].x < 100.0f ? 0 : 1, (int)i );
	std::sort( key.begin(), key.end() );
	out.made = (long long)s.size();
	for ( size_t i = 0; i < key.size(); i++ )
	{
		const EyeSample &e = s[key[i].second];
		if ( out.groupCl.empty() || out.groupCl.back() != key[i].first )
		{
			out.groupCl.push_back( key[i].first );
			out.groupOfs.push_back( (int)i );
		}
		out.xyz.push_back( e.x );
		out.xyz.push_back( e.y );
		out.xyz.push_back( e.z );
		out.source.push_back( (unsigned char)e.source );
	}
	out.groupOfs.push_back( (int)s.size() );
}

static EyeStore *MakeTestStore( StoreTestGen &g, int numTiles, double budgetBytes )
{
	EyeStoreSetup setup;
	setup.numTiles = numTiles;
	setup.numClusters = 2;
	setup.clTileOfs.push_back( 0 );
	for ( int c = 0; c < 2; c++ )
	{
		for ( int t = 0; t < numTiles; t++ )
			setup.clTiles.push_back( t );
		setup.clTileOfs.push_back( (int)setup.clTiles.size() );
	}
	setup.pieceClusters.assign( 2, 1 );
	setup.partBound.assign( 2, EyeBound() );
	setup.budgetBytes = budgetBytes;
	setup.gen = StoreTestTile;
	setup.ctx = &g;
	return new EyeStore( setup );
}

static bool SameTileData( const EyeTileData &a, const EyeTileData &b )
{
	return a.xyz == b.xyz && a.source == b.source && a.groupCl == b.groupCl && a.groupOfs == b.groupOfs;
}

// A store whose cluster lists are what a real run has: each cluster's own tiles, not every tile.
// Cluster 0 (x < 100) lists the tile columns 0 to 2 (x up to 256 past the first column's start),
// cluster 1 (x >= 100) the columns 2 to 4; a column is tile % cols.
static bool TestListHas( int c, int tile, int cols )
{
	return c == 0 ? tile % cols <= 2 : tile % cols >= 2;
}

static EyeStore *MakeListStore( StoreTestGen &g, int numTiles )
{
	EyeStoreSetup setup;
	setup.numTiles = numTiles;
	setup.numClusters = 2;
	setup.clTileOfs.push_back( 0 );
	for ( int c = 0; c < 2; c++ )
	{
		for ( int t = 0; t < numTiles; t++ )
		{
			if ( TestListHas( c, t, g.cols ) )
				setup.clTiles.push_back( t );
		}
		setup.clTileOfs.push_back( (int)setup.clTiles.size() );
	}
	setup.pieceClusters.assign( 2, 1 );
	setup.partBound.assign( 2, EyeBound() );
	setup.budgetBytes = 1e12;
	setup.gen = StoreTestTile;
	setup.ctx = &g;
	return new EyeStore( setup );
}

static bool SameBound( const EyeBound &a, const EyeBound &b )
{
	return a.any == b.any && a.lo.x == b.lo.x && a.lo.y == b.lo.y && a.lo.z == b.lo.z && a.hi.x == b.hi.x && a.hi.y == b.hi.y &&
		   a.hi.z == b.hi.z && !memcmp( a.h, b.h, sizeof( a.h ) );
}

static bool SameFacts( const EyeClusterFacts &a, const EyeClusterFacts &b )
{
	bool same = a.count == b.count && !memcmp( a.box, b.box, sizeof( a.box ) ) && SameBound( a.bound, b.bound ) &&
				SameBound( a.region, b.region ) && a.bare == b.bare && a.runs.size() == b.runs.size();
	for ( size_t r = 0; r < a.runs.size() && same; r++ )
		same = a.runs[r].tile == b.runs[r].tile && a.runs[r].start == b.runs[r].start && a.runs[r].count == b.runs[r].count;
	return same;
}

// (h11) The eye store (#39): what a face pass reads must not depend on the cache.
static void TestEyeStore()
{
	Msg( "(h11) tier B eye store: cache size, regeneration, pins, one generation per tile (#39)\n" );
	std::vector<EyePiece> region;
	EyePiece A, B;
	EyeBox( dvec3( -300, -100, 0 ), dvec3( 520, 300, 40 ), A );
	region.push_back( A );
	EyeBox( dvec3( 250, 250, 30 ), dvec3( 262.5, 263, 90 ), B );
	region.push_back( B );
	EyePiece seg;
	seg.kind = EYE_SEGMENT;
	seg.source = EYESRC_ARC;
	seg.verts.push_back( dvec3( -290, -90, 250 ) );
	seg.verts.push_back( dvec3( 510, 290, 270 ) );
	seg.mins = dvec3( -290, -90, 250 );
	seg.maxs = dvec3( 510, 290, 270 );
	region.push_back( seg );
	const int numTiles = 15;
	StoreTestGen gBig, gSmall;
	StoreTestGen *gens[2] = { &gBig, &gSmall };
	for ( int k = 0; k < 2; k++ )
	{
		gens[k]->pieces = &region;
		gens[k]->tx0 = -2;
		gens[k]->ty0 = -1;
		gens[k]->cols = 5;
		gens[k]->slowTile = -1;
		for ( int t = 0; t < 64; t++ )
			gens[k]->gens[t].store( 0 );
	}

	// st1: a cache under one tile's size gives every cluster the same facts and every tile
	// the same samples as a cache that holds them all
	std::unique_ptr<EyeStore> big( MakeTestStore( gBig, numTiles, 1e12 ) ), small( MakeTestStore( gSmall, numTiles, 1.0 ) );
	big->ComputeAll();
	small->ComputeAll();
	bool same = true;
	for ( int c = 0; c < 2 && same; c++ )
	{
		const EyeClusterFacts &a = big->Facts( c ), &b = small->Facts( c );
		same = a.count == b.count && !memcmp( a.box, b.box, sizeof( a.box ) ) && a.runs.size() == b.runs.size() && a.count > 0;
		for ( size_t r = 0; r < a.runs.size() && same; r++ )
			same = a.runs[r].tile == b.runs[r].tile && a.runs[r].start == b.runs[r].start && a.runs[r].count == b.runs[r].count;
	}
	for ( int t = 0; t < numTiles && same; t++ )
	{
		const EyeTileData &ta = big->Pin( t ), &tb = small->Pin( t );
		same = SameTileData( ta, tb );
		big->Unpin( t );
		small->Unpin( t );
	}
	EyeStoreStats sb = big->Stats(), ss = small->Stats();
	Check( same && sb.samples == ss.samples && sb.samples > 0 && sb.tilesGenerated == numTiles && ss.tilesGenerated == numTiles &&
			   sb.regenerations == 0 && ss.regenerations > 0,
		   "1-byte cache vs one holding every tile: same facts and tiles (%lld vs %lld samples; %lld vs %lld regenerations)",
		   sb.samples, ss.samples, sb.regenerations, ss.regenerations );

	// st2: a tile evicted and made again is bit-identical to its first generation
	EyeTileData first;
	first = small->Pin( 3 );
	small->Unpin( 3 );
	int before = gSmall.gens[3].load();
	for ( int t = 0; t < numTiles; t++ )
	{
		small->Pin( t );
		small->Unpin( t );
	}
	bool remade;
	{
		const EyeTileData &again = small->Pin( 3 );
		remade = gSmall.gens[3].load() > before;
		same = SameTileData( first, again );
		small->Unpin( 3 );
	}
	Check( remade && same && first.Count() > 0, "a regenerated tile is bit-identical (%d samples, made again: %s)", first.Count(),
		   remade ? "yes" : "no" );

	// st3: a pinned tile outlives an over-budget cache (same data, not made again)
	const EyeTileData &held = small->Pin( 5 );
	int heldGens = gSmall.gens[5].load();
	for ( int round = 0; round < 2; round++ )
	{
		for ( int t = 0; t < numTiles; t++ )
		{
			if ( t == 5 )
				continue;
			small->Pin( t );
			small->Unpin( t );
		}
	}
	bool kept = &small->Pinned( 5 ) == &held && gSmall.gens[5].load() == heldGens;
	small->Unpin( 5 );
	Check( kept, "a pinned tile survives an over-budget cache (generations of it %d -> %d)", heldGens, gSmall.gens[5].load() );

	// st4: two threads asking for an absent tile at once: one generation, both get it
	StoreTestGen gSlow;
	gSlow.pieces = &region;
	gSlow.tx0 = -2;
	gSlow.ty0 = -1;
	gSlow.cols = 5;
	gSlow.slowTile = 7;
	for ( int t = 0; t < 64; t++ )
		gSlow.gens[t].store( 0 );
	std::unique_ptr<EyeStore> slow( MakeTestStore( gSlow, numTiles, 1e12 ) );
	const EyeTileData *got[2] = { NULL, NULL };
	std::atomic<int> ready( 0 );
	auto ask = [&]( int k ) {
		ready.fetch_add( 1 );
		while ( ready.load() < 2 )
			;
		got[k] = &slow->Pin( 7 );
	};
	std::thread t0( ask, 0 ), t1( ask, 1 );
	t0.join();
	t1.join();
	Check( gSlow.gens[7].load() == 1 && got[0] == got[1] && got[0] && got[0]->Count() > 0,
		   "two threads asking for one tile: %d generation(s) (want 1), same data: %s", gSlow.gens[7].load(),
		   got[0] == got[1] ? "yes" : "no" );
	slow->Unpin( 7 );
	slow->Unpin( 7 );

	// st5: facts of a subset of the clusters (ComputeFor) make only the tiles of their lists and
	// equal what ComputeAll gives an identical store (#39: restricted generation gives the same facts)
	StoreTestGen gPart, gFull;
	StoreTestGen *gens5[2] = { &gPart, &gFull };
	for ( int k = 0; k < 2; k++ )
	{
		gens5[k]->pieces = &region;
		gens5[k]->tx0 = -2;
		gens5[k]->ty0 = -1;
		gens5[k]->cols = 5;
		gens5[k]->slowTile = -1;
		for ( int t = 0; t < 64; t++ )
			gens5[k]->gens[t].store( 0 );
	}
	std::unique_ptr<EyeStore> part( MakeListStore( gPart, numTiles ) ), full( MakeListStore( gFull, numTiles ) );
	std::vector<int> want( 1, 0 );
	part->ComputeFor( want );
	full->ComputeAll();
	int inList = 0, madeRight = 0;
	for ( int t = 0; t < numTiles; t++ )
	{
		const bool listed = TestListHas( 0, t, gPart.cols );
		inList += listed;
		madeRight += gPart.gens[t].load() == ( listed ? 1 : 0 );
	}
	same = part->Computed( 0 ) && !part->Computed( 1 ) && part->NeededClusters() == 1 && full->NeededClusters() == 2 &&
		   SameFacts( part->Facts( 0 ), full->Facts( 0 ) ) && part->Facts( 0 ).count > 0 && full->Facts( 1 ).count > 0;
	Check( same && inList > 0 && inList < numTiles && madeRight == numTiles && part->Stats().tilesGenerated == inList,
		   "ComputeFor a subset: %d of %d tiles made (want the %d of its list, each once), its facts equal ComputeAll's: %s",
		   part->Stats().tilesGenerated, numTiles, inList, same ? "yes" : "no" );
}

int RunGrowSelfTest()
{
	s_nFailures = 0;
	s_nChecks = 0;
	s_nGpuChecks = 0;
	s_nGpuSkipped = 0;
	s_bVisGpuSkipped = false;
	Msg( "bspwalk -selftest: Minkowski grow, walkable polygon, edge, arc and visibility known answers\n" );
	TestCube();
	TestRamp();
	TestTriangle();
	TestSubtract();
	TestEdges();
	TestLedgeWidth();
	TestSlideFlood();
	TestArcs();
	TestSpecial();
	TestVis();
	TestSweepDir();
	TestRegionBound();
	TestRegionPoints();
	TestEyeSet();
	TestEyeStore();
	TestVisGpu();
	// The total depends on the machine: the GPU-only checks run only where a CUDA device and OptiX come up.
	if ( s_nGpuSkipped || s_bVisGpuSkipped )
		Msg( "selftest: %d checks (%d GPU-only; %d arc checks%s more run with a GPU), %d failed -> %s\n", s_nChecks,
			 s_nGpuChecks, s_nGpuSkipped, s_bVisGpuSkipped ? " and the GPU visibility checks" : "", s_nFailures,
			 s_nFailures ? "FAIL" : "PASS" );
	else
		Msg( "selftest: %d checks (%d GPU-only), %d failed -> %s\n", s_nChecks, s_nGpuChecks, s_nFailures,
			 s_nFailures ? "FAIL" : "PASS" );
	return s_nFailures;
}
