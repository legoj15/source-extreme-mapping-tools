//========= Copyright Valve Corporation, All rights reserved. ============//
//
// Purpose: drawn, opaque world geometry as conservative occluders in the
//          portal flow: vvis -occluders (issue #98).
//
// The flow sees only structural brushes. Detail brushes (func_detail) and
// displacements never split a leaf, so a detail wall across a hall or a hill
// between two valleys never shrank the PVS. With -occluders, when the flow is
// about to mark a target window T (a portal out of the current cluster), it
// first asks Occluders_Block whether drawn opaque geometry blocks every
// straight line through the chain, in BOTH directions. If so, T is neither
// marked nor flowed through.
//
// Why both directions. VVIS's last step (CompressAndCrosscheckClusterVis)
// keeps a pair only when each cluster's row has the other. That is sound for
// the portal flow because a straight line is seen both ways. The engine culls
// back faces, so a face blocks a line only when the line meets its front: a
// one-way test would drop A->B, and the cross-check would then drop B->A as
// well although B sees A through the back of the face. So a line counts as
// blocked only when it is blocked going each way (for a solid detail wall: by
// the near face going one way and by the far face going the other). Then each
// row is a superset of {B : some line A-B is not blocked both ways}, which is
// symmetric and contains everything either cluster can see of the other.
//
// What the windows are. A line the player can see along crosses the source
// window S (on the base portal), then the window W on the portal into the
// current cluster, then T; the flow's windows contain every such crossing (the
// clips are sound). So it is enough to prove, for every line that crosses S,
// W and T in that order, that its piece between them is blocked both ways; a
// line that is blocked on a piece is blocked.
//
// Planar faces (detail, and any opaque drawn face of a cluster built from
// several leaves). Let O be a face, or a set of coplanar faces drawn on the same
// side that share edges (a "component"), in plane P with front normal n.
// If S and W lie strictly in front of P and T strictly behind it, each such line
// crosses P exactly once, between W and T, going from front to back, at a point
// that lies on a segment from S to T and on a segment from W to T: inside
// C = conv(S u T) n P  n  conv(W u T) n P. (conv(X u Y) n P, for X in front and
// Y behind, is the convex hull of the points where the segments between their
// vertices cross P: the edges of the polytope that cross P join a front vertex
// to a back one.) When the current cluster is one leaf L (the usual case: a
// leaf is convex), the crossing is also inside L, because the line runs from W
// to T inside L. If C lies inside O, the line meets O from the front: blocked
// going that way. The other way needs a face with T in front and S, W behind.
// C inside O is decided without polygon booleans: O's outline is the edges of
// its faces that no other face of O shares exactly (same two vertex positions,
// opposite directions). If no outline edge comes within EPS_COVER of C and one
// point of C lies in a face of O, all of C is inside O (C is connected and
// crosses no outline). Outline edges that lie on a bounding line of the leaf
// region C was clipped to, or outside it (no tolerance), with O on its side,
// are not counted: C cannot cross them without leaving it (this is what lets
// a detail wall built flush against the hall's structural walls block).
//
// Faces are not exactly flat: their vertices are float32, so they sit up to
// about 1e-3 off their plane, and VBSP writes some up to 0.25 off (vertices
// welded or snapped after the plane was fixed). So "the plane" above is the
// slab |dist| <= delta around the middle plane of the range that the
// component's vertices span (delta 0 when they all lie on one plane): S and W
// must clear the slab in front, T behind; C is the projection of the
// segments' part inside the slab (CrossSection over the slab), and the leaf
// region is the projection of the leaf's slab part (each bounding line moved
// out by delta times how far the leaf plane tilts toward P). The faces of a
// component lie in the slab and meet along exactly shared edges, so over the
// inside of its outline they form one continuous surface that separates the
// slab's front from its back; a line that passes through the slab with its
// whole passage over that inside meets the surface, from its front. That holds
// for any thickness, and for any way the engine splits a face into triangles
// (a fan whose triangles all turn one way covers its projected polygon, with
// multiplicity): the surface is some graph over the polygon inside the slab,
// and the line goes from above it to below it. Two conditions keep that true
// and are checked per face when the faces are read: the face lies within
// EPS_SLAB_MAX of its plane (a thicker slab would be too coarse to prove
// anything, and a face that far off is not flat), and every triangle of its
// fan turns clockwise seen from the front (no fold: the projection is
// one-to-one; and the winding the engine culls by agrees with the side the
// plane names: a face wound the other way is left out).
//
// Displacements (heightfields). A displacement whose grid cells, projected
// along its base face's normal ("up") onto the base plane, are all strictly
// convex and turn the way the flat cells do (no cell folds over: the
// projection is an immersion, so every triangle of it faces "up" and the
// surface is drawn on its upper side) is a surface over its projected cells; the
// vertices may move sideways as far as they like (a sculpted terrain). A group
// of coplanar displacements sewn edge to edge (the shared edge's vertices at
// exactly the same float32 positions, built as CCoreDispInfo builds them) is
// one continuous surface over the union of the projected cells. A cell must
// stay strictly convex and turning the same way when each of its vertices
// moves by EPS_LATERAL. Where cells of the surface overlap in projection (a
// member bending over its neighbour) several layers lie over a point; the
// tests below treat a point as above (under) the surface only when it is above
// (under) every layer over it, and count layers: with every triangle facing up,
// the number of layers above a point changes by one exactly where a segment
// crosses a layer or where its projection crosses the surface's outline (the
// cell edges no other cell shares), and by nothing at a fold, as there is
// none. If the projection of conv(S u T) onto the base plane crosses no
// outline and lies over at least one cell, S and T lie strictly above every
// layer over them (no layer above them), and a plane Q containing "up" and
// separating S from T meets conv(S u T) only strictly under every layer over
// it (and over at least one), then each segment from S to T starts with no
// layer above, reaches Q with at least one layer above (it crossed a layer,
// coming down through its front), and comes back to none (it crossed a layer
// going up, from the layer's back to its front, which the other direction
// meets as a front). So it is blocked both ways. The "above" and "under" tests
// bound the surface per grid cell by the cell's highest and lowest corner,
// which holds for either triangulation of a convex cell. The test is also
// tried with W in place of S (W is on the line after S).
//
// Indexing: each cluster lists the components with a face in one of its
// leaves (the BSP's leaf face lists, which are what the engine draws for that
// leaf), and the displacement groups whose bounds touch one of its leaves. A
// cluster's list keeps only components that some portal of the cluster lies
// behind (forward) or in front of (reverse); T is one of those portals.
//
// Everything here is read-only after Occluders_Init and the test has no shared
// state, so the PVS is the same at any thread count.
//
// Two compile-time aids, both off in the normal build (set CL=-DOCC_PROFILE or
// CL=-DOCC_VERIFY and touch this file so the build sees the change):
// OCC_PROFILE counts how far each test gets and the rdtsc cycles of each stage
// (the "Occluders profile:" lines of the report); OCC_VERIFY checks every
// displacement drop (every n-th with OCC_VERIFY_STRIDE=n in the environment)
// by sampling segments between the two windows (VerifyDispBlock).
//
// $NoKeywords: $
//=============================================================================//
#include "vis.h"
#include "occluders.h"
#include "bspflags.h"
#include "filesystem_tools.h"
#include "tier1/KeyValues.h"
#include "tier1/utlbuffer.h"
#include "tier1/strtools.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

// The project builds with /fp:fast; pin the model as flow.cpp does, so the
// results do not move with reassociation or contraction.
#pragma float_control(precise, on, push)
#pragma fp_contract(off)

bool g_bOccluders = false;

#ifdef OCC_PROFILE
#include <intrin.h>
#endif

#ifdef OCC_VERIFY
#include <cstdlib>
#endif

namespace {

// ---------------------------------------------------------------------------
// tolerances (world units)

const double EPS_SIDE = 0.05;  // a window must clear an occluder plane by this
const double EPS_COVER = 0.1;  // an outline edge must stay this far from C
// A face counts only when its vertices lie within this of the plane it names.
// float32 vertices within +-16384 are at most about 0.002 off a true plane
// (spacing 2^-9), but VBSP also writes faces whose vertices were welded or
// snapped after the plane was fixed: up to 0.25 off (measured on
// d1_trainstation_02_hrcs, d2_coast_11; 0.18 and 0.12 on d1_trainstation_03
// and fightspace3). The slab test (see the header) takes the component's real
// thickness, so such faces are usable; EPS_SLAB_MAX only keeps out a face that
// is not flat at all, which a slab that thick would not make useful.
const double EPS_SLAB_MAX = 0.5;
// Faces off their plane by more than this are counted in the log line (the
// slab path was meant for rounding alone before they were recovered).
const double EPS_ROUNDING = 0.004;
// Slack of the bounds pre-check: C may reach this far past the component's
// bounding box. That can decide a block: a flush wall's C ends on the hall's
// walls, where rounding may put it a hair past the wall's own bounds. It stays
// sound because the only outline edges the cover test skips lie exactly on or
// outside the leaf region (no tolerance there), so a part of C past the bounds
// either comes within EPS_COVER of a counted edge (no block) or lies past a
// skipped one, outside the leaf, where no sight line runs.
const double EPS_BOUNDS = 2e-3;
const double EPS_H = 0.1;      // displacement height margin
// How far the engine's position of a displacement vertex may sit sideways
// from the one computed here. The positions are built with the engine's own
// float32 operations (BuildDispMember), so this is room for whatever that
// model does not capture, not a rounding allowance. Every displacement cell is
// grown by EPS_GROW before it is tested, and must stay strictly convex, turning
// the same way, when each of its vertices moves by EPS_LATERAL (BuildDispMember).
const double EPS_LATERAL = 0.01;
const double EPS_GROW = EPS_LATERAL + 1e-3;
// The absolute term of the cell margin (twice the cell's area, units squared).
const double EPS_CELL = 0.02;
// (no sewing tolerance: two displacements count as one surface only where the
// vertices of their shared edge are at exactly the same positions)

// ---------------------------------------------------------------------------
// geometry

struct V3 {
  double x, y, z;
};
struct V2 {
  double x, y;
};
inline V3 operator+(const V3 &a, const V3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(const V3 &a, const V3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(const V3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(const V3 &a, const V3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(const V3 &a, const V3 &b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline V2 operator-(const V2 &a, const V2 &b) { return {a.x - b.x, a.y - b.y}; }
inline double Cross2(const V2 &a, const V2 &b) { return a.x * b.y - a.y * b.x; }
inline V3 ToV3(const visvec_t &v) { return {v.x, v.y, v.z}; }
inline V3 ToV3(const Vector &v) { return {v.x, v.y, v.z}; }

// A plane's in-plane basis with u x v = n.
void MakeBasis(const V3 &n, V3 &u, V3 &v) {
  double ax = std::fabs(n.x), ay = std::fabs(n.y), az = std::fabs(n.z);
  V3 a = (ax < ay) ? (ax < az ? V3{1, 0, 0} : V3{0, 0, 1})
                   : (ay < az ? V3{0, 1, 0} : V3{0, 0, 1});
  u = Cross(n, a);
  u = u * (1.0 / std::sqrt(Dot(u, u)));
  v = Cross(n, u);
}

struct Frame { // a plane with front normal n and a 2D basis on it
  V3 n;
  double d;
  V3 u, v, o;
  V2 To2(const V3 &p) const {
    V3 q = p - o;
    return {Dot(q, u), Dot(q, v)};
  }
  double Dist(const V3 &p) const { return Dot(p, n) - d; }
};

double SignedArea2(const std::vector<V2> &p) {
  double s = 0;
  for (size_t i = 0; i < p.size(); i++) {
    const V2 &a = p[i], &b = p[(i + 1) % p.size()];
    s += a.x * b.y - b.x * a.y;
  }
  return s * 0.5;
}

// Monotone-chain hull, counter-clockwise, strictly convex. out may alias pts.
// The callers hand over up to 128 points (the crossings of the segments
// between two convex windows with a plane) of which a handful are vertices, so
// the points strictly inside the quadrilateral of the extreme points are
// dropped before the sort. A point goes only when it is inside by more than
// 1e-7 of the extent squared (a distance of at least 5e-8 of the extent, far
// beyond rounding), so no hull vertex is ever dropped and the hull, vertex for
// vertex, is the one of all the points; the sort and the chain then run on a
// few points, in buffers that live as long as the thread.
void Hull2(std::vector<V2> &pts, std::vector<V2> &out) {
  static thread_local std::vector<V2> keep, hbuf;
  std::vector<V2> *v = &pts;
  if (pts.size() > 16) {
    size_t iminx = 0, imaxx = 0, iminy = 0, imaxy = 0;
    for (size_t i = 1; i < pts.size(); i++) {
      if (pts[i].x < pts[iminx].x)
        iminx = i;
      if (pts[i].x > pts[imaxx].x)
        imaxx = i;
      if (pts[i].y < pts[iminy].y)
        iminy = i;
      if (pts[i].y > pts[imaxy].y)
        imaxy = i;
    }
    const V2 q[4] = {pts[iminx], pts[iminy], pts[imaxx], pts[imaxy]};
    double ext = std::max(q[2].x - q[0].x, q[3].y - q[1].y);
    double eps = 1e-7 * ext * ext;
    keep.clear();
    for (const V2 &p : pts) {
      bool inside = true;
      for (int e = 0; e < 4 && inside; e++)
        inside = Cross2(q[(e + 1) % 4] - q[e], p - q[e]) > eps;
      if (!inside)
        keep.push_back(p);
    }
    v = &keep;
  }
  std::sort(v->begin(), v->end(), [](const V2 &a, const V2 &b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  int m = (int)v->size();
  if (hbuf.size() < 2 * (size_t)m + 2)
    hbuf.resize(2 * (size_t)m + 2);
  V2 *h = hbuf.data();
  const std::vector<V2> &w = *v;
  int k = 0;
  for (int i = 0; i < m; i++) {
    while (k >= 2 && Cross2(h[k - 1] - h[k - 2], w[i] - h[k - 2]) <= 0)
      k--;
    h[k++] = w[i];
  }
  for (int i = m - 2, t = k + 1; i >= 0; i--) {
    while (k >= t && Cross2(h[k - 1] - h[k - 2], w[i] - h[k - 2]) <= 0)
      k--;
    h[k++] = w[i];
  }
  out.assign(hbuf.begin(), hbuf.begin() + (k > 1 ? k - 1 : k));
}

// Keeps the part of convex polygon p left of the directed line a->b
// (counter-clockwise clipper), in place.
void ClipLeft(std::vector<V2> &p, const V2 &a, const V2 &b,
              std::vector<V2> &tmp) {
  tmp.clear();
  V2 e = b - a;
  size_t n = p.size();
  for (size_t i = 0; i < n; i++) {
    const V2 &c = p[i], &d = p[(i + 1) % n];
    double sc = Cross2(e, c - a), sd = Cross2(e, d - a);
    if (sc >= 0)
      tmp.push_back(c);
    if ((sc >= 0) != (sd >= 0)) {
      double t = sc / (sc - sd);
      tmp.push_back({c.x + (d.x - c.x) * t, c.y + (d.y - c.y) * t});
    }
  }
  p.swap(tmp);
}

// p := p n q, both convex, q counter-clockwise.
void ClipConvex(std::vector<V2> &p, const std::vector<V2> &q,
                std::vector<V2> &tmp) {
  for (size_t i = 0; i < q.size() && p.size() >= 3; i++)
    ClipLeft(p, q[i], q[(i + 1) % q.size()], tmp);
  if (p.size() < 3)
    p.clear();
}

// Does segment a-b meet the convex polygon c (counter-clockwise) grown by
// grow? Liang-Barsky against c's edges pushed out by grow (a superset of the
// grown polygon, which is what a conservative test needs).
bool SegHitsGrown(const V2 &a, const V2 &b, const std::vector<V2> &c,
                  double grow) {
  double t0 = 0, t1 = 1;
  V2 d = b - a;
  for (size_t i = 0; i < c.size(); i++) {
    const V2 &p = c[i], &q = c[(i + 1) % c.size()];
    V2 e = q - p;
    double len = std::sqrt(e.x * e.x + e.y * e.y);
    if (len < 1e-12)
      continue;
    double nx = e.y / len, ny = -e.x / len; // outward
    double lim = nx * p.x + ny * p.y + grow;
    double pp = nx * d.x + ny * d.y;
    double qq = lim - (nx * a.x + ny * a.y);
    if (pp == 0) {
      if (qq < 0)
        return false;
      continue;
    }
    double r = qq / pp;
    if (pp < 0) {
      if (r > t0)
        t0 = r;
    } else if (r < t1) {
      t1 = r;
    }
    if (t0 > t1)
      return false;
  }
  return true;
}

bool PointInConvex(const V2 &p, const V2 *poly, int n, double slack) {
  for (int i = 0; i < n; i++) {
    const V2 &a = poly[i], &b = poly[(i + 1) % n];
    V2 e = b - a;
    double len = std::sqrt(e.x * e.x + e.y * e.y);
    if (len < 1e-12)
      continue;
    if (Cross2(e, p - a) < -slack * len)
      return false;
  }
  return true;
}

void Bounds2(const std::vector<V2> &p, double b[4]) {
  b[0] = b[1] = 1e300;
  b[2] = b[3] = -1e300;
  for (const V2 &q : p) {
    b[0] = std::min(b[0], q.x);
    b[1] = std::min(b[1], q.y);
    b[2] = std::max(b[2], q.x);
    b[3] = std::max(b[3], q.y);
  }
}

// Bounds of convex polygon q (counter-clockwise) with every edge pushed out by
// g, the polygon ClipOverQuad clips to: each vertex moves to the mitre point,
// g * (n1 + n2) / (1 + n1 . n2) for the two outward unit normals, which is
// how far the grown polygon reaches at a sharp corner. A degenerate corner
// gets a generous box.
void GrownBounds(const V2 *q, int nq, double g, double b[4]) {
  b[0] = b[1] = 1e300;
  b[2] = b[3] = -1e300;
  for (int k = 0; k < nq; k++) {
    const V2 &p0 = q[(k + nq - 1) % nq], &p1 = q[k], &p2 = q[(k + 1) % nq];
    V2 e1 = p1 - p0, e2 = p2 - p1;
    double l1 = std::sqrt(e1.x * e1.x + e1.y * e1.y);
    double l2 = std::sqrt(e2.x * e2.x + e2.y * e2.y);
    double mx = 0, my = 0;
    double d = 0;
    if (l1 > 1e-12 && l2 > 1e-12) {
      double n1x = e1.y / l1, n1y = -e1.x / l1, n2x = e2.y / l2, n2y = -e2.x / l2;
      d = 1 + n1x * n2x + n1y * n2y;
      if (d >= 1e-6) {
        mx = g * (n1x + n2x) / d;
        my = g * (n1y + n2y) / d;
      }
    }
    double pad = (l1 > 1e-12 && l2 > 1e-12 && d >= 1e-6) ? 1e-6 : 1e3 * g;
    b[0] = std::min(b[0], p1.x + mx - pad);
    b[1] = std::min(b[1], p1.y + my - pad);
    b[2] = std::max(b[2], p1.x + mx + pad);
    b[3] = std::max(b[3], p1.y + my + pad);
  }
}

// ---------------------------------------------------------------------------
// materials: which faces are opaque and drawn, and from which side
//
// Both sources together, and when unsure, not an occluder: the texinfo flags
// vbsp wrote, and the VMT read through the game's file system (the map's pak
// first, as the engine mounts it). A patch material is resolved through its
// include; flags are OR-ed over the whole material (the include, the patch's
// insert and replace blocks, every conditional or fallback block), so a flag
// set anywhere counts.

enum OccClass { OCC_NONE, OCC_ONE_SIDED, OCC_TWO_SIDED };

struct MatFacts {
  bool read = false; // the VMT was found and parsed (with its includes)
  char shader[64] = "";
  bool translucent = false, alphatest = false, additive = false;
  bool alphaBelowOne = false, vertexAlpha = false, distanceAlpha = false;
  bool decal = false, nocull = false, alphaProxy = false;
  bool depthBlend = false, softEdges = false;
  bool toolNodraw = false, toolWater = false, toolSky = false;
  bool toolTrigger = false, toolClip = false, toolHintSkip = false;
  bool toolInvisible = false, toolOther = false;
};

struct MatInput {
  const MatFacts *m;
  int texFlags;
};

// Shaders known to draw an opaque surface unless a flag above says otherwise.
// Anything else (Water, Refract, LightmappedReflective, UnlitTwoTexture,
// Sprite, decal shaders, an unknown or custom shader) is not an occluder.
bool ShaderIsOpaque(const char *shader) {
  char s[64];
  Q_strncpy(s, shader, sizeof(s));
  const char *p = s;
  if (!Q_strnicmp(p, "SDK_", 4))
    p += 4;
  static const char *suffixes[] = {"_HDR_DX9", "_DX9", "_DX8", "_DX6"};
  for (const char *suf : suffixes) {
    int lp = Q_strlen(p), ls = Q_strlen(suf);
    if (lp > ls && !Q_stricmp(p + lp - ls, suf)) {
      s[(p - s) + lp - ls] = 0;
      break;
    }
  }
  static const char *opaque[] = {"LightmappedGeneric", "WorldVertexTransition",
                                 "Lightmapped_4WayBlend", "WorldTwoTextureBlend",
                                 "UnlitGeneric", "VertexLitGeneric"};
  for (const char *o : opaque)
    if (!Q_stricmp(p, o))
      return true;
  return false;
}

struct MatRule {
  const char *why;
  bool (*applies)(const MatInput &);
  OccClass verdict;
};

// The classifier: the first rule that applies decides. One table, so the
// rules can be read in one place and checked against docs/vvis_occluders.md.
const MatRule s_MatRules[] = {
    {"texinfo nodraw", [](const MatInput &i) { return (i.texFlags & SURF_NODRAW) != 0; }, OCC_NONE},
    {"texinfo sky", [](const MatInput &i) { return (i.texFlags & (SURF_SKY | SURF_SKY2D)) != 0; }, OCC_NONE},
    {"texinfo translucent", [](const MatInput &i) { return (i.texFlags & SURF_TRANS) != 0; }, OCC_NONE},
    {"texinfo water (warp)", [](const MatInput &i) { return (i.texFlags & SURF_WARP) != 0; }, OCC_NONE},
    {"texinfo hint or skip", [](const MatInput &i) { return (i.texFlags & (SURF_HINT | SURF_SKIP)) != 0; }, OCC_NONE},
    {"texinfo trigger", [](const MatInput &i) { return (i.texFlags & SURF_TRIGGER) != 0; }, OCC_NONE},
    {"material file missing or unparsable", [](const MatInput &i) { return !i.m->read; }, OCC_NONE},
    {"%compilenodraw or $no_draw", [](const MatInput &i) { return i.m->toolNodraw; }, OCC_NONE},
    {"%compilewater, %compileslime or %compilefog", [](const MatInput &i) { return i.m->toolWater; }, OCC_NONE},
    {"%compilesky or %compile2dsky", [](const MatInput &i) { return i.m->toolSky; }, OCC_NONE},
    {"%compiletrigger", [](const MatInput &i) { return i.m->toolTrigger; }, OCC_NONE},
    {"%compileclip, %compileplayerclip or %compilenpcclip", [](const MatInput &i) { return i.m->toolClip; }, OCC_NONE},
    {"%compilehint or %compileskip", [](const MatInput &i) { return i.m->toolHintSkip; }, OCC_NONE},
    {"%compileinvisible", [](const MatInput &i) { return i.m->toolInvisible; }, OCC_NONE},
    {"other tool material (%compileorigin, areaportal, occluder, blocklight)", [](const MatInput &i) { return i.m->toolOther; }, OCC_NONE},
    {"water shader", [](const MatInput &i) { return Q_stristr(i.m->shader, "water") != NULL; }, OCC_NONE},
    {"$translucent", [](const MatInput &i) { return i.m->translucent; }, OCC_NONE},
    {"$alphatest", [](const MatInput &i) { return i.m->alphatest; }, OCC_NONE},
    {"$additive", [](const MatInput &i) { return i.m->additive; }, OCC_NONE},
    {"$alpha below 1", [](const MatInput &i) { return i.m->alphaBelowOne; }, OCC_NONE},
    {"$vertexalpha", [](const MatInput &i) { return i.m->vertexAlpha; }, OCC_NONE},
    {"$distancealpha", [](const MatInput &i) { return i.m->distanceAlpha; }, OCC_NONE},
    {"$decal", [](const MatInput &i) { return i.m->decal; }, OCC_NONE},
    // $depthblend fades alpha near the geometry behind (SpriteCard; listed so
    // no shader that honours it can pass); $softedges blends the edge of a
    // distance-field alpha cutout (with $distancealpha, listed in case a
    // shader applies it without)
    {"$depthblend", [](const MatInput &i) { return i.m->depthBlend; }, OCC_NONE},
    {"$softedges", [](const MatInput &i) { return i.m->softEdges; }, OCC_NONE},
    {"a proxy that drives alpha", [](const MatInput &i) { return i.m->alphaProxy; }, OCC_NONE},
    {"shader not known to be opaque", [](const MatInput &i) { return !ShaderIsOpaque(i.m->shader); }, OCC_NONE},
    {"$nocull: opaque, drawn from both sides", [](const MatInput &i) { return i.m->nocull; }, OCC_TWO_SIDED},
    {"opaque, drawn from its front", [](const MatInput &) { return true; }, OCC_ONE_SIDED},
};

OccClass ClassifyMaterial(const MatFacts &m, int texFlags, const char **why) {
  MatInput in = {&m, texFlags};
  for (const MatRule &r : s_MatRules) {
    if (r.applies(in)) {
      if (why)
        *why = r.why;
      return r.verdict;
    }
  }
  return OCC_NONE; // unreachable: the last rule always applies
}

bool ReadVmtFile(const char *pszPath, CUtlBuffer &buf) {
  CUtlBuffer packed;
  if (ReadFileFromPak(GetPakFile(), pszPath, false, packed)) {
    buf.Put(packed.Base(), packed.TellPut());
    return true;
  }
  // Not IFileSystem::ReadFile: it grows buf inside filesystem_stdio.dll with
  // that module's allocator, and this DLL frees with its own CRT heap (a heap
  // corruption on the first VMT). Read into memory this DLL owns instead.
  if (!g_pFullFileSystem)
    return false;
  FileHandle_t fh = g_pFullFileSystem->Open(pszPath, "rb");
  if (!fh)
    return false;
  unsigned int size = g_pFullFileSystem->Size(fh);
  std::vector<char> bytes(size ? size : 1);
  int got = size ? g_pFullFileSystem->Read(bytes.data(), (int)size, fh) : 0;
  g_pFullFileSystem->Close(fh);
  if (got != (int)size)
    return false;
  buf.Put(bytes.data(), (int)size);
  return true;
}

// A VMT value as a number, only when it is one: [+-] digits [. digits] [e[+-]
// digits] with nothing else (no hex, no second token, no trailing text).
// KeyValues::GetFloat of a string is atof, which reads "abc" as 0 and "0.5x" as
// 0.5, and what the material system makes of such a value is not known here,
// so a value that is not a clean number is never trusted to mean "opaque":
// see-through flags and $alpha read it as on / below 1, $nocull as off.
// vvis_occluder_check.py's clean_number is the same grammar.
bool CleanNumber(const char *s, double &v) {
  const char *p = s;
  while (*p == ' ' || *p == '\t')
    p++;
  const char *start = p;
  if (*p == '+' || *p == '-')
    p++;
  int digits = 0;
  while (*p >= '0' && *p <= '9') {
    p++;
    digits++;
  }
  if (*p == '.') {
    p++;
    while (*p >= '0' && *p <= '9') {
      p++;
      digits++;
    }
  }
  if (!digits)
    return false;
  if (*p == 'e' || *p == 'E') {
    const char *q = p + 1;
    if (*q == '+' || *q == '-')
      q++;
    if (!(*q >= '0' && *q <= '9'))
      return false;
    while (*q >= '0' && *q <= '9')
      q++;
    p = q;
  }
  while (*p == ' ' || *p == '\t')
    p++;
  if (*p)
    return false;
  v = atof(start);
  return true;
}

// A key's own value, read as a string (the (const char *) cast matters: a bare
// NULL is the integer 0 and picks the GetFloat(int keySymbol, ...) overload,
// which looks up symbol 0 and returns the default, so every flag read as off:
// the first build did that, and vvis_occluder_check.py's own material table
// caught it). A flag that removes occlusion is on when it is nonzero or not a
// clean number; $nocull, which adds occlusion, only when it is a clean nonzero
// number.
bool KeyOn(KeyValues *k) {
  double v;
  return !CleanNumber(k->GetString((const char *)NULL, ""), v) || v != 0;
}
bool KeyOnStrict(KeyValues *k) {
  double v;
  // whole part nonzero: an integer read (atoi, as bspwalk's GetInt) takes "0.5" as 0, so a
  // fraction below 1 must not make a face two-sided
  return CleanNumber(k->GetString((const char *)NULL, ""), v) && fabs(v) >= 1.0;
}
// $alpha is opaque only as a clean number of at least 1.
bool CleanAtLeastOne(KeyValues *k) {
  double v;
  return CleanNumber(k->GetString((const char *)NULL, ""), v) && v >= 1.0;
}

// OR-s the flags of every key under kv (all depths) into f.
void ScanKeys(KeyValues *kv, MatFacts &f, bool inProxies) {
  for (KeyValues *k = kv->GetFirstSubKey(); k; k = k->GetNextKey()) {
    const char *name = k->GetName();
    // The proxy rule (vvis_occluder_check.py applies the same one): anywhere
    // under a Proxies block, a key (a block or a value) whose name contains
    // "alpha", or a value that contains "alpha" or "$translucent" (case
    // ignored), marks a proxy that can make the surface see-through at run
    // time (AlphaFade, a fade with resultVar $alpha, ...).
    if (inProxies && Q_stristr(name, "alpha"))
      f.alphaProxy = true;
    if (k->GetFirstSubKey()) {
      ScanKeys(k, f, inProxies || !Q_stricmp(name, "Proxies"));
      continue;
    }
    if (inProxies) {
      const char *val = k->GetString((const char *)NULL, "");
      if (Q_stristr(val, "alpha") || Q_stristr(val, "$translucent"))
        f.alphaProxy = true;
      continue;
    }
    if (!Q_stricmp(name, "$translucent"))
      f.translucent |= KeyOn(k);
    else if (!Q_stricmp(name, "$alphatest"))
      f.alphatest |= KeyOn(k);
    else if (!Q_stricmp(name, "$additive"))
      f.additive |= KeyOn(k);
    else if (!Q_stricmp(name, "$alpha"))
      f.alphaBelowOne |= !CleanAtLeastOne(k);
    else if (!Q_stricmp(name, "$vertexalpha"))
      f.vertexAlpha |= KeyOn(k);
    else if (!Q_stricmp(name, "$distancealpha"))
      f.distanceAlpha |= KeyOn(k);
    else if (!Q_stricmp(name, "$decal"))
      f.decal |= KeyOn(k);
    else if (!Q_stricmp(name, "$depthblend"))
      f.depthBlend |= KeyOn(k);
    else if (!Q_stricmp(name, "$softedges"))
      f.softEdges |= KeyOn(k);
    else if (!Q_stricmp(name, "$nocull"))
      f.nocull |= KeyOnStrict(k);
    else if (!Q_stricmp(name, "%compilenodraw") || !Q_stricmp(name, "$no_draw"))
      f.toolNodraw |= KeyOn(k);
    else if (!Q_stricmp(name, "%compilewater") ||
             !Q_stricmp(name, "%compileslime") ||
             !Q_stricmp(name, "%compilefog"))
      f.toolWater |= KeyOn(k);
    else if (!Q_stricmp(name, "%compilesky") ||
             !Q_stricmp(name, "%compile2dsky"))
      f.toolSky |= KeyOn(k);
    else if (!Q_stricmp(name, "%compiletrigger"))
      f.toolTrigger |= KeyOn(k);
    else if (!Q_stricmp(name, "%compileclip") ||
             !Q_stricmp(name, "%compileplayerclip") ||
             !Q_stricmp(name, "%compilenpcclip"))
      f.toolClip |= KeyOn(k);
    else if (!Q_stricmp(name, "%compilehint") ||
             !Q_stricmp(name, "%compileskip"))
      f.toolHintSkip |= KeyOn(k);
    else if (!Q_stricmp(name, "%compileinvisible"))
      f.toolInvisible |= KeyOn(k);
    else if (!Q_stricmp(name, "%compileorigin") ||
             !Q_stricmp(name, "%compileareaportal") ||
             !Q_stricmp(name, "%compileoccluder") ||
             !Q_stricmp(name, "%compileblocklight"))
      f.toolOther |= KeyOn(k);
  }
}

// The file of a material name or a patch's include: slashes made '/', leading
// slashes, an optional "materials/" and a trailing ".vmt" (case ignored)
// dropped, then "materials/" and ".vmt" put back. vvis_occluder_check.py's
// vmt_path does the same.
void VmtPath(const char *pszName, char *out, int outSize) {
  char tmp[MAX_PATH];
  Q_strncpy(tmp, pszName, sizeof(tmp));
  Q_FixSlashes(tmp, '/');
  const char *p = tmp;
  while (*p == '/')
    p++;
  if (!Q_strnicmp(p, "materials/", 10))
    p += 10;
  char name[MAX_PATH];
  Q_strncpy(name, p, sizeof(name));
  int len = Q_strlen(name);
  if (len >= 4 && !Q_stricmp(name + len - 4, ".vmt"))
    name[len - 4] = 0;
  Q_snprintf(out, outSize, "materials/%s.vmt", name);
}

// Reads the material's file (VmtPath) into f. False when it (or an include)
// is missing or does not parse; f.read says the same.
bool ReadVmt(const char *pszName, int depth, MatFacts &f) {
  char path[MAX_PATH];
  VmtPath(pszName, path, sizeof(path));
  CUtlBuffer buf(0, 0, CUtlBuffer::TEXT_BUFFER);
  if (!ReadVmtFile(path, buf))
    return f.read = false;
  KeyValues *kv = new KeyValues("vmt");
  bool ok = kv->LoadFromBuffer(path, buf);
  if (ok) {
    const char *shader = kv->GetName();
    if (!Q_stricmp(shader, "patch")) {
      const char *inc = kv->GetString("include", "");
      ok = false;
      if (inc[0] && depth < 4)
        ok = ReadVmt(inc, depth + 1, f);
      ScanKeys(kv, f, false); // insert / replace blocks
    } else {
      Q_strncpy(f.shader, shader, sizeof(f.shader));
      ScanKeys(kv, f, false);
    }
  }
  kv->deleteThis();
  return f.read = ok;
}

// ---------------------------------------------------------------------------
// planar occluders: faces and the components they form

struct FaceInst {
  int face;
  int key;      // the planenum it is drawn on (planenum ^ 1 for the back of a two-sided face)
  bool twoSided;
  V3 n;
  double d;
  std::vector<V3> pts; // counter-clockwise seen from the front
};

struct Comp {
  Frame f;            // the slab's middle plane: f.d and f.o are shifted by the mid of dlo..dhi
  double dlo, dhi;    // the range of the vertices' distances from the planenum plane (build only)
  double delta;       // half the slab's thickness: largest distance of a vertex from f's plane
  double bb3[6];      // 3D bounds of its faces
  double bb2[4];      // 2D bounds
  std::vector<V2> seg; // outline: pairs of points, the component on the left
  std::vector<int> polyStart; // faces in 2D (counter-clockwise), CSR
  std::vector<V2> poly;
};

// The half-thickness of the slab a component is tested over: the largest
// distance of one of its vertices from the slab's middle plane, padded; 0 when
// every vertex lies exactly on it.
double SlabDelta(const Comp &c) { return c.delta > 0 ? c.delta + 1e-6 : 0.0; }

// A component as one cluster sees it: the cluster's leaf clipped to the
// component's plane (empty when the cluster is not one leaf, or the component
// is not flat), and the outline edges that lie on that leaf's walls.
struct CompUse {
  int comp;
  int lStart, lCount;       // into s_LPoly
  int remStart, remCount;   // into s_Removed (sorted outline edge indices)
  int shape;                // uses of a cluster with the same slab frame and leaf polygon share it
};

// ---------------------------------------------------------------------------
// displacements

struct DispMember {
  int face;
  int n;                 // vertices per side
  V3 corner[4];          // base quad, in grid order (corner 0 = start)
  std::vector<double> h; // heights above the base plane, [i * n + j]
  std::vector<V3> pos;   // the vertices, [i * n + j]
  std::vector<V2> proj;  // the vertices projected onto the group's plane, in its 2D
  std::vector<V2> hull;  // convex hull of proj, counter-clockwise: covers every cell
  std::vector<double> cellBox; // per cell [i * (n - 1) + j]: min x, min y, max x, max y
                               // of the cell grown by EPS_GROW (what ClipOverQuad clips to)
  V2 quad[4];            // the base quad in 2D, counter-clockwise
  double hmin, hmax;
  double bb2[4];
  double bb2G[4];        // bounds of the hull grown by EPS_GROW
  double bb3[6];
};

struct DispGroup {
  Frame f; // base plane, n = up
  std::vector<int> members;
  std::vector<V2> seg; // outline of the union of the quads
  double bb2[4];
};

// ---------------------------------------------------------------------------
// the tables

std::vector<Comp> s_Comps;
std::vector<std::vector<CompUse>> s_Fwd, s_Rev; // per cluster
// The box test of every use, beside the use (same index), so that a cluster's
// list is scanned without touching the components: the 3D bounds and the pad
// BoxesMeet takes (delta + EPS_COVER).
struct UseBox {
  double lo[3], hi[3], pad;
};
std::vector<std::vector<UseBox>> s_FwdBox, s_RevBox;
// BoxesMeet(c.bb3, b, c.delta + EPS_COVER), on the copy.
inline bool UseBoxMeets(const UseBox &u, const double b[6]) {
  for (int k = 0; k < 3; k++)
    if (u.lo[k] > b[k + 3] + u.pad || b[k] > u.hi[k] + u.pad)
      return false;
  return true;
}
std::vector<V2> s_LPoly;
std::vector<int> s_Removed;
std::vector<DispMember> s_Disps;
std::vector<DispGroup> s_Groups;
std::vector<std::vector<int>> s_ClusterGroups;

struct Counts {
  long long tests = 0, planar = 0, disp = 0;
#ifdef OCC_PROFILE
  // Where the time goes (build with /DOCC_PROFILE; not in the normal build).
  // [0] forward, [1] reverse. cover[]: CoverOneWay calls and how far they get.
  long long scan[2] = {0, 0}, box[2] = {0, 0}, cover[2][8] = {{0}, {0}};
  long long grp[8] = {0};     // HeightfieldBlocks stages
  long long foundFwd = 0, foundFwdNoRev = 0; // forward proof found / reverse did not
  long long xsCalls = 0, xsPoints = 0, xsKept = 0, xsWin = 0; // cross-sections: calls, points, points kept by the hull filter, window vertices
  unsigned long long cyc[16] = {0}; // rdtsc cycles: block, fwd loop, fwd cover, rev loop, rev cover, disp loop,
                                    // 6 side tests, 7 first CrossSection, 8 second, 9 leaf clip, 10 outline loop, 11 SideOfSurface
#endif
};
std::mutex s_CountLock;
std::vector<Counts *> s_AllCounts;
thread_local Counts *t_Counts = NULL;

#ifdef OCC_PROFILE
Counts s_Prof; // the profile counters of every thread, summed by Occluders_Report
void ProfAdd(Counts &t, const Counts &c) {
  t.foundFwd += c.foundFwd;
  t.foundFwdNoRev += c.foundFwdNoRev;
  t.xsCalls += c.xsCalls;
  t.xsPoints += c.xsPoints;
  t.xsKept += c.xsKept;
  t.xsWin += c.xsWin;
  for (int d = 0; d < 2; d++) {
    t.scan[d] += c.scan[d];
    t.box[d] += c.box[d];
    for (int k = 0; k < 8; k++)
      t.cover[d][k] += c.cover[d][k];
  }
  for (int k = 0; k < 8; k++)
    t.grp[k] += c.grp[k];
  for (int k = 0; k < 16; k++)
    t.cyc[k] += c.cyc[k];
}
#endif

Counts &MyCounts() {
  if (!t_Counts) {
    t_Counts = new Counts;
    std::lock_guard<std::mutex> lock(s_CountLock);
    s_AllCounts.push_back(t_Counts);
  }
  return *t_Counts;
}

// per-thread scratch
// What the components of one shape share for one window triple and direction:
// the side tests, both cross-sections and the clip, hence C. The cluster's uses
// are sorted by shape, so the first use that meets the windows' box computes
// it and the following ones of its shape reuse it. status: 1 a window is not
// clear of the slab, 2 nothing robust to cover, 3 C is ready.
struct ShapeCover {
  int shape = -1;
  int status = 0;
  bool useLeaf = false;
  double cb[4];
  std::vector<V2> C;
};
struct Scratch {
  std::vector<V2> a, b, c, tmp, pts;
  std::vector<V3> p3a, p3b, p3c;
  ShapeCover cov;
};
thread_local Scratch *t_Scratch = NULL;
Scratch &MyScratch() {
  if (!t_Scratch)
    t_Scratch = new Scratch; // lives as long as the thread; a few KB
  return *t_Scratch;
}

// ---------------------------------------------------------------------------
// building the planar components

V3 FaceVertex(const dface_t &f, int k) {
  int e = dsurfedges[f.firstedge + k];
  int v = e >= 0 ? dedges[e].v[0] : dedges[-e].v[1];
  return ToV3(dvertexes[v].point);
}


int FindRoot(std::vector<int> &p, int i) {
  while (p[i] != i) {
    p[i] = p[p[i]];
    i = p[i];
  }
  return i;
}

// Builds the components of one oriented plane's face instances. Two faces
// join only along an edge they share exactly: the same two vertex positions,
// in opposite directions. Then the drawn triangles meet along that edge with
// no crack, and the union of the faces is one continuous surface. An edge
// that is not shared exactly (a partial overlap, a T-junction, a near miss)
// stays on the outline: a line may pass through the slit there.
void BuildPlaneComponents(const std::vector<FaceInst> &all,
                          const std::vector<int> &ids,
                          std::vector<std::vector<int>> &instComps) {
  Frame fr;
  fr.n = all[ids[0]].n;
  fr.d = all[ids[0]].d;
  MakeBasis(fr.n, fr.u, fr.v);
  V3 p0 = all[ids[0]].pts[0];
  fr.o = p0 - fr.n * fr.Dist(p0);

  int ni = (int)ids.size();
  std::vector<std::vector<V2>> polys(ni);
  std::vector<std::vector<V3>> pts3(ni);
  // directed edges by their exact endpoints
  typedef std::array<double, 6> EdgeKey;
  std::map<EdgeKey, std::vector<std::pair<int, int>>> directed; // -> (inst, edge)
  auto key = [](const V3 &a, const V3 &b) {
    return EdgeKey{{a.x, a.y, a.z, b.x, b.y, b.z}};
  };
  for (int k = 0; k < ni; k++) {
    const FaceInst &fi = all[ids[k]];
    pts3[k] = fi.pts;
    for (const V3 &p : fi.pts)
      polys[k].push_back(fr.To2(p));
    if (SignedArea2(polys[k]) < 0) {
      std::reverse(polys[k].begin(), polys[k].end());
      std::reverse(pts3[k].begin(), pts3[k].end());
    }
    size_t n = pts3[k].size();
    for (size_t e = 0; e < n; e++)
      directed[key(pts3[k][e], pts3[k][(e + 1) % n])].push_back({k, (int)e});
  }

  // an edge is interior when it occurs exactly once each way
  std::vector<int> parent(ni);
  for (int k = 0; k < ni; k++)
    parent[k] = k;
  std::vector<std::vector<char>> interior(ni);
  for (int k = 0; k < ni; k++)
    interior[k].assign(pts3[k].size(), 0);
  for (auto &kv : directed) {
    const EdgeKey &f = kv.first;
    auto it = directed.find(EdgeKey{{f[3], f[4], f[5], f[0], f[1], f[2]}});
    if (it == directed.end() || kv.second.size() != 1 || it->second.size() != 1)
      continue;
    int a = kv.second[0].first, b = it->second[0].first;
    if (a == b)
      continue;
    interior[a][kv.second[0].second] = 1;
    parent[FindRoot(parent, a)] = FindRoot(parent, b);
  }

  std::map<int, int> rootToComp;
  for (int k = 0; k < ni; k++) {
    int r = FindRoot(parent, k);
    if (!rootToComp.count(r)) {
      rootToComp[r] = (int)s_Comps.size();
      s_Comps.push_back(Comp());
      Comp &c = s_Comps.back();
      c.f = fr;
      c.delta = 0;
      c.dlo = 1e300;
      c.dhi = -1e300;
      for (int a = 0; a < 3; a++) {
        c.bb3[a] = 1e300;
        c.bb3[a + 3] = -1e300;
      }
    }
    int ci = rootToComp[r];
    Comp &c = s_Comps[ci];
    instComps[ids[k]].push_back(ci);
    c.polyStart.push_back((int)c.poly.size());
    for (const V2 &p : polys[k])
      c.poly.push_back(p);
    size_t n = pts3[k].size();
    for (size_t e = 0; e < n; e++) {
      // outline: counter-clockwise edges, the component on their left
      if (!interior[k][e]) {
        c.seg.push_back(polys[k][e]);
        c.seg.push_back(polys[k][(e + 1) % n]);
      }
      const V3 &p = pts3[k][e];
      double dist = fr.Dist(p);
      c.dlo = std::min(c.dlo, dist);
      c.dhi = std::max(c.dhi, dist);
      double q[3] = {p.x, p.y, p.z};
      for (int a = 0; a < 3; a++) {
        c.bb3[a] = std::min(c.bb3[a], q[a]);
        c.bb3[a + 3] = std::max(c.bb3[a + 3], q[a]);
      }
    }
  }
  for (auto &rc : rootToComp) {
    Comp &c = s_Comps[rc.second];
    c.polyStart.push_back((int)c.poly.size());
    Bounds2(c.poly, c.bb2);
    // The slab runs from the lowest to the highest vertex of the component:
    // centre the plane in it, so a component that lies all on one side of the
    // planenum plane (VBSP's welded vertices) is half as thick as it is far
    // off. The 2D basis is unchanged (u and v are along the plane).
    double mid = 0.5 * (c.dlo + c.dhi);
    c.f.d += mid;
    c.f.o = c.f.o + c.f.n * mid;
    c.delta = 0.5 * (c.dhi - c.dlo);
  }
}

// ---------------------------------------------------------------------------
// leaves

struct LeafPlane {
  V3 n;
  double d; // inside: n.x >= d
};

// The bounding planes of every leaf, from the tree path to it.
void LeafPlanes(std::vector<std::vector<LeafPlane>> &out) {
  out.assign(numleafs, std::vector<LeafPlane>());
  if (nummodels < 1)
    return;
  struct Item {
    int node;
    std::vector<LeafPlane> path;
  };
  std::vector<Item> stack;
  stack.push_back({dmodels[0].headnode, {}});
  while (!stack.empty()) {
    Item it = std::move(stack.back());
    stack.pop_back();
    const dnode_t &nd = dnodes[it.node];
    const dplane_t &pl = dplanes[nd.planenum];
    V3 n = ToV3(pl.normal);
    for (int c = 0; c < 2; c++) {
      std::vector<LeafPlane> path = it.path;
      path.push_back(c == 0 ? LeafPlane{n, (double)pl.dist}
                            : LeafPlane{n * -1.0, -(double)pl.dist});
      int child = nd.children[c];
      if (child >= 0)
        stack.push_back({child, std::move(path)});
      else if (-1 - child < numleafs)
        out[-1 - child] = std::move(path);
    }
  }
}

// ---------------------------------------------------------------------------
// building the displacement groups

// Why BuildDispMember left a displacement out.
enum DispSkip { DISP_OK, DISP_NOT_OPAQUE, DISP_PROBLEM, DISP_FOLDED, DISP_WINDING };

DispSkip BuildDispMember(int face, OccClass cls, DispMember &m, Frame &base,
                         bool &sideways) {
  sideways = false;
  if (cls == OCC_NONE)
    return DISP_NOT_OPAQUE;
  const dface_t &f = dfaces[face];
  if (DispFaceProblem(&f))
    return DISP_PROBLEM;
  const ddispinfo_t &di = g_dispinfo[f.dispinfo];
  const dplane_t &pl = dplanes[f.planenum];
  // dface_t.planenum is the face's own plane, facing the way the face is
  // drawn (VBSP writes the odd plane of a pair for a face that faces the
  // negative way; side only repeats planenum & 1). VRAD reads it the same way.
  base.n = ToV3(pl.normal);
  base.d = pl.dist;
  V3 pts[4];
  for (int k = 0; k < 4; k++)
    pts[k] = FaceVertex(f, k);
  // CCoreDispSurface::FindSurfPointStartIndex / AdjustSurfPointData
  int start = 0;
  double best = 1e300;
  V3 sp = ToV3(di.startPosition);
  for (int k = 0; k < 4; k++) {
    V3 dd = sp - pts[k];
    double d2 = Dot(dd, dd);
    if (d2 < best) {
      best = d2;
      start = k;
    }
  }
  for (int k = 0; k < 4; k++)
    m.corner[k] = pts[(k + start) % 4];
  m.face = face;
  m.n = (1 << di.power) + 1;
  int n = m.n;
  m.h.resize((size_t)n * n);
  m.pos.resize((size_t)n * n);
  m.hmin = 1e300;
  m.hmax = -1e300;
  for (int a = 0; a < 3; a++) {
    m.bb3[a] = 1e300;
    m.bb3[a + 3] = -1e300;
  }
  std::vector<V3> flatPts((size_t)n * n);
  // CCoreDispInfo::GenerateDispSurf (public/builddisp.cpp), operation for
  // operation in float32 as the engine runs it, so these positions are the bits
  // the engine draws and two members' shared edge is compared as drawn: the
  // base quad's edge vectors scaled by 1/(n-1), the segment between the two
  // opposite edge points scaled again, flat = end point + step * j, and the
  // vertex = flat + vector * distance (a BSP's displacements have no elevation
  // or subdivision offset). vvis_occluder_check.py builds them the same way,
  // written apart in numpy float32.
  float pt[4][3];
  for (int k = 0; k < 4; k++) {
    pt[k][0] = (float)m.corner[k].x;
    pt[k][1] = (float)m.corner[k].y;
    pt[k][2] = (float)m.corner[k].z;
  }
  float ooInt = 1.0f / (float)(n - 1);
  float edge0[3], edge1[3];
  for (int a = 0; a < 3; a++) {
    edge0[a] = (pt[1][a] - pt[0][a]) * ooInt;
    edge1[a] = (pt[2][a] - pt[3][a]) * ooInt;
  }
  for (int i = 0; i < n; i++) {
    float end0[3], step[3];
    for (int a = 0; a < 3; a++) {
      float s0 = edge0[a] * (float)i;
      float s1 = edge1[a] * (float)i;
      end0[a] = s0 + pt[0][a];
      float end1 = s1 + pt[3][a];
      float seg = end1 - end0[a];
      step[a] = seg * ooInt;
    }
    for (int j = 0; j < n; j++) {
      const CDispVert &dv = g_DispVerts[di.m_iDispVertStart + i * n + j];
      const float vec[3] = {dv.m_vVector.x, dv.m_vVector.y, dv.m_vVector.z};
      float flat[3], vert[3];
      for (int a = 0; a < 3; a++) {
        float sj = step[a] * (float)j;
        flat[a] = end0[a] + sj;
        float off = vec[a] * dv.m_flDist;
        vert[a] = flat[a] + off;
      }
      V3 flatD = {flat[0], flat[1], flat[2]};
      V3 pos = {vert[0], vert[1], vert[2]};
      V3 off = pos - flatD;
      double up = Dot(off, base.n);
      V3 lat = off - base.n * up;
      if (std::sqrt(Dot(lat, lat)) > EPS_LATERAL)
        sideways = true;
      flatPts[i * n + j] = flatD;
      double h = base.Dist(pos);
      m.h[i * n + j] = h;
      m.pos[i * n + j] = pos;
      m.hmin = std::min(m.hmin, h);
      m.hmax = std::max(m.hmax, h);
      double q[3] = {pos.x, pos.y, pos.z};
      for (int a = 0; a < 3; a++) {
        m.bb3[a] = std::min(m.bb3[a], q[a]);
        m.bb3[a + 3] = std::max(m.bb3[a + 3], q[a]);
      }
    }
  }
  // The winding: the engine draws a displacement's triangles in the grid's
  // index order, and the base face's vertices (hence the flat cells) wind
  // clockwise seen from the front, as VBSP writes every face; the front, which
  // this file takes to be the side the base normal points to, is the side the
  // triangles' winding says. A grid that turns the other way is drawn from the
  // other side and is not used.
  //
  // Every cell, projected along the base normal, must be strictly convex and
  // turn the way the flat cell does (clockwise): then it is one piece of a
  // surface over the plane, whichever way its diagonal runs. The turn at a
  // corner is n . (e1 x e2) of the two edges there, which is the 2D cross
  // product of their projections. It must stay that way when each vertex moves
  // by EPS_LATERAL: the cross product of the two edges changes by at most
  // 2 d (|e1| + |e2|) + 4 d^2 when each of the three vertices moves by d and
  // so each edge by 2 d, so the margin is that plus EPS_CELL.
  auto turn = [&](const V3 *c, int k) {
    return Dot(Cross(c[(k + 1) % 4] - c[k], c[(k + 2) % 4] - c[(k + 1) % 4]),
               base.n);
  };
  V3 fc[4] = {flatPts[0], flatPts[n], flatPts[n + 1], flatPts[1]};
  if (turn(fc, 0) >= 0)
    return DISP_WINDING;
  for (int i = 0; i + 1 < n; i++)
    for (int j = 0; j + 1 < n; j++) {
      V3 c[4] = {m.pos[i * n + j], m.pos[(i + 1) * n + j],
                 m.pos[(i + 1) * n + j + 1], m.pos[i * n + j + 1]};
      for (int k = 0; k < 4; k++) {
        V3 e1 = c[(k + 1) % 4] - c[k], e2 = c[(k + 2) % 4] - c[(k + 1) % 4];
        double margin =
            2 * EPS_LATERAL * (std::sqrt(Dot(e1, e1)) + std::sqrt(Dot(e2, e2))) +
            4 * EPS_LATERAL * EPS_LATERAL + EPS_CELL;
        if (-turn(c, k) <= margin)
          return DISP_FOLDED;
      }
    }
  return DISP_OK;
}

// Vertex indices along quad edge k (corner k to corner k+1) of an n x n grid
// whose corner 0 is (0,0), 1 is (n-1,0), 2 is (n-1,n-1), 3 is (0,n-1).
int EdgeVertex(int n, int k, int s) {
  switch (k) {
  case 0: return s * n;                       // (s, 0)
  case 1: return (n - 1) * n + s;             // (n-1, s)
  case 2: return (n - 1 - s) * n + (n - 1);   // (n-1-s, n-1)
  default: return (n - 1 - s);                // (0, n-1-s)
  }
}

bool QuadsOverlap(const V2 *a, const V2 *b) {
  // separating axis test on the edges of both (counter-clockwise quads);
  // touching along an edge is not an overlap
  const V2 *q[2] = {a, b};
  for (int s = 0; s < 2; s++)
    for (int e = 0; e < 4; e++) {
      V2 p0 = q[s][e], p1 = q[s][(e + 1) % 4];
      V2 ed = p1 - p0;
      double len = std::sqrt(ed.x * ed.x + ed.y * ed.y);
      if (len < 1e-9)
        continue;
      double nx = ed.y / len, ny = -ed.x / len; // outward
      double lim = nx * p0.x + ny * p0.y;
      double mn = 1e300;
      for (int k = 0; k < 4; k++)
        mn = std::min(mn, nx * q[1 - s][k].x + ny * q[1 - s][k].y);
      if (mn >= lim - 1e-3)
        return false;
    }
  return true;
}

void FinishGroup(DispGroup &g, const std::vector<std::pair<int, int>> &sewn) {
  // outline: the edges of the member's boundary cells along every grid edge
  // that is not sewn to another member's edge (a polyline of vertices as moved
  // by the displacement, not the straight base quad edge)
  for (int mi : g.members) {
    DispMember &m = s_Disps[mi];
    for (int e = 0; e < 4; e++) {
      bool inner = false;
      for (const auto &s : sewn)
        inner = inner || (s.first == mi && s.second == e);
      if (inner)
        continue;
      for (int k = 0; k + 1 < m.n; k++) {
        g.seg.push_back(m.proj[EdgeVertex(m.n, e, k)]);
        g.seg.push_back(m.proj[EdgeVertex(m.n, e, k + 1)]);
      }
    }
  }
  g.bb2[0] = g.bb2[1] = 1e300;
  g.bb2[2] = g.bb2[3] = -1e300;
  for (int mi : g.members) {
    const DispMember &m = s_Disps[mi];
    g.bb2[0] = std::min(g.bb2[0], m.bb2[0]);
    g.bb2[1] = std::min(g.bb2[1], m.bb2[1]);
    g.bb2[2] = std::max(g.bb2[2], m.bb2[2]);
    g.bb2[3] = std::max(g.bb2[3], m.bb2[3]);
  }
}

// ---------------------------------------------------------------------------
// the tests

void WinBounds(const visvec_t *w, int n, double b[6]) {
  b[0] = b[1] = b[2] = 1e300;
  b[3] = b[4] = b[5] = -1e300;
  for (int i = 0; i < n; i++) {
    b[0] = std::min(b[0], w[i].x);
    b[1] = std::min(b[1], w[i].y);
    b[2] = std::min(b[2], w[i].z);
    b[3] = std::max(b[3], w[i].x);
    b[4] = std::max(b[4], w[i].y);
    b[5] = std::max(b[5], w[i].z);
  }
}

bool BoxesMeet(const double a[6], const double b[6], double pad) {
  for (int k = 0; k < 3; k++)
    if (a[k] > b[k + 3] + pad || b[k] > a[k + 3] + pad)
      return false;
  return true;
}

// All points of w at signed distance > m (front) or < -m (back) of frame f.
bool AllBeyond(const Frame &f, const visvec_t *w, int n, double m, bool front) {
  for (int i = 0; i < n; i++) {
    double d = f.Dist(ToV3(w[i]));
    if (front ? !(d > m) : !(d < -m))
      return false;
  }
  return true;
}

// Where the segments from the points of X (in front of the plane offset e)
// to those of Y (behind it) cross that offset plane, in f's 2D, appended.
void CrossPoints(const Frame &f, double e, const visvec_t *X, int nx,
                 const visvec_t *Y, int ny, std::vector<V2> &out) {
  for (int i = 0; i < nx; i++) {
    V3 x = ToV3(X[i]);
    double dx = f.Dist(x) - e;
    for (int j = 0; j < ny; j++) {
      V3 y = ToV3(Y[j]);
      double dy = f.Dist(y) - e;
      double t = dx / (dx - dy);
      out.push_back(f.To2(x + (y - x) * t));
    }
  }
}

// The cross-section of the segments from X to Y, over the plane (delta 0) or
// over the slab |dist| <= delta, as a counter-clockwise hull in c.
void CrossSection(const Frame &f, double delta, const visvec_t *X, int nx,
                  const visvec_t *Y, int ny, std::vector<V2> &c) {
  Scratch &sc = MyScratch();
  sc.pts.clear();
  if (delta <= 0) {
    CrossPoints(f, 0, X, nx, Y, ny, sc.pts);
  } else {
    CrossPoints(f, delta, X, nx, Y, ny, sc.pts);
    CrossPoints(f, -delta, X, nx, Y, ny, sc.pts);
  }
#ifdef OCC_PROFILE
  {
    Counts &pc = MyCounts();
    pc.xsCalls++;
    pc.xsPoints += (long long)sc.pts.size();
    pc.xsWin += nx + ny;
  }
#endif
  Hull2(sc.pts, c);
#ifdef OCC_PROFILE
  MyCounts().xsKept += (long long)c.size();
#endif
}

#ifdef OCC_PROFILE
#define PROFC(stage) (MyCounts().cover[forward ? 0 : 1][stage]++)
#else
#define PROFC(stage) ((void)0)
#endif
// The part of one direction of the planar test that the components of one
// shape share: the side tests, the cross-sections and the clip to the leaf
// (see CoverOneWay for the argument). Fills cv; returns its status.
int CoverCommon(const Comp &c, const CompUse &u, const visvec_t *A, int na,
                const visvec_t *M, int nm, const visvec_t *B, int nb,
                bool forward, Scratch &sc, ShapeCover &cv) {
  double delta = SlabDelta(c);
  double m = EPS_SIDE + delta;
#ifdef OCC_PROFILE
  unsigned long long q0 = __rdtsc();
  struct SideTimer {
    unsigned long long q0;
    bool done;
    ~SideTimer() {
      if (!done)
        MyCounts().cyc[6] += __rdtsc() - q0;
    }
  } sideTimer = {q0, false};
#endif
  if (!AllBeyond(c.f, A, na, m, true) || !AllBeyond(c.f, B, nb, m, false))
    return 1;
  PROFC(1);
  bool same = (M == A) || (M == B);
  bool mOk = !same && AllBeyond(c.f, M, nm, m, forward);
#ifdef OCC_PROFILE
  unsigned long long q1 = __rdtsc();
  MyCounts().cyc[6] += q1 - q0;
  sideTimer.done = true;
#endif

  CrossSection(c.f, delta, A, na, B, nb, sc.a);
#ifdef OCC_PROFILE
  unsigned long long q2 = __rdtsc();
  MyCounts().cyc[7] += q2 - q1;
#endif
  if (sc.a.size() < 3)
    return 2;
  PROFC(2);
  cv.useLeaf = false;
  if (mOk) {
    if (forward)
      CrossSection(c.f, delta, M, nm, B, nb, sc.b);
    else
      CrossSection(c.f, delta, A, na, M, nm, sc.b);
    if (sc.b.size() < 3)
      return 2;
    ClipConvex(sc.a, sc.b, sc.tmp);
  }
#ifdef OCC_PROFILE
  unsigned long long q3 = __rdtsc();
  MyCounts().cyc[8] += q3 - q2;
#endif
  // the crossing is between W and T inside the current leaf when M is
  // strictly on its side, or when there is no separate M (first step: the
  // base portal is the way into the current leaf)
  if ((mOk || same) && u.lCount >= 3) {
    sc.b.assign(s_LPoly.begin() + u.lStart,
                s_LPoly.begin() + u.lStart + u.lCount);
    ClipConvex(sc.a, sc.b, sc.tmp);
    cv.useLeaf = true;
  }
#ifdef OCC_PROFILE
  unsigned long long q4 = __rdtsc();
  MyCounts().cyc[9] += q4 - q3;
#endif
  if (sc.a.size() < 3 || std::fabs(SignedArea2(sc.a)) < 1e-6)
    return 2; // nothing robust to cover: keep the window
  PROFC(3);
  cv.C = sc.a;
  Bounds2(cv.C, cv.cb);
  return 3;
}

// One direction of the planar test: the lines that cross A, then M, then B
// (M on A's side of the plane) meet component u.comp from its front at points
// inside it. forward: A = S, M = W, B = T; reverse: A = T, M = W, B = S, with
// the crossing between A and M (M on B's side). A line's crossing lies in
// cross(A, B), and in cross(M, B) (forward) or cross(A, M) (reverse) when M is
// strictly on the right side, and then also in the current leaf. The cluster's
// uses are sorted by shape (the same slab frame and leaf polygon), and what
// they share is computed once per shape and window triple (CoverCommon).
bool CoverOneWay(const CompUse &u, const visvec_t *A, int na, const visvec_t *M,
                 int nm, const visvec_t *B, int nb, bool forward) {
  const Comp &c = s_Comps[u.comp];
  Scratch &sc = MyScratch();
  ShapeCover &cv = sc.cov;
  PROFC(0);
  if (u.shape != cv.shape) {
    cv.shape = u.shape;
    cv.status = CoverCommon(c, u, A, na, M, nm, B, nb, forward, sc, cv);
  }
  if (cv.status != 3)
    return false;
  const std::vector<V2> &C = cv.C;
  const double *cb = cv.cb;
  double tol = cv.useLeaf ? EPS_BOUNDS : 0.0;
  if (cb[0] < c.bb2[0] - tol || cb[1] < c.bb2[1] - tol ||
      cb[2] > c.bb2[2] + tol || cb[3] > c.bb2[3] + tol)
    return false;
  PROFC(4);

  const int *rem = cv.useLeaf ? s_Removed.data() + u.remStart : NULL;
  int nrem = cv.useLeaf ? u.remCount : 0, ri = 0;
  int nseg = (int)c.seg.size() / 2;
  for (int i = 0; i < nseg; i++) {
    if (ri < nrem && rem[ri] == i) {
      ri++;
      continue;
    }
    const V2 &a = c.seg[2 * i], &b = c.seg[2 * i + 1];
    if (std::max(a.x, b.x) < cb[0] - EPS_COVER ||
        std::min(a.x, b.x) > cb[2] + EPS_COVER ||
        std::max(a.y, b.y) < cb[1] - EPS_COVER ||
        std::min(a.y, b.y) > cb[3] + EPS_COVER)
      continue;
    if (SegHitsGrown(a, b, C, EPS_COVER))
      return false;
  }
  PROFC(5);
  // C crosses no outline, so it is all inside or all outside: one point
  V2 cen = {0, 0};
  for (const V2 &p : C) {
    cen.x += p.x;
    cen.y += p.y;
  }
  cen.x /= C.size();
  cen.y /= C.size();
  for (size_t k = 0; k + 1 < c.polyStart.size(); k++) {
    int s = c.polyStart[k], e = c.polyStart[k + 1];
    if (PointInConvex(cen, &c.poly[s], e - s, 1e-7))
      return true;
  }
  return false;
}

// --- heightfields

// The part of 3D polygon p over the convex 2D quad q (counter-clockwise) of
// frame f, grown by EPS_GROW (EPS_LATERAL + 1e-3): a vertex may sit up to
// EPS_LATERAL sideways of where it is computed, so the triangles over a point
// can belong to any cell whose quad comes that close; growing every cell by
// more than that tests the point against all of them (conservative). The boxes
// that decide which cells and members are visited are grown the same way
// (GrownBounds).
void ClipOverQuad(const Frame &f, const V2 *q, int nq, std::vector<V3> &p,
                  std::vector<V3> &tmp) {
  for (int e = 0; e < nq && p.size() >= 1; e++) {
    V2 a = q[e], b = q[(e + 1) % nq];
    V2 ed = b - a;
    double len = std::sqrt(ed.x * ed.x + ed.y * ed.y);
    if (len < 1e-12)
      continue;
    double nx = -ed.y / len, ny = ed.x / len; // inward
    V3 N = f.u * nx + f.v * ny;
    V3 A3 = f.o + f.u * a.x + f.v * a.y;
    double dist = Dot(N, A3) - EPS_GROW;
    tmp.clear();
    size_t n = p.size();
    for (size_t i = 0; i < n; i++) {
      const V3 &c = p[i], &d = p[(i + 1) % n];
      double sc = Dot(N, c) - dist, sd = Dot(N, d) - dist;
      if (sc >= 0)
        tmp.push_back(c);
      if (n > 1 && (sc >= 0) != (sd >= 0)) {
        double t = sc / (sc - sd);
        tmp.push_back(c + (d - c) * t);
      }
    }
    p.swap(tmp);
  }
}

void Flat2Bounds(const std::vector<V3> &p, const Frame &f, double b[4]) {
  b[0] = b[1] = 1e300;
  b[2] = b[3] = -1e300;
  for (const V3 &q : p) {
    V2 t = f.To2(q);
    b[0] = std::min(b[0], t.x);
    b[1] = std::min(b[1], t.y);
    b[2] = std::max(b[2], t.x);
    b[3] = std::max(b[3], t.y);
  }
}

bool Boxes2Meet(const double a[4], const double b[4]) {
  return !(a[0] > b[2] || b[0] > a[2] || a[1] > b[3] || b[1] > a[3]);
}

// The cell quad (i, j) of member m, counter-clockwise.
void CellQuad(const DispMember &m, int i, int j, V2 q[4]) {
  int n = m.n;
  V2 c[4] = {m.proj[i * n + j], m.proj[(i + 1) * n + j],
             m.proj[(i + 1) * n + j + 1], m.proj[i * n + j + 1]};
  double s = 0;
  for (int k = 0; k < 4; k++)
    s += Cross2(c[k], c[(k + 1) % 4]);
  for (int k = 0; k < 4; k++)
    q[k] = s >= 0 ? c[k] : c[3 - k];
}

// above: every point of polygon p is more than EPS_H above the surface;
// otherwise: every point is more than EPS_H under it. Points over no member
// are not checked (the caller made sure there are none).
bool SideOfSurface(const DispGroup &g, const std::vector<V3> &p, bool above) {
  Scratch &sc = MyScratch();
#ifdef OCC_PROFILE
  struct Timer {
    unsigned long long t0 = __rdtsc();
    ~Timer() { MyCounts().cyc[11] += __rdtsc() - t0; }
  } sideOfSurfaceTimer;
#endif
  double pb[4];
  Flat2Bounds(p, g.f, pb);
  for (int mi : g.members) {
    const DispMember &m = s_Disps[mi];
    if (!Boxes2Meet(pb, m.bb2G))
      continue;
    sc.p3a = p;
    ClipOverQuad(g.f, m.hull.data(), (int)m.hull.size(), sc.p3a, sc.p3c);
    if (sc.p3a.empty())
      continue;
    double lo = 1e300, hi = -1e300;
    for (const V3 &q : sc.p3a) {
      double h = g.f.Dist(q);
      lo = std::min(lo, h);
      hi = std::max(hi, h);
    }
    if (above ? lo > m.hmax + EPS_H : hi < m.hmin - EPS_H)
      continue;
    double mb[4];
    Flat2Bounds(sc.p3a, g.f, mb);
    int n = m.n;
    for (int i = 0; i + 1 < n; i++)
      for (int j = 0; j + 1 < n; j++) {
        if (!Boxes2Meet(mb, &m.cellBox[((size_t)i * (n - 1) + j) * 4]))
          continue;
        V2 q[4];
        CellQuad(m, i, j, q);
        sc.p3b = sc.p3a;
        ClipOverQuad(g.f, q, 4, sc.p3b, sc.p3c);
        if (sc.p3b.empty())
          continue;
        double h00 = m.h[i * n + j], h10 = m.h[(i + 1) * n + j];
        double h11 = m.h[(i + 1) * n + j + 1], h01 = m.h[i * n + j + 1];
        double cmax = std::max(std::max(h00, h10), std::max(h11, h01));
        double cmin = std::min(std::min(h00, h10), std::min(h11, h01));
        for (const V3 &r : sc.p3b) {
          double h = g.f.Dist(r);
          if (above ? !(h > cmax + EPS_H) : !(h < cmin - EPS_H))
            return false;
        }
      }
  }
  return true;
}

#ifdef OCC_PROFILE
#define PROFG(stage) (MyCounts().grp[stage]++)
#else
#define PROFG(stage) ((void)0)
#endif
bool HeightfieldBlocks(const DispGroup &g, const visvec_t *S, int ns,
                       const visvec_t *T, int nt) {
  Scratch &sc = MyScratch();
  PROFG(0);
  // the projection of conv(S u T) must lie inside the union of the cells; its
  // bounds (the hull's own, the extremes of the points) first, which almost
  // every group fails before the hull is worth computing
  sc.pts.clear();
  double pb[4] = {1e300, 1e300, -1e300, -1e300};
  for (int i = 0; i < ns + nt; i++) {
    V2 p = g.f.To2(ToV3(i < ns ? S[i] : T[i - ns]));
    sc.pts.push_back(p);
    pb[0] = std::min(pb[0], p.x);
    pb[1] = std::min(pb[1], p.y);
    pb[2] = std::max(pb[2], p.x);
    pb[3] = std::max(pb[3], p.y);
  }
  if (pb[0] < g.bb2[0] || pb[1] < g.bb2[1] || pb[2] > g.bb2[2] ||
      pb[3] > g.bb2[3])
    return false;
  Hull2(sc.pts, sc.c);
  const std::vector<V2> &P = sc.c;
  if (P.size() < 3)
    return false;
  PROFG(1);
  for (size_t i = 0; i + 1 < g.seg.size(); i += 2) {
    const V2 &a = g.seg[i], &b = g.seg[i + 1];
    if (std::max(a.x, b.x) < pb[0] - EPS_COVER ||
        std::min(a.x, b.x) > pb[2] + EPS_COVER ||
        std::max(a.y, b.y) < pb[1] - EPS_COVER ||
        std::min(a.y, b.y) > pb[3] + EPS_COVER)
      continue;
    if (SegHitsGrown(a, b, P, EPS_COVER))
      return false;
  }
  V2 cen = {0, 0};
  for (const V2 &p : P) {
    cen.x += p.x;
    cen.y += p.y;
  }
  cen.x /= P.size();
  cen.y /= P.size();
  PROFG(2);
  // the centre is over at least one cell (the outline test above has shown
  // that no outline edge comes near the projection, so all of it is then over
  // a cell: the number of layers over a point only changes at the outline)
  bool inside = false;
  for (int mi : g.members) {
    const DispMember &m = s_Disps[mi];
    if (cen.x < m.bb2[0] || cen.y < m.bb2[1] || cen.x > m.bb2[2] ||
        cen.y > m.bb2[3])
      continue;
    for (int i = 0; i + 1 < m.n && !inside; i++)
      for (int j = 0; j + 1 < m.n && !inside; j++) {
        // PointInConvex lets a point sit 1e-7 outside an edge: the box is
        // grown by more than that
        const double *cb = &m.cellBox[((size_t)i * (m.n - 1) + j) * 4];
        if (cen.x < cb[0] - 1e-6 || cen.y < cb[1] - 1e-6 ||
            cen.x > cb[2] + 1e-6 || cen.y > cb[3] + 1e-6)
          continue;
        V2 q[4];
        CellQuad(m, i, j, q);
        inside = PointInConvex(cen, q, 4, 1e-7);
      }
    if (inside)
      break;
  }
  if (!inside)
    return false;
  PROFG(3);

  // S and T above the surface
  std::vector<V3> win;
  win.reserve(64);
  for (int i = 0; i < ns; i++)
    win.push_back(ToV3(S[i]));
  if (!SideOfSurface(g, win, true))
    return false;
  PROFG(4);
  win.clear();
  for (int i = 0; i < nt; i++)
    win.push_back(ToV3(T[i]));
  if (!SideOfSurface(g, win, true))
    return false;
  PROFG(5);

  // cutting planes Q: contain "up", normal along the projected way from S
  // to T, at fixed fractions of the gap between them and through the
  // highest grid point inside P (deterministic, at most 8)
  V2 cs = {0, 0}, ct = {0, 0};
  for (int i = 0; i < ns; i++) {
    V2 p = g.f.To2(ToV3(S[i]));
    cs.x += p.x / ns;
    cs.y += p.y / ns;
  }
  for (int i = 0; i < nt; i++) {
    V2 p = g.f.To2(ToV3(T[i]));
    ct.x += p.x / nt;
    ct.y += p.y / nt;
  }
  V2 dir = ct - cs;
  double len = std::sqrt(dir.x * dir.x + dir.y * dir.y);
  if (len < 1.0)
    return false;
  dir.x /= len;
  dir.y /= len;
  double sMax = -1e300, tMin = 1e300;
  for (int i = 0; i < ns; i++) {
    V2 p = g.f.To2(ToV3(S[i]));
    sMax = std::max(sMax, dir.x * p.x + dir.y * p.y);
  }
  for (int i = 0; i < nt; i++) {
    V2 p = g.f.To2(ToV3(T[i]));
    tMin = std::min(tMin, dir.x * p.x + dir.y * p.y);
  }
  if (!(tMin - sMax > 4 * EPS_SIDE))
    return false;
  PROFG(6);
  double offs[8];
  int noffs = 0;
  static const double fr[7] = {0.5, 0.25, 0.75, 0.125, 0.375, 0.625, 0.875};
  for (double f : fr)
    offs[noffs++] = sMax + f * (tMin - sMax);
  {
    double bestH = -1e300, bestOff = 0;
    for (int mi : g.members) {
      const DispMember &m = s_Disps[mi];
      for (int k = 0; k < m.n * m.n; k++) {
        const V2 &q = m.proj[k];
        double o = dir.x * q.x + dir.y * q.y;
        if (o <= sMax + EPS_SIDE || o >= tMin - EPS_SIDE)
          continue;
        if (m.h[k] > bestH && PointInConvex(q, P.data(), (int)P.size(), 0)) {
          bestH = m.h[k];
          bestOff = o;
        }
      }
    }
    if (bestH > -1e300)
      offs[noffs++] = bestOff;
  }
  V3 N = g.f.u * dir.x + g.f.v * dir.y;
  V3 Wd = Cross(g.f.n, N); // across Q, horizontal
  for (int k = 0; k < noffs; k++) {
    Frame q;
    q.n = N;
    q.d = offs[k] + Dot(g.f.o, N);
    // conv(S u T) n Q: S is behind Q, T in front of it
    sc.pts.clear();
    std::vector<V3> pts3;
    pts3.reserve((size_t)ns * nt);
    for (int i = 0; i < ns; i++) {
      V3 s = ToV3(S[i]);
      double ds = q.Dist(s);
      for (int j = 0; j < nt; j++) {
        V3 t = ToV3(T[j]);
        double dt = q.Dist(t);
        V3 x = s + (t - s) * (ds / (ds - dt));
        pts3.push_back(x);
        sc.pts.push_back({Dot(x, Wd), g.f.Dist(x)});
      }
    }
    // hull in (across, height); map back by matching points
    std::vector<V2> h2;
    std::vector<V2> copy = sc.pts;
    Hull2(copy, h2);
    if (h2.size() < 3)
      continue;
    std::vector<V3> poly;
    for (const V2 &hp : h2) {
      for (size_t i = 0; i < sc.pts.size(); i++)
        if (sc.pts[i].x == hp.x && sc.pts[i].y == hp.y) {
          poly.push_back(pts3[i]);
          break;
        }
    }
    if (SideOfSurface(g, poly, false)) {
      PROFG(7);
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Window-level check of the heightfield test (build with /DOCC_VERIFY; not in
// the normal build). When a displacement group drops a window pair, draws
// random segments between the two windows' points and requires each to cross
// a triangle of the group from its front going each way, with the engine's own
// triangulation of the grid (CCoreDispInfo's diagonals, front = the side the
// base face's normal points to). It trusts nothing of the cell bounds the
// test proved with. Counters go into the Occluders_Report line.
#ifdef OCC_VERIFY
struct VTri {
  V3 v0, e1, e2, n;
};
std::mutex s_VLock;
std::map<int, std::vector<VTri>> s_VTris;
long long s_VEvents = 0, s_VChecked = 0, s_VSegs = 0, s_VBad = 0;
int s_VStride = 1;

void VBuildGroup(int gi, std::vector<VTri> &out) {
  const DispGroup &g = s_Groups[gi];
  for (int mi : g.members) {
    const DispMember &m = s_Disps[mi];
    int n = m.n;
    std::vector<V3> flat((size_t)n * n);
    for (int i = 0; i < n; i++) {
      double fi = (double)i / (n - 1);
      V3 e0 = m.corner[0] + (m.corner[1] - m.corner[0]) * fi;
      V3 e1 = m.corner[3] + (m.corner[2] - m.corner[3]) * fi;
      for (int j = 0; j < n; j++)
        flat[i * n + j] = e0 + (e1 - e0) * ((double)j / (n - 1));
    }
    auto add = [&](int a, int b, int c) {
      VTri t;
      t.v0 = m.pos[a];
      t.e1 = m.pos[b] - m.pos[a];
      t.e2 = m.pos[c] - m.pos[a];
      t.n = Cross(t.e1, t.e2);
      V3 fn = Cross(flat[b] - flat[a], flat[c] - flat[a]);
      if (Dot(fn, g.f.n) < 0)
        t.n = t.n * -1.0;
      out.push_back(t);
    };
    for (int iv = 0; iv < n - 1; iv++)
      for (int iu = 0; iu < n - 1; iu++) {
        int ndx = iv * n + iu;
        if (ndx % 2 == 1) { // BuildTriTLtoBR
          add(ndx, ndx + n, ndx + 1);
          add(ndx + 1, ndx + n, ndx + n + 1);
        } else { // BuildTriBLtoTR
          add(ndx, ndx + n, ndx + n + 1);
          add(ndx, ndx + n + 1, ndx + 1);
        }
      }
  }
}

V3 VRandIn(const visvec_t *w, int n, unsigned long long &rng) {
  auto next = [&]() {
    rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
    return (double)((rng >> 11) & ((1ULL << 53) - 1)) / (double)(1ULL << 53);
  };
  double sum = 0;
  V3 p = {0, 0, 0};
  for (int i = 0; i < n; i++) {
    double wt = -std::log(next() + 1e-300);
    sum += wt;
    p = p + ToV3(w[i]) * wt;
  }
  return p * (1.0 / sum);
}

void VerifyDispBlock(int gi, const visvec_t *A, int na, const visvec_t *B,
                     int nb) {
  const std::vector<VTri> *tris;
  long long ev;
  {
    std::lock_guard<std::mutex> lock(s_VLock);
    ev = s_VEvents++;
    if (ev % s_VStride)
      return;
    auto it = s_VTris.find(gi);
    if (it == s_VTris.end()) {
      it = s_VTris.insert({gi, std::vector<VTri>()}).first;
      VBuildGroup(gi, it->second);
    }
    tris = &it->second;
  }
  unsigned long long rng = 88172645463325252ULL + (unsigned long long)ev * 977;
  long long segs = 0, bad = 0;
  for (int k = 0; k < 1000; k++) {
    V3 a = VRandIn(A, na, rng), b = VRandIn(B, nb, rng);
    V3 d = b - a;
    bool fwd = false, back = false;
    for (const VTri &t : *tris) {
      V3 pv = Cross(d, t.e2);
      double det = Dot(pv, t.e1);
      if (std::fabs(det) < 1e-12)
        continue;
      double inv = 1.0 / det;
      V3 tv = a - t.v0;
      double u = Dot(tv, pv) * inv;
      if (u < 0 || u > 1)
        continue;
      V3 qv = Cross(tv, t.e1);
      double v = Dot(d, qv) * inv;
      if (v < 0 || u + v > 1)
        continue;
      double tt = Dot(t.e2, qv) * inv;
      if (tt <= 1e-9 || tt >= 1 - 1e-9)
        continue;
      double dn = Dot(d, t.n);
      fwd = fwd || dn < 0;
      back = back || dn > 0;
    }
    segs++;
    if (!(fwd && back))
      bad++;
  }
  std::lock_guard<std::mutex> lock(s_VLock);
  s_VChecked++;
  s_VSegs += segs;
  s_VBad += bad;
  if (bad)
    Warning("OCC_VERIFY: group %d dropped a window pair but %lld of %lld "
            "sampled segments between them are not blocked both ways\n",
            gi, bad, segs);
}
#endif

// ---------------------------------------------------------------------------

int s_nPlanarFaces = 0, s_nTwoSided = 0, s_nDispUsed = 0, s_nUnusable = 0, s_nOffPlane = 0,
    s_nWrongWinding = 0;
double s_maxOffPlane = 0;

} // namespace

void Occluders_Init(const char *dumpPath) {
  double t0 = Plat_FloatTime();
#ifdef OCC_VERIFY
  if (const char *st = getenv("OCC_VERIFY_STRIDE"))
    s_VStride = std::max(1, atoi(st));
#endif
  s_Comps.clear();
  s_Fwd.assign(portalclusters, std::vector<CompUse>());
  s_Rev.assign(portalclusters, std::vector<CompUse>());
  s_FwdBox.assign(portalclusters, std::vector<UseBox>());
  s_RevBox.assign(portalclusters, std::vector<UseBox>());
  s_ClusterGroups.assign(portalclusters, std::vector<int>());
  s_LPoly.clear();
  s_Removed.clear();
  s_Disps.clear();
  s_Groups.clear();
  s_nPlanarFaces = s_nTwoSided = s_nDispUsed = s_nUnusable = s_nOffPlane = 0;
  s_nWrongWinding = 0;
  s_maxOffPlane = 0;

  int maxCluster = -1;
  for (int i = 0; i < numleafs; i++)
    maxCluster = std::max(maxCluster, (int)dleafs[i].cluster);
  if (maxCluster >= portalclusters) {
    Warning("VVIS: -occluders is off: the BSP's leaves name cluster %d, the "
            "portal file has %d clusters.\n",
            maxCluster, portalclusters);
    g_bOccluders = false;
    return;
  }

  // materials, per texdata
  std::vector<MatFacts> mats(numtexdata);
  std::vector<std::string> misses;
  for (int i = 0; i < numtexdata; i++) {
    const char *name = TexDataStringTable_GetString(dtexdata[i].nameStringTableID);
    if (!ReadVmt(name, 0, mats[i]))
      misses.push_back(name);
  }
  if (!misses.empty()) {
    std::string first;
    for (size_t k = 0; k < misses.size() && k < 3; k++)
      first += (k ? ", " : "") + misses[k];
    Warning("VVIS: %d material file(s) could not be read from the game's "
            "search paths or the map's pakfile, or do not parse (%s%s); their "
            "faces are not occluders.\n",
            (int)misses.size(), first.c_str(), misses.size() > 3 ? ", ..." : "");
  }
  auto faceClass = [&](int face, const char **why) {
    const dface_t &f = dfaces[face];
    if (f.texinfo < 0 || f.texinfo >= texinfo.Count()) {
      if (why)
        *why = "no texinfo";
      return OCC_NONE;
    }
    const texinfo_t &ti = texinfo[f.texinfo];
    if (ti.texdata < 0 || ti.texdata >= numtexdata) {
      if (why)
        *why = "no texdata";
      return OCC_NONE;
    }
    return ClassifyMaterial(mats[ti.texdata], ti.flags, why);
  };
  if (verbose) {
    for (int i = 0; i < numtexdata; i++) {
      const char *why = "";
      OccClass c = ClassifyMaterial(mats[i], 0, &why);
      qprintf("occluder material %s: %s (%s)\n",
              TexDataStringTable_GetString(dtexdata[i].nameStringTableID),
              c == OCC_NONE ? "no" : (c == OCC_TWO_SIDED ? "two-sided" : "one-sided"),
              why);
    }
  }

  // faces the engine draws in some leaf of a cluster (world model only)
  int wf0 = nummodels > 0 ? dmodels[0].firstface : 0;
  int wf1 = nummodels > 0 ? wf0 + dmodels[0].numfaces : 0;
  std::vector<char> inLeaf(numfaces, 0);
  for (int l = 0; l < numleafs; l++) {
    const dleaf_t &lf = dleafs[l];
    if (lf.cluster < 0 || (lf.contents & CONTENTS_SOLID))
      continue;
    for (int k = 0; k < lf.numleaffaces; k++) {
      int fi = dleaffaces[lf.firstleafface + k];
      if (fi >= 0 && fi < numfaces)
        inLeaf[fi] = 1;
    }
  }
  std::vector<FaceInst> insts;
  std::vector<std::vector<int>> faceInsts(numfaces);
  for (int fi = wf0; fi < wf1 && fi < numfaces; fi++) {
    const dface_t &f = dfaces[fi];
    if (!inLeaf[fi] || f.dispinfo != -1 || f.numedges < 3)
      continue;
    OccClass cls = faceClass(fi, NULL);
    if (cls == OCC_NONE)
      continue;
    const dplane_t &pl = dplanes[f.planenum];
    FaceInst a;
    a.face = fi;
    a.twoSided = cls == OCC_TWO_SIDED;
    a.n = ToV3(pl.normal);
    a.d = pl.dist;
    // the plane faces the way the face is drawn (see BuildDispMember), and
    // VBSP shares planes, so faces with one planenum are coplanar and drawn
    // to the same side
    a.key = f.planenum;
    for (int k = 0; k < f.numedges; k++)
      a.pts.push_back(FaceVertex(f, k));
    // the slab test's conditions (header): within EPS_SLAB_MAX of its plane,
    // and every fan triangle (the engine draws the face as a fan from its
    // first vertex) turned clockwise seen from the front, against the normal:
    // no fold, and the winding the engine culls by (VBSP writes every face
    // that way) draws the face on the side its plane names. A face wound the
    // other way (counter-clockwise, or a mix) is left out: which side the
    // engine draws it on is not known. A fan triangle of zero area (three
    // collinear vertices: VBSP adds vertices along edges where it fixes
    // T-junctions) covers nothing and turns no way; it is allowed.
    bool usable = true;
    double off = 0;
    for (const V3 &p : a.pts) {
      double dist = std::fabs(Dot(p, a.n) - a.d);
      off = std::max(off, dist);
      usable = usable && dist <= EPS_SLAB_MAX;
    }
    int pos = 0, neg = 0;
    for (size_t k = 1; usable && k + 1 < a.pts.size(); k++) {
      double t = Dot(Cross(a.pts[k] - a.pts[0], a.pts[k + 1] - a.pts[0]), a.n);
      pos += t > 0;
      neg += t < 0;
    }
    bool wrong = usable && pos > 0 && neg == 0;
    usable = usable && pos == 0 && neg > 0;
    if (!usable) {
      s_nUnusable++;
      s_nWrongWinding += wrong;
      continue;
    }
    s_nPlanarFaces++;
    if (off > EPS_ROUNDING) {
      s_nOffPlane++;
      s_maxOffPlane = std::max(s_maxOffPlane, off);
    }
    faceInsts[fi].push_back((int)insts.size());
    insts.push_back(a);
    if (cls == OCC_TWO_SIDED) {
      s_nTwoSided++;
      FaceInst b = a;
      b.n = a.n * -1.0;
      b.d = -a.d;
      b.key = f.planenum ^ 1;
      std::reverse(b.pts.begin(), b.pts.end());
      faceInsts[fi].push_back((int)insts.size());
      insts.push_back(b);
    }
  }
  // components per oriented plane
  std::vector<std::vector<int>> instComps(insts.size());
  {
    std::vector<int> order(insts.size());
    for (size_t i = 0; i < order.size(); i++)
      order[i] = (int)i;
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b) { return insts[a].key < insts[b].key; });
    for (size_t i = 0; i < order.size();) {
      size_t j = i;
      while (j < order.size() && insts[order[j]].key == insts[order[i]].key)
        j++;
      std::vector<int> ids(order.begin() + i, order.begin() + j);
      BuildPlaneComponents(insts, ids, instComps);
      i = j;
    }
  }

  // per-cluster lists
  std::vector<std::vector<LeafPlane>> leafPlanes;
  LeafPlanes(leafPlanes);
  std::vector<int> leavesInCluster(portalclusters, 0), clusterLeaf(portalclusters, -1);
  for (int l = 0; l < numleafs; l++) {
    int c = dleafs[l].cluster;
    if (c >= 0) {
      leavesInCluster[c]++;
      clusterLeaf[c] = l;
    }
  }
  std::vector<std::vector<int>> clusterComps(portalclusters);
  for (int l = 0; l < numleafs; l++) {
    const dleaf_t &lf = dleafs[l];
    if (lf.cluster < 0 || (lf.contents & CONTENTS_SOLID))
      continue;
    for (int k = 0; k < lf.numleaffaces; k++) {
      int fi = dleaffaces[lf.firstleafface + k];
      if (fi < 0 || fi >= numfaces)
        continue;
      for (int ii : faceInsts[fi])
        for (int ci : instComps[ii])
          clusterComps[lf.cluster].push_back(ci);
    }
  }
  long long nFwd = 0, nRev = 0;
  for (int c = 0; c < portalclusters; c++) {
    std::vector<int> &cc = clusterComps[c];
    std::sort(cc.begin(), cc.end());
    cc.erase(std::unique(cc.begin(), cc.end()), cc.end());
    const leaf_t &pl = leafs[c];
    bool oneLeaf = leavesInCluster[c] == 1 && clusterLeaf[c] >= 0;
    // uses with the same slab frame (plane, middle plane, thickness) have the
    // same leaf polygon: one copy of it, one shape
    typedef std::array<double, 8> ShapeKey;
    std::map<ShapeKey, int> shapeIds;
    std::map<ShapeKey, std::pair<int, int>> leafPoly;
    for (int ci : cc) {
      const Comp &cm = s_Comps[ci];
      double sd = SlabDelta(cm);
      double m = EPS_SIDE + sd;
      bool behind = false, front = false;
      for (int p = 0; p < pl.portals.Count(); p++) {
        const winding_t *w = pl.portals[p]->winding;
        for (int k = 0; k < w->numpoints; k++) {
          double d = cm.f.Dist(ToV3(w->points[k]));
          behind = behind || d < -m;
          front = front || d > m;
        }
      }
      if (!behind && !front)
        continue;
      CompUse u;
      u.comp = ci;
      u.lStart = (int)s_LPoly.size();
      u.lCount = 0;
      u.remStart = (int)s_Removed.size();
      u.remCount = 0;
      ShapeKey key = {{cm.f.n.x, cm.f.n.y, cm.f.n.z, cm.f.d, cm.f.o.x,
                       cm.f.o.y, cm.f.o.z, sd}};
      u.shape = shapeIds.emplace(key, (int)shapeIds.size()).first->second;
      if (oneLeaf) {
        // the projection of the leaf's part inside the slab (a superset:
        // each bounding plane's line on P moved out by sd * |cos|, how far
        // the plane reaches across the slab), and the outline edges on its
        // walls
        const std::vector<LeafPlane> &lp = leafPlanes[clusterLeaf[c]];
        Scratch &sc = MyScratch();
        sc.a = {{-1e6, -1e6}, {1e6, -1e6}, {1e6, 1e6}, {-1e6, 1e6}};
        bool empty = false;
        std::vector<V3> lines; // 2D half-planes: x * A + y * B >= C
        for (const LeafPlane &p : lp) {
          double A = Dot(p.n, cm.f.u), B = Dot(p.n, cm.f.v);
          double C = p.d - Dot(p.n, cm.f.o) - sd * std::fabs(Dot(p.n, cm.f.n));
          double l2 = std::sqrt(A * A + B * B);
          if (l2 < 1e-9) {
            if (C > 1e-6)
              empty = true;
            continue;
          }
          lines.push_back({A / l2, B / l2, C / l2});
          // the directed line with the inside on its left runs along (B, -A)
          V2 pt = {A / l2 * (C / l2), B / l2 * (C / l2)};
          V2 dirv = {B / l2, -A / l2};
          V2 a = {pt.x - dirv.x * 1e7, pt.y - dirv.y * 1e7};
          V2 b = {pt.x + dirv.x * 1e7, pt.y + dirv.y * 1e7};
          ClipLeft(sc.a, a, b, sc.tmp);
          if (sc.a.size() < 3) {
            empty = true;
            break;
          }
        }
        if (!empty && sc.a.size() >= 3) {
          auto hit = leafPoly.find(key);
          if (hit != leafPoly.end()) {
            u.lStart = hit->second.first;
            u.lCount = hit->second.second;
          } else {
            u.lCount = (int)sc.a.size();
            s_LPoly.insert(s_LPoly.end(), sc.a.begin(), sc.a.end());
            leafPoly[key] = {u.lStart, u.lCount};
          }
          int nseg = (int)cm.seg.size() / 2;
          for (int i = 0; i < nseg; i++) {
            const V2 &a = cm.seg[2 * i], &b = cm.seg[2 * i + 1];
            V2 e = b - a;
            double el = std::sqrt(e.x * e.x + e.y * e.y);
            if (el < 1e-9)
              continue;
            V2 left = {-e.y / el, e.x / el};
            // Skipped only when the whole edge lies on the wall or outside
            // the leaf (distance into the leaf <= 0, no tolerance): C is
            // inside the leaf, so it cannot cross such an edge. An edge even
            // slightly inside the leaf counts, so a crack between a face
            // and a wall, however thin, keeps the window. Axial walls with
            // integer vertices compute exactly; elsewhere rounding can only
            // be in the order of 1e-12 units.
            for (const V3 &ln : lines) {
              if (ln.x * a.x + ln.y * a.y - ln.z <= 0.0 &&
                  ln.x * b.x + ln.y * b.y - ln.z <= 0.0 &&
                  ln.x * left.x + ln.y * left.y > 0.999) {
                s_Removed.push_back(i);
                u.remCount++;
                break;
              }
            }
          }
        }
      }
      UseBox ub;
      for (int k = 0; k < 3; k++) {
        ub.lo[k] = cm.bb3[k];
        ub.hi[k] = cm.bb3[k + 3];
      }
      ub.pad = cm.delta + EPS_COVER;
      if (behind) {
        s_Fwd[c].push_back(u);
        s_FwdBox[c].push_back(ub);
        nFwd++;
      }
      if (front) {
        s_Rev[c].push_back(u);
        s_RevBox[c].push_back(ub);
        nRev++;
      }
    }
    // the uses of one shape next to each other, for CoverOneWay's reuse
    auto sortByShape = [](std::vector<CompUse> &uses, std::vector<UseBox> &boxes) {
      std::vector<int> order(uses.size());
      for (size_t i = 0; i < order.size(); i++)
        order[i] = (int)i;
      std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        return uses[a].shape < uses[b].shape;
      });
      std::vector<CompUse> u2(uses.size());
      std::vector<UseBox> b2(uses.size());
      for (size_t i = 0; i < order.size(); i++) {
        u2[i] = uses[order[i]];
        b2[i] = boxes[order[i]];
      }
      uses.swap(u2);
      boxes.swap(b2);
    };
    sortByShape(s_Fwd[c], s_FwdBox[c]);
    sortByShape(s_Rev[c], s_RevBox[c]);
  }

  // displacements
  int nDispFaces = 0, nDispSideways = 0, nDispFolded = 0, nDispProblem = 0,
      nDispNotOpaque = 0, nDispWinding = 0, nSeamSewn = 0, nSeamOpen = 0;
  std::map<int, std::vector<int>> byKey;
  std::vector<Frame> dispFrames;
  for (int fi = wf0; fi < wf1 && fi < numfaces; fi++) {
    const dface_t &f = dfaces[fi];
    if (f.dispinfo == -1)
      continue; // world model only, as for planar faces
    nDispFaces++;
    DispMember m;
    Frame base;
    bool sideways = false;
    DispSkip why = BuildDispMember(fi, faceClass(fi, NULL), m, base, sideways);
    if (why != DISP_OK) {
      nDispFolded += why == DISP_FOLDED;
      nDispWinding += why == DISP_WINDING;
      nDispProblem += why == DISP_PROBLEM;
      nDispNotOpaque += why == DISP_NOT_OPAQUE;
      continue;
    }
    nDispSideways += sideways;
    byKey[f.planenum].push_back((int)s_Disps.size());
    s_Disps.push_back(m);
    dispFrames.push_back(base);
  }
  for (auto &kv : byKey) {
    std::vector<int> &ms = kv.second;
    Frame fr = dispFrames[ms[0]];
    MakeBasis(fr.n, fr.u, fr.v);
    fr.o = s_Disps[ms[0]].corner[0] - fr.n * fr.Dist(s_Disps[ms[0]].corner[0]);
    for (int mi : ms) {
      DispMember &m = s_Disps[mi];
      // the vertices as moved by the displacement, in this group's 2D (the
      // members share the base plane), and the hull of them
      int n = m.n;
      m.proj.resize((size_t)n * n);
      for (int k = 0; k < n * n; k++)
        m.proj[k] = fr.To2(m.pos[k]);
      {
        std::vector<V2> tmp = m.proj;
        Hull2(tmp, m.hull);
      }
      GrownBounds(m.hull.data(), (int)m.hull.size(), EPS_GROW, m.bb2G);
      m.cellBox.resize((size_t)(n - 1) * (n - 1) * 4);
      for (int i = 0; i + 1 < n; i++)
        for (int j = 0; j + 1 < n; j++) {
          V2 cq[4];
          CellQuad(m, i, j, cq);
          GrownBounds(cq, 4, EPS_GROW, &m.cellBox[((size_t)i * (n - 1) + j) * 4]);
        }
      V2 q[4];
      for (int k = 0; k < 4; k++)
        q[k] = fr.To2(m.corner[k]);
      double s = 0;
      for (int k = 0; k < 4; k++)
        s += Cross2(q[k], q[(k + 1) % 4]);
      for (int k = 0; k < 4; k++)
        m.quad[k] = s >= 0 ? q[k] : q[3 - k];
      Bounds2(m.proj, m.bb2);
    }
    // sewn edges: same endpoints (reversed), same vertex count, equal heights
    int nm = (int)ms.size();
    std::vector<int> parent(nm);
    for (int i = 0; i < nm; i++)
      parent[i] = i;
    std::vector<std::pair<int, int>> sewn; // (member, grid edge)
    auto gridCorner2 = [&](const DispMember &m, int k) { return fr.To2(m.corner[k]); };
    for (int a = 0; a < nm; a++)
      for (int b = a + 1; b < nm; b++) {
        const DispMember &A = s_Disps[ms[a]], &B = s_Disps[ms[b]];
        if (A.n != B.n || !Boxes2Meet(A.bb2, B.bb2))
          continue;
        for (int ea = 0; ea < 4; ea++)
          for (int eb = 0; eb < 4; eb++) {
            V2 a0 = gridCorner2(A, ea), a1 = gridCorner2(A, (ea + 1) % 4);
            V2 b0 = gridCorner2(B, eb), b1 = gridCorner2(B, (eb + 1) % 4);
            auto near = [](const V2 &p, const V2 &q) {
              return std::fabs(p.x - q.x) < 0.01 && std::fabs(p.y - q.y) < 0.01;
            };
            if (!(near(a0, b1) && near(a1, b0)))
              continue;
            // One surface only where the edge's vertices coincide exactly
            // (both corners included) as the engine computes them in float32:
            // any step, however small, is a slit a line could pass through,
            // so the edge stays an outline edge that the projection must not
            // cross. The log line counts the edges sewn and the edges whose
            // corners meet but whose vertices differ.
            bool match = true;
            int n = A.n;
            for (int s = 0; s < n && match; s++) {
              const V3 &pa = A.pos[EdgeVertex(n, ea, s)];
              const V3 &pb = B.pos[EdgeVertex(n, eb, n - 1 - s)];
              match = pa.x == pb.x && pa.y == pb.y && pa.z == pb.z;
            }
            if (!match) {
              nSeamOpen++;
              continue;
            }
            nSeamSewn++;
            parent[FindRoot(parent, a)] = FindRoot(parent, b);
            // record the grid edges (EdgeVertex's numbering) the vertices of
            // which coincide exactly
            sewn.push_back({ms[a], ea});
            sewn.push_back({ms[b], eb});
          }
      }
    std::map<int, std::vector<int>> groups;
    for (int i = 0; i < nm; i++)
      groups[FindRoot(parent, i)].push_back(ms[i]);
    for (auto &g : groups) {
      bool overlap = false;
      for (size_t i = 0; i < g.second.size() && !overlap; i++)
        for (size_t j = i + 1; j < g.second.size() && !overlap; j++)
          overlap = QuadsOverlap(s_Disps[g.second[i]].quad, s_Disps[g.second[j]].quad);
      std::vector<std::vector<int>> parts;
      if (overlap) {
        for (int mi : g.second)
          parts.push_back({mi}); // no shared surface: each alone
      } else {
        parts.push_back(g.second);
      }
      for (auto &part : parts) {
        DispGroup dg;
        dg.f = fr;
        dg.members = part;
        FinishGroup(dg, part.size() > 1 ? sewn : std::vector<std::pair<int, int>>());
        s_Groups.push_back(dg);
      }
    }
  }
  s_nDispUsed = (int)s_Disps.size();
  // The window T the test is about lies on one of the cluster's portals, and
  // the heightfield test needs the projection of conv(S u T), so all of T's,
  // inside the group's bounds: a cluster none of whose portals reaches the
  // group's footprint (their projected bounds, with a margin for the rounding
  // of the clipped T) can never be blocked by the group, and it is not listed.
  auto portalsReach = [&](int cluster, const DispGroup &g) {
    const leaf_t &pl = leafs[cluster];
    for (int p = 0; p < pl.portals.Count(); p++) {
      const winding_t *w = pl.portals[p]->winding;
      double b[4] = {1e300, 1e300, -1e300, -1e300};
      for (int k = 0; k < w->numpoints; k++) {
        V2 q = g.f.To2(ToV3(w->points[k]));
        b[0] = std::min(b[0], q.x);
        b[1] = std::min(b[1], q.y);
        b[2] = std::max(b[2], q.x);
        b[3] = std::max(b[3], q.y);
      }
      if (b[0] <= g.bb2[2] + 0.01 && g.bb2[0] <= b[2] + 0.01 &&
          b[1] <= g.bb2[3] + 0.01 && g.bb2[1] <= b[3] + 0.01)
        return true;
    }
    return false;
  };
  int nGroupUses = 0, nGroupUsesKept = 0;
  for (int gi = 0; gi < (int)s_Groups.size(); gi++) {
    std::vector<char> added(portalclusters, 0);
    for (int mi : s_Groups[gi].members) {
      const DispMember &m = s_Disps[mi];
      for (int l = 0; l < numleafs; l++) {
        const dleaf_t &lf = dleafs[l];
        if (lf.cluster < 0 || (lf.contents & CONTENTS_SOLID) || added[lf.cluster])
          continue;
        bool meet = true;
        for (int a = 0; a < 3; a++)
          meet = meet && m.bb3[a] <= lf.maxs[a] + 1.0 && lf.mins[a] - 1.0 <= m.bb3[a + 3];
        if (meet) {
          added[lf.cluster] = 1;
          nGroupUses++;
          if (portalsReach(lf.cluster, s_Groups[gi])) {
            s_ClusterGroups[lf.cluster].push_back(gi);
            nGroupUsesKept++;
          }
        }
      }
    }
  }

  Msg("Occluders: %d drawn opaque faces (%d two-sided, %d more than %.3f off "
      "their plane, up to %.3f) in %d coplanar groups "
      "(%lld forward and %lld reverse cluster uses), %d more not usable (%d of "
      "them wound counter-clockwise seen from the front); "
      "%d of %d displacements in %d sewn groups (%.1fs); %d of them move "
      "sideways of their base normal; left out: %d not opaque, %d folded over "
      "themselves in projection (or too nearly), %d wound the wrong way, %d "
      "malformed; %d shared grid edges sewn, %d left as outline (corners "
      "meet, vertices differ); %d of %d cluster uses of a displacement group "
      "have a portal that reaches it\n",
      s_nPlanarFaces, s_nTwoSided, s_nOffPlane, EPS_ROUNDING, s_maxOffPlane,
      (int)s_Comps.size(), nFwd, nRev, s_nUnusable, s_nWrongWinding, s_nDispUsed,
      nDispFaces,
      (int)s_Groups.size(), Plat_FloatTime() - t0, nDispSideways,
      nDispNotOpaque, nDispFolded, nDispWinding, nDispProblem, nSeamSewn,
      nSeamOpen, nGroupUsesKept, nGroupUses);

  if (dumpPath && dumpPath[0]) {
    FILE *fp = fopen(dumpPath, "w");
    if (!fp)
      Error("VVIS: cannot write %s\n", dumpPath);
    fprintf(fp, "# vvis -occluders: the faces the flow treats as opaque\n"
                "# face <index> <1|2>   planar face drawn from its front (1) or "
                "both sides (2)\n"
                "# disp <face index>    displacement used as a heightfield\n");
    for (int fi = 0; fi < numfaces; fi++) {
      if (faceInsts[fi].empty())
        continue;
      fprintf(fp, "face %d %d\n", fi, insts[faceInsts[fi][0]].twoSided ? 2 : 1);
    }
    for (const DispMember &m : s_Disps)
      fprintf(fp, "disp %d\n", m.face);
    fclose(fp);
  }
  if (s_Comps.empty() && s_Groups.empty()) {
    Msg("Occluders: nothing to use; the flow runs without them.\n");
    g_bOccluders = false;
  }
}

bool Occluders_Block(int cluster, const visvec_t *S, int ns, const visvec_t *W,
                     int nw, const visvec_t *T, int nt) {
  if (cluster < 0 || cluster >= (int)s_Fwd.size())
    return false;
  const std::vector<CompUse> &fwd = s_Fwd[cluster];
  const std::vector<int> &groups = s_ClusterGroups[cluster];
  if (fwd.empty() && groups.empty())
    return false;
  Counts &cnt = MyCounts();
  cnt.tests++;
  double bs[6], bt[6], bst[6];
  WinBounds(S, ns, bs);
  WinBounds(T, nt, bt);
  for (int k = 0; k < 3; k++) {
    bst[k] = std::min(bs[k], bt[k]);
    bst[k + 3] = std::max(bs[k + 3], bt[k + 3]);
  }
  bool found = false;
#ifdef OCC_PROFILE
  unsigned long long t0 = __rdtsc(), t1 = t0;
#endif
  const std::vector<UseBox> &fwdBox = s_FwdBox[cluster];
  MyScratch().cov.shape = -1; // nothing computed yet for this window triple
  for (size_t ui = 0; ui < fwd.size(); ui++) {
    const CompUse &u = fwd[ui];
#ifdef OCC_PROFILE
    cnt.scan[0]++;
#endif
    if (!UseBoxMeets(fwdBox[ui], bst))
      continue;
#ifdef OCC_PROFILE
    cnt.box[0]++;
    unsigned long long a0 = __rdtsc();
    bool r = CoverOneWay(u, S, ns, W, nw, T, nt, true);
    cnt.cyc[2] += __rdtsc() - a0;
    if (r) {
#else
    if (CoverOneWay(u, S, ns, W, nw, T, nt, true)) {
#endif
      found = true;
      break;
    }
  }
#ifdef OCC_PROFILE
  t1 = __rdtsc();
  cnt.cyc[1] += t1 - t0;
  if (found)
    cnt.foundFwd++;
#endif
  if (found) {
    const std::vector<CompUse> &rev = s_Rev[cluster];
    const std::vector<UseBox> &revBox = s_RevBox[cluster];
    MyScratch().cov.shape = -1;
    for (size_t ui = 0; ui < rev.size(); ui++) {
      const CompUse &u = rev[ui];
#ifdef OCC_PROFILE
      cnt.scan[1]++;
#endif
      if (!UseBoxMeets(revBox[ui], bst))
        continue;
#ifdef OCC_PROFILE
      cnt.box[1]++;
      unsigned long long a0 = __rdtsc();
      bool r = CoverOneWay(u, T, nt, W, nw, S, ns, false);
      cnt.cyc[4] += __rdtsc() - a0;
      if (r) {
        cnt.cyc[3] += __rdtsc() - t1;
        cnt.cyc[0] += __rdtsc() - t0;
#else
      if (CoverOneWay(u, T, nt, W, nw, S, ns, false)) {
#endif
        cnt.planar++;
        return true;
      }
    }
#ifdef OCC_PROFILE
    cnt.foundFwdNoRev++;
    cnt.cyc[3] += __rdtsc() - t1;
#endif
  }
#ifdef OCC_PROFILE
  unsigned long long t2 = __rdtsc();
  struct DispTimer {
    Counts &c;
    unsigned long long t2, t0;
    ~DispTimer() {
      unsigned long long t3 = __rdtsc();
      c.cyc[5] += t3 - t2;
      c.cyc[0] += t3 - t0;
    }
  } dispTimer = {cnt, t2, t0};
#endif
  for (int gi : groups) {
    const DispGroup &g = s_Groups[gi];
    const visvec_t *from = NULL;
    int nfrom = 0;
    if (HeightfieldBlocks(g, S, ns, T, nt)) {
      from = S;
      nfrom = ns;
    } else if (W != S && HeightfieldBlocks(g, W, nw, T, nt)) {
      from = W;
      nfrom = nw;
    }
    if (from) {
      cnt.disp++;
#ifdef OCC_VERIFY
      VerifyDispBlock(gi, from, nfrom, T, nt);
#endif
      return true;
    }
  }
  return false;
}

void Occluders_Report(void) {
  long long tests = 0, planar = 0, disp = 0;
  std::lock_guard<std::mutex> lock(s_CountLock);
  for (Counts *c : s_AllCounts) {
    tests += c->tests;
    planar += c->planar;
    disp += c->disp;
#ifdef OCC_PROFILE
    ProfAdd(s_Prof, *c);
#endif
    *c = Counts();
  }
  Msg("Occluders: %lld target windows tested, %lld dropped by faces, %lld by "
      "displacements\n",
      tests, planar, disp);
#ifdef OCC_PROFILE
  {
    const Counts &t = s_Prof;
    Msg("Occluders profile: components scanned fwd %lld rev %lld; box meets "
        "fwd %lld rev %lld\n",
        t.scan[0], t.scan[1], t.box[0], t.box[1]);
    for (int d = 0; d < 2; d++)
      Msg("Occluders profile: %s cover calls %lld, sides ok %lld, cross ok "
          "%lld, C ok %lld, bounds ok %lld, outline clear %lld\n",
          d ? "rev" : "fwd", t.cover[d][0], t.cover[d][1], t.cover[d][2],
          t.cover[d][3], t.cover[d][4], t.cover[d][5]);
    Msg("Occluders profile: cross-sections %lld, on average %.1f window vertices, %.1f crossing points, %.1f hull vertices\n",
        t.xsCalls, (double)t.xsWin / std::max(1LL, t.xsCalls), (double)t.xsPoints / std::max(1LL, t.xsCalls),
        (double)t.xsKept / std::max(1LL, t.xsCalls));
    Msg("Occluders profile: planar forward proof found %lld, then no reverse "
        "block %lld\n",
        t.foundFwd, t.foundFwdNoRev);
    Msg("Occluders profile: heightfield groups tested %lld, hull+bounds %lld, "
        "outline clear %lld, inside %lld, S above %lld, T above %lld, Q loop "
        "%lld, blocked %lld\n",
        t.grp[0], t.grp[1], t.grp[2], t.grp[3], t.grp[4], t.grp[5], t.grp[6],
        t.grp[7]);
    Msg("Occluders profile: Gcycles block %.2f (fwd loop %.2f of which cover "
        "%.2f; rev loop %.2f of which cover %.2f; displacement loop %.2f)\n",
        t.cyc[0] * 1e-9, t.cyc[1] * 1e-9, t.cyc[2] * 1e-9, t.cyc[3] * 1e-9,
        t.cyc[4] * 1e-9, t.cyc[5] * 1e-9);
    Msg("Occluders profile: Gcycles in CoverOneWay: side tests %.2f, first "
        "CrossSection %.2f, second %.2f, leaf clip %.2f; SideOfSurface "
        "%.2f\n",
        t.cyc[6] * 1e-9, t.cyc[7] * 1e-9, t.cyc[8] * 1e-9, t.cyc[9] * 1e-9,
        t.cyc[11] * 1e-9);
  }
#endif
#ifdef OCC_VERIFY
  Msg("Occluders verify: %lld displacement drops, %lld checked (every %d-th), "
      "%lld segments between the windows, %lld not blocked both ways\n",
      s_VEvents, s_VChecked, s_VStride, s_VSegs, s_VBad);
#endif
}

#pragma float_control(pop)
