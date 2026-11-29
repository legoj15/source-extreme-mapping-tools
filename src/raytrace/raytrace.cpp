//========= Copyright Valve Corporation, All rights reserved. ============//
// $Id$

#include "raytrace.h"
#include <cmdlib.h>
#include <filesystem_tools.h>
#include <stdio.h>

// The tracer's answer for a ray that passes exactly through a triangle's edge
// must not depend on how the compiler arranges the arithmetic (#173): strict
// floating point for this file, like polylib.cpp (#178): no fused multiply-add
// and no reordering, so the edge test below gives the same result, to the last
// bit, wherever its operands are the same.
#pragma float_control(precise, on)
#pragma fp_contract(off)

static bool SameSign(float a, float b) {
  int32 aa = *((int *)&a);
  int32 bb = *((int *)&b);
  return ((aa ^ bb) & 0x80000000) == 0;
}

int FourRays::CalculateDirectionSignMask(void) const {
  // this code treats the floats as integers since all it cares about is the
  // sign bit and floating point compares suck.

  int ret;
  int ormask;
  int andmask;
  int32 const *treat_as_int = ((int32 const *)(&direction));

  ormask = andmask = *(treat_as_int++);
  ormask |= *treat_as_int;
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  if (ormask >= 0)
    ret = 0;
  else {
    if (andmask < 0)
      ret = 1;
    else
      return -1;
  }
  ormask = andmask = *(treat_as_int++);
  ormask |= *treat_as_int;
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  if (ormask < 0) {
    if (andmask < 0)
      ret |= 2;
    else
      return -1;
  }
  ormask = andmask = *(treat_as_int++);
  ormask |= *treat_as_int;
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  ormask |= *(treat_as_int);
  andmask &= *(treat_as_int++);
  if (ormask < 0) {
    if (andmask < 0)
      ret |= 4;
    else
      return -1;
  }
  return ret;
}

void RayTracingEnvironment::MakeRoomForTriangles(int ntris) {
  // OptimizedTriangleList.EnsureCapacity( ntris );
  if (!(Flags & RTE_FLAGS_DONT_STORE_TRIANGLE_COLORS))
    TriangleColors.EnsureCapacity(ntris);
}

void RayTracingEnvironment::AddTriangle(int32 id, const Vector &v1,
                                        const Vector &v2, const Vector &v3,
                                        const Vector &color) {
  AddTriangle(id, v1, v2, v3, color, 0, 0);
}

void RayTracingEnvironment::AddTriangle(int32 id, const Vector &v1,
                                        const Vector &v2, const Vector &v3,
                                        const Vector &color, uint16 flags,
                                        int32 materialIndex) {
  CacheOptimizedTriangle tmptri;
  tmptri.m_Data.m_GeometryData.m_nTriangleID = id;
  tmptri.Vertex(0) = v1;
  tmptri.Vertex(1) = v2;
  tmptri.Vertex(2) = v3;
  tmptri.m_Data.m_GeometryData.m_nFlags = flags;
  OptimizedTriangleList.AddToTail(tmptri);
  if (!(Flags & RTE_FLAGS_DONT_STORE_TRIANGLE_COLORS))
    TriangleColors.AddToTail(color);
  if (!(Flags & RTE_FLAGS_DONT_STORE_TRIANGLE_MATERIALS))
    TriangleMaterials.AddToTail(materialIndex);
  // Store vertices for OptiX GAS building (before ChangeIntoIntersectionFormat)
  TriangleVertices.AddToTail(v1);
  TriangleVertices.AddToTail(v2);
  TriangleVertices.AddToTail(v3);
  // 	printf("add triange from (%f %f %f),(%f %f %f),(%f %f %f) id %d\n",
  // 		   XYZ(v1),XYZ(v2),XYZ(v3),id);
}

void RayTracingEnvironment::AddQuad(
    int32 id, const Vector &v1, const Vector &v2, const Vector &v3,
    const Vector &v4, // specify vertices in cw or ccw order
    const Vector &color) {
  AddTriangle(id, v1, v2, v3, color);
  AddTriangle(id + 1, v1, v3, v4, color);
}

void RayTracingEnvironment::AddAxisAlignedRectangularSolid(
    int id, Vector minc, Vector maxc, const Vector &color) {

  // "far" face
  AddQuad(id, Vector(minc.x, maxc.y, maxc.z), Vector(maxc.x, maxc.y, maxc.z),
          Vector(maxc.x, minc.y, maxc.z), Vector(minc.x, minc.y, maxc.z),
          color);
  // "near" face
  AddQuad(id, Vector(minc.x, maxc.y, minc.z), Vector(maxc.x, maxc.y, minc.z),
          Vector(maxc.x, minc.y, minc.z), Vector(minc.x, minc.y, minc.z),
          color);

  // "left" face
  AddQuad(id, Vector(minc.x, maxc.y, maxc.z), Vector(minc.x, maxc.y, minc.z),
          Vector(minc.x, minc.y, minc.z), Vector(minc.x, minc.y, maxc.z),
          color);
  // "right" face
  AddQuad(id, Vector(maxc.x, maxc.y, maxc.z), Vector(maxc.x, maxc.y, minc.z),
          Vector(maxc.x, minc.y, minc.z), Vector(maxc.x, minc.y, maxc.z),
          color);

  // "top" face
  AddQuad(id, Vector(minc.x, maxc.y, maxc.z), Vector(maxc.x, maxc.y, maxc.z),
          Vector(maxc.x, maxc.y, minc.z), Vector(minc.x, maxc.y, minc.z),
          color);
  // "bot" face
  AddQuad(id, Vector(minc.x, minc.y, maxc.z), Vector(maxc.x, minc.y, maxc.z),
          Vector(maxc.x, minc.y, minc.z), Vector(minc.x, minc.y, minc.z),
          color);
}

static Vector GetEdgeEquation(Vector p1, Vector p2, int c1, int c2,
                              Vector InsidePoint) {
  float nx = p1[c2] - p2[c2];
  float ny = p2[c1] - p1[c1];
  float d = -(nx * p1[c1] + ny * p1[c2]);
  // 	assert(fabs(nx*p1[c1]+ny*p1[c2]+d)<0.01);
  // 	assert(fabs(nx*p2[c1]+ny*p2[c2]+d)<0.01);

  // use the convention that negative is "outside"
  float trial_dist = InsidePoint[c1] * nx + InsidePoint[c2] * ny + d;
  if (trial_dist < 0) {
    nx = -nx;
    ny = -ny;
    d = -d;
    trial_dist = -trial_dist;
  }
  nx /= trial_dist; // scale so that it will be =1.0 at the oppositve vertex
  ny /= trial_dist;
  d /= trial_dist;

  return Vector(nx, ny, d);
}

void CacheOptimizedTriangle::ChangeIntoIntersectionFormat(void) {
  // lose the vertices and use edge equations instead

  // grab the whole original triangle to we don't overwrite it
  TriGeometryData_t srcTri = m_Data.m_GeometryData;

  m_Data.m_IntersectData.m_nFlags = srcTri.m_nFlags;
  m_Data.m_IntersectData.m_nTriangleID = srcTri.m_nTriangleID;

  Vector p1 = srcTri.Vertex(0);
  Vector p2 = srcTri.Vertex(1);
  Vector p3 = srcTri.Vertex(2);

  Vector e1 = p2 - p1;
  Vector e2 = p3 - p1;

  Vector N = e1.Cross(e2);
  N.NormalizeInPlace();
  // now, determine which axis to drop
  int drop_axis = 0;
  for (int c = 1; c < 3; c++)
    if (fabs(N[c]) > fabs(N[drop_axis]))
      drop_axis = c;

  m_Data.m_IntersectData.m_flD = N.Dot(p1);
  m_Data.m_IntersectData.m_flNx = N.x;
  m_Data.m_IntersectData.m_flNy = N.y;
  m_Data.m_IntersectData.m_flNz = N.z;

  // decide which axes to keep
  int nCoordSelect0 = (drop_axis + 1) % 3;
  int nCoordSelect1 = (drop_axis + 2) % 3;

  m_Data.m_IntersectData.m_nCoordSelect0 = nCoordSelect0;
  m_Data.m_IntersectData.m_nCoordSelect1 = nCoordSelect1;

  Vector edge1 = GetEdgeEquation(p1, p2, nCoordSelect0, nCoordSelect1, p3);
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[0] = edge1.x;
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[1] = edge1.y;
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[2] = edge1.z;

  Vector edge2 = GetEdgeEquation(p2, p3, nCoordSelect0, nCoordSelect1, p1);
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[3] = edge2.x;
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[4] = edge2.y;
  m_Data.m_IntersectData.m_ProjectedEdgeEquations[5] = edge2.z;
}

int CacheOptimizedTriangle::ClassifyAgainstAxisSplit(int split_plane,
                                                     float split_value) {
  // classify a triangle against an axis-aligned plane
  float minc = Vertex(0)[split_plane];
  float maxc = minc;
  for (int v = 1; v < 3; v++) {
    minc = min(minc, Vertex(v)[split_plane]);
    maxc = max(maxc, Vertex(v)[split_plane]);
  }

  if (minc >= split_value)
    return PLANECHECK_POSITIVE;
  if (maxc <= split_value)
    return PLANECHECK_NEGATIVE;
  if (minc == maxc)
    return PLANECHECK_POSITIVE;
  return PLANECHECK_STRADDLING;
}

// room given to the ray's interval when it is compared with a crossing distance in the
// traversal: the distances carry a few parts in 10 million of rounding
#define RT_TRAVERSAL_SLACK 2.0e-6f

#define MAILBOX_HASH_SIZE 256
#define MAX_TREE_DEPTH 21
#define MAX_NODE_STACK_LEN (40 * MAX_TREE_DEPTH)

struct NodeToVisit {
  CacheOptimizedKDNode const *node;
  fltx4 TMin;
  fltx4 TMax;
};

static fltx4 FourEpsilons = {1.0e-10, 1.0e-10, 1.0e-10, 1.0e-10};
static fltx4 FourZeros = {1.0e-10, 1.0e-10, 1.0e-10, 1.0e-10};
static fltx4 FourNegativeEpsilons = {-1.0e-10, -1.0e-10, -1.0e-10, -1.0e-10};

static float BoxSurfaceArea(Vector const &boxmin, Vector const &boxmax) {
  Vector boxdim = boxmax - boxmin;
  return 2.0 * ((boxdim[0] * boxdim[2]) + (boxdim[0] * boxdim[1]) +
                (boxdim[1] * boxdim[2]));
}

// The edge test is done in a space where the ray is the z axis (Woop, Benthin and Wald,
// "Watertight Ray/Triangle Intersection", JCGT 2013): every corner is moved so the
// ray's origin is the origin, and sheared so that the direction becomes (0, 0, 1);
// the ray then passes through a triangle when the origin lies inside the triangle's
// x, y outline. kz is the axis along which the rays are sheared, the one whose
// component of the direction is largest in the weakest of the four lanes, so the
// shear factors stay small; kx and ky are the other two.
#define RT_MIN_SHEAR_COMPONENT 0.1f

struct RayShear_t {
  int kx, ky, kz;
  fltx4 sx, sy; // direction[kx] / direction[kz], and the same for ky: per lane
};

// The axis the four rays are best sheared along, and the smallest component of
// the four directions along it.
static int ShearAxisFor(const FourRays &rays, float *pWeakestComponent) {
  int bestAxis = 0;
  float best = -1.0f;
  for (int axis = 0; axis < 3; axis++) {
    float weakest = fabsf(SubFloat(rays.direction[axis], 0));
    for (int lane = 1; lane < 4; lane++)
      weakest = min(weakest, fabsf(SubFloat(rays.direction[axis], lane)));
    if (weakest > best) {
      best = weakest;
      bestAxis = axis;
    }
  }
  if (pWeakestComponent)
    *pWeakestComponent = best;
  return bestAxis;
}

static FORCEINLINE void MakeRayShear(const FourRays &rays, RayShear_t &shear) {
  shear.kz = ShearAxisFor(rays, NULL);
  shear.kx = (shear.kz + 1) % 3;
  shear.ky = (shear.kz + 2) % 3;
  shear.sx = DivSIMD(rays.direction[shear.kx], rays.direction[shear.kz]);
  shear.sy = DivSIMD(rays.direction[shear.ky], rays.direction[shear.kz]);
}

// An edge direction (dx, dy) in the sheared plane that the triangle owns (see
// RayMissesTriangle): of two opposite directions exactly one is owned.
#define RT_EDGE_OWNED(dx, dy)                                                   \
  OrSIMD(CmpGtSIMD((dy), Four_Zeros),                                           \
         AndSIMD(CmpEqSIMD((dy), Four_Zeros), CmpGtSIMD((dx), Four_Zeros)))

// Which of the four rays miss the triangle: the mask is all ones in a lane whose
// ray passes outside the triangle's outline. The caller has already checked that
// the ray crosses the triangle's plane in range.
//
// A ray passes through the triangle when the three edge functions of its sheared
// corners have one sign. What makes that watertight is that the two triangles
// sharing an edge get the same two sheared corners (each is worked out from the
// corner and the ray alone) and compute that edge's function from them in
// opposite order with the same strict arithmetic (this file is compiled without
// fused multiply-add): the two results are exact opposites, so a ray cannot be
// outside both. The test used before took the hit point in each triangle's own
// plane and compared it against that triangle's own edge equations; each rounded
// differently, and a ray through the seam between two triangles could miss both
// (the 45-degree sun through the sky's seams on validation_radiosity, #173).
//
// A function that is exactly zero is a ray exactly on an edge, which a grid-built
// map under a 45-degree sun is full of. It is decided by the top-left rule of a
// rasterizer (the GPU's triangle hardware breaks ties too): the ray belongs to the
// triangle that owns the edge, owning going by the edge's direction in the sheared
// plane seen from the inside of the triangle (its interior is on the side where
// the other edge functions have their sign, so the direction is turned round for
// a triangle whose functions are negative). Of two triangles that share the edge,
// with it in opposite directions, exactly one owns it: a ray through a seam hits
// one of them, not both and not neither. A ray that only grazes the edge of a
// lone surface is a hit when the triangle owns the edge and a miss when it does not.
// The convention is the one that matches the GPU on validation_radiosity, which
// has such rays by the thousand: its lightmap comes out the same on the CPU and
// with -cuda (0.0000 %), and 0.09 % apart with the opposite convention.
static FORCEINLINE fltx4 RayMissesTriangle(const FourRays &rays,
                                           const RayShear_t &shear,
                                           const Vector *tri) {
  const fltx4 &ox = rays.origin[shear.kx];
  const fltx4 &oy = rays.origin[shear.ky];
  const fltx4 &oz = rays.origin[shear.kz];

  fltx4 az = SubSIMD(ReplicateX4(tri[0][shear.kz]), oz);
  fltx4 ax = SubSIMD(SubSIMD(ReplicateX4(tri[0][shear.kx]), ox), MulSIMD(shear.sx, az));
  fltx4 ay = SubSIMD(SubSIMD(ReplicateX4(tri[0][shear.ky]), oy), MulSIMD(shear.sy, az));
  fltx4 bz = SubSIMD(ReplicateX4(tri[1][shear.kz]), oz);
  fltx4 bx = SubSIMD(SubSIMD(ReplicateX4(tri[1][shear.kx]), ox), MulSIMD(shear.sx, bz));
  fltx4 by = SubSIMD(SubSIMD(ReplicateX4(tri[1][shear.ky]), oy), MulSIMD(shear.sy, bz));
  fltx4 cz = SubSIMD(ReplicateX4(tri[2][shear.kz]), oz);
  fltx4 cx = SubSIMD(SubSIMD(ReplicateX4(tri[2][shear.kx]), ox), MulSIMD(shear.sx, cz));
  fltx4 cy = SubSIMD(SubSIMD(ReplicateX4(tri[2][shear.ky]), oy), MulSIMD(shear.sy, cz));

  fltx4 u = SubSIMD(MulSIMD(cx, by), MulSIMD(cy, bx)); // edge b -> c
  fltx4 v = SubSIMD(MulSIMD(ax, cy), MulSIMD(ay, cx)); // edge c -> a
  fltx4 w = SubSIMD(MulSIMD(bx, ay), MulSIMD(by, ax)); // edge a -> b

  fltx4 negative = OrSIMD(OrSIMD(CmpLtSIMD(u, Four_Zeros), CmpLtSIMD(v, Four_Zeros)),
                          CmpLtSIMD(w, Four_Zeros));
  fltx4 positive = OrSIMD(OrSIMD(CmpGtSIMD(u, Four_Zeros), CmpGtSIMD(v, Four_Zeros)),
                          CmpGtSIMD(w, Four_Zeros));
  fltx4 miss = AndSIMD(negative, positive); // signs of both kinds: outside

  fltx4 uZero = CmpEqSIMD(u, Four_Zeros);
  fltx4 vZero = CmpEqSIMD(v, Four_Zeros);
  fltx4 wZero = CmpEqSIMD(w, Four_Zeros);
  if (!IsAnyNegative(OrSIMD(OrSIMD(uZero, vZero), wZero)))
    return miss; // no ray is exactly on an edge

  // a ray exactly on an edge (or at a corner): the owner of the edge takes it
  fltx4 turned = AndNotSIMD(positive, negative); // only negative functions
  fltx4 signBits = ReplicateX4(-0.0f);
  turned = AndSIMD(turned, signBits);

  fltx4 ownU = RT_EDGE_OWNED(XorSIMD(SubSIMD(cx, bx), turned), XorSIMD(SubSIMD(cy, by), turned)); // b -> c
  fltx4 ownV = RT_EDGE_OWNED(XorSIMD(SubSIMD(ax, cx), turned), XorSIMD(SubSIMD(ay, cy), turned)); // c -> a
  fltx4 ownW = RT_EDGE_OWNED(XorSIMD(SubSIMD(bx, ax), turned), XorSIMD(SubSIMD(by, ay), turned)); // a -> b
  // an edge that is not a tie is inside by its sign; one that is takes the owner's answer
  fltx4 notOwned = OrSIMD(OrSIMD(AndNotSIMD(ownU, uZero), AndNotSIMD(ownV, vZero)), AndNotSIMD(ownW, wZero));
  // a ray on all three edges (the triangle seen edge on) hits nothing
  fltx4 noSign = AndNotSIMD(OrSIMD(negative, positive), CmpEqSIMD(Four_Zeros, Four_Zeros));
  return OrSIMD(OrSIMD(miss, notOwned), noSign);
}

// The callback of a split trace (the dispatcher below) is given only the lanes
// that carry one of the caller's rays. The tracer takes four rays at a time, so
// a lane that has no ray of this pass holds a copy of the ray being traced; when
// that copy hit a transparent triangle, the callback took the triangle's
// coverage into a lane whose own ray was not traced in this pass and added it to
// whatever that ray's own pass found: the shadow of an alpha-tested prop was
// darker for a ray that was traced apart from the others (#190). The path that
// traces the four rays together has no such lane.
class CActiveLanesCallback : public ITransparentTriangleCallback {
public:
  CActiveLanesCallback(ITransparentTriangleCallback *pInner, fltx4 activeLanes)
      : m_pInner(pInner), m_ActiveLanes(activeLanes) {}

  virtual bool VisitTriangle_ShouldContinue(const TriIntersectData_t &triangle,
                                            const FourRays &rays,
                                            fltx4 *hitMask, fltx4 *b0,
                                            fltx4 *b1, fltx4 *b2, int32 hitID) {
    fltx4 activeHits = AndSIMD(*hitMask, m_ActiveLanes);
    // no lane that carries a ray hit it: nothing for the callback (callbacks
    // read an empty mask as "stop")
    if (!TestSignSIMD(activeHits))
      return true;
    bool bContinue = m_pInner->VisitTriangle_ShouldContinue(
        triangle, rays, &activeHits, b0, b1, b2, hitID);
    // a callback that clears lanes of the mask clears them for the tracer too;
    // the lanes that carry no ray are not the callback's to change
    *hitMask = OrSIMD(activeHits, AndNotSIMD(m_ActiveLanes, *hitMask));
    return bContinue;
  }

private:
  ITransparentTriangleCallback *m_pInner;
  fltx4 m_ActiveLanes;
};

void RayTracingEnvironment::Trace4Rays(
    const FourRays &rays, fltx4 TMin, fltx4 TMax, RayTracingResult *rslt_out,
    int32 skip_id, ITransparentTriangleCallback *pCallback) {
  int msk = rays.CalculateDirectionSignMask();
  float weakestComponent = 0.0f;
  ShearAxisFor(rays, &weakestComponent);
  if (msk != -1 && weakestComponent >= RT_MIN_SHEAR_COMPONENT)
    Trace4Rays(rays, TMin, TMax, msk, rslt_out, skip_id, pCallback);
  else {
    // sucky case - can't trace 4 rays at once. in the worst case, need to trace
    // all 4 separately, but usually we will still get 2x, Since our tracer only
    // does 4 at a time, we will have to cover up the undesired rays with the
    // desired ray

    //!! speed!! there is room for some sse-ization here
    FourRays tmprays;
    tmprays.origin = rays.origin;

    uint8 need_trace[4] = {1, 1, 1, 1};
    for (int try_trace = 0; try_trace < 4; try_trace++) {
      if (need_trace[try_trace]) {
        need_trace[try_trace] = 2; // going to trace it
        // replicate the ray being traced into all 4 rays
        tmprays.direction.x = ReplicateX4(rays.direction.X(try_trace));
        tmprays.direction.y = ReplicateX4(rays.direction.Y(try_trace));
        tmprays.direction.z = ReplicateX4(rays.direction.Z(try_trace));
        // now, see if any of the other remaining rays can be handled at the
        // same time: the same signs, and a component along the axis this ray
        // is sheared along (its largest) big enough for the edge test.
        int seedAxis = 0;
        for (int axis = 1; axis < 3; axis++)
          if (fabsf(SubFloat(rays.direction[axis], try_trace)) >
              fabsf(SubFloat(rays.direction[seedAxis], try_trace)))
            seedAxis = axis;
        for (int try2 = try_trace + 1; try2 < 4; try2++)
          if (need_trace[try2]) {
            if (SameSign(rays.direction.X(try2), rays.direction.X(try_trace)) &&
                SameSign(rays.direction.Y(try2), rays.direction.Y(try_trace)) &&
                SameSign(rays.direction.Z(try2), rays.direction.Z(try_trace)) &&
                fabsf(SubFloat(rays.direction[seedAxis], try2)) >=
                    RT_MIN_SHEAR_COMPONENT) {
              need_trace[try2] = 2;
              tmprays.direction.X(try2) = rays.direction.X(try2);
              tmprays.direction.Y(try2) = rays.direction.Y(try2);
              tmprays.direction.Z(try2) = rays.direction.Z(try2);
            }
          }
        // ok, now trace between 1 and 3 rays, and output the results. The
        // lanes marked 2 carry a ray of this pass: the callback sees those only.
        uint32 activeBits[4];
        for (int i = 0; i < 4; i++)
          activeBits[i] = (need_trace[i] == 2) ? 0xFFFFFFFFu : 0u;
        CActiveLanesCallback activeLanes(pCallback, LoadUnalignedSIMD(activeBits));
        RayTracingResult tmpresults;
        msk = tmprays.CalculateDirectionSignMask();
        assert(msk != -1);
        Trace4Rays(tmprays, TMin, TMax, msk, &tmpresults, skip_id,
                   pCallback ? &activeLanes : NULL);
        // now, move results to proper place
        for (int i = 0; i < 4; i++)
          if (need_trace[i] == 2) {
            need_trace[i] = 0;
            rslt_out->HitIds[i] = tmpresults.HitIds[i];
            SubFloat(rslt_out->HitDistance, i) =
                SubFloat(tmpresults.HitDistance, i);
            rslt_out->surface_normal.X(i) = tmpresults.surface_normal.X(i);
            rslt_out->surface_normal.Y(i) = tmpresults.surface_normal.Y(i);
            rslt_out->surface_normal.Z(i) = tmpresults.surface_normal.Z(i);
          }
      }
    }
  }
}

void RayTracingEnvironment::Trace4Rays(
    const FourRays &rays, fltx4 TMin, fltx4 TMax, int DirectionSignMask,
    RayTracingResult *rslt_out, int32 skip_id,
    ITransparentTriangleCallback *pCallback) {
  rays.Check();

  // how the rays are sheared for the edge test (the dispatcher above sends
  // rays together only when they share the axis)
  RayShear_t shear;
  MakeRayShear(rays, shear);

  memset(rslt_out->HitIds, 0xff, sizeof(rslt_out->HitIds));

  rslt_out->HitDistance = ReplicateX4(1.0e23);

  rslt_out->surface_normal.DuplicateVector(Vector(0., 0., 0.));
  FourVectors OneOverRayDir = rays.direction;
  OneOverRayDir.MakeReciprocalSaturate();

  // how far each ray goes, before the clipping below and the traversal narrow TMax
  const fltx4 RayLength = TMax;

  // now, clip rays against bounding box
  for (int c = 0; c < 3; c++) {
    fltx4 isect_min_t = MulSIMD(
        SubSIMD(ReplicateX4(m_MinBound[c]), rays.origin[c]), OneOverRayDir[c]);
    fltx4 isect_max_t = MulSIMD(
        SubSIMD(ReplicateX4(m_MaxBound[c]), rays.origin[c]), OneOverRayDir[c]);
    TMin = MaxSIMD(TMin, MinSIMD(isect_min_t, isect_max_t));
    TMax = MinSIMD(TMax, MaxSIMD(isect_min_t, isect_max_t));
  }
  // The distances to the bounding box and to the split planes below are rounded
  // (a reciprocal, a product): a ray that crosses a plane exactly where a
  // triangle's edge or corner lies, or leaves the box exactly where the sky's
  // triangles are, could be sent into one child of a node only, and miss the
  // triangle that the edge test would take (#173). So every comparison of a
  // crossing distance with the ray's interval gives the interval this much
  // room on both sides, and a ray visits both children when it is that close.
  // Visiting a child too many costs a little time and changes no result.
  const fltx4 SlackBelow = ReplicateX4(1.0f - RT_TRAVERSAL_SLACK);
  const fltx4 SlackAbove = ReplicateX4(1.0f + RT_TRAVERSAL_SLACK);

  fltx4 active = CmpLeSIMD(MulSIMD(TMin, SlackBelow),
                           MulSIMD(TMax, SlackAbove)); // mask of which rays are active
  if (!IsAnyNegative(active))
    return; // missed bounding box

  int32 mailboxids[MAILBOX_HASH_SIZE]; // used to avoid redundant triangle tests
  memset(mailboxids, 0xff, sizeof(mailboxids)); // !!speed!! keep around?

  // the transparent triangles this call has already handed to pCallback: exact,
  // where the mailbox is lossy (#172). Starts in this frame, grows on the heap
  // for a ray through more than 128 of them.
  CUtlVectorFixedGrowable<int32, 128> transparentCounted;

  // the triangles' corners, three per triangle in triangle order, for the edge
  // test (the intersection format keeps edge equations, not corners)
  const Vector *pTriangleVertices = TriangleVertices.Base();

  int front_idx[3], back_idx[3]; // based on ray direction, whether to
                                 // visit left or right node first

  if (DirectionSignMask & 1) {
    back_idx[0] = 0;
    front_idx[0] = 1;
  } else {
    back_idx[0] = 1;
    front_idx[0] = 0;
  }
  if (DirectionSignMask & 2) {
    back_idx[1] = 0;
    front_idx[1] = 1;
  } else {
    back_idx[1] = 1;
    front_idx[1] = 0;
  }
  if (DirectionSignMask & 4) {
    back_idx[2] = 0;
    front_idx[2] = 1;
  } else {
    back_idx[2] = 1;
    front_idx[2] = 0;
  }

  NodeToVisit NodeQueue[MAX_NODE_STACK_LEN];
  CacheOptimizedKDNode const *CurNode = &(OptimizedKDTree[0]);
  NodeToVisit *stack_ptr = &NodeQueue[MAX_NODE_STACK_LEN];
  while (1) {
    while (CurNode->NodeType() != KDNODE_STATE_LEAF) // traverse until next leaf
    {
      int split_plane_number = CurNode->NodeType();
      CacheOptimizedKDNode const *FrontChild =
          &(OptimizedKDTree[CurNode->LeftChild()]);

      fltx4 dist_to_sep_plane = // dist=(split-org)/dir
          MulSIMD(SubSIMD(ReplicateX4(CurNode->SplittingPlaneValue),
                          rays.origin[split_plane_number]),
                  OneOverRayDir[split_plane_number]);
      fltx4 TMinLow = MulSIMD(TMin, SlackBelow);
      fltx4 TMaxHigh = MulSIMD(TMax, SlackAbove);
      active = CmpLeSIMD(TMinLow, TMaxHigh); // mask of which rays are active

      // now, decide how to traverse children. can either do front,back, or do
      // front and push back.
      fltx4 hits_front = AndSIMD(active, CmpGeSIMD(dist_to_sep_plane, TMinLow));
      if (!IsAnyNegative(hits_front)) {
        // missed the front. only traverse back
        // printf("only visit back
        // %d\n",CurNode->LeftChild()+back_idx[split_plane_number]);
        CurNode = FrontChild + back_idx[split_plane_number];
        TMin = MaxSIMD(TMin, dist_to_sep_plane);

      } else {
        fltx4 hits_back = AndSIMD(active, CmpLeSIMD(dist_to_sep_plane, TMaxHigh));
        if (!IsAnyNegative(hits_back)) {
          // missed the back - only need to traverse front node
          // printf("only visit front
          // %d\n",CurNode->LeftChild()+front_idx[split_plane_number]);
          CurNode = FrontChild + front_idx[split_plane_number];
          TMax = MinSIMD(TMax, dist_to_sep_plane);
        } else {
          // at least some rays hit both nodes.
          // must push far, traverse near
          // printf("visit
          // %d,%d\n",CurNode->LeftChild()+front_idx[split_plane_number],
          //	   CurNode->LeftChild()+back_idx[split_plane_number]);
          assert(stack_ptr > NodeQueue);
          --stack_ptr;
          stack_ptr->node = FrontChild + back_idx[split_plane_number];
          stack_ptr->TMin = MaxSIMD(TMin, dist_to_sep_plane);
          stack_ptr->TMax = TMax;
          CurNode = FrontChild + front_idx[split_plane_number];
          TMax = MinSIMD(TMax, dist_to_sep_plane);
        }
      }
    }
    // hit a leaf! must do intersection check
    int ntris = CurNode->NumberOfTrianglesInLeaf();
    if (ntris) {
      int32 const *tlist = &(TriangleIndexList[CurNode->TriangleIndexStart()]);
      do {
        int tnum = *(tlist++);
        // printf("try tri %d\n",tnum);
        //  check mailbox
        int mbox_slot = tnum & (MAILBOX_HASH_SIZE - 1);
        TriIntersectData_t const *tri =
            &(OptimizedTriangleList[tnum].m_Data.m_IntersectData);
        if ((mailboxids[mbox_slot] != tnum) &&
            (tri->m_nTriangleID != skip_id)) {
          mailboxids[mbox_slot] = tnum;
          // compute plane intersection

          FourVectors N;
          N.x = ReplicateX4(tri->m_flNx);
          N.y = ReplicateX4(tri->m_flNy);
          N.z = ReplicateX4(tri->m_flNz);

          fltx4 DDotN = rays.direction * N;
          // mask off zero or near zero (ray parallel to surface)
          fltx4 did_hit = OrSIMD(CmpGtSIMD(DDotN, FourEpsilons),
                                 CmpLtSIMD(DDotN, FourNegativeEpsilons));

          fltx4 numerator = SubSIMD(ReplicateX4(tri->m_flD), rays.origin * N);

          fltx4 isect_t = DivSIMD(numerator, DDotN);
          // now, we have the distance to the plane. lets update our mask
          did_hit = AndSIMD(did_hit, CmpGtSIMD(isect_t, FourZeros));
          // did_hit=AndSIMD(did_hit,CmpLtSIMD(isect_t,TMax));
          did_hit = AndSIMD(did_hit, CmpLtSIMD(isect_t, rslt_out->HitDistance));

          if (!IsAnyNegative(did_hit))
            continue;

          // now, check the three edges (watertight: see RayMissesTriangle)
          did_hit = AndNotSIMD(
              RayMissesTriangle(rays, shear, pTriangleVertices + 3 * tnum), did_hit);

          if (!IsAnyNegative(did_hit))
            continue;

          // if the triangle is transparent
          if (tri->m_nFlags & FCACHETRI_TRANSPARENT) {
            if (pCallback) {
              // A transparent triangle counts only where the ray goes. A big
              // triangle can stand in a leaf the ray visits and lie beyond the
              // end of the ray (a light between the sample and the triangle),
              // and the plane test above does not stop at TMax (#190).
              did_hit = AndSIMD(did_hit, CmpLtSIMD(isect_t, RayLength));
              if (!IsAnyNegative(did_hit))
                continue;

              // A ray takes a transparent triangle's alpha once. The mailbox
              // above is a 256-slot table that forgets a triangle when another
              // one with the same low bits comes along, and a triangle that
              // stands in two kd-tree leaves is then tested again: its alpha
              // went in twice and transparent prop textures cast shadows that
              // were too dark (#172). Which of the four rays hit the triangle
              // does not depend on the leaf it is reached from, and a later
              // visit can only see fewer of them (HitDistance only shrinks), so
              // a triangle that already reached the callback is skipped whole.
              if (transparentCounted.Find(tnum) != -1)
                continue;
              transparentCounted.AddToTail(tnum);

              // The barycentric coordinates of the hit, for the texture
              // lookup only: whether the ray hit was decided above. They come
              // from the edge equations at the hit point in the triangle's
              // plane, so a ray on an edge can see one a hair outside 0..1,
              // which the lookup takes as the nearest texel.
              fltx4 hitc1 =
                  AddSIMD(rays.origin[tri->m_nCoordSelect0],
                          MulSIMD(isect_t, rays.direction[tri->m_nCoordSelect0]));
              fltx4 hitc2 =
                  AddSIMD(rays.origin[tri->m_nCoordSelect1],
                          MulSIMD(isect_t, rays.direction[tri->m_nCoordSelect1]));
              fltx4 B0 =
                  MulSIMD(ReplicateX4(tri->m_ProjectedEdgeEquations[0]), hitc1);
              B0 = AddSIMD(B0, MulSIMD(ReplicateX4(tri->m_ProjectedEdgeEquations[1]),
                                       hitc2));
              B0 = AddSIMD(B0, ReplicateX4(tri->m_ProjectedEdgeEquations[2]));
              fltx4 B1 =
                  MulSIMD(ReplicateX4(tri->m_ProjectedEdgeEquations[3]), hitc1);
              B1 = AddSIMD(B1, MulSIMD(ReplicateX4(tri->m_ProjectedEdgeEquations[4]),
                                       hitc2));
              B1 = AddSIMD(B1, ReplicateX4(tri->m_ProjectedEdgeEquations[5]));
              fltx4 B2 = AddSIMD(B1, B0);

              // assuming a triangle indexed as v0, v1, v2
              // the projected edge equations are set up such that the vert
              // opposite the first equation is v2, and the vert opposite the
              // second equation is v0 Therefore we pass them back in 1, 2, 0
              // order Also B2 is currently B1 + B0 and needs to be 1 - (B1+B0)
              // in order to be a real barycentric coordinate.  Compute that now
              // and pass it to the callback
              fltx4 b2 = SubSIMD(Four_Ones, B2);
              if (pCallback->VisitTriangle_ShouldContinue(
                      *tri, rays, &did_hit, &B1, &b2, &B0, tnum)) {
                did_hit = Four_Zeros;
              }
            }
          }
          // now, set the hit_id and closest_hit fields for any enabled rays
          fltx4 replicated_n = ReplicateIX4(tnum);
          StoreAlignedSIMD(
              (float *)rslt_out->HitIds,
              OrSIMD(AndSIMD(replicated_n, did_hit),
                     AndNotSIMD(did_hit,
                                LoadAlignedSIMD((float *)rslt_out->HitIds))));
          rslt_out->HitDistance =
              OrSIMD(AndSIMD(isect_t, did_hit),
                     AndNotSIMD(did_hit, rslt_out->HitDistance));

          rslt_out->surface_normal.x =
              OrSIMD(AndSIMD(N.x, did_hit),
                     AndNotSIMD(did_hit, rslt_out->surface_normal.x));
          rslt_out->surface_normal.y =
              OrSIMD(AndSIMD(N.y, did_hit),
                     AndNotSIMD(did_hit, rslt_out->surface_normal.y));
          rslt_out->surface_normal.z =
              OrSIMD(AndSIMD(N.z, did_hit),
                     AndNotSIMD(did_hit, rslt_out->surface_normal.z));
        }
      } while (--ntris);
      // now, check if all rays have terminated
      fltx4 raydone = CmpLeSIMD(TMax, rslt_out->HitDistance);
      if (!IsAnyNegative(raydone)) {
        return;
      }
    }

    if (stack_ptr == &NodeQueue[MAX_NODE_STACK_LEN]) {
      return;
    }
    // pop stack!
    CurNode = stack_ptr->node;
    TMin = stack_ptr->TMin;
    TMax = stack_ptr->TMax;
    stack_ptr++;
  }
}

int RayTracingEnvironment::MakeLeafNode(int first_tri, int last_tri) {
  CacheOptimizedKDNode ret;
  ret.Children = KDNODE_STATE_LEAF + (TriangleIndexList.Count() << 2);
  ret.SetNumberOfTrianglesInLeafNode(1 + (last_tri - first_tri));
  for (int tnum = first_tri; tnum <= last_tri; tnum++)
    TriangleIndexList.AddToTail(tnum);
  OptimizedKDTree.AddToTail(ret);
  return OptimizedKDTree.Count() - 1;
}

void RayTracingEnvironment::CalculateTriangleListBounds(int32 const *tris,
                                                        int ntris,
                                                        Vector &minout,
                                                        Vector &maxout) {
  minout = Vector(1.0e23, 1.0e23, 1.0e23);
  maxout = Vector(-1.0e23, -1.0e23, -1.0e23);
  for (int i = 0; i < ntris; i++) {
    CacheOptimizedTriangle const &tri = OptimizedTriangleList[tris[i]];
    for (int v = 0; v < 3; v++)
      for (int c = 0; c < 3; c++) {
        minout[c] = min(minout[c], tri.Vertex(v)[c]);
        maxout[c] = max(maxout[c], tri.Vertex(v)[c]);
      }
  }
}

// Both the "quick" and regular kd tree building algorithms here use the
// "surface area heuristic": the relative probability of hitting the "left"
// subvolume (Vl) from a split is equal to that subvolume's surface area divided
// by its parent's surface area (Vp) : P(Vl | V)=SA(Vl)/SA(Vp). The same holds
// for the right subvolume, Vp. Nl is the number of triangles in the left
// volume, and Nr in the right volume. if Ct is the cost of traversing one tree
// node, and Ci is the cost of intersection with the primitive, than the cost of
// splitting is estimated as:
//
//    Ct+Ci*((SA(Vl)/SA(V))*Nl+(SA(Vr)/SA(V)*Nr)).
// and the cost of not splitting is
//    Ci*N
//
//  This both provides a metric to minimize when computing how and where to
//  split, and also a termination criterion.
//
// the "quick" method just splits down the middle, while the slow method splits
// at the best discontinuity of the cost formula. The quick method splits along
// the longest axis ; the regular algorithm tries all 3 to find which one
// results in the minimum cost
//
// both methods use the additional optimization of "growing" empty nodes - if
// the split results in one side being devoid of triangles, the empty side is
// "grown" as much as possible.
//

#define COST_OF_TRAVERSAL 75     // approximate #operations
#define COST_OF_INTERSECTION 167 // approximate #operations

float RayTracingEnvironment::CalculateCostsOfSplit(
    int split_plane, int32 const *tri_list, int ntris, Vector MinBound,
    Vector MaxBound, float &split_value, int &nleft, int &nright, int &nboth) {
  // determine the costs of splitting on a given axis, and label triangles with
  // respect to that axis by storing the value in coordselect0. It will also
  // return the number of tris in the left, right, and nboth groups, in order to
  // facilitate memory
  nleft = nboth = nright = 0;

  // now, label each triangle. Since we have not converted the triangles into
  // intersection fromat yet, we can use the CoordSelect0 field of each as a
  // temp.
  nleft = 0;
  nright = 0;
  nboth = 0;
  float min_coord = 1.0e23, max_coord = -1.0e23;

  for (int t = 0; t < ntris; t++) {
    CacheOptimizedTriangle &tri = OptimizedTriangleList[tri_list[t]];
    // determine max and min coordinate values for later optimization
    for (int v = 0; v < 3; v++) {
      min_coord = min(min_coord, tri.Vertex(v)[split_plane]);
      max_coord = max(max_coord, tri.Vertex(v)[split_plane]);
    }
    switch (tri.ClassifyAgainstAxisSplit(split_plane, split_value)) {
    case PLANECHECK_NEGATIVE:
      nleft++;
      tri.m_Data.m_GeometryData.m_nTmpData0 = PLANECHECK_NEGATIVE;
      break;

    case PLANECHECK_POSITIVE:
      nright++;
      tri.m_Data.m_GeometryData.m_nTmpData0 = PLANECHECK_POSITIVE;
      break;

    case PLANECHECK_STRADDLING:
      nboth++;
      tri.m_Data.m_GeometryData.m_nTmpData0 = PLANECHECK_STRADDLING;
      break;
    }
  }
  // now, if the split resulted in one half being empty, "grow" the empty half
  if (nleft && (nboth == 0) && (nright == 0))
    split_value = max_coord;
  if (nright && (nboth == 0) && (nleft == 0))
    split_value = min_coord;

  // now, perform surface area/cost check to determine whether this split was
  // worth it
  Vector LeftMins = MinBound;
  Vector LeftMaxes = MaxBound;
  Vector RightMins = MinBound;
  Vector RightMaxes = MaxBound;
  LeftMaxes[split_plane] = split_value;
  RightMins[split_plane] = split_value;
  float SA_L = BoxSurfaceArea(LeftMins, LeftMaxes);
  float SA_R = BoxSurfaceArea(RightMins, RightMaxes);
  float ISA = 1.0 / BoxSurfaceArea(MinBound, MaxBound);
  float cost_of_split = COST_OF_TRAVERSAL +
                        COST_OF_INTERSECTION * (nboth + (SA_L * ISA * (nleft)) +
                                                (SA_R * ISA * (nright)));
  return cost_of_split;
}

#define NEVER_SPLIT 0

void RayTracingEnvironment::RefineNode(int node_number, int32 const *tri_list,
                                       int ntris, Vector MinBound,
                                       Vector MaxBound, int depth) {
  if (ntris < 3) // never split empty lists
  {
    // no point in continuing
    OptimizedKDTree[node_number].Children =
        KDNODE_STATE_LEAF + (TriangleIndexList.Count() << 2);
    OptimizedKDTree[node_number].SetNumberOfTrianglesInLeafNode(ntris);

#ifdef DEBUG_RAYTRACE
    OptimizedKDTree[node_number].vecMins = MinBound;
    OptimizedKDTree[node_number].vecMaxs = MaxBound;
#endif

    for (int t = 0; t < ntris; t++)
      TriangleIndexList.AddToTail(tri_list[t]);
    return;
  }

  float best_cost = 1.0e23;
  int best_nleft = 0, best_nright = 0, best_nboth = 0;
  float best_splitvalue = 0;
  int split_plane = 0;

  int tri_skip = 1 + (ntris / 10); // don't try all trinagles as split
                                   // points when there are a lot of them
  for (int axis = 0; axis < 3; axis++) {
    for (int ts = -1; ts < ntris; ts += tri_skip) {
      for (int tv = 0; tv < 3; tv++) {
        int trial_nleft, trial_nright, trial_nboth;
        float trial_splitvalue;
        if (ts == -1)
          trial_splitvalue = 0.5 * (MinBound[axis] + MaxBound[axis]);
        else {
          // else, split at the triangle vertex if possible
          CacheOptimizedTriangle &tri = OptimizedTriangleList[tri_list[ts]];
          trial_splitvalue = tri.Vertex(tv)[axis];
          if ((trial_splitvalue > MaxBound[axis]) ||
              (trial_splitvalue < MinBound[axis]))
            continue; // don't try this vertex - not inside
        }
        //				printf("ts=%d tv=%d
        //tp=%f\n",ts,tv,trial_splitvalue);
        float trial_cost = CalculateCostsOfSplit(
            axis, tri_list, ntris, MinBound, MaxBound, trial_splitvalue,
            trial_nleft, trial_nright, trial_nboth);
        // 				printf("try %d cost=%f nl=%d nr=%d nb=%d
        // sp=%f\n",axis,trial_cost,trial_nleft,trial_nright, trial_nboth,
        // 					   trial_splitvalue);
        if (trial_cost < best_cost) {
          split_plane = axis;
          best_cost = trial_cost;
          best_nleft = trial_nleft;
          best_nright = trial_nright;
          best_nboth = trial_nboth;
          best_splitvalue = trial_splitvalue;
          // save away the axis classification of each triangle
          for (int t = 0; t < ntris; t++) {
            CacheOptimizedTriangle &tri = OptimizedTriangleList[tri_list[t]];
            tri.m_Data.m_GeometryData.m_nTmpData1 =
                tri.m_Data.m_GeometryData.m_nTmpData0;
          }
        }
        if (ts == -1)
          break;
      }
    }
  }
  float cost_of_no_split = COST_OF_INTERSECTION * ntris;
  if ((cost_of_no_split <= best_cost) || NEVER_SPLIT ||
      (depth > MAX_TREE_DEPTH)) {
    // no benefit to splitting. just make this a leaf node
    OptimizedKDTree[node_number].Children =
        KDNODE_STATE_LEAF + (TriangleIndexList.Count() << 2);
    OptimizedKDTree[node_number].SetNumberOfTrianglesInLeafNode(ntris);
#ifdef DEBUG_RAYTRACE
    OptimizedKDTree[node_number].vecMins = MinBound;
    OptimizedKDTree[node_number].vecMaxs = MaxBound;
#endif
    for (int t = 0; t < ntris; t++)
      TriangleIndexList.AddToTail(tri_list[t]);
  } else {
    // 		printf("best split was %d at %f (mid=%f,n=%d,
    // sk=%d)\n",split_plane,best_splitvalue,
    // 			   0.5*(MinBound[split_plane]+MaxBound[split_plane]),ntris,tri_skip);
    // its worth splitting!
    // we will achieve the splitting without sorting by using a selection
    // algorithm.
    int32 *new_triangle_list;
    new_triangle_list = new int32[ntris];

    // now, perform surface area/cost check to determine whether this split was
    // worth it
    Vector LeftMins = MinBound;
    Vector LeftMaxes = MaxBound;
    Vector RightMins = MinBound;
    Vector RightMaxes = MaxBound;
    LeftMaxes[split_plane] = best_splitvalue;
    RightMins[split_plane] = best_splitvalue;

    int n_left_output = 0;
    int n_both_output = 0;
    int n_right_output = 0;
    for (int t = 0; t < ntris; t++) {
      CacheOptimizedTriangle &tri = OptimizedTriangleList[tri_list[t]];
      switch (tri.m_Data.m_GeometryData.m_nTmpData1) {
      case PLANECHECK_NEGATIVE:
        //					printf("%d goes left\n",t);
        new_triangle_list[n_left_output++] = tri_list[t];
        break;
      case PLANECHECK_POSITIVE:
        n_right_output++;
        //					printf("%d goes right\n",t);
        new_triangle_list[ntris - n_right_output] = tri_list[t];
        break;
      case PLANECHECK_STRADDLING:
        //					printf("%d goes both\n",t);
        new_triangle_list[best_nleft + n_both_output] = tri_list[t];
        n_both_output++;
        break;
      }
    }
    int left_child = OptimizedKDTree.Count();
    int right_child = left_child + 1;
    // 		printf("node %d split on axis %d at %f, nl=%d nr=%d nb=%d lc=%d
    // rc=%d\n",node_number,
    // 			   split_plane,best_splitvalue,best_nleft,best_nright,best_nboth,
    // 			   left_child,right_child);
    OptimizedKDTree[node_number].Children = split_plane + (left_child << 2);
    OptimizedKDTree[node_number].SplittingPlaneValue = best_splitvalue;
#ifdef DEBUG_RAYTRACE
    OptimizedKDTree[node_number].vecMins = MinBound;
    OptimizedKDTree[node_number].vecMaxs = MaxBound;
#endif
    CacheOptimizedKDNode newnode;
    OptimizedKDTree.AddToTail(newnode);
    OptimizedKDTree.AddToTail(newnode);
    // now, recurse!
    if ((ntris < 20) && ((best_nleft == 0) || (best_nright == 0)))
      depth += 100;
    RefineNode(left_child, new_triangle_list, best_nleft + best_nboth, LeftMins,
               LeftMaxes, depth + 1);
    RefineNode(right_child, new_triangle_list + best_nleft,
               best_nright + best_nboth, RightMins, RightMaxes, depth + 1);
    delete[] new_triangle_list;
  }
}

void RayTracingEnvironment::SetupAccelerationStructure(void) {
  CacheOptimizedKDNode root{};
  OptimizedKDTree.AddToTail(root);
  int32 *root_triangle_list = new int32[OptimizedTriangleList.Count()];
  for (int t = 0; t < OptimizedTriangleList.Count(); t++)
    root_triangle_list[t] = t;
  CalculateTriangleListBounds(root_triangle_list, OptimizedTriangleList.Count(),
                              m_MinBound, m_MaxBound);
  RefineNode(0, root_triangle_list, OptimizedTriangleList.Count(), m_MinBound,
             m_MaxBound, 0);
  delete[] root_triangle_list;

  // now, convert all triangles to "intersection format"
  for (int i = 0; i < OptimizedTriangleList.Count(); i++)
    OptimizedTriangleList[i].ChangeIntoIntersectionFormat();
}

void RayTracingEnvironment::AddInfinitePointLight(Vector position,
                                                  Vector intensity) {
  LightDesc_t mylight(position, intensity);
  LightList.AddToTail(mylight);
}
