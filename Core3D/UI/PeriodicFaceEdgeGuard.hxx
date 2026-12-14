#pragma once
// One guard for every OCCT face merge (ShapeUpgrade_UnifySameDomain) in the engine (CTO 12 Dec, C2 root cause,
// ASTRA-6-3-20261212/freeze-rootcause/ROOTCAUSE.md). OCCT 7.8.0's unifier loses the sign of a cylinder rotation
// (TransformPCurves takes the unsigned Angle when the two V axes point opposite ways) when two coaxial patches of
// one round face share an arc, and RelocatePCurvesToNewUorigin then retries the same edge for ever: the app froze
// on a box with one rounded upright corner whose top was pulled up (both Y-far corners hang, both Y-near pass).
// The fix upstream is OCCT PR 557 (7.9.2). Until then no curved face may take part in a merge: every edge of every
// face whose surface is periodic (a cylinder, cone, sphere, torus, revolved face; a trimmed surface is unwrapped as
// OCCT does) is kept, so OCCT never groups two patches of a round face. Flat faces still merge as before (a pulled
// box keeps six faces, a Flat Bevel finds no seam), and AllowInternalEdges(false), which every caller keeps, stops
// OCCT from joining periodic faces across a straight edge.
#include <BRep_Tool.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <Precision.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

namespace core3d {

//! True when `face` lies on a surface OCCT treats as periodic in U or V.
inline Standard_Boolean FaceIsOnPeriodicSurface(const TopoDS_Face& face)
{
    TopLoc_Location location;
    Handle(Geom_Surface) surface = BRep_Tool::Surface(face, location);
    while (!surface.IsNull() && surface->IsKind(STANDARD_TYPE(Geom_RectangularTrimmedSurface))) {
        surface = Handle(Geom_RectangularTrimmedSurface)::DownCast(surface)->BasisSurface();
    }
    return !surface.IsNull() && (surface->IsUPeriodic() || surface->IsVPeriodic());
}

//! Every edge of every face of `shape` that lies on a periodic surface (empty when there is none).
inline TopTools_MapOfShape PeriodicFaceEdges(const TopoDS_Shape& shape)
{
    TopTools_MapOfShape edges;
    if (shape.IsNull()) return edges;
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    for (Standard_Integer index = 1; index <= faces.Extent(); ++index) {
        const TopoDS_Face& face = TopoDS::Face(faces(index));
        if (!FaceIsOnPeriodicSurface(face)) continue;
        for (TopExp_Explorer edge(face, TopAbs_EDGE); edge.More(); edge.Next()) edges.Add(edge.Current());
    }
    return edges;
}

//! Call after the caller's own KeepShapes and before Build(): keeps every edge of every curved (periodic) face of
//! `shape`, the shape the unifier was made with. Adds to what the caller kept; flat faces still merge.
inline void KeepPeriodicFaceEdges(ShapeUpgrade_UnifySameDomain& unify, const TopoDS_Shape& shape)
{
    const TopTools_MapOfShape edges = PeriodicFaceEdges(shape);
    if (!edges.IsEmpty()) unify.KeepShapes(edges);
}

//! BRepAlgoAPI_BuilderAlgo::SimplifyResult() with its own settings (OCCT 7.8.0: edges and faces, BSplines joined,
//! the operation's fuzzy value as linear tolerance, Precision::Angular(), safe input, no internal edges), plus the
//! periodic-face guard above. Returns the simplified shape; history is not merged (no caller reads it after).
inline TopoDS_Shape GuardedSimplifyResult(const TopoDS_Shape& shape, const Standard_Real fuzzyValue)
{
    if (shape.IsNull()) return shape;
    ShapeUpgrade_UnifySameDomain unify(shape, Standard_True, Standard_True, Standard_True);
    unify.SetLinearTolerance(fuzzyValue);
    unify.SetAngularTolerance(Precision::Angular());
    unify.SetSafeInputMode(Standard_True);
    unify.AllowInternalEdges(Standard_False);
    KeepPeriodicFaceEdges(unify, shape);
    unify.Build();
    if (unify.Shape().IsNull()) return shape;
    return unify.Shape();
}

} // namespace core3d
