#include "OrdinaryEditController.hpp"
//
//  TransformInspectorMeasurementController.cpp
//  Core3D
//

#include "TransformInspectorMeasurementController.hpp"

#include "ObjectInteractor.hpp"
#include "ShapeInteractor.hpp"
#include "../Common/Core3DMobileResourceLimits.h"
#include "../OCCTKit/AnalyticBooleanSolid.hxx"
#include "../OCCTKit/CylindricalCutDefinition.hxx"
#include "../OCCTKit/SweepPersistence.hxx"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBndLib.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <gp_Pnt2d.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <TopExp.hxx>
#include <gp.hxx>
#include <gp_Ax2.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_GTrsf.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <StdSelect_BRepOwner.hxx>
#include <TDataStd_Name.hxx>
#include <TDataStd_Real.hxx>
#include <TDF_Data.hxx>
#include <TNaming_NamedShape.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_EulerSequence.hxx>
#include <gp_Pnt.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_XYZ.hxx>

#include <dispatch/dispatch.h>
#include <os/signpost.h>
#include <pthread.h>
#include <TargetConditionals.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <list>
#include <iterator>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace core3d {

namespace {

// Recognize only complete, valid axis-aligned primitives. Face counts alone
// must never turn a cut, split, bevel or arbitrary imported solid into a box.
int InspectorAnalyticPrimitiveKind(const TopoDS_Shape& shape) {
    if (shape.IsNull() || shape.ShapeType() != TopAbs_SOLID
        || shape.Orientation() != TopAbs_FORWARD) return 0;
    int faces = 0, cylinders = 0;
    std::array<std::vector<double>, 3> planes;
    for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
        if (++faces > 6) return 0;
        BRepAdaptor_Surface surface(TopoDS::Face(it.Current()), Standard_True);
        if (surface.GetType() == GeomAbs_Plane) {
            const auto plane = surface.Plane();
            const auto normal = plane.Axis().Direction();
            const std::array<double, 3> components = {
                std::abs(normal.X()), std::abs(normal.Y()), std::abs(normal.Z())};
            const auto largest = std::max_element(components.begin(), components.end());
            if (*largest < 1 - 1e-12) return 0;
            const int axis = int(largest - components.begin());
            planes[axis].push_back(plane.Location().Coord(axis + 1));
        } else if (surface.GetType() == GeomAbs_Cylinder) {
            if (++cylinders != 1 || surface.Cylinder().Axis().Direction().Z() < 1 - 1e-12)
                return 0;
        } else return 0;
    }
    TopTools_IndexedMapOfShape edges, vertices;
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
    int kind = 0;
    if (faces == 6 && cylinders == 0 && edges.Extent() == 12 && vertices.Extent() == 8) {
        for (const auto& pair : planes)
            if (pair.size() != 2 || std::abs(pair[0] - pair[1]) <= Precision::Confusion()) return 0;
        kind = 1;
    } else if (faces == 3 && cylinders == 1 && edges.Extent() == 3 && vertices.Extent() == 2
               && planes[0].empty() && planes[1].empty() && planes[2].size() == 2
               && std::abs(planes[2][0] - planes[2][1]) > Precision::Confusion()) {
        kind = 2;
    }
    return kind != 0 && BRepCheck_Analyzer(shape, Standard_True).IsValid() ? kind : 0;
}

// DIM-FLOOR (CTO 23 Nov 09:06, rule A of O/DIMENSIONS-GROW-RULE-PROPOSAL.md): which end of
// the part's own box a typed Dimensions size keeps in place. -1 = the middle (as before);
// 0 = the low end, 1 = the high end of the own axis. Only a part that STANDS ON THE FLOOR
// keeps its floor: the typed own axis points straight up or down in the world (any turn
// round the vertical, quarter turns otherwise) and the part's lowest point is at Z 0
// within 0.01 mm. Then the end that rests on the floor stays and the part grows up from it.
// A part off the floor, or at a slant, keeps its middle as before.
int DimensionAnchorEnd(const gp_Trsf& theWorld, const std::array<double, 6>& theOwnBox,
                       int theAxis, double theMetersPerUnit) noexcept
{
    try {
        if (theAxis < 0 || theAxis > 2) return -1;
        const gp_Mat aTurn = theWorld.HVectorialPart();
        constexpr double kSquare = 1.0e-9;
        int aVertical = -1;
        for (int j = 0; j < 3; ++j) {
            const double aUp = aTurn.Value(3, j + 1);
            if (!std::isfinite(aUp)) return -1;
            if (std::abs(std::abs(aUp) - 1.0) <= kSquare) aVertical = j;
            else if (std::abs(aUp) > kSquare) return -1; // at a slant: nothing stands
        }
        if (aVertical != theAxis) return -1; // a sideways size never moves the floor
        const double aUp = aTurn.Value(3, theAxis + 1) * theWorld.ScaleFactor();
        const int anEnd = aUp > 0.0 ? 0 : 1;
        const double aLowest = theWorld.TranslationPart().Z()
            + aUp * theOwnBox[static_cast<std::size_t>(theAxis + 3 * anEnd)];
        const double aTolerance = (std::isfinite(theMetersPerUnit) && theMetersPerUnit > 0.0)
            ? 1.0e-5 / theMetersPerUnit : 0.01;
        return std::isfinite(aLowest) && std::abs(aLowest) <= aTolerance ? anEnd : -1;
    } catch (...) {
        return -1;
    }
}

// The own-axis coordinate that stays put when a size is typed (see DimensionAnchorEnd).
double DimensionFixedPoint(const std::array<double, 6>& theOwnBox, int theAxis, int theEnd) noexcept
{
    const auto i = static_cast<std::size_t>(theAxis);
    return theEnd == 0 ? theOwnBox[i] : theEnd == 1 ? theOwnBox[i + 3]
        : theOwnBox[i] * 0.5 + theOwnBox[i + 3] * 0.5;
}

// The own box after one typed size, placed as ResizeInspectorPrimitive places it (DIM-FLOOR:
// the end resting on the floor stays, otherwise the middle).
void ResizeDimensionBounds(std::array<double, 6>& theBox, int theAxis, double theTarget, int theEnd) noexcept
{
    const auto i = static_cast<std::size_t>(theAxis);
    const double half = theTarget * 0.5;
    const double center = theEnd == 0 ? theBox[i] + half
        : theEnd == 1 ? theBox[i + 3] - half
        : (theBox[i] + theBox[i + 3]) * 0.5;
    theBox[i] = center - half;
    theBox[i + 3] = center + half;
}

TopoDS_Shape ResizeInspectorPrimitive(int kind, const std::array<double, 6>& bounds,
                                      int axis, double target, int anchorEnd = -1) {
    std::array<double, 3> size, center;
    for (int i = 0; i < 3; ++i) {
        size[i] = bounds[i + 3] - bounds[i];
        center[i] = bounds[i] * 0.5 + bounds[i + 3] * 0.5;
    }
    size[axis] = target;
    // DIM-FLOOR: a part standing on the floor grows up from the end that rests on it.
    if (anchorEnd == 0) center[axis] = bounds[axis] + target * 0.5;
    else if (anchorEnd == 1) center[axis] = bounds[axis + 3] - target * 0.5;
    if (kind == 1) {
        return BRepPrimAPI_MakeBox(gp_Pnt(center[0] - size[0] * 0.5,
            center[1] - size[1] * 0.5, center[2] - size[2] * 0.5), size[0], size[1], size[2]).Shape();
    }
    const gp_Ax2 frame(gp_Pnt(center[0], center[1], center[2] - size[2] * 0.5), gp::DZ());
    const TopoDS_Shape cylinder = BRepPrimAPI_MakeCylinder(frame, size[0] * 0.5, size[2]).Shape();
    // Inspector dimensions are measured back from the BRep. Permit only the
    // kernel's positional tolerance when deciding that the two diameters match.
    if (std::abs(size[0] - size[1]) <= Precision::Confusion()) return cylinder;
    const double ratio = size[1] / size[0];
    const gp_GTrsf stretch(gp_Mat(1,0,0, 0,ratio,0, 0,0,1),
                          gp_XYZ(0, center[1] * (1 - ratio), 0));
    BRepBuilderAPI_GTransform oval(cylinder, stretch, Standard_True);
    return oval.IsDone() ? oval.Shape() : TopoDS_Shape();
}

constexpr double kLegacyMetersPerUnit = 0.001;
constexpr double kQuaternionHalfTurnZeroTolerance =
    64.0 * std::numeric_limits<double>::epsilon();
constexpr double kRadiansToDegrees =
    57.295779513082320876798154814105;

bool PositionIsFiniteAndBounded(
    const TransformInspectorVector3& thePosition) noexcept
{
    const auto isValid = [](const double theValue) {
        return std::isfinite(theValue)
            && std::abs(theValue)
                <= limits::kMaximumModelCoordinateMagnitude;
    };
    return isValid(thePosition.x)
        && isValid(thePosition.y)
        && isValid(thePosition.z);
}

std::atomic<std::uint64_t> gNextPositionEditGeneration{0};

bool TryNextPositionEditGeneration(
    std::uint64_t& theGeneration) noexcept
{
    std::uint64_t aCurrent =
        gNextPositionEditGeneration.load(std::memory_order_relaxed);
    while (aCurrent != std::numeric_limits<std::uint64_t>::max()) {
        if (gNextPositionEditGeneration.compare_exchange_weak(
                aCurrent,
                aCurrent + 1,
                std::memory_order_relaxed,
                std::memory_order_relaxed)) {
            theGeneration = aCurrent + 1;
            return true;
        }
    }
    theGeneration = 0;
    return false;
}

bool TryPublicEditGeneration(
    const Standard_Integer theNativeGeneration,
    std::uint64_t& thePublicGeneration) noexcept
{
    if (theNativeGeneration < 0) {
        thePublicGeneration = 0;
        return false;
    }
    thePublicGeneration =
        static_cast<std::uint64_t>(theNativeGeneration) + 1;
    return thePublicGeneration != 0;
}

//! Once armed, every exit path attempts a direct OCAF abort. In particular,
//! cleanup must not depend on HasOpenCommand(), because that diagnostic can
//! itself raise while a command is live.
class OcafCommandAbortGuard final {
public:
    explicit OcafCommandAbortGuard(
        Handle(TDocStd_Document) theDocument) noexcept
    : myDocument(std::move(theDocument))
    {
    }

    OcafCommandAbortGuard(const OcafCommandAbortGuard&) = delete;
    OcafCommandAbortGuard& operator=(
        const OcafCommandAbortGuard&) = delete;

    ~OcafCommandAbortGuard() noexcept
    {
        if (!myArmed || myDocument.IsNull()) {
            return;
        }
        try {
            myDocument->AbortCommand();
        } catch (...) {
        }
    }

    void arm() noexcept { myArmed = true; }
    void release() noexcept { myArmed = false; }

    bool abortNow() noexcept
    {
        if (!myArmed || myDocument.IsNull()) {
            return false;
        }
        try {
            myDocument->AbortCommand();
            if (myDocument->HasOpenCommand()) {
                return false;
            }
            myArmed = false;
            return true;
        } catch (...) {
            return false;
        }
    }

private:
    Handle(TDocStd_Document) myDocument;
    bool myArmed = false;
};

// These are the serialization-stable Core3DModelCapability bits. Keeping the
// representation policy here means the public bridge copies one authoritative
// value instead of re-reading OCAF or reconstructing feature policy.
constexpr std::uint64_t kBRepModelCapabilities = (1ull << 20) - 1ull;
constexpr std::uint64_t kTriangleMeshModelCapabilities =
    (1ull << 0)  // ObjectSelection
    | (1ull << 2)  // Translate
    | (1ull << 3)  // Rotate
    | (1ull << 4)  // UniformScale (persisted transform only)
    | (1ull << 6)  // Delete
    | (1ull << 7)  // Duplicate
    | (1ull << 12) // Material
    | (1ull << 13) // ExportOBJ
    | (1ull << 14) // ExportSTL
    | (1ull << 15) // ExportGLB
    | (1ull << 17)  // LinearArray
    | (1ull << 19); // RadialArray

bool TryInspectorRepresentation(
    const OcctGeometryRepresentation theStoredRepresentation,
    TransformInspectorGeometryRepresentation& theRepresentation,
    std::uint64_t& theCapabilities) noexcept
{
    switch (theStoredRepresentation) {
        case OcctGeometryRepresentation::LegacyUnknown:
        case OcctGeometryRepresentation::BRep:
            theRepresentation =
                TransformInspectorGeometryRepresentation::BRep;
            theCapabilities = kBRepModelCapabilities;
            return true;
        case OcctGeometryRepresentation::TriangleMesh:
            theRepresentation =
                TransformInspectorGeometryRepresentation::TriangleMesh;
            theCapabilities = kTriangleMeshModelCapabilities;
            return true;
        case OcctGeometryRepresentation::Invalid:
            break;
    }
    theRepresentation =
        TransformInspectorGeometryRepresentation::Invalid;
    theCapabilities = 0;
    return false;
}

// The one capability a bakeable saved Hole gets back (NonuniformScale, Dimensions).
constexpr std::uint64_t kSavedHoleBakeCapabilities=1ull<<5;
// The capability a part with a current Sweep record does not get (NonuniformScale, Dimensions; SWEEP-DIM B).
constexpr std::uint64_t kSweepWithheldCapabilities=1ull<<5;
// FABLE-REVIEW-75cf7974 follow-up 1 (CTO 14 Dec 08:15): the saved holes a size change cuts again, in order, on the
// resized hole-less base: the one hole, or every step of a list of holes when each is a plain round through hole
// (the Hole tool's). False = a record this resize cannot rebuild (a ring, a wedge, anything else): By numbers does
// not offer the size field for it and the commit refuses, so the field is never offered and then refused.
// FABLE-REVIEW-f9e9ada4 follow-up 2: a size change keeps each hole where it was, so a smaller part can put a hole
// across its side wall, where the cut opens the side (a notch, not a round hole). A hole is kept only when its circle
// lies wholly inside the resized part's box on the two axes across the hole; otherwise the size change is refused.
// The box is the part's bounding box, so this catches the box-like parts the Hole tool drills; a curved wall inside
// the box is not judged here.
// True when the hole's circle keeps wall on both sides of `axis` (one cross axis of the hole) inside `box`.
bool SavedHoleInsideAlong(const Bnd_Box& box,const core3d::analytic_boolean::Operand& hole,int axis) noexcept {
    if(box.IsVoid()||!(hole.radius>0)||axis<0||axis>2||axis==int(hole.axis))return false;
    double low[3],high[3];box.Get(low[0],low[1],low[2],high[0],high[1],high[2]);
    return hole.point[axis]-hole.radius>low[axis]&&hole.point[axis]+hole.radius<high[axis];
}
bool SavedHoleRecipesForResize(const core3d::retained_solid::Record& record,
    std::vector<core3d::analytic_boolean::Recipe>& recipes) noexcept {
    recipes.clear();
    try {
        if(!record.value||record.value->base.IsNull())return false;
        if(const auto* hole=std::get_if<core3d::retained_solid::Envelope>(&record.value->envelope)){
            recipes.push_back(core3d::cylindrical_cut::Recipe(*hole));return true;
        }
        const auto* program=std::get_if<core3d::retained_boolean::Program>(&record.value->envelope);
        // FABLE-REVIEW-f9e9ada4: a list of holes can also carry rounds made in the holes' editor (filletSteps); a
        // rebuild from the base and the holes alone would lose them, so such a part keeps its size (not offered).
        if(!program||program->steps.empty()||!program->filletSteps.empty())return false;
        for(const auto& step:program->steps){
            core3d::analytic_boolean::Recipe recipe;
            recipe.metersPerUnit=program->source.metersPerUnit;recipe.operation=step.operation;recipe.tool=step.operand;
            if(step.operand.kind!=core3d::analytic_boolean::OperandKind::Cylinder
                ||!core3d::analytic_boolean::Inspect(recipe)){recipes.clear();return false;}
            recipes.push_back(recipe);
        }
        return true;
    }catch(...){recipes.clear();return false;}
}
bool TryInspectorOwnedRepresentation(const Handle(OcctDocument)& owner,const TDF_Label& label,
    TransformInspectorGeometryRepresentation& representation,std::uint64_t& capabilities) noexcept {
    try {
        if(owner.IsNull()||label.IsNull()
            ||!TryInspectorRepresentation(owner->StoredGeometryRepresentationForLabel(label),representation,capabilities))return false;
        core3d::retained_solid::Record retained;
        if(!core3d::retained_solid::Read(owner->Document(),label,retained))return false;
        if(retained.value){
            std::uint64_t unsupported=core3d::cylindrical_cut::UnsupportedOccurrenceCapabilities;
            // HOLE-BOX-DIM (round 1): Dimensions on a part with a standalone saved Hole bakes the
            // hole into the part inside its own command (as Push-pull, Bevel and Shell do; Undo
            // restores the resizable hole), so By numbers keeps the one-axis resize for it.
            std::vector<core3d::analytic_boolean::Recipe> holes;
            if(owner->CanBakeSavedCutForFaceEdit(label)&&SavedHoleRecipesForResize(retained,holes))
                unsupported&=~kSavedHoleBakeCapabilities;
            capabilities&=~unsupported;
        }
        // SWEEP-DIM option B (CTO 19 Nov 09:23): a part with a current Sweep record keeps its guide and
        // round section as numbers and is never stretched along one axis (OrdinaryEditController refuses
        // any geometry change but SweepRebuild), so By numbers shows its Dimensions read-only instead of
        // a number box that takes a value and throws it away. Move, Rotate and Uniform scale (placement
        // only) stay. A malformed record keeps today's capabilities (its commit is still refused).
        core3d::sweep_persistence::Record sweep;
        if(core3d::sweep_persistence::Read(owner->Document(),label,sweep)&&!sweep.label.IsNull())
            capabilities&=~kSweepWithheldCapabilities;
        return true;
    }catch(...){return false;}
}

bool TryReadMetersPerUnit(
    const Handle(TDocStd_Document)& theDocument,
    double& theMetersPerUnit) noexcept
{
    theMetersPerUnit = kLegacyMetersPerUnit;
    if (theDocument.IsNull()) {
        return false;
    }
    try {
        const Standard_Boolean hasLengthUnit =
            XCAFDoc_DocumentTool::GetLengthUnit(
                theDocument, theMetersPerUnit);
        return (hasLengthUnit
                   && std::isfinite(theMetersPerUnit)
                   && theMetersPerUnit > 0.0)
            || (!hasLengthUnit
                && theMetersPerUnit == kLegacyMetersPerUnit);
    } catch (...) {
        return false;
    }
}

using Clock = std::chrono::steady_clock;

os_log_t TransformInspectorSignpostLog() noexcept
{
    static os_log_t aLog = os_log_create(
        "com.shapeyard.core3d",
        "TransformInspector");
    return aLog;
}

enum class TransformInspectorSignpost : std::uint8_t {
    Capture = 0,
    MeshSweep,
    BRepCopy,
    Accept,
};

class ScopedTransformInspectorSignpost final {
public:
    explicit ScopedTransformInspectorSignpost(
        const TransformInspectorSignpost theKind) noexcept
    : myKind(theKind),
      myIdentifier(os_signpost_id_generate(
          TransformInspectorSignpostLog()))
    {
        switch (myKind) {
            case TransformInspectorSignpost::Capture:
                os_signpost_interval_begin(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.capture");
                break;
            case TransformInspectorSignpost::MeshSweep:
                os_signpost_interval_begin(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.mesh_sweep");
                break;
            case TransformInspectorSignpost::BRepCopy:
                os_signpost_interval_begin(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.brep_copy");
                break;
            case TransformInspectorSignpost::Accept:
                os_signpost_interval_begin(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.accept");
                break;
        }
    }

    ~ScopedTransformInspectorSignpost() noexcept
    {
        switch (myKind) {
            case TransformInspectorSignpost::Capture:
                os_signpost_interval_end(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.capture");
                break;
            case TransformInspectorSignpost::MeshSweep:
                os_signpost_interval_end(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.mesh_sweep");
                break;
            case TransformInspectorSignpost::BRepCopy:
                os_signpost_interval_end(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.brep_copy");
                break;
            case TransformInspectorSignpost::Accept:
                os_signpost_interval_end(
                    TransformInspectorSignpostLog(), myIdentifier,
                    "inspector.accept");
                break;
        }
    }

private:
    TransformInspectorSignpost myKind;
    os_signpost_id_t myIdentifier;
};

double MillisecondsSince(const Clock::time_point theStart) noexcept
{
    return std::chrono::duration<double, std::milli>(
               Clock::now() - theStart)
        .count();
}

struct TransformInspectorBoundsKey {
    Handle(TDocStd_Document) document;
    TopoDS_Shape shape;
};

struct TransformInspectorBoundsValue {
    std::array<double, 6> bounds{};
    TransformInspectorVector3 localDimensions;
    // Measure's floor size of the shape turned by exactly `floorRotation`
    // (unscaled). The turn is not in the cache key: a transform-only edit
    // keeps the own box, and a new turn only recomputes this floor box.
    bool hasFloor = false;
    TransformInspectorQuaternion floorRotation;
    TransformInspectorVector3 floorLocalDimensions;
    // The floor box for exactly `floorUnavailableRotation` could not be read
    // (on a device the mesh sweep's watchdog cut it). The known own box is
    // kept and shown, and that turn is not swept again on every refresh.
    bool floorUnavailable = false;
    TransformInspectorQuaternion floorUnavailableRotation;
};

enum class TransformInspectorNegativeBoundsReason : std::uint8_t {
    SweepAborted = 0,
    ExactBoundsFailed,
    CopyFailed,
};

bool BoundsKeysMatch(
    const TransformInspectorBoundsKey& theLeft,
    const TransformInspectorBoundsKey& theRight) noexcept
{
    try {
        return !theLeft.document.IsNull()
            && theLeft.document == theRight.document
            && !theLeft.shape.IsNull()
            && !theRight.shape.IsNull()
            // IsEqual is exactly TShape identity + Location + Orientation.
            && theLeft.shape.IsEqual(theRight.shape);
    } catch (...) {
        return false;
    }
}

bool TryBoundsValue(
    const Bnd_Box& theBox,
    TransformInspectorBoundsValue& theValue) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theBox.IsVoid() || theBox.IsOpen()) {
            return false;
        }
        theBox.Get(
            theValue.bounds[0],
            theValue.bounds[1],
            theValue.bounds[2],
            theValue.bounds[3],
            theValue.bounds[4],
            theValue.bounds[5]);
        for (const double aValue : theValue.bounds) {
            if (!std::isfinite(aValue)) {
                return false;
            }
        }
        const double aWidth =
            theValue.bounds[3] - theValue.bounds[0];
        const double aHeight =
            theValue.bounds[4] - theValue.bounds[1];
        const double aDepth =
            theValue.bounds[5] - theValue.bounds[2];
        if (!std::isfinite(aWidth) || !std::isfinite(aHeight)
            || !std::isfinite(aDepth) || aWidth < 0.0
            || aHeight < 0.0 || aDepth < 0.0) {
            return false;
        }
        theValue.localDimensions = {aWidth, aHeight, aDepth};
        return true;
    } catch (...) {
        return false;
    }
}

// True when the turn is not made of quarter turns: then the part's own box
// does not lie along the floor and Measure needs the turned shape's box.
bool NeedsFloorBox(const TransformInspectorQuaternion& theTurn) noexcept
{
    const double aNorm = std::sqrt(theTurn.x * theTurn.x
        + theTurn.y * theTurn.y + theTurn.z * theTurn.z
        + theTurn.w * theTurn.w);
    if (!std::isfinite(aNorm) || aNorm <= 1e-9) {
        return false;
    }
    const double x = theTurn.x / aNorm, y = theTurn.y / aNorm,
        z = theTurn.z / aNorm, w = theTurn.w / aNorm;
    const double aMatrix[9] = {
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y),
    };
    for (const double anEntry : aMatrix) {
        const double aMagnitude = std::abs(anEntry);
        if (aMagnitude > 1e-6 && std::abs(aMagnitude - 1) > 1e-6) {
            return true;
        }
    }
    return false;
}

bool FloorBoxMatches(
    const TransformInspectorBoundsValue& theBounds,
    const TransformInspectorQuaternion& theTurn) noexcept
{
    return theBounds.hasFloor
        && theBounds.floorRotation.x == theTurn.x
        && theBounds.floorRotation.y == theTurn.y
        && theBounds.floorRotation.z == theTurn.z
        && theBounds.floorRotation.w == theTurn.w;
}

// True when nothing more can be read for this turn: its floor box is cached,
// or reading it was already cut short with the own box known.
bool FloorBoxSettled(
    const TransformInspectorBoundsValue& theBounds,
    const TransformInspectorQuaternion& theTurn) noexcept
{
    return FloorBoxMatches(theBounds, theTurn)
        || (theBounds.floorUnavailable
            && theBounds.floorUnavailableRotation.x == theTurn.x
            && theBounds.floorUnavailableRotation.y == theTurn.y
            && theBounds.floorUnavailableRotation.z == theTurn.z
            && theBounds.floorUnavailableRotation.w == theTurn.w);
}

bool TryFloorRotation(
    const TransformInspectorQuaternion& theTurn,
    gp_Trsf& theRotation) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        const double aNorm = std::sqrt(theTurn.x * theTurn.x
            + theTurn.y * theTurn.y + theTurn.z * theTurn.z
            + theTurn.w * theTurn.w);
        if (!std::isfinite(aNorm) || aNorm <= 1e-9) {
            return false;
        }
        theRotation = gp_Trsf();
        theRotation.SetRotation(gp_Quaternion(
            theTurn.x / aNorm, theTurn.y / aNorm,
            theTurn.z / aNorm, theTurn.w / aNorm));
        return true;
    } catch (...) {
        return false;
    }
}

bool TryApplyBounds(
    const TransformInspectorBoundsValue& theBounds,
    TransformInspectorMeasurement& theMeasurement) noexcept
{
    const double aScale = std::abs(theMeasurement.uniformScale);
    const TransformInspectorVector3 aDimensions = {
        theBounds.localDimensions.x * aScale,
        theBounds.localDimensions.y * aScale,
        theBounds.localDimensions.z * aScale,
    };
    if (!std::isfinite(aScale) || !std::isfinite(aDimensions.x)
        || !std::isfinite(aDimensions.y)
        || !std::isfinite(aDimensions.z)) {
        return false;
    }
    theMeasurement.localBounds = theBounds.bounds;
    theMeasurement.localDimensions = theBounds.localDimensions;
    theMeasurement.dimensions = aDimensions;
    theMeasurement.hasFloorDimensions = false;
    theMeasurement.floorDimensions = {};
    if (NeedsFloorBox(theMeasurement.quaternion)
        && FloorBoxMatches(theBounds, theMeasurement.quaternion)) {
        const TransformInspectorVector3 aFloor = {
            theBounds.floorLocalDimensions.x * aScale,
            theBounds.floorLocalDimensions.y * aScale,
            theBounds.floorLocalDimensions.z * aScale,
        };
        if (std::isfinite(aFloor.x) && std::isfinite(aFloor.y)
            && std::isfinite(aFloor.z) && aFloor.x >= 0.0
            && aFloor.y >= 0.0 && aFloor.z >= 0.0) {
            theMeasurement.floorDimensions = aFloor;
            theMeasurement.hasFloorDimensions = true;
        }
    }
    return true;
}

enum class TopologyAdmission : std::uint8_t {
    WithinLimit = 0,
    AboveLimit,
    Failed,
};

enum class TriangleMeshSweepOutcome : std::uint8_t {
    Success = 0,
    Failed,
    WatchdogAborted,
};

TopologyAdmission AdmitTriangleMeshBoundsSweep(
    const TopoDS_Shape& theShape,
    const Standard_Size theMaximumFaces,
    const Standard_Size theMaximumNodes,
    Standard_Size& theAdmittedNodeCount) noexcept
{
    theAdmittedNodeCount = 0;
    if (theShape.IsNull() || theMaximumFaces == 0
        || theMaximumNodes == 0) {
        return TopologyAdmission::Failed;
    }
    try {
        OCC_CATCH_SIGNALS
        Standard_Size aFaceCount = 0;
        for (TopExp_Explorer aFaceItem(theShape, TopAbs_FACE);
             aFaceItem.More(); aFaceItem.Next()) {
            if (++aFaceCount > theMaximumFaces) {
                return TopologyAdmission::AboveLimit;
            }
            const TopoDS_Face aFace = TopoDS::Face(aFaceItem.Current());
            TopLoc_Location aLocation;
            const Handle(Poly_Triangulation) aTriangulation =
                BRep_Tool::Triangulation(aFace, aLocation);
            if (aTriangulation.IsNull()
                || aTriangulation->HasDeferredData()
                || !aTriangulation->HasGeometry()
                || aTriangulation->NbNodes() <= 0
                || aTriangulation->NbTriangles() <= 0) {
                return TopologyAdmission::Failed;
            }
            const Standard_Size aFaceNodeCount =
                static_cast<Standard_Size>(
                    aTriangulation->NbNodes());
            if (aFaceNodeCount
                > theMaximumNodes - theAdmittedNodeCount) {
                return TopologyAdmission::AboveLimit;
            }
            theAdmittedNodeCount += aFaceNodeCount;
        }
        return aFaceCount > 0 && theAdmittedNodeCount > 0
            ? TopologyAdmission::WithinLimit
            : TopologyAdmission::Failed;
    } catch (...) {
        theAdmittedNodeCount = 0;
        return TopologyAdmission::Failed;
    }
}

TopologyAdmission CountBoundedTopology(
    const TopoDS_Shape& theShape,
    const Standard_Size theMaximumNodes,
    Standard_Size& theCount) noexcept
{
    theCount = 0;
    if (theShape.IsNull() || theMaximumNodes == 0) {
        return TopologyAdmission::Failed;
    }
    try {
        OCC_CATCH_SIGNALS
        std::vector<TopoDS_Shape> aStack;
        aStack.reserve(std::min<Standard_Size>(theMaximumNodes, 1'024));
        aStack.push_back(theShape);
        TopTools_IndexedMapOfShape aVisited;
        while (!aStack.empty()) {
            const TopoDS_Shape aCurrent = aStack.back();
            aStack.pop_back();
            if (aVisited.Contains(aCurrent)) {
                continue;
            }
            aVisited.Add(aCurrent);
            if (++theCount > theMaximumNodes) {
                return TopologyAdmission::AboveLimit;
            }
            for (TopoDS_Iterator aChild(
                     aCurrent, Standard_True, Standard_True);
                 aChild.More(); aChild.Next()) {
                if (!aVisited.Contains(aChild.Value())) {
                    if (aStack.size() >= theMaximumNodes) {
                        return TopologyAdmission::AboveLimit;
                    }
                    aStack.push_back(aChild.Value());
                }
            }
        }
        return theCount > 0
            ? TopologyAdmission::WithinLimit
            : TopologyAdmission::Failed;
    } catch (...) {
        theCount = 0;
        return TopologyAdmission::Failed;
    }
}

// BRepBndLib::AddOptimal can read a free-form face short: a 50 mm sphere sized to
// 41.6 mm along X becomes a rational spline face and read back 41.419 mm. A point
// on the face can only widen a box toward the true one, so for every free-form
// face that might reach past the box, search its six extremes on the exact surface
// (grid, then a shrinking pattern search kept inside the face) and add them.
void WidenBoundsToFreeformFaceExtremes(
    const TopoDS_Shape& theShape,
    Bnd_Box& theBox)
{
    constexpr int kGrid = 24;
    constexpr int kMaximumSteps = 400;
    if (theShape.IsNull() || theBox.IsVoid() || theBox.IsOpen()) {
        return;
    }
    for (TopExp_Explorer aFaceItem(theShape, TopAbs_FACE);
         aFaceItem.More(); aFaceItem.Next()) {
        const TopoDS_Face aFace = TopoDS::Face(aFaceItem.Current());
        BRepAdaptor_Surface aSurface(aFace, Standard_False);
        switch (aSurface.GetType()) {
            case GeomAbs_Plane:
            case GeomAbs_Cylinder:
            case GeomAbs_Cone:
            case GeomAbs_Sphere:
            case GeomAbs_Torus:
                continue;
            default:
                break;
        }
        Standard_Real aU0 = 0.0, aU1 = 0.0, aV0 = 0.0, aV1 = 0.0;
        BRepTools::UVBounds(aFace, aU0, aU1, aV0, aV1);
        if (!std::isfinite(aU0) || !std::isfinite(aU1) || !std::isfinite(aV0)
            || !std::isfinite(aV1) || !(aU1 > aU0) || !(aV1 > aV0)) {
            continue;
        }
        Bnd_Box aLoose;
        BRepBndLib::Add(aFace, aLoose, Standard_False);
        if (aLoose.IsVoid() || aLoose.IsOpen()) {
            continue;
        }
        double aLooseBounds[6];
        aLoose.Get(aLooseBounds[0], aLooseBounds[1], aLooseBounds[2],
                   aLooseBounds[3], aLooseBounds[4], aLooseBounds[5]);
        double aBounds[6];
        theBox.Get(aBounds[0], aBounds[1], aBounds[2],
                   aBounds[3], aBounds[4], aBounds[5]);
        bool aMayWiden = false;
        for (int anAxis = 0; anAxis < 3; ++anAxis) {
            aMayWiden = aMayWiden || aLooseBounds[anAxis] < aBounds[anAxis]
                || aLooseBounds[anAxis + 3] > aBounds[anAxis + 3];
        }
        if (!aMayWiden) {
            continue;
        }
        BRepTopAdaptor_FClass2d aClassifier(aFace, Precision::PConfusion());
        const auto inside = [&](const double theU, const double theV) {
            const TopAbs_State aState =
                aClassifier.Perform(gp_Pnt2d(theU, theV), Standard_False);
            return aState == TopAbs_IN || aState == TopAbs_ON;
        };
        struct Sample { double u, v; gp_Pnt point; };
        std::vector<Sample> aSamples;
        aSamples.reserve((kGrid + 1) * (kGrid + 1));
        for (int i = 0; i <= kGrid; ++i) {
            const double aU = i == kGrid ? aU1 : aU0 + (aU1 - aU0) * i / kGrid;
            for (int j = 0; j <= kGrid; ++j) {
                const double aV = j == kGrid ? aV1 : aV0 + (aV1 - aV0) * j / kGrid;
                if (inside(aU, aV)) {
                    aSamples.push_back({aU, aV, aSurface.Value(aU, aV)});
                }
            }
        }
        if (aSamples.empty()) {
            continue;
        }
        for (int anAxis = 0; anAxis < 3; ++anAxis) {
            for (const double aSign : {-1.0, 1.0}) {
                theBox.Get(aBounds[0], aBounds[1], aBounds[2],
                           aBounds[3], aBounds[4], aBounds[5]);
                if (aSign > 0.0 ? aLooseBounds[anAxis + 3] <= aBounds[anAxis + 3]
                                : aLooseBounds[anAxis] >= aBounds[anAxis]) {
                    continue;
                }
                const Sample* aStart = &aSamples.front();
                for (const Sample& aSample : aSamples) {
                    if (aSign * aSample.point.Coord(anAxis + 1)
                        > aSign * aStart->point.Coord(anAxis + 1)) {
                        aStart = &aSample;
                    }
                }
                double aU = aStart->u, aV = aStart->v;
                gp_Pnt aBest = aStart->point;
                double aBestValue = aSign * aBest.Coord(anAxis + 1);
                double aStepU = (aU1 - aU0) / kGrid, aStepV = (aV1 - aV0) / kGrid;
                const double aStopU = (aU1 - aU0) * 1.0e-13;
                const double aStopV = (aV1 - aV0) * 1.0e-13;
                for (int aStep = 0; aStep < kMaximumSteps
                     && (aStepU > aStopU || aStepV > aStopV); ++aStep) {
                    bool aMoved = false;
                    for (int a = -1; a <= 1 && !aMoved; ++a) {
                        for (int b = -1; b <= 1 && !aMoved; ++b) {
                            if (a == 0 && b == 0) {
                                continue;
                            }
                            const double aNextU = std::clamp(aU + a * aStepU, aU0, aU1);
                            const double aNextV = std::clamp(aV + b * aStepV, aV0, aV1);
                            const gp_Pnt aPoint = aSurface.Value(aNextU, aNextV);
                            const double aValue = aSign * aPoint.Coord(anAxis + 1);
                            if (std::isfinite(aValue) && aValue > aBestValue
                                && inside(aNextU, aNextV)) {
                                aU = aNextU;
                                aV = aNextV;
                                aBest = aPoint;
                                aBestValue = aValue;
                                aMoved = true;
                            }
                        }
                    }
                    if (!aMoved) {
                        aStepU *= 0.5;
                        aStepV *= 0.5;
                    }
                }
                theBox.Add(aBest);
            }
        }
    }
}

TriangleMeshSweepOutcome TrySweepTriangleMeshBounds(
    const TopoDS_Shape& theShape,
    const Standard_Size theAdmittedNodeCount,
    const Standard_Real theWatchdogDeadlineMilliseconds,
    const Standard_Size theWatchdogPollNodes,
    TransformInspectorBoundsValue& theValue,
    const TransformInspectorQuaternion* theFloorTurn = nullptr) noexcept
{
    if (theShape.IsNull()) {
        return TriangleMeshSweepOutcome::Failed;
    }
    try {
        OCC_CATCH_SIGNALS
        const Clock::time_point aStart = Clock::now();
        Bnd_Box aBounds;
        gp_Trsf aFloorRotation;
        const bool wantsFloor = theFloorTurn != nullptr
            && TryFloorRotation(*theFloorTurn, aFloorRotation);
        Bnd_Box aFloorBounds;
        Standard_Size aFaceCount = 0;
        Standard_Size aNodeCount = 0;
        for (TopExp_Explorer aFaceItem(theShape, TopAbs_FACE);
             aFaceItem.More(); aFaceItem.Next()) {
            ++aFaceCount;
            const TopoDS_Face aFace = TopoDS::Face(aFaceItem.Current());
            TopLoc_Location aLocation;
            const Handle(Poly_Triangulation) aTriangulation =
                BRep_Tool::Triangulation(aFace, aLocation);
            if (aTriangulation.IsNull()
                || aTriangulation->HasDeferredData()
                || !aTriangulation->HasGeometry()
                || aTriangulation->NbNodes() <= 0
                || aTriangulation->NbTriangles() <= 0) {
                return TriangleMeshSweepOutcome::Failed;
            }
            const bool hasIdentityLocation = aLocation.IsIdentity();
            const gp_Trsf& aLocationTransform =
                aLocation.Transformation();
            for (Standard_Integer aNodeIndex = 1;
                 aNodeIndex <= aTriangulation->NbNodes();
                 ++aNodeIndex) {
                gp_Pnt aPoint = aTriangulation->Node(aNodeIndex);
                if (!hasIdentityLocation) {
                    aPoint.Transform(aLocationTransform);
                }
                if (!std::isfinite(aPoint.X())
                    || !std::isfinite(aPoint.Y())
                    || !std::isfinite(aPoint.Z())) {
                    return TriangleMeshSweepOutcome::Failed;
                }
                aBounds.Update(aPoint.X(), aPoint.Y(), aPoint.Z());
                if (wantsFloor) {
                    const gp_Pnt aTurned =
                        aPoint.Transformed(aFloorRotation);
                    aFloorBounds.Update(
                        aTurned.X(), aTurned.Y(), aTurned.Z());
                }
                ++aNodeCount;
                if (theWatchdogPollNodes > 0
                    && aNodeCount % theWatchdogPollNodes == 0
                    && aNodeCount < theAdmittedNodeCount
                    && std::isfinite(theWatchdogDeadlineMilliseconds)
                    && MillisecondsSince(aStart)
                        >= theWatchdogDeadlineMilliseconds) {
                    return TriangleMeshSweepOutcome::WatchdogAborted;
                }
            }
        }
        if (aFaceCount == 0 || aNodeCount == 0
            || !TryBoundsValue(aBounds, theValue)) {
            return TriangleMeshSweepOutcome::Failed;
        }
        theValue.hasFloor = false;
        TransformInspectorBoundsValue aFloorValue;
        if (wantsFloor && TryBoundsValue(aFloorBounds, aFloorValue)) {
            theValue.hasFloor = true;
            theValue.floorRotation = *theFloorTurn;
            theValue.floorLocalDimensions = aFloorValue.localDimensions;
        }
        return TriangleMeshSweepOutcome::Success;
    } catch (...) {
        return TriangleMeshSweepOutcome::Failed;
    }
}

bool TryReadReal(
    const TDF_Label& theDefinition,
    const Standard_Integer theTag,
    const double theDefault,
    double& theValue) noexcept
{
    theValue = theDefault;
    if (theDefinition.IsNull()) {
        return false;
    }
    try {
        const TDF_Label aChild =
            theDefinition.FindChild(theTag, Standard_False);
        if (!aChild.IsNull()) {
            Handle(TDataStd_Real) anAttribute;
            if (aChild.FindAttribute(TDataStd_Real::GetID(), anAttribute)
                && !anAttribute.IsNull()) {
                theValue = anAttribute->Get();
            }
        }
        return std::isfinite(theValue);
    } catch (...) {
        return false;
    }
}

double CanonicalDegrees(const double theDegrees) noexcept
{
    if (!std::isfinite(theDegrees)) {
        return theDegrees;
    }
    double aDegrees = std::remainder(theDegrees, 360.0);
    // std::remainder() includes both signed representations of the endpoint.
    // Keep -180 and map +180 to it so the public interval is exactly
    // [-180, 180), rather than choosing an endpoint based on quotient parity.
    if (aDegrees >= 180.0) {
        aDegrees -= 360.0;
    }
    return std::abs(aDegrees) < 1.0e-12 ? 0.0 : aDegrees;
}

struct PersistedTransformCapture {
    gp_Trsf transform;
    TransformInspectorVector3 position;
    TransformInspectorQuaternion quaternion;
    TransformInspectorVector3 extrinsicXYZDegrees;
    double uniformScale = 1.0;
};

bool TryCapturePersistedTransform(
    const TDF_Label& theDefinition,
    PersistedTransformCapture& theCapture) noexcept
{
    // Read and validate every scalar before constructing gp_Quaternion or
    // gp_Trsf. This prevents malformed OCAF attributes from reaching OCCT
    // constructors that require a nondegenerate quaternion/scale.
    double aValues[8] = {};
    const double aDefaults[8] = {
        0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
        1.0,
    };
    for (Standard_Integer anIndex = 0; anIndex < 8; ++anIndex) {
        if (!TryReadReal(
                theDefinition,
                anIndex + 1,
                aDefaults[anIndex],
                aValues[anIndex])) {
            return false;
        }
    }

    const double aMaxQuaternionComponent = std::max({
        std::abs(aValues[3]),
        std::abs(aValues[4]),
        std::abs(aValues[5]),
        std::abs(aValues[6]),
    });
    if (!std::isfinite(aMaxQuaternionComponent)
        || aMaxQuaternionComponent
            <= std::numeric_limits<double>::min()
        || std::abs(aValues[7]) <= Precision::Confusion()) {
        return false;
    }
    const double aQx = aValues[3] / aMaxQuaternionComponent;
    const double aQy = aValues[4] / aMaxQuaternionComponent;
    const double aQz = aValues[5] / aMaxQuaternionComponent;
    const double aQw = aValues[6] / aMaxQuaternionComponent;
    const double aScaledNorm = std::sqrt(
        aQx * aQx + aQy * aQy + aQz * aQz + aQw * aQw);
    if (!std::isfinite(aScaledNorm)
        || aScaledNorm <= std::numeric_limits<double>::epsilon()) {
        return false;
    }

    double aNormalizedX = aQx / aScaledNorm;
    double aNormalizedY = aQy / aScaledNorm;
    double aNormalizedZ = aQz / aScaledNorm;
    double aNormalizedW = aQw / aScaledNorm;
    // q and -q encode the same rotation. Choose one deterministic public
    // spelling. Values sufficiently close to a half turn first share the
    // exact w==0 spelling, then receive one lexicographic sign decision.
    if (std::abs(aNormalizedW)
        <= kQuaternionHalfTurnZeroTolerance) {
        aNormalizedW = 0.0;
    }
    if (aNormalizedW < 0.0
        || (aNormalizedW == 0.0
            && (aNormalizedX < 0.0
                || (aNormalizedX == 0.0 && aNormalizedY < 0.0)
                || (aNormalizedX == 0.0 && aNormalizedY == 0.0
                    && aNormalizedZ < 0.0)))) {
        aNormalizedX = -aNormalizedX;
        aNormalizedY = -aNormalizedY;
        aNormalizedZ = -aNormalizedZ;
        aNormalizedW = -aNormalizedW;
    }
    const double aCanonicalNorm = std::sqrt(
        aNormalizedX * aNormalizedX
        + aNormalizedY * aNormalizedY
        + aNormalizedZ * aNormalizedZ
        + aNormalizedW * aNormalizedW);
    if (!std::isfinite(aCanonicalNorm)
        || aCanonicalNorm
            <= std::numeric_limits<double>::epsilon()) {
        return false;
    }
    aNormalizedX /= aCanonicalNorm;
    aNormalizedY /= aCanonicalNorm;
    aNormalizedZ /= aCanonicalNorm;
    aNormalizedW /= aCanonicalNorm;
    if (aNormalizedW == 0.0) {
        // Negating the chosen half-turn tuple can create -0.0. Publish one
        // bit-stable zero representation without making another sign choice.
        aNormalizedW = 0.0;
    }

    try {
        OCC_CATCH_SIGNALS
        const gp_Quaternion aRotation(
            aNormalizedX,
            aNormalizedY,
            aNormalizedZ,
            aNormalizedW);
        double anEulerX = 0.0;
        double anEulerY = 0.0;
        double anEulerZ = 0.0;
        aRotation.GetEulerAngles(
            gp_Extrinsic_XYZ,
            anEulerX,
            anEulerY,
            anEulerZ);
        if (!std::isfinite(anEulerX) || !std::isfinite(anEulerY)
            || !std::isfinite(anEulerZ)) {
            return false;
        }

        gp_Trsf aTransform;
        aTransform.SetRotationPart(aRotation);
        aTransform.SetScaleFactor(aValues[7]);
        aTransform.SetTranslationPart(
            gp_XYZ(aValues[0], aValues[1], aValues[2]));
        for (Standard_Integer aRow = 1; aRow <= 3; ++aRow) {
            for (Standard_Integer aColumn = 1; aColumn <= 4;
                 ++aColumn) {
                if (!std::isfinite(
                        aTransform.Value(aRow, aColumn))) {
                    return false;
                }
            }
        }

        theCapture.transform = aTransform;
        theCapture.position = {aValues[0], aValues[1], aValues[2]};
        theCapture.quaternion = {
            aNormalizedX,
            aNormalizedY,
            aNormalizedZ,
            aNormalizedW,
        };
        theCapture.extrinsicXYZDegrees = {
            CanonicalDegrees(anEulerX * kRadiansToDegrees),
            CanonicalDegrees(anEulerY * kRadiansToDegrees),
            CanonicalDegrees(anEulerZ * kRadiansToDegrees),
        };
        theCapture.uniformScale = aValues[7];
        return true;
    } catch (...) {
        return false;
    }
}

bool TransformsMatch(
    const gp_Trsf& theLeft,
    const gp_Trsf& theRight) noexcept
{
    try {
        for (Standard_Integer aRow = 1; aRow <= 3; ++aRow) {
            for (Standard_Integer aColumn = 1; aColumn <= 4;
                 ++aColumn) {
                const double aLeft = theLeft.Value(aRow, aColumn);
                const double aRight = theRight.Value(aRow, aColumn);
                const double aMagnitude = std::max({
                    1.0, std::abs(aLeft), std::abs(aRight)});
                if (!std::isfinite(aLeft) || !std::isfinite(aRight)
                    || std::abs(aLeft - aRight)
                        > Precision::Confusion() * aMagnitude) {
                    return false;
                }
            }
        }
        return true;
    } catch (...) {
        return false;
    }
}

std::string ReadDefinitionName(const TDF_Label& theDefinition) noexcept
{
    if (theDefinition.IsNull()) {
        return {};
    }
    try {
        Handle(TDataStd_Name) aName;
        if (!theDefinition.FindAttribute(TDataStd_Name::GetID(), aName)
            || aName.IsNull() || aName->Get().IsEmpty()) {
            return {};
        }
        const TCollection_ExtendedString& aValue = aName->Get();
        const Standard_Integer aLength = aValue.LengthOfCString();
        if (aLength <= 0) {
            return {};
        }
        std::vector<char> aBuffer(
            static_cast<std::size_t>(aLength) + 1, '\0');
        Standard_PCharacter aData = aBuffer.data();
        const Standard_Integer aWritten = aValue.ToUTF8CString(aData);
        return aWritten > 0
            ? std::string(aBuffer.data(), static_cast<std::size_t>(aWritten))
            : std::string();
    } catch (...) {
        return {};
    }
}

bool EnvironmentIsIdle(
    const Handle(OcctDocument)& theDocument,
    const std::shared_ptr<ObjectInteractor>& theObjectInteractor,
    const std::shared_ptr<ShapeInteractor>& theShapeInteractor) noexcept
{
    if (theDocument.IsNull() || theObjectInteractor == nullptr
        || theShapeInteractor == nullptr) {
        return false;
    }
    try {
        const Handle(TDocStd_Document) aDocument =
            theDocument->Document();
        return !aDocument.IsNull() && !aDocument->HasOpenCommand()
            && !theObjectInteractor->hasUnresolvedDuplicate()
            && !theObjectInteractor->isManipulatorGestureActive()
            && !theObjectInteractor->hasActiveBoolean()
            && !theObjectInteractor->hasUnresolvedBoolean()
            && !theObjectInteractor->hasTrialMirrorObjects()
            && !theObjectInteractor->hasUnresolvedMirrorObjects()
            && !theObjectInteractor->hasActiveLinearArray()
            && !theObjectInteractor->hasUnresolvedLinearArray()
            && !theObjectInteractor->hasActiveRadialArray()
            && !theObjectInteractor->hasUnresolvedRadialArray()
            && !theShapeInteractor->hasActiveExtrusion()
            && !theShapeInteractor->hasActiveBevel();
    } catch (...) {
        return false;
    }
}

enum class BoundsWorkerOutcome : std::uint8_t {
    Success = 0,
    Cancelled,
    Failed,
};

struct TransformInspectorBoundsWorkerRequest {
    std::uint64_t generation = 0;
    TopoDS_Shape copiedShape;
    // Measure's floor box: also bound the copy turned by this turn.
    bool wantsFloor = false;
    TransformInspectorQuaternion floorTurn;
    std::shared_ptr<std::atomic_bool> cancellation;
    bool forceFailure = false;
};

dispatch_queue_t TransformInspectorWorkerQueue()
{
    static dispatch_queue_t aQueue = []() {
        dispatch_queue_attr_t anAttribute =
            dispatch_queue_attr_make_with_qos_class(
                DISPATCH_QUEUE_SERIAL,
                QOS_CLASS_USER_INITIATED,
                0);
        return dispatch_queue_create(
            "com.shapeyard.core3d.transform-inspector-bounds",
            anAttribute);
    }();
    return aQueue;
}

} // namespace

struct TransformInspectorBoundsWorkerResult {
    std::uint64_t generation = 0;
    BoundsWorkerOutcome outcome = BoundsWorkerOutcome::Failed;
    TransformInspectorBoundsValue bounds;
    Standard_Boolean computeWasMainThread = Standard_False;
    // The request's turn, so a failed floor box read can mark it (M4).
    bool wantsFloor = false;
    TransformInspectorQuaternion floorTurn;
};

struct TransformInspectorBoundsWorkerEnqueueResult {
    Standard_Boolean accepted = Standard_False;
    std::optional<std::uint64_t> replacedPendingGeneration;
};

class TransformInspectorBoundsWorker final
    : public std::enable_shared_from_this<
          TransformInspectorBoundsWorker> {
public:
    explicit TransformInspectorBoundsWorker(
        std::weak_ptr<TransformInspectorMeasurementController> theOwner)
    : myOwner(std::move(theOwner)) {}

    ~TransformInspectorBoundsWorker() noexcept
    {
        shutdown();
    }

    TransformInspectorBoundsWorkerEnqueueResult enqueue(
        TransformInspectorBoundsWorkerRequest theRequest) noexcept
    {
        TransformInspectorBoundsWorkerEnqueueResult aResult;
        bool shouldSchedule = false;
        try {
            {
                std::lock_guard<std::mutex> aLock(myMutex);
                if (myStopped || theRequest.cancellation == nullptr
                    || theRequest.copiedShape.IsNull()) {
                    return aResult;
                }
                supersedeCancellation(myActiveCancellation);
                if (myPending.has_value()) {
                    aResult.replacedPendingGeneration =
                        myPending->generation;
                    supersedeCancellation(myPending->cancellation);
                    myPending.reset();
                    ++myPendingReplacementCount;
                }
                myPending = std::move(theRequest);
                ++mySubmittedCount;
                if (!myDrainScheduled) {
                    myDrainScheduled = true;
                    shouldSchedule = true;
                }
            }
            myCondition.notify_all();
            if (shouldSchedule) {
                auto* aContext =
                    new std::shared_ptr<TransformInspectorBoundsWorker>(
                        shared_from_this());
                dispatch_async_f(
                    TransformInspectorWorkerQueue(),
                    aContext,
                    &TransformInspectorBoundsWorker::DrainTrampoline);
            }
            aResult.accepted = Standard_True;
            return aResult;
        } catch (...) {
            (void)cancelAll();
            return aResult;
        }
    }

    std::optional<std::uint64_t> cancelAll() noexcept
    {
        std::optional<std::uint64_t> aCancelledPendingGeneration;
        {
            std::lock_guard<std::mutex> aLock(myMutex);
            supersedeCancellation(myActiveCancellation);
            if (myPending.has_value()) {
                aCancelledPendingGeneration = myPending->generation;
                supersedeCancellation(myPending->cancellation);
                myPending.reset();
            }
        }
        myCondition.notify_all();
        return aCancelledPendingGeneration;
    }

    void shutdown() noexcept
    {
        {
            std::lock_guard<std::mutex> aLock(myMutex);
            if (myStopped) {
                return;
            }
            myStopped = true;
            supersedeCancellation(myActiveCancellation);
            if (myPending.has_value()) {
                supersedeCancellation(myPending->cancellation);
                myPending.reset();
            }
#ifdef DEBUG
            myDebugBlocked = false;
#endif
        }
        myCondition.notify_all();
    }

#ifdef DEBUG
    struct DebugSnapshot {
        std::uint64_t submittedCount = 0;
        std::uint64_t startedCount = 0;
        std::uint64_t completedCount = 0;
        std::uint64_t cancelledOrSupersededCount = 0;
        std::uint64_t pendingReplacementCount = 0;
        Standard_Boolean active = Standard_False;
        Standard_Boolean pending = Standard_False;
        Standard_Boolean lastComputeWasMainThread = Standard_False;
        Standard_Boolean blocked = Standard_False;
    };

    DebugSnapshot debugSnapshot() const noexcept
    {
        std::lock_guard<std::mutex> aLock(myMutex);
        return {
            mySubmittedCount,
            myStartedCount,
            myCompletedCount,
            myCancelledOrSupersededCount,
            myPendingReplacementCount,
            myActiveCancellation != nullptr,
            myPending.has_value(),
            myLastComputeWasMainThread,
            myDebugBlocked,
        };
    }

    void debugSetBlocked(const Standard_Boolean theBlocked) noexcept
    {
        {
            std::lock_guard<std::mutex> aLock(myMutex);
            myDebugBlocked = theBlocked;
        }
        myCondition.notify_all();
    }
#endif

private:
    struct MainCompletion {
        std::weak_ptr<TransformInspectorMeasurementController> owner;
        TransformInspectorBoundsWorkerResult result;
    };

    static void DrainTrampoline(void* theContext)
    {
        std::unique_ptr<
            std::shared_ptr<TransformInspectorBoundsWorker>> aContext(
            static_cast<
                std::shared_ptr<TransformInspectorBoundsWorker>*>(
                theContext));
        (*aContext)->drain();
    }

    static void DeliverTrampoline(void* theContext)
    {
        std::unique_ptr<MainCompletion> aCompletion(
            static_cast<MainCompletion*>(theContext));
        if (const auto anOwner = aCompletion->owner.lock()) {
            anOwner->acceptWorkerResult(
                std::move(aCompletion->result));
        }
    }

    static TransformInspectorBoundsWorkerResult compute(
        const TransformInspectorBoundsWorkerRequest& theRequest) noexcept
    {
        TransformInspectorBoundsWorkerResult aResult;
        aResult.generation = theRequest.generation;
        aResult.computeWasMainThread = pthread_main_np() != 0;
        aResult.wantsFloor = theRequest.wantsFloor;
        aResult.floorTurn = theRequest.floorTurn;
        if (theRequest.cancellation == nullptr
            || theRequest.cancellation->load(std::memory_order_relaxed)) {
            aResult.outcome = BoundsWorkerOutcome::Cancelled;
            return aResult;
        }
        if (theRequest.forceFailure) {
            aResult.outcome = BoundsWorkerOutcome::Failed;
            return aResult;
        }
        try {
            OCC_CATCH_SIGNALS
            Bnd_Box aBounds;
            // AddOptimal has no cancellation seam. Deliberately do not read
            // the logical cancellation token after entering it: an exact stale
            // result is still safe and useful for the bounded local cache.
            BRepBndLib::AddOptimal(
                theRequest.copiedShape,
                aBounds,
                Standard_False,
                Standard_False);
            WidenBoundsToFreeformFaceExtremes(
                theRequest.copiedShape, aBounds);
            if (!TryBoundsValue(aBounds, aResult.bounds)) {
                aResult.outcome = BoundsWorkerOutcome::Failed;
                return aResult;
            }
            aResult.bounds.hasFloor = false;
            gp_Trsf aFloorRotation;
            if (theRequest.wantsFloor
                && TryFloorRotation(theRequest.floorTurn, aFloorRotation)) {
                // A failed floor box keeps the own box: Measure then shows
                // the part's own size, as before.
                try {
                    OCC_CATCH_SIGNALS
                    const TopoDS_Shape aTurned = theRequest.copiedShape.Moved(
                        TopLoc_Location(aFloorRotation));
                    Bnd_Box aFloorBounds;
                    BRepBndLib::AddOptimal(
                        aTurned, aFloorBounds, Standard_False, Standard_False);
                    WidenBoundsToFreeformFaceExtremes(aTurned, aFloorBounds);
                    TransformInspectorBoundsValue aFloorValue;
                    if (TryBoundsValue(aFloorBounds, aFloorValue)) {
                        aResult.bounds.hasFloor = true;
                        aResult.bounds.floorRotation = theRequest.floorTurn;
                        aResult.bounds.floorLocalDimensions =
                            aFloorValue.localDimensions;
                    }
                } catch (...) {
                    aResult.bounds.hasFloor = false;
                }
            }
            aResult.outcome = BoundsWorkerOutcome::Success;
            return aResult;
        } catch (...) {
            aResult.outcome = BoundsWorkerOutcome::Failed;
            return aResult;
        }
    }

    void drain() noexcept
    {
        for (;;) {
            TransformInspectorBoundsWorkerRequest aRequest;
            {
                std::unique_lock<std::mutex> aLock(myMutex);
                if (myStopped || !myPending.has_value()) {
                    myDrainScheduled = false;
                    myActiveCancellation.reset();
                    return;
                }
                aRequest = std::move(*myPending);
                myPending.reset();
                myActiveCancellation = aRequest.cancellation;
                ++myStartedCount;
#ifdef DEBUG
                myCondition.wait(aLock, [&]() {
                    return myStopped || !myDebugBlocked;
                });
#endif
            }

            TransformInspectorBoundsWorkerResult aResult =
                compute(aRequest);
            {
                std::lock_guard<std::mutex> aLock(myMutex);
                myActiveCancellation.reset();
                ++myCompletedCount;
                myLastComputeWasMainThread =
                    aResult.computeWasMainThread;
            }
            try {
                auto* aCompletion = new MainCompletion{
                    myOwner,
                    std::move(aResult),
                };
                dispatch_async_f(
                    dispatch_get_main_queue(),
                    aCompletion,
                    &TransformInspectorBoundsWorker::DeliverTrampoline);
            } catch (...) {
            }
        }
    }

    void supersedeCancellation(
        const std::shared_ptr<std::atomic_bool>& theCancellation) noexcept
    {
        if (theCancellation != nullptr
            && !theCancellation->exchange(
                true, std::memory_order_relaxed)) {
            ++myCancelledOrSupersededCount;
        }
    }

    std::weak_ptr<TransformInspectorMeasurementController> myOwner;
    mutable std::mutex myMutex;
    std::condition_variable myCondition;
    std::optional<TransformInspectorBoundsWorkerRequest> myPending;
    std::shared_ptr<std::atomic_bool> myActiveCancellation;
    bool myDrainScheduled = false;
    bool myStopped = false;
    std::uint64_t mySubmittedCount = 0;
    std::uint64_t myStartedCount = 0;
    std::uint64_t myCompletedCount = 0;
    std::uint64_t myCancelledOrSupersededCount = 0;
    std::uint64_t myPendingReplacementCount = 0;
    Standard_Boolean myLastComputeWasMainThread = Standard_False;
#ifdef DEBUG
    bool myDebugBlocked = false;
#endif
};

struct TransformInspectorMeasurementController::Impl {
    struct PositionEditContext {
        std::uint64_t generation = 0;
        Handle(TDocStd_Document) document;
        std::string documentIdentifier;
        std::uint64_t documentEditGeneration = 0;
        TopoDS_Shape storedShape;
        std::uint64_t geometryEditGeneration = 0;
        std::string entityIdentifier;
        std::string definitionIdentifier;
        PersistedTransformCapture persistedTransform;
        TransformInspectorVector3 displayedXYZDegrees;
        TransformInspectorGeometryRepresentation representation =
            TransformInspectorGeometryRepresentation::Invalid;
        std::uint64_t modelCapabilities = 0;
        double metersPerUnit = 0.0;
    };

    struct CacheEntry {
        TransformInspectorBoundsKey key;
        TransformInspectorBoundsValue value;
    };

    struct NegativeCacheEntry {
        TransformInspectorBoundsKey key;
        TransformInspectorNegativeBoundsReason reason =
            TransformInspectorNegativeBoundsReason::ExactBoundsFailed;
    };

    // Presentation preferences only: no OCAF attributes, command deltas or
    // retained shapes. A fixed bound prevents long sessions growing this cache.
    // Geometry and the canonical API remain authoritative. Matching the current
    // quaternion also makes Undo/Redo recover the appropriate earlier spelling.
    struct RotationPreference {
        std::string entity;
        std::string definition;
        TransformInspectorVector3 angles;
    };
    std::list<RotationPreference> rotationPreferences;
    static constexpr std::size_t kMaximumRotationPreferences = 64;

    static bool anglesMatchRotation(
        const TransformInspectorVector3& angles,
        const TransformInspectorQuaternion& quaternion) noexcept {
        try {
            gp_Quaternion expected;
            constexpr double radians = M_PI / 180.0;
            expected.SetEulerAngles(gp_Extrinsic_XYZ,
                std::remainder(angles.x, 360.0) * radians,
                std::remainder(angles.y, 360.0) * radians,
                std::remainder(angles.z, 360.0) * radians);
            expected.Normalize();
            const double a[4] = {expected.X(), expected.Y(), expected.Z(), expected.W()};
            const double b[4] = {quaternion.x, quaternion.y, quaternion.z, quaternion.w};
            double same = 0, opposite = 0;
            for (int i = 0; i < 4; ++i) {
                same += (a[i] - b[i]) * (a[i] - b[i]);
                opposite += (a[i] + b[i]) * (a[i] + b[i]);
            }
            return std::min(same, opposite) <= 1e-24;
        } catch (...) { return false; }
    }

    TransformInspectorVector3 displayedAngles(
        const std::string& entity, const std::string& definition,
        const PersistedTransformCapture& transform) const noexcept {
        for (const auto& preference : rotationPreferences) {
            if (preference.entity == entity && preference.definition == definition
                && anglesMatchRotation(preference.angles, transform.quaternion)) {
                return preference.angles;
            }
        }
        return transform.extrinsicXYZDegrees;
    }

    void rememberAngles(const std::string& entity, const std::string& definition,
        const TransformInspectorVector3& angles,
        const TransformInspectorQuaternion& quaternion) noexcept {
        if (!anglesMatchRotation(angles, quaternion)) return;
        try {
            // Allocate before changing anything; cache allocation failure must
            // never turn an already committed model edit into a reported failure.
            rotationPreferences.push_front({entity, definition, angles});
            auto it = std::next(rotationPreferences.begin());
            while (it != rotationPreferences.end()) {
                if (it->entity == entity && it->definition == definition
                    && anglesMatchRotation(it->angles, quaternion)) {
                    it = rotationPreferences.erase(it);
                } else { ++it; }
            }
            while (rotationPreferences.size() > kMaximumRotationPreferences)
                rotationPreferences.pop_back();
        } catch (...) {}
    }

    std::list<CacheEntry> cache;
    std::list<NegativeCacheEntry> negativeCache;
    //! Main-thread-only retained identity keys for the worker's active and
    //! replaceable pending generations. Live OCAF/TShape handles never cross
    //! onto the worker queue.
    std::list<std::pair<std::uint64_t, TransformInspectorBoundsKey>>
        outstandingKeys;
    Handle(TDocStd_Document) cacheDocument;
    std::optional<TransformInspectorBoundsKey> requestedKey;
    TransformInspectorMeasurement pendingMeasurement;
    std::optional<PositionEditContext> positionEditContext;
    std::shared_ptr<TransformInspectorBoundsWorker> worker;
    Standard_Real lastMeshSweepMilliseconds = 0.0;
    Standard_Real lastBRepCopyMilliseconds = 0.0;
    std::uint64_t meshSweepRunCount = 0;
    std::uint64_t watchdogFireCount = 0;
#ifdef DEBUG
    Standard_Boolean debugWorkerBlocked = Standard_False;
    Standard_Boolean debugForcedBoundsFailure = Standard_False;
    Standard_Size debugMaximumBRepTopologyNodes =
        TransformInspectorMeasurementController::
            kMaximumBRepTopologyNodes;
    Standard_Size debugMaximumTriangleMeshSweepNodes =
        TransformInspectorMeasurementController::
            kMaximumTriangleMeshSweepNodes;
    Standard_Real debugMeshSweepWatchdogDeadlineMilliseconds =
        std::numeric_limits<Standard_Real>::infinity();
    Standard_Size debugMeshSweepWatchdogPollNodes =
        TransformInspectorMeasurementController::
            kMeshSweepWatchdogPollNodes;
    Standard_Integer debugPositionCommitMode = 0;
    std::uint64_t acceptedCount = 0;
    std::uint64_t staleCount = 0;
#endif

    void clearCacheForDocument(
        const Handle(TDocStd_Document)& theDocument) noexcept
    {
        if (cacheDocument != theDocument) {
            cache.clear();
            negativeCache.clear();
            rotationPreferences.clear();
            cacheDocument = theDocument;
        }
    }

    bool lookup(
        const TransformInspectorBoundsKey& theKey,
        TransformInspectorBoundsValue& theValue) noexcept
    {
        try {
            for (auto anEntry = cache.begin(); anEntry != cache.end();
                 ++anEntry) {
                if (!BoundsKeysMatch(anEntry->key, theKey)) {
                    continue;
                }
                theValue = anEntry->value;
                if (anEntry != cache.begin()) {
                    cache.splice(cache.begin(), cache, anEntry);
                }
                return true;
            }
        } catch (...) {
        }
        return false;
    }

    void insert(
        TransformInspectorBoundsKey theKey,
        TransformInspectorBoundsValue theValue) noexcept
    {
        try {
            eraseNegative(theKey);
            for (auto anEntry = cache.begin(); anEntry != cache.end();
                 ++anEntry) {
                if (BoundsKeysMatch(anEntry->key, theKey)) {
                    anEntry->value = std::move(theValue);
                    if (anEntry != cache.begin()) {
                        cache.splice(cache.begin(), cache, anEntry);
                    }
                    return;
                }
            }
            cache.push_front({std::move(theKey), std::move(theValue)});
            while (cache.size()
                   > TransformInspectorMeasurementController::
                       kMaximumBoundsCacheEntries) {
                cache.pop_back();
            }
        } catch (...) {
        }
    }

    bool lookupNegative(
        const TransformInspectorBoundsKey& theKey,
        TransformInspectorNegativeBoundsReason& theReason) noexcept
    {
        try {
            for (auto anEntry = negativeCache.begin();
                 anEntry != negativeCache.end(); ++anEntry) {
                if (!BoundsKeysMatch(anEntry->key, theKey)) {
                    continue;
                }
                theReason = anEntry->reason;
                if (anEntry != negativeCache.begin()) {
                    negativeCache.splice(
                        negativeCache.begin(), negativeCache, anEntry);
                }
                return true;
            }
        } catch (...) {
        }
        return false;
    }

    void insertNegative(
        TransformInspectorBoundsKey theKey,
        const TransformInspectorNegativeBoundsReason theReason) noexcept
    {
        try {
            for (auto anEntry = cache.begin();
                 anEntry != cache.end(); ++anEntry) {
                if (BoundsKeysMatch(anEntry->key, theKey)) {
                    cache.erase(anEntry);
                    break;
                }
            }
            for (auto anEntry = negativeCache.begin();
                 anEntry != negativeCache.end(); ++anEntry) {
                if (!BoundsKeysMatch(anEntry->key, theKey)) {
                    continue;
                }
                anEntry->reason = theReason;
                if (anEntry != negativeCache.begin()) {
                    negativeCache.splice(
                        negativeCache.begin(), negativeCache, anEntry);
                }
                return;
            }
            negativeCache.push_front({std::move(theKey), theReason});
            while (negativeCache.size()
                   > TransformInspectorMeasurementController::
                       kMaximumNegativeBoundsCacheEntries) {
                negativeCache.pop_back();
            }
        } catch (...) {
        }
    }

    void eraseNegative(
        const TransformInspectorBoundsKey& theKey) noexcept
    {
        try {
            for (auto anEntry = negativeCache.begin();
                 anEntry != negativeCache.end(); ++anEntry) {
                if (BoundsKeysMatch(anEntry->key, theKey)) {
                    negativeCache.erase(anEntry);
                    return;
                }
            }
        } catch (...) {
        }
    }

    bool rememberOutstandingKey(
        const std::uint64_t theGeneration,
        TransformInspectorBoundsKey theKey) noexcept
    {
        try {
            forgetOutstandingKey(theGeneration);
            outstandingKeys.push_back(
                {theGeneration, std::move(theKey)});
            return true;
        } catch (...) {
            return false;
        }
    }

    void forgetOutstandingKey(
        const std::uint64_t theGeneration) noexcept
    {
        for (auto anItem = outstandingKeys.begin();
             anItem != outstandingKeys.end(); ++anItem) {
            if (anItem->first == theGeneration) {
                outstandingKeys.erase(anItem);
                return;
            }
        }
    }

    std::optional<TransformInspectorBoundsKey> takeOutstandingKey(
        const std::uint64_t theGeneration) noexcept
    {
        try {
            for (auto anItem = outstandingKeys.begin();
                 anItem != outstandingKeys.end(); ++anItem) {
                if (anItem->first != theGeneration) {
                    continue;
                }
                TransformInspectorBoundsKey aKey =
                    std::move(anItem->second);
                outstandingKeys.erase(anItem);
                return aKey;
            }
        } catch (...) {
        }
        return std::nullopt;
    }
};

TransformInspectorMeasurementController::
TransformInspectorMeasurementController(
    Handle(AIS_InteractiveContext) theContext,
    Handle(OcctDocument) theDocument)
: myContext(std::move(theContext)),
  myDoc(std::move(theDocument)),
  myImpl(std::make_unique<Impl>())
{
}

TransformInspectorMeasurementController::
~TransformInspectorMeasurementController() noexcept
{
    shutdown();
}

void TransformInspectorMeasurementController::
cancelPendingMeasurement() noexcept
{
    if (myGeneration != std::numeric_limits<std::uint64_t>::max()) {
        ++myGeneration;
    }
    myCompletion = {};
    if (myImpl != nullptr) {
        myImpl->requestedKey.reset();
        if (myImpl->worker != nullptr) {
            const std::optional<std::uint64_t>
                aCancelledPendingGeneration =
                    myImpl->worker->cancelAll();
            if (aCancelledPendingGeneration.has_value()) {
                myImpl->forgetOutstandingKey(
                    *aCancelledPendingGeneration);
            }
        }
    }
}

bool TransformInspectorMeasurementController::restoreDisplayedAngles(
    const std::string& entity, const std::string& definition,
    const TransformInspectorVector3& angles,
    const TransformInspectorQuaternion& quaternion) noexcept
{
    constexpr double kMaximumDegrees = 1'000'000.0;
    if (myStopped || myImpl == nullptr || myDoc.IsNull()
        || entity.empty() || definition.empty()
        || !std::isfinite(angles.x) || !std::isfinite(angles.y)
        || !std::isfinite(angles.z)
        || std::abs(angles.x) > kMaximumDegrees
        || std::abs(angles.y) > kMaximumDegrees
        || std::abs(angles.z) > kMaximumDegrees) {
        return false;
    }
    try {
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        if (aDocument.IsNull()) {
            return false;
        }
        // Bind the cache to the open document first, so the next capture of
        // this document keeps the restored spelling instead of clearing it.
        myImpl->clearCacheForDocument(aDocument);
        if (!Impl::anglesMatchRotation(angles, quaternion)) {
            return false;
        }
        myImpl->rememberAngles(entity, definition, angles, quaternion);
        return true;
    } catch (...) {
        return false;
    }
}

void TransformInspectorMeasurementController::shutdown() noexcept
{
    if (myStopped) {
        return;
    }
    myStopped = Standard_True;
    cancelPendingMeasurement();
    if (myImpl != nullptr) {
        if (myImpl->worker != nullptr) {
            myImpl->worker->shutdown();
            myImpl->worker.reset();
        }
        myImpl->cache.clear();
        myImpl->negativeCache.clear();
        myImpl->rotationPreferences.clear();
        myImpl->outstandingKeys.clear();
        myImpl->positionEditContext.reset();
        myImpl->cacheDocument.Nullify();
    }
    myObjectInteractor.reset();
    myShapeInteractor.reset();
    myContext.Nullify();
    myDoc.Nullify();
}

TransformInspectorMeasurementPerformanceState
TransformInspectorMeasurementController::performanceState() const noexcept
{
    TransformInspectorMeasurementPerformanceState aState;
    if (myImpl == nullptr) {
        return aState;
    }
    aState.lastMeshSweepMilliseconds =
        myImpl->lastMeshSweepMilliseconds;
    aState.lastBRepCopyMilliseconds =
        myImpl->lastBRepCopyMilliseconds;
    aState.meshSweepRunCount = myImpl->meshSweepRunCount;
    aState.watchdogFireCount = myImpl->watchdogFireCount;
    aState.cacheEntryCount = myImpl->cache.size();
    aState.negativeCacheEntryCount = myImpl->negativeCache.size();
    return aState;
}

TransformInspectorMeasurement
TransformInspectorMeasurementController::capture(
    const std::shared_ptr<ObjectInteractor>& theObjectInteractor,
    const std::shared_ptr<ShapeInteractor>& theShapeInteractor,
    TransformInspectorMeasurementCompletion theCompletion) noexcept
{
    const ScopedTransformInspectorSignpost aCaptureSignpost(
        TransformInspectorSignpost::Capture);
    TransformInspectorMeasurement aMeasurement;
    if (myStopped || pthread_main_np() == 0 || myImpl == nullptr
        || myContext.IsNull() || myDoc.IsNull()) {
        aMeasurement.state =
            TransformInspectorMeasurementState::Invalid;
        return aMeasurement;
    }

    // Every capture is a new logical request. It suppresses any older
    // one-shot completion and retires replaceable pending work even when this
    // request ends synchronously. AddOptimal already running inside OCCT may
    // still finish and seed the same-document cache with its exact result.
    myCompletion = {};
    myImpl->requestedKey.reset();
    // Each capture replaces the mutation lease. Explicit bounds cancellation
    // deliberately does not clear it, so text editing can freeze a Measuring
    // snapshot while suppressing only the asynchronous completion.
    myImpl->positionEditContext.reset();
    if (myImpl->worker != nullptr) {
        const std::optional<std::uint64_t>
            aCancelledPendingGeneration =
                myImpl->worker->cancelAll();
        if (aCancelledPendingGeneration.has_value()) {
            myImpl->forgetOutstandingKey(
                *aCancelledPendingGeneration);
        }
    }
    if (myGeneration == std::numeric_limits<std::uint64_t>::max()) {
        aMeasurement.state =
            TransformInspectorMeasurementState::Invalid;
        return aMeasurement;
    }
    ++myGeneration;
    aMeasurement.generation = myGeneration;
    myObjectInteractor = theObjectInteractor;
    myShapeInteractor = theShapeInteractor;

    try {
        OCC_CATCH_SIGNALS
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        if (aDocument.IsNull()) {
            return aMeasurement;
        }
        myImpl->clearCacheForDocument(aDocument);

        Handle(AIS_InteractiveObject) aSelected;
        Handle(SelectMgr_EntityOwner) aSelectedOwner;
        myContext->InitSelected();
        for (; myContext->MoreSelected(); myContext->NextSelected()) {
            if (aMeasurement.selectionCount
                == std::numeric_limits<std::size_t>::max()) {
                aMeasurement.state =
                    TransformInspectorMeasurementState::Invalid;
                return aMeasurement;
            }
            ++aMeasurement.selectionCount;
            if (aMeasurement.selectionCount == 1) {
                aSelected = myContext->SelectedInteractive();
                aSelectedOwner = myContext->SelectedOwner();
            }
        }
        if (theObjectInteractor == nullptr
            || theShapeInteractor == nullptr) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }
        if (!EnvironmentIsIdle(
                myDoc, theObjectInteractor, theShapeInteractor)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Busy;
            return aMeasurement;
        }
        if (aMeasurement.selectionCount == 0) {
            aMeasurement.state =
                TransformInspectorMeasurementState::NoSelection;
            return aMeasurement;
        }
        if (aMeasurement.selectionCount != 1) {
            aMeasurement.state =
                TransformInspectorMeasurementState::MultipleSelection;
            return aMeasurement;
        }
        if (theShapeInteractor->getSelectionMode()
                != ShapeSelectionMode::WholeShape
            || aSelected.IsNull() || aSelectedOwner.IsNull()
            || !aSelectedOwner->HasSelectable()
            || aSelectedOwner->Selectable() != aSelected
            || !myDoc->IsPresentationEditable(aSelected)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Unsupported;
            return aMeasurement;
        }

        const Handle(AIS_Shape) aPresentation =
            Handle(AIS_Shape)::DownCast(aSelected);
        const Handle(StdSelect_BRepOwner) aBRepOwner =
            Handle(StdSelect_BRepOwner)::DownCast(aSelectedOwner);
        const TDF_Label aDefinition = myDoc->ShapeLabel(aSelected);
        if (aPresentation.IsNull() || aBRepOwner.IsNull()
            || !aBRepOwner->HasShape()
            || aDefinition.IsNull()
            || !myDoc->IsEditableFreeSimpleDefinitionLabel(
                aDefinition)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Unsupported;
            return aMeasurement;
        }

        const TopoDS_Shape aStoredShape =
            XCAFDoc_ShapeTool::GetShape(aDefinition);
        if (aStoredShape.IsNull()
            || aPresentation->Shape().IsNull()
            || !aPresentation->Shape().IsEqual(aStoredShape)
            || !aBRepOwner->Shape().IsEqual(aStoredShape)) {
            // A presentation/owner that does not retain the authoritative
            // stored definition is stale, even when FindShape still resolves.
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }

        if (!TryInspectorOwnedRepresentation(myDoc,aDefinition,
                aMeasurement.representation,
                aMeasurement.modelCapabilities)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }

        aMeasurement.entityIdentifier =
            myDoc->EntityIdentifierForLabel(aDefinition);
        aMeasurement.definitionIdentifier =
            myDoc->DefinitionIdentifierForLabel(aDefinition);
        if (aMeasurement.entityIdentifier.empty()
            || aMeasurement.definitionIdentifier.empty()) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }
        aMeasurement.name = ReadDefinitionName(aDefinition);

        PersistedTransformCapture aPersistedTransform;
        if (!TryCapturePersistedTransform(
                aDefinition, aPersistedTransform)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }
        aMeasurement.position = aPersistedTransform.position;
        aMeasurement.quaternion = aPersistedTransform.quaternion;
        aMeasurement.extrinsicXYZDegrees =
            aPersistedTransform.extrinsicXYZDegrees;
        aMeasurement.displayedXYZDegrees = myImpl->displayedAngles(
            aMeasurement.entityIdentifier, aMeasurement.definitionIdentifier,
            aPersistedTransform);
        aMeasurement.uniformScale =
            aPersistedTransform.uniformScale;
        aMeasurement.presentationMatchesDocument = TransformsMatch(
            aPersistedTransform.transform,
            aPresentation->LocalTransformation());

        double aMetersPerUnit = kLegacyMetersPerUnit;
        if (!TryReadMetersPerUnit(aDocument, aMetersPerUnit)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        }
        aMeasurement.metersPerUnit = aMetersPerUnit;

        // A Position edit is an explicit compare-and-swap lease over this
        // exact authoritative capture. Bounds work is intentionally outside
        // the lease: translation never changes definition-local bounds.
        const Handle(TDF_Data) aDocumentData = aDocument->GetData();
        Handle(TNaming_NamedShape) aNamedShape;
        std::uint64_t aPositionEditGeneration = 0;
        std::uint64_t aDocumentEditGeneration = 0;
        std::uint64_t aGeometryEditGeneration = 0;
        const std::string aDocumentIdentifier =
            myDoc->DocumentIdentifier();
        if (aMeasurement.presentationMatchesDocument
            && PositionIsFiniteAndBounded(
                aPersistedTransform.position)
            && !aDocumentData.IsNull()
            && !aDocumentIdentifier.empty()
            && aDefinition.FindAttribute(
                TNaming_NamedShape::GetID(), aNamedShape)
            && !aNamedShape.IsNull()
            && TryNextPositionEditGeneration(
                aPositionEditGeneration)
            && TryPublicEditGeneration(
                aDocumentData->Time(), aDocumentEditGeneration)
            && TryPublicEditGeneration(
                aNamedShape->Transaction(), aGeometryEditGeneration)) {
            Impl::PositionEditContext anEditContext;
            anEditContext.generation = aPositionEditGeneration;
            anEditContext.document = aDocument;
            anEditContext.documentIdentifier = aDocumentIdentifier;
            anEditContext.documentEditGeneration =
                aDocumentEditGeneration;
            anEditContext.storedShape = aStoredShape;
            anEditContext.geometryEditGeneration =
                aGeometryEditGeneration;
            anEditContext.entityIdentifier =
                aMeasurement.entityIdentifier;
            anEditContext.definitionIdentifier =
                aMeasurement.definitionIdentifier;
            anEditContext.persistedTransform = aPersistedTransform;
            anEditContext.displayedXYZDegrees = aMeasurement.displayedXYZDegrees;
            anEditContext.representation = aMeasurement.representation;
            anEditContext.modelCapabilities =
                aMeasurement.modelCapabilities;
            anEditContext.metersPerUnit = aMetersPerUnit;
            myImpl->positionEditContext = std::move(anEditContext);

            aMeasurement.canEditPosition = true;
            aMeasurement.positionEditGeneration =
                aPositionEditGeneration;
            aMeasurement.documentEditGeneration =
                aDocumentEditGeneration;
            aMeasurement.geometryEditGeneration =
                aGeometryEditGeneration;
        }

        const TransformInspectorBoundsKey aKey{
            aDocument,
            aStoredShape,
        };
        TransformInspectorBoundsValue aBounds;
#ifdef DEBUG
        const bool forceBoundsFailure =
            myImpl->debugForcedBoundsFailure;
#else
        constexpr bool forceBoundsFailure = false;
#endif
        const bool aWantsFloor = NeedsFloorBox(aMeasurement.quaternion);
        // A part's own box that is already known is never thrown away when
        // only the floor box for a new turn is missing (Fable review 6, M1).
        std::optional<TransformInspectorBoundsValue> aKnownOwnBounds;
        if (!forceBoundsFailure && myImpl->lookup(aKey, aBounds)) {
            if (!aWantsFloor
                || FloorBoxSettled(aBounds, aMeasurement.quaternion)) {
                if (!TryApplyBounds(aBounds, aMeasurement)) {
                    aMeasurement.state =
                        TransformInspectorMeasurementState::Invalid;
                    return aMeasurement;
                }
                aMeasurement.state =
                    TransformInspectorMeasurementState::Ready;
                return aMeasurement;
            }
            aKnownOwnBounds = aBounds;
        }
        // Shows the known own box (no floor box) instead of nothing. When
        // `theMarkTurn`, this turn's floor box is not read again until the
        // part's shape changes.
        const auto keepKnownOwnBounds = [&](const bool theMarkTurn) {
            TransformInspectorBoundsValue aKept = *aKnownOwnBounds;
            if (theMarkTurn) {
                aKept.floorUnavailable = true;
                aKept.floorUnavailableRotation = aMeasurement.quaternion;
                myImpl->insert(aKey, aKept);
            }
            aMeasurement.state = TryApplyBounds(aKept, aMeasurement)
                ? TransformInspectorMeasurementState::Ready
                : TransformInspectorMeasurementState::Invalid;
            return aMeasurement;
        };
        TransformInspectorNegativeBoundsReason aNegativeReason =
            TransformInspectorNegativeBoundsReason::ExactBoundsFailed;
        if (!forceBoundsFailure
            && myImpl->lookupNegative(aKey, aNegativeReason)) {
            aMeasurement.state =
                aNegativeReason
                    == TransformInspectorNegativeBoundsReason::SweepAborted
                ? TransformInspectorMeasurementState::BoundsUnavailable
                : TransformInspectorMeasurementState::MeasurementFailed;
            return aMeasurement;
        }

        if (aMeasurement.representation
            == TransformInspectorGeometryRepresentation::TriangleMesh) {
            #ifdef DEBUG
            const Standard_Size aMaximumMeshSweepNodes =
                myImpl->debugMaximumTriangleMeshSweepNodes;
            const Standard_Real aMeshWatchdogDeadlineMilliseconds =
                myImpl->debugMeshSweepWatchdogDeadlineMilliseconds;
            const Standard_Size aMeshWatchdogPollNodes =
                myImpl->debugMeshSweepWatchdogPollNodes;
            #else
            constexpr Standard_Size aMaximumMeshSweepNodes =
                kMaximumTriangleMeshSweepNodes;
            #if TARGET_OS_SIMULATOR
            constexpr Standard_Real aMeshWatchdogDeadlineMilliseconds =
                std::numeric_limits<Standard_Real>::infinity();
            #else
            constexpr Standard_Real aMeshWatchdogDeadlineMilliseconds =
                kMeshSweepWatchdogDeadlineMilliseconds;
            #endif
            constexpr Standard_Size aMeshWatchdogPollNodes =
                kMeshSweepWatchdogPollNodes;
            #endif
            Standard_Size anAdmittedMeshNodeCount = 0;
            const TopologyAdmission aMeshAdmission =
                AdmitTriangleMeshBoundsSweep(
                    aStoredShape,
                    kMaximumTriangleMeshFaces,
                    aMaximumMeshSweepNodes,
                    anAdmittedMeshNodeCount);
            if (aMeshAdmission != TopologyAdmission::WithinLimit) {
                if (aKnownOwnBounds.has_value()) {
                    return keepKnownOwnBounds(false);
                }
                aMeasurement.state =
                    aMeshAdmission == TopologyAdmission::AboveLimit
                    ? TransformInspectorMeasurementState::BoundsUnavailable
                    : TransformInspectorMeasurementState::MeasurementFailed;
                return aMeasurement;
            }
            const Clock::time_point aStart = Clock::now();
            ++myImpl->meshSweepRunCount;
            TriangleMeshSweepOutcome aSweepOutcome =
                TriangleMeshSweepOutcome::Failed;
            if (!forceBoundsFailure) {
                const ScopedTransformInspectorSignpost aSweepSignpost(
                    TransformInspectorSignpost::MeshSweep);
                aSweepOutcome = TrySweepTriangleMeshBounds(
                    aStoredShape,
                    anAdmittedMeshNodeCount,
                    aMeshWatchdogDeadlineMilliseconds,
                    aMeshWatchdogPollNodes,
                    aBounds,
                    aWantsFloor ? &aMeasurement.quaternion : nullptr);
            }
            myImpl->lastMeshSweepMilliseconds =
                MillisecondsSince(aStart);
            if (aSweepOutcome != TriangleMeshSweepOutcome::Success) {
                if (aSweepOutcome
                    == TriangleMeshSweepOutcome::WatchdogAborted) {
                    ++myImpl->watchdogFireCount;
                }
                if (aKnownOwnBounds.has_value()) {
                    return keepKnownOwnBounds(true);
                }
                if (aSweepOutcome
                    == TriangleMeshSweepOutcome::WatchdogAborted) {
                    myImpl->insertNegative(
                        aKey,
                        TransformInspectorNegativeBoundsReason::SweepAborted);
                    aMeasurement.state =
                        TransformInspectorMeasurementState::BoundsUnavailable;
                } else {
                    myImpl->insertNegative(
                        aKey,
                        TransformInspectorNegativeBoundsReason::
                            ExactBoundsFailed);
                    aMeasurement.state =
                        TransformInspectorMeasurementState::MeasurementFailed;
                }
                return aMeasurement;
            }
            // A good read ends any earlier cut's mark (Fable review 8, M3):
            // the value came from the cache and may still carry the mark of
            // another turn, which would then hide that turn's floor size.
            aBounds.floorUnavailable = aWantsFloor && !aBounds.hasFloor;
            aBounds.floorUnavailableRotation = aBounds.floorUnavailable
                ? aMeasurement.quaternion
                : TransformInspectorQuaternion{};
            myImpl->insert(aKey, aBounds);
            if (!TryApplyBounds(aBounds, aMeasurement)) {
                aMeasurement.state =
                    TransformInspectorMeasurementState::Invalid;
                return aMeasurement;
            }
            aMeasurement.state =
                TransformInspectorMeasurementState::Ready;
            return aMeasurement;
        }

#ifdef DEBUG
        const Standard_Size aMaximumTopologyNodes =
            myImpl->debugMaximumBRepTopologyNodes;
#else
        constexpr Standard_Size aMaximumTopologyNodes =
            kMaximumBRepTopologyNodes;
#endif
        Standard_Size aTopologyNodeCount = 0;
        const TopologyAdmission aTopologyAdmission =
            CountBoundedTopology(
                aStoredShape,
                aMaximumTopologyNodes,
                aTopologyNodeCount);
        if (aTopologyAdmission != TopologyAdmission::WithinLimit) {
            if (aKnownOwnBounds.has_value()) {
                return keepKnownOwnBounds(false);
            }
            aMeasurement.state =
                aTopologyAdmission == TopologyAdmission::AboveLimit
                ? TransformInspectorMeasurementState::BoundsUnavailable
                : TransformInspectorMeasurementState::MeasurementFailed;
            return aMeasurement;
        }

        const Clock::time_point aCopyStart = Clock::now();
        TopoDS_Shape aCopiedShape;
        try {
            OCC_CATCH_SIGNALS
            const ScopedTransformInspectorSignpost aCopySignpost(
                TransformInspectorSignpost::BRepCopy);
            BRepBuilderAPI_Copy aCopy(
                aStoredShape,
                Standard_True,
                Standard_False);
            aCopiedShape = aCopy.Shape();
        } catch (...) {
            aCopiedShape.Nullify();
        }
        myImpl->lastBRepCopyMilliseconds =
            MillisecondsSince(aCopyStart);
        if (aCopiedShape.IsNull()) {
            if (aKnownOwnBounds.has_value()) {
                return keepKnownOwnBounds(true);
            }
            myImpl->insertNegative(
                aKey,
                TransformInspectorNegativeBoundsReason::CopyFailed);
            aMeasurement.state =
                TransformInspectorMeasurementState::MeasurementFailed;
            return aMeasurement;
        }

        if (myImpl->worker == nullptr) {
            myImpl->worker =
                std::make_shared<TransformInspectorBoundsWorker>(
                    weak_from_this());
#ifdef DEBUG
            myImpl->worker->debugSetBlocked(
                myImpl->debugWorkerBlocked);
#endif
        }
        TransformInspectorBoundsWorkerRequest aRequest;
        aRequest.generation = aMeasurement.generation;
        aRequest.copiedShape = std::move(aCopiedShape);
        aRequest.wantsFloor = aWantsFloor;
        aRequest.floorTurn = aMeasurement.quaternion;
        aRequest.cancellation =
            std::make_shared<std::atomic_bool>(false);
        aRequest.forceFailure = forceBoundsFailure;
        myImpl->requestedKey = aKey;
        myImpl->pendingMeasurement = aMeasurement;
        myCompletion = std::move(theCompletion);
        if (!myImpl->rememberOutstandingKey(
                aMeasurement.generation, aKey)) {
            myImpl->requestedKey.reset();
            myCompletion = {};
            aMeasurement.state =
                TransformInspectorMeasurementState::MeasurementFailed;
            return aMeasurement;
        }
        const TransformInspectorBoundsWorkerEnqueueResult anEnqueue =
            myImpl->worker->enqueue(std::move(aRequest));
        if (!anEnqueue.accepted) {
            myImpl->forgetOutstandingKey(aMeasurement.generation);
            myImpl->requestedKey.reset();
            myCompletion = {};
            aMeasurement.state =
                TransformInspectorMeasurementState::MeasurementFailed;
            return aMeasurement;
        }
        if (anEnqueue.replacedPendingGeneration.has_value()) {
            myImpl->forgetOutstandingKey(
                *anEnqueue.replacedPendingGeneration);
        }
        aMeasurement.state =
            TransformInspectorMeasurementState::Measuring;
        myImpl->pendingMeasurement.state = aMeasurement.state;
        // Only the floor box for a new turn is read: the own box is known,
        // so By numbers keeps showing it instead of "Measuring" (M2).
        if (aKnownOwnBounds.has_value()
            && TryApplyBounds(*aKnownOwnBounds, aMeasurement)) {
            aMeasurement.hasFloorDimensions = false;
            aMeasurement.floorDimensions = {};
            aMeasurement.hasKnownDimensionsWhileMeasuring = true;
        }
        return aMeasurement;
    } catch (...) {
        myCompletion = {};
        myImpl->requestedKey.reset();
        aMeasurement.state =
            TransformInspectorMeasurementState::Invalid;
        return aMeasurement;
    }
}

TransformInspectorPositionCommitOutcome
TransformInspectorMeasurementController::commitPosition(
    const std::shared_ptr<ObjectInteractor>& theObjectInteractor,
    const std::shared_ptr<ShapeInteractor>& theShapeInteractor,
    const TransformInspectorPositionCommitRequest& theRequest,
    const std::shared_ptr<OrdinaryEditController>& theEdits,
    std::shared_ptr<NativeModelingCommitPermit> placementPermit) noexcept
{
    // One typed size resizes only its own axis; every other kind ignores the size targets.
    const double keep = std::numeric_limits<double>::quiet_NaN();
    TransformInspectorVector3 aSizeTargets{keep, keep, keep};
    if (theRequest.kind == TransformInspectorEditKind::Dimension) {
        switch (theRequest.axis) {
            case TransformInspectorPositionAxis::X: aSizeTargets.x = theRequest.value; break;
            case TransformInspectorPositionAxis::Y: aSizeTargets.y = theRequest.value; break;
            case TransformInspectorPositionAxis::Z: aSizeTargets.z = theRequest.value; break;
            default: break; // commitEdit answers InvalidValue for an unknown axis
        }
    }
    return commitEdit(theObjectInteractor, theShapeInteractor, theRequest, aSizeTargets,
        theEdits, std::move(placementPermit));
}

TransformInspectorPositionCommitOutcome
TransformInspectorMeasurementController::commitEdit(
    const std::shared_ptr<ObjectInteractor>& theObjectInteractor,
    const std::shared_ptr<ShapeInteractor>& theShapeInteractor,
    const TransformInspectorPositionCommitRequest& theRequest,
    const TransformInspectorVector3& theSizeTargets,
    const std::shared_ptr<OrdinaryEditController>& theEdits,
    std::shared_ptr<NativeModelingCommitPermit> placementPermit,
    const TransformInspectorGroupCommitRequest* theGroup) noexcept
{
    // By numbers step 2a: a typed turn and/or Position (the part's middle), no size, as one Place.
    const auto isTyped = [](const double theValue) { return !std::isnan(theValue); };
    const double aGroupTurn[3] = {theGroup ? theGroup->displayedRotationDegrees.x : std::nan(""),
        theGroup ? theGroup->displayedRotationDegrees.y : std::nan(""),
        theGroup ? theGroup->displayedRotationDegrees.z : std::nan("")};
    const double aGroupMiddle[3] = {theGroup ? theGroup->position.x : std::nan(""),
        theGroup ? theGroup->position.y : std::nan(""), theGroup ? theGroup->position.z : std::nan("")};
    const bool groupTurns = isTyped(aGroupTurn[0]) || isTyped(aGroupTurn[1]) || isTyped(aGroupTurn[2]);
    const bool groupMoves = isTyped(aGroupMiddle[0]) || isTyped(aGroupMiddle[1]) || isTyped(aGroupMiddle[2]);
    const bool groupPlaces = theGroup != nullptr && (groupTurns || groupMoves);
    // Ordinary commit publishes synchronous observers; they may close the
    // viewer. Keep this controller alive until its optional readback is done.
    [[maybe_unused]] const auto keepAlive = weak_from_this().lock();
    TransformInspectorPositionCommitOutcome anOutcome;
    anOutcome.result =
        TransformInspectorPositionCommitResult::InternalFailure;
    if (myStopped || pthread_main_np() == 0 || myImpl == nullptr
        || myContext.IsNull() || myDoc.IsNull() || !theEdits) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Unavailable;
        return anOutcome;
    }

    const auto positionIsExact = [](
        const TransformInspectorVector3& left,
        const TransformInspectorVector3& right) {
        return left.x == right.x
            && left.y == right.y
            && left.z == right.z;
    };
    std::size_t anAxis = 0;
    switch (theRequest.axis) {
        case TransformInspectorPositionAxis::X:
            anAxis = 0;
            break;
        case TransformInspectorPositionAxis::Y:
            anAxis = 1;
            break;
        case TransformInspectorPositionAxis::Z:
            anAxis = 2;
            break;
        default:
            anOutcome.result =
                TransformInspectorPositionCommitResult::InvalidValue;
            return anOutcome;
    }
    const bool displayedRotation =
        theRequest.kind == TransformInspectorEditKind::DisplayedRotation;
    const bool rotates = displayedRotation
        || theRequest.kind == TransformInspectorEditKind::Rotation;
    if (displayedRotation && placementPermit) {
        anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
        return anOutcome;
    }
    if ((theRequest.kind != TransformInspectorEditKind::Position
            && theRequest.kind != TransformInspectorEditKind::Rotation
            && theRequest.kind != TransformInspectorEditKind::DisplayedRotation
            && theRequest.kind != TransformInspectorEditKind::UniformScale
            && theRequest.kind != TransformInspectorEditKind::Dimension)
        || (theRequest.kind == TransformInspectorEditKind::Dimension && theRequest.value <= 0.0)
        || (theRequest.kind == TransformInspectorEditKind::UniformScale
            && (anAxis != 0 || std::abs(theRequest.value) <= Precision::Confusion()))
        || !std::isfinite(theRequest.value)
        || std::abs(theRequest.value)
            > limits::kMaximumModelCoordinateMagnitude
        || !PositionIsFiniteAndBounded(
            theRequest.expectedPosition)
        || !std::isfinite(theRequest.expectedMetersPerUnit)
        || theRequest.expectedMetersPerUnit <= 0.0) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::InvalidValue;
        return anOutcome;
    }

    if (!myImpl->positionEditContext.has_value()
        || theRequest.positionEditGeneration == 0
        || theRequest.documentEditGeneration == 0
        || theRequest.geometryEditGeneration == 0) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Stale;
        return anOutcome;
    }
    // An old snapshot must never consume the newer lease installed by a more
    // recent capture. Compare the opaque process-unique token first while the
    // live context is still untouched.
    if (theRequest.positionEditGeneration
        != myImpl->positionEditContext->generation) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Stale;
        return anOutcome;
    }
    std::optional<gp_GTrsf> dimensionTransform;
    TransformInspectorVector3 measuredDimensions;
    std::array<double, 6> dimensionBounds{};
    // Per axis X, Y, Z: the typed size (NaN = keep), the end that stays put, and whether the
    // typed size differs from the measured one (an equal size is checked but never applied).
    const std::array<double, 3> sizeValues = {theSizeTargets.x, theSizeTargets.y, theSizeTargets.z};
    std::array<int, 3> dimensionAnchorEnds = {-1, -1, -1};
    std::array<bool, 3> resizesAxis = {false, false, false};
    if (theRequest.kind == TransformInspectorEditKind::Dimension) {
        // Use the private shape/document cache, never caller-supplied extents.
        // Validate correctable numeric errors before consuming the edit lease.
        const auto& captured = *myImpl->positionEditContext;
        // Reject unsupported deformation before looking up BRep bounds or
        // consuming the numeric edit lease. Imported meshes allow only the
        // independent persisted uniform scale, not per-axis Dimensions.
        if ((captured.modelCapabilities & (1ull << 5)) == 0) {
            anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
            return anOutcome;
        }
        TransformInspectorBoundsValue bounds;
        if (!myImpl->lookup({captured.document, captured.storedShape}, bounds)) {
            anOutcome.result = TransformInspectorPositionCommitResult::Unavailable;
            return anOutcome;
        }
        dimensionBounds = bounds.bounds;
        const double scale = std::abs(captured.persistedTransform.uniformScale);
        const double extents[3] = {bounds.localDimensions.x, bounds.localDimensions.y,
                                   bounds.localDimensions.z};
        measuredDimensions = {extents[0] * scale, extents[1] * scale, extents[2] * scale};
        const double measured[3] = {measuredDimensions.x, measuredDimensions.y, measuredDimensions.z};
        // One diagonal map resizes every typed axis together (By numbers: one command). The
        // axes are independent, so each ratio and anchor is the one a single size would use.
        std::array<double, 3> ratios = {1.0, 1.0, 1.0};
        std::array<double, 3> offsets = {0.0, 0.0, 0.0};
        for (std::size_t axis = 0; axis < 3; ++axis) {
            if (std::isnan(sizeValues[axis])) continue;
            if (!std::isfinite(extents[axis]) || extents[axis] <= Precision::Confusion()) {
                anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                return anOutcome;
            }
            const double target = sizeValues[axis] / scale;
            const double ratio = target / extents[axis];
            // DIM-FLOOR: the point that stays put, the middle unless the part stands on the floor.
            dimensionAnchorEnds[axis] = DimensionAnchorEnd(captured.persistedTransform.transform,
                bounds.bounds, static_cast<int>(axis), captured.metersPerUnit);
            const double fixedPoint = DimensionFixedPoint(bounds.bounds, static_cast<int>(axis),
                dimensionAnchorEnds[axis]);
            const double center = fixedPoint
                + ratio * (bounds.bounds[axis] * 0.5 + bounds.bounds[axis + 3] * 0.5 - fixedPoint);
            if (!std::isfinite(target) || target <= Precision::Confusion()
                || !std::isfinite(ratio) || ratio <= 0.0
                || !std::isfinite(center) || !std::isfinite(fixedPoint)
                || std::abs(center - target * 0.5) > limits::kMaximumModelCoordinateMagnitude
                || std::abs(center + target * 0.5) > limits::kMaximumModelCoordinateMagnitude) {
                anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
                return anOutcome;
            }
            // Reject ill-conditioned center/ratio combinations before they can
            // cancel large products into an inaccurately sized small result.
            const double offsetMagnitude = std::abs(fixedPoint * (1.0 - ratio));
            const double operandMagnitude = std::abs(ratio) * std::max(
                std::abs(bounds.bounds[axis]), std::abs(bounds.bounds[axis + 3]));
            const double roundingBound = 16 * std::numeric_limits<double>::epsilon()
                * (operandMagnitude + offsetMagnitude);
            const double roundingBudget = std::max(Precision::Confusion(), 1.0e-10 * target);
            if (!std::isfinite(roundingBound) || roundingBound > roundingBudget) {
                anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
                return anOutcome;
            }
            // Same "unchanged" test as one typed size: the exact measured value.
            resizesAxis[axis] = measured[axis] != sizeValues[axis];
            ratios[axis] = ratio;
            offsets[axis] = fixedPoint * (1.0 - ratio);
        }
        try {
            gp_Mat matrix(1,0,0, 0,1,0, 0,0,1);
            gp_XYZ offset(0, 0, 0);
            for (std::size_t axis = 0; axis < 3; ++axis) {
                // An axis typed at its present size keeps ratio 1 exactly (Fable 68b44430 follow-up 3).
                if (!resizesAxis[axis]) continue;
                matrix.SetValue(static_cast<int>(axis) + 1, static_cast<int>(axis) + 1, ratios[axis]);
                offset.SetCoord(static_cast<int>(axis) + 1, offsets[axis]);
            }
            dimensionTransform.emplace(matrix, offset);
        } catch (...) {
            anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
            return anOutcome;
        }
    }
    Impl::PositionEditContext anEditContext;
    try {
        // Copy before consumption so allocation failure cannot escape this
        // noexcept API or destroy the still-valid lease.
        anEditContext = *myImpl->positionEditContext;
    } catch (...) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::InternalFailure;
        return anOutcome;
    }
    // A valid attempt consumes the lease, including Busy/Stale/failed
    // outcomes. Invalid text is rejected above without consuming it so the
    // same focused field can be corrected.
    myImpl->positionEditContext.reset();
    cancelPendingMeasurement();

    if (theRequest.documentEditGeneration
            != anEditContext.documentEditGeneration
        || theRequest.geometryEditGeneration
            != anEditContext.geometryEditGeneration
        || theRequest.entityIdentifier
            != anEditContext.entityIdentifier
        || theRequest.definitionIdentifier
            != anEditContext.definitionIdentifier
        || !positionIsExact(
            theRequest.expectedPosition,
            anEditContext.persistedTransform.position)
        || theRequest.expectedMetersPerUnit
            != anEditContext.metersPerUnit
        || theRequest.expectedRepresentation
            != anEditContext.representation
        || theRequest.expectedModelCapabilities
            != anEditContext.modelCapabilities) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Stale;
        return anOutcome;
    }

    if (!EnvironmentIsIdle(
            myDoc, theObjectInteractor, theShapeInteractor)) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Busy;
        return anOutcome;
    }
    if (theShapeInteractor->getSelectionMode()
        != ShapeSelectionMode::WholeShape) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::Stale;
        return anOutcome;
    }

    try {
        OCC_CATCH_SIGNALS
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        const Handle(TDF_Data) aDocumentData = aDocument.IsNull()
            ? Handle(TDF_Data)()
            : aDocument->GetData();
        std::uint64_t aDocumentEditGeneration = 0;
        if (aDocument.IsNull() || aDocument != anEditContext.document
            || aDocumentData.IsNull()
            || myDoc->DocumentIdentifier()
                != anEditContext.documentIdentifier
            || !TryPublicEditGeneration(
                aDocumentData->Time(), aDocumentEditGeneration)
            || aDocumentEditGeneration
                != anEditContext.documentEditGeneration) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Stale;
            return anOutcome;
        }
        if (aDocument->HasOpenCommand()) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Busy;
            return anOutcome;
        }

        Handle(AIS_InteractiveObject) aSelected;
        Handle(SelectMgr_EntityOwner) aSelectedOwner;
        std::size_t aSelectionCount = 0;
        for (myContext->InitSelected(); myContext->MoreSelected();
             myContext->NextSelected()) {
            ++aSelectionCount;
            if (aSelectionCount == 1) {
                aSelected = myContext->SelectedInteractive();
                aSelectedOwner = myContext->SelectedOwner();
            }
        }
        if (aSelectionCount != 1 || aSelected.IsNull()
            || aSelectedOwner.IsNull()
            || !aSelectedOwner->HasSelectable()
            || aSelectedOwner->Selectable() != aSelected
            || !myDoc->IsPresentationEditable(aSelected)) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Stale;
            return anOutcome;
        }

        const Handle(AIS_Shape) aPresentation =
            Handle(AIS_Shape)::DownCast(aSelected);
        const Handle(StdSelect_BRepOwner) aBRepOwner =
            Handle(StdSelect_BRepOwner)::DownCast(aSelectedOwner);
        const TDF_Label aDefinition = myDoc->ShapeLabel(aSelected);
        const TopoDS_Shape aStoredShape = aDefinition.IsNull()
            ? TopoDS_Shape()
            : XCAFDoc_ShapeTool::GetShape(aDefinition);
        Handle(TNaming_NamedShape) aNamedShape;
        std::uint64_t aGeometryEditGeneration = 0;
        if (aPresentation.IsNull() || aBRepOwner.IsNull()
            || !aBRepOwner->HasShape() || aDefinition.IsNull()
            || !myDoc->IsEditableFreeSimpleDefinitionLabel(aDefinition)
            || aStoredShape.IsNull()
            || !aStoredShape.IsEqual(anEditContext.storedShape)
            || aPresentation->Shape().IsNull()
            || !aPresentation->Shape().IsEqual(aStoredShape)
            || !aBRepOwner->Shape().IsEqual(aStoredShape)
            || !aDefinition.FindAttribute(
                TNaming_NamedShape::GetID(), aNamedShape)
            || aNamedShape.IsNull()
            || !TryPublicEditGeneration(
                aNamedShape->Transaction(), aGeometryEditGeneration)
            || aGeometryEditGeneration
                != anEditContext.geometryEditGeneration
            || myDoc->EntityIdentifierForLabel(aDefinition)
                != anEditContext.entityIdentifier
            || myDoc->DefinitionIdentifierForLabel(aDefinition)
                != anEditContext.definitionIdentifier) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Stale;
            return anOutcome;
        }

        TransformInspectorGeometryRepresentation aRepresentation =
            TransformInspectorGeometryRepresentation::Invalid;
        std::uint64_t aCapabilities = 0;
        if (!TryInspectorOwnedRepresentation(myDoc,aDefinition,
                aRepresentation,
                aCapabilities)
            || aRepresentation != anEditContext.representation
            || aCapabilities != anEditContext.modelCapabilities
            || (aCapabilities & (1ull << (theRequest.kind == TransformInspectorEditKind::Dimension ? 5 : theRequest.kind == TransformInspectorEditKind::UniformScale ? 4 : rotates ? 3 : 2))) == 0
            // By numbers group (Fable 14f16849 follow-up 3): every part of the group needs its own bit,
            // a turn Rotate (3), a move Translate (2), a size Dimensions (5).
            || (groupTurns && (aCapabilities & (1ull << 3)) == 0)
            || (groupMoves && (aCapabilities & (1ull << 2)) == 0)
            || (groupPlaces && theRequest.kind == TransformInspectorEditKind::Dimension && (aCapabilities & (1ull << 5)) == 0)) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Unsupported;
            return anOutcome;
        }

        double aMetersPerUnit = 0.0;
        PersistedTransformCapture aCurrentTransform;
        if (!TryReadMetersPerUnit(aDocument, aMetersPerUnit)
            || aMetersPerUnit != anEditContext.metersPerUnit
            || !TryCapturePersistedTransform(
                aDefinition, aCurrentTransform)
            || !PositionIsFiniteAndBounded(
                aCurrentTransform.position)
            || !positionIsExact(
                aCurrentTransform.position,
                anEditContext.persistedTransform.position)
            || !TransformsMatch(
                aCurrentTransform.transform,
                anEditContext.persistedTransform.transform)
            || !TransformsMatch(
                aPresentation->LocalTransformation(),
                aCurrentTransform.transform)) {
            anOutcome.result =
                TransformInspectorPositionCommitResult::Stale;
            return anOutcome;
        }

        const bool scales = theRequest.kind == TransformInspectorEditKind::UniformScale;
        const bool sizes = theRequest.kind == TransformInspectorEditKind::Dimension;
        TransformInspectorVector3 aCandidatePosition = sizes ? measuredDimensions : scales
            ? TransformInspectorVector3{aCurrentTransform.uniformScale, 0.0, 0.0}
            : displayedRotation ? anEditContext.displayedXYZDegrees
            : rotates ? aCurrentTransform.extrinsicXYZDegrees : aCurrentTransform.position;
        double* const aCandidateComponents[3] = {
            &aCandidatePosition.x,
            &aCandidatePosition.y,
            &aCandidatePosition.z,
        };
        // A size request is unchanged when no typed size differs from its measured size (one
        // typed size: exactly the old test, the measured size equals the typed value).
        // A group placement decides "unchanged" after its candidate is built (below).
        const bool unchangedPlacement = groupPlaces ? false : sizes
            ? !(resizesAxis[0] || resizesAxis[1] || resizesAxis[2])
            : (*aCandidateComponents[anAxis] == theRequest.value
            || (rotates && std::remainder(theRequest.value - *aCandidateComponents[anAxis], 360.0) == 0.0));
        if(placementPermit&&(scales||sizes)){
            anOutcome.result=TransformInspectorPositionCommitResult::Unsupported;return anOutcome;
        }
        // Derived cuts must prove live ordinary source/catalog admission even
        // for no-op requests. They remain excluded from reserved placement.
        core3d::retained_solid::Record retainedPlacement;
        // HOLE-BOX-DIM: a size change on a standalone saved Hole bakes the hole in this command.
        if(!core3d::retained_solid::Read(aDocument,aDefinition,retainedPlacement)
            ||(retainedPlacement.value&&(placementPermit||(scales&&theRequest.value<=0)
                ||(sizes&&!myDoc->CanBakeSavedCutForFaceEdit(aDefinition))))) {
            anOutcome.result=TransformInspectorPositionCommitResult::Unsupported;return anOutcome;
        }
        const bool groupResizes = sizes && (resizesAxis[0] || resizesAxis[1] || resizesAxis[2]);
        // By numbers 2b: a size CHANGE with a typed turn or move on a saved-Hole part is refused whole (design 6).
        // A size typed at its present value changes nothing, so that group is a turn and move (2a, Fable 84f79d52 f-up 3).
        if (groupPlaces && groupResizes && retainedPlacement.value) {
            anOutcome.result=TransformInspectorPositionCommitResult::Unsupported;return anOutcome;
        }
        if (unchangedPlacement&&!placementPermit&&!retainedPlacement.value) {
            if (displayedRotation) {
                *aCandidateComponents[anAxis] = theRequest.value;
                myImpl->rememberAngles(anEditContext.entityIdentifier,
                    anEditContext.definitionIdentifier, aCandidatePosition,
                    aCurrentTransform.quaternion);
            }
            anOutcome.result =
                TransformInspectorPositionCommitResult::Unchanged;
            return anOutcome;
        }
        if(!groupPlaces && (!unchangedPlacement || displayedRotation))*aCandidateComponents[anAxis] = theRequest.value;
        bool groupTurned = false, groupMoved = false;

        OcctObjectTransformState exactBaseline;
        if (!myDoc->CaptureObjectTransformStateForLabel(aDefinition, exactBaseline)) {
            anOutcome.result = TransformInspectorPositionCommitResult::Stale;
            return anOutcome;
        }
        // Use the same exact persisted transform representation as the shared
        // controller, preserving its Translate basis invariant.
        gp_Trsf aCandidateTransform = exactBaseline.transform;
        TopoDS_Shape candidateShape = aStoredShape;
        int inspectorPrimitiveKind = 0;
        std::optional<OrdinaryRotationAroundPivot> pivotTurn;
        if(unchangedPlacement) {
            // Reserved no-op proceeds with the exact original transform to
            // ordinary source/catalog proof, without a receipt-only command.
        } else if (groupPlaces && !groupResizes) {
            // By numbers: no size changes; the typed turn and Position are applied below.
        } else if (sizes && retainedPlacement.value) {
            // HOLE-BOX-DIM (CTO 18 Nov 00:40): the part takes the new size and its saved Hole
            // stays round, the same diameter in the same place measured from the centre. The
            // hole-less base kept in the Hole's record is resized about the same centre and the
            // same hole is cut again; stretching the drilled solid would make the hole an oval.
            // Follow-up 1 of FABLE-REVIEW-75cf7974: a list of holes is cut again hole by hole, as the one hole is.
            std::vector<core3d::analytic_boolean::Recipe> holes;
            if (!SavedHoleRecipesForResize(retainedPlacement, holes) || !dimensionTransform) {
                anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                return anOutcome;
            }
            BRepBuilderAPI_Copy baseCopy(retainedPlacement.value->base, Standard_True, Standard_False);
            if (!baseCopy.IsDone() || baseCopy.Shape().IsNull()) {
                anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                return anOutcome;
            }
            BRepBuilderAPI_GTransform resizedBase(baseCopy.Shape(), *dimensionTransform, Standard_True);
            std::atomic_bool stop{false};
            if (!resizedBase.IsDone() || resizedBase.Shape().IsNull()) {
                anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                return anOutcome;
            }
            TopoDS_Shape drilled = resizedBase.Shape();
            Bnd_Box resizedBox, savedBox;
            BRepBndLib::AddOptimal(drilled, resizedBox, Standard_False, Standard_False);
            BRepBndLib::AddOptimal(retainedPlacement.value->base, savedBox, Standard_False, Standard_False);
            for (const auto& hole : holes) {
                // Follow-up 1 of FABLE-REVIEW-07eacac7: the Hole tool can make a hole across a side wall (a notch
                // on purpose). Only a hole that lay wholly inside the part before is held to the new size; a notch
                // keeps resizing as before, judged by the builder alone.
                // Follow-up 1 of FABLE-REVIEW-227e1d41: each cross axis on its own, so a notch across X is
                // still held on Y.
                bool opensWall=false;
                for (int axis = 0; axis < 3; ++axis)
                    if (axis != int(hole.tool.axis) && SavedHoleInsideAlong(savedBox, hole.tool, axis)
                        && !SavedHoleInsideAlong(resizedBox, hole.tool, axis)) opensWall=true;
                if (opensWall) {
                    // A hole would cross the side wall at the new size: nothing changes.
                    anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                    return anOutcome;
                }
                core3d::analytic_boolean::Result cut;
                if (core3d::analytic_boolean::Build(drilled, hole, stop, cut) != core3d::analytic_boolean::Status::Built
                    || cut.solid.IsNull()) {
                    // A hole no longer fits the new size: nothing changes.
                    anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                    return anOutcome;
                }
                drilled = cut.solid;
            }
            candidateShape = drilled;
        } else if (sizes) {
            const int kind = exactBaseline.inspectorPrimitive.IsCurrent(aStoredShape)
                ? 2 : InspectorAnalyticPrimitiveKind(aStoredShape);
            if (exactBaseline.inspectorPrimitive.IsCurrent(aStoredShape))
                dimensionBounds = exactBaseline.inspectorPrimitive.bounds;
            if (kind != 0) {
                // Typed axes in panel order X, Y, Z: each later axis starts from the box the
                // earlier ones left (as single sizes typed one after another), and the last one
                // builds the primitive. One typed size: one call on the measured box, as before.
                std::array<double, 6> stepBounds = dimensionBounds;
                std::array<double, 3> primitiveSize = {dimensionBounds[3] - dimensionBounds[0],
                    dimensionBounds[4] - dimensionBounds[1], dimensionBounds[5] - dimensionBounds[2]};
                int lastAxis = -1;
                for (int axis = 0; axis < 3; ++axis) {
                    if (!resizesAxis[std::size_t(axis)]) continue;
                    if (lastAxis >= 0) {
                        ResizeDimensionBounds(stepBounds, lastAxis,
                            sizeValues[std::size_t(lastAxis)] / std::abs(aCurrentTransform.uniformScale),
                            dimensionAnchorEnds[std::size_t(lastAxis)]);
                    }
                    lastAxis = axis;
                    primitiveSize[std::size_t(axis)] =
                        sizeValues[std::size_t(axis)] / std::abs(aCurrentTransform.uniformScale);
                }
                if (lastAxis < 0) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                    return anOutcome;
                }
                candidateShape = ResizeInspectorPrimitive(kind, stepBounds, lastAxis,
                    sizeValues[std::size_t(lastAxis)] / std::abs(aCurrentTransform.uniformScale),
                    dimensionAnchorEnds[std::size_t(lastAxis)]);
                if (kind == 2) {
                    inspectorPrimitiveKind = std::abs(primitiveSize[0] - primitiveSize[1])
                        > Precision::Confusion() ? 2 : 0;
                }
            } else {
                // Other solids keep the general deformation. Copy without a
                // mesh: repeated NURBS edits must not clean the live document.
                BRepBuilderAPI_Copy geometryCopy(aStoredShape, Standard_True, Standard_False);
                if (!geometryCopy.IsDone() || geometryCopy.Shape().IsNull()) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                    return anOutcome;
                }
                BRepBuilderAPI_GTransform builder(geometryCopy.Shape(), *dimensionTransform, Standard_True);
                if (!builder.IsDone()) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                    return anOutcome;
                }
                candidateShape = builder.Shape();
            }
            if (candidateShape.IsNull()) {
                anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                return anOutcome;
            }
        } else if (scales) {
            // Absolute dimensionless factor; preserve the exact object origin,
            // orientation and definition-local geometry.
            aCandidateTransform.SetScaleFactor(theRequest.value);
        } else if (rotates) {
            gp_Quaternion rotation;
            constexpr double radiansPerDegree = M_PI / 180.0;
            rotation.SetEulerAngles(gp_Extrinsic_XYZ,
                std::remainder(aCandidatePosition.x, 360.0) * radiansPerDegree,
                std::remainder(aCandidatePosition.y, 360.0) * radiansPerDegree,
                std::remainder(aCandidatePosition.z, 360.0) * radiansPerDegree);
            rotation.Normalize();
            aCandidateTransform.SetRotationPart(rotation);
            aCandidateTransform.SetScaleFactor(exactBaseline.transform.ScaleFactor());
            // R9-C2 (CTO 22 Nov 13:58): a turn typed in By numbers turns the part round its own
            // centre (the middle of its box), as the ring does, never round its stored origin
            // (the base of a new Cube, Cylinder or Cone). By numbers shows that centre as Position,
            // so the typed Position stays true. The plain Rotation entry keeps its origin pivot.
            if (displayedRotation) {
                TransformInspectorBoundsValue localBox;
                bool hasBox = myImpl->lookup({anEditContext.document, anEditContext.storedShape}, localBox);
                if (!hasBox) {
                    Bnd_Box aBounds;
                    BRepBndLib::AddOptimal(aStoredShape, aBounds, Standard_False, Standard_False);
                    WidenBoundsToFreeformFaceExtremes(aStoredShape, aBounds);
                    hasBox = TryBoundsValue(aBounds, localBox);
                }
                if (hasBox) {
                    const gp_Pnt localCentre(
                        localBox.bounds[0] * 0.5 + localBox.bounds[3] * 0.5,
                        localBox.bounds[1] * 0.5 + localBox.bounds[4] * 0.5,
                        localBox.bounds[2] * 0.5 + localBox.bounds[5] * 0.5);
                    OrdinaryRotationAroundPivot turn;
                    turn.pivot = localCentre.Transformed(exactBaseline.transform);
                    gp_Quaternion step = rotation * exactBaseline.transform.GetRotation().Inverted();
                    step.Normalize();
                    turn.delta.SetRotation(step);
                    turn.delta.SetTranslationPart(
                        turn.pivot.XYZ() - turn.pivot.Transformed(turn.delta).XYZ());
                    aCandidateTransform = turn.delta * exactBaseline.transform;
                    pivotTurn = turn;
                }
            }
        } else {
            aCandidateTransform.SetTranslationPart(gp_XYZ(
                aCandidatePosition.x, aCandidatePosition.y, aCandidatePosition.z));
        }
        if (groupPlaces) {
            // The part's own box gives its middle, as the displayed turn below uses it.
            // After a size change (2b) it is the NEW shape's box (design Q3: turn round the new middle,
            // as a turn typed after the size would).
            TransformInspectorBoundsValue localBox;
            bool hasBox = !groupResizes
                && myImpl->lookup({anEditContext.document, anEditContext.storedShape}, localBox);
            if (!hasBox) {
                const TopoDS_Shape& boxShape = groupResizes ? candidateShape : aStoredShape;
                Bnd_Box aBounds;
                BRepBndLib::AddOptimal(boxShape, aBounds, Standard_False, Standard_False);
                WidenBoundsToFreeformFaceExtremes(boxShape, aBounds);
                hasBox = TryBoundsValue(aBounds, localBox);
            }
            if (!hasBox) {
                anOutcome.result = TransformInspectorPositionCommitResult::Unsupported;
                return anOutcome;
            }
            const gp_Pnt localCentre(
                localBox.bounds[0] * 0.5 + localBox.bounds[3] * 0.5,
                localBox.bounds[1] * 0.5 + localBox.bounds[4] * 0.5,
                localBox.bounds[2] * 0.5 + localBox.bounds[5] * 0.5);
            // Angles: the shown ones with the typed ones in their place. A typed angle equal to
            // the shown one (mod 360) is no turn, so an unchanged turn never drifts the pose.
            aCandidatePosition = anEditContext.displayedXYZDegrees;
            double* const angles[3] = {&aCandidatePosition.x, &aCandidatePosition.y, &aCandidatePosition.z};
            for (int axis = 0; axis < 3; ++axis) {
                if (!isTyped(aGroupTurn[axis])) continue;
                if (std::remainder(aGroupTurn[axis] - *angles[axis], 360.0) != 0.0) groupTurned = true;
                *angles[axis] = aGroupTurn[axis];
            }
            if (groupTurned) {
                gp_Quaternion rotation;
                constexpr double radiansPerDegree = M_PI / 180.0;
                rotation.SetEulerAngles(gp_Extrinsic_XYZ,
                    std::remainder(aCandidatePosition.x, 360.0) * radiansPerDegree,
                    std::remainder(aCandidatePosition.y, 360.0) * radiansPerDegree,
                    std::remainder(aCandidatePosition.z, 360.0) * radiansPerDegree);
                rotation.Normalize();
                // R9-C2: turn round the part's middle, exactly as one typed displayed turn does.
                const gp_Pnt pivot = localCentre.Transformed(exactBaseline.transform);
                gp_Quaternion step = rotation * exactBaseline.transform.GetRotation().Inverted();
                step.Normalize();
                gp_Trsf delta;
                delta.SetRotation(step);
                delta.SetTranslationPart(pivot.XYZ() - pivot.Transformed(delta).XYZ());
                aCandidateTransform = delta * exactBaseline.transform;
            }
            // Position last: each typed axis puts the part's middle on the typed value.
            const gp_Pnt middle = localCentre.Transformed(aCandidateTransform);
            gp_XYZ translation = aCandidateTransform.TranslationPart();
            for (int axis = 0; axis < 3; ++axis) {
                if (!isTyped(aGroupMiddle[axis])) continue;
                const double shift = aGroupMiddle[axis] - middle.Coord(axis + 1);
                if (std::abs(shift) <= 1.0e-9 * std::max(1.0, std::abs(aGroupMiddle[axis]))) continue;
                translation.SetCoord(axis + 1, translation.Coord(axis + 1) + shift);
                groupMoved = true;
            }
            aCandidateTransform.SetTranslationPart(translation);
            // Fable 14f16849 follow-up 1: the limit holds for the stored place that comes out, not only
            // for the typed middle (a part whose origin is its base would store beyond the limit, and its
            // next By numbers edit would be refused). A single Position entry refuses the same place.
            for (int axis = 1; axis <= 3; ++axis) {
                if (!std::isfinite(translation.Coord(axis))
                    || std::abs(translation.Coord(axis)) > limits::kMaximumModelCoordinateMagnitude) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
                    return anOutcome;
                }
            }
            if (!groupTurned && !groupMoved && !groupResizes) {
                // Everything typed is what the panel shows: no command.
                anOutcome.result = TransformInspectorPositionCommitResult::Unchanged;
                return anOutcome;
            }
        }
        for (Standard_Integer aRow = 1; aRow <= 3; ++aRow) {
            for (Standard_Integer aColumn = 1; aColumn <= 4;
                 ++aColumn) {
                if (!std::isfinite(
                        aCandidateTransform.Value(aRow, aColumn))) {
                    anOutcome.result =
                        TransformInspectorPositionCommitResult::InvalidValue;
                    return anOutcome;
                }
            }
        }

        OrdinaryTransformChange change;
        change.label = aDefinition;
        change.presentation = aPresentation;
        change.shape = candidateShape;
        // Colours put on single faces follow their faces to the new size.
        if (sizes && dimensionTransform) change.faceColourMap = *dimensionTransform;
        change.inspectorPrimitiveKind = inspectorPrimitiveKind;
        if (inspectorPrimitiveKind != 0) {
            // DIM-FLOOR: the end resting on the floor stays, as in ResizeInspectorPrimitive.
            for (int axis = 0; axis < 3; ++axis) {
                if (!resizesAxis[std::size_t(axis)]) continue;
                ResizeDimensionBounds(dimensionBounds, axis,
                    sizeValues[std::size_t(axis)] / std::abs(aCurrentTransform.uniformScale),
                    dimensionAnchorEnds[std::size_t(axis)]);
            }
            change.inspectorPrimitiveBounds = dimensionBounds;
        }
        change.transform = aCandidateTransform;
        change.rotationAroundPivot = pivotTurn;
        change.bakeSavedCut = sizes && !groupPlaces && !unchangedPlacement && bool(retainedPlacement.value);
        change.operation = groupPlaces
            ? (!groupResizes ? OrdinaryTransformOperation::Place
                : (groupTurned || groupMoved) ? OrdinaryTransformOperation::NumericPlacement
                : OrdinaryTransformOperation::Scale)
            : (scales || sizes) ? OrdinaryTransformOperation::Scale
            : rotates ? OrdinaryTransformOperation::Rotate : OrdinaryTransformOperation::Translate;
#ifdef DEBUG
        const Standard_Integer fault = std::exchange(myImpl->debugPositionCommitMode, 0);
        if (fault != 0) {
            theEdits->debugCommandStamp().debugSetCommitMode(
                fault == 1 ? 3 : fault == 2 ? 4 : 1);
        }
#endif
        if(placementPermit){
            placement::Evidence source;
            auto continuation=std::shared_ptr<NativePlacementContinuation>(new NativePlacementContinuation);
            if(!placement::Capture(myDoc,aDefinition,source)
                ||!placement::Descriptor(source,aMetersPerUnit,rotates?1:0,std::uint8_t(anAxis),theRequest.value,continuation->descriptor_)){
                anOutcome.result=TransformInspectorPositionCommitResult::Stale;return anOutcome;
            }
            continuation->candidate_=aCandidateTransform;continuation->shape_=candidateShape;continuation->label_=aDefinition;
            change.placementContinuation=std::move(continuation);
        }
        OrdinaryEditResult result = OrdinaryEditResult::Invalid;
        auto lease = placementPermit?theEdits->beginModelingPlacement(change,std::move(placementPermit),&result)
            :theEdits->beginTransform({change}, &result);
        if (lease) { result = lease.stageAndCommit(); }
        if ((groupPlaces ? groupTurned : displayedRotation) && !myStopped && myImpl && !myDoc.IsNull()
            && (result == OrdinaryEditResult::Committed
            || result == OrdinaryEditResult::NoChange)) {
            // Verify the actual persisted pose after reconciliation. Never
            // remember an aborted, unknown or externally replaced candidate.
            try {
                PersistedTransformCapture committed;
                if (myDoc->Document() == aDocument
                    && myDoc->EntityIdentifierForLabel(aDefinition) == anEditContext.entityIdentifier
                    && myDoc->DefinitionIdentifierForLabel(aDefinition) == anEditContext.definitionIdentifier
                    && TryCapturePersistedTransform(aDefinition, committed)
                    && TransformsMatch(committed.transform, aCandidateTransform)) {
                    myImpl->rememberAngles(anEditContext.entityIdentifier,
                        anEditContext.definitionIdentifier, aCandidatePosition, committed.quaternion);
                }
            } catch (...) {} // Optional readback must not change commit outcome.
        }
        switch (result) {
            case OrdinaryEditResult::Committed:
                anOutcome.result = TransformInspectorPositionCommitResult::Committed;
                break;
            case OrdinaryEditResult::NoChange:
                anOutcome.result = TransformInspectorPositionCommitResult::Unchanged;
                break;
            case OrdinaryEditResult::Busy:
                anOutcome.result = TransformInspectorPositionCommitResult::Busy;
                break;
            case OrdinaryEditResult::Invalid:
            case OrdinaryEditResult::RetryableFailure:
            case OrdinaryEditResult::OutcomeUnknown:
                // Recovery ownership remains in the viewer. A legacy public
                // result cannot claim success before presentation parity.
                anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
                break;
        }
        return anOutcome;
    } catch (...) {
        anOutcome.result =
            TransformInspectorPositionCommitResult::InternalFailure;
        return anOutcome;
    }
}

TransformInspectorPositionCommitOutcome
TransformInspectorMeasurementController::commitGroup(
    const std::shared_ptr<ObjectInteractor>& theObjectInteractor,
    const std::shared_ptr<ShapeInteractor>& theShapeInteractor,
    const TransformInspectorGroupCommitRequest& theRequest,
    const std::shared_ptr<OrdinaryEditController>& theEdits) noexcept
{
    TransformInspectorPositionCommitOutcome anOutcome;
    anOutcome.result = TransformInspectorPositionCommitResult::InternalFailure;
    if (myStopped || pthread_main_np() == 0 || myImpl == nullptr
        || myContext.IsNull() || myDoc.IsNull() || !theEdits) {
        anOutcome.result = TransformInspectorPositionCommitResult::Unavailable;
        return anOutcome;
    }
    // By numbers: typed sizes (step 1), a typed turn and/or Position (step 2a, one Place), or
    // both (step 2b, one NumericPlacement). Every typed value is tested before the lease is used.
    const auto typed = [](const double theValue) { return !std::isnan(theValue); };
    const TransformInspectorVector3& aTurn = theRequest.displayedRotationDegrees;
    const TransformInspectorVector3& aMove = theRequest.position;
    const bool placementTyped = typed(aTurn.x) || typed(aTurn.y) || typed(aTurn.z)
        || typed(aMove.x) || typed(aMove.y) || typed(aMove.z);
    const bool sizeTyped = typed(theRequest.size.x) || typed(theRequest.size.y) || typed(theRequest.size.z);
    if (placementTyped) {
        // Every typed value passes the single-value test before the lease is consumed.
        const double aTurnValues[3] = {aTurn.x, aTurn.y, aTurn.z};
        const double aMoveValues[3] = {aMove.x, aMove.y, aMove.z};
        int aFirstTurn = -1, aFirstMove = -1;
        for (int axis = 0; axis < 3; ++axis) {
            for (const double value : {aTurnValues[axis], aMoveValues[axis]}) {
                if (typed(value) && (!std::isfinite(value)
                        || std::abs(value) > limits::kMaximumModelCoordinateMagnitude)) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
                    return anOutcome;
                }
            }
            if (aFirstTurn < 0 && typed(aTurnValues[axis])) aFirstTurn = axis;
            if (aFirstMove < 0 && typed(aMoveValues[axis])) aFirstMove = axis;
        }
        if (sizeTyped) {
            // 2b: sizes with a turn and/or move. commitEdit sizes first, then turns round the new
            // middle, then puts the middle on the typed Position, all as one change.
            for (const double size : {theRequest.size.x, theRequest.size.y, theRequest.size.z}) {
                if (typed(size) && (!std::isfinite(size) || size <= 0.0
                        || std::abs(size) > limits::kMaximumModelCoordinateMagnitude)) {
                    anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
                    return anOutcome;
                }
            }
            const int aFirstSize = typed(theRequest.size.x) ? 0 : typed(theRequest.size.y) ? 1 : 2;
            TransformInspectorPositionCommitRequest aSizeRequest;
            try {
                aSizeRequest = theRequest.lease;
            } catch (...) {
                return anOutcome;
            }
            aSizeRequest.kind = TransformInspectorEditKind::Dimension;
            aSizeRequest.axis = aFirstSize == 0 ? TransformInspectorPositionAxis::X
                : aFirstSize == 1 ? TransformInspectorPositionAxis::Y : TransformInspectorPositionAxis::Z;
            aSizeRequest.value = aFirstSize == 0 ? theRequest.size.x
                : aFirstSize == 1 ? theRequest.size.y : theRequest.size.z;
            return commitEdit(theObjectInteractor, theShapeInteractor, aSizeRequest, theRequest.size,
                theEdits, {}, &theRequest);
        }
        TransformInspectorPositionCommitRequest aPlaceRequest;
        try {
            aPlaceRequest = theRequest.lease;
        } catch (...) {
            return anOutcome;
        }
        const int anAxis = aFirstTurn >= 0 ? aFirstTurn : aFirstMove;
        aPlaceRequest.kind = aFirstTurn >= 0 ? TransformInspectorEditKind::DisplayedRotation
                                             : TransformInspectorEditKind::Position;
        aPlaceRequest.axis = anAxis == 0 ? TransformInspectorPositionAxis::X
            : anAxis == 1 ? TransformInspectorPositionAxis::Y : TransformInspectorPositionAxis::Z;
        aPlaceRequest.value = aFirstTurn >= 0 ? aTurnValues[anAxis] : aMoveValues[anAxis];
        return commitEdit(theObjectInteractor, theShapeInteractor, aPlaceRequest,
            TransformInspectorVector3{std::nan(""), std::nan(""), std::nan("")}, theEdits, {},
            &theRequest);
    }
    // Every typed size passes the single-size value test before the lease is consumed, so a
    // bad entry keeps the lease and the field can be corrected.
    const double aSizes[3] = {theRequest.size.x, theRequest.size.y, theRequest.size.z};
    int aFirstAxis = -1;
    for (int axis = 0; axis < 3; ++axis) {
        if (!typed(aSizes[axis])) continue;
        if (!std::isfinite(aSizes[axis]) || aSizes[axis] <= 0.0
            || std::abs(aSizes[axis]) > limits::kMaximumModelCoordinateMagnitude) {
            anOutcome.result = TransformInspectorPositionCommitResult::InvalidValue;
            return anOutcome;
        }
        if (aFirstAxis < 0) aFirstAxis = axis;
    }
    if (aFirstAxis < 0) {
        // Nothing typed: no command.
        anOutcome.result = TransformInspectorPositionCommitResult::Unchanged;
        return anOutcome;
    }
    // The same lease and path as one typed size; commitEdit resizes every typed axis in one
    // OrdinaryTransformChange (operation Scale), so the group is one Undo step.
    TransformInspectorPositionCommitRequest aSizeRequest;
    try {
        aSizeRequest = theRequest.lease;
    } catch (...) {
        return anOutcome;
    }
    aSizeRequest.kind = TransformInspectorEditKind::Dimension;
    aSizeRequest.axis = aFirstAxis == 0 ? TransformInspectorPositionAxis::X
        : aFirstAxis == 1 ? TransformInspectorPositionAxis::Y : TransformInspectorPositionAxis::Z;
    aSizeRequest.value = aSizes[aFirstAxis];
    return commitEdit(theObjectInteractor, theShapeInteractor, aSizeRequest, theRequest.size,
        theEdits, {});
}

void TransformInspectorMeasurementController::acceptWorkerResult(
    TransformInspectorBoundsWorkerResult theResult) noexcept
{
    const ScopedTransformInspectorSignpost anAcceptSignpost(
        TransformInspectorSignpost::Accept);
    if (myStopped || myImpl == nullptr || pthread_main_np() == 0) {
        return;
    }

    const std::optional<TransformInspectorBoundsKey> aResultKey =
        myImpl->takeOutstandingKey(theResult.generation);
    if (!aResultKey.has_value()) {
#ifdef DEBUG
        ++myImpl->staleCount;
#endif
        return;
    }

    Handle(TDocStd_Document) aCurrentDocument;
    try {
        aCurrentDocument = myDoc.IsNull()
            ? Handle(TDocStd_Document)()
            : myDoc->Document();
    } catch (...) {
        aCurrentDocument.Nullify();
    }
    // Document replacement is a hard cache boundary. Same-document results
    // remain useful after selection/request staleness, but an old document
    // must never be retained again after that boundary has moved.
    myImpl->clearCacheForDocument(aCurrentDocument);
    TransformInspectorBoundsValue aKnownOwnBounds;
    bool hasKnownOwnBounds = false;
    if (theResult.outcome == BoundsWorkerOutcome::Success
        && !aCurrentDocument.IsNull()
        && aCurrentDocument == aResultKey->document) {
        // A turn whose floor box could not be read is marked, so it is not
        // copied and read again on every refresh (Fable review 8, M4).
        theResult.bounds.floorUnavailable =
            theResult.wantsFloor && !theResult.bounds.hasFloor;
        if (theResult.bounds.floorUnavailable) {
            theResult.bounds.floorUnavailableRotation = theResult.floorTurn;
        }
        myImpl->insert(*aResultKey, theResult.bounds);
    } else if (theResult.outcome == BoundsWorkerOutcome::Failed
               && !aCurrentDocument.IsNull()
               && aCurrentDocument == aResultKey->document) {
        // A failed floor box read never erases a known own box (M1), and
        // marks the turn so it is not read again on every refresh (M4).
        if (myImpl->lookup(*aResultKey, aKnownOwnBounds)) {
            hasKnownOwnBounds = true;
            if (theResult.wantsFloor) {
                aKnownOwnBounds.floorUnavailable = true;
                aKnownOwnBounds.floorUnavailableRotation =
                    theResult.floorTurn;
                myImpl->insert(*aResultKey, aKnownOwnBounds);
            }
        } else {
            myImpl->insertNegative(
                *aResultKey,
                TransformInspectorNegativeBoundsReason::ExactBoundsFailed);
        }
    }

    bool isCurrent = theResult.generation == myGeneration
        && myImpl->requestedKey.has_value()
        && BoundsKeysMatch(*myImpl->requestedKey, *aResultKey);
    const auto anObjectInteractor = myObjectInteractor.lock();
    const auto aShapeInteractor = myShapeInteractor.lock();
    if (isCurrent) {
        isCurrent = EnvironmentIsIdle(
            myDoc, anObjectInteractor, aShapeInteractor)
            && aShapeInteractor->getSelectionMode()
                == ShapeSelectionMode::WholeShape;
    }

    if (isCurrent) {
        try {
            OCC_CATCH_SIGNALS
            const Handle(TDocStd_Document) aDocument =
                myDoc.IsNull()
                ? Handle(TDocStd_Document)()
                : myDoc->Document();
            Handle(AIS_InteractiveObject) aSelected;
            Handle(SelectMgr_EntityOwner) aSelectedOwner;
            std::size_t aSelectionCount = 0;
            if (aDocument != aResultKey->document
                || myContext.IsNull()) {
                isCurrent = false;
            } else {
                for (myContext->InitSelected();
                     myContext->MoreSelected();
                     myContext->NextSelected()) {
                    ++aSelectionCount;
                    if (aSelectionCount == 1) {
                        aSelected = myContext->SelectedInteractive();
                        aSelectedOwner = myContext->SelectedOwner();
                    }
                }
                const TDF_Label aLabel =
                    aSelectionCount == 1 && !aSelected.IsNull()
                    ? myDoc->ShapeLabel(aSelected)
                    : TDF_Label();
                const TopoDS_Shape aStoredShape = aLabel.IsNull()
                    ? TopoDS_Shape()
                    : XCAFDoc_ShapeTool::GetShape(aLabel);
                const Handle(AIS_Shape) aPresentation =
                    Handle(AIS_Shape)::DownCast(aSelected);
                const Handle(StdSelect_BRepOwner) aBRepOwner =
                    Handle(StdSelect_BRepOwner)::DownCast(
                        aSelectedOwner);
                PersistedTransformCapture aCurrentTransform;
                const bool hasCurrentTransform =
                    TryCapturePersistedTransform(
                        aLabel, aCurrentTransform);
                const TransformInspectorMeasurement& aPending =
                    myImpl->pendingMeasurement;
                TransformInspectorGeometryRepresentation
                    aCurrentRepresentation =
                        TransformInspectorGeometryRepresentation::Invalid;
                std::uint64_t aCurrentCapabilities = 0;
                const bool hasCurrentRepresentation =
                    !aLabel.IsNull()
                    && TryInspectorOwnedRepresentation(myDoc,aLabel,
                        aCurrentRepresentation,
                        aCurrentCapabilities);
                double aCurrentMetersPerUnit = 0.0;
                const bool hasCurrentMetersPerUnit =
                    TryReadMetersPerUnit(
                        aDocument, aCurrentMetersPerUnit);
                const std::string aCurrentName =
                    ReadDefinitionName(aLabel);
                const auto close = [](const double theLeft,
                                      const double theRight) {
                    const double aMagnitude = std::max({
                        1.0, std::abs(theLeft), std::abs(theRight)});
                    return std::isfinite(theLeft)
                        && std::isfinite(theRight)
                        && std::abs(theLeft - theRight)
                            <= Precision::Confusion() * aMagnitude;
                };
                const bool transformIsCurrent = hasCurrentTransform
                    && close(aCurrentTransform.position.x,
                             aPending.position.x)
                    && close(aCurrentTransform.position.y,
                             aPending.position.y)
                    && close(aCurrentTransform.position.z,
                             aPending.position.z)
                    && close(aCurrentTransform.quaternion.x,
                             aPending.quaternion.x)
                    && close(aCurrentTransform.quaternion.y,
                             aPending.quaternion.y)
                    && close(aCurrentTransform.quaternion.z,
                             aPending.quaternion.z)
                    && close(aCurrentTransform.quaternion.w,
                             aPending.quaternion.w)
                    && close(aCurrentTransform.uniformScale,
                             aPending.uniformScale);
                isCurrent = aSelectionCount == 1
                    && !aStoredShape.IsNull()
                    && aStoredShape.IsEqual(aResultKey->shape)
                    && !aPresentation.IsNull()
                    && !aPresentation->Shape().IsNull()
                    && aPresentation->Shape().IsEqual(aStoredShape)
                    && !aBRepOwner.IsNull()
                    && aBRepOwner->HasShape()
                    && aBRepOwner->Shape().IsEqual(aStoredShape)
                    && aBRepOwner->HasSelectable()
                    && aBRepOwner->Selectable() == aSelected
                    && myDoc->IsPresentationEditable(aSelected)
                    && myDoc->IsEditableFreeSimpleDefinitionLabel(aLabel)
                    && myDoc->EntityIdentifierForLabel(aLabel)
                        == aPending.entityIdentifier
                    && myDoc->DefinitionIdentifierForLabel(aLabel)
                        == aPending.definitionIdentifier
                    && aCurrentName == aPending.name
                    && hasCurrentRepresentation
                    && aCurrentRepresentation
                        == aPending.representation
                    && aCurrentCapabilities
                        == aPending.modelCapabilities
                    && hasCurrentMetersPerUnit
                    && close(aCurrentMetersPerUnit,
                             aPending.metersPerUnit)
                    && transformIsCurrent;
                if (isCurrent) {
                    myImpl->pendingMeasurement
                        .presentationMatchesDocument = TransformsMatch(
                            aCurrentTransform.transform,
                            aPresentation->LocalTransformation());
                }
            }
        } catch (...) {
            isCurrent = false;
        }
    }

    if (!isCurrent) {
#ifdef DEBUG
        ++myImpl->staleCount;
#endif
        if (theResult.generation == myGeneration) {
            myImpl->requestedKey.reset();
            myCompletion = {};
        }
        return;
    }

    TransformInspectorMeasurement aMeasurement =
        myImpl->pendingMeasurement;
    if (theResult.outcome == BoundsWorkerOutcome::Success) {
        if (TryApplyBounds(theResult.bounds, aMeasurement)) {
            aMeasurement.state =
                TransformInspectorMeasurementState::Ready;
        } else {
            aMeasurement.state =
                TransformInspectorMeasurementState::MeasurementFailed;
        }
    } else if (hasKnownOwnBounds
               && TryApplyBounds(aKnownOwnBounds, aMeasurement)) {
        aMeasurement.state = TransformInspectorMeasurementState::Ready;
    } else {
        aMeasurement.state =
            TransformInspectorMeasurementState::MeasurementFailed;
    }
    myImpl->requestedKey.reset();
    TransformInspectorMeasurementCompletion aCompletion =
        std::move(myCompletion);
    myCompletion = {};
#ifdef DEBUG
    ++myImpl->acceptedCount;
#endif
    if (aCompletion) {
        try {
            aCompletion(std::move(aMeasurement));
        } catch (...) {
        }
    }
}

#ifdef DEBUG
TransformInspectorMeasurementDebugState
TransformInspectorMeasurementController::debugState() const noexcept
{
    TransformInspectorMeasurementDebugState aState;
    aState.generation = myGeneration;
    if (myImpl == nullptr) {
        return aState;
    }
    aState.acceptedCount = myImpl->acceptedCount;
    aState.staleCount = myImpl->staleCount;
    aState.workerBlocked = myImpl->debugWorkerBlocked;
    aState.forcedBoundsFailure =
        myImpl->debugForcedBoundsFailure;
    aState.lastMeshSweepMilliseconds =
        myImpl->lastMeshSweepMilliseconds;
    aState.lastBRepCopyMilliseconds =
        myImpl->lastBRepCopyMilliseconds;
    aState.maximumBRepTopologyNodes =
        myImpl->debugMaximumBRepTopologyNodes;
    aState.maximumTriangleMeshSweepNodes =
        myImpl->debugMaximumTriangleMeshSweepNodes;
    aState.meshSweepWatchdogDeadlineMilliseconds =
        myImpl->debugMeshSweepWatchdogDeadlineMilliseconds;
    aState.meshSweepWatchdogPollNodes =
        myImpl->debugMeshSweepWatchdogPollNodes;
    aState.meshSweepRunCount = myImpl->meshSweepRunCount;
    aState.watchdogFireCount = myImpl->watchdogFireCount;
    aState.cacheEntryCount = myImpl->cache.size();
    aState.negativeCacheEntryCount = myImpl->negativeCache.size();
    if (myImpl->worker != nullptr) {
        const TransformInspectorBoundsWorker::DebugSnapshot aWorker =
            myImpl->worker->debugSnapshot();
        aState.submittedCount = aWorker.submittedCount;
        aState.startedCount = aWorker.startedCount;
        aState.completedCount = aWorker.completedCount;
        aState.cancelledOrSupersededCount =
            aWorker.cancelledOrSupersededCount;
        aState.pendingReplacementCount =
            aWorker.pendingReplacementCount;
        aState.workerActive = aWorker.active;
        aState.workerPending = aWorker.pending;
        aState.lastComputeWasMainThread =
            aWorker.lastComputeWasMainThread;
        aState.workerBlocked = aWorker.blocked;
    }
    return aState;
}

void TransformInspectorMeasurementController::debugSetWorkerBlocked(
    const Standard_Boolean theBlocked) noexcept
{
    if (myImpl == nullptr) {
        return;
    }
    myImpl->debugWorkerBlocked = theBlocked;
    if (myImpl->worker != nullptr) {
        myImpl->worker->debugSetBlocked(theBlocked);
    }
}

void TransformInspectorMeasurementController::
debugSetForcedBoundsFailure(
    const Standard_Boolean theFailure) noexcept
{
    if (myImpl != nullptr) {
        myImpl->debugForcedBoundsFailure = theFailure;
        if (!theFailure) {
            myImpl->negativeCache.clear();
        }
    }
}

void TransformInspectorMeasurementController::
debugSetMaximumBRepTopologyNodes(
    const Standard_Size theLimit) noexcept
{
    if (myImpl != nullptr) {
        const Standard_Size aResolvedLimit =
            std::max<Standard_Size>(
                1,
                std::min(theLimit, kMaximumBRepTopologyNodes));
        if (myImpl->debugMaximumBRepTopologyNodes != aResolvedLimit) {
            // A DEBUG admission-policy change is a hard request boundary.
            // An AddOptimal call already inside OCCT may still return, but its
            // old key must not repopulate a cache governed by the new cap.
            cancelPendingMeasurement();
            myImpl->outstandingKeys.clear();
            myImpl->debugMaximumBRepTopologyNodes = aResolvedLimit;
            myImpl->cache.clear();
            myImpl->negativeCache.clear();
        }
    }
}


void TransformInspectorMeasurementController::
debugSetMaximumTriangleMeshSweepNodes(
    const Standard_Size theLimit) noexcept
{
    if (myImpl != nullptr) {
        const Standard_Size aResolvedLimit =
            std::max<Standard_Size>(
                1,
                std::min(theLimit, kMaximumTriangleMeshSweepNodes));
        if (myImpl->debugMaximumTriangleMeshSweepNodes
            != aResolvedLimit) {
            cancelPendingMeasurement();
            myImpl->outstandingKeys.clear();
            myImpl->debugMaximumTriangleMeshSweepNodes = aResolvedLimit;
            myImpl->cache.clear();
            myImpl->negativeCache.clear();
        }
    }
}

void TransformInspectorMeasurementController::
debugSetMeshSweepWatchdog(
    const Standard_Real theDeadlineMilliseconds,
    const Standard_Size thePollNodes) noexcept
{
    if (myImpl == nullptr) {
        return;
    }
    const Standard_Real aResolvedDeadline =
        std::isfinite(theDeadlineMilliseconds)
        ? std::max<Standard_Real>(0.0, theDeadlineMilliseconds)
        : std::numeric_limits<Standard_Real>::infinity();
    const Standard_Size aResolvedPollNodes =
        std::max<Standard_Size>(1, thePollNodes);
    if (myImpl->debugMeshSweepWatchdogDeadlineMilliseconds
            != aResolvedDeadline
        || myImpl->debugMeshSweepWatchdogPollNodes
            != aResolvedPollNodes) {
        cancelPendingMeasurement();
        myImpl->outstandingKeys.clear();
        myImpl->debugMeshSweepWatchdogDeadlineMilliseconds =
            aResolvedDeadline;
        myImpl->debugMeshSweepWatchdogPollNodes = aResolvedPollNodes;
        // A finished sweep is exact whatever the deadline, so sizes already
        // read stay known (as on a device, whose deadline never changes);
        // only remembered cuts are forgotten.
        myImpl->negativeCache.clear();
    }
}

void TransformInspectorMeasurementController::debugSetPositionCommitMode(
    const Standard_Integer theMode) noexcept
{
    if (myImpl != nullptr) {
        myImpl->debugPositionCommitMode =
            theMode >= 0 && theMode <= 3 ? theMode : 0;
    }
}
#endif

} // namespace core3d
