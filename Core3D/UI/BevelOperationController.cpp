//
//  BevelOperationController.cpp
//  Core3D
//

#include "BevelOperationController.hpp"
#include "CheckedBitsGuard.hxx"
#include "PeriodicFaceEdgeGuard.hxx"
#include "../OCCTKit/FilletFailureClassifier.hxx"
#include "../OCCTKit/FilletReachGuard.hxx"
#include "../OCCTKit/ProfilePersistence.hxx"
#include "PlaneFrameSettle.hpp"

#include <AIS_ColoredShape.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <Poly_Triangulation.hxx>
#include <cstdlib>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <gp_Pnt2d.hxx>
#include <Geom2d_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <Geom_Surface.hxx>
#include <gp_Pln.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Precision.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <TDataStd_Real.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDF_LabelSequence.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <BRepTools_History.hxx>
#include <BRepTools.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <ShapeUpgrade_ShapeDivideClosed.hxx>
#include <ShapeUpgrade_ClosedFaceDivide.hxx>
#include <ShapeUpgrade_WireDivide.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>

#include <dispatch/dispatch.h>
#include <pthread.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cmath>
#include <condition_variable>
#include <iomanip>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <utility>

namespace core3d {

enum class BevelPreviewWorkerOutcome : std::uint8_t {
    Success = 0,
    Cancelled,
    Failed,
};

struct BevelPreviewWorkerSource {
    TopoDS_Shape shape;
    std::vector<TopoDS_Edge> edges;
    std::shared_ptr<const retained_edge_treatment::DetachedInput>
        retainedInput;
    //! Fable engine review 5 F1: no flat-seam merge on a part with face looks.
    Standard_Boolean mayMergeFlatSeams = Standard_False;
    //! Fable engine review 9 PP9: the part was picked in Object mode, so the
    //! Split lines the merge removed are drawn back even when some edge (a
    //! cone's tip, a sphere's pole) could not be selected.
    Standard_Boolean isObjectSelection = Standard_False;
    //! FABLE-REVIEW-152d9e15 follow-up 1: when shape is the seam-split part,
    //! the part and edges before the split. The far-border guard of every size
    //! probe (PlainBevelBuildsAt) is asked on them too, since on the split part
    //! a border on the other half of a split round face is not measured.
    TopoDS_Shape guardShape;
    std::vector<TopoDS_Edge> guardEdges;
};

struct BevelPreviewWorkerRequest {
    std::uint64_t generation = 0;
    Standard_Real value = 0.0;
    std::string fingerprint;
    std::vector<BevelPreviewWorkerSource> sources;
    RetainedBevelAdapter retainedAdapter;
    std::shared_ptr<std::atomic_bool> cancellation;
    Standard_Size maximumResultTopologyNodes =
        BevelOperationController::kMaxResultTopologyNodes;
    Standard_Size maximumResultSolids =
        BevelOperationController::kMaxResultSolids;
    //! K11 (CTO 19 Nov 18:39): 0.1 mm in stored units, the step the HintLine
    //! shows a named size in; 0 when the part's size is unknown.
    Standard_Real namedSizeStep = 0.0;
};

struct BevelPreviewWorkerResult {
    std::uint64_t generation = 0;
    Standard_Real value = 0.0;
    std::string fingerprint;
    BevelPreviewWorkerOutcome outcome = BevelPreviewWorkerOutcome::Failed;
    BevelFailureKind failureKind = BevelFailureKind::Other;
    //! K11: largest round (stored units) that builds after a size refusal; 0 = unknown.
    Standard_Real largestFittingValue = 0.0;
    std::vector<TopoDS_Shape> results;
    std::vector<std::shared_ptr<const retained_edge_treatment::DetachedResult>>
        retainedResults;
    Standard_Boolean computeWasMainThread = Standard_False;
};

namespace {

Standard_Boolean RetainedBevelCoverageMatches(
    const OcctRetainedRecipeCoverage theCoverage,
    const std::shared_ptr<const RetainedBevelAdapter::Capture>& theCapture) noexcept
{
    if (!theCapture || !theCapture->snapshot) return Standard_False;
    switch (theCapture->snapshot->effectiveDefinition().base.family) {
        case retained_edge_treatment::SourceFamily::Profile:
            return theCoverage == OcctRetainedRecipeCoverage::CurrentProfile;
        case retained_edge_treatment::SourceFamily::Enclosure:
            return theCoverage
                == OcctRetainedRecipeCoverage::PresentOutsideP4Coverage;
        default:
            return Standard_False;
    }
}

dispatch_queue_t BevelWorkerQueue()
{
    static dispatch_queue_t aQueue = []() {
        dispatch_queue_attr_t anAttribute =
            dispatch_queue_attr_make_with_qos_class(
                DISPATCH_QUEUE_SERIAL,
                QOS_CLASS_USER_INITIATED,
                0);
        return dispatch_queue_create(
            "com.shapeyard.core3d.bevel-preview",
            anAttribute);
    }();
    return aQueue;
}

Standard_Boolean IsBRepModelingLabel(
    const Handle(OcctDocument)& theDocument,
    const TDF_Label& theLabel,
    const Standard_Boolean allowSavedCut = Standard_False) noexcept
{
    if (theDocument.IsNull() || theLabel.IsNull()
        || !theDocument->IsEditableFreeSimpleDefinitionLabel(theLabel)
        || (!theDocument->HasNoSavedSweepForTopology(theLabel)
            && !(allowSavedCut
                && theDocument->CanBakeSavedCutForFaceEdit(theLabel)))) {
        return Standard_False;
    }
    const OcctGeometryRepresentation aRepresentation =
        theDocument->GeometryRepresentationForLabel(theLabel);
    return aRepresentation == OcctGeometryRepresentation::LegacyUnknown
        || aRepresentation == OcctGeometryRepresentation::BRep;
}

Standard_Boolean TransformsMatch(
    const gp_Trsf& theLeft,
    const gp_Trsf& theRight) noexcept
{
    try {
        const Standard_Real aTolerance = Precision::Confusion();
        for (Standard_Integer aRow = 1; aRow <= 3; ++aRow) {
            for (Standard_Integer aColumn = 1; aColumn <= 4; ++aColumn) {
                const Standard_Real aLeft = theLeft.Value(aRow, aColumn);
                const Standard_Real aRight = theRight.Value(aRow, aColumn);
                if (!std::isfinite(aLeft) || !std::isfinite(aRight)
                    || std::abs(aLeft - aRight) > aTolerance) {
                    return Standard_False;
                }
            }
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

//! Replacing a definition shape cannot preserve style assignments whose labels
//! target the old topology. Refuse such definitions until topology-history
//! remapping is implemented. The walk is deliberately direct because XCAF
//! subshape labels are children of their owning simple-shape definition.
Standard_Boolean HasStyledXCAFSubshape(
    const Handle(TDocStd_Document)& theDocument,
    const TDF_Label& theDefinition,
    const Standard_Size theMaximumLabels,
    const Standard_Boolean theAllowFaceMaterials = Standard_False) noexcept
{
    if (theDocument.IsNull() || theDefinition.IsNull()
        || theDefinition.Data() != theDocument->GetData()
        || theMaximumLabels == 0) {
        return Standard_True;
    }
    try {
        OCC_CATCH_SIGNALS
        const Handle(XCAFDoc_ColorTool) aColorTool =
            XCAFDoc_DocumentTool::CheckColorTool(theDocument->Main())
                ? XCAFDoc_DocumentTool::ColorTool(theDocument->Main())
                : Handle(XCAFDoc_ColorTool)();
        const Handle(XCAFDoc_LayerTool) aLayerTool =
            XCAFDoc_DocumentTool::CheckLayerTool(theDocument->Main())
                ? XCAFDoc_DocumentTool::LayerTool(theDocument->Main())
                : Handle(XCAFDoc_LayerTool)();
        Standard_Size aLabelCount = 0;
        for (TDF_ChildIterator anItem(theDefinition, Standard_False);
             anItem.More(); anItem.Next()) {
            if (++aLabelCount > theMaximumLabels) {
                return Standard_True;
            }
            const TDF_Label& aLabel = anItem.Value();
            if (!XCAFDoc_ShapeTool::IsSubShape(aLabel)) {
                continue;
            }
            TDF_LabelSequence aLayers;
            if (aLabel.IsNull()
                || (!aColorTool.IsNull()
                    && (aColorTool->IsSet(aLabel, XCAFDoc_ColorGen)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorSurf)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorCurv)
                        || !XCAFDoc_ColorTool::IsVisible(aLabel)))
                || (!XCAFDoc_VisMaterialTool::GetShapeMaterial(aLabel).IsNull()
                    // A colour put on one face (a material only) is carried by Bevel.
                    && !(theAllowFaceMaterials
                        && !XCAFDoc_ShapeTool::GetShape(aLabel).IsNull()
                        && XCAFDoc_ShapeTool::GetShape(aLabel).ShapeType() == TopAbs_FACE))
                || (!aLayerTool.IsNull()
                    && aLayerTool->GetLayers(aLabel, aLayers)
                    && !aLayers.IsEmpty())) {
                return Standard_True;
            }
        }
        return Standard_False;
    } catch (...) {
        return Standard_True;
    }
}

//! True when a face (or any sub-shape) of theDefinition carries its own look:
//! a colour, a material, or a hidden flag. Also true when the walk cannot be
//! finished, so a caller that uses it to allow a merge stays on the safe side.
Standard_Boolean HasSubshapeLook(
    const Handle(TDocStd_Document)& theDocument,
    const TDF_Label& theDefinition,
    const Standard_Size theMaximumLabels) noexcept
{
    if (theDocument.IsNull() || theDefinition.IsNull()
        || theDefinition.Data() != theDocument->GetData()
        || theMaximumLabels == 0) {
        return Standard_True;
    }
    try {
        OCC_CATCH_SIGNALS
        const Handle(XCAFDoc_ColorTool) aColorTool =
            XCAFDoc_DocumentTool::CheckColorTool(theDocument->Main())
                ? XCAFDoc_DocumentTool::ColorTool(theDocument->Main())
                : Handle(XCAFDoc_ColorTool)();
        Standard_Size aLabelCount = 0;
        for (TDF_ChildIterator anItem(theDefinition, Standard_False);
             anItem.More(); anItem.Next()) {
            if (++aLabelCount > theMaximumLabels) {
                return Standard_True;
            }
            const TDF_Label& aLabel = anItem.Value();
            if (!XCAFDoc_ShapeTool::IsSubShape(aLabel)) {
                continue;
            }
            if (aLabel.IsNull()
                || !XCAFDoc_VisMaterialTool::GetShapeMaterial(aLabel).IsNull()
                || (!aColorTool.IsNull()
                    && (aColorTool->IsSet(aLabel, XCAFDoc_ColorGen)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorSurf)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorCurv)
                        || !XCAFDoc_ColorTool::IsVisible(aLabel)))) {
                return Standard_True;
            }
        }
        return Standard_False;
    } catch (...) {
        return Standard_True;
    }
}

Standard_Boolean AccumulateBoundedTopology(
    const TopoDS_Shape& theShape,
    const Standard_Size thePerShapeLimit,
    const Standard_Size theAggregateLimit,
    Standard_Size& theAggregateCount) noexcept
{
    if (theShape.IsNull() || thePerShapeLimit == 0
        || theAggregateLimit == 0) {
        return Standard_False;
    }
    try {
        std::vector<TopoDS_Shape> aStack;
        aStack.reserve(std::min<Standard_Size>(thePerShapeLimit, 1'024));
        aStack.push_back(theShape);
        TopTools_IndexedMapOfShape aVisited;
        Standard_Size aShapeCount = 0;
        while (!aStack.empty()) {
            const TopoDS_Shape aCurrent = aStack.back();
            aStack.pop_back();
            if (aVisited.Contains(aCurrent)) {
                continue;
            }
            aVisited.Add(aCurrent);
            if (++aShapeCount > thePerShapeLimit
                || ++theAggregateCount > theAggregateLimit) {
                return Standard_False;
            }
            for (TopoDS_Iterator aChild(
                     aCurrent, Standard_True, Standard_True);
                 aChild.More(); aChild.Next()) {
                if (!aVisited.Contains(aChild.Value())) {
                    if (aStack.size() >= thePerShapeLimit
                        || aStack.size() >= theAggregateLimit) {
                        return Standard_False;
                    }
                    aStack.push_back(aChild.Value());
                }
            }
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

//! Counts occurrences, not unique TShapes. Shared/adversarial topology must
//! consume the synchronous source budget before any full map or BRepCheck.
Standard_Boolean AccumulateBoundedTopologyOccurrences(
    const TopoDS_Shape& theShape,
    const Standard_Size thePerShapeLimit,
    const Standard_Size theAggregateLimit,
    Standard_Size& theAggregateCount,
    Standard_Size& theShapeCount) noexcept
{
    theShapeCount = 0;
    if (theShape.IsNull() || thePerShapeLimit == 0
        || theAggregateLimit == 0
        || theAggregateCount > theAggregateLimit) {
        return Standard_False;
    }
    try {
        std::vector<TopoDS_Shape> aPending{theShape};
        while (!aPending.empty()) {
            const TopoDS_Shape aCurrent = aPending.back();
            aPending.pop_back();
            if (aCurrent.IsNull()
                || ++theShapeCount > thePerShapeLimit
                || ++theAggregateCount > theAggregateLimit) {
                theShapeCount = 0;
                return Standard_False;
            }
            std::vector<TopoDS_Shape> aChildren;
            for (TopoDS_Iterator aChild(
                     aCurrent, Standard_True, Standard_True);
                 aChild.More(); aChild.Next()) {
                const Standard_Size aPerShapeRemaining =
                    thePerShapeLimit - theShapeCount;
                const Standard_Size anAggregateRemaining =
                    theAggregateLimit - theAggregateCount;
                if (aPending.size() + aChildren.size() + 1U
                        > static_cast<std::size_t>(aPerShapeRemaining)
                    || aPending.size() + aChildren.size() + 1U
                        > static_cast<std::size_t>(anAggregateRemaining)) {
                    theShapeCount = 0;
                    return Standard_False;
                }
                aChildren.push_back(aChild.Value());
            }
            for (auto aChild = aChildren.rbegin();
                 aChild != aChildren.rend(); ++aChild) {
                aPending.push_back(*aChild);
            }
        }
        return theShapeCount > 0;
    } catch (...) {
        theShapeCount = 0;
        return Standard_False;
    }
}

Standard_Boolean HasOnlySolidBranches(
    const TopoDS_Shape& theShape,
    const Standard_Size theMaximumNodes,
    const Standard_Size theMaximumSolids,
    Standard_Size& theSolidCount) noexcept
{
    theSolidCount = 0;
    if (theShape.IsNull() || theMaximumNodes == 0
        || theMaximumSolids == 0) {
        return Standard_False;
    }
    try {
        std::vector<TopoDS_Shape> aStack{theShape};
        TopTools_IndexedMapOfShape aVisited;
        Standard_Size aNodeCount = 0;
        while (!aStack.empty()) {
            const TopoDS_Shape aCurrent = aStack.back();
            aStack.pop_back();
            if (aVisited.Contains(aCurrent)) {
                continue;
            }
            aVisited.Add(aCurrent);
            if (++aNodeCount > theMaximumNodes) {
                return Standard_False;
            }
            switch (aCurrent.ShapeType()) {
                case TopAbs_SOLID:
                    if (++theSolidCount > theMaximumSolids) {
                        return Standard_False;
                    }
                    break;
                case TopAbs_COMPOUND:
                case TopAbs_COMPSOLID: {
                    Standard_Boolean hasChild = Standard_False;
                    for (TopoDS_Iterator aChild(
                             aCurrent, Standard_True, Standard_True);
                         aChild.More(); aChild.Next()) {
                        hasChild = Standard_True;
                        if (aStack.size() >= theMaximumNodes) {
                            return Standard_False;
                        }
                        aStack.push_back(aChild.Value());
                    }
                    if (!hasChild) {
                        return Standard_False;
                    }
                    break;
                }
                default:
                    return Standard_False;
            }
        }
        return theSolidCount > 0;
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean IsValidSolidResult(
    const TopoDS_Shape& theShape,
    const Standard_Size theMaximumNodes,
    const Standard_Size theMaximumSolids,
    Standard_Size& theAggregateNodeCount,
    Standard_Size& theAggregateSolidCount) noexcept
{
    try {
        Standard_Size aSolidCount = 0;
        if (!AccumulateBoundedTopology(
                theShape,
                theMaximumNodes,
                theMaximumNodes,
                theAggregateNodeCount)
            || !HasOnlySolidBranches(
                theShape,
                theMaximumNodes,
                theMaximumSolids,
                aSolidCount)
            || theAggregateSolidCount > theMaximumSolids
            || aSolidCount
                > theMaximumSolids - theAggregateSolidCount) {
            return Standard_False;
        }
        BRepCheck_Analyzer anAnalyzer(theShape, Standard_True);
        if (!anAnalyzer.IsValid()) {
            return Standard_False;
        }
        theAggregateSolidCount += aSolidCount;
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

//! Proves the one canonical solid of a plain-profile bevel candidate (D81).
//! The fillet/chamfer builders legitimately return a forward COMPOUND that
//! wraps the single result solid, while the strict document replacement
//! proof requires the replacement root itself to be a SOLID. Accept a valid
//! forward SOLID unchanged. For a wrapper accept only a forward COMPOUND
//! whose entire direct child list holds exactly one occurrence and that
//! child is a valid forward solid, examined with cumulative orientation and
//! location so the kept child preserves its located geometry. Refuse null
//! or empty wrappers, multiple children (including aliases of one TShape),
//! mixed contents, reversed or invalid solids, nested or unsupported
//! wrappers and any budget overflow. The candidate must pass the bounded
//! topology walk, full BRep validity and a finite positive volume. No
//! rebuilding, sewing, healing or orientation repair is performed: removing
//! the exactly proved redundant wrapper keeps every bit of candidate
//! geometry. Read-only precedent: retained_part_boolean::AnalyticResultSolid
//! in PartBooleanBuild.hxx.
Standard_Boolean CanonicalPlainProfileBevelCandidate(
    const TopoDS_Shape& theResult,
    const Standard_Size theMaximumNodes,
    TopoDS_Shape& theCandidate) noexcept
{
    theCandidate.Nullify();
    if (theResult.IsNull() || theMaximumNodes == 0) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        TopoDS_Shape aCandidate;
        if (theResult.ShapeType() == TopAbs_SOLID) {
            if (theResult.Orientation() != TopAbs_FORWARD) {
                return Standard_False;
            }
            aCandidate = theResult;
        } else if (theResult.ShapeType() == TopAbs_COMPOUND) {
            if (theResult.Orientation() != TopAbs_FORWARD) {
                return Standard_False;
            }
            Standard_Size aChildCount = 0;
            for (TopoDS_Iterator aChild(
                     theResult, Standard_True, Standard_True);
                 aChild.More(); aChild.Next()) {
                if (++aChildCount > 1) {
                    return Standard_False;
                }
                aCandidate = aChild.Value();
            }
            if (aChildCount != 1 || aCandidate.IsNull()
                || aCandidate.ShapeType() != TopAbs_SOLID
                || aCandidate.Orientation() != TopAbs_FORWARD) {
                return Standard_False;
            }
        } else {
            return Standard_False;
        }
        Standard_Size aNodeCount = 0;
        if (!AccumulateBoundedTopology(
                aCandidate,
                theMaximumNodes,
                theMaximumNodes,
                aNodeCount)
            || !BRepCheck_Analyzer(
                aCandidate, Standard_True).IsValid()) {
            return Standard_False;
        }
        GProp_GProps aVolumeProperties;
        BRepGProp::VolumeProperties(aCandidate, aVolumeProperties);
        const Standard_Real aVolume = aVolumeProperties.Mass();
        if (!std::isfinite(aVolume) || aVolume <= 0.0) {
            return Standard_False;
        }
        theCandidate = aCandidate;
        return Standard_True;
    } catch (...) {
        theCandidate.Nullify();
        return Standard_False;
    }
}

//! The plain chamfer and fillet builders return a forward COMPOUND that wraps
//! the one result solid. Stored like that, the part's root is no longer a
//! single SOLID and the face tools (Push-pull, Shell, Split) refuse the part
//! after one Bevel. Take the one forward solid out of its wrapper, examined
//! with cumulative orientation and location as in
//! CanonicalPlainProfileBevelCandidate, so the kept child keeps its located
//! geometry; nothing is rebuilt. Anything else is returned unchanged and is
//! judged by the usual result checks.
#ifdef DEBUG
std::atomic_bool gDebugPlainResultKeepsBuilderWrapper{false};
#endif

TopoDS_Shape PlainBevelResultWithoutWrapper(const TopoDS_Shape& theResult) noexcept
{
    try {
        OCC_CATCH_SIGNALS
#ifdef DEBUG
        if (gDebugPlainResultKeepsBuilderWrapper.load()) {
            return theResult;
        }
#endif
        if (theResult.IsNull() || theResult.ShapeType() != TopAbs_COMPOUND
            || theResult.Orientation() != TopAbs_FORWARD) {
            return theResult;
        }
        TopoDS_Shape aSolid;
        Standard_Size aChildCount = 0;
        for (TopoDS_Iterator aChild(theResult, Standard_True, Standard_True);
             aChild.More(); aChild.Next()) {
            if (++aChildCount > 1) {
                return theResult;
            }
            aSolid = aChild.Value();
        }
        if (aChildCount != 1 || aSolid.IsNull()
            || aSolid.ShapeType() != TopAbs_SOLID
            || aSolid.Orientation() != TopAbs_FORWARD) {
            return theResult;
        }
        return aSolid;
    } catch (...) {
        return theResult;
    }
}

class BevelCancellationIndicator final
    : public Message_ProgressIndicator {
    DEFINE_STANDARD_RTTI_INLINE(
        BevelCancellationIndicator,
        Message_ProgressIndicator)
public:
    explicit BevelCancellationIndicator(
        std::shared_ptr<std::atomic_bool> theCancellation)
    : myCancellation(std::move(theCancellation)) {}

protected:
    Standard_Boolean UserBreak() override
    {
        return myCancellation != nullptr
            && myCancellation->load(std::memory_order_relaxed);
    }

    void Show(
        const Message_ProgressScope&,
        const Standard_Boolean) override {}

private:
    std::shared_ptr<std::atomic_bool> myCancellation;
};

//! CTO 20 Nov 12:23: a flat Bevel skips an edge that lies between two faces
//! in one plane. A flush Join leaves such seams (a side split in two flat
//! pieces); there is nothing to bevel there, and OCCT's chamfer builder
//! refused the whole Bevel on them, while the round one copes. Only the
//! chamfer is built from this list; the selection, the stored edge indices
//! and the round are unchanged. When every edge is such a seam the list is
//! returned unchanged, so the Bevel refuses exactly as before.
//! One angle for "two faces in one plane": the seam test and the merge use
//! it both, so a rotated flush part is merged exactly when it is detected
//! (Fable engine review 5: 1e-6 rad against the merge's 1e-12 refused them).
constexpr Standard_Real kFlatSeamAngularTolerance = 1.0e-6;

std::vector<TopoDS_Edge> ChamferEdgesWithoutFlatSeams(
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
        TopExp::MapShapesAndUniqueAncestors(
            theShape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
        std::vector<TopoDS_Edge> aKept;
        aKept.reserve(theEdges.size());
        for (const TopoDS_Edge& anEdge : theEdges) {
            Standard_Boolean isFlatSeam = Standard_False;
            const Standard_Integer anIndex = anEdge.IsNull()
                ? 0 : aFacesOfEdge.FindIndex(anEdge);
            if (anIndex > 0 && aFacesOfEdge(anIndex).Extent() == 2) {
                const TopoDS_Face aFirst =
                    TopoDS::Face(aFacesOfEdge(anIndex).First());
                const TopoDS_Face aSecond =
                    TopoDS::Face(aFacesOfEdge(anIndex).Last());
                const Handle(Geom_Surface) aFirstSurface =
                    BRep_Tool::Surface(aFirst);
                const Handle(Geom_Surface) aSecondSurface =
                    BRep_Tool::Surface(aSecond);
                if (!aFirst.IsSame(aSecond) && !aFirstSurface.IsNull()
                    && !aSecondSurface.IsNull()) {
                    const GeomAdaptor_Surface aFirstAdaptor(aFirstSurface);
                    const GeomAdaptor_Surface aSecondAdaptor(aSecondSurface);
                    if (aFirstAdaptor.GetType() == GeomAbs_Plane
                        && aSecondAdaptor.GetType() == GeomAbs_Plane) {
                        const gp_Pln aFirstPlane = aFirstAdaptor.Plane();
                        const gp_Pln aSecondPlane = aSecondAdaptor.Plane();
                        const Standard_Real aReach = 10.0 * std::max(
                            BRep_Tool::Tolerance(anEdge),
                            Precision::Confusion());
                        isFlatSeam = aFirstPlane.Axis().Direction().IsParallel(
                                aSecondPlane.Axis().Direction(),
                                kFlatSeamAngularTolerance)
                            && aFirstPlane.Distance(aSecondPlane.Location())
                                <= aReach;
                    }
                }
            }
            if (!isFlatSeam) {
                aKept.push_back(anEdge);
            }
        }
        return aKept.empty() ? theEdges : aKept;
    } catch (...) {
        return theEdges;
    }
}

//! The shape and edges a flat Bevel is built from. When the selection holds a
//! seam between two faces in one plane (a flush Join), skipping the seam alone
//! still leaves OCCT's chamfer builder a vertex where the seam meets bevelled
//! edges, and it refuses (20 Nov run push-pull-20261120-125311-69082). Then
//! the flat pieces are merged first (ShapeUpgrade_UnifySameDomain) and the
//! selected edges are followed into the merged solid; the seams are gone and
//! split collinear edges become one. With no seam selected, or if the merge
//! fails or loses every edge, the input is used as before.
struct ChamferInput {
    TopoDS_Shape shape;
    std::vector<TopoDS_Edge> edges;
    //! Fable engine review 7 PP1 (CTO 20 Nov 19:14): in Object mode every edge
    //! counts as selected, so the merge also removes a Split line the person
    //! drew (the engine cannot tell it from a Join seam on a plain solid).
    //! These are the flat seams the merge removed then (edges of the source
    //! shape); they are drawn back onto the bevelled solid afterwards.
    std::vector<TopoDS_Edge> seamsToRestore;
};

//! Fable engine review 5 (CTO 20 Nov 15:37): the merge is never made on a part
//! whose faces carry their own looks (theMayMerge false: a two-look flush side
//! would come out in one look), and it is used only when every selected edge
//! that is not a seam is found again in the merged solid and every merged edge
//! it is bevelled on comes only from selected edges (a piece of a split edge
//! never bevels its unselected neighbour). Otherwise the selection goes to
//! the chamfer builder unchanged, which refuses as before 6f2a87e.
ChamferInput ChamferInputWithoutFlatSeams(
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Boolean theMayMerge,
    const Standard_Boolean theIsObjectSelection = Standard_False) noexcept
{
    ChamferInput anUnchanged;
    anUnchanged.shape = theShape;
    anUnchanged.edges = theEdges;
    if (!theMayMerge) {
        return anUnchanged;
    }
    ChamferInput anInput;
    anInput.shape = theShape;
    anInput.edges = ChamferEdgesWithoutFlatSeams(theShape, theEdges);
    if (anInput.edges.size() == theEdges.size()) {
        return anInput;
    }
    try {
        OCC_CATCH_SIGNALS
        // Fable engine review 6 P2 (CTO 20 Nov 18:40): only the selected seams
        // go. Every edge the person did not select is kept, so no faces merge
        // across it (a Split line or an unselected seam stays), and so is every
        // vertex of such an edge, so it is never fused with a neighbour.
        TopTools_MapOfShape aSelected;
        for (const TopoDS_Edge& anEdge : theEdges) {
            aSelected.Add(anEdge);
        }
        TopTools_IndexedMapOfShape anOriginalEdges;
        TopExp::MapShapes(theShape, TopAbs_EDGE, anOriginalEdges);
        TopTools_MapOfShape aKeep;
        for (Standard_Integer anIndex = 1;
             anIndex <= anOriginalEdges.Extent(); ++anIndex) {
            const TopoDS_Shape& anOriginal = anOriginalEdges(anIndex);
            if (aSelected.Contains(anOriginal)) {
                continue;
            }
            aKeep.Add(anOriginal);
            for (TopExp_Explorer aVertex(anOriginal, TopAbs_VERTEX);
                 aVertex.More(); aVertex.Next()) {
                aKeep.Add(aVertex.Current());
            }
        }
        ShapeUpgrade_UnifySameDomain aUnify(
            theShape, Standard_True, Standard_True, Standard_False);
        aUnify.AllowInternalEdges(Standard_False);
        aUnify.SetAngularTolerance(kFlatSeamAngularTolerance);
        aUnify.KeepShapes(aKeep);
        KeepPeriodicFaceEdges(aUnify, theShape);
        aUnify.Build();
        const TopoDS_Shape aMerged = aUnify.Shape();
        if (aMerged.IsNull()
            || !BRepCheck_Analyzer(aMerged, Standard_True).IsValid()) {
            return anInput;
        }
        // Fable engine review 6 P3: the merge only removes seams, so the solid
        // must hold the same volume; anything else and the merge is not used.
        {
            GProp_GProps aBefore;
            GProp_GProps anAfter;
            BRepGProp::VolumeProperties(theShape, aBefore);
            BRepGProp::VolumeProperties(aMerged, anAfter);
            const Standard_Real aSource = std::abs(aBefore.Mass());
            if (!(aSource > 0.0)
                || !(std::abs(std::abs(anAfter.Mass()) - aSource)
                     <= 1.0e-9 * aSource)) {
                return anInput;
            }
        }
        TopTools_IndexedMapOfShape aMergedEdges;
        TopExp::MapShapes(aMerged, TopAbs_EDGE, aMergedEdges);
        const Handle(BRepTools_History) aHistory = aUnify.History();
        if (aHistory.IsNull()) {
            return anUnchanged;
        }
        // Where each edge of the part goes in the merged solid (itself when
        // the merge left it alone); empty when it was merged away.
        const auto anImages = [&](const TopoDS_Shape& theEdge) {
            std::vector<TopoDS_Shape> aFound;
            if (aHistory->IsRemoved(theEdge)) {
                return aFound;
            }
            TopTools_ListOfShape aNow = aHistory->Modified(theEdge);
            if (aNow.IsEmpty()) {
                aNow.Append(theEdge);
            }
            for (TopTools_ListIteratorOfListOfShape anIt(aNow);
                 anIt.More(); anIt.Next()) {
                if (!anIt.Value().IsNull()
                    && anIt.Value().ShapeType() == TopAbs_EDGE
                    && aMergedEdges.FindIndex(anIt.Value()) > 0) {
                    aFound.push_back(aMergedEdges(
                        aMergedEdges.FindIndex(anIt.Value())));
                }
            }
            return aFound;
        };
        TopTools_MapOfShape aSeen;
        std::vector<TopoDS_Edge> aMapped;
        for (const TopoDS_Edge& anEdge : anInput.edges) {
            const std::vector<TopoDS_Shape> aNow = anImages(anEdge);
            if (aNow.empty()) {
                // A selected edge lost in the merge: refuse, never drop it.
                return anUnchanged;
            }
            for (const TopoDS_Shape& anImage : aNow) {
                if (aSeen.Add(anImage)) {
                    aMapped.push_back(TopoDS::Edge(anImage));
                }
            }
        }
        // Bevel what was selected: a merged edge that also grew out of an
        // edge the person did not select (one piece of a split edge chosen
        // in Edge mode) would bevel the unselected piece too. With every
        // unselected edge and its vertices kept this cannot happen any more;
        // the test stays as a guard on the kernel's history.
        for (Standard_Integer anIndex = 1;
             anIndex <= anOriginalEdges.Extent(); ++anIndex) {
            const TopoDS_Shape& anOriginal = anOriginalEdges(anIndex);
            if (aSelected.Contains(anOriginal)) {
                continue;
            }
            for (const TopoDS_Shape& anImage : anImages(anOriginal)) {
                if (aSeen.Contains(anImage)) {
                    return anUnchanged;
                }
            }
        }
        if (aMapped.empty()) {
            return anUnchanged;
        }
        ChamferInput aMergedInput;
        aMergedInput.shape = aMerged;
        aMergedInput.edges = std::move(aMapped);
        if (aKeep.IsEmpty() || theIsObjectSelection) {
            // Every edge selected, or the part picked in Object mode (review 9
            // PP9: a cone's tip or a sphere's pole is never selected, so
            // "every edge" alone missed them): the seams merged away are
            // given back after the Bevel, so a Split line is kept (PP1).
            TopTools_MapOfShape aBevelled;
            for (const TopoDS_Edge& anEdge : anInput.edges) {
                aBevelled.Add(anEdge);
            }
            std::vector<TopoDS_Edge> aRemoved;
            for (const TopoDS_Edge& anEdge : theEdges) {
                if (!aBevelled.Contains(anEdge)) {
                    aRemoved.push_back(anEdge);
                }
            }
            // Fable engine review 9 PP5: only a Split line is drawn back. A
            // Join seam (a closed ring: every corner met by two seam ends) is
            // not drawn before the Bevel, so it stays merged after it; drawn
            // back, its pieces would stop at the bevel faces and show. Same
            // peel as the drawing rule (OcctSceneSnapshotBuilder.mm, closed
            // seams): dead ends are peeled until none is left; what is peeled
            // is a Split line (or hangs off one) and is given back.
            TopTools_IndexedMapOfShape aCorners;
            std::vector<std::pair<Standard_Integer, Standard_Integer>> anEnds;
            anEnds.reserve(aRemoved.size());
            for (const TopoDS_Edge& aSeam : aRemoved) {
                TopoDS_Vertex aFirst;
                TopoDS_Vertex aLast;
                TopExp::Vertices(aSeam, aFirst, aLast);
                anEnds.emplace_back(aFirst.IsNull() ? 0 : aCorners.Add(aFirst),
                                    aLast.IsNull() ? 0 : aCorners.Add(aLast));
            }
            std::vector<int> aSeamEnds(
                static_cast<std::size_t>(aCorners.Extent()) + 1, 0);
            for (const auto& anEnd : anEnds) {
                ++aSeamEnds[static_cast<std::size_t>(anEnd.first)];
                ++aSeamEnds[static_cast<std::size_t>(anEnd.second)];
            }
            std::vector<bool> aClosed(aRemoved.size(), true);
            for (bool aPeeled = true; aPeeled;) {
                aPeeled = false;
                for (std::size_t anIndex = 0; anIndex < aRemoved.size(); ++anIndex) {
                    const auto& anEnd = anEnds[anIndex];
                    if (!aClosed[anIndex]
                        || (anEnd.first > 0 && anEnd.second > 0
                            && aSeamEnds[static_cast<std::size_t>(anEnd.first)] >= 2
                            && aSeamEnds[static_cast<std::size_t>(anEnd.second)] >= 2)) {
                        continue;
                    }
                    aClosed[anIndex] = false;
                    --aSeamEnds[static_cast<std::size_t>(anEnd.first)];
                    --aSeamEnds[static_cast<std::size_t>(anEnd.second)];
                    aPeeled = true;
                }
            }
            for (std::size_t anIndex = 0; anIndex < aRemoved.size(); ++anIndex) {
                if (!aClosed[anIndex]) {
                    aMergedInput.seamsToRestore.push_back(aRemoved[anIndex]);
                }
            }
        }
        return aMergedInput;
    } catch (...) {
        return anInput;
    }
}

//! Fable engine review 7 PP1 (CTO 20 Nov 19:14): a Split line the person drew
//! never vanishes silently. Each seam the Object-mode merge removed is drawn
//! back onto the bevelled solid (BRepAlgoAPI_Splitter with the seam's own
//! edge as the tool: the face it lies in is split along it again, trimmed to
//! the bevelled face). A seam is given back only when the result is still one
//! valid solid of the same volume (1e-9) with one face more and no loose edge
//! inside a face; otherwise that seam stays merged (a Join seam that would end
//! inside a face, for example) and the bevelled solid is kept as it was.
TopoDS_Shape BevelledWithFlatSeamsRestored(
    const TopoDS_Shape& theBevelled,
    const std::vector<TopoDS_Edge>& theSeams,
    const std::shared_ptr<std::atomic_bool>& theCancellation = nullptr) noexcept
{
    // Review 9 PP12: a preview the slider has already left stops trying.
    const auto aCancelled = [&theCancellation]() {
        return theCancellation != nullptr
            && theCancellation->load(std::memory_order_relaxed);
    };
    constexpr std::size_t kMaximumSeamsToRestore = 32;
    if (theBevelled.IsNull() || theSeams.empty()
        || theSeams.size() > kMaximumSeamsToRestore) {
        return theBevelled;
    }
    try {
        OCC_CATCH_SIGNALS
        const auto aVolumeOf = [](const TopoDS_Shape& theShape) {
            GProp_GProps aProperties;
            BRepGProp::VolumeProperties(theShape, aProperties);
            return std::abs(aProperties.Mass());
        };
        const auto aFaceCountOf = [](const TopoDS_Shape& theShape) {
            TopTools_IndexedMapOfShape aFaces;
            TopExp::MapShapes(theShape, TopAbs_FACE, aFaces);
            return aFaces.Extent();
        };
        const Standard_Real aVolume = aVolumeOf(theBevelled);
        if (!(aVolume > 0.0)) {
            return theBevelled;
        }
        // One try: theStart split by theTools. The split solid, or a null
        // shape when it is not one valid solid of the same volume with more
        // faces and no loose edge.
        const auto aSplitWith = [&](const TopoDS_Shape& theStart,
                                    const Standard_Integer theFacesBefore,
                                    const TopTools_ListOfShape& theTools) -> TopoDS_Shape {
            TopTools_ListOfShape anArguments;
            anArguments.Append(theStart);
            BRepAlgoAPI_Splitter aSplitter;
            aSplitter.SetArguments(anArguments);
            aSplitter.SetTools(theTools);
            aSplitter.SetRunParallel(Standard_False);
            // Review 9 PP12: a skipped try must not leave raised tolerances
            // on the solid that is kept.
            aSplitter.SetNonDestructive(Standard_True);
            aSplitter.Build();
            if (!aSplitter.IsDone() || aSplitter.HasErrors()) {
                return TopoDS_Shape();
            }
            TopoDS_Shape aSolid;
            Standard_Integer aSolids = 0;
            for (TopExp_Explorer anIt(aSplitter.Shape(), TopAbs_SOLID);
                 anIt.More(); anIt.Next()) {
                aSolid = anIt.Current();
                ++aSolids;
            }
            if (aSolids != 1 || aSolid.IsNull()) {
                return TopoDS_Shape();
            }
            Standard_Boolean hasLooseEdge = Standard_False;
            for (TopExp_Explorer aFace(aSolid, TopAbs_FACE);
                 aFace.More() && !hasLooseEdge; aFace.Next()) {
                for (TopExp_Explorer anEdge(aFace.Current(), TopAbs_EDGE);
                     anEdge.More(); anEdge.Next()) {
                    const TopAbs_Orientation anOrientation =
                        anEdge.Current().Orientation();
                    if (anOrientation == TopAbs_INTERNAL
                        || anOrientation == TopAbs_EXTERNAL) {
                        hasLooseEdge = Standard_True;
                        break;
                    }
                }
            }
            // Fable engine review 9 PP6: an edge the split left inside the
            // solid (a seam ending on an inner corner the bevel filled) is
            // made INTERNAL for the solid, not for a face, so the face walk
            // above does not see it. Refuse that split: the solid holds only
            // shells of faces, and every edge is owned by two faces (one for
            // the seam of a closed face; a degenerated pole edge is fine).
            for (TopoDS_Iterator aChild(aSolid); aChild.More() && !hasLooseEdge;
                 aChild.Next()) {
                if (aChild.Value().ShapeType() != TopAbs_SHELL) {
                    hasLooseEdge = Standard_True;
                    break;
                }
                for (TopoDS_Iterator aShellChild(aChild.Value());
                     aShellChild.More(); aShellChild.Next()) {
                    if (aShellChild.Value().ShapeType() != TopAbs_FACE) {
                        hasLooseEdge = Standard_True;
                        break;
                    }
                }
            }
            if (!hasLooseEdge) {
                TopTools_IndexedDataMapOfShapeListOfShape anEdgeFaces;
                TopExp::MapShapesAndUniqueAncestors(
                    aSolid, TopAbs_EDGE, TopAbs_FACE, anEdgeFaces);
                for (Standard_Integer anIndex = 1;
                     anIndex <= anEdgeFaces.Extent() && !hasLooseEdge; ++anIndex) {
                    const TopoDS_Edge& anEdge =
                        TopoDS::Edge(anEdgeFaces.FindKey(anIndex));
                    if (BRep_Tool::Degenerated(anEdge)) {
                        continue;
                    }
                    const TopTools_ListOfShape& anOwners =
                        anEdgeFaces.FindFromIndex(anIndex);
                    if (anOwners.Extent() == 2
                        || (anOwners.Extent() == 1
                            && BRep_Tool::IsClosed(
                                anEdge, TopoDS::Face(anOwners.First())))) {
                        continue;
                    }
                    hasLooseEdge = Standard_True;
                }
            }
            // "More faces", not "one face more": a seam that crosses a face
            // twice may add two (review 9 PP12).
            const Standard_Integer aSplitFaces = aFaceCountOf(aSolid);
            if (hasLooseEdge || aSplitFaces <= theFacesBefore
                || !BRepCheck_Analyzer(aSolid, Standard_True).IsValid()
                || !(std::abs(aVolumeOf(aSolid) - aVolume)
                     <= 1.0e-9 * aVolume)) {
                return TopoDS_Shape();
            }
            return aSolid;
        };
        TopoDS_Shape aCurrent = theBevelled;
        Standard_Integer aFaces = aFaceCountOf(aCurrent);
        // Fable engine review 9 PP7: Split lines that meet (a T) are stored
        // as pieces that each end at the meeting point; alone, no piece can
        // split its face. Together they close, so every seam is tried in one
        // Splitter call first; one at a time only if that is refused.
        TopTools_ListOfShape anAllSeams;
        for (const TopoDS_Edge& aSeam : theSeams) {
            if (!aSeam.IsNull()) {
                anAllSeams.Append(aSeam);
            }
        }
        if (anAllSeams.Extent() > 1 && !aCancelled()) {
            const TopoDS_Shape aTogether = aSplitWith(aCurrent, aFaces, anAllSeams);
            if (!aTogether.IsNull()) {
                return aTogether;
            }
        }
        for (const TopoDS_Edge& aSeam : theSeams) {
            if (aCancelled()) {
                break;
            }
            if (aSeam.IsNull()) {
                continue;
            }
            TopTools_ListOfShape aTools;
            aTools.Append(aSeam);
            const TopoDS_Shape aSolid = aSplitWith(aCurrent, aFaces, aTools);
            if (aSolid.IsNull()) {
                continue;
            }
            aCurrent = aSolid;
            aFaces = aFaceCountOf(aSolid);
        }
        return aCurrent;
    } catch (...) {
        return theBevelled;
    }
}

//! Fix list A1, the lid (Fable diagnosis 30 Nov, N/OWNERS/base/
//! FABLE-LID-DIAGNOSIS-20261130.md; first written as 877363fd, taken out in
//! dcb7c2be until a general result check existed, CTO 30 Nov 22:08): a round
//! whose landing line falls exactly on the smooth border where its support
//! face runs on into the next face. On the 50 mm lid rounded 0.8 with a 0.6 mm
//! inset, Bevel 0.2 on the two arcs of the inset wall lands exactly where the
//! rim round meets the flat top (24.4 - 0.2 = 25 - 0.8). OCCT starts a round
//! only where its first section lies strictly inside both faces
//! (ChFi3d_Builder::StartSol); on a border the point is ON, never IN, so
//! exactly that size is refused while a hair less starts. After such a refusal
//! (fillet_failure::IsClearanceRefusal) the same edges are built once more a
//! hair smaller: by 1/256 of the radius, at least 0.001 stored units and at
//! most a fiftieth of the step the HintLine names (0.002 mm on a 0.1 mm step,
//! so the size reads the same to two decimals). Called only after the builder
//! has refused, so a round that builds today is never touched. The result is
//! kept only when HairRoundIsPlausible says so; otherwise null and the old
//! refusal stands.
//!
//! HairRoundIsPlausible, the general result check the CTO asked for (30 Nov
//! 22:08 point 1). Every test must hold, else the retry is thrown away:
//! (a) one valid solid (BRepCheck), counted with the caller's limits;
//! (b) inside the old solid's bounds on every axis (allowance radius/100: a
//!     round removes or fills along an edge, it never pushes a side out);
//! (c) the volume goes down: the retry is only for rounds on outside edges;
//!     a round on an inside edge adds material and is not retried;
//! (d) what it removes is at most 2.5 x r^2 x the total length of the rounded
//!     edges. Why 2.5: a round of radius r on an outside edge whose faces meet
//!     at angle a removes (cot(a/2) - (pi - a)/2) x r^2 per unit length:
//!     0.21 r^2 at 90 degrees, 1.24 r^2 at 45, 2.42 r^2 at 30. So the band
//!     covers every edge down to 30 degrees, plus the corner patches, which
//!     are smaller still. A whole-part round takes every edge of the part:
//!     on the 50 mm lid that is about 239 mm, so the band there is about
//!     23.7 mm3 (CTO 22:14 14 Dec; not 3.8, which counted the inset's two
//!     arcs only). The seam lid's retry result is thrown away on the bounds
//!     (b) before this is reached, so its volume was never measured here;
//! (e) the same face count class: at least the old count minus the rounded
//!     edges (a round may swallow the thin strip it lands on) and at most the
//!     old count plus three per rounded edge (its round and two corner
//!     patches).
//! Test (b) of HairRoundIsPlausible, also the guard on the direct round
//! build (CTO 23:09 14 Dec, pass 23:05 item 3): a round never pushes a side of
//! its part out. True when the result lies inside the source's bounds on every
//! axis, with an allowance of theRadius / 100 + Precision::Confusion(). On the
//! exact rounded lid (the inset's flat side on the cylinder's seam) the kernel
//! replaces the flat top and bottom with corner fillers that stand 0.0172 mm
//! out at 0.19 and 0.0044 mm at 0.15 (BENCHMARK-FINDINGS 14 Dec 23:50); such a
//! part is refused instead of kept.
Standard_Boolean RoundStaysInsideItsPart(
    const TopoDS_Shape& theSource,
    const TopoDS_Shape& theResult,
    const Standard_Real theRadius) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theSource.IsNull() || theResult.IsNull() || !(theRadius > 0.0)) {
            return Standard_False;
        }
        Bnd_Box aSourceBounds;
        Bnd_Box aResultBounds;
        BRepBndLib::AddOptimal(theSource, aSourceBounds,
            Standard_False, Standard_False);
        BRepBndLib::AddOptimal(theResult, aResultBounds,
            Standard_False, Standard_False);
        if (aSourceBounds.IsVoid() || aResultBounds.IsVoid()) {
            return Standard_False;
        }
        Standard_Real aS[6];
        Standard_Real aR[6];
        aSourceBounds.Get(aS[0], aS[1], aS[2], aS[3], aS[4], aS[5]);
        aResultBounds.Get(aR[0], aR[1], aR[2], aR[3], aR[4], aR[5]);
        const Standard_Real aGrowth = theRadius / 100.0 + Precision::Confusion();
        for (int anAxis = 0; anAxis < 3; ++anAxis) {
            if (aR[anAxis] < aS[anAxis] - aGrowth
                || aR[anAxis + 3] > aS[anAxis + 3] + aGrowth) {
#ifdef DEBUG
                std::fprintf(stderr,
                    "BEVELBOUNDS thrown away: axis %d grows %.6g / %.6g (allowance %.6g)\n",
                    anAxis, aS[anAxis] - aR[anAxis],
                    aR[anAxis + 3] - aS[anAxis + 3], aGrowth);
#endif
                return Standard_False;
            }
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean HairRoundIsPlausible(
    const TopoDS_Shape& theSource,
    const TopoDS_Shape& theResult,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Real theRadius) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theSource.IsNull() || theResult.IsNull() || theEdges.empty()
            || !(theRadius > 0.0) || theResult.IsSame(theSource)) {
            return Standard_False;
        }
        if (!RoundStaysInsideItsPart(theSource, theResult, theRadius)) {
#ifdef DEBUG
            std::fprintf(stderr, "BEVELHAIR thrown away (b) bounds\n");
#endif
            return Standard_False;
        }
        GProp_GProps aSourceProps;
        GProp_GProps aResultProps;
        BRepGProp::VolumeProperties(theSource, aSourceProps);
        BRepGProp::VolumeProperties(theResult, aResultProps);
        const Standard_Real aRemoved = aSourceProps.Mass() - aResultProps.Mass();
        Standard_Real aLength = 0.0;
        for (const TopoDS_Edge& anEdge : theEdges) {
            GProp_GProps anEdgeProps;
            BRepGProp::LinearProperties(anEdge, anEdgeProps);
            aLength += anEdgeProps.Mass();
        }
        const Standard_Real aBand = 2.5 * theRadius * theRadius * aLength;
        if (!std::isfinite(aRemoved) || !std::isfinite(aBand)
            || !(aRemoved > 0.0) || aRemoved > aBand) {
#ifdef DEBUG
            std::fprintf(stderr,
                "BEVELHAIR thrown away (c/d) volume: removed %.6g, band 0..%.6g (edges %.6g long)\n",
                aRemoved, aBand, aLength);
#endif
            return Standard_False;
        }
        TopTools_IndexedMapOfShape aSourceFaces;
        TopTools_IndexedMapOfShape aResultFaces;
        TopExp::MapShapes(theSource, TopAbs_FACE, aSourceFaces);
        TopExp::MapShapes(theResult, TopAbs_FACE, aResultFaces);
        const Standard_Integer anEdgeCount =
            static_cast<Standard_Integer>(theEdges.size());
        if (aResultFaces.Extent() < aSourceFaces.Extent() - anEdgeCount
            || aResultFaces.Extent()
                > aSourceFaces.Extent() + 3 * anEdgeCount) {
#ifdef DEBUG
            std::fprintf(stderr,
                "BEVELHAIR thrown away (e) faces: %d -> %d for %d edges\n",
                aSourceFaces.Extent(), aResultFaces.Extent(), anEdgeCount);
#endif
            return Standard_False;
        }
#ifdef DEBUG
        std::fprintf(stderr,
            "BEVELHAIR kept: removed %.6g (band %.6g), faces %d -> %d\n",
            aRemoved, aBand, aSourceFaces.Extent(), aResultFaces.Extent());
#endif
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

#ifdef DEBUG
//! CTO 22:14 14 Dec step 2 (proof of the exact-lid cause, no repair): every
//! face of a round's result with its box, surface kind (GeomAbs_SurfaceType),
//! UV range and the picked edge it was made from (-1 = an old face or a corner
//! patch), plus BRepCheck and the volume removed. Debug builds only.
// Debug only: the box of a face's (or a shape's) fine mesh points, which lie
// on the surface, so it never reads larger than the shape really is. A bounds
// growth that shows in the exact box but not here is a loose box, not a bump.
Standard_Boolean DebugMeshPointBox(const TopoDS_Shape& theMeshed, Standard_Real theBox[6]) noexcept
{
    Standard_Boolean aAny = Standard_False;
    for (TopExp_Explorer anExp(theMeshed, TopAbs_FACE); anExp.More(); anExp.Next()) {
        TopLoc_Location aLocation;
        const Handle(Poly_Triangulation) aMesh =
            BRep_Tool::Triangulation(TopoDS::Face(anExp.Current()), aLocation);
        if (aMesh.IsNull()) {
            continue;
        }
        for (Standard_Integer i = 1; i <= aMesh->NbNodes(); ++i) {
            const gp_Pnt aPoint = aMesh->Node(i).Transformed(aLocation.Transformation());
            const Standard_Real c[3] = {aPoint.X(), aPoint.Y(), aPoint.Z()};
            for (int a = 0; a < 3; ++a) {
                if (!aAny || c[a] < theBox[a]) theBox[a] = c[a];
                if (!aAny || c[a] > theBox[a + 3]) theBox[a + 3] = c[a];
            }
            aAny = Standard_True;
        }
    }
    return aAny;
}

// Debug only (CTO 07:15 15 Dec): for every round result, the growth per axis
// of the exact box and of the mesh points (a mesh as fine as the display's:
// 0.001 of the part's size, at least 0.005 mm, 0.2 rad), each with its time,
// so a guard on the mesh points can be judged on every Bevel check.
void DebugPrintMeshGuardReading(const TopoDS_Shape& theSource,
    const TopoDS_Shape& theResult, const Standard_Real theRadius,
    const std::size_t theEdgeCount) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theSource.IsNull() || theResult.IsNull()) {
            return;
        }
        const auto anExactStart = std::chrono::steady_clock::now();
        Bnd_Box aSourceBox;
        Bnd_Box aResultBox;
        BRepBndLib::AddOptimal(theSource, aSourceBox, Standard_False, Standard_False);
        BRepBndLib::AddOptimal(theResult, aResultBox, Standard_False, Standard_False);
        const long long anExactUs = static_cast<long long>(std::chrono::duration_cast<
            std::chrono::microseconds>(std::chrono::steady_clock::now() - anExactStart).count());
        if (aSourceBox.IsVoid() || aResultBox.IsVoid()) {
            return;
        }
        Standard_Real s6[6];
        Standard_Real r6[6];
        aSourceBox.Get(s6[0], s6[1], s6[2], s6[3], s6[4], s6[5]);
        aResultBox.Get(r6[0], r6[1], r6[2], r6[3], r6[4], r6[5]);
        const auto aMeshStart = std::chrono::steady_clock::now();
        const Standard_Real aSize = std::sqrt(aResultBox.SquareExtent());
        const Standard_Real aDeflection = std::max(0.001 * aSize, 0.005);
        const TopoDS_Shape aMeshed =
            BRepBuilderAPI_Copy(theResult, Standard_True, Standard_False).Shape();
        BRepMesh_IncrementalMesh aMesher(aMeshed, aDeflection, Standard_False, 0.2, Standard_False);
        Standard_Real m6[6] = {0, 0, 0, 0, 0, 0};
        const Standard_Boolean aHasPoints = DebugMeshPointBox(aMeshed, m6);
        const long long aMeshUs = static_cast<long long>(std::chrono::duration_cast<
            std::chrono::microseconds>(std::chrono::steady_clock::now() - aMeshStart).count());
        std::fprintf(stderr,
            "BEVELMESH r=%.6g edges=%zu allowance=%.6g exact=[%.6g %.6g %.6g %.6g %.6g %.6g] exactus=%lld "
            "mesh=[%.6g %.6g %.6g %.6g %.6g %.6g] points=%d deflection=%.4g meshus=%lld\n",
            theRadius, theEdgeCount, theRadius / 100.0,
            s6[0] - r6[0], s6[1] - r6[1], s6[2] - r6[2], r6[3] - s6[3], r6[4] - s6[4], r6[5] - s6[5],
            anExactUs,
            s6[0] - m6[0], s6[1] - m6[1], s6[2] - m6[2], m6[3] - s6[3], m6[4] - s6[4], m6[5] - s6[5],
            aHasPoints ? 1 : 0, aDeflection, aMeshUs);
    } catch (...) {
    }
}

void DebugPrintBoundsGrowth(const char* theTag, const TopoDS_Shape& theSource,
    const TopoDS_Shape& theResult) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theResult.IsNull()) {
            std::fprintf(stderr, "BEVELTOGETHER %s does not build\n", theTag);
            return;
        }
        Bnd_Box aSourceBox;
        Bnd_Box aResultBox;
        BRepBndLib::AddOptimal(theSource, aSourceBox, Standard_False, Standard_False);
        BRepBndLib::AddOptimal(theResult, aResultBox, Standard_False, Standard_False);
        Standard_Real s6[6] = {0, 0, 0, 0, 0, 0};
        Standard_Real r6[6] = {0, 0, 0, 0, 0, 0};
        if (!aSourceBox.IsVoid()) aSourceBox.Get(s6[0], s6[1], s6[2], s6[3], s6[4], s6[5]);
        if (!aResultBox.IsVoid()) aResultBox.Get(r6[0], r6[1], r6[2], r6[3], r6[4], r6[5]);
        GProp_GProps aBefore;
        GProp_GProps anAfter;
        BRepGProp::VolumeProperties(theSource, aBefore);
        BRepGProp::VolumeProperties(theResult, anAfter);
        BRepCheck_Analyzer aCheck(theResult, Standard_True);
        std::fprintf(stderr,
            "BEVELTOGETHER %s builds valid=%d removed=%.9g growth low=[%.6g %.6g %.6g] high=[%.6g %.6g %.6g]\n",
            theTag, aCheck.IsValid() ? 1 : 0, aBefore.Mass() - anAfter.Mass(),
            s6[0] - r6[0], s6[1] - r6[1], s6[2] - r6[2],
            r6[3] - s6[3], r6[4] - s6[4], r6[5] - s6[5]);
    } catch (...) {
    }
}

#endif
// The seam trigger and the split below are not Debug-only: they were inside the Debug block above, so a Release
// build (the App Store configuration) did not compile (release compile boolean dde7d8b73, 16 Dec). Debug builds are
// unchanged.
// SEAM-REPAIR-NOTE choice A (CTO 15:52 15 Dec), the trigger: a face closed in U (a cylinder, cone or revolved
// side) where another edge of the same face lies on its seam line (its 2D curve sits at the seam's U along its whole
// length). That is the A1 lid and the reach builds whose flat side ends exactly on the seam; a round there makes
// the kernel cover the corner with patches (lid 0.15-0.199) or refuses (box cut / Join on the seam). Returns the
// number of such faces.
Standard_Integer FacesWithAnEdgeOnTheSeam(const TopoDS_Shape& theShape,
    TopTools_IndexedMapOfShape* theFaces = nullptr) noexcept
{
    Standard_Integer aCount = 0;
    try {
        OCC_CATCH_SIGNALS
        TopTools_IndexedMapOfShape aFaces;
        TopExp::MapShapes(theShape, TopAbs_FACE, aFaces);
        for (Standard_Integer i = 1; i <= aFaces.Extent(); ++i) {
            const TopoDS_Face& aFace = TopoDS::Face(aFaces(i));
            BRepAdaptor_Surface anAdaptor(aFace, Standard_False);
            if (!anAdaptor.IsUPeriodic()) {
                continue;
            }
            const Standard_Real aPeriod = anAdaptor.UPeriod();
            Standard_Boolean aHasSeam = Standard_False;
            Standard_Real aSeamU = 0.0;
            for (TopExp_Explorer e(aFace, TopAbs_EDGE); e.More() && !aHasSeam; e.Next()) {
                const TopoDS_Edge& anEdge = TopoDS::Edge(e.Current());
                if (!BRep_Tool::IsClosed(anEdge, aFace) || BRep_Tool::Degenerated(anEdge)) {
                    continue;
                }
                Standard_Real f = 0.0, l = 0.0;
                const Handle(Geom2d_Curve) aPC = BRep_Tool::CurveOnSurface(anEdge, aFace, f, l);
                if (!aPC.IsNull()) {
                    aSeamU = aPC->Value(0.5 * (f + l)).X();
                    aHasSeam = Standard_True;
                }
            }
            if (!aHasSeam) {
                continue;
            }
            for (TopExp_Explorer e(aFace, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge& anEdge = TopoDS::Edge(e.Current());
                if (BRep_Tool::IsClosed(anEdge, aFace) || BRep_Tool::Degenerated(anEdge)) {
                    continue;
                }
                Standard_Real f = 0.0, l = 0.0;
                const Handle(Geom2d_Curve) aPC = BRep_Tool::CurveOnSurface(anEdge, aFace, f, l);
                if (aPC.IsNull()) {
                    continue;
                }
                Standard_Boolean anOnSeam = Standard_True;
                for (const Standard_Real t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
                    const Standard_Real u = aPC->Value(f + t * (l - f)).X();
                    const Standard_Real d = std::remainder(u - aSeamU, aPeriod);
                    if (std::abs(d) > 1.0e-6) {
                        anOnSeam = Standard_False;
                        break;
                    }
                }
                if (anOnSeam) {
                    ++aCount;
                    if (theFaces != nullptr) {
                        theFaces->Add(aFace);
                    }
                    break;
                }
            }
        }
    } catch (...) {
    }
    return aCount;
}

// Follow-up 4a: ShapeDivideClosed's own face tool, but it cuts only a face lying on one of `surfaces`.
class SplitOnlyTriggeredFaces : public ShapeUpgrade_ClosedFaceDivide
{
public:
    std::vector<std::pair<Handle(Geom_Surface), TopLoc_Location>> surfaces;
    Standard_Boolean SplitSurface(const Standard_Real theArea = 0.) Standard_OVERRIDE
    {
        TopLoc_Location aLoc;
        const Handle(Geom_Surface) aSurface = BRep_Tool::Surface(myFace, aLoc);
        for (const auto& [aTarget, aTargetLoc] : surfaces) {
            if (aSurface == aTarget && aLoc.IsEqual(aTargetLoc)) {
                return ShapeUpgrade_ClosedFaceDivide::SplitSurface(theArea);
            }
        }
        return Standard_False;
    }
};

// Choice A, the repair: split each closed face the trigger found (follow-up 4a: only those) of
// the worker's private copy in two, so no seam meets the flat side, and give back the copy with the picked edges
// mapped onto it. No merge afterwards (OCCT 7.8 can loop merging two patches of one round face; see
// PeriodicFaceEdgeGuard.hxx), so the rounded part keeps one more face per split face.
Standard_Boolean SplitClosedFacesForRound(const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges, TopoDS_Shape& theSplit,
    std::vector<TopoDS_Edge>& theSplitEdges) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        ShapeUpgrade_ShapeDivideClosed aDivide(theShape);
        aDivide.SetNbSplitPoints(1);
        // FABLE-REVIEW follow-up 4a (CTO 08:00 16 Dec): ShapeDivideClosed cut EVERY closed face of the part (a
        // hole's wall far from the round came out as two faces). Only the faces the trigger found are cut now; a
        // face is told by its surface and placement (the divide rebuilds a face whose edges an earlier cut split).
        TopTools_IndexedMapOfShape aTriggered;
        FacesWithAnEdgeOnTheSeam(theShape, &aTriggered);
        Standard_Boolean aSplitAll = Standard_False;
#ifdef DEBUG
        aSplitAll = std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM_SPLIT_ALL") != nullptr;
#endif
        if (!aSplitAll) {
            Handle(SplitOnlyTriggeredFaces) aTool = new SplitOnlyTriggeredFaces();
            aTool->SetNbSplitPoints(1);
            // As the stock tool (ShapeUpgrade_ShapeDivideClosed::SetNbSplitPoints): no splitting of wires, so the
            // only difference from the old split is which faces are cut (FABLE-REVIEW-0cfd898c follow-up 2).
            aTool->SetWireDivideTool(Handle(ShapeUpgrade_WireDivide)());
            for (Standard_Integer i = 1; i <= aTriggered.Extent(); ++i) {
                TopLoc_Location aLoc;
                aTool->surfaces.emplace_back(BRep_Tool::Surface(TopoDS::Face(aTriggered(i)), aLoc), aLoc);
            }
            aDivide.SetSplitFaceTool(aTool);
        }
        if (!aDivide.Perform()) {
            return Standard_False;
        }
        theSplit = aDivide.Result();
        const Handle(ShapeBuild_ReShape) aContext = aDivide.GetContext();
        theSplitEdges.clear();
#ifdef DEBUG
        // Follow-up 4a reading (CTO 08:00 16 Dec): which faces of the part the split cut, and into how many.
        {
            TopTools_IndexedMapOfShape aWholeFaces;
            TopExp::MapShapes(theShape, TopAbs_FACE, aWholeFaces);
            for (Standard_Integer i = 1; i <= aWholeFaces.Extent(); ++i) {
                const TopoDS_Shape anImage = aContext.IsNull() ? aWholeFaces(i) : aContext->Value(aWholeFaces(i));
                Standard_Integer aPieces = 0;
                for (TopExp_Explorer f(anImage, TopAbs_FACE); f.More(); f.Next()) ++aPieces;
                const BRepAdaptor_Surface aSurface(TopoDS::Face(aWholeFaces(i)), Standard_False);
                Bnd_Box aBox; BRepBndLib::Add(aWholeFaces(i), aBox);
                Standard_Real x0, y0, z0, x1, y1, z1; aBox.Get(x0, y0, z0, x1, y1, z1);
                std::fprintf(stderr, "BEVELSEAM face %d type=%d uclosed=%d vclosed=%d pieces=%d box [%.3f %.3f %.3f]"
                    "..[%.3f %.3f %.3f]\n", i, static_cast<int>(aSurface.GetType()), aSurface.IsUClosed() ? 1 : 0,
                    aSurface.IsVClosed() ? 1 : 0, aPieces, x0, y0, z0, x1, y1, z1);
            }
        }
#endif
        // FABLE-REVIEW-4f8fd3fa (CTO 20:05 15 Dec): the context gives back the OLD edge when it holds no record
        // for it, and a round then skips an edge that is not in the part without an error (the exact lid's
        // upright edge at X 17.5, Y 17.8536 stayed sharp). So every image is looked up in the split part's own
        // edges; an edge with no image there is found by place: the split part's edges whose ends and middle lie
        // on the old edge and whose lengths add up to its length. One picked edge not found = no split.
        TopTools_IndexedMapOfShape aPartEdges;
        TopExp::MapShapes(theSplit, TopAbs_EDGE, aPartEdges);
        Standard_Boolean anOldMap = Standard_False;
#ifdef DEBUG
        anOldMap = std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM_OLD_MAP") != nullptr;
#endif
        const auto aLength = [](const TopoDS_Shape& theEdge) {
            GProp_GProps aProps;
            BRepGProp::LinearProperties(theEdge, aProps);
            return aProps.Mass();
        };
        const auto anOnEdge = [](const gp_Pnt& thePoint, const TopoDS_Edge& theEdge, const Standard_Real theTol) {
            BRepExtrema_DistShapeShape aDistance(BRepBuilderAPI_MakeVertex(thePoint).Vertex(), theEdge);
            return aDistance.IsDone() && aDistance.Value() <= theTol;
        };
        TopTools_MapOfShape aSeen;
        Standard_Integer anIndex = 0;
        for (const TopoDS_Edge& anEdge : theEdges) {
            ++anIndex;
            const TopoDS_Shape anImage = aContext.IsNull() ? TopoDS_Shape(anEdge) : aContext->Value(anEdge);
            std::vector<TopoDS_Edge> aFound;
            for (TopExp_Explorer e(anImage, TopAbs_EDGE); e.More(); e.Next()) {
                if (anOldMap || aPartEdges.Contains(e.Current())) {
                    aFound.push_back(TopoDS::Edge(e.Current()));
                }
            }
            Standard_Integer aByPlace = 0;
            // FABLE-REVIEW-a29bd41c follow-up 4: the same length test for an edge with a record. Its images in the
            // part must add up to its length; if not (some pieces missing), it is looked up by place as well.
            if (!aFound.empty() && !anOldMap) {
                Standard_Real aRecorded = 0.0;
                for (const TopoDS_Edge& aPiece : aFound) {
                    aRecorded += aLength(aPiece);
                }
                const Standard_Real aWhole = aLength(anEdge);
                if (std::abs(aRecorded - aWhole) > std::max(1.0e-3, 1.0e-4 * aWhole)) {
#ifdef DEBUG
                    std::fprintf(stderr, "BEVELSEAM edge %d of %zu: its recorded images cover %.6g of %.6g, looked up "
                        "by place\n", anIndex, theEdges.size(), aRecorded, aWhole);
#endif
                    aFound.clear();
                }
            }
            if (aFound.empty()) {
                const Standard_Real aTol = std::max(1.0e-4, 2.0 * BRep_Tool::MaxTolerance(anEdge, TopAbs_VERTEX));
                Bnd_Box aBox;
                BRepBndLib::Add(anEdge, aBox);
                aBox.Enlarge(aTol);
                Standard_Real aCovered = 0.0;
                for (Standard_Integer i = 1; i <= aPartEdges.Extent(); ++i) {
                    const TopoDS_Edge& aPiece = TopoDS::Edge(aPartEdges(i));
                    if (BRep_Tool::Degenerated(aPiece)) {
                        continue;
                    }
                    Bnd_Box aPieceBox;
                    BRepBndLib::Add(aPiece, aPieceBox);
                    if (aBox.IsOut(aPieceBox)) {
                        continue;
                    }
                    BRepAdaptor_Curve aCurve(aPiece);
                    const Standard_Real f = aCurve.FirstParameter(), l = aCurve.LastParameter();
                    if (anOnEdge(aCurve.Value(f), anEdge, aTol) && anOnEdge(aCurve.Value(0.5 * (f + l)), anEdge, aTol)
                        && anOnEdge(aCurve.Value(l), anEdge, aTol)) {
                        aFound.push_back(aPiece);
                        aCovered += aLength(aPiece);
                    }
                }
                const Standard_Real aWhole = aLength(anEdge);
                aByPlace = static_cast<Standard_Integer>(aFound.size());
                if (aFound.empty() || std::abs(aCovered - aWhole) > std::max(1.0e-3, 1.0e-4 * aWhole)) {
#ifdef DEBUG
                    std::fprintf(stderr, "BEVELSEAM edge %d of %zu not in the split part: %d pieces by place cover "
                        "%.6g of %.6g -> no split\n", anIndex, theEdges.size(), aByPlace, aCovered, aWhole);
#endif
                    theSplitEdges.clear();
                    return Standard_False;
                }
            }
#ifdef DEBUG
            if (aByPlace > 0 || std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM") != nullptr) {
                BRepAdaptor_Curve aCurve(anEdge);
                const gp_Pnt m = aCurve.Value(0.5 * (aCurve.FirstParameter() + aCurve.LastParameter()));
                std::fprintf(stderr, "BEVELSEAM edge %d of %zu middle (%.4f %.4f %.4f): %s, %zu image(s)\n",
                    anIndex, theEdges.size(), m.X(), m.Y(), m.Z(),
                    aByPlace > 0 ? "not in the split part, found by place" : "image in the split part",
                    aFound.size());
            }
#endif
            for (const TopoDS_Edge& anImageEdge : aFound) {
                if (aSeen.Add(anImageEdge)) {
                    theSplitEdges.push_back(anImageEdge);
                }
            }
        }
        BRepCheck_Analyzer aCheck(theSplit);
        return !theSplit.IsNull() && aCheck.IsValid() && !theSplitEdges.empty();
    } catch (...) {
        return Standard_False;
    }
}

#ifdef DEBUG
// SEAM-REPAIR-NOTE section 3, the last net (reading first): every face the round made or changed is sampled on a
// 3 x 3 grid inside its trimmed boundary and classified against the part before the round. A changed old face and a
// made face whose middle lies inside the part (an outside round) may stand out at most r/100; a made face whose middle
// lies outside (an inside round, material added in a corner) at most r + r/100. Returns false when a sample stands
// out further; theWorst is the largest distance found outside, thePoints the samples read.
Standard_Boolean RoundPassesTheLastNet(const TopoDS_Shape& theBefore, const TopoDS_Shape& theAfter,
    BRepFilletAPI_MakeFillet& theBuilder, const std::vector<TopoDS_Edge>& theEdges, const Standard_Real theRadius,
    Standard_Real& theWorst, Standard_Integer& thePoints) noexcept
{
    theWorst = 0.0;
    thePoints = 0;
    try {
        OCC_CATCH_SIGNALS
        TopTools_IndexedMapOfShape aMade;
        for (const TopoDS_Edge& anEdge : theEdges) {
            for (TopTools_ListIteratorOfListOfShape it(theBuilder.Generated(anEdge)); it.More(); it.Next()) {
                if (it.Value().ShapeType() == TopAbs_FACE) {
                    aMade.Add(it.Value());
                }
            }
        }
        TopTools_IndexedMapOfShape aChanged;
        TopTools_IndexedMapOfShape aBeforeFaces;
        TopExp::MapShapes(theBefore, TopAbs_FACE, aBeforeFaces);
        for (Standard_Integer i = 1; i <= aBeforeFaces.Extent(); ++i) {
            for (TopTools_ListIteratorOfListOfShape it(theBuilder.Modified(aBeforeFaces(i))); it.More(); it.Next()) {
                if (it.Value().ShapeType() == TopAbs_FACE && !aMade.Contains(it.Value())) {
                    aChanged.Add(it.Value());
                }
            }
        }
        // Faces of the result that are neither made nor changed nor an old face are treated as changed (patches).
        TopTools_IndexedMapOfShape anAfterFaces;
        TopExp::MapShapes(theAfter, TopAbs_FACE, anAfterFaces);
        for (Standard_Integer i = 1; i <= anAfterFaces.Extent(); ++i) {
            const TopoDS_Shape& aFace = anAfterFaces(i);
            if (!aMade.Contains(aFace) && !aChanged.Contains(aFace) && !aBeforeFaces.Contains(aFace)) {
                aChanged.Add(aFace);
            }
        }
        BRepClass3d_SolidClassifier aClassifier(theBefore);
        const Standard_Real aTol = std::max(theRadius / 100.0, Precision::Confusion());
        Standard_Boolean aPasses = Standard_True;
        auto aRead = [&](const TopoDS_Face& aFace, const Standard_Boolean isMade) {
            BRepAdaptor_Surface aSurface(aFace, Standard_True);
            BRepTopAdaptor_FClass2d aInside(aFace, Precision::PConfusion());
            const Standard_Real u0 = aSurface.FirstUParameter(), u1 = aSurface.LastUParameter();
            const Standard_Real v0 = aSurface.FirstVParameter(), v1 = aSurface.LastVParameter();
            Standard_Real aAllowed = aTol;
            if (isMade) {
                aClassifier.Perform(aSurface.Value(0.5 * (u0 + u1), 0.5 * (v0 + v1)), aTol);
                if (aClassifier.State() == TopAbs_OUT) {
                    aAllowed = theRadius + aTol;
                }
            }
            for (const Standard_Real a : {0.15, 0.5, 0.85}) {
                for (const Standard_Real b : {0.15, 0.5, 0.85}) {
                    const gp_Pnt2d uv(u0 + a * (u1 - u0), v0 + b * (v1 - v0));
                    if (aInside.Perform(uv) != TopAbs_IN) {
                        continue;
                    }
                    const gp_Pnt p = aSurface.Value(uv.X(), uv.Y());
                    ++thePoints;
                    aClassifier.Perform(p, aTol);
                    if (aClassifier.State() != TopAbs_OUT) {
                        continue;
                    }
                    BRepExtrema_DistShapeShape aDistance(BRepBuilderAPI_MakeVertex(p).Vertex(), theBefore);
                    if (aDistance.IsDone() && aDistance.NbSolution() > 0) {
                        const Standard_Real d = aDistance.Value();
                        theWorst = std::max(theWorst, d);
                        if (d > aAllowed) {
                            aPasses = Standard_False;
                        }
                    }
                }
            }
        };
        for (Standard_Integer i = 1; i <= aMade.Extent(); ++i) {
            aRead(TopoDS::Face(aMade(i)), Standard_True);
        }
        for (Standard_Integer i = 1; i <= aChanged.Extent(); ++i) {
            aRead(TopoDS::Face(aChanged(i)), Standard_False);
        }
        return aPasses;
    } catch (...) {
        return Standard_True;
    }
}

void DebugPrintRoundFaces(const char* theTag,
    const TopoDS_Shape& theShape,
    const TopoDS_Shape& aResult,
    BRepFilletAPI_MakeFillet& aRetry,
    const std::vector<TopoDS_Edge>& theEdges) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (!aResult.IsNull()) {
            TopTools_IndexedMapOfShape aFaces;
            TopExp::MapShapes(aResult, TopAbs_FACE, aFaces);
            GProp_GProps aBefore;
            GProp_GProps anAfter;
            BRepGProp::VolumeProperties(theShape, aBefore);
            BRepGProp::VolumeProperties(aResult, anAfter);
            BRepCheck_Analyzer aCheck(aResult, Standard_True);
            Bnd_Box aSourceBox;
            Bnd_Box aResultBox;
            BRepBndLib::AddOptimal(theShape, aSourceBox, Standard_False, Standard_False);
            BRepBndLib::AddOptimal(aResult, aResultBox, Standard_False, Standard_False);
            Standard_Real s6[6] = {0, 0, 0, 0, 0, 0};
            Standard_Real r6[6] = {0, 0, 0, 0, 0, 0};
            if (!aSourceBox.IsVoid()) aSourceBox.Get(s6[0], s6[1], s6[2], s6[3], s6[4], s6[5]);
            if (!aResultBox.IsVoid()) aResultBox.Get(r6[0], r6[1], r6[2], r6[3], r6[4], r6[5]);
            std::fprintf(stderr,
                "BEVELHAIRFACES %s result faces=%d valid=%d removed=%.9g growth low=[%.6g %.6g %.6g] high=[%.6g %.6g %.6g]\n",
                theTag, aFaces.Extent(), aCheck.IsValid() ? 1 : 0,
                aBefore.Mass() - anAfter.Mass(),
                s6[0] - r6[0], s6[1] - r6[1], s6[2] - r6[2],
                r6[3] - s6[3], r6[4] - s6[4], r6[5] - s6[5]);
            // The mesh points only on request (SHAPEYARD_DEBUG_BEVEL_MESH): meshing
            // the exact lid's free-form fillers is slow.
            const Standard_Boolean aMeshAsked = std::getenv("SHAPEYARD_DEBUG_BEVEL_MESH") != nullptr;
            const TopoDS_Shape aMeshed = aMeshAsked
                ? BRepBuilderAPI_Copy(aResult, Standard_True, Standard_False).Shape() : TopoDS_Shape();
            if (aMeshAsked) {
                BRepMesh_IncrementalMesh aMesher(aMeshed, 0.02, Standard_False, 0.3, Standard_False);
            }
            Standard_Real m6[6] = {0, 0, 0, 0, 0, 0};
            if (aMeshAsked && DebugMeshPointBox(aMeshed, m6)) {
                std::fprintf(stderr,
                    "BEVELHAIRFACES %s mesh points growth low=[%.6g %.6g %.6g] high=[%.6g %.6g %.6g]\n",
                    theTag, s6[0] - m6[0], s6[1] - m6[1], s6[2] - m6[2],
                    m6[3] - s6[3], m6[4] - s6[4], m6[5] - s6[5]);
            }
            TopTools_IndexedMapOfShape aMeshedFaces;
            if (aMeshAsked) {
                TopExp::MapShapes(aMeshed, TopAbs_FACE, aMeshedFaces);
            }
            for (Standard_Integer i = 1; i <= aFaces.Extent(); ++i) {
                const TopoDS_Face aFace = TopoDS::Face(aFaces(i));
                Bnd_Box aBox;
                BRepBndLib::AddOptimal(aFace, aBox, Standard_False, Standard_False);
                Standard_Real b[6] = {0, 0, 0, 0, 0, 0};
                if (!aBox.IsVoid()) {
                    aBox.Get(b[0], b[1], b[2], b[3], b[4], b[5]);
                }
                Standard_Real u0 = 0, u1 = 0, v0 = 0, v1 = 0;
                BRepTools::UVBounds(aFace, u0, u1, v0, v1);
                int aFrom = -1;
                for (std::size_t e = 0; e < theEdges.size() && aFrom < 0; ++e) {
                    const TopTools_ListOfShape& aMade = aRetry.Generated(theEdges[e]);
                    for (TopTools_ListIteratorOfListOfShape it(aMade); it.More(); it.Next()) {
                        if (it.Value().IsSame(aFace)) {
                            aFrom = static_cast<int>(e);
                            break;
                        }
                    }
                }
                Standard_Real fm[6] = {0, 0, 0, 0, 0, 0};
                if (aMeshAsked && i <= aMeshedFaces.Extent()) {
                    (void)DebugMeshPointBox(aMeshedFaces(i), fm);
                }
                GProp_GProps anArea, aShare;
                BRepGProp::SurfaceProperties(aFace, anArea);
                BRepGProp::VolumeProperties(aFace, aShare, 1.0e-9, Standard_False, Standard_False);
                std::fprintf(stderr,
                    "BEVELHAIRFACES %s face %d type=%d from=%d box=[%.6f %.6f %.6f | %.6f %.6f %.6f] mesh=[%.6f %.6f %.6f | %.6f %.6f %.6f] uv=[%.6f %.6f | %.6f %.6f] area=%.6f share=%.6f\n",
                    theTag, i, static_cast<int>(BRepAdaptor_Surface(aFace).GetType()), aFrom,
                    b[0], b[1], b[2], b[3], b[4], b[5], fm[0], fm[1], fm[2], fm[3], fm[4], fm[5],
                    u0, u1, v0, v1, anArea.Mass(), aShare.Mass());
            }
        }
    } catch (...) {
    }
}
#endif

TopoDS_Shape RoundAHairInsideAnExactLanding(
    const BRepFilletAPI_MakeFillet& theFailed,
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Real theRadius,
    const Standard_Real theNamedSizeStep,
    const std::shared_ptr<std::atomic_bool>& theCancellation) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theShape.IsNull() || theEdges.empty() || theCancellation == nullptr
            || theCancellation->load(std::memory_order_relaxed)
            || !std::isfinite(theRadius)
            || !fillet_failure::IsClearanceRefusal(theFailed)) {
            return TopoDS_Shape();
        }
        constexpr Standard_Real kLeastHair = 1.0e-3;
        Standard_Real aHair = std::max(theRadius / 256.0, kLeastHair);
        if (std::isfinite(theNamedSizeStep)
            && theNamedSizeStep > Precision::Confusion()) {
            aHair = std::min(aHair,
                std::max(kLeastHair, theNamedSizeStep / 50.0));
        }
        if (!(aHair < theRadius / 8.0)) {
            return TopoDS_Shape();
        }
        const Standard_Real aRadius = theRadius - aHair;
        if (fillet_reach::ReachesFarBorder(
                theShape, theEdges, aRadius, Standard_False)) {
            return TopoDS_Shape();
        }
        Handle(BevelCancellationIndicator) aProgress =
            new BevelCancellationIndicator(theCancellation);
        BRepFilletAPI_MakeFillet aRetry(theShape);
        for (const TopoDS_Edge& anEdge : theEdges) {
            aRetry.Add(aRadius, anEdge);
        }
        aRetry.Build(aProgress->Start());
#ifdef DEBUG
        const Standard_Boolean aRetryDone = aRetry.IsDone();
        const Standard_Integer aRetryFaulty =
            aRetryDone ? 0 : aRetry.NbFaultyContours();
        std::fprintf(stderr,
            "BEVELHAIR round %.9g could not start, tried %.9g: done=%d contours=%d faulty=%d status=%d faultyVertices=%d\n",
            theRadius, aRadius, aRetryDone ? 1 : 0,
            static_cast<int>(aRetry.NbContours()),
            static_cast<int>(aRetryFaulty),
            aRetryFaulty > 0
                ? static_cast<int>(
                      aRetry.StripeStatus(aRetry.FaultyContour(1)))
                : -1,
            aRetryDone ? 0 : static_cast<int>(aRetry.NbFaultyVertices()));
#endif
        if (!aRetry.IsDone()
            || theCancellation->load(std::memory_order_relaxed)) {
            return TopoDS_Shape();
        }
        const TopoDS_Shape aResult =
            PlainBevelResultWithoutWrapper(aRetry.Shape());
#ifdef DEBUG
        DebugPrintRoundFaces("retry", theShape, aResult, aRetry, theEdges);
        // DEBUG only: a check may keep the retry's result whatever the result
        // check says, to measure it as a part (never in a user's build).
        if (!aResult.IsNull()
            && std::getenv("SHAPEYARD_DEBUG_BEVEL_HAIR_KEEP_ANY") != nullptr) {
            (void)HairRoundIsPlausible(theShape, aResult, theEdges, aRadius);
            std::fprintf(stderr, "BEVELHAIR kept for measurement (DEBUG switch)\n");
            return aResult;
        }
#endif
        if (!HairRoundIsPlausible(theShape, aResult, theEdges, aRadius)) {
            return TopoDS_Shape();
        }
        return aResult;
    } catch (...) {
        return TopoDS_Shape();
    }
}

//! True when the same edges built at theValue (distance for a chamfer,
//! radius for a round) give one valid solid, exactly as a preview checks it.
//! theNodesBefore / theSolidsBefore are the counts of the parts the preview
//! already built before this one, so the probe counts topology across all
//! parts like the real attempt (Fable review of 202b233c, CTO 19 Nov 12:55):
//! a part refused for the shared node limit is never called "too large".
Standard_Boolean PlainBevelBuildsAt(
    const BevelPreviewWorkerSource& theSource,
    const Standard_Real theValue,
    const Standard_Boolean theIsChamfer,
    const std::shared_ptr<std::atomic_bool>& theCancellation,
    const Standard_Size theNodesBefore,
    const Standard_Size theSolidsBefore,
    const Standard_Size theMaximumNodes,
    const Standard_Size theMaximumSolids) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (theSource.shape.IsNull() || theSource.edges.empty()
            || !(theValue > Precision::Confusion())
            || theCancellation == nullptr
            || theCancellation->load(std::memory_order_relaxed)) {
            return Standard_False;
        }
        // M14-0: a size probe never hands the builder an amount that reaches
        // the far border of a face either (Bevel 8 probes 2 on a 2 mm wall).
        if (fillet_reach::ReachesFarBorder(
                theSource.shape, theSource.edges, theValue, theIsChamfer)) {
            return Standard_False;
        }
        // FABLE-REVIEW-152d9e15 follow-up 1: on the seam-split part the guard
        // is asked on the part as it was too; either one refuses = no build.
        if (!theSource.guardShape.IsNull()
            && fillet_reach::ReachesFarBorder(theSource.guardShape,
                   theSource.guardEdges, theValue, theIsChamfer)) {
#ifdef DEBUG
            // The case follow-up 1 is for: the split part alone would have let
            // this size reach the kernel.
            std::fprintf(stderr, "BEVELGUARD whole part refuses %g, the split part alone passed it\n",
                theValue);
#endif
            return Standard_False;
        }
        Handle(BevelCancellationIndicator) aProgress =
            new BevelCancellationIndicator(theCancellation);
        TopoDS_Shape aShape;
        if (theIsChamfer) {
            const ChamferInput aChamferInput = ChamferInputWithoutFlatSeams(
                theSource.shape, theSource.edges,
                theSource.mayMergeFlatSeams, theSource.isObjectSelection);
            BRepFilletAPI_MakeChamfer aBuilder(aChamferInput.shape);
            for (const TopoDS_Edge& anEdge : aChamferInput.edges) {
                aBuilder.Add(theValue, anEdge);
            }
            aBuilder.Build(aProgress->Start());
            if (!aBuilder.IsDone()
                || theCancellation->load(std::memory_order_relaxed)) {
                return Standard_False;
            }
            aShape = PlainBevelResultWithoutWrapper(aBuilder.Shape());
        } else {
            BRepFilletAPI_MakeFillet aBuilder(theSource.shape);
            for (const TopoDS_Edge& anEdge : theSource.edges) {
                aBuilder.Add(theValue, anEdge);
            }
            aBuilder.Build(aProgress->Start());
            if (!aBuilder.IsDone()
                || theCancellation->load(std::memory_order_relaxed)) {
                return Standard_False;
            }
            aShape = PlainBevelResultWithoutWrapper(aBuilder.Shape());
        }
        Standard_Size aNodes = theNodesBefore;
        Standard_Size aSolids = theSolidsBefore;
        return !aShape.IsNull() && !aShape.IsSame(theSource.shape)
            && IsValidSolidResult(aShape, theMaximumNodes, theMaximumSolids,
                   aNodes, aSolids);
    } catch (...) {
        return Standard_False;
    }
}

Standard_Real SmallestNamedBevelProbe(Standard_Real theDistance, Standard_Real theNamedSizeStep) noexcept;

//! OCCT's chamfer builder, unlike the fillet builder, exposes no faulty
//! contour status. A plain chamfer that failed at theDistance is classified
//! as refused for its size only when the same edges chamfered at a quarter
//! of that distance build one valid solid: then a smaller value works and
//! the person can be told so. Anything else stays an ordinary failure.
//! K11 (build 7): the same quarter-size probe for a plain round, so a round
//! that is too large for a short step says so instead of "Preview failed".
//! K11 (CTO 19 Nov 12:35): the sentence names the size that fits. After the
//! quarter probe builds, six halvings between it (builds) and theDistance
//! (refused) find the largest tested value that builds; it is returned in
//! *theLargestFitting (stored units; 0 when none was found). The search runs
//! only when theLargestFitting is given (a round on one part), only after a
//! refusal, never on a preview that works, and is cancellable like a preview.
//! CTO 19 Nov 18:39 (Fable read of 5783a2a9): (b) the halvings stop once
//! about a second has passed since the refusal and keep the best size found
//! so far; (a) the size the HintLine shows is that size floored to
//! theNamedSizeStep (0.1 mm), so that floored size is built once and named
//! only if it builds; else one step down is tried (if time is left); else no
//! size is named. With no step known the tested size is returned as before.
BevelFailureKind ClassifyFailedPlainBevel(
    const BevelPreviewWorkerSource& theSource,
    const Standard_Real theDistance,
    const Standard_Boolean theIsChamfer,
    const std::shared_ptr<std::atomic_bool>& theCancellation,
    const Standard_Size theNodesBefore,
    const Standard_Size theSolidsBefore,
    const Standard_Size theMaximumNodes,
    const Standard_Size theMaximumSolids,
    Standard_Real* theLargestFitting,
    const Standard_Real theNamedSizeStep = 0.0) noexcept
{
    if (theLargestFitting != nullptr) {
        *theLargestFitting = 0.0;
    }
    const auto aDeadline = std::chrono::steady_clock::now()
        + std::chrono::milliseconds(1000);
    const auto aTimeLeft = [&aDeadline]() {
        return std::chrono::steady_clock::now() < aDeadline;
    };
#ifdef DEBUG
    // FABLE-REVIEW-e8e7c10c follow-up 3: the time every refusal spends here (debug builds only).
    struct ClassifyTimer {
        std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
        double distance = 0.0;
        ~ClassifyTimer() {
            std::fprintf(stderr, "BEVELCLASSIFY d=%g ms=%lld\n", distance,
                static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - start).count()));
        }
    } aClassifyTimer;
    aClassifyTimer.distance = theDistance;
#endif
    try {
        const Standard_Real aProbe = theDistance * 0.25;
        Standard_Real aFits = aProbe;
        Standard_Real aRefused = theDistance;
        if (!PlainBevelBuildsAt(theSource, aProbe, theIsChamfer,
                theCancellation, theNodesBefore, theSolidsBefore,
                theMaximumNodes, theMaximumSolids)) {
            // Boolean 17 Dec (twelve website parts, the ring on a bracket): the round failed at every size
            // and the person read "Try a smaller value", which no value satisfies. Within the same second,
            // the smallest size the HintLine names (0.1 mm) is built once: refused too = no size fits (the
            // true sentence, "Try Edge mode" / "Pick other edges"); built = too large, and the search below
            // runs between that size and the nearest refused size above it, so the size named is the largest
            // that fits.
            const Standard_Real aSmallest =
                SmallestNamedBevelProbe(theDistance, theNamedSizeStep);
            if (!(aSmallest > 0.0)
                || std::abs(aSmallest - aProbe) <= 1.0e-9 * std::max(Standard_Real(1.0), aProbe)
                || theCancellation == nullptr
                || theCancellation->load(std::memory_order_relaxed)
                || !aTimeLeft()) {
                return BevelFailureKind::Other;
            }
            if (!PlainBevelBuildsAt(theSource, aSmallest, theIsChamfer,
                    theCancellation, theNodesBefore, theSolidsBefore,
                    theMaximumNodes, theMaximumSolids)) {
#ifdef DEBUG
                // FABLE-REVIEW-e8e7c10c follow-ups 1 and 3, FABLE-REVIEW-9452df70 follow-up 3 (readings only, debug
                // builds): how long this refusal took; whether 0.1 failed at the far-border guard, in the kernel or
                // at the piece limit; and whether 0.19 (1.9 steps, the far-border branch's second try) would build.
                if (!theCancellation->load(std::memory_order_relaxed)) {
                    const long long aRefusalMs = static_cast<long long>(std::chrono::duration_cast<
                        std::chrono::milliseconds>(std::chrono::steady_clock::now()
                            - (aDeadline - std::chrono::milliseconds(1000))).count());
                    const Standard_Boolean aGuard = fillet_reach::ReachesFarBorder(
                        theSource.shape, theSource.edges, aSmallest, theIsChamfer)
                        || (!theSource.guardShape.IsNull() && fillet_reach::ReachesFarBorder(
                            theSource.guardShape, theSource.guardEdges, aSmallest, theIsChamfer));
                    int aKernelDone = -1;
                    long long aNodes = -1;
                    if (!aGuard && !theIsChamfer) {
                        try {
                            BRepFilletAPI_MakeFillet aBuilder(theSource.shape);
                            for (const TopoDS_Edge& anEdge : theSource.edges) aBuilder.Add(aSmallest, anEdge);
                            aBuilder.Build();
                            aKernelDone = aBuilder.IsDone() ? 1 : 0;
                            if (aBuilder.IsDone()) {
                                Standard_Size aN = theNodesBefore, aS = theSolidsBefore;
                                (void)IsValidSolidResult(PlainBevelResultWithoutWrapper(aBuilder.Shape()),
                                    theMaximumNodes, theMaximumSolids, aN, aS);
                                aNodes = static_cast<long long>(aN);
                            }
                        } catch (...) { aKernelDone = -2; }
                    }
                    const Standard_Real anOffGrid = 1.9 * theNamedSizeStep;
                    int anOffGridBuilds = -1;
                    if (!aGuard && std::isfinite(anOffGrid) && anOffGrid > aSmallest
                        && anOffGrid < theDistance - Precision::Confusion()) {
                        anOffGridBuilds = PlainBevelBuildsAt(theSource, anOffGrid, theIsChamfer,
                            theCancellation, theNodesBefore, theSolidsBefore,
                            theMaximumNodes, theMaximumSolids) ? 1 : 0;
                    }
                    std::fprintf(stderr, "BEVELNOSIZE d=%g smallest=%g chamfer=%d ms=%lld guard=%d kernel_done=%d "
                        "nodes=%lld max_nodes=%lld offgrid=%g offgrid_builds=%d\n",
                        theDistance, aSmallest, theIsChamfer ? 1 : 0, aRefusalMs, aGuard ? 1 : 0, aKernelDone,
                        aNodes, static_cast<long long>(theMaximumNodes), anOffGrid, anOffGridBuilds);
                }
#endif
                return theCancellation->load(std::memory_order_relaxed)
                    ? BevelFailureKind::Other : BevelFailureKind::NoSizeFits;
            }
            aFits = aSmallest;
            aRefused = aSmallest < aProbe ? aProbe : theDistance;
        }
        if (theLargestFitting == nullptr) {
            return BevelFailureKind::RadiusRefused;
        }
        for (int aStep = 0; aStep < 6; ++aStep) {
            if (theCancellation == nullptr
                || theCancellation->load(std::memory_order_relaxed)
                || !aTimeLeft()) {
                break;
            }
            const Standard_Real aMiddle = 0.5 * (aFits + aRefused);
            if (PlainBevelBuildsAt(theSource, aMiddle, theIsChamfer,
                    theCancellation, theNodesBefore, theSolidsBefore,
                theMaximumNodes, theMaximumSolids)) {
                aFits = aMiddle;
            } else {
                aRefused = aMiddle;
            }
        }
        if (!(theNamedSizeStep > Precision::Confusion())
            || !std::isfinite(theNamedSizeStep)) {
            *theLargestFitting = aFits;
            return BevelFailureKind::RadiusRefused;
        }
        // The size as the HintLine shows it: aFits floored to whole steps.
        Standard_Real aShown =
            std::floor(aFits / theNamedSizeStep + 1.0e-6) * theNamedSizeStep;
        for (int aTry = 0; aTry < 2; ++aTry) {
            if (aShown < theNamedSizeStep * (1.0 - 1.0e-6)
                || theCancellation == nullptr
                || theCancellation->load(std::memory_order_relaxed)
                || (aTry > 0 && !aTimeLeft())) {
                break;
            }
            if (std::abs(aShown - aFits)
                    <= 1.0e-9 * std::max(Standard_Real(1.0), aFits)
                || PlainBevelBuildsAt(theSource, aShown, theIsChamfer,
                    theCancellation, theNodesBefore, theSolidsBefore,
                    theMaximumNodes, theMaximumSolids)) {
                *theLargestFitting = aShown;
                return BevelFailureKind::RadiusRefused;
            }
            aShown -= theNamedSizeStep;
        }
        return BevelFailureKind::RadiusRefused;
    } catch (...) {
        if (theLargestFitting != nullptr) {
            *theLargestFitting = 0.0;
        }
        return BevelFailureKind::Other;
    }
}

//! Boolean 28 Nov (CTO 10:07): the size a "no size fits" check tries after
//! the reach guard refused theDistance: the smallest size the HintLine names
//! (theNamedSizeStep, 0.1 mm in stored units), or half of theDistance when the
//! person typed that step or less. 0 (no check) when the step is unknown.
Standard_Real SmallestNamedBevelProbe(
    const Standard_Real theDistance,
    const Standard_Real theNamedSizeStep) noexcept
{
    if (!std::isfinite(theDistance) || !std::isfinite(theNamedSizeStep)
        || !(theNamedSizeStep > Precision::Confusion())
        || !(theDistance > Precision::Confusion())) {
        return 0.0;
    }
    const Standard_Real aProbe = theNamedSizeStep < theDistance
        ? theNamedSizeStep : 0.5 * theDistance;
    return aProbe > Precision::Confusion() ? aProbe : 0.0;
}

BevelFailureKind ClassifyFailedPlainChamfer(
    const BevelPreviewWorkerSource& theSource,
    const Standard_Real theDistance,
    const std::shared_ptr<std::atomic_bool>& theCancellation,
    const Standard_Size theNodesBefore,
    const Standard_Size theSolidsBefore,
    const Standard_Size theMaximumNodes,
    const Standard_Size theMaximumSolids) noexcept
{
    return ClassifyFailedPlainBevel(theSource, theDistance, Standard_True,
        theCancellation, theNodesBefore, theSolidsBefore, theMaximumNodes,
        theMaximumSolids, nullptr);
}

// R9-S18: the preview of a part with colours on single faces shows them, as a Join's preview does
// (a plain presentation draws the whole part in one colour). Any other part keeps its plain preview.
Handle(AIS_Shape) BevelPreviewPresentation(
    const Handle(OcctDocument)& theDocument,
    const TDF_Label& theLabel,
    const gp_Trsf& theTransform,
    const TopoDS_Shape& theResult,
    const Standard_Boolean theHasFaceLooks)
{
    std::vector<std::pair<TopoDS_Face, XCAFDoc_VisMaterialPBR>> aMatched;
    if (theHasFaceLooks) {
        std::vector<TDF_Label> anUnused;
        std::vector<std::pair<TopoDS_Face, XCAFDoc_VisMaterialPBR>> aLooks;
        if (theDocument->CaptureFaceColours(theLabel, 1.0, anUnused, aLooks)) {
            aMatched = theDocument->MatchFaceLooks(theResult, aLooks);
        }
    }
    if (aMatched.empty()) {
        Handle(AIS_Shape) aPlain = new AIS_Shape(theResult);
        aPlain->SetLocalTransformation(theTransform);
        theDocument->LoadObjectMeterial(theLabel, aPlain);
        return aPlain;
    }
    Handle(AIS_ColoredShape) aColoured = new AIS_ColoredShape(theResult);
    aColoured->SetLocalTransformation(theTransform);
    theDocument->LoadObjectMeterial(theLabel, aColoured);
    // The stored faces are those of the part before the Bevel: only the result's own faces are coloured.
    aColoured->ClearCustomAspects();
    for (const auto& [aFace, aMaterial] : aMatched) {
        aColoured->SetCustomColor(aFace, aMaterial.BaseColor.GetRGB());
    }
    return aColoured;
}
} // namespace

Standard_Boolean IsBevelEdgeEligible(
    const TopoDS_Edge& theEdge) noexcept
{
    if (theEdge.IsNull()) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        Standard_Real aFirst = 0.0;
        Standard_Real aLast = 0.0;
        const Handle(Geom_Curve) aCurve =
            BRep_Tool::Curve(theEdge, aFirst, aLast);
        if (aCurve.IsNull() || !std::isfinite(aFirst)
            || !std::isfinite(aLast)) {
            return Standard_False;
        }
        const GeomAdaptor_Curve anAdaptor(aCurve);
        const GeomAbs_CurveType aType = anAdaptor.GetType();
        return aType == GeomAbs_Line
            || aType == GeomAbs_BSplineCurve
            || anAdaptor.IsClosed();
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean IsSmoothBevelEdge(
    const TopTools_IndexedDataMapOfShapeListOfShape& theFacesOfEdge,
    const TopoDS_Edge& theEdge) noexcept
{
    if (theEdge.IsNull()) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        const Standard_Integer anIndex = theFacesOfEdge.FindIndex(theEdge);
        if (anIndex <= 0) {
            return Standard_False;
        }
        std::vector<TopoDS_Face> aFaces;
        for (TopTools_ListIteratorOfListOfShape aFace(theFacesOfEdge.FindFromIndex(anIndex));
             aFace.More(); aFace.Next()) {
            const TopoDS_Face aCandidate = TopoDS::Face(aFace.Value());
            bool known = false;
            for (const TopoDS_Face& aSeen : aFaces) known = known || aSeen.IsSame(aCandidate);
            if (!known) aFaces.push_back(aCandidate);
            if (aFaces.size() > 2) return Standard_False;
        }
        if (aFaces.size() == 1) {
            // A seam: the edge runs inside one face (the side of a cylinder).
            return BRep_Tool::IsClosed(theEdge, aFaces.front());
        }
        if (aFaces.size() != 2) {
            return Standard_False;
        }
        // Two flat faces in one plane meet at a seam, not a smooth edge: Bevel
        // already handles that seam (it merges it, or says a painted part's
        // seam cannot be crossed), so it is never called smooth here.
        if (BRepAdaptor_Surface(aFaces[0], Standard_False).GetType() == GeomAbs_Plane
            && BRepAdaptor_Surface(aFaces[1], Standard_False).GetType() == GeomAbs_Plane) {
            return Standard_False;
        }
        Standard_Real aFirst = 0.0, aLast = 0.0;
        BRep_Tool::Range(theEdge, aFirst, aLast);
        if (!std::isfinite(aFirst) || !std::isfinite(aLast) || aLast <= aFirst) {
            return Standard_False;
        }
        const auto normalAt = [&](const TopoDS_Face& theFace, const Standard_Real t, gp_Vec& theNormal) {
            Standard_Real f = 0.0, l = 0.0;
            const Handle(Geom2d_Curve) aCurve = BRep_Tool::CurveOnSurface(theEdge, theFace, f, l);
            if (aCurve.IsNull()) return false;
            const gp_Pnt2d aUV = aCurve->Value(t);
            BRepAdaptor_Surface aSurface(theFace, Standard_False);
            gp_Pnt aPoint; gp_Vec aDU, aDV;
            aSurface.D1(aUV.X(), aUV.Y(), aPoint, aDU, aDV);
            theNormal = aDU.Crossed(aDV);
            if (theNormal.Magnitude() < 1.0e-12) return false;
            if (theFace.Orientation() == TopAbs_REVERSED) theNormal.Reverse();
            return true;
        };
        // Half a degree: a round's side meets its flat neighbour at 0; a real
        // corner is far more than that.
        constexpr Standard_Real kSmoothAngle = 0.5 * M_PI / 180.0;
        for (const Standard_Real aShare : {0.25, 0.5, 0.75}) {
            const Standard_Real t = aFirst + (aLast - aFirst) * aShare;
            gp_Vec a, b;
            if (!normalAt(aFaces[0], t, a) || !normalAt(aFaces[1], t, b)
                || a.Angle(b) > kSmoothAngle) {
                return Standard_False;
            }
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean IsSmoothBevelEdge(
    const TopoDS_Shape& theShape,
    const TopoDS_Edge& theEdge) noexcept
{
    if (theShape.IsNull() || theEdge.IsNull()) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
        TopExp::MapShapesAndAncestors(theShape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
        return IsSmoothBevelEdge(aFacesOfEdge, theEdge);
    } catch (...) {
        return Standard_False;
    }
}

//! Chest Bevel audit (CTO 7 Dec 22:10): after one edge of a part is rounded,
//! the edges that run into that round's ends cannot take the same size on
//! their own. The round follows each such edge on along the round's end arc
//! (the two are tangent there), and a round of the arc's own radius along that
//! arc cannot be built, so the person is stuck after the first edge. When the
//! plain round has failed, take the earlier rounds of this same size that the
//! pick touches off the part again (Defeaturing gives back their sharp edge)
//! and round those edges together with the picked ones in one build, as a
//! whole-part Bevel would have done. Any doubt answers false (the Bevel then
//! refuses as before).
//! Base 9 Dec (boolean's row 16:55, Rocket fin 3 x 22 x 34 mm, Bevel 1 mm one
//! edge at a time): on a thin part the earlier rounds lie side by side, each
//! tangent to the next, so taking off only the rounds that touch the pick
//! leaves rounds the defeaturing or the new round cannot meet, and the 3rd
//! (or 5th) single edge was refused while Bevel on the whole part builds.
//! The round-together is now tried first with the touching rounds (as
//! before) and, when that does not build, once more with EVERY earlier round
//! of this size on the part (and the corner patches between them), rounded
//! again together with the pick: the same set of edges a whole-part Bevel of
//! those edges makes. Any doubt still answers false.
static Standard_Boolean RoundTogetherWithRounds(
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Real theRadius,
    const TopTools_IndexedMapOfShape& aRounds,
    TopoDS_Shape& theResult) noexcept;

static Standard_Boolean RoundTogetherWithEarlierRounds(
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Real theRadius,
    TopoDS_Shape& theResult) noexcept
{
    theResult.Nullify();
    if (theShape.IsNull() || theEdges.empty() || !(theRadius > 0.0)) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
        TopExp::MapShapesAndAncestors(
            theShape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
        TopTools_IndexedDataMapOfShapeListOfShape aFacesOfVertex;
        TopExp::MapShapesAndAncestors(
            theShape, TopAbs_VERTEX, TopAbs_FACE, aFacesOfVertex);
        const Standard_Real aTolerance =
            std::max(Precision::Confusion(), theRadius * 1.0e-4);
        // A round of this size: a cylinder of the radius with at least two
        // smooth sides (where it meets the faces it rounds).
        const auto isRound = [&](const TopoDS_Face& aFace) -> Standard_Boolean {
            BRepAdaptor_Surface aSurface(aFace, Standard_False);
            if (aSurface.GetType() != GeomAbs_Cylinder
                || std::abs(aSurface.Cylinder().Radius() - theRadius)
                    > aTolerance) {
                return Standard_False;
            }
            Standard_Integer aSmoothSides = 0;
            for (TopExp_Explorer aSideIt(aFace, TopAbs_EDGE);
                 aSideIt.More(); aSideIt.Next()) {
                if (IsSmoothBevelEdge(aFacesOfEdge,
                        TopoDS::Edge(aSideIt.Current()))) {
                    ++aSmoothSides;
                }
            }
            return aSmoothSides >= 2;
        };
        TopTools_IndexedMapOfShape aRounds;
        for (const TopoDS_Edge& anEdge : theEdges) {
            for (TopoDS_Iterator aVertexIt(anEdge); aVertexIt.More();
                 aVertexIt.Next()) {
                const Standard_Integer aVertexIndex =
                    aFacesOfVertex.FindIndex(aVertexIt.Value());
                if (aVertexIndex == 0) {
                    continue;
                }
                for (TopTools_ListIteratorOfListOfShape aFaceIt(
                         aFacesOfVertex(aVertexIndex));
                     aFaceIt.More(); aFaceIt.Next()) {
                    const TopoDS_Face& aFace = TopoDS::Face(aFaceIt.Value());
                    if (!aRounds.Contains(aFace) && isRound(aFace)) {
                        aRounds.Add(aFace);
                    }
                }
            }
        }
        if (aRounds.IsEmpty()) {
            return Standard_False;
        }
        // The corner patches beside the rounds of `theTaken`: a face that is
        // not flat or a cylinder, all of whose sides are smooth, beside a
        // round already taken.
        // Base 10 Dec (Rocket fin, two 1 mm rounds by hand, then Bevel on
        // the whole fin): taking off only the 3 rounds the pick touches left
        // the 2 corner patches between them behind, and the defeaturing
        // spent 99 s extending them (the preview stayed at "computing"); with
        // the corners taken off too it took 13 ms. A corner patch beside a
        // round taken off now always goes with it.
        const auto addCornersBeside = [&](TopTools_IndexedMapOfShape& theTaken) {
            TopTools_IndexedMapOfShape aCorners;
            for (TopExp_Explorer aFaceIt(theShape, TopAbs_FACE); aFaceIt.More();
                 aFaceIt.Next()) {
                const TopoDS_Face& aFace = TopoDS::Face(aFaceIt.Current());
                if (theTaken.Contains(aFace) || aCorners.Contains(aFace)) {
                    continue;
                }
                const GeomAbs_SurfaceType aType =
                    BRepAdaptor_Surface(aFace, Standard_False).GetType();
                if (aType == GeomAbs_Plane || aType == GeomAbs_Cylinder) {
                    continue;
                }
                Standard_Boolean anAllSmooth = Standard_True;
                Standard_Boolean aBesideRound = Standard_False;
                for (TopExp_Explorer aSideIt(aFace, TopAbs_EDGE);
                     aSideIt.More() && anAllSmooth; aSideIt.Next()) {
                    const TopoDS_Edge& aSide = TopoDS::Edge(aSideIt.Current());
                    if (BRep_Tool::Degenerated(aSide)) {
                        continue;
                    }
                    if (!IsSmoothBevelEdge(aFacesOfEdge, aSide)) {
                        anAllSmooth = Standard_False;
                        break;
                    }
                    const Standard_Integer anIndex = aFacesOfEdge.FindIndex(aSide);
                    if (anIndex <= 0) {
                        continue;
                    }
                    for (TopTools_ListIteratorOfListOfShape aNext(
                             aFacesOfEdge.FindFromIndex(anIndex));
                         aNext.More(); aNext.Next()) {
                        aBesideRound = aBesideRound
                            || theTaken.Contains(aNext.Value());
                    }
                }
                if (anAllSmooth && aBesideRound) {
                    aCorners.Add(aFace);
                }
            }
            for (Standard_Integer i = 1; i <= aCorners.Extent(); ++i) {
                theTaken.Add(aCorners(i));
            }
            return aCorners.Extent();
        };
        const Standard_Integer aTouchingRounds = aRounds.Extent();
        const Standard_Integer aTouchingCorners = addCornersBeside(aRounds);
#ifdef DEBUG
        std::fprintf(stderr, "ROUNDTOGETHER touching=%d corners=%d\n",
            aTouchingRounds, aTouchingCorners);
#else
        (void)aTouchingRounds;
        (void)aTouchingCorners;
#endif
        if (RoundTogetherWithRounds(
                theShape, theEdges, theRadius, aRounds, theResult)) {
            return Standard_True;
        }
        // Every round of this size on the part, then the corner patches
        // between them.
        TopTools_IndexedMapOfShape anAll;
        for (TopExp_Explorer aFaceIt(theShape, TopAbs_FACE); aFaceIt.More();
             aFaceIt.Next()) {
            const TopoDS_Face& aFace = TopoDS::Face(aFaceIt.Current());
            if (!anAll.Contains(aFace) && isRound(aFace)) {
                anAll.Add(aFace);
            }
        }
        const Standard_Integer anAllCorners = addCornersBeside(anAll);
#ifdef DEBUG
        std::fprintf(stderr,
            "ROUNDTOGETHER touching=%d all=%d corners=%d\n",
            aRounds.Extent(), anAll.Extent(), anAllCorners);
#else
        (void)anAllCorners;
#endif
        if (anAll.Extent() <= aRounds.Extent()) {
            return Standard_False;
        }
        return RoundTogetherWithRounds(
            theShape, theEdges, theRadius, anAll, theResult);
    } catch (...) {
        theResult.Nullify();
        return Standard_False;
    }
}

static Standard_Boolean RoundTogetherWithRounds(
    const TopoDS_Shape& theShape,
    const std::vector<TopoDS_Edge>& theEdges,
    const Standard_Real theRadius,
    const TopTools_IndexedMapOfShape& aRounds,
    TopoDS_Shape& theResult) noexcept
{
    theResult.Nullify();
    if (aRounds.IsEmpty()) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        BRepAlgoAPI_Defeaturing aDefeaturing;
        aDefeaturing.SetShape(theShape);
        for (Standard_Integer i = 1; i <= aRounds.Extent(); ++i) {
            aDefeaturing.AddFaceToRemove(aRounds(i));
        }
        aDefeaturing.SetRunParallel(Standard_False);
        aDefeaturing.SetToFillHistory(Standard_True);
#ifdef DEBUG
        const auto aDefeatureStart = std::chrono::steady_clock::now();
#endif
        aDefeaturing.Build();
#ifdef DEBUG
        std::fprintf(stderr, "BEVELTIME round-together defeaturing rounds=%d ms=%lld\n",
            aRounds.Extent(),
            static_cast<long long>(std::chrono::duration_cast<
                std::chrono::milliseconds>(std::chrono::steady_clock::now()
                    - aDefeatureStart).count()));
#endif
        if (!aDefeaturing.IsDone() || aDefeaturing.HasErrors()) {
#ifdef DEBUG
            std::fprintf(stderr, "ROUNDTOGETHER rounds=%d defeaturing failed\n",
                aRounds.Extent());
#endif
            return Standard_False;
        }
        const TopoDS_Shape aSharp = aDefeaturing.Shape();
        if (aSharp.IsNull()) {
            return Standard_False;
        }
        TopTools_IndexedMapOfShape aRoundEdges;
        for (Standard_Integer i = 1; i <= aRounds.Extent(); ++i) {
            TopExp::MapShapes(aRounds(i), TopAbs_EDGE, aRoundEdges);
        }
        // Every edge of the sharp part that comes from an edge outside the
        // removed rounds is known; the others are the sharp edges given back.
        TopTools_MapOfShape aKnown;
        TopTools_IndexedMapOfShape anOldEdges;
        TopExp::MapShapes(theShape, TopAbs_EDGE, anOldEdges);
        for (Standard_Integer i = 1; i <= anOldEdges.Extent(); ++i) {
            const TopoDS_Shape& anOld = anOldEdges(i);
            if (aRoundEdges.Contains(anOld) || aDefeaturing.IsDeleted(anOld)) {
                continue;
            }
            const TopTools_ListOfShape& aModified = aDefeaturing.Modified(anOld);
            if (aModified.IsEmpty()) {
                aKnown.Add(anOld);
            }
            for (TopTools_ListIteratorOfListOfShape anIt(aModified); anIt.More();
                 anIt.Next()) {
                aKnown.Add(anIt.Value());
            }
        }
        TopTools_IndexedMapOfShape aSharpEdges;
        TopExp::MapShapes(aSharp, TopAbs_EDGE, aSharpEdges);
        std::vector<TopoDS_Edge> aToRound;
        TopTools_MapOfShape anAdded;
        Standard_Integer aGivenBack = 0;
        for (Standard_Integer i = 1; i <= aSharpEdges.Extent(); ++i) {
            if (!aKnown.Contains(aSharpEdges(i)) && anAdded.Add(aSharpEdges(i))) {
                aToRound.push_back(TopoDS::Edge(aSharpEdges(i)));
                ++aGivenBack;
            }
        }
        // One sharp edge back per removed round; anything else means the
        // history did not hold and edges nobody picked would be rounded.
        if (aGivenBack == 0 || aGivenBack > aRounds.Extent()) {
#ifdef DEBUG
            std::fprintf(stderr, "ROUNDTOGETHER rounds=%d given back=%d\n",
                aRounds.Extent(), aGivenBack);
#endif
            return Standard_False;
        }
        for (const TopoDS_Edge& anEdge : theEdges) {
            if (aRoundEdges.Contains(anEdge) || aDefeaturing.IsDeleted(anEdge)) {
                continue;
            }
            TopTools_ListOfShape anImages = aDefeaturing.Modified(anEdge);
            if (anImages.IsEmpty()) {
                anImages.Append(anEdge);
            }
            for (TopTools_ListIteratorOfListOfShape anIt(anImages); anIt.More();
                 anIt.Next()) {
                if (aSharpEdges.Contains(anIt.Value()) && anAdded.Add(anIt.Value())) {
                    aToRound.push_back(TopoDS::Edge(anIt.Value()));
                }
            }
        }
        // The same crash guard as every plain round (M14-0), on the sharp part.
        if (fillet_reach::ReachesFarBorder(aSharp, aToRound, theRadius, false)) {
#ifdef DEBUG
            std::fprintf(stderr, "ROUNDTOGETHER rounds=%d edges=%zu far border\n",
                aRounds.Extent(), aToRound.size());
#endif
            return Standard_False;
        }
        BRepFilletAPI_MakeFillet aBuilder(aSharp);
        for (const TopoDS_Edge& anEdge : aToRound) {
            aBuilder.Add(theRadius, anEdge);
        }
#ifdef DEBUG
        const auto aTogetherStart = std::chrono::steady_clock::now();
#endif
        aBuilder.Build();
#ifdef DEBUG
        std::fprintf(stderr, "ROUNDTOGETHER rounds=%d given back=%d edges=%zu built=%d ms=%lld\n",
            aRounds.Extent(), aGivenBack, aToRound.size(), aBuilder.IsDone() ? 1 : 0,
            static_cast<long long>(std::chrono::duration_cast<
                std::chrono::milliseconds>(std::chrono::steady_clock::now()
                    - aTogetherStart).count()));
#endif
        if (!aBuilder.IsDone()) {
            return Standard_False;
        }
        theResult = PlainBevelResultWithoutWrapper(aBuilder.Shape());
        return !theResult.IsNull();
    } catch (...) {
        theResult.Nullify();
        return Standard_False;
    }
}

Standard_Size BevelOperationController::MaxSelectedEdges() noexcept
{
#ifdef DEBUG
    if (const char* aValue = std::getenv("SHAPEYARD_BEVEL_MAX_EDGES")) {
        const long aLimit = std::strtol(aValue, nullptr, 10);
        if (aLimit >= 1 && aLimit <= 1024) {
            return static_cast<Standard_Size>(aLimit);
        }
    }
#endif
    return kMaxSelectedEdges;
}

Standard_Boolean TryResolveCanonicalBevelEdgeTopologyIndexBounded(
	const TopoDS_Shape& theShape,
	const Standard_Size theZeroBasedIndex,
	const Standard_Size theMaximumTopologyOccurrences,
	TopoDS_Edge& theEdge) noexcept
{
	theEdge.Nullify();
	if (theShape.IsNull() || theMaximumTopologyOccurrences == 0
		|| theZeroBasedIndex
			>= theMaximumTopologyOccurrences) {
		return Standard_False;
	}
	try {
		OCC_CATCH_SIGNALS
		Standard_Size anAggregateCount = 0;
		Standard_Size aShapeCount = 0;
		if (!AccumulateBoundedTopologyOccurrences(
				theShape,
				theMaximumTopologyOccurrences,
				theMaximumTopologyOccurrences,
				anAggregateCount,
				aShapeCount)) {
			return Standard_False;
		}
		TopTools_IndexedMapOfShape anEdges;
		TopExp::MapShapes(theShape, TopAbs_EDGE, anEdges);
		if (theZeroBasedIndex
			>= static_cast<Standard_Size>(anEdges.Extent())) {
			return Standard_False;
		}
		theEdge = TopoDS::Edge(anEdges.FindKey(
			static_cast<Standard_Integer>(theZeroBasedIndex + 1)));
		return !theEdge.IsNull();
	} catch (...) {
		theEdge.Nullify();
		return Standard_False;
	}
}

class BevelPreviewWorker final
    : public std::enable_shared_from_this<BevelPreviewWorker> {
public:
    explicit BevelPreviewWorker(
        std::weak_ptr<BevelOperationController> theOwner)
    : myOwner(std::move(theOwner)) {}

    ~BevelPreviewWorker() noexcept
    {
        shutdown();
    }

    Standard_Boolean enqueue(BevelPreviewWorkerRequest theRequest) noexcept
    {
        bool shouldSchedule = false;
        try {
            {
                std::lock_guard<std::mutex> aLock(myMutex);
                if (myStopped || theRequest.cancellation == nullptr) {
                    return Standard_False;
                }
                if (myActiveCancellation != nullptr) {
                    myActiveCancellation->store(
                        true, std::memory_order_relaxed);
                }
                if (myPending.has_value()) {
                    myPending->cancellation->store(
                        true, std::memory_order_relaxed);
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
                auto* aContext = new std::shared_ptr<BevelPreviewWorker>(
                    shared_from_this());
                dispatch_async_f(
                    BevelWorkerQueue(),
                    aContext,
                    &BevelPreviewWorker::DrainTrampoline);
            }
            return Standard_True;
        } catch (...) {
            cancelAll();
            return Standard_False;
        }
    }

    void cancelAll() noexcept
    {
        {
            std::lock_guard<std::mutex> aLock(myMutex);
            if (myActiveCancellation != nullptr) {
                myActiveCancellation->store(
                    true, std::memory_order_relaxed);
            }
            if (myPending.has_value()) {
                myPending->cancellation->store(
                    true, std::memory_order_relaxed);
                myPending.reset();
            }
        }
        myCondition.notify_all();
    }

    void shutdown() noexcept
    {
        {
            std::lock_guard<std::mutex> aLock(myMutex);
            if (myStopped) {
                return;
            }
            myStopped = true;
            if (myActiveCancellation != nullptr) {
                myActiveCancellation->store(
                    true, std::memory_order_relaxed);
            }
            if (myPending.has_value()) {
                myPending->cancellation->store(
                    true, std::memory_order_relaxed);
                myPending.reset();
            }
#ifdef DEBUG
            myDebugBlocked = false;
#endif
        }
        myCondition.notify_all();
    }

    Standard_Boolean isIdle() const noexcept
    {
        try {
            std::lock_guard<std::mutex> aLock(myMutex);
            return myActiveCancellation == nullptr
                && !myPending.has_value();
        } catch (...) {
            return Standard_False;
        }
    }

#ifdef DEBUG
    struct DebugSnapshot {
        std::uint64_t submittedCount = 0;
        std::uint64_t startedCount = 0;
        std::uint64_t completedCount = 0;
        std::uint64_t cancelledCount = 0;
        std::uint64_t pendingReplacementCount = 0;
        Standard_Boolean active = Standard_False;
        Standard_Boolean pending = Standard_False;
        Standard_Boolean lastComputeWasMainThread = Standard_False;
    };

    DebugSnapshot debugSnapshot() const noexcept
    {
        std::lock_guard<std::mutex> aLock(myMutex);
        return {
            mySubmittedCount,
            myStartedCount,
            myCompletedCount,
            myCancelledCount,
            myPendingReplacementCount,
            myActiveCancellation != nullptr,
            myPending.has_value(),
            myLastComputeWasMainThread,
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
        std::weak_ptr<BevelOperationController> owner;
        BevelPreviewWorkerResult result;
    };

    static void DrainTrampoline(void* theContext)
    {
        std::unique_ptr<std::shared_ptr<BevelPreviewWorker>> aContext(
            static_cast<std::shared_ptr<BevelPreviewWorker>*>(theContext));
        (*aContext)->drain();
    }

    static void DeliverTrampoline(void* theContext)
    {
        std::unique_ptr<MainCompletion> aCompletion(
            static_cast<MainCompletion*>(theContext));
        if (const auto anOwner = aCompletion->owner.lock()) {
            anOwner->acceptWorkerResult(std::move(aCompletion->result));
        }
    }

    static BevelPreviewWorkerResult compute(
        const BevelPreviewWorkerRequest& theRequest) noexcept
    {
        BevelPreviewWorkerResult aResult;
        aResult.generation = theRequest.generation;
        aResult.value = theRequest.value;
        aResult.fingerprint = theRequest.fingerprint;
        aResult.computeWasMainThread = pthread_main_np() != 0;
        const auto wasCancelled = [&]() {
            return theRequest.cancellation == nullptr
                || theRequest.cancellation->load(
                    std::memory_order_relaxed);
        };
        if (wasCancelled()) {
            aResult.outcome = BevelPreviewWorkerOutcome::Cancelled;
            aResult.failureKind = BevelFailureKind::None;
            return aResult;
        }

#ifdef DEBUG
        const auto aRequestStart = std::chrono::steady_clock::now();
#endif
        try {
            OCC_CATCH_SIGNALS
            Handle(BevelCancellationIndicator) aProgress =
                new BevelCancellationIndicator(theRequest.cancellation);
            aResult.results.reserve(theRequest.sources.size());
            aResult.retainedResults.reserve(theRequest.sources.size());
            const Standard_Boolean isChamfer = theRequest.value < 0.0;
            const Standard_Real aDistance = std::abs(theRequest.value);
            Standard_Size anAggregateResultTopologyNodes = 0;
            Standard_Size anAggregateResultSolids = 0;
            for (const BevelPreviewWorkerSource& aSource :
                 theRequest.sources) {
                if (wasCancelled() || aSource.shape.IsNull()
                    || aSource.edges.empty()) {
                    aResult.outcome = BevelPreviewWorkerOutcome::Cancelled;
                    aResult.failureKind = BevelFailureKind::None;
                    aResult.results.clear();
                    return aResult;
                }
                // The counts of the parts already built, before this one:
                // a size probe for this part starts from them (CTO 12:55).
                const Standard_Size aNodesBefore =
                    anAggregateResultTopologyNodes;
                const Standard_Size aSolidsBefore = anAggregateResultSolids;
                TopoDS_Shape aCandidate;
                std::shared_ptr<const retained_edge_treatment::DetachedResult>
                    aRetainedResult;
                // R9-C3 (CTO 22 Nov 18:47): an edge where the faces already meet
                // smoothly can take no Bevel at any value; say so (the HintLine),
                // never a bare failed preview.
                if (!aSource.retainedInput) {
                    TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
                    TopExp::MapShapesAndAncestors(
                        aSource.shape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
                    for (const TopoDS_Edge& anEdge : aSource.edges) {
                        if (IsSmoothBevelEdge(aFacesOfEdge, anEdge)) {
                            aResult.failureKind = BevelFailureKind::SmoothEdge;
                            return aResult;
                        }
                    }
                }
                // M14-0 (build 12, 25 Nov): Bevel 2 on a cube with a 2 mm
                // Shell closed the app inside OCCT's fillet builder: a
                // segmentation fault, which no catch below can stop. An amount
                // that reaches the far border of a face beside a selected edge
                // (the rim of a shelled part, a step, a hole near an edge) is
                // refused as too large before any builder is called. A round
                // on one plain part also names the size that fits, exactly as
                // after a refusal by the builder; its probes pass the same
                // guard (PlainBevelBuildsAt).
                // Chest Bevel audit (8 Dec): the edges that run into an earlier
                // round of this size read as reaching a far border; rounded
                // together with that round they build (see the function).
                TopoDS_Shape aRoundedTogetherFirst;
#ifdef DEBUG
                const auto aReachStart = std::chrono::steady_clock::now();
#endif
                const Standard_Boolean aReachesFarBorder =
                    fillet_reach::ReachesFarBorder(
                        aSource.shape, aSource.edges, aDistance, isChamfer);
#ifdef DEBUG
                std::fprintf(stderr, "BEVELTIME far border reach=%d edges=%zu ms=%lld\n",
                    aReachesFarBorder ? 1 : 0, aSource.edges.size(),
                    static_cast<long long>(std::chrono::duration_cast<
                        std::chrono::milliseconds>(std::chrono::steady_clock::now()
                            - aReachStart).count()));
#endif
                if (aReachesFarBorder && !aSource.retainedInput && !isChamfer
                    && !wasCancelled()) {
                    (void)RoundTogetherWithEarlierRounds(aSource.shape,
                        aSource.edges, aDistance, aRoundedTogetherFirst);
                }
                if (aReachesFarBorder && aRoundedTogetherFirst.IsNull()) {
                    // FABLE-REVIEW-2f3f5c7c follow-up 2 (CTO 10:06 16 Dec item 7): on a part the seam split is for,
                    // the size probes below build on the split part, as the round itself would (the exact lid named
                    // no size at 0.3 / 0.4 while the same lid turned named 0.1; iPad boolean-20261216-143820-47537).
                    // The far-border distance checks here stay on the part as it is, and every probe on the split
                    // part asks the guard on the part as it is too (FABLE-REVIEW-152d9e15 follow-up 1, guardShape).
                    BevelPreviewWorkerSource aProbeSource = aSource;
                    // FABLE-REVIEW-152d9e15 follow-up 2: a round on the split part that would not take every picked
                    // edge (Contour 0, the question the direct round asks) names no size.
                    Standard_Boolean aProbeMissesAnEdge = Standard_False;
                    if (!aSource.retainedInput && !isChamfer && !wasCancelled()
                        && FacesWithAnEdgeOnTheSeam(aSource.shape) > 0) {
                        TopoDS_Shape aProbeSplit;
                        std::vector<TopoDS_Edge> aProbeEdges;
                        if (SplitClosedFacesForRound(aSource.shape, aSource.edges, aProbeSplit, aProbeEdges)) {
                            Standard_Integer aNotTaken = 0;
                            try {
                                OCC_CATCH_SIGNALS
                                BRepFilletAPI_MakeFillet aContours(aProbeSplit);
                                for (const TopoDS_Edge& anEdge : aProbeEdges) {
                                    aContours.Add(aDistance, anEdge);
                                }
                                for (const TopoDS_Edge& anEdge : aProbeEdges) {
                                    if (aContours.Contour(anEdge) == 0) {
                                        ++aNotTaken;
                                    }
                                }
                            } catch (...) {
                                aNotTaken = static_cast<Standard_Integer>(aProbeEdges.size());
                            }
                            if (aNotTaken > 0) {
                                aProbeMissesAnEdge = Standard_True;
                            } else {
                                aProbeSource.shape = aProbeSplit;
                                aProbeSource.edges = aProbeEdges;
                                aProbeSource.guardShape = aSource.shape;
                                aProbeSource.guardEdges = aSource.edges;
                            }
#ifdef DEBUG
                            std::fprintf(stderr, "BEVELSEAM far-border split takes %zu of %zu picked edges%s\n",
                                aProbeEdges.size() - static_cast<size_t>(aNotTaken), aProbeEdges.size(),
                                aNotTaken > 0 ? " -> names no size" : "");
#endif
                        }
#ifdef DEBUG
                        std::fprintf(stderr, "BEVELSEAM far-border probes on the split part: %d\n",
                            aProbeSource.shape.IsSame(aSource.shape) ? 0 : 1);
#endif
                    }
                    // Boolean 28 Nov (CTO 10:07): say when NO size fits. The
                    // same edges are tried once at the smallest size the
                    // HintLine names (0.1 mm, or half the amount when that is
                    // smaller); refused there too (by this guard, or by the
                    // builder on a plain part) = no size fits, so the screen
                    // never says "Try a smaller value" for it. A typed 100 mm
                    // on a box, where 3 mm works, stays "too large".
                    const Standard_Real aSmallest =
                        SmallestNamedBevelProbe(aDistance,
                            theRequest.namedSizeStep);
                    if (aSmallest > 0.0) {
                        const Standard_Boolean aSmallestReaches =
                            fillet_reach::ReachesFarBorder(aSource.shape,
                                aSource.edges, aSmallest, isChamfer);
                        Standard_Boolean aSmallestRefused = aSmallestReaches
                            || (!aSource.retainedInput
                                && !PlainBevelBuildsAt(aProbeSource, aSmallest,
                                    isChamfer, theRequest.cancellation,
                                    aNodesBefore, aSolidsBefore,
                                    theRequest.maximumResultTopologyNodes,
                                    theRequest.maximumResultSolids));
                        // Fix list A1, lid 4a (CTO 30 Nov 22:08): a size on
                        // the HintLine's tenth grid can land exactly where an
                        // earlier round of a tenth size meets a face, or on a
                        // seam, and the kernel cannot start a round there (the
                        // 50 mm lid rounded 0.8 with a 0.6 mm inset: 0.05 and
                        // 0.1 fail, 0.19 builds). So when the KERNEL (not this
                        // guard) refused the smallest size, the same edges are
                        // tried once more just off that grid, at 1.9 steps
                        // (0.19 mm), when that is still below the typed amount
                        // and inside the guard. It builds = a smaller value
                        // does fit: "too large", never "no size fits". One
                        // more kernel build, only on this refusal.
#ifdef DEBUG
                        const auto anOffGridStart =
                            std::chrono::steady_clock::now();
                        int anOffGridTried = 0;
#endif
                        if (aSmallestRefused && !aSmallestReaches
                            && !aSource.retainedInput && !wasCancelled()) {
                            const Standard_Real anOffGrid =
                                1.9 * theRequest.namedSizeStep;
                            if (std::isfinite(anOffGrid)
                                && anOffGrid > aSmallest
                                && anOffGrid < aDistance
                                    - Precision::Confusion()
                                && !fillet_reach::ReachesFarBorder(
                                    aSource.shape, aSource.edges, anOffGrid,
                                    isChamfer)
#ifdef DEBUG
                                && (++anOffGridTried > 0)
#endif
                                && PlainBevelBuildsAt(aProbeSource, anOffGrid,
                                    isChamfer, theRequest.cancellation,
                                    aNodesBefore, aSolidsBefore,
                                    theRequest.maximumResultTopologyNodes,
                                    theRequest.maximumResultSolids)) {
                                aSmallestRefused = Standard_False;
                            }
                        }
#ifdef DEBUG
                        std::fprintf(stderr,
                            "A1LID06 smallest=%g reach=%d offgrid=%d "
                            "refused=%d offgrid_ms=%lld request_ms=%lld\n",
                            aSmallest, aSmallestReaches ? 1 : 0,
                            anOffGridTried, aSmallestRefused ? 1 : 0,
                            static_cast<long long>(std::chrono::duration_cast<
                                std::chrono::milliseconds>(
                                std::chrono::steady_clock::now()
                                    - anOffGridStart).count()),
                            static_cast<long long>(std::chrono::duration_cast<
                                std::chrono::milliseconds>(
                                std::chrono::steady_clock::now()
                                    - aRequestStart).count()));
#endif
                        if (wasCancelled()) {
                            aResult.outcome =
                                BevelPreviewWorkerOutcome::Cancelled;
                            aResult.failureKind = BevelFailureKind::None;
                            aResult.results.clear();
                            return aResult;
                        }
                        if (aSmallestRefused) {
                            aResult.failureKind = BevelFailureKind::NoSizeFits;
                            return aResult;
                        }
                    }
                    if (!aSource.retainedInput && !isChamfer && !aProbeMissesAnEdge
                        && theRequest.sources.size() == 1) {
                        ClassifyFailedPlainBevel(
                            aProbeSource, aDistance, Standard_False,
                            theRequest.cancellation,
                            aNodesBefore, aSolidsBefore,
                            theRequest.maximumResultTopologyNodes,
                            theRequest.maximumResultSolids,
                            &aResult.largestFittingValue,
                            theRequest.namedSizeStep);
                    }
                    aResult.failureKind = BevelFailureKind::RadiusRefused;
                    return aResult;
                }
                // FABLE-REVIEW-2f3f5c7c follow-up 2 (CTO 10:06 16 Dec item 7): the part the round is built on (the
                // split part when the seam split was made). The together and hair retries, the size search and the
                // half-size retry after a refusal all use it, so none of them rounds the unsplit part behind the split.
                BevelPreviewWorkerSource aRoundSource = aSource;
                if (!aRoundedTogetherFirst.IsNull()) {
                    aCandidate = aRoundedTogetherFirst;
                } else if (aSource.retainedInput) {
                    retained_edge_treatment::Refusal aRefusal;
                    aRetainedResult = theRequest.retainedAdapter
                        .BuildRetainedBevelPreview(
                            aSource.retainedInput, aRefusal);
                    if (!aRetainedResult) {
                        aResult.failureKind = aRefusal
                                == retained_edge_treatment::Refusal::Clearance
                            ? BevelFailureKind::RadiusRefused
                            : BevelFailureKind::Other;
                        return aResult;
                    }
                    aCandidate = aRetainedResult->result();
                } else if (isChamfer) {
                    const ChamferInput aChamferInput =
                        ChamferInputWithoutFlatSeams(
                            aSource.shape, aSource.edges,
                            aSource.mayMergeFlatSeams,
                            aSource.isObjectSelection);
                    BRepFilletAPI_MakeChamfer aBuilder(aChamferInput.shape);
                    for (const TopoDS_Edge& anEdge : aChamferInput.edges) {
                        aBuilder.Add(aDistance, anEdge);
                    }
#ifdef DEBUG
                    // Fix list A1 (29 Nov): how long the flat build and the
                    // size search after a refusal take, for the joint check.
                    const auto aBuildStart = std::chrono::steady_clock::now();
#endif
                    aBuilder.Build(aProgress->Start());
#ifdef DEBUG
                    std::fprintf(stderr,
                        "BEVELTIME flat build distance=%g edges=%zu done=%d ms=%lld\n",
                        aDistance, aChamferInput.edges.size(),
                        aBuilder.IsDone() ? 1 : 0,
                        static_cast<long long>(std::chrono::duration_cast<
                            std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - aBuildStart).count()));
#endif
                    if (!aBuilder.IsDone()) {
                        // P1 (Fable engine review 6): no value works when the
                        // seam could not be merged on a painted part; say so.
                        if (!aSource.mayMergeFlatSeams
                            && ChamferEdgesWithoutFlatSeams(
                                   aSource.shape, aSource.edges).size()
                                != aSource.edges.size()) {
                            aResult.failureKind =
                                BevelFailureKind::FlatSeamOnPaintedPart;
                            return aResult;
                        }
                        aResult.failureKind = ClassifyFailedPlainChamfer(
                            aSource, aDistance, theRequest.cancellation,
                            aNodesBefore, aSolidsBefore,
                            theRequest.maximumResultTopologyNodes,
                            theRequest.maximumResultSolids);
                        return aResult;
                    }
                    aCandidate = PlainBevelResultWithoutWrapper(aBuilder.Shape());
                    // PP1: Split lines the Object-mode merge removed come back.
                    if (!aCandidate.IsNull()
                        && !aChamferInput.seamsToRestore.empty()) {
                        aCandidate = BevelledWithFlatSeamsRestored(
                            aCandidate, aChamferInput.seamsToRestore,
                            theRequest.cancellation);
                    }
#ifdef DEBUG
                    std::fprintf(stderr, "BEVELTIME %s ms=%lld\n", "flat seams restored",
                        static_cast<long long>(std::chrono::duration_cast<
                            std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - aBuildStart).count()));
#endif
                    // A slanted face's plane frame can flip between two
                    // last-digit versions on every save, so the part never
                    // reads back as written. Settle it here (a last-bit nudge
                    // on this worker's own copy, as Push-pull does) so the
                    // bevelled part saves and reopens to the same bytes.
                    if (!aCandidate.IsNull()) {
                        (void)plane_frames::SettlePlaneFramesForFile(aCandidate);
                    }
#ifdef DEBUG
                    std::fprintf(stderr, "BEVELTIME %s ms=%lld\n", "plane frames settled",
                        static_cast<long long>(std::chrono::duration_cast<
                            std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - aBuildStart).count()));
#endif
                } else {
                    TopoDS_Shape aRoundShape = aSource.shape;
                    std::vector<TopoDS_Edge> aRoundEdges = aSource.edges;
                    Standard_Boolean aSplitMissesAnEdge = Standard_False;
                    // SEAM-REPAIR-NOTE choice A (CTO 15:52 15 Dec): a round face whose seam line carries another
                    // edge (the A1 lid, a flat side ending on a cylinder's seam) is split in two on this worker's
                    // copy before the round, so no seam meets that edge. Measured 15 Dec (iPad
                    // boolean-20261215-164119-59876): the trigger fires only on the lid and seam-reach parts of the
                    // 213 Bevel checks, in 9-25 us; the exact lid's 0.10 / 0.15 / 0.19 then round inside (0.04 /
                    // 0.11 / 0.20 mm3 removed) instead of the patches. Other parts take the path they took before.
                    {
#ifdef DEBUG
                        const auto aSeamStart = std::chrono::steady_clock::now();
#endif
                        const Standard_Integer anOnSeam = FacesWithAnEdgeOnTheSeam(aSource.shape);
#ifdef DEBUG
                        if (anOnSeam > 0 || std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM") != nullptr) {
                            std::fprintf(stderr, "BEVELSEAM trigger faces=%d edges=%zu r=%g us=%lld\n",
                                anOnSeam, aSource.edges.size(), aDistance,
                                static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                                    std::chrono::steady_clock::now() - aSeamStart).count()));
                        }
#endif
                        Standard_Boolean aSplitAllowed = Standard_True;
#ifdef DEBUG
                        aSplitAllowed = std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM_NO_SPLIT") == nullptr;
#endif
                        if (anOnSeam > 0 && aSplitAllowed) {
                            TopoDS_Shape aSplit;
                            std::vector<TopoDS_Edge> aSplitEdges;
                            Standard_Boolean aMade = SplitClosedFacesForRound(
                                aSource.shape, aSource.edges, aSplit, aSplitEdges);
#ifdef DEBUG
                            std::fprintf(stderr, "BEVELSEAM split made=%d edges %zu->%zu\n", aMade ? 1 : 0,
                                aSource.edges.size(), aSplitEdges.size());
                            if (aMade && std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM_VOLUME") != nullptr) {
                                for (const Standard_Real anEps : {1.0e-9, 1.0e-12}) {
                                    GProp_GProps aWhole, aSplitProps;
                                    const Standard_Real e1 = BRepGProp::VolumeProperties(aSource.shape, aWhole, anEps,
                                        Standard_False, Standard_False);
                                    const Standard_Real e2 = BRepGProp::VolumeProperties(aSplit, aSplitProps, anEps,
                                        Standard_False, Standard_False);
                                    std::fprintf(stderr, "BEVELSEAM volume eps=%g part=%.9f (err %g) split=%.9f (err %g) "
                                        "split-part=%.9f\n", anEps, aWhole.Mass(), e1, aSplitProps.Mass(), e2,
                                        aSplitProps.Mass() - aWhole.Mass());
                                }
                                GProp_GProps aPlain;
                                BRepGProp::VolumeProperties(aSplit, aPlain);
                                GProp_GProps aPlainWhole;
                                BRepGProp::VolumeProperties(aSource.shape, aPlainWhole);
                                std::fprintf(stderr, "BEVELSEAM volume gauss part=%.9f split=%.9f split-part=%.9f\n",
                                    aPlainWhole.Mass(), aPlain.Mass(), aPlain.Mass() - aPlainWhole.Mass());
                            }
#endif
                            // FABLE-REVIEW-a29bd41c follow-up 5 (CTO 20:10 15 Dec): ask the kernel whether a round
                            // on the split part takes every picked edge (Contour 0 = not taken). One not taken = the
                            // round would leave a picked edge sharp and report success: no split.
                            if (aMade) {
                                Standard_Integer aNotTaken = 0;
                                try {
                                    OCC_CATCH_SIGNALS
                                    BRepFilletAPI_MakeFillet aProbe(aSplit);
                                    for (const TopoDS_Edge& anEdge : aSplitEdges) {
                                        aProbe.Add(aDistance, anEdge);
                                    }
                                    for (const TopoDS_Edge& anEdge : aSplitEdges) {
                                        if (aProbe.Contour(anEdge) == 0) {
                                            ++aNotTaken;
                                        }
                                    }
                                } catch (...) {
                                    aNotTaken = static_cast<Standard_Integer>(aSplitEdges.size());
                                }
#ifdef DEBUG
                                std::fprintf(stderr, "BEVELSEAM round takes %zu of %zu picked edges%s\n",
                                    aSplitEdges.size() - static_cast<size_t>(aNotTaken), aSplitEdges.size(),
                                    aNotTaken > 0 ? " -> no split" : "");
#endif
                                if (aNotTaken > 0) {
                                    aMade = Standard_False;
                                    aSplitMissesAnEdge = Standard_True;
                                }
                            }
                            if (aMade) {
                                aRoundShape = aSplit;
                                aRoundEdges = aSplitEdges;
                                aRoundSource.shape = aRoundShape;
                                aRoundSource.edges = aRoundEdges;
                                aRoundSource.guardShape = aSource.shape;
                                aRoundSource.guardEdges = aSource.edges;
                            }
                        }
                    }
                    // FABLE-REVIEW-a29bd41c item 6 (CTO 04:00 16 Dec item 4): the round on the split part would miss
                    // a picked edge, and the unsplit round on such a part is the known wrong part (the exact lid at
                    // 0.19 removed 210 mm3 and said it worked). Refuse with the whole-part sentence ("Bevel can't be
                    // made on this part. Try Edge mode."), nothing changes.
                    Standard_Boolean aRefuseLostEdge = aSplitMissesAnEdge;
#ifdef DEBUG
                    if (aRefuseLostEdge && std::getenv("SHAPEYARD_DEBUG_BEVEL_SEAM_NO_REFUSE") != nullptr) {
                        aRefuseLostEdge = Standard_False;
                    }
                    if (aSplitMissesAnEdge) {
                        std::fprintf(stderr, "BEVELSEAM split misses an edge: %s\n",
                            aRefuseLostEdge ? "refused" : "unsplit round (debug switch)");
                    }
#endif
                    if (aRefuseLostEdge) {
                        aResult.failureKind = BevelFailureKind::NoSizeFits;
                        return aResult;
                    }
                    BRepFilletAPI_MakeFillet aBuilder(aRoundShape);
                    for (const TopoDS_Edge& anEdge : aRoundEdges) {
                        aBuilder.Add(aDistance, anEdge);
                    }
#ifdef DEBUG
                    const auto aPlainStart = std::chrono::steady_clock::now();
#endif
                    aBuilder.Build(aProgress->Start());
#ifdef DEBUG
                    std::fprintf(stderr, "BEVELTIME plain round edges=%zu done=%d cancelled=%d ms=%lld\n",
                        aSource.edges.size(), aBuilder.IsDone() ? 1 : 0,
                        wasCancelled() ? 1 : 0,
                        static_cast<long long>(std::chrono::duration_cast<
                            std::chrono::milliseconds>(std::chrono::steady_clock::now()
                                - aPlainStart).count()));
#endif
                    TopoDS_Shape aRoundedTogether;
                    if (!aBuilder.IsDone()
                        && !wasCancelled()
                        && RoundTogetherWithEarlierRounds(aRoundSource.shape,
                               aRoundSource.edges, aDistance, aRoundedTogether)) {
                        aCandidate = aRoundedTogether;
                    }
                    // Fix list A1, the lid: a round refused only because it
                    // could not start is tried once a hair smaller (see
                    // RoundAHairInsideAnExactLanding); kept only when it is
                    // one valid solid within the limits that passes
                    // HairRoundIsPlausible. Anything else refuses as before.
                    TopoDS_Shape aHairInside;
                    if (!aBuilder.IsDone() && aCandidate.IsNull()
                        && !wasCancelled()) {
                        aHairInside = RoundAHairInsideAnExactLanding(
                            aBuilder, aRoundSource.shape, aRoundSource.edges, aDistance,
                            theRequest.namedSizeStep, theRequest.cancellation);
                        Standard_Size aHairNodes = 0;
                        Standard_Size aHairSolids = 0;
                        if (!aHairInside.IsNull()
                            && (!IsValidSolidResult(aHairInside,
                                    theRequest.maximumResultTopologyNodes,
                                    theRequest.maximumResultSolids,
                                    aHairNodes, aHairSolids)
                                || aHairSolids != 1)) {
                            aHairInside.Nullify();
                        }
                        if (!aHairInside.IsNull()) {
                            aCandidate = aHairInside;
                        }
                    }
                    if (aBuilder.IsDone() || !aCandidate.IsNull()) {
                        if (aCandidate.IsNull()) {
                            aCandidate = PlainBevelResultWithoutWrapper(aBuilder.Shape());
#ifdef DEBUG
                            if (std::getenv("SHAPEYARD_DEBUG_BEVEL_NET") != nullptr) {
                                const auto aNetStart = std::chrono::steady_clock::now();
                                Standard_Real aWorst = 0.0;
                                Standard_Integer aPoints = 0;
                                const Standard_Boolean aPasses = RoundPassesTheLastNet(aRoundShape, aCandidate,
                                    aBuilder, aRoundEdges, aDistance, aWorst, aPoints);
                                std::fprintf(stderr, "BEVELNET passes=%d worst=%.5f r=%g points=%d edges=%zu us=%lld\n",
                                    aPasses ? 1 : 0, aWorst, aDistance, aPoints, aRoundEdges.size(),
                                    static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                                        std::chrono::steady_clock::now() - aNetStart).count()));
                            }
#endif
#ifdef DEBUG
                            if (std::getenv("SHAPEYARD_DEBUG_BEVEL_FACES") != nullptr) {
                                DebugPrintRoundFaces("direct", aSource.shape, aCandidate,
                                    aBuilder, aSource.edges);
                            }
#endif
#ifdef DEBUG
                            // CTO rule 15 Dec: the bounds guard of 23:09 14 Dec
                            // (refuse a direct round that stands out of its part)
                            // also refused a right part, the orange+grey Join at
                            // 2.0, whose exact box is loose (0.053 mm) while its
                            // points stay inside (0.0036 mm); it is out of the
                            // hand-in. Debug runs can still read what it would
                            // say, with its time, and the round-together build.
                            if (std::getenv("SHAPEYARD_DEBUG_BEVEL_BOUNDS") != nullptr) {
                                TopoDS_Shape aTogether;
                                const Standard_Boolean aMade = RoundTogetherWithEarlierRounds(
                                    aSource.shape, aSource.edges, aDistance, aTogether);
                                DebugPrintBoundsGrowth("together", aSource.shape,
                                    aMade ? aTogether : TopoDS_Shape());
                                const auto aGuardStart = std::chrono::steady_clock::now();
                                const Standard_Boolean aStaysInside = RoundStaysInsideItsPart(
                                    aSource.shape, aCandidate, aDistance);
                                std::fprintf(stderr, "BEVELTIME bounds reading edges=%zu inside=%d us=%lld\n",
                                    aSource.edges.size(), aStaysInside ? 1 : 0,
                                    static_cast<long long>(std::chrono::duration_cast<
                                        std::chrono::microseconds>(std::chrono::steady_clock::now()
                                            - aGuardStart).count()));
                            }
#endif
                        }
#ifdef DEBUG
                        if (std::getenv("SHAPEYARD_DEBUG_BEVEL_MESH_ALL") != nullptr) {
                            DebugPrintMeshGuardReading(aSource.shape, aCandidate,
                                aDistance, aSource.edges.size());
                        }
#endif
                    } else {
                        // K11 (CTO 19 Nov 12:35): a round on one part also
                        // finds the largest size that builds, for the hint.
                        Standard_Real* aLargest =
                            theRequest.sources.size() == 1
                                ? &aResult.largestFittingValue
                                : nullptr;
                        if (fillet_failure::IsClearanceRefusal(aBuilder)) {
                            if (aLargest != nullptr) {
                                ClassifyFailedPlainBevel(
                                    aRoundSource, aDistance, Standard_False,
                                    theRequest.cancellation,
                                    aNodesBefore, aSolidsBefore,
                                    theRequest.maximumResultTopologyNodes,
                                    theRequest.maximumResultSolids,
                                    aLargest, theRequest.namedSizeStep);
                            }
                            aResult.failureKind =
                                BevelFailureKind::RadiusRefused;
                        } else {
                            aResult.failureKind = ClassifyFailedPlainBevel(
                                aRoundSource, aDistance, Standard_False,
                                theRequest.cancellation,
                                aNodesBefore, aSolidsBefore,
                                theRequest.maximumResultTopologyNodes,
                                theRequest.maximumResultSolids,
                                aLargest, theRequest.namedSizeStep);
                        }
                        return aResult;
                    }
                }
                if (wasCancelled()) {
                    aResult.outcome = BevelPreviewWorkerOutcome::Cancelled;
                    aResult.failureKind = BevelFailureKind::None;
                    aResult.results.clear();
                    return aResult;
                }
#ifdef DEBUG
                const auto aCheckStart = std::chrono::steady_clock::now();
                const auto aCheckMs = [&]() {
                    return static_cast<long long>(std::chrono::duration_cast<
                        std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - aCheckStart).count());
                };
#endif
                const bool aValidResult = !aCandidate.IsNull()
                    && !aCandidate.IsSame(aSource.shape)
                    && IsValidSolidResult(
                        aCandidate,
                        theRequest.maximumResultTopologyNodes,
                        theRequest.maximumResultSolids,
                        anAggregateResultTopologyNodes,
                        anAggregateResultSolids);
#ifdef DEBUG
                std::fprintf(stderr, "BEVELTIME validity valid=%d ms=%lld\n",
                    aValidResult ? 1 : 0, aCheckMs());
#endif
                if (!aValidResult) {
                    // A plain chamfer may "build" a broken solid when the
                    // distance runs past a neighbouring edge (phone stand:
                    // Bevel 2 on a 2 mm Push-pull step).
                    if (!aSource.retainedInput
                        && !aCandidate.IsNull()
                        && !aCandidate.IsSame(aSource.shape)) {
                        // Fix list A1 (29 Nov): a broken result at or below
                        // the smallest size the HintLine names (0.1 mm) is
                        // tried once at half the amount; broken there too =
                        // no size fits, without the size search (on boolean's
                        // joint that search outlived 40 s and held up every
                        // Bevel after it).
                        const Standard_Real aStep = theRequest.namedSizeStep;
                        if (std::isfinite(aStep)
                            && aStep > Precision::Confusion()
                            && aDistance <= aStep + Precision::Confusion()) {
                            const Standard_Real aHalf =
                                SmallestNamedBevelProbe(aDistance, aStep);
                            const Standard_Boolean aHalfRefused =
                                !(aHalf > 0.0)
                                || !PlainBevelBuildsAt(aRoundSource, aHalf,
                                    isChamfer, theRequest.cancellation,
                                    aNodesBefore, aSolidsBefore,
                                    theRequest.maximumResultTopologyNodes,
                                    theRequest.maximumResultSolids);
                            if (wasCancelled()) {
                                aResult.outcome =
                                    BevelPreviewWorkerOutcome::Cancelled;
                                aResult.failureKind = BevelFailureKind::None;
                                aResult.results.clear();
                                return aResult;
                            }
                            if (aHalfRefused) {
                                aResult.failureKind =
                                    BevelFailureKind::NoSizeFits;
                                return aResult;
                            }
                        }
                        aResult.failureKind = ClassifyFailedPlainBevel(
                            aRoundSource, aDistance, isChamfer,
                            theRequest.cancellation,
                            aNodesBefore, aSolidsBefore,
                            theRequest.maximumResultTopologyNodes,
                            theRequest.maximumResultSolids,
                            !isChamfer && theRequest.sources.size() == 1
                                ? &aResult.largestFittingValue
                                : nullptr,
                            theRequest.namedSizeStep);
#ifdef DEBUG
                        std::fprintf(stderr,
                            "BEVELTIME size search kind=%d ms=%lld\n",
                            static_cast<int>(aResult.failureKind), aCheckMs());
#endif
                    }
                    return aResult;
                }
                aResult.results.push_back(std::move(aCandidate));
                aResult.retainedResults.push_back(
                    std::move(aRetainedResult));
            }
            if (aResult.results.size() != theRequest.sources.size()) {
                aResult.results.clear();
                aResult.retainedResults.clear();
                return aResult;
            }
            aResult.outcome = BevelPreviewWorkerOutcome::Success;
            aResult.failureKind = BevelFailureKind::None;
            return aResult;
        } catch (...) {
            aResult.results.clear();
            return aResult;
        }
    }

    void drain() noexcept
    {
        for (;;) {
            BevelPreviewWorkerRequest aRequest;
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

            BevelPreviewWorkerResult aResult = compute(aRequest);
            {
                std::lock_guard<std::mutex> aLock(myMutex);
                myActiveCancellation.reset();
                ++myCompletedCount;
                myLastComputeWasMainThread = aResult.computeWasMainThread;
                if (aResult.outcome
                    == BevelPreviewWorkerOutcome::Cancelled) {
                    ++myCancelledCount;
                }
            }
            try {
                auto* aCompletion = new MainCompletion{
                    myOwner,
                    std::move(aResult),
                };
                dispatch_async_f(
                    dispatch_get_main_queue(),
                    aCompletion,
                    &BevelPreviewWorker::DeliverTrampoline);
            } catch (...) {
            }
        }
    }

private:
    std::weak_ptr<BevelOperationController> myOwner;
    mutable std::mutex myMutex;
    std::condition_variable myCondition;
    std::optional<BevelPreviewWorkerRequest> myPending;
    std::shared_ptr<std::atomic_bool> myActiveCancellation;
    bool myDrainScheduled = false;
    bool myStopped = false;
    std::uint64_t mySubmittedCount = 0;
    std::uint64_t myStartedCount = 0;
    std::uint64_t myCompletedCount = 0;
    std::uint64_t myCancelledCount = 0;
    std::uint64_t myPendingReplacementCount = 0;
    Standard_Boolean myLastComputeWasMainThread = Standard_False;
#ifdef DEBUG
    bool myDebugBlocked = false;
#endif
};

BevelOperationController::BevelOperationController(
    Handle(AIS_InteractiveContext) theContext,
    Handle(OcctDocument) theDocument)
: myContext(std::move(theContext)),
  myDoc(std::move(theDocument))
{
    try {
        mySources.reserve(kMaxSourceBodies);
        myPreviewResults.reserve(kMaxSourceBodies);
    } catch (...) {
        myStateValid = Standard_False;
    }
}

BevelOperationController::~BevelOperationController() noexcept
{
    if (myGeneration != std::numeric_limits<std::uint64_t>::max()) {
        ++myGeneration;
    }
    if (myWorker != nullptr) {
        myWorker->shutdown();
        myWorker.reset();
    }
    myPreviewStateChangedCallback = {};
}

void BevelOperationController::setPreviewStateChangedCallback(
    std::function<void()> theCallback)
{
    myPreviewStateChangedCallback = std::move(theCallback);
}

void BevelOperationController::setRetainedAdapter(
    RetainedBevelAdapter theAdapter) noexcept
{
    if (!hasActiveOperation()) {
        myRetainedAdapter = std::move(theAdapter);
    }
}

void BevelOperationController::notifyPreviewStateChanged() noexcept
{
    try {
        if (myPreviewStateChangedCallback) {
            myPreviewStateChangedCallback();
        }
    } catch (...) {
    }
}

namespace {
//! Fable review 65a98a00 item 3: the tool-availability questions (canBegin, canBeginRound) run on
//! every selection change and the joined-side tidy never changes their yes or no, so they skip it;
//! begin keeps it. Main thread only; set for the length of one question.
thread_local bool tBevelAvailabilityOnly = false;
struct AvailabilityOnly {
    const bool myWas = tBevelAvailabilityOnly;
    AvailabilityOnly() noexcept { tBevelAvailabilityOnly = true; }
    ~AvailabilityOnly() { tBevelAvailabilityOnly = myWas; }
};
} // namespace

Standard_Boolean BevelOperationController::canBegin(
    const std::vector<BevelSourceSelection>& theSelection) const noexcept
{
    if (hasActiveOperation()
        && !canAtomicallyReplaceSelectingSources()) {
        return Standard_False;
    }
    std::vector<Source> aSources;
    const AvailabilityOnly anAvailabilityOnly;
    return tryPrepareSources(theSelection, aSources);
}

Standard_Boolean BevelOperationController::canBeginRound(
    const std::vector<BevelSourceSelection>& theSelection) const noexcept
{
    if (theSelection.size() != 1) {
        return Standard_False;
    }
    std::vector<Source> aSources;
    const AvailabilityOnly anAvailabilityOnly;
    return (!hasActiveOperation() || canAtomicallyReplaceSelectingSources())
        && tryPrepareSources(theSelection, aSources)
        && aSources.size() == 1;
}

//! Join seam, step 1 (option B): the picked edges followed onto the part with its touching flat
//! pieces made one face each. Leaves the three outputs unchanged when there is nothing to tidy or
//! any doubt.
static void TidyJoinedSidesForBevel(const Handle(OcctDocument)& myDoc, const TDF_Label& theLabel,
    TopoDS_Shape& theShape, std::vector<TopoDS_Edge>& theEdges,
    std::vector<Standard_Size>& theEdgeTopologyIndices) noexcept
{
    try {
        OCC_CATCH_SIGNALS
        if (myDoc.IsNull() || theShape.IsNull() || theEdges.empty()) return;
        const core3d::CheckedBitsGuard aKeepSourceBits({theShape});
        TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
        TopExp::MapShapesAndAncestors(theShape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
        std::vector<TopoDS_Face> aBeside;
        TopTools_MapOfShape aSeen;
        for (const TopoDS_Edge& anEdge : theEdges) {
            const Standard_Integer anIndex = aFacesOfEdge.FindIndex(anEdge);
            if (anIndex <= 0) return;
            for (TopTools_ListIteratorOfListOfShape aFace(aFacesOfEdge.FindFromIndex(anIndex));
                 aFace.More(); aFace.Next()) {
                if (aSeen.Add(aFace.Value())) aBeside.push_back(TopoDS::Face(aFace.Value()));
            }
        }
        TopoDS_Shape aTidied;
        std::vector<TopoDS_Face> anUnusedSides;
        std::vector<Standard_Size> anUnusedIndices;
        if (aBeside.empty()
            || !myDoc->TidiedBooleanResultForShell(theLabel, theShape, aBeside,
                aTidied, anUnusedSides, anUnusedIndices)
            || aTidied.IsNull() || aTidied.ShapeType() != TopAbs_SOLID) return;
        // Each picked piece lies on exactly one edge of the tidied solid: the whole edge. Two
        // pieces of one edge are that one edge. None, two, or a curved edge: no tidy at all.
        TopTools_IndexedMapOfShape aTidiedEdges;
        TopExp::MapShapes(aTidied, TopAbs_EDGE, aTidiedEdges);
        Bnd_Box aBox; BRepBndLib::Add(aTidied, aBox);
        const Standard_Real aTolerance = aBox.IsVoid() ? 1.0e-6 : 1.0e-5 * std::sqrt(aBox.SquareExtent());
        std::vector<TopoDS_Edge> anEdges;
        std::vector<Standard_Size> anIndices;
        for (const TopoDS_Edge& aPiece : theEdges) {
            BRepAdaptor_Curve aPieceCurve(aPiece);
            const gp_Pnt aMiddle = aPieceCurve.Value(
                0.5 * (aPieceCurve.FirstParameter() + aPieceCurve.LastParameter()));
            Standard_Integer aMatch = 0;
            for (Standard_Integer anIndex = 1; anIndex <= aTidiedEdges.Extent(); ++anIndex) {
                const TopoDS_Edge& aCandidate = TopoDS::Edge(aTidiedEdges(anIndex));
                if (BRep_Tool::Degenerated(aCandidate)) continue;
                BRepExtrema_DistShapeShape aDistance(
                    BRepBuilderAPI_MakeVertex(aMiddle).Vertex(), aCandidate);
                if (!aDistance.IsDone() || aDistance.Value() > aTolerance) continue;
                if (aMatch != 0) return;
                aMatch = anIndex;
            }
            if (aMatch == 0) return;
            if (std::find(anIndices.begin(), anIndices.end(),
                    static_cast<Standard_Size>(aMatch - 1)) != anIndices.end()) continue;
            const TopoDS_Edge aWhole = TopoDS::Edge(aTidiedEdges(aMatch));
            if (!IsBevelEdgeEligible(aWhole)) return;
            anEdges.push_back(aWhole);
            anIndices.push_back(static_cast<Standard_Size>(aMatch - 1));
        }
        if (anEdges.empty()) return;
        theShape = aTidied;
        theEdges = std::move(anEdges);
        theEdgeTopologyIndices = std::move(anIndices);
    } catch (...) {
    }
}

Standard_Boolean BevelOperationController::tryPrepareSources(
    const std::vector<BevelSourceSelection>& theSelection,
    std::vector<Source>& theSources) const noexcept
{
    theSources.clear();
    if (myContext.IsNull() || myDoc.IsNull() || theSelection.empty()
        || theSelection.size() > kMaxSourceBodies) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        if (aDocument.IsNull() || aDocument->HasOpenCommand()
            || aDocument->GetUndoLimit() == 0) {
            return Standard_False;
        }

        std::vector<Source> aSources;
        aSources.reserve(theSelection.size());
        std::set<std::string> anIdentifiers;
        Standard_Size anAggregateNodes = 0;
        Standard_Size anEdgeCount = 0;
#ifdef DEBUG
        const Standard_Size anAggregateLimit =
            myDebugMaximumCaptureTopologyNodes;
        const Standard_Size aPerSourceLimit = std::min(
            kMaxSourceTopologyNodes,
            myDebugMaximumCaptureTopologyNodes);
#else
        const Standard_Size anAggregateLimit = kMaxCaptureTopologyNodes;
        const Standard_Size aPerSourceLimit = kMaxSourceTopologyNodes;
#endif
        for (const BevelSourceSelection& aSelection : theSelection) {
            const Standard_Integer anObjectSelectionMode =
                AIS_Shape::SelectionMode(TopAbs_SHAPE);
            const Standard_Integer aFaceSelectionMode =
                AIS_Shape::SelectionMode(TopAbs_FACE);
            const Standard_Integer anEdgeSelectionMode =
                AIS_Shape::SelectionMode(TopAbs_EDGE);
            if (aSelection.original.IsNull()
                || aSelection.original->Shape().IsNull()
                || aSelection.documentLabel.IsNull()
                || aSelection.documentLabel.Data()
                    != aDocument->GetData()
                || aSelection.edges.empty()
                || aSelection.edges.size() > MaxSelectedEdges()
                || (!aSelection.edgeTopologyIndices.empty()
                    && aSelection.edgeTopologyIndices.size()
                        != aSelection.edges.size())
                || (aSelection.selectionMode != anObjectSelectionMode
                    && aSelection.selectionMode != aFaceSelectionMode
                    && aSelection.selectionMode != anEdgeSelectionMode)
                || !IsBRepModelingLabel(
                    myDoc, aSelection.documentLabel, Standard_True)
                || !myDoc->IsPresentationEditable(aSelection.original)
                || !myDoc->ShapeLabel(aSelection.original).IsEqual(
                    aSelection.documentLabel)
                || !myContext->IsDisplayed(aSelection.original)) {
                return Standard_False;
            }
            const TopoDS_Shape aPresentedShape = aSelection.original->Shape();
            // App Store 5.34.1 stored a Union/Subtract result as a compound
            // around its one solid: the Bevel is built on that solid.
            TopoDS_Shape aShape = aPresentedShape;
            while (!aShape.IsNull() && aShape.ShapeType() == TopAbs_COMPOUND) {
                TopoDS_Iterator anOnly(aShape);
                if (!anOnly.More()) break;
                const TopoDS_Shape aChild = anOnly.Value();
                anOnly.Next();
                if (anOnly.More()) break;
                aShape = aChild;
            }
            const TopoDS_Shape aStoredShape =
                XCAFDoc_ShapeTool::GetShape(aSelection.documentLabel);
            const gp_Trsf aCapturedTransform =
                aSelection.original->LocalTransformation();
            gp_Trsf aPersistedTransform;
            Standard_Size aSourceSolidCount = 0;
            Standard_Size aSourceTopologyNodeCount = 0;
            if (aStoredShape.IsNull() || !aStoredShape.IsEqual(aPresentedShape)
                || aShape.ShapeType() != TopAbs_SOLID
                || !myDoc->TryObjectTransformForLabel(
                    aSelection.documentLabel, aPersistedTransform)
                || !TransformsMatch(
                    aPersistedTransform, aCapturedTransform)
                || !AccumulateBoundedTopologyOccurrences(
                    aShape,
                    aPerSourceLimit,
                    anAggregateLimit,
                    anAggregateNodes,
                    aSourceTopologyNodeCount)
                || HasStyledXCAFSubshape(
                    aDocument,
                    aSelection.documentLabel,
                    kMaxStyledSubshapeLabels, Standard_True)
                || !HasOnlySolidBranches(
                    aShape,
                    aPerSourceLimit,
                    1,
                    aSourceSolidCount)
                || aSourceSolidCount != 1
                || !BRepCheck_Analyzer(
                    aShape, Standard_True).IsValid()) {
                return Standard_False;
            }
            TopTools_IndexedMapOfShape anEdges;
            TopExp::MapShapes(aShape, TopAbs_EDGE, anEdges);
            TopTools_IndexedMapOfShape aUniqueSelectedEdges;
            std::vector<TopoDS_Edge> aCanonicalEdges;
            std::vector<Standard_Size> aCanonicalEdgeIndices;
            aCanonicalEdges.reserve(aSelection.edges.size());
            aCanonicalEdgeIndices.reserve(aSelection.edges.size());
            const Standard_Boolean requireExactSelectedEdgeOrientation =
                aSelection.selectionMode == anEdgeSelectionMode;
            for (const TopoDS_Edge& anEdge : aSelection.edges) {
                const Standard_Integer anIndex =
                    anEdge.IsNull() ? 0 : anEdges.FindIndex(anEdge);
                if (anIndex <= 0) {
                    return Standard_False;
                }
                const TopoDS_Edge aCanonicalEdge =
                    TopoDS::Edge(anEdges.FindKey(anIndex));
                if (aCanonicalEdge.IsNull()
                    || (requireExactSelectedEdgeOrientation
                        && !aCanonicalEdge.IsEqual(anEdge))
                    || aUniqueSelectedEdges.Contains(aCanonicalEdge)
                    || !IsBevelEdgeEligible(aCanonicalEdge)) {
                    return Standard_False;
                }
                aUniqueSelectedEdges.Add(aCanonicalEdge);
                aCanonicalEdges.push_back(aCanonicalEdge);
                aCanonicalEdgeIndices.push_back(
                    static_cast<Standard_Size>(anIndex - 1));
            }
            if (anEdgeCount > MaxSelectedEdges()
                    - aCanonicalEdges.size()) {
                return Standard_False;
            }
            anEdgeCount += aCanonicalEdges.size();
            const std::string anIdentifier =
                myDoc->EntityIdentifierForLabel(aSelection.documentLabel);
            const std::string aDefinitionIdentifier =
                myDoc->DefinitionIdentifierForLabel(
                    aSelection.documentLabel);
            if (anIdentifier.empty() || aDefinitionIdentifier.empty()
                || !anIdentifiers.insert(anIdentifier).second) {
                return Standard_False;
            }
            Source aSource;
            aSource.hasFaceLooks = HasSubshapeLook(
                aDocument, aSelection.documentLabel,
                kMaxStyledSubshapeLabels);
            aSource.original = aSelection.original;
            aSource.label = aSelection.documentLabel;
            aSource.shape = aShape;
            aSource.stored = aPresentedShape;
            aSource.edges = std::move(aCanonicalEdges);
            aSource.edgeTopologyIndices =
                std::move(aCanonicalEdgeIndices);
            const bool hasRetainedCapture =
                bool(aSelection.retainedCapture)
                && bool(aSelection.retainedCapture->snapshot);
            const auto coverage=myDoc->RetainedRecipeCoverageForLabel(aSelection.documentLabel);
            // A fresh Join/Cut result (its only record is the Boolean originals record) is
            // bevelled as the solid it is; the record goes in the Bevel command (editor lane
            // 15 Nov 01:35: no Bevel after Union).
            TDF_Label aBakedBooleanRecord;
            const bool bakesBooleanResult = !hasRetainedCapture
                && myDoc->BooleanResultRecordForBake(aSelection.documentLabel, aBakedBooleanRecord);
            // A standalone saved Hole is baked inside this tool's own Apply
            // command (PrepareBooleanResultForFaceEdit), exactly as Push-pull
            // does; Undo restores the resizable hole record.
            const Standard_Boolean bakesSavedCut = !hasRetainedCapture
                && !bakesBooleanResult
                && coverage == OcctRetainedRecipeCoverage::PresentOutsideP4Coverage
                && myDoc->CanBakeRecordForFaceEdit(aSelection.documentLabel);
            // Spin Bevel (CTO 1 Dec 07:00): a part made with Spin is bevelled as the
            // solid it is; the Apply replaces its shape and its Spin record stays,
            // not current (Edit spin says it was changed after it was spun).
            // Also when that record is already not current (CTO 1 Dec 10:50).
            Standard_Boolean spinWasCurrent = Standard_False;
            const Standard_Boolean bevelsSpunSolid = !hasRetainedCapture
                && !bakesBooleanResult && !bakesSavedCut
                && (coverage == OcctRetainedRecipeCoverage::CurrentProfile
                    || coverage == OcctRetainedRecipeCoverage::PresentOutsideP4Coverage)
                && myDoc->IsSpunProfileForPlainBevel(aSelection.documentLabel, spinWasCurrent);
            if ((hasRetainedCapture
                    && (!RetainedBevelCoverageMatches(
                            coverage, aSelection.retainedCapture)
                        || theSelection.size() != 1
                        || !myRetainedAdapter))
                || (!hasRetainedCapture && !bakesBooleanResult && !bakesSavedCut
                    && !bevelsSpunSolid
                    && coverage != OcctRetainedRecipeCoverage::Absent)) {
                return Standard_False;
            }
            aSource.bakedBooleanRecord = aBakedBooleanRecord;
            aSource.bevelsSpunSolid = bevelsSpunSolid;
            aSource.spinWasCurrent = bevelsSpunSolid && spinWasCurrent;
            aSource.retainedCapture=aSelection.retainedCapture;
            aSource.bakesSavedCut=bakesSavedCut;
            aSource.bakesRamp=myDoc->HasVariableRadiusFilletOwner(
                aSelection.documentLabel);
            if (!aSelection.edgeTopologyIndices.empty()
                && aSelection.edgeTopologyIndices
                    != aSource.edgeTopologyIndices) {
                return Standard_False;
            }
            if (bakesBooleanResult && !tBevelAvailabilityOnly) {
                // Join seam, step 1 (CTO 12 Dec 18:45, option B): a Join/Cut that keeps its parts
                // keeps the flat sides its parts share in pieces, and an edge along such a side in
                // pieces split at the seam. A person sees one edge and taps one piece of it: the
                // whole edge bevels. The Bevel is built on the part with those pieces made one face
                // each (the plain Join's tidy, with its guards), the solid Apply bakes anyway. Read
                // only; nothing to tidy, or any doubt: the stored solid and the picked pieces.
                TidyJoinedSidesForBevel(myDoc, aSelection.documentLabel,
                    aSource.shape, aSource.edges, aSource.edgeTopologyIndices);
            }
            aSource.transform = aCapturedTransform;
            aSource.selectionMode = aSelection.selectionMode;
            aSource.entityIdentifier = anIdentifier;
            aSource.definitionIdentifier = aDefinitionIdentifier;
            aSource.topologyNodeCount = aSourceTopologyNodeCount;
            // From the solid the Bevel is built on (the tidied joined part when it was tidied;
            // Fable review 65a98a00 item 4), like edgeTopologyIndices.
            if (aSource.shape.IsSame(aShape)) {
                aSource.sourceEdgeCount = static_cast<Standard_Size>(anEdges.Extent());
            } else {
                TopTools_IndexedMapOfShape aBuiltEdges;
                TopExp::MapShapes(aSource.shape, TopAbs_EDGE, aBuiltEdges);
                aSource.sourceEdgeCount = static_cast<Standard_Size>(aBuiltEdges.Extent());
            }
            aSources.push_back(std::move(aSource));
        }
        theSources = std::move(aSources);
        return Standard_True;
    } catch (...) {
        theSources.clear();
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::preparedSourcesAreCurrent(
    const std::vector<Source>& theSources,
    const Standard_Boolean theRequireDisplayed) const noexcept
{
    if (myContext.IsNull() || myDoc.IsNull() || theSources.empty()
        || theSources.size() > kMaxSourceBodies) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        if (aDocument.IsNull() || aDocument->HasOpenCommand()
            || aDocument->GetUndoLimit() == 0) {
            return Standard_False;
        }
        for (const Source& aSource : theSources) {
            const TopoDS_Shape aStoredShape =
                XCAFDoc_ShapeTool::GetShape(aSource.label);
            gp_Trsf aPersistedTransform;
            if (aSource.original.IsNull() || aSource.label.IsNull()
                || aSource.label.Data() != aDocument->GetData()
                || aSource.shape.IsNull() || aSource.edges.empty()
                || aSource.topologyNodeCount == 0
                || aStoredShape.IsNull()
                || !IsBRepModelingLabel(
                    myDoc, aSource.label, aSource.bakesSavedCut)
                || (aSource.bakesSavedCut
                    && !myDoc->CanBakeRecordForFaceEdit(aSource.label))
                || (aSource.bakesRamp
                    != myDoc->HasVariableRadiusFilletOwner(aSource.label))
                || !myDoc->IsPresentationEditable(aSource.original)
                || !myDoc->ShapeLabel(aSource.original).IsEqual(
                    aSource.label)
                || (theRequireDisplayed
                    && !myContext->IsDisplayed(aSource.original))
                || !aStoredShape.IsEqual(aSource.stored)
                || !aSource.original->Shape().IsEqual(aSource.stored)
                || !myDoc->TryObjectTransformForLabel(
                    aSource.label, aPersistedTransform)
                || !TransformsMatch(
                    aSource.original->LocalTransformation(),
                    aSource.transform)
                || !TransformsMatch(
                    aPersistedTransform, aSource.transform)
                || HasStyledXCAFSubshape(
                    aDocument,
                    aSource.label,
                    kMaxStyledSubshapeLabels, Standard_True)
                || myDoc->EntityIdentifierForLabel(aSource.label)
                    != aSource.entityIdentifier
                || myDoc->DefinitionIdentifierForLabel(aSource.label)
                    != aSource.definitionIdentifier) {
                return Standard_False;
            }
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::begin(
    const std::vector<BevelSourceSelection>& theSelection) noexcept
{
	const Standard_Boolean isReplacement = hasActiveOperation();
    if (isReplacement && !canAtomicallyReplaceSelectingSources()) {
        return Standard_False;
    }
    std::vector<Source> aSources;
    if (!tryPrepareSources(theSelection, aSources)) {
        return Standard_False;
    }
    if (!preparedSourcesAreCurrent(aSources, Standard_True)) {
        return Standard_False;
    }
	if (isReplacement) {
		// A selection tap may replace only the pristine zero-value Selecting
		// ledger. Revalidate after the potentially expensive source proof, then
		// swap atomically without cancelling, hiding, or redisplaying anything.
		if (!canAtomicallyReplaceSelectingSources()) {
			return Standard_False;
		}
		mySources.swap(aSources);
		notifyPreviewStateChanged();
		return Standard_True;
	}
    try {
        mySources = std::move(aSources);
        myValue = 0.0;
        myCanApply = Standard_False;
        mySelectionFrozen = Standard_False;
        myStateValid = Standard_True;
        myState = BevelPreviewState::Selecting;
        myRequestedFingerprint.clear();
        notifyPreviewStateChanged();
        return Standard_True;
    } catch (...) {
        clearState();
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::beginRound(
    const std::vector<BevelSourceSelection>& theSelection) noexcept
{
    // begin() repeats the full bounded source proof immediately before it
    // creates or replaces the ledger. The explicit count keeps this entry
    // point from ever inheriting legacy Bevel's multi-body authority.
    if (theSelection.size() != 1 || !begin(theSelection)) {
        return Standard_False;
    }
    try {
        OCC_CATCH_SIGNALS
        if (mySources.size() != 1 || myDoc.IsNull()) {
            (void)cancel();
            return Standard_False;
        }
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        Standard_Real aDocumentMetersPerUnit = 0.001;
        const Standard_Boolean hasUnit = !aDocument.IsNull()
            && XCAFDoc_DocumentTool::GetLengthUnit(
                aDocument, aDocumentMetersPerUnit);
        const Standard_Real aScale =
            std::abs(mySources.front().transform.ScaleFactor());
        const Standard_Real anEffectiveMetersPerUnit =
            aDocumentMetersPerUnit * aScale;
        Standard_Real aMaximumRadiusMM = 20.0;
        if (mySources.front().retainedCapture) {
            aMaximumRadiusMM = std::min<Standard_Real>(
                aMaximumRadiusMM, 20.0 * aScale);
        }
        if ((!hasUnit && aDocumentMetersPerUnit != 0.001)
            || !std::isfinite(aDocumentMetersPerUnit)
            || aDocumentMetersPerUnit <= 0.0
            || !std::isfinite(aScale) || aScale <= 0.0
            || !std::isfinite(anEffectiveMetersPerUnit)
            || anEffectiveMetersPerUnit <= 0.0
            || !std::isfinite(aMaximumRadiusMM)
            || aMaximumRadiusMM <= 0.0) {
            (void)cancel();
            return Standard_False;
        }
        myRoundOwned = Standard_True;
        myRoundMetersPerUnit = anEffectiveMetersPerUnit;
        myRoundMaximumRadiusMM = aMaximumRadiusMM;
        return Standard_True;
    } catch (...) {
        (void)cancel();
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::sourcesAreCurrent() const noexcept
{
    return preparedSourcesAreCurrent(mySources, Standard_False);
}

Standard_Boolean
BevelOperationController::canAtomicallyReplaceSelectingSources() const noexcept
{
	return hasPristineSelectingLedger() && sourcesAreCurrent();
}

Standard_Boolean
BevelOperationController::hasPristineSelectingLedger() const noexcept
{
	return hasActiveOperation()
		&& myStateValid
		&& myState == BevelPreviewState::Selecting
		&& std::abs(myValue)
			<= std::numeric_limits<Standard_Real>::epsilon()
		&& !myCanApply
		&& !mySelectionFrozen
		&& myPreviewResults.empty()
		&& myRequestedFingerprint.empty()
		&& (myWorker == nullptr || myWorker->isIdle());
}

Standard_Boolean
BevelOperationController::retireIdleSelectingSelection() noexcept
{
	// No preview or worker owns presentation state in this structural ledger,
	// so stale source identity is safe to forget after a failed live recapture.
	if (!hasPristineSelectingLedger()) {
		return Standard_False;
	}
	clearState();
	notifyPreviewStateChanged();
	return Standard_True;
}

std::string BevelOperationController::selectionFingerprint(
    Standard_Boolean& theComplete) const
{
    theComplete = Standard_False;
    try {
        if (!sourcesAreCurrent()) {
            return {};
        }
        std::ostringstream aFingerprint;
        aFingerprint << std::setprecision(17) << myValue;
        for (const Source& aSource : mySources) {
            aFingerprint << '|' << aSource.entityIdentifier << ':'
                << reinterpret_cast<std::uintptr_t>(
                    aSource.shape.TShape().get());
            const gp_Trsf aTransform =
                aSource.original->LocalTransformation();
            for (Standard_Integer aRow = 1; aRow <= 3; ++aRow) {
                for (Standard_Integer aColumn = 1;
                     aColumn <= 4; ++aColumn) {
                    aFingerprint << ':'
                        << aTransform.Value(aRow, aColumn);
                }
            }
            for (const TopoDS_Edge& anEdge : aSource.edges) {
                aFingerprint << ':'
                    << reinterpret_cast<std::uintptr_t>(
                        anEdge.TShape().get());
            }
        }
        theComplete = Standard_True;
        return aFingerprint.str();
    } catch (...) {
        return {};
    }
}

void BevelOperationController::cancelWorkerRequests() noexcept
{
    if (myGeneration != std::numeric_limits<std::uint64_t>::max()) {
        ++myGeneration;
    }
    myFailureObservation = {myGeneration, BevelFailureKind::None};
    if (myWorker != nullptr) {
        myWorker->cancelAll();
    }
    for (Source& aSource : mySources) {
        if (aSource.retainedPrepared) {
            myRetainedAdapter.CancelRetainedBevelPreview(
                aSource.retainedPrepared->work);
        }
        aSource.retainedPrepared.reset();
        aSource.retainedEdit.reset();
        aSource.retainedResult.reset();
    }
    myCanApply = Standard_False;
    myRequestedFingerprint.clear();
}

Standard_Boolean BevelOperationController::enqueuePreviewRequest() noexcept
{
    try {
        Standard_Boolean hasFingerprint = Standard_False;
        const std::string aFingerprint =
            selectionFingerprint(hasFingerprint);
        if (!hasFingerprint || aFingerprint.empty()
            || myGeneration == std::numeric_limits<std::uint64_t>::max()) {
            return Standard_False;
        }
        BevelPreviewWorkerRequest aRequest;
        aRequest.generation = ++myGeneration;
        myFailureObservation = {myGeneration, BevelFailureKind::None};
        aRequest.value = myValue;
        aRequest.fingerprint = aFingerprint;
        aRequest.retainedAdapter = myRetainedAdapter;
        aRequest.cancellation = std::make_shared<std::atomic_bool>(false);
        {
            // K11 (CTO 19 Nov 18:39): 0.1 mm as the person sees the part.
            const Standard_Real aMetersPerUnit = bevelMetersPerUnit();
            const Standard_Real aStep = std::isfinite(aMetersPerUnit)
                    && aMetersPerUnit > 0.0
                ? 0.0001 / aMetersPerUnit : 0.0;
            aRequest.namedSizeStep = std::isfinite(aStep) && aStep > 0.0
                ? aStep : 0.0;
        }
#ifdef DEBUG
        aRequest.maximumResultTopologyNodes =
            myDebugMaximumResultTopologyNodes;
        aRequest.maximumResultSolids = myDebugMaximumResultSolids;
#endif
        aRequest.sources.reserve(mySources.size());
        for (Source& aSource : mySources) {
            BRepBuilderAPI_Copy aCopy(
                aSource.shape,
                Standard_True,
                Standard_False);
            const TopoDS_Shape aCopiedShape = aCopy.Shape();
            if (aCopiedShape.IsNull()) {
                return Standard_False;
            }
            BevelPreviewWorkerSource aWorkerSource;
            aWorkerSource.shape = aCopiedShape;
            aWorkerSource.mayMergeFlatSeams = !aSource.hasFaceLooks;
            aWorkerSource.isObjectSelection = aSource.selectionMode
                == AIS_Shape::SelectionMode(TopAbs_SHAPE);
            aWorkerSource.edges.reserve(aSource.edges.size());
            for (const TopoDS_Edge& anEdge : aSource.edges) {
                const TopoDS_Shape aCopiedEdge = aCopy.ModifiedShape(anEdge);
                if (aCopiedEdge.IsNull()
                    || aCopiedEdge.ShapeType() != TopAbs_EDGE) {
                    return Standard_False;
                }
                aWorkerSource.edges.push_back(TopoDS::Edge(aCopiedEdge));
            }
            if (aSource.retainedCapture) {
                retained_edge_treatment::Refusal aRefusal;
                aSource.retainedPrepared = myRetainedAdapter
                    .PrepareRetainedBevelPreview(
                        aSource.retainedCapture, myValue, aRefusal);
                if (!aSource.retainedPrepared) {
                    return Standard_False;
                }
                aSource.retainedEdit =
                    aSource.retainedPrepared->edit;
                aSource.retainedResult.reset();
                aWorkerSource.retainedInput =
                    aSource.retainedPrepared->input;
            }
            aRequest.sources.push_back(std::move(aWorkerSource));
        }
        if (myWorker == nullptr) {
            myWorker = std::make_shared<BevelPreviewWorker>(
                weak_from_this());
#ifdef DEBUG
            myWorker->debugSetBlocked(myDebugWorkerBlocked);
#endif
        }
        myRequestedFingerprint = aFingerprint;
        if (!myWorker->enqueue(std::move(aRequest))) {
            myRequestedFingerprint.clear();
            return Standard_False;
        }
        return Standard_True;
    } catch (...) {
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::setValue(
    const Standard_Real theSignedDistance) noexcept
{
    return setValueImpl(theSignedDistance, Standard_False);
}

Standard_Boolean BevelOperationController::setRoundRadius(
    const Standard_Real theRadius) noexcept
{
    if (!myRoundOwned || !hasActiveOperation()
        || !std::isfinite(theRadius) || theRadius <= 0.0
        || !std::isfinite(myRoundMetersPerUnit)
        || myRoundMetersPerUnit <= 0.0
        || !std::isfinite(myRoundMaximumRadiusMM)
        || myRoundMaximumRadiusMM <= 0.0) {
        return Standard_False;
    }
    const Standard_Real aRadiusMM =
        theRadius * myRoundMetersPerUnit * 1000.0;
    if (!std::isfinite(aRadiusMM) || aRadiusMM <= 0.0
        || aRadiusMM > myRoundMaximumRadiusMM) {
        return Standard_False;
    }
    return setValueImpl(theRadius, Standard_True);
}

Standard_Real BevelOperationController::roundMetersPerUnit() const noexcept
{
    return myRoundOwned && hasActiveOperation()
        ? myRoundMetersPerUnit : 0.0;
}

Standard_Real BevelOperationController::roundMaximumRadiusMM() const noexcept
{
    return myRoundOwned && hasActiveOperation()
        ? myRoundMaximumRadiusMM : 0.0;
}

Standard_Real BevelOperationController::bevelMetersPerUnit() const noexcept
{
    try {
        if (!hasActiveOperation() || mySources.empty() || myDoc.IsNull()) {
            return 0.0;
        }
        const Handle(TDocStd_Document) aDocument = myDoc->Document();
        Standard_Real aDocumentMetersPerUnit = 0.001;
        const Standard_Boolean hasUnit = !aDocument.IsNull()
            && XCAFDoc_DocumentTool::GetLengthUnit(
                aDocument, aDocumentMetersPerUnit);
        if ((!hasUnit && aDocumentMetersPerUnit != 0.001)
            || !std::isfinite(aDocumentMetersPerUnit)
            || aDocumentMetersPerUnit <= 0.0) {
            return 0.0;
        }
        const Standard_Real aScale =
            std::abs(mySources.front().transform.ScaleFactor());
        if (!std::isfinite(aScale) || aScale <= 0.0) {
            return 0.0;
        }
        for (const Source& aSource : mySources) {
            const Standard_Real anOtherScale =
                std::abs(aSource.transform.ScaleFactor());
            if (!std::isfinite(anOtherScale)
                || std::abs(anOtherScale - aScale) > 1.0e-9 * aScale) {
                return 0.0;
            }
        }
        const Standard_Real aMetersPerUnit = aDocumentMetersPerUnit * aScale;
        return std::isfinite(aMetersPerUnit) && aMetersPerUnit > 0.0
            ? aMetersPerUnit : 0.0;
    } catch (...) {
        return 0.0;
    }
}

Standard_Boolean BevelOperationController::setValueImpl(
    const Standard_Real theSignedDistance,
    const Standard_Boolean theRefuseOutOfRange) noexcept
{
    if (!hasActiveOperation() || !std::isfinite(theSignedDistance)) {
        return Standard_False;
    }
    if (theRefuseOutOfRange
        && theSignedDistance <= 0.0) {
        return Standard_False;
    }
    // The cap is in the part's own units. On a part made smaller (scale 0.64)
    // 20 units are only 12.8 mm, so a typed 15 mm Bevel was silently cut down
    // (desk lamp K14: a 6.4 mm top instead of 2 mm). Never cap below the 15 mm
    // the editor offers as the user sees the part (getChamferBoundaries).
    Standard_Real aLimit = kMaxDistance;
    const Standard_Real aMetersPerUnit = bevelMetersPerUnit();
    if (std::isfinite(aMetersPerUnit) && aMetersPerUnit > 0.0) {
        const Standard_Real aFifteenMillimetres = 0.015 / aMetersPerUnit;
        if (std::isfinite(aFifteenMillimetres))
            aLimit = std::max(aLimit, aFifteenMillimetres);
    }
    const Standard_Real aValue = theRefuseOutOfRange
        ? theSignedDistance
        : std::max(-aLimit, std::min(theSignedDistance, aLimit));
    if (std::abs(aValue - myValue) < 1.0e-9
        && (myState == BevelPreviewState::Computing
            || myState == BevelPreviewState::Ready)) {
        return Standard_True;
    }

    cancelWorkerRequests();
    const Standard_Boolean needsPreviewDiscard =
        !myPreviewResults.empty() || !myStateValid;
    if (needsPreviewDiscard && !discardPreview(Standard_True)) {
        myState = BevelPreviewState::Failed;
        myStateValid = Standard_False;
        recordFailure(BevelFailureKind::Other);
        notifyPreviewStateChanged();
        return Standard_False;
    }
    // A prior discard failure may have invalidated the transient presentation
    // state. Once a complete retry has removed that preview and restored every
    // source, this operation is coherent again and may produce an applicable
    // replacement.
    myStateValid = Standard_True;
    myValue = aValue;
    if (std::abs(myValue) <= std::numeric_limits<Standard_Real>::epsilon()) {
        myState = BevelPreviewState::Selecting;
        mySelectionFrozen = Standard_False;
        notifyPreviewStateChanged();
        return Standard_True;
    }
    myState = BevelPreviewState::Computing;
    mySelectionFrozen = Standard_True;
    if (!enqueuePreviewRequest()) {
        myState = BevelPreviewState::Failed;
        recordFailure(BevelFailureKind::Other);
        notifyPreviewStateChanged();
        return Standard_False;
    }
    notifyPreviewStateChanged();
    return Standard_True;
}

void BevelOperationController::acceptWorkerResult(
    BevelPreviewWorkerResult theResult) noexcept
{
    if (theResult.generation != myGeneration
        || theResult.fingerprint != myRequestedFingerprint
        || std::abs(theResult.value - myValue) > 1.0e-9
        || !hasActiveOperation()) {
#ifdef DEBUG
        ++myDebugStaleSuppressionCount;
#endif
        return;
    }
    if (theResult.outcome != BevelPreviewWorkerOutcome::Success) {
        myCanApply = Standard_False;
        myState = BevelPreviewState::Failed;
        recordFailure(theResult.failureKind,
            theResult.failureKind == BevelFailureKind::RadiusRefused
                ? theResult.largestFittingValue
                : 0.0);
        notifyPreviewStateChanged();
        return;
    }
    if (theResult.results.size() != mySources.size()
        || theResult.retainedResults.size() != mySources.size()
        || !sourcesAreCurrent()
        || !installPreview(theResult.results)) {
        myCanApply = Standard_False;
        myState = BevelPreviewState::Failed;
        recordFailure(BevelFailureKind::Other);
        notifyPreviewStateChanged();
        return;
    }
    for (Standard_Size anIndex = 0;
         anIndex < mySources.size(); ++anIndex) {
        Source& aSource = mySources[anIndex];
        const auto& aRetainedResult =
            theResult.retainedResults[anIndex];
        if (aSource.retainedCapture) {
            if (!aRetainedResult
                || !aRetainedResult->result().IsEqual(
                    theResult.results[anIndex])) {
                (void)discardPreview(Standard_True);
                myCanApply = Standard_False;
                myState = BevelPreviewState::Failed;
                recordFailure(BevelFailureKind::Other);
                notifyPreviewStateChanged();
                return;
            }
            aSource.retainedResult = aRetainedResult;
        } else if (aRetainedResult) {
            (void)discardPreview(Standard_True);
            myCanApply = Standard_False;
            myState = BevelPreviewState::Failed;
            recordFailure(BevelFailureKind::Other);
            notifyPreviewStateChanged();
            return;
        }
    }
    myCanApply = Standard_True;
    myState = BevelPreviewState::Ready;
    mySelectionFrozen = Standard_True;
    myFailureObservation = {myGeneration, BevelFailureKind::None};
#ifdef DEBUG
    ++myDebugAcceptedCount;
#endif
    notifyPreviewStateChanged();
}

namespace {
// Every stored shape this Bevel shows or hides (the parts as stored), for CheckedBitsGuard.
template <typename Sources>
std::vector<TopoDS_Shape> StoredShapesOf(const Sources& theSources) noexcept {
    std::vector<TopoDS_Shape> shapes;
    try { for (const auto& aSource : theSources) shapes.push_back(aSource.stored); } catch (...) { shapes.clear(); }
    return shapes;
}
std::vector<TopoDS_Shape> ShapesOf(const std::vector<Handle(AIS_Shape)>& thePresentations) noexcept {
    std::vector<TopoDS_Shape> shapes;
    try { for (const auto& aShown : thePresentations) if (!aShown.IsNull()) shapes.push_back(aShown->Shape()); }
    catch (...) { shapes.clear(); }
    return shapes;
}
} // namespace

Standard_Boolean BevelOperationController::installPreview(
    const std::vector<TopoDS_Shape>& theResults) noexcept
{
    if (theResults.size() != mySources.size() || myContext.IsNull()) {
        return Standard_False;
    }
    // Hiding the parts must not change their stored bytes (Fable review 16 item 1).
    const core3d::CheckedBitsGuard keepStoredBits(StoredShapesOf(mySources));
    std::vector<Handle(AIS_Shape)> aPresentations;
    try {
        OCC_CATCH_SIGNALS
        aPresentations.reserve(theResults.size());
        for (Standard_Size anIndex = 0;
             anIndex < theResults.size(); ++anIndex) {
            if (theResults[anIndex].IsNull()) {
                return Standard_False;
            }
            Handle(AIS_Shape) aPresentation = BevelPreviewPresentation(
                myDoc, mySources[anIndex].label,
                mySources[anIndex].transform, theResults[anIndex],
                mySources[anIndex].hasFaceLooks);
            aPresentations.push_back(std::move(aPresentation));
        }
        if (!myPreviewResults.empty()
            && !discardPreview(Standard_True)) {
            return Standard_False;
        }
        myPreviewResults = aPresentations;
        for (Standard_Size anIndex = 0;
             anIndex < myPreviewResults.size(); ++anIndex) {
            myContext->Display(
                myPreviewResults[anIndex],
                AIS_Shaded,
                mySources[anIndex].selectionMode,
                Standard_False);
            myContext->Deactivate(myPreviewResults[anIndex]);
        }
        for (const Source& aSource : mySources) {
            myContext->Remove(aSource.original, Standard_False);
        }
        myContext->ClearSelected(Standard_False);
        myContext->UpdateCurrentViewer();
        return Standard_True;
    } catch (...) {
        for (const Handle(AIS_Shape)& aPresentation : myPreviewResults) {
            try {
                myContext->Remove(aPresentation, Standard_False);
            } catch (...) {
            }
        }
        myPreviewResults.clear();
        (void)discardPreview(Standard_True);
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::discardPreview(
    const Standard_Boolean theRestoreSources) noexcept
{
#ifdef DEBUG
    if (myDebugCancelDiscardFailureCount > 0) {
        --myDebugCancelDiscardFailureCount;
        return Standard_False;
    }
#endif
    bool didResolveAll = true;
    // Showing the parts again on Cancel must not change their stored bytes (review 16 item 1).
    const core3d::CheckedBitsGuard keepStoredBits(StoredShapesOf(mySources));
    if (!myContext.IsNull()) {
        for (const Handle(AIS_Shape)& aPreview : myPreviewResults) {
            if (aPreview.IsNull()) {
                continue;
            }
            try {
                myContext->Remove(aPreview, Standard_False);
            } catch (...) {
                didResolveAll = false;
            }
        }
        if (theRestoreSources) {
            for (const Source& aSource : mySources) {
                if (aSource.original.IsNull()) {
                    didResolveAll = false;
                    continue;
                }
                try {
                    myContext->Display(
                        aSource.original,
                        AIS_Shaded,
                        aSource.selectionMode,
                        Standard_False);
                    myContext->Activate(
                        aSource.original,
                        aSource.selectionMode,
                        Standard_False);
                } catch (...) {
                    didResolveAll = false;
                }
            }
        }
        try {
            myContext->UpdateCurrentViewer();
        } catch (...) {
            didResolveAll = false;
        }
    }
    if (didResolveAll) {
        myPreviewResults.clear();
    }
    return didResolveAll;
}

Standard_Boolean BevelOperationController::canApply() const noexcept
{
    return myCanApply && myStateValid
        && myState == BevelPreviewState::Ready
        && !myPreviewResults.empty()
        && myPreviewResults.size() == mySources.size();
}

Standard_Size
BevelOperationController::maximumCaptureTopologyNodes() const noexcept
{
#ifdef DEBUG
	return myDebugMaximumCaptureTopologyNodes;
#else
	return kMaxCaptureTopologyNodes;
#endif
}

Standard_Boolean BevelOperationController::hasActiveOperation() const noexcept
{
    return !mySources.empty();
}

Standard_Boolean BevelOperationController::isSelectionFrozen() const noexcept
{
    return mySelectionFrozen;
}

BevelPreviewState BevelOperationController::previewState() const noexcept
{
    return myState;
}

std::uint64_t BevelOperationController::previewGeneration() const noexcept
{
    return myGeneration;
}

BevelFailureObservation
BevelOperationController::failureObservation() const noexcept
{
    // Round owns the full classification. A plain Bevel reports only the
    // bounded size refusal (ClassifyFailedPlainChamfer) so the screen can say
    // the amount is too large, and the seam on a painted part that no amount
    // can cross (Fable engine review 6 P1); every other Bevel failure stays
    // unclassified.
    if (myRoundOwned
        || myFailureObservation.kind == BevelFailureKind::RadiusRefused
        || myFailureObservation.kind
            == BevelFailureKind::FlatSeamOnPaintedPart
        || myFailureObservation.kind == BevelFailureKind::SmoothEdge
        || myFailureObservation.kind == BevelFailureKind::NoSizeFits) {
        return myFailureObservation;
    }
    return BevelFailureObservation{myGeneration, BevelFailureKind::None};
}

void BevelOperationController::recordFailure(
    const BevelFailureKind theKind,
    const Standard_Real theLargestFittingValue) noexcept
{
    myFailureObservation = {
        myGeneration,
        theKind,
        theLargestFittingValue > 0.0 ? theLargestFittingValue : 0.0,
    };
}

Standard_Boolean BevelOperationController::capturePreview(
    BevelPreviewCapture& theCapture) const noexcept
{
    theCapture = {};
    if (!canApply() || !sourcesAreCurrent()) {
        return Standard_False;
    }
    try {
        BevelPreviewCapture aCapture;
        aCapture.results = myPreviewResults;
        aCapture.suppressedSourceLabels.reserve(mySources.size());
        for (Standard_Size anIndex = 0;
             anIndex < mySources.size(); ++anIndex) {
            if (mySources[anIndex].label.IsNull()
                || myPreviewResults[anIndex].IsNull()
                || !myContext->IsDisplayed(myPreviewResults[anIndex])) {
                return Standard_False;
            }
            aCapture.suppressedSourceLabels.push_back(
                mySources[anIndex].label);
        }
        theCapture = std::move(aCapture);
        return Standard_True;
    } catch (...) {
        theCapture = {};
        return Standard_False;
    }
}

Standard_Boolean BevelOperationController::abortOpenCommand(
    const Handle(TDocStd_Document)& theDocument) noexcept
{
    if (theDocument.IsNull()) {
        return Standard_False;
    }
    try {
        if (theDocument->HasOpenCommand()) {
            theDocument->AbortCommand();
        }
        return !theDocument->HasOpenCommand();
    } catch (...) {
        try {
            return !theDocument->HasOpenCommand();
        } catch (...) {
            return Standard_False;
        }
    }
}

BevelApplyResult BevelOperationController::apply() noexcept
{
    if (!canApply()) {
        return BevelApplyResult::NoChange;
    }
    if (!sourcesAreCurrent()) {
        myCanApply = Standard_False;
        myState = BevelPreviewState::Failed;
        notifyPreviewStateChanged();
        return BevelApplyResult::NoChange;
    }
    Standard_Boolean hasFingerprint = Standard_False;
    if (selectionFingerprint(hasFingerprint) != myRequestedFingerprint
        || !hasFingerprint) {
        myCanApply = Standard_False;
        myState = BevelPreviewState::Failed;
        notifyPreviewStateChanged();
        return BevelApplyResult::NoChange;
    }
	// This is the final read-only gate before NewCommand. A legacy BRep-only
	// source (Absent) continues on the unchanged path. A well-formed, current
	// plain profile enters the bounded compatibility operation: the
	// document-side capture proves the exact recipe record, identities,
	// placement, units, and an independent rebuild's correspondence to the
	// captured root. Every other retained coverage keeps the P4 refusal, and
	// malformed metadata still refuses rather than being treated as a
	// BRep-only legacy source.
	std::vector<OcctPlainProfileOperationCapture> aPlainProfileCaptures;
	try {
		aPlainProfileCaptures.reserve(mySources.size());
		for (const Source& source : mySources) {
			const OcctRetainedRecipeCoverage aCoverage =
				myDoc->RetainedRecipeCoverageForLabel(source.label);
			if (source.retainedCapture) {
				if (!RetainedBevelCoverageMatches(
						aCoverage, source.retainedCapture)
					|| !source.retainedCapture->snapshot
					|| !source.retainedEdit
					|| !source.retainedResult) {
					myCanApply = Standard_False;
					myState = BevelPreviewState::Failed;
					notifyPreviewStateChanged();
					return BevelApplyResult::NoChange;
				}
				continue;
			}
			if (aCoverage == OcctRetainedRecipeCoverage::Absent) {
				continue;
			}
			// A Spin part admitted at begin, its record still in the state it began
			// in (current or not): bevelled as its solid; its Spin record stays, not
			// current, in the same command.
			Standard_Boolean aSpinCurrent = Standard_False;
			if (source.bevelsSpunSolid
				&& myDoc->IsSpunProfileForPlainBevel(source.label, aSpinCurrent)
				&& aSpinCurrent == source.spinWasCurrent
				&& aCoverage == (aSpinCurrent
					? OcctRetainedRecipeCoverage::CurrentProfile
					: OcctRetainedRecipeCoverage::PresentOutsideP4Coverage)) {
				continue;
			}
			// A fresh Join/Cut result admitted at begin: its record is baked in the command.
			TDF_Label aCurrentRecord;
			if ((!source.bakedBooleanRecord.IsNull()
					&& myDoc->BooleanResultRecordForBake(source.label, aCurrentRecord)
					&& aCurrentRecord.IsEqual(source.bakedBooleanRecord))
				|| (source.bakesSavedCut
					&& aCoverage
						== OcctRetainedRecipeCoverage::PresentOutsideP4Coverage
					&& myDoc->CanBakeRecordForFaceEdit(source.label))) {
				continue;
			}
			OcctPlainProfileOperationCapture aCapture;
			if (aCoverage != OcctRetainedRecipeCoverage::CurrentProfile
				|| !myDoc->CapturePlainProfileOperationSource(
					source.label, aCapture)) {
				myCanApply = Standard_False;
				myState = BevelPreviewState::Failed;
				notifyPreviewStateChanged();
				return BevelApplyResult::NoChange;
			}
			aPlainProfileCaptures.push_back(std::move(aCapture));
		}
	} catch (...) {
		myCanApply = Standard_False;
		myState = BevelPreviewState::Failed;
		notifyPreviewStateChanged();
		return BevelApplyResult::NoChange;
	}
	// D81 (R4, cloud8182): the builders may return the measured result as a
	// forward COMPOUND wrapping its sole solid, while
	// VerifyPlainProfileOperationReplacement requires the replacement root
	// itself to be a SOLID. For every captured plain-profile source, prove the
	// one canonical solid now — before any preview shape is touched and before
	// the final recapture and the single NewCommand — and adopt that same
	// operation-owned shape as the preview/replacement consumed by
	// ReplaceShape, the unchanged document verifier, the post-close comparison
	// and the successful presentation adoption. Absent (legacy BRep-only)
	// sources keep their candidate unchanged. A failed proof or adoption
	// produces no command and no history and does not clear the operation
	// ledger.
	if (!aPlainProfileCaptures.empty()) {
#ifdef DEBUG
		const Standard_Size aCandidateNodeBudget =
			myDebugMaximumResultTopologyNodes;
#else
		const Standard_Size aCandidateNodeBudget =
			kMaxResultTopologyNodes;
#endif
		// Phase 1: pure proof, no preview or document side effects.
		std::vector<TopoDS_Shape> aCanonicalCandidates;
		std::vector<Standard_Boolean> aNeedsCanonicalReplacement;
		Standard_Boolean aCandidatesProved = Standard_True;
		try {
			OCC_CATCH_SIGNALS
			aCanonicalCandidates.resize(mySources.size());
			aNeedsCanonicalReplacement.assign(
				mySources.size(), Standard_False);
			for (const OcctPlainProfileOperationCapture& aCapture :
				 aPlainProfileCaptures) {
				Standard_Size anIndex = mySources.size();
				for (Standard_Size aSourceIndex = 0;
					 aSourceIndex < mySources.size(); ++aSourceIndex) {
					if (mySources[aSourceIndex].label.IsEqual(
							aCapture.label)) {
						anIndex = aSourceIndex;
						break;
					}
				}
				if (anIndex == mySources.size()
					|| myPreviewResults[anIndex].IsNull()
					|| !CanonicalPlainProfileBevelCandidate(
						myPreviewResults[anIndex]->Shape(),
						aCandidateNodeBudget,
						aCanonicalCandidates[anIndex])) {
					aCandidatesProved = Standard_False;
					break;
				}
				aNeedsCanonicalReplacement[anIndex] =
					!aCanonicalCandidates[anIndex].IsSame(
						myPreviewResults[anIndex]->Shape());
			}
		} catch (...) {
			aCandidatesProved = Standard_False;
		}
		if (!aCandidatesProved) {
			myCanApply = Standard_False;
			myState = BevelPreviewState::Failed;
			notifyPreviewStateChanged();
			return BevelApplyResult::NoChange;
		}
		// Phase 2: build every replacement presentation before changing any
		// preview shape; each keeps the source's saved transform and material.
		std::vector<Handle(AIS_Shape)> aCanonicalPresentations;
		Standard_Boolean aPresentationsPrepared = Standard_True;
		try {
			OCC_CATCH_SIGNALS
			aCanonicalPresentations.resize(mySources.size());
			for (Standard_Size anIndex = 0;
				 anIndex < mySources.size(); ++anIndex) {
				if (!aNeedsCanonicalReplacement[anIndex]) {
					continue;
				}
				Handle(AIS_Shape) aPresentation = BevelPreviewPresentation(
					myDoc, mySources[anIndex].label,
					mySources[anIndex].transform,
					aCanonicalCandidates[anIndex],
					mySources[anIndex].hasFaceLooks);
				aCanonicalPresentations[anIndex] =
					std::move(aPresentation);
			}
		} catch (...) {
			aPresentationsPrepared = Standard_False;
		}
		if (!aPresentationsPrepared) {
			myCanApply = Standard_False;
			myState = BevelPreviewState::Failed;
			notifyPreviewStateChanged();
			return BevelApplyResult::NoChange;
		}
		// Phase 3: adopt the canonical solids as this operation's preview
		// shapes, replacing the old presentations in the context.
		Standard_Boolean aCanonicalAdopted = Standard_True;
		{
		// Marks put back when this block closes, before any notice (Fable engine review 21 item 3).
		const core3d::CheckedBitsGuard keepStoredBits(StoredShapesOf(mySources));
		try {
			OCC_CATCH_SIGNALS
			for (Standard_Size anIndex = 0;
				 anIndex < mySources.size(); ++anIndex) {
				if (!aNeedsCanonicalReplacement[anIndex]) {
					continue;
				}
				myContext->Remove(
					myPreviewResults[anIndex], Standard_False);
				myPreviewResults[anIndex] =
					aCanonicalPresentations[anIndex];
				myContext->Display(
					myPreviewResults[anIndex],
					AIS_Shaded,
					mySources[anIndex].selectionMode,
					Standard_False);
				myContext->Deactivate(myPreviewResults[anIndex]);
			}
			myContext->UpdateCurrentViewer();
		} catch (...) {
			aCanonicalAdopted = Standard_False;
		}
		}
		if (!aCanonicalAdopted) {
			// Mirror installPreview recovery: drop every preview and restore
			// the source presentations; the operation ledger stays intact.
			for (const Handle(AIS_Shape)& aPresentation :
				 myPreviewResults) {
				try {
					myContext->Remove(
						aPresentation, Standard_False);
				} catch (...) {
				}
			}
			myPreviewResults.clear();
			(void)discardPreview(Standard_True);
			myCanApply = Standard_False;
			myState = BevelPreviewState::Failed;
			notifyPreviewStateChanged();
			return BevelApplyResult::NoChange;
		}
	}
    Handle(TDocStd_Document) aDocument;
    try {
        aDocument = myDoc->ChangeDocument();
        if (aDocument.IsNull() || aDocument->HasOpenCommand()) {
            return BevelApplyResult::NoChange;
        }
    } catch (...) {
        return BevelApplyResult::NoChange;
    }

    // Faces with their own look: the preview was drawn in the part's one look, so the
    // part is drawn again from the document after Apply (round 10 R10-F1: a joined
    // orange + grey part showed all one colour after Bevel although both were kept).
    bool carriedFaceLooks = false;
    myCanApply = Standard_False;
    myState = BevelPreviewState::Committing;
    notifyPreviewStateChanged();
    try {
        OCC_CATCH_SIGNALS
		// Recapture immediately before staging: no serialized or transient
		// state may mint authority between the read-only gate and this one
		// measured command.
		for (const OcctPlainProfileOperationCapture& aCapture :
			 aPlainProfileCaptures) {
			if (!myDoc->PlainProfileOperationSourceCurrent(aCapture)) {
				myState = BevelPreviewState::Failed;
				notifyPreviewStateChanged();
				return BevelApplyResult::NoChange;
			}
		}
        // Establish creator ownership before opening the command. Because this
        // method is main-thread serialized, any companion staged after this
        // clean boundary is evidence from this operation, not merely a record
        // observed at a coincident Undo depth.
        if (myDoc->HasUnresolvedTreatmentHistoryCompanion()) {
            myStateValid = Standard_False;
            myState = BevelPreviewState::Failed;
            notifyPreviewStateChanged();
            return BevelApplyResult::NoChange;
        }
        aDocument->NewCommand();
        if (!aDocument->HasOpenCommand()) {
            myState = BevelPreviewState::Failed;
            notifyPreviewStateChanged();
            return BevelApplyResult::NoChange;
        }
#ifdef DEBUG
        if (myDebugTransactionFailureCount > 0) {
            --myDebugTransactionFailureCount;
            (void)abortOpenCommand(aDocument);
            myState = BevelPreviewState::Failed;
            notifyPreviewStateChanged();
            return BevelApplyResult::NoChange;
        }
#endif
        for (Standard_Size anIndex = 0;
             anIndex < mySources.size(); ++anIndex) {
            const auto& source=mySources[anIndex];
            Standard_Boolean staged=Standard_False;
            if(source.retainedCapture){
                core3d::retained_edge_treatment::Record readback;
                core3d::retained_edge_treatment::Refusal refusal;
                staged=source.retainedEdit&&source.retainedResult
                    &&source.retainedResult->result().IsEqual(myPreviewResults[anIndex]->Shape())
                    &&source.retainedCapture->snapshot
                    &&myDoc->StageRetainedEdgeTreatment(*source.retainedCapture->snapshot,
                        *source.retainedEdit,*source.retainedResult,readback,refusal);
            }else{
                TDF_Label record=source.bakedBooleanRecord;
                if(!record.IsNull()) record.ForgetAllAttributes(Standard_True);
                // Colours put on single faces stay on the faces they were on (founder test 14 Nov).
                // A standalone saved Hole is baked first, in this same command (push-pull lane).
                std::vector<TDF_Label> faceLabels;
                std::vector<std::pair<TopoDS_Face, XCAFDoc_VisMaterialPBR>> colouredFaces;
                staged=(!source.bakesSavedCut
                        ||myDoc->PrepareBooleanResultForFaceEdit(source.label))
                    &&(!source.bakesRamp
                        ||myDoc->ForgetVariableRadiusFilletOwner(source.label))
                    &&myDoc->CaptureFaceColours(source.label,1.0,faceLabels,colouredFaces);
                // A round between faces of one colour takes that colour (CTO 07:00 16 Dec item 3). Listed
                // first: CarryFaceColours matches these faces of the result to themselves.
                if(staged&&!colouredFaces.empty()){
#ifdef DEBUG
                    const auto roundsStart=std::chrono::steady_clock::now();
#endif
                    const auto rounds=myDoc->RoundFaceLooks(XCAFDoc_ShapeTool::GetShape(source.label),
                        myPreviewResults[anIndex]->Shape(),colouredFaces);
                    colouredFaces.insert(colouredFaces.begin(),rounds.begin(),rounds.end());
#ifdef DEBUG
                    fprintf(stderr,"BEVELLOOKS rounds that take a neighbour colour: %zu (result faces %d, painted %zu) us=%lld\n",
                        rounds.size(),[&]{int n=0;for(TopExp_Explorer f(myPreviewResults[anIndex]->Shape(),TopAbs_FACE);f.More();f.Next())++n;return n;}(),
                        colouredFaces.size()-rounds.size(),
                        static_cast<long long>(std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now()-roundsStart).count()));
#endif
                }
                // Spin Bevel: the Spin record sits on a child label that holds the shape it
                // was built from, so the face-colour list takes it for an old face and
                // would wipe it. It is no face: it stays, and after the new shape it must
                // read back the same record, not current (Edit spin: changed after it was spun).
                core3d::profile::Record spinBefore;
                if(staged&&source.bevelsSpunSolid){
                    staged=core3d::profile::Read(myDoc->Document(),source.label,spinBefore)
                        &&!spinBefore.label.IsNull()&&spinBefore.parameters.definition.revolve;
                    if(staged)faceLabels.erase(std::remove_if(faceLabels.begin(),faceLabels.end(),
                        [&](const TDF_Label& l){return l.IsEqual(spinBefore.label);}),faceLabels.end());
                }
                staged=staged
                    &&myDoc->ReplaceShape(source.label,myPreviewResults[anIndex])
                    &&myDoc->CarryFaceColours(source.label,myPreviewResults[anIndex]->Shape(),
                        faceLabels,colouredFaces);
                if(staged&&source.bevelsSpunSolid){
                    core3d::profile::Record spinAfter;
                    staged=core3d::profile::Read(myDoc->Document(),source.label,spinAfter)
                        &&!spinAfter.label.IsNull()&&spinAfter.label.IsEqual(spinBefore.label)
                        &&spinAfter.identifier==spinBefore.identifier
                        &&spinAfter.values==spinBefore.values
                        &&!spinAfter.boundShape.IsNull()
                        &&spinAfter.boundShape.IsEqual(spinBefore.boundShape)
                        &&!spinAfter.IsCurrent(myDoc->Document(),source.label);
                }
                if(staged&&!colouredFaces.empty()) carriedFaceLooks=true;
            }
            if (!staged) {
                // Discharge this command's companion only after verified
                // prior-state settlement. A failed proof remains recovery
                // ownership in OcctDocument and invalidates this ledger.
                if (!abortOpenCommand(aDocument)
                    || !myDoc->SettleTreatmentHistoryCompanionOnPrior())
                    myStateValid = Standard_False;
                myState = BevelPreviewState::Failed;
                notifyPreviewStateChanged();
                return BevelApplyResult::NoChange;
            }
			const OcctPlainProfileOperationCapture* aCapture = nullptr;
			for (const OcctPlainProfileOperationCapture& aCandidate :
				 aPlainProfileCaptures) {
				if (aCandidate.label.IsEqual(mySources[anIndex].label)) {
					aCapture = &aCandidate;
					break;
				}
			}
			// Transactional retention proof, still inside the open command:
			// the recipe record, identifier, scalar bytes and bound shape
			// must survive the root replacement as a stale record. A failed
			// proof aborts without history.
			if (aCapture != nullptr
				&& !myDoc->VerifyPlainProfileOperationReplacement(
					*aCapture, myPreviewResults[anIndex]->Shape())) {
				if (!abortOpenCommand(aDocument)
					|| !myDoc->SettleTreatmentHistoryCompanionOnPrior())
					myStateValid = Standard_False;
				myState = BevelPreviewState::Failed;
				notifyPreviewStateChanged();
				return BevelApplyResult::NoChange;
			}
        }
        Standard_Boolean commitReported = Standard_False;
        Standard_Boolean commitThrew = Standard_False;
        try {
            commitReported = aDocument->CommitCommand();
        } catch (...) {
            commitThrew = Standard_True;
        }
        const auto committedCandidatesAreAuthoritative = [&]() noexcept {
            try {
                if (aDocument->HasOpenCommand()) {
                    return Standard_False;
                }
                for (Standard_Size anIndex = 0;
                     anIndex < mySources.size(); ++anIndex) {
                    const TopoDS_Shape aStored =
                        XCAFDoc_ShapeTool::GetShape(
                            mySources[anIndex].label);
                    if (aStored.IsNull()
                        || myPreviewResults[anIndex].IsNull()
                        || !aStored.IsSame(
                            myPreviewResults[anIndex]->Shape())) {
                        return Standard_False;
                    }
                }
                return Standard_True;
            } catch (...) {
                return Standard_False;
            }
        };
        const Standard_Boolean committedAuthoritatively =
            committedCandidatesAreAuthoritative();
        (void)commitReported;
        (void)commitThrew;
        if (!committedAuthoritatively) {
            if (!abortOpenCommand(aDocument)
                || !myDoc->SettleTreatmentHistoryCompanionOnPrior())
                myStateValid = Standard_False;
            myState = BevelPreviewState::Failed;
            notifyPreviewStateChanged();
            return BevelApplyResult::NoChange;
        }
    } catch (...) {
        if (!abortOpenCommand(aDocument)
            || !myDoc->SettleTreatmentHistoryCompanionOnPrior())
            myStateValid = Standard_False;
        myState = BevelPreviewState::Failed;
        notifyPreviewStateChanged();
        return BevelApplyResult::NoChange;
    }

    // D253/CLOUD-8242: the retained staging captured a measured history
    // companion for this command; bind it to the actual closed delta before
    // publishing success or releasing controller state. A failed binding
    // retains recovery ownership: the companion stays unresolved, the viewer
    // barrier keeps blocking normal edits and snapshots, and no successful
    // Apply is reported over unmeasured history.
    if (!myDoc->FinalizeTreatmentHistoryCompanion()) {
        myStateValid = Standard_False;
        myState = BevelPreviewState::Failed;
        notifyPreviewStateChanged();
        return BevelApplyResult::NoChange;
    }

    // R9-S18 (push-pull): colours on single faces are drawn from the stored result (the whole look of
    // each face, as after a reopen), so the part is redrawn as Shell and Hole do.
    bool needsRedraw = std::any_of(mySources.begin(), mySources.end(),
        [](const Source& aSource) { return aSource.hasFaceLooks; });
    {
        // The committed shapes are stored now: redrawing them must leave the bytes as committed.
        // The marks are put back when this scope closes, BEFORE anyone is told of the change
        // (Fable engine review 21 item 3: a listener could read or save in between).
        const core3d::CheckedBitsGuard keepCommittedBits(ShapesOf(myPreviewResults));
        try {
            for (Standard_Size anIndex = 0;
                 anIndex < myPreviewResults.size(); ++anIndex) {
                myContext->Display(
                    myPreviewResults[anIndex],
                    AIS_Shaded,
                    mySources[anIndex].selectionMode,
                    Standard_False);
                myContext->Activate(
                    myPreviewResults[anIndex],
                    mySources[anIndex].selectionMode,
                    Standard_False);
                myContext->Remove(
                    mySources[anIndex].original,
                    Standard_False);
            }
            myContext->ClearSelected(Standard_False);
            myContext->UpdateCurrentViewer();
        } catch (...) {
            needsRedraw = true;
        }
    }
    try {
        myDoc->NotifyChanges();
    } catch (...) {
    }
    // The preview presentations are now the committed document presentations;
    // release controller ownership without removing them.
    clearState();
    notifyPreviewStateChanged();
    return needsRedraw || carriedFaceLooks
        ? BevelApplyResult::AppliedNeedsDocumentRedraw
        : BevelApplyResult::Applied;
}

Standard_Boolean BevelOperationController::cancel() noexcept
{
    if (!hasActiveOperation() && myPreviewResults.empty()) {
        clearState();
        return Standard_True;
    }
    cancelWorkerRequests();
    const Standard_Boolean didDiscard = discardPreview(Standard_True);
    if (!didDiscard) {
        myStateValid = Standard_False;
        myState = BevelPreviewState::Failed;
        recordFailure(BevelFailureKind::Other);
        notifyPreviewStateChanged();
        return Standard_False;
    }
    clearState();
    notifyPreviewStateChanged();
    return Standard_True;
}

void BevelOperationController::clearState() noexcept
{
    mySources.clear();
    myPreviewResults.clear();
    myRequestedFingerprint.clear();
    myValue = 0.0;
    myCanApply = Standard_False;
    mySelectionFrozen = Standard_False;
    myStateValid = Standard_True;
    myState = BevelPreviewState::Selecting;
    myRoundOwned = Standard_False;
    myRoundMetersPerUnit = 0.0;
    myRoundMaximumRadiusMM = 0.0;
    myFailureObservation = {myGeneration, BevelFailureKind::None};
}

#ifdef DEBUG
BevelPreviewDebugState
BevelOperationController::debugPreviewState() const noexcept
{
    BevelPreviewDebugState aState;
    aState.state = myState;
    aState.generation = myGeneration;
    aState.activeOperation = hasActiveOperation();
    aState.canApply = canApply();
    aState.selectionFrozen = mySelectionFrozen;
    aState.value = myValue;
    aState.sourceCount = mySources.size();
    for (const Source& aSource : mySources) {
        aState.edgeCount += aSource.edges.size();
    }
    try {
        OCC_CATCH_SIGNALS
        if (!mySources.empty()) {
            aState.sourceEdgeCount = mySources.front().sourceEdgeCount;
            if (!mySources.front().edgeTopologyIndices.empty()) {
                aState.capturedEdgeTopologyIndex =
                    static_cast<Standard_Integer>(
                        mySources.front().edgeTopologyIndices.front());
            }
            if (!mySources.front().edges.empty()) {
                GProp_GProps anEdgeProperties;
                BRepGProp::LinearProperties(
                    mySources.front().edges.front(),
                    anEdgeProperties);
                aState.capturedEdgeLength = anEdgeProperties.Mass();
            }
        }
        for (const Handle(AIS_Shape)& aPreview : myPreviewResults) {
            if (aPreview.IsNull() || aPreview->Shape().IsNull()) {
                continue;
            }
            if (!AccumulateBoundedTopology(
                    aPreview->Shape(),
                    kMaxResultTopologyNodes,
                    kMaxResultTopologyNodes,
                    aState.candidateTopologyNodeCount)) {
                aState.candidateTopologyNodeCount = 0;
            }
            for (TopExp_Explorer aSolid(
                     aPreview->Shape(), TopAbs_SOLID);
                 aSolid.More(); aSolid.Next()) {
                ++aState.candidateSolidCount;
            }
            if (aPreview->Shape().ShapeType() == TopAbs_SOLID) {
                aState.candidateSolidCount = std::max<Standard_Size>(
                    aState.candidateSolidCount,
                    1);
            }
            GProp_GProps aVolumeProperties;
            BRepGProp::VolumeProperties(
                aPreview->Shape(),
                aVolumeProperties);
            aState.candidateVolume += aVolumeProperties.Mass();
            Bnd_Box aBounds;
            // Debug telemetry describes the exact BRep candidate, not its
            // presentation triangulation enlarged by deflection/tolerances.
            BRepBndLib::AddOptimal(
                aPreview->Shape(),
                aBounds,
                Standard_False,
                Standard_False);
            if (!aBounds.IsVoid()) {
                aBounds.Get(
                    aState.candidateBounds[0],
                    aState.candidateBounds[1],
                    aState.candidateBounds[2],
                    aState.candidateBounds[3],
                    aState.candidateBounds[4],
                    aState.candidateBounds[5]);
            }
        }
    } catch (...) {
    }
    try {
        if (!myDoc.IsNull()) {
            const Handle(TDocStd_Document) aDocument =
                myDoc->ChangeDocument();
            aState.documentCommandOpen = !aDocument.IsNull()
                && aDocument->HasOpenCommand();
        }
    } catch (...) {
        aState.documentCommandOpen = Standard_True;
    }
    aState.acceptedCount = myDebugAcceptedCount;
    aState.staleSuppressionCount = myDebugStaleSuppressionCount;
    if (myWorker != nullptr) {
        const BevelPreviewWorker::DebugSnapshot aWorker =
            myWorker->debugSnapshot();
        aState.submittedCount = aWorker.submittedCount;
        aState.startedCount = aWorker.startedCount;
        aState.completedCount = aWorker.completedCount;
        aState.cancelledCount = aWorker.cancelledCount;
        aState.pendingReplacementCount =
            aWorker.pendingReplacementCount;
        aState.workerActive = aWorker.active;
        aState.workerPending = aWorker.pending;
        aState.lastComputeWasMainThread =
            aWorker.lastComputeWasMainThread;
    }
    return aState;
}

void BevelOperationController::debugSetPlainResultKeepsBuilderWrapper(
    const Standard_Boolean keeps) noexcept
{
    gDebugPlainResultKeepsBuilderWrapper.store(keeps == Standard_True);
}

void BevelOperationController::debugSetWorkerBlocked(
    const Standard_Boolean theBlocked) noexcept
{
    myDebugWorkerBlocked = theBlocked;
    if (myWorker != nullptr) {
        myWorker->debugSetBlocked(theBlocked);
    }
}

void BevelOperationController::debugSetMaximumCaptureTopologyNodes(
    const Standard_Size theLimit) noexcept
{
    myDebugMaximumCaptureTopologyNodes = std::max<Standard_Size>(
        1, std::min(theLimit, kMaxCaptureTopologyNodes));
}

void BevelOperationController::debugSetMaximumResultTopologyNodes(
    const Standard_Size theLimit) noexcept
{
    myDebugMaximumResultTopologyNodes = std::max<Standard_Size>(
        1, std::min(theLimit, kMaxResultTopologyNodes));
}

void BevelOperationController::debugSetMaximumResultSolids(
    const Standard_Size theLimit) noexcept
{
    myDebugMaximumResultSolids = std::max<Standard_Size>(
        1, std::min(theLimit, kMaxResultSolids));
}

void BevelOperationController::debugSetTransactionFailureCount(
    const Standard_Size theCount) noexcept
{
    myDebugTransactionFailureCount = theCount;
}

void BevelOperationController::debugSetCancelDiscardFailureCount(
    const Standard_Size theCount) noexcept
{
    myDebugCancelDiscardFailureCount = theCount;
}

Standard_Boolean
BevelOperationController::debugMutateFirstSourcePersistedTransform() noexcept
{
    if (!sourcesAreCurrent() || mySources.empty() || myDoc.IsNull()) {
        return Standard_False;
    }
    Handle(TDocStd_Document) aDocument;
    try {
        OCC_CATCH_SIGNALS
        aDocument = myDoc->ChangeDocument();
        const Source& aSource = mySources.front();
        if (aDocument.IsNull() || aDocument->HasOpenCommand()
            || aSource.label.IsNull()
            || aSource.label.Data() != aDocument->GetData()) {
            return Standard_False;
        }
        const Standard_Real anOriginalX =
            myDoc->ObjectTransformForLabel(aSource.label)
                .TranslationPart().X();
        if (!std::isfinite(anOriginalX)) {
            return Standard_False;
        }
        aDocument->NewCommand();
        if (!aDocument->HasOpenCommand()) {
            return Standard_False;
        }
        TDataStd_Real::Set(
            aSource.label.FindChild(1),
            anOriginalX + 1.0);
        try {
            (void)aDocument->CommitCommand();
        } catch (...) {
        }
        if (aDocument->HasOpenCommand()) {
            (void)abortOpenCommand(aDocument);
            return Standard_False;
        }
        return !TransformsMatch(
                myDoc->ObjectTransformForLabel(aSource.label),
                aSource.transform)
            && TransformsMatch(
                aSource.original->LocalTransformation(),
                aSource.transform);
    } catch (...) {
        (void)abortOpenCommand(aDocument);
        return Standard_False;
    }
}
#endif

} // namespace core3d
