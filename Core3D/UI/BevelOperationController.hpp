//
//  BevelOperationController.hpp
//  Core3D
//

#ifndef BevelOperationController_hpp
#define BevelOperationController_hpp

#include "AIS_InteractiveContext.hxx"
#include "OcctDocument.h"
#include "RetainedBevelAdapter.hxx"

#include <AIS_Shape.hxx>
#include <TopoDS_Edge.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace core3d {

enum class BevelApplyResult : std::uint8_t {
    NoChange = 0,
    Applied,
    AppliedNeedsDocumentRedraw,
};

enum class BevelPreviewState : std::uint8_t {
    Selecting = 0,
    Computing,
    Ready,
    Committing,
    Failed,
};

enum class BevelFailureKind : std::uint8_t {
    None = 0,
    RadiusRefused,
    Other,
    //! Fable engine review 6 P1: a flat Bevel whose selection holds a seam
    //! between two faces in one plane, on a part whose faces carry their own
    //! looks. The seam is not merged there (a two-look side would come out in
    //! one look) and the chamfer builder refuses it at any distance.
    FlatSeamOnPaintedPart,
    //! R9-C3 (CTO 22 Nov 18:47): a picked edge where two faces already meet
    //! smoothly (the side of a round): no Bevel can be made there.
    SmoothEdge,
    //! Boolean's request of 28 Nov (CTO 28 Nov 10:07, "a refusal must say the
    //! truth"): the amount reaches the far border of a face beside the edges
    //! and the same edges are refused even at the smallest size the HintLine
    //! names (0.1 mm), so no smaller value helps.
    NoSizeFits,
};

struct BevelFailureObservation {
    std::uint64_t generation = 0;
    BevelFailureKind kind = BevelFailureKind::None;
    //! K11 (CTO 19 Nov 12:35): for a round refused as too large on one part,
    //! the largest tested size that builds (stored units); 0 when unknown.
    Standard_Real largestFittingValue = 0.0;
};

//! Immutable selection captured on the main thread before any worker starts.
//! Positive values produce a round fillet and negative values a flat chamfer.
struct BevelSourceSelection {
    Handle(AIS_Shape) original;
    TDF_Label documentLabel;
    std::vector<TopoDS_Edge> edges;
    //! Zero-based indices in deterministic TopExp edge traversal order.
    std::vector<Standard_Size> edgeTopologyIndices;
    Standard_Integer selectionMode = AIS_Shape::SelectionMode(TopAbs_SHAPE);
    // Native capture supplied by the viewer's main-thread B1 admission. The
    // amount-specific immutable input is prepared only when a value is set.
    std::shared_ptr<const RetainedBevelAdapter::Capture> retainedCapture;
};

//! Frozen v1 rail eligibility shared by read-only selection capture and the
//! controller's final source proof. It is observational and fails closed.
Standard_Boolean IsBevelEdgeEligible(
    const TopoDS_Edge& edge) noexcept;

//! R9-C3 (CTO 22 Nov 18:47): true when the two faces of `shape` that meet at
//! `edge` meet smoothly there (the same direction on both sides, as where a
//! round meets a flat side), or when the edge is a seam inside one face. A
//! Bevel can never be made on such an edge; Object and Face mode skip them,
//! and a mixed Edge pick skips them when a sharp edge remains.
//! Unknown geometry counts as sharp (the Bevel then decides as before).
Standard_Boolean IsSmoothBevelEdge(
    const TopoDS_Shape& shape,
    const TopoDS_Edge& edge) noexcept;
//! The same with the part's edge-to-faces map built once by the caller
//! (TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, map)), so a
//! whole part's edges are judged in one pass (CTO 22 Nov 22:05).
Standard_Boolean IsSmoothBevelEdge(
    const TopTools_IndexedDataMapOfShapeListOfShape& facesOfEdge,
    const TopoDS_Edge& edge) noexcept;

//! DEBUG/test selection seams resolve deterministic indices only after a
//! bounded occurrence walk, keeping the same pre-map work ceiling as admission.
Standard_Boolean TryResolveCanonicalBevelEdgeTopologyIndexBounded(
	const TopoDS_Shape& shape,
	Standard_Size zeroBasedIndex,
	Standard_Size maximumTopologyOccurrences,
	TopoDS_Edge& edge) noexcept;

//! Explicit renderer publication input. The snapshot builder never discovers
//! transient Bevel geometry by enumerating the AIS context.
struct BevelPreviewCapture {
    std::vector<Handle(AIS_Shape)> results;
    std::vector<TDF_Label> suppressedSourceLabels;
};

#ifdef DEBUG
struct BevelPreviewDebugState {
    BevelPreviewState state = BevelPreviewState::Selecting;
    std::uint64_t generation = 0;
    std::uint64_t submittedCount = 0;
    std::uint64_t startedCount = 0;
    std::uint64_t completedCount = 0;
    std::uint64_t cancelledCount = 0;
    std::uint64_t pendingReplacementCount = 0;
    std::uint64_t acceptedCount = 0;
    std::uint64_t staleSuppressionCount = 0;
    Standard_Boolean activeOperation = Standard_False;
    Standard_Boolean workerActive = Standard_False;
    Standard_Boolean workerPending = Standard_False;
    Standard_Boolean canApply = Standard_False;
    Standard_Boolean selectionFrozen = Standard_False;
    Standard_Boolean documentCommandOpen = Standard_False;
    Standard_Boolean lastComputeWasMainThread = Standard_False;
    Standard_Real value = 0.0;
    Standard_Size sourceCount = 0;
    Standard_Size edgeCount = 0;
    Standard_Size sourceEdgeCount = 0;
    Standard_Integer capturedEdgeTopologyIndex = -1;
    Standard_Real capturedEdgeLength = 0.0;
    Standard_Size candidateTopologyNodeCount = 0;
    Standard_Size candidateSolidCount = 0;
    Standard_Real candidateVolume = 0.0;
    Standard_Real candidateBounds[6] = {};
};
#endif

class BevelPreviewWorker;
struct BevelPreviewWorkerResult;

class BevelOperationController
    : public std::enable_shared_from_this<BevelOperationController> {
public:
    static constexpr std::size_t kMaxSourceBodies = 8;
    static constexpr Standard_Size kMaxSelectedEdges = 128;
    //! kMaxSelectedEdges; a DEBUG build may raise it with the environment
    //! variable SHAPEYARD_BEVEL_MAX_EDGES (1...1024) to measure what a larger
    //! limit costs (CTO 22 Nov 18:47). A user's build always takes kMaxSelectedEdges.
    static Standard_Size MaxSelectedEdges() noexcept;
    //! Pieces of one part, counted with repeats (a shared edge twice, its corners each time). 4,096 since
    //! 14 Dec 2026: the joined hollow square bottle (240 faces, 3,546 counted, 1,264 distinct) opens Bevel.
    static constexpr Standard_Size kMaxSourceTopologyNodes = 4'096;
    static constexpr Standard_Size kMaxCaptureTopologyNodes = 8'192;
    static constexpr Standard_Size kMaxStyledSubshapeLabels = 1'024;
    static constexpr Standard_Size kMaxResultTopologyNodes = 32'768;
    static constexpr Standard_Size kMaxResultSolids = 8;
    static constexpr Standard_Real kMaxDistance = 20.0;

    BevelOperationController() = delete;
    BevelOperationController(
        Handle(AIS_InteractiveContext) context,
        Handle(OcctDocument) document);
    ~BevelOperationController() noexcept;

    //! Pure idle admission. It performs the same bounded source and edge proof
    //! as begin(), without cancelling an operation or mutating selection,
    //! presentation, controller, or document state.
    Standard_Boolean canBegin(
        const std::vector<BevelSourceSelection>& selection) const noexcept;
    //! Direct Round is intentionally narrower than legacy signed Bevel: all
    //! selected edges must resolve to exactly one editable solid.
    Standard_Boolean canBeginRound(
        const std::vector<BevelSourceSelection>& selection) const noexcept;
    Standard_Boolean begin(
        const std::vector<BevelSourceSelection>& selection) noexcept;
    Standard_Boolean beginRound(
        const std::vector<BevelSourceSelection>& selection) noexcept;
    void setRetainedAdapter(RetainedBevelAdapter adapter) noexcept;
	//! Used only after an in-tool AIS selection refresh became empty/invalid.
	//! It retires a coherent pristine Selecting ledger without touching any
	//! preview or retained Computing/Ready/Failed operation.
	Standard_Boolean retireIdleSelectingSelection() noexcept;
    Standard_Boolean setValue(Standard_Real signedDistance) noexcept;
    Standard_Boolean setRoundRadius(Standard_Real radius) noexcept;
    Standard_Real roundMetersPerUnit() const noexcept;
    Standard_Real roundMaximumRadiusMM() const noexcept;
    //! Metres of the user's world per stored unit for the active Bevel:
    //! document unit x the parts' common scale. 0 when no Bevel is active,
    //! the unit is unreadable, or the selected parts have different scales
    //! (one typed millimetre value cannot mean the same on each of them).
    Standard_Real bevelMetersPerUnit() const noexcept;
    BevelApplyResult apply() noexcept;
    Standard_Boolean cancel() noexcept;

    Standard_Boolean canApply() const noexcept;
	//! Current synchronous capture ceiling. DEBUG may inject a smaller value;
	//! callers use it before source-wide maps as well as controller validation.
	Standard_Size maximumCaptureTopologyNodes() const noexcept;
    Standard_Boolean hasActiveOperation() const noexcept;
    Standard_Boolean isSelectionFrozen() const noexcept;
    BevelPreviewState previewState() const noexcept;
    std::uint64_t previewGeneration() const noexcept;
    BevelFailureObservation failureObservation() const noexcept;
    Standard_Boolean capturePreview(
        BevelPreviewCapture& capture) const noexcept;
    void setPreviewStateChangedCallback(std::function<void()> callback);

#ifdef DEBUG
    BevelPreviewDebugState debugPreviewState() const noexcept;
    void debugSetWorkerBlocked(Standard_Boolean blocked) noexcept;
    void debugSetMaximumCaptureTopologyNodes(Standard_Size limit) noexcept;
    void debugSetMaximumResultTopologyNodes(Standard_Size limit) noexcept;
    void debugSetMaximumResultSolids(Standard_Size limit) noexcept;
    void debugSetTransactionFailureCount(Standard_Size count) noexcept;
    void debugSetCancelDiscardFailureCount(Standard_Size count) noexcept;
    Standard_Boolean debugMutateFirstSourcePersistedTransform() noexcept;
    //! Check seam: while on, a plain Bevel stores the builder's raw result (a
    //! compound around the one solid), exactly as builds before 15 Nov 2026
    //! did, so a check can make such a saved part without an old build.
    static void debugSetPlainResultKeepsBuilderWrapper(
        Standard_Boolean keeps) noexcept;
#endif

private:
    struct Source {
        Handle(AIS_Shape) original;
        TDF_Label label;
        //! The solid the Bevel is built on.
        TopoDS_Shape shape;
        //! The part as stored and shown: `shape` itself, or (App Store 5.34.1
        //! Union/Subtract results) a compound around it. Currency checks use this.
        TopoDS_Shape stored;
        //! A Join/Cut result's Boolean record, dropped in the Bevel command (Undo restores it).
        TDF_Label bakedBooleanRecord;
        std::vector<TopoDS_Edge> edges;
        std::vector<Standard_Size> edgeTopologyIndices;
        gp_Trsf transform;
        Standard_Integer selectionMode =
            AIS_Shape::SelectionMode(TopAbs_SHAPE);
        std::string entityIdentifier;
        std::string definitionIdentifier;
        Standard_Size topologyNodeCount = 0;
        Standard_Size sourceEdgeCount = 0;
        std::shared_ptr<const RetainedBevelAdapter::Capture> retainedCapture;
        // A standalone saved Hole that Apply bakes in its own command.
        Standard_Boolean bakesSavedCut = Standard_False;
        // R9-C3 Ramp (A): the part carries an editable Ramp; Apply bakes it.
        Standard_Boolean bakesRamp = Standard_False;
        // Spin Bevel (CTO 1 Dec 07:00): a part made with Spin, bevelled as its
        // solid; its Spin record stays, not current after the Apply.
        Standard_Boolean bevelsSpunSolid = Standard_False;
        // Its Spin record was current at begin (CTO 1 Dec 10:50: a second Bevel or a
        // stretch begins with a record that is already not current).
        Standard_Boolean spinWasCurrent = Standard_False;
        //! True when any face of the part carries its own look (a painted
        //! face, or a Join of parts that look different). A flat Bevel then
        //! never merges flat seams: the merge would give a two-look side one
        //! look (Fable engine review 5 F1, CTO 20 Nov 15:37).
        Standard_Boolean hasFaceLooks = Standard_True;
        std::shared_ptr<const RetainedBevelAdapter::PreparedPreview>
            retainedPrepared;
        std::optional<retained_edge_treatment::Edit> retainedEdit;
        std::shared_ptr<const retained_edge_treatment::DetachedResult> retainedResult;
    };

    Standard_Boolean tryPrepareSources(
        const std::vector<BevelSourceSelection>& selection,
        std::vector<Source>& sources) const noexcept;
    Standard_Boolean preparedSourcesAreCurrent(
        const std::vector<Source>& sources,
        Standard_Boolean requireDisplayed) const noexcept;
	Standard_Boolean hasPristineSelectingLedger() const noexcept;
	Standard_Boolean canAtomicallyReplaceSelectingSources() const noexcept;

    Standard_Boolean enqueuePreviewRequest() noexcept;
    Standard_Boolean setValueImpl(
        Standard_Real value, Standard_Boolean refuseOutOfRange) noexcept;
    void acceptWorkerResult(BevelPreviewWorkerResult result) noexcept;
    void cancelWorkerRequests() noexcept;
    Standard_Boolean installPreview(
        const std::vector<TopoDS_Shape>& results) noexcept;
    Standard_Boolean discardPreview(
        Standard_Boolean restoreSources) noexcept;
    Standard_Boolean sourcesAreCurrent() const noexcept;
    std::string selectionFingerprint(Standard_Boolean& complete) const;
    void notifyPreviewStateChanged() noexcept;
    void recordFailure(BevelFailureKind kind,
        Standard_Real largestFittingValue = 0.0) noexcept;
    void clearState() noexcept;
    Standard_Boolean abortOpenCommand(
        const Handle(TDocStd_Document)& document) noexcept;

private:
    Handle(AIS_InteractiveContext) myContext;
    Handle(OcctDocument) myDoc;
    std::vector<Source> mySources;
    std::vector<Handle(AIS_Shape)> myPreviewResults;
    std::shared_ptr<BevelPreviewWorker> myWorker;
    RetainedBevelAdapter myRetainedAdapter;
    std::function<void()> myPreviewStateChangedCallback;
    BevelPreviewState myState = BevelPreviewState::Selecting;
    Standard_Real myValue = 0.0;
    std::uint64_t myGeneration = 0;
    BevelFailureObservation myFailureObservation;
    std::string myRequestedFingerprint;
    Standard_Boolean myCanApply = Standard_False;
    Standard_Boolean mySelectionFrozen = Standard_False;
    Standard_Boolean myStateValid = Standard_True;
    Standard_Boolean myRoundOwned = Standard_False;
    Standard_Real myRoundMetersPerUnit = 0.0;
    Standard_Real myRoundMaximumRadiusMM = 0.0;
#ifdef DEBUG
    Standard_Boolean myDebugWorkerBlocked = Standard_False;
    Standard_Size myDebugMaximumCaptureTopologyNodes =
        kMaxCaptureTopologyNodes;
    Standard_Size myDebugMaximumResultTopologyNodes =
        kMaxResultTopologyNodes;
    Standard_Size myDebugMaximumResultSolids = kMaxResultSolids;
    Standard_Size myDebugTransactionFailureCount = 0;
    Standard_Size myDebugCancelDiscardFailureCount = 0;
    std::uint64_t myDebugAcceptedCount = 0;
    std::uint64_t myDebugStaleSuppressionCount = 0;
#endif

    friend class BevelPreviewWorker;
};

} // namespace core3d

#endif // BevelOperationController_hpp
