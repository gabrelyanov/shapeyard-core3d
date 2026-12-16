#ifndef OrdinaryEditController_hpp
#define OrdinaryEditController_hpp
#include <gp_Ax2.hxx>

#include "OrdinaryEditCommand.hpp"
#include "../OCCTKit/NativeModelingReceipt.hxx"
#include "../OCCTKit/RectangularLoftRebuild.hxx"
#include "NativeModelingRequest.hxx"
#include "../OCCTKit/NativeRigidPlacementEvidence.hxx"
#include "../OCCTKit/NativeOpeningDependentReplay.hxx"
#include "../OCCTKit/NativeOpeningContext.hxx"
#include "../OCCTKit/SavedCutSourceDetachedWork.hxx"
#include "../OCCTKit/SavedProgramSourceDetachedWork.hxx"
#include "../OCCTKit/RetainedBooleanEditValues.hxx"
#include "../OCCTKit/RetainedEdgeTreatmentSnapshot.hxx"
#include "../OCCTKit/FeaturePatternProfileContinuation.hxx"
#include "../OCCTKit/RetainedEdgeTreatmentR2Snapshot.hxx"
#include "../OCCTKit/SourceFaceProvenanceRecord.hxx"
#include <SelectMgr_EntityOwner.hxx>
#include <memory>
#include <map>
#include <Graphic3d_NameOfMaterial.hxx>
#include <Quantity_NameOfColor.hxx>
#include <optional>
#include <variant>
#include <vector>
#include <gp_GTrsf.hxx>

namespace core3d {
enum class PrimitiveManipulatorType;
enum class ShapeSelectionMode;

enum class OrdinaryEditKind : std::uint8_t { Transform, Add, Remove, Appearance, Name, Visibility, Grouping };
enum class OrdinaryEditState : std::uint8_t { Idle, OpenOwned, OutcomeUnknown, RepairPending, Publishing };
enum class OrdinaryEditResult : std::uint8_t {
    NoChange = 0,
    Committed = 1,
    RetryableFailure = 2,
    BudgetRefused = 6,
    OutcomeUnknown = 3,
    Busy = 4,
    Invalid = 5
};

#if DEBUG
namespace debug {

//! SAB-N2 fixed boundaries in OcctDocument::StageRetainedEdgeTreatment.
//! Values are a test contract and must not be renumbered.
enum class RetainedEdgeTreatmentFaultSite : std::uint8_t {
    AfterOwnerShapeWrite = 0,
    ShapeStagedBoundary = 1,
    AfterLoftRebind = 2,
    AfterSourceStage = 3,
    ProfileReader = 4,
    EnclosureReader = 5,
    LoftReader = 6,
    AfterTreatmentAttribute = 7,
    AfterTreatmentBinding = 8,
    PairedReadback = 9,
    TreatmentReadback = 10,
    AfterSideCapture = 11,
    AfterCaptureBeforePublish = 12,
};

enum class RetainedEdgeTreatmentFaultDelivery : std::uint8_t {
    ReturnFalse = 0,
    ThrowStandardFailure = 1,
};

struct RetainedEdgeTreatmentFaultReceipt final {
    RetainedEdgeTreatmentFaultSite site =
        RetainedEdgeTreatmentFaultSite::AfterOwnerShapeWrite;
    RetainedEdgeTreatmentFaultDelivery delivery =
        RetainedEdgeTreatmentFaultDelivery::ReturnFalse;
    std::uint32_t hits = 0;
};

//! Main-owned, one-shot request. The controller additionally binds the request
//! to the exact immutable Snapshot instance before forwarding it to the stage.
class RetainedEdgeTreatmentStageFault final {
public:
    RetainedEdgeTreatmentStageFault(RetainedEdgeTreatmentFaultSite site,
        RetainedEdgeTreatmentFaultDelivery delivery,
        const retained_edge_treatment::Snapshot* target) noexcept
        : site_(site), delivery_(delivery), target_(target) {}
    RetainedEdgeTreatmentFaultDelivery delivery() const noexcept { return delivery_; }
    const retained_edge_treatment::Snapshot* target() const noexcept { return target_; }
    bool consumed() const noexcept { return consumed_; }
    const RetainedEdgeTreatmentFaultReceipt& receipt() const noexcept { return receipt_; }
    bool consumeAt(RetainedEdgeTreatmentFaultSite at) noexcept {
        if (consumed_ || at != site_) return false;
        consumed_ = true;
        receipt_.site = site_;
        receipt_.delivery = delivery_;
        receipt_.hits = 1;
        return true;
    }
private:
    RetainedEdgeTreatmentFaultSite site_;
    RetainedEdgeTreatmentFaultDelivery delivery_;
    const retained_edge_treatment::Snapshot* target_ = nullptr;
    bool consumed_ = false;
    RetainedEdgeTreatmentFaultReceipt receipt_;
};

} // namespace debug
#endif
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::NoChange) == 0);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::Committed) == 1);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::RetryableFailure) == 2);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::BudgetRefused) == 6);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::OutcomeUnknown) == 3);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::Busy) == 4);
static_assert(static_cast<std::uint8_t>(OrdinaryEditResult::Invalid) == 5);
enum class OrdinaryTransformOperation : std::uint8_t { Translate, Rotate, Scale, MeshUVAtlas, MeshVertexMove, MeshWindingRepair, ProfileRebuild, EnclosureRebuild, SweepRebuild, LoftStationRebuild, CylindricalCut, CylindricalCutSourceRebuild, CylindricalCutProgramSourceRebuild, MeshRegionExtrude, MeshRegionInset, CylindricalCutRing, WedgeCut, RetainedFillet, RetainedEdgeTreatment, CompleteProfileRebuild, MeshSolidConversion,
    // Seat (CTO 14 Dec, release 3): one rigid turn-and-move of one part, size and shape unchanged.
    Place,
    // By numbers step 2b (editor, release 3): new sizes and a turn and/or move of one part in one step. Admitted
    // where Scale is for the size half (IsResizeOperation) and by the rigid-placement scale/mirror rule for the rest.
    NumericPlacement };
//! The operations that may give a part a new size: Scale, and By numbers' size-with-placement (Condition 4, BYNUMBERS-SLICE1-DESIGN).
inline bool IsResizeOperation(OrdinaryTransformOperation op) noexcept {
    return op==OrdinaryTransformOperation::Scale||op==OrdinaryTransformOperation::NumericPlacement;
}
inline bool IsCylindricalCutOperation(OrdinaryTransformOperation op) noexcept {
    return op==OrdinaryTransformOperation::CylindricalCut||op==OrdinaryTransformOperation::CylindricalCutRing||op==OrdinaryTransformOperation::WedgeCut||op==OrdinaryTransformOperation::RetainedFillet;
}


// Main-only proof lifetime. No callbacks, app objects or worker-captured handles.
// Only the ordinary controller can seal this result; an unresolved ledger retains it.
class NativeModelingReceiptResolution final {
public:
    enum class State { Pending, Committed, Aborted, Unchanged };
    State state() const noexcept { return state_; }
    const receipt::Record& record() const noexcept { return record_; }
private:
    friend class OrdinaryEditController;
    State state_=State::Pending;
    receipt::Record record_;
};
struct NativeModelingEpoch final { bool retired=false; }; // read/write main only
struct NativeModelingPermitIssuer; // Defined solely at the owner reservation boundary.
class NativeModelingCommitPermit final {
public:
    NativeModelingCommitPermit(const NativeModelingCommitPermit&)=delete;
    NativeModelingCommitPermit& operator=(const NativeModelingCommitPermit&)=delete;
    bool current() const noexcept {
        return session_&&request_&&!session_->retired&&!request_->retired;
    }
    const std::shared_ptr<NativeModelingReceiptResolution>& resolution() const noexcept { return resolution_; }
private:
    friend struct NativeModelingPermitIssuer;
    friend class Core3DViewer;
    friend class OrdinaryEditController;
    NativeModelingCommitPermit()=default;
    receipt::Key key_;
    receipt::Operation operation_=receipt::Operation::CreateEnclosure;
    request::Descriptor descriptor_;
    std::vector<receipt::UUID> featureIDs_;
    Handle(TDocStd_Document) document_;
    receipt::Catalog previous_;
    std::optional<placement::Evidence> expectedPlacement_;
    std::optional<receipt::Effect> expectedSource_; // Rebuild-only, main-owned native proof.
    std::shared_ptr<NativeModelingEpoch> session_,request_;
    std::shared_ptr<NativeModelingReceiptResolution> resolution_;
    std::optional<request::Admission> admission_;
    bool attached_=false,admitted_=false;
#if DEBUG
    bool debugStageFailure_=false;
    bool debugBeforeReleaseFailure_=false;
#endif
};
struct OrdinaryModelingReceiptLedger {
    std::shared_ptr<NativeModelingCommitPermit> permit;
    receipt::Catalog candidate;
    receipt::Record record;
    bool staged=false;
};

//! Rotation of a selection around an explicit world-space point, in model
//! units. delta must be a unit-scale rigid transform that fixes the pivot.
struct OrdinaryRotationAroundPivot {
    gp_Pnt pivot;
    gp_Trsf delta;
};

//! Session-local logical vertices and a world-space vector in document mm.
struct OrdinaryMeshVertexMove {
    std::vector<std::uint32_t> vertices;
    gp_Vec worldDelta;
    std::vector<Standard_Byte> candidatePartition;
};
struct OrdinaryMeshRegionExtrude {
    std::uint32_t seedTriangle=0;
    std::vector<std::uint32_t> resolvedTriangles;
    double distanceMM=0;
    std::uint8_t sideUVPolicy=1; // boundaryStripNormalized
    std::vector<Standard_Byte> candidatePartition;
};
struct OrdinaryMeshRegionInset {
    std::uint32_t seedTriangle=0;
    std::vector<std::uint32_t> resolvedTriangles;
    double distanceMM=0;
    std::vector<Standard_Byte> candidatePartition;
    std::uint32_t centerSeedTriangle=0;
};

// Minted only after the inspector validates its exact original lease and
// computes the candidate through the shared touch calculation. Ordinary
// admission compares the descriptor, baseline and matrix before opening OCAF.
class NativePlacementContinuation final {
    friend class TransformInspectorMeasurementController;
    friend class OrdinaryEditController;
    NativePlacementContinuation()=default;
    request::Descriptor descriptor_;
    gp_Trsf candidate_;
    TopoDS_Shape shape_;
    TDF_Label label_;
};
struct SweepRebuildGuard; // Opaque immutable source catalog, main only.
struct OrdinaryTransformChange {
    TDF_Label label;
    Handle(AIS_Shape) presentation;
    TopoDS_Shape shape;
    gp_Trsf transform;
    OrdinaryTransformOperation operation = OrdinaryTransformOperation::Translate;
    std::optional<OrdinaryRotationAroundPivot> rotationAroundPivot;
    // Exact common world delta for a collective viewport/alignment edit.
    // Native admission uses it only to carry an authored complete-group origin.
    std::optional<gp_Trsf> collectiveWorldDelta;
    OcctMeshUVAtlasOptions meshUVAtlasOptions;
    // A resize that rebuilds the shape (Dimensions): how the old geometry maps
    // onto the new one, so colours put on single faces follow their faces.
    // Absent: such colours stay on the faces that did not move.
    std::optional<gp_GTrsf> faceColourMap;
    std::optional<OrdinaryMeshVertexMove> meshVertexMove;
    std::optional<OrdinaryMeshRegionExtrude> meshRegionExtrude;
    std::optional<OrdinaryMeshRegionInset> meshRegionInset;
    std::shared_ptr<const NativePlacementContinuation> placementContinuation;
    std::optional<profile::Parameters> profileRebuild;
    std::shared_ptr<const retained_edge_treatment::CompleteProfileRebuildCapture>
        completeProfileCapture;
    std::shared_ptr<const retained_edge_treatment::CompleteProfileRebuildResult>
        completeProfileResult;
    // Present together only for the sealed Profile -> D4 continuation path.
    // These are native capabilities, never caller-authored recipe bytes.
    std::shared_ptr<const profile_d4::CurrentCapture> profileD4Capture;
    std::shared_ptr<const profile_d4::PreparedHostEdit> profileD4Result;
    std::optional<enclosure::Parameters> enclosureRebuild;
    // Keeps a Case edit's edge-treatment rebind proof live until its commit.
    std::shared_ptr<const retained_edge_treatment::EnclosureRebindCapture>
        enclosureRebindCapture;
    std::optional<planar_sweep::Definition> sweepRebuild;
    std::optional<rectangular_loft::Definition> loftRebuild;
    std::optional<rectangular_loft::StationDimensionEdit> loftStationEdit;
    std::shared_ptr<const SweepRebuildGuard> sweepSource;
    std::shared_ptr<const retained_solid::Payload> cut;
    std::shared_ptr<const OcctSavedCutSceneState> cutSource;
    // Whole-program typed append/identified-radius input. Set exactly when the
    // cut carrier holds a v2 Program; the ordinary owner and the document stage
    // independently recompute the legal transition from the captured original.
    std::optional<retained_boolean::ProgramEdit> cutProgramEdit;
    // Separate native source/base/result path. No radius payload or AI permit.
    std::optional<saved_cut_source_edit::Patch> cutSourcePatch;
    std::shared_ptr<const SavedCutSourceDetachedResult> cutSourceRebuild;
    // Explicit whole-program source path: the complete typed recipe transition
    // with the paired native-constructed detached result. Set exactly for
    // CylindricalCutProgramSourceRebuild; never combined with the legacy
    // one-bore fields, a radius/append carrier or an AI permit above.
    std::optional<saved_cut_source_edit::Patch> cutProgramSourcePatch;
    std::shared_ptr<const SavedProgramSourceDetachedResult> cutProgramSourceRebuild;
    // B1 is the only non-Boolean retained suffix. The immutable capture, closed
    // edit and detached proof travel together; none is a commit permit.
    std::shared_ptr<const retained_edge_treatment::Snapshot> edgeTreatmentSnapshot;
    std::optional<retained_edge_treatment::Edit> edgeTreatmentEdit;
    std::shared_ptr<const retained_edge_treatment::DetachedResult> edgeTreatmentResult;
    std::shared_ptr<const retained_edge_treatment::r2::Snapshot> edgeTreatmentSnapshotR2;
    std::shared_ptr<const retained_edge_treatment::r2::MigrationCapture> edgeTreatmentMigrationR2;
    std::optional<retained_edge_treatment::r2::MigrationM3> edgeTreatmentMigrationRequestR2;
    // A1 first enrollment of an un-enrolled A1-composite RetainedBoolean owner;
    // mutually exclusive with the snapshot and migration arms above.
    std::shared_ptr<const retained_edge_treatment::r2::EnrollmentCapture> edgeTreatmentEnrollmentR2;
    std::shared_ptr<const retained_edge_treatment::r2::DetachedResult> edgeTreatmentResultR2;
    // Dimensions on a part with a standalone saved Hole (HOLE-BOX-DIM): the hole's record is
    // removed in this same command (OcctDocument::PrepareBooleanResultForFaceEdit, as Push-pull
    // does) and the resized solid keeps the hole as plain geometry; Undo restores the record.
    bool bakeSavedCut = false;
    // Inspector-only lineage, bound to the exact candidate in the same OCAF command.
    int inspectorPrimitiveKind = 0;
    std::array<double, 6> inspectorPrimitiveBounds{};
};

struct OrdinaryTransformRecord {
    OcctObjectTransformState previous;
    OcctObjectTransformState candidate;
    OrdinaryTransformChange requested;
};

//! The rigid-placement rules, in one function for every caller that turns and moves a part in one step (Seat's
//! Place, editor's By numbers; CTO 14 Dec 22:08): only the placement may change - the same shape, the same size
//! (scale), no mirror flip. The caller keeps its own rules about who may ask (permits, how many parts, collective).
bool OrdinaryPlacementIsRigid(const OcctObjectTransformState& previous, const OrdinaryTransformChange& request) noexcept;
//! The scale and mirror half of the rigid-placement rule (used alone where the shape is meant to change: NumericPlacement).
bool OrdinaryPlacementKeepsScaleAndHand(const OcctObjectTransformState& previous, const OrdinaryTransformChange& request) noexcept;

struct SweepRebuildGuard; // Main-owned bounded catalog; never dispatched to geometry workers.
struct OrdinaryTransformLedger {
    std::shared_ptr<SweepRebuildGuard> sweepGuard;
    std::shared_ptr<const OcctSavedCutSceneState> cutPrevious,cutCandidate;
    // Minted by the paired document stage, never supplied as a request payload.
    std::shared_ptr<const retained_solid::Payload> cutSourcePayload;
    std::optional<retained_edge_treatment::Record> edgeTreatmentReadback;
    std::optional<retained_edge_treatment::r2::Record> edgeTreatmentReadbackR2;
    std::optional<OrdinaryModelingReceiptLedger> modelingReceipt;
    std::vector<OrdinaryTransformRecord> records;
    OcctSavedGroupState groupsPrevious, groupsRequested, groupsCandidate;
    bool groupOriginChanges = false;
    bool candidateSealed = false;
    // M14-1: this command put colours of single faces onto a rebuilt shape (a size change).
    // The drawing kept in place still holds the old faces' colours and shows none of them,
    // so reconciliation redraws from the document (the existing rebuildTransform fallback).
    bool faceLooksCarried = false;
    // Typed, native-only failure evidence. This is set only when a retained
    // operation's checked budget rejects work. Reconciliation still proves
    // prior/candidate state; the flag merely preserves the refusal cause once
    // a verified prior-state settlement has been established.
    bool retainedBudgetRefused = false;
    std::shared_ptr<const dependent_replay::Plan> dependentReplay;
    std::shared_ptr<const dependent_replay::PreparedReplay> profileD4Replay;
    std::shared_ptr<native_opening::Context> dependentContext;
    std::shared_ptr<native_opening::CommandLease> dependentLease;
    std::vector<Handle(SelectMgr_EntityOwner)> selectionOwners;
    PrimitiveManipulatorType manipulatorType = static_cast<PrimitiveManipulatorType>(0);
    bool hadManipulator = false;
};

struct OrdinaryNameChange {
    TDF_Label label;
    TCollection_ExtendedString name;
};

struct OrdinaryNameRecord {
    OcctObjectNameState previous;
    OcctObjectNameState candidate;
    OrdinaryNameChange requested;
};

//! Names do not replace presentations or selection. Retain exact authority
//! across uncertain transaction outcomes before publishing the new metadata.
struct OrdinaryNamePresentation {
    Handle(AIS_Shape) presentation;
    TopoDS_Shape shape;
    gp_Trsf transform;
};

struct OrdinaryNameLedger {
    std::vector<OrdinaryNameRecord> records;
    bool candidateSealed = false;
    std::vector<Handle(SelectMgr_EntityOwner)> selectionOwners;
    PrimitiveManipulatorType manipulatorType = static_cast<PrimitiveManipulatorType>(0);
    ShapeSelectionMode selectionMode = static_cast<ShapeSelectionMode>(0);
    bool hadManipulator = false;
    gp_Trsf manipulatorTransform;
    std::vector<Handle(AIS_InteractiveObject)> manipulatorObjects;
    std::vector<TDF_Label> manipulatorSourceLabels;
    std::vector<TopoDS_Shape> manipulatorCachedShapes;
    std::vector<OrdinaryNamePresentation> selectedPresentations;
    Handle(AIS_InteractiveObject) manipulatorPresentation;
    gp_Ax2 manipulatorPosition;
};

struct OrdinaryVisibilityChange {
    TDF_Label label;
    bool visible = true;
};

struct OrdinaryVisibilityRecord {
    OcctObjectVisibilityState previous;
    OcctObjectVisibilityState candidate;
    OrdinaryVisibilityChange requested;
};

struct OrdinaryVisibilityLedger {
    std::vector<OrdinaryVisibilityRecord> records;
    bool candidateSealed = false;
    std::vector<Handle(SelectMgr_EntityOwner)> selectionOwners;
    std::vector<OcctObjectNameState> selectedObjects;
    OrdinaryNameLedger authority;
    PrimitiveManipulatorType manipulatorType = static_cast<PrimitiveManipulatorType>(0);
    ShapeSelectionMode selectionMode = static_cast<ShapeSelectionMode>(0);
    bool hadManipulator = false;
    std::vector<Handle(AIS_Shape)> targetPresentations;
};

struct OrdinaryAppearanceLedger {
    std::shared_ptr<const OcctPBRScalarPreparation> prepared;
    std::shared_ptr<const OcctPBRScalarState> previous,candidate;
    OrdinaryNameLedger authority;
    bool candidateSealed=false;
};

struct OrdinaryColourLedger {
    std::shared_ptr<const OcctPBRColourPreparation> prepared;
    std::shared_ptr<const OcctPBRScalarState> previous,candidate;
    OrdinaryNameLedger authority;
    bool candidateSealed=false;
};

//! Organization is a distinct durable family; names of objects, geometry,
//! transforms and existing presentation/selection authority are preserved.
struct OrdinaryGroupingLedger {
    OcctSavedGroupState previous;
    OcctSavedGroupState candidate;
    std::vector<OcctSavedGroup> requested;
    std::vector<OcctObjectNameState> objects;
    OrdinaryNameLedger authority;
    bool candidateSealed = false;
};


//! Private, prepared geometry. Ordinary creation never borrows a live source
//! presentation and never publishes it until the durable result is proven.
struct OrdinaryCreationRequest {
    Handle(AIS_Shape) presentation;
    Graphic3d_NameOfMaterial material = Graphic3d_NameOfMaterial_ShinyPlastified;
    Quantity_NameOfColor color = Quantity_NOC_WHITE;
    OcctGeometryRepresentation representation = OcctGeometryRepresentation::BRep;
    std::optional<profile::Parameters> profile;
    std::string profileIdentifier;
    std::optional<enclosure::Parameters> enclosure;
    std::string enclosureIdentifier;
    std::optional<planar_sweep::Definition> sweep;
    std::string sweepIdentifier;
    std::optional<rectangular_loft::Definition> loft;
    std::string loftIdentifier;
    std::optional<TCollection_ExtendedString> name; // Staged in this same creation command.
};
struct OrdinaryCreationRecord {
    OrdinaryCreationRequest requested;
    TopoDS_Shape shape;
    gp_Trsf transform;
    OcctObjectNameState candidate;
};
//! Existing roots may be assemblies or read-only imported occurrences. They
//! are preserved, not subjected to the new object's editable-root admission.
struct OrdinaryCreationRoot {
    TDF_Label label;
    TopoDS_Shape shape;
    std::string entityIdentifier;
    std::string definitionIdentifier;
    OcctGeometryRepresentation representation = OcctGeometryRepresentation::Invalid;
    profile::Record profile;
    enclosure::Record enclosure;
    sweep_persistence::Record sweep;
    loft_persistence::Record loft;
};
using OrdinaryCreationCatalog = std::map<std::string, OrdinaryCreationRoot>;
//! Exact retained source and intended derived-copy metadata.
struct OrdinaryMeshCopySource {
    Handle(AIS_Shape) presentation;
    OcctObjectVisibilityState previous;
    OcctObjectVisibilityState candidate;
    OcctScalarAppearanceState appearance;
    OcctReferenceAxisReadState axisState = OcctReferenceAxisReadState::Invalid;
    OcctReferenceAxis axis;
    TCollection_ExtendedString destinationName;
    //! Exact per-source-face analytic provenance captured with the private
    //! copy geometry (N1); persisted on the copy label in the same creation
    //! command, so one Undo removes it and Redo restores it.
    std::vector<core3d::meshcopy::SourceFaceRecord> faces;
};

struct OrdinaryCreationLedger {
    std::shared_ptr<ordinary_naming::Record> namingHistory;
    std::optional<OrdinaryModelingReceiptLedger> modelingReceipt;
    std::optional<OrdinaryMeshCopySource> meshCopy;
    OrdinaryCreationCatalog previousRoots;
    OcctSavedGroupState groups;
    std::vector<OrdinaryCreationRecord> records;
    OrdinaryNameLedger authority;
    bool candidateSealed = false;
};

//! Typed presentation boundary. The viewer implements admission/repair for
//! exact selection, tool, manipulator and renderer identity. Neither method
//! may mutate OCAF or call NotifyChanges. No captured callbacks in a ledger.
class OrdinaryEditPresentationHost {
public:
    virtual ~OrdinaryEditPresentationHost() = default;
    virtual bool admitTransform(OrdinaryTransformLedger& ledger) noexcept = 0;
    virtual bool admitCreation(OrdinaryCreationLedger&) noexcept { return false; }
    virtual bool admitMeshCopy(OrdinaryCreationLedger&) noexcept { return false; }
    virtual bool repairMeshCopy(const OrdinaryCreationLedger&, bool) noexcept { return false; }
    virtual bool repairCreation(const OrdinaryCreationLedger&, bool) noexcept { return false; }
    virtual bool admitAppearance(OrdinaryAppearanceLedger&) noexcept { return false; }
    virtual bool repairAppearance(const OrdinaryAppearanceLedger&, bool) noexcept { return false; }
    virtual bool admitColour(OrdinaryColourLedger&) noexcept { return false; }
    virtual bool repairColour(const OrdinaryColourLedger&, bool) noexcept { return false; }
    virtual bool admitGrouping(OrdinaryGroupingLedger&) noexcept { return false; }
    virtual bool repairGrouping(const OrdinaryGroupingLedger&, bool) noexcept { return false; }
    virtual bool admitNames(OrdinaryNameLedger&) noexcept { return false; }
    virtual bool admitVisibility(OrdinaryVisibilityLedger&) noexcept { return false; }
    virtual bool repairVisibility(const OrdinaryVisibilityLedger&, bool) noexcept { return false; }
    //! R2-O01 way out: when repairVisibility fails, one bounded full redraw of
    //! the closed document. It writes no OCAF; it returns true only when every
    //! ledger object is drawn exactly as its saved visibility says.
    virtual bool rebuildVisibility(const OrdinaryVisibilityLedger&, bool) noexcept { return false; }
    virtual bool repairNames(const OrdinaryNameLedger&, bool) noexcept { return false; }
    virtual bool repairTransform(const OrdinaryTransformLedger& ledger, bool committed) noexcept = 0;
    //! One bounded full redraw per reconciliation attempt. Only presentation
    //! handles may be replaced; the controller validates them against its
    //! immutable durable snapshots before adopting them or publishing.
    virtual bool rebuildTransform(const OrdinaryTransformLedger& ledger, bool committed,
                                  std::vector<Handle(AIS_Shape)>& replacements) noexcept {
        replacements.clear();
        return false;
    }
};

class OrdinaryEditController;
class OrdinaryDependentSourceMutation;

//! Move-only authority for one synchronous stage/close interval. Destruction
//! requests owned abort/reconciliation; unknown truth remains in the controller.
class Standard_EXPORT OrdinaryEditLease final {
public:
    OrdinaryEditLease() = default;
    OrdinaryEditLease(OrdinaryEditLease&& other) noexcept;
    OrdinaryEditLease& operator=(OrdinaryEditLease&& other) noexcept;
    ~OrdinaryEditLease() noexcept;
    OrdinaryEditLease(const OrdinaryEditLease&) = delete;
    OrdinaryEditLease& operator=(const OrdinaryEditLease&) = delete;
    explicit operator bool() const noexcept { return _token != 0 && !_controller.expired(); }
    OrdinaryEditResult stageAndCommit() noexcept;
    OrdinaryEditResult cancel() noexcept;
private:
    friend class OrdinaryEditController;
    OrdinaryEditLease(std::weak_ptr<OrdinaryEditController> controller, std::uint64_t token,
                      std::shared_ptr<const std::uint8_t> lifetime) noexcept;
    std::weak_ptr<OrdinaryEditController> _controller;
    std::shared_ptr<const std::uint8_t> _lifetime;
    std::uint64_t _token = 0;
};

//! Shared durable state machine with typed transform, creation and metadata
//! families. Remove and Appearance still need their exact snapshot contracts.
//! The owning viewer must retain this controller and gate normal work with
//! blocksNormalWork(), including the synchronous Publishing interval.
class Standard_EXPORT OrdinaryEditController final
    : public std::enable_shared_from_this<OrdinaryEditController> {
public:
    OrdinaryEditController(Handle(OcctDocument) document, OrdinaryEditPresentationHost& host);
    OrdinaryEditController(const OrdinaryEditController&) = delete;
    OrdinaryEditController& operator=(const OrdinaryEditController&) = delete;
    OrdinaryEditLease beginTransform(const std::vector<OrdinaryTransformChange>& changes,
                                     OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginDependentTransform(
        const OrdinaryTransformChange&,
        std::shared_ptr<const dependent_replay::Plan>,
        std::shared_ptr<native_opening::Context>,
        OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginProfileD4Transform(
        const OrdinaryTransformChange&,
        std::shared_ptr<const dependent_replay::PreparedReplay>,
        std::shared_ptr<native_opening::Context>,
        OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginMeshCopy(const Handle(AIS_Shape)& source,
        const TCollection_ExtendedString& name, OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginCreation(const std::vector<OrdinaryCreationRequest>& requests,
                                   OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginModelingCreation(const std::vector<OrdinaryCreationRequest>& requests,
        std::shared_ptr<NativeModelingCommitPermit> permit, OrdinaryEditResult* failure) noexcept;
    OrdinaryEditLease beginModelingRebuild(const OrdinaryTransformChange& change,
        std::shared_ptr<NativeModelingCommitPermit> permit, OrdinaryEditResult* failure) noexcept;
    OrdinaryEditLease beginModelingPlacement(const OrdinaryTransformChange& change,
        std::shared_ptr<NativeModelingCommitPermit> permit, OrdinaryEditResult* failure) noexcept;
    OrdinaryEditLease beginAppearance(const std::shared_ptr<const OcctPBRScalarPreparation>&,
        OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginColour(const std::shared_ptr<const OcctPBRColourPreparation>&,
        OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginGrouping(const std::vector<OcctSavedGroup>& groups,
                                   OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginNames(const std::vector<OrdinaryNameChange>& changes,
                                OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditLease beginVisibility(const std::vector<OrdinaryVisibilityChange>& changes,
                                     OrdinaryEditResult* failure = nullptr) noexcept;
    OrdinaryEditResult reconcile() noexcept;
    bool blocksNormalWork() const noexcept;
    std::shared_ptr<const SweepRebuildGuard> captureSavedSweepRebuildSource() const noexcept;
    bool savedSweepRebuildSourceIsCurrent(const std::shared_ptr<const SweepRebuildGuard>& source) const noexcept;
    OrdinaryEditState state() const noexcept { return _state; }
#ifdef DEBUG
    OrdinaryEditCommandStamp& debugCommandStamp() noexcept { return _command; }
    void debugSetStageFailureIndex(int index) noexcept { _stageFailureIndex = index; }
    void debugSetTruthUnavailableCount(int count) noexcept { _truthUnavailableCount = count; }
    bool debugArmRetainedEdgeTreatmentStageFault(
        std::shared_ptr<const retained_edge_treatment::Snapshot>,
        debug::RetainedEdgeTreatmentFaultSite,
        debug::RetainedEdgeTreatmentFaultDelivery) noexcept;
    bool debugRetainedEdgeTreatmentStageFaultReceipt(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&,
        debug::RetainedEdgeTreatmentFaultReceipt&) const noexcept;
    void debugCancelRetainedEdgeTreatmentStageFault(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&) noexcept;
    //! Fix list A9: the check beginVisibility last refused on; "" when its last call began a lease.
    const char* debugLastVisibilityRefusal() const noexcept { return _debugLastVisibilityRefusal; }
#endif
private:
#ifdef DEBUG
    const char* _debugLastVisibilityRefusal = "";
#endif
    friend class OrdinaryEditLease;
    friend class OrdinaryDependentSourceMutation;
    using PendingEdit = std::variant<OrdinaryTransformLedger, OrdinaryNameLedger, OrdinaryVisibilityLedger, OrdinaryGroupingLedger, OrdinaryCreationLedger, OrdinaryAppearanceLedger, OrdinaryColourLedger>;
    OrdinaryEditResult stageAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult cancel(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileImpl() noexcept;
    OrdinaryEditResult stageCreationAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileCreationImpl() noexcept;
    OrdinaryEditLease beginTransformImpl(const std::vector<OrdinaryTransformChange>& changes,
        OrdinaryEditResult* failure, std::shared_ptr<NativeModelingCommitPermit> permit,
        std::shared_ptr<const dependent_replay::Plan> dependentReplay = {},
        std::shared_ptr<native_opening::Context> dependentContext = {},
        std::shared_ptr<const dependent_replay::PreparedReplay>
            profileD4Replay = {}) noexcept;
    bool bindPlacementReceipt(OrdinaryTransformLedger& ledger,const OrdinaryTransformChange& change,
        const OcctObjectTransformState& previous,std::shared_ptr<NativeModelingCommitPermit> permit) noexcept;
    bool capturePlacementReceipt(const OrdinaryTransformLedger& ledger,placement::Evidence& out) noexcept;
    bool bindRebuildReceipt(OrdinaryTransformLedger& ledger, const OrdinaryTransformChange& change,
        const OcctObjectTransformState& previous, std::shared_ptr<NativeModelingCommitPermit> permit) noexcept;
    bool rebuildReceiptMatches(const OrdinaryTransformLedger& ledger, bool candidate) noexcept;
    bool stageRebuildReceipt(OrdinaryTransformLedger& ledger) noexcept;
    bool stageCreationReceipt(OrdinaryCreationLedger& ledger) noexcept;
    bool creationReceiptMatches(const OrdinaryCreationLedger& ledger, bool candidate) const noexcept;
    bool creationMatches(const OrdinaryCreationLedger& ledger, bool candidate) const noexcept;
    OrdinaryEditLease beginCreationImpl(const std::vector<OrdinaryCreationRequest>& requests,
        std::optional<OrdinaryMeshCopySource> meshCopy, OrdinaryEditResult* failure,
        std::shared_ptr<NativeModelingCommitPermit> permit = {}) noexcept;
    bool meshCopySourceMatches(const OrdinaryMeshCopySource& source, bool candidate) const noexcept;
    OrdinaryEditResult stageAppearanceAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileAppearanceImpl() noexcept;
    OrdinaryEditResult stageColourAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileColourImpl() noexcept;
    OrdinaryEditResult stageGroupingAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileGroupingImpl() noexcept;
    bool groupingMatches(const OrdinaryGroupingLedger& ledger, bool candidate) const noexcept;
    OrdinaryEditResult stageNamesAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileNamesImpl() noexcept;
    OrdinaryEditResult stageVisibilityAndCommit(std::uint64_t token) noexcept;
    OrdinaryEditResult reconcileVisibilityImpl() noexcept;
    bool captureMatches(const OcctObjectVisibilityState& expected) const noexcept;
    bool captureMatches(const OcctObjectNameState& expected) const noexcept;
    bool captureMatches(const OcctObjectTransformState& expected) const noexcept;
    bool savedCutSourceChangeMatches(const OrdinaryTransformChange& request,
        const OcctObjectTransformState& previous) const noexcept;
    bool savedProgramSourceChangeMatches(const OrdinaryTransformChange& request,
        const OcctObjectTransformState& previous) const noexcept;
    bool presentationMatches(const OrdinaryTransformLedger& ledger, bool committed) const noexcept;
    bool stageDependentSource(OrdinaryTransformLedger&, OrdinaryTransformRecord&,
        native_opening::CommandLease&) noexcept;
    void clearResolved() noexcept;

    Handle(OcctDocument) _document;
    OrdinaryEditPresentationHost& _host;
    OrdinaryEditCommandStamp _command;
    std::optional<PendingEdit> _pending;
    OrdinaryEditState _state = OrdinaryEditState::Idle;
    std::uint64_t _nextToken = 0;
    std::uint64_t _activeToken = 0;
    std::weak_ptr<const std::uint8_t> _leaseLifetime;
    bool _entering = false;
    bool _reconciling = false;
    bool _committed = false;
    bool _didPublish = false;
#ifdef DEBUG
    int _stageFailureIndex = -1;
    int _truthUnavailableCount = 0;
    std::shared_ptr<const retained_edge_treatment::Snapshot> _debugTreatmentFaultSnapshot;
    std::shared_ptr<debug::RetainedEdgeTreatmentStageFault> _debugTreatmentStageFault;
#endif
};

} // namespace core3d
#endif
