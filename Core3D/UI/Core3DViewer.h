#include "../OCCTKit/SavedCutSourceDetachedWork.hxx"
#include "../OCCTKit/SavedProgramSourceDetachedWork.hxx"
#include "../OCCTKit/ProfileDefinition.hxx"
#include "../OCCTKit/PlanarSweepDefinition.hxx"
#include "../OCCTKit/RectangularLoftDefinition.hxx"
//
//  Core3DViewer.h
//  Core3D
//
//  Created by Dmitriy Zadorozhnyy on 11.04.2024.
//

#ifndef Core3DViewer_H
#define Core3DViewer_H

#import <Foundation/Foundation.h>
#include "OcctViewer.h"
class Image_AlienPixMap;
#include "AIS_Manipulator.hxx"
#include <StdSelect_BRepOwner.hxx>

#import <Core3D/PrimitiveType.h>

#include "ObjectInteractor.hpp"
#include "ShapeInteractor.hpp"
#include "TransformInspectorMeasurementController.hpp"
#include "OrdinaryEditController.hpp"
#include <atomic>
#include <gp_Pnt2d.hxx>
#include <optional>
#include <array>
#if DEBUG
#include <map>
#include "../OCCTKit/ProfileSourceCorrespondence.hxx"
#endif
#include <variant>
#include "../OCCTKit/NativeMeshElementSelection.hpp"
#include "../OCCTKit/NativeOpeningContext.hxx"
#include "../OCCTKit/RetainedFaceSelector.hxx"
#include <unordered_map>
#include "../OCCTKit/RetainedEdgeTreatmentR2Build.hxx"
#include "RetainedBevelAdapter.hxx"

#include "OrthoProjectionType.h"
#include "../Scene/OcctSceneSnapshotBuilder.hpp"

namespace core3d {
    typedef unsigned char selection_t;

    class RawR2BevelPreviewAdapter;
    struct RawR2PreviewPresentation;

    enum class NativeHistoryDirection { Undo, Redo };
    enum class NativeHistoryOutcome {
        Unavailable, PreviewCancelled, PreviewCancellationFailed,
        NoHistory, HistoryChanged, HistoryFailed,
    };
    enum class NativeBooleanRetention {
        Retained, Unavailable, HostReconciliationRequired,
    };
    //! Native transition facts, followed by ordered host presentation effects.
    //! A changed document and a failed redraw remain distinguishable.
    struct NativeHistoryTransition {
        NativeHistoryOutcome outcome = NativeHistoryOutcome::Unavailable;
        bool documentRedrawn = false;
        bool refreshSelection = false;
        bool requestRender = false;
        bool primaryInteractionCancelled = false;
        bool reconcileBooleanTool = false;
    };

    enum class AssetImportResult {
        Success = 0,
        InvalidData,
        TemporaryFileFailure,
        Busy,
        UnsupportedVersion,
        InternalFailure,
    };

    struct ObjectFrameIdentity {
        std::string entityIdentifier;
        std::string publicationSourceIdentifier;
        std::uint64_t documentGeneration = 0;
        std::uint64_t modelRevision = 0;
    };

    //! Identity of a presentation-only Ready mirror framing request.
    //! Snapshot serials advance on capture; compare stable revision domains.
    struct MirrorPreviewFrameIdentity {
        std::string publicationSourceIdentifier;
        scene::RevisionVector revisions;
        std::uint64_t previewGeneration = 0;
    };

    struct NativePBRScalarWork;
    struct NativePBRColourWork;
    struct NativeColourSessionWork;
    //! Both immutable scenes come from one verified native authority capture.
    //! The ordinary source is retained only for exact semantic selection DTOs.
    struct NativeColourPresentation {
        scene::OcctSceneSnapshotBuilder::SnapshotPointer scene;
        scene::OcctSceneSnapshotBuilder::SnapshotPointer ordinary;
        scene::PresentationOverlaySnapshot overlay;
    };
    struct NativeSolidWork;
    class SavedCutSourceEditWork;
    class SavedCutSourceEditCancellation;
    class SavedProgramSourceEditWork;
    class SavedProgramSourceEditCancellation;
    class NativeModelingCommitPermit;
    struct ProfileSolidGeometry;
    struct EnclosureSolidGeometry;
    struct AssemblySolidGeometry;
    struct SweepSolidGeometry;
    struct LoftSolidGeometry;
    struct CutSolidGeometry;
    struct CutProgramGeometry;
#if DEBUG
    struct B2cProfileSourceCorrespondenceEvidence {
        complete_profile_source::ExtrusionExpectation expectation;
        complete_profile_source::BoundaryObservation observation;
        complete_profile_source::InspectionResult inspection;
        bool detachedCapture = false;
        bool observationSelfIdentical = false;
        std::size_t chargedVisits = 0;
        std::size_t chargedStages = 0;
    };
    //! Immutable facts from the exact raw-R2 source-local membership
    //! classifier. This carries no selected owner, shape, snapshot or target
    //! authority back to its caller.
    struct RawR2MembershipObservation {
        bool available = false;
        bool sourcePresentationBound = false;
        bool foreignPresentationBound = false;
        std::uint64_t documentGeneration = 0;
        std::uint64_t modelRevision = 0;
        std::uint64_t presentationRevision = 0;
        std::size_t sourceTopologyIndex = 0;
        std::size_t foreignSourceTopologyIndex = 0;
        int memberMapIndex = 0;
        bool memberExact = false;
        retained_edge_treatment::Refusal memberRefusal =
            retained_edge_treatment::Refusal::StaleSnapshot;
        int reversedMapIndex = 0;
        bool reversedExact = false;
        retained_edge_treatment::Refusal reversedRefusal =
            retained_edge_treatment::Refusal::StaleSnapshot;
        int foreignMapIndex = 0;
        bool foreignExact = false;
        retained_edge_treatment::Refusal foreignRefusal =
            retained_edge_treatment::Refusal::StaleSnapshot;
        std::size_t topologyVisits = 0;
        std::size_t buildStages = 0;
        std::size_t site27Visits = 0;
        std::size_t sourceEdgeCount = 0;
        std::size_t foreignEdgeCount = 0;
    };
#endif
    struct AssemblyPartDefinition {
        profile::Parameters parameters;
        TCollection_ExtendedString name;
        std::string identifier;
    };
    // Detached typed payload only; monostate is an invalid/unprepared request.
    using NativeSolidGeometryPayload = std::variant<std::monostate,
        std::shared_ptr<ProfileSolidGeometry>, std::shared_ptr<EnclosureSolidGeometry>,
        std::shared_ptr<AssemblySolidGeometry>,std::shared_ptr<SweepSolidGeometry>,std::shared_ptr<LoftSolidGeometry>,std::shared_ptr<CutSolidGeometry>,std::shared_ptr<CutProgramGeometry>>;
    struct CylindricalCutSnapshot {
        OcctCylindricalCutSource source;
        ObjectFrameIdentity identity;
        authority::Stamp authorityStamp;
        std::shared_ptr<const OcctSavedCutSceneState> guard;
    };
    //! Whole-program retained cut snapshot. The complete recipe, its exact
    //! persisted bytes and the immutable original base ride together; bore
    //! descriptors projected from it are values, never edit authority.
    struct CylindricalCutProgramSnapshot {
        OcctCylindricalCutProgramSource source;
        ObjectFrameIdentity identity;
        authority::Stamp authorityStamp;
        std::shared_ptr<const OcctSavedCutSceneState> guard;
    };
    struct StoredSweepSnapshot {
        planar_sweep::Definition definition;
        ObjectFrameIdentity identity;
        std::string definitionIdentifier,featureIdentifier;
        OcctObjectTransformState sourceState;
        authority::Stamp authorityStamp;
        std::shared_ptr<const SweepRebuildGuard> sourceGuard;
        double effectiveDimensionMetersPerUnit=0;
        bool current=false;
    };
    struct StoredRectangularLoftSnapshot {
        rectangular_loft::Definition definition;
        ObjectFrameIdentity identity;
        std::string definitionIdentifier,featureIdentifier;
        OcctObjectTransformState sourceState;
        authority::Stamp authorityStamp;
        std::shared_ptr<const SweepRebuildGuard> sourceGuard;
        double effectiveDimensionMetersPerUnit=0;
        bool current=false;
        std::shared_ptr<const retained_edge_treatment::Snapshot> edgeTreatment;
    };
    struct StoredProfileSnapshot {
        profile::Parameters parameters;
        ObjectFrameIdentity identity;
        std::string definitionIdentifier;
        std::string featureIdentifier;
        double dimensionMetersPerUnit = 0;
        bool current = false;
        std::shared_ptr<const retained_edge_treatment::Snapshot> edgeTreatment;
        std::shared_ptr<const profile_d4::CurrentCapture> d4Continuation;
    };
    struct StoredEnclosureSnapshot {
        enclosure::Parameters parameters;
        ObjectFrameIdentity identity;
        std::string definitionIdentifier;
        std::string featureIdentifier;
        bool current = false;
        // Physical metres per recipe length, including both signed uniform scales.
        double dimensionMetersPerUnit = 0;
        // Main-thread-only native opening authority, never a detached worker or
        // provider payload. Retains exact root/binding, identity and transform
        // through the existing shared native object-state validation contract.
        OcctObjectTransformState sourceState;
        std::shared_ptr<const retained_edge_treatment::Snapshot> edgeTreatment;
    };
    struct MeshVertexEditWork;
    struct MeshVertexEditSnapshot {
        std::string sessionIdentifier;
        std::string entityIdentifier;
        std::vector<std::array<double,3>> worldVertices;
        meshedit::ElementKind elementKind = meshedit::ElementKind::Vertex;
        std::vector<std::array<std::uint32_t,2>> edgeVertices;
        std::vector<std::array<std::uint32_t,3>> triangleVertices;
    };
    struct MeshRegionExtrudeWork;
    struct MeshRegionInsetWork;
    struct MeshRegionExtrudeSnapshot {
        std::string sessionIdentifier;
        std::string entityIdentifier;
        std::vector<std::uint32_t> triangleIndices;
        std::vector<std::array<double,3>> worldBoundary;
        std::array<double,3> worldUnitNormal={};
    };
    using MeshRegionInsetSnapshot = MeshRegionExtrudeSnapshot;
    struct DocumentReplacementWork;
    struct QueuedAssetLoadWork;
    struct ObjectAlignmentWork;
    struct ObjectAlignmentMeasurement;
    //! CTO 27 Nov 04:10 item (1): the parts of an import document read and (for STL/OBJ) made solid, off the
    //! main thread; published on the main thread by Core3DViewer::publishPreparedImport (Core3DViewer.mm).
    struct PreparedImportedDocument;
    enum class ObjectAlignmentAnchor { Minimum, Center, Maximum, Ground, EqualCenters, EqualGaps, CenterGround, GroupBaseOrigin };

    class Core3DViewer: public OcctViewer, private OrdinaryEditPresentationHost {
    public:
        static constexpr selection_t kSelectionTypeNone = 0;
        static constexpr selection_t kSelectionTypeManipulator = 1 << 0;
        static constexpr selection_t kSelectionTypeObject = 1 << 1;

        //! Release derived interactors before the base OCCT graphics handles.
        Standard_EXPORT void release() noexcept;

        Standard_EXPORT bool InitViewer (Core3DPlatformView* theWin);
        
        Standard_EXPORT NSString* addTestPrimitives();
        void addPrimitive(PrimitiveType primitiveType);
        void addPrimitivesFromJSON(NSString* json);
        //! Typed creation requires exact document units and no caller-supplied
        //! construction frame. Stored rebuild has separate frame authority.
        std::shared_ptr<NativePBRScalarWork> preparePBRScalar(const OcctPBRScalarPatch&,
            const ObjectFrameIdentity&,std::uint64_t presentation,std::uint32_t width,std::uint32_t height) noexcept;
        OrdinaryEditResult executePBRScalar(const std::shared_ptr<NativePBRScalarWork>&) noexcept;
        void cancelPBRScalar(const std::shared_ptr<NativePBRScalarWork>&) noexcept;
        std::shared_ptr<NativePBRColourWork> preparePBRColour(const std::array<double,3>& sRGB,
            const ObjectFrameIdentity&,std::uint64_t presentation,std::uint32_t width,std::uint32_t height) noexcept;
        OrdinaryEditResult executePBRColour(const std::shared_ptr<NativePBRColourWork>&) noexcept;
        void cancelPBRColour(const std::shared_ptr<NativePBRColourWork>&) noexcept;
        std::shared_ptr<NativeColourSessionWork> beginColourSession(const ObjectFrameIdentity&,
            std::uint64_t presentation,std::uint32_t width,std::uint32_t height,bool faceScope=false) noexcept;
        bool previewColourSession(const std::shared_ptr<NativeColourSessionWork>&,
            const std::array<double,3>& sRGB) noexcept;
        OrdinaryEditResult commitColourSession(const std::shared_ptr<NativeColourSessionWork>&) noexcept;
        void cancelColourSession(const std::shared_ptr<NativeColourSessionWork>&) noexcept;
#if DEBUG
        std::shared_ptr<OcctColourWriteProbe> debugArmColourWriteFault(
            const std::shared_ptr<NativeColourSessionWork>&,int site) noexcept;
#endif
        std::optional<NativeColourPresentation> captureColourPresentationForSession(
            const std::shared_ptr<NativeColourSessionWork>&,
            std::uint32_t width,std::uint32_t height) noexcept;
        scene::OcctSceneSnapshotBuilder::SnapshotPointer captureColourPresentation(
            std::uint32_t width,std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareProfileSolid(
            const profile::Parameters& parameters, const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        //! Polygon or exact circular-section construction: owned private worker geometry.
        std::shared_ptr<NativeSolidWork> prepareProfileSolid(
            const ProfileDefinition& definition, const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareProfileSolid(
            const std::vector<gp_Pnt2d>& points, int plane, double depth,
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height, bool revolve = false,
            const std::optional<ProfileCircularSection>& circle = std::nullopt,
            const std::vector<ProfileCircularHole>& holes = {}) noexcept;
        //! Rebuild the selected current saved profile, retaining its entity and placement.
        std::shared_ptr<NativeSolidWork> prepareStoredProfileRebuild(
            double parameter, const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::optional<StoredProfileSnapshot> storedProfileDefinition(
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
#if DEBUG
        //! B2 values-only expectation plus a detached observation of a real
        //! captured source. The result deliberately cannot contain a witness.
        std::optional<B2cProfileSourceCorrespondenceEvidence>
        debugB2cProfileSourceCorrespondenceEvidence(
            const profile::Parameters& independentlyAuthoredExpectation,
            const TopoDS_Shape& capturedSource,
            retained_edge_treatment::ReplayBudget& sharedBudget,
            const std::atomic_bool& stop) const noexcept;
#endif
        std::shared_ptr<NativeSolidWork> prepareStoredProfileRebuild(
            const profile::Parameters& parameters, const StoredProfileSnapshot& original,
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        //! Separate native complete-value capability. The legacy overload above
        //! retains its dimension-only frame/shell/unit fences unchanged.
        std::shared_ptr<NativeSolidWork> prepareCompleteProfileRebuild(
            const profile::Parameters& parameters, const StoredProfileSnapshot& original,
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareNativeSolidWork(
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareEnclosureSolid(
            const enclosure::Parameters& parameters, const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        std::optional<StoredEnclosureSnapshot> storedEnclosureDefinition(
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareStoredEnclosureRebuild(
            const enclosure::Parameters& parameters, const StoredEnclosureSnapshot& original,
            const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareAssemblySolid(
            const std::vector<AssemblyPartDefinition>& parts, const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareLoftSolid(
            const rectangular_loft::Definition& definition,const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision,std::uint32_t width,std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareSweepSolid(
            const planar_sweep::Definition& definition,const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision,std::uint32_t width,std::uint32_t height) noexcept;
        std::optional<StoredSweepSnapshot> storedSweepDefinition(
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareStoredSweepRebuild(
            const planar_sweep::Definition& definition,const StoredSweepSnapshot& original,
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height) noexcept;
        std::optional<CylindricalCutSnapshot> cylindricalCutSource(const ObjectFrameIdentity&,
        std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
#if DEBUG
        //! Detached DEBUG probe over the real B8 producer fixed-point helper.
        //! Scenarios: distinctDefinition, cancelled, stickyBudget, positive.
        static NSDictionary<NSString *, id> *debugB2cPrivateProfileFixedPointProbe(
            double metersPerLocalUnit, NSString *scenario);
        std::map<std::string,bool> debugSavedCutSourceViewerQualification(const CylindricalCutSnapshot&,
            const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t);
    bool debugSetCutDisplayCoefficient(double coefficient,bool pending) noexcept;
#endif
    std::shared_ptr<NativeSolidWork> prepareCylindricalCut(const CylindricalCutSnapshot&,
        const std::optional<cylindrical_cut::CreateEdit>&,const std::optional<cylindrical_cut::RadiusEdit>&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    std::shared_ptr<retained_edge_treatment::Work> prepareEdgeTreatment(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&,
        const retained_edge_treatment::Edit&,const ObjectFrameIdentity&,
        std::uint64_t,std::uint32_t,std::uint32_t,
        retained_edge_treatment::Refusal&,
        const retained_edge_treatment::ReplayBudget* continuation=nullptr) noexcept;
    Standard_Boolean captureRetainedBevelSelection(
        const TDF_Label&, const TopoDS_Shape&,
        const std::vector<TopoDS_Edge>&,
        RetainedBevelAdapter::Capture&,
        retained_edge_treatment::Refusal&) noexcept;
    Standard_Boolean prepareRetainedBevelPreview(
        const RetainedBevelAdapter::Capture&,
        const retained_edge_treatment::Edit&,
        RetainedBevelAdapter::PreparedPreview&,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::SelectorTargetCapture>
    captureEdgeTreatmentSelectorTargets(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>& original,
        const retained_face_selector::SelectorIntent& intent,
        const ObjectFrameIdentity& identity,
        std::uint64_t presentationRevision,
        std::uint32_t width, std::uint32_t height,
        retained_face_selector::Refusal& refusal) noexcept;
    std::shared_ptr<const retained_edge_treatment::SelectorTargetCapture>
    projectEdgeTreatmentSelectorTargets(
        const std::shared_ptr<const retained_edge_treatment::SelectorTargetCapture>&,
        std::vector<retained_edge_treatment::CurveKind>&,
        retained_face_selector::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::Work> prepareEdgeTreatmentSelectorAppend(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>& original,
        const std::shared_ptr<const retained_edge_treatment::SelectorTargetCapture>& targets,
        retained_edge_treatment::Kind kind, double amountMM, const ObjectFrameIdentity& identity,
        std::uint64_t presentationRevision,
        std::uint32_t width, std::uint32_t height,
        retained_edge_treatment::Refusal& refusal) noexcept;
    // The internal native refusal output carries the real geometry-stage
    // cause (thread/work/state or the D253 detachment refusal) so a null
    // detached input never loses it. No public Swift DTO/enum change.
    std::shared_ptr<const retained_edge_treatment::DetachedInput> edgeTreatmentGeometry(
        const std::shared_ptr<retained_edge_treatment::Work>&,
        retained_edge_treatment::Refusal&) noexcept;
    static std::shared_ptr<const retained_edge_treatment::DetachedResult> buildEdgeTreatment(
        const std::shared_ptr<const retained_edge_treatment::DetachedInput>&,
        retained_edge_treatment::Refusal&) noexcept;
    static bool cancelEdgeTreatment(const std::shared_ptr<retained_edge_treatment::Work>&) noexcept;
    std::vector<retained_edge_treatment::Anchor> captureEdgeTreatmentTargets(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&,
        retained_edge_treatment::ReplayBudget&,
        retained_edge_treatment::Refusal&) noexcept;
    // B1a owner-bound Edge-mode binding for the raw-target capture. Admits
    // only when the scene selection mode is Edge, the expected publication
    // source and document/model/presentation revisions match exactly, and the
    // selection is nothing but EDGE owners of one and the same AIS_Shape
    // whose document label resolves to identity.entityIdentifier as BRep;
    // the snapshot construction it returns and the anchor leg that consumes
    // it are byte-identical to the Object-mode path.
    std::shared_ptr<const retained_edge_treatment::Snapshot>
    storedEdgeTreatmentTargetSnapshot(
        const ObjectFrameIdentity& identity, std::uint64_t presentationRevision,
        std::uint32_t width, std::uint32_t height) noexcept;
    Standard_Boolean returnEdgeTreatmentTargetsToObjectMode(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&)
        noexcept;
    retained_face_selector::Resolution resolveFaceSelector(
        const std::shared_ptr<const retained_edge_treatment::Snapshot>&,
        const retained_face_selector::SelectorIntent&) noexcept;
    retained_edge_treatment::CommitResult commitEdgeTreatment(
        const std::shared_ptr<retained_edge_treatment::Work>&,
        const std::shared_ptr<const retained_edge_treatment::DetachedResult>&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::MigrationReview>
    reviewRetainedBooleanMigrationR2(
        const std::shared_ptr<const retained_edge_treatment::r2::MigrationCapture>&,
        const retained_edge_treatment::r2::MigrationM3&, const ObjectFrameIdentity&,
        std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::Snapshot> captureEdgeTreatmentR2(
        const ObjectFrameIdentity&, std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    // Native-private raw R2 lane. Capture owns the actual Edge-mode topology,
    // exact R2 stage/fence and accumulated operation budget; preparation is
    // available only after the same owner is rebound in exact Object mode.
    std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>
    captureEdgeTreatmentRawTargetsR2(const ObjectFrameIdentity&, std::uint64_t,
        std::uint32_t, std::uint32_t, retained_edge_treatment::Refusal&) noexcept;
#if DEBUG
    RawR2MembershipObservation DebugObserveRawR2Membership(
        const ObjectFrameIdentity&, const std::string& foreignEntityIdentifier,
        Standard_Size edgeTopologyIndex, std::uint64_t presentationRevision,
        std::uint32_t width, std::uint32_t height) noexcept;
#endif
    Standard_Boolean returnEdgeTreatmentRawTargetsToObjectModeR2(
        const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&)
        noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::MigrationCapture>
    captureRetainedBooleanMigrationR2(const ObjectFrameIdentity&, std::uint64_t,
        std::uint32_t, std::uint32_t, retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::EnrollmentCapture>
    captureRetainedBooleanEnrollmentR2(const ObjectFrameIdentity&, std::uint64_t,
        std::uint32_t, std::uint32_t, retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::EnrollmentReview>
    reviewRetainedBooleanEnrollmentR2(
        const std::shared_ptr<const retained_edge_treatment::r2::EnrollmentCapture>&,
        const retained_edge_treatment::r2::SelectorAppendIntent&, const ObjectFrameIdentity&,
        std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::Work> prepareRetainedBooleanEnrollmentR2(
        const std::shared_ptr<const retained_edge_treatment::r2::EnrollmentCapture>&,
        const std::shared_ptr<const retained_edge_treatment::r2::EnrollmentReview>&,
        const ObjectFrameIdentity&, std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::Work> prepareRetainedBooleanMigrationR2(
        const std::shared_ptr<const retained_edge_treatment::r2::MigrationCapture>&,
        const retained_edge_treatment::r2::MigrationM3&,
        const std::shared_ptr<const retained_edge_treatment::r2::MigrationReview>&,
        const ObjectFrameIdentity&, std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::SelectorTargetCapture>
    captureEdgeTreatmentSelectorTargetsR2(
        const std::shared_ptr<const retained_edge_treatment::r2::Snapshot>&,
        const retained_face_selector::SelectorIntent&, const ObjectFrameIdentity&,
        std::uint64_t, std::uint32_t, std::uint32_t,
        retained_face_selector::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::Work> prepareEdgeTreatmentSelectorAppendR2(
        const std::shared_ptr<const retained_edge_treatment::r2::Snapshot>&,
        const std::shared_ptr<const retained_edge_treatment::r2::SelectorTargetCapture>&,
        retained_edge_treatment::Kind, double, const ObjectFrameIdentity&, std::uint64_t,
        std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::Work> prepareEdgeTreatmentRawAppendR2(
        const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&,
        retained_edge_treatment::Kind, double, const ObjectFrameIdentity&, std::uint64_t,
        std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    // Headless raw-R2 preview command. Opening consumes the capture exactly
    // once; prepare/build remain detached and cannot start presentation or an
    // OCAF transaction. P2 owns publication and commit wiring.
    std::shared_ptr<retained_edge_treatment::r2::RawPreviewSession>
    openRawR2BevelPreview(
        const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&,
        const ObjectFrameIdentity&, std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>
    prepareRawR2BevelPreview(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewSession>&,
        retained_edge_treatment::Kind, double,
        retained_edge_treatment::Refusal&) noexcept;
    std::shared_ptr<const retained_edge_treatment::r2::DetachedInput>
    rawR2BevelPreviewGeometry(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&,
        retained_edge_treatment::Refusal&) noexcept;
    static std::shared_ptr<const retained_edge_treatment::r2::DetachedResult>
    buildRawR2BevelPreview(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&,
        retained_edge_treatment::Refusal&) noexcept;
    bool cancelRawR2BevelPreview(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&)
        noexcept;
    bool publishRawR2BevelPreview(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&,
        retained_edge_treatment::Refusal&) noexcept;
    bool acknowledgeRawR2BevelPreviewRevision(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewSession>&,
        std::uint64_t) noexcept;
    retained_edge_treatment::CommitResult commitRawR2BevelPreview(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewSession>&,
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&)
        noexcept;
    bool cancelRawR2BevelPreviewSession(
        const std::shared_ptr<retained_edge_treatment::r2::RawPreviewSession>&)
        noexcept;
    bool cancelActiveRawR2BevelPreview() noexcept;
    bool hasActiveRawR2BevelPreview() const noexcept;
    //! Join / Cut / Overlap on the model: show a prepared pair result in place
    //! of its two parts (operation: 0 union, 1 subtract, 2 intersect). Nothing
    //! in the document changes; clear puts both parts back.
    bool showBooleanPairPreview(const std::string& targetEntity,
        const std::string& toolEntity, const TopoDS_Shape& result,
        int operation) noexcept;
    //! The plain (baked) Join / Cut / Overlap shown the same way, for parts the
    //! editable Boolean cannot open (a part with a saved Hole).
    bool showBakedBooleanPreview(const std::string& targetEntity,
        const std::string& toolEntity, int operation, std::string& refusal) noexcept;
    //! True when a Cut of the target by the tool would take nothing away (the parts only
    //! touch or miss; design system rule 11). False when it cannot be told.
    bool cutRemovesNothing(const std::string& targetEntity, const std::string& toolEntity) noexcept;
    //! Preview of applyBakedBooleanBatch: each kept part shows its result, every
    //! cutter or joined part is hidden. Nothing in the document changes.
    bool showBakedBooleanBatchPreview(const std::vector<std::string>& targetEntities,
        const std::vector<std::string>& toolEntities, int operation, std::string& refusal) noexcept;
    //! While a Join/Cut preview shows: the kept part whose previewed result is under the
    //! view pixel (x, y), nearest first; when Cut removed that surface, the kept part whose
    //! original solid is there. "" when neither is hit (the App Store Subtract un-pick tap).
    std::string booleanPreviewTargetAt(double x, double y) noexcept;
    //! Puts every part back; the part that stays is selected again unless
    //! `reselectTarget` is false (the App Store Subtract un-pick of the last object).
    //! Colours a Join preview face by face when the parts look different.
    void colourJoinPreview(const TDF_Label& targetLabel, const Handle(AIS_Shape)& target,
        const std::vector<std::pair<TDF_Label,Handle(AIS_Shape)>>& tools) noexcept;
    bool clearBooleanPairPreview(bool reselectTarget = true) noexcept;
    bool hasBooleanPairPreview() const noexcept;
    //! Hole through any solid part, in world coordinates and document units:
    //! a cylinder of `radius` from `worldPoint` along `worldDirection`, through
    //! the part (depth <= 0) or `depth` deep. One Undo step; redraws on success.
    //! Where a hole on face `faceIndex` (scene topology index) starts: where the
    //! last tap landed on that face (the face centre when the tap was close to it
    //! or not on the face) and the direction into the part, in world coordinates.
    bool holeAnchor(const std::string& entity, std::uint32_t faceIndex,
        gp_Pnt& worldPoint, gp_Dir& worldDirection) noexcept;
    //! Hole place (CTO 15 Dec 15:12): where a hole tapped at `worldTapped` on face `faceIndex` of the part goes. Along each of
    //! the face's two side directions the centre snaps to the middle of the face's OUTER outline when it is within `reach`
    //! (world units; never more than a fifth of the outline's width on that axis) and the snapped point is on material.
    //! kind: 0 no snap, 1 onto one middle line, 2 onto the middle of the face. Reads only; changes nothing.
    bool holeSnap(const std::string& entity, std::uint32_t faceIndex, const gp_Pnt& worldTapped, double reach,
        gp_Pnt& worldPoint, int& kind) noexcept;
    //! Hole place step 2: the flat face's frame in world space (origin on its plane, X along its longest straight outer
    //! side, Z its normal) and the outer outline's limits along X and Y in world units. False for a face that is not flat.
    bool holePlaceFrame(const std::string& entity, std::uint32_t faceIndex, gp_Ax3& worldFrame,
        double& x0, double& x1, double& y0, double& y1) noexcept;
    //! Hole place point 5: true when a hole of `radius` (world units) centred at `worldCentre` lies wholly on the face's
    //! material; else refusal "past-edge" (off the face or over its outer edge) or "hits-hole" (into a hole of the face).
    bool holeFits(const std::string& entity, std::uint32_t faceIndex, const gp_Pnt& worldCentre, double radius,
        std::string& refusal) noexcept;
    //! The same for a saved hole being moved (point 7): the hole at ignoredCentre with ignoredRadius (world) is
    //! treated as not there.
    bool holeFits(const std::string& entity, std::uint32_t faceIndex, const gp_Pnt& worldCentre, double radius,
        const gp_Pnt& ignoredCentre, double ignoredRadius, std::string& refusal) noexcept;
    //! Seat (release 3): turn and move `entity` so its flat face `faceIndex` lies against the flat
    //! face `targetFaceIndex` of `targetEntity`, normals opposed, the face's centre on `worldPoint`
    //! (world, document units) lifted `gap` off the target face. Turns only as far as needed.
    //! apply=false shows it without changing the document; apply=true is one Undo step.
    //! Slice 2 (in progress): when both faces are round (cylinders) the axes are lined up instead, the part slides along
    //! the target's axis to the first touch and `gap` backs it off along the axis; `worldPoint` is not used then.
    //! `refusal`: not-selected (it must be the one selected part), not-flat (also: only one of the two faces is round),
    //! target-not-flat, target-not-round (a round face aimed at a face that is not round), same-part, point-off-face,
    //! does-not-fit (a round peg wider than the bore it goes into), busy or
    //! invalid.
    bool seatPart(const std::string& entity, std::uint32_t faceIndex, const std::string& targetEntity,
        std::uint32_t targetFaceIndex, const gp_Pnt& worldPoint, double gap, bool apply,
        std::string& refusal) noexcept;
    //! Puts a Seat preview's part back where it was. True when nothing is shown any more.
    bool clearSeatPreview() noexcept;
    void forgetSeatSlide() noexcept;
    //! Seat's first pick, before the second tap: is face `faceIndex` of `entity` flat, by the same test seatPart
    //! uses ("not-flat")? Reads only. False when the part or face is not found, off the main thread (flat false then),
    //! or the face is flat but has no area (flat true then; callers treat any false as "cannot tell").
    bool seatFaceIsFlat(const std::string& entity, std::uint32_t faceIndex, bool& flat) noexcept;
    //! Slice 2: is face `faceIndex` of `entity` round (a cylinder, by the same test seatPart uses)? Reads only. False
    //! when the part or face is not found or cannot be read.
    bool seatFaceIsRound(const std::string& entity, std::uint32_t faceIndex, bool& round) noexcept;
    //! Where a part's drawing is placed now (its presentation's location; a preview moves only this).
    bool drawnPlace(const std::string& entity, gp_XYZ& place) noexcept;
    //! True when the part is a Join, Cut or Overlap result keeping its originals.
    bool isBooleanResult(const std::string& entity) noexcept;
    //! Fix list A4: the part keeps the saved hole Hole size resizes, of the kind a Ramp makes fixed.
    bool hasResizableSavedHole(const std::string& entity) noexcept;
    //! The same point and direction in the part's own coordinates (document
    //! units, before its placement), for the saved-hole command.
    bool partLocalAnchor(const std::string& entity, const gp_Pnt& worldPoint,
        const gp_Dir& worldDirection, gp_Pnt& localPoint, gp_Dir& localDirection) noexcept;
    //! The inverse: a point and direction in the part's own coordinates placed in the scene.
    bool partWorldAnchor(const std::string& entity, const gp_Pnt& localPoint,
        const gp_Dir& localDirection, gp_Pnt& worldPoint, gp_Dir& worldDirection) noexcept;
    //! Show the drilled part in place of the part; clearBooleanPairPreview()
    //! puts it back. Nothing in the document changes.
    bool showHolePreview(const std::string& entity, const gp_Pnt& worldPoint,
        const gp_Dir& worldDirection, double radius, double depth,
        std::string& refusal) noexcept;
    //! Ramp strip: show a shape (in the part's own coordinates) over the part while the part itself is
    //! drawn fully see-through; the part stays displayed and its picked edge stays selected, so the
    //! open Ramp is not disturbed. clearRampPreview() puts the part's look back.
    bool showRampPreview(const std::string& entity, const TopoDS_Shape& localShape) noexcept;
    bool clearRampPreview() noexcept;
    bool hasRampPreview() const noexcept { return !_rampPreview.IsNull(); }
    //! Baked Join / Cut / Overlap (0 union, 1 subtract, 2 intersect) of two
    //! parts: one Undo step, no originals kept. Redraws on success.
    bool applyBakedBoolean(const std::string& targetEntity, const std::string& toolEntity,
        int operation, std::string& refusal) noexcept;
    //! The same for several parts in ONE Undo step: Cut (1) takes every tool out of
    //! every target; Join (0) fuses every tool into the one target. Tools are used up.
    bool applyBakedBooleanBatch(const std::vector<std::string>& targetEntities,
        const std::vector<std::string>& toolEntities, int operation,
        std::string& refusal) noexcept;
    bool applyThroughHole(const std::string& entity, const gp_Pnt& worldPoint,
        const gp_Dir& worldDirection, double radius, double depth,
        std::string& refusal) noexcept;
    //! True when a "Through" hole there would stop at its first way out with more of the
    //! part straight behind it (a hollow). World coordinates; read-only.
    bool throughHoleStopsShort(const std::string& entity, const gp_Pnt& worldPoint,
        const gp_Dir& worldDirection) noexcept;
    //! True when two of the faces picked in Face mode (all on one part) share an edge:
    //! the reason Shell is not offered for them. Read-only.
    bool selectedFacesShareEdge() noexcept;
    //! Round holes of a part read from its solid, world coordinates and document units:
    //! [px, py, pz, dx, dy, dz, radius, depth] each (depth 0: through).
    std::vector<std::vector<double>> roundHoles(const std::string& entity) noexcept;
    //! Holes: one round hole of the part repeated in a row, ONE Undo step. `worldNear`
    //! picks the hole (null: the first); spacing in document units as seen.
    bool applyHoleRow(const std::string& entity, int count, double spacing,
        const gp_Pnt* worldNear, std::string& refusal) noexcept;
    //! Hole size for a hole with no saved-cut record, ONE Undo step.
    bool applyHoleResize(const std::string& entity, double radius,
        const gp_Pnt* worldNear, std::string& refusal) noexcept;
    std::shared_ptr<retained_edge_treatment::r2::Work> prepareEdgeTreatmentEditR2(
        const std::shared_ptr<const retained_edge_treatment::r2::Snapshot>&,
        const retained_edge_treatment::r2::Edit&, const ObjectFrameIdentity&,
        std::uint64_t, std::uint32_t, std::uint32_t,
        retained_edge_treatment::Refusal&) noexcept;
    static std::shared_ptr<const retained_edge_treatment::r2::DetachedInput> edgeTreatmentGeometryR2(
        const std::shared_ptr<retained_edge_treatment::r2::Work>&) noexcept;
    static std::shared_ptr<const retained_edge_treatment::r2::DetachedResult> buildEdgeTreatmentR2(
        const std::shared_ptr<const retained_edge_treatment::r2::DetachedInput>&,
        retained_edge_treatment::Refusal&) noexcept;
    static bool cancelEdgeTreatmentR2(
        const std::shared_ptr<retained_edge_treatment::r2::Work>&) noexcept;
    retained_edge_treatment::CommitResult commitEdgeTreatmentR2(
        const std::shared_ptr<retained_edge_treatment::r2::Work>&,
        const std::shared_ptr<const retained_edge_treatment::r2::DetachedResult>&) noexcept;
    // Public whole-program packet: append one separated same-axis bore or change
    // one identified operand's radius. Same ordinary worker/ownership slot.
    std::optional<CylindricalCutProgramSnapshot> cylindricalCutProgramSource(const ObjectFrameIdentity&,
        std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    std::shared_ptr<NativeSolidWork> prepareCylindricalCutProgramEdit(const CylindricalCutProgramSnapshot&,
        const retained_boolean::ProgramEdit&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    std::shared_ptr<NativeSolidWork> prepareCylindricalCutRingEdit(const CylindricalCutProgramSnapshot&,
        const retained_boolean::ProgramEdit&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    std::shared_ptr<NativeSolidWork> prepareWedgeCutProgramEdit(const CylindricalCutProgramSnapshot&,
        const retained_boolean::ProgramEdit&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    retained_fillet::Candidates retainedFilletCandidates(const CylindricalCutProgramSnapshot&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    retained_fillet::Outcome lastRetainedFilletAdmissionOutcome=retained_fillet::Outcome::Generic;
    // The last plain-bore append refused because a saved list of holes only takes holes along
    // the source's own direction: that object-local axis (0..2), -2 when along no axis, -1 otherwise.
    int lastProgramBoreNonparallelAxis=-1;
    // With it: true when the refusing step is a hole saved earlier, not the hole being added.
    bool lastProgramBoreNonparallelEarlierStep=false;
    std::shared_ptr<NativeSolidWork> prepareRetainedFilletEdit(const CylindricalCutProgramSnapshot&,
        const retained_boolean::ProgramEdit&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    // Separate native-only source-edit lease. Main-thread authority never goes
    // to the geometry worker; no Objective-C or provider route is activated.
    static std::shared_ptr<SavedCutSourceEditWork> makeSavedCutSourceEditWork() noexcept;
    bool prepareSavedCutSourceEdit(const std::shared_ptr<SavedCutSourceEditWork>&,
        const CylindricalCutSnapshot&,const saved_cut_source_edit::Patch&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    static std::shared_ptr<SavedCutSourceDetachedWork> savedCutSourceEditGeometry(
        const std::shared_ptr<SavedCutSourceEditWork>&) noexcept;
    // Obtain before synchronous prepare. Only this token may cross threads.
    static std::shared_ptr<SavedCutSourceEditCancellation> savedCutSourceEditCancellation(
        const std::shared_ptr<SavedCutSourceEditWork>&) noexcept;
    // Thread-safe signal: token owns no document, AIS or main lease handles.
    static bool cancelSavedCutSourceEdit(const std::shared_ptr<SavedCutSourceEditCancellation>&) noexcept;
    bool discardSavedCutSourceEdit(const std::shared_ptr<SavedCutSourceEditWork>&) noexcept;
    OrdinaryEditResult commitSavedCutSourceEdit(const std::shared_ptr<SavedCutSourceEditWork>&,
        const std::shared_ptr<const SavedCutSourceDetachedResult>&) noexcept;
    // Detached-only source rebuild. Lifecycle owns work before synchronous prep.
    static std::shared_ptr<SavedCutSourceDetachedWork> makeSavedCutSourceDetachedWork() noexcept;
    bool prepareSavedCutSourceDetached(const std::shared_ptr<SavedCutSourceDetachedWork>&,
        const CylindricalCutSnapshot&,const saved_cut_source_edit::Patch&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    static std::shared_ptr<const SavedCutSourceDetachedResult> buildSavedCutSourceDetached(
        const std::shared_ptr<SavedCutSourceDetachedWork>&) noexcept;
    static void cancelSavedCutSourceDetached(const std::shared_ptr<SavedCutSourceDetachedWork>&) noexcept;
    // Whole-program source-edit lease family: an additive program-specific
    // path sharing the same helpers and one-lease slot discipline. It never
    // widens the legacy one-bore capture or command authority above. The public
    // native wrapper exposes it; touch and AI catalog routes remain separate.
    static std::shared_ptr<SavedProgramSourceEditWork> makeSavedProgramSourceEditWork() noexcept;
    bool prepareSavedProgramSourceEdit(const std::shared_ptr<SavedProgramSourceEditWork>&,
        const CylindricalCutProgramSnapshot&,const saved_cut_source_edit::Patch&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    static std::shared_ptr<SavedProgramSourceDetachedWork> savedProgramSourceEditGeometry(
        const std::shared_ptr<SavedProgramSourceEditWork>&) noexcept;
    // Obtain before synchronous prepare. Only this token may cross threads.
    static std::shared_ptr<SavedProgramSourceEditCancellation> savedProgramSourceEditCancellation(
        const std::shared_ptr<SavedProgramSourceEditWork>&) noexcept;
    // Thread-safe signal: token owns no document, AIS or main lease handles.
    static bool cancelSavedProgramSourceEdit(const std::shared_ptr<SavedProgramSourceEditCancellation>&) noexcept;
    bool discardSavedProgramSourceEdit(const std::shared_ptr<SavedProgramSourceEditWork>&) noexcept;
    OrdinaryEditResult commitSavedProgramSourceEdit(const std::shared_ptr<SavedProgramSourceEditWork>&,
        const std::shared_ptr<const SavedProgramSourceDetachedResult>&) noexcept;
    // Detached-only whole-program source rebuild. Lifecycle owns work first.
    static std::shared_ptr<SavedProgramSourceDetachedWork> makeSavedProgramSourceDetachedWork() noexcept;
    bool prepareSavedProgramSourceDetached(const std::shared_ptr<SavedProgramSourceDetachedWork>&,
        const CylindricalCutProgramSnapshot&,const saved_cut_source_edit::Patch&,
        const ObjectFrameIdentity&,std::uint64_t,std::uint32_t,std::uint32_t) noexcept;
    static std::shared_ptr<const SavedProgramSourceDetachedResult> buildSavedProgramSourceDetached(
        const std::shared_ptr<SavedProgramSourceDetachedWork>&,
        retained_fillet::Outcome* filletOutcome=nullptr) noexcept;
    static void cancelSavedProgramSourceDetached(const std::shared_ptr<SavedProgramSourceDetachedWork>&) noexcept;
    std::optional<StoredRectangularLoftSnapshot> storedRectangularLoftDefinition(
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height) noexcept;
        std::shared_ptr<NativeSolidWork> prepareStoredLoftStationRebuild(
            const rectangular_loft::StationDimensionEdit& edit,const StoredRectangularLoftSnapshot& original,
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height) noexcept;
        static NativeSolidGeometryPayload nativeSolidGeometry(const std::shared_ptr<NativeSolidWork>& work) noexcept;
        static bool buildNativeSolidGeometry(const NativeSolidGeometryPayload& payload,
            retained_fillet::Outcome* filletOutcome=nullptr) noexcept;
        static std::shared_ptr<ProfileSolidGeometry> profileSolidGeometry(
            const std::shared_ptr<NativeSolidWork>& work) noexcept;
        static bool buildProfileSolidGeometry(const std::shared_ptr<ProfileSolidGeometry>& geometry) noexcept;
        static void cancelNativeSolid(const std::shared_ptr<NativeSolidWork>& work) noexcept;
        static bool attachModelingRebuildPermit(const std::shared_ptr<NativeSolidWork>& work,
            std::shared_ptr<NativeModelingCommitPermit> permit) noexcept;
        static bool attachModelingCreationPermit(const std::shared_ptr<NativeSolidWork>& work,
            std::shared_ptr<NativeModelingCommitPermit> permit) noexcept;
        OrdinaryEditResult commitNativeSolid(const std::shared_ptr<NativeSolidWork>& work) noexcept;
        // True for a Case (enclosure) source edit that replays a kept edge treatment.
        static bool isCaseEditWithKeptEdgeTreatment(const std::shared_ptr<NativeSolidWork>& work) noexcept;
        
        void showGrid(bool show);
        
        void redraw();
        
        /***
         Interactions
         */
        struct MeasurePick {
            Handle(StdSelect_BRepOwner) owner;
            TopoDS_Shape worldEdge;
            gp_Pnt pickedPoint;
            double pixelTolerance = 0;
            // The snap radius in model units, fixed with the camera of the tap: zooming in
            // afterwards must not undo a snap the user already saw.
            double snapRadius = 0;
        };
        std::vector<MeasurePick> measurePicksForCurrentSelection() noexcept;
        // A part that is still an imported mesh is one face of triangles with no edges, so a Measure
        // tap in edge mode selects nothing on it; such a tap takes the corner of the triangle it lands
        // on that is nearest the tap (world space). At most two; a tap on a taken corner gives it back.
        struct MeasureMeshPick {
            Handle(AIS_InteractiveObject) presentation;
            gp_Pnt node;
        };
        std::vector<MeasureMeshPick> measureMeshPicks() noexcept;
        void clearMeasureMeshPicks() noexcept { _measureMeshPicks.clear(); }
        void Select(int theX, int theY);
        //! The same tap, resolved behind the selected part's move arrows: the
        //! nearest part under the point that is not the arrows and not already
        //! selected. For a tap that began on an arrow while a tool waits for a
        //! tapped part; call it only after the arrows' own gesture has ended.
        void SelectBehindMoveHandles(int theX, int theY);
        void StartRotation(int theX, int theY);
        void Rotation(int theX, int theY);
        void FinishInteraction(int theX, int theY);
        void CancelInteraction(int theX, int theY);
        //! R14F-5: as CancelInteraction, but a held Move/Scale drag that has moved is kept
        //! (ObjectInteractor::settleHeldDrag). true when it was resolved as a lift.
        bool SettleInteraction(int theX, int theY);

        const bool hitTest(const int x, const int y) const;

        void deselectAll();
		const int selectedCount() const;

        std::shared_ptr<ObjectInteractor> getObjectInteractor();
        std::shared_ptr<ShapeInteractor> getShapeInteractor();
        Handle(OcctDocument) getDocument();
        std::shared_ptr<native_opening::Context> captureNativeOpeningContext(
            std::uint32_t viewportWidth, std::uint32_t viewportHeight,
            const std::vector<std::string>& sourceReceipts = {}) noexcept;
        //! True only while no typed operation, including the retained Boolean
        //! editor, owns a command, preview, or exactly-once recovery ledger and
        //! the OCAF document is writable.
        bool canBeginCommittedEdit() const noexcept;
        //! canBeginCommittedEdit() with exactly one tolerated blocker: the
        //! given opening's own native opening context, which must be this
        //! viewer's active opening context for this same document with no
        //! active or recovery marker set. A null, foreign, settled or inactive
        //! context refuses, as does every other existing blocker.
        bool canBeginCommittedEditHolding(
            const std::shared_ptr<native_opening::Context>& openingContext) const noexcept;
        bool captureShellOpenings(const std::string& entityIdentifier,
            const std::vector<ShellOpeningSelector>& selectors,
            FaceOperationSourceProof& proof) const noexcept;
        bool beginCapturedShell(const FaceOperationSourceProof& proof) noexcept;
        //! Conservative semantic transition fence, including failed/no-op
        //! selection and tool attempts. Camera-only publication does not call it.
        void observeNativePlanningInteraction(bool historyPublication = false) noexcept;
        //! Duplicate presentation repair is intentionally exposed separately:
        //! committed snapshots and project serialization must fail closed while
        //! its result ledger remains the sole recovery authority.
        bool hasUnresolvedDuplicate() const noexcept;
        bool hasUnresolvedOrdinaryEdit() const noexcept;
        bool hasUnresolvedEdit() const noexcept;
        //! Main-thread, preview-aware history shared by native platform hosts.
        //! Host order: Boolean tool reconciliation, selection, render, then
        //! primary-interaction cancellation notification when requested.
        NativeHistoryTransition performHistory(NativeHistoryDirection direction,
            const std::function<bool()>& stillCurrent = {});
        bool retireBooleanAction(BooleanAction action);
        NativeBooleanRetention restoreBooleanAction(BooleanAction action);
        OrdinaryEditLease beginOrdinaryTransform(const std::vector<OrdinaryTransformChange>& changes,
                                                 OrdinaryEditResult* failure = nullptr) noexcept;
        OrdinaryEditResult reconcileOrdinaryEdit() noexcept;
        //! Main-thread capture/commit; measurement accesses only private copies.
        std::shared_ptr<ObjectAlignmentWork> prepareObjectAlignment(
            int axis, ObjectAlignmentAnchor anchor, const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        static std::shared_ptr<ObjectAlignmentMeasurement> objectAlignmentMeasurement(
            const std::shared_ptr<ObjectAlignmentWork>& work) noexcept;
        static bool measureObjectAlignment(const std::shared_ptr<ObjectAlignmentMeasurement>& measurement) noexcept;
        static void cancelObjectAlignment(const std::shared_ptr<ObjectAlignmentWork>& work) noexcept;
        OrdinaryEditResult commitObjectAlignment(const std::shared_ptr<ObjectAlignmentWork>& work) noexcept;
        OrdinaryEditResult setObjectVisibilityFromBrowser(const ObjectFrameIdentity& identity,
            bool visible, std::uint64_t presentationRevision, std::uint32_t viewportWidth,
            std::uint32_t viewportHeight, bool* blockedByLayer = nullptr) noexcept;
#ifdef DEBUG
        void debugSetOrdinaryCreationAfterRepairFailures(int count) noexcept {
            _debugOrdinaryCreationAfterRepairFailures = count > 0 ? count : 0;
        }
        void debugSetOrdinaryVisibilityAfterRepairFailures(int count) noexcept {
            _debugOrdinaryVisibilityAfterRepairFailures = count > 0 ? count : 0;
        }
        //! Fix list A9: the check editSavedGroup last refused on ("" after a commit); static strings only.
        const char* debugLastSavedGroupRefusal() const noexcept { return _debugLastSavedGroupRefusal; }
        //! The member (0-based, the group's order) the refusal names, or -1.
        int debugLastSavedGroupRefusalRecord() const noexcept { return _debugLastSavedGroupRefusalRecord; }
        //! Fix list C2 (Astra C6-4): the check frameModel last refused on ("" after a framing); static strings only.
        const char* debugLastFrameRefusal() const noexcept { return _debugLastFrameRefusal; }
        //! The scene instances the last frameModel saw, and how many it framed.
        int debugLastFrameInstances() const noexcept { return _debugLastFrameInstances; }
        int debugLastFrameUsed() const noexcept { return _debugLastFrameUsed; }
#endif
        //! Operations: 0 create, 1 rename, 2 ungroup, 3 hide, 4 show, 5 reset authored origin.
        OrdinaryEditResult editSavedGroup(int operation, const std::string& groupIdentifier,
            const std::vector<std::string>& entities, const TCollection_ExtendedString& name,
            const ObjectFrameIdentity& expected, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height, bool* blockedByLayer = nullptr) noexcept;
        bool selectSavedGroup(const ObjectFrameIdentity& expected, std::uint64_t presentationRevision,
            std::uint32_t width, std::uint32_t height, bool& selectionWasTouched) noexcept;
        std::optional<MeshVertexEditSnapshot> prepareMeshVertexEdit(const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision,std::uint32_t width,std::uint32_t height) noexcept;
        OrdinaryEditResult commitMeshVertexEdit(const std::string& sessionIdentifier,
            const std::vector<std::uint32_t>& vertices,const gp_Vec& worldDelta) noexcept;
        std::optional<MeshVertexEditSnapshot> prepareMeshElementEdit(const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision,std::uint32_t width,std::uint32_t height,
            meshedit::ElementKind kind) noexcept;
        OrdinaryEditResult commitMeshElementEdit(const std::string& sessionIdentifier,
            meshedit::ElementKind kind,const std::vector<std::uint32_t>& elements,
            const gp_Vec& worldDelta) noexcept;
        void cancelMeshVertexEdit(const std::string& sessionIdentifier) noexcept;
        std::optional<MeshRegionExtrudeSnapshot> prepareMeshRegionExtrude(
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height,std::uint32_t seedTriangle) noexcept;
        OrdinaryEditResult commitMeshRegionExtrude(const std::string& sessionIdentifier,
            double distanceMM) noexcept;
        void cancelMeshRegionExtrude(const std::string& sessionIdentifier) noexcept;
        std::optional<MeshRegionInsetSnapshot> prepareMeshRegionInset(
            const ObjectFrameIdentity& identity,std::uint64_t presentationRevision,
            std::uint32_t width,std::uint32_t height,std::uint32_t seedTriangle) noexcept;
        OrdinaryEditResult commitMeshRegionInset(const std::string& sessionIdentifier,
            double distanceMM) noexcept;
        void cancelMeshRegionInset(const std::string& sessionIdentifier) noexcept;
        OrdinaryEditResult createSourceRetainedMeshCopy(const ObjectFrameIdentity& identity,
            std::uint32_t width, std::uint32_t height) noexcept;
        std::optional<OcctMeshUVAtlasPreview> previewCoherentUVAtlas(const ObjectFrameIdentity& identity,
            std::uint32_t width, std::uint32_t height,
            const std::optional<OcctMeshUVAtlasOptions>& options) noexcept;
        OrdinaryEditResult repairMeshWinding(const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        //! Make solid: one selected closed imported mesh becomes one BRep solid in place; one Undo.
        OrdinaryEditResult makeSolidFromMesh(const ObjectFrameIdentity& identity,
            std::uint64_t presentationRevision, std::uint32_t width, std::uint32_t height) noexcept;
        OrdinaryEditResult generateTriangleUVAtlas(const ObjectFrameIdentity& identity,
            std::uint32_t width, std::uint32_t height, const OcctMeshUVAtlasOptions& options = {}) noexcept;
        OrdinaryEditResult produceRetainedFinishing(const ObjectFrameIdentity& identity,
            std::uint32_t width, std::uint32_t height,
            const OcctRetainedFinishingSettings& settings = {}) noexcept;
        OrdinaryEditResult regenerateRetainedFinishing(const ObjectFrameIdentity& identity,
            std::uint32_t width, std::uint32_t height) noexcept;
        OcctRetainedFinishingCurrentness retainedFinishingCurrentness(
            const ObjectFrameIdentity& identity) const noexcept;
        OrdinaryEditResult renameObjectFromBrowser(const ObjectFrameIdentity& identity,
            const TCollection_ExtendedString& name, std::uint32_t viewportWidth,
            std::uint32_t viewportHeight) noexcept;
#ifdef DEBUG
        void debugSetSavedGroupPivotFailures(int count) noexcept {
            if (_objectInteractor) _objectInteractor->_debugSavedGroupPivotFailures = count < 0 ? 0 : count;
        }
        void debugSetOrdinaryRepairFailures(int incremental, int redraw) noexcept {
            _debugOrdinaryRepairFailures = incremental;
            _debugOrdinaryRedrawFailures = redraw;
            _debugOrdinaryRedrawAttempts = 0;
        }
        bool debugProbeMeshVertexStorageChange(int mode) noexcept;
        bool debugProbeMeshUVRepackStorageRefusal(int mode) noexcept;
        int debugOrdinaryRedrawAttempts() const noexcept { return _debugOrdinaryRedrawAttempts; }
        std::shared_ptr<OrdinaryEditController> debugOrdinaryEditController() const noexcept {
            return _ordinaryEditController;
        }
#endif
        bool dumpOfDisplayedColoredObjects(const Standard_Integer width,
                                           const Standard_Integer height,
                                           const TCollection_AsciiString& fileName);
        int dumpThroughLiveViewer(const Standard_Integer width,
                                  const Standard_Integer height,
                                  const TCollection_AsciiString& fileName);
        bool liveViewerShot(const Standard_Integer width,
                            const Standard_Integer height,
                            Image_AlienPixMap& img,
                            bool standInWhenEmpty);
        //! Lesson-start warm-up for the library picture: one throw-away
        //! live-viewer shot, nothing written, the model untouched.
        bool warmUpLiveViewerPicture(const Standard_Integer width,
                                     const Standard_Integer height);
#if DEBUG
        //! Lesson picture checks only: YES makes every picture through the
        //! former separate viewer (to compare against); the count is the
        //! pictures made through the live viewer since launch.
        static void debugSetThumbnailUsesSeparateViewer(bool separate);
        static long debugThumbnailLiveViewerShots();
#endif
        bool dumpOfDisplayedObjects(const Standard_Integer width,
                                    const Standard_Integer height,
                                    const TCollection_AsciiString& fileName);
        bool dumpShape(const TopoDS_Shape& shape,
                         const Standard_Integer width,
                         const Standard_Integer height,
                         const TCollection_AsciiString& fileName);
        bool saveSnapshot(const TCollection_AsciiString& thePath,
                            int theWidth,
                            int theHeight);
        
        AssetImportResult ImportCbf(const std::string &theFilename);
        // Internal accepted-request owner, held through staging cleanup on main.
        std::shared_ptr<QueuedAssetLoadWork> beginQueuedAssetLoad() noexcept;
        bool ownsQueuedAssetLoad(const std::shared_ptr<QueuedAssetLoadWork>& work) const noexcept;
        bool canAdoptQueuedAssetLoad(const std::shared_ptr<QueuedAssetLoadWork>& work) noexcept;
        bool finishQueuedAssetLoadPrivateWork(const std::shared_ptr<QueuedAssetLoadWork>& work,
                                             bool privateWorkSettled) noexcept;
        AssetImportResult ImportCbf(const std::string& theFilename,
                                    const std::shared_ptr<QueuedAssetLoadWork>& work);
        AssetImportResult ValidateCbf(const std::string &theFilename) const;
        //! Rebuild presentations from authoritative OCAF. If traversal or
        //! interactor recreation fails after clearing the context, restore the
        //! retained pre-redraw AIS handles instead of leaving a blank/partial
        //! viewport. Returns true only for a complete OCAF rebuild.
        bool redrawDocument() noexcept;

        void setPreviewMode();
        inline void setInteractiveCallback(const std::function<void(int,int)> cb) {
            _interactiveCallback = cb;
        }
        void setGeometrySnapFeedbackChangedCallback(std::function<void(bool)> callback);
        void setLiveMoveChangedCallback(std::function<void(bool)> callback);
        void setBooleanPreviewStateChangedCallback(
            std::function<void()> callback);
        void setLinearArrayPreviewStateChangedCallback(
            std::function<void()> callback);
        void setRadialArrayPreviewStateChangedCallback(
            std::function<void()> callback);
        void setBevelPreviewStateChangedCallback(
            std::function<void()> callback);
        void setShellPreviewStateChangedCallback(
            std::function<void()> callback);
        //! Synchronously mirrors the actual native tool after interactor
        //! recreation, before a caller can publish a selection callback.
        void setInteractorRecreatedCallback(
            std::function<void(PrimitiveManipulatorType)> callback);

        //! Capture the document-authoritative single-selection transform and
        //! hybrid exact local bounds. A BRep cache miss returns Measuring and
        //! may deliver one terminal main-thread completion.
        TransformInspectorMeasurement captureTransformInspectorMeasurement(
            TransformInspectorMeasurementCompletion completion = {}) noexcept;
        TransformInspectorPositionCommitResult
            commitTransformInspectorPosition(
                const TransformInspectorPositionCommitRequest& request,
                std::shared_ptr<NativeModelingCommitPermit> placementPermit = {})
                noexcept;
        //! Suppress any pending transform-inspector completion. Exact worker
        //! work already inside OCCT may still populate its bounded cache.
        void cancelTransformInspectorMeasurement() noexcept;
        //! K25: angles typed in an earlier session (see the controller).
        bool restoreTransformInspectorDisplayedAngles(const std::string& entity,
            const std::string& definition, const TransformInspectorVector3& angles,
            const TransformInspectorQuaternion& quaternion) noexcept;
        TransformInspectorMeasurementPerformanceState
            transformInspectorMeasurementPerformanceState() const noexcept;
        //! Adds every part of an app-created import document at `path` as one creation (fault 3).
        //! Job 4 (22 Nov): with `solidify`, every closed triangle part (STL, OBJ) becomes one solid in the same
        //! creation; a part whose surface is not closed comes in as a mesh and is counted in *partsWithGaps
        //! (CTO 27 Nov 04:10; until then it refused the whole file). *partsWithGaps is set only on Committed.
        OrdinaryEditResult insertPartsFromImportedDocument(const std::string& path, int& inserted,
            bool solidify = false, int* partsWithGaps = nullptr) noexcept;
        //! CTO 27 Nov 04:10 item (1): insertPartsFromImportedDocument in two halves, so a large STL or OBJ does
        //! not hold the main thread while its parts are made solid (2.94 s for 19200 triangles on iPad).
        //! prepareImportedDocument touches no viewer state and may run on any thread: it opens the document
        //! privately, makes every closed triangle part solid (with `solidify`) and scales the parts from the
        //! document's unit to `targetMeters` (importTargetLengthMeters(), read on the main thread first).
        //! nullptr when the document cannot be read. publishPreparedImport (main thread) adds the parts as one
        //! creation (one Undo), with the same "as before Job 4" fallback; *partsWithGaps only on Committed.
        //! Step 1: closed parts are made solid in file order up to 60000 triangles for the whole file (20000 per
        //! part); the parts over either limit come in as meshes and are counted in *partsTooLarge (on Committed).
        static std::shared_ptr<const PreparedImportedDocument> prepareImportedDocument(const std::string& path,
            double targetMeters, bool solidify) noexcept;
        //! Step 3 (time cap): once making parts solid has taken longer than this (12 s by default), the file's
        //! remaining closed parts come in as meshes and are counted in *partsTooLarge, as a part over the limits
        //! is. The part being made when the cap passes is finished (it is inside the 20000 per-part limit).
        //! Any thread; the setter is for tests (a negative or non-finite value restores 12 s). 12 s, not 4 s: the
        //! full 60000-triangle budget takes ~9 s on the iPad simulator (2.94 s per 19200 triangles).
        static double importSolidTimeCapSeconds() noexcept;
        static void setImportSolidTimeCapSeconds(double seconds) noexcept;
        double importTargetLengthMeters() const noexcept;
        OrdinaryEditResult publishPreparedImport(const std::shared_ptr<const PreparedImportedDocument>& prepared,
            int& inserted, int* partsWithGaps = nullptr, int* partsTooLarge = nullptr) noexcept;

        void setOrthoProjection(const OrthoProjectionType orthoType);
        //! Change projection while retaining target, direction and apparent
        //! scale at the target plane. Never opens an OCAF command.
        bool setCameraOrthographic(bool orthographic) noexcept;
        //! Camera-only framing from validated committed scene bounds. Selected
        //! framing requires Object mode. No meshing, OCAF command, or selection
        //! mutation is performed. Failure preserves the previous camera.
        bool frameModel(bool selectedObjectsOnly, std::uint32_t viewportWidth,
                        std::uint32_t viewportHeight,
                        double targetX = 0.0, double targetY = 0.0,
                        double targetWidth = 1.0, double targetHeight = 1.0,
                        const ObjectFrameIdentity* objectIdentity = nullptr,
                        bool fillTarget = false,
                        const double* viewFromCenter = nullptr,
                        const double* viewUp = nullptr) noexcept;
        //! Fit selected committed sources plus an exact Ready axis preview.
        //! Never changes the document, selection, operation or model history.
        bool frameMirrorPreview(const MirrorPreviewFrameIdentity& expected,
                        std::uint32_t viewportWidth, std::uint32_t viewportHeight,
                        double targetX, double targetY,
                        double targetWidth, double targetHeight) noexcept;

        //! Select one exact, visible, editable object from a current browser
        //! lease. Keeps camera and model history; updates the selection gizmo.
        bool selectObjectFromBrowser(const ObjectFrameIdentity& identity,
                                     std::uint32_t viewportWidth,
                                     std::uint32_t viewportHeight,
                                     bool& selectionWasTouched) noexcept;

        //! Capture committed OCAF geometry and semantic camera state into
        //! immutable renderer-neutral values. Main-thread only.
        //! Read-only native mesh capture for one explicit occurrence. The
        //! committed-scene barriers apply; selection is never retargeted.
        meshcheck::ContactSourceStatus captureNativeMeshContacts(
            const meshcheck::ContactSourceIdentity& expected,
            std::uint32_t width, std::uint32_t height,
            const std::atomic_bool& cancelled,
            meshcheck::ContactSourceCapture& output) noexcept;
        meshcheck::ContactSourceStatus validateNativeMeshContacts(
            const meshcheck::ContactSourceCapture& original,
            std::uint32_t width, std::uint32_t height,
            const std::atomic_bool& cancelled) noexcept;

        scene::OcctSceneSnapshotBuilder::SnapshotPointer captureSceneSnapshot(
            std::uint32_t viewportWidth,
            std::uint32_t viewportHeight) noexcept;
        //! Same edit/selection-authority gates, with per-call failure output.
        scene::OcctSceneSnapshotBuilder::SnapshotPointer captureSceneSnapshot(
            std::uint32_t viewportWidth,
            std::uint32_t viewportHeight,
            scene::SceneSnapshotCaptureFailure* failureOut) noexcept;
#if DEBUG
        //! Main-thread, viewer-lifetime inclusive wall costs: count/seconds
        //! pairs for scene capture, assembly prepare, native commit, creation
        //! publication and its viewer update. These inclusive totals overlap.
        //! Scene captures nested in prepare/commit overlap those totals.
        //! Further pairs split scene admission/build and time stored profile,
        //! stored enclosure and native-opening fence reads (also inclusive).
        std::array<double, 20> debugHistoryCostObservation() const noexcept;
#endif
        //! True only when the active typed operation owns every deviation from
        //! the retained selection mode. Ordinary GL selection authority stays
        //! strict and OutcomeUnknown scene publication remains blocked.
        bool selectionModeAuthorityAllowsRetainedOperation()
            const noexcept;

        //! Capture only the current semantic camera and established revision
        //! vector. Main-thread only and constant with respect to mesh size.
        std::optional<scene::FrameSnapshot> captureSceneFrameSnapshot(
            std::uint32_t viewportWidth,
            std::uint32_t viewportHeight) noexcept;

        //! Capture an immutable idle tool presentation paired with the most
        //! recent full scene. Ready Bevel and Shell previews replace their
        //! committed sources; empty generic content is a valid explicit clear.
        scene::OcctSceneSnapshotBuilder::OverlayPointer
        captureScenePresentationOverlay() noexcept;
        //! The result shapes a tool is showing before its tick (Shell, Bevel,
        //! Join, Cut, Hole) that are on screen now; empty when none. Read-only.
        //! The OpenGL view draws their edge lines from this.
        std::vector<Handle(AIS_Shape)> previewedResultPresentations() const noexcept;
#ifdef DEBUG
        struct RawR2AuthorityObservation {
            bool native = false;
            bool objectModeBound = false;
            bool consumed = false;
            bool sameSnapshot = false;
        };
        //! Negative-only raw-R2 seams. The selector publishes two genuine edge
        //! owners without clearing between them; the observer reports sealed
        //! native state and never returns or mutates authority.
        Standard_Boolean DebugSelectRawR2MixedOwnerEdges(
            const std::string& firstEntity, Standard_Size firstEdge,
            const std::string& secondEntity, Standard_Size secondEdge) noexcept;
        RawR2AuthorityObservation DebugRawR2AuthorityObservation(
            const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&,
            const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&)
            const noexcept;
        //! Select exactly one presentation whose modes are deliberately
        //! suspended by the active typed operation. This is a test-only seam
        //! for exercising the production selection callback; it never admits
        //! an unrelated displayed shape.
        Standard_Boolean
            DebugSelectRetainedOperationPresentation() noexcept;
		//! Publish one deterministic DEBUG-only detected owner without running
		//! view-space picking. The owner is consumed by the production snapshot
		//! builder exactly as an AIS MoveTo result would be.
		Standard_Boolean DebugSetDetectedOwner(
			const Handle(SelectMgr_EntityOwner)& owner) noexcept;
        Standard_Boolean debugCycleBooleanSelection(BooleanAction action,
            const std::string& entity, bool beginEmpty) noexcept;
        Standard_Boolean debugBeginBooleanSelection(
            BooleanAction action,
            const std::vector<std::string>& actorEntityIdentifiers,
            const std::vector<std::string>& subjectEntityIdentifiers) noexcept;
        BooleanPreviewDebugState DebugBooleanPreviewState() const noexcept;
        void DebugSetBooleanPreviewWorkerBlocked(
            Standard_Boolean blocked) noexcept;
        void DebugSetMaximumBooleanCaptureTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumBooleanResultTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumBooleanResultSolids(
            Standard_Size limit) noexcept;
        void DebugSetBooleanTransactionFailureCount(
            Standard_Size count) noexcept;
        void DebugSetBooleanMetadataFailurePhase(
            Standard_Size phase) noexcept;
        void DebugSetBooleanAbortFailureCount(
            Standard_Size count) noexcept;
        void DebugSetBooleanPostCommitInspectFailureCount(
            Standard_Size count) noexcept;
        Standard_Boolean debugBeginExtrusionSelection(
            const std::string& entityIdentifier,
            Standard_Size faceTopologyIndex) noexcept;
        Standard_Boolean debugBeginShellSelection(
            const std::string& entityIdentifier,
            Standard_Size faceTopologyIndex) noexcept;
        ShellPreviewDebugState DebugShellPreviewState() const noexcept;
        void DebugSetShellPreviewWorkerBlocked(
            Standard_Boolean blocked) noexcept;
        void DebugSetMaximumShellCaptureTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumShellResultTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetShellTransactionFailureCount(
            Standard_Size count) noexcept;
        void DebugSetShellAbortFailureCount(
            Standard_Size count) noexcept;
        void DebugSetShellPreviewEraseFailureCount(
            Standard_Size count) noexcept;
        void DebugSetShellCommitMode(Standard_Integer mode) noexcept;
        void DebugSetShellPostCommitInspectFailureCount(
            Standard_Size count) noexcept;
        Standard_Boolean
            DebugMutateShellSourcePersistedTransform() noexcept;
        Standard_Boolean
            DebugMutateShellSourcePersistedShape() noexcept;
        Standard_Boolean debugBeginBevelSelection(
            const std::string& entityIdentifier,
            const std::vector<Standard_Size>& edgeTopologyIndices) noexcept;
        Standard_Boolean debugBeginBevelSelection(
            const std::vector<std::string>& entityIdentifiers,
            const std::vector<std::vector<Standard_Size>>&
                edgeTopologyIndices) noexcept;
        BevelPreviewDebugState DebugBevelPreviewState() const noexcept;
        void DebugSetBevelPreviewWorkerBlocked(
            Standard_Boolean blocked) noexcept;
        void DebugSetMaximumBevelCaptureTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumBevelResultTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumBevelResultSolids(
            Standard_Size limit) noexcept;
        void DebugSetBevelTransactionFailureCount(
            Standard_Size count) noexcept;
        void DebugSetBevelCancelDiscardFailureCount(
            Standard_Size count) noexcept;
        Standard_Boolean
            DebugMutateFirstBevelSourcePersistedTransform() noexcept;
        //! Test-only admission ceiling for the bounded project-load topology
        //! walk. Production uses the fixed mobile-safe aggregate ceiling.
        void SetDebugMaximumProjectTopologyValidationNodes(
            const Standard_Size limit)
        {
            myMaximumProjectTopologyValidationNodes = limit > 0 ? limit : 1;
        }
        //! Runtime proof that project publication used the bounded structural
        //! walk and did not enter Core3DViewer's geometric BRep checker.
        //! Fail once after provisional document assignment, before adoption.
        void DebugFailNextDocumentAdoption() noexcept { _debugFailNextDocumentAdoption = true; }
        void DebugSetDocumentReplacementFaults(bool preparation, int restorationAttempts) noexcept {
            _debugFailNextDocumentPreparation = preparation;
            _debugDocumentRestorationFailures = restorationAttempts < 0 ? 0 : restorationAttempts > 100 ? 100 : restorationAttempts;
        }

        void DebugResetProjectTopologyValidationCounters() const;
        Standard_Size DebugBoundedProjectTopologyValidationCount() const;
        Standard_Size DebugGeometricBRepValidationCount() const;
        void DebugSetSceneSnapshotTriangulationFailure(
            scene::OcctSceneSnapshotBuilder::DebugTriangulationFailure
                theFailure) noexcept;
        void DebugResetSceneSnapshotMesherInvocationCount() noexcept;
        std::uint64_t DebugSceneSnapshotMesherInvocationCount() const noexcept;
        std::uint64_t DebugPublishedDocumentGeneration() const noexcept;
        std::uint64_t DebugPublishedModelRevision() const noexcept;
        TransformInspectorMeasurementDebugState
            DebugTransformInspectorMeasurementState() const noexcept;
        void DebugSetTransformInspectorWorkerBlocked(
            Standard_Boolean blocked) noexcept;
        void DebugSetTransformInspectorForcedMeasurementFailure(
            Standard_Boolean failure) noexcept;
        void DebugSetMaximumTransformInspectorBRepTopologyNodes(
            Standard_Size limit) noexcept;
        void DebugSetMaximumTransformInspectorTriangleMeshSweepNodes(
            Standard_Size limit) noexcept;
        void DebugSetTransformInspectorMeshSweepWatchdog(
            Standard_Real deadlineMilliseconds,
            Standard_Size pollNodes) noexcept;
        void DebugSetTransformInspectorPositionCommitMode(
            Standard_Integer mode) noexcept;
        //! One-shot publication fallback: 0 normal, 1 forces incremental
        //! publication failure with a successful OCAF redraw, 2 also forces
        //! redraw traversal failure to exercise retained AIS restore, and 3
        //! forces the post-redraw exact-owner restoration to miss.
        void DebugSetTransformInspectorPositionPublicationFallbackMode(
            Standard_Integer mode) noexcept;
#endif
#if DEBUG
        bool debugSelectHiddenBooleanOwner(const std::string& entity) noexcept;
#endif
    private:
        void selectAt(int theX, int theY, bool behindMoveHandles);
        friend class native_opening::Context;
        friend class native_opening::CommandLease;
        std::shared_ptr<const native_opening::Fence> recaptureNativeOpeningFence(
            std::uint64_t contextIdentifier,
            std::uint32_t viewportWidth, std::uint32_t viewportHeight,
            const std::vector<std::string>& sourceReceipts) noexcept;
        std::shared_ptr<native_opening::Context>
            captureNativeSelectionReplacementContext(
                std::uint64_t contextIdentifier,
                std::uint32_t viewportWidth, std::uint32_t viewportHeight,
                const native_opening::Fence& openingFence) noexcept;
        bool prepareBooleanEditorExpectedResult(const std::string& entity,
            const TDF_Label& owner, const TopoDS_Shape& expectedResult,
            const TopoDS_Shape& previous) noexcept;
        bool prepareBooleanEditorHiddenPublication(const std::string& entity) noexcept;
        std::shared_ptr<const scene::SceneSnapshot> captureBooleanEditorCheckpoint(
            std::uint64_t contextIdentifier, const native_opening::Fence&,
            const std::string& entity, std::uint32_t width,
            std::uint32_t height) noexcept;
        bool nativeOpeningReady(std::uint64_t contextIdentifier) const noexcept;
        //! Reconciles the affected real AIS presentations to a known committed
        //! native edit for the same live document/data as the issuing fence.
        //! Document-driven: each affected identity is proven against the actual
        //! OCAF state (replacement, creation, removal), then the viewer is
        //! updated through the production presentation path and an ordinary
        //! snapshot must be capturable. Runs no OCAF command or geometry edit.
        bool reconcileNativeOpeningEdit(
            const native_opening::Fence& fence,
            const native_opening::CommittedEditPublication& publication) noexcept;
        //! R13P-4: last-resort settlement of the shared native-opening fence
        //! after a committed edit whose part-by-part publication could not be
        //! proven. Draws the whole document again from OCAF (the path Undo,
        //! Redo and project open use) and requires an ordinary scene snapshot;
        //! only then are the fence slots cleared. Runs no OCAF command, keeps
        //! every stored byte, and leaves the fence exactly as it was on any
        //! refusal. `ownerContext` names the issuer that must hold the fence;
        //! 0 settles only a fence whose issuer no longer exists.
        bool settleNativeOpeningFenceByDocumentRedraw(
            std::uint64_t ownerContext) noexcept;
        // document traversal
        bool traverseDocument (const Handle(TDocStd_Document)& theDoc);
        bool traverseLabel (const Handle(TDocStd_Document)& theDoc,
                            const TDF_Label& theLabel,
                                            const TCollection_AsciiString& theNamePrefix,
                                            const TopLoc_Location& theLoc,
                                            MapOfPrsForShapes& theMapOfShapes);
        bool recreateInteractors(PrimitiveManipulatorType theManipulatorType,
                                 ShapeSelectionMode theSelectionMode);
        bool recreateFreshInteractorsForDocumentReplacement();
        bool publishRecreatedInteractorState() noexcept;
        void registerRetainedBevelAdapter(
            const std::shared_ptr<ShapeInteractor>&) noexcept;
        Standard_Boolean captureSelectionModeSuspendedPresentations(
            std::vector<Handle(AIS_Shape)>& presentations) const noexcept;

    private:
        // Session-only identities across consecutive history transitions. No AIS
        // handles or topology indices survive a redraw; explicit interaction,
        // another edit or document adoption invalidates this bookmark.
        std::vector<std::string> _historySelectedEntities;
        std::vector<std::string> _historyVisibleSelectedEntities;
        std::optional<authority::Stamp> _historySelectionStamp;
        bool captureHistorySelectedEntities(std::vector<std::string>&) const noexcept;
        void prepareHistorySelection() noexcept;
        void restoreHistorySelection() noexcept;
        friend class RawR2BevelPreviewAdapter;
        bool validateRawR2CandidateFence(
            const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&,
            const ObjectFrameIdentity&, std::uint64_t, std::uint32_t, std::uint32_t,
            retained_edge_treatment::Refusal&) noexcept;
        bool canBeginCommittedEditIgnoringRawR2Preview() const noexcept;
        bool restoreRawR2PreviewSource(
            const std::shared_ptr<RawR2PreviewPresentation>&) noexcept;
        std::shared_ptr<retained_edge_treatment::r2::Work> makeRawR2CandidateWork(
            const std::shared_ptr<const retained_edge_treatment::r2::RawTargetCapture>&,
            retained_edge_treatment::Kind, double,
            retained_edge_treatment::Refusal&) noexcept;
        void seedRawR2CandidateObservedDebt(
            const std::shared_ptr<retained_edge_treatment::r2::RawPreviewCandidate>&)
            noexcept;
        std::shared_ptr<RawR2BevelPreviewAdapter> _rawR2BevelPreviewAdapter;
        std::shared_ptr<RawR2PreviewPresentation> _rawR2PreviewPresentation;
        struct BooleanPairPreview {
            Handle(AIS_Shape) target, tool, preview;
            TDF_Label targetLabel, toolLabel;
            int operation = 0;
            // Several parts at once: the other kept parts' results, and every other
            // part hidden while the preview shows (put back on clear).
            std::vector<Handle(AIS_Shape)> morePreviews, moreParts;
            std::vector<TDF_Label> moreLabels;
        };
        std::shared_ptr<BooleanPairPreview> _booleanPairPreview;
        Handle(AIS_Shape) _rampPreview;
        Handle(AIS_Shape) _rampPreviewTarget;
        double _rampPreviewTargetTransparency = 0.0;
        std::shared_ptr<OrdinaryEditController> _ordinaryEditController;
        // Main-owned, single-use continuation sidecar for the legacy captured-
        // anchor API. Work itself lives in the frozen P1 header; this map lets
        // C27 debt reach detachment without altering that predecessor file.
        std::unordered_map<const retained_edge_treatment::Work*,
            retained_edge_treatment::ReplayBudget> _edgeTreatmentContinuations;
        // Weak slot cannot keep a dropped main-thread lease or scene alive.
        std::weak_ptr<SavedCutSourceEditWork> _savedCutSourceEditWork;
        // Same single-lease discipline for the whole-program source family;
        // each family's prepare refuses while the other family holds a lease.
        std::weak_ptr<SavedProgramSourceEditWork> _savedProgramSourceEditWork;
        std::shared_ptr<MeshVertexEditWork> _meshVertexEditWork;
        std::shared_ptr<MeshRegionExtrudeWork> _meshRegionExtrudeWork;
        std::shared_ptr<MeshRegionInsetWork> _meshRegionInsetWork;
        std::shared_ptr<DocumentReplacementWork> _documentReplacementWork;
        std::shared_ptr<QueuedAssetLoadWork> _queuedAssetLoadWork;
        bool hasUnresolvedOrdinaryEditExcludingQueuedLoad() const noexcept;
        bool restoreDocumentReplacement(bool afterImportFailure = false) noexcept;
        Handle(AIS_Shape) _seatPreview;   // Seat preview: the part shown moved, and where it really is.
        gp_Trsf _seatPreviewRestore;
        TDF_Label _seatPreviewLabel;      // its part, to put it back where the document has it (review 8b55ccb1 item 2)
#ifdef DEBUG
        bool _debugFailNextDocumentAdoption = false;
        bool _debugFailNextDocumentPreparation = false;
        int _debugDocumentRestorationFailures = 0;
        int _debugOrdinaryRepairFailures = 0;
        int _debugOrdinaryCreationAfterRepairFailures = 0;
        int _debugOrdinaryVisibilityAfterRepairFailures = 0;
        const char* _debugLastSavedGroupRefusal = "";
        int _debugLastSavedGroupRefusalRecord = -1;
        const char* _debugLastVisibilityAdmitRefusal = "";
        int _debugLastVisibilityAdmitRecord = -1;
        const char* _debugLastFrameRefusal = "";
        int _debugLastFrameInstances = -1;
        int _debugLastFrameUsed = -1;
        int _debugOrdinaryRedrawFailures = 0;
        int _debugOrdinaryOwnerResolutionFailures = 0;
        int _debugOrdinaryRedrawAttempts = 0;
#endif
        bool admitTransform(OrdinaryTransformLedger& ledger) noexcept override;
        bool admitVisibility(OrdinaryVisibilityLedger& ledger) noexcept override;
        bool repairVisibility(const OrdinaryVisibilityLedger& ledger, bool committed) noexcept override;
        bool rebuildVisibility(const OrdinaryVisibilityLedger& ledger, bool committed) noexcept override;
        OrdinaryEditResult publishCreatedPrimitives(const std::vector<OrdinaryCreationRequest>& requests,
            std::shared_ptr<NativeModelingCommitPermit> permit = {}) noexcept;
        bool admitCreation(OrdinaryCreationLedger& ledger) noexcept override;
        bool admitMeshCopy(OrdinaryCreationLedger& ledger) noexcept override;
        bool repairMeshCopy(const OrdinaryCreationLedger& ledger, bool committed) noexcept override;
        bool repairCreation(const OrdinaryCreationLedger& ledger, bool committed) noexcept override;
        bool admitAppearance(OrdinaryAppearanceLedger&) noexcept override;
        bool repairAppearance(const OrdinaryAppearanceLedger&,bool) noexcept override;
        bool admitColour(OrdinaryColourLedger&) noexcept override;
        bool repairColour(const OrdinaryColourLedger&,bool) noexcept override;
        bool colourSessionMatches(const std::shared_ptr<NativeColourSessionWork>&,
            std::uint32_t width=0,std::uint32_t height=0,
            scene::OcctSceneSnapshotBuilder::SnapshotPointer* verified=nullptr) noexcept;
        void restoreColourPresentation(const std::shared_ptr<NativeColourSessionWork>&) noexcept;
        std::weak_ptr<NativeColourSessionWork> _colourSession;
        bool admitGrouping(OrdinaryGroupingLedger& ledger) noexcept override;
        bool repairGrouping(const OrdinaryGroupingLedger& ledger, bool committed) noexcept override;
        bool admitNames(OrdinaryNameLedger& ledger) noexcept override;
        bool repairNames(const OrdinaryNameLedger& ledger, bool committed) noexcept override;
        bool repairTransform(const OrdinaryTransformLedger& ledger, bool committed) noexcept override;
        bool rebuildTransform(const OrdinaryTransformLedger& ledger, bool committed,
                              std::vector<Handle(AIS_Shape)>& replacements) noexcept override;
        std::shared_ptr<ObjectInteractor> _objectInteractor;
        std::shared_ptr<ShapeInteractor> _shapeInteractor;
        std::shared_ptr<TransformInspectorMeasurementController>
            _transformInspectorMeasurementController;
        std::vector<MeasurePick> _measurePicks;
        std::vector<MeasureMeshPick> _measureMeshPicks;
        bool recordMeasureMeshPick(int theX, int theY) noexcept;
        
        std::function<void(int,int)> _interactiveCallback;
        std::function<void(bool)> _geometrySnapFeedbackChangedCallback;
        std::function<void(bool)> _liveMoveChangedCallback;
        std::function<void()> _booleanPreviewStateChangedCallback;
        std::function<void()> _linearArrayPreviewStateChangedCallback;
        std::function<void()> _radialArrayPreviewStateChangedCallback;
        std::function<void()> _bevelPreviewStateChangedCallback;
        std::function<void()> _shellPreviewStateChangedCallback;
        std::function<void(PrimitiveManipulatorType)>
            _interactorRecreatedCallback;
#if DEBUG
        std::array<double, 20> _debugHistoryCosts{};
#endif
        scene::OcctSceneSnapshotBuilder _sceneSnapshotBuilder;
        std::shared_ptr<native_opening::detail::State> _nativeOpeningState;
#ifdef DEBUG
        Standard_Integer
            _debugTransformInspectorPositionPublicationFallbackMode = 0;
        Standard_Boolean
            _debugForceNextTransformInspectorRedrawFailure = Standard_False;
#endif
        Standard_Size myMaximumProjectTopologyValidationNodes = 2'000'000;
    };
}

#endif // Core3DViewer_H
