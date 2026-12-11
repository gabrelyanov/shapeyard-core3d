//
//  ShapeInteractor.hpp
//  Core3D
//
//  Created by Dmitry Sukhorukov on 19.04.2024.
//

#ifndef ShapeInteractor_hpp
#define ShapeInteractor_hpp

#include "Interactor.hpp"
#include "BevelOperationController.hpp"
#include "ShellOperationController.hpp"
#include <AIS_Shape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TDocStd_Document.hxx>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace core3d {

	//flag for don't chamfer or fillet for already filleted shape
	#define PREVENT_RECHAMFER true

    enum struct ShapeSelectionMode {
        WholeShape = 0,
        Vertex,
        Edge,
        Wire,
        Face
    };

    enum class ShapeSelectionModeChangeResult : std::uint8_t {
        Succeeded = 0,
        Unsupported,
        NotReady,
        Busy,
        PresentationFailure,
    };

    enum class ExtrusionPreviewState : std::uint8_t {
        Unavailable = 0,
        Selecting,
        Ready,
        OutcomeUnknown,
        Failed,
    };

	struct EdgesSelection {
		Handle(SelectMgr_EntityOwner) detectedOwner;
		TDF_Label documentLabel;
		std::vector<TopoDS_Edge> edges;
		Handle(AIS_Shape) tempFilletShapePrs;
		Handle(AIS_Shape) filletShapePrs;
		gp_Trsf transform;
		Graphic3d_NameOfMaterial materialName = Graphic3d_NameOfMaterial_ShinyPlastified;
		Quantity_NameOfColor colorName = Quantity_NOC_GRAY80;
	};

#ifdef DEBUG
    //! Renderer-independent evidence for the currently accepted OCCT topology
    //! selection. Element-kind values intentionally match the public
    //! object/face/edge/vertex selection values, while topology indices are
    //! zero-based in the selected presentation's definition-local shape.
    enum class TopologySelectionDebugElementKind : std::uint8_t {
        None = 0,
        Object = 1,
        Face = 2,
        Edge = 3,
        Vertex = 4,
    };

    struct TopologySelectionDebugState {
        ShapeSelectionMode acceptedMode = ShapeSelectionMode::WholeShape;
        Standard_Size rawSelectedOwnerCount = 0;
        Standard_Size selectedCount = 0;
        Standard_Size invalidSelectedOwnerCount = 0;
        TopologySelectionDebugElementKind selectedKind =
            TopologySelectionDebugElementKind::None;
        Standard_Integer topologyIndex = -1;
        OcctGeometryRepresentation representation =
            OcctGeometryRepresentation::Invalid;
        std::string entityIdentifier;
        Standard_Boolean ready = Standard_False;
        Standard_Boolean hasDetected = Standard_False;
        Standard_Boolean singleSelectionExact = Standard_False;
        Standard_Boolean selectionMatchesMode = Standard_False;
    };

    struct ExtrusionDebugState {
        Standard_Boolean selectionReady = Standard_False;
        Standard_Boolean previewActive = Standard_False;
        Standard_Boolean canApply = Standard_False;
        Standard_Boolean resolutionRetryable = Standard_False;
        Standard_Boolean commandOpen = Standard_False;
        Standard_Boolean lastApplySucceeded = Standard_False;
        Standard_Real distance = 0.0;
        Standard_Size sourceSubshapeCount = 0;
        Standard_Size profileEdgeCount = 0;
        Standard_Size candidateSubshapeCount = 0;
        Standard_Size candidateSolidCount = 0;
        Standard_Integer lastFailureStage = 0;
        Standard_Integer lastApplyFailureStage = 0;
        Standard_Integer lastFeatureStatus = 0;
        Standard_Integer lastCandidateShapeType = -1;
        Standard_Size rawDirectChildCount = 0;
        Standard_Integer rawDirectChildShapeType = -1;
        Standard_Boolean historyHasModified = Standard_False;
        Standard_Boolean historyHasGenerated = Standard_False;
        Standard_Boolean historyFaceDeleted = Standard_False;
        Standard_Real candidateVolume = 0.0;
        Standard_Real candidateMinX = 0.0;
        Standard_Real candidateMinY = 0.0;
        Standard_Real candidateMinZ = 0.0;
        Standard_Real candidateMaxX = 0.0;
        Standard_Real candidateMaxY = 0.0;
        Standard_Real candidateMaxZ = 0.0;
    };
#endif

    class ShapeInteractor : public Interactor {
        ShapeSelectionMode _previousSelectionMode = ShapeSelectionMode::WholeShape; //whole shape
		TopAbs_ShapeEnum _topAbsSelMode = TopAbs_ShapeEnum::TopAbs_SHAPE;
		Handle(AIS_Shape) _temporalChamferShapePrs;
		Handle(AIS_InteractiveObject) _subtractorObjectPrs;
			std::vector<EdgesSelection> _detectedEdges;
			std::shared_ptr<BevelOperationController> _bevelController;
			RetainedBevelAdapter _retainedBevelAdapter;
			std::shared_ptr<ShellOperationController> _shellController;

        struct ExtrusionSelection {
            TDF_Label label;
            Handle(AIS_Shape) originalPresentation;
            Handle(AIS_Shape) candidatePresentation;
            //! What the document stores: identity checks, Cancel and Undo.
            TopoDS_Shape originalShape;
            //! The one solid Push-pull and Split build from (the same object
            //! for a plain part, the single child of a part saved wrapped).
            TopoDS_Shape sourceSolid;
            TopoDS_Face selectedFace;
            gp_Trsf transform;
            Standard_Real distance = 0.0;
            //! Split mode: index into the face's straight boundary edges. The
            //! distance is then the split line's offset from that edge and the
            //! candidate keeps the volume while splitting the face in two.
            Standard_Integer splitReferenceEdge = -1;
            //! Lamp S6-F3: the name the person sees on a part whose name is only worked out (an unnamed Case is
            //! "Case 1"); Apply stores it on the part in the same command, since the edit replaces what gave it.
            TCollection_ExtendedString keptName;
            Standard_Size sourceSubshapeCount = 0;
            Standard_Size profileEdgeCount = 0;
            Standard_Size candidateSubshapeCount = 0;
            Standard_Size candidateSolidCount = 0;
            Standard_Boolean ownsCommand = Standard_False;
            Standard_Boolean rollbackFailed = Standard_False;
            Standard_Boolean commitOutcomeUnknown = Standard_False;

            Standard_Boolean IsReady() const {
                return !label.IsNull()
                    && !originalPresentation.IsNull()
                    && !originalShape.IsNull()
                    && !sourceSolid.IsNull()
                    && !selectedFace.IsNull();
            }
        };
        ExtrusionSelection _extrusion;
#ifdef DEBUG
        Standard_Size _debugSelectionModeVerificationFailureCount = 0;
        Standard_Boolean _lastExtrusionApplySucceeded = Standard_False;
        Standard_Size _lastExtrusionResultSubshapeCount = 0;
        Standard_Size _lastExtrusionResultSolidCount = 0;
        Standard_Integer _lastExtrusionFailureStage = 0;
        // Which step of applyExtrusion refused last (0 none; see applyExtrusion).
        Standard_Integer _lastExtrusionApplyFailureStage = 0;
        Standard_Integer _lastExtrusionFeatureStatus = 0;
        Standard_Integer _lastExtrusionCandidateShapeType = -1;
        Standard_Size _lastExtrusionRawDirectChildCount = 0;
        Standard_Integer _lastExtrusionRawDirectChildShapeType = -1;
        Standard_Boolean _lastExtrusionHistoryHasModified = Standard_False;
        Standard_Boolean _lastExtrusionHistoryHasGenerated = Standard_False;
        Standard_Boolean _lastExtrusionHistoryFaceDeleted = Standard_False;
        Standard_Real _lastExtrusionCandidateVolume = 0.0;
        Standard_Real _lastExtrusionCandidateBounds[6] = {};
        Standard_Integer _debugExtrusionCommitMode = 0;
        Standard_Size _debugExtrusionAbortFailureCount = 0;
        Standard_Size _debugExtrusionPostCommitInspectFailureCount = 0;
#endif

        void extractGeometryShapes(const TopoDS_Shape &shape,
                                   std::vector<TopoDS_Face> &faces,
                                   std::vector<TopoDS_Edge> &edges,
                                   std::vector<TopoDS_Vertex> &vertices);
    public:
        ShapeInteractor() = delete;
        ShapeInteractor(Handle(Core3DContext), Handle(Core3DView), Handle(OcctDocument) doc);
        ~ShapeInteractor() noexcept;
        
        const size_t getNumberOfDetectedEdges() const;
        ShapeSelectionModeChangeResult setSelectionMode(
            ShapeSelectionMode mode) noexcept;
        const ShapeSelectionMode getSelectionMode() const;
        //! True only when every committed model presentation and the picker
        //! tolerance exactly implement the retained accepted mode. This is a
        //! read-only authority check; callers use false as a fail-closed poison
        //! state and may request the same mode again to repair it.
        Standard_Boolean selectionModeAuthorityIsExact() const noexcept;
        //! Applies the retained accepted mode to one presentation that a
        //! committed native publication has just displayed. False means its
        //! activation does not match the exact authority (fail closed).
        Standard_Boolean applyRetainedSelectionModeToPresentation(
            const Handle(AIS_InteractiveObject)& thePresentation) noexcept;
        //! The same exact authority proof, except for a bounded set of
        //! operation-owned AIS preview presentations that the owning controller
        //! has already proven displayed and deliberately nonselectable. Every
        //! supplied handle must be present exactly once with no active modes;
        //! every other presentation and the picker tolerance remain canonical.
        Standard_Boolean selectionModeAuthorityIsExactIgnoring(
            const std::vector<Handle(AIS_Shape)>& suspendedPresentations)
            const noexcept;
        //! Capture only the exact retained Extrusion presentations that own a
        //! deliberate selection-mode suspension in Ready or OutcomeUnknown.
        Standard_Boolean
            captureExtrusionSelectionModeSuspendedPresentations(
                std::vector<Handle(AIS_Shape)>& presentations)
                const noexcept;
        //! Capture the one retained Shell presentation that owns a deliberate
        //! selection-mode suspension while its committed outcome is unknown.
        Standard_Boolean captureShellSelectionModeSuspendedPresentations(
            std::vector<Handle(AIS_Shape)>& presentations) const noexcept;
		//! Read-only proof for the one ordinary Face-mode selection shared by
		//! face-local solid operations. The output is cleared on failure. The
		//! proof rejects poisoned presentation authority, multiple raw owners,
		//! non-BRep owners, owner/presentation drift, foreign subshapes, and
		//! non-planar, reversed, stale, invalid, or oversized sources.
		Standard_Boolean tryCaptureExactlyOneSelectedPlanarFace(
			FaceOperationSourceProof& proof) const noexcept;
		//! Compute both idle face-tool decisions from one bounded source proof.
		//! Outputs are always initialized false and no controller state changes.
		Standard_Boolean queryFaceOperationAdmission(
			Standard_Boolean& canBeginExtrusion,
			Standard_Boolean& canBeginShell) const noexcept;
			//! Pure, fail-closed admission for the current Shape/Face/Edge
			//! selection. Availability and begin share the same fresh capture.
			Standard_Boolean canBeginBevelSelection() const noexcept;
			//! R9-C3 (CTO 22 Nov 18:47, 23 Nov 00:55): the selected solid part(s)
			//! are refused only because more sharp edges than Bevel takes at once
			//! (128) would be picked, or because a part is past Bevel's piece budget
			//! (1,024). Bevel stays offered then, dimmed with its reason.
			Standard_Boolean bevelSelectionOverEdgeLimit() const noexcept;
			//! CTO 23 Nov 03:55 (1): the refusal above is the piece budget (the
			//! part is too detailed), not the edge limit; its own sentence.
			Standard_Boolean bevelSelectionTooDetailed() const noexcept;
			//! Round 10 R10P-S1: the refusal above is that every edge of the part is
			//! already round (no sharp edge left for a whole-part Bevel); its own sentence.
			Standard_Boolean bevelSelectionAllRound() const noexcept;
			Standard_Boolean canBeginRoundSelection() const noexcept;
			Standard_Boolean beginRoundSelectionFromCurrentSelection() noexcept;
			Standard_Boolean setRoundRadiusForSelection(Standard_Real radius) noexcept;
			Standard_Real roundMetersPerUnit() const noexcept;
			Standard_Real roundMaximumRadiusMM() const noexcept;
			Standard_Real bevelMetersPerUnit() const noexcept;
			BevelFailureObservation roundFailureObservation() const noexcept;
			Standard_Boolean setChamferValueForSelection(const Standard_Real value);
			BevelApplyResult applyBevel() noexcept;
			Standard_Boolean canApplyBevel() const noexcept;
			Standard_Boolean hasActiveBevel() const noexcept;
			Standard_Boolean isBevelSelectionFrozen() const noexcept;
			BevelPreviewState bevelPreviewState() const noexcept;
			std::uint64_t bevelPreviewGeneration() const noexcept;
			Standard_Boolean captureBevelPreview(
				BevelPreviewCapture& capture) const noexcept;
			void setBevelPreviewStateChangedCallback(
				std::function<void()> callback);
			void setRetainedBevelAdapter(
				RetainedBevelAdapter adapter) noexcept;
				Standard_Boolean resetWireframeTemplateShape() noexcept;
			Standard_Boolean cancelChamfer() noexcept;

        //! Capture a bounded set of non-adjacent planar faces on one solid.
        Standard_Boolean tryCaptureSelectedShellFaces(
            FaceOperationSourceProof& proof) const noexcept;
        Standard_Boolean toggleDetectedShellOpening() noexcept;
        Standard_Boolean canBeginShellSelection() const noexcept;
        //! True when the Face-mode selection is two or more faces of one part and two of
        //! them share an edge (the openings Shell refuses). Read-only.
        Standard_Boolean selectedFacesShareEdge() const noexcept;
        Standard_Boolean beginShellSelection() noexcept;
        Standard_Boolean captureShellOpenings(const std::string& entityIdentifier,
            const std::vector<ShellOpeningSelector>& selectors,
            FaceOperationSourceProof& proof) const noexcept;
        Standard_Boolean beginCapturedShell(const FaceOperationSourceProof& proof) noexcept;
        //! Typed Push-pull: ONE planar extremal cap of the single selected solid, by
        //! {axis, side}; same resolver as Shell, Push-pull's own source admission.
        Standard_Boolean capturePushPullFace(const std::string& entityIdentifier,
            const ShellOpeningSelector& selector,
            FaceOperationSourceProof& proof) const noexcept;
        //! Unlike touch begin, never cancels someone else's push-pull.
        Standard_Boolean beginCapturedExtrusion(const FaceOperationSourceProof& proof) noexcept;
        Standard_Boolean setShellThickness(
            Standard_Real thickness) noexcept;
        ShellApplyResult applyShell() noexcept;
        Standard_Boolean cancelShell() noexcept;
        Standard_Boolean canApplyShell() const noexcept;
        Standard_Boolean hasActiveShell() const noexcept;
        Standard_Boolean hasUnresolvedShell() const noexcept;
        Standard_Boolean isShellSelectionFrozen() const noexcept;
        ShellPreviewState shellPreviewState() const noexcept;
        std::uint64_t shellPreviewGeneration() const noexcept;
        Standard_Real shellThickness() const noexcept;
        Standard_Real shellDefaultThickness() const noexcept;
        Standard_Real shellMetersPerUnit() const noexcept;
        //! See ShellOperationController::refusedRoundedEdgeRadius.
        Standard_Real shellRefusedRoundedEdgeRadius() const noexcept;
        std::pair<Standard_Real, Standard_Real>
            shellThicknessRange() const noexcept;
        Standard_Boolean captureShellPreview(
            ShellPreviewCapture& capture) const noexcept;
        void setShellPreviewStateChangedCallback(
            std::function<void()> callback);

        //! Capture one selected planar face on one editable free solid.
        //! No document command is opened until a nonzero preview succeeds.
        //! Read physical distance conversion for the captured source without
        //! opening a command, rebuilding geometry or changing selection.
        Standard_Real extrusionMetersPerUnit() const noexcept;
        Standard_Boolean canBeginExtrusionSelection() const noexcept;
        Standard_Boolean beginExtrusionSelection() noexcept;
        //! Recompute a local BRepFeat prism preview in model units. Zero
        //! discards the open preview while retaining the captured face.
        Standard_Boolean setExtrusionValueForSelection(
            Standard_Real distance) noexcept;
        //! Straight boundary edges of the captured face, in the order used by
        //! setExtrusionSplitReferenceEdge: the dominant world side of each
        //! edge ("+X", "-Y", ...) and its length in model units.
        std::vector<std::pair<std::string, Standard_Real>>
            extrusionSplitEdges() const noexcept;
        //! -1 returns to push/pull. Any change discards the open preview.
        Standard_Boolean setExtrusionSplitReferenceEdge(
            Standard_Integer index) noexcept;
        Standard_Integer extrusionSplitReferenceEdge() const noexcept {
            return _extrusion.splitReferenceEdge;
        }
        //! Lamp S6-F3: the name Apply stores on the part (empty: none). Cleared with the captured face.
        Standard_Boolean setExtrusionKeptName(const TCollection_ExtendedString& name) noexcept;
        Standard_Boolean canApplyExtrusion() const noexcept;
        //! Measure: exact local axis extents of the shown push/pull preview
        //! solid, in local BRep units (multiply by extrusionMetersPerUnit()).
        //! False while no preview is shown. Read-only.
        Standard_Boolean extrusionPreviewExtents(
            Standard_Real& x, Standard_Real& y, Standard_Real& z) const noexcept;
        //! A prior CommitCommand closed or threw, but the authoritative label
        //! could not yet be classified. Apply remains available solely to
        //! re-inspect; no second commit occurs while the document is closed.
        Standard_Boolean canRetryExtrusionResolution() const noexcept;
        Standard_Boolean hasActiveExtrusion() const noexcept;
        Standard_Boolean hasExtrusionPreview() const noexcept;
        //! Read-only graphics source for Split's native boundary overlay. While
        //! the distance is zero/invalid, use the unchanged source presentation.
        Handle(AIS_Shape) splitBoundaryPresentation() const noexcept;
        ExtrusionPreviewState extrusionPreviewState() const noexcept;
        Standard_Boolean applyExtrusion() noexcept;
        //! Return false only when an owned preview command could not be
        //! confirmed aborted; state remains intact so cancellation can retry.
        Standard_Boolean cancelExtrusion() noexcept;
#ifdef DEBUG
        TopologySelectionDebugState
            debugTopologySelectionState() const noexcept;
        void debugSetSelectionModeVerificationFailureCount(
            Standard_Size count) noexcept {
            _debugSelectionModeVerificationFailureCount = count;
        }
        Standard_Boolean debugBeginShellSelection(
            const Handle(AIS_Shape)& presentation,
            const TopoDS_Face& face) noexcept;
        Standard_Boolean debugBeginShellSelection(
            const std::string& entityIdentifier,
            const std::vector<Standard_Size>& faceTopologyIndices) noexcept;
        ShellPreviewDebugState debugShellState() const noexcept;
        void debugSetShellWorkerBlocked(
            Standard_Boolean blocked) noexcept;
        void debugSetMaximumShellCaptureTopologyNodes(
            Standard_Size limit) noexcept;
        void debugSetMaximumShellResultTopologyNodes(
            Standard_Size limit) noexcept;
        void debugSetShellTransactionFailureCount(
            Standard_Size count) noexcept;
        void debugSetShellAbortFailureCount(
            Standard_Size count) noexcept;
        void debugSetShellPreviewEraseFailureCount(
            Standard_Size count) noexcept;
        void debugSetShellCommitMode(Standard_Integer mode) noexcept;
        void debugSetShellPostCommitInspectFailureCount(
            Standard_Size count) noexcept;
        Standard_Boolean
            debugMutateShellSourcePersistedTransform() noexcept;
        Standard_Boolean
            debugMutateShellSourcePersistedShape() noexcept;
        Standard_Boolean debugBeginExtrusionSelection(
            const Handle(AIS_Shape)& presentation,
            const TopoDS_Face& face) noexcept;
	        ExtrusionDebugState debugExtrusionState() const noexcept;
			Standard_Boolean debugBeginBevelSelection(
				const Handle(AIS_Shape)& presentation,
				const std::vector<Standard_Size>& edgeTopologyIndices) noexcept;
			Standard_Boolean debugBeginBevelSelection(
				const std::vector<Handle(AIS_Shape)>& presentations,
				const std::vector<std::vector<Standard_Size>>&
					edgeTopologyIndices) noexcept;
			BevelPreviewDebugState debugBevelState() const noexcept;
			void debugSetBevelWorkerBlocked(Standard_Boolean blocked) noexcept;
			void debugSetMaximumBevelCaptureTopologyNodes(
				Standard_Size limit) noexcept;
			void debugSetMaximumBevelResultTopologyNodes(
				Standard_Size limit) noexcept;
			void debugSetMaximumBevelResultSolids(Standard_Size limit) noexcept;
			void debugSetBevelTransactionFailureCount(
				Standard_Size count) noexcept;
			void debugSetBevelCancelDiscardFailureCount(
				Standard_Size count) noexcept;
			Standard_Boolean
				debugMutateFirstBevelSourcePersistedTransform() noexcept;
        void debugSetExtrusionCommitMode(Standard_Integer mode) noexcept {
            _debugExtrusionCommitMode = mode >= 0 && mode <= 2 ? mode : 0;
        }
        void debugSetExtrusionAbortFailureCount(Standard_Size count) noexcept {
            _debugExtrusionAbortFailureCount = count;
        }
        void debugSetExtrusionPostCommitInspectFailureCount(
            Standard_Size count) noexcept {
            _debugExtrusionPostCommitInspectFailureCount = count;
        }
#endif
		Standard_Size saveSelectionEdges(bool preventRechamfer = PREVENT_RECHAMFER);
		const Standard_Boolean isEmptyOfDisplayedObjects() const;
		const Standard_Size getNumberOfDisplayedShapes() const;
        void exportShapes();
        void exportToStl(const std::string &filename, const Standard_Boolean isASCII = Standard_True);
        void exportToObj(const std::string &filename);
        void exportToGltf(const std::string &filename);
        void exportToStep(const std::string &filename);

	private:
		void setInteractiveObjectSelectionMode(
            const Handle(AIS_InteractiveObject) aio);
        Standard_Boolean trySetInteractiveObjectSelectionMode(
            const Handle(AIS_InteractiveObject)& aio,
            ShapeSelectionMode mode,
            TopAbs_ShapeEnum topAbsMode) noexcept;
        Standard_Boolean interactiveObjectSelectionModeMatches(
            const Handle(AIS_InteractiveObject)& aio,
            ShapeSelectionMode mode,
            TopAbs_ShapeEnum topAbsMode) const noexcept;
        Standard_Boolean selectionModeAuthorityMatches(
            ShapeSelectionMode mode,
            TopAbs_ShapeEnum topAbsMode) const noexcept;
			Standard_Boolean tryCaptureBevelSelection(
				std::vector<BevelSourceSelection>& selection,
				Standard_Boolean* overEdgeLimit = nullptr,
				Standard_Boolean* tooDetailed = nullptr,
				Standard_Boolean* allRound = nullptr) const noexcept;
			Standard_Boolean captureRetainedBevelSource(
				BevelSourceSelection& selection) const noexcept;
			Standard_Boolean beginBevelSelectionFromCurrentSelection() noexcept;
        Standard_Boolean beginShellSelectionImpl(
            const FaceOperationSourceProof& proof) noexcept;
        Standard_Boolean beginExtrusionSelectionImpl(
            const FaceOperationSourceProof& proof) noexcept;
		Standard_Boolean tryPrepareExtrusionSelection(
			const FaceOperationSourceProof& proof,
			TDF_Label& label,
			Standard_Size& sourceSubshapeCount,
			Standard_Size& profileEdgeCount) const noexcept;
        Standard_Boolean discardExtrusionPreview(
            Standard_Boolean updateViewer) noexcept;
        void restoreExtrusionOriginalPresentation() noexcept;
        void clearExtrusionSelection() noexcept;

    };
}


#endif /* ShapeInteractor_hpp */
