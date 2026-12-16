//
//  ObjectInteractor.hpp
//  Core3D
//
//  Created by Dmitry Sukhorukov on 19.04.2024.
//

#ifndef ObjectInteractor_hpp
#define ObjectInteractor_hpp

#include "Interactor.hpp"
#include "Snapping.hpp"
#include "Core3DManipulator.hpp"
#include <AIS_Shape.hxx>
#include "BooleanOperationController.hpp"
#include "LinearArrayOperationController.hpp"
#include "RadialArrayOperationController.hpp"
#include "../OCCTKit/PatternRecipeClone.hxx"

#include <cstddef>
#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <gp_Ax2.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Face.hxx>

namespace core3d {
    class OrdinaryEditController;
    class Core3DViewer;
    struct OrdinaryTransformLedger;
    struct OrdinaryNameLedger;
    struct OrdinaryVisibilityLedger;
    struct OrdinaryCreationLedger;
    struct PendingObjectDeletion;

    enum struct PrimitiveManipulatorType {
        PrimitiveGizmoTypeNone = 0,
        PrimitiveGizmoTypeMoveRotate,
        PrimitiveGizmoTypeScale,
        PrimitiveGizmoTypeChamfer,
        PrimitiveGizmoTypeSubtract,
        PrimitiveGizmoTypeUnion,
        PrimitiveGizmoTypeMirror,
        PrimitiveGizmoTypeMaterial,
        PrimitiveGizmoTypeExtrude,
        PrimitiveGizmoTypeIntersect,
        PrimitiveGizmoTypeLinearArray,
        PrimitiveGizmoTypeShell,
        PrimitiveGizmoTypeRadialArray = 12,
    };

    enum class PresentationOverlayCaptureStatus : std::uint8_t {
        Available = 0,
        Unsafe,
    };

    enum class MirrorApplyResult : std::uint8_t {
        NoChange = 0,
        Applied,
        AppliedNeedsDocumentRedraw,
    };

    enum class MirrorPreviewState : std::uint8_t {
        Unavailable = 0,
        Selecting,
        Ready,
        Committing,
        OutcomeUnknown,
        Failed,
    };

#ifdef DEBUG
    struct MirrorPreviewDebugState {
        MirrorPreviewState state = MirrorPreviewState::Unavailable;
        std::uint64_t generation = 0;
        Standard_Size previewBodyCount = 0;
        Standard_Size pendingResultCount = 0;
        Standard_Boolean activeOperation = Standard_False;
        Standard_Boolean previewValid = Standard_False;
        Standard_Boolean canApply = Standard_False;
        Standard_Boolean ownsDocumentCommand = Standard_False;
        Standard_Boolean documentCommandOpen = Standard_False;
		Standard_Boolean pickingCustomPlane = Standard_False;
		Standard_Boolean hasCustomPlane = Standard_False;
		Standard_Boolean previewUsesCustomPlane = Standard_False;
		Standard_Boolean manipulatorAttached = Standard_False;
		Standard_Size referencePresentationCount = 0;
		Standard_Real customPlaneOffset = 0.0;
		Standard_Real customPlaneMinimumOffset = 0.0;
		Standard_Real customPlaneMaximumOffset = 0.0;
		// The picked plane in world space (0 when there is none).
		Standard_Real customPlaneOrigin[3] = {0.0, 0.0, 0.0};
		Standard_Real customPlaneNormal[3] = {0.0, 0.0, 0.0};
    };
#endif

    class ObjectInteractor : public Interactor {
        friend class Core3DViewer;
        std::weak_ptr<OrdinaryEditController> _ordinaryEditController;
        std::shared_ptr<PendingObjectDeletion> _pendingDeletion;
        bool _reconcilingDeletion = false;
#ifdef DEBUG
        //! Fix list A9: the check captureOrdinaryVisibilityAuthority last refused on ("" when it admitted); static strings only.
        mutable const char* _debugLastVisibilityAuthorityRefusal = "";
        mutable int _debugLastVisibilityAuthorityRecord = -1;
#endif
        bool blocksForOrdinaryEdit() const noexcept;
        bool hasUnresolvedEdit() const noexcept;
        bool captureOrdinaryTransformAuthority(OrdinaryTransformLedger& ledger) const noexcept;
        bool captureOrdinaryVisibilityAuthority(OrdinaryVisibilityLedger& ledger) const noexcept;
        bool repairOrdinaryVisibilityPresentation(const OrdinaryVisibilityLedger& ledger, bool committed) noexcept;
        //! After a full redraw (new presentation handles): select the ledger's
        //! still-visible selected objects again and re-attach the gizmo, as
        //! repairOrdinaryVisibilityPresentation does when a Hide drops some.
        bool reselectAfterOrdinaryVisibilityRedraw(const OrdinaryVisibilityLedger& ledger, bool committed) noexcept;
        bool repairCommittedMeshCopyPresentation(const OrdinaryCreationLedger& ledger) noexcept;
        bool captureOrdinaryNameAuthority(OrdinaryNameLedger& ledger) const noexcept;
        bool verifyOrdinaryNameAuthority(const OrdinaryNameLedger& ledger) const noexcept;
        bool repairOrdinaryTransformPresentation(const OrdinaryTransformLedger& ledger, bool committed) noexcept;
        
		PrimitiveManipulatorType _manipulatorType = PrimitiveManipulatorType::PrimitiveGizmoTypeNone;
        std::shared_ptr<BooleanOperationController> _booleanOpController;
        std::shared_ptr<LinearArrayOperationController>
            _linearArrayController;
        std::shared_ptr<RadialArrayOperationController>
            _radialArrayController;
        Handle(Core3DManipulator) _manipulator;
        bool _manipulatorRotationAllowed = true;
//        std::vector<TopoDS_Shape> _beforeTransformObjects;
    public:
        static constexpr Standard_ShortReal kManipulatorGap = 100;
        static constexpr std::size_t kMaxMirrorPreviewBodies = 8;
		static constexpr Standard_Size kMaxMirrorSourceTopologyNodes = 1'024;
		static constexpr Standard_Size kMaxMirrorTopologyNodes = 8'192;
		//! Face picking has a separate, conservative budget. It must never ask
		//! OCCT to materialize selection owners for the project's full topology.
		static constexpr Standard_Size
			kMaxMirrorReferenceTopologyNodesPerPresentation = 1'024;
		static constexpr Standard_Size
			kMaxMirrorReferenceFacesPerPresentation = 256;
		static constexpr Standard_Size
			kMaxMirrorReferenceTopologyNodes = 8'192;
		static constexpr Standard_Size kMaxMirrorReferenceFaces = 1'024;
        
        ObjectInteractor() = delete;
        ObjectInteractor(Handle(Core3DContext), Handle(Core3DView), Handle(OcctDocument) doc, Standard_ShortReal manipulatorSide = 300);
        
        void selectLastObject();
		void selectAll();
        void deleteSelected();
        bool hasUnresolvedDeletion() const noexcept;
        bool reconcileDeletion() noexcept;
#if DEBUG
        void debugSetDeleteFailureMode(int mode) noexcept { _debugDeleteFailureMode = mode; _debugDeleteStagedRootCount = 0; }
        int _debugDeleteFailureMode = 0;
        int _debugDeleteStagedRootCount = 0;
        int _debugDeleteRefusal = 0; // K27 readout: which Delete guard refused (0 = committed)
#endif
        void duplicateSelected();
		//! A Duplicate command or committed-result presentation repair still owns
		//! exactly-once recovery state that must survive interactor recreation.
		bool hasUnresolvedDuplicate() const noexcept;
		void attachManipulatorToSelection(bool detach = false);
        
        //! Optional geometry snapping for the next translation gestures. Model
        //! units, zero disables. Settings are editor-local, never saved in OCAF.
        bool setGeometrySnappingTolerance(double tolerance) noexcept;
        void setGeometrySnapFeedbackChangedCallback(std::function<void(bool)> callback) {
            _geometrySnapFeedbackChangedCallback = std::move(callback);
        }
        //! Measure (sizes while dragging): one call per Move translation step,
        //! whether or not geometry snapping is on, plus one with ended=true
        //! after finish/cancel. Read-only observation; never edits the model.
        void setLiveMoveChangedCallback(std::function<void(bool)> callback) {
            _liveMoveChangedCallback = std::move(callback);
        }
        struct GeometryMoveSnap {
            GeometrySnapResult hit;
            std::string targetIdentifier;
        };
        //! Measure: world model-unit offset of the first dragged object since
        //! the active Move/Rotate gesture began (snapping included). False
        //! outside an active gesture. Read-only.
        bool liveGestureOffset(double& x, double& y, double& z) const noexcept;
        const GeometryMoveSnap* geometrySnapFeedback() const noexcept {
            return isManipulatorGestureActive() && _geometryMoveSnap ? &*_geometryMoveSnap : nullptr;
        }
    private:
        double _geometrySnappingTolerance = 0;
        std::optional<GeometryMoveSnap> _geometryMoveSnap;
        void applyGeometrySnapping() noexcept;
        //! Editor (job 3b): the snapped edge or face shown in the selection
        //! style while a drag holds the snap; corners have no highlight yet.
        Handle(AIS_Shape) _geometrySnapHighlight;
        TopoDS_Shape _geometrySnapHighlightSource;
        void syncGeometrySnapHighlight() noexcept;
        std::function<void(bool)> _geometrySnapFeedbackChangedCallback;
        bool _geometrySnapSamplesActive = false;
        void publishGeometrySnapFeedback(bool ended) noexcept;
        std::function<void(bool)> _liveMoveChangedCallback;
        bool _liveMoveSamplesActive = false;
        void publishLiveMove(bool ended) noexcept;
        struct GeometrySnapTerminalNotification {
            ObjectInteractor& owner;
            ~GeometrySnapTerminalNotification() noexcept {
                owner.publishGeometrySnapFeedback(true);
                owner.publishLiveMove(true);
            }
        };
    public:
        bool transformManipulator(int theX, int theY);
        bool startTransformManipulator(int theX, int theY);
        //! Why a Move/Scale handle drag on this selection could never be stored, checked at
        //! touch-down before anything moves (0 = it can be stored; 1 = several parts and one
        //! has a saved cut; 2 = a one-axis stretch of a sweep, loft or unbakeable saved cut;
        //! 3 = the round Scale handle on a holed part, centred off the part's origin).
        int handleDragRefusal() const;
        //! The round Scale handle on exactly one part that has a saved hole.
        bool isRoundScaleOfOneHoledPart() const;
        enum class RoundScaleCentre { Origin, Middle, Neither };
        RoundScaleCentre roundScaleCentreRoute(const Handle(AIS_InteractiveObject)& object, gp_Pnt& middle) const;
        // True when the part is a member of a saved group that has its own origin (with onlyMember,
        // only a group of that one part counts), or when the groups cannot be read (fail closed).
        bool inSavedGroupWithOrigin(const TDF_Label& label, bool onlyMember) const;
        void noteRoundScaleRoute();
        void finishInteraction();
        void cancelInteraction();
        //! R14F-5: something outside the touch ends a held handle drag (tool change, selection
        //! change, the app going inactive). A Move arrow or Scale handle drag that has moved is
        //! resolved as a lift (finishInteraction, every commit check still decides); the turn
        //! ring, Mirror and every other case are cancelled as before. Never re-enters a finish
        //! that is already running. true when the drag was handed to finishInteraction.
        bool settleHeldDrag();
#ifdef DEBUG
        //! Mode 0 Move, 1 Rotate, 2 uniform Scale, 3 axis Scale. Values are
        //! model-unit offsets, degrees, or scale factors; the first is start.
        //! Samples report maximum transform delta and changed-shape count.
        bool debugReplayGesture(
            Standard_Integer mode, Standard_Integer axis,
            const std::vector<Standard_Real>& values,
            std::vector<std::array<Standard_Real, 2>>& samples, bool cancel = false,
            bool physicalScale = false) noexcept;
        const std::vector<std::map<std::string, double>>& debugGestureTrace() const {
            return _debugGestureTrace;
        }
        //! R14F-5 check: the next replay stops before its lift, the handle still held,
        //! so the check can end the drag itself (a touch UIKit cancels).
        void debugSetReplayLeavesGestureHeld(bool held) noexcept { _debugReplayLeavesGestureHeld = held; }
        //! dc163dc4 review follow-up 1 check: the next replay moves the handles' centre along its X
        //! axis by this fraction of the touch-down limit (1e-7 x the part's reach), as rounding would.
        void debugSetNextReplayCentreNudge(double fractionOfLimit) noexcept { _debugNextReplayCentreNudge = fractionOfLimit; }
        //! A drawable pixel where hit detection finds this handle (mode as debugReplayGesture,
        //! axis ignored for the round Scale handle), walking out from the handles' centre on
        //! screen. Sets the replay's fixed camera first. false when no pixel finds it.
        bool debugFindHandlePixel(Standard_Integer mode, Standard_Integer axis,
                                  Standard_Integer& x, Standard_Integer& y) noexcept;
#endif
        void setManipulatorType(PrimitiveManipulatorType type);
        //! Per-editor guided placement policy; ordinary editors default to rotation.
        void setManipulatorRotationAllowed(bool allowed);
        bool manipulatorRotationAllowed() const { return _manipulatorRotationAllowed; }
		Handle(TopLoc_Datum3D) manipulatorTransform();
		gp_XYZ manipulatorPosition();
		//! The Move handles' Z arrow direction (world); +Z when no handles are attached.
		gp_XYZ manipulatorZDirection();
		//! The handles' configured side in view pixels (design system 7.2).
		float manipulatorSide() const { return _manipulatorSide; }
		//! DEBUG/UI-test evidence: where the real hit test finds each Scale handle
		//! (X, Y, Z cube, uniform sphere) as viewport fractions [x0,y0,...,x3,y3];
		//! -1 where a handle is not found. Probes MoveTo on a pixel grid round the gizmo.
		bool debugScaleHandleFractions(std::array<double, 8>& theFractions) noexcept;
		//! The last probe's view size, gizmo centre pixel and handle side (pixels).
		std::array<double, 5> debugScaleProbeFrame() const noexcept { return _debugScaleProbeFrame; }
		std::array<double, 5> _debugScaleProbeFrame{};
		//! The last probe's hits: x, y (view pixels) and handle (0..2 cube, 3 sphere).
		std::vector<std::array<int, 3>> _debugScaleProbeHits;
        
        void SelectAndAttachManipulator(Handle(AIS_InteractiveObject) toObject);
        //! Caller proves committed Object-mode authority and a current identity
        //! lease. Replaces selection and the complete gizmo group, without OCAF.
        bool replaceSelectedObjectsForBrowser(const std::vector<Handle(AIS_InteractiveObject)>& targets,
                                               bool& selectionWasTouched) noexcept;
        bool replaceSelectedObjectForBrowser(
            const Handle(AIS_InteractiveObject)& target,
            bool& selectionWasTouched) noexcept;
#ifdef DEBUG
        void debugSetBrowserSelectionFailureMode(Standard_Integer mode) noexcept {
            _debugBrowserSelectionFailureMode = mode >= 1 && mode <= 3 ? mode : 0;
        }
#endif
        const bool isManipulatorAttached() const;
        //! The move arrows as the viewer draws and picks them (may be null).
        Handle(AIS_InteractiveObject) manipulatorPresentation() const { return _manipulator; }
        //! True only from a successful raw touch start through finish/cancel.
        //! Unlike isManipulatorInteractionActive(), hover detection alone does
        //! not activate this state; mirror-plane gestures are included.
        const bool isManipulatorGestureActive() const;
        //! Legacy detected-mode state used by GL touch/tap suppression.
        const bool isManipulatorInteractionActive() const;
        //! True from a handle refused at touch-down (handleDragRefusal) until that
        //! touch lifts or is cancelled: the touch neither turns the camera nor picks.
        bool isHandleDragRefusedThisTouch() const;
        const PrimitiveManipulatorType getManipulatorType() const;

        //! Publish an already-committed authoritative transform to the
        //! selected AIS object and resynchronize any attached manipulator.
        //! Returns false so the viewer can rebuild from OCAF as a fail-safe.
        bool publishCommittedInspectorTransform(
            const Handle(AIS_Shape)& presentation,
            const gp_Trsf& transform) noexcept;

        //! Capture only supported idle presentation. A valid mirror trial set
        //! is returned as explicit owned AIS_Shape handles so the snapshot
        //! builder never enumerates the interactive context. Available with
        //! empty content is an explicit clear; Unsafe means a renderer must
        //! retain OCCT.
        PresentationOverlayCaptureStatus captureIdlePresentationOverlay(
            scene::PresentationOverlayContent& theContent,
            std::vector<Handle(AIS_Shape)>& theMirrorPreviewObjects,
            BooleanPreviewCapture& theBooleanPreview) const noexcept;
        //! Returns only the exact retained Mirror/Array/Boolean presentations
        //! that own deliberate selection-mode suspension for the current typed
        //! tool.
        //! False means callers must not preserve logical selection authority.
        Standard_Boolean captureSelectionModeSuspendedPresentations(
            std::vector<Handle(AIS_Shape)>& presentations) const noexcept;

        const bool isSelected() const;
		
		void fillSelectedState(Standard_Boolean forceActor, BooleanAction action);
		void updateDetectedState(Standard_Boolean forceActor, BooleanAction action);
		Standard_Boolean beginBoolean(BooleanAction action) noexcept;
		BooleanApplyResult applyBoolean(BooleanAction action) noexcept;
		void cancelBoolean(BooleanAction action) noexcept;
		void cancelActiveBoolean() noexcept;
		const bool canApplyBoolean() const;
		const bool hasActiveBoolean() const;
		const bool hasActiveBoolean(BooleanAction action) const;
		const bool hasUnresolvedBoolean() const;
		const bool isBooleanSelectionFrozen() const;
		BooleanPreviewState booleanPreviewState() const noexcept;
		std::uint64_t booleanPreviewGeneration() const noexcept;
		void setBooleanPreviewStateChangedCallback(
			std::function<void()> callback);
#ifdef DEBUG
		Standard_Boolean debugCycleBooleanSelection(BooleanAction action,
            const std::string& entity, bool beginEmpty) noexcept;
		Standard_Boolean debugBeginBooleanSelection(
			const std::vector<Handle(AIS_InteractiveObject)>& actors,
			const std::vector<Handle(AIS_InteractiveObject)>& subjects,
			BooleanAction action) noexcept;
		Standard_Boolean debugRecomputeBooleanPreview(
			BooleanAction action) noexcept;
		BooleanPreviewDebugState debugBooleanPreviewState() const noexcept;
		void debugSetBooleanPreviewWorkerBlocked(
			Standard_Boolean blocked) noexcept;
		void debugSetMaximumBooleanCaptureTopologyNodes(
			Standard_Size limit) noexcept;
		void debugSetMaximumBooleanResultTopologyNodes(
			Standard_Size limit) noexcept;
		void debugSetMaximumBooleanResultSolids(
			Standard_Size limit) noexcept;
		void debugSetBooleanTransactionFailureCount(
			Standard_Size count) noexcept;
		void debugSetBooleanMetadataFailurePhase(
			Standard_Size phase) noexcept;
			void debugSetBooleanAbortFailureCount(
				Standard_Size count) noexcept;
			void debugSetBooleanPostCommitInspectFailureCount(
				Standard_Size count) noexcept;
#endif
        Standard_Boolean beginLinearArray() noexcept;
        LinearArrayApplyResult applyLinearArray() noexcept;
        Standard_Boolean cancelLinearArray() noexcept;
        Standard_Boolean setLinearArrayAxis(LinearArrayAxis axis) noexcept;
        Standard_Boolean setLinearArrayCount(
            Standard_Integer count) noexcept;
        Standard_Boolean setLinearArrayRows(Standard_Integer rows) noexcept;
        Standard_Integer linearArrayRows() const noexcept;
        Standard_Integer linearArrayMaximumRows() const noexcept;
        Standard_Boolean setLinearArraySpacing(
            Standard_Real spacing) noexcept;
        LinearArrayAxis linearArrayAxis() const noexcept;
        Standard_Integer linearArrayCount() const noexcept;
        Standard_Real linearArraySpacing() const noexcept;
        Standard_Real linearArrayMetersPerUnit() const noexcept;
        std::pair<Standard_Integer, Standard_Integer>
            linearArrayCountRange() const noexcept;
        std::pair<Standard_Real, Standard_Real>
            linearArraySpacingRange() const noexcept;
        Standard_Boolean canApplyLinearArray() const noexcept;
        Standard_Boolean hasActiveLinearArray() const noexcept;
        Standard_Boolean hasUnresolvedLinearArray() const noexcept;
        LinearArrayPreviewState linearArrayPreviewState() const noexcept;
        std::uint64_t linearArrayPreviewGeneration() const noexcept;
        Standard_Boolean captureLinearArrayPreview(
            std::vector<Handle(AIS_Shape)>& previewObjects) const noexcept;
        Standard_Boolean canPublishEmptyLinearArrayPreview() const noexcept;
        void setLinearArrayPreviewStateChangedCallback(
            std::function<void()> callback);
#ifdef DEBUG
        LinearArrayPreviewDebugState
            debugLinearArrayPreviewState() const noexcept;
        void debugSetLinearArrayTransactionFailureCount(
            Standard_Size count) noexcept;
        void debugSetLinearArrayAbortFailureCount(
            Standard_Size count) noexcept;
        void debugSetLinearArrayEraseFailureCount(
            Standard_Size count) noexcept;
        void debugSetLinearArrayCommitMode(Standard_Integer mode) noexcept;
        void debugSetLinearArrayPostCommitInspectFailureCount(
            Standard_Size count) noexcept;
        void debugSetLinearArrayProfileCopyFault(Standard_Integer mode) noexcept;
        void debugSetMaximumLinearArrayTopologyNodes(
            Standard_Size limit) noexcept;
        Standard_Boolean
            debugMutateFirstLinearArraySourcePersistedTransform() noexcept;
#endif
        Standard_Boolean beginRadialArray() noexcept;
        RadialArrayApplyResult applyRadialArray() noexcept;
        Standard_Boolean cancelRadialArray() noexcept;
        Standard_Boolean setRadialArrayCount(
            Standard_Integer count) noexcept;
        Standard_Boolean setRadialArraySweepDegrees(
            Standard_Real sweepDegrees) noexcept;
        Standard_Integer radialArrayCount() const noexcept;
        Standard_Real radialArraySweepDegrees() const noexcept;
        Standard_Real radialArrayMetersPerUnit() const noexcept;
        std::pair<Standard_Integer, Standard_Integer>
            radialArrayCountRange() const noexcept;
        std::pair<Standard_Real, Standard_Real>
            radialArraySweepDegreesRange() const noexcept;
        OcctReferenceAxisReadState radialArrayReferenceAxis(
            OcctReferenceAxis& axis) const noexcept;
        std::uint64_t radialArrayReferenceAuthorityToken() const noexcept;
        Standard_Boolean convertRadialArrayReferenceAxisSpaces(
            OcctReferenceSpace pivotSpace,
            OcctReferenceSpace directionSpace,
            std::uint64_t expectedAuthorityToken,
            OcctReferenceAxis& axis) const noexcept;
        RadialArrayReferenceEditResult setRadialArrayReferenceAxis(
            const OcctReferenceAxis& axis,
            std::uint64_t expectedAuthorityToken) noexcept;
        RadialArrayReferenceEditResult resetRadialArrayReferenceAxis(
            std::uint64_t expectedAuthorityToken) noexcept;
        Standard_Boolean canApplyRadialArray() const noexcept;
        Standard_Boolean hasActiveRadialArray() const noexcept;
        Standard_Boolean hasUnresolvedRadialArray() const noexcept;
        RadialArrayPreviewState radialArrayPreviewState() const noexcept;
        std::uint64_t radialArrayPreviewGeneration() const noexcept;
        Standard_Boolean captureRadialArrayPreview(
            RadialArrayPreviewCapture& capture) const noexcept;
        Standard_Boolean canPublishEmptyRadialArrayPreview() const noexcept;
        void setRadialArrayPreviewStateChangedCallback(
            std::function<void()> callback);
#ifdef DEBUG
        RadialArrayPreviewDebugState
            debugRadialArrayPreviewState() const noexcept;
        void debugSetRadialArrayBeginOwnedCommandMismatchCount(
            Standard_Size count) noexcept;
        void debugSetRadialArrayTransactionFailureCount(
            Standard_Size count) noexcept;
        void debugSetRadialArrayAbortFailureCount(
            Standard_Size count) noexcept;
        void debugSetRadialArrayEraseFailureCount(
            Standard_Size count) noexcept;
        void debugSetRadialArrayApplyCommitMode(
            Standard_Integer mode) noexcept;
        void debugSetRadialArrayPostCommitInspectMode(
            Standard_Integer mode) noexcept;
        void debugSetRadialArrayProfileCopyFault(Standard_Integer mode) noexcept;
        void debugSetMaximumRadialArrayTopologyNodes(
            Standard_Size limit) noexcept;
        Standard_Boolean
            debugMutateRadialArraySourcePersistedTransform() noexcept;
        void debugSetRadialArrayReferenceEditCommitMode(
            Standard_Integer mode) noexcept;
#endif
        MirrorApplyResult applyMirror() noexcept;
		Standard_Boolean cancelMirror() noexcept;
		Standard_Boolean tryMirror(
			Standard_Integer axisIndex,
			bool backward) noexcept;
        //! Headless preview about a world-axis plane through normal * offset.
        //! Offset is in model units; applyMirror() owns the single history step.
        Standard_Boolean tryMirrorWorldPlane(
            Standard_Integer normalAxis, Standard_Real offsetInModelUnits) noexcept;
		//! Enter a one-tap, non-mutating planar-face detector for Mirror.
		Standard_Boolean beginMirrorPlanePicking() noexcept;
		//! Exit face picking and restore the exact selection modes captured on entry.
		Standard_Boolean cancelMirrorPlanePicking() noexcept;
		//! True only while the temporary Face detectors, every unaffected
		//! committed presentation, the suspended manipulator, and picker
		//! tolerance exactly implement the active Mirror pick ledger.
		Standard_Boolean mirrorPlanePickingAuthorityMatches() const noexcept;
		//! Consume one viewport tap while face picking is active.
		Standard_Boolean pickMirrorPlaneAt(
			Standard_Integer theX,
			Standard_Integer theY) noexcept;
		const bool isPickingMirrorPlane() const noexcept;
		const bool hasCustomMirrorPlane() const noexcept;
		const bool hasCustomMirrorPlaneState() const noexcept;
		Standard_Boolean setMirrorPlaneOffset(
			Standard_Real theOffset) noexcept;
		Standard_Real mirrorPlaneOffset() const noexcept;
		std::pair<Standard_Real, Standard_Real>
			mirrorPlaneOffsetRange() const noexcept;
		//! Remove only the custom reference/preview and retain Mirror selection mode.
		Standard_Boolean resetMirrorPlane() noexcept;
		//! Discard only transient preview geometry while retaining Mirror mode.
		//! False means owned state remains and every caller must stop transitioning.
		Standard_Boolean clearTrialMirrorObjects() noexcept;
		const bool hasTrialMirrorObjects() const;
		const bool hasUnresolvedMirrorObjects() const;
		const bool hasActiveMirror() const noexcept;
		const bool canApplyMirror() const noexcept;
		MirrorPreviewState mirrorPreviewState() const noexcept;
		std::uint64_t mirrorPreviewGeneration() const noexcept;
        //! Read-only axis-preview authority check; unlike canApplyMirror,
        //! outcome-unknown reconciliation is never admitted for camera work.
        bool canFrameMirrorPreview(std::uint64_t expectedGeneration) const noexcept;
#ifdef DEBUG
		//! Inject Duplicate recovery behavior: 0 normal, 1 false-after-close,
		//! 2 throw-after-close, 3 fail the first post-commit presentation repair.
        //! Profile faults: 4 stage authority mismatch, 5 post-stage read failure,
        //! 6 candidate identity mismatch, 7 source identity mismatch after close.
		void debugSetDuplicateCommitMode(Standard_Integer mode) noexcept;
		MirrorPreviewDebugState debugMirrorPreviewState() const noexcept;
		void debugSetMirrorTransactionFailureCount(
			Standard_Size count) noexcept;
		void debugSetMirrorAbortFailureCount(Standard_Size count) noexcept;
		void debugSetMirrorEraseFailureCount(Standard_Size count) noexcept;
		void debugSetMirrorReferenceEraseFailureCount(
			Standard_Size count) noexcept;
		void debugSetMirrorCommitMode(Standard_Integer mode) noexcept;
        void debugSetMirrorProfileCopyFault(Standard_Integer mode) noexcept;
		void debugSetMirrorPostCommitInspectFailureCount(
			Standard_Size count) noexcept;
		void debugSetMaximumMirrorTopologyNodes(
			Standard_Size limit) noexcept;
		void debugSetMaximumMirrorReferenceTopologyNodes(
			Standard_Size limit) noexcept;
		void debugSetMaximumMirrorReferenceFaces(
			Standard_Size limit) noexcept;
		Standard_Boolean
			debugMutateFirstMirrorSourcePersistedTransform() noexcept;
		//! Test the same custom-plane admission path without viewport projection.
		Standard_Boolean debugTryMirrorPlane(
			const std::string& theEntityIdentifier,
			Standard_Integer theFaceTopologyIndex,
			Standard_Real theOffset) noexcept;
#endif
		
		void setManipulator(Handle(Core3DManipulator) manipulator) {
			if (hasUnresolvedDuplicate()) { return; }
			_manipulator = manipulator;
			_manipulatorGestureActive = false;
			_manipulatorSourceLabels.clear();
		}
		void setObjectTransparent(Handle(AIS_InteractiveObject) selected, const bool on);
		void detachManipulator(bool updateViewer);

    private:
#ifdef DEBUG
        Standard_Integer _debugBrowserSelectionFailureMode = 0;
        Standard_Integer _debugSavedGroupPivotFailures = 0;
#endif
        void createManipulatorIfNeeded();
        void attachManipulator(Handle(AIS_InteractiveObject) toObject);
        enum class SavedGroupPivotResult : std::uint8_t { NotApplicable, Positioned, Failed };
        SavedGroupPivotResult positionManipulatorAtExactSavedGroupOrigin() noexcept;
		void detachManipulator(Handle(AIS_InteractiveObject) fromObject);
		enum class DuplicateDocumentState : std::uint8_t {
			None = 0,
			AllCommitted,
			OpenCommand,
			PartialOrMismatched,
			Unavailable,
		};
		DuplicateDocumentState
			inspectPendingDuplicateResults() noexcept;
		Standard_Boolean duplicateOwnedCommandIsCurrent(
			const Handle(TDocStd_Document)& document) const noexcept;
		Standard_Boolean abortOwnedDuplicateCommand() noexcept;
		Standard_Boolean finishCommittedDuplicate() noexcept;
		Standard_Boolean tryMirrorImpl(
			Standard_Integer axisIndex,
			bool backward);
		Standard_Boolean tryMirrorWorldPlaneImpl(const gp_Ax2& theWorldPlane);
		struct MirrorPlaneReferenceSnapshot;
		Standard_Boolean captureMirrorPlaneReference(
			const Handle(AIS_Shape)& thePresentation,
			const TopoDS_Face& theFace,
			MirrorPlaneReferenceSnapshot& theSnapshot) const;
		Standard_Boolean completeMirrorPlanePick(
			MirrorPlaneReferenceSnapshot&& theSnapshot,
			Standard_Real theOffset);
		Standard_Boolean customMirrorPlaneIsCurrent(
			const MirrorPlaneReferenceSnapshot& theSnapshot,
			gp_Ax2& theWorldPlane,
			Standard_Real theOffset) const;
		Standard_Boolean restoreMirrorPlanePickingModes() noexcept;
		Standard_Boolean replaceMirrorReferencePresentation(
			const MirrorPlaneReferenceSnapshot& theSnapshot,
			Standard_Real theOffset) noexcept;
		Standard_Boolean clearMirrorReferencePresentation() noexcept;
		Standard_Boolean clearCustomMirrorPlaneState() noexcept;
		Standard_Boolean mirrorSourcesAreCurrent() const noexcept;
		Standard_Boolean abortOwnedMirrorCommand() noexcept;
		MirrorApplyResult finishCommittedMirror() noexcept;
		enum class MirrorDocumentState : std::uint8_t {
			None = 0,
			AllCommitted,
			OpenCommand,
			PartialOrMismatched,
			Unavailable,
		};
		MirrorDocumentState inspectPendingMirrorResults() const noexcept;
		
		void setSelectionTransparent(Handle(AIS_InteractiveObject) selected, const bool on);
		
    private:
		Standard_ShortReal _manipulatorSide;
        struct DuplicateGroupAuthority {
            OcctSavedGroupState previous;
            OcctSavedGroupState candidate;
            bool candidateSealed = false;
        };
		struct DuplicatePendingResult {
			Handle(AIS_Shape) presentation;
			TDF_Label sourceLabel;
			TDF_Label resultLabel;
			OcctGeometryRepresentation representation =
				OcctGeometryRepresentation::Invalid;
			std::string entityIdentifier;
			std::string definitionIdentifier;
			TopoDS_Shape expectedShape;
			gp_Trsf expectedTransform;
			OcctReferenceAxisReadState expectedReferenceAxisState =
				OcctReferenceAxisReadState::Invalid;
			OcctReferenceAxis expectedReferenceAxis;
            std::optional<DuplicateGroupAuthority> groups; // owned by the first result only
            profile::Record originalProfile;
            OcctObjectNameState originalName;
            // Round 10 F11: the copy's own name ("Sight" -> "Sight 2"), set
            // only when the source has a name; absence stays absence.
            TCollection_ExtendedString copyName;
            TopoDS_Shape originalOwnerShape;
            bool originalProfileCurrent = false;
            TopoDS_Shape preparedProfileBinding;
            std::string preparedProfileIdentifier;
            std::shared_ptr<const core3d::retained_edge_treatment::Payload> preparedTreatmentCopy;
            profile::Record candidateProfile;
            bool profileCandidateSealed = false;
            bool originalEnclosureCurrent = false;
            TopoDS_Shape preparedEnclosureBinding;
            std::string preparedEnclosureIdentifier;
            enclosure::Record candidateEnclosure;
            bool enclosureCandidateSealed = false;
            std::vector<LinearArrayFaceFinish> originalFaceFinishes;
            std::vector<LinearArrayFaceFinish> expectedFaceFinishes;
            bool faceFinishesSealed = false;
            pattern_recipe_clone::Source originalSweepLoft;
            // The source keeps a standalone saved Hole; the copy is plain.
            bool sourceSavedCutCopiedPlain = false;
            pattern_recipe_clone::Prepared preparedSweepLoft;
            pattern_recipe_clone::Candidate candidateSweepLoft;
            bool sweepLoftCandidateSealed = false;
		};
		std::vector<DuplicatePendingResult> _pendingDuplicateResults;
		bool _duplicateOwnsDocumentCommand = false;
		Standard_Integer _duplicateOwnedTransaction = -1;
		Standard_Integer _duplicateOwnedDocumentTime = -1;
		Standard_Integer _duplicateOwnedMarkerValue = 0;
		std::unordered_map<const AIS_InteractiveObject*, TDF_Label>
			_manipulatorSourceLabels;
		std::vector<Handle(AIS_Shape)> _trialMirrorObjects;
		struct MirrorSourceSnapshot {
			Handle(AIS_Shape) presentation;
			TDF_Label label;
			std::string entityIdentifier;
			std::string definitionIdentifier;
			TopoDS_Shape storedShape;
			gp_Trsf transform;
			gp_Trsf bakedTransform;
            gp_Trsf resultTransform;
			OcctReferenceAxisReadState referenceAxisState =
				OcctReferenceAxisReadState::Invalid;
			OcctReferenceAxis referenceAxis;
            OcctObjectNameState profileOwner;
            Standard_Boolean profileCurrent = Standard_False;
            Standard_Size retainedProfileTopologyNodes = 0;
            double documentMetersPerUnit = 0;
            bool documentLengthUnitPresent = false;
            TopoDS_Shape preparedProfileBinding;
            std::string profileIdentifier;
            std::shared_ptr<const core3d::retained_edge_treatment::Payload>
                preparedTreatmentCopy;
            Standard_Boolean enclosureCurrent = Standard_False;
            Standard_Size retainedEnclosureTopologyNodes = 0;
            TopoDS_Shape preparedEnclosureBinding;
            std::string enclosureIdentifier;
            pattern_recipe_clone::Source sweepLoft;
            pattern_recipe_clone::Prepared preparedSweepLoft;
            // R13F-1: the source's face looks as the preview read them, and
            // the same looks on the reflected faces of the copy (both empty
            // for an unpainted part). Kept last: the snapshot is brace-built.
            std::vector<LinearArrayFaceFinish> sourceFaceFinishes;
            std::vector<LinearArrayFaceFinish> resultFaceFinishes;
		};
		struct MirrorPendingResult {
			TDF_Label label;
			std::string entityIdentifier;
			std::string definitionIdentifier;
			TopoDS_Shape expectedShape;
			gp_Trsf expectedTransform;
			OcctReferenceAxisReadState expectedReferenceAxisState =
				OcctReferenceAxisReadState::Invalid;
			OcctReferenceAxis expectedReferenceAxis;
            OcctObjectNameState expectedProfileOwner;
            Standard_Boolean expectedProfileCurrent = Standard_False;
            Standard_Boolean profileCandidateSealed = Standard_False;
            Standard_Boolean expectedEnclosureCurrent = Standard_False;
            pattern_recipe_clone::Candidate expectedSweepLoft;
            Standard_Boolean sweepLoftCandidateSealed = Standard_False;
		};
		struct MirrorPlaneReferenceSnapshot {
			Handle(TDocStd_Document) document;
			Handle(AIS_Shape) presentation;
			TDF_Label label;
			std::string entityIdentifier;
			std::string definitionIdentifier;
			OcctGeometryRepresentation representation =
				OcctGeometryRepresentation::Invalid;
			TopoDS_Shape storedShape;
			TopoDS_Face face;
			Standard_Integer faceTopologyIndex = -1;
			Standard_Size topologyNodeCount = 0;
			Standard_Size faceCount = 0;
			gp_Trsf presentationTransform;
			gp_Pnt worldOrigin;
			gp_Dir worldNormal;
			gp_Dir worldXDirection;
		};
		struct MirrorPlanePickSelectionModes {
			Handle(AIS_InteractiveObject) presentation;
			std::vector<Standard_Integer> modes;
		};
		std::vector<MirrorSourceSnapshot> _trialMirrorSources;
		std::vector<MirrorPendingResult> _pendingMirrorResults;
		core3d::retained_edge_treatment::ReplayBudget _mirrorTreatmentBudget;
		std::optional<MirrorPlaneReferenceSnapshot> _customMirrorPlane;
		std::vector<Handle(AIS_Shape)> _mirrorReferencePresentations;
		std::vector<MirrorPlanePickSelectionModes> _mirrorPlanePickModes;
		Standard_Real _mirrorPlaneOffset = 0.0;
		bool _mirrorPlanePicking = false;
		bool _trialMirrorUsesCustomPlane = false;
		bool _trialMirrorObjectsValid = false;
		bool _mirrorOwnsDocumentCommand = false;
		MirrorPreviewState _mirrorPreviewState =
			MirrorPreviewState::Unavailable;
		std::uint64_t _mirrorPreviewGeneration = 0;
		bool _manipulatorGestureActive = false;
		// Set when this touch's handle drag was refused at touch-down: the touch is
		// used up (no camera turn) until the next touch-down.
		bool _handleDragRefusedThisTouch = false;
		// The round Scale handle on one part with a saved hole was admitted at touch-down as
		// centred on the part's origin: the lift then stores exactly "same place, new scale".
		bool _roundScaleAdmittedAtOrigin = false;
		// CTO 09:10 13 Dec, option (c): the round handle on one holed part sat at the middle of
		// the part's box at touch-down; the lift stores the size about that middle.
		bool _roundScaleAboutMiddle = false;
		gp_Pnt _roundScaleMiddle;
#ifdef DEBUG
		double _debugNextReplayCentreNudge = 0.0;
#endif
#ifdef DEBUG
        bool _debugGestureTraceActive = false;
        bool _debugReplayLeavesGestureHeld = false;
        std::vector<std::map<std::string, double>> _debugGestureTrace;
        std::unordered_map<const AIS_InteractiveObject*, Standard_Integer> _debugGestureTraceIndices;
		Standard_Integer _debugDuplicateCommitMode = 0;
        Standard_Integer _debugDuplicateProfileFault = 0;
        Standard_Integer _debugDuplicateEnclosureFault = 0;
		Standard_Size _debugDuplicatePresentationRepairFailureCount = 0;
		Standard_Size _debugMirrorTransactionFailureCount = 0;
		Standard_Size _debugMirrorAbortFailureCount = 0;
		Standard_Size _debugMirrorEraseFailureCount = 0;
		Standard_Size _debugMirrorReferenceEraseFailureCount = 0;
		Standard_Integer _debugMirrorCommitMode = 0;
        Standard_Integer _debugMirrorProfileCopyFault = 0;
		Standard_Size _debugMirrorPostCommitInspectFailureCount = 0;
		Standard_Size _debugMaximumMirrorTopologyNodes = 8'192;
		Standard_Size _debugMaximumMirrorReferenceTopologyNodes = 8'192;
		Standard_Size _debugMaximumMirrorReferenceFaces = 1'024;
#endif
    };
}
#endif /* Core3dObjectInteractor_hpp */
