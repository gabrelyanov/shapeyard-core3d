//
//  Core3DViewController.h
//  Core3D
//
//  Created by Dmitriy Zadorozhnyy on 28.03.2024.
//

#import <UIKit/UIKit.h>
#import <simd/simd.h>
#import <Core3D/PrimitiveType.h>
#import <Core3D/PrimitiveSelectionType.h>
#import <Core3D/PrimitiveGizmoType.h>
#import <Core3D/UIStateChanging.h>
#import <Core3D/ExportType.h>
#import <Core3D/Core3DNativeExportOperation.h>
#import <Core3D/Core3DMeshContactOperation.h>
#import <Core3D/OrthoProjectionType.h>
#import <Core3D/Core3DMaterialController.h>
#import <Core3D/Core3DModelCapability.h>
#import <Core3D/Core3DTransformInspectorSnapshot.h>

#import <Core3D/Core3DModelingTypes.h>
#import <Core3D/Core3DEdgeTreatmentTypes.h>
#import <Core3D/Core3DEdgeTreatmentR2Types.h>
#import <Core3D/Core3DFaceSelectorTypes.h>
#import <Core3D/Core3DAgentMeasurements.h>

@class Core3DVariableFilletOwnerValues;
@class Core3DAttachmentRigOwnerObservationState;

NS_ASSUME_NONNULL_BEGIN

//! The reason the newest touch's Move or Scale handle was refused at touch-down (1 several parts and
//! one has a saved hole, 2 a one-way stretch of a swept part, 3 the round Scale handle on a holed
//! part; 0 none), and clears it. Declared here so the app calls it directly: a build without it does
//! not compile. Main thread only.
FOUNDATION_EXTERN int ShapeyardTakeHandleDragRefusal(void);
//! The newest handle-drag outcomes, "site:mMODE:sSTAGE:dDETAIL" joined by "+", or "none". Read by
//! the app's dropped-drag report. Main thread only.
FOUNDATION_EXTERN const char *ShapeyardDebugGestureDropTrace(void);

//! Native-only history witness. Providers cannot construct or serialize it.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingPlanHistory : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DGeometrySnapKind) {
    Core3DGeometrySnapKindVertex = 1,
    Core3DGeometrySnapKindEdgeMidpoint = 2,
    Core3DGeometrySnapKindEdge = 4,
    Core3DGeometrySnapKindFace = 8,
};

//! Read-only, transient evidence for the current Move sample. Indices are
//! one-based in the target's topology; never retain them across model edits.
__attribute__((objc_subclassing_restricted))
@interface Core3DGeometrySnapFeedback : NSObject
@property(nonatomic, readonly) Core3DGeometrySnapKind kind;
@property(nonatomic, copy, readonly) NSString *targetIdentifier;
@property(nonatomic, readonly) NSInteger topologyIndex;
@property(nonatomic, readonly) simd_double3 point;
@property(nonatomic, readonly) double distance;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DShellOpeningAxis) {
    Core3DShellOpeningAxisX, Core3DShellOpeningAxisY, Core3DShellOpeningAxisZ,
};
typedef NS_ENUM(NSInteger, Core3DShellOpeningSide) {
    Core3DShellOpeningSideMinimum, Core3DShellOpeningSideMaximum,
};

typedef NS_ENUM(NSInteger, Core3DAttachmentRigCarrierState) {
    Core3DAttachmentRigCarrierStateUnavailable = 0,
    Core3DAttachmentRigCarrierStateAbsent,
    Core3DAttachmentRigCarrierStatePresent,
    Core3DAttachmentRigCarrierStateCorrupt,
};

typedef NS_ENUM(NSInteger, Core3DAttachmentRigReviewState) {
    Core3DAttachmentRigReviewStateUnavailable = 0,
    Core3DAttachmentRigReviewStateCurrent,
    Core3DAttachmentRigReviewStateNeedsReview,
    Core3DAttachmentRigReviewStateStale,
    Core3DAttachmentRigReviewStateRefused,
};

//! Passive Release-safe F4 row projection. Counts are calculated from the
//! complete document carrier: jointCount is document-level and
//! carrierAttachmentCount includes every owner, so an editor for one owner can
//! preserve all other owners' records. Reading never captures an opening,
//! changes selection, starts a command, or rewrites carrier bytes.
__attribute__((objc_subclassing_restricted))
@interface Core3DAttachmentRigOwnerObservationState : NSObject
@property(nonatomic, copy, readonly) NSString *entityIdentifier;
@property(nonatomic, assign, readonly) Core3DAttachmentRigCarrierState carrierState;
@property(nonatomic, assign, readonly) Core3DAttachmentRigReviewState reviewState;
@property(nonatomic, assign, readonly) NSUInteger attachmentCount;
@property(nonatomic, assign, readonly) NSUInteger jointCount;
@property(nonatomic, assign, readonly) NSUInteger carrierAttachmentCount;
@property(nonatomic, assign, readonly) NSUInteger carrierJointCount;
@property(nonatomic, copy, readonly) NSArray<NSString *> *reviewReasons;
@property(nonatomic, assign, readonly) BOOL fullCarrierScope;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
__attribute__((objc_subclassing_restricted))
@interface Core3DShellOpeningSelector : NSObject
@property(nonatomic,readonly) Core3DShellOpeningAxis axis;
@property(nonatomic,readonly) Core3DShellOpeningSide side;
- (nullable instancetype)initWithAxis:(Core3DShellOpeningAxis)axis side:(Core3DShellOpeningSide)side;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DShellOperationState) {
    Core3DShellOperationStateCaptured,
    Core3DShellOperationStatePreparing,
    Core3DShellOperationStateReady,
    Core3DShellOperationStateCommitted,
    Core3DShellOperationStateCancelled,
    Core3DShellOperationStateRejected,
    Core3DShellOperationStateOutcomeUnknown,
    Core3DShellOperationStateRetryableFailure,
};
//! Opaque native capture, never deserialized from provider fields. Main-thread
//! only. Opening descriptors are descriptive; canonical faces stay private.
__attribute__((objc_subclassing_restricted))
@interface Core3DShellOperation : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSArray<Core3DShellOpeningSelector *> *openings;
@property(nonatomic,readonly) double thicknessMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DPushPullOperationState) {
    Core3DPushPullOperationStateCaptured,
    Core3DPushPullOperationStateReady,
    //! Zero distance: nothing was opened, the model and history are unchanged.
    Core3DPushPullOperationStateUnchanged,
    Core3DPushPullOperationStateCommitted,
    Core3DPushPullOperationStateCancelled,
    Core3DPushPullOperationStateRejected,
    Core3DPushPullOperationStateOutcomeUnknown,
    Core3DPushPullOperationStateRetryableFailure,
};
//! Opaque typed Push-pull capture (lane push-pull for lane ai). Main-thread only.
//! The face is the shared {axis, side} cap descriptor; the canonical face stays private.
__attribute__((objc_subclassing_restricted))
@interface Core3DPushPullOperation : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,strong,readonly) Core3DShellOpeningSelector *face;
@property(nonatomic,readonly) double distanceMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

#ifdef DEBUG
//! SAB-N2 fixed R1 stage boundaries. Values mirror the native controller enum.
typedef NS_ENUM(NSInteger, Core3DDebugRetainedEdgeTreatmentFaultSite) {
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterOwnerShapeWrite = 0,
    Core3DDebugRetainedEdgeTreatmentFaultSiteShapeStagedBoundary = 1,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterLoftRebind = 2,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterSourceStage = 3,
    Core3DDebugRetainedEdgeTreatmentFaultSiteProfileReader = 4,
    Core3DDebugRetainedEdgeTreatmentFaultSiteEnclosureReader = 5,
    Core3DDebugRetainedEdgeTreatmentFaultSiteLoftReader = 6,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterTreatmentAttribute = 7,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterTreatmentBinding = 8,
    Core3DDebugRetainedEdgeTreatmentFaultSitePairedReadback = 9,
    Core3DDebugRetainedEdgeTreatmentFaultSiteTreatmentReadback = 10,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterSideCapture = 11,
    Core3DDebugRetainedEdgeTreatmentFaultSiteAfterCaptureBeforePublish = 12,
};

typedef NS_ENUM(NSInteger, Core3DDebugRetainedEdgeTreatmentFaultDelivery) {
    Core3DDebugRetainedEdgeTreatmentFaultDeliveryReturnFalse = 0,
    Core3DDebugRetainedEdgeTreatmentFaultDeliveryThrowStandardFailure = 1,
};

__attribute__((objc_subclassing_restricted))
@interface Core3DDebugRetainedEdgeTreatmentFaultReceipt : NSObject
@property(nonatomic,readonly) Core3DDebugRetainedEdgeTreatmentFaultSite site;
@property(nonatomic,readonly) Core3DDebugRetainedEdgeTreatmentFaultDelivery delivery;
@property(nonatomic,readonly) NSUInteger hitCount;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
#endif

@protocol Core3DViewControllerProtocol<NSObject>

@optional
- (void)viewDidLoadFromBundle;
- (void)viewDidFailToLoadFromBundle:(Core3DAssetLoadResult)result
    NS_SWIFT_NAME(viewDidFailToLoadFromBundle(_:));

@end

//! Spin (lathe) outline, N/SPIN-TOOL-SPEC-DRAFT-20261130.md section 4. Detached
//! values: no document, history or display authority. statusName is one of
//! Accepted, TooFewPoints, TooManyPoints, BadNumber, LeftOfCentre, SamePlace,
//! SameEndHeight, TouchesCentreInside, CurveCrossesCentre, SharpCurve, TooThin,
//! CrossesItself; where is the 1-based point number a refusal is about (0: none).
__attribute__((objc_subclassing_restricted))
@interface Core3DSpinOutlineResult : NSObject
@property(nonatomic,copy,readonly) NSString *statusName;
@property(nonatomic,readonly) NSInteger where;
//! The closed line-and-arc loop to draw (nil when the points could not be expanded).
@property(nonatomic,strong,readonly,nullable) Core3DProfileCurveLoop *loop;
//! The revolve definition to create (nil unless statusName is Accepted).
@property(nonatomic,strong,readonly,nullable) Core3DProfileDefinition *definition;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! A saved part read back as the user's Spin points (out, up), corner switches
//! and pieces (0 Line, 1 Curve; one fewer than points).
__attribute__((objc_subclassing_restricted))
@interface Core3DSpinOutline : NSObject
@property(nonatomic,copy,readonly) NSArray<NSValue *> *points;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *corners;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *curves;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

@interface Core3DViewController : UIViewController {
    UIStateChanging _currentStateChanging;
    PrimitiveSelectionType _currentSelectionType;
    PrimitiveGizmoType _currentGizmoType;
    NSArray<NSNumber *> *_availableGizmoTypes;
    BOOL _isViewerSetup;
    BOOL _isPreviewMode;
    NSString *_coreInfoText;
}

//! Preview one of the six world-axis planes at the current selection bounds.
//! This synchronous UI operation changes only the transient preview; Apply
//! owns the native document command. It is not a stable-target AI adapter.
- (BOOL)previewMirrorAxis:(Core3DMirrorAxis)axis backward:(BOOL)backward
    NS_SWIFT_NAME(previewMirror(axis:backward:));

@property (nonatomic, strong, readonly) Core3DMaterialController* materialController;

@property (nonatomic, strong, nonnull) id glController NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign, readonly) PrimitiveSelectionType currentSelectionType;
@property (nonatomic, assign, readonly) PrimitiveGizmoType currentGizmoType;
@property (nonatomic, readonly) UIView* glView;

@property (nonatomic, assign) BOOL can_add NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_delete NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_duplicate NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_undo NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_redo NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_apply NS_REFINED_FOR_SWIFT;
@property (nonatomic, assign) BOOL can_apply_material NS_REFINED_FOR_SWIFT;

@property (nonatomic, assign, readonly) BOOL isEmptyOfDisplayedObjects;
@property (nonatomic, assign, readonly) NSInteger numberOfDisplayedShapes;
/// Clean view (CTO 29 Nov 16:20): YES hides the grid, the axis lines and the edge lines of unselected
/// parts on one plain mid-grey background. A view state only: never saved, exported or undone.
@property (nonatomic, assign) BOOL cleanViewLook;
#ifdef DEBUG
/// cleanon, grid, triad, outlines of the OpenGL view (empty when it is not set up).
- (NSDictionary<NSString *, NSNumber *> *)debugCleanViewState;
#endif
@property (nonatomic, assign, readonly) NSUInteger viewportRenderedFrameCount;
@property (nonatomic, assign, readonly) CGSize viewportDrawableSize;
@property (nonatomic, assign, readonly, getter=isViewportRenderLoopRunning) BOOL viewportRenderLoopRunning;
@property (nonatomic, assign, readonly) Core3DViewportRenderingAPI viewportRenderingAPI;
//! Intersection across every selected editable definition. No selection,
//! unsafe selection, or invalid representation returns None.
@property (nonatomic, assign, readonly)
    Core3DModelCapability selectedModelCapabilities;

@property (nonatomic, weak, nullable) id<Core3DViewControllerProtocol> delegate;

- (void)setPreviewMode;

//! Resolve an ordinary edit before closing. NO retains recovery and means
//! the caller must keep the editor/document alive and offer another retry.
- (BOOL)prepareOrdinaryEditForDocumentClose;
- (BOOL)hasUnresolvedOrdinaryEdit;
- (void)assetData:(void(^)(NSData *_Nullable))completion;
/// Would Home's save succeed right now? 1 yes, 0 no, -1 cannot be told now (a tool or a
/// preview is open, or the document is loading). Main thread, synchronous: the document is
/// written to a temporary file and read back through the checks opening a project runs,
/// exactly as assetData does (one shared helper). Nothing in the document changes.
- (NSInteger)documentWouldSaveProbe NS_SWIFT_NAME(documentWouldSaveProbe());
/// The committed document as file bytes, now, on the main thread (M16-2: what is applied before a
/// tool's preview opens). nil while loading, while a tool or a preview holds the document, or when
/// the document would not save.
- (NSData *_Nullable)committedDocumentDataNow NS_SWIFT_NAME(committedDocumentDataNow());
/// Check seam (Debug builds; no effect otherwise): the next `count` probes of a document that
/// does save answer 0, so a check can walk the route a refused save takes. Home's save itself
/// is not affected.
+ (void)debugSetForcedSaveProbeFailures:(NSInteger)count NS_SWIFT_NAME(debugSetForcedSaveProbeFailures(_:));
- (NSData *_Nullable)thumbData;
/// Lesson-start warm-up for the library picture (BASE-THUMB-COST, CTO 10 Dec 01:00): call once when a
/// lesson opens so the first save's picture does not pay the one-time drawing setup. Draws one
/// throw-away off-screen shot; saves nothing, shows nothing, never touches the model or Undo.
/// NO when it could not draw (the first picture then pays the setup as before).
- (BOOL)warmUpThumbnail;

// Success means accepted; terminal completion follows private cleanup.
- (Core3DAssetLoadResult)tryLoadFromBundle:(NSURL *)bundleURL
    NS_SWIFT_NAME(tryLoad(fromBundle:));
- (Core3DAssetLoadResult)tryLoadFromAssetFile:(NSURL *)URL
    expectedByteCount:(unsigned long long)count expectedSHA256:(NSString *)sha
    NS_SWIFT_NAME(tryLoad(fromAssetFile:expectedByteCount:expectedSHA256:));
- (void)viewDidChangeAssetLoadCleanupPending:(BOOL)pending
    NS_SWIFT_NAME(viewDidChangeAssetLoadCleanupPending(_:));
- (void)retryAssetLoadCleanup;
- (void)loadFromBundle:(NSURL *)bundleUrl;
//! Opens a manifest-authorized model without materializing it as NSData. Core3D
//! pins, streams, hashes, and privately stages the file before OCCT sees it.
- (void)loadFromAssetFile:(NSURL *)assetFileURL
        expectedByteCount:(unsigned long long)expectedByteCount
            expectedSHA256:(NSString *)expectedSHA256
    NS_SWIFT_NAME(load(fromAssetFile:expectedByteCount:expectedSHA256:));
- (void)saveSnapshot;
//! Lifts the engine's lower-left axis triad by `points` (0 = default corner).
- (void)setAxisTriadLiftPoints:(CGFloat)points;
/// While a tool waits for a tapped part, a tap that begins on the selected
/// part's move arrows picks the part behind them (a drag on an arrow still
/// moves the part). Off by default.
- (void)setTapsSelectThroughMoveHandles:(BOOL)enabled;
//! Opt-in geometry snapping for ordinary Move; model units, zero disables.
//! Refuses changes during an active edit. Does not alter grid preferences.
- (BOOL)setGeometrySnappingTolerance:(double)tolerance;
//! Nil outside an active snapped translation, including finish/cancel.
- (nullable Core3DGeometrySnapFeedback *)geometrySnapFeedback;
//! Synchronous main-thread notifications, object=this controller. One per
//! opt-in Move sample (including no hit), plus one after finish/cancel.
//! userInfo["feedback"] is an immutable Core3DGeometrySnapFeedback or absent;
//! userInfo["ended"] is YES only for the terminal clear. Observers may update
//! UI, but must defer model edits until after notification delivery.
@property(class, nonatomic, copy, readonly) NSNotificationName geometrySnapFeedbackDidChangeNotification;
//! Measure (sizes while dragging): [x, y, z] world metres the first dragged
//! object has moved since the active Move gesture began, snapping included.
//! Main thread, read-only; nil outside an active gesture.
- (NSArray<NSNumber *> *_Nullable)liveMoveOffsetMeters;
//! Measure: synchronous main-thread notifications, object=this controller. One per
//! Move translation step whether or not geometry snapping is on (lessons run with
//! it off), plus one after finish/cancel. userInfo["ended"] is YES only for that
//! terminal one. Read liveMoveOffsetMeters inside; never edit the model there.
@property(class, nonatomic, copy, readonly) NSNotificationName liveMoveDidChangeNotification;


//! Capture one fail-closed retained editor opening from the exact current
//! whole-object selection. Main-thread only; nil never changes model/history.
- (Core3DBoundedCurveEditingOpening *_Nullable)openBoundedCurveEditor
    NS_SWIFT_NAME(openBoundedCurveEditor());
//! Capture one fail-closed C1 creation opening for the current document. No
//! selection is required; the candidate supplies explicit construction values
//! and native code mints every durable identity. nil never changes history.
- (Core3DBoundedCurveCreationOpening *_Nullable)openBoundedCurveCreation
    NS_SWIFT_NAME(openBoundedCurveCreation());
//! Capture one fail-closed C2 spatial-sweep creation opening for the current
//! document. The complete path value is explicit and native code mints every
//! durable identity. nil never changes history.
- (Core3DSpatialSweepCreationOpening *_Nullable)openSpatialSweepCreation
    NS_SWIFT_NAME(openSpatialSweepCreation());
- (Core3DSplineProfileEditingOpening *_Nullable)beginSplineProfileCreation
    NS_SWIFT_NAME(beginSplineProfileCreation());
- (Core3DSplineProfileEditingOpening *_Nullable)openSplineProfileEditor
    NS_SWIFT_NAME(openSplineProfileEditor());
//! Row-277 C4 AI command bridge: narrow host entry points that delegate exactly
//! to beginSplineProfileCreation/openSplineProfileEditor above and return the
//! same opaque opening. The edit entry additionally refuses unless the sole
//! selected object identifier equals entityIdentifier, so the AI route can never
//! capture authority for a part other than the reviewed target. No second
//! service, no mintable token, no selection-driven mutation path.
- (Core3DSplineProfileEditingOpening *_Nullable)beginAISplineProfileCreation
    NS_SWIFT_NAME(beginAISplineProfileCreation());
- (Core3DSplineProfileEditingOpening *_Nullable)openAISplineProfileEditorForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(openAISplineProfileEditor(entityIdentifier:));
- (Core3DPatternEditingOpening *_Nullable)openPatternEditor
    NS_SWIFT_NAME(openPatternEditor());
- (Core3DPathArrayEditingOpening *_Nullable)openPathArrayEditor
    NS_SWIFT_NAME(openPathArrayEditor());
- (Core3DFeaturePatternEditingOpening *_Nullable)openFeaturePatternEditor
    NS_SWIFT_NAME(openFeaturePatternEditor());
- (Core3DGeneralLoftEditingOpening *_Nullable)openGeneralLoftEditor
    NS_SWIFT_NAME(openGeneralLoftEditor());
//! Begins an ordinary C3-N creation from explicit ordered station dictionaries.
//! Native code issues every durable identity before returning the opening.
- (Core3DGeneralLoftEditingOpening *_Nullable)beginGeneralLoftCreationWithStations:
    (NSArray<NSDictionary<NSString *, id> *> *)stations
    orderAxis:(NSArray<NSNumber *> *)orderAxis requestedName:(NSString *)requestedName
    NS_SWIFT_NAME(beginGeneralLoftCreation(stations:orderAxis:requestedName:));

//! Read-only retained-input discovery. Returns nil for absent, malformed,
//! unsupported or unqualified composite ownership; it never falls back to a
//! free-object/saved-cut editor. The returned session owns the native capture.
- (Core3DPartBooleanEditingSession *_Nullable)openPartBooleanEditorForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(openPartBooleanEditor(entityIdentifier:));
//! Passive construction-input discovery for Objects. No capture/session/history.
- (Core3DPartBooleanValues *_Nullable)partBooleanEditorValuesForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(partBooleanEditorValues(entityIdentifier:));
//! Passive per-owner F4 discovery with an explicit absent/corrupt distinction.
//! The returned value is nonnull; invalid/unavailable owners report
//! Core3DAttachmentRigCarrierStateUnavailable.
- (Core3DAttachmentRigOwnerObservationState *)attachmentRigOwnerObservationForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(attachmentRigOwnerObservation(entityIdentifier:));
//! Passive retained variable-fillet discovery for Objects. Returns an empty
//! array for every unavailable or absent case and never changes selection,
//! history or document state.
- (NSArray<Core3DVariableFilletOwnerValues *> *)variableFilletOwnerValuesForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(variableFilletOwnerValues(entityIdentifier:));

//! Deep-copy the committed model and semantic camera into renderer-neutral,
//! immutable values. Returns nil while a model transaction is open, while a
//! committed Shell result remains indeterminate, or before the native viewer
//! has finished setup. Main-thread only.
- (Core3DSceneSnapshot *_Nullable)captureSceneSnapshot;
//! Main-thread, per-view lighting for the mug lesson's authored PBR glazes.
//! No geometry/material/history writes. Disable when leaving the lesson.
//! Both native and Metal consume this through the same camera publication.
- (BOOL)setLessonLightingEnabled:(BOOL)enabled;
//! Main-thread exact single selected source, one use; no AI receipt authority.
- (Core3DPBRScalarPreparation *_Nullable)prepareScalarPBREdit:(Core3DPBRScalarEdit *)edit
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(prepareScalarPBR(edit:expected:));
- (Core3DPBRScalarResult)executeScalarPBRPreparation:(Core3DPBRScalarPreparation *)prepared
    NS_SWIFT_NAME(executeScalarPBR(_:));
- (void)cancelScalarPBRPreparation:(Core3DPBRScalarPreparation *)prepared
    NS_SWIFT_NAME(cancelScalarPBR(_:));
//! Main-thread transient colour session. Nil is an atomic admission refusal.
//! No caller in the product uses this API until native and renderer qualification.
- (Core3DColourEditSession *_Nullable)beginColourEditWithScope:(Core3DColourScope)scope
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(beginColourEdit(scope:expected:));
//! Finite sRGB only; invalid input leaves the last valid preview intact.
- (BOOL)previewColourWithRGB:(NSArray<NSNumber *> *)rgb session:(Core3DColourEditSession *)session
    NS_SWIFT_NAME(previewColour(rgb:session:));
- (Core3DPBRScalarResult)commitColourEdit:(Core3DColourEditSession *)session;
- (void)cancelColourEdit:(Core3DColourEditSession *)session;
#if DEBUG
- (BOOL)debugArmColourWriteFault:(NSInteger)site session:(Core3DColourEditSession *)session
    NS_SWIFT_NAME(debugArmColourWriteFault(_:session:));
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugColourWriteFaultReceipt:(Core3DColourEditSession *)session;
#endif
//! Presentation-only readback. Must never replace captureSceneSnapshot for
//! admission, persistence, export, thumbnails or semantic picking authority.
- (Core3DSceneSnapshot *_Nullable)captureColourPresentationSnapshot;
//! Atomically capture one current session's appearance scene, matching explicit
//! empty overlay and exact semantic selection. Nil before a preview or for any
//! stale/foreign/ended token; never falls back to an ordinary publication.
- (Core3DColourPresentation *_Nullable)captureColourPresentationForSession:(Core3DColourEditSession *)session
    NS_SWIFT_NAME(captureColourPresentation(session:));
//! Observe one native frame and its invalidation, main-thread only. The callback
//! receives a camera only after actual Draw and successful presentation; a later
//! redraw/edit/lifecycle invalidation reports nil and releases the observer.
//! Caller supplies request identity and must cancel on owner disappearance.
//! Cached frame model revisions are not geometry or edit authority.
- (BOOL)observeNativeViewportPresentation:(NSUUID *)identifier
    changed:(void (^)(Core3DSceneFrameSnapshot *_Nullable frame, CGSize drawableSize))changed
    NS_SWIFT_NAME(observeNativeViewportPresentation(_:changed:));
- (void)cancelNativeViewportPresentation:(NSUUID *)identifier;
- (BOOL)isNativeViewportPresentationCurrent:(NSUUID *)identifier;
#ifdef DEBUG
//! Read-only, opt-in C2 UI-test camera trace. Compiled out of Release.
- (void)debugRecordSpatialSweepCameraTraceEvent:(NSString *)event
    NS_SWIFT_NAME(debugRecordSpatialSweepCameraTrace(event:));
// DEBUG-only lighting diagnosis; no native geometry or persisted material mutation.
- (NSDictionary<NSString *, id> *_Nullable)debugNativeLightingState;
- (BOOL)debugSetNativeHeadlightDirectionX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugSetNativeHeadlightDirection(x:y:z:));

// Replay native orbit touch-down/zero sample/drag/return-to-origin (modes0..3).
- (BOOL)debugReplayCameraTouch:(NSInteger)mode;
- (void)debugFailNextNativeViewportDraw;
- (void)debugSkipNextNativeViewportPresentation;
//! Installs only the N1 analytic evidence record and binds this controller's
//! DEBUG qualification seam to that exact fixture/document. Public discovery
//! and opening remain disabled until the production admission flags promote.
- (NSString *_Nullable)debugInstallPartBooleanEditorFixtureOperation:
    (Core3DPartBooleanOperation)operation metersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugInstallPartBooleanEditorFixture(operation:metersPerUnit:));
//! Qualifies only the installer-owned fixture through the shared production
//! discovery/session internals. These methods never promote public availability.
- (Core3DPartBooleanValues *_Nullable)debugPartBooleanEditorValuesForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(debugPartBooleanEditorValues(entityIdentifier:));
- (Core3DPartBooleanEditingSession *_Nullable)debugOpenPartBooleanEditorForEntityIdentifier:
    (NSString *)entityIdentifier NS_SWIFT_NAME(debugOpenPartBooleanEditor(entityIdentifier:));
//! Installs a real SYCR/2/SYPB/2 shell carrier for the same production owner.
//! Public opening still requires the isolated shell activation candidate.
- (NSString *_Nullable)debugInstallShellBooleanEditorFixtureMetersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugInstallShellBooleanEditorFixture(metersPerUnit:));
//! DEBUG-only exact byte readback of the installed fixture carrier. Accepts
//! only the installer-bound viewer/document/owner/entity; with redrawBeforeRead
//! performs exactly one redrawDocument() and the installer's notifications,
//! without document mutation or history changes.
- (NSData *_Nullable)debugPartBooleanCarrierBytesForEntityIdentifier:
    (NSString *)entityIdentifier
    redrawBeforeRead:(BOOL)redrawBeforeRead
    NS_SWIFT_NAME(debugPartBooleanCarrierBytes(entityIdentifier:redrawBeforeRead:));
#endif

//! Change camera projection without changing target-plane scale or the model.
//! Returns NO when the viewer is unavailable or a modeling operation is active.
- (BOOL)setCameraOrthographic:(BOOL)orthographic
    NS_SWIFT_NAME(setCameraProjection(orthographic:));
//! Frame visible committed objects without changing geometry or undo history.
//! Selected-only framing requires Object mode and a nonempty selection.
//! Returns NO when unavailable; the previous camera is retained.
- (BOOL)frameModelWithSelectedObjectsOnly:(BOOL)selectedObjectsOnly
    NS_SWIFT_NAME(frameModel(selectedObjectsOnly:));
//! As above, fitting a finite nonempty rectangle within [0,1] x [0,1].
//! The target uses a top-left origin in the complete drawable viewport.
- (BOOL)frameModelWithSelectedObjectsOnly:(BOOL)selectedObjectsOnly
                normalizedViewportRect:(CGRect)normalizedViewportRect
    NS_SWIFT_NAME(frameModel(selectedObjectsOnly:normalizedViewportRect:));
//! As above; with fillingRect the model is zoomed until it reaches the rectangle
//! with a small margin (the user's own Frame All and Frame Selected Objects).
- (BOOL)frameModelWithSelectedObjectsOnly:(BOOL)selectedObjectsOnly
                normalizedViewportRect:(CGRect)normalizedViewportRect
                           fillingRect:(BOOL)fillingRect
    NS_SWIFT_NAME(frameModel(selectedObjectsOnly:normalizedViewportRect:fillingRect:));
//! As frameModel(selectedObjectsOnly:normalizedViewportRect:), first turning the
//! camera to look at the model from `viewFromCenter` (eye minus target) with
//! `up`. Camera only; NO (previous camera kept) for a zero, non-finite or
//! parallel pair.
- (BOOL)frameModelWithSelectedObjectsOnly:(BOOL)selectedObjectsOnly
                normalizedViewportRect:(CGRect)normalizedViewportRect
                        viewFromCenter:(simd_double3)viewFromCenter
                                    up:(simd_double3)up
    NS_SWIFT_NAME(frameModel(selectedObjectsOnly:normalizedViewportRect:viewFromCenter:up:));
//! Focus one visible model occurrence without selecting it. The expected
//! publication stream, document generation and model revision must still match.
//! Camera/selection-only changes do not invalidate this read-only request.
- (BOOL)frameObjectWithEntityIdentifier:(NSString *)entityIdentifier
                             expected:(Core3DSceneSnapshot *)expected
               normalizedViewportRect:(CGRect)normalizedViewportRect
    NS_SWIFT_NAME(frameObject(entityIdentifier:expected:normalizedViewportRect:));
//! Fit selected source objects and an exact Ready axis-mirror preview without
//! changing geometry, selection, preview generation or Undo history. Rejects
//! stale scene/camera/drawable identity and retains the old camera on failure.
//! Custom reference-plane preview framing is not admitted by this contract.
- (BOOL)frameMirrorPreviewWithExpected:(Core3DSceneSnapshot *)expected
                           generation:(uint64_t)generation
               normalizedViewportRect:(CGRect)normalizedViewportRect
    NS_SWIFT_NAME(frameMirrorPreview(expected:generation:normalizedViewportRect:));
//! Replace whole-object selection with one visible editable browser entry.
//! Requires Object mode and the same publication/document/model identity.
//! Does not move the camera or create a model-history entry.
//! Rename one supported object without changing selection or geometry.
//! The expected scene identity/revision must still match; names are not IDs.
//! Object mode only. Changes a free object's saved visibility without selecting it.
- (Core3DObjectVisibilityEditResult)setObjectVisibilityWithEntityIdentifier:(NSString *)entityIdentifier
                                                                  visible:(BOOL)visible
                                                                 expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(setObjectVisibility(entityIdentifier:visible:expected:));
- (Core3DSavedGroupEditResult)createSavedGroupWithEntityIdentifiers:(NSArray<NSString *> *)entityIdentifiers
    name:(NSString *)name expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(createSavedGroup(entityIdentifiers:name:expected:));
- (Core3DSavedGroupEditResult)renameSavedGroup:(NSString *)identifier name:(NSString *)name
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(renameSavedGroup(identifier:name:expected:));
- (Core3DSavedGroupEditResult)ungroupSavedGroup:(NSString *)identifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(ungroupSavedGroup(identifier:expected:));
- (Core3DSavedGroupEditResult)setSavedGroupVisibility:(NSString *)identifier visible:(BOOL)visible
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(setSavedGroupVisibility(identifier:visible:expected:));
- (void)setSavedGroupBaseCenterOrigin:(NSString *)identifier expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DObjectAlignmentResult))completion
    NS_SWIFT_NAME(setSavedGroupBaseCenterOrigin(identifier:expected:completion:));
- (Core3DSavedGroupEditResult)resetSavedGroupOrigin:(NSString *)identifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(resetSavedGroupOrigin(identifier:expected:));
- (BOOL)selectSavedGroup:(NSString *)identifier expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(selectSavedGroup(identifier:expected:));
//! Create an independent mesh at current tessellation; retain/hide source; one Undo.
- (Core3DMeshVertexEditSnapshot *_Nullable)prepareMeshVertexEditForEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(prepareMeshVertexEdit(entityIdentifier:expected:));
- (Core3DMeshVertexEditResult)commitMeshVertexEdit:(Core3DMeshVertexEditSnapshot *)expected
    vertexIndices:(NSArray<NSNumber *> *)vertexIndices deltaX:(double)deltaX deltaY:(double)deltaY deltaZ:(double)deltaZ
    NS_SWIFT_NAME(commitMeshVertexEdit(_:vertexIndices:deltaX:deltaY:deltaZ:));
- (Core3DMeshVertexEditSnapshot *_Nullable)prepareMeshElementEditForEntityIdentifier:(NSString *)entityIdentifier
    kind:(Core3DMeshElementKind)kind expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(prepareMeshElementEdit(entityIdentifier:kind:expected:));
- (Core3DMeshVertexEditResult)commitMeshElementEdit:(Core3DMeshVertexEditSnapshot *)expected
    elementIndices:(NSArray<NSNumber *> *)elementIndices deltaX:(double)deltaX deltaY:(double)deltaY deltaZ:(double)deltaZ
    NS_SWIFT_NAME(commitMeshElementEdit(_:elementIndices:deltaX:deltaY:deltaZ:));
- (void)cancelMeshVertexEdit:(Core3DMeshVertexEditSnapshot *)expected;
//! Grow the seed across its native connected planar region; no mutation.
- (Core3DMeshRegionExtrudeSnapshot *_Nullable)prepareMeshRegionExtrudeForEntityIdentifier:(NSString *)entityIdentifier
    seedTriangle:(NSUInteger)seedTriangle expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(prepareMeshRegionExtrude(entityIdentifier:seedTriangle:expected:));
//! Positive world-millimetre distance; consumes the native session exactly once.
- (Core3DMeshRegionExtrudeResult)commitMeshRegionExtrude:(Core3DMeshRegionExtrudeSnapshot *)expected
    distanceMM:(double)distanceMM NS_SWIFT_NAME(commitMeshRegionExtrude(_:distanceMM:));
- (void)cancelMeshRegionExtrude:(Core3DMeshRegionExtrudeSnapshot *)expected;
//! Inset the native-resolved convex planar region; preview is immutable and one-use.
- (Core3DMeshRegionInsetSnapshot *_Nullable)prepareMeshRegionInsetForEntityIdentifier:(NSString *)entityIdentifier
    seedTriangle:(NSUInteger)seedTriangle expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(prepareMeshRegionInset(entityIdentifier:seedTriangle:expected:));
//! Positive world-millimetre distance; shape and replacement partition commit atomically.
- (Core3DMeshRegionInsetResult)commitMeshRegionInset:(Core3DMeshRegionInsetSnapshot *)expected
    distanceMM:(double)distanceMM NS_SWIFT_NAME(commitMeshRegionInset(_:distanceMM:));
- (void)cancelMeshRegionInset:(Core3DMeshRegionInsetSnapshot *)expected;

//! Read-only exact self-contact diagnostic for an explicit native mesh occurrence.
//! Never changes selection or history. Completion is asynchronous on main.
- (Core3DMeshContactOperation *)checkMeshContactsForEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected completion:(Core3DMeshContactCompletion)completion
    NS_SWIFT_NAME(checkMeshContacts(entityIdentifier:expected:completion:));
//! Only the latest report issued by this owner can be current. Native source
//! coordinates, topology, placement and document lifetime are revalidated.
- (BOOL)isMeshContactReportCurrent:(Core3DMeshContactReport *)report;
//! Release the latest issued report's retained source without changing the
//! document. Foreign or superseded reports cannot release another request.
- (void)discardMeshContactReport:(Core3DMeshContactReport *)report;
//! Read-only spatial inspection of an exact current owner-issued pair.
//! Negative/out-of-range indices, stale and foreign reports are rejected.
- (nullable Core3DMeshContactInspection *)makeMeshContactInspectionForReport:
    (Core3DMeshContactReport *)report pairIndex:(NSInteger)pairIndex
    NS_SWIFT_NAME(makeMeshContactInspection(report:pairIndex:));
#if DEBUG
//! One-shot observations on main around the next real native contact request.
- (void)debugSetNextMeshContactAfterCaptureHook:(void (^_Nullable)(void))afterCapture
                           beforeDeliveryHook:(void (^_Nullable)(void))beforeDelivery
    NS_SWIFT_NAME(debugSetNextMeshContactHooks(afterCapture:beforeDelivery:));
//! One-shot asynchronous test gate before native validation/public delivery.
//! Runs on main; retain resume while waiting, then invoke from any thread.
//! Repeated resumes are ignored. No main-thread blocking or geometry injection.
- (void)debugSetNextMeshContactDeliveryGate:(void (^_Nullable)(void (^resume)(void)))gate
    NS_SWIFT_NAME(debugSetNextMeshContactDeliveryGate(_:));
#endif

- (Core3DMeshCopyResult)createSourceRetainedMeshCopyForEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(createSourceRetainedMeshCopy(entityIdentifier:expected:));
//! Repair consistent winding of one admitted selected flat mesh; one ordinary Undo.
//! Exact publication, document, model, presentation and native selection are revalidated.
- (Core3DMeshWindingRepairResult)repairMeshWindingForEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(repairMeshWinding(entityIdentifier:expected:));
//! Make solid: the one selected closed, untextured imported mesh becomes one solid in place
//! (coplanar triangles merged); one ordinary Undo returns the mesh. Open meshes are rejected.
- (Core3DMeshSolidConversionResult)makeSolidFromMeshForEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(makeSolidFromMesh(entityIdentifier:expected:));
//! Release-safe READ-ONLY agent observation of one saved solid (measure lane, CTO 15 Nov 21:50;
//! measurement-core.v1 measure_solid, method occtBRepCopy). `expected` must be the current
//! publication (publication, document generation, model and presentation revisions), else
//! status Stale. A private mesh-free copy of the retained BRep is measured: AddOptimal world
//! and local bounds in mm, adaptive analytic volume in mm3, BRepCheck validity, unique
//! topology counts (cap 8192). No selection, gizmo, document, undo/redo or render change.
//! `targetAlias`, `documentIdentifier` and the 64-hex `sourceSHA256` pin are the caller's
//! correlation values, copied into the source fence unchanged. Never nil; anything but
//! status Measured carries no values and no source.
- (Core3DAgentSolidMeasurement *)agentMeasureSolidOfEntityIdentifier:(NSString *)entityIdentifier
    targetAlias:(NSString *)targetAlias documentIdentifier:(NSString *)documentIdentifier
    sourceSHA256:(NSString *)sourceSHA256 expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(agentMeasureSolid(entityIdentifier:targetAlias:documentIdentifier:sourceSHA256:expected:));
//! Same fence and guarantees for measure_sections (method occtWholeLineIntervals): ordered
//! signed [enterMM, exitMM] material intervals of the whole line through `originMM` (world
//! mm) along `direction` (finite, nonzero; echoed as requested). [] with status Measured is
//! measured empty; a failed or ambiguous line is never [] but status Unavailable.
- (Core3DAgentLineSectionMeasurement *)agentMeasureLineSectionOfEntityIdentifier:(NSString *)entityIdentifier
    targetAlias:(NSString *)targetAlias documentIdentifier:(NSString *)documentIdentifier
    sourceSHA256:(NSString *)sourceSHA256 probeIdentifier:(NSString *)probeIdentifier
    originMM:(NSArray<NSNumber *> *)originMM direction:(NSArray<NSNumber *> *)direction
    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(agentMeasureLineSection(entityIdentifier:targetAlias:documentIdentifier:sourceSHA256:probeIdentifier:originMM:direction:expected:));
//! Same fence and guarantees for measure_distance (method occtExtremaDistance): the two
//! requested world-mm points taken onto the part (corner, else edge, else face, each within
//! 0.5 mm) and the distance between them in mm. See Core3DAgentDistanceMeasurement.
- (Core3DAgentDistanceMeasurement *)agentMeasureDistanceOfEntityIdentifier:(NSString *)entityIdentifier
    targetAlias:(NSString *)targetAlias documentIdentifier:(NSString *)documentIdentifier
    sourceSHA256:(NSString *)sourceSHA256 probeIdentifier:(NSString *)probeIdentifier
    pointAMM:(NSArray<NSNumber *> *)pointAMM pointBMM:(NSArray<NSNumber *> *)pointBMM
    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(agentMeasureDistance(entityIdentifier:targetAlias:documentIdentifier:sourceSHA256:probeIdentifier:pointAMM:pointBMM:expected:));
//! Same fence and guarantees for measure_angle (method occtPlanarAngle): the angle in degrees
//! (0...90) between the two flat faces of the part that the two world-mm points lie on.
- (Core3DAgentAngleMeasurement *)agentMeasureAngleOfEntityIdentifier:(NSString *)entityIdentifier
    targetAlias:(NSString *)targetAlias documentIdentifier:(NSString *)documentIdentifier
    sourceSHA256:(NSString *)sourceSHA256 probeIdentifier:(NSString *)probeIdentifier
    faceAPointMM:(NSArray<NSNumber *> *)faceAPointMM faceBPointMM:(NSArray<NSNumber *> *)faceBPointMM
    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(agentMeasureAngle(entityIdentifier:targetAlias:documentIdentifier:sourceSHA256:probeIdentifier:faceAPointMM:faceBPointMM:expected:));
//! Release-safe READ-ONLY identity of the live document behind `expected` (measure lane for the
//! ai lane): its persisted document ID and an opaque runtime instance token, see
//! Core3DAgentDocumentIdentity. Stale unless `expected` is the current publication. It captures
//! no planning context (a reviewed one stays current) and changes no selection, gizmo, document,
//! undo/redo or render state. Never nil.
- (Core3DAgentDocumentIdentity *)agentDocumentIdentityForExpected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(documentIdentity(expected:));
//! Generate a padded triangle atlas on one selected untextured mesh; one Undo.
- (Core3DMeshUVAtlasResult)generateTriangleUVAtlasForEntityIdentifier:(NSString *)entityIdentifier
                                                         expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(generateTriangleUVAtlas(entityIdentifier:expected:));
//! Inspect an owned v2 atlas and its saved settings without proposing regeneration.
//! Read-only under the exact selected entity and publication, including textured meshes.
- (Core3DMeshUVAtlasPreview *_Nullable)currentMeshUVAtlasPreviewForEntityIdentifier:(NSString *)entityIdentifier
                                                                    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(currentMeshUVAtlasPreview(entityIdentifier:expected:));
- (Core3DMeshUVAtlasPreview *_Nullable)previewCoherentUVAtlasForEntityIdentifier:(NSString *)entityIdentifier
                                                       resolution:(NSInteger)resolution
                                                     gutterPixels:(NSInteger)gutterPixels
                                                         expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(previewCoherentUVAtlas(entityIdentifier:resolution:gutterPixels:expected:));
//! Coherent planar charts with common texel density; regenerates untextured v1/v2.
- (Core3DMeshUVAtlasResult)generateCoherentUVAtlasForEntityIdentifier:(NSString *)entityIdentifier
                                                       resolution:(NSInteger)resolution
                                                     gutterPixels:(NSInteger)gutterPixels
                                                         expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(generateCoherentUVAtlas(entityIdentifier:resolution:gutterPixels:expected:));
- (Core3DObjectNameEditResult)renameObjectWithEntityIdentifier:(NSString *)entityIdentifier
                                                      name:(NSString *)name
                                                  expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(renameObject(entityIdentifier:name:expected:));
//! Align up to 32 selected editable objects by analytic world bounds. Ground
//! uses minimum Z = 0 and admits one object. Main-thread completion; one Undo.
- (void)alignSelectedObjectsOnAxis:(Core3DTransformInspectorAxis)axis
                           anchor:(Core3DObjectAlignmentAnchor)anchor
                         expected:(Core3DSceneSnapshot *)expected
                       completion:(void(^)(Core3DObjectAlignmentResult))completion
    NS_SWIFT_NAME(alignSelectedObjects(axis:anchor:expected:completion:));
//! Suppress pending mutation; its completion returns Cancelled after the worker
//! drains. A second measurement is Busy until then, even after cancellation.
- (void)cancelObjectAlignment;
//! Create from immutable validated values with explicit units. The declared
//! unit must match the captured native document exactly; no implicit scaling.
//! Uses the same cancellable worker and ordinary history as touch construction.
//! Creates one saved native sweep through the existing ordinary worker/history path.
- (nullable Core3DStoredSweepSnapshot *)storedSweepWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(storedSweep(entityIdentifier:expected:));
//! Opens only an exact current retained curve -> spatial-sweep owner. The
//! returned descriptor is complete but carries no authority by value.
- (nullable Core3DSpatialSweepEditorContext *)spatialSweepEditorWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(spatialSweepEditor(entityIdentifier:expected:));
//! Prepares detached, then re-reads the complete native fence before the sole
//! owned command. Unsupported descendants and stale openings refuse atomically.
- (nullable Core3DSpatialSweepEditOperation *)beginSpatialSweepEdit:(Core3DSpatialSweepEditorContext *)context
    candidate:(NSDictionary<NSString *, id> *)candidate
    completion:(void(^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(beginSpatialSweepEdit(_:candidate:completion:));
- (void)rebuildStoredSweep:(Core3DStoredSweepSnapshot *)original
    definition:(Core3DSweepDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildStoredSweep(_:definition:expected:completion:));
- (nullable Core3DCylindricalCutSnapshot *)cylindricalCutSourceWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(cylindricalCutSource(entityIdentifier:expected:));
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCut:(Core3DCylindricalCutSnapshot *)original
    definition:(Core3DCylindricalCutDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCut(_:definition:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutRadius:(Core3DCylindricalCutSnapshot *)original
    worldRadiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutRadius(_:worldRadiusMM:expected:completion:));
//! Move the part's single saved hole (first-cut record) to a new centre in the part's own frame (document units);
//! its direction, radius and identity stay and the record stays a single hole. Lists of holes use
//! beginCylindricalCutBoreCentre.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutCentre:(Core3DCylindricalCutSnapshot *)original
    localX:(double)localX localY:(double)localY localZ:(double)localZ expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutCentre(_:localX:localY:localZ:expected:completion:));
//! Move the part's single saved hole and give it a new radius in one edit (one Undo step); everything else as
//! beginCylindricalCutCentre.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutCentre:(Core3DCylindricalCutSnapshot *)original
    worldRadiusMM:(double)radius localX:(double)localX localY:(double)localY localZ:(double)localZ
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutCentre(_:worldRadiusMM:localX:localY:localZ:expected:completion:));
//! Whole-program snapshot of a retained cut: every stable bore of the complete
//! recipe. Nil for bare sources and unchanged for legacy one-bore authority.
- (nullable Core3DCylindricalCutProgramSnapshot *)cylindricalCutProgramWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(cylindricalCutProgram(entityIdentifier:expected:));
//! Append one separated same-axis through-all bore. The next persisted
//! high-water operand identifier is issued natively; first-cut APIs unchanged.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutAppendBore:(Core3DCylindricalCutProgramSnapshot *)original
    definition:(Core3DCylindricalCutDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutAppendBore(_:definition:expected:completion:));
//! Change exactly the addressed stable operand's radius inside the original
//! full recipe. Unknown identifiers and legacy payloads refuse explicitly.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutBoreRadius:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)operandIdentifier worldRadiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutBoreRadius(_:operandIdentifier:worldRadiusMM:expected:completion:));
//! Move exactly the addressed saved plain hole of a list of holes to a new centre in the part's own frame
//! (localX/Y/Z, document units); its direction and radius stay. A single-hole record is refused here: it moves
//! through beginCylindricalCutCentre and stays a single hole.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutBoreCentre:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)operandIdentifier localX:(double)localX localY:(double)localY localZ:(double)localZ
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutBoreCentre(_:operandIdentifier:localX:localY:localZ:expected:completion:));
//! Main-thread, bounded, read-only query tied to the opening program and scene.
//! A nil program explicitly reports unsupported (e.g. a bare loft).
- (Core3DRetainedFilletCandidateQuery *)retainedFilletCandidates:(nullable Core3DCylindricalCutProgramSnapshot *)original
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(retainedFilletCandidates(_:expected:));
//! Cleared to generic at admission; populated before synchronous or asynchronous completion.
@property(nonatomic,readonly) Core3DRetainedFilletOutcome lastRetainedFilletOutcome;
//! Append/edit/remove retained rounds through one ordinary history step.
- (nullable Core3DCylindricalCutOperation *)beginFilletStepAppend:(Core3DCylindricalCutProgramSnapshot *)original
    anchors:(NSArray<Core3DRetainedFilletAnchor *> *)anchors radiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion NS_SWIFT_NAME(beginFilletStepAppend(_:anchors:radiusMM:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginFilletStepRadius:(Core3DCylindricalCutProgramSnapshot *)original
    stepIdentifier:(uint64_t)identifier radiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion NS_SWIFT_NAME(beginFilletStepRadius(_:stepIdentifier:radiusMM:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginFilletStepRemoval:(Core3DCylindricalCutProgramSnapshot *)original
    stepIdentifier:(uint64_t)identifier expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion NS_SWIFT_NAME(beginFilletStepRemoval(_:stepIdentifier:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginWedgeCutAppend:(Core3DCylindricalCutProgramSnapshot *)original
    definition:(Core3DWedgeCutDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginWedgeCutAppend(_:definition:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginWedgeCutWidths:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)identifier worldHalfWidthApexMM:(double)apex worldHalfWidthMouthMM:(double)mouth
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginWedgeCutWidths(_:operandIdentifier:worldHalfWidthApexMM:worldHalfWidthMouthMM:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginWedgeCutLength:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)identifier worldLengthMM:(double)length expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginWedgeCutLength(_:operandIdentifier:worldLengthMM:expected:completion:));
//! One ring operand or one addressed ring edit, one ordinary history step.
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutAppendRing:(Core3DCylindricalCutProgramSnapshot *)original
    definition:(Core3DCylindricalCutRingDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutAppendRing(_:definition:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutRingRadius:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)identifier worldHoleRadiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutRingRadius(_:operandIdentifier:worldHoleRadiusMM:expected:completion:));
//! Descriptive admission category for the last synchronous ring/wedge refusal.
//! Never an edit permit; absent for stale authority or an unclassified failure.
@property(nonatomic,copy,readonly,nullable) NSString *lastCylindricalCutAdmissionReason;
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutRingBoltRadius:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)identifier worldBoltRadiusMM:(double)radius expected:(Core3DSceneSnapshot *)expected
    completion:(void (^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutRingBoltRadius(_:operandIdentifier:worldBoltRadiusMM:expected:completion:));
- (nullable Core3DCylindricalCutOperation *)beginCylindricalCutRingCount:(Core3DCylindricalCutProgramSnapshot *)original
    operandIdentifier:(uint32_t)identifier count:(uint32_t)count expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginCylindricalCutRingCount(_:operandIdentifier:count:expected:completion:));
//! Native source edit; no UI/AI activation. Main callback may refuse synchronously.
- (nullable Core3DSavedCutSourceOperation *)beginSavedCutSourceEdit:(Core3DCylindricalCutSnapshot *)original
    patch:(Core3DSavedCutSourcePatch *)patch expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginSavedCutSourceEdit(_:patch:expected:completion:));
//! Explicit whole-program source edit of a retained multi-bore cut: the shared
//! polygon/enclosure source dimensions change while every bore's stable ID,
//! order, raw axis/center/radius, high-water ID, identity, units, placement,
//! name and scalar material are preserved. Native lease only; no UI/touch/AI
//! catalog route. Main callback may refuse synchronously; legacy API unchanged.
- (nullable Core3DSavedCutSourceOperation *)beginSavedProgramCutSourceEdit:(Core3DCylindricalCutProgramSnapshot *)original
    patch:(Core3DSavedCutSourcePatch *)patch expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginSavedProgramCutSourceEdit(_:patch:expected:completion:));
//! Capture one fail-closed retained finishing opening from the exact current
//! whole-object selection. Main-thread only; nil never changes model/history.
- (Core3DRetainedFinishingOpening *_Nullable)openRetainedFinishingEditor
    NS_SWIFT_NAME(openRetainedFinishingEditor());
//! Capture one fail-closed retained finishing opening for a host-resolved entity
//! identifier only; the target is host-resolved, never response-supplied. Same
//! owner/lease boundary as the selection opening. Main-thread only; nil never
//! changes model/history/selection.
- (Core3DRetainedFinishingOpening *_Nullable)openRetainedFinishingOpeningForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(openRetainedFinishingOpening(entityIdentifier:));
//! One-shot, read-only E1 observation for a host-resolved retained-finishing
//! owner. The complete observation.v2 descriptor is returned only while the
//! source, resource and dependent-replay closure evidence is current and
//! canonical. Main-thread only; nil never changes model/history/selection and
//! the transient native-opening busy fence is released before return.
- (NSDictionary<NSString *, id> *_Nullable)captureRetainedFinishingObservationForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(captureRetainedFinishingObservation(entityIdentifier:));
//! Capture one fail-closed asset-atlas opening from the exact current
//! whole-object selection set of admitted retained-finishing members.
//! Main-thread only; nil never changes model/history.
- (Core3DAssetAtlasOpening *_Nullable)openAssetAtlasEditor
    NS_SWIFT_NAME(openAssetAtlasEditor());
//! Capture one fail-closed E3 face-image opening from the exact current
//! selection: a face element captures its owner entity and the picked planar
//! face's current B2 receipt; a whole-object element focuses the entity's
//! unique committed binding. Main-thread only; nil never changes
//! model/history.
- (Core3DFaceImageOpening *_Nullable)openFaceImageEditor
    NS_SWIFT_NAME(openFaceImageEditor());
//! Capture one fail-closed E3 face-image opening for a host-resolved entity
//! identifier only; the target is host-resolved, never response-supplied, and
//! a currently picked face of the same entity (if any) is captured with it.
//! Same owner/lease boundary as the selection opening. Main-thread only; nil
//! never changes model/history/selection.
- (Core3DFaceImageOpening *_Nullable)openFaceImageOpeningForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(openFaceImageOpening(entityIdentifier:));
//! E3 trusted resource adoption (278b portion 4b). The importer hands over the
//! original imported bytes and the normalized working bytes; the native side
//! rehashes both itself, validates them with the existing bounded image
//! validators and caps, derives formats/dimensions from the actual images,
//! charges the aggregate resource budget before allocation and adopts them as
//! ONE ordinary undoable command under the existing document mutation owner.
//! The returned identifier is the runtime adoption capability a Set
//! candidate's resourceIdentifier accepts. No URL, provider path, inline blob,
//! request handle or TrustedInputAssetManifest can mint it. Main-thread only.
- (void)adoptFaceImageResourceWithOriginalBytes:(NSData *)originalBytes
                                  workingBytes:(NSData *)workingBytes
                           alphaInterpretation:(NSString *)alphaInterpretation
                                    provenance:(NSData *)provenance
                                    completion:(void (^)(Core3DFaceImageResourceAdoptionResult result,
                                                         NSString *_Nullable resourceIdentifier,
                                                         NSString *detail))completion
    NS_SWIFT_NAME(adoptFaceImageResource(originalBytes:workingBytes:alphaInterpretation:provenance:completion:));
//! Typed removal of one adopted E3 face-image resource as one ordinary
//! undoable command; refused while any committed binding still references the
//! resource. Main-thread only.
- (void)removeFaceImageResourceWithIdentifier:(NSString *)resourceIdentifier
                                   completion:(void (^)(Core3DFaceImageResourceAdoptionResult result,
                                                        NSString *detail))completion
    NS_SWIFT_NAME(removeFaceImageResource(identifier:completion:));
//! Read-only readback of one adopted E3 face-image resource: identity, both
//! SHA-256 content digests, formats, dimensions, alpha interpretation and the
//! exact original and working bytes. nil when absent. Main-thread only.
- (nullable Core3DFaceImageResourceSnapshot *)faceImageResourceSnapshotForIdentifier:(NSString *)resourceIdentifier
    NS_SWIFT_NAME(faceImageResourceSnapshot(identifier:));
#if DEBUG
//! One-shot main delivery gate for real worker lifecycle qualification.
- (void)debugSetSavedCutSourceDeliveryGate:(void (^_Nullable)(void (^resume)(void)))gate
    NS_SWIFT_NAME(debugSetSavedCutSourceDeliveryGate(_:));
//! Holds the next native solid's completed geometry at its main-thread delivery boundary.
- (void)debugSetNextNativeSolidDeliveryGate:(void (^_Nullable)(void (^resume)(void)))gate
    NS_SWIFT_NAME(debugSetNextNativeSolidDeliveryGate(_:));
//! One-shot diagnostic deadline for the next admitted native solid. Main-thread only.
- (void)debugSetNextNativeSolidCompletionDeadline:(NSTimeInterval)deadline
    label:(NSString *)label
    onTimeout:(void (^_Nullable)(NSDictionary<NSString *,id> *diagnostic))observer
    NS_SWIFT_NAME(debugSetNextNativeSolidCompletionDeadline(_:label:onTimeout:));
- (void)debugClearNextNativeSolidCompletionDeadline
    NS_SWIFT_NAME(debugClearNextNativeSolidCompletionDeadline());
- (nullable NSDictionary<NSString *,id> *)debugNativeSolidCompletionDeadlineRecord
    NS_SWIFT_NAME(debugNativeSolidCompletionDeadlineRecord());
+ (NSDictionary<NSString *,NSNumber *> *)debugSavedCutSourceMMConversionProbe;
//! UI-test fixture data for one retained cylindrical solid in the requested units.
+ (NSData *_Nullable)debugRetainedFinishingFixtureAssetData:(double)metersPerUnit
    NS_SWIFT_NAME(debugRetainedFinishingFixtureAssetData(metersPerUnit:));
//! Independent DEBUG CaptureSource evidence used to prove the observation's
//! three source/resource digests and full-width source fences.
- (NSDictionary<NSString *, id> *_Nullable)debugRetainedFinishingCaptureEvidenceForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugRetainedFinishingCaptureEvidence(entityIdentifier:));
//! Bounded DEBUG-only setup for the E1 observation tests. Supported scenarios
//! are dependentPattern, stale and corrupt; setup may add one
//! history command, while the observation itself remains strictly read-only.
- (BOOL)debugConfigureRetainedFinishingObservationForEntityIdentifier:(NSString *)entityIdentifier
                                                              scenario:(NSString *)scenario
    NS_SWIFT_NAME(debugConfigureRetainedFinishingObservation(entityIdentifier:scenario:));
//! R4 E4 R7A fixture: one plain retained 100x80x10 mm rectangular source,
//! no interior bore, and one adopted caller-supplied image resource.
+ (NSData *_Nullable)debugE4RetainedCapFixtureAssetDataWithResourceBytes:
    (NSData *)resourceBytes metersPerUnit:(NSNumber *)metersPerUnit;
//! R7B variant carrying the frozen base/data/normal resources used to prove
//! all five painted output roles from the same retained carrier.
+ (NSData *_Nullable)debugE4RetainedCapRoleFixtureAssetDataWithResourceBytes:
    (NSArray<NSData *> *)resourceBytes metersPerUnit:(NSNumber *)metersPerUnit;
//! R receiver fixture: nonwhite original SYFI plus two ordered base-colour
//! layers and a distinct coverage mask on the unchanged retained cap.
+ (NSData *_Nullable)debugE4MixedOriginalReceiverFixtureAssetDataWithResourceBytes:
    (NSArray<NSData *> *)resourceBytes metersPerUnit:(NSNumber *)metersPerUnit;
//! Adds frozen five-role SYFI sources to one real member of the existing
//! persisted E2 2048/4 atlas. The sibling receives neither SYFI nor SYDL.
- (NSNumber *)debugInstallE4PaintedAtlasSourcesForEntityIdentifier:
    (NSString *)entityIdentifier resourceBytes:(NSArray<NSData *> *)resourceBytes
    NS_SWIFT_NAME(debugInstallE4PaintedAtlasSources(entityIdentifier:resourceBytes:));
//! Same five sources at a test-chosen 2048, 1024 or 512 atlas size.
- (NSNumber *)debugInstallE4PaintedAtlasSourcesForEntityIdentifier:
    (NSString *)entityIdentifier resourceBytes:(NSArray<NSData *> *)resourceBytes
    atlasResolution:(NSInteger)atlasResolution
    NS_SWIFT_NAME(debugInstallE4PaintedAtlasSources(entityIdentifier:resourceBytes:atlasResolution:));
//! Commits the production SYEB bake and returns YES only after a strict current
//! persisted read observes all five role resources and a nonzero bake proof.
- (NSNumber *)debugBakeE4PaintedAtlasForEntityIdentifier:
    (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugBakeE4PaintedAtlas(entityIdentifier:));
//! Same production bake, requiring the matching test-chosen fixture size.
- (NSNumber *)debugBakeE4PaintedAtlasForEntityIdentifier:
    (NSString *)entityIdentifier atlasResolution:(NSInteger)atlasResolution
    NS_SWIFT_NAME(debugBakeE4PaintedAtlas(entityIdentifier:atlasResolution:));
//! Read-only names from the last ordinary painted-atlas bake on this document.
//! A fresh document reports status "no bake observed" and no synthetic bake.
- (NSDictionary<NSString *, NSString *> *_Nullable)
    debugLastE4PaintedAtlasBakeObservation;
//! Installs the strict max-X two-layer/mask SYDL fixture on the saved atlas
//! member's resolved max-X receiver; every physical layer corner is proved
//! interior by the native classifier before the committed write, and the
//! strict readback requires the actual two-layer count and mask presence.
- (NSNumber *)debugInstallE4PaintedAtlasLayerForEntityIdentifier:
    (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugInstallE4PaintedAtlasLayer(entityIdentifier:));
//! Installs one strict SYDL/1 layer after resolving the carrier's +Z face
//! through production B2. Returns a boxed BOOL for selector-safe test use.
- (NSNumber *)debugInstallE4RetainedCapLayerForEntityIdentifier:
    (NSString *)entityIdentifier;
- (NSNumber *)debugInstallE4MixedOriginalReceiverForEntityIdentifier:
    (NSString *)entityIdentifier;
- (NSNumber *)debugAddE4RetainedCapSecondReceiverForEntityIdentifier:
    (NSString *)entityIdentifier;
- (void)debugBeginE4OrdinaryLedgerObservation;
- (nullable NSDictionary<NSString *,id> *)debugTakeE4OrdinaryLedgerObservation;
//! Value-only strict read/source/B2 observation; no label, handle or token.
- (nullable NSDictionary<NSString *,id> *)
    debugE4RetainedCapObservationForEntityIdentifier:
        (NSString *)entityIdentifier;
//! E4P2b1LedgerCap: validates the installed real retained-cap carrier and
//! exercises the private builder-owned operation ledger through stage views.
- (nullable NSDictionary<NSString *,id> *)
    debugE4P2b1LedgerCapForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4P2b1LedgerCap(entityIdentifier:));
//! E4P2b1LedgerAtlas2048: runs the genuine two-member final atlas with its
//! one operation plan, then denies the layout reservation before pack entry.
- (nullable NSDictionary<NSString *,id> *)
    debugE4FinalAtlasPlanForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4FinalAtlasPlan(entityIdentifier:));
//! Captures the persisted atlas with the builder-owned inherited operation,
//! measures one detached native copy per member, resolves authentic source
//! receipts to final faces, and executes one all-member production bake.
- (nullable NSDictionary<NSString *,id> *)
    debugE4PersistedAtlasCaptureLineageForEntityIdentifier:
        (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4PersistedAtlasCaptureLineage(entityIdentifier:));
//! Executes one saved-group helper transaction over real native-remeshed
//! detached members and returns only bounded value evidence.
- (NSDictionary<NSString *, id> *_Nullable)
    debugE4SavedOriginalPaintForPrivateAssetData:(NSData *)privateAssetData
    selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality
    fault:(NSString *)fault
    NS_SWIFT_NAME(debugE4SavedOriginalPaint(privateAssetData:selectedObjectsOnly:meshQuality:fault:));
- (nullable NSDictionary<NSString *,id> *)
    debugE4SavedGroupFinalResultForWholeCommittedScene:
        (Core3DSceneSnapshot *)wholeCommittedScene
        selectedObjectsOnly:
        (BOOL)selectedObjectsOnly
    NS_SWIFT_NAME(debugE4SavedGroupFinalResult(wholeCommittedScene:selectedObjectsOnly:));
//! Adds the ruled disjoint singleton saved group on the existing retained
//! third part through ordinary authoring, exact material restore and rebake.
- (NSNumber *)debugPrepareE4SavedProducerBatchVariantForEntityIdentifier:
    (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugPrepareE4SavedProducerBatchVariant(entityIdentifier:));
//! Runs both strict saved groups through one inherited aggregate plan.
- (nullable NSDictionary<NSString *,id> *)
    debugE4SavedProducerBatchForWholeCommittedScene:
        (Core3DSceneSnapshot *)wholeCommittedScene
    NS_SWIFT_NAME(debugE4SavedProducerBatch(wholeCommittedScene:));

- (nullable NSDictionary<NSString *,id> *)
    debugE4SavedAllMemberProducerForPrivateAssetData:
        (NSData *)privateAssetData
    wholeCommittedScene:(Core3DSceneSnapshot *)wholeCommittedScene
    NS_SWIFT_NAME(debugE4SavedAllMemberProducer(privateAssetData:wholeCommittedScene:));
//! Applies the ruled ordinary X placements to the three admitted free owners
//! through one normally owned document command.
- (NSNumber *)debugPositionE4SavedProducerOwners
    NS_SWIFT_NAME(debugPositionE4SavedProducerOwners());
//! Constructs the intentionally inadmissible two-component graph on a
//! disposable private reopen and observes strict entry-read refusal.
- (nullable NSDictionary<NSString *,id> *)
    debugE4SavedAssemblyRefusalForPrivateAssetData:
        (NSData *)privateAssetData
    wholeCommittedScene:(Core3DSceneSnapshot *)wholeCommittedScene
    NS_SWIFT_NAME(debugE4SavedAssemblyRefusal(privateAssetData:wholeCommittedScene:));
//! Runs the five-role 2048 kernel with its inherited operation, observes the
//! retained output after return, and denies encoder admission before allocation.
- (nullable NSDictionary<NSString *,id> *)
    debugE4PaintedKernelReservationsForEntityIdentifier:
        (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4PaintedKernelReservations(entityIdentifier:));
//! Runs the production kernel on the actual two-member final layout with
//! same-role layers that exercise concrete member/face filtering and stable
//! order. Returned samples are raw observations, never expected values.
- (nullable NSDictionary<NSString *,id> *)
    debugE4LayerCompositorApplicabilityForEntityIdentifier:
        (NSString *)entityIdentifier
        resourceBytes:(NSArray<NSData *> *)resourceBytes
        reversed:(NSNumber *)reversed
    NS_SWIFT_NAME(debugE4LayerCompositorApplicability(entityIdentifier:resourceBytes:reversed:));
//! Runs the production kernel on the actual final layout with bounded,
//! translucent and independently transformed masked layers plus a normal role.
- (nullable NSDictionary<NSString *,id> *)
    debugE4LayerCompositorCompositionForEntityIdentifier:
        (NSString *)entityIdentifier
        resourceBytes:(NSArray<NSData *> *)resourceBytes
    NS_SWIFT_NAME(debugE4LayerCompositorComposition(entityIdentifier:resourceBytes:));

- (NSNumber *)debugInstallE4XCAFSourceSlotsForEntityIdentifiers:
        (NSArray<NSString *> *)entityIdentifiers
        resourceBytes:(NSArray<NSData *> *)resourceBytes
    NS_SWIFT_NAME(debugInstallE4XCAFSourceSlots(entityIdentifiers:resourceBytes:));
- (nullable NSDictionary<NSString *,id> *)
    debugE4XCAFTypedSourceObservationForEntityIdentifier:
        (NSString *)entityIdentifier
        resourceBytes:(NSArray<NSData *> *)resourceBytes
    NS_SWIFT_NAME(debugE4XCAFTypedSourceObservation(entityIdentifier:resourceBytes:));
//! Runs the real cold-reopened ordinary receiver, observes input/output/PNG
//! ticket lifetimes, and denies the next receiver encoder reservation.
- (nullable NSDictionary<NSString *,id> *)
    debugE4ReceiverBudgetForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4ReceiverBudget(entityIdentifier:));
//! Arms real ordinary/private publication accounting. The denial mode latches
//! before install allocation and destroys the operation-owned destination.
- (void)debugBeginE4PublicationObservationDenyInstall:(BOOL)denyInstall;
- (nullable NSDictionary<NSString *,id> *)debugTakeE4PublicationObservation;
//! Arms the next genuine CapturePrivateExportDecals census. YES leaves one
//! byte less than its measured ticket; NO observes the under-limit copy.
- (void)debugArmE4BRepCensusObservationRefuseOneByteShort:
    (NSNumber *)refuseOneByteShort;
//! Exact source/predicted/detached control for distinct faces sharing one
//! plane and for two occurrences of the same face key.
- (NSDictionary<NSString *,id> *)debugE4BRepCensusCopyPrediction;
//! Constructor-authored rational/nonrational, optional mesh, stored-parameter,
//! six-axis alias and T14 matrix. The numeric bridge exposes observations only;
//! expectations remain independently authored by the test manifest.
- (NSDictionary<NSString *,id> *)
    debugE4BRepCensusKnownRepresentationForMetersPerUnit:
        (NSNumber *)metersPerUnit;
//! D778 lookup-unit fixture. False leaves the planar pcurve unstored and
//! proves typed refusal before census/copy tickets; true stores it in-fixture.
- (NSDictionary<NSString *,id> *)debugE4BRepCensusPlanarPCurveStored:
    (NSNumber *)stored;
//! D801 ordinary-scope residual: a planar Line used twice with a real closed
//! polygon-on-triangulation wrapper remains the same typed D778 refusal before
//! census-map or retained-copy ticket acquisition.
- (NSDictionary<NSString *,id> *)
    debugE4BRepCensusPlanarClosedWrapperRefusalForMetersPerUnit:
        (NSNumber *)metersPerUnit;
- (NSDictionary<NSString *,id> *)debugTakeE4BRepCensusObservation;
//! Arms the next genuine protected-capture strict-atlas-read boundary. YES
//! refuses at ProtectedAtlasRead before ReadAll/allocation entry; NO records
//! the admitted capture after its retained owners have been populated.
- (void)debugArmE4ProtectedCaptureStorageDenial:(NSNumber *)deny
    NS_SWIFT_NAME(debugArmE4ProtectedCaptureStorageDenial(_:));
- (NSDictionary<NSString *,id> *)debugTakeE4ProtectedCaptureStorageObservation
    NS_SWIFT_NAME(debugTakeE4ProtectedCaptureStorageObservation());
//! Executes the real persisted-source decoder twice: a header-derived backing
//! denial before CGImage creation and a normal byte-identical pixel pass.
- (nullable NSDictionary<NSString *,id> *)
    debugE4SourceDecodeAdmissionForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4SourceDecodeAdmission(entityIdentifier:));
//! Runs real ordinary Prepare/Commit and Currentness capture seams with a
//! reservation denial at their CaptureSources boundary.
- (nullable NSDictionary<NSString *,id> *)
    debugE4DecoderOwnerOutcomesForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4DecoderOwnerOutcomes(entityIdentifier:));
//! Runs real ordinary Prepare->Commit, Prepare->Cancel and a Commit recapture
//! reservation denial while the same operation owner retains staged backing.
- (nullable NSDictionary<NSString *,id> *)
    debugE4OrdinaryStagingForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4OrdinaryStaging(entityIdentifier:));
//! Exercises the real export capture, owner-bearing Currentness result and
//! public derivative cache miss/hit continuations, including typed denials.
- (nullable NSDictionary<NSString *,id> *)
    debugE4ExportCurrentnessForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4ExportCurrentness(entityIdentifier:));
//! Exercises changed/unchanged persistence transfer, exact canonical sizing,
//! document history and terminal operation-owner settlement.
- (nullable NSDictionary<NSString *,id> *)
    debugE4PersistenceTransferForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4PersistenceTransfer(entityIdentifier:));
//! Seeds valid padded PNG envelopes to the real aggregate limit and proves the
//! ordinary Commit refuses before any atlas/resource/bake write.
- (nullable NSDictionary<NSString *,id> *)
    debugE4PersistenceAggregateRefusalForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4PersistenceAggregateRefusal(entityIdentifier:));
//! Drives each persistence reservation denial, explicit command abort, Cancel,
//! and PB transient settlement in the executing ordinary owner context.
- (nullable NSDictionary<NSString *,id> *)
    debugE4PersistenceSettlementForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4PersistenceSettlement(entityIdentifier:));
//! Installs a real document-owned XCAF buffer texture on the ordinary atlas
//! fixture, then traces the product CaptureSources storage reservations.
- (nullable NSDictionary<NSString *,id> *)
    debugE4SourceStorageReservationsForEntityIdentifier:(NSString *)entityIdentifier
                                           resourceBytes:(NSData *)resourceBytes
    NS_SWIFT_NAME(debugE4SourceStorageReservations(entityIdentifier:resourceBytes:));
//! Arms exactly the next product source-vector capacity reservation. The
//! observation is value-only and records attempt/entry/denial counts.
- (void)debugDenyNextE4SourceVectorReservation;
- (nullable NSDictionary<NSString *,id> *)debugTakeE4SourceVectorReservationObservation;
//! Traces real SYFI/resource reads and a denial before either strict reader
//! enters its first materializing allocation.
- (nullable NSDictionary<NSString *,id> *)
    debugE4CaptureReadPreflightForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4CaptureReadPreflight(entityIdentifier:));
//! Independently drives ResolveDecalImage with a real persisted resource and
//! a ledger that denies its resource-read preflight.
- (nullable NSDictionary<NSString *,id> *)
    debugE4ResolveDecalImageReadPreflightForEntityIdentifier:
        (NSString *)entityIdentifier
    NS_SWIFT_NAME(debugE4ResolveDecalImageReadPreflight(entityIdentifier:));
//! Runs the shared FV validator against an oversized-header derivative and
//! the unchanged valid persisted bytes.
- (nullable NSDictionary<NSString *,id> *)
    debugE4FaceImageValidationForResourceBytes:(NSData *)resourceBytes
    NS_SWIFT_NAME(debugE4FaceImageValidation(resourceBytes:));
//! UI-test fixture: asset data for the frozen E2 two-part box/cylinder atlas
//! fixture in the requested unit system. nil on any failure; never mutates an
//! open document.
+ (NSData *_Nullable)debugAssetAtlasFixtureAssetData:(double)metersPerUnit
    NS_SWIFT_NAME(debugAssetAtlasFixtureAssetData(metersPerUnit:));
//! Test-chosen size; accepts exactly 2048, 1024 or 512. The existing overload
//! retains its frozen 2048/4 default. Builds directly without a resize command.
+ (NSData *_Nullable)debugAssetAtlasFixtureAssetData:(double)metersPerUnit
    atlasResolution:(NSInteger)atlasResolution
    NS_SWIFT_NAME(debugAssetAtlasFixtureAssetData(metersPerUnit:atlasResolution:));
//! Raw BRep_TEdge planar representation census for the three production-cut
//! atlas objects, including mesh and V3 reopen observations. The loft/bore row
//! also reports the first V3 line and edge representation changed by V4 reopen.
+ (NSDictionary<NSString *, id> *_Nullable)
    debugAnalyticBooleanPlanarPCurves:(double)metersPerUnit
    NS_SWIFT_NAME(debugAnalyticBooleanPlanarPCurves(metersPerUnit:));
//! DEBUG checks: the route the last Hole size took on the main thread: "ring" (a smaller through hole filled by its
//! ring), "close-and-drill", "widen" or "refused". Empty in Release builds.
+ (NSString *)debugLastHoleResizeRoute NS_SWIFT_NAME(debugLastHoleResizeRoute());
//! DEBUG checks: where a part is drawn now ([x, y, z] of its drawing's placement, scene units); a Seat preview moves
//! only this, the document keeps the part's place. nil when the part is not drawn.
- (nullable NSArray<NSNumber *> *)debugDrawnPlaceOfEntity:(NSString *)entity NS_SWIFT_NAME(debugDrawnPlace(entity:));
//! UI-test fixture: asset data for one retained box with one adopted E3 image
//! resource and one committed face-image binding in the requested unit
//! system. nil on any failure; never mutates an open document.
+ (NSData *_Nullable)debugFaceImageFixtureAssetData:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageFixtureAssetData(metersPerUnit:));
//! E3 DEBUG scenario seam (278b portion 4b): the same fixture document, but
//! the resource is adopted from caller-supplied original and working bytes
//! through the real validated adoption path (native rehash, bounded image
//! validation, derived formats/dimensions). nil on any failure.
+ (NSData *_Nullable)debugFaceImageFixtureAssetDataWithOriginalBytes:(NSData *)originalBytes
                                                       workingBytes:(NSData *)workingBytes
                                                alphaInterpretation:(NSString *)alphaInterpretation
                                                         provenance:(NSData *)provenance
                                                      metersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageFixtureAssetData(originalBytes:workingBytes:alphaInterpretation:provenance:metersPerUnit:));
//! E3 DEBUG read-only observation for one entity of the live document: the
//! FaceImageProbe document observation, the per-owner binding record readback
//! (with its canonical bytes), every durable UUID, the transform/role/
//! colorSpace/wrap fields, the real undo/redo command counts and the recovery
//! state. nil on any failure; never mutates model/history. Main-thread only.
- (nullable NSDictionary<NSString *,id> *)debugFaceImageObservationForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugFaceImageObservation(entityIdentifier:));
//! E3 DEBUG scenario-0 probe (U19 positive lifecycle): runs the real
//! adoption/bind/edit/undo/redo/save/cold-reopen/removal operations on an
//! attempt-local document and returns every measured bit independently in
//! "bits" plus the aggregate "mask" (0xff only when every bit passed).
+ (nullable NSDictionary<NSString *,id> *)debugFaceImageScenarioZeroProbe:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageScenarioZeroProbe(metersPerUnit:));
//! E3 DEBUG scenario-1 probe (U20 negative refusals): runs the real
//! stale/ambiguous/unsupported/missing-resource/no-op/cancel/abort scenarios
//! on attempt-local documents and returns every measured bit independently in
//! "bits" plus the aggregate "mask" (0xff only when every bit passed).
+ (nullable NSDictionary<NSString *,id> *)debugFaceImageScenarioOneProbe:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageScenarioOneProbe(metersPerUnit:));
//! E3 DEBUG malformed/budget fixture documents (U23), returned as data for
//! the test to open through the production open path: unknownSchema,
//! extraAttribute, trailingBytes, duplicateBindingIdentity, staleFaceUUID,
//! foreignResourceUUID, digestMismatch, crossDocumentBinding,
//! exactLimitResource, overLimitResource. nil for an unknown scenario or any
//! failure; never mutates an open document.
+ (nullable NSData *)debugFaceImageMalformedFixtureAssetData:(NSString *)scenario
                                               metersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageMalformedFixtureAssetData(scenario:metersPerUnit:));
//! E3 DEBUG U22 fixture: a retained 44x30x20 mm profile/extrusion whose pilot
//! cut is interior at 44 mm but splits the bound max-X planar side into two
//! coplanar faces when the in-plane width is edited down to 40 mm.
+ (nullable NSData *)debugFaceImageSplitMergeFixtureAssetData:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageSplitMergeFixtureAssetData(metersPerUnit:));
//! E3 DEBUG U22 fixture: the face-image fixture owner plus a second retained
//! owner and a real D2 pattern dependency record sourced from the bound
//! owner, so an unsupported Boolean/duplication propagation attempt observes
//! a real dependency record rather than a test flag.
+ (nullable NSData *)debugFaceImageUnsupportedDownstreamFixtureAssetData:(double)metersPerUnit
    NS_SWIFT_NAME(debugFaceImageUnsupportedDownstreamFixtureAssetData(metersPerUnit:));
#endif
//! Seat (CTO 14 Dec, slice 1: flat on flat). Moves `entity` so its flat face `face` lies on the flat face
//! `targetFace` of `target`, faces touching with opposed normals and `gap` (scene units) between them, the centre
//! of `face` on the world point (x, y, z) of the target face. apply NO: live preview only (no history, the part's
//! drawing moves; clearSeatPreview puts it back). apply YES: one Undo step. NO with a refusal code on failure:
//! "not-selected" (the part must be the one selected), "not-flat" (pick 1), "target-not-flat" (pick 2), "same-part", "point-off-face", "busy", "invalid".
- (BOOL)seatEntity:(NSString *)entity
              face:(uint32_t)face
        ontoEntity:(NSString *)target
              face:(uint32_t)targetFace
            pointX:(double)x y:(double)y z:(double)z
               gap:(double)gap
             apply:(BOOL)apply
           refusal:(NSString *_Nullable *_Nullable)refusal
    NS_SWIFT_NAME(seat(entity:face:onto:face:pointX:y:z:gap:apply:refusal:));
//! Puts a Seat preview back where the part was. YES when there was none or it was cleared.
- (BOOL)clearSeatPreview NS_SWIFT_NAME(clearSeatPreview());
//! Lets go of the kept round slide (Seat has ended). Safe to call at any time.
- (void)forgetSeatSlide NS_SWIFT_NAME(forgetSeatSlide());
//! Seat's first pick (CTO 15 Dec 03:05 item 6; slice 2): 1 when face `face` of `entity` is flat, 2 when it is round (a
//! cylinder: slice 2 lines its axis up), 0 when it is neither (Seat would refuse it "not-flat"), -1 when it cannot be
//! told (no such part or face, off the main thread). Reads only.
- (NSInteger)seatFaceFlatnessForEntity:(NSString *)entity face:(uint32_t)face
    NS_SWIFT_NAME(seatFaceFlatness(entity:face:));
- (nullable Core3DStoredRectangularLoftSnapshot *)storedRectangularLoftWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(storedRectangularLoft(entityIdentifier:expected:));
- (void)rebuildStoredRectangularLoft:(Core3DStoredRectangularLoftSnapshot *)original
    edit:(Core3DRectangularLoftStationEdit *)edit expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult result))completion
    NS_SWIFT_NAME(rebuildStoredRectangularLoft(_:edit:expected:completion:));
//! Same ordinary edit, with an exact-work cancellation handle. Nil means no
//! asynchronous work was admitted; completion still reports the actual refusal.
- (nullable Core3DStoredLoftEditOperation *)beginStoredRectangularLoftEdit:(Core3DStoredRectangularLoftSnapshot *)original
    edit:(Core3DRectangularLoftStationEdit *)edit expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginStoredRectangularLoftEdit(_:edit:expected:completion:));
- (void)createRectangularLoftWithDefinition:(Core3DRectangularLoftDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createRectangularLoft(definition:expected:completion:));
//! Same ordinary loft creation, with an exact-work cancellation handle. Nil
//! means no asynchronous work was admitted; completion still reports the actual
//! refusal. The handle can never execute, replace, retry or cancel a later job.
- (nullable Core3DStoredLoftEditOperation *)beginRectangularLoftCreateWithDefinition:(Core3DRectangularLoftDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginRectangularLoftCreate(definition:expected:completion:));
- (void)createSweepWithDefinition:(Core3DSweepDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createSweep(definition:expected:completion:));

- (void)createProfileWithDefinition:(Core3DProfileDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createProfile(definition:expected:completion:));
//! Create or edit the native enclosure dependency using the same worker slot,
//! cancellation and ordinary history as profile construction. Units must match
//! the document; rebuilding preserves placement and native entity identity.
- (void)createEnclosureWithDefinition:(Core3DEnclosureDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createEnclosure(definition:expected:completion:));
- (nullable Core3DStoredEnclosureSnapshot *)storedEnclosureWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(storedEnclosure(entityIdentifier:expected:));
//! Lamp S6-F3: YES when the part carries a Case record, current or not (a Split leaves it out of date). Read-only,
//! main thread, any selection mode. The Objects list names such an unnamed part "Case N".
- (BOOL)partHoldsCaseRecordWithEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(partHoldsCaseRecord(entityIdentifier:));
//! Spin walk W-e (CTO 1 Dec 10:20 item 4): YES when the part's stored outline reads back as a Spin (the same
//! test as spinOutlineOfProfile:). Read-only, main thread, any selection mode, nothing picked or changed.
//! The Objects list names such an unnamed part "Spin N" after save and reopen too.
- (BOOL)partHoldsSpinOutlineWithEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(partHoldsSpinOutline(entityIdentifier:));
- (void)rebuildStoredEnclosure:(Core3DStoredEnclosureSnapshot *)original
    definition:(Core3DEnclosureDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildStoredEnclosure(_:definition:expected:completion:));
//! Prepare passive Object/MoveRotate/Scale state for a separate planning
//! capture. Preserves model and selected targets; rejects active work, gestures,
//! modeling previews, readonly views and recovery without cancelling them.
- (BOOL)prepareForModelingPlanning NS_SWIFT_NAME(prepareForModelingPlanning());
//! One committed AI history step, with selection/detection retired before OCAF
//! publishes its synchronous change notification. Refuses previews or busy work.
//! Returns YES only for one verified ordinary Undo on the same document.
- (BOOL)undoCommittedModelingStep NS_SWIFT_NAME(undoCommittedModelingStep());
//! Failed-plan cleanup is separate from ordinary user Undo. Capture before any
//! edit, accept only known completed native commits, then dispose the exact
//! accepted suffix. Foreign, busy or changed history is refused untouched.
- (nullable Core3DModelingPlanHistory *)captureModelingPlanHistory;
- (BOOL)isModelingPlanHistoryCurrent:(Core3DModelingPlanHistory *)history;
//! Read-only check of exact current history with no user Redo to overwrite.
- (BOOL)isModelingPlanHistoryAtTip:(Core3DModelingPlanHistory *)history
    NS_SWIFT_NAME(isModelingPlanHistoryAtTip(_:));
- (BOOL)acceptModelingPlanHistory:(Core3DModelingPlanHistory *)history committedSteps:(NSInteger)steps
    NS_SWIFT_NAME(acceptModelingPlanHistory(_:committedSteps:));
- (BOOL)discardModelingPlanHistory:(Core3DModelingPlanHistory *)history;
//! Authoritative OCAF history depth used by the production AI apply path.
- (NSInteger)documentUndoCount;
//! Capture supersedes the previous unused lease. Camera changes alone remain
//! valid; any observed semantic selection/tool or native edit/history boundary
//! invalidates it, even if geometry or selection later returns to the same value.
- (nullable Core3DModelingPlanningContext *)captureModelingPlanningContext;
//! Additive plain-profile shell route. Capture is read-only and uses the exact
//! selected target and planning lease. Prepare consumes that lease once and
//! runs the existing bounded Shell preview. Poll state until Ready; Apply and
//! Cancel retain the native controller on unknown/retryable outcomes. Never
//! replay an unknown result. A retired handle cannot act on later touch work.
- (nullable Core3DShellOperation *)captureModelingShellWithOpenings:(NSArray<Core3DShellOpeningSelector *> *)openings
    context:(Core3DModelingPlanningContext *)context NS_SWIFT_NAME(captureModelingShell(openings:context:));
- (Core3DShellOperationState)prepareModelingShell:(Core3DShellOperation *)operation thicknessMM:(double)thickness
    NS_SWIFT_NAME(prepareModelingShell(_:thicknessMM:));
- (Core3DShellOperationState)modelingShellState:(Core3DShellOperation *)operation NS_SWIFT_NAME(modelingShellState(_:));
- (Core3DShellOperationState)applyModelingShell:(Core3DShellOperation *)operation NS_SWIFT_NAME(applyModelingShell(_:));
- (Core3DShellOperationState)cancelModelingShell:(Core3DShellOperation *)operation NS_SWIFT_NAME(cancelModelingShell(_:));
//! Typed Push-pull of ONE planar extremal cap of the single selected solid, chosen by
//! {axis, side} in the part's own frame. Capture is read-only under the planning lease and
//! refuses a split, ambiguous, curved, missing or stale cap (never the largest or first face).
//! Distance is along the cap's OUTWARD normal in millimetres: + pulls out, - pushes in.
//! Zero returns Unchanged with no history. Prepare shows the existing push-pull preview
//! synchronously (Ready or Rejected); Apply commits one history step; Cancel restores.
- (nullable Core3DPushPullOperation *)captureModelingPushPullWithFace:(Core3DShellOpeningSelector *)face
    context:(Core3DModelingPlanningContext *)context NS_SWIFT_NAME(captureModelingPushPull(face:context:));
- (Core3DPushPullOperationState)prepareModelingPushPull:(Core3DPushPullOperation *)operation distanceMM:(double)distance
    NS_SWIFT_NAME(prepareModelingPushPull(_:distanceMM:));
- (Core3DPushPullOperationState)modelingPushPullState:(Core3DPushPullOperation *)operation NS_SWIFT_NAME(modelingPushPullState(_:));
- (Core3DPushPullOperationState)applyModelingPushPull:(Core3DPushPullOperation *)operation NS_SWIFT_NAME(applyModelingPushPull(_:));
- (Core3DPushPullOperationState)cancelModelingPushPull:(Core3DPushPullOperation *)operation NS_SWIFT_NAME(cancelModelingPushPull(_:));
// Additive opt-in capture. Existing capture/advertised catalogs remain unchanged.
- (nullable Core3DModelingPlanningContext *)captureModelingPlanningContextIncludingSavedCutSource;
- (nullable Core3DSavedCutSourceOperation *)beginModelingSavedCutSourceEdit:(Core3DSavedCutSourcePatch *)patch
    context:(Core3DModelingPlanningContext *)context completion:(void (^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(beginModelingSavedCutSourceEdit(patch:context:completion:));
//! Composite original planning+inspector authority. No recapture after an await.
//! Public async dispatch is intentionally unavailable for this operation.
- (nullable Core3DModelingPlanningContext *)captureModelingPlacementContext;
- (nullable Core3DModelingPreparedRequest *)preparePlacementRequestWithValue:(double)value
    kind:(Core3DRigidPlacementKind)kind axis:(Core3DTransformInspectorAxis)axis
    context:(Core3DModelingPlanningContext *)context session:(Core3DModelingHostSession *)session requestID:(NSUUID *)requestID
    NS_SWIFT_NAME(preparePlacementRequest(value:kind:axis:context:session:requestID:));
//! Stage A read-only preparation; existing native lease/unit/recipe validators
//! stay authoritative. The host session must be currently installed on main.
- (nullable Core3DModelingPreparedRequest *)prepareEnclosureRequest:(Core3DEnclosureDefinition *)definition
    rebuild:(BOOL)rebuild context:(Core3DModelingPlanningContext *)context
    session:(Core3DModelingHostSession *)session requestID:(NSUUID *)requestID
    NS_SWIFT_NAME(prepareEnclosureRequest(definition:rebuild:context:session:requestID:));
- (nullable Core3DModelingPreparedRequest *)prepareProfileRequest:(Core3DProfileDefinition *)definition
    rebuild:(BOOL)rebuild context:(Core3DModelingPlanningContext *)context
    session:(Core3DModelingHostSession *)session requestID:(NSUUID *)requestID
    NS_SWIFT_NAME(prepareProfileRequest(definition:rebuild:context:session:requestID:));
//! Read-only selected-loft request. Public async execution remains unsupported.
//! The original selected recipe, unit, IDs, frame and exact effect are bound.
- (nullable Core3DModelingPreparedRequest *)prepareLoftStationRequest:(Core3DRectangularLoftStationEdit *)edit
    context:(Core3DModelingPlanningContext *)context session:(Core3DModelingHostSession *)session
    requestID:(NSUUID *)requestID NS_SWIFT_NAME(prepareLoftStationRequest(edit:context:session:requestID:));
- (nullable Core3DModelingPreparedRequest *)prepareAssemblyRequest:(NSArray<Core3DAssemblyPartDefinition *> *)parts
    context:(Core3DModelingPlanningContext *)context session:(Core3DModelingHostSession *)session
    requestID:(NSUUID *)requestID NS_SWIFT_NAME(prepareAssemblyRequest(parts:context:session:requestID:));
- (BOOL)isModelingPreparedRequestCurrent:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(isModelingPreparedRequestCurrent(_:));
- (void)stopModelingPreparedRequest:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(stopModelingPreparedRequest(_:));
//! Intentionally unavailable until durable reservation/ordinary coupling is
//! qualified. Does not consume context, reserve storage or change history.
- (Core3DModelingRequestExecutionResult)executeModelingPreparedRequest:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(executeModelingPreparedRequest(_:));
//! Main-owned async enclosure/assembly creation or exact selected-loft station rebuild.
//! Exactly one main result for a nonnull completion; other operations remain unsupported.
//! Unchanged proves only this invocation opened no command/receipt/history step.
//! First actual permanent reservation is required. No fallback or replay.
- (void)executeModelingPreparedRequest:(nullable Core3DModelingPreparedRequest *)request
    completion:(void (^)(Core3DModelingAsyncOutcome *))completion
    NS_SWIFT_NAME(executeModelingPreparedRequest(_:completion:));


- (BOOL)isModelingPlanningContextCurrent:(Core3DModelingPlanningContext *)context
    NS_SWIFT_NAME(isModelingPlanningContextCurrent(_:));
//! Row-277 variant of isModelingPlanningContextCurrent: with exactly one
//! tolerated blocker: the native opening context held by the given
//! spline-profile opening while that opening is live and owned by this same
//! viewer and document. A nil, foreign, applied or cancelled opening — and
//! every other existing blocker — still refuses with the same result.
- (BOOL)isModelingPlanningContextCurrent:(Core3DModelingPlanningContext *)context
    holdingSplineProfileOpening:(Core3DSplineProfileEditingOpening *)opening
    NS_SWIFT_NAME(isModelingPlanningContextCurrent(_:holding:));
//! Idempotently retires this exact lease. Stops only construction owned by it;
//! unrelated later touch work is never cancelled. Worker completion still drains.
- (void)retireModelingPlanningContext:(Core3DModelingPlanningContext *)context
    NS_SWIFT_NAME(retireModelingPlanningContext(_:));
//! One logical native command/Undo. Rejected includes foreign, stale, consumed,
//! malformed and unavailable authority. No automatic retry after consumption:
//! durable request receipts/crash reconciliation are not provided by this API.
- (void)createEnclosureWithDefinition:(Core3DEnclosureDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createEnclosure(definition:context:completion:));
//! Create one stored profile through existing polygon/circle/line-arc
//! Extrude/Revolve admission. Unit must exactly match the captured document;
//! no caller construction frame is admitted. Selected-profile rebuild limits
//! do not narrow this creation API. Same one-use lease/Stop/history semantics.
- (void)createProfileWithDefinition:(Core3DProfileDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createProfile(definition:context:completion:));
//! Stage a profile and its authored name in one ordinary creation command.
//! Geometry and placement are identical to the unnamed profile creator.
- (void)createProfileWithDefinition:(Core3DProfileDefinition *)definition name:(NSString *)name
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createProfile(definition:name:context:completion:));
//! Target is exclusively the selected enclosure captured by this exact lease.
//! Definition must preserve its construction frame and declared native unit.
- (void)rebuildEnclosureWithDefinition:(Core3DEnclosureDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildEnclosure(definition:context:completion:));
//! Rebuild the exact selected canonical box/cylinder profile from its original
//! planning lease. Primitive kind and plane remain unchanged; native opening
//! construction frame and authored placement are retained by ordinary history.
- (void)rebuildProfileWithDefinition:(Core3DProfileDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildProfile(definition:context:completion:));
//! Validates one station's physical dimensions against the ORIGINAL current lease.
//! nil dimensions preserve original raw bits; at least one dimension is required.
//! Returns numeric data only; does not consume the lease, build, mutate or reserve.
//! Future reserved loft execution still requires its own descriptor/effect coupling.
- (nullable Core3DRectangularLoftStationEdit *)modelingLoftStationEdit:(uint32_t)stationIdentifier
    widthMM:(nullable NSNumber *)width depthMM:(nullable NSNumber *)depth
    context:(Core3DModelingPlanningContext *)context
    NS_SWIFT_NAME(modelingLoftStationEdit(stationIdentifier:widthMM:depthMM:context:));
//! Ordinary native context operations only: no reserved request/receipt tag is implied.
- (void)createSweepWithDefinition:(Core3DSweepDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult result))completion
    NS_SWIFT_NAME(createSweep(definition:context:completion:));
- (void)rebuildSweepRadiusWithDefinition:(Core3DSweepDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult result))completion
    NS_SWIFT_NAME(rebuildSweepRadius(definition:context:completion:));
//! Detached numeric helpers only; neither acquires document or history authority.
//! Result order: trimA x/y, trimB x/y, center x/y, radius, start/sweep degrees.
+ (nullable NSArray<NSNumber *> *)sweepTangentArcFrom:(CGPoint)a corner:(CGPoint)corner
    to:(CGPoint)b radius:(double)radius NS_SWIFT_NAME(sweepTangentArc(from:corner:to:radius:));
//! Spin: the outline's status, its drawable loop and (when Accepted) the
//! revolve definition. points are CGPoint(out, up) in document units; corners
//! one BOOL per point; curves one BOOL per piece (points.count - 1).
+ (Core3DSpinOutlineResult *)spinOutlineWithPoints:(NSArray<NSValue *> *)points
    corners:(NSArray<NSNumber *> *)corners curves:(NSArray<NSNumber *> *)curves
    metersPerUnit:(double)metersPerUnit NS_SWIFT_NAME(spinOutline(points:corners:curves:metersPerUnit:));
//! Spin: a saved profile read back as points; nil when it is not a Spin part
//! (re-expanding the read-back points must give the saved loop bit for bit).
+ (nullable Core3DSpinOutline *)spinOutlineOfProfile:(Core3DProfileDefinition *)definition
    NS_SWIFT_NAME(spinOutline(ofProfile:));
//! Returns the native admission name for the complete candidate, including invalid paths.
+ (NSString *)sweepAdmissionWithPathIdentifier:(uint32_t)identifier
    vertices:(NSArray<Core3DProfileCurveVertex *> *)vertices
    segments:(NSArray<Core3DSweepPathSegment *> *)segments plane:(Core3DProfilePlane)plane
    radius:(double)radius metersPerUnit:(double)metersPerUnit constructionFrameValues:(NSArray<NSNumber *> *)frame
    NS_SWIFT_NAME(sweepAdmission(pathIdentifier:vertices:segments:plane:radius:metersPerUnit:constructionFrameValues:));
+ (NSString *)sweepAdmissionWithPathIdentifier:(uint32_t)identifier
    vertices:(NSArray<Core3DProfileCurveVertex *> *)vertices
    segments:(NSArray<Core3DSweepPathSegment *> *)segments plane:(Core3DProfilePlane)plane
    radius:(double)radius endRadius:(double)endRadius metersPerUnit:(double)metersPerUnit constructionFrameValues:(NSArray<NSNumber *> *)frame
    NS_SWIFT_NAME(sweepAdmission(pathIdentifier:vertices:segments:plane:radius:endRadius:metersPerUnit:constructionFrameValues:));
//! Fixed saved path structure with fully re-admitted geometry; one SweepRebuild.
- (void)rebuildSweepPathWithDefinition:(Core3DSweepDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult result))completion
    NS_SWIFT_NAME(rebuildSweepPath(definition:context:completion:));
//! One original planning lease; only depth/angle may differ from its exact
//! saved recipe. Delegates to the ordinary profile worker/history path.
- (void)rebuildProfileRecipeWithDefinition:(Core3DProfileDefinition *)definition
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildProfileRecipe(definition:context:completion:));
//! One flat instruction, 1–16 separate named profile solids and one Undo.
//! Existing typed profile tolerances apply in document units. No fusion or
//! nested hierarchy is inferred. Stop retires the exact planning context.
- (void)createAssemblyWithParts:(NSArray<Core3DAssemblyPartDefinition *> *)parts
    context:(Core3DModelingPlanningContext *)context
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createAssembly(parts:context:completion:));
//! Cancels any native construction kind; admission stays Busy until completion.
- (void)cancelNativeConstruction;
//! Construct one solid from 3–64 non-intersecting outline points in mm, either
//! winding, with positive depth 0.001–1,000,000 mm. One undoable creation.
- (void)createExtrudedProfileWithPoints:(NSArray<NSValue *> *)points
                                plane:(Core3DProfilePlane)plane depth:(double)depth
                             expected:(Core3DSceneSnapshot *)expected
                           completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createExtrudedProfile(points:plane:depth:expected:completion:));
//! Extrude a polygon with up to16 exact circular through-holes. Center/radius
//! arrays must have equal lengths. Holes require0.001mm minimum clearance from
//! all polygon edges and other holes; one owned cancellable creation command.
- (void)createExtrudedProfileWithPoints:(NSArray<NSValue *> *)points
                          holeCenters:(NSArray<NSValue *> *)holeCenters
                            holeRadii:(NSArray<NSNumber *> *)holeRadii
                                plane:(Core3DProfilePlane)plane depth:(double)depth
                             expected:(Core3DSceneSnapshot *)expected
                           completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createExtrudedProfile(points:holeCenters:holeRadii:plane:depth:expected:completion:));
//! Revolve a simple closed section around its plane's vertical axis at horizontal
//! coordinate zero (XY: Y axis; XZ/YZ: Z axis). All horizontal coordinates must
//! be nonnegative. Positive sweep 0.001–360 degrees; one undoable solid creation.
- (void)createRevolvedProfileWithPoints:(NSArray<NSValue *> *)points
                                plane:(Core3DProfilePlane)plane angleDegrees:(double)angleDegrees
                             expected:(Core3DSceneSnapshot *)expected
                           completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createRevolvedProfile(points:plane:angleDegrees:expected:completion:));
//! Extrude an exact circle or concentric ring in mm on an explicit work plane.
//! innerRadius zero creates a disk. Positive radii, depth and wall thickness
//! have a 0.001 mm minimum. One owned, cancellable and undoable solid creation.
- (void)createCircularProfileWithCenter:(CGPoint)center outerRadius:(double)outerRadius
                          innerRadius:(double)innerRadius plane:(Core3DProfilePlane)plane
                                depth:(double)depth expected:(Core3DSceneSnapshot *)expected
                           completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createCircularProfile(center:outerRadius:innerRadius:plane:depth:expected:completion:));
//! Revolve an exact circular/annular section into a torus or curved tube.
//! Center U is the bend radius; the full outer circle must stay at least
//! 0.001 mm to the right of the work-plane revolution axis. Angle: 0.001...360.
- (void)createRevolvedCircularProfileWithCenter:(CGPoint)center outerRadius:(double)outerRadius
                                  innerRadius:(double)innerRadius plane:(Core3DProfilePlane)plane
                                 angleDegrees:(double)angleDegrees expected:(Core3DSceneSnapshot *)expected
                                   completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(createRevolvedCircularProfile(center:outerRadius:innerRadius:plane:angleDegrees:expected:completion:));
//! Change the extrusion depth or revolution angle of the selected saved profile.
//! Lengths use the document's declared units; angles are degrees. Retains the
//! same entity, outline, holes and placement. Stale geometry bindings reject.
- (void)rebuildStoredProfileWithEntityIdentifier:(NSString *)entityIdentifier
                                     parameter:(double)parameter
                                      expected:(Core3DSceneSnapshot *)expected
                                    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildStoredProfile(entityIdentifier:parameter:expected:completion:));

- (nullable Core3DStoredProfileSnapshot *)storedProfileWithEntityIdentifier:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(storedProfile(entityIdentifier:expected:));
- (void)rebuildStoredProfile:(Core3DStoredProfileSnapshot *)original
    definition:(Core3DProfileDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildStoredProfile(_:definition:expected:completion:));
//! Submit every Profile value through the ordinary owner's native complete
//! capability, including bare sources. The exact captured shell list and shell
//! units must be carried bit-for-bit; the parameter-only entry above keeps its
//! old frame/shell/unit fence.
- (void)rebuildStoredProfileComplete:(Core3DStoredProfileSnapshot *)original
    definition:(Core3DProfileDefinition *)definition expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(rebuildStoredProfileComplete(_:definition:expected:completion:));
//! Keep the worker slot until completion; cancel at document load/close boundaries.
- (void)cancelProfileConstruction;
- (BOOL)selectObjectWithEntityIdentifier:(NSString *)entityIdentifier
                              expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(selectObject(entityIdentifier:expected:));

//! Capture the current semantic camera and revision vector without traversing
//! or copying scene geometry. Returns nil until a full snapshot has established
//! the active document. Main-thread only.
- (Core3DSceneFrameSnapshot *_Nullable)captureSceneFrameSnapshot;

//! Capture the idle move/rotate gizmo paired with the last full scene. A
//! nonnull snapshot with empty arrays explicitly clears the overlay; nil means
//! the current interaction or tool is unsafe for alternate presentation.
- (Core3DScenePresentationOverlaySnapshot *_Nullable)
    captureScenePresentationOverlay;

//! Freeze one bounded saved-recipe or unparametrized-solid placement intent against the original
//! inspector lease. Execution may still refuse stale/busy authority. Does not
//! reserve, refresh selection, mutate geometry or open history. Main only.
- (nullable Core3DRigidPlacementPreparation *)prepareRigidPlacementValue:(double)value
    kind:(Core3DRigidPlacementKind)kind axis:(Core3DTransformInspectorAxis)axis
    expected:(Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(prepareRigidPlacement(value:kind:axis:expected:));
//! One use, including stale/busy/failure. Exact native ordinary result only.
- (Core3DTransformInspectorPositionCommitResult)executeRigidPlacement:(Core3DRigidPlacementPreparation *)prepared
    NS_SWIFT_NAME(executeRigidPlacement(_:));
//! Retire only this preparation, never a newer inspector lease. Main only.
- (void)cancelRigidPlacement:(Core3DRigidPlacementPreparation *)prepared
    NS_SWIFT_NAME(cancelRigidPlacement(_:));
#if DEBUG
//! Component evidence only; no native verified receipt or retry permission.
- (BOOL)debugSetCutDisplayCoefficient:(double)coefficient pending:(BOOL)pending NS_SWIFT_NAME(debugSetCutDisplayCoefficient(_:pending:));
// DEBUG fixture dispatch only; no product Objective-C source-edit operation.
- (NSDictionary<NSString *,NSNumber *> *)debugSavedCutSourceViewerQualification:(Core3DCylindricalCutSnapshot *)original
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(debugSavedCutSourceViewerQualification(_:expected:));
- (NSDictionary<NSString *,id> *)debugSavedCutSourceFixtureEdit:(NSInteger)fixture valueMM:(double)valueMM depthMM:(double)depthMM
    original:(Core3DCylindricalCutSnapshot *)original expected:(Core3DSceneSnapshot *)expected
    cancelPoint:(NSInteger)cancelPoint beforeCommit:(nullable void (^)(void))beforeCommit
    NS_SWIFT_NAME(debugSavedCutSourceFixtureEdit(_:valueMM:depthMM:original:expected:cancelPoint:beforeCommit:));
- (NSDictionary<NSString *,NSNumber *> *)debugSavedCutBracketGeometry:(NSString *)entity lengthMM:(double)lengthMM depthMM:(double)depthMM
    NS_SWIFT_NAME(debugSavedCutBracketGeometry(_:lengthMM:depthMM:));
- (NSDictionary<NSString *,id> *)debugSavedCutSourceEnclosureWidth:(double)widthMM
    original:(Core3DCylindricalCutSnapshot *)original expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(debugSavedCutSourceEnclosureWidth(_:original:expected:));
- (NSDictionary<NSString *,NSNumber *> *)debugSavedCutEnclosureGeometry:(NSString *)entity widthMM:(double)widthMM
    NS_SWIFT_NAME(debugSavedCutEnclosureGeometry(_:widthMM:));
- (nullable NSDictionary<NSString *,id> *)debugCylindricalCutEvidence:(NSString *)entity NS_SWIFT_NAME(debugCylindricalCutEvidence(_:));
//! Read-only whole-program observation: complete recipe bytes, stable bore
//! values and independent geometry evidence. No edit or selection authority.
- (nullable NSDictionary<NSString *,id> *)debugCylindricalCutProgramEvidence:(NSString *)entity NS_SWIFT_NAME(debugCylindricalCutProgramEvidence(_:));
//! Bounded DEBUG read-only observation of the ACTUAL BRep cylindrical hole
//! faces: kernel-measured axis/location/radius/trim extents/orientation plus
//! topology validity, independent of any stored recipe value; the production
//! program matcher is not called. Refuses with an open or unresolved command.
//! No selection or edit authority is acquired or altered.
- (nullable NSDictionary<NSString *,id> *)debugCylindricalCutHoleFaces:(NSString *)entity NS_SWIFT_NAME(debugCylindricalCutHoleFaces(_:));
+ (NSDictionary<NSString *,NSNumber *> *)debugCylindricalCutSimilarityProbe;
+ (NSDictionary<NSString *,NSNumber *> *)debugNativeDocumentSessionLifecycleProbe;
- (NSDictionary<NSString *,NSNumber *> *)debugCutSceneGuardMutation:(NSInteger)mode target:(NSString *)target sibling:(NSString *)sibling;
- (nullable NSDictionary *)debugRigidPlacementEvidence:(NSString *)entity
    NS_SWIFT_NAME(debugRigidPlacementEvidence(_:));
- (nullable NSDictionary *)debugRigidPlacementAdmissionProbe
    NS_SWIFT_NAME(debugRigidPlacementAdmissionProbe());
//! Bounded DEBUG read-only kernel evidence for the ACTUAL retained BRep of one
//! saved entity: BRepCheck validity, unique topology counts, exact analytic
//! world bounds (AddOptimal, no triangulation, no shape tolerance) and
//! analytic world volume, composed with the persisted transform exactly as
//! production object-alignment measurement does. Ordinary capture only parses
//! stored recipe records; it never checks recipe currency, so a stale recipe
//! (e.g. a filleted seat) stays observable. Refuses off-main, busy, open or
//! unresolved edit, invalid unit, non-BRep or excessive topology with nil.
//! DEBUG builds only (-1 otherwise): how many edges of the part lie between two faces that look
//! different (LookBorderEdgesOfPart, the user's colour lines Hole size must keep).
- (NSInteger)debugLookBorderEdgeCount:(NSString *)entity NS_SWIFT_NAME(debugLookBorderEdgeCount(_:));
- (nullable NSDictionary<NSString *,id> *)debugNativeSolidEvidence:(NSString *)entity
    NS_SWIFT_NAME(debugNativeSolidEvidence(_:));
//! DEBUG probe (base lane, lamp Width Undo 10->14): remembers the face TShapes of every
//! part now in the document; returns how many were remembered. Read-only on the model.
- (NSInteger)debugRememberDocumentFaceShapes
    NS_SWIFT_NAME(debugRememberDocumentFaceShapes());
//! DEBUG probe: "remembered=<n> checked=<k> | document=<m> checked=<j>": the Checked bit
//! of the faces remembered above (also when they are only held by history now) and of
//! the faces in the document now. Read-only.
- (NSString *)debugFaceCheckedBitsSummary
    NS_SWIFT_NAME(debugFaceCheckedBitsSummary());
//! DEBUG probe (CTO 19 Nov 03:25, option A): redraws every displayed part once and
//! returns @{faces, remeshed, displayed}: how many document faces there are and how
//! many of them got a new surface mesh from that redraw. Changes no recipe.
- (NSDictionary<NSString *, NSNumber *> *)debugRedisplayAllPartsCountingRemeshedFaces
    NS_SWIFT_NAME(debugRedisplayAllPartsCountingRemeshedFaces());
//! DEBUG probe (Fable 19 Nov F3, after build 8): does every face's current mesh fit its
//! geometry? For each document face with a mesh, the box of its mesh nodes is compared with
//! the exact box of the face (no mesh used): nodes may not leave it by more than the face
//! tolerance, and may fall short of it by at most the mesh's own deflection plus tolerance.
//! Returns @{faces, meshed, misfit, worstExcess}. `shift` > 0 evaluates every mesh as if it
//! were moved that far along X (no mesh is changed): it proves the comparison sees a stale mesh.
- (NSDictionary<NSString *, NSNumber *> *)debugDisplayMeshFitsGeometryWithShift:(double)shift
    NS_SWIFT_NAME(debugDisplayMeshFitsGeometry(shift:));
//! B2-only values/observation seam. `expected` is an independently authored
//! complete Profile value; the real entity is detached and observed separately.
//! No accessibility attribute, witness, edit authority or matcher success is
//! returned before B3.
- (nullable NSDictionary<NSString *,id> *)debugB2cProfileSourceCorrespondenceEvidence:
    (NSString *)entityIdentifier expected:(Core3DProfileDefinition *)expected
    NS_SWIFT_NAME(debugB2cProfileSourceCorrespondenceEvidence(entityIdentifier:expected:));
//! Signed enter/exit distances in mm along the normalized world direction from
//! originMM. Ordered material intervals on the whole line (not a ray); [] means
//! no material. Selection independent. Same admission/placement as the solid
//! observer. nil for unknown entity, nonfinite/zero input, ambiguous boundary,
//! non-solid geometry or excessive work (8192 nodes, 4096 hits, 64 intervals).
- (nullable NSArray<NSArray<NSNumber *> *> *)debugNativeSolidIntervals:(NSString *)entity
    originMM:(NSArray<NSNumber *> *)originMM direction:(NSArray<NSNumber *> *)direction
    NS_SWIFT_NAME(debugNativeSolidIntervals(_:originMM:direction:));
//! Additive exact-boundary observer. Returns the one-sided material limit of
//! L(t) + epsilon * approachDirection as positive epsilon tends to zero,
//! without moving L itself. Both directions must be finite/nonzero and the
//! approach must be transverse to L. Distances and normalization are in mm,
//! as above. [] is a measured empty section; nil means the boundary support,
//! input, solid or bounded work could not be resolved safely.
- (nullable NSArray<NSArray<NSNumber *> *> *)debugNativeSolidBoundaryIntervals:(NSString *)entity
    originMM:(NSArray<NSNumber *> *)originMM direction:(NSArray<NSNumber *> *)direction
    approachDirection:(NSArray<NSNumber *> *)approachDirection
    NS_SWIFT_NAME(debugNativeSolidBoundaryIntervals(_:originMM:direction:approachDirection:));
//! Detached bounded controls for boundary-only pathologies that cannot be
//! admitted into a document. No document, selection or history is touched.
+ (NSDictionary<NSString *,NSNumber *> *)debugNativeSolidBoundaryAdmissionProbe;
#endif

//! Capture authoritative single-selection transform values. Main-thread only.
//! A BRep cache miss returns Measuring immediately and retains `completion`
//! for one terminal main-thread callback. Every other immediate state is
//! terminal and never invokes the optional block. A newer request or explicit
//! cancellation suppresses an older callback.
- (Core3DTransformInspectorSnapshot *)
    requestTransformInspectorSnapshotWithCompletion:
        (Core3DTransformInspectorCompletion _Nullable)completion
    NS_SWIFT_NAME(requestTransformInspectorSnapshot(completion:));

//! Invalidate the current inspector request and suppress its callback.
//! Already-running exact bounds work may finish privately and seed the cache.
- (void)cancelTransformInspectorSnapshotRequest
    NS_SWIFT_NAME(cancelTransformInspectorSnapshotRequest());

//! K25: hand back the By numbers angles a person typed for the snapshot's part
//! in an earlier session (the app keeps them with the project). YES only when
//! they make exactly the snapshot's turn; the next snapshot then shows and edits
//! from them while the part's stored turn stays that turn. Presentation only:
//! no document, history or file change. Main-thread only.
- (BOOL)restoreTransformInspectorDisplayedRotation:(simd_double3)degrees
    forSnapshot:(Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(restoreTransformInspectorDisplayedRotation(_:for:));

//! Measure tool: the shortest distance between the selected edges or faces,
//! in raw model units, world space. A full-circle edge (a hole rim) counts as
//! its centre point. Main-thread only, read-only (no document, selection or
//! history change). Nil when the viewer is unavailable. Otherwise keys:
//! "selectedCount" (number of selected edges/faces; objects are not counted)
//! and "metersPerUnit" (the document length unit) and, only when exactly two are selected and the distance is defined,
//! "distance", "ax","ay","az" and "bx","by","bz" (the two closest points),
//! plus "midPixelX","midPixelY" (their midpoint in drawable pixels, origin top
//! left) and "drawableWidth","drawableHeight". For exactly one full-circle
//! edge, "diameter" is its world-space diameter in model units, the pixel
//! position is its centre and "circleRadiusPixels" is its projected radius.
//! For exactly one straight (line) edge, "edgeLength" is its length in model
//! units and the pixel position is its snapped pick (else its middle).
//! "distance" is absent for a single edge. Live edge picks may add "snapKindA"
//! and "snapKindB" (1 corner, 2 midpoint, 3 edge, 4 circle centre); their
//! points then define the pair distance. Projected topology bounds are in
//! "avoidanceMinPixelX/Y" and "avoidanceMaxPixelX/Y".
- (nullable NSDictionary<NSString *, NSNumber *> *)measureSelectedElementDistance
    NS_SWIFT_NAME(measureSelectedElementDistance());

//! Measure the smaller angle between exactly two planar faces or two straight
//! edges. Returns "angleDegrees" in 0...90 and the same projection fields as
//! the distance query. Mixed, curved, degenerate and incomplete pairs are
//! reported with "selectedCount" but no angle. Main-thread only and read-only.
- (nullable NSDictionary<NSString *, NSNumber *> *)measureSelectedElementAngle
    NS_SWIFT_NAME(measureSelectedElementAngle());

//! Atomically commit one Position component from an immutable inspector
//! snapshot. `value` is in raw document model units. The expected snapshot is
//! a compare-and-swap lease: Core3D independently rechecks document/geometry
//! generations, stable identity, selection, transform, representation, unit,
//! presentation, and all transient-operation guards before opening history.
//! Main-thread only.
- (Core3DTransformInspectorPositionCommitResult)
    commitTransformInspectorPositionValue:(double)value
                                      axis:(Core3DTransformInspectorAxis)axis
                          expectedSnapshot:
                              (Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(commitTransformInspectorPosition(_:axis:expected:));

//! Set one absolute extrinsic XYZ angle in degrees (finite, +/-1,000,000).
//! Uses the same frozen inspector lease; preserves position, scale and BRep.
- (Core3DTransformInspectorPositionCommitResult)
    commitTransformInspectorRotationValue:(double)value
                                      axis:(Core3DTransformInspectorAxis)axis
                          expectedSnapshot:
                              (Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(commitTransformInspectorRotation(_:axis:expected:));
//! Edit one component of displayedEulerXYZDegrees. Use this together with that
//! readback in By numbers; the canonical rotation API keeps its old semantics.
- (Core3DTransformInspectorPositionCommitResult)
    commitTransformInspectorDisplayedRotationValue:(double)value
        axis:(Core3DTransformInspectorAxis)axis
        expectedSnapshot:(Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(commitTransformInspectorDisplayedRotation(_:axis:expected:));


//! Set an absolute signed uniform scale factor, dimensionless. Magnitude must
//! be greater than OCCT confusion tolerance and at most 1,000,000. Uses the
//! frozen inspector lease and UniformScale capability; preserves Position,
//! rotation and definition-local geometry. Zero is invalid.
- (Core3DTransformInspectorPositionCommitResult)
    commitTransformInspectorUniformScaleValue:(double)value
                          expectedSnapshot:(Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(commitTransformInspectorUniformScale(_:expected:));

//! Set one positive dimension in raw model units, measured on definition-local
//! axes and including absolute persisted scale. Reshapes BRep around the local
//! bounds center while preserving Position, rotation and signed uniform scale.
//! Requires ready cached bounds and NonuniformScale capability.
- (Core3DTransformInspectorPositionCommitResult)
    commitTransformInspectorDimensionValue:(double)value
                                      axis:(Core3DTransformInspectorAxis)axis
                          expectedSnapshot:(Core3DTransformInspectorSnapshot *)snapshot
    NS_SWIFT_NAME(commitTransformInspectorDimension(_:axis:expected:));

//! Release-safe counters for opt-in signed-device performance qualification.
//! Values are observational only and never alter inspector admission policy.
- (NSDictionary<NSString *, NSNumber *> *)
    transformInspectorPerformanceState;

//! Request a transient topology-selection mode and synchronously report the
//! mode accepted by Core3D. A non-success result preserves the prior public
//! selection mode.
- (Core3DSelectionTypeChangeResult)
    trySetSelectionType:(PrimitiveSelectionType)type;
//! Select the exact edge issued by one retained variable-fillet feature. The
//! topology index is read from the persisted owner, never supplied by callers.
- (BOOL)selectVariableFilletIssuedEdgeForEntityIdentifier:(NSString *)entityIdentifier
    featureIdentifier:(NSData *)featureIdentifier
    NS_SWIFT_NAME(selectVariableFilletIssuedEdge(entityIdentifier:featureIdentifier:));
- (void)setSelectionType:(PrimitiveSelectionType)type;
//! Presentation-only editor tokens. Width is in UIKit points; the native
//! drawable converts it to pixels. No selection, geometry or history changes.
- (void)setSelectedEdgeAppearanceColor:(UIColor *)color widthPoints:(CGFloat)width
    NS_SWIFT_NAME(setSelectedEdgeAppearance(color:widthPoints:));
//! Native Object/Face presentation: opaque point-sized boundary and a separate
//! translucent face wash. Does not change selected owners or authored material.
- (void)setSelectedSurfaceAppearanceColor:(UIColor *)color widthPoints:(CGFloat)width faceWashOpacity:(CGFloat)opacity
    NS_SWIFT_NAME(setSelectedSurfaceAppearance(color:widthPoints:faceWashOpacity:));
//! Limit the current editor's Move/Rotate handles to translation. Ordinary
//! editors allow rotation by default; callers restore it when guided mode ends.
- (void)setManipulatorRotationAllowed:(BOOL)allowed;

- (void)setGizmoType:(PrimitiveGizmoType)type;

//! Release API (Fable review 2, 18 Nov: it sat inside the DEBUG block). Adds every part of an app-created import document (a Core3DNativeImportResult's primaryURL)
//! to the open model as one creation (one Undo removes them all). Returns how many parts were
//! added; 0 when nothing could be added (the model is unchanged).
- (NSInteger)insertPartsFromImportedDocumentAtURL:(NSURL *)url
    NS_SWIFT_NAME(insertPartsFromImportedDocument(at:));

//! Job 4 (22 Nov): "+" Import of an STL or OBJ. As insertPartsFromImportedDocumentAtURL, but every closed
//! triangle part becomes one solid in the same single step, so Hole, Cut, Measure and Push-pull work on it.
//! Returns how many parts were added; 0 when nothing could be added. A part whose surface is not closed (CTO
//! 27 Nov 04:10), over the triangle budget or of several bodies comes in as a mesh, as before Job 4.
//! Core3DImportRefusalOpenSurface is no longer returned (until 27 Nov an open part refused the whole file).
typedef NS_ENUM(NSInteger, Core3DImportRefusal) { Core3DImportRefusalOpenSurface = -1 };
- (NSInteger)insertSolidPartsFromImportedDocumentAtURL:(NSURL *)url
    NS_SWIFT_NAME(insertSolidParts(fromImportedDocumentAt:));
//! As above; `partsWithGaps` (may be NULL) is set to how many added parts stayed meshes because their
//! surface has a gap, so the app can say why they are not solids. 0 when nothing was added.
- (NSInteger)insertSolidPartsFromImportedDocumentAtURL:(NSURL *)url partsWithGaps:(nullable NSInteger *)partsWithGaps
    NS_SWIFT_NAME(insertSolidParts(fromImportedDocumentAt:partsWithGaps:));
//! CTO 27 Nov 04:10 item (1): as above, but the file is read and its closed parts are made solid on a
//! background queue, so a large STL or OBJ does not freeze the editor (19200 triangles held the main thread
//! 2.94 s on iPad). The parts are then added on the main thread as one creation (one Undo). `completion` is
//! called once, always later on the main queue, with how many parts were added (0: the model is unchanged)
//! and how many of them stayed meshes because their surface has a gap, or because they were over the triangle
//! limit (20000 per part, 60000 for the whole file: the later parts stay meshes, the file is not refused).
//! When the parts are ready while another tool is open (the editor is busy), they wait and are added as soon
//! as it closes (up to 5 minutes), and `completion` is called then.
- (void)insertSolidPartsOffTheMainThreadFromImportedDocumentAtURL:(NSURL *)url
                                                       completion:(void (^)(NSInteger inserted, NSInteger partsWithGaps,
                                                                            NSInteger partsTooLarge))completion
    NS_SWIFT_NAME(insertSolidPartsOffTheMainThread(fromImportedDocumentAt:completion:));

#ifdef DEBUG
//! Re-run the production selection callback without changing AIS owners.
- (void)debugRefreshSelectionState;
//! Select one exact operation-owned presentation whose modes are deliberately
//! suspended, so the nonempty production selection callback can be tested.
- (BOOL)debugSelectRetainedOperationPresentation;
//! Bounded counters and timings from the production inspector measurement
//! controller. Values are intended for deterministic XCTest evidence only.
- (NSDictionary<NSString *, NSNumber *> *)
    debugTransformInspectorMeasurementState;
//! Pause or release the inspector's serial bounds worker.
- (void)debugSetTransformInspectorWorkerBlocked:(BOOL)blocked;
//! Force admitted BRep bounds work to return MeasurementFailed.
- (void)debugSetTransformInspectorForcedMeasurementFailure:(BOOL)failure;
//! Lower the production BRep topology-copy admission cap for fail-closed tests.
- (void)debugSetMaximumTransformInspectorBRepTopologyNodes:(NSUInteger)limit;
//! Lower the production TriangleMesh node admission cap for deterministic tests.
- (void)debugSetMaximumTransformInspectorTriangleMeshSweepNodes:
    (NSUInteger)limit;
//! Override the normally-disabled DEBUG mesh watchdog for deterministic tests.
- (void)debugSetTransformInspectorMeshSweepWatchdogDeadlineMilliseconds:
    (double)deadlineMilliseconds
    pollNodes:(NSUInteger)pollNodes;
//! One-shot commit reconciliation mode: 0 normal, 1 false after close,
//! 2 throw after close, and 3 staged write left open for production abort.
- (void)debugSetTransformInspectorPositionCommitMode:(NSInteger)mode;
//! One-shot publication mode: 0 normal, 1 incremental failure followed by a
//! successful redraw, 2 incremental plus redraw traversal failure, and 3 a
//! forced post-redraw exact-owner restoration miss.
- (void)debugSetTransformInspectorPositionPublicationFallbackMode:
    (NSInteger)mode;

//! Actual native enum values backing the persistent representation schema.
+ (NSDictionary<NSString *, NSNumber *> *)
    debugGeometryRepresentationSchemaValues;
//! Create one deterministic XBF representation fixture. Malformed modes are
//! intentionally writable but must be rejected by the production load gate.
- (NSData *_Nullable)debugGeometryRepresentationFixtureDataWithMode:
    (Core3DDebugGeometryFixtureMode)mode
    NS_SWIFT_NAME(debugGeometryRepresentationFixtureData(mode:));
//! One read-only state per active XCAF definition. `storedRawValue` is omitted
//! when the valid legacy definition has no marker.
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *)
    debugGeometryRepresentationStates;
//! Read the first free-simple definition's stored and resolved reference line.
//! `readState` is Invalid=-1, ImplicitDefault=0, Authored=1.
- (NSDictionary<NSString *, NSNumber *> *)debugFirstReferenceAxisState;
//! Commit one complete reference record on the first free-simple definition.
//! Required numeric keys are pivotSpace, directionSpace, pivotX/Y/Z, and
//! directionX/Y/Z. A finite nonzero direction is normalized by native Core.
- (BOOL)debugSetFirstReferenceAxis:
    (NSDictionary<NSString *, NSNumber *> *)values;
//! Commit removal of the complete authored record.
- (BOOL)debugResetFirstReferenceAxis;
//! Commit a test-only persisted uniform scale without touching camera,
//! manipulator, or bounds authority. Negative values exercise oriented-axis
//! reversal in the production resolver.
- (BOOL)debugSetFirstReferenceAxisPersistedUniformScale:(CGFloat)scale;
//! Probe staging/abort: 0...3 invalid, 4 signed transform, 5 missing default scalar.
- (NSDictionary<NSString *, id> *_Nullable)debugProbeTransformStorage:(NSInteger)mode;
//! Create one deterministic XBF fixture. Only ValidMixedSpace may pass the
//! production project-load gate; every malformed mode must fail closed.
- (NSData *_Nullable)debugReferenceAxisFixtureDataWithMode:
    (Core3DDebugReferenceAxisFixtureMode)mode
    NS_SWIFT_NAME(debugReferenceAxisFixtureData(mode:));
//! Inject Duplicate recovery behavior: 0 normal, 1 false-after-close,
//! 2 throw-after-close, and 3 fail the first post-commit presentation repair.
//! Synchronous DEBUG fixture over real ordinary command ownership faults.
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugProbeOrdinaryCommand:(NSInteger)mode;
- (NSDictionary<NSString *, NSNumber *> *)debugOrdinaryCommandMarkerState;
//! Join read side (CTO 11 Dec 01:10, "A step 1"): start (reset + enable) and read the process-wide
//! audit of the read-side shape hashes (compared / differ at or below 64 KB; overAccepted /
//! overRefused above it), and hash `byteCount` synthetic bytes outside and inside the read scope.
+ (void)debugStartJoinReadSideHashAudit;
//! DEBUG canary for the read-side proofs: 0 off, 1 the 5.35.4 reader (no read side), 2 a writer
//! without the 64 KB limit, 3 a broken read side. Tests set it back to 0 before they end.
+ (void)debugSetJoinReadSideMode:(NSInteger)mode NS_SWIFT_NAME(debugSetJoinReadSideMode(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugJoinReadSideHashAudit;
+ (NSDictionary<NSString *, NSNumber *> *)debugJoinReadSideHashSelfTestWithByteCount:(NSInteger)byteCount
    NS_SWIFT_NAME(debugJoinReadSideHashSelfTest(byteCount:));
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugProbeOrdinaryController:(NSInteger)mode;
- (NSInteger)debugApplyViewerOrdinaryTransform:(NSInteger)mode paused:(BOOL)paused;
- (NSInteger)debugReconcileViewerOrdinaryEdit;
- (NSInteger)debugApplyViewerOrdinaryPivotRotation:(NSInteger)mode;
- (BOOL)debugConfigureOrdinaryCreationFault:(NSInteger)mode;
- (BOOL)debugConfigureMeshCopyFault:(NSInteger)mode;
- (BOOL)debugProbeMeshVertexStorageChange:(NSInteger)mode;
- (BOOL)debugProbeMeshUVRepackStorageRefusal:(NSInteger)mode;
- (BOOL)debugConfigureOrdinaryGestureFault:(NSInteger)mode;
- (BOOL)debugConfigureSavedGroupOriginPostStageFault:(NSInteger)memberCount;
- (NSArray<NSNumber *> *_Nullable)debugSavedGroupOrigin:(NSString *)identifier;
//! Exact current attached manipulator location; nil when no gizmo is attached.
//! Read-only DEBUG evidence for saved-group pivot attachment paths.
- (NSArray<NSNumber *> *_Nullable)debugAttachedManipulatorPosition;
//! The attached Move handles' Z arrow direction (world, unit); nil when none (K13 check).
- (NSArray<NSNumber *> *_Nullable)debugAttachedManipulatorZDirection;
//! The handles' side in screen points (design system 7.2: 96 iPad, 72 iPhone).
- (NSNumber *_Nullable)debugManipulatorSidePoints;
//! How many displayed parts carry a highlight style of their own (a tool's colour); 0 when no
//! tool is open.
- (NSInteger)debugPartsWithOwnHighlightStyle;
//! Force the engine highlight fallback for selections (no white outline built).
- (void)debugSetForceSelectionOutlineFallback:(BOOL)force;
//! The colour (r, g, b, 0...1) the engine highlight draws the first selected part in.
- (NSArray<NSNumber *> *_Nullable)debugSelectedPartHighlightRGB;
//! Section 10 item 6: how the picked edges are drawn now (see GLViewController); empty before set-up.
- (NSDictionary<NSString *, NSNumber *> *)debugPickedEdgeDrawState;
//! Where the real hit test finds each Scale handle (X, Y, Z cube, uniform sphere) as
//! fractions of the viewport [x0,y0,...,x3,y3], -1 when not found; nil without a gizmo.
- (NSArray<NSNumber *> *_Nullable)debugScaleHandleViewportFractions;
- (BOOL)debugConfigureOrdinaryNameFault:(NSInteger)mode;
- (BOOL)debugConfigureOrdinaryVisibilityFault:(NSInteger)mode;
- (void)debugSetViewerOrdinaryVisibilityAfterRepairFailures:(NSInteger)count;
- (void)debugSetViewerOrdinaryRepairFailures:(NSInteger)incremental redraw:(NSInteger)redraw;
- (void)debugSetSavedGroupPivotFailures:(NSInteger)count;
- (NSDictionary<NSString *, id> *)debugViewerOrdinaryState;
- (void)debugSetDuplicateCommitMode:(NSInteger)mode;
//! Test-only direct mirror-plane seam. This bypasses pointer hit testing while
//! preserving the authoritative mirror lifecycle and renderer invalidation.
- (BOOL)debugTryMirrorAxis:(NSInteger)axis
                  backward:(BOOL)backward
    NS_SWIFT_NAME(debugTryMirror(axis:backward:));
//! Mirror state values are Unavailable=0, Selecting=1, Ready=2,
//! Committing=3, OutcomeUnknown=4, and Failed=5.
- (NSDictionary<NSString *, NSNumber *> *)debugMirrorState;
//! Force the next N Mirror applies to fail after opening the OCAF command.
- (void)debugSetMirrorTransactionFailureCount:(NSUInteger)count;
//! Make the next N owned Mirror command aborts fail before touching OCAF.
- (void)debugSetMirrorAbortFailureCount:(NSUInteger)count;
//! Make the next N transient Mirror erases retain their owned presentation.
- (void)debugSetMirrorEraseFailureCount:(NSUInteger)count;
- (void)debugSetMirrorReferenceEraseFailureCount:(NSUInteger)count;
//! Inject CommitCommand behavior after a real close: 0 normal,
//! 1 false-after-close, and 2 throw-after-close.
- (void)debugSetMirrorCommitMode:(NSInteger)mode;
//! Make the next N post-commit label inspections report unavailable.
- (void)debugSetMirrorPostCommitInspectFailureCount:(NSUInteger)count;
//! Lower Mirror's aggregate source-and-result topology ceiling.
- (void)debugSetMaximumMirrorTopologyNodes:(NSUInteger)limit;
//! Lower only custom reference face-picking admission budgets.
- (void)debugSetMaximumMirrorReferenceTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumMirrorReferenceFaces:(NSUInteger)limit;
//! Commit a persisted transform change behind the active Mirror snapshot while
//! leaving its presentation untouched, proving Apply rejects stale sources.
- (BOOL)debugMutateFirstMirrorSourcePersistedTransform;
//! Deliberately clear selection behind a Ready axis-preview ledger, proving
//! camera admission rejects source/selection drift without changing recovery.
- (BOOL)debugClearReadyMirrorSourceSelection;
- (BOOL)debugTryMirrorPlaneWithEntityIdentifier:(NSString *)entityIdentifier
                              faceTopologyIndex:(NSInteger)faceTopologyIndex
                                         offset:(CGFloat)offset
    NS_SWIFT_NAME(debugTryMirrorPlane(entityIdentifier:faceTopologyIndex:offset:));
//! Linear Array state values mirror the public modeling preview state. Count
//! is total occurrences including the unchanged source.
- (NSDictionary<NSString *, NSNumber *> *)debugLinearArrayState;
- (void)debugSetLinearArrayTransactionFailureCount:(NSUInteger)count;
- (void)debugSetLinearArrayAbortFailureCount:(NSUInteger)count;
- (void)debugSetLinearArrayEraseFailureCount:(NSUInteger)count;
- (void)debugSetLinearArrayCommitMode:(NSInteger)mode;
- (void)debugSetLinearArrayPostCommitInspectFailureCount:(NSUInteger)count;
- (void)debugSetLinearArrayProfileCopyFault:(NSInteger)mode;
- (void)debugSetMirrorProfileCopyFault:(NSInteger)mode;
- (void)debugSetMaximumLinearArrayTopologyNodes:(NSUInteger)limit;
- (BOOL)debugMutateFirstLinearArraySourcePersistedTransform;
//! Radial Array state values are Unavailable=0, Selecting=1, Ready=2,
//! Committing=3, OutcomeUnknown=4, and Failed=5. Count includes the source.
- (NSDictionary<NSString *, NSNumber *> *)debugRadialArrayState;
//! Make the next N begins observe an open command not owned by Radial Array.
- (void)debugSetRadialArrayBeginOwnedCommandMismatchCount:(NSUInteger)count;
//! Fail the next N applies after Radial has proven command ownership.
- (void)debugSetRadialArrayTransactionFailureCount:(NSUInteger)count;
- (void)debugSetRadialArrayAbortFailureCount:(NSUInteger)count;
- (void)debugSetRadialArrayEraseFailureCount:(NSUInteger)count;
//! Apply CommitCommand modes: 0 normal, 1 false-after-close, 2 throw-after-close.
- (void)debugSetRadialArrayApplyCommitMode:(NSInteger)mode;
//! Post-commit inspect modes: 0 normal, 1 unavailable, 2 partial/mismatched.
- (void)debugSetRadialArrayPostCommitInspectMode:(NSInteger)mode;
- (void)debugSetRadialArrayProfileCopyFault:(NSInteger)mode;
- (void)debugSetMaximumRadialArrayTopologyNodes:(NSUInteger)limit;
- (BOOL)debugMutateRadialArraySourcePersistedTransform;
//! Reference-edit CommitCommand modes: 0 normal, 1 false-after-close,
//! 2 throw-after-close.
- (void)debugSetRadialArrayReferenceEditCommitMode:(NSInteger)mode;
//! Read-only identity proof over every committed free-simple definition.
//! Pairwise shape partnership and TriangleMesh triangulation handle identity
//! are intentionally unavailable in renderer-neutral scene snapshots.
- (NSDictionary<NSString *, NSNumber *> *)debugGeometryCopyIndependenceState;
//! DEBUG-only detached numeric intersection probes, never document authority.
//! Pair data is18 little-endian binary64 coordinates per pair, no expected bytes.
- (NSData *_Nullable)debugTriangleContactPairDecisions:(NSData *)coordinates;
//! Whole mesh data is9 little-endian binary64 coordinates per triangle.
- (NSDictionary<NSString *, id> *_Nullable)debugTriangleContactMesh:(NSData *)coordinates mode:(NSInteger)mode;

//! Isolated native winding geometry probes; no live document writes.
- (NSDictionary<NSString *, NSArray<NSNumber *> *> *_Nullable)debugWindingGeometryProbe;
- (NSDictionary<NSString *, id> *_Nullable)debugMeshRegionInsetKernelProbe;
- (NSDictionary<NSString *, id> *_Nullable)debugMeshPartitionVertexMoveKernelProbe;
//! Passive partition-persistence qualification only. These DEBUG seams do not
//! expose Inset or publish partition records in product operation paths.
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugMeshRegionPartitionState:(NSString *)entityIdentifier;
- (NSData *_Nullable)debugMeshRegionPartitionBytes:(NSString *)entityIdentifier;
- (BOOL)debugStageFirstMeshRegionPartition:(NSString *)entityIdentifier;
- (BOOL)debugClearMeshRegionPartition:(NSString *)entityIdentifier;
- (BOOL)debugCorruptMeshRegionPartition:(NSString *)entityIdentifier mode:(NSInteger)mode;
- (NSData *_Nullable)debugCorruptMeshRegionPartitionArchive:(NSString *)entityIdentifier mode:(NSInteger)mode;
//! Test-only exact-label cycle seam; empty begin and real detected-state transitions.
- (BOOL)debugBeginEmptyBooleanWithGizmoType:(PrimitiveGizmoType)gizmoType
    NS_SWIFT_NAME(debugBeginEmptyBoolean(gizmoType:));
- (BOOL)debugCycleBooleanSelectionForEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugCycleBooleanSelection(entityIdentifier:));
//! Test-only deterministic Boolean seam. Identifiers must name committed
//! one-occurrence bodies; production selection, ownership, validation, preview,
//! transaction, and renderer publication paths remain authoritative.
- (BOOL)debugBeginBooleanWithGizmoType:(PrimitiveGizmoType)gizmoType
                actorEntityIdentifiers:(NSArray<NSString *> *)actorEntityIdentifiers
              subjectEntityIdentifiers:(NSArray<NSString *> *)subjectEntityIdentifiers
    NS_SWIFT_NAME(debugBeginBoolean(gizmoType:actorEntityIdentifiers:subjectEntityIdentifiers:));
//! Test-only recompute seam for the active Boolean trial. This exercises the
//! same replacement/ownership path used after an interactive adjustment.
- (BOOL)debugRecomputeBooleanPreview;
//! Real asynchronous Boolean worker/state counters. State values are
//! Selecting=0, Computing=1, Ready=2, Committing=3, Failed=4.
- (NSDictionary<NSString *, NSNumber *> *)debugBooleanPreviewState;
//! Pure-volume result admission fixture. Every returned value must be true:
//! solids and solid-only compounds are accepted; a loose face is rejected.
+ (NSDictionary<NSString *, NSNumber *> *)
    debugBooleanResultDimensionValidation;
//! Pause/release the process-global serial worker before BOP execution.
- (void)debugSetBooleanPreviewWorkerBlocked:(BOOL)blocked;
//! Lower production admission limits for deterministic fail-closed tests.
- (void)debugSetMaximumBooleanCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBooleanResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBooleanResultSolids:(NSUInteger)limit;
//! Force the next N Ready Boolean applies through transaction rollback.
- (void)debugSetBooleanTransactionFailureCount:(NSUInteger)count;
- (void)debugSetBooleanMetadataFailurePhase:(NSUInteger)phase;
//! Make the next N Boolean transaction abort attempts fail before touching it.
- (void)debugSetBooleanAbortFailureCount:(NSUInteger)count;
//! Make the next N post-commit Boolean document inspections unavailable.
- (void)debugSetBooleanPostCommitInspectFailureCount:(NSUInteger)count;
//! Deliver the viewport's production memory-warning cancellation path.
- (void)debugSimulateBooleanMemoryWarning;
//! Deliver the viewport memory-warning path for an active Mirror regression.
- (void)debugSimulateMirrorMemoryWarning;
//! Deliver the same production path for an active Linear Array regression.
- (void)debugSimulateLinearArrayMemoryWarning;
//! Deliver the same production path for an active Shell regression.
- (void)debugSimulateShellMemoryWarning;
//! Deterministically capture a planar face by stable entity identifier and
//! zero-based TopExp face index, using the production extrusion admission.
- (BOOL)debugBeginExtrusionWithEntityIdentifier:(NSString *)entityIdentifier
                              faceTopologyIndex:(NSUInteger)faceTopologyIndex
    NS_SWIFT_NAME(debugBeginExtrusion(entityIdentifier:faceTopologyIndex:));
//! Bounded native extrusion preview/result counters and command state.
- (NSDictionary<NSString *, NSNumber *> *)debugExtrusionState;
//! Deterministically capture committed BRep edges by stable entity identifier
//! and zero-based TopExp edge indices. The production Bevel controller remains
//! authoritative for admission, asynchronous preview, and transaction apply.
- (BOOL)debugBeginBevelWithEntityIdentifier:(NSString *)entityIdentifier
                       edgeTopologyIndices:(NSArray<NSNumber *> *)edgeTopologyIndices
    NS_SWIFT_NAME(debugBeginBevel(entityIdentifier:edgeTopologyIndices:));
- (NSDictionary<NSString *,NSNumber *> *)debugB1EdgeTreatmentProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugB1EdgeTreatmentProbe(scenario:));
+ (NSDictionary<NSString *,id> *)debugB1R2RetainedBooleanCodec:(double)metersPerLocalUnit
    NS_SWIFT_NAME(debugB1R2RetainedBooleanCodec(metersPerLocalUnit:));
+ (NSDictionary<NSString *,id> *)debugA1RecipeR2BindingCodec:(double)metersPerLocalUnit
    NS_SWIFT_NAME(debugA1RecipeR2BindingCodec(metersPerLocalUnit:));
- (NSDictionary<NSString *,id> *)debugB1R2EditabilityInventory;
//! Multi-body variant used to prove aggregate Bevel result budgets. Every
//! entity has one nonempty array of zero-based TopExp edge indices.
- (BOOL)debugBeginBevelWithEntityIdentifiers:(NSArray<NSString *> *)entityIdentifiers
                 edgeTopologyIndicesByEntity:(NSArray<NSArray<NSNumber *> *> *)edgeTopologyIndicesByEntity
    NS_SWIFT_NAME(debugBeginBevel(entityIdentifiers:edgeTopologyIndicesByEntity:));
- (NSDictionary<NSString *, NSNumber *> *)debugBevelState;
- (void)debugSetBevelPreviewWorkerBlocked:(BOOL)blocked;
//! Check seam: while on, a plain Bevel stores the builder's raw result (a
//! compound around the one solid), as builds before 15 Nov 2026 did.
+ (void)debugSetPlainBevelKeepsBuilderWrapper:(BOOL)keeps
    NS_SWIFT_NAME(debugSetPlainBevelKeepsBuilderWrapper(_:));
//! Check seam for the drawing rule "smooth edges and closed same-plane seams are
//! not drawn while whole objects are worked on": turns the rule's one switch on
//! or off for parts tessellated from now on.
+ (void)debugSetLeavesSmoothEdgesAndSeamsOut:(BOOL)leavesOut
    NS_SWIFT_NAME(debugSetLeavesSmoothEdgesAndSeamsOut(_:));
+ (BOOL)debugLeavesSmoothEdgesAndSeamsOut
    NS_SWIFT_NAME(debugLeavesSmoothEdgesAndSeamsOut());
//! Check seam: skips the Join / Cut / Overlap result guard, so a check can show
//! what was stored before the guard existed. Debug builds only.
+ (void)debugSetBooleanPlausibilityGuardSkipped:(BOOL)skipped
    NS_SWIFT_NAME(debugSetBooleanPlausibilityGuardSkipped(_:));
//! How many times the plain builder ran for its last result (2 = the looser retry).
+ (NSInteger)debugLastBakedBooleanAttempts NS_SWIFT_NAME(debugLastBakedBooleanAttempts());
//! The numbers-only guard of Join / Cut / Overlap (0, 1, 2), exactly as the
//! engine applies it: inputVolumes[0] is the part that stays; boxes are min x y z,
//! max x y z, or nil to judge by volume alone.
+ (BOOL)debugBooleanResultIsPlausibleForOperation:(NSInteger)operation
                                     inputVolumes:(NSArray<NSNumber *> *)inputVolumes
                                     resultVolume:(double)resultVolume
                                        inputsBox:(nullable NSArray<NSNumber *> *)inputsBox
                                        resultBox:(nullable NSArray<NSNumber *> *)resultBox
    NS_SWIFT_NAME(debugBooleanResultIsPlausible(operation:inputVolumes:resultVolume:inputsBox:resultBox:));
- (void)debugSetMaximumBevelCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBevelResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBevelResultSolids:(NSUInteger)limit;
- (void)debugSetBevelTransactionFailureCount:(NSUInteger)count;
//! Make the next N transient-preview discard attempts fail without clearing
//! controller state, so Cancel can be retried safely.
- (void)debugSetBevelCancelDiscardFailureCount:(NSUInteger)count;
//! Commit a real persisted XCAF transform change on the first captured source
//! without updating its retained AIS presentation.
- (BOOL)debugMutateFirstBevelSourcePersistedTransform;
//! Inject CommitCommand reporting/throw behavior after a real close: 0 normal,
//! 1 false-after-close, 2 throw-after-close.
- (void)debugSetExtrusionCommitMode:(NSInteger)mode;
//! Make the next N extrusion abort attempts fail before touching the command.
- (void)debugSetExtrusionAbortFailureCount:(NSUInteger)count;
//! Make the next N post-Commit label inspections report unavailable.
- (void)debugSetExtrusionPostCommitInspectFailureCount:(NSUInteger)count;
//! Deterministically capture a planar opening by stable entity identifier and
//! zero-based TopExp face index. Production Shell admission remains
//! authoritative.
- (BOOL)debugBeginShellWithEntityIdentifier:(NSString *)entityIdentifier
                          faceTopologyIndex:(NSUInteger)faceTopologyIndex
    NS_SWIFT_NAME(debugBeginShell(entityIdentifier:faceTopologyIndex:));
- (BOOL)debugBeginShellWithEntityIdentifier:(NSString *)entityIdentifier
                        faceTopologyIndices:(NSArray<NSNumber *> *)faceTopologyIndices
    NS_SWIFT_NAME(debugBeginShell(entityIdentifier:faceTopologyIndices:));
- (NSArray<NSNumber *> *)debugShellOpeningFaceTopologyIndices;
//! Shell state values are Unavailable=0, Selecting=1, Computing=2, Ready=3,
//! Committing=4, OutcomeUnknown=5, and Failed=6. Worker and result counters
//! expose latest-wins behavior without changing production scheduling.
- (NSDictionary<NSString *, NSNumber *> *)debugShellState;
- (void)debugSetShellPreviewWorkerBlocked:(BOOL)blocked;
//! Check seam: gives the offset kernel what the Shell guard holds back. The
//! kernel can then close the process; use it only in a check that runs in a
//! process of its own.
+ (void)debugSetShellOffsetGuardSkipped:(BOOL)skipped
    NS_SWIFT_NAME(debugSetShellOffsetGuardSkipped(_:));
//! How often the Shell guard has held a shell back from the kernel in this process.
+ (NSInteger)debugShellOffsetGuardRefusalCount NS_SWIFT_NAME(debugShellOffsetGuardRefusalCount());
- (void)debugSetMaximumShellCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumShellResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetShellTransactionFailureCount:(NSUInteger)count;
- (void)debugSetShellAbortFailureCount:(NSUInteger)count;
- (void)debugSetShellPreviewEraseFailureCount:(NSUInteger)count;
//! Inject CommitCommand reporting/throw behavior after a real close: 0 normal,
//! 1 false-after-close, 2 throw-after-close.
- (void)debugSetShellCommitMode:(NSInteger)mode;
//! Make the next N post-Commit stable-label inspections report unavailable.
- (void)debugSetShellPostCommitInspectFailureCount:(NSUInteger)count;
//! Commit a real persisted transform change behind the active Shell snapshot
//! without updating its retained AIS presentation.
- (BOOL)debugMutateShellSourcePersistedTransform;
//! Commit a different valid solid to the active Shell label without replacing
//! its retained AIS shape, creating deterministic stored/presentation drift.
- (BOOL)debugMutateShellSourcePersistedShape;
//! Build a standalone pre-schema BinOcaf fixture with geometry and legacy
//! child-11/12 appearance, but no identity or visual-material infrastructure.
- (NSData *_Nullable)debugLegacyBinOcafFixtureData;
//! Standalone BinXCAF fixture whose XCAF document length unit is exactly one
//! meter per model unit. Used to prove unit metadata persistence end to end.
- (NSData *_Nullable)debugLegacyNoLengthUnitMirrorBinXCAFFixtureData;
- (NSDictionary *_Nullable)debugNativeLegacyReceiptFixture:(NSInteger)kind policy:(NSInteger)policy
    NS_SWIFT_NAME(debugNativeLegacyReceiptFixture(_:policy:));
//! Actual isolated OCCT reader/writer framing fixtures, not receipt execution.
+ (NSDictionary<NSString *, NSNumber *> *)debugReceiptFramingProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugReceiptFramingProbe(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugRetainedSolidProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugRetainedSolidProbe(_:));
//! Native/value prerequisite probes only; no document command authority.
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedCutSourcePrerequisiteProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugSavedCutSourcePrerequisiteProbe(_:));
//! Detached bounded enclosure correspondence qualification, not source editing.
+ (NSDictionary<NSString *, NSNumber *> *)debugEnclosureCorrespondenceProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugEnclosureCorrespondenceProbe(_:));
//! Read-only recipe/interval qualification, not a native edit capability.
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedCutBoreClearanceProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugSavedCutBoreClearanceProbe(_:));
//! Read-only detached observer/whole-result native probes.
//! Last cut create/edit refusal gate; empty after a successful operation.
- (NSString *)debugLastCylindricalCutRefusalReason NS_SWIFT_NAME(debugLastCylindricalCutRefusalReason());
//! Fix list A9: the check the last Groups edit (create, rename, ungroup, hide, show, origin) refused on; empty after a commit.
- (NSString *)debugLastSavedGroupRefusalReason NS_SWIFT_NAME(debugLastSavedGroupRefusalReason());
//! Fix list C2 (Astra C6-4): the check the last frameModel refused on, with the scene instances it saw
//! and framed ("busy-open-command n=1 used=0"); empty after a framing.
- (NSString *)debugLastFrameRefusalReason NS_SWIFT_NAME(debugLastFrameRefusalReason());
+ (NSDictionary<NSString *, NSNumber *> *)debugLoftCutProofProbe NS_SWIFT_NAME(debugLoftCutProofProbe());
//! Mesh copy row (CTO 13 Dec 21:39): a meshed sphere and ring with normals (more triangles than points) turned
//! and scaled by core3d::MeshSafeTransform; counts faces that OCCT alone would overrun, normals checked and wrong.
+ (NSDictionary<NSString *, NSNumber *> *)debugMeshSafeTransformProbe NS_SWIFT_NAME(debugMeshSafeTransformProbe());
/// Running totals of the safe mesh copy (calls, privateCopies = the new path, facesMoved), for checks.
+ (NSDictionary<NSString *, NSNumber *> *)debugMeshSafeTransformTotals NS_SWIFT_NAME(debugMeshSafeTransformTotals());
//! Fable review 65a98a00 item 6: for a part, whether Bevel may bake it (BooleanResultRecordForBake) and whether the Join
//! tidy / face edits may (CanBakeBooleanResultForFaceEdit), with the tidy's DEBUG refusal reason ("bnodes4", ...).
- (NSDictionary<NSString *, id> *)debugBakeRulesForEntity:(NSString *)entity NS_SWIFT_NAME(debugBakeRules(entity:));
- (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanWedgeGeometry:(NSString *)entity
    NS_SWIFT_NAME(debugSavedBooleanWedgeGeometry(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanFilletProbe:(NSInteger)scenario NS_SWIFT_NAME(debugSavedBooleanFilletProbe(_:));
+ (void)debugSetRetainedFilletFailureCount:(NSInteger)count NS_SWIFT_NAME(debugSetRetainedFilletFailureCount(_:));
//! N1 internal owner evidence. This does not expose or enable a product route.
+ (NSDictionary<NSString *, NSNumber *> *)debugNativeBooleanOwnerProbe:(NSInteger)scenario NS_SWIFT_NAME(debugNativeBooleanOwnerProbe(_:));
//! H6 read-only observation of one validated committed SYCR/4 cut carrier.
- (NSDictionary<NSString *, id> *_Nullable)debugPlainProfileCutRetention:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugPlainProfileCutRetention(entityIdentifier:));
//! DEBUG-only strict-digest probe over an actual native direct/indexed
//! writer-reader round trip of the reopened SYCR/4 carrier.
- (NSDictionary<NSString *, id> *_Nullable)debugPlainProfileCutNativeRoundTrip:(NSString *)entityIdentifier
    direct:(BOOL)direct
    NS_SWIFT_NAME(debugPlainProfileCutNativeRoundTrip(entityIdentifier:direct:));
//! H6 production-codec corruption and exact D81 boundary controls. It never
//! installs a registry entry or creates a product edit route.
- (NSDictionary<NSString *, id> *)debugPlainProfileCutPersistenceProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugPlainProfileCutPersistenceProbe(_:));
//! Canonical pre-G0 writer capture; keys are stable attachment names.
+ (NSDictionary<NSString *, NSData *> *)debugLegacyCorpusCapture
    NS_SWIFT_NAME(debugLegacyCorpusCapture());
//! P1 synthetic registry/OCAF evidence; never a product modeling route.
+ (NSDictionary<NSString *, NSNumber *> *)debugRetainedFeatureRegistryProbe:(NSInteger)scenario NS_SWIFT_NAME(debugRetainedFeatureRegistryProbe(_:));
//! A3/P2 retained-program suffix codec, typed-refusal, replay and durability
//! evidence. DEBUG-only evidence; it grants no product append authority.
+ (NSDictionary<NSString *, NSNumber *> *)debugRetainedProgramSuffixProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugRetainedProgramSuffixProbe(_:));
//! Pure DEBUG codec/history evidence; never observes or mutates the live document.
+ (NSDictionary<NSString *, NSNumber *> *)debugPartBooleanCodecProbe
    NS_SWIFT_NAME(debugPartBooleanCodecProbe());
//! A1-REP persistence-only SYPB/3 and SYCR/3 codec evidence. The probe calls
//! the production codec/registry and cannot mint an owner or execute geometry.
+ (NSDictionary<NSString *, NSNumber *> *)debugPartBooleanRecipeCodecProbe
    NS_SWIFT_NAME(debugPartBooleanRecipeCodecProbe());
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanWedgeProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugSavedBooleanWedgeProbe(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanRingProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugSavedBooleanRingProbe(_:));
- (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanRingGeometry:(NSString *)entity
    NS_SWIFT_NAME(debugSavedBooleanRingGeometry(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugCircularHostProofProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugCircularHostProofProbe(_:));
- (NSDictionary<NSString *,NSNumber *> *)debugCircularHostGeometry:(NSString *)entity
    outerMM:(double)outerMM innerMM:(double)innerMM depthMM:(double)depthMM
    NS_SWIFT_NAME(debugCircularHostGeometry(_:outerMM:innerMM:depthMM:));
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedCutResultCorrespondenceProbe:(NSInteger)scenario
    NS_SWIFT_NAME(debugSavedCutResultCorrespondenceProbe(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedBooleanProgramProbe
    NS_SWIFT_NAME(debugSavedBooleanProgramProbe());
//! C1b DEBUG evidence for UUID-addressed retained curve edits. This advertises
//! no production or AI command and never touches the active document.
+ (NSDictionary<NSString *, NSNumber *> *)debugBoundedCurveEditProbe
    NS_SWIFT_NAME(debugBoundedCurveEditProbe());
//! C2-K0/K1 detached value/admission evidence. No document mutation, carrier
//! registration, catalog capability, or spatial-sweep builder is installed.
+ (NSDictionary<NSString *, NSNumber *> *)debugSpatialSweepK0K1Probe
    NS_SWIFT_NAME(debugSpatialSweepK0K1Probe());
//! C2-K2 detached surface/fixed-point policy evidence. The carrier remains
//! fail-closed while the canonical C1 codec and real G0 transaction are absent.
+ (NSDictionary<NSString *, NSNumber *> *)debugSpatialSweepK2Probe
    NS_SWIFT_NAME(debugSpatialSweepK2Probe());
//! C2-N complete editor surface, refusal, replay and two-unit durability probes.
+ (NSDictionary<NSString *, NSNumber *> *)debugSpatialSweepEditorProbe:(NSUInteger)scenario
    NS_SWIFT_NAME(debugSpatialSweepEditorProbe(_:));
//! Direct C2 document-admission boundary evidence. Every isolated fixture is
//! evaluated by the same validator used by save and safe fresh retrieval.
+ (NSDictionary<NSString *, NSNumber *> *)debugSpatialSweepDocumentAdmissionProbe
    NS_SWIFT_NAME(debugSpatialSweepDocumentAdmissionProbe());
//! Saved retained-sweep fixture for C2 rows 16/17. The native source
//! document is closed before these exact BinXCAF bytes are returned.
+ (NSData *_Nullable)debugSpatialSweepColdOpenFixtureDataWithMetersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugSpatialSweepColdOpenFixtureData(metersPerUnit:));
//! Public B10 Lantern.Post component baseline. No held-out edit is accepted.
+ (NSData *_Nullable)debugB10SpatialSweepFixtureDataWithMetersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugB10SpatialSweepFixtureData(metersPerUnit:));
//! R179 Objects UI-test fixture. Builds a saved BinXCAF document holding the real
//! retained state for kind c1/d2/d3/d4/d4-child at the requested unit scale.
//! The native source document is closed before these exact bytes are returned.
+ (NSData *_Nullable)debugR179ObjectsFixtureDataWithKind:(NSString *)kind
                                           metersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugR179ObjectsFixtureData(kind:metersPerUnit:));
//! Provider-free B04 fixture seed: a saved BinXCAF document holding no shape,
//! recipe or history, only the explicit length unit (0.001 or 1.0 metres per
//! unit). The native source document is closed before these bytes are returned.
+ (NSData *_Nullable)debugB04EmptyDocumentFixtureDataWithMetersPerUnit:(double)metersPerUnit
    NS_SWIFT_NAME(debugB04EmptyDocumentFixtureData(metersPerUnit:));
//! Read-only validation of the currently open document against the R179 fixture
//! contract for kind. Returns nil when no document is open; the dictionary always
//! carries schema/kind/stage, and valid=YES only when every native check passes.
- (NSDictionary<NSString *, id> *_Nullable)debugR179ObjectsFixtureEvidenceForKind:(NSString *)kind
    NS_SWIFT_NAME(debugR179ObjectsFixtureEvidence(kind:));
//! Exact SYCR/SYCV/SCSW, identity, commitment and BRep evidence read from the
//! currently open production document. This does not mutate document state.
- (NSDictionary<NSString *, id> *_Nullable)debugSpatialSweepDurabilityEvidence:(NSString *)entityIdentifier
    NS_SWIFT_NAME(debugSpatialSweepDurabilityEvidence(entityIdentifier:));
//! C1 canonical SYCV/1 + owner-receipt persistence scenarios. Detached from
//! the active document and unavailable outside DEBUG.
+ (NSDictionary<NSString *, NSNumber *> *)debugBoundedCurvePersistenceProbe:(NSUInteger)scenario
    NS_SWIFT_NAME(debugBoundedCurvePersistenceProbe(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugC4SplineProfileOwnerProbe:(NSUInteger)scenario
    NS_SWIFT_NAME(debugC4SplineProfileOwnerProbe(_:));
//! Detached A1a evidence only; reports that the document command stayed closed.
- (NSDictionary<NSString *, NSNumber *> *)debugRetainedPartBooleanProbe
    NS_SWIFT_NAME(debugRetainedPartBooleanProbe());
//! Detached A3 P1b evidence only. Scenario 0 is S/S2/Lug boundary evidence;
//! scenario 1 is N->N' split/merge correspondence. No route or mutation.
- (NSDictionary<NSString *, NSNumber *> *)debugA3ShellBooleanEvidence:(NSInteger)scenario
    NS_SWIFT_NAME(debugA3ShellBooleanEvidence(_:));
//! Detached DEBUG trim-domain qualification only.
+ (NSDictionary<NSString *, NSNumber *> *)debugSavedCutTrimDomainProbe
    NS_SWIFT_NAME(debugSavedCutTrimDomainProbe());
- (NSDictionary *)debugReceiptCatalogSnapshot NS_SWIFT_NAME(debugReceiptCatalogSnapshot());
- (NSDictionary *)debugScalableReceiptSnapshot NS_SWIFT_NAME(debugScalableReceiptSnapshot());
- (NSDictionary *)debugScalableReceiptProbe:(NSInteger)scenario NS_SWIFT_NAME(debugScalableReceiptProbe(_:));
- (NSDictionary *)debugReceiptWire:(NSData *)data NS_SWIFT_NAME(debugReceiptWire(_:));
- (NSDictionary *_Nullable)debugReceiptDualCatalogProbe NS_SWIFT_NAME(debugReceiptDualCatalogProbe());
//! Synthetic component evidence only; no production reservation or verified result.
- (NSDictionary *_Nullable)debugLoftReceiptFixture:(NSInteger)variant metersPerUnit:(double)unit
    NS_SWIFT_NAME(debugLoftReceiptFixture(_:metersPerUnit:));
+ (NSDictionary *)debugLoftRequestCodec NS_SWIFT_NAME(debugLoftRequestCodec());
- (NSDictionary *_Nullable)debugNativeReceiptFixture:(NSInteger)kind
    NS_SWIFT_NAME(debugNativeReceiptFixture(_:));
/// DEBUG stream oracle only; no native geometry authority is issued from bytes.
- (NSDictionary *)debugReceiptGeometryStream:(NSData *)data chunkSize:(NSUInteger)chunkSize
    NS_SWIFT_NAME(debugReceiptGeometryStream(_:chunkSize:));
- (NSDictionary *)debugInspectNativeReceipt:(NSString *)requestID conflict:(BOOL)conflict
    NS_SWIFT_NAME(debugInspectNativeReceipt(_:conflict:));
- (void)debugNativeTombstoneProbe:(NSInteger)scenario completion:(void (^)(NSDictionary *result))completion
    NS_SWIFT_NAME(debugNativeTombstoneProbe(_:completion:));
- (BOOL)debugNativeTombstoneRejectsMainThread;
- (NSDictionary *)debugInspectModelingDescriptorData:(NSData *)data
    NS_SWIFT_NAME(debugInspectModelingDescriptorData(_:));
- (NSDictionary *)debugModelingAdmissionStateProbe NS_SWIFT_NAME(debugModelingAdmissionStateProbe());
- (nullable NSData *)debugModelingPreparedDescriptor:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugModelingPreparedDescriptor(_:));

/// Creation coupling qualification only; requires an actual first-reserved private test capability.
- (Core3DTransformInspectorPositionCommitResult)debugExecuteReservedPlacement:(Core3DModelingPreparedRequest *)request
    receiptFailure:(BOOL)receiptFailure NS_SWIFT_NAME(debugExecuteReservedPlacement(_:receiptFailure:));
- (NSDictionary *)debugPlacementReceiptState:(Core3DModelingPreparedRequest *)request;
- (NSDictionary *)debugPlacementRequestCodecProbe;
- (BOOL)debugExecuteReservedCreation:(Core3DModelingPreparedRequest *)request receiptFailure:(BOOL)receiptFailure
    completion:(void (^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(debugExecuteReservedCreation(_:receiptFailure:completion:));
/// Exact issued-operation fault immediately before releasing the ordinary command stamp.
- (BOOL)debugFailCreationReceiptResolutionBeforeRelease:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugFailCreationReceiptResolutionBeforeRelease(_:));
/// Read-only DEBUG owner state after a request has been released; no query or execution authority.
- (NSDictionary *)debugCreationReceiptOwnerState NS_SWIFT_NAME(debugCreationReceiptOwnerState());
/// Read-only document evidence, deliberately not a verified receipt query.
//! Corrupt a not-yet-admitted numeric proof to exercise fail-closed reservation.
- (BOOL)debugCorruptPreparedRebuildSourceEffect:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugCorruptPreparedRebuildSourceEffect(_:));
//! DEBUG only: actual reserved rebuild; no production Store caller or verified query.
- (BOOL)debugExecuteReservedRebuild:(Core3DModelingPreparedRequest *)request receiptFailure:(BOOL)receiptFailure
    completion:(void (^)(Core3DProfileConstructionResult))completion
    NS_SWIFT_NAME(debugExecuteReservedRebuild(_:receiptFailure:completion:));
- (NSDictionary *)debugCreationReceiptState:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugCreationReceiptState(_:));
//! DEBUG only: exact hashed effect bytes for a present request with one or two effects.
//! Read-only document evidence; no Store lookup, receipt mutation or verified query.
- (NSDictionary *)debugCreationReceiptEffectDiagnostics:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugCreationReceiptEffectDiagnostics(_:));

/// Native-owned test configuration only; -1 uses the actual fixed-path Store.
/// Other bounded scenarios use an internally owned disposable POSIX Store.
/// No caller-selected path or fabricated reservation can enter this API.
- (BOOL)debugConfigureAsyncModelingRequest:(Core3DModelingPreparedRequest *)request
    storageScenario:(NSInteger)scenario
    deliveryGate:(void (^_Nullable)(void (^_Nonnull)(void)))gate
    receiptFailure:(BOOL)receiptFailure afterStart:(void (^_Nullable)(void))afterStart
    NS_SWIFT_NAME(debugConfigureAsyncModelingRequest(_:storageScenario:deliveryGate:receiptFailure:afterStart:));
/// DEBUG only: exact creation request's real geometry delivery, before owner
/// promotion/admission. The main-only gate cannot supply geometry or an outcome.
- (BOOL)debugGateAsyncCreationGeometryDelivery:(Core3DModelingPreparedRequest *)request
    gate:(void (^_Nonnull)(void (^_Nonnull)(void)))gate
    NS_SWIFT_NAME(debugGateAsyncCreationGeometryDelivery(_:gate:));
/// DEBUG only: main-owned observation after outcome sealing, before public callback.
/// It cannot supply a result, execute geometry or enter any utility worker.
- (BOOL)debugObserveAsyncModelingCompletion:(Core3DModelingPreparedRequest *)request
    observer:(void (^)(void))observer
    NS_SWIFT_NAME(debugObserveAsyncModelingCompletion(_:observer:));
/// Actual numeric dispatcher observation; no path or execution authority.
- (NSDictionary *)debugAsyncModelingStorageState:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugAsyncModelingStorageState(_:));
/// A new default Store lookup for joint lifetime tests, not verified query authority.
- (void)debugLookupPermanentModelingRequest:(Core3DModelingPreparedRequest *)request
    completion:(void (^)(NSDictionary *))completion
    NS_SWIFT_NAME(debugLookupPermanentModelingRequest(_:completion:));
/// DEBUG-only actual private POSIX reservation; never runs production Apply.
- (BOOL)debugReserveModelingPreparedRequest:(Core3DModelingPreparedRequest *)request scenario:(NSInteger)scenario
    deliveryGate:(void (^_Nullable)(void (^_Nonnull)(void)))gate
    completion:(void (^_Nonnull)(NSDictionary *_Nonnull))completion
    NS_SWIFT_NAME(debugReserveModelingPreparedRequest(_:scenario:deliveryGate:completion:));
- (BOOL)debugConsumeReservedCapabilityWithoutGeometry:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugConsumeReservedCapabilityWithoutGeometry(_:));
- (BOOL)debugExpireModelingReservation:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugExpireModelingReservation(_:));
- (BOOL)debugInjectMismatchedModelingReservation:(Core3DModelingPreparedRequest *)request field:(NSInteger)field
    NS_SWIFT_NAME(debugInjectMismatchedModelingReservation(_:field:));
- (NSDictionary *)debugModelingReservationState:(Core3DModelingPreparedRequest *)request
    NS_SWIFT_NAME(debugModelingReservationState(_:));
- (NSData *_Nullable)debugMeterLengthUnitBinXCAFFixtureData;
//! Standalone fixture: saved profile binds its root but retains a different original unit.
- (NSData *_Nullable)debugUnitStaleProfileBinXCAFFixtureData;
- (NSData *_Nullable)debugGeometryStaleProfileBinXCAFFixtureData;
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugProfileDuplicateCapacityProbe:(NSInteger)mode;
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugProfileMirrorCapacityProbe:(NSInteger)mode;
//! Standalone BinXCAF fixture whose sole box has a negative-determinant root
//! location. Used to prove mesh exporters preserve outward winding.
- (NSData *_Nullable)debugNegativeLocationBinXCAFFixtureData;
//! Import a private STEP artifact through the production reader for physical
//! unit, assembly, name, and appearance round-trip assertions.
- (BOOL)debugImportSTEPAtURL:(NSURL *)url
    NS_SWIFT_NAME(debugImportSTEP(at:));
//! Malformed BinXCAF fixture with a present negative document length unit.
- (NSData *_Nullable)debugInvalidLengthUnitBinXCAFFixtureData;
//! Explicit current XCAF length unit, or nil for a legacy unitless document.
- (NSNumber *_Nullable)debugDocumentMetersPerUnit;
//! Authoritative OCAF history depth for migration/transaction assertions.
- (NSInteger)debugDocumentUndoCount;
//! CTO 27 Nov 04:10 item (1), step 3: the time cap (seconds) after which an import's remaining closed parts
//! stay meshes. A negative value restores the default (12 s). Process-wide; tests restore what they read.
- (double)debugImportSolidTimeCapSeconds;
- (void)debugSetImportSolidTimeCapSeconds:(double)seconds;
//! Row279a K3: bounded read-only document-evidence inspection of one exact
//! retained request key after an ordinary reopen. Descriptive only; it never
//! grants verified-receipt, replay or Undo authority, opens no OCAF command
//! and does no reservation/prepare/geometry work. A missing or different
//! native store reports Unavailable, never permission to retry.
- (Core3DModelingDocumentEvidence)inspectModelingDocumentEvidenceForRequest:(NSUUID *)requestID
    NS_SWIFT_NAME(inspectModelingDocumentEvidenceForRequest(_:));
//! Read-only observation of the actual native application's lifecycle/history.
//! These DEBUG diagnostics cannot authorize edits or persist an AI job.
//! Diagnostic fixed-memory mutation stamp; NOT a public edit token/readiness lease.
- (NSDictionary<NSString *, id> *_Nullable)debugNativeMutationStamp;
- (NSData *_Nullable)debugEnclosureBinXCAFFixturePlane:(NSInteger)plane width:(double)width fault:(NSInteger)fault
    NS_SWIFT_NAME(debugEnclosureFixture(plane:width:fault:));
+ (Core3DEnclosureDefinition *_Nullable)debugEnclosureDefinitionValues:(NSArray<NSNumber *> *)values
    NS_SWIFT_NAME(debugEnclosureDefinition(values:));
+ (NSArray<NSNumber *> *_Nullable)debugEncodedEnclosureDefinition:(Core3DEnclosureDefinition *)definition
    NS_SWIFT_NAME(debugEncodedEnclosure(_:));
+ (NSData *_Nullable)debugEnclosureFrameFixtureValues:(NSArray<NSNumber *> *)values state:(NSInteger)state
    NS_SWIFT_NAME(debugEnclosureFrameFixture(values:state:));
//! DEBUG fixture only: commit implicit transform defaults without notifying the
//! viewer revision, to prove an opening lease notices exact attribute presence.
- (BOOL)debugAuthorEnclosureTransformDefaultsWithoutRevision:(NSString *)identifier
    NS_SWIFT_NAME(debugAuthorEnclosureTransformDefaultsWithoutRevision(_:));
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugEnclosureCopyOwnershipState;
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugEnclosureDuplicateCapacityProbe:(NSInteger)mode;
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugEnclosureMirrorCapacityProbe:(NSInteger)mode;
- (NSDictionary<NSString *, id> *_Nullable)debugStoredEnclosureForEntityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredEnclosure(entityIdentifier:));
- (BOOL)debugStoredEnclosureRejectsFault:(NSInteger)mode entityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredEnclosureRejectsFault(_:entityIdentifier:));
+ (NSDictionary<NSString *, id> *)debugEnclosureValues:(NSArray<NSNumber *> *)input
    schema:(NSInteger)schema points:(NSArray<NSArray<NSNumber *> *> *)points cancelled:(BOOL)cancelled
    NS_SWIFT_NAME(debugEnclosure(values:schema:points:cancelled:));
+ (NSDictionary<NSString *, id> *)debugEnclosureUpdateValues:(NSArray<NSNumber *> *)input
    dimension:(NSInteger)dimension value:(double)value
    NS_SWIFT_NAME(debugEnclosureUpdate(values:dimension:value:));

//! Fixed detached sweep probes only. No document/selection/history authority.
+ (NSDictionary<NSString *, id> *)debugDetachedPlanarSweep:(NSInteger)fixture
    metersPerUnit:(double)metersPerUnit plane:(NSInteger)plane frame:(NSInteger)frame
    NS_SWIFT_NAME(debugDetachedPlanarSweep(fixture:metersPerUnit:plane:frame:));
+ (NSArray<NSDictionary<NSString *, id> *> *)debugDetachedPlanarSweepRejections;
+ (NSDictionary<NSString *, id> *)debugDetachedPlanarSweepCancellation;

//! Fixed detached ruled-loft probes only. No document or history authority.
+ (NSDictionary<NSString *, id> *)debugDetachedRectangularLoft:(NSInteger)fixture
    metersPerUnit:(double)metersPerUnit frame:(NSInteger)frame
    NS_SWIFT_NAME(debugDetachedRectangularLoft(fixture:metersPerUnit:frame:));
+ (NSArray<NSDictionary<NSString *, id> *> *)debugDetachedRectangularLoftRejections;
+ (NSDictionary<NSString *, id> *)debugDetachedRectangularLoftCancellation;
- (nullable NSDictionary<NSString *,id> *)debugStoredRectangularLoftForEntityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredRectangularLoft(entityIdentifier:));
- (nullable NSData *)debugSavedRectangularLoftAdmissionFixture:(NSInteger)fault;
+ (NSDictionary<NSString *,id> *)debugRectangularLoftCodecValues:(NSArray<NSNumber *> *)values;
+ (NSDictionary<NSString *,id> *)debugRectangularLoftFamilyBudget;


#if DEBUG
//! Entity identifier -> "sha256 byteCount" of each part as the project file would store it
//! (exact shape and every attribute through the file's own drivers). K16 check.
- (NSDictionary<NSString *, NSString *> *)debugPartDigests NS_SWIFT_NAME(debugPartDigests());
#endif
//! Read-only existing saved record and fixed malformed production-loader fixtures.
- (nullable NSDictionary<NSString *, id> *)debugStoredSweepForEntityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredSweep(entityIdentifier:));
- (nullable NSData *)debugSavedSweepAdmissionFixture:(NSInteger)fault;
- (BOOL)debugConfigureSavedSweepPairedWriteFailure;
- (BOOL)debugConfigureSavedSweepRebuildFault:(NSInteger)mode;
// Owned command probe: strict Read/Stage after an intentionally stale replacement;
// always aborts and checks the exact original. Never grants a rebind capability.
- (NSDictionary<NSString *,id> *)debugSavedSweepStrictBindingProbe;

//! Fixed raw OCAF component probes; no production sweep creation/load authority.
+ (NSDictionary<NSString *, id> *)debugSweepPersistenceScenario:(NSInteger)scenario
    NS_SWIFT_NAME(debugSweepPersistence(scenario:));

//! Pure native codec diagnostic; no live document or mutation authority.
+ (NSDictionary<NSString *, id> *)debugCurveProfileCodecValues:(NSArray<NSNumber *> *)values
    NS_SWIFT_NAME(debugCurveProfileCodec(values:));
+ (NSDictionary<NSString *, NSNumber *> *)debugProfileShellRequestCodec;
//! Read-only saved construction record from the actual OCAF object.
- (NSDictionary<NSString *, id> *_Nullable)debugStoredProfileDefinitionForEntityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredProfileDefinition(entityIdentifier:));
- (BOOL)debugStoredProfileRejectsFault:(NSInteger)mode entityIdentifier:(NSString *)identifier
    NS_SWIFT_NAME(debugStoredProfileRejectsFault(_:entityIdentifier:));
//! Private real-document lifecycle plus isolated policy saturation/thread fixtures.
+ (NSDictionary<NSString *, NSNumber *> *)debugNativeMutationLifecycle;
- (BOOL)debugStartLiveTransactionProbe;
- (void)debugFailNextDocumentAdoption;
- (void)debugSetDocumentReplacementPreparationFailure:(BOOL)preparation restorationAttempts:(NSInteger)restorationAttempts;
#ifdef DEBUG
- (void)debugPauseQueuedAssetAdoption:(BOOL)paused;
- (void)debugFailQueuedAssetCleanup:(NSUInteger)count;
- (NSDictionary<NSString *, id> *)debugQueuedAssetLoadState;
#endif
- (void)debugStopLiveTransactionProbe;
- (NSDictionary<NSString *, id> *_Nullable)debugLiveTransactionProbe;
//! Deterministic projected gestures through the production transform/commit
//! path, replacing only handle hit detection. 0 Move, 1 Rotate, 2 uniform
//! Scale, 3 axis Scale. Values begin at offset/degrees 0 or scale factor 1.
//! Each returned sample contains transformDelta and changedShapeCount.
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *_Nullable)
    debugReplayGesture:(NSInteger)mode axis:(NSInteger)axis
    values:(NSArray<NSNumber *> *)values
    NS_SWIFT_NAME(debugReplayGesture(mode:axis:values:));
//! Same projected samples, ending through production Cancel when requested.
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *_Nullable)
    debugReplayGesture:(NSInteger)mode axis:(NSInteger)axis
    values:(NSArray<NSNumber *> *)values cancel:(BOOL)cancel
    NS_SWIFT_NAME(debugReplayGesture(mode:axis:values:cancel:));
//! Opt-in 400 mm camera span / 100 mm handle radius in document model units.
//! Translation values remain model units; legacy overloads keep raw-unit scale.
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *_Nullable)
    debugReplayGesture:(NSInteger)mode axis:(NSInteger)axis
    values:(NSArray<NSNumber *> *)values cancel:(BOOL)cancel physicalScale:(BOOL)physicalScale
    NS_SWIFT_NAME(debugReplayGesture(mode:axis:values:cancel:physicalScale:));
//! R14F-5 check: the same projected samples, but the finger stays down (no lift, no cancel).
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *_Nullable)
    debugReplayGestureHeld:(NSInteger)mode axis:(NSInteger)axis
    values:(NSArray<NSNumber *> *)values
    NS_SWIFT_NAME(debugReplayGestureHeld(mode:axis:values:));
//! R14F-5 check: UIKit cancels the touch of the held drag (GLViewController touchesCancelled's
//! own route). YES when the drag was resolved as a lift, NO when it was cancelled.
- (BOOL)debugCancelRawTouchOfHeldGesture;
//! R14F-5 check: a second finger goes down at a drawable point (GLViewController touchesBegan's own
//! route for a touch that is not the first). NO when the viewer could not take it.
- (BOOL)debugBeginSecondRawTouchAtDrawablePoint:(CGPoint)point
    NS_SWIFT_NAME(debugBeginSecondRawTouch(atDrawablePoint:));
//! dc163dc4 review follow-up 1 check: the next debugReplayGesture puts the handles' centre this
//! fraction of the touch-down limit (1e-7 x the part's reach) off the part's origin, as rounding would.
- (void)debugSetNextReplayHandleCentreNudge:(double)fractionOfLimit
    NS_SWIFT_NAME(debugSetNextReplayHandleCentreNudge(fractionOfLimit:));
#ifdef DEBUG
//! Fable review 4421ac51 follow-up 7 check: opens saved file bytes with the safe BinXCAF reader and lists
//! every label as "entry|kind@GUID|value" lines, one per attribute (value: the attribute's Dump, or the 12
//! numbers of an XCAFDoc_Location). nil when the bytes do not open. Reads only.
- (NSArray<NSString *> *_Nullable)debugSavedFileInventory:(NSData *)data
    NS_SWIFT_NAME(debugSavedFileInventory(_:));
#endif
//! Review follow-up 2: a one-finger tap on a handle (mode as debugReplayGesture) through the
//! viewport's own touch path (touch-down, lift, tap). nil when no pixel finds the handle; else
//! the drawable "x" and "y" tapped.
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugTapHandleThroughTouchPath:(NSInteger)mode
    axis:(NSInteger)axis NS_SWIFT_NAME(debugTapHandleThroughTouchPath(mode:axis:));
//! Current XCAF visual-material table size for ownership/GC regressions.
- (NSInteger)debugVisualMaterialDefinitionCount;
- (NSDictionary<NSString *,id> *_Nullable)debugScalarPBREvidence:(NSString *)entity;
//! Opt-in DEBUG observation of a native-validated unbound root; grants no edit authority.
- (NSDictionary<NSString *,id> *_Nullable)debugScalarPBREvidence:(NSString *)entity
    allowUnboundMaterial:(BOOL)allowUnboundMaterial
    NS_SWIFT_NAME(debugScalarPBREvidence(_:allowUnboundMaterial:));
/// DEBUG: the engine's last colour refusal line (empty when none), without reading any part.
- (NSString *_Nullable)debugColourFailureText NS_SWIFT_NAME(debugColourFailureText());
- (BOOL)debugSeedScalarPBRCommonMismatch;
//! Lower the selected-object admission cap for aggregate texture-authoring
//! budget tests. Values above the production cap reset to that cap.
- (void)debugSetMaximumTextureAuthoringObjects:(NSUInteger)limit;
//! Lower the projected serialized texture-occurrence byte ceiling so budget
//! regressions can use small valid images. Values above 128 MiB reset to the
//! production ceiling.
- (void)debugSetMaximumSerializedTextureOccurrenceBytes:(NSUInteger)limit;
//! Lower the aggregate decoded unique-resource ceiling for writer tests.
- (void)debugSetMaximumDecodedTextureResourceBytes:(NSUInteger)limit;
//! Exercise production XCAF role wrappers without changing a document. Returns
//! decoded RGBA data and GPU/source identities for the same embedded image in
//! color and numeric roles; missing decoded data means numeric admission failed.
- (NSDictionary<NSString *, NSDictionary *> *_Nullable)
    debugTextureRolePreparation:(NSData *)data
    NS_SWIFT_NAME(debugTextureRolePreparation(_:));
//! Lower the immutable visual-material definition cap for batch replacement
//! tests. Values above 2048 reset to the production cap.
- (void)debugSetMaximumVisualMaterialDefinitions:(NSUInteger)limit;
//! Tighten the additional XCAF label allowance for copies in the current document.
- (void)debugSetAdditionalCopyLabelLimit:(NSUInteger)limit;
//! Remove cached face triangulations without remeshing. Texture assignment
//! must fail closed while texture removal remains available.
- (BOOL)debugClearSelectedCachedTriangulationsForTextureTest;
//! Renderer-only normal binding; never edits native material/history. Nil clears.
//! DEBUG-only immutable derivative: rebinds the captured AO resource as normal.
//! Modes 1–10 deliberately violate the DTO contract; 11 is an authored sign
//! variant; 12 retains frames without a map; 13/14 reverse culling and reflect
//! the node; 15 has mirrored UVs; 16 mixes culling; 17 mixes signs within a
//! triangle and must reject. Never edits the document.
//! Private OCAF documents through the production builder; does not adopt or edit the live project.
- (NSDictionary<NSString *, id> *)debugNativeAuthoredFrameRendering:(NSData *)archive replacement:(NSData *)replacement normalPNG:(NSData *)normalPNG mode:(NSInteger)mode
    NS_SWIFT_NAME(debugNativeAuthoredFrameRendering(_:replacement:normalPNG:mode:));
- (NSDictionary<NSString *, id> *)debugAuthoredFramePublications:(NSData *)archive replacement:(NSData *)replacement mode:(NSInteger)mode
    NS_SWIFT_NAME(debugAuthoredFramePublications(_:replacement:mode:));
- (Core3DSceneSnapshot *_Nullable)debugCaptureNormalMappedSceneSnapshot:(NSInteger)validationMode;
- (BOOL)debugSetPresentationNormalTexture:(NSData *_Nullable)data;
- (NSUInteger)debugPreparedNativeTangentArrayCount;
- (NSArray<NSNumber *> *)debugNormalTextureRecipes;
//! Isolated valid control0 or malformed normal-recipe cases1...6.
- (NSData *_Nullable)debugNormalRecipeBinXCAFFixtureData:(NSInteger)mode;
//! Private fixture bytes:0 unbound,1 mapped supplied,2...7 malformed,8 mixed supplied/unbound Mikk geometry.
- (NSData *_Nullable)debugSuppliedFrameBinXCAFFixture:(NSData *)archive normalPNG:(NSData *)normalPNG mode:(NSInteger)mode
    NS_SWIFT_NAME(debugSuppliedFrameBinXCAFFixture(_:normalPNG:mode:));
- (NSArray<NSDictionary<NSString *, id> *> *_Nullable)debugNativeSuppliedFrameState;
- (BOOL)debugSetNormalPresentationHidden:(BOOL)hidden;
//! Test-only XCAF visibility edit retaining the selected face and its TShape.
- (BOOL)debugSetSelectedFaceVisible:(BOOL)visible;
//! Standalone malformed BinXCAF fixture used to prove that loading rejects
//! external texture paths and preserves the active document on failure.
- (NSData *_Nullable)debugExternalTextureBinXCAFFixtureData;
//! BinXCAF fixture containing a visual-material attribute outside the material
//! tool table. Raw persistence sees it, so project validation must reject it.
- (NSData *_Nullable)debugOrphanVisualMaterialBinXCAFFixtureData;
//! Orphan material attributes on document Main and the TDF data root.
- (NSData *_Nullable)debugMainOrphanVisualMaterialBinXCAFFixtureData;
- (NSData *_Nullable)debugDataRootOrphanVisualMaterialBinXCAFFixtureData;
- (NSData *_Nullable)debugDataRootSiblingOrphanVisualMaterialBinXCAFFixtureData;
//! Standalone BinXCAF whose embedded texture declares INT32_MAX bytes. The
//! bounded retrieval driver must reject it before allocating the payload.
- (NSData *_Nullable)debugOversizedTextureLengthBinXCAFFixtureData;
//! Standalone BinXCAF with a reachable assembly-reference cycle.
- (NSData *_Nullable)debugCyclicAssemblyBinXCAFFixtureData;
//! Standalone nested BinXCAF assembly with two differently colored and
//! translated occurrences sharing one box definition.
- (NSData *_Nullable)debugSharedDefinitionAssemblyBinXCAFFixtureData;
//! Standalone BinXCAF with two free roots sharing the same assembly subtree.
- (NSData *_Nullable)debugSharedSubtreeMultipleRootsBinXCAFFixtureData;
//! Standalone assembly containing visible and hidden path/layer variants.
- (NSData *_Nullable)debugSavedGroupBinXCAFFixture:(NSInteger)mode;
- (NSData *_Nullable)debugHiddenAssemblyVisibilityBinXCAFFixtureData;
//! Standalone free located box used to verify TopoDS location ownership.
- (NSData *_Nullable)debugLocatedFreeShapeBinXCAFFixtureData;
//! Independent spline-aware metrics for native snap regression targets only.
- (NSDictionary<NSString *, id> *_Nullable)debugSplineSnapTargetMetrics:(NSString *)entity;
//! Read-only current-label and history-delta observation, including forgotten attributes.
//! A nil result means unavailable, never absent. Does not resolve or create an entity.
- (NSDictionary<NSString *, id> *)debugOrdinaryNamingHistoryState;
//! Test-only shorter native Undo window; ordinary production limits are untouched.
- (BOOL)debugSetOrdinaryNamingHistoryUndoLimit:(NSInteger)limit;
- (NSDictionary<NSString *, id> *_Nullable)debugObserveNamingSubtreeAtLabelEntry:(NSString *)entry
    NS_SWIFT_NAME(debugObserveNamingSubtree(labelEntry:));
//! Detached geometry query fixture; does not create or edit a document.
+ (NSDictionary<NSString *, id> *)debugGeometrySnapFixture:(NSInteger)fixture
    point:(NSArray<NSNumber *> *)point tolerance:(double)tolerance kinds:(NSUInteger)kinds
    NS_SWIFT_NAME(debugGeometrySnap(fixture:point:tolerance:kinds:));
+ (NSDictionary<NSString *, id> *)debugGeometryAxisSnapFixture:(NSInteger)fixture
    point:(NSArray<NSNumber *> *)point tolerance:(double)tolerance kinds:(NSUInteger)kinds
    axis:(NSArray<NSNumber *> *)axis
    NS_SWIFT_NAME(debugGeometryAxisSnap(fixture:point:tolerance:kinds:axis:));
//! Detached timing of the snap's cheap per-part work (CTO 18:40 point 1): 32-sided
//! prisms are made until their topology nodes reach `nodes`; each is then located,
//! boxed, counted and prepared as one Move drag step does for a part in reach.
//! Returns parts, nodes, seconds (all the per-part work) and prepareSeconds
//! (PrepareGeometrySnapTarget alone), each the fastest of three passes.
+ (NSDictionary<NSString *, id> *)debugGeometrySnapPrepareTimingForNodes:(NSInteger)nodes
    NS_SWIFT_NAME(debugGeometrySnapPrepareTiming(nodes:));
+ (NSDictionary<NSString *, id> *)debugFaceSketchFixture:(NSInteger)fixture
    cut:(BOOL)cut depth:(double)depth fault:(NSInteger)fault
    NS_SWIFT_NAME(debugFaceSketch(fixture:cut:depth:fault:));
//! Shared occurrences whose imported PBR definition also carries a legacy
//! app-authored preset/color override for precedence testing.
- (NSData *_Nullable)debugAuthoredLegacyAssemblyBinXCAFFixtureData;
//! Free cube with an explicitly styled face label; topology-changing tools
//! must reject it instead of silently discarding subshape appearance.
- (NSData *_Nullable)debugStyledSubshapeBinXCAFFixtureData;
//! Single 300-sided prism exceeding extrusion's synchronous v1 topology cap.
- (NSData *_Nullable)debugOversizedExtrusionSolidBinXCAFFixtureData;
//! A TopAbs_SOLID containing an intentionally open five-face shell. Project
//! loading admits the trusted fixture; face-tool admission must reject it via
//! its bounded source BRep validity proof.
- (NSData *_Nullable)debugInvalidBRepSolidBinXCAFFixtureData;
//! A solid with 96 occurrences of one shared shell. Unique topology is tiny,
//! while occurrence topology exceeds Bevel's synchronous source cap.
- (NSData *_Nullable)debugOccurrenceAmplifiedBevelSolidBinXCAFFixtureData;
//! Metadata-only fixture inspection (maximum 256 free roots). This does not
//! require renderer triangulations or weaken topology admission.
- (NSArray<NSString *> *_Nullable)debugFreeShapeEntityIdentifiers;
//! Lower the display traversal ceiling for bounded aggregate-budget tests.
- (void)debugSetMaximumDisplayTraversalNodes:(NSUInteger)limit;
//! Lower the leaf-presentation ceiling for all-or-nothing admission tests.
- (void)debugSetMaximumLeafPresentations:(NSUInteger)limit;
//! Lower the project-load topology ceiling and expose which validation path ran.
- (void)debugSetMaximumProjectTopologyValidationNodes:(NSUInteger)limit;
- (void)debugResetProjectTopologyValidationCounters;
- (NSUInteger)debugBoundedProjectTopologyValidationCount;
- (NSUInteger)debugGeometricBRepValidationCount;
//! Force cached-triangulation admission for full snapshots: 0 = normal,
//! 1 = missing, 2 = incompatible. This never mutates live OCAF/AIS state.
- (void)debugSetSceneSnapshotTriangulationFailureMode:(NSInteger)mode;
//! Full snapshot publication is forbidden from owning a mesher. These seams
//! prove it remains at zero independently from OpenGL presentation meshing.
- (void)debugResetSceneSnapshotMesherInvocationCount;
- (NSUInteger)debugSceneSnapshotMesherInvocationCount;
//! Fixed 70 x 70 x 10 mm box with a coplanar top boundary 10 mm from the back.
//! Creates independent test data; does not alter the live document or selection.
- (nullable NSData *)debugSplitBoundaryBinXCAFFixtureData:(double)metersPerUnit
    NS_SWIFT_NAME(debugSplitBoundaryBinXCAFFixtureData(metersPerUnit:));
//! Last published identity for the current document; zero when unavailable.
//! Safe during an owned preview and never publishes uncommitted geometry.
- (uint64_t)debugPublishedDocumentGeneration;
//! Last published model revision, not the current working document revision.
//! Check debugPublishedDocumentGeneration for availability; an empty model is 0.
- (uint64_t)debugPublishedModelRevision;
//! One-shot browser selection failure: 1 owner change, 2 gizmo, 3 rollback.
- (void)debugSetBrowserSelectionFailureMode:(NSInteger)mode;
//! Assign an invisible in-memory XCAF layer to the occurrence at the requested
//! accumulated X translation, then redraw the OpenGL fallback.
- (BOOL)debugHideOccurrenceWithInvisibleLayerAtTranslationX:(CGFloat)x
    NS_SWIFT_NAME(debugHideOccurrenceWithInvisibleLayer(translationX:));
//! Current OpenGL AIS shape presentation state. Test-only verification for
//! occurrence-local transforms and resolved fallback colors.
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *)
    debugDisplayedShapePresentationStates;
//! Bounded color evidence from the current OpenGL view after an actual redraw.
- (NSDictionary<NSString *, id> *_Nullable)debugViewportRGBA;
//! Round 10 (R10P-S11), picture checks only: YES draws committed boundaries built from now on
//! with the old fixed depth step; NO (default) with the perspective pull toward the eye.
+ (void)debugSetLegacyBoundaryDepthStep:(BOOL)legacy;
//! Fable review 22 P1, checks only: YES keys the selected outline's cache on the camera's
//! ProjectionState() counter (before the repair); NO (default) on the projection's values.
+ (void)debugSetSelectedOutlineKeyedOnProjectionCounter:(BOOL)legacy;
//! CTO 24 Nov 06:48, checks only: draw `count` whole frames back to back, each finished by a
//! one-pixel readback. Answers frames, wallSeconds, renderSeconds (inside RenderFrame) and
//! outlineRebuilds (selected-outline rebuilds in those frames); nil when nothing could be drawn.
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugDrawViewportFrames:(NSInteger)count
    NS_SWIFT_NAME(debugDrawViewportFrames(_:));
//! Round 10 (founder a, d), picture checks only: YES draws with OCCT's own fitted near plane
//! (before the repair); NO (default) with the near plane lifted toward the model for each frame.
+ (void)debugSetLegacyNearPlane:(BOOL)legacy;
//! Fable review 22 P2, checks only: YES lifts the near plane from the model alone, ignoring the floor grid.
+ (void)debugSetNearPlaneIgnoresFloor:(BOOL)legacy;
//! BASE-THUMB-COST (9 Dec), picture checks only: YES makes the library picture through the former
//! separate viewer (the reference to compare against); NO (default) through the live viewer.
+ (void)debugSetThumbnailUsesSeparateViewer:(BOOL)separate;
//! Pictures made through the live viewer since launch (checks only; 0 outside DEBUG).
+ (NSInteger)debugThumbnailLiveViewerShots;
- (NSDictionary<NSString *, NSNumber *> *)debugFramebufferStatistics;
//! Read-only last native tangent-preparation failure and render counters.
- (NSDictionary<NSString *, NSNumber *> *)debugNativeFramePreparationState;
//! Current OpenGL selection size. Assembly occurrences are expected to remain
//! zero after select-all because definition-addressed edits are unsafe.
- (NSInteger)debugSelectedShapeCount;
//! Renderer-independent topology-selection authority. The selected kind uses
//! 0 none, 1 object, 2 face, 3 edge, and 4 vertex. Topology indices are
//! zero-based; -1 means no exact single topology identity. Representation uses
//! -1 invalid, 0 legacy BRep, 1 BRep, and 2 TriangleMesh.
- (NSDictionary<NSString *, id> *)debugTopologySelectionState;
//! Read-only evidence for one exact selected cylindrical face. Uses the live
//! OCCT owner, independently of full render-snapshot availability; never picks.
- (NSDictionary<NSString *, id> *)debugMugLessonSelectedWallEvidence;
- (NSArray<NSString *> *)debugNativeFaceTapTrace;
//! Native picking diagnostic: projects a world-space point with the active
//! OCCT camera, then uses ordinary XOR selection; never selects by topology ID.
- (NSDictionary<NSString *, id> *)debugSelectAtWorldPointX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugSelectAtWorldPoint(x:y:z:));
//! Replay native touch begin/cancel/select with UIKit's rounded projected pixel.
//! DEBUG probe: which guard last refused a face colour or material ("none" when it went through).
- (NSString *)debugLastFacePBRRefusal;
- (NSDictionary<NSString *, id> *)debugTapAtWorldPointX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugTapAtWorldPoint(x:y:z:));
//! Fable review 20, check j: the same tap through the Move arrows' "select
//! behind" walk, as when a tap began on the selected part's arrows.
- (NSDictionary<NSString *, id> *)debugTapBehindMoveArrowsAtWorldPointX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugTapBehindMoveArrowsAtWorldPoint(x:y:z:));
//! Detection only, at UIKit's rounded projected pixel: the viewer's own hit
//! test (the MoveTo the Shell and Cut/Join/Overlap taps read), nothing selected.
//! Answers the detected part ("entity"), its face index and the face the exact
//! ray meets first on that part ("rayFace").
- (NSDictionary<NSString *, id> *)debugDetectAtWorldPointX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugDetectAtWorldPoint(x:y:z:));
//! Fable review 17, finding 4 (DEBUG): milliseconds the edge-on rule's exact
//! ray takes on one part of about faceCount faces; -1 when it could not run.
+ (double)debugEdgeOnRayMillisecondsWithFaceCount:(NSInteger)faceCount
    NS_SWIFT_NAME(debugEdgeOnRayMilliseconds(faceCount:));
//! Replay a reported camera eye without changing its direction or any model/selection state.
- (BOOL)debugMoveCameraEyeX:(double)x y:(double)y z:(double)z
    NS_SWIFT_NAME(debugMoveCameraEye(x:y:z:));
//! Turn the camera about its own up axis through its centre by degrees (Fable
//! review 17, finding 2: a view turned slightly off an exact top view).
- (BOOL)debugTurnCameraDegrees:(double)degrees
    NS_SWIFT_NAME(debugTurnCamera(degrees:));
//! Valid imported BRep fixture: Shell-3 cup with an upright R22/r4.5 half-ring.
- (nullable NSData *)debugJoinedHalfRingCupFixtureData;
- (nullable NSData *)debugHalfRingHandleFixtureData;


//! Test-only OCCT detection seam. Boundedly probes the drawable for one
//! committed presentation and leaves that owner as the current hover.
- (BOOL)debugDetectAnyDisplayedShape;
//! Publish a deterministic detected Face owner whose topology is canonical by
//! TShape/location but has the opposite orientation.
- (BOOL)debugDetectReversedFaceTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	faceTopologyIndex:(NSUInteger)faceTopologyIndex
	NS_SWIFT_NAME(debugDetectReversedFace(entityIdentifier:faceTopologyIndex:));
//! Edge counterpart to debugDetectReversedFace.
- (BOOL)debugDetectReversedEdgeTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex
	NS_SWIFT_NAME(debugDetectReversedEdge(entityIdentifier:edgeTopologyIndex:));
//! The first virtual Selectable read reports entityIdentifier while the next
//! reports foreignEntityIdentifier, constructing the otherwise impossible
//! DetectedInteractive/DetectedOwner mismatch for snapshot fail-closed tests.
- (BOOL)debugDetectAlternatingForeignSelectableEdgeWithEntityIdentifier:
			(NSString *)entityIdentifier
	foreignEntityIdentifier:(NSString *)foreignEntityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex
	NS_SWIFT_NAME(debugDetectAlternatingForeignSelectableEdge(entityIdentifier:foreignEntityIdentifier:edgeTopologyIndex:));
//! Boundedly finds one committed OCCT owner and selects it through the same XOR
//! path as a production tap. The accepted Object/Face/Edge mode determines the
//! selected topology kind; success requires one exact owner.
- (BOOL)debugSelectAnyDisplayedTopologyElement;
//! Deterministically publishes distinct zero-based Face owners for one exact
//! committed BRep presentation. This is the multi-selection counterpart to the
//! production tap seam and exists to prove raw-owner admission cardinality.
- (BOOL)debugSelectFaceTopologyIndicesWithEntityIdentifier:
            (NSString *)entityIdentifier
    faceTopologyIndices:(NSArray<NSNumber *> *)faceTopologyIndices
    NS_SWIFT_NAME(debugSelectFaceTopologyIndices(entityIdentifier:faceTopologyIndices:));
//! Publish one owner whose Face is the exact canonical presentation face with
//! only its orientation reversed. The owner remains attached to the canonical
//! presentation, proving face-tool admission rejects IsSame-but-not-IsEqual.
- (BOOL)debugSelectReversedFaceTopologyIndexWithEntityIdentifier:
            (NSString *)entityIdentifier
    faceTopologyIndex:(NSUInteger)faceTopologyIndex
    NS_SWIFT_NAME(debugSelectReversedFace(entityIdentifier:faceTopologyIndex:));
//! Deterministically publish exact canonical Edge owners for one BRep source.
- (BOOL)debugSelectEdgeTopologyIndicesWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndices:(NSArray<NSNumber *> *)edgeTopologyIndices
	NS_SWIFT_NAME(debugSelectEdgeTopologyIndices(entityIdentifier:edgeTopologyIndices:));
//! Publish an IsSame-but-orientation-reversed Edge owner.
- (BOOL)debugSelectReversedEdgeTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex
	NS_SWIFT_NAME(debugSelectReversedEdge(entityIdentifier:edgeTopologyIndex:));
//! Publish one valid Edge owner plus one owner whose edge belongs to the first
//! presentation but whose selectable is the second presentation.
- (BOOL)debugSelectValidAndForeignEdgeOwnersWithEntityIdentifier:
			(NSString *)entityIdentifier
	foreignEntityIdentifier:(NSString *)foreignEntityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex
	NS_SWIFT_NAME(debugSelectValidAndForeignEdgeOwners(entityIdentifier:foreignEntityIdentifier:edgeTopologyIndex:));
//! Negative-only raw-R2 driver: publishes one real edge from each of two
//! distinct native owners without clearing the first selection.
- (BOOL)debugSelectRawR2MixedOwnerEdges:(NSString *)firstEntity
    firstEdgeTopologyIndex:(NSUInteger)firstEdge
    secondEntity:(NSString *)secondEntity
    secondEdgeTopologyIndex:(NSUInteger)secondEdge
    NS_SWIFT_NAME(debugSelectRawR2MixedOwnerEdges(_:firstEdgeTopologyIndex:secondEntity:secondEdgeTopologyIndex:));
//! Read-only sealed-authority observation and genuine-capture pairing check.
//! It never returns, constructs, consumes, or republishes native authority.
- (NSDictionary<NSString *, NSNumber *> *)debugRawR2AuthorityObservation:
    (Core3DEdgeTreatmentRawTargetCaptureR2 *)target
    comparedWith:(nullable Core3DEdgeTreatmentRawTargetCaptureR2 *)other
    NS_SWIFT_NAME(debugRawR2AuthorityObservation(_:comparedWith:));
//! Facts-only observation of the exact production raw-R2 membership
//! classifier. It returns no shape, selection, snapshot, target or key.
- (NSDictionary<NSString *, id> *)debugObserveRawR2MembershipWithEntityIdentifier:
            (NSString *)entityIdentifier
    foreignEntityIdentifier:(NSString *)foreignEntityIdentifier
    edgeTopologyIndex:(NSUInteger)edgeTopologyIndex
    expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(debugObserveRawR2Membership(entityIdentifier:foreignEntityIdentifier:edgeTopologyIndex:expected:));
//! Change only the native picker mode, deliberately leaving the public cached
//! mode untouched. This proves shared tools fail closed when two individually
//! legal modes disagree about the active selection authority.
- (Core3DSelectionTypeChangeResult)
    debugTrySetNativeSelectionTypeWithoutPublicSync:
        (PrimitiveSelectionType)mode
    NS_SWIFT_NAME(debugTrySetNativeSelectionTypeWithoutPublicSync(_:));
//! Invoke the lower GL mutation boundaries directly, bypassing the public
//! controller's cancellation and authority checks. Active ledgers must still
//! reject both operations without changing document or selection state.
- (void)debugInvokeNativeSelectAll;
- (void)debugInvokeNativeDeleteSelected;
//! Delete: 1 partial stage, 2 throw after commit, 3 commit/first-abort open,
//! 4 two unavailable post-commit inspections. Zero clears the next fault.
- (BOOL)debugConfigureNativeDeleteFault:(NSInteger)mode;
- (NSInteger)debugNativeDeleteStagedRootCount;
//! K27 diagnostic: Delete guard * 100 + Pattern-original detach clause; 0 = committed.
- (NSInteger)debugNativeDeleteRefusalStage;
//! N04 diagnostic: the last Mesh copy guard reached (2-6 viewer, 10-19 source, 20+PreparationResult tessellation, 30 creation, 90 staged).
- (NSInteger)debugMeshCopyRejectStage;
//! READBACK B: how many committed commands left a joined or cut part whose record save would refuse (must stay 0).
+ (NSInteger)debugCommitReadbackFailureCount;
//! READBACK B red-first: one committed command puts a 13 x 17 x 19 box on the part (DEBUG only; NO otherwise).
- (BOOL)debugCommitWrongSolidOnEntity:(NSString *)entityIdentifier;
//! Byte-drift diagnostic: the last NamedShape records read from a file.
+ (NSString *)debugNamedShapeReadSummary;
//! Direct native gizmo access for cache-reconciliation regressions. Setting the
//! native value deliberately leaves the public cached tool untouched.
- (PrimitiveGizmoType)debugNativeGizmoType;
- (void)debugSetNativeGizmoTypeWithoutPublicSync:
    (PrimitiveGizmoType)type;
//! Deliberately drifts the first committed presentation without changing the
//! accepted enum, so same-mode authority repair can be verified.
- (BOOL)debugSetFirstDisplayedShapeSelectionMode:
    (PrimitiveSelectionType)mode;
//! Deliberately drifts the one committed presentation matching an exact entity
//! identifier. Ambiguous or missing presentation ownership fails closed.
- (BOOL)debugSetDisplayedShapeSelectionModeWithEntityIdentifier:
            (NSString *)entityIdentifier
    mode:(PrimitiveSelectionType)mode
    NS_SWIFT_NAME(debugSetDisplayedShapeSelectionMode(entityIdentifier:mode:));
//! Fail the next N topology transitions after requested presentation modes are
//! staged but before old selected/detected owners are cleared.
- (void)debugSetSelectionModeVerificationFailureCount:(NSUInteger)count;
//! Valid imported PBR material whose Common fallback owns an embedded PNG.
//! Scalar authoring must remain read-only until that texture is app-owned.
- (NSData *_Nullable)debugCommonTextureBinXCAFFixtureData;
//! Independent mixed common/PBR/color-only fixture for OBJ color conventions.
- (NSData *_Nullable)debugOBJColorConventionBinXCAFFixtureData;
//! Valid XCAF material with a normal map that schema v6 cannot represent.
//! Snapshot publication must fail closed so OCCT remains authoritative.
- (NSData *_Nullable)debugUnsupportedPBRTextureBinXCAFFixtureData;
//! Same fail-closed fixture shape with a metallic-roughness map.
- (NSData *_Nullable)debugUnsupportedMetallicRoughnessTextureBinXCAFFixtureData;
//! Supported imported emissive map with a nonzero factor. Clearing the map
//! must preserve that factor because it was not auto-promoted by Shapeyard.
- (NSData *_Nullable)debugImportedEmissiveTextureBinXCAFFixtureData;
//! Valid imported untextured PBR material with non-default alpha and culling.
- (NSData *_Nullable)debugMaskedDoubleSidedPBRBinXCAFFixtureData;
//! Valid imported PBR material proving that explicit opaque alpha and
//! front-face culling survive snapshot transport without normalization.
- (NSData *_Nullable)debugOpaqueFrontCulledPBRBinXCAFFixtureData;
#endif

- (void)addTestPrimitives;
//! Lesson "Do it for me" on a Bevel card (every build): picks the part's edges by topology number in Edge mode, as
//! taps would; NO (nothing picked) when the part, the mode or a number does not fit.
- (BOOL)lessonSelectEdgeTopologyIndicesWithEntityIdentifier:(NSString *)entityIdentifier
    edgeTopologyIndices:(NSArray<NSNumber *> *)edgeTopologyIndices
    NS_SWIFT_NAME(lessonSelectEdges(entityIdentifier:edgeTopologyIndices:));
//! The part's edges in topology order: a straight edge's ends [x0,y0,z0,x1,y1,z1] (placed, document units), an
//! empty array for any other edge.
- (NSArray<NSArray<NSNumber *> *> *)lessonEdgeSegmentsWithEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(lessonEdgeSegments(entityIdentifier:));

- (Core3DEdgeTreatmentCapture *)captureEdgeTreatment:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(captureEdgeTreatment(entityIdentifier:expected:));
- (Core3DEdgeTreatmentTargetCapture *)captureEdgeTreatmentTargets:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(captureEdgeTreatmentTargets(entityIdentifier:expected:));
- (Core3DFaceSelectorQuery *)resolveFaceSelector:(Core3DEdgeTreatmentSnapshot *)snapshot
    intent:(Core3DFaceSelectorIntent *)intent expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(resolveFaceSelector(_:intent:expected:));
- (Core3DFaceSelectorQuery *)resolveLegacyFaceSelector:(Core3DCylindricalCutProgramSnapshot *)snapshot
    intent:(Core3DFaceSelectorIntent *)intent expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(resolveLegacyFaceSelector(_:intent:expected:));
#ifdef DEBUG
- (Core3DFaceSelectorProbeResult *)debugFaceSelectorProof:(Core3DFaceSelectorFixture)fixture
    metersPerLocalUnit:(double)metersPerLocalUnit
    NS_SWIFT_NAME(debugFaceSelectorProof(_:metersPerLocalUnit:));
//! Raw native accounting observation only. Diagnostic shapes never acquire
//! document, receipt, selector or mutation authority.
- (Core3DB2TopologyBudgetObservation *)debugB2TopologyBudgetProbe:
    (Core3DB2TopologyBudgetScenario)scenario metersPerLocalUnit:(double)metersPerLocalUnit
    injection:(nullable Core3DB2TopologyBudgetInjection *)injection
    NS_SWIFT_NAME(debugB2TopologyBudgetProbe(_:metersPerLocalUnit:injection:));
//! F10 owner observation: begin arms a session bound to one owner scenario on
//! this controller (and an optional site/occurrence debt injection through the
//! real checked accounting API); the test then drives the REAL owner operation
//! APIs and end freezes the recorded phase ring into an immutable observation.
//! Returns 0 when the request is not an admissible owner observation (wrong
//! scenario family, corrupt seed, invalid injection) — a corrupt seed can
//! never enter an owner operation.
- (NSUInteger)debugBeginB2BudgetObservation:(Core3DB2TopologyBudgetScenario)scenario
    metersPerLocalUnit:(double)metersPerLocalUnit
    injection:(nullable Core3DB2TopologyBudgetInjection *)injection
    NS_SWIFT_NAME(debugBeginB2BudgetObservation(_:metersPerLocalUnit:injection:));
- (Core3DB2TopologyBudgetObservation *)debugEndB2BudgetObservation:(NSUInteger)token
    NS_SWIFT_NAME(debugEndB2BudgetObservation(_:));
#endif
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentAppend:(Core3DEdgeTreatmentSnapshot *)snapshot
    kind:(Core3DEdgeTreatmentKind)kind amountMM:(double)amountMM
    targets:(Core3DEdgeTreatmentTargetCapture *)targets expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentAppend(_:kind:amountMM:targets:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentSelectorAppend:
      (Core3DEdgeTreatmentSnapshot *)snapshot
    amountMM:(double)amountMM
    proof:(Core3DFaceSelectorProof *)proof
    expected:(Core3DSceneSnapshot *)expected
    completion:(void (^)(Core3DEdgeTreatmentResult *result))completion
    NS_SWIFT_NAME(beginEdgeTreatmentSelectorAppend(_:amountMM:proof:expected:completion:));
//! Proved chamfer append through the additive, explicitly versioned SYET
//! schema-3 contract: the native proof is the only authority, the issued step
//! carries kind Chamfer with its own newly issued receipt, and the schema-2
//! ConstantFillet receipt contract is unchanged.
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentSelectorChamferAppend:
      (Core3DEdgeTreatmentSnapshot *)snapshot
    amountMM:(double)amountMM
    proof:(Core3DFaceSelectorProof *)proof
    expected:(Core3DSceneSnapshot *)expected
    completion:(void (^)(Core3DEdgeTreatmentResult *result))completion
    NS_SWIFT_NAME(beginEdgeTreatmentSelectorChamferAppend(_:amountMM:proof:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentAmount:(Core3DEdgeTreatmentSnapshot *)snapshot
    featureIdentifier:(NSString *)featureIdentifier amountMM:(double)amountMM
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentAmount(_:featureIdentifier:amountMM:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentTargets:(Core3DEdgeTreatmentSnapshot *)snapshot
    featureIdentifier:(NSString *)featureIdentifier targets:(Core3DEdgeTreatmentTargetCapture *)targets
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentTargets(_:featureIdentifier:targets:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentRemoval:(Core3DEdgeTreatmentSnapshot *)snapshot
    featureIdentifier:(NSString *)featureIdentifier expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentRemoval(_:featureIdentifier:expected:completion:));
//! Typed selector-intent edit: re-proves the requested intent against the
//! replayed pre-step shape and replaces only that step's anchors and receipt;
//! the feature identity and amount are preserved.
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentSelectorIntentEdit:(Core3DEdgeTreatmentSnapshot *)snapshot
    featureIdentifier:(NSString *)featureIdentifier intent:(Core3DFaceSelectorIntent *)intent
    expected:(Core3DSceneSnapshot *)expected completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentSelectorIntentEdit(_:featureIdentifier:intent:expected:completion:));
#ifdef DEBUG
//! Arm the existing ordinary owner for this exact current R1 snapshot. The
//! request is one-shot and never opens, aborts or settles a transaction.
- (BOOL)debugArmRetainedEdgeTreatmentStageFault:(Core3DEdgeTreatmentSnapshot *)snapshot
    site:(Core3DDebugRetainedEdgeTreatmentFaultSite)site
    delivery:(Core3DDebugRetainedEdgeTreatmentFaultDelivery)delivery
    NS_SWIFT_NAME(debugArmRetainedEdgeTreatmentStageFault(_:site:delivery:));
- (Core3DDebugRetainedEdgeTreatmentFaultReceipt *_Nullable)
    debugRetainedEdgeTreatmentStageFaultReceipt:(Core3DEdgeTreatmentSnapshot *)snapshot
    NS_SWIFT_NAME(debugRetainedEdgeTreatmentStageFaultReceipt(_:));
//! Exact current source and SYET bytes for the SAB-N2 preservation proof.
- (NSDictionary<NSString *, NSData *> *_Nullable)
    debugObserveRetainedEdgeTreatmentBytes:(Core3DEdgeTreatmentSnapshot *)snapshot
    NS_SWIFT_NAME(debugObserveRetainedEdgeTreatmentBytes(_:));
#endif
- (void)cancelEdgeTreatment:(Core3DEdgeTreatmentOperation *)operation;
- (Core3DEdgeTreatmentCaptureR2 *)captureEdgeTreatmentR2:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected NS_SWIFT_NAME(captureEdgeTreatmentR2(_:expected:));
//! Capture selected native edges against the exact current R2 stage, then
//! return the same owner to Object mode. The returned authority is opaque,
//! native-owned and consumable by exactly one raw append attempt.
- (Core3DEdgeTreatmentRawTargetCaptureR2 *)captureEdgeTreatmentRawTargetsR2:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(captureEdgeTreatmentRawTargetsR2(_:expected:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentRawAppendR2:
    (Core3DEdgeTreatmentRawTargetCaptureR2 *)targets kind:(Core3DEdgeTreatmentKind)kind
    amountMM:(double)amountMM expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentRawAppendR2(_:kind:amountMM:expected:completion:));
//! Opens the consume-once transient raw-R2 command from a genuine selected-
//! edge capture. The immediate append API above remains unchanged.
- (Core3DEdgeTreatmentRawPreviewSessionR2 *)openEdgeTreatmentRawPreviewR2:
    (Core3DEdgeTreatmentRawTargetCaptureR2 *)targets expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(openEdgeTreatmentRawPreviewR2(_:expected:));
//! Builds and publishes one detached generation. Each operation settles its
//! callback once; superseded or cancelled worker completions never publish.
- (Core3DEdgeTreatmentOperation *)updateEdgeTreatmentRawPreviewR2:
    (Core3DEdgeTreatmentRawPreviewSessionR2 *)session kind:(Core3DEdgeTreatmentKind)kind
    amountMM:(double)amountMM expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentRawPreviewResultR2 *))completion
    NS_SWIFT_NAME(updateEdgeTreatmentRawPreviewR2(_:kind:amountMM:expected:completion:));
//! Commits the exact latest native Ready generation through the ordinary edit
//! lease. Duplicate Done and non-Ready sessions refuse without rebuilding.
- (Core3DEdgeTreatmentOperation *)commitEdgeTreatmentRawPreviewR2:
    (Core3DEdgeTreatmentRawPreviewSessionR2 *)session expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentRawPreviewResultR2 *))completion
    NS_SWIFT_NAME(commitEdgeTreatmentRawPreviewR2(_:expected:completion:));
- (Core3DEdgeTreatmentRawPreviewResultR2 *)cancelEdgeTreatmentRawPreviewR2:
    (Core3DEdgeTreatmentRawPreviewSessionR2 *)session
    NS_SWIFT_NAME(cancelEdgeTreatmentRawPreviewR2(_:));
- (nullable Core3DRetainedBooleanMigrationCaptureR2 *)captureRetainedBooleanMigrationR2:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(captureRetainedBooleanMigrationR2(_:expected:));
- (Core3DFaceSelectorQueryR2 *)resolveFaceSelectorR2:(Core3DEdgeTreatmentSnapshotR2 *)snapshot
    intent:(Core3DFaceSelectorIntent *)intent expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(resolveFaceSelectorR2(_:intent:expected:));
- (Core3DRetainedBooleanMigrationReviewR2 *)reviewRetainedBooleanMigrationR2:
    (Core3DRetainedBooleanMigrationCaptureR2 *)original
    request:(Core3DRetainedBooleanMigrationRequestR2 *)request expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(reviewRetainedBooleanMigrationR2(_:request:expected:));
- (Core3DEdgeTreatmentOperation *)beginRetainedBooleanMigrationR2:
    (Core3DRetainedBooleanMigrationCaptureR2 *)original
    request:(Core3DRetainedBooleanMigrationRequestR2 *)request
    proof:(Core3DRetainedBooleanMigrationProofR2 *)proof expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginRetainedBooleanMigrationR2(_:request:proof:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentSelectorAppendR2:
    (Core3DEdgeTreatmentSnapshotR2 *)original amountMM:(double)amountMM
    proof:(Core3DFaceSelectorProofR2 *)proof expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentSelectorAppendR2(_:amountMM:proof:expected:completion:));
//! Explicit R2 semantic Chamfer append. The native proof remains the sole
//! target authority; success upgrades only the treatment carrier to schema 3.
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentSelectorChamferAppendR2:
    (Core3DEdgeTreatmentSnapshotR2 *)original amountMM:(double)amountMM
    proof:(Core3DFaceSelectorProofR2 *)proof expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentSelectorChamferAppendR2(_:amountMM:proof:expected:completion:));
- (Core3DEdgeTreatmentOperation *)beginEdgeTreatmentEditR2:(Core3DEdgeTreatmentSnapshotR2 *)original
    edit:(Core3DRetainedBooleanEditR2 *)edit expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginEdgeTreatmentEditR2(_:edit:expected:completion:));
- (nullable Core3DRetainedBooleanEnrollmentCaptureR2 *)captureRetainedBooleanEnrollmentR2:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(captureRetainedBooleanEnrollmentR2(_:expected:));
- (Core3DRetainedBooleanEnrollmentReviewR2 *)reviewRetainedBooleanEnrollmentR2:
    (Core3DRetainedBooleanEnrollmentCaptureR2 *)original
    request:(Core3DRetainedBooleanEnrollmentRequestR2 *)request expected:(Core3DSceneSnapshot *)expected
    NS_SWIFT_NAME(reviewRetainedBooleanEnrollmentR2(_:request:expected:));
- (Core3DEdgeTreatmentOperation *)beginRetainedBooleanEnrollmentR2:
    (Core3DRetainedBooleanEnrollmentCaptureR2 *)original
    proof:(Core3DRetainedBooleanEnrollmentProofR2 *)proof expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DEdgeTreatmentResult *))completion
    NS_SWIFT_NAME(beginRetainedBooleanEnrollmentR2(_:proof:expected:completion:));

- (void)sendNotifyUIState:(UIStateChanging)state NS_REFINED_FOR_SWIFT;
- (void)viewWillUpdateUIState:(UIStateChanging)state;
- (void)viewDidSetup;
//! Called before the first raw primary touch can invalidate the viewport.
//! Coordinates use top-left-origin drawable pixels.
- (void)viewWillBeginPrimaryInteractionAtDrawablePoint:(CGPoint)point
                                          drawableSize:(CGSize)drawableSize
    NS_SWIFT_NAME(viewWillBeginPrimaryInteraction(atDrawablePoint:drawableSize:));
//! Called once after the last raw touch ends or is cancelled and OCCT has
//! committed or rolled back its authoritative interaction.
- (void)viewDidEndPrimaryInteractionCancelled:(BOOL)cancelled
    NS_SWIFT_NAME(viewDidEndPrimaryInteraction(cancelled:));
//! Called once for a recognized viewport tap, before OCCT applies its existing
//! selection semantics. Coordinates use top-left-origin drawable pixels.
- (void)viewWillSelectAtDrawablePoint:(CGPoint)point
                         drawableSize:(CGSize)drawableSize
    NS_SWIFT_NAME(viewWillSelect(atDrawablePoint:drawableSize:));
//! Called synchronously after Core3D finalizes selection, gizmo, and related
//! presentation state, before the debounced UI-state notification. Renderer
//! clients should re-evaluate fallback policy and capture a full presentation
//! snapshot rather than republishing a camera-only frame.
- (void)viewDidChangeViewportPresentationState;
//! Called on the main queue after a transient modeling parameter changes only
//! its bounded presentation overlay. Delivery may occur after the current
//! event turn. Renderer clients may republish that overlay against
//! their last compatible committed-scene snapshot; if no compatible base
//! exists, they should fall back to a full capture.
- (void)viewDidChangeViewportPresentationOverlay;
//! Called after the native viewport has been invalidated. Subclasses should
//! coalesce work and must not synchronously recapture full geometry per call.
- (void)viewDidInvalidateSceneSnapshot;
//! Called after a successful native draw and renderbuffer presentation. This
//! does not consume or replace observeNativeViewportPresentation ownership.
- (void)viewDidPresentNativeViewport;
- (void)viewDidAssetModify;
- (void)viewDidLoadFromBundle;
- (void)viewDidFailToLoadFromBundle:(Core3DAssetLoadResult)result
    NS_SWIFT_NAME(viewDidFailToLoadFromBundle(_:));

@end

NS_ASSUME_NONNULL_END

#import <Core3D/Core3DPatternCreationOpening.h> // PC-D2-C: D2 creation-opening registration (one additive line).
#import <Core3D/Core3DPatternAIReadback.h> // D719: DEBUG-only actual-label observation.
#import <Core3D/Core3DFeaturePatternCreationOpening.h> // PC-D4-C production creator registration.
#import <Core3D/Core3DAuthoredParameterOpening.h> // N0 shared authored-parameter authority.
