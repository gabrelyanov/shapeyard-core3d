// Copyright (c) 2017 OPEN CASCADE SAS
//
// This file is part of the examples of the Open CASCADE Technology software library.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE

#ifndef GLViewController_h
#define GLViewController_h

#import <UIKit/UIKit.h>
#import <Core3D/PrimitiveType.h>
#import <Core3D/PrimitiveSelectionType.h>
#import <Core3D/PrimitiveGizmoType.h>
#import <Core3D/ExportType.h>
#import <Core3D/ModelPart.h>

#import "Core3DViewer.h"
#import "GLViewControllerProtocol.h"

#include "OrthoProjectionType.h"
#import "../UI/Core3DViewController.h"

NS_ASSUME_NONNULL_BEGIN

//! OpenGL view controller
@interface GLViewController : UIViewController {
    std::shared_ptr<core3d::Core3DViewer> _viewer;
    BOOL _isPreviewMode;
	BOOL _isConstructorMode;
}

@property (nonatomic, weak, nullable) id<GLViewControllerProtocol> delegate;
@property (nonatomic, assign, readonly) BOOL isPreviewMode;
/// While a tool waits for the user to tap a part (Subtract, Union), a tap
/// that lands on the selected part's move arrows picks the part behind them;
/// a drag that starts on an arrow still moves the selection. Off by default.
/// (Plain selection of whole parts lets such a tap through without this.)
@property (nonatomic, assign) BOOL tapsSelectThroughManipulator;
@property (nonatomic, assign, readonly) NSUInteger renderedFrameCount;
@property (nonatomic, assign, readonly) CGSize drawableSize;
@property (nonatomic, assign, readonly, getter=isRenderLoopRunning) BOOL renderLoopRunning;
@property (nonatomic, assign, readonly) NSInteger renderingAPIVersion;

-(std::shared_ptr<core3d::Core3DViewer>) viewer;
-(BOOL) Draw;
-(void) Setup;
- (void)requestRender;
/// Clean view (CTO 29 Nov 16:20): YES hides the grid, the axis lines and the black edge lines of
/// unselected parts and paints one plain mid-grey background; NO brings the normal look back.
/// A view state only: never written to the document, an export or Undo.
- (void)setCleanViewLook:(BOOL)clean;
- (BOOL)isCleanViewLook;
#ifdef DEBUG
/// cleanon, grid, triad, outlines (parts whose black edge lines are drawn now).
- (NSDictionary<NSString *, NSNumber *> *)debugCleanViewState;
#endif

- (void)addTestPrimitives;
- (void)addPrimitive:(PrimitiveType)primitiveType;
- (void)addPrimitivesFromJSON:(NSString *)json;

- (Core3DSelectionTypeChangeResult)
    trySetSelectionType:(PrimitiveSelectionType)type;
- (void)setSelectionType:(PrimitiveSelectionType)type;
- (void)setSelectedEdgeAppearanceColor:(UIColor *)color widthPoints:(CGFloat)width;
- (void)setSelectedSurfaceAppearanceColor:(UIColor *)color widthPoints:(CGFloat)width faceWashOpacity:(CGFloat)opacity;
- (PrimitiveSelectionType)getSelectionType;
- (void)setGizmoType:(PrimitiveGizmoType)type;
- (PrimitiveGizmoType)getGizmoType;

- (void)setGizmo:(Handle(Core3DManipulator))manipulator;
- (void)setPrimitiveTransparent:(Handle(AIS_InteractiveObject))primitive transparent:(bool)set;

- (void)selectLastObject;
- (void)selectAll;
- (void)deleteSelected;
- (void)duplicateSelected;
- (BOOL)hasUnresolvedDuplicate;
- (BOOL)hasUnresolvedEdit;
- (BOOL)hasUnresolvedOrdinaryEdit;
- (BOOL)prepareOrdinaryEditForDocumentClose;
- (void)deselectAll;
//! Internal native planning readiness; preview/gallery and constructor views
//! never issue production model-edit permission.
- (BOOL)canIssueModelingPlanningContext;
//! Holding variant of canIssueModelingPlanningContext: identical except the
//! given opening's own live native opening context is the one tolerated
//! blocker. A nil, foreign, settled or inactive opening — and every other
//! existing blocker — still refuses.
- (BOOL)canIssueModelingPlanningContextHoldingSplineProfileOpening:(Core3DSplineProfileEditingOpening *)opening;
- (void)refreshSelectionState;
- (BOOL)isSelected;

- (void)fitAll;
- (void)setPreviewMode;

- (BOOL)isEmptyOfDisplayedObjects;
- (NSInteger)numberOfDisplayedShapes;
- (NSInteger)numberOfDetectedEdges;

- (void)setChamfer:(CGFloat)value;
- (BOOL)canBeginRound;
- (BOOL)beginRound;
- (BOOL)setRoundRadius:(CGFloat)radius;
- (double)roundMetersPerUnit;
- (double)roundMaximumRadiusMM;
- (double)bevelMetersPerUnit;
- (Core3DRoundFailureObservation)roundFailureObservation;
- (BOOL)applyChamfer;
- (BOOL)cancelChamfer;
- (BOOL)canApplyChamfer;
- (BOOL)hasActiveBevel;
- (double)getExtrusionMetersPerUnit;
- (BOOL)setExtrusion:(CGFloat)value;
- (BOOL)applyExtrusion;
- (BOOL)cancelExtrusion;
- (BOOL)canApplyExtrusion;
//! Measure: [x, y, z] metres of the shown push/pull preview solid's local
//! axis extents (saved uniform scale included); nil without a preview.
- (NSArray<NSNumber *> *_Nullable)extrusionPreviewSizeMeters;
//! Straight edges of the captured push/pull face in engine order, each
//! @{@"side": @"+Y", @"length": model units}. Empty when no face is captured.
- (NSArray<NSDictionary<NSString *, id> *> *)extrusionSplitEdges;
//! Split mode: the extrusion value becomes the split line's offset from this
//! edge. -1 returns to push/pull. Discards any open preview.
- (BOOL)setExtrusionSplitReferenceEdge:(NSInteger)index;
- (NSInteger)extrusionSplitReferenceEdge;
//! Lamp S6-F3: the name the next extrusion Apply stores on an unnamed part (see ShapeInteractor).
- (BOOL)setExtrusionKeptName:(NSString *)name;
- (Core3DShellParameters)getShellParameters;
- (BOOL)setShellThickness:(CGFloat)thickness;
- (BOOL)applyShell;
- (BOOL)cancelShell;
- (BOOL)canApplyShell;
- (BOOL)hasActiveShell;
- (BOOL) applyMirror;
- (BOOL) cancelMirror;
- (BOOL)beginMirrorPlanePicking;
- (BOOL)cancelMirrorPlanePicking;
- (BOOL)isPickingMirrorPlane;
- (BOOL)hasCustomMirrorPlane;
//! Preview a world plane; offset is in document model units. Commit with tryApplyMirror.
- (BOOL)tryMirrorWorldPlaneWithNormalAxis:(Core3DMirrorAxis)axis offset:(double)offset
    NS_SWIFT_NAME(tryMirrorWorldPlane(normalAxis:offset:));
- (BOOL)setMirrorPlaneOffset:(CGFloat)offset;
- (Boundaries)getMirrorPlaneOffsetBoundaries;
- (BOOL)resetMirrorPlane;
- (Core3DLinearArrayParameters)getLinearArrayParameters;
- (BOOL)setLinearArrayAxis:(Core3DLinearArrayAxis)axis;
- (BOOL)setLinearArrayCount:(NSInteger)count;
- (BOOL)setLinearArrayRows:(NSInteger)rows;
- (BOOL)setLinearArraySpacing:(CGFloat)spacing;
- (BOOL)applyLinearArray;
- (BOOL)cancelLinearArray;
- (BOOL)canApplyLinearArray;
- (BOOL)hasActiveLinearArray;
- (Core3DRadialArrayParameters)getRadialArrayParameters;
- (Core3DRadialArrayReferenceAuthority)getRadialArrayReferenceAuthority;
- (Core3DRadialArrayReferenceAuthority)
    getRadialArrayReferenceAuthorityWithPivotSpace:
        (Core3DReferenceSpace)pivotSpace
    directionSpace:(Core3DReferenceSpace)directionSpace
    expectedAuthorityToken:(uint64_t)expectedAuthorityToken;
- (BOOL)setRadialArrayCount:(NSInteger)count;
- (BOOL)setRadialArraySweepDegrees:(double)sweepDegrees;
- (Core3DRadialArrayReferenceEditResult)setRadialArrayReferenceAxis:
    (Core3DReferenceAxisValue)axis
    expectedAuthorityToken:(uint64_t)expectedAuthorityToken;
- (Core3DRadialArrayReferenceEditResult)
    resetRadialArrayReferenceAxisWithExpectedAuthorityToken:
        (uint64_t)expectedAuthorityToken;
- (BOOL)applyRadialArray;
- (BOOL)cancelRadialArray;
- (BOOL)canApplyRadialArray;
- (BOOL)hasActiveRadialArray;
- (BOOL) applySubtract;
- (BOOL) cancelSubtract;
- (BOOL) applyUnion;
- (BOOL) cancelUnion;
- (BOOL) applyIntersect;
- (BOOL) cancelIntersect;
- (BOOL) canApplyBoolean;
- (BOOL) hasActiveBoolean;
- (BOOL) hasTrialMirrorObjects;
//! Lesson "Do it for me" (every build): picks a part's edges by their topology numbers in Edge mode, the same exact
//! owners a tap makes; NO when the part, the mode or a number does not fit (nothing is picked then).
- (BOOL)lessonSelectEdgeTopologyIndicesWithEntityIdentifier:(NSString *)entityIdentifier
	edgeTopologyIndices:(NSArray<NSNumber *> *)edgeTopologyIndices;
//! One entry per edge of the part, in topology order: a straight edge's two ends [x0,y0,z0,x1,y1,z1] in the
//! part's placed coordinates (document units), an empty array for any other edge; empty when the part is not found.
- (NSArray<NSArray<NSNumber *> *> *)lessonEdgeSegmentsWithEntityIdentifier:(NSString *)entityIdentifier;
- (nullable NSArray<NSNumber *> *)outsideCornerEdgesOfPickedFace;
#ifdef DEBUG
//! Test only: build no selection outline, so the engine highlight fallback draws instead.
- (void)debugSetForceSelectionOutlineFallback:(BOOL)force;
//! Test only: the colour (r, g, b) the engine highlight would draw the first selected part in.
- (nullable NSArray<NSNumber *> *)debugSelectedPartHighlightRGB;
//! Test only (section 10 item 6): pickedEdges (picked edge owners), edgeStyle (they draw in the picked-edge
//! style), heldEdges (edges the overlay holds while a tool hides the pick), heldWidthPixels, edgeWidthPixels, scale.
- (NSDictionary<NSString *, NSNumber *> *)debugPickedEdgeDrawState;
- (void)debugRequestRender;
//! R14F-5 check: ends a held handle drag the way touchesCancelled does. YES when it was resolved as a lift.
- (BOOL)debugResolveCancelledRawTouch;
//! R14F-5 check: a second finger goes down at a drawable point while the first may hold a handle
//! drag; runs exactly the engine side of touchesBegan for a touch that is not the first.
- (BOOL)debugBeginSecondRawTouchAtDrawablePoint:(CGPoint)point;
- (BOOL)debugTapThroughTouchPathAtDrawablePoint:(CGPoint)point;
- (void)debugSetDuplicateCommitMode:(NSInteger)mode;
- (void)debugSetMaximumDisplayTraversalNodes:(NSUInteger)limit;
- (void)debugSetMaximumLeafPresentations:(NSUInteger)limit;
- (void)debugSetMaximumProjectTopologyValidationNodes:(NSUInteger)limit;
- (void)debugResetProjectTopologyValidationCounters;
- (NSUInteger)debugBoundedProjectTopologyValidationCount;
- (NSUInteger)debugGeometricBRepValidationCount;
- (NSInteger)debugSelectedShapeCount;
- (NSDictionary<NSString *, id> *)debugTopologySelectionState;
- (NSArray<NSString *> *)debugNativeFaceTapTrace;
- (BOOL)debugDetectAnyDisplayedShape;
- (BOOL)debugDetectReversedFaceTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	faceTopologyIndex:(NSUInteger)faceTopologyIndex;
- (BOOL)debugDetectReversedEdgeTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex;
- (BOOL)debugDetectAlternatingForeignSelectableEdgeWithEntityIdentifier:
			(NSString *)entityIdentifier
	foreignEntityIdentifier:(NSString *)foreignEntityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex;
- (BOOL)debugSelectAnyDisplayedTopologyElement;
- (BOOL)debugSelectFaceTopologyIndicesWithEntityIdentifier:
            (NSString *)entityIdentifier
    faceTopologyIndices:(NSArray<NSNumber *> *)faceTopologyIndices;
- (BOOL)debugSelectReversedFaceTopologyIndexWithEntityIdentifier:
            (NSString *)entityIdentifier
    faceTopologyIndex:(NSUInteger)faceTopologyIndex;
- (BOOL)debugSelectEdgeTopologyIndicesWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndices:(NSArray<NSNumber *> *)edgeTopologyIndices;
- (BOOL)debugSelectReversedEdgeTopologyIndexWithEntityIdentifier:
			(NSString *)entityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex;
- (BOOL)debugSelectValidAndForeignEdgeOwnersWithEntityIdentifier:
			(NSString *)entityIdentifier
	foreignEntityIdentifier:(NSString *)foreignEntityIdentifier
	edgeTopologyIndex:(NSUInteger)edgeTopologyIndex;
- (BOOL)debugSelectRetainedOperationPresentation;
- (BOOL)debugSetFirstDisplayedShapeSelectionMode:
    (PrimitiveSelectionType)mode;
- (BOOL)debugSetDisplayedShapeSelectionModeWithEntityIdentifier:
            (NSString *)entityIdentifier
    mode:(PrimitiveSelectionType)mode
    NS_SWIFT_NAME(debugSetDisplayedShapeSelectionMode(entityIdentifier:mode:));
- (void)debugSetSelectionModeVerificationFailureCount:(NSUInteger)count;
- (NSDictionary<NSString *, NSNumber *> *)debugMirrorState;
- (void)debugSetMirrorTransactionFailureCount:(NSUInteger)count;
- (void)debugSetMirrorAbortFailureCount:(NSUInteger)count;
- (void)debugSetMirrorEraseFailureCount:(NSUInteger)count;
- (void)debugSetMirrorReferenceEraseFailureCount:(NSUInteger)count;
- (void)debugSetMirrorCommitMode:(NSInteger)mode;
- (void)debugSetMirrorPostCommitInspectFailureCount:(NSUInteger)count;
- (void)debugSetMaximumMirrorTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumMirrorReferenceTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumMirrorReferenceFaces:(NSUInteger)limit;
- (BOOL)debugMutateFirstMirrorSourcePersistedTransform;
- (BOOL)debugTryMirrorPlaneWithEntityIdentifier:(NSString *)entityIdentifier
                              faceTopologyIndex:(NSInteger)faceTopologyIndex
                                         offset:(CGFloat)offset;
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
- (NSDictionary<NSString *, NSNumber *> *)debugRadialArrayState;
- (void)debugSetRadialArrayBeginOwnedCommandMismatchCount:(NSUInteger)count;
- (void)debugSetRadialArrayTransactionFailureCount:(NSUInteger)count;
- (void)debugSetRadialArrayAbortFailureCount:(NSUInteger)count;
- (void)debugSetRadialArrayEraseFailureCount:(NSUInteger)count;
- (void)debugSetRadialArrayApplyCommitMode:(NSInteger)mode;
- (void)debugSetRadialArrayPostCommitInspectMode:(NSInteger)mode;
- (void)debugSetRadialArrayProfileCopyFault:(NSInteger)mode;
- (void)debugSetMaximumRadialArrayTopologyNodes:(NSUInteger)limit;
- (BOOL)debugMutateRadialArraySourcePersistedTransform;
- (void)debugSetRadialArrayReferenceEditCommitMode:(NSInteger)mode;
- (void)debugSetExtrusionCommitMode:(NSInteger)mode;
- (void)debugSetExtrusionAbortFailureCount:(NSUInteger)count;
- (void)debugSetExtrusionPostCommitInspectFailureCount:(NSUInteger)count;
- (NSDictionary<NSString *, NSNumber *> *)debugExtrusionState;
- (BOOL)debugBeginShellWithEntityIdentifier:(NSString *)entityIdentifier
                          faceTopologyIndex:(NSUInteger)faceTopologyIndex;
- (NSDictionary<NSString *, NSNumber *> *)debugShellState;
- (void)debugSetShellPreviewWorkerBlocked:(BOOL)blocked;
- (void)debugSetMaximumShellCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumShellResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetShellTransactionFailureCount:(NSUInteger)count;
- (void)debugSetShellAbortFailureCount:(NSUInteger)count;
- (void)debugSetShellPreviewEraseFailureCount:(NSUInteger)count;
- (void)debugSetShellCommitMode:(NSInteger)mode;
- (void)debugSetShellPostCommitInspectFailureCount:(NSUInteger)count;
- (BOOL)debugMutateShellSourcePersistedTransform;
- (BOOL)debugMutateShellSourcePersistedShape;
- (NSDictionary<NSString *, NSNumber *> *)debugBevelState;
- (void)debugSetBevelPreviewWorkerBlocked:(BOOL)blocked;
- (void)debugSetMaximumBevelCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBevelResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBevelResultSolids:(NSUInteger)limit;
- (void)debugSetBevelTransactionFailureCount:(NSUInteger)count;
- (void)debugSetBevelCancelDiscardFailureCount:(NSUInteger)count;
- (BOOL)debugMutateFirstBevelSourcePersistedTransform;
- (NSDictionary<NSString *, NSNumber *> *)debugBooleanPreviewState;
- (void)debugSetBooleanPreviewWorkerBlocked:(BOOL)blocked;
- (void)debugSetMaximumBooleanCaptureTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBooleanResultTopologyNodes:(NSUInteger)limit;
- (void)debugSetMaximumBooleanResultSolids:(NSUInteger)limit;
- (void)debugSetBooleanTransactionFailureCount:(NSUInteger)count;
- (void)debugSetBooleanMetadataFailurePhase:(NSUInteger)phase;
- (void)debugSetBooleanAbortFailureCount:(NSUInteger)count;
- (void)debugSetBooleanPostCommitInspectFailureCount:(NSUInteger)count;
- (NSArray<NSDictionary<NSString *, NSNumber *> *> *)
    debugDisplayedShapePresentationStates;
- (NSDictionary<NSString *, id> *_Nullable)debugViewportRGBA;
//! Round 10 (R10P-S11): YES draws committed boundaries built from now on with the old fixed
//! depth step instead of the perspective pull toward the eye. Picture checks only.
+ (void)debugSetLegacyBoundaryDepthStep:(BOOL)legacy;
//! Fable review 22 P1, checks only: YES keys the selected outline's cache on the camera's
//! ProjectionState() counter again (before the repair); NO (default) on the projection's values.
+ (void)debugSetSelectedOutlineKeyedOnProjectionCounter:(BOOL)legacy;
//! CTO 24 Nov 06:48, checks only: draw `count` frames back to back (each finished by a one-pixel
//! readback); answers frames, wallSeconds, renderSeconds and outlineRebuilds (selected outline).
- (NSDictionary<NSString *, NSNumber *> *_Nullable)debugDrawFrames:(NSInteger)count;
- (NSDictionary<NSString *, NSNumber *> *)
    debugFramebufferStatistics;
- (NSDictionary<NSString *, NSNumber *> *)debugHistoryDrawingCosts;
#endif

- (void) setConstructorMode;

- (void)setOrthoProjection:(OrthoProjectionType)orthoType;

- (void)undo;
//! AI disposal needs the real transition result, including failed restoration,
//! rather than inferring success from the changed OCAF depth.
- (BOOL)undoCommittedModelingHistoryIfCurrent:(const std::function<bool()>&)current;
- (void)redo;

- (void)assetData:(void(^)(NSData *_Nullable))completion;
/// Would Home's save succeed right now? 1 yes, 0 no, -1 cannot be told now (a tool or a
/// preview is open). Main thread, synchronous; the same check assetData: runs.
- (NSInteger)core3d_documentWouldSave;
/// The committed document as file bytes, now (M16-2): the same write and read-back check as
/// assetData:, but synchronous on the main thread, so a caller can keep what is applied before a
/// tool's preview takes the document. nil when it would not save, or while a tool or a preview
/// already holds the document.
- (NSData *_Nullable)core3d_committedDocumentDataNow;
/// Check seam (Debug builds; no effect otherwise): the next `count` probes of a document that
/// does save answer 0. assetData is not affected.
+ (void)debugSetForcedSaveProbeFailures:(NSInteger)count;
- (void)setAssetData:(NSData *_Nonnull)data completion:(void(^)(Core3DAssetLoadResult result))completion;
- (void)setAssetFileURL:(NSURL *_Nonnull)assetFileURL
      expectedByteCount:(unsigned long long)expectedByteCount
          expectedSHA256:(NSString *_Nonnull)expectedSHA256
              completion:(void(^)(Core3DAssetLoadResult result))completion;
- (NSData *_Nullable)thumbData;
/// Lesson-start warm-up for the library picture (BASE-THUMB-COST, CTO 10 Dec 01:00): one throw-away
/// off-screen shot, nothing saved, the model and Undo untouched. NO when it could not draw.
- (BOOL)warmUpThumbnail;
- (BOOL)saveSnapshot;
- (NSURL *_Nullable)exportWithType:(ExportType)exportType;
- (void) cancellTouchEvents;

-(NSString*) statusString;

@end

NS_ASSUME_NONNULL_END

//! Internal unwrap for the holding planning-context predicates only. Returns
//! the opening's retained native opening context while the opening is live
//! (Open or Prepared), null otherwise; the viewer predicate re-proves
//! ownership, document identity, markers and active-context currency.
//! Implemented in Core3DNativeOpenings.mm beside the @package ivars.
@interface Core3DSplineProfileEditingOpening (Core3DNativeOpeningHold)
- (std::shared_ptr<core3d::native_opening::Context>)core3d_nativeOpeningContext;
@end

#endif // GLViewController_h
