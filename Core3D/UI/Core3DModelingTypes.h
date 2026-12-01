#pragma once

// Shared native modeling values and command contracts. Keep UIKit/AppKit
// presentation types out of this interface; platform hosts adapt these values.
#import <Foundation/Foundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <simd/simd.h>
#import <Core3D/PrimitiveType.h>
#import <Core3D/PrimitiveSelectionType.h>
#import <Core3D/PrimitiveGizmoType.h>
#import <Core3D/ExportType.h>
#import <Core3D/Core3DNativeExportOperation.h>
#import <Core3D/Core3DMeshContactOperation.h>
#import <Core3D/OrthoProjectionType.h>
#import <Core3D/Core3DModelCapability.h>
#import <Core3D/Core3DTransformInspectorSnapshot.h>
#import <Core3D/Core3DSharedModelingValues.h>

NS_ASSUME_NONNULL_BEGIN

@class Core3DSceneSnapshot;
@class Core3DStoredProfileSnapshot;
@class Core3DSceneFrameSnapshot;
@class Core3DSceneSelectionSnapshot;
@class Core3DScenePresentationOverlaySnapshot;

//! Opaque native openings for retained C1/D2/D3/D4 editors. Dictionaries are
//! descriptive projections only; authority remains in the native object.
@class Core3DBoundedCurveEditingOpening;
@class Core3DBoundedCurveCreationOpening;
@class Core3DSplineProfileEditingOpening;
@class Core3DPatternEditingOpening;
@class Core3DPathArrayEditingOpening;
@class Core3DFeaturePatternEditingOpening;
@class Core3DFeaturePatternPreparedEdit;
@class Core3DFeaturePatternPreparation;
@class Core3DGeneralLoftEditingOpening;

typedef NS_ENUM(NSInteger, Core3DProfileConstructionResult) {
    Core3DProfileConstructionResultCommitted = 0,
    Core3DProfileConstructionResultRejected,
    Core3DProfileConstructionResultBusy,
    Core3DProfileConstructionResultRecoveryRequired,
    Core3DProfileConstructionResultFailed,
    Core3DProfileConstructionResultCancelled,
    Core3DProfileConstructionResultUnchanged,
    Core3DProfileConstructionResultRefusedRestored,
    // A Case (enclosure) size edit that keeps its Bevel/Round needs more than
    // one operation's topology allowance; nothing changed.
    Core3DProfileConstructionResultTooManyBevelledEdges,
};

typedef NS_ENUM(NSInteger, Core3DBoundedCurvePreparationResult) {
    Core3DBoundedCurvePreparationResultPrepared = 0,
    Core3DBoundedCurvePreparationResultUnchanged,
    Core3DBoundedCurvePreparationResultUnsupportedMutation,
    Core3DBoundedCurvePreparationResultRejected,
};

//! One native-issued C1 authority. `descriptor` is a complete retained-value
//! projection and can never be used to construct or refresh an opening.
__attribute__((objc_subclassing_restricted))
@interface Core3DBoundedCurveEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
    editedPoleIdentifier:(nullable NSUUID *)editedPoleIdentifier
    gesture:(NSString *)gesture
    completion:(void (^)(Core3DBoundedCurvePreparationResult result,
                          NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:editedPoleIdentifier:gesture:completion:));
- (void)applyWithCompletion:
    (void (^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(apply(completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! One native C1 creation opening for ordinary authoring. `descriptor`
//! projects the creation context (document identity, units and admission
//! budgets). A candidate carries explicit construction values only — domain,
//! degree, knots, pole locals/optional weights and the authored frame. Every
//! durable identity (owner entity/definition, feature, frame and pole UUIDs)
//! is minted natively and is never accepted from the candidate.
__attribute__((objc_subclassing_restricted))
@interface Core3DBoundedCurveCreationOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
- (void)createCandidate:(NSDictionary<NSString *, id> *)candidate
    name:(NSString *)name
    completion:(void (^)(Core3DProfileConstructionResult result,
                          NSString *detail,
                          NSString *_Nullable entityIdentifier))completion
    NS_SWIFT_NAME(create(candidate:name:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Opaque C3-N create/edit authority. The descriptor projects every persisted
//! station value, but native-issued owner/feature IDs and the opening object are
//! both required for mutation. Structural station changes are unavailable.
__attribute__((objc_subclassing_restricted))
@interface Core3DGeneralLoftEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly,getter=isCreating) BOOL creating;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
    editedStationIdentifier:(NSUUID *)stationIdentifier
    completion:(void (^)(Core3DBoundedCurvePreparationResult result,
                          NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:editedStationIdentifier:completion:));
- (void)applyWithCompletion:
    (void (^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(apply(completion:));
- (nullable Core3DGeneralLoftEditingOpening *)freshOpening
    NS_SWIFT_NAME(freshOpening());
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Complete C4 create/edit opening. The descriptor carries stable UUIDs and
//! source values only; this opaque object retains the current OCAF authority.
//! Row-277 AI commands reuse this same opening across capture/review/apply/
//! cancel: the bridge copies the complete frozen descriptor, patches only
//! admitted pole/axis/extent/inner-loop values, and submits one candidate. No
//! mintable token or second mutation path is exposed for that route.
__attribute__((objc_subclassing_restricted))
@interface Core3DSplineProfileEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly,getter=isCreating) BOOL creating;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
    completion:(void (^)(Core3DBoundedCurvePreparationResult result,
                          NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:completion:));
- (void)applyWithName:(NSString *)name
    completion:(void (^)(Core3DProfileConstructionResult result,
                          NSString *detail))completion
    NS_SWIFT_NAME(apply(name:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DPatternEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly) NSInteger projectedDocumentBytes;
@property(nonatomic,readonly) NSInteger projectedMemoryBytes;
@property(nonatomic,readonly) NSInteger projectedTopologyNodes;
- (void)applyCandidate:(NSDictionary<NSString *, id> *)candidate
    completion:(void (^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(apply(candidate:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DPathArrayEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly) NSInteger projectedInstances;
@property(nonatomic,readonly) NSInteger projectedDocumentBytes;
@property(nonatomic,readonly) NSInteger projectedMemoryBytes;
@property(nonatomic,readonly) NSInteger projectedTopologyNodes;
@property(nonatomic,readonly) double maximumMeasuredArcErrorInDocumentUnits;
@property(nonatomic,copy,readonly,nullable) NSString *measuredRefusal;
//! Atomically reissues this opening's D3 read set with a C1-owned receipt for
//! the one currently selected retained 3D path. Nil leaves this opening usable.
- (Core3DPathArrayEditingOpening *_Nullable)replacingPathFromCurrentSelection
    NS_SWIFT_NAME(replacingPathFromCurrentSelection());
//! Resolve an Objects path choice inside this opening without changing scene selection.
//! The exact live fence, original D3 read set and current C1 owner are revalidated.
- (Core3DPathArrayEditingOpening *_Nullable)replacingPathWithEntityIdentifier:(NSString *)entityIdentifier
    NS_SWIFT_NAME(replacingPath(entityIdentifier:));
- (void)applyCandidate:(NSDictionary<NSString *, id> *)candidate
    completion:(void (^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(apply(candidate:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DFeaturePatternPreview : NSObject
@property(nonatomic,readonly) BOOL admitted;
@property(nonatomic,copy,readonly) NSString *refusalMessage;
@property(nonatomic,readonly) NSUInteger generatedFeatureCount;
@property(nonatomic,readonly) double minimumMeasuredLigamentMM;
@property(nonatomic,readonly) double removedVolumeMM3;
@property(nonatomic,readonly) NSUInteger boundarySectionCount;
@property(nonatomic,readonly) NSUInteger projectedDocumentBytes;
@property(nonatomic,readonly) NSUInteger projectedMemoryBytes;
@property(nonatomic,readonly) NSUInteger projectedTopologyNodes;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DFeaturePatternPreparedEdit : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DFeaturePatternPreparation : NSObject
@property(nonatomic,strong,readonly) Core3DFeaturePatternPreview *preview;
@property(nonatomic,strong,readonly,nullable) Core3DFeaturePatternPreparedEdit *prepared;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DFeaturePatternEditingOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
- (Core3DFeaturePatternPreparation *)prepareCandidate:
    (NSDictionary<NSString *, id> *)candidate NS_SWIFT_NAME(prepare(candidate:));
- (void)applyPrepared:(Core3DFeaturePatternPreparedEdit *)prepared
    completion:(void (^)(Core3DProfileConstructionResult result, NSString *detail))completion
    NS_SWIFT_NAME(apply(prepared:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Narrow production facade for the retained analytic-prism Boolean owner.
//! Every value is descriptive. Authority remains in Core3DPartBooleanEditingSession.
typedef NS_ENUM(NSInteger, Core3DPartBooleanOperation) {
    Core3DPartBooleanOperationUnion = 1,
    Core3DPartBooleanOperationSubtract,
    Core3DPartBooleanOperationIntersect,
};
typedef NS_ENUM(NSInteger, Core3DPartBooleanInputFamily) {
    Core3DPartBooleanInputFamilyAnalyticRectangularPrism = 1,
    Core3DPartBooleanInputFamilyShellProfile,
};
typedef NS_ENUM(NSInteger, Core3DPartBooleanEditOutcome) {
    Core3DPartBooleanEditOutcomeCaptured = 0,
    Core3DPartBooleanEditOutcomePrepared,
    Core3DPartBooleanEditOutcomeCommitted,
    Core3DPartBooleanEditOutcomeUnchanged,
    Core3DPartBooleanEditOutcomeRejected,
    Core3DPartBooleanEditOutcomeCancelled,
    Core3DPartBooleanEditOutcomeRecoveryRequired,
};

__attribute__((objc_subclassing_restricted))
@interface Core3DPartBooleanInputValues : NSObject
@property(nonatomic,copy,readonly) NSString *role;
@property(nonatomic,copy,readonly) NSString *name;
@property(nonatomic,readonly) Core3DPartBooleanInputFamily family;
@property(nonatomic,readonly) simd_double3 dimensionsMM;
@property(nonatomic,readonly) simd_double3 translationMM;
@property(nonatomic,readonly) simd_double4 rotationXYZW;
@property(nonatomic,readonly) double metersPerUnit;
@property(nonatomic,readonly) simd_double3 baseColorSRGB;
@property(nonatomic,readonly) double metallic;
@property(nonatomic,readonly) double roughness;
//! Shell-only exact authored rectangle in source order; empty for analytic input.
@property(nonatomic,copy,readonly) NSArray<NSValue *> *profilePointsMM;
@property(nonatomic,readonly) NSInteger extrusionPlane;
@property(nonatomic,readonly) simd_double3 constructionTranslationMM;
@property(nonatomic,readonly) simd_double4 constructionRotationXYZW;
@property(nonatomic,readonly) double constructionScale;
@property(nonatomic,copy,readonly,nullable) NSNumber *shellThicknessMM;
@property(nonatomic,readonly) simd_double3 shellTranslationMM;
@property(nonatomic,readonly) simd_double4 shellRotationXYZW;
@property(nonatomic,readonly) double shellScale;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *shellOpeningKeys;
- (nullable instancetype)initWithRole:(NSString *)role name:(NSString *)name
    dimensionsMM:(simd_double3)dimensions translationMM:(simd_double3)translation
    rotationXYZW:(simd_double4)rotation metersPerUnit:(double)metersPerUnit
    baseColorSRGB:(simd_double3)baseColor metallic:(double)metallic roughness:(double)roughness
    NS_SWIFT_NAME(init(role:name:dimensionsMM:translationMM:rotationXYZW:metersPerUnit:baseColorSRGB:metallic:roughness:));
- (nullable instancetype)initWithShellRole:(NSString *)role name:(NSString *)name
    profilePointsMM:(NSArray<NSValue *> *)points extrusionDepthMM:(double)depth
    extrusionPlane:(NSInteger)plane
    constructionTranslationMM:(simd_double3)constructionTranslation
    constructionRotationXYZW:(simd_double4)constructionRotation
    constructionScale:(double)constructionScale
    inputTranslationMM:(simd_double3)translation inputRotationXYZW:(simd_double4)rotation
    metersPerUnit:(double)metersPerUnit shellThicknessMM:(double)thickness
    shellTranslationMM:(simd_double3)shellTranslation
    shellRotationXYZW:(simd_double4)shellRotation shellScale:(double)shellScale
    shellOpeningKeys:(NSArray<NSNumber *> *)openings
    baseColorSRGB:(simd_double3)baseColor metallic:(double)metallic roughness:(double)roughness
    NS_SWIFT_NAME(init(shellRole:name:profilePointsMM:extrusionDepthMM:extrusionPlane:constructionTranslationMM:constructionRotationXYZW:constructionScale:inputTranslationMM:inputRotationXYZW:metersPerUnit:shellThicknessMM:shellTranslationMM:shellRotationXYZW:shellScale:shellOpeningKeys:baseColorSRGB:metallic:roughness:));
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DPartBooleanValues : NSObject
@property(nonatomic,readonly) Core3DPartBooleanOperation operation;
@property(nonatomic,copy,readonly) NSArray<Core3DPartBooleanInputValues *> *inputs;
- (nullable instancetype)initWithOperation:(Core3DPartBooleanOperation)operation
    inputs:(NSArray<Core3DPartBooleanInputValues *> *)inputs NS_SWIFT_NAME(init(operation:inputs:));
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DPartBooleanEditResult : NSObject
@property(nonatomic,readonly) Core3DPartBooleanEditOutcome outcome;
@property(nonatomic,copy,readonly) NSString *reason;
@property(nonatomic,readonly) NSInteger measuredHistoryDelta;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Main-thread, single-use owner-relative session. Dismissal calls cancel but
//! cannot turn RecoveryRequired into cancellation or release the native fence.
__attribute__((objc_subclassing_restricted))
@interface Core3DPartBooleanEditingSession : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,strong,readonly) Core3DPartBooleanValues *openingValues;
@property(nonatomic,readonly) BOOL recoveryRequired;
- (Core3DPartBooleanEditResult *)prepareValues:(Core3DPartBooleanValues *)values
    NS_SWIFT_NAME(prepare(values:));
- (Core3DPartBooleanEditResult *)apply;
- (Core3DPartBooleanEditResult *)cancel;
- (Core3DPartBooleanEditResult *)reconcile;
#if DEBUG
- (void)debugSetFaultPoint:(NSInteger)fault NS_SWIFT_NAME(debugSetFaultPoint(_:));
#endif
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end


//! Native-issued, main-owned selected sweep snapshot. Wire fields cannot recreate it.
__attribute__((objc_subclassing_restricted))
@interface Core3DStoredSweepSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,copy,readonly) NSString *featureIdentifier;
@property(nonatomic,strong,readonly) Core3DSweepDefinition *definition;
@property(nonatomic,readonly) double effectiveDimensionMetersPerUnit;
@property(nonatomic,readonly) BOOL current;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Opaque, one-opening authority for the native C2 Objects editor. `descriptor`
//! is a complete immutable human-readable value; it cannot recreate permission.
//! Apply accepts only this exact live object and re-reads its native fence.
__attribute__((objc_subclassing_restricted))
@interface Core3DSpatialSweepEditorContext : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! One native C2 creation authority. The complete path and laws are
//! descriptive input; all retained identities and the closed-seam witness are
//! issued by native code. Refusal leaves document history untouched.
__attribute__((objc_subclassing_restricted))
@interface Core3DSpatialSweepCreationOpening : NSObject
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
- (void)createCandidate:(NSDictionary<NSString *, id> *)candidate
    name:(NSString *)name
    completion:(void (^)(Core3DProfileConstructionResult result,
                          NSString *detail,
                          NSString *_Nullable entityIdentifier))completion
    NS_SWIFT_NAME(create(candidate:name:completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Stops only detached work started by this exact context. It cannot cancel,
//! execute, retry or replace a later editor operation.
__attribute__((objc_subclassing_restricted))
@interface Core3DSpatialSweepEditOperation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (BOOL)cancel;
@end

//! Values use source-recipe millimetres, BEFORE construction-frame and occurrence
//! scaling. They do not change the bore, source plane, construction frame or IDs.
typedef NS_ENUM(NSInteger, Core3DSavedCutSourceFamily) { Core3DSavedCutSourceFamilyPolygon NS_SWIFT_NAME(polygon)=1, Core3DSavedCutSourceFamilyEnclosure NS_SWIFT_NAME(enclosure)=2, Core3DSavedCutSourceFamilyCircle NS_SWIFT_NAME(circle)=3, Core3DSavedCutSourceFamilyLoft NS_SWIFT_NAME(loft)=4 };
__attribute__((objc_subclassing_restricted))
@interface Core3DSavedCutSourcePatch : NSObject
- (nullable instancetype)initWithCircleOuterRadiusMM:(nullable NSNumber *)outer innerRadiusMM:(nullable NSNumber *)inner depthMM:(nullable NSNumber *)depth
    NS_SWIFT_NAME(init(circleOuterRadiusMM:innerRadiusMM:depthMM:));
- (nullable instancetype)initWithLoftStationIdentifier:(uint32_t)identifier widthMM:(nullable NSNumber *)width depthMM:(nullable NSNumber *)depth
    NS_SWIFT_NAME(init(loftStationIdentifier:widthMM:depthMM:));
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (nullable instancetype)initWithPolygonCoordinates:(NSArray<Core3DSavedCutSourceCoordinate *> *)coordinates depthMM:(nullable NSNumber *)depth
    NS_SWIFT_NAME(init(polygonCoordinates:depthMM:));
- (nullable instancetype)initWithEnclosureWidthMM:(nullable NSNumber *)width depthMM:(nullable NSNumber *)depth
    heightMM:(nullable NSNumber *)height wallMM:(nullable NSNumber *)wall floorMM:(nullable NSNumber *)floor
    cornerRadiusMM:(nullable NSNumber *)corner
    NS_SWIFT_NAME(init(enclosureWidthMM:depthMM:heightMM:wallMM:floorMM:cornerRadiusMM:));
@end
//! Immutable station values in source-recipe millimetres, before construction
//! and occurrence transforms. Coordinates are descriptive; patches still edit
//! only width/depth for an existing station identity.
__attribute__((objc_subclassing_restricted))
@interface Core3DSavedCutSourceLoftStation : NSObject
@property(nonatomic,readonly) uint32_t stationIdentifier;
@property(nonatomic,readonly) double zMM;
@property(nonatomic,readonly) double centerXMM;
@property(nonatomic,readonly) double centerYMM;
@property(nonatomic,readonly) double widthMM;
@property(nonatomic,readonly) double depthMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Native-issued descriptive values copied from the SAME cut snapshot. No new
//! capture occurs and these fields cannot recreate source/transaction authority.
__attribute__((objc_subclassing_restricted))
@interface Core3DSavedCutSourceValues : NSObject
@property(nonatomic,readonly) Core3DSavedCutSourceFamily family;
@property(nonatomic,copy,readonly,nullable) NSNumber *circleOuterRadiusMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *circleInnerRadiusMM;
//! Complete stations in retained source order, preserving their native IDs.
@property(nonatomic,copy,readonly) NSArray<Core3DSavedCutSourceLoftStation *> *loftStationsMM;
@property(nonatomic,readonly) Core3DProfilePlane plane;
@property(nonatomic,readonly) double metersPerUnit;
@property(nonatomic,copy,readonly) NSArray<NSValue *> *polygonPointsMM; // CGPoint U/V in original order; empty for enclosure.
@property(nonatomic,copy,readonly,nullable) NSNumber *widthMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *depthMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *heightMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *wallMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *floorMM;
@property(nonatomic,copy,readonly,nullable) NSNumber *cornerRadiusMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
__attribute__((objc_subclassing_restricted))
@interface Core3DSavedCutSourceOperation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
//! Main-only, exact still-pending job. Settled, old and repeated Stop return NO.
//! Cancellation releases native authority now; callback waits for actual worker drain.
- (BOOL)cancel;
@end

//! Native-issued source identity is not reconstructible from serialized fields.
__attribute__((objc_subclassing_restricted))
@interface Core3DCylindricalCutSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,readonly) BOOL rebuilding;
@property(nonatomic,readonly) double worldRadiusMM; // zero until first creation
@property(nonatomic,strong,readonly,nullable) Core3DSavedCutSourceValues *sourceRecipeMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
__attribute__((objc_subclassing_restricted))
@interface Core3DCylindricalCutOperation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (BOOL)cancel;
@end

//! Descriptive values for one stable bore of a retained cut program. Native
//! issue only; clients cannot manufacture authority from these fields.
__attribute__((objc_subclassing_restricted))
@interface Core3DCylindricalCutBore : NSObject
@property(nonatomic,readonly) uint32_t operandIdentifier;
@property(nonatomic,readonly) Core3DCylindricalCutAxis axis;
@property(nonatomic,readonly) double localX;
@property(nonatomic,readonly) double localY;
@property(nonatomic,readonly) double localZ;
//! Descriptive construction-frame position in physical millimetres from the
//! same complete capture. It includes positive occurrence uniform scale and
//! excludes occurrence rotation/translation. These values cannot recreate
//! edit authority; consumers must validate their own descriptive bounds.
@property(nonatomic,readonly) double physicalXMM;
@property(nonatomic,readonly) double physicalYMM;
@property(nonatomic,readonly) double physicalZMM;
@property(nonatomic,readonly) double worldRadiusMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Descriptive ring record; one stable ID represents all expanded disks.
__attribute__((objc_subclassing_restricted))
@interface Core3DCylindricalCutRing : NSObject
@property(nonatomic,readonly) uint32_t operandIdentifier;
@property(nonatomic,readonly) Core3DCylindricalCutAxis axis;
@property(nonatomic,readonly) double localX;
@property(nonatomic,readonly) double localY;
@property(nonatomic,readonly) double localZ;
@property(nonatomic,readonly) double boltCircleRadius;
//! Finished bolt-circle radius, including positive occurrence scale.
@property(nonatomic,readonly) double worldBoltRadiusMM;
@property(nonatomic,readonly) double worldHoleRadiusMM;
@property(nonatomic,readonly) double hostRadiusRatio;
@property(nonatomic,readonly) NSUInteger count;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Descriptive wedge scalars from the native-issued complete program.
__attribute__((objc_subclassing_restricted))
@interface Core3DWedgeCutOperand : NSObject
@property(nonatomic,readonly) uint32_t operandIdentifier;
@property(nonatomic,readonly) Core3DCylindricalCutAxis axis;
@property(nonatomic,readonly) double localX;
@property(nonatomic,readonly) double localY;
@property(nonatomic,readonly) double localZ;
@property(nonatomic,readonly) double directionAngle;
@property(nonatomic,readonly) double worldHalfWidthApexMM;
@property(nonatomic,readonly) double worldHalfWidthMouthMM;
@property(nonatomic,readonly) double worldLengthMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Discovery never creates a transaction. Tokens group one immutable opening query;
//! edits still require the original program and scene authority.
typedef NS_ENUM(NSInteger, Core3DRetainedFilletCandidateStatus) {
    Core3DRetainedFilletCandidateStatusAvailable, Core3DRetainedFilletCandidateStatusUnsupported,
    Core3DRetainedFilletCandidateStatusStale, Core3DRetainedFilletCandidateStatusBudget,
    Core3DRetainedFilletCandidateStatusFailed
};
typedef NS_ENUM(NSInteger, Core3DRetainedFilletOutcome) {
    Core3DRetainedFilletOutcomeGeneric, Core3DRetainedFilletOutcomeRadiusAdmission,
    Core3DRetainedFilletOutcomeAnchorNoMatch, Core3DRetainedFilletOutcomeAnchorAmbiguous,
    Core3DRetainedFilletOutcomeOcctFailure, Core3DRetainedFilletOutcomeBudget
};
__attribute__((objc_subclassing_restricted))
@interface Core3DRetainedFilletCandidate : NSObject
@property(nonatomic,copy,readonly) NSUUID *openingToken;
//! Kind, location, direction and circle radius are local values in this anchor.
@property(nonatomic,strong,readonly) Core3DRetainedFilletAnchor *anchor;
@property(nonatomic,readonly) double lengthLocal;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
__attribute__((objc_subclassing_restricted))
@interface Core3DRetainedFilletCandidateQuery : NSObject
@property(nonatomic,copy,readonly) NSUUID *openingToken;
@property(nonatomic,readonly) Core3DRetainedFilletCandidateStatus status;
@property(nonatomic,readonly) BOOL truncated;
@property(nonatomic,copy,readonly) NSArray<Core3DRetainedFilletCandidate *> *candidates;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Read-only saved step values. Stable identifiers survive source replay.
__attribute__((objc_subclassing_restricted))
@interface Core3DRetainedFilletStep : NSObject
@property(nonatomic,readonly) uint64_t stepIdentifier;
@property(nonatomic,readonly) double radiusMM;
@property(nonatomic,copy,readonly) NSArray<Core3DRetainedFilletAnchor *> *anchors;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Native-issued whole-program snapshot of a retained cut: the complete recipe
//! and every stable operand ride one opaque aggregate. No one-bore local view
//! is exposed as native authority, and wire fields cannot recreate it.
__attribute__((objc_subclassing_restricted))
@interface Core3DCylindricalCutProgramSnapshot : NSObject
//! Loft dimension scale from this capture, including construction and occurrence scale; zero for other families.
@property(nonatomic,readonly) double effectiveDimensionMetersPerUnit;
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,copy,readonly) NSArray<Core3DCylindricalCutBore *> *bores;
@property(nonatomic,copy,readonly) NSArray<Core3DCylindricalCutRing *> *rings;
@property(nonatomic,copy,readonly) NSArray<Core3DWedgeCutOperand *> *wedges;
@property(nonatomic,copy,readonly) NSArray<Core3DRetainedFilletStep *> *filletSteps;
//! Descriptive source values shared by every bore of the complete recipe, in
//! source-recipe millimetres BEFORE construction-frame and occurrence scaling.
//! Copied from THIS snapshot; they cannot recreate source/transaction authority.
@property(nonatomic,strong,readonly,nullable) Core3DSavedCutSourceValues *sourceRecipeMM;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Native-issued, main-owned selected rectangular-loft snapshot. Wire fields cannot recreate it.
__attribute__((objc_subclassing_restricted))
@interface Core3DStoredRectangularLoftSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,copy,readonly) NSString *featureIdentifier;
@property(nonatomic,strong,readonly) Core3DRectangularLoftDefinition *definition;
@property(nonatomic,readonly) double effectiveDimensionMetersPerUnit;
@property(nonatomic,readonly) BOOL current;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Cancellation only for the exact native work that created this handle.
//! Cannot execute, replace, retry or cancel a later operation.
__attribute__((objc_subclassing_restricted))
@interface Core3DStoredLoftEditOperation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (BOOL)cancel;
@end


//! Exact opening authority for one selected enclosure; a changed document/model
//! requires another read before applying dimensions. Values are not authority.
__attribute__((objc_subclassing_restricted))
@interface Core3DStoredEnclosureSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,copy,readonly) NSString *featureIdentifier;
@property(nonatomic,strong,readonly) Core3DEnclosureDefinition *definition;
//! Physical metres per definition length along its own axes, including authored
//! and construction scale. Meaningful for editing only while current is YES.
//! Pass this same opening snapshot to rebuild; changed authority is rejected.
@property(nonatomic,readonly) double dimensionMetersPerUnit;
@property(nonatomic,readonly) BOOL current;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DAssemblyPartKind) {
    Core3DAssemblyPartKindBox = 0, Core3DAssemblyPartKindCylinder,
};
//! Physical millimetres. Box origin=min corner; cylinder origin=base centre;
//! height follows local +Z before the explicit proper quaternion/translation.
//! Part UUID is persisted as profile feature identity, never edit permission.
__attribute__((objc_subclassing_restricted))
@interface Core3DAssemblyPartDefinition : NSObject
@property(nonatomic,readonly) Core3DAssemblyPartKind kind;
@property(nonatomic,copy,readonly) NSString *name;
@property(nonatomic,copy,readonly) NSString *partIdentifier;
@property(nonatomic,readonly) double widthMM;
@property(nonatomic,readonly) double depthMM;
@property(nonatomic,readonly) double heightMM;
@property(nonatomic,readonly) double radiusMM;
@property(nonatomic,readonly) simd_double3 positionMM;
@property(nonatomic,readonly) simd_double4 rotationXYZW;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
+ (nullable instancetype)boxWithName:(NSString *)name widthMM:(double)width depthMM:(double)depth
    heightMM:(double)height positionMM:(simd_double3)position rotationXYZW:(simd_double4)rotation
    NS_SWIFT_NAME(box(name:widthMM:depthMM:heightMM:positionMM:rotationXYZW:));
+ (nullable instancetype)cylinderWithName:(NSString *)name radiusMM:(double)radius heightMM:(double)height
    positionMM:(simd_double3)position rotationXYZW:(simd_double4)rotation
    NS_SWIFT_NAME(cylinder(name:radiusMM:heightMM:positionMM:rotationXYZW:));
@end

//! Single component: Position is physical mm; Rotation is absolute extrinsic
//! XYZ degrees. This ordinary preparation is not an AI request or receipt.
typedef NS_ENUM(NSInteger, Core3DRigidPlacementKind) {
    Core3DRigidPlacementKindPosition=0, Core3DRigidPlacementKindRotation=1,
};
__attribute__((objc_subclassing_restricted))
@interface Core3DRigidPlacementPreparation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! One-use planning lease issued by one live native owner. Its immutable
//! descriptions may inform a provider; none of their serialized fields can
//! recreate permission. Keep this object on the main thread. Capture requires
//! passive object selection and no preview, load, construction or recovery.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingPlanningContext : NSObject
@property(nonatomic,strong,readonly) Core3DSceneSnapshot *scene;
@property(nonatomic,copy,readonly) NSString *documentIdentifier;
@property(nonatomic,strong,readonly,nullable) Core3DStoredEnclosureSnapshot *selectedEnclosure;
//! Current canonical rectangle or solid-circle extrusion dimensions. Bounded
//! arbitrary recipes are exposed separately below; manual editing is unchanged.
@property(nonatomic,strong,readonly,nullable) Core3DStoredProfileSnapshot *selectedProfile;
//! Exclusive alternative to selectedProfile for bounded polygon extrusions
//! and ordered line/arc extrude/revolve recipes. Only the existing operation's
//! depth/angle may be changed through rebuildProfileRecipe; no contour edits.
@property(nonatomic,strong,readonly,nullable) Core3DStoredProfileSnapshot *selectedProfileRecipe;
//! Exact selected saved sweep. Mutually exclusive with the three profile/enclosure fields.
//! Descriptive physical values use effectiveDimensionMetersPerUnit; authority stays native.
@property(nonatomic,strong,readonly,nullable) Core3DStoredSweepSnapshot *selectedSweep;
//! Exact saved ruled rectangular loft, exclusive of every other selected feature.
//! Descriptive prerequisite only: no AI command, reserved execution or receipt is enabled.
@property(nonatomic,strong,readonly,nullable) Core3DStoredRectangularLoftSnapshot *selectedLoft;
//! Mutually exclusive original opaque source targets from one stamped capture.
//! A complete program is never projected onto its first bore.
@property(nonatomic,strong,readonly,nullable) Core3DCylindricalCutSnapshot *selectedSavedCutSource;
@property(nonatomic,strong,readonly,nullable) Core3DCylindricalCutProgramSnapshot *selectedSavedCutProgramSource;
//! Descriptive values shared by the selected legacy or program source target.
@property(nonatomic,strong,readonly,nullable) Core3DSavedCutSourceValues *selectedSavedCutSourceRecipeMM;
//! Original composite placement capture only; recipe contexts return nil.
@property(nonatomic,strong,readonly,nullable) Core3DTransformInspectorSnapshot *placementSnapshot;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Main-thread renewal continuity only; never grants modelling authority.
//! A later host installation invalidates it permanently, even after logout.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingHostRenewalFence : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
- (BOOL)isCurrentHostAccountInstallation NS_SWIFT_NAME(isCurrent());
@end

// Insert after Core3DModelingPlanningContext's @end, before stored profile.
//! Main-thread host session binding. Core does not authenticate these values.
//! The trusted host session coordinator supplies a nonsecret namespace and
//! generation. Never pass credentials, provider fields or reconstructed tokens.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingHostSession : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
+ (nullable instancetype)installHostAccountSession:(NSString *)scope generation:(NSString *)generation
    NS_SWIFT_NAME(installHostAccountSession(scope:generation:));
+ (void)retireHostAccountSession:(Core3DModelingHostSession *)session
    NS_SWIFT_NAME(retireHostAccountSession(_:));
//! Capture before retiring the exact active session; nil requires a vacant slot.
+ (nullable Core3DModelingHostRenewalFence *)captureRenewalFenceForSession:(nullable Core3DModelingHostSession *)session
    NS_SWIFT_NAME(captureRenewalFence(for:));
//! Passive authority check; NO off the main thread or after retirement/replacement.
- (BOOL)isCurrentHostAccountSession NS_SWIFT_NAME(isCurrent());
@end

typedef NS_ENUM(NSInteger, Core3DModelingEvidenceCoverage) {
    Core3DModelingEvidenceCoverageCanonicalEffect = 0,
    Core3DModelingEvidenceCoverageUnverifiedProfile,
    Core3DModelingEvidenceCoverageExactLoftEffect,
    Core3DModelingEvidenceCoverageExactPlacementEffect,
};
typedef NS_ENUM(NSInteger, Core3DModelingRequestExecutionResult) {
    Core3DModelingRequestExecutionResultUnavailable = 0,
};
//! Immutable main-owned preparation only. Hashes describe the native typed
//! command; none recreates authority. Stage A cannot execute or reserve it.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingPreparedRequest : NSObject
@property(nonatomic,copy,readonly) NSUUID *requestIdentifier;
@property(nonatomic,copy,readonly) NSString *documentIdentifier;
@property(nonatomic,copy,readonly) NSData *commandSHA256;
@property(nonatomic,copy,readonly) NSData *executionSHA256;
@property(nonatomic,readonly) Core3DModelingEvidenceCoverage evidenceCoverage;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end


typedef NS_ENUM(NSInteger, Core3DModelingAsyncDisposition) {
    Core3DModelingAsyncDispositionCommitted, Core3DModelingAsyncDispositionCancelled,
    Core3DModelingAsyncDispositionRejected, Core3DModelingAsyncDispositionFailed,
    Core3DModelingAsyncDispositionPreviouslySeen, Core3DModelingAsyncDispositionConflict,
    Core3DModelingAsyncDispositionCapacity, Core3DModelingAsyncDispositionBusy,
    Core3DModelingAsyncDispositionUncertain, Core3DModelingAsyncDispositionUnsupported,
    //! Source-checked no-change invocation; no OCAF command or receipt was added.
    Core3DModelingAsyncDispositionUnchanged
};
typedef NS_ENUM(NSInteger, Core3DModelingStorageObservation) {
    Core3DModelingStorageObservationNotAttempted, Core3DModelingStorageObservationReserved,
    Core3DModelingStorageObservationPreviouslySeen, Core3DModelingStorageObservationConflict,
    Core3DModelingStorageObservationCapacity, Core3DModelingStorageObservationBusy,
    Core3DModelingStorageObservationUnknown
};
//! Bounded read-time observation of one exact retained request key in the
//! current document, available after an ordinary cold reopen. It opens no OCAF
//! command and performs no reservation/prepare/geometry work. It is
//! descriptive only and never grants verified-receipt, replay, retry or Undo
//! authority. presentChanged means the retained record exists but a later
//! ordinary edit/Undo moved the document past the captured effects.
typedef NS_ENUM(NSInteger, Core3DModelingDocumentEvidence) {
    Core3DModelingDocumentEvidenceUnavailable = 0,
    Core3DModelingDocumentEvidencePresentCurrent,
    Core3DModelingDocumentEvidencePresentChanged,
    Core3DModelingDocumentEvidenceAbsent,
    Core3DModelingDocumentEvidenceConflict
};
//! Immutable evidence captured from the consumed prepared request and ordinary
//! native command before any app callback. It is descriptive only and never
//! grants replay or verified-receipt authority.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingTerminalEvidence : NSObject
@property(nonatomic,copy,readonly) NSUUID *requestIdentifier;
@property(nonatomic,copy,readonly) NSString *documentIdentifier;
@property(nonatomic,readonly) Core3DModelingStorageObservation storageObservation;
@property(nonatomic,readonly) NSInteger measuredHistoryDelta;
@property(nonatomic,copy,readonly) NSArray<NSString *> *entityIdentifiers;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
//! Result of one invocation, not saved-document durability or query authority.
//! No disposition authorizes automatic replay. Invalid/foreign calls omit IDs.
__attribute__((objc_subclassing_restricted))
@interface Core3DModelingAsyncOutcome : NSObject
@property(nonatomic,readonly) Core3DModelingAsyncDisposition disposition;
@property(nonatomic,readonly) Core3DModelingStorageObservation storageObservation;
@property(nonatomic,copy,readonly,nullable) NSUUID *requestIdentifier;
@property(nonatomic,copy,readonly,nullable) NSString *documentIdentifier;
@property(nonatomic,copy,readonly) NSArray<NSString *> *entityIdentifiers;
@property(nonatomic,strong,readonly,nullable) Core3DModelingTerminalEvidence *terminalEvidence;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! A read of one selected native profile. A stale profile remains inspectable
//! but cannot replace subsequent geometry edits. Apply also checks the original
//! document/model revision; only the presentation may be refreshed.
@interface Core3DStoredProfileSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSString *definitionIdentifier;
@property(nonatomic,copy,readonly) NSString *featureIdentifier;
@property(nonatomic,strong,readonly) Core3DProfileDefinition *definition;
//! Physical metres per definition length along its own axes, including both
//! stored construction and authored object scale. Meaningful for editing only
//! while current is YES and this value is positive. Zero means unavailable
//! for physical editing; manual profile inspection remains supported.
@property(nonatomic,readonly) double dimensionMetersPerUnit;
@property(nonatomic,readonly) BOOL current;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DObjectAlignmentAnchor) {
    Core3DObjectAlignmentAnchorMinimum = 0,
    Core3DObjectAlignmentAnchorCenter,
    Core3DObjectAlignmentAnchorMaximum,
    Core3DObjectAlignmentAnchorGround,
    //! Distribute 3–32 objects in center order, with stable entity-ID ties.
    //! Centers keeps endpoint centers fixed; Gaps preserves outer bounds and
    //! rejects insufficient space. Saved-group members remain separate parts.
    Core3DObjectAlignmentAnchorEqualCenters,
    Core3DObjectAlignmentAnchorEqualGaps,
    //! Translate the selection as one assembly: aggregate X/Y center to the
    //! world origin and aggregate minimum Z to the ground plane.
    Core3DObjectAlignmentAnchorCenterGround,
    //! Internal saved-group base-center measurement; normal Align UI never offers it.
    Core3DObjectAlignmentAnchorGroupBaseOrigin,
};
typedef NS_ENUM(NSInteger, Core3DObjectAlignmentResult) {
    Core3DObjectAlignmentResultUnchanged = 0,
    Core3DObjectAlignmentResultCommitted,
    Core3DObjectAlignmentResultRejected,
    Core3DObjectAlignmentResultBusy,
    Core3DObjectAlignmentResultRecoveryRequired,
    Core3DObjectAlignmentResultFailed,
    Core3DObjectAlignmentResultCancelled,
};

typedef NS_ENUM(NSInteger, Core3DSavedGroupEditResult) {
    Core3DSavedGroupEditResultUnchanged = 0,
    Core3DSavedGroupEditResultCommitted,
    Core3DSavedGroupEditResultRejected,
    Core3DSavedGroupEditResultBusy,
    Core3DSavedGroupEditResultRecoveryRequired,
    Core3DSavedGroupEditResultFailed,
    Core3DSavedGroupEditResultBlockedByLayer,
};

typedef NS_ENUM(NSInteger, Core3DMeshCopyResult) {
    Core3DMeshCopyResultUnchanged,
    Core3DMeshCopyResultCommitted,
    Core3DMeshCopyResultRejected,
    Core3DMeshCopyResultBusy,
    Core3DMeshCopyResultRecoveryRequired,
    Core3DMeshCopyResultFailed,
};

typedef NS_ENUM(NSInteger, Core3DMeshVertexEditResult) {
    Core3DMeshVertexEditResultUnchanged,
    Core3DMeshVertexEditResultCommitted,
    Core3DMeshVertexEditResultRejected,
    Core3DMeshVertexEditResultBusy,
    Core3DMeshVertexEditResultRecoveryRequired,
    Core3DMeshVertexEditResultFailed,
};

typedef NS_ENUM(NSInteger, Core3DMeshElementKind) {
    Core3DMeshElementKindVertex = 0,
    Core3DMeshElementKindEdge,
    Core3DMeshElementKindTriangle,
};

//! Immutable session-local vertex IDs are array indices; positions are world mm.
//! The native viewer retains exact edit authority and all OCCT handles.
typedef NS_ENUM(NSInteger, Core3DMeshRegionExtrudeResult) {
    Core3DMeshRegionExtrudeResultUnchanged,
    Core3DMeshRegionExtrudeResultCommitted,
    Core3DMeshRegionExtrudeResultRejected,
    Core3DMeshRegionExtrudeResultBusy,
    Core3DMeshRegionExtrudeResultRecoveryRequired,
    Core3DMeshRegionExtrudeResultFailed,
};


typedef NS_ENUM(NSInteger, Core3DMeshRegionInsetResult) {
    Core3DMeshRegionInsetResultUnchanged,
    Core3DMeshRegionInsetResultCommitted,
    Core3DMeshRegionInsetResultRejected,
    Core3DMeshRegionInsetResultBusy,
    Core3DMeshRegionInsetResultRecoveryRequired,
    Core3DMeshRegionInsetResultFailed,
};

//! Native-resolved planar region; indices are valid only for this one-use session.
@interface Core3DMeshRegionExtrudeSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *triangleIndices;
@property(nonatomic,copy,readonly) NSArray<NSArray<NSNumber *> *> *worldBoundary;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *worldUnitNormal;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

@interface Core3DMeshRegionInsetSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *triangleIndices;
@property(nonatomic,copy,readonly) NSArray<NSArray<NSNumber *> *> *worldBoundary;
@property(nonatomic,copy,readonly) NSArray<NSNumber *> *worldUnitNormal;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

@interface Core3DMeshVertexEditSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *entityIdentifier;
@property(nonatomic,copy,readonly) NSArray<NSArray<NSNumber *> *> *worldVertices;
@property(nonatomic,readonly) Core3DMeshElementKind elementKind;
//! Session-local native vertex indices. Only the requested domain is populated.
@property(nonatomic,copy,readonly) NSArray<NSArray<NSNumber *> *> *edgeVertexIndices;
@property(nonatomic,copy,readonly) NSArray<NSArray<NSNumber *> *> *triangleVertexIndices;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DMeshWindingRepairResult) {
    Core3DMeshWindingRepairResultUnchanged,
    Core3DMeshWindingRepairResultCommitted,
    Core3DMeshWindingRepairResultRejected,
    Core3DMeshWindingRepairResultBusy,
    Core3DMeshWindingRepairResultRecoveryRequired,
    Core3DMeshWindingRepairResultFailed,
};

//! Make solid from one closed imported mesh (Job 4). Committed = 1, as the native check expects.
typedef NS_ENUM(NSInteger, Core3DMeshSolidConversionResult) {
    Core3DMeshSolidConversionResultUnchanged,
    Core3DMeshSolidConversionResultCommitted,
    Core3DMeshSolidConversionResultRejected,
    Core3DMeshSolidConversionResultBusy,
    Core3DMeshSolidConversionResultRecoveryRequired,
    Core3DMeshSolidConversionResultFailed,
};

typedef NS_ENUM(NSInteger, Core3DMeshUVAtlasResult) {
    Core3DMeshUVAtlasResultUnchanged,
    Core3DMeshUVAtlasResultCommitted,
    Core3DMeshUVAtlasResultRejected,
    Core3DMeshUVAtlasResultBusy,
    Core3DMeshUVAtlasResultRecoveryRequired,
    Core3DMeshUVAtlasResultFailed,
};

typedef NS_ENUM(NSInteger, Core3DObjectNameEditResult) {
    Core3DObjectNameEditResultUnchanged = 0,
    Core3DObjectNameEditResultCommitted,
    Core3DObjectNameEditResultRejected,
    Core3DObjectNameEditResultBusy,
    Core3DObjectNameEditResultRecoveryRequired,
    Core3DObjectNameEditResultFailed,
};

typedef NS_ENUM(NSInteger, Core3DObjectVisibilityEditResult) {
    Core3DObjectVisibilityEditResultUnchanged = 0,
    Core3DObjectVisibilityEditResultCommitted,
    Core3DObjectVisibilityEditResultRejected,
    Core3DObjectVisibilityEditResultBusy,
    Core3DObjectVisibilityEditResultRecoveryRequired,
    Core3DObjectVisibilityEditResultFailed,
    Core3DObjectVisibilityEditResultBlockedByLayer,
};

typedef NS_ENUM(NSInteger, Core3DAssetLoadResult) {
    Core3DAssetLoadResultSuccess = 0,
    Core3DAssetLoadResultInvalidData,
    Core3DAssetLoadResultTemporaryFileFailure,
    Core3DAssetLoadResultBusy,
    Core3DAssetLoadResultUnsupportedVersion,
    Core3DAssetLoadResultInternalFailure,
};

typedef NS_ENUM(NSInteger, Core3DViewportRenderingAPI) {
    Core3DViewportRenderingAPIUnavailable = 0,
    Core3DViewportRenderingAPIOpenGLES2 = 2,
    Core3DViewportRenderingAPIOpenGLES3 = 3,
};

#ifdef DEBUG
//! Bounded standalone BinXCAF documents used to exercise the persistent
//! definition-owned geometry representation contract through production load.
typedef NS_ENUM(NSInteger, Core3DDebugGeometryFixtureMode) {
    Core3DDebugGeometryFixtureEmpty = 0,
    Core3DDebugGeometryFixtureLegacyUnmarkedBRep,
    Core3DDebugGeometryFixtureMarkedBRep,
    Core3DDebugGeometryFixtureMarkedTriangleMesh,
    Core3DDebugGeometryFixtureValidBRepAndTriangleMeshRoots,
    Core3DDebugGeometryFixtureUnmarkedTriangleMesh,
    Core3DDebugGeometryFixtureUnmarkedMixedDefinition,
    Core3DDebugGeometryFixtureBRepMarkerOnTriangleMesh,
    Core3DDebugGeometryFixtureTriangleMeshMarkerOnBRep,
    Core3DDebugGeometryFixtureBRepMarkerOnMixedDefinition,
    Core3DDebugGeometryFixtureTriangleMeshMarkerOnMixedDefinition,
    Core3DDebugGeometryFixtureUnknownMarkerOnBRep,
    Core3DDebugGeometryFixtureOrphanMarker,
    //! Valid admitted mesh with one finite node not referenced by its triangle.
    //! Used to lock the inspector's full stored-vertex-table bounds contract.
    Core3DDebugGeometryFixtureMarkedTriangleMeshWithUnreferencedOutlier,
    //! Valid admitted BRep with a persisted definition-owned uniform scale.
    //! The fixture locks scale separation from authoritative local bounds.
    Core3DDebugGeometryFixtureMarkedBRepWithUniformScale,
    //! Marked BRep with a finite, nonzero persisted scale below the inspector's
    //! validity tolerance. Production loading can construct it safely, while
    //! the checked inspector must report Invalid.
    Core3DDebugGeometryFixtureMarkedBRepWithCorruptTransform,
    //! Valid admitted mesh whose authoritative face triangulation owns a
    //! nonidentity TopLoc_Location that must be applied to every stored node.
    Core3DDebugGeometryFixtureMarkedTriangleMeshWithLocatedTriangulation,
    //! Valid marked BRep whose definition root is one analytic Face.
    Core3DDebugGeometryFixtureMarkedBRepFaceRoot,
    //! Valid marked BRep roots made solely from Wire, Edge, and Vertex shapes.
    Core3DDebugGeometryFixtureMarkedBRepSubshapeRoots,
};

//! Standalone BinXCAF fixtures for the all-or-nothing Reference Axis schema.
typedef NS_ENUM(NSInteger, Core3DDebugReferenceAxisFixtureMode) {
    Core3DDebugReferenceAxisFixtureValidMixedSpace = 0,
    Core3DDebugReferenceAxisFixturePartialRecord,
    Core3DDebugReferenceAxisFixtureUnknownMode,
    Core3DDebugReferenceAxisFixtureWrongModeType,
    Core3DDebugReferenceAxisFixtureNonFinitePivot,
    Core3DDebugReferenceAxisFixtureOversizedPivot,
    Core3DDebugReferenceAxisFixtureZeroDirection,
    Core3DDebugReferenceAxisFixtureNonUnitDirection,
    Core3DDebugReferenceAxisFixtureOrphanRecord,
    //! No authored record: the implicit default must still reject a malformed
    //! persisted object transform during production document admission.
    Core3DDebugReferenceAxisFixtureImplicitDefaultCorruptTransform,
    //! No authored record: a cumulative assembly location that pushes the
    //! implicit Object Origin outside the model-coordinate bound.
    Core3DDebugReferenceAxisFixtureImplicitDefaultOversizedOccurrence,
    //! The private Duplicate ownership GUID is occupied by the wrong scalar
    //! type on document Main and must fail production admission.
    Core3DDebugReferenceAxisFixtureDuplicateSentinelWrongType,
    //! Even the correct private Duplicate sentinel type is corrupt when it is
    //! attached anywhere except document Main.
    Core3DDebugReferenceAxisFixtureDuplicateSentinelMisplaced,
    //! The private Radial Array ownership GUID is occupied by the wrong
    //! scalar type on document Main and must fail production admission.
    Core3DDebugReferenceAxisFixtureRadialSentinelWrongType,
    //! Even the correct private Radial Array sentinel type is corrupt when it
    //! is attached anywhere except document Main.
    Core3DDebugReferenceAxisFixtureRadialSentinelMisplaced,
    Core3DDebugReferenceAxisFixtureOrdinarySentinelWrongType,
    Core3DDebugReferenceAxisFixtureOrdinarySentinelMisplaced,
    Core3DDebugReferenceAxisFixtureOrdinarySentinelValid,
};
#endif

typedef struct {
    double min;
    double max;
} Boundaries;

//! World-axis normal for a selection-bounds Mirror plane.
typedef NS_ENUM(NSInteger, Core3DMirrorAxis) {
    Core3DMirrorAxisX = 0,
    Core3DMirrorAxisY,
    Core3DMirrorAxisZ,
};

//! Stable world-axis contract for a destructive Linear Array operation.
typedef NS_ENUM(NSInteger, Core3DLinearArrayAxis) {
    Core3DLinearArrayAxisX = 0,
    Core3DLinearArrayAxisY,
    Core3DLinearArrayAxisZ,
};

//! Native-authoritative parameters and bounds for one active Linear Array.
//! Count includes the unchanged source in each row. With rows == 1 this is
//! the total part count; a grid contains count * rows separate parts.
typedef struct {
    Core3DLinearArrayAxis axis;
    NSInteger count;
    NSInteger minimumCount;
    NSInteger maximumCount;
    CGFloat spacing;
    CGFloat minimumSpacing;
    CGFloat maximumSpacing;
    //! Physical document scale used to present spacing in millimetres.
    double metersPerUnit;
    //! Grid rows (one means a plain row). Both directions use spacing.
    NSInteger rows;
    NSInteger maximumRows;
} Core3DLinearArrayParameters;

//! Coordinate authority for one Reference Axis component. Numeric values are
//! deliberately identical to the persistent native schema and must not be
//! renumbered or reused.
typedef NS_ENUM(NSInteger, Core3DReferenceSpace) {
    Core3DReferenceSpaceObject = 0,
    Core3DReferenceSpaceWorld = 1,
};

//! Whether the active Radial Array source owns an authored Reference Axis or
//! is using the explicit, non-mutating Object-Origin + World-Z default.
typedef NS_ENUM(NSInteger, Core3DReferenceAxisReadState) {
    Core3DReferenceAxisReadStateInvalid = -1,
    Core3DReferenceAxisReadStateImplicitDefault = 0,
    Core3DReferenceAxisReadStateAuthored = 1,
};

//! Complete finite oriented line. Pivot and direction have independent
//! coordinate spaces; native Core normalizes every accepted direction.
typedef struct {
    Core3DReferenceSpace pivotSpace;
    double pivotX;
    double pivotY;
    double pivotZ;
    Core3DReferenceSpace directionSpace;
    double directionX;
    double directionY;
    double directionZ;
} Core3DReferenceAxisValue;

//! One immutable compare-and-swap lease for editing the active Radial Array
//! source's persistent Reference Axis. Token zero is unavailable, never a
//! wildcard. Callers must submit this exact token to Set or Reset.
typedef struct {
    Core3DReferenceAxisReadState readState;
    Core3DReferenceAxisValue value;
    uint64_t authorityToken;
} Core3DRadialArrayReferenceAuthority;

//! Native-authoritative parameters and bounds for one active Radial Array.
//! Count includes the unchanged source; signed sweep is expressed in degrees.
typedef struct {
    NSInteger count;
    NSInteger minimumCount;
    NSInteger maximumCount;
    double sweepDegrees;
    double minimumSweepDegrees;
    double maximumSweepDegrees;
    //! Physical document scale used to present custom pivot coordinates.
    double metersPerUnit;
} Core3DRadialArrayParameters;

//! Truthful result for an atomic persistent Reference Axis edit. An unknown
//! outcome retains the same operation and recovery controls; retryable failure
//! means the edit was not accepted and may be attempted again with fresh state.
typedef NS_ENUM(NSInteger, Core3DRadialArrayReferenceEditResult) {
    Core3DRadialArrayReferenceEditResultNoChange = 0,
    Core3DRadialArrayReferenceEditResultApplied,
    Core3DRadialArrayReferenceEditResultOutcomeUnknown,
    Core3DRadialArrayReferenceEditResultRetryableFailure,
};

//! Native-authoritative local BRep thickness for one active Shell preview.
//! metersPerUnit includes the captured object's absolute uniform scale, so
//! Swift's millimetre display describes the resulting world-space thickness.
//! The document's stored length unit is not changed.
typedef struct {
    CGFloat thickness;
    CGFloat defaultThickness;
    CGFloat minimumThickness;
    CGFloat maximumThickness;
    double metersPerUnit;
    //! Not 0 only while the preview is refused because a rounded edge of the
    //! part is smaller than the wall: that edge's radius, in the same local
    //! units as thickness. The wall has to stay under it.
    CGFloat refusedRoundedEdgeRadius;
} Core3DShellParameters;

//! Truthful outcome for an explicit modeling Apply or Cancel request. An
//! unknown outcome remains retained but must be reconciled with another Apply;
//! a retryable failure retains the ordinary Apply/Cancel recovery controls.
typedef NS_ENUM(NSInteger, Core3DModelingOperationResult) {
    Core3DModelingOperationResultSucceeded = 0,
    Core3DModelingOperationResultNoActiveOperation,
    Core3DModelingOperationResultNotReady,
    Core3DModelingOperationResultOutcomeUnknown,
    Core3DModelingOperationResultRetryableFailure,
    Core3DModelingOperationResultFailed,
};

//! Renderer-independent phase of one modeling preview. Committing is exposed
//! as Computing because neither phase is user-applicable.
typedef NS_ENUM(NSInteger, Core3DModelingPreviewState) {
    Core3DModelingPreviewStateUnavailable = 0,
    Core3DModelingPreviewStateSelecting,
    Core3DModelingPreviewStateComputing,
    Core3DModelingPreviewStateReady,
    Core3DModelingPreviewStateOutcomeUnknown,
    Core3DModelingPreviewStateFailed,
};

//! Release-safe, immutable observation of one modeling operation. Generation
//! is controller-owned and suppresses stale asynchronous preview results.
typedef struct {
    PrimitiveGizmoType operation;
    Core3DModelingPreviewState state;
    uint64_t generation;
    BOOL active;
    BOOL canApply;
} Core3DModelingPreviewStatus;

//! Bounded direct-Round failure classification. Only radiusRefused may be
//! presented as a user-correctable oversized radius; all other failures stay
//! on the existing generic modeling recovery path.
typedef NS_ENUM(NSInteger, Core3DRoundFailureKind) {
    Core3DRoundFailureKindNone = 0,
    Core3DRoundFailureKindRadiusRefused,
    Core3DRoundFailureKindOther,
    //! A flat Bevel over a seam between two faces in one plane on a part whose
    //! faces carry their own looks: refused at any value (Fable review 6 P1).
    Core3DRoundFailureKindFlatSeamOnPaintedPart,
    //! R9-C3 (CTO 22 Nov 18:47): the picked edge is where two faces already
    //! meet smoothly (the side of a round): no Bevel can be made there.
    Core3DRoundFailureKindSmoothEdge,
    //! 5 (boolean's request, CTO 28 Nov 10:07): too large for the part, and
    //! refused even at the smallest named size (0.1 mm): no size fits, so the
    //! screen must not say "Try a smaller value".
    Core3DRoundFailureKindNoSizeFits,
    //! 6 (CTO 1 Dec 10:20 (3)): a Bevel on picked edges that mixes inside
    //! corners (where two faces meet inward, as the floor of a Case) and
    //! outside corners is refused; pick only one kind. A whole-part Bevel is
    //! not a pick and is not refused for this.
    Core3DRoundFailureKindInsideAndOutsideCorners,
};

typedef struct {
    uint64_t generation;
    Core3DRoundFailureKind kind;
    //! K11 (CTO 19 Nov 12:35): with radiusRefused on a plain round of one
    //! part, the largest tested radius that builds, in the Bevel's stored
    //! units (multiply by bevelMetersPerUnit); 0 when unknown.
    double largestFittingValue;
} Core3DRoundFailureObservation;

@protocol PrimitiveManagerProtocol<NSObject>

- (void)addPrimitive:(PrimitiveType)primitiveType;
- (void)addPrimitivesFromJSON:(NSString *)json;
- (void)deleteSelected;
- (void)selectAll;
- (void)duplicateSelected;
- (void)setChamfer:(CGFloat)value;
- (BOOL)roundAdmission;
- (BOOL)canBeginRound;
- (BOOL)beginRound;
- (BOOL)setRoundRadius:(CGFloat)radius;
- (double)roundMetersPerUnit;
- (double)roundMaximumRadiusMM;
/// Metres per stored unit for the active plain Bevel (document unit x the
/// selected parts' common scale); 0 when inactive or the scales differ.
- (double)bevelMetersPerUnit;
- (Core3DRoundFailureObservation)roundFailureObservation;
- (Boundaries)getChamferBoundaries;
- (Core3DModelingOperationResult)tryApplyChamfer
    NS_SWIFT_NAME(tryApplyChamfer());
- (Core3DModelingOperationResult)tryCancelChamfer
    NS_SWIFT_NAME(tryCancelChamfer());
- (void)applyChamfer;
- (BOOL)cancelChamfer;
- (void)setExtrusion:(CGFloat)value;
- (Boundaries)getExtrusionBoundaries;
//! Metres per local BRep distance, including the active source's absolute
//! saved uniform scale. Zero means no valid active extrusion. Read-only.
- (double)getExtrusionMetersPerUnit;
- (Core3DModelingOperationResult)tryApplyExtrusion
    NS_SWIFT_NAME(tryApplyExtrusion());
- (Core3DModelingOperationResult)tryCancelExtrusion
    NS_SWIFT_NAME(tryCancelExtrusion());
- (BOOL)applyExtrusion;
- (BOOL)cancelExtrusion;
//! Split face (push-pull owner): the captured face's straight edges and the
//! reference edge; see GLViewController.h.
- (NSArray<NSDictionary<NSString *, id> *> *)extrusionSplitEdges;
- (BOOL)setExtrusionSplitReferenceEdge:(NSInteger)index;
- (NSInteger)extrusionSplitReferenceEdge;
- (Core3DShellParameters)getShellParameters;
- (BOOL)setShellThickness:(CGFloat)thickness;
- (Core3DModelingOperationResult)tryApplyShell
    NS_SWIFT_NAME(tryApplyShell());
- (Core3DModelingOperationResult)tryCancelShell
    NS_SWIFT_NAME(tryCancelShell());
- (BOOL)applyShell;
- (BOOL)cancelShell;
- (Core3DModelingOperationResult)tryApplySubtract
    NS_SWIFT_NAME(tryApplySubtract());
- (Core3DModelingOperationResult)tryCancelSubtract
    NS_SWIFT_NAME(tryCancelSubtract());
- (Core3DModelingOperationResult)tryApplyMirror
    NS_SWIFT_NAME(tryApplyMirror());
- (Core3DModelingOperationResult)tryCancelMirror
    NS_SWIFT_NAME(tryCancelMirror());
- (void)applyMirror;
- (void)cancelMirror;
//! Preview one of the six world-axis planes at the current selection bounds.
//! This synchronous UI operation changes only the transient preview; Apply
//! owns the native document command. It is not a stable-target AI adapter.
- (BOOL)previewMirrorAxis:(Core3DMirrorAxis)axis backward:(BOOL)backward
    NS_SWIFT_NAME(previewMirror(axis:backward:));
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
- (Core3DModelingOperationResult)tryApplyLinearArray
    NS_SWIFT_NAME(tryApplyLinearArray());
- (Core3DModelingOperationResult)tryCancelLinearArray
    NS_SWIFT_NAME(tryCancelLinearArray());
- (Core3DRadialArrayParameters)getRadialArrayParameters;
- (Core3DRadialArrayReferenceAuthority)getRadialArrayReferenceAuthority;
//! Read the same captured world reference line expressed in the requested
//! pivot/direction spaces. This is non-mutating and token-checked; failure is
//! returned as Invalid with authorityToken zero.
- (Core3DRadialArrayReferenceAuthority)
    getRadialArrayReferenceAuthorityWithPivotSpace:
        (Core3DReferenceSpace)pivotSpace
    directionSpace:(Core3DReferenceSpace)directionSpace
    expectedAuthorityToken:(uint64_t)expectedAuthorityToken
    NS_SWIFT_NAME(getRadialArrayReferenceAuthority(pivotSpace:directionSpace:expectedAuthorityToken:));
- (BOOL)setRadialArrayCount:(NSInteger)count;
- (BOOL)setRadialArraySweepDegrees:(double)sweepDegrees;
- (Core3DRadialArrayReferenceEditResult)setRadialArrayReferenceAxis:
    (Core3DReferenceAxisValue)axis
    expectedAuthorityToken:(uint64_t)expectedAuthorityToken
    NS_SWIFT_NAME(setRadialArrayReferenceAxis(_:expectedAuthorityToken:));
- (Core3DRadialArrayReferenceEditResult)
    resetRadialArrayReferenceAxisWithExpectedAuthorityToken:
        (uint64_t)expectedAuthorityToken
    NS_SWIFT_NAME(resetRadialArrayReferenceAxis(expectedAuthorityToken:));
- (Core3DModelingOperationResult)tryApplyRadialArray
    NS_SWIFT_NAME(tryApplyRadialArray());
- (Core3DModelingOperationResult)tryCancelRadialArray
    NS_SWIFT_NAME(tryCancelRadialArray());
- (void)applySubtract;
- (void)cancelSubtract;
- (Core3DModelingOperationResult)tryApplyUnion
    NS_SWIFT_NAME(tryApplyUnion());
- (Core3DModelingOperationResult)tryCancelUnion
    NS_SWIFT_NAME(tryCancelUnion());
- (void)applyUnion;
- (void)cancelUnion;
- (Core3DModelingOperationResult)tryApplyIntersect
    NS_SWIFT_NAME(tryApplyIntersect());
- (Core3DModelingOperationResult)tryCancelIntersect
    NS_SWIFT_NAME(tryCancelIntersect());
- (void)applyIntersect;
- (void)cancelIntersect;
- (Core3DModelingPreviewStatus)modelingPreviewStatusForGizmoType:
    (PrimitiveGizmoType)gizmoType
    NS_SWIFT_NAME(modelingPreviewStatus(for:));
- (void)undo;
- (void)redo;
- (NSString *_Nullable)getCoreInfoText;
- (void)setOrthoProjection:(OrthoProjectionType)orthoType;
- (void)setSnappingTranslation:(double)value;
- (double)getSnappingTranslation;
- (void)setSnappingRotation:(double)value;
- (double)getSnappingRotation;
- (void)setSnappingScale:(double)value;
- (double)getSnappingScale;

#ifdef DEBUG
- (void)handleDebug_A;
- (void)handleDebug_B;
#endif

@end

@protocol AvailabilityManagerProtocol<NSObject>

- (BOOL)canAdd;
- (BOOL)canDelete;
- (BOOL)canDuplicate;
- (BOOL)canUndo;
- (BOOL)canRedo;
- (BOOL)canApply;
- (BOOL)canApplyMaterial;

- (Core3DModelCapability)selectedModelCapabilities;
- (NSArray<NSNumber *> *_Nonnull)availableGizmoTypes;
- (BOOL)canExportType:(ExportType)exportType
    NS_SWIFT_NAME(canExport(type:));
- (NSArray<NSNumber *> *_Nonnull)availableExportTypes;

@end

@protocol ExportManagerProtocol<NSObject>

- (NSURL *_Nullable)exportWithType:(ExportType)exportType;
//! Freeze the committed document into a private handoff and return a worker
//! operation. GLB prepares immutable geometry for startSceneSnapshot; OBJ,
//! binary STL, and exact BRep STEP produce files with start. All keep the bounded XBF
//! save on the main thread; translation/writing, validation, and cleanup run
//! off-main.
- (Core3DNativeExportOperation *_Nullable)
    prepareNativeExportOperationWithType:(ExportType)exportType
    NS_SWIFT_NAME(prepareNativeExportOperation(with:));
//! Freeze the current visible whole-object selection for GLB, OBJ or binary STL export.
//! Other selected formats, empty/subshape selections and unresolved object
//! identities reject. NO uses all-visible for GLB and existing all-document
//! behavior for native file exporters.
- (Core3DNativeExportOperation *_Nullable)
    prepareNativeExportOperationWithType:(ExportType)exportType
                    selectedObjectsOnly:(BOOL)selectedObjectsOnly
    NS_SWIFT_NAME(prepareNativeExportOperation(with:selectedObjectsOnly:));
//! Capture an immutable GLB/OBJ/STL mesh quality without changing the viewport or
//! editable source. Invalid qualities and non-viewport STEP presets reject.
- (Core3DNativeExportOperation *_Nullable)
    prepareNativeExportOperationWithType:(ExportType)exportType
                    selectedObjectsOnly:(BOOL)selectedObjectsOnly
                            meshQuality:(Core3DExportMeshQuality)meshQuality
    NS_SWIFT_NAME(prepareNativeExportOperation(with:selectedObjectsOnly:meshQuality:));
//! Same preparation with a synchronous production error. A committed ordinary
//! receiver bake refusal reports DecalCoverageRefused with stage/cause strings;
//! other preparation failures report InvalidState with a stage string.
//! Keep NSError explicit in Swift so the existing nil-returning overload is
//! unambiguous and retains its behavior. Success clears the error output.
- (Core3DNativeExportOperation *_Nullable)
    prepareNativeExportOperationWithType:(ExportType)exportType
                    selectedObjectsOnly:(BOOL)selectedObjectsOnly
                            meshQuality:(Core3DExportMeshQuality)meshQuality
                                  error:(NSError *_Nullable *_Nullable)error
    __attribute__((swift_error(none)))
    NS_SWIFT_NAME(prepareNativeExportOperation(with:selectedObjectsOnly:meshQuality:error:));
//! Capture an explicit OBJ color convention. Other formats require Current;
//! unsupported values reject before private files are created. Older overloads
//! retain Current. This preference never changes authored model appearance.
- (Core3DNativeExportOperation *_Nullable)
    prepareNativeExportOperationWithType:(ExportType)exportType
                    selectedObjectsOnly:(BOOL)selectedObjectsOnly
                            meshQuality:(Core3DExportMeshQuality)meshQuality
                     objColorConvention:(Core3DOBJColorConvention)objColorConvention
    NS_SWIFT_NAME(prepareNativeExportOperation(with:selectedObjectsOnly:meshQuality:objColorConvention:));
//! Capture only committed exportable geometry. Unlike the presentation
//! snapshot seam, this returns nil while a Boolean, Mirror, Linear Array,
//! Radial Array, or Shell trial is active or unresolved, or while the OCAF
//! document owns an open command. Main-thread only; the returned value is an
//! immutable deep copy safe for background I/O.
- (Core3DSceneSnapshot *_Nullable)captureExportSceneSnapshot;

@end





//! Immutable read-only derivative; UV byte payload is six doubles per triangle.
@interface Core3DMeshUVAtlasPreview : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@property (nonatomic, readonly, copy) NSData *triangleUVData;
@property (nonatomic, readonly) NSInteger authoredResolution;
@property (nonatomic, readonly) NSInteger authoredGutterPixels;
@property (nonatomic, readonly) NSInteger chartCount;
@property (nonatomic, readonly) double occupancy;
@end

//! Native colour session scope. Targets are captured once at begin.
typedef NS_ENUM(NSInteger, Core3DColourScope) {
    Core3DColourScopeObject = 0,
    Core3DColourScopeFace = 1
};
__attribute__((objc_subclassing_restricted))
@interface Core3DColourEditSession : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

//! Immutable appearance-only publication. Never grants edit or pick authority.
//! The scene has zero pick tokens and empty selection; selection below retains
//! the verified ordinary semantic identities for appearance-only highlights.
__attribute__((objc_subclassing_restricted))
@interface Core3DColourPresentation : NSObject
@property(nonatomic, strong, readonly) Core3DSceneSnapshot *scene;
@property(nonatomic, strong, readonly) Core3DScenePresentationOverlaySnapshot *overlay;
@property(nonatomic, strong, readonly) Core3DSceneSelectionSnapshot *selection;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DPBRScalarResult) {
    Core3DPBRScalarResultCommitted=0, Core3DPBRScalarResultUnchanged=1,
    Core3DPBRScalarResultInvalid=2, Core3DPBRScalarResultBusy=3, Core3DPBRScalarResultOutcomeUnknown=4
};
__attribute__((objc_subclassing_restricted))
@interface Core3DPBRScalarPreparation : NSObject
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

#if DEBUG
//! Test-only dispatch into bounded native-opening scenarios. Every accepted
//! scenario constructs native fixtures and reports observations read from them;
//! these values never confer production edit authority.
__attribute__((objc_subclassing_restricted))
@interface Core3DNativeOpeningSurfaceDiagnostic : NSObject
+ (NSDictionary<NSString *, id> *)runScenario:(NSString *)scenario
    NS_SWIFT_NAME(run(scenario:));
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end
#endif

//! Read-only native recipe projection. These values are observations, never
//! edit receipts. No initializer, setter, persistence codec or mutation API is
//! exposed. Canonical record bytes use the existing native family codecs.
typedef NS_ENUM(NSInteger, Core3DTexturingRecipeKind) {
    Core3DTexturingRecipeKindRetainedFinishing = 1,
    Core3DTexturingRecipeKindAssetAtlas,
    Core3DTexturingRecipeKindFaceImage,
    Core3DTexturingRecipeKindTextRelief,
};

__attribute__((objc_subclassing_restricted))
@interface Core3DTexturingRecipeFence : NSObject
@property(nonatomic, readonly) uint64_t epoch;
@property(nonatomic, copy, readonly) NSString *sha256;
//! Domain-separated, length-framed bytes hashed by sha256; not a saved form.
@property(nonatomic, copy, readonly) NSData *canonicalBytes;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DTexturingRecipeRecord : NSObject
//! Native codec family (SYRS, SYCR, SYEF, SYEA, SYFI, SYTR, SYCV,
//! SYPT, SYPA, SYFP, or the existing scalar source-recipe codec).
@property(nonatomic, copy, readonly) NSString *codec;
@property(nonatomic, copy, readonly) NSString *identity;
@property(nonatomic, copy, readonly) NSData *canonicalBytes;
@property(nonatomic, readonly) NSUInteger documentOrder;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DTexturingRecipeEntry : NSObject
@property(nonatomic, readonly) Core3DTexturingRecipeKind kind;
@property(nonatomic, copy, readonly) NSString *stableAlias;
//! document UUID / entity UUID / definition UUID. Local operand identifiers
//! and replay feature identifiers below are qualified by this native owner.
@property(nonatomic, copy, readonly) NSString *ownerBoundIdentifier;
@property(nonatomic, copy, readonly) NSString *entityIdentifier;
@property(nonatomic, copy, readonly) NSArray<NSString *> *hiddenOperandIdentifiers;
@property(nonatomic, copy, readonly) NSArray<NSString *> *dependentReplayIdentities;
//! Complete source/attachment records and dependent replay records, ordered
//! by native OCAF label traversal, never by selection order or UUID sorting.
@property(nonatomic, copy, readonly) NSArray<Core3DTexturingRecipeRecord *> *program;
@property(nonatomic, readonly) NSUInteger documentOrder;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

__attribute__((objc_subclassing_restricted))
@interface Core3DTexturingRecipeProjection : NSObject
@property(nonatomic, copy, readonly) NSArray<Core3DTexturingRecipeEntry *> *entries;
@property(nonatomic, strong, readonly) Core3DTexturingRecipeFence *sourceFence;
@property(nonatomic, strong, readonly) Core3DTexturingRecipeFence *resourceFence;
@property(nonatomic, strong, readonly) Core3DTexturingRecipeFence *placementFence;
//! Exact native edit epoch used by Context::isCurrent. Opening and selection
//! epochs plus instance nonce retain the other components of that stamp;
//! equality of these observations alone never grants native currentness.
@property(nonatomic, readonly) uint64_t isCurrentEpoch;
@property(nonatomic, readonly) uint64_t openingEpoch;
@property(nonatomic, readonly) uint64_t selectionEpoch;
@property(nonatomic, copy, readonly) NSData *nativeInstanceIdentifier;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DRetainedFinishingPreparationResult) {
    Core3DRetainedFinishingPreparationResultPrepared = 0,
    Core3DRetainedFinishingPreparationResultUnchanged,
    Core3DRetainedFinishingPreparationResultStaleSource,
    Core3DRetainedFinishingPreparationResultUnsupportedSurface,
    Core3DRetainedFinishingPreparationResultRejected,
};

typedef NS_ENUM(NSInteger, Core3DRetainedFinishingCurrentness) {
    Core3DRetainedFinishingCurrentnessAbsent = 0,
    Core3DRetainedFinishingCurrentnessCurrent,
    Core3DRetainedFinishingCurrentnessStale,
};

//! One fail-closed, selection-bound opening for a retained finishing owner.
//! Descriptors are presentation data; only this opaque opening may mutate.
__attribute__((objc_subclassing_restricted))
@interface Core3DRetainedFinishingOpening : NSObject
//! Nil when this opening is stale, cancelled, applying or terminal.
@property(nonatomic, strong, readonly, nullable) Core3DTexturingRecipeProjection *recipeProjection;
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly) Core3DRetainedFinishingCurrentness currentness;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
              completion:(void (^)(Core3DRetainedFinishingPreparationResult result,
                                   NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:completion:));
- (void)applyWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                      NSString *detail))completion
    NS_SWIFT_NAME(apply(completion:));
- (void)regenerateWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                           NSString *detail))completion
    NS_SWIFT_NAME(regenerate(completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DAssetAtlasPreparationResult) {
    Core3DAssetAtlasPreparationResultPrepared = 0,
    Core3DAssetAtlasPreparationResultUnchanged,
    Core3DAssetAtlasPreparationResultStaleSource,
    Core3DAssetAtlasPreparationResultMissingMember,
    Core3DAssetAtlasPreparationResultForeignMember,
    Core3DAssetAtlasPreparationResultOverBudget,
    Core3DAssetAtlasPreparationResultPaintedRebakeRequired,
    Core3DAssetAtlasPreparationResultUnsupportedSurface,
    Core3DAssetAtlasPreparationResultRejected,
};

typedef NS_ENUM(NSInteger, Core3DAssetAtlasCurrentness) {
    Core3DAssetAtlasCurrentnessAbsent = 0,
    Core3DAssetAtlasCurrentnessCurrent,
    Core3DAssetAtlasCurrentnessStale,
};

//! One fail-closed, document-bound opening for the E2 asset-wide atlas owner
//! (row 278a; consumes the row-271 SYEA/1 owner). Descriptors are presentation
//! data; only this opaque opening may mutate. Painted members surface
//! PaintedRebakeRequired; this opening never rebakes painted content.
__attribute__((objc_subclassing_restricted))
@interface Core3DAssetAtlasOpening : NSObject
//! Nil when this opening is stale, cancelled, applying or terminal.
@property(nonatomic, strong, readonly, nullable) Core3DTexturingRecipeProjection *recipeProjection;
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly) Core3DAssetAtlasCurrentness currentness;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
              completion:(void (^)(Core3DAssetAtlasPreparationResult result,
                                   NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:completion:));
- (void)applyWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                      NSString *detail))completion
    NS_SWIFT_NAME(apply(completion:));
- (void)regenerateWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                           NSString *detail))completion
    NS_SWIFT_NAME(regenerate(completion:));
//! Explicit SYEB/1 painted preservation; Apply and Regenerate never invoke it.
- (void)bakePaintedWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                            NSString *detail))completion
    NS_SWIFT_NAME(bakePainted(completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DFaceImagePreparationResult) {
    Core3DFaceImagePreparationResultPrepared = 0,
    Core3DFaceImagePreparationResultUnchanged,
    Core3DFaceImagePreparationResultStaleSource,
    Core3DFaceImagePreparationResultStaleFace,
    Core3DFaceImagePreparationResultAmbiguousFaceRemap,
    Core3DFaceImagePreparationResultUnsupportedSurface,
    Core3DFaceImagePreparationResultMissingResource,
    Core3DFaceImagePreparationResultStaleResource,
    Core3DFaceImagePreparationResultForeignResource,
    Core3DFaceImagePreparationResultUnsupportedDownstream,
    Core3DFaceImagePreparationResultRejected,
};

typedef NS_ENUM(NSInteger, Core3DFaceImageCurrentness) {
    Core3DFaceImageCurrentnessAbsent = 0,
    Core3DFaceImageCurrentnessCurrent,
    Core3DFaceImageCurrentnessStale,
};

//! One fail-closed, selection-bound opening for the E3 face-image bindings of
//! one retained solid owner and one captured planar face (row 278b; consumes
//! the portion-1 SYFI/1 owner and the portion-2 document transaction
//! surface). Descriptors are presentation data; only this opaque opening may
//! mutate. Set uses resourceIdentifier/role/colorSpace plus the seven
//! transform fields; Edit uses only the seven; Remove has its own typed
//! method. Face/owner/generation/proof remain captured authority, never
//! candidate overrides.
__attribute__((objc_subclassing_restricted))
@interface Core3DFaceImageOpening : NSObject
//! Nil when this opening is stale, cancelled, applying or terminal.
@property(nonatomic, strong, readonly, nullable) Core3DTexturingRecipeProjection *recipeProjection;
@property(nonatomic,copy,readonly) NSDictionary<NSString *, id> *descriptor;
@property(nonatomic,readonly) Core3DFaceImageCurrentness currentness;
- (void)prepareCandidate:(NSDictionary<NSString *, id> *)candidate
              completion:(void (^)(Core3DFaceImagePreparationResult result,
                                   NSString *detail))completion
    NS_SWIFT_NAME(prepare(candidate:completion:));
- (void)applyWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                      NSString *detail))completion
    NS_SWIFT_NAME(apply(completion:));
- (void)regenerateWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                           NSString *detail))completion
    NS_SWIFT_NAME(regenerate(completion:));
- (void)removeWithCompletion:(void (^)(Core3DProfileConstructionResult result,
                                       NSString *detail))completion
    NS_SWIFT_NAME(remove(completion:));
- (BOOL)cancel;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

typedef NS_ENUM(NSInteger, Core3DFaceImageResourceAdoptionResult) {
    Core3DFaceImageResourceAdoptionResultCommitted = 0,
    Core3DFaceImageResourceAdoptionResultRejected,
    Core3DFaceImageResourceAdoptionResultBusy,
    Core3DFaceImageResourceAdoptionResultRecoveryRequired,
};

//! Read-only readback of one document-owned E3 face-image resource (278b
//! portion 4b). Snapshots are vended only by the native document surface;
//! both byte arrays are the exact stored original and working payloads.
__attribute__((objc_subclassing_restricted))
@interface Core3DFaceImageResourceSnapshot : NSObject
@property(nonatomic,copy,readonly) NSString *resourceIdentifier;
@property(nonatomic,copy,readonly) NSString *originalContentSHA256;
@property(nonatomic,copy,readonly) NSString *workingContentSHA256;
@property(nonatomic,copy,readonly) NSString *originalFormat;
@property(nonatomic,copy,readonly) NSString *workingFormat;
@property(nonatomic,copy,readonly) NSString *alphaInterpretation;
@property(nonatomic,readonly) NSUInteger originalWidthTexels;
@property(nonatomic,readonly) NSUInteger originalHeightTexels;
@property(nonatomic,readonly) NSUInteger workingWidthTexels;
@property(nonatomic,readonly) NSUInteger workingHeightTexels;
@property(nonatomic,copy,readonly) NSData *originalBytes;
@property(nonatomic,copy,readonly) NSData *workingBytes;
- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;
@end

NS_ASSUME_NONNULL_END
