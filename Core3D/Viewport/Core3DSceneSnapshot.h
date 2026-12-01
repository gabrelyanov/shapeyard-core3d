//
//  Core3DSceneSnapshot.h
//  Core3D
//
//  Immutable renderer-neutral scene values exposed to Objective-C and Swift.
//


#import <Foundation/Foundation.h>
#import <simd/simd.h>

NS_ASSUME_NONNULL_BEGIN

#if __has_attribute(objc_subclassing_restricted)
#define CORE3D_SCENE_FINAL_CLASS __attribute__((objc_subclassing_restricted))
#else
#define CORE3D_SCENE_FINAL_CLASS
#endif

//! Stable scalar vertex layout. Do not replace these members with SIMD vectors:
//! their alignment would change the public buffer ABI.
typedef struct NS_SWIFT_SENDABLE Core3DSceneVertex {
    float positionX;
    float positionY;
    float positionZ;
    float normalX;
    float normalY;
    float normalZ;
    float textureU;
    float textureV;
} Core3DSceneVertex;

//! Packed independent line segment; no SIMD padding. Coordinates are in the
//! same mesh-local space as Core3DSceneVertex. Apply the render item's transform.
typedef struct NS_SWIFT_SENDABLE Core3DSceneEdgeSegment {
    float startX, startY, startZ;
    float endX, endY, endZ;
    uint32_t edgeIndex;
    uint32_t faceIndex;
} Core3DSceneEdgeSegment;

//! Private derivative: one packed float4 (tangent xyz, bitangent sign w) per
//! triangle index corner. The eight-float scene vertex ABI is unchanged.
//! This helper does not publish normal-map support or mutate a document.
CORE3D_SCENE_FINAL_CLASS
@interface Core3DSceneTangentSpace : NSObject
+ (nullable NSData *)cornerTangentsForVertexData:(NSData *)vertexData
                              triangleIndexData:(NSData *)triangleIndexData
                          hasTextureCoordinates:(BOOL)hasTextureCoordinates
                                          error:(NSError * _Nullable * _Nullable)error
    NS_SWIFT_NAME(cornerTangents(vertexData:triangleIndexData:hasTextureCoordinates:));
#if DEBUG
// Codec qualification seam only. No native document ownership or GLB admission.
+ (nullable NSData *)debugEncodeAuthoredFrames:(NSData *)frames
                             geometryIdentity:(NSData *)geometryIdentity
                                        error:(NSError * _Nullable * _Nullable)error
    NS_SWIFT_NAME(debugEncodeAuthoredFrames(_:geometryIdentity:));
+ (nullable NSData *)debugDecodeAuthoredFrames:(NSData *)archive
                             geometryIdentity:(NSData *)geometryIdentity
                                        error:(NSError * _Nullable * _Nullable)error
    NS_SWIFT_NAME(debugDecodeAuthoredFrames(_:geometryIdentity:));
+ (NSDictionary<NSString *, id> *)debugPersistentFrameRecord:(NSData *)archive
                                                      mode:(NSInteger)mode
                                                    budget:(NSUInteger)limit
    NS_SWIFT_NAME(debugPersistentFrameRecord(_:mode:budget:));
+ (NSDictionary<NSString *, id> *)debugAuthoredGeometryIdentity:(NSInteger)mode
    NS_SWIFT_NAME(debugAuthoredGeometryIdentity(_:));
+ (NSDictionary<NSString *, id> *)debugNativeFrameAssociation:(NSData *)archive mode:(NSInteger)mode
    NS_SWIFT_NAME(debugNativeFrameAssociation(_:mode:));
+ (NSDictionary<NSString *, id> *)debugFrameOwner:(NSData *)archive replacement:(NSData *)replacement mode:(NSInteger)mode
    NS_SWIFT_NAME(debugFrameOwner(_:replacement:mode:));
// Diagnostic admitted-geometry import only; no tangent/frame ownership is published.
+ (NSDictionary<NSString *, id> *)debugGLBPrimitiveOwnership:(NSData *)data NS_SWIFT_NAME(debugGLBPrimitiveOwnership(_:));
// Isolated transaction dispatch proof; does not attach observers to live projects.
+ (NSDictionary<NSString *, id> *)debugTransactionObserver NS_SWIFT_NAME(debugTransactionObserver());
// Exercises actual OcctDocument reset, bounded observation, and thread rejection.
+ (NSDictionary<NSString *, id> *)debugLiveTransactionProbeLifecycle NS_SWIFT_NAME(debugLiveTransactionProbeLifecycle());
// Isolated policy proof only; does not issue tokens or attach to live documents.
+ (NSDictionary<NSString *, NSNumber *> *)debugNativeIntentPolicy:(NSInteger)family NS_SWIFT_NAME(debugNativeIntentPolicy(_:));
+ (NSDictionary<NSString *, NSNumber *> *)debugMeshElementSelectionPolicy NS_SWIFT_NAME(debugMeshElementSelectionPolicy());
+ (NSDictionary<NSString *, id> *)debugCurrentTessellationMeshCopy:(NSInteger)mode NS_SWIFT_NAME(debugCurrentTessellationMeshCopy(_:));
// Reads the persisted copy source-face provenance from private document bytes
// only; never attaches to a live project. Mode 1 also proves a DEBUG-injected
// wrong-length digest reads Malformed and is restored without a transaction.
// Reports corruptionCode (0 on success), corruptionAccepted, corruptedState
// (-1 if no mutated read occurred), and the restored record.
+ (NSDictionary<NSString *, id> *)debugCopySourceFaceProvenance:(NSData *)document
                                               entityIdentifier:(NSString *)identifier
                                                           mode:(NSInteger)mode
    NS_SWIFT_NAME(debugCopySourceFaceProvenance(_:entityIdentifier:mode:));
+ (NSDictionary<NSString *, id> *)debugFrameUVEdit:(NSData *)archive mode:(NSInteger)mode
    NS_SWIFT_NAME(debugFrameUVEdit(_:mode:));
+ (NSDictionary<NSString *, id> *)debugFrameCopy:(NSData *)archive replacement:(NSData *)replacement mode:(NSInteger)mode
    NS_SWIFT_NAME(debugFrameCopy(_:replacement:mode:));
+ (NSDictionary<NSString *, id> *)debugFrameDocument:(NSData *)archive replacement:(NSData *)replacement mode:(NSInteger)mode
    NS_SWIFT_NAME(debugFrameDocument(_:replacement:mode:));
#endif
@end

typedef NS_ENUM(NSInteger, Core3DSceneProjection) {
    Core3DSceneProjectionPerspective = 0,
    Core3DSceneProjectionOrthographic = 1,
};

typedef NS_ENUM(NSInteger, Core3DSceneAlphaMode) {
    Core3DSceneAlphaModeOpaque = 0,
    Core3DSceneAlphaModeMask = 1,
    Core3DSceneAlphaModeBlend = 2,
};

typedef NS_ENUM(NSInteger, Core3DSceneCullMode) {
    Core3DSceneCullModeNone = 0,
    Core3DSceneCullModeBack = 1,
    Core3DSceneCullModeFront = 2,
};

typedef NS_ENUM(NSInteger, Core3DSceneGeometryKind) {
    Core3DSceneGeometryKindSurfaceTriangles = 0,
    Core3DSceneGeometryKindNativeC1Wire = 1,
};

//! Frozen source-face analytic vocabulary shared with provenance-v1.
typedef NS_ENUM(NSInteger, Core3DSceneAnalyticSurfaceType) {
    Core3DSceneAnalyticSurfaceTypePlane = 0,
    Core3DSceneAnalyticSurfaceTypeCylinder = 1,
    Core3DSceneAnalyticSurfaceTypeTorus = 2,
    Core3DSceneAnalyticSurfaceTypeOther = 3,
};

typedef NS_ENUM(NSInteger, Core3DSceneTextureEncoding) {
    Core3DSceneTextureEncodingPNG = 0,
    Core3DSceneTextureEncodingJPEG,
    Core3DSceneTextureEncodingGIF,
    Core3DSceneTextureEncodingTIFF,
    Core3DSceneTextureEncodingBMP,
    Core3DSceneTextureEncodingWebP,
};

//! E3 face-image appearance roles (278b), mirroring the committed record.
typedef NS_ENUM(NSInteger, Core3DSceneFaceImageRole) {
    Core3DSceneFaceImageRoleBaseColor = 0,
    Core3DSceneFaceImageRoleEmissive,
    Core3DSceneFaceImageRoleMetallicRoughness,
    Core3DSceneFaceImageRoleOcclusion,
    Core3DSceneFaceImageRoleNormal,
};

//! Independent per-binding sampler wrap modes for E3 face images.
typedef NS_ENUM(NSInteger, Core3DSceneFaceImageWrap) {
    Core3DSceneFaceImageWrapClampToEdge = 0,
    Core3DSceneFaceImageWrapRepeat,
    Core3DSceneFaceImageWrapMirroredRepeat,
};

typedef NS_ENUM(NSInteger, Core3DSceneRenderRole) {
    Core3DSceneRenderRoleModel = 0,
    Core3DSceneRenderRoleSelectionHighlight,
    Core3DSceneRenderRoleBooleanActor,
    Core3DSceneRenderRoleBooleanSubject,
    Core3DSceneRenderRoleChamferPreview,
    Core3DSceneRenderRoleMirrorPreview,
    Core3DSceneRenderRoleGizmo,
    Core3DSceneRenderRoleGrid,
    Core3DSceneRenderRoleTrihedron,
    Core3DSceneRenderRoleLinearArrayPreview,
    Core3DSceneRenderRoleShellPreview = 10,
    Core3DSceneRenderRoleRadialArrayPreview = 11,
};

typedef NS_ENUM(NSInteger, Core3DSceneCoordinateSpace) {
    Core3DSceneCoordinateSpaceWorld = 0,
    Core3DSceneCoordinateSpaceWorldAnchorPixels,
};

//! Original coordinate authority of one persisted reference-axis component.
typedef NS_ENUM(NSInteger, Core3DSceneReferenceSpace) {
    Core3DSceneReferenceSpaceObject = 0,
    Core3DSceneReferenceSpaceWorld = 1,
};

typedef NS_ENUM(NSInteger, Core3DSceneDepthPolicy) {
    Core3DSceneDepthPolicyScene = 0,
    Core3DSceneDepthPolicyTopmost,
};

typedef NS_ENUM(NSInteger, Core3DSceneRenderStyle) {
    Core3DSceneRenderStyleShaded = 0,
    Core3DSceneRenderStyleWireframe,
};

typedef NS_ENUM(NSInteger, Core3DScenePresentationOverlayKind) {
    Core3DScenePresentationOverlayKindNone = 0,
    Core3DScenePresentationOverlayKindMoveRotateGizmo,
    Core3DScenePresentationOverlayKindScaleGizmo,
    Core3DScenePresentationOverlayKindMirrorGizmo,
    Core3DScenePresentationOverlayKindMirrorPreview,
    Core3DScenePresentationOverlayKindBooleanSubtractPreview,
    Core3DScenePresentationOverlayKindBooleanUnionPreview,
    Core3DScenePresentationOverlayKindBooleanIntersectPreview,
    Core3DScenePresentationOverlayKindChamferPreview,
    Core3DScenePresentationOverlayKindLinearArrayPreview,
    Core3DScenePresentationOverlayKindShellPreview = 10,
    Core3DScenePresentationOverlayKindRadialArrayPreview = 11,
};

typedef NS_ENUM(NSInteger, Core3DSceneElementKind) {
    Core3DSceneElementKindNone = 0,
    Core3DSceneElementKindObject,
    Core3DSceneElementKindFace,
    Core3DSceneElementKindEdge,
    Core3DSceneElementKindVertex,
};

//! Whether an instance preserves or reverses the winding defined by its mesh.
typedef NS_ENUM(NSInteger, Core3DSceneWinding) {
    Core3DSceneWindingAsDefined = 0,
    Core3DSceneWindingReversed = 1,
};

CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneRevisionVector : NSObject

//! Monotonic revision of every published snapshot.
@property (nonatomic, assign, readonly) uint64_t snapshotRevision;
@property (nonatomic, assign, readonly) uint64_t documentGeneration;
@property (nonatomic, assign, readonly) uint64_t modelRevision;
@property (nonatomic, assign, readonly) uint64_t presentationRevision;
@property (nonatomic, assign, readonly) uint64_t cameraRevision;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end

CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneBounds : NSObject

@property (nonatomic, assign, readonly) simd_double3 minimum;
@property (nonatomic, assign, readonly) simd_double3 maximum;
@property (nonatomic, assign, readonly, getter=isValid) BOOL valid;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end

CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneCameraSnapshot : NSObject

//! Per-view lesson lighting; no saved material or export changes.
@property (nonatomic, assign, readonly) BOOL lessonLightingEnabled;
@property (nonatomic, assign, readonly) simd_double3 eye;
@property (nonatomic, assign, readonly) simd_double3 center;
@property (nonatomic, assign, readonly) simd_double3 up;
@property (nonatomic, assign, readonly) Core3DSceneProjection projection;
//! True vertical projection values, independent of viewport aspect.
@property (nonatomic, assign, readonly) double verticalFieldOfViewRadians;
@property (nonatomic, assign, readonly) double orthographicHeight;
@property (nonatomic, assign, readonly) double nearPlane;
@property (nonatomic, assign, readonly) double farPlane;
@property (nonatomic, assign, readonly) double aspectRatio;
@property (nonatomic, assign, readonly) simd_uint2 viewportSizePixels;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end

CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneTextureSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *identifier;
@property (nonatomic, assign, readonly) Core3DSceneTextureEncoding encoding;
@property (nonatomic, assign, readonly) uint32_t pixelWidth;
@property (nonatomic, assign, readonly) uint32_t pixelHeight;
@property (nonatomic, copy, readonly) NSData *encodedData;
@property (nonatomic, assign, readonly, getter=isPaintedAtlasDerivative) BOOL paintedAtlasDerivative;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneMaterialSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *identifier;
@property (nonatomic, assign, readonly) simd_float4 linearBaseColorRGBA;
@property (nonatomic, assign, readonly) simd_float3 linearEmissionRGB;
@property (nonatomic, assign, readonly) float metallic;
@property (nonatomic, assign, readonly) float roughness;
@property (nonatomic, assign, readonly) float indexOfRefraction;
@property (nonatomic, assign, readonly) Core3DSceneAlphaMode alphaMode;
@property (nonatomic, assign, readonly) float alphaCutoff;
@property (nonatomic, assign, readonly) Core3DSceneCullMode cullMode;
//! Compatibility view of cullMode; true exactly when no faces are culled.
@property (nonatomic, assign, readonly, getter=isDoubleSided) BOOL doubleSided;
//! Index into Core3DSceneSnapshot.textures, or -1 for a scalar material.
@property (nonatomic, assign, readonly) NSInteger baseColorTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasBaseColorTexture;
@property (nonatomic, assign, readonly) NSInteger emissiveTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasEmissiveTexture;
//! Linear maps; encoded resource identity is independent of binding role.
@property (nonatomic, assign, readonly) NSInteger metallicRoughnessTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasMetallicRoughnessTexture;
@property (nonatomic, assign, readonly) NSInteger occlusionTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasOcclusionTexture;
@property (nonatomic, assign, readonly) NSInteger normalTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasNormalTexture;
//! The Material preset's name ("Steel", "Chrome") when a preset gives this
//! material its look and no authored PBR replaces it; nil otherwise.
@property (nonatomic, copy, readonly, nullable) NSString *presetName;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! A face-aligned index range owned by a reusable mesh definition.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneFacePrimitiveSnapshot : NSObject

@property (nonatomic, assign, readonly) uint32_t firstIndex;
@property (nonatomic, assign, readonly) uint32_t indexCount;
@property (nonatomic, assign, readonly) uint32_t faceIndex;
//! True only when this primitive has usable UVs for every published vertex.
@property (nonatomic, assign, readonly) BOOL hasTextureCoordinates;
//! Immutable part-local analytic source-face evidence. Parameters are packed
//! native-endian doubles and are bounded to 11 values; the digest is 64
//! lower-hex characters. Polygon-only sources publish hasAnalytic... == NO.
@property (nonatomic, assign, readonly) BOOL hasAnalyticSourceFaceWitness;
@property (nonatomic, assign, readonly) Core3DSceneAnalyticSurfaceType analyticSurfaceType;
@property (nonatomic, copy, readonly) NSData *analyticParameters;
@property (nonatomic, assign, readonly, getter=isAnalyticSurfaceReversed) BOOL analyticSurfaceReversed;
@property (nonatomic, copy, readonly) NSString *analyticSourceFaceWitnessSHA256;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! Per-instance styling and picking for the corresponding mesh primitive.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DScenePrimitiveBindingSnapshot : NSObject

@property (nonatomic, assign, readonly) uint32_t materialIndex;
//! Index into Core3DSceneSnapshot.pickTable. Zero always means no hit.
@property (nonatomic, assign, readonly) uint32_t pickToken;
//! Hidden faces remain in mesh topology but are skipped by renderers and picking.
@property (nonatomic, assign, readonly, getter=isVisible) BOOL visible;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! One committed E3 face-image binding observed on a render item: durable
//! record identifiers, the per-binding UV transform and independent sampler
//! wrap modes, plus this publication's transient semantic face association.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneFaceImageBindingSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *bindingIdentifier;
@property (nonatomic, copy, readonly) NSString *faceIdentifier;
@property (nonatomic, copy, readonly) NSString *resourceIdentifier;
@property (nonatomic, assign, readonly) Core3DSceneFaceImageRole role;
@property (nonatomic, assign, readonly) BOOL srgbColorSpace;
@property (nonatomic, assign, readonly) double scaleU;
@property (nonatomic, assign, readonly) double scaleV;
@property (nonatomic, assign, readonly) double offsetU;
@property (nonatomic, assign, readonly) double offsetV;
@property (nonatomic, assign, readonly) double rotationDegrees;
@property (nonatomic, assign, readonly) Core3DSceneFaceImageWrap wrapU;
@property (nonatomic, assign, readonly) Core3DSceneFaceImageWrap wrapV;
//! Semantic topology index of the bound face in the item's mesh. Transient
//! publication association only, never persisted face authority.
@property (nonatomic, assign, readonly) uint32_t faceIndex;
//! Index into Core3DSceneSnapshot.textures with the working bytes, or -1.
@property (nonatomic, assign, readonly) NSInteger textureIndex;
@property (nonatomic, assign, readonly) BOOL hasTexture;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! One current E4 final-UV base-color derivative. It is not persisted
//! authority and does not reuse the painted-atlas or E3 binding identities.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneDecalDerivedAppearanceSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *ownerDefinitionIdentifier;
@property (nonatomic, copy, readonly) NSString *bakeProof;
@property (nonatomic, assign, readonly) uint32_t faceIndex;
@property (nonatomic, assign, readonly) NSInteger baseColorTextureIndex;
@property (nonatomic, assign, readonly) BOOL hasBaseColorTexture;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneMeshSnapshot : NSObject

@property (nonatomic, assign, readonly) Core3DSceneGeometryKind geometryKind;
//! Canonical SYCV/SYCO bytes. Empty for surface triangles; immutable scene
//! description only and never native edit authority.
@property (nonatomic, copy, readonly) NSData *nativeC1DefinitionData;
@property (nonatomic, copy, readonly) NSData *nativeC1OwnerData;
@property (nonatomic, copy, readonly) NSData *nativeC1DefinitionDigest;
@property (nonatomic, assign, readonly) uint64_t nativeC1DefinitionRevision;
@property (nonatomic, assign, readonly) uint64_t nativeC1FrameRevision;
@property (nonatomic, copy, readonly) NSString *definitionIdentifier;
//! Empty on master geometry. Non-empty values identify the current ephemeral
//! final-UV SYEB derivative and the master definition it leaves untouched.
@property (nonatomic, copy, readonly) NSString *paintedAtlasMasterDefinitionIdentifier;
@property (nonatomic, copy, readonly) NSString *paintedAtlasBakeProof;
@property (nonatomic, assign, readonly, getter=isPaintedAtlasDerivative) BOOL paintedAtlasDerivative;
@property (nonatomic, assign, readonly) uint64_t geometryRevision;
@property (nonatomic, strong, readonly) Core3DSceneBounds *localBounds;
//! Exact semantic topology cardinality. All-zero values mean this render mesh
//! exposes no stable BRep topology (for example, an imported polygon mesh).
@property (nonatomic, assign, readonly) uint32_t faceCount;
@property (nonatomic, assign, readonly) uint32_t edgeCount;
@property (nonatomic, assign, readonly) uint32_t topologyVertexCount;

//! Owned interleaved Core3DSceneVertex bytes.
//! Empty together when absent. Tangents are float4 per index corner, not vertex.
//! Identifier includes basis provenance and exact frame bytes for GPU cache keys.
@property (nonatomic, copy, readonly) NSData *cornerTangentData;
@property (nonatomic, copy, readonly) NSString *tangentIdentifier;
@property (nonatomic, assign, readonly) BOOL hasCornerTangents;
@property (nonatomic, copy, readonly) NSData *vertexData;
//! Owned uint32_t index bytes.
@property (nonatomic, copy, readonly) NSData *indexData;
//! Optional BRep boundary lines, never triangle diagonals or surface isolines.
//! Shared edges occur per incident face; draw only visible face bindings.
//! Periodic surface seams and degenerate edges are omitted. Empty for meshes
//! without BRep edge polygons and native C1 wires. No GPU pick tokens are added.
@property (nonatomic, copy, readonly) NSData *edgeSegmentData;
//! One byte per topological edge, indexed like Core3DSceneEdgeSegment.edgeIndex;
//! empty when unknown, and then every edge is drawn. 0 = an ordinary border,
//! 1 = the two faces meet smoothly along the edge, 2 = a closed seam between two
//! flat faces in one plane. Decided once at tessellation. While whole objects
//! are worked on a renderer leaves 1 and 2 out where both faces look the same.
@property (nonatomic, copy, readonly) NSData *edgeDrawClassData;
@property (nonatomic, assign, readonly) NSUInteger edgeSegmentCount;
@property (nonatomic, assign, readonly) NSUInteger edgeSegmentStride;
//! Number of tessellated render vertices, not semantic topology vertices.
@property (nonatomic, assign, readonly) NSUInteger vertexCount;
@property (nonatomic, assign, readonly) NSUInteger indexCount;
@property (nonatomic, assign, readonly) NSUInteger vertexStride;
@property (nonatomic, assign, readonly) NSUInteger indexStride;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneFacePrimitiveSnapshot *> *facePrimitives;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneRenderItemSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *entityIdentifier;
@property (nonatomic, assign, readonly) uint32_t meshIndex;
@property (nonatomic, assign, readonly) simd_double4x4 worldTransform;
//! True for committed full-scene model items. Transient overlay items do not
//! claim persistent reference-axis authority.
@property (nonatomic, assign, readonly) BOOL hasReferenceAxis;
//! True-world values resolved before mesh recentering or render-origin shifts.
@property (nonatomic, assign, readonly) simd_double3 referencePivotWorld;
@property (nonatomic, assign, readonly) simd_double3 referenceDirectionWorld;
//! Original persisted spaces, retained for mixed-space editing semantics.
@property (nonatomic, assign, readonly) Core3DSceneReferenceSpace referencePivotSpace;
@property (nonatomic, assign, readonly) Core3DSceneReferenceSpace referenceDirectionSpace;
@property (nonatomic, assign, readonly, getter=isReferenceAxisAuthored) BOOL referenceAxisAuthored;
@property (nonatomic, assign, readonly) Core3DSceneWinding winding;
@property (nonatomic, assign, readonly, getter=isVisible) BOOL visible;
@property (nonatomic, assign, readonly, getter=isSelectable) BOOL selectable;
@property (nonatomic, assign, readonly, getter=isSelected) BOOL selected;
@property (nonatomic, copy, readonly) NSString *name;
@property (nonatomic, copy, readonly) NSString *groupIdentifier;
@property (nonatomic, copy, readonly) NSString *groupName;
@property (nonatomic, assign, readonly) Core3DSceneRenderRole renderRole;
@property (nonatomic, assign, readonly) Core3DSceneCoordinateSpace coordinateSpace;
@property (nonatomic, assign, readonly) Core3DSceneDepthPolicy depthPolicy;
@property (nonatomic, assign, readonly) Core3DSceneRenderStyle renderStyle;
@property (nonatomic, strong, readonly, nullable) Core3DSceneMaterialSnapshot *nativeWirePresentation;
//! One binding for each face primitive in the referenced mesh.
@property (nonatomic, copy, readonly) NSArray<Core3DScenePrimitiveBindingSnapshot *> *primitiveBindings;
//! Committed E3 face-image bindings observed on this item; empty when none.
@property (nonatomic, copy, readonly) NSArray<Core3DSceneFaceImageBindingSnapshot *> *faceImageBindings;
//! Current E4 derived products. Empty preserves the existing E3/SYEB route.
@property (nonatomic, copy, readonly) NSArray<Core3DSceneDecalDerivedAppearanceSnapshot *> *decalDerivedAppearances;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneElementIdentifier : NSObject

@property (nonatomic, copy, readonly) NSString *entityIdentifier;
@property (nonatomic, assign, readonly) Core3DSceneElementKind kind;
@property (nonatomic, assign, readonly) uint32_t topologyIndex;
@property (nonatomic, assign, readonly) uint64_t geometryRevision;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneSelectionSnapshot : NSObject

@property (nonatomic, copy, readonly) NSArray<Core3DSceneElementIdentifier *> *selectedElements;
@property (nonatomic, strong, readonly, nullable) Core3DSceneElementIdentifier *hoveredElement;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! Lightweight camera publication paired with the most recent committed full
//! scene. Document, model, and presentation revisions stay anchored to that
//! scene; snapshot and camera revisions may advance. This object contains no
//! mesh or material payload.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneFrameSnapshot : NSObject

@property (nonatomic, copy, readonly) NSString *publicationSourceIdentifier;
@property (nonatomic, strong, readonly) Core3DSceneRevisionVector *revisions;
@property (nonatomic, strong, readonly) Core3DSceneCameraSnapshot *camera;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


//! Transient renderer-neutral presentation paired with one exact committed
//! full-scene publication. Empty arrays are a valid explicit overlay clear.
CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DScenePresentationOverlaySnapshot : NSObject

@property (nonatomic, assign, readonly) uint32_t schemaVersion;
@property (nonatomic, assign, readonly) Core3DScenePresentationOverlayKind kind;
@property (nonatomic, copy, readonly) NSString *publicationSourceIdentifier;
@property (nonatomic, assign, readonly) uint64_t baseSnapshotRevision;
@property (nonatomic, assign, readonly) uint64_t baseDocumentGeneration;
@property (nonatomic, assign, readonly) uint64_t baseModelRevision;
@property (nonatomic, assign, readonly) uint64_t basePresentationRevision;
@property (nonatomic, assign, readonly) uint64_t overlayRevision;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneMeshSnapshot *> *meshes;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneRenderItemSnapshot *> *renderItems;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneMaterialSnapshot *> *materials;
@property (nonatomic, copy, readonly) NSArray<NSString *> *suppressedEntityIdentifiers;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end


CORE3D_SCENE_FINAL_CLASS NS_SWIFT_SENDABLE
@interface Core3DSceneSnapshot : NSObject

@property (nonatomic, assign, readonly) uint32_t schemaVersion;
@property (nonatomic, copy, readonly) NSString *publicationSourceIdentifier;
@property (nonatomic, strong, readonly) Core3DSceneRevisionVector *revisions;
//! Convenience alias for revisions.snapshotRevision.
@property (nonatomic, assign, readonly) uint64_t snapshotRevision;
//! Real-world length of one scene coordinate unit.
@property (nonatomic, assign, readonly) double metersPerUnit;
//! World-space origin subtracted before float vertex publication.
@property (nonatomic, assign, readonly) simd_double3 renderOrigin;
//! Authoritative semantic selection mode for this publication. Scene
//! snapshots publish Object, Face, or Edge; Vertex is not a V1 mode.
@property (nonatomic, assign, readonly) Core3DSceneElementKind selectionMode;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneMeshSnapshot *> *meshes;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneRenderItemSnapshot *> *renderItems;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneMaterialSnapshot *> *materials;
@property (nonatomic, copy, readonly) NSArray<Core3DSceneTextureSnapshot *> *textures;
//! GPU pick token to semantic element mapping. Index zero is no hit.
@property (nonatomic, copy, readonly) NSArray<Core3DSceneElementIdentifier *> *pickTable;
@property (nonatomic, strong, readonly) Core3DSceneCameraSnapshot *camera;
@property (nonatomic, strong, readonly) Core3DSceneSelectionSnapshot *selection;

- (instancetype)init NS_UNAVAILABLE;
+ (instancetype)new NS_UNAVAILABLE;

@end

NS_ASSUME_NONNULL_END

#undef CORE3D_SCENE_FINAL_CLASS
