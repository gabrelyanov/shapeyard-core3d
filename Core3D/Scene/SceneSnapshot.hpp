//
//  SceneSnapshot.hpp
//  Core3D
//
//  Immutable, renderer-neutral scene values. Keep this header free of OCCT,
//  UIKit, Foundation, and graphics API types so published snapshots can safely
//  cross from the model owner to any renderer.
//

#ifndef Core3D_SceneSnapshot_hpp
#define Core3D_SceneSnapshot_hpp

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace core3d::scene {

//! Update the Swift Metal support and GLB export schema gates with this contract.
inline constexpr std::uint32_t kSceneSnapshotSchemaVersion = 10;
inline constexpr std::uint32_t kPresentationOverlaySnapshotSchemaVersion = 10;

struct Float2 {
    float x = 0.0f;
    float y = 0.0f;
};

struct Float3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

struct Float4 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;
};

struct Double3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct UInt2 {
    std::uint32_t x = 0;
    std::uint32_t y = 0;
};

//! Column-major matrix applied to a column vector: world = M * object.
struct Matrix4d {
    std::array<double, 16> values = {
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        0.0, 0.0, 0.0, 1.0,
    };
};

struct Bounds3d {
    Double3 minimum;
    Double3 maximum;
    bool valid = false;
};

enum class Projection : std::uint8_t {
    Perspective = 0,
    Orthographic = 1,
};

enum class AlphaMode : std::uint8_t {
    Opaque = 0,
    Mask = 1,
    Blend = 2,
};

enum class CullMode : std::uint8_t {
    None = 0,
    Back = 1,
    Front = 2,
};

enum class TextureEncoding : std::uint8_t {
    PNG = 0,
    JPEG,
    GIF,
    TIFF,
    BMP,
    WebP,
};

enum class RenderRole : std::uint8_t {
    Model = 0,
    SelectionHighlight,
    BooleanActor,
    BooleanSubject,
    ChamferPreview,
    MirrorPreview,
    Gizmo,
    Grid,
    Trihedron,
    LinearArrayPreview,
    ShellPreview = 10,
    RadialArrayPreview = 11,
};

enum class CoordinateSpace : std::uint8_t {
    World = 0,
    WorldAnchorPixels,
};

//! Original coordinate authority of one persisted reference-axis component.
//! This is deliberately separate from render-item CoordinateSpace.
enum class ReferenceSpace : std::uint8_t {
    Object = 0,
    World = 1,
};

enum class DepthPolicy : std::uint8_t {
    Scene = 0,
    Topmost,
};

enum class RenderStyle : std::uint8_t {
    Shaded = 0,
    Wireframe,
};

enum class PresentationOverlayKind : std::uint8_t {
    None = 0,
    MoveRotateGizmo,
    ScaleGizmo,
    MirrorGizmo,
    MirrorPreview,
    BooleanSubtractPreview,
    BooleanUnionPreview,
    BooleanIntersectPreview,
    ChamferPreview,
    LinearArrayPreview,
    ShellPreview = 10,
    RadialArrayPreview = 11,
};

enum class ElementKind : std::uint8_t {
    None = 0,
    Object,
    Face,
    Edge,
    Vertex,
};

struct ElementIdentifier {
    std::string entityIdentifier;
    ElementKind kind = ElementKind::None;
    std::uint32_t topologyIndex = 0;
    std::uint64_t geometryRevision = 0;
};

struct RevisionVector {
    std::uint64_t snapshot = 0;
    std::uint64_t documentGeneration = 0;
    std::uint64_t model = 0;
    std::uint64_t presentation = 0;
    std::uint64_t camera = 0;
};

//! Stable interleaved vertex layout copied into public immutable NSData.
struct Vertex {
    float positionX = 0.0f;
    float positionY = 0.0f;
    float positionZ = 0.0f;
    float normalX = 0.0f;
    float normalY = 0.0f;
    float normalZ = 1.0f;
    float textureU = 0.0f;
    float textureV = 0.0f;
};

static_assert(sizeof(Vertex) == sizeof(float) * 8,
              "Scene vertex layout must remain an explicit eight-float ABI");

struct MaterialSnapshot {
    std::string identifier;
    Float4 baseColor = {0.6f, 0.6f, 0.6f, 1.0f};
    Float3 emission;
    float metallic = 0.0f;
    float roughness = 0.5f;
    float indexOfRefraction = 1.5f;
    AlphaMode alphaMode = AlphaMode::Opaque;
    float alphaCutoff = 0.5f;
    CullMode cullMode = CullMode::None;
    //! Indices into SceneSnapshot::textures, or -1 when that map is absent.
    std::int32_t baseColorTextureIndex = -1;
    std::int32_t emissiveTextureIndex = -1;
    //! Linear data maps: roughness G / metallic B, and occlusion R.
    std::int32_t metallicRoughnessTextureIndex = -1;
    std::int32_t occlusionTextureIndex = -1;
    //! Linear RGB, +Y tangent-space normal, scale 1. Requires corner frames.
    std::int32_t normalTextureIndex = -1;
    //! OCCT preset name ("Steel", "Chrome") when the part's look comes from a
    //! Material preset and no authored PBR replaces it; empty otherwise. A
    //! label for exporters only: it takes no part in values, hash or identity.
    std::string presetName;
};

//! Immutable app-owned encoded raster copied from an embedded XCAF texture.
//! Renderers decode this single-frame payload within the published dimensions
//! and aggregate budgets; no document-owned pointer or external path escapes.
struct TextureResourceSnapshot {
    std::string identifier;
    TextureEncoding encoding = TextureEncoding::PNG;
    std::uint32_t pixelWidth = 0;
    std::uint32_t pixelHeight = 0;
    std::vector<std::uint8_t> encodedBytes;
    //! True only for a current SYEB/1 export product. The identifier remains
    //! the exact content address; this marker controls consumer precedence.
    bool paintedAtlasDerivative = false;
};

//! Exact part-local BRep source-face evidence captured during the same face
//! traversal that creates a primitive's pre-atlas range. Parameters use the
//! frozen provenance-v1 vocabulary (at most 11 finite doubles); the digest is
//! a 64-character lower-hex analytic witness. Unavailable is valid for
//! polygon-only sources but cannot satisfy F2 admission.
struct AnalyticSourceFaceWitness {
    bool available = false;
    int surfaceType = 3;
    bool reversed = false;
    std::vector<double> params;
    std::string digest;
};

struct MeshPrimitive {
    std::uint32_t firstIndex = 0;
    std::uint32_t indexCount = 0;
    std::uint32_t faceIndex = 0;
    //! True only when every vertex in this primitive owns authored/generated UVs.
    //! Zero-filled fallback coordinates are not texture coordinates.
    bool hasTextureCoordinates = false;
    AnalyticSourceFaceWitness analyticSourceFace;
};

struct PrimitiveBinding {
    std::uint32_t materialIndex = 0;
    std::uint32_t pickToken = 0;
    bool visible = true;
};

//! E3 face-image appearance (278b): renderer-neutral role/wrap vocabulary
//! mirroring the committed SYFI/1 record values exactly, so a published
//! binding never needs the document codec to be interpreted.
enum class FaceImageWrap : std::uint8_t {
    ClampToEdge = 0,
    Repeat = 1,
    MirroredRepeat = 2,
};

enum class FaceImageRole : std::uint8_t {
    BaseColor = 0,
    Emissive = 1,
    MetallicRoughness = 2,
    Occlusion = 3,
    Normal = 4,
};

//! Per-binding UV transform applied on top of the bound face's chart UVs.
struct FaceImageUVTransform {
    double scaleU = 1.0;
    double scaleV = 1.0;
    double offsetU = 0.0;
    double offsetV = 0.0;
    double rotationDegrees = 0.0;
    FaceImageWrap wrapU = FaceImageWrap::Repeat;
    FaceImageWrap wrapV = FaceImageWrap::Repeat;
};

//! One committed E3 face-image binding observed on a model instance. The
//! identifiers are the durable record UUIDs; faceIndex is only this
//! publication's transient semantic topology association of the bound face
//! within the referenced mesh, never persisted face authority. textureIndex
//! addresses SceneSnapshot::textures and carries the resource's normalized
//! working bytes; wrap modes ride with the binding, not the shared texture.
struct FaceImageBindingSnapshot {
    std::string bindingIdentifier;
    std::string faceIdentifier;
    std::string resourceIdentifier;
    FaceImageRole role = FaceImageRole::BaseColor;
    bool srgbColorSpace = true;
    FaceImageUVTransform transform;
    std::uint32_t faceIndex = 0;
    std::int32_t textureIndex = -1;
};

//! E4's one derived appearance product after final geometry/UV selection.
//! This is deliberately distinct from both the retained SYDL master and the
//! SYEB painted-atlas derivative identity. A producer publishes it only after
//! deterministic CPU bake and complete currentness validation.
struct DecalDerivedAppearanceSnapshot {
    std::string ownerDefinitionIdentifier;
    std::string bakeProof; // lowercase SHA-256 of the complete bake key
    std::uint32_t faceIndex = 0;
    std::int32_t baseColorTextureIndex = -1;
};

//! Exact semantic topology owned by a reusable model definition. These counts
//! are intentionally independent of render vertices and face primitives:
//! tessellation may duplicate vertices, omit untriangulated topology, or use
//! synthetic primitives for a non-topological polygon mesh. All-zero counts
//! identify a definition that exposes no stable BRep topology. Semantic
//! topology indices are zero-based and must be strictly below these counts.
struct TopologyCardinality {
    std::uint32_t faceCount = 0;
    std::uint32_t edgeCount = 0;
    std::uint32_t vertexCount = 0;
};

//! Optional display geometry copied from cached BRep edge polygons, never
//! triangle wireframe or surface isolines. Each segment belongs to one face;
//! shared edges occur once per incident face so face visibility can be honored.
//! Positions use the same recentered mesh-local space as Vertex. Edge and face
//! indices address semantic topology, not triangle/index-buffer offsets.
struct EdgeSegment {
    float startX = 0, startY = 0, startZ = 0;
    float endX = 0, endY = 0, endZ = 0;
    std::uint32_t edgeIndex = 0;
    std::uint32_t faceIndex = 0;
};
static_assert(sizeof(EdgeSegment) == 32, "Edge segment ABI must be 32 bytes");

enum class GeometryKind : std::uint8_t {
    SurfaceTriangles = 0,
    NativeC1Wire = 1,
};

//! Exact, immutable persisted C1 payload. These bytes are descriptive scene
//! data only; they never carry a document handle, command lease, or authority.
struct NativeC1WireSnapshot {
    std::vector<std::uint8_t> canonicalDefinitionBytes;
    std::vector<std::uint8_t> canonicalOwnerBytes;
    std::array<std::uint8_t, 32> canonicalDefinitionDigest{};
    std::uint64_t definitionRevision = 0;
    std::uint64_t frameRevision = 0;
};

//! Basis provenance is independent of geometry revision and material presence.
enum class TangentBasis : std::uint8_t { None = 0, MikkTSpace = 1, Authored = 2 };

struct MeshSnapshot {
    GeometryKind geometryKind = GeometryKind::SurfaceTriangles;
    std::optional<NativeC1WireSnapshot> nativeC1Wire;
    std::string definitionIdentifier;
    //! Empty on the master mesh. A derivative retains its master's durable
    //! definition identity separately from its unique cache/export key.
    std::string paintedAtlasMasterDefinitionIdentifier;
    std::string paintedAtlasBakeProof;
    std::uint64_t geometryRevision = 0;
    Bounds3d localBounds;
    TopologyCardinality topology;
    std::vector<Vertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<MeshPrimitive> primitives;
    //! Additive optional display payload in schema 10. Existing triangle and
    //! export consumers may ignore it. Empty for polygon meshes and C1 wires.
    std::vector<EdgeSegment> edgeSegments;
    //! One drawing class per topological edge, indexed like
    //! EdgeSegment::edgeIndex; empty when unknown, and then every edge is drawn.
    //! Decided once at tessellation and never part of the mesh's identity.
    //! 0 = an ordinary border. 1 = the two faces meet smoothly along the edge
    //! (a fillet and the faces it blends into, the halves of a revolved face).
    //! 2 = a closed seam between two flat faces in one plane (what a Join
    //! leaves; a Split line simply ends on its face's outline and is 0).
    //! While whole objects are worked on a renderer leaves classes 1 and 2 out
    //! where both faces look the same. Nothing in the model depends on it.
    std::vector<std::uint8_t> edgeDrawClasses;
    //! Optional unit tangent xyz / bitangent sign w, one float4 per INDEX
    //! CORNER. Never average mirrored/discontinuous frames into shared vertices.
    TangentBasis tangentBasis = TangentBasis::None;
    std::vector<Float4> cornerTangents;
};

//! Definition-owned reference line resolved into true world space before mesh
//! recentering. The original component spaces remain available to editors so
//! Object Origin + World Z and the other mixed-space choices round-trip.
struct ReferenceAxisSnapshot {
    Double3 worldPivot;
    Double3 worldDirection = {0.0, 0.0, 1.0};
    ReferenceSpace pivotSpace = ReferenceSpace::Object;
    ReferenceSpace directionSpace = ReferenceSpace::World;
    bool authored = false;
};

struct InstanceSnapshot {
    std::string entityIdentifier;
    std::uint32_t meshIndex = 0;
    Matrix4d worldFromObject;
    //! Present on every committed model instance in a full scene. Transient
    //! presentation-overlay instances intentionally do not claim this authority.
    std::optional<ReferenceAxisSnapshot> referenceAxis;
    bool reversesWinding = false;
    bool visible = true;
    bool selectable = true;
    bool selected = false;
    std::string name;
    //! Empty together for ungrouped objects and transient overlays.
    std::string groupIdentifier;
    std::string groupName;
    RenderRole role = RenderRole::Model;
    CoordinateSpace coordinateSpace = CoordinateSpace::World;
    DepthPolicy depthPolicy = DepthPolicy::Scene;
    RenderStyle renderStyle = RenderStyle::Shaded;
    //! Resolved whole-object presentation for a native wire. Texture indices
    //! must remain absent; this is not a fabricated face binding.
    std::optional<MaterialSnapshot> nativeWirePresentation;
    std::vector<PrimitiveBinding> primitiveBindings;
    //! Committed E3 face-image bindings observed on this instance, in record
    //! order. Empty for every asset without face-image records.
    std::vector<FaceImageBindingSnapshot> faceImageBindings;
    //! Current E4 products, at most one per semantic face. E4 wins base-color
    //! precedence for that face; E3 non-base roles and every material data map
    //! remain intact. Empty means the legacy E3/SYEB routes are unchanged.
    std::vector<DecalDerivedAppearanceSnapshot> decalDerivedAppearances;
};

struct CameraSnapshot {
    //! View-scoped presentation state, published with camera-only updates.
    bool lessonLightingEnabled = false;
    Projection projection = Projection::Perspective;
    Double3 eye;
    Double3 center;
    Double3 up = {0.0, 1.0, 0.0};
    //! True vertical projection values, independent of viewport aspect.
    double verticalFovRadians = 0.0;
    double orthographicHeight = 0.0;
    double nearPlane = 0.0;
    double farPlane = 0.0;
    double aspect = 1.0;
    UInt2 viewportPixels;
};

struct SelectionSnapshot {
    std::vector<ElementIdentifier> selected;
    std::optional<ElementIdentifier> hovered;
};

struct SceneSnapshot {
    std::uint32_t schemaVersion = kSceneSnapshotSchemaVersion;
    //! Stable identity of the builder publication stream. This deliberately
    //! sits outside RevisionVector because it is an identity, not a revision.
    std::string publicationSourceIdentifier;
    RevisionVector revisions;
    //! Real-world length of one scene coordinate unit. Shapeyard-authored
    //! documents use millimetres, so their value is 0.001.
    double metersPerUnit = 0.001;
    Double3 renderOrigin;
    //! Authoritative semantic selection mode for this exact publication.
    //! Full scene snapshots support Object, Face, and Edge only. Edge mode is
    //! semantic/CPU-selected in V1 and deliberately publishes no GPU picks.
    ElementKind selectionMode = ElementKind::Object;
    std::vector<MeshSnapshot> meshes;
    std::vector<InstanceSnapshot> instances;
    std::vector<MaterialSnapshot> materials;
    std::vector<TextureResourceSnapshot> textures;
    //! Index zero is always reserved for "no hit".
    std::vector<ElementIdentifier> pickTable = {ElementIdentifier()};
    CameraSnapshot camera;
    SelectionSnapshot selection;
};

//! Validate the complete renderer-neutral full-scene contract. Producers call
//! this before committing revision state; DTO bridges call the same function
//! before copying public immutable values.
bool IsValidSceneSnapshot(const SceneSnapshot& snapshot) noexcept;

//! Lightweight publication used between full scene snapshots. It intentionally
//! carries no geometry so interactive camera motion and drawable-size changes
//! never retraverse or remesh the mutable CAD document.
struct FrameSnapshot {
    std::string publicationSourceIdentifier;
    RevisionVector revisions;
    CameraSnapshot camera;
};

//! Renderer-neutral transient presentation values produced without traversing
//! or mutating the committed OCAF document.
struct PresentationOverlayContent {
    PresentationOverlayKind kind = PresentationOverlayKind::None;
    std::vector<MeshSnapshot> meshes;
    std::vector<InstanceSnapshot> instances;
    std::vector<MaterialSnapshot> materials;
    //! Committed scene occurrences replaced by this transient presentation.
    //! Renderers omit these base instances from both color and pick passes.
    std::vector<std::string> suppressedEntityIdentifiers;
};

//! Immutable transient presentation paired with one exact full scene. Overlay
//! publication has its own revision domain and never changes modelRevision.
struct PresentationOverlaySnapshot {
    std::uint32_t schemaVersion = kPresentationOverlaySnapshotSchemaVersion;
    PresentationOverlayKind kind = PresentationOverlayKind::None;
    std::string publicationSourceIdentifier;
    std::uint64_t baseSnapshotRevision = 0;
    std::uint64_t baseDocumentGeneration = 0;
    std::uint64_t baseModelRevision = 0;
    std::uint64_t basePresentationRevision = 0;
    std::uint64_t overlayRevision = 0;
    std::vector<MeshSnapshot> meshes;
    std::vector<InstanceSnapshot> instances;
    std::vector<MaterialSnapshot> materials;
    std::vector<std::string> suppressedEntityIdentifiers;
};

} // namespace core3d::scene

#endif // Core3D_SceneSnapshot_hpp
