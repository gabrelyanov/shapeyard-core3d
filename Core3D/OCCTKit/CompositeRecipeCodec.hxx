#pragma once
#include "CompositeRecipeDefinition.hxx"
#include "BoundedCurveCodec.hxx"
#include "PartBooleanPersistence.hxx"
#include "PartBooleanProgramOperandCodec.hxx"
#include "RetainedBooleanProgram.hxx"
#include "RetainedFeatureRegistry.hxx"
#include "RetainedSourceRegistry.hxx"
#include "SpatialSweepPersistence.hxx"
// Dedicated SYCR/4 plain-profile cut codec (FIX-SPEC H1). Recognised only by
// the closed v4 validator below; never added to either production registry.
#include "PlainProfileCutPersistence.hxx"
#include "RetainedProgramSuffix.hxx"
// B4-S2 (D785): the SYDF/1 payload codec joins the closed production feature
// table below as a readable, canonical-only descriptor. Its execution stays
// empty exactly like the A1 suffix entry; the closed call-bound owner
// execution registry lives in DraftFacesRegistry.hxx/DraftFacesNativeOwner.hxx.
#include "DraftFacesDefinition.hxx"
#include <CommonCrypto/CommonDigest.h>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <limits>
#include <set>

namespace core3d::composite_recipe {
inline bool CanonicalProgramOperandFeature(const FeatureNode&,
                                           const std::vector<Node>&) noexcept;
inline constexpr std::uint32_t PartBooleanFeatureKind = part_boolean::FeatureKind;
inline constexpr std::uint32_t PartBooleanFeatureCodec = part_boolean::LegacyCodecVersion;
inline constexpr std::uint32_t PartBooleanShellFeatureCodec = part_boolean::ShellCodecVersion;
inline constexpr std::uint32_t PartBooleanRecipeFeatureCodec = part_boolean::RecipeCodecVersion;
inline constexpr std::uint32_t PartBooleanOriginalsFeatureCodec = part_boolean::OriginalsCodecVersion;
inline constexpr std::uint32_t PartBooleanResultSetFeatureCodec = part_boolean::ResultSetCodecVersion;
inline constexpr std::uint32_t ProgramOperandFeatureCodec = part_boolean::ProgramOperandCodecVersion;
inline constexpr std::uint32_t SpatialCircleSweepFeatureKind = spatial_sweep::SpatialCircleSweepFeatureKind;
inline constexpr std::uint32_t SpatialCircleSweepFeatureCodec = spatial_sweep::SpatialCircleSweepFeatureCodec;
inline constexpr std::uint32_t RetainedProgramSuffixFeatureKind = retained_program_suffix::FeatureKind;
inline constexpr std::uint32_t RetainedProgramSuffixFeatureCodec = retained_program_suffix::FeatureCodec;

class Writer {
public:
    std::vector<std::uint8_t> bytes;
    bool valid = true;
    void raw(const std::uint8_t* data, std::size_t count) {
        if (!valid || count > MaximumEnvelopeBytes - bytes.size()) { valid = false; return; }
        bytes.insert(bytes.end(), data, data + count);
    }
    template<std::size_t N> void raw(const std::array<std::uint8_t, N>& value) { raw(value.data(), N); }
    void integer(std::uint64_t value, unsigned width = 8) {
        if (width == 0 || width > 8) { valid = false; return; }
        std::uint8_t encoded[8]{};
        for (unsigned index = 0; index < width; ++index) encoded[index] = std::uint8_t(value >> (8 * index));
        raw(encoded, width);
    }
    void scalar(double value) {
        if (!std::isfinite(value)) { valid = false; return; }
        std::uint64_t bits = 0; std::memcpy(&bits, &value, sizeof(bits)); integer(bits);
    }
};

class Reader {
public:
    Reader(const std::vector<std::uint8_t>& bytes, std::size_t limit) : bytes_(bytes), limit_(limit) {}
    bool raw(std::uint8_t* output, std::size_t count) {
        if (!ok_ || count > limit_ - cursor_) { ok_ = false; return false; }
        std::copy_n(bytes_.begin() + cursor_, count, output); cursor_ += count; return true;
    }
    template<std::size_t N> bool raw(std::array<std::uint8_t, N>& output) { return raw(output.data(), N); }
    bool integer(unsigned width, std::uint64_t& value) {
        value = 0; if (!ok_ || width == 0 || width > 8 || width > limit_ - cursor_) { ok_ = false; return false; }
        for (unsigned index = 0; index < width; ++index) value |= std::uint64_t(bytes_[cursor_++]) << (8 * index);
        return true;
    }
    bool scalar(double& value) {
        std::uint64_t bits = 0; if (!integer(8, bits)) return false;
        std::memcpy(&value, &bits, sizeof(value)); return std::isfinite(value);
    }
    std::size_t cursor() const noexcept { return cursor_; }
    bool complete() const noexcept { return ok_ && cursor_ == limit_; }
private:
    const std::vector<std::uint8_t>& bytes_;
    std::size_t limit_ = 0, cursor_ = 0;
    bool ok_ = true;
};

inline bool Hash(const std::vector<std::uint8_t>& bytes, Digest& output) noexcept {
    output.fill(0);
    return !bytes.empty() && bytes.size() <= MaximumEnvelopeBytes
        && CC_SHA256(bytes.data(), CC_LONG(bytes.size()), output.data()) != nullptr;
}

// READ SIDE (CTO 11 Dec 01:10, "A step 1"): a document being checked as a whole
// (ValidateGeometryDocument: open, save) may hold a Join whose input or result text is over
// 64 KB, written by a later version. Inside ReadSideHashScope the shape hashes that check it
// accept such bytes with the same SHA-256; at or below 64 KB they are the exact calls of
// today. Outside the scope nothing changes: capture, prepare and apply stay capped, so this
// version still never writes such a Join. A proof that needed the uncapped hash is not
// remembered (ReadSideHashUsedUncapped), so a capped check later still decides for itself.
struct ReadSideHashState {
    int depth = 0;
    bool usedUncapped = false;
};
inline ReadSideHashState& ReadSideHashThreadState() noexcept {
    static thread_local ReadSideHashState state;
    return state;
}
class ReadSideHashScope final {
public:
    ReadSideHashScope() noexcept { ++ReadSideHashThreadState().depth; }
    ~ReadSideHashScope() { --ReadSideHashThreadState().depth; }
    ReadSideHashScope(const ReadSideHashScope&) = delete;
    ReadSideHashScope& operator=(const ReadSideHashScope&) = delete;
};
#if DEBUG
// DEBUG canaries for the read-side proofs (b)/(c), set by the tests only: 0 off; 1 the 5.35.4
// reader (no read side: every shape hash capped as before 11 Dec); 2 a writer without the
// 64 KB limit (the read side active everywhere, as plan A step 2 would be); 3 a broken read
// side (every in-scope shape digest at or below 64 KB has one bit flipped).
inline std::atomic<int>& ReadSideDebugMode() noexcept {
    static std::atomic<int>* const mode = new std::atomic<int>(0);
    return *mode;
}
#endif
inline bool ReadSideHashActive() noexcept {
#if DEBUG
    const int mode = ReadSideDebugMode().load();
    if (mode == 1) return false;
    if (mode == 2) return true;
#endif
    return ReadSideHashThreadState().depth > 0;
}
// Largest text the read side hashes: 256 MB (the replay budget allows far less).
inline constexpr std::size_t MaximumReadSideHashBytes = std::size_t(256) * 1024 * 1024;

#if DEBUG
// DEBUG audit (proof (a)): every read-side call at or below 64 KB is compared with an
// independent SHA-256 of the same bytes; calls above 64 KB are counted by outcome.
struct ReadSideHashAudit {
    std::atomic<bool> enabled{false};
    std::atomic<std::uint64_t> compared{0}, differ{0}, overAccepted{0}, overRefused{0};
};
inline ReadSideHashAudit& ReadSideAudit() noexcept {
    static ReadSideHashAudit* const audit = new ReadSideHashAudit();
    return *audit;
}
inline void ReadSideAuditCompare(const std::vector<std::uint8_t>& bytes, bool ok,
                                 const Digest& digest) noexcept {
    auto& audit = ReadSideAudit();
    if (!audit.enabled.load()) return;
    Digest independent{};
    const bool expect = !bytes.empty()
        && CC_SHA256(bytes.data(), CC_LONG(bytes.size()), independent.data()) != nullptr;
    ++audit.compared;
    if (ok != expect || (ok && independent != digest)) ++audit.differ;
}
#endif

// The over-64 KB branch shared by the read-side wrappers: the same SHA-256, only inside the scope.
inline bool ReadSideHashOverCap(const std::vector<std::uint8_t>& bytes, Digest& output) noexcept {
    output.fill(0);
    const bool ok = ReadSideHashActive() && !bytes.empty()
        && bytes.size() <= MaximumReadSideHashBytes
        && CC_SHA256(bytes.data(), CC_LONG(bytes.size()), output.data()) != nullptr;
    if (ok) ReadSideHashThreadState().usedUncapped = true;
    else output.fill(0);
#if DEBUG
    auto& audit = ReadSideAudit();
    if (audit.enabled.load()) ++(ok ? audit.overAccepted : audit.overRefused);
#endif
    return ok;
}

// composite_recipe::Hash for a part's shape text on a checking path.
#if DEBUG
inline void ReadSideDebugBreak(bool ok, Digest& digest) noexcept {
    if (ok && ReadSideDebugMode().load() == 3 && ReadSideHashThreadState().depth > 0) digest[0] ^= 1;
}
#endif
inline bool ReadSideShapeHash(const std::vector<std::uint8_t>& bytes, Digest& output) noexcept {
    if (bytes.size() > MaximumEnvelopeBytes) return ReadSideHashOverCap(bytes, output);
    const bool ok = Hash(bytes, output);
#if DEBUG
    ReadSideAuditCompare(bytes, ok, output);
    ReadSideDebugBreak(ok, output);
#endif
    return ok;
}

inline bool EncodeOrdinarySourceRecipe(const OrdinarySourceRecipe& value,
                                       std::vector<std::uint8_t>& output) noexcept {
    output.clear();
    try {
        if (value.version != 1
            || (value.shape != SourceShapeKind::Solid
                && value.shape != SourceShapeKind::TriangleMesh)
            || value.origin > OrdinarySourceOrigin::LegacyGeometry
            || !retained_recipe::Nonzero(value.sourceAnchor)
            || (value.hasOriginLink != retained_recipe::Valid(value.originLink))) return false;
        Writer writer;
        writer.raw(reinterpret_cast<const std::uint8_t*>("SYOS"), 4);
        writer.integer(value.version, 1);
        writer.integer(std::uint8_t(value.shape), 1);
        writer.integer(std::uint8_t(value.origin), 1);
        writer.integer(value.hasOriginLink ? 1 : 0, 1);
        writer.raw(value.sourceAnchor);
        if (value.hasOriginLink) {
            writer.raw(value.originLink.document); writer.raw(value.originLink.entity);
            writer.raw(value.originLink.definition); writer.raw(value.originLink.sourceFeature);
        } else {
            const UUID zero{};
            writer.raw(zero); writer.raw(zero); writer.raw(zero); writer.raw(zero);
        }
        if (!writer.valid || writer.bytes.size() > MaximumOrdinarySourcePayloadBytes) return false;
        output = std::move(writer.bytes); return true;
    } catch (...) { output.clear(); return false; }
}

inline bool DecodeOrdinarySourceRecipe(const SourceRecipe& recipe,
                                       OrdinarySourceRecipe& output) noexcept {
    output = {};
    try {
        if (recipe.kind != RecipeKind::OrdinarySource || recipe.bytes.size() != 88
            || std::memcmp(recipe.bytes.data(), "SYOS", 4) != 0) return false;
        Reader reader(recipe.bytes, recipe.bytes.size());
        std::array<std::uint8_t, 4> magic{};
        std::uint64_t version = 0, shape = 0, origin = 0, flags = 0;
        OrdinarySourceRecipe value;
        if (!reader.raw(magic) || !reader.integer(1, version)
            || !reader.integer(1, shape) || !reader.integer(1, origin)
            || !reader.integer(1, flags) || flags > 1
            || version != 1 || origin > std::uint8_t(OrdinarySourceOrigin::LegacyGeometry)
            || (shape != std::uint8_t(SourceShapeKind::Solid)
                && shape != std::uint8_t(SourceShapeKind::TriangleMesh))
            || !reader.raw(value.sourceAnchor)
            || !reader.raw(value.originLink.document) || !reader.raw(value.originLink.entity)
            || !reader.raw(value.originLink.definition) || !reader.raw(value.originLink.sourceFeature)
            || !reader.complete()) return false;
        value.version = std::uint8_t(version);
        value.shape = SourceShapeKind(shape);
        value.origin = OrdinarySourceOrigin(origin);
        value.hasOriginLink = flags == 1;
        const SourceIdentity zero{};
        if (!retained_recipe::Nonzero(value.sourceAnchor)
            || (value.hasOriginLink ? !retained_recipe::Valid(value.originLink)
                                    : !(value.originLink == zero))
            || recipe.schema != (value.shape == SourceShapeKind::Solid ? 1u : 2u)) return false;
        std::vector<std::uint8_t> canonical;
        if (!EncodeOrdinarySourceRecipe(value, canonical) || canonical != recipe.bytes) return false;
        output = value; return true;
    } catch (...) { output = {}; return false; }
}

inline bool EncodeScalarRecipe(RecipeKind kind, std::uint32_t schema,
                               const std::vector<double>& values,
                               std::vector<std::uint8_t>& output) noexcept {
    output.clear();
    try {
        if ((kind != RecipeKind::Profile && kind != RecipeKind::Enclosure
                && kind != RecipeKind::RectangularLoft)
            || schema == 0 || values.empty()
            || values.size() > std::size_t(profile::MaximumScalars)) return false;
        Writer writer; writer.raw(reinterpret_cast<const std::uint8_t*>("SYLV"), 4);
        writer.integer(1, 1); writer.integer(std::uint8_t(kind), 1);
        writer.integer(schema, 4); writer.integer(values.size(), 4);
        for (double value : values) writer.scalar(value);
        if (!writer.valid) return false;
        output = std::move(writer.bytes); return true;
    } catch (...) { output.clear(); return false; }
}

inline bool DecodeScalarRecipe(const SourceRecipe& recipe, std::vector<double>& values) noexcept {
    values.clear();
    try {
        if (recipe.bytes.size() < 14 || recipe.bytes.size() > MaximumEnvelopeBytes
            || std::memcmp(recipe.bytes.data(), "SYLV", 4) != 0
            || recipe.bytes[4] != 1 || recipe.bytes[5] != std::uint8_t(recipe.kind)) return false;
        Reader reader(recipe.bytes, recipe.bytes.size());
        std::array<std::uint8_t, 6> prefix{}; std::uint64_t schema = 0, count = 0;
        if (!reader.raw(prefix) || !reader.integer(4, schema) || !reader.integer(4, count)
            || schema != recipe.schema || count == 0 || count > std::size_t(profile::MaximumScalars)
            || count > (recipe.bytes.size() - reader.cursor()) / 8) return false;
        values.reserve(std::size_t(count));
        for (std::uint64_t index = 0; index < count; ++index) {
            double value = 0; if (!reader.scalar(value)) return false; values.push_back(value);
        }
        return reader.complete();
    } catch (...) { values.clear(); return false; }
}

inline bool ValidRecipe(const SourceRecipe& recipe) noexcept {
    try {
        if (recipe.bytes.empty() || recipe.bytes.size() > MaximumEnvelopeBytes) return false;
        if (recipe.kind == RecipeKind::BoundedCurvePath) {
            bounded_curve::Value decoded;
            std::vector<std::uint8_t> exact;
            return recipe.schema == bounded_curve::Schema
                && bounded_curve::Decode(recipe.bytes, decoded)
                && decoded.definition.domain == bounded_curve::Domain::Path3D
                && bounded_curve::Encode(decoded, exact) && exact == recipe.bytes;
        }
        if (recipe.kind == RecipeKind::RetainedBoolean) {
            retained_boolean::Recipe decoded;
            std::vector<std::uint8_t> exact;
            return recipe.schema == 1 && retained_boolean::Decode(recipe.bytes, decoded)
                && retained_boolean::Encode(decoded, exact) && exact == recipe.bytes;
        }
        if (recipe.kind == RecipeKind::OrdinarySource) {
            OrdinarySourceRecipe decoded;
            return DecodeOrdinarySourceRecipe(recipe, decoded);
        }
        std::vector<double> values;
        if (!DecodeScalarRecipe(recipe, values)) return false;
        if (recipe.kind == RecipeKind::Profile) {
            profile::Parameters decoded;
            return recipe.schema >= 1 && recipe.schema <= 5 && profile::Decode(values, decoded)
                && profile::SchemaFor(decoded) == int(recipe.schema);
        }
        if (recipe.kind == RecipeKind::Enclosure) {
            enclosure::Parameters decoded;
            return recipe.schema >= 1 && recipe.schema <= 2
                && enclosure::Decode(int(recipe.schema), values, decoded);
        }
        if (recipe.kind == RecipeKind::RectangularLoft) {
            rectangular_loft::Definition decoded;
            return recipe.schema == std::uint32_t(loft_persistence::Schema)
                && loft_persistence::Decode(values, decoded);
        }
        return false;
    } catch (...) { return false; }
}

// Profile-family leaf proof for the dedicated v4 cut chain (FIX-SPEC H1). The
// scalar-recipe wrapper that needs DecodeScalarRecipe lives here, not in the
// values-only persistence header. Source recipe bytes remain the exact
// EncodeScalarRecipe(Profile, SchemaFor(parameters), capture.recipeValues)
// result: decode, verify the schema, re-encode and compare byte-for-byte so
// every original scalar's bits are preserved. The recipe meters-per-unit bits
// must equal the leaf's source-units bits. Subject = one polygon (points
// valid; no circle, curves, preexisting holes, revolve or shell tail); tools =
// disk profiles (circle present, inner radius exactly zero, no
// polygon/curve/hole/revolve/shell ambiguity). Geometry/placement
// qualification follows in H2.
inline bool ValidPlainProfileCutSourceRecipe(const SourceNode& source, bool subject) noexcept {
    try {
        std::vector<double> values;
        profile::Parameters decoded;
        if (!DecodeScalarRecipe(source.recipe, values) || !profile::Decode(values, decoded)
            || profile::SchemaFor(decoded) != int(source.recipe.schema)) return false;
        std::vector<std::uint8_t> exact;
        if (!EncodeScalarRecipe(source.recipe.kind, source.recipe.schema, values, exact)
            || exact != source.recipe.bytes) return false;
        if (std::memcmp(&decoded.metersPerUnit, &source.inputToCarrier.sourceMetersPerUnit,
                        sizeof(double)) != 0) return false;
        const auto& definition = decoded.definition;
        if (!decoded.shells.empty() || definition.curves || definition.revolve
            || !definition.holes.empty()) return false;
        if (subject) return !definition.circle && definition.points.size() >= 3;
        return definition.circle && definition.circle->innerRadius == 0
            && definition.points.empty();
    } catch (...) { return false; }
}

// Closed whole-chain validator for the dedicated SYCR/4 cut-only graph. There
// is no registry override or general graph fallback: version 4 has precisely
// N+1 Profile sources (one polygon subject, then N disk tools) and N
// Solid-to-Solid binary ConsumeCreate cuts chained subject-first. ValidateChain
// independently enforces owner/source/feature identities, shape slots, bounds,
// input links, contribution/reachability (the chain consumes every node) and
// exact step/witness bytes; this wrapper adds the per-leaf profile proof.
inline bool ValidCutV4(const Definition& definition) noexcept {
    try {
        if (!plain_profile_cut::ValidateChain(definition).valid()) return false;
        const std::size_t sources = (definition.nodes.size() + 1) / 2;
        for (std::size_t index = 0; index < sources; ++index) {
            const auto& source = std::get<SourceNode>(definition.nodes[index].value);
            if (!ValidPlainProfileCutSourceRecipe(source, index == 0)) return false;
        }
        return true;
    } catch (...) { return false; }
}

inline bool ValidShellFeature(const FeatureNode& feature,
                              const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != PartBooleanFeatureKind
            || feature.codecVersion != PartBooleanShellFeatureCodec
            || feature.inputs.size() != 2 || feature.inputs[0] == feature.inputs[1]) return false;
        part_boolean::Definition payload;
        if (!part_boolean::Decode(feature.parameters, payload)) return false;
        bool sawShell = false, sawTool = false;
        for (std::size_t index = 0; index < feature.inputs.size(); ++index) {
            if (payload.inputs[index].rootNode != feature.inputs[index]) return false;
            const auto found = std::find_if(priorNodes.begin(), priorNodes.end(),
                [&](const Node& node) { return NodeID(node) == feature.inputs[index]; });
            if (found == priorNodes.end()) return false;
            const auto* source = std::get_if<SourceNode>(&found->value);
            if (!source || source->original.sourceFeature != payload.inputs[index].originalSourceFeature
                || source->commitments.geometry != payload.inputs[index].commitments.geometry
                || source->commitments.recipe != payload.inputs[index].commitments.recipe
                || source->commitments.placement != payload.inputs[index].commitments.placement
                || source->commitments.material != payload.inputs[index].commitments.material
                || source->commitments.groups != payload.inputs[index].commitments.groups
                || source->recipe.kind != RecipeKind::Profile) return false;
            if (payload.inputs[index].family == part_boolean::InputFamily::ShellProfile) {
                if (source->recipe.schema != 5) return false;
                std::vector<double> values; profile::Parameters decoded;
                if (!DecodeScalarRecipe(source->recipe, values) || !profile::Decode(values, decoded)
                    || profile::SchemaFor(decoded) != 5 || decoded.shells.size() != 1) return false;
                sawShell = true;
            } else if (payload.inputs[index].family == part_boolean::InputFamily::AnalyticRectangularPrism) {
                if (source->recipe.schema < 1 || source->recipe.schema > 4) return false;
                sawTool = true;
            } else return false;
        }
        return sawShell && sawTool;
    } catch (...) { return false; }
}

inline bool ValidSpatialSweepEnvelope(const Definition& definition) noexcept {
    try {
        if (definition.schemaVersion != 2 || definition.nodes.size() != 2) return false;
        const auto* source = std::get_if<SourceNode>(&definition.nodes[0].value);
        const auto* feature = std::get_if<FeatureNode>(&definition.nodes[1].value);
        if (!source || !feature || definition.outputNode != feature->node
            || feature->kind != SpatialCircleSweepFeatureKind
            || feature->codecVersion != SpatialCircleSweepFeatureCodec
            || feature->inputs.size() != 1 || feature->inputs.front() != source->node
            || source->recipe.kind != RecipeKind::BoundedCurvePath
            || source->recipe.schema != bounded_curve::Schema
            || source->original.document != definition.owner.document
            || source->original.entity != definition.owner.entity
            || source->original.definition != definition.owner.definition) return false;
        bounded_curve::Value curve;
        spatial_sweep::Definition payload;
        return bounded_curve::Decode(source->recipe.bytes, curve)
            && spatial_sweep::Decode(feature->parameters, payload)
            && curve.feature == source->original.sourceFeature
            && curve.feature == payload.path.curveFeature
            && payload.path.inputNode == source->node
            && payload.path.sourceRecipeDigest == source->commitments.recipe
            && payload.path.ownerState.canonicalDefinitionDigest
                == source->commitments.recipe;
    } catch (...) { return false; }
}

inline bool CanonicalAnalyticFeature(const FeatureNode& feature,
                                     const std::vector<Node>&) noexcept {
    try {
        if (feature.inputs.size() != 2 || feature.inputs[0] == feature.inputs[1]) return false;
        part_boolean::AnalyticDefinition decoded; std::vector<std::uint8_t> exact;
        if (!part_boolean::DecodeAnalytic(feature.parameters, decoded)
            || !part_boolean::EncodeAnalytic(decoded, exact) || exact != feature.parameters) return false;
        for (std::size_t index = 0; index < 2; ++index)
            if (decoded.inputs[index].rootNode != feature.inputs[index]) return false;
        return true;
    } catch (...) { return false; }
}

inline bool CanonicalShellFeature(const FeatureNode& feature,
                                  const std::vector<Node>& priorNodes) noexcept {
    if (!ValidShellFeature(feature, priorNodes)) return false;
    part_boolean::Definition decoded; std::vector<std::uint8_t> exact;
    return part_boolean::Decode(feature.parameters, decoded)
        && part_boolean::Encode(decoded, exact) && exact == feature.parameters;
}

inline bool CanonicalRecipeFeature(const FeatureNode& feature,
                                   const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != PartBooleanFeatureKind
            || feature.codecVersion != PartBooleanRecipeFeatureCodec
            || feature.inputs.size() != 2 || feature.inputs[0] == feature.inputs[1]) return false;
        part_boolean::RecipeDefinition payload;
        std::vector<std::uint8_t> exact;
        if (!part_boolean::DecodeRecipe(feature.parameters, payload)
            || !part_boolean::EncodeRecipe(payload, exact) || exact != feature.parameters
            || payload.booleanNode != feature.node || payload.feature != feature.feature) return false;
        for (std::size_t index = 0; index < 2; ++index) {
            const auto& input = payload.inputs[index];
            if (input.sourceNode != feature.inputs[index]) return false;
            const auto found = std::find_if(priorNodes.begin(), priorNodes.end(),
                [&](const Node& node) { return NodeID(node) == feature.inputs[index]; });
            if (found == priorNodes.end()) return false;
            const auto* source = std::get_if<SourceNode>(&found->value);
            if (!source || source->node != input.sourceNode
                || source->localID != input.sourceLocalID || !(source->original == input.original)
                || source->shapeSlot != input.shapeSlot || source->recipe.schema != input.recipeSchema
                || source->commitments.geometry != input.commitments.geometry
                || source->commitments.recipe != input.commitments.recipe
                || source->commitments.placement != input.commitments.placement
                || source->commitments.material != input.commitments.material
                || source->commitments.groups != input.commitments.groups
                || std::memcmp(&source->inputToCarrier.sourceMetersPerUnit,
                               &input.sourceMetersPerUnit, sizeof(double)) != 0
                || std::memcmp(&source->inputToCarrier.carrierMetersPerUnit,
                               &input.carrierMetersPerUnit, sizeof(double)) != 0) return false;
            for (std::size_t scalar = 0; scalar < input.inputToCarrier.size(); ++scalar)
                if (std::memcmp(&source->inputToCarrier.matrix[scalar],
                                &input.inputToCarrier[scalar], sizeof(double)) != 0) return false;
            RecipeKind expectedKind;
            if (input.family == part_boolean::RecipeInputFamily::Profile)
                expectedKind = RecipeKind::Profile;
            else if (input.family == part_boolean::RecipeInputFamily::Enclosure)
                expectedKind = RecipeKind::Enclosure;
            else if (input.family == part_boolean::RecipeInputFamily::RectangularLoft)
                expectedKind = RecipeKind::RectangularLoft;
            else return false;
            std::vector<std::uint8_t> scalarRecipe;
            Digest recipeDigest{}, placementDigest{}, materialDigest{}, groupsDigest{};
            if (source->recipe.kind != expectedKind
                || !EncodeScalarRecipe(expectedKind, input.recipeSchema,
                                       input.recipeScalars, scalarRecipe)
                || scalarRecipe != source->recipe.bytes
                || !Hash(scalarRecipe, recipeDigest)
                || !part_boolean::RecipePlacementDigest(input, placementDigest)
                || !part_boolean::RecipeMaterialDigest(input.originalMaterial, materialDigest)
                || !part_boolean::RecipeGroupsDigest(input.originalGroups, groupsDigest)
                || recipeDigest != input.commitments.recipe
                || placementDigest != input.commitments.placement
                || materialDigest != input.commitments.material
                || groupsDigest != input.commitments.groups) return false;
        }
        return true;
    } catch (...) { return false; }
}

inline bool CanonicalOriginalsFeature(const FeatureNode& feature,
                                      const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != PartBooleanFeatureKind
            || feature.codecVersion != PartBooleanOriginalsFeatureCodec
            || feature.inputs.size() != 2 || feature.inputs[0] == feature.inputs[1]) return false;
        part_boolean::OriginalsDefinition payload;
        std::vector<std::uint8_t> exact;
        if (!part_boolean::DecodeOriginals(feature.parameters, payload)
            || !part_boolean::EncodeOriginals(payload, exact) || exact != feature.parameters
            || payload.booleanNode != feature.node || payload.feature != feature.feature) return false;
        for (std::size_t index = 0; index < 2; ++index) {
            const auto& original = payload.originals.inputs[index];
            const auto& effective = payload.effective.inputs[index];
            if (original.sourceNode != feature.inputs[index]
                || effective.sourceNode != feature.inputs[index]) return false;
            const auto found = std::find_if(priorNodes.begin(), priorNodes.end(),
                [&](const Node& node) { return NodeID(node) == feature.inputs[index]; });
            if (found == priorNodes.end()) return false;
            const auto* source = std::get_if<SourceNode>(&found->value);
            if (!source || source->localID != original.sourceLocalID
                || source->shapeSlot != original.shapeSlot
                || !(source->original == original.original)
                || std::uint8_t(source->recipe.kind) != std::uint8_t(original.recipeKind)
                || source->recipe.schema != original.recipeSchema
                || source->recipe.bytes != original.recipeBytes
                || source->commitments.geometry != original.commitments.geometry
                || source->commitments.recipe != original.commitments.recipe
                || source->commitments.placement != original.commitments.placement
                || source->commitments.material != original.commitments.material
                || source->commitments.groups != original.commitments.groups
                || std::memcmp(&source->inputToCarrier.sourceMetersPerUnit,
                               &original.sourceMetersPerUnit, sizeof(double)) != 0
                || std::memcmp(&source->inputToCarrier.carrierMetersPerUnit,
                               &original.carrierMetersPerUnit, sizeof(double)) != 0) return false;
            for (std::size_t scalar = 0; scalar < original.sourceRootToCarrier.size(); ++scalar)
                if (std::memcmp(&source->inputToCarrier.matrix[scalar],
                                &original.sourceRootToCarrier[scalar], sizeof(double)) != 0)
                    return false;
        }
        return true;
    } catch (...) { return false; }
}

inline bool CanonicalResultSetFeature(const FeatureNode& feature,
                                     const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != PartBooleanFeatureKind
            || feature.codecVersion != PartBooleanResultSetFeatureCodec) return false;
        part_boolean::OriginalsDefinition payload;
        if (!part_boolean::DecodeBooleanOriginals(feature.parameters, payload)
            || !payload.resultSet) return false;
        FeatureNode legacy = feature;
        legacy.codecVersion = PartBooleanOriginalsFeatureCodec;
        if (!part_boolean::EncodeOriginals(payload, legacy.parameters)) return false;
        return CanonicalOriginalsFeature(legacy, priorNodes);
    } catch (...) { return false; }
}

inline bool CanonicalProgramOperandFeature(const FeatureNode& feature,
                                           const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != PartBooleanFeatureKind
            || feature.codecVersion != ProgramOperandFeatureCodec
            || feature.inputs.size() != 2 || feature.inputs[0] == feature.inputs[1]) return false;
        part_boolean::program_operand::Definition payload;
        std::vector<std::uint8_t> exact;
        if (!part_boolean::program_operand::DecodeProgramOperands(feature.parameters, payload)
            || !part_boolean::program_operand::EncodeProgramOperands(payload, exact)
            || exact != feature.parameters || payload.booleanNode != feature.node
            || payload.feature != feature.feature) return false;
        for (std::size_t index = 0; index < 2; ++index) {
            const auto& input = payload.inputs[index];
            if (input.sourceNode != feature.inputs[index]) return false;
            const auto found = std::find_if(priorNodes.begin(), priorNodes.end(),
                [&](const Node& node) { return NodeID(node) == feature.inputs[index]; });
            if (found == priorNodes.end()) return false;
            const auto* source = std::get_if<SourceNode>(&found->value);
            if (!source || source->recipe.kind != RecipeKind::RetainedBoolean
                || source->node != input.sourceNode || source->localID != input.sourceLocalID
                || source->shapeSlot != input.shapeSlot || !(source->original == input.original)
                || source->recipe.schema != 1
                || source->commitments.geometry != input.effectiveCommitments.geometry
                || source->commitments.recipe != input.effectiveCommitments.recipe
                || source->commitments.placement != input.effectiveCommitments.placement
                || source->commitments.material != input.effectiveCommitments.material
                || source->commitments.groups != input.effectiveCommitments.groups
                || !part_boolean::program_operand::codec_detail::SamePlacement(
                    source->inputToCarrier, input.placement)) return false;
            retained_recipe::Digest effectiveDigest{};
            if (!Hash(source->recipe.bytes, effectiveDigest)
                || effectiveDigest != input.effectiveDigest) return false;
        }
        return true;
    } catch (...) { return false; }
}

// A3/P2 is a normal SYCR/3 registry feature. Its payload is canonical and its
// single ordered input must be an earlier PartBoolean feature using codec 1,
// 2, or 4. No SYCR/1 or SYCR/2 validation branch is widened.
inline bool CanonicalRetainedProgramSuffixFeature(
    const FeatureNode& feature, const std::vector<Node>& priorNodes) noexcept {
    try {
        if (feature.kind != RetainedProgramSuffixFeatureKind
            || feature.codecVersion != RetainedProgramSuffixFeatureCodec
            || feature.inputs.size() != 1) return false;
        retained_program_suffix::Definition decoded;
        std::vector<std::uint8_t> exact;
        if (!retained_program_suffix::Decode(feature.parameters, decoded)
            || decoded.baseFeature != feature.inputs[0]
            || !retained_program_suffix::Encode(decoded, exact)
            || exact != feature.parameters) return false;
        const auto found = std::find_if(priorNodes.begin(), priorNodes.end(),
            [&](const Node& node) { return NodeID(node) == feature.inputs[0]; });
        if (found == priorNodes.end()) return false;
        const auto* base = std::get_if<FeatureNode>(&found->value);
        return base && base->kind == PartBooleanFeatureKind
            && (base->codecVersion == PartBooleanFeatureCodec
                || base->codecVersion == PartBooleanShellFeatureCodec
                || base->codecVersion == PartBooleanOriginalsFeatureCodec);
    } catch (...) { return false; }
}

inline bool CanonicalLegacySource(const SourceRecipe& recipe) noexcept {
    return ValidRecipe(recipe);
}

enum class V3Refusal : std::uint8_t {
    None = 0, Envelope, Owner, Identity, SourceCodec, FeatureCodec,
    Payload, Input, Shape, Depth, DiscardedBranch, Issuance,
};
struct V3Validation final {
    V3Refusal refusal = V3Refusal::Envelope;
    const char* reason = "v3-envelope";
    bool valid() const noexcept { return refusal == V3Refusal::None; }
};

inline V3Validation ValidateV3(const Definition& definition,
                               const retained_feature::RegistryView& registry,
                               const retained_source::RegistryView& sourceRegistry) noexcept {
    V3Validation result;
    try {
        if (definition.schemaVersion != 3 || definition.nodes.empty()
            || definition.nodes.size() > MaximumNodes) return result;
        if (!registry.valid() || !sourceRegistry.valid()) {
            result.refusal = V3Refusal::FeatureCodec; result.reason = "invalid-closed-registry"; return result;
        }
        if (!retained_recipe::Valid(definition.owner) || !retained_recipe::Valid(definition.issuance)
            || !retained_recipe::Nonzero(definition.outputNode)) {
            result.refusal = V3Refusal::Owner; result.reason = "v3-owner"; return result;
        }
        std::set<UUID> nodeIDs, featureIDs, sourceEntities, sourceDefinitions;
        std::set<std::uint64_t> localIDs; std::set<std::uint32_t> shapeSlots;
        std::vector<std::size_t> depths; std::vector<retained_feature::ShapeKind> shapes;
        std::vector<std::vector<std::size_t>> inputIndices;
        std::size_t sourceCount = 0; std::uint64_t maximumLocalID = 0;
        for (const Node& node : definition.nodes) {
            const auto id = NodeID(node); const auto local = LocalID(node);
            if (!retained_recipe::Nonzero(id) || !nodeIDs.insert(id).second || local == 0
                || local >= definition.issuance.nextLocalID || !localIDs.insert(local).second) {
                result.refusal = V3Refusal::Identity; result.reason = "v3-node-identity"; return result;
            }
            maximumLocalID = std::max(maximumLocalID, local);
            if (const auto* source = std::get_if<SourceNode>(&node.value)) {
                ++sourceCount;
                const auto* descriptor = sourceRegistry.find({std::uint8_t(source->recipe.kind), source->recipe.schema});
                if (sourceCount > MaximumSourceNodes || !descriptor || !descriptor->canonical(source->recipe)
                    || source->recipe.bytes.size() > descriptor->maximumPayloadBytes) {
                    result.refusal = V3Refusal::SourceCodec; result.reason = "unsupported-source-kind-schema"; return result;
                }
                if (!retained_recipe::Valid(source->original)
                    || source->original.document != definition.owner.document
                    || !sourceEntities.insert(source->original.entity).second
                    || !sourceDefinitions.insert(source->original.definition).second
                    || !ValidPlacement(source->inputToCarrier) || !Valid(source->commitments)
                    || !shapeSlots.insert(source->shapeSlot).second) {
                    result.refusal = V3Refusal::Identity; result.reason = "v3-source-identity"; return result;
                }
                Digest recipeDigest;
                if (!Hash(source->recipe.bytes, recipeDigest) || recipeDigest != source->commitments.recipe) {
                    result.refusal = V3Refusal::Payload; result.reason = "v3-source-commitment"; return result;
                }
                depths.push_back(1); shapes.push_back(retained_feature::ShapeKind(std::uint8_t(descriptor->shape)));
                inputIndices.push_back({}); continue;
            }
            const auto& feature = std::get<FeatureNode>(node.value);
            const auto* entry = registry.find({feature.kind, feature.codecVersion});
            if (!entry) {
                result.refusal = V3Refusal::FeatureCodec; result.reason = registry.tombstoned({feature.kind, feature.codecVersion})
                    ? "tombstoned-feature-codec" : "unknown-feature-codec"; return result;
            }
            if (!retained_recipe::Nonzero(feature.feature) || !featureIDs.insert(feature.feature).second
                || feature.parameters.empty() || feature.parameters.size() > entry->codec.maximumPayloadBytes
                || feature.inputs.size() != entry->codec.inputCount) {
                result.refusal = V3Refusal::Payload; result.reason = "v3-feature-payload"; return result;
            }
            std::vector<std::size_t> indices; std::set<UUID> distinct; std::size_t depth = 1;
            for (std::size_t input = 0; input < feature.inputs.size(); ++input) {
                if (!distinct.insert(feature.inputs[input]).second) {
                    result.refusal = V3Refusal::Input; result.reason = "duplicate-feature-input"; return result;
                }
                const auto found = std::find_if(definition.nodes.begin(), definition.nodes.begin() + depths.size(),
                    [&](const Node& prior) { return NodeID(prior) == feature.inputs[input]; });
                if (found == definition.nodes.begin() + depths.size()) {
                    result.refusal = V3Refusal::Input; result.reason = "forward-or-foreign-input"; return result;
                }
                const auto index = std::size_t(std::distance(definition.nodes.begin(), found));
                if (shapes[index] != entry->codec.orderedInputs[input]) {
                    result.refusal = V3Refusal::Shape; result.reason = "input-shape-signature"; return result;
                }
                indices.push_back(index); depth = std::max(depth, depths[index] + 1);
            }
            const std::vector<Node> prior(definition.nodes.begin(), definition.nodes.begin() + depths.size());
            if (!entry->codec.canonicalPayload(feature, prior)) {
                result.refusal = V3Refusal::Payload; result.reason = "noncanonical-feature-payload"; return result;
            }
            if (feature.kind == PartBooleanFeatureKind
                && feature.codecVersion == PartBooleanRecipeFeatureCodec) {
                part_boolean::RecipeDefinition payload;
                if (!part_boolean::DecodeRecipe(feature.parameters, payload)
                    || !(payload.owner == definition.owner)) {
                    result.refusal = V3Refusal::Payload;
                    result.reason = "noncanonical-feature-payload";
                    return result;
                }
            }
            if (feature.kind == PartBooleanFeatureKind
                && (feature.codecVersion == PartBooleanOriginalsFeatureCodec
                    || feature.codecVersion == PartBooleanResultSetFeatureCodec)) {
                part_boolean::OriginalsDefinition payload;
                if (!part_boolean::DecodeBooleanOriginals(feature.parameters, payload)
                    || !(payload.owner == definition.owner)) {
                    result.refusal = V3Refusal::Payload;
                    result.reason = "noncanonical-feature-payload";
                    return result;
                }
            }
            if (depth > MaximumDepth) {
                result.refusal = V3Refusal::Depth; result.reason = "v3-depth"; return result;
            }
            depths.push_back(depth); shapes.push_back(entry->codec.output); inputIndices.push_back(std::move(indices));
        }
        if (sourceCount == 0 || maximumLocalID >= definition.issuance.nextLocalID
            || definition.outputNode != NodeID(definition.nodes.back())
            || !std::holds_alternative<FeatureNode>(definition.nodes.back().value)) {
            result.refusal = V3Refusal::Issuance; result.reason = "v3-output-or-issuance"; return result;
        }
        for (std::uint32_t slot = 0; slot < sourceCount; ++slot) if (!shapeSlots.count(slot)) {
            result.refusal = V3Refusal::Identity; result.reason = "noncontiguous-shape-slots"; return result;
        }
        for (std::uint64_t retired : definition.issuance.retiredLocalIDs) if (localIDs.count(retired)) {
            result.refusal = V3Refusal::Issuance; result.reason = "retired-live-local-id"; return result;
        }
        std::vector<bool> contributes(definition.nodes.size(), false); contributes.back() = true;
        for (std::size_t reverse = definition.nodes.size(); reverse-- > 0;)
            if (contributes[reverse]) for (std::size_t input : inputIndices[reverse]) contributes[input] = true;
        if (std::find(contributes.begin(), contributes.end(), false) != contributes.end()) {
            result.refusal = V3Refusal::DiscardedBranch; result.reason = "discarded-live-branch"; return result;
        }
        result.refusal = V3Refusal::None; result.reason = "v3-valid"; return result;
    } catch (...) { result.reason = "v3-validation-exception"; return result; }
}

inline bool ValidLegacy(const Definition& definition) noexcept {
    try {
        if ((definition.schemaVersion != 1 && definition.schemaVersion != 2)
            || !retained_recipe::Valid(definition.owner)
            || !retained_recipe::Valid(definition.issuance) || !retained_recipe::Nonzero(definition.outputNode)
            || definition.nodes.empty() || definition.nodes.size() > MaximumNodes) return false;
        std::set<UUID> nodeIDs, featureIDs;
        std::set<std::uint64_t> localIDs;
        std::set<UUID> sourceEntities, sourceDefinitions;
        std::set<std::uint32_t> shapeSlots;
        std::vector<std::size_t> depths;
        std::vector<bool> wireOutputs;
        std::size_t sources = 0;
        std::uint64_t maximumLocalID = 0;
        const bool spatialSweepEnvelope = ValidSpatialSweepEnvelope(definition);
        for (const Node& node : definition.nodes) {
            const UUID& id = NodeID(node); const std::uint64_t local = LocalID(node);
            if (!retained_recipe::Nonzero(id) || !nodeIDs.insert(id).second || local == 0
                || local >= definition.issuance.nextLocalID || !localIDs.insert(local).second) return false;
            maximumLocalID = std::max(maximumLocalID, local);
            if (const auto* source = std::get_if<SourceNode>(&node.value)) {
                ++sources;
                if (sources > MaximumSourceNodes || !retained_recipe::Valid(source->original)
                    || source->original.document != definition.owner.document
                    || !sourceEntities.insert(source->original.entity).second
                    || !sourceDefinitions.insert(source->original.definition).second
                    || !ValidRecipe(source->recipe) || !ValidPlacement(source->inputToCarrier)
                    || !Valid(source->commitments) || !shapeSlots.insert(source->shapeSlot).second
                    || source->recipe.kind == RecipeKind::OrdinarySource
                    || (definition.schemaVersion == 1
                        && source->recipe.kind == RecipeKind::BoundedCurvePath)) return false;
                Digest recipeDigest;
                if (!Hash(source->recipe.bytes, recipeDigest) || recipeDigest != source->commitments.recipe) return false;
                depths.push_back(1);
                wireOutputs.push_back(source->recipe.kind == RecipeKind::BoundedCurvePath);
                continue;
            }
            const auto& feature = std::get<FeatureNode>(node.value);
            const bool legacyPartBoolean = definition.schemaVersion == 1
                && feature.kind == PartBooleanFeatureKind
                && feature.codecVersion == PartBooleanFeatureCodec
                && feature.inputs.size() == 2 && feature.inputs[0] != feature.inputs[1];
            const bool shellPartBoolean = definition.schemaVersion == 2
                && ValidShellFeature(feature,
                    std::vector<Node>(definition.nodes.begin(), definition.nodes.begin() + depths.size()));
            const bool spatialCircleSweep = spatialSweepEnvelope;
            if (!retained_recipe::Nonzero(feature.feature) || !featureIDs.insert(feature.feature).second
                || (!legacyPartBoolean && !shellPartBoolean && !spatialCircleSweep)
                || feature.parameters.size() > MaximumFeaturePayloadBytes) return false;
            std::size_t depth = 1;
            for (const UUID& input : feature.inputs) {
                const auto found = std::find_if(definition.nodes.begin(), definition.nodes.begin() + depths.size(),
                    [&](const Node& prior) { return NodeID(prior) == input; });
                if (found == definition.nodes.begin() + depths.size()) return false;
                const auto index = std::size_t(std::distance(definition.nodes.begin(), found));
                // SYCR/2 admits a wire only for the installed, exactly bound
                // BoundedCurvePath -> SpatialCircleSweep pairing above.
                // Existing v1/v2 booleans and every other consumer remain SOLID-only.
                if (wireOutputs[index] && !spatialCircleSweep) return false;
                depth = std::max(depth, depths[index] + 1);
            }
            if (depth > MaximumDepth) return false;
            depths.push_back(depth); wireOutputs.push_back(false);
        }
        if (sources == 0 || maximumLocalID >= definition.issuance.nextLocalID
            || definition.outputNode != NodeID(definition.nodes.back())
            || !std::holds_alternative<FeatureNode>(definition.nodes.back().value)) return false;
        for (std::uint32_t slot = 0; slot < sources; ++slot)
            if (shapeSlots.count(slot) != 1) return false;
        for (std::uint64_t retired : definition.issuance.retiredLocalIDs)
            if (localIDs.count(retired)) return false;
        return true;
    } catch (...) { return false; }
}

inline bool Valid(const Definition& definition) noexcept {
    if (definition.schemaVersion == 1 || definition.schemaVersion == 2) return ValidLegacy(definition);
    if (definition.schemaVersion == 3)
        return ValidateV3(definition, retained_feature::EffectiveRegistry(),
                          retained_source::ProductionRegistry()).valid();
    if (definition.schemaVersion == 4) return ValidCutV4(definition);
    return false;
}

inline bool EncodeVersion(const Definition& definition, std::uint32_t version,
                          std::vector<std::uint8_t>& output,
                          const retained_feature::RegistryView* registry = nullptr,
                          const retained_source::RegistryView* sources = nullptr) noexcept {
    output.clear();
    try {
        const bool valid = version == 3 && registry && sources
            ? ValidateV3(definition, *registry, *sources).valid() : Valid(definition);
        if (!valid || definition.schemaVersion != version
            || (version != 1 && version != 2 && version != 3 && version != 4)) return false;
        Writer writer; writer.raw(reinterpret_cast<const std::uint8_t*>("SYCR"), 4);
        writer.integer(version, 1); writer.integer(0, 1); writer.integer(0, 2);
        writer.raw(definition.owner.document); writer.raw(definition.owner.entity); writer.raw(definition.owner.definition);
        writer.raw(definition.outputNode); writer.integer(definition.issuance.nextLocalID);
        writer.integer(definition.issuance.retiredLocalIDs.size(), 2);
        writer.integer(definition.nodes.size(), 2);
        for (std::uint64_t retired : definition.issuance.retiredLocalIDs) writer.integer(retired);
        for (const Node& node : definition.nodes) {
            writer.integer(std::uint8_t(Kind(node)), 1); writer.integer(0, 1); writer.integer(0, 2);
            writer.raw(NodeID(node)); writer.integer(LocalID(node));
            if (const auto* source = std::get_if<SourceNode>(&node.value)) {
                writer.raw(source->original.document); writer.raw(source->original.entity);
                writer.raw(source->original.definition); writer.raw(source->original.sourceFeature);
                writer.integer(std::uint8_t(source->recipe.kind), 1); writer.integer(0, 1);
                writer.integer(source->recipe.schema, 4); writer.integer(source->shapeSlot, 4);
                writer.scalar(source->inputToCarrier.sourceMetersPerUnit);
                writer.scalar(source->inputToCarrier.carrierMetersPerUnit);
                for (double scalar : source->inputToCarrier.matrix) writer.scalar(scalar);
                writer.raw(source->commitments.geometry); writer.raw(source->commitments.recipe);
                writer.raw(source->commitments.placement); writer.raw(source->commitments.material);
                writer.raw(source->commitments.groups);
                writer.integer(source->recipe.bytes.size(), 4);
                writer.raw(source->recipe.bytes.data(), source->recipe.bytes.size());
            } else {
                const auto& feature = std::get<FeatureNode>(node.value);
                writer.raw(feature.feature); writer.integer(feature.kind, 4);
                writer.integer(feature.codecVersion, 4); writer.integer(feature.inputs.size(), 2);
                writer.integer(feature.parameters.size(), 4);
                for (const UUID& input : feature.inputs) writer.raw(input);
                writer.raw(feature.parameters.data(), feature.parameters.size());
            }
        }
        if (!writer.valid || writer.bytes.size() > MaximumEnvelopeBytes - 32) return false;
        Digest digest; if (!Hash(writer.bytes, digest)) return false; writer.raw(digest);
        if (!writer.valid) return false; output = std::move(writer.bytes); return true;
    } catch (...) { output.clear(); return false; }
}

inline bool EncodeV1(const Definition& definition, std::vector<std::uint8_t>& output) noexcept {
    return EncodeVersion(definition, 1, output);
}
inline bool EncodeV2(const Definition& definition, std::vector<std::uint8_t>& output) noexcept {
    return EncodeVersion(definition, 2, output);
}
inline bool EncodeV3(const Definition& definition,
                     const retained_feature::RegistryView& registry,
                     const retained_source::RegistryView& sources,
                     std::vector<std::uint8_t>& output) noexcept {
    return EncodeVersion(definition, 3, output, &registry, &sources);
}
inline bool EncodeV3(const Definition& definition, std::vector<std::uint8_t>& output) noexcept {
    return EncodeVersion(definition, 3, output, &retained_feature::EffectiveRegistry(),
                         &retained_source::ProductionRegistry());
}
// Shared graph wire-field routines; the closed cut grammar is enforced by
// ValidCutV4 through EncodeVersion's Valid dispatch.
inline bool EncodeV4(const Definition& definition, std::vector<std::uint8_t>& output) noexcept {
    return EncodeVersion(definition, 4, output);
}
inline bool Encode(const Definition& definition, std::vector<std::uint8_t>& output) noexcept {
    if (definition.schemaVersion == 1) return EncodeV1(definition, output);
    if (definition.schemaVersion == 2) return EncodeV2(definition, output);
    if (definition.schemaVersion == 3) return EncodeV3(definition, output);
    if (definition.schemaVersion == 4) return EncodeV4(definition, output);
    output.clear(); return false;
}

inline bool DecodeVersion(const std::vector<std::uint8_t>& bytes, std::uint32_t version,
                          Definition& output,
                          const retained_feature::RegistryView* registry = nullptr,
                          const retained_source::RegistryView* sources = nullptr) noexcept {
    output = {};
    try {
        if ((version != 1 && version != 2 && version != 3 && version != 4) || bytes.size() < 8 + 64 + 12 + 32
            || bytes.size() > MaximumEnvelopeBytes || std::memcmp(bytes.data(), "SYCR", 4) != 0
            || bytes[4] != std::uint8_t(version) || bytes[5] != 0
            || bytes[6] != 0 || bytes[7] != 0) return false;
        Digest expected, actual; std::vector<std::uint8_t> body(bytes.begin(), bytes.end() - 32);
        if (!Hash(body, expected)) return false;
        std::copy_n(bytes.end() - 32, 32, actual.begin()); if (actual != expected) return false;
        Reader reader(bytes, bytes.size() - 32); std::array<std::uint8_t, 8> prefix{};
        Definition definition; definition.schemaVersion = version;
        std::uint64_t retiredCount = 0, nodeCount = 0;
        if (!reader.raw(prefix) || !reader.raw(definition.owner.document)
            || !reader.raw(definition.owner.entity) || !reader.raw(definition.owner.definition)
            || !reader.raw(definition.outputNode) || !reader.integer(8, definition.issuance.nextLocalID)
            || !reader.integer(2, retiredCount) || !reader.integer(2, nodeCount)
            || retiredCount > MaximumNodes || nodeCount == 0 || nodeCount > MaximumNodes) return false;
        for (std::uint64_t index = 0; index < retiredCount; ++index) {
            std::uint64_t value = 0; if (!reader.integer(8, value)) return false;
            definition.issuance.retiredLocalIDs.push_back(value);
        }
        for (std::uint64_t index = 0; index < nodeCount; ++index) {
            std::uint64_t kind = 0, reserved = 0, localID = 0;
            UUID nodeID{};
            if (!reader.integer(1, kind) || !reader.integer(1, reserved) || reserved != 0
                || !reader.integer(2, reserved) || reserved != 0 || !reader.raw(nodeID)
                || !reader.integer(8, localID)) return false;
            if (kind == std::uint8_t(NodeKind::Source)) {
                SourceNode source; source.node = nodeID; source.localID = localID;
                std::uint64_t recipeKind = 0, schema = 0, slot = 0, byteCount = 0;
                if (!reader.raw(source.original.document) || !reader.raw(source.original.entity)
                    || !reader.raw(source.original.definition) || !reader.raw(source.original.sourceFeature)
                    || !reader.integer(1, recipeKind) || !reader.integer(1, reserved) || reserved != 0
                    || !reader.integer(4, schema) || schema > UINT32_MAX
                    || !reader.integer(4, slot) || slot > UINT32_MAX
                    || !reader.scalar(source.inputToCarrier.sourceMetersPerUnit)
                    || !reader.scalar(source.inputToCarrier.carrierMetersPerUnit)) return false;
                source.recipe.kind = RecipeKind(recipeKind); source.recipe.schema = std::uint32_t(schema);
                source.shapeSlot = std::uint32_t(slot);
                for (double& scalar : source.inputToCarrier.matrix) if (!reader.scalar(scalar)) return false;
                if (!reader.raw(source.commitments.geometry) || !reader.raw(source.commitments.recipe)
                    || !reader.raw(source.commitments.placement) || !reader.raw(source.commitments.material)
                    || !reader.raw(source.commitments.groups) || !reader.integer(4, byteCount)
                    || byteCount == 0 || byteCount > MaximumEnvelopeBytes - reader.cursor()) return false;
                source.recipe.bytes.resize(std::size_t(byteCount));
                if (!reader.raw(source.recipe.bytes.data(), source.recipe.bytes.size())) return false;
                definition.nodes.push_back({std::move(source)});
            } else if (kind == std::uint8_t(NodeKind::Feature)) {
                FeatureNode feature; feature.node = nodeID; feature.localID = localID;
                std::uint64_t featureKind = 0, version = 0, inputs = 0, payload = 0;
                if (!reader.raw(feature.feature) || !reader.integer(4, featureKind) || featureKind > UINT32_MAX
                    || !reader.integer(4, version) || version > UINT32_MAX
                    || !reader.integer(2, inputs) || inputs > MaximumNodes
                    || !reader.integer(4, payload) || payload > MaximumFeaturePayloadBytes) return false;
                feature.kind = std::uint32_t(featureKind); feature.codecVersion = std::uint32_t(version);
                feature.inputs.resize(std::size_t(inputs));
                for (UUID& input : feature.inputs) if (!reader.raw(input)) return false;
                feature.parameters.resize(std::size_t(payload));
                if (!reader.raw(feature.parameters.data(), feature.parameters.size())) return false;
                definition.nodes.push_back({std::move(feature)});
            } else return false;
        }
        std::vector<std::uint8_t> canonical;
        if (!reader.complete() || !EncodeVersion(definition, version, canonical, registry, sources)
            || canonical != bytes) return false;
        output = std::move(definition); return true;
    } catch (...) { output = {}; return false; }
}

inline bool DecodeV1(const std::vector<std::uint8_t>& bytes, Definition& output) noexcept {
    return DecodeVersion(bytes, 1, output);
}
inline bool DecodeV2(const std::vector<std::uint8_t>& bytes, Definition& output) noexcept {
    return DecodeVersion(bytes, 2, output);
}
inline bool DecodeV3(const std::vector<std::uint8_t>& bytes,
                     const retained_feature::RegistryView& registry,
                     const retained_source::RegistryView& sources,
                     Definition& output) noexcept {
    return DecodeVersion(bytes, 3, output, &registry, &sources);
}
inline bool DecodeV3(const std::vector<std::uint8_t>& bytes, Definition& output) noexcept {
    return DecodeVersion(bytes, 3, output, &retained_feature::EffectiveRegistry(),
                         &retained_source::ProductionRegistry());
}
// Shared graph wire-field routines; the closed cut grammar is enforced by
// ValidCutV4 through DecodeVersion's canonical re-encode check.
inline bool DecodeV4(const std::vector<std::uint8_t>& bytes, Definition& output) noexcept {
    return DecodeVersion(bytes, 4, output);
}
inline bool Decode(const std::vector<std::uint8_t>& bytes, Definition& output) noexcept {
    output = {};
    if (bytes.size() < 5) return false;
    if (bytes[4] == 1) return DecodeV1(bytes, output);
    if (bytes[4] == 2) return DecodeV2(bytes, output);
    if (bytes[4] == 3) return DecodeV3(bytes, output);
    if (bytes[4] == 4) return DecodeV4(bytes, output);
    return false;
}
} // namespace core3d::composite_recipe

namespace core3d::retained_feature {
inline const RegistryView& ProductionRegistry() noexcept {
    using namespace composite_recipe;
    static const std::array<Entry, 8> entries{{
        {{{PartBooleanFeatureKind, PartBooleanFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::Solid, CanonicalAnalyticFeature}, {}},
        {{{PartBooleanFeatureKind, PartBooleanShellFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::Solid, CanonicalShellFeature}, {}},
        {{{PartBooleanFeatureKind, PartBooleanRecipeFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::Solid, CanonicalRecipeFeature}, {}},
        // Readable and canonical is not executable authority. N-CAP/N-COM
        // install the owner routes only after their independent proofs land.
        {{{PartBooleanFeatureKind, PartBooleanOriginalsFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::Solid, CanonicalOriginalsFeature}, {}},
        // Result sets cannot flow into single-solid suffix/program adapters.
        {{{PartBooleanFeatureKind, PartBooleanResultSetFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::SolidSet, CanonicalResultSetFeature}, {}},
        // Codec 5 is readable/canonical only. The empty execution descriptor
        // keeps retained_recipe::Evaluate closed until the isolated P9 promotion.
        {{{PartBooleanFeatureKind, ProgramOperandFeatureCodec}, 3, MaximumFeaturePayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 2,
          ShapeKind::Solid, CanonicalProgramOperandFeature}, {}},
        {{{RetainedProgramSuffixFeatureKind, RetainedProgramSuffixFeatureCodec}, 3,
          retained_program_suffix::MaximumPayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 1,
          ShapeKind::Solid, CanonicalRetainedProgramSuffixFeature}, {}},
        // B4-S2 (D785): readable Draft Faces SYDF/1 codec. Readable and
        // canonical is not executable authority: the execution descriptor
        // stays empty, the public DraftRegistryEntry remains disabled, and
        // the S2 native owner replays only through its closed, call-bound
        // owner execution registry with real owner callbacks.
        {{{draft_faces::FeatureKind, draft_faces::CodecVersion}, 3,
          draft_faces::MaximumPayloadBytes,
          {ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid, ShapeKind::Solid}, 1,
          ShapeKind::Solid, draft_faces::CanonicalPayload}, {}},
    }};
    static const RegistryView registry(entries.data(), entries.size());
    return registry;
}
} // namespace core3d::retained_feature

namespace core3d::retained_source {
inline const RegistryView& ProductionRegistry() noexcept {
    using namespace composite_recipe;
    static const std::array<Descriptor, 12> entries{{
        {{std::uint8_t(RecipeKind::Profile), 1}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Profile), 2}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Profile), 3}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Profile), 4}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Profile), 5}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Enclosure), 1}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::Enclosure), 2}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::RectangularLoft), std::uint32_t(loft_persistence::Schema)}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::RetainedBoolean), 1}, SourceShapeKind::Solid, MaximumEnvelopeBytes, CanonicalLegacySource},
        {{BoundedCurvePathKind, bounded_curve::Schema}, SourceShapeKind::Wire,
         bounded_curve::MaximumDefinitionBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::OrdinarySource), 1}, SourceShapeKind::Solid,
         MaximumOrdinarySourcePayloadBytes, CanonicalLegacySource},
        {{std::uint8_t(RecipeKind::OrdinarySource), 2}, SourceShapeKind::TriangleMesh,
         MaximumOrdinarySourcePayloadBytes, CanonicalLegacySource},
    }};
    static const RegistryView registry(entries.data(), entries.size());
    return registry;
}
} // namespace core3d::retained_source
