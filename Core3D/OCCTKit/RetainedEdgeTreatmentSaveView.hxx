#pragma once

#include "RetainedEdgeTreatmentAttribute.hxx"
#include "RetainedEdgeTreatmentBuild.hxx"
#include "RetainedSolidAttribute.hxx"
#include <BinMDF_ADriverTable.hxx>
#include <BinMNaming_NamedShapeDriver.hxx>
#include <BinMXCAFDoc_LocationDriver.hxx>
#include <TDF_ChildIterator.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <cstdio>
#include <TDF_Data.hxx>
#include <TNaming_Builder.hxx>
#include <TNaming_Iterator.hxx>
#include <TNaming_Tool.hxx>
#include <XCAFDoc_Location.hxx>
#include <algorithm>
#include <array>
#include <memory>
#include <vector>

Standard_Boolean Core3DValidateRetainedEdgeTreatmentDocument(
    const Handle(TDocStd_Document)&);
Standard_Boolean Core3DValidateRetainedEdgeTreatmentDocumentForPrepare(
    const Handle(TDocStd_Document)&);

// Writer-only, bounded serialization view for an already-admitted B1 owner.
// It never modifies the live TDF_Data: the private attributes below exist on
// a separate TDF_Data solely for the duration of one synchronous SaveAs.
namespace core3d::retained_edge_treatment::save_view {
#if DEBUG
// Check seams (SAVE-AFTER-FACE-PAINT 28 Nov 2026): how many owners took the live-shape fallback,
// and a count of coming face matches to answer "no sure match" so a check can walk that route.
inline std::size_t DebugFaceMatchFallbacks = 0;
inline int DebugForcedFaceMatchFailures = 0;
#endif
inline constexpr std::size_t MaximumViewRecords = 256;
inline constexpr std::size_t MaximumViewLabels = 4096;
inline constexpr std::size_t MaximumNamingPairs = 4096;

// One operation-owned authority for the complete synchronous persistence
// stack. Validators may only borrow the live pointer below; they never make
// a session or a fresh counter. Proof implementation stays in OcctDocument.mm
// so this transport cannot become a second validator.
enum class ValidationRoute : std::uint8_t {
    Geometry, ViewBuild, EdgePrepare, RetainedSolid, Composite, TypedCommand
};

#if DEBUG
struct ValidationObservation final {
    std::array<std::size_t, 6> routeHits{};
    std::size_t visits = 0, stages = 0, proofs = 0;
    std::uint64_t identity = 0;
    bool bound = false, denied = false;
};
inline thread_local ValidationObservation LastValidationObservation;
inline thread_local std::uint64_t NextValidationIdentity = 0;
#endif

struct ValidationBinding final {
    TDF_Label owner, treatmentLabel, sourceLabel;
    std::shared_ptr<const PayloadR2> treatment;
    std::shared_ptr<const retained_solid::Payload> source;
    TopoDS_Shape current, treatmentBase, sourceBase;
    retained_recipe::Digest digest{};
};

class ValidationSession final {
public:
    ValidationSession() noexcept {
#if DEBUG
        identity_ = ++NextValidationIdentity;
#endif
    }
    ~ValidationSession() noexcept;
    ValidationSession(const ValidationSession&) = delete;
    ValidationSession& operator=(const ValidationSession&) = delete;

    bool Validate(const Handle(TDocStd_Document)& document,
        const std::vector<RecordR2>& records, Refusal& refusal,
        ValidationRoute route) noexcept;
    bool IsBound() const noexcept { return bound_; }
    bool IsDenied() const noexcept { return denied_ || budget_.exhausted; }
#if DEBUG
    std::size_t DebugRouteHits(ValidationRoute route) const noexcept {
        return routeHits_[static_cast<std::size_t>(route)];
    }
    const ReplayBudget& DebugBudget() const noexcept { return budget_; }
    void DebugExhaust() noexcept {
        budget_.visit(core3d::retained_topology_budget::MaximumTopologyVisits,
            core3d::retained_topology_budget::Site::C19R2Prefix);
    }
#endif
private:
    Handle(TDocStd_Document) document_;
    Handle(TDF_Data) data_;
    std::vector<ValidationBinding> bindings_;
    ReplayBudget budget_;
    bool bound_ = false;
    bool denied_ = false;
#if DEBUG
    std::array<std::size_t, 6> routeHits_{};
    std::size_t proofs_ = 0;
    std::uint64_t identity_ = 0;
#endif
};

inline thread_local ValidationSession* ActiveValidationSession = nullptr;

struct NamingPair final {
    TopoDS_Shape oldShape;
    TopoDS_Shape newShape;
};

struct Entry final {
    TDF_Label owner;
    TDF_Label source;
    Handle(TNaming_NamedShape) ownerNaming;
    Handle(TNaming_NamedShape) sourceNaming;
    Handle(TNaming_NamedShape) ownerView;
    Handle(TNaming_NamedShape) sourceView;
    std::shared_ptr<const Payload> payload;
    TopoDS_Shape current;
    // Single-face looks (a face colour's sub-shape labels under the owner) name faces of the live
    // shape. The file carries the replayed shape, so each of them is written naming the replayed
    // face in the same place (SAVE-AFTER-FACE-PAINT 28 Nov 2026).
    struct FaceNaming final {
        TDF_Label label;
        Handle(TNaming_NamedShape) original;
        Handle(TNaming_NamedShape) view;
    };
    std::vector<FaceNaming> faces;
};

inline bool SameShape(const TopoDS_Shape& first,
                      const TopoDS_Shape& second) noexcept {
    return first.IsNull() ? second.IsNull()
        : !second.IsNull() && first.IsEqual(second);
}

inline bool ReadPairs(const Handle(TNaming_NamedShape)& naming,
                      std::vector<NamingPair>& pairs) noexcept {
    pairs.clear();
    try {
        if (naming.IsNull()) return false;
        for (TNaming_Iterator it(naming); it.More(); it.Next()) {
            if (pairs.size() >= MaximumNamingPairs) return false;
            pairs.push_back({it.OldShape(), it.NewShape()});
        }
        return !pairs.empty();
    } catch (...) { pairs.clear(); return false; }
}

inline bool HasShape(const Handle(TNaming_NamedShape)& naming,
                     const TopoDS_Shape& shape) noexcept {
    try {
        std::size_t count = 0;
        for (TNaming_Iterator it(naming); it.More(); it.Next()) {
            if (++count > MaximumNamingPairs) return true;
            if (SameShape(it.OldShape(), shape)
                || SameShape(it.NewShape(), shape)) return true;
        }
    } catch (...) { return true; }
    return false;
}

inline bool Populate(const Handle(TDF_Data)& data,
                     const Handle(TNaming_NamedShape)& original,
                     const TopoDS_Shape& current,
                     const TopoDS_Shape& replay,
                     bool reverse,
                     Handle(TNaming_NamedShape)& output) noexcept {
    output.Nullify();
    try {
        std::vector<NamingPair> pairs;
        if (data.IsNull() || !ReadPairs(original, pairs)) return false;
        std::size_t replaced = 0;
        for (auto& pair : pairs) {
            if (SameShape(pair.oldShape, current)) {
                pair.oldShape = replay; ++replaced;
            }
            if (SameShape(pair.newShape, current)) {
                pair.newShape = replay; ++replaced;
            }
        }
        if (!replaced) return false;
        const TDF_Label label = data->Root().NewChild();
        TNaming_Builder builder(label);
        const auto add = [&](const NamingPair& pair) {
            switch (original->Evolution()) {
                case TNaming_PRIMITIVE: builder.Generated(pair.newShape); break;
                case TNaming_GENERATED:
                    builder.Generated(pair.oldShape, pair.newShape); break;
                case TNaming_MODIFY:
                    builder.Modify(pair.oldShape, pair.newShape); break;
                case TNaming_DELETE: builder.Delete(pair.oldShape); break;
                case TNaming_SELECTED:
                    builder.Select(pair.newShape, pair.oldShape); break;
                default: Standard_Failure::Raise("B5 unsupported naming evolution");
            }
        };
        if (reverse) {
            for (auto it = pairs.rbegin(); it != pairs.rend(); ++it) add(*it);
        } else {
            for (const auto& pair : pairs) add(pair);
        }
        output = builder.NamedShape();
        if (output.IsNull() || output->Evolution() != original->Evolution()) return false;
        output->SetVersion(original->Version());
        std::vector<NamingPair> written;
        if (!ReadPairs(output, written) || written.size() != pairs.size()) return false;
        for (std::size_t index = 0; index < pairs.size(); ++index)
            if (!SameShape(written[index].oldShape, pairs[index].oldShape)
                || !SameShape(written[index].newShape, pairs[index].newShape)) return false;
        return output->Version() == original->Version();
    } catch (...) { output.Nullify(); return false; }
}

class View final {
public:
    static std::shared_ptr<const View> Build(
        const Handle(TDocStd_Document)& document) noexcept {
        try {
            if (document.IsNull() || document->GetData().IsNull()
                || document->HasOpenCommand()
                || !Core3DValidateRetainedEdgeTreatmentDocument(document)) return {};
            std::vector<Record> records;
            std::vector<RecordR2> recordsR2;
            Refusal refusal = Refusal::MalformedCarrier;
            if (!ReadAllMixed(document, 0, records, recordsR2, refusal)
                || records.size() > MaximumViewRecords) return {};
            auto view = std::shared_ptr<View>(new View(document));
            for (const auto& record : records) {
                bool fallback = false;
                if (view->Add(record, fallback)) continue;
                if (!fallback) return {};
                // A painted face without a sure counterpart in the replay: this part is written
                // from its LIVE shape, faces and looks as the person sees them, and the writer
                // drops its stored edge treatment from the file (OcctDocument::save). Never a
                // refused save for this (SAVE-AFTER-FACE-PAINT, CTO rule 2, 28 Nov 2026).
                view->fallbacks_.push_back(record.label);
#if DEBUG
                ++DebugFaceMatchFallbacks;
                std::fprintf(stderr, "SAVEFIX_FACE_MATCH_FALLBACK owner treatment written live, Bevel no longer editable after reopen\n");
#endif
            }
            return view->StillCurrent() ? view : std::shared_ptr<const View>();
        } catch (...) { return {}; }
    }

    /// Treatment carrier labels whose owners are written live (no sure face match); the saver
    /// removes their stored edge treatment from the written file.
    const std::vector<TDF_Label>& FallbackCarriers() const noexcept { return fallbacks_; }

    bool Matches(const Handle(TDocStd_Document)& document) const noexcept {
        return !document.IsNull() && document == document_
            && document->GetData() == data_;
    }

    bool Empty() const noexcept { return entries_.empty(); }

    bool StillCurrent() const noexcept {
        try {
            if (document_.IsNull() || document_->GetData() != data_
                || document_->HasOpenCommand()) return false;
            for (const auto& entry : entries_) {
                Handle(Attribute) carrier;
                Handle(TNaming_NamedShape) ownerNaming, sourceNaming;
                if (entry.owner.IsNull() || entry.source.IsNull()
                    || entry.owner.Data() != data_ || entry.source.Data() != data_
                    || !entry.source.FindAttribute(AttributeID(), carrier)
                    || carrier.IsNull() || carrier->value() != entry.payload
                    || !entry.owner.FindAttribute(TNaming_NamedShape::GetID(), ownerNaming)
                    || !entry.source.FindAttribute(TNaming_NamedShape::GetID(), sourceNaming)
                    || ownerNaming != entry.ownerNaming || sourceNaming != entry.sourceNaming
                    || !SameShape(XCAFDoc_ShapeTool::GetShape(entry.owner), entry.current)
                    || !SameShape(TNaming_Tool::GetShape(sourceNaming), entry.current)) return false;
                for (const auto& face : entry.faces) {
                    Handle(TNaming_NamedShape) naming;
                    if (face.label.IsNull() || face.label.Data() != data_
                        || !face.label.FindAttribute(TNaming_NamedShape::GetID(), naming)
                        || naming != face.original) return false;
                }
                Record live{entry.source, entry.owner, entry.payload,
                    TNaming_Tool::GetShape(sourceNaming)};
                if (!live.IsCurrent(document_, entry.owner)) return false;
            }
            return true;
        } catch (...) { return false; }
    }

    bool Replacement(const Handle(TNaming_NamedShape)& source,
                     Handle(TNaming_NamedShape)& output) const noexcept {
        output.Nullify();
        if (source.IsNull()) return false;
        for (const auto& entry : entries_) {
            if (source == entry.ownerNaming) { output = entry.ownerView; return true; }
            if (source == entry.sourceNaming) { output = entry.sourceView; return true; }
            for (const auto& face : entry.faces)
                if (source == face.original) { output = face.view; return true; }
        }
        return false;
    }

private:
    explicit View(const Handle(TDocStd_Document)& document)
        : document_(document), data_(document->GetData()), privateData_(new TDF_Data) {}

    bool PrivateNaming(const Handle(TNaming_NamedShape)& original,
                       const TopoDS_Shape& current,
                       const TopoDS_Shape& replay,
                       Handle(TNaming_NamedShape)& output) noexcept {
        if (Populate(privateData_, original, current, replay, true, output)) return true;
        return Populate(privateData_, original, current, replay, false, output);
    }

    bool Add(const Record& record, bool& fallback) noexcept {
        fallback = false;
        try {
            if (record.owner.IsNull() || record.label.IsNull() || !record.value
                || !record.IsCurrent(document_, record.owner)
                || record.value->base.IsNull() || record.current.IsNull()) return false;
            std::vector<std::uint8_t> encoded;
            Refusal refusal = Refusal::MalformedCarrier;
            if (!Encode(record.value->definition, encoded, refusal)
                || encoded != record.value->bytes) return false;
            ReplayBudget budget;
            TopoDS_Shape replay;
            std::vector<StepProof> proofs;
            if (!Replay(record.value->base, record.value->definition,
                    replay, proofs, budget, refusal)
                || proofs.size() != record.value->definition.steps.size()
                || !EquivalentReplayGeometry(record.current, replay, budget, refusal)
                || replay.IsNull() || replay.ShapeType() != TopAbs_SOLID
                || replay.Orientation() != TopAbs_FORWARD) return false;
            Handle(TNaming_NamedShape) ownerNaming, sourceNaming;
            if (!record.owner.FindAttribute(TNaming_NamedShape::GetID(), ownerNaming)
                || !record.label.FindAttribute(TNaming_NamedShape::GetID(), sourceNaming)
                || ownerNaming.IsNull() || sourceNaming.IsNull()
                || ownerNaming == sourceNaming
                || !SameShape(TNaming_Tool::GetShape(ownerNaming), record.current)
                || !SameShape(TNaming_Tool::GetShape(sourceNaming), record.current)) return false;

            // A full-shape consumer other than the owner and its one source/
            // carrier binding is not silently redirected by a private save.
            std::size_t labels = 0;
            const TDF_Label root = data_->Root();
            Handle(TNaming_NamedShape) rootNaming;
            if (root.FindAttribute(TNaming_NamedShape::GetID(), rootNaming)
                && HasShape(rootNaming, record.current)) return false;
            for (TDF_ChildIterator it(root, Standard_True); it.More(); it.Next()) {
                if (++labels > MaximumViewLabels) return false;
                Handle(TNaming_NamedShape) naming;
                if (!it.Value().FindAttribute(TNaming_NamedShape::GetID(), naming)
                    || !HasShape(naming, record.current)) continue;
                if (naming != ownerNaming && naming != sourceNaming) return false;
            }
            Entry entry;
            entry.owner = record.owner; entry.source = record.label;
            entry.ownerNaming = ownerNaming; entry.sourceNaming = sourceNaming;
            entry.payload = record.value; entry.current = record.current;
            if (!PrivateNaming(ownerNaming, record.current, replay, entry.ownerView)
                || !PrivateNaming(sourceNaming, record.current, replay,
                    entry.sourceView)) return false;
            if (!AddFaceNamings(record, replay, ownerNaming, sourceNaming, entry)) {
                fallback = true; return false;
            }
            entries_.push_back(std::move(entry));
            return true;
        } catch (...) { return false; }
    }

    // SAVE-AFTER-FACE-PAINT (28 Nov 2026, build 17 withdrawn). A face colour on a part whose
    // treatment is written replayed (a bevelled Case, for one) keeps its look on a sub-shape label
    // naming a face of the LIVE shape. Written unchanged, that face is a face of no part in the
    // file: the read-back check (ValidateVisualMaterials, "a local look on a face of an active
    // part") refused the whole project, so every automatic save after the face colour failed and
    // the person lost the colour and all later work. Each such label is written naming the
    // replayed face at the same place in the part's face list. The replay was just proven to be the
    // same geometry (EquivalentReplayGeometry); each pair is also checked face by face (surface
    // kind, area, centre). A label naming something that is not a face of the live shape is left
    // as it was (unchanged behaviour); a face without a sure counterpart refuses the view, as any
    // other doubt does here.
    bool AddFaceNamings(const Record& record, const TopoDS_Shape& replay,
                        const Handle(TNaming_NamedShape)& ownerNaming,
                        const Handle(TNaming_NamedShape)& sourceNaming,
                        Entry& entry) noexcept {
        try {
            TopTools_IndexedMapOfShape liveFaces, replayFaces;
            bool mapped = false;
            std::size_t inspected = 0;
            for (TDF_ChildIterator child(record.owner, Standard_False); child.More(); child.Next()) {
                if (++inspected > MaximumViewLabels) return false;
                const TDF_Label label = child.Value();
                if (label.IsEqual(record.label)) continue;
                Handle(TNaming_NamedShape) naming;
                if (!label.FindAttribute(TNaming_NamedShape::GetID(), naming) || naming.IsNull()
                    || naming == ownerNaming || naming == sourceNaming) continue;
                const TopoDS_Shape shape = TNaming_Tool::GetShape(naming);
                if (shape.IsNull() || shape.ShapeType() != TopAbs_FACE) continue;
                if (!mapped) {
                    TopExp::MapShapes(record.current, TopAbs_FACE, liveFaces);
                    TopExp::MapShapes(replay, TopAbs_FACE, replayFaces);
                    if (liveFaces.Extent() != replayFaces.Extent()) return false;
                    mapped = true;
                }
                const Standard_Integer index = liveFaces.FindIndex(shape);
                if (index == 0) continue;
#if DEBUG
                if (DebugForcedFaceMatchFailures > 0) { --DebugForcedFaceMatchFailures; return false; }
#endif
                const TopoDS_Shape& live = liveFaces.FindKey(index);
                const TopoDS_Shape& counterpart = replayFaces.FindKey(index);
                if (!SameFacePlace(live, counterpart)) return false;
                TopoDS_Shape written = counterpart;
                written.Orientation(shape.Orientation());
                Handle(TNaming_NamedShape) view;
                if (!PrivateNaming(naming, shape, written, view)) return false;
                entry.faces.push_back({label, naming, view});
            }
            return true;
        } catch (...) { return false; }
    }

    static bool SameFacePlace(const TopoDS_Shape& first, const TopoDS_Shape& second) noexcept {
        try {
            if (first.IsNull() || second.IsNull() || first.ShapeType() != TopAbs_FACE
                || second.ShapeType() != TopAbs_FACE) return false;
            const BRepAdaptor_Surface a(TopoDS::Face(first)), b(TopoDS::Face(second));
            if (a.GetType() != b.GetType()) return false;
            GProp_GProps pa, pb;
            BRepGProp::SurfaceProperties(first, pa);
            BRepGProp::SurfaceProperties(second, pb);
            const double area = std::max(std::abs(pa.Mass()), std::abs(pb.Mass()));
            if (!std::isfinite(area) || std::abs(pa.Mass() - pb.Mass()) > 1e-6 * std::max(1.0, area)) return false;
            const double size = std::max(1.0, std::sqrt(area));
            return pa.CentreOfMass().Distance(pb.CentreOfMass()) <= 1e-6 * size;
        } catch (...) { return false; }
    }

    Handle(TDocStd_Document) document_;
    Handle(TDF_Data) data_;
    Handle(TDF_Data) privateData_;
    std::vector<Entry> entries_;
    std::vector<TDF_Label> fallbacks_;
};

inline thread_local std::shared_ptr<const View> ActiveView;

class Scope final {
public:
    explicit Scope(std::shared_ptr<const View> view,
                   ValidationSession* session = ActiveValidationSession)
        : previous_(std::move(ActiveView)),
          previousSession_(ActiveValidationSession) {
        ActiveView = std::move(view);
        ActiveValidationSession = session;
    }
    ~Scope() noexcept {
        ActiveValidationSession = previousSession_;
        ActiveView = std::move(previous_);
    }
    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
private:
    std::shared_ptr<const View> previous_;
    ValidationSession* previousSession_ = nullptr;
};

class NamedShapeDriver final : public BinMNaming_NamedShapeDriver {
public:
    NamedShapeDriver(const Handle(Message_Messenger)& messenger,
                     const Handle(BinMNaming_NamedShapeDriver)& original)
        : BinMNaming_NamedShapeDriver(messenger) {
        if (original.IsNull()) Standard_Failure::Raise("B5 missing naming writer");
        SetWithTriangles(original->IsWithTriangles());
        SetWithNormals(original->IsWithNormals());
        EnableQuickPart(original->IsQuickPart());
    }

    Standard_Boolean Paste(const BinObjMgt_Persistent& source,
        const Handle(TDF_Attribute)& target,
        BinObjMgt_RRelocationTable& relocation) const override {
        return BinMNaming_NamedShapeDriver::Paste(source, target, relocation);
    }

    void Paste(const Handle(TDF_Attribute)& source,
        BinObjMgt_Persistent& target,
        BinObjMgt_SRelocationTable& relocation) const override {
        const auto view = ActiveView;
        if (!view || !view->StillCurrent())
            Standard_Failure::Raise("B5 inactive or stale save view");
        const auto naming = Handle(TNaming_NamedShape)::DownCast(source);
        Handle(TNaming_NamedShape) replacement;
        if (!naming.IsNull() && view->Replacement(naming, replacement))
            BinMNaming_NamedShapeDriver::Paste(replacement, target, relocation);
        else BinMNaming_NamedShapeDriver::Paste(source, target, relocation);
    }
};

inline Handle(BinMNaming_NamedShapeDriver) Install(
    const Handle(BinMDF_ADriverTable)& table,
    const Handle(Message_Messenger)& messenger) {
    if (table.IsNull()) Standard_Failure::Raise("B5 missing driver table");
    Handle(BinMDF_ADriver) found;
    table->GetDriver(STANDARD_TYPE(TNaming_NamedShape), found);
    const auto original = Handle(BinMNaming_NamedShapeDriver)::DownCast(found);
    if (original.IsNull()) Standard_Failure::Raise("B5 missing shared naming writer");
    Handle(NamedShapeDriver) adapter = new NamedShapeDriver(messenger, original);
    table->AddDriver(adapter);
    found.Nullify(); table->GetDriver(STANDARD_TYPE(TNaming_NamedShape), found);
    if (found != adapter) Standard_Failure::Raise("B5 naming adapter registration");
    Handle(BinMDF_ADriver) locationBase;
    table->GetDriver(STANDARD_TYPE(XCAFDoc_Location), locationBase);
    const auto location = Handle(BinMXCAFDoc_LocationDriver)::DownCast(locationBase);
    if (!location.IsNull()) location->SetNSDriver(adapter);
    return adapter;
}
} // namespace core3d::retained_edge_treatment::save_view
