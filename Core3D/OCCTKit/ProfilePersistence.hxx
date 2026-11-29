#pragma once
#include "DocumentLengthUnit.hxx"

#include "ProfileDefinition.hxx"
#include "ProfileConstructionFrame.hxx"
#include "RetainedEdgeTreatmentStorageKey.hxx"
#include <TDocStd_Document.hxx>
#include <TCollection_AsciiString.hxx>
#include <TopoDS_Shape.hxx>
#include <string>
#include <TDF_AttributeIterator.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDF_LabelSequence.hxx>
#include <TDataStd_Integer.hxx>
#include <TDataStd_Real.hxx>
#include <TDataStd_AsciiString.hxx>
#include <TNaming_Builder.hxx>
#include <TNaming_NamedShape.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <Standard_GUID.hxx>
#include <limits>
#include <set>

namespace core3d::profile {

// Keep new records clear of OcctDocument transform children 1..8 and
// appearance children 11/12, even when those attributes are still implicit.
// Read preserves compatibility with already persisted record locations.
inline constexpr int MinimumRecordTag = 13;

// Existing bounded scalar/string drivers only. Numeric arrays and function
// drivers are intentionally not part of the project-file reader contract.
inline const Standard_GUID& SchemaID() {
    static const Standard_GUID id("6085D37B-E101-4F09-95B3-8AFA6E1D08A1"); return id;
}
inline const Standard_GUID& IdentityID() {
    static const Standard_GUID id("6085D37B-E101-4F09-95B3-8AFA6E1D08A2"); return id;
}
inline const Standard_GUID& CountID() {
    static const Standard_GUID id("6085D37B-E101-4F09-95B3-8AFA6E1D08A3"); return id;
}
inline constexpr int MaximumLegacyScalars = 7 + 64 * 2 + 16 * 3;
inline constexpr int MaximumFramedLegacyScalars = MaximumLegacyScalars + 8;
inline constexpr int MaximumCurveScalars = 7 + 3 * 17 + 3 * 512 + 9 * 512;
inline constexpr int MaximumBaseScalars = MaximumCurveScalars + 8;
inline constexpr int MaximumShellSteps = 8;
// V5 wraps the byte-exact v1..4 base recipe and bounded shell dependencies.
inline constexpr int MaximumScalars = MaximumBaseScalars + 3 + MaximumShellSteps * 17;
inline int ScalarLimitForSchema(int schema) {
    switch (schema) {
        case 1: return MaximumLegacyScalars;
        case 2: return MaximumFramedLegacyScalars;
        case 3: return MaximumCurveScalars;
        case 4: return MaximumBaseScalars;
        case 5: return MaximumScalars;
        default: return 0;
    }
}
inline constexpr int MaximumLabels = 100000;
inline constexpr int MaximumRecords = 4096;

struct ShellStep {
    // Thickness and tolerance units in the frozen BRep frame at Shell capture.
    // The frame is independent of later baked copy/mirror construction frames.
    double thickness = 0;
    double metersPerLocalUnit = 0;
    ConstructionFrame frame;
    // Canonical axis*2+side: X/Y/Z, minimum/maximum. Never topology ordinals.
    std::vector<int> openings;
    bool operator==(const ShellStep& other) const {
        return thickness == other.thickness && metersPerLocalUnit == other.metersPerLocalUnit
            && frame == other.frame && openings == other.openings;
    }
    bool IsValid() const {
        if (!std::isfinite(thickness) || thickness <= 0
            || !std::isfinite(metersPerLocalUnit) || metersPerLocalUnit <= 0
            || !std::isfinite(thickness * metersPerLocalUnit)
            || !frame.IsValid() || openings.empty() || openings.size() > 6) return false;
        int previous = -1;
        for (int key : openings) {
            if (key <= previous || key > 5) return false;
            previous = key;
        }
        return true;
    }
};

struct Parameters {
    ProfileDefinition definition;
    double metersPerUnit = 0;
    std::optional<ConstructionFrame> constructionFrame;
    std::vector<ShellStep> shells;
};

inline int SchemaFor(const Parameters& parameters) {
    if (!parameters.shells.empty()) return 5;
    return (parameters.definition.curves ? 3 : 1) + (parameters.constructionFrame ? 1 : 0);
}

inline bool Encode(const Parameters& parameters, std::vector<double>& values) {
    values.clear();
    if (!parameters.shells.empty()) {
        if (parameters.shells.size() > MaximumShellSteps) return false;
        auto base = parameters; base.shells.clear();
        std::vector<double> baseValues;
        if (!Encode(base, baseValues)) return false;
        values = {5, double(baseValues.size()), double(parameters.shells.size())};
        values.insert(values.end(), baseValues.begin(), baseValues.end());
        for (const auto& step : parameters.shells) {
            if (!step.IsValid()) { values.clear(); return false; }
            values.insert(values.end(), {step.thickness, step.metersPerLocalUnit});
            values.insert(values.end(), step.frame.values.begin(), step.frame.values.end());
            values.push_back(double(step.openings.size()));
            for (int key : step.openings) values.push_back(double(key));
        }
        return values.size() <= MaximumScalars;
    }
    const auto& d = parameters.definition;
    double area = 0, volume = 0;
    if (!std::isfinite(parameters.metersPerUnit) || parameters.metersPerUnit <= 0
        || !ProfileDefinitionExpectedVolume(d, area, volume)) return false;
    if (parameters.constructionFrame && !parameters.constructionFrame->IsValid()) return false;
    if (d.curves) {
        values = {double(d.plane),d.depth,d.revolve?1.0:0.0,2.0,
            double(1+d.curves->inner.size()),parameters.constructionFrame?1.0:0.0,
            parameters.metersPerUnit};
        const auto appendLoop = [&](const ProfileCurveLoop& loop) {
            values.insert(values.end(),{double(loop.identifier),double(loop.vertices.size()),
                double(loop.segments.size())});
            for (const auto& vertex:loop.vertices)
                values.insert(values.end(),{double(vertex.identifier),vertex.point.X(),vertex.point.Y()});
            for (const auto& edge:loop.segments)
                values.insert(values.end(),{double(edge.identifier),double(static_cast<int>(edge.kind)),
                    double(edge.startVertex),double(edge.endVertex),edge.center.X(),edge.center.Y(),
                    edge.radius,edge.startDegrees,edge.sweepDegrees});
        };
        appendLoop(d.curves->outer);
        for (const auto& loop:d.curves->inner) appendLoop(loop);
        if (parameters.constructionFrame)
            values.insert(values.end(),parameters.constructionFrame->values.begin(),
                parameters.constructionFrame->values.end());
        return values.size()<=std::size_t(ScalarLimitForSchema(SchemaFor(parameters)));
    }
    values = {double(d.plane), d.depth, d.revolve ? 1.0 : 0.0,
        d.circle ? 1.0 : 0.0, double(d.points.size()), double(d.holes.size()),
        parameters.metersPerUnit};
    if (d.circle) {
        const auto& c = *d.circle;
        values.insert(values.end(), {c.center.X(), c.center.Y(), c.outerRadius, c.innerRadius});
    } else {
        for (const auto& point : d.points) {
            values.push_back(point.X()); values.push_back(point.Y());
        }
    }
    for (const auto& hole : d.holes)
        values.insert(values.end(), {hole.center.X(), hole.center.Y(), hole.radius});
    if (parameters.constructionFrame)
        values.insert(values.end(), parameters.constructionFrame->values.begin(),
                      parameters.constructionFrame->values.end());
    return values.size() <= std::size_t(ScalarLimitForSchema(SchemaFor(parameters)));
}

inline bool DecodeCurves(const std::vector<double>& values, Parameters& result) {
    result={};
    if (values.size()<7 || values.size()>MaximumBaseScalars) return false;
    for (double value:values) if (!std::isfinite(value)) return false;
    const auto integer=[](double v,double low,double high) {
        return v>=low && v<=high && v==std::floor(v);
    };
    if (!integer(values[0],0,2) || !integer(values[2],0,1) || values[3]!=2
        || !integer(values[4],1,17) || !integer(values[5],0,1)) return false;
    const bool framed=values[5]==1;
    if (values.size()>std::size_t(framed?MaximumBaseScalars:MaximumCurveScalars)) return false;
    const auto identity=[&](double value) {
        return integer(value,1,double(std::numeric_limits<ProfileCurveID>::max()));
    };
    Parameters p;
    p.metersPerUnit=values[6];p.definition.plane=int(values[0]);
    p.definition.depth=values[1];p.definition.revolve=values[2]==1;
    ProfileCurveSection section;
    std::size_t offset=7,totalVertices=0,totalSegments=0;
    for (int i=0;i<int(values[4]);++i) {
        if (values.size()-offset<3) return false;
        if (!identity(values[offset]) || !integer(values[offset+1],2,512)
            || !integer(values[offset+2],2,512) || values[offset+1]!=values[offset+2]) return false;
        ProfileCurveLoop loop;loop.identifier=ProfileCurveID(values[offset]);
        const std::size_t vertices=std::size_t(values[offset+1]),segments=std::size_t(values[offset+2]);
        offset+=3;
        if (vertices>512-totalVertices || segments>512-totalSegments
            || 3*vertices+9*segments>values.size()-offset) return false;
        totalVertices+=vertices;totalSegments+=segments;
        loop.vertices.reserve(vertices);loop.segments.reserve(segments);
        for (std::size_t j=0;j<vertices;++j,offset+=3) {
            if (!identity(values[offset])) return false;
            loop.vertices.push_back({ProfileCurveID(values[offset]),gp_Pnt2d(values[offset+1],values[offset+2])});
        }
        for (std::size_t j=0;j<segments;++j,offset+=9) {
            if (!identity(values[offset]) || !integer(values[offset+1],0,1)
                || !identity(values[offset+2]) || !identity(values[offset+3])) return false;
            ProfileCurveSegment edge;
            edge.identifier=ProfileCurveID(values[offset]);edge.kind=ProfileCurveKind(int(values[offset+1]));
            edge.startVertex=ProfileCurveID(values[offset+2]);edge.endVertex=ProfileCurveID(values[offset+3]);
            edge.center=gp_Pnt2d(values[offset+4],values[offset+5]);edge.radius=values[offset+6];
            edge.startDegrees=values[offset+7];edge.sweepDegrees=values[offset+8];
            loop.segments.push_back(edge);
        }
        if (i==0) section.outer=std::move(loop);else section.inner.push_back(std::move(loop));
    }
    if (values.size()-offset!=(framed?8u:0u)) return false;
    if (framed) {
        ConstructionFrame frame;std::copy_n(values.begin()+offset,8,frame.values.begin());
        if (!frame.IsValid()) return false;p.constructionFrame=frame;
    }
    p.definition.curves=std::move(section);
    std::vector<double> encoded;
    if (!Encode(p,encoded) || encoded!=values) return false;
    result=std::move(p);return true;
}

inline bool Decode(const std::vector<double>& values, Parameters& result) {
    result = {};
    if (values.size() < 7 || values.size() > MaximumScalars) return false;
    for (double value : values) if (!std::isfinite(value)) return false;
    if (values[0] == 5) {
        const auto integer = [](double v, int low, int high) {
            return v >= low && v <= high && v == std::floor(v);
        };
        if (!integer(values[1], 7, MaximumBaseScalars)
            || !integer(values[2], 1, MaximumShellSteps)
            || std::size_t(values[1]) > values.size() - 3) return false;
        std::size_t offset = 3 + std::size_t(values[1]);
        std::vector<double> base(values.begin() + 3, values.begin() + offset);
        Parameters p;
        // No recursive composite envelopes and no new interpretation of v1..4.
        if (base[0] == 5 || !Decode(base, p)) return false;
        for (int i = 0; i < int(values[2]); ++i) {
            if (values.size() - offset < 11) return false;
            ShellStep step; step.thickness = values[offset++];
            step.metersPerLocalUnit = values[offset++];
            std::copy_n(values.begin() + offset, 8, step.frame.values.begin()); offset += 8;
            const double count = values[offset++];
            if (!integer(count, 1, 6) || std::size_t(count) > values.size() - offset) return false;
            for (int j = 0; j < int(count); ++j) {
                if (!integer(values[offset], 0, 5)) return false;
                step.openings.push_back(int(values[offset++]));
            }
            if (!step.IsValid()) return false;
            p.shells.push_back(std::move(step));
        }
        std::vector<double> canonical;
        if (offset != values.size() || !Encode(p, canonical) || canonical != values) return false;
        result = std::move(p); return true;
    }
    if (values[3]==2) return DecodeCurves(values,result);
    if (values.size()>MaximumFramedLegacyScalars) return false;
    const auto integer = [](double value, int maximum) {
        return value >= 0 && value <= maximum && value == std::floor(value);
    };
    if (!integer(values[0], 2) || !integer(values[2], 1) || !integer(values[3], 1)
        || !integer(values[4], 64) || !integer(values[5], 16)) return false;
    const int points = int(values[4]), holes = int(values[5]);
    const bool circular = values[3] == 1;
    const std::size_t legacyCount = 7 + (circular ? 4 : points * 2) + holes * 3;
    const bool framed = values.size() == legacyCount + 8;
    if ((!framed && values.size() != legacyCount) || (circular && points != 0)) return false;
    Parameters p;
    p.metersPerUnit = values[6];
    auto& d = p.definition;
    d.plane = int(values[0]); d.depth = values[1]; d.revolve = values[2] == 1;
    std::size_t offset = 7;
    if (circular) {
        d.circle = ProfileCircularSection{gp_Pnt2d(values[7], values[8]), values[9], values[10]};
        offset += 4;
    } else {
        for (int i = 0; i < points; ++i, offset += 2)
            d.points.emplace_back(values[offset], values[offset + 1]);
    }
    for (int i = 0; i < holes; ++i, offset += 3)
        d.holes.push_back({gp_Pnt2d(values[offset], values[offset + 1]), values[offset + 2]});
    if (framed) {
        ConstructionFrame frame;
        std::copy_n(values.begin() + legacyCount, 8, frame.values.begin());
        if (!frame.IsValid()) return false;
        p.constructionFrame = frame;
    }
    std::vector<double> encoded;
    if (!Encode(p, encoded) || encoded != values) return false;
    result = std::move(p); return true;
}

inline bool IsIdentifier(const std::string& value) {
    if (value.size() != 36 || !Standard_GUID::CheckGUIDFormat(value.c_str())) return false;
    for (char c : value)
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') || c == '-')) return false;
    return true;
}
inline bool HasAttribute(const TDF_Label& label) {
    return label.IsAttribute(SchemaID()) || label.IsAttribute(IdentityID()) || label.IsAttribute(CountID());
}

struct Record {
    TDF_Label label;
    std::string identifier;
    Parameters parameters;
    std::vector<double> values;
    TopoDS_Shape boundShape;

    bool IsEqual(const Record& other) const {
        if (label.IsNull() || other.label.IsNull()) return label.IsNull() && other.label.IsNull();
        return label.IsEqual(other.label) && label.Data() == other.label.Data()
            && identifier == other.identifier && values == other.values
            && !boundShape.IsNull() && !other.boundShape.IsNull()
            && boundShape.IsEqual(other.boundShape);
    }
    bool IsCurrent(const Handle(TDocStd_Document)& document, const TDF_Label& owner) const {
        double unit = 0;
        return !label.IsNull() && !owner.IsNull() && !document.IsNull()
            && owner.Data() == document->GetData() && label.Father().IsEqual(owner)
            && !boundShape.IsNull() && boundShape.IsEqual(XCAFDoc_ShapeTool::GetShape(owner))
            && core3d::document_length_unit::Read(document, unit)   // millimetres when no unit is stored (5.34)
            && unit == parameters.metersPerUnit;
    }
};

// Absence is a valid legacy state. Any partial or malformed present record
// fails; it must never be silently treated as an absent editable feature.
inline bool Read(const Handle(TDocStd_Document)& document, const TDF_Label& owner, Record& output) noexcept {
    output = {};
    try {
        if (document.IsNull() || owner.IsNull() || owner.Data() != document->GetData()) return false;
        Record record;
        int inspected = 0;
        for (TDF_ChildIterator it(owner, Standard_False); it.More(); it.Next()) {
            if (++inspected > MaximumLabels) return false;
            if (!HasAttribute(it.Value())) continue;
            if (!record.label.IsNull()) return false;
            record.label = it.Value();
        }
        if (record.label.IsNull()) return true;
        if (!XCAFDoc_DocumentTool::CheckShapeTool(document->Main())
            || !XCAFDoc_ShapeTool::IsSimpleShape(owner) || !XCAFDoc_ShapeTool::IsFree(owner)) return false;
        const auto& label = record.label;
        Handle(TDataStd_Integer) schema, count;
        Handle(TDataStd_AsciiString) identity;
        Handle(TNaming_NamedShape) binding;
        if (!label.FindAttribute(SchemaID(), schema) || ScalarLimitForSchema(schema->Get()) == 0
            || !label.FindAttribute(CountID(), count) || count->Get() < 7 || count->Get() > MaximumScalars
            || !label.FindAttribute(IdentityID(), identity)
            || !label.FindAttribute(TNaming_NamedShape::GetID(), binding)) return false;
        const int scalarLimit = ScalarLimitForSchema(schema->Get());
        if (count->Get() > scalarLimit) return false;
        record.identifier = identity->Get().ToCString();
        if (!IsIdentifier(record.identifier)) return false;
        record.boundShape = binding->Get();
        if (record.boundShape.IsNull() || record.boundShape.ShapeType() != TopAbs_SOLID) return false;
        for (TDF_AttributeIterator it(label); it.More(); it.Next()) {
            const auto& id = it.Value()->ID();
            if (id != SchemaID() && id != CountID() && id != IdentityID()
                && id != TNaming_NamedShape::GetID()
                && id != retained_edge_treatment::AttributeID()) return false;
        }
        record.values.resize(count->Get());
        int present = 0, childrenInspected = 0;
        for (TDF_ChildIterator it(label, Standard_False); it.More(); it.Next()) {
            const auto child = it.Value();
            if (++childrenInspected > MaximumLabels || child.Tag() < 1) return false;
            // OCAF aborts attributes, but allocated labels survive the transaction.
            // Empty descendants carry no recipe data; any live attribute is invalid.
            for (TDF_ChildIterator nested(child, Standard_True); nested.More(); nested.Next())
                if (++childrenInspected > MaximumLabels || nested.Value().HasAttribute()) return false;
            if (!child.HasAttribute()) continue; // Empty labels from a shorter later recipe.
            if (child.Tag() > scalarLimit || child.Tag() > count->Get()) return false;
            Handle(TDataStd_Real) scalar;
            if (!child.FindAttribute(TDataStd_Real::GetID(), scalar) || !std::isfinite(scalar->Get())) return false;
            for (TDF_AttributeIterator attr(child); attr.More(); attr.Next())
                if (attr.Value()->ID() != TDataStd_Real::GetID()) return false;
            record.values[child.Tag() - 1] = scalar->Get(); ++present;
        }
        if (present != count->Get() || !Decode(record.values, record.parameters)
            || schema->Get() != SchemaFor(record.parameters)) return false;
        output = std::move(record); return true;
    } catch (...) { output = {}; return false; }
}

// The caller owns the ordinary OCAF transaction and must retain/abort it on
// failure. Parameters and geometry are staged before candidate publication.
inline bool Stage(const Handle(TDocStd_Document)& document, const TDF_Label& owner,
                  const Parameters& parameters, const std::string& identifier,
                  bool appendShell = false) noexcept {
    try {
        Record previous;
        std::vector<double> values;
        double unit = 0;
        if (document.IsNull() || !document->HasOpenCommand() || !IsIdentifier(identifier)
            || !Encode(parameters, values) || !Read(document, owner, previous)
            || !XCAFDoc_ShapeTool::IsSimpleShape(owner) || !XCAFDoc_ShapeTool::IsFree(owner)
            || !core3d::document_length_unit::Read(document, unit) || unit != parameters.metersPerUnit
            || (!previous.label.IsNull() && previous.identifier != identifier)) return false;
        if (!previous.label.IsNull() && previous.parameters.shells != parameters.shells) {
            if (!appendShell || parameters.shells.size() != previous.parameters.shells.size() + 1
                || !std::equal(previous.parameters.shells.begin(), previous.parameters.shells.end(),
                               parameters.shells.begin())) return false;
            auto before = previous.parameters, after = parameters;
            before.shells.clear(); after.shells.clear();
            std::vector<double> a, b;
            if (!Encode(before, a) || !Encode(after, b) || a != b) return false;
        }
        const auto shape = XCAFDoc_ShapeTool::GetShape(owner);
        if (shape.IsNull() || shape.ShapeType() != TopAbs_SOLID) return false;
        auto label = previous.label;
        if (label.IsNull()) {
            int maximumTag = MinimumRecordTag - 1;
            for (TDF_ChildIterator it(owner, Standard_False); it.More(); it.Next())
                maximumTag = std::max(maximumTag, it.Value().Tag());
            if (maximumTag == std::numeric_limits<int>::max()) return false;
            label = owner.FindChild(maximumTag + 1, Standard_True);
        }
        TDataStd_Integer::Set(label, SchemaID(), SchemaFor(parameters));
        TDataStd_Integer::Set(label, CountID(), int(values.size()));
        TDataStd_AsciiString::Set(label, IdentityID(), TCollection_AsciiString(identifier.c_str()));
        TNaming_Builder(label).Select(shape, shape);
        for (TDF_ChildIterator it(label, Standard_False); it.More(); it.Next())
            it.Value().ForgetAllAttributes(Standard_True);
        for (std::size_t i = 0; i < values.size(); ++i)
            TDataStd_Real::Set(label.FindChild(int(i) + 1, Standard_True), values[i]);
        Record stored;
        return Read(document, owner, stored) && stored.identifier == identifier
            && stored.values == values && stored.IsCurrent(document, owner);
    } catch (...) { return false; }
}

// CLOUD-8242: single source of truth for the recipe parameters of an
// independent copy: the destination recipe is the source recipe, with the
// construction frame composed through the admitted baked transform when there
// is one. The native treatment-copy preparation and StageIndependentCopy must
// agree exactly, so both derive the destination parameters here.
inline bool IndependentCopyParameters(const Parameters& original,
    const std::optional<gp_Trsf>& bakedTransform, Parameters& destination) noexcept {
    destination = original;
    try {
        if (bakedTransform) {
            gp_Trsf originalFrame;
            if (original.constructionFrame
                && !original.constructionFrame->Transform(originalFrame)) return false;
            ConstructionFrame composed;
            if (!ConstructionFrame::Capture(*bakedTransform * originalFrame, composed))
                return false;
            destination.constructionFrame = composed;
        }
        return true;
    } catch (...) { return false; }
}

inline bool StageIndependentCopy(const Handle(TDocStd_Document)& document,
                           const TDF_Label& sourceOwner, const Record& original,
                           const TopoDS_Shape& originalOwnerShape,
                           const TDF_Label& destinationOwner,
                           const TopoDS_Shape& preparedBinding,
                           const std::string& newIdentifier,
                           Record& candidate,
                           const std::optional<gp_Trsf>& bakedTransform,
                           bool expectTreatmentCopy) noexcept {
    candidate = {};
    try {
        Record liveSource, previousDestination;
        if (document.IsNull() || !document->HasOpenCommand()
            || sourceOwner.IsNull() || destinationOwner.IsNull()
            || sourceOwner.Data() != document->GetData()
            || destinationOwner.Data() != document->GetData()
            || sourceOwner.IsEqual(destinationOwner)
            || originalOwnerShape.IsNull()
            || !originalOwnerShape.IsEqual(XCAFDoc_ShapeTool::GetShape(sourceOwner))
            || !Read(document, sourceOwner, liveSource) || !liveSource.IsEqual(original)
            || !Read(document, destinationOwner, previousDestination)
            || !previousDestination.label.IsNull()) return false;
        // CLOUD-8242: a present treatment carrier on the source record is never
        // silently omitted: the caller must stage the verified native copy on
        // the destination record in the same command (and must not claim one
        // for a source that has none). The carrier attribute itself is staged
        // by the native document authority immediately after this record.
        const bool sourceHasTreatment = !original.label.IsNull()
            && original.label.IsAttribute(core3d::retained_edge_treatment::AttributeID());
        if (sourceHasTreatment != expectTreatmentCopy) return false;
        // Legacy shapes without recipes continue to duplicate without one.
        if (original.label.IsNull())
            return preparedBinding.IsNull() && newIdentifier.empty();
        const auto destinationShape = XCAFDoc_ShapeTool::GetShape(destinationOwner);
        Parameters destinationParameters;
        if (!IndependentCopyParameters(original.parameters, bakedTransform, destinationParameters))
            return false;
        std::vector<double> encoded, originalEncoded;
        if (!XCAFDoc_ShapeTool::IsSimpleShape(destinationOwner)
            || !XCAFDoc_ShapeTool::IsFree(destinationOwner)
            || !IsIdentifier(newIdentifier) || newIdentifier == original.identifier
            || !Encode(original.parameters, originalEncoded) || originalEncoded != original.values
            || !Encode(destinationParameters, encoded)
            || destinationShape.IsNull() || destinationShape.ShapeType() != originalOwnerShape.ShapeType()
            || destinationShape.IsPartner(originalOwnerShape)
            || preparedBinding.IsNull() || preparedBinding.ShapeType() != TopAbs_SOLID
            || preparedBinding.IsPartner(original.boundShape)) return false;
        const bool boundToSourceRoot = original.boundShape.IsEqual(originalOwnerShape);
        // The independently copied current root must be used only when the
        // original recipe was actually bound to its root, even if units stale.
        if (preparedBinding.IsEqual(destinationShape) != boundToSourceRoot) return false;
        const bool expectedCurrent = original.IsCurrent(document, sourceOwner);
        int maximumTag = MinimumRecordTag - 1;
        for (TDF_ChildIterator it(destinationOwner, Standard_False); it.More(); it.Next())
            maximumTag = std::max(maximumTag, it.Value().Tag());
        if (maximumTag == std::numeric_limits<int>::max()) return false;
        const auto label = destinationOwner.FindChild(maximumTag + 1, Standard_True);
        TDataStd_Integer::Set(label, SchemaID(), SchemaFor(destinationParameters));
        TDataStd_Integer::Set(label, CountID(), int(encoded.size()));
        TDataStd_AsciiString::Set(label, IdentityID(), TCollection_AsciiString(newIdentifier.c_str()));
        TNaming_Builder(label).Select(preparedBinding, preparedBinding);
        for (std::size_t i = 0; i < encoded.size(); ++i)
            TDataStd_Real::Set(label.FindChild(int(i) + 1, Standard_True), encoded[i]);
        Record stored;
        if (!Read(document, destinationOwner, stored)
            || stored.identifier != newIdentifier || stored.values != encoded
            || !stored.boundShape.IsEqual(preparedBinding)
            || stored.IsCurrent(document, destinationOwner) != expectedCurrent)
            return false;
        // Prove that adding a new feature did not touch the original labels.
        if (!Read(document, sourceOwner, liveSource) || !liveSource.IsEqual(original)
            || !originalOwnerShape.IsEqual(XCAFDoc_ShapeTool::GetShape(sourceOwner))) return false;
        candidate = std::move(stored);
        return true;
    } catch (...) { candidate = {}; return false; }
}

inline bool StageDuplicate(const Handle(TDocStd_Document)& document,
                           const TDF_Label& sourceOwner, const Record& original,
                           const TopoDS_Shape& originalOwnerShape,
                           const TDF_Label& destinationOwner,
                           const TopoDS_Shape& preparedBinding,
                           const std::string& newIdentifier,
                           Record& candidate,
                           bool expectTreatmentCopy) noexcept {
    return StageIndependentCopy(document, sourceOwner, original, originalOwnerShape,
                                destinationOwner, preparedBinding, newIdentifier,
                                candidate, std::nullopt, expectTreatmentCopy);
}

inline bool StageTransformedCopy(const Handle(TDocStd_Document)& document,
                                const TDF_Label& sourceOwner, const Record& original,
                                const TopoDS_Shape& originalOwnerShape,
                                const TDF_Label& destinationOwner,
                                const TopoDS_Shape& preparedBinding,
                                const std::string& newIdentifier,
                                const gp_Trsf& bakedTransform,
                                Record& candidate,
                                bool expectTreatmentCopy) noexcept {
    return StageIndependentCopy(document, sourceOwner, original, originalOwnerShape,
                                destinationOwner, preparedBinding, newIdentifier,
                                candidate, bakedTransform, expectTreatmentCopy);
}

inline bool ValidateDocument(const Handle(TDocStd_Document)& document, std::vector<Record>& records) noexcept {
    records.clear();
    try {
        if (document.IsNull() || document->GetData().IsNull()) return false;
        const auto root = document->GetData()->Root();
        if (HasAttribute(root)) return false;
        std::set<std::string> identities;
        int count = 0;
        for (TDF_ChildIterator it(root, Standard_True); it.More(); it.Next()) {
            if (++count > MaximumLabels) return false;
            const auto label = it.Value();
            if (!HasAttribute(label)) continue;
            Record record;
            if (records.size() >= MaximumRecords || !Read(document, label.Father(), record)
                || record.label.IsNull() || !record.label.IsEqual(label)
                || !identities.insert(record.identifier).second) return false;
            records.push_back(std::move(record));
        }
        return true;
    } catch (...) { records.clear(); return false; }
}

inline bool HasOnlyMetadataSubshapes(const Handle(TDocStd_Document)& document, const TDF_Label& owner) {
    Record record;
    if (!Read(document, owner, record)) return false;
    TDF_LabelSequence children;
    XCAFDoc_ShapeTool::GetSubShapes(owner, children);
    for (int i = 1; i <= children.Length(); ++i)
        if (record.label.IsNull() || !children.Value(i).IsEqual(record.label)) return false;
    return true;
}
} // namespace core3d::profile
