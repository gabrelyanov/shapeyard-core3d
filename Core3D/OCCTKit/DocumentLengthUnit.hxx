#pragma once

#include <TDocStd_Document.hxx>
#include <XCAFDoc_DocumentTool.hxx>

#include <cmath>

namespace core3d::document_length_unit {

// Millimetres: the unit of every project that stores no length unit.
inline constexpr double kLegacyMetersPerUnit = 0.001;

// The length unit a document's numbers are in, in metres per document unit (read only; it never writes one).
//
// A project made by 5.34 or earlier stores no length unit: 5.34 never wrote one, and 5.35 adds none when it
// opens or saves such a project (no project is migrated by being opened). Its numbers are millimetres: the
// scene snapshot (OcctSceneSnapshotBuilder, kLegacyMetersPerUnit), the ordinary tools (Shell, In a row,
// In a circle, By numbers, Measure) and Paste/Import (Core3DViewer, "a document without one (legacy) is in
// millimetres") have always read it so. The native tools that read the unit with GetLengthUnit alone took such
// a document for one whose unit could not be read and refused it: in every project made in 5.34, + > Path said
// "Finish the current tool", Tube and Sweep refused their valid defaults and Case said "The model changed"
// (campaign C3 on build 17, 28 Nov 2026). They read the unit here instead. A stored unit is returned as stored;
// a stored unit that is not a finite positive number is refused, as before.
//
// Code that must know whether a unit is STORED (Join's "unsupported source" answer and the whole-part colour
// route of build 15, the ordinary-input capture) keeps calling XCAFDoc_DocumentTool::GetLengthUnit itself.
inline bool Read(const Handle(TDocStd_Document)& document, Standard_Real& metersPerUnit) noexcept {
    metersPerUnit = 0.0;
    if (document.IsNull()) return false;
    try {
        Standard_Real stored = 0.0;
        if (!XCAFDoc_DocumentTool::GetLengthUnit(document, stored)) {
            metersPerUnit = kLegacyMetersPerUnit;
            return true;
        }
        if (!std::isfinite(stored) || stored <= 0.0) return false;
        metersPerUnit = stored;
        return true;
    } catch (...) {
        metersPerUnit = 0.0;
        return false;
    }
}

} // namespace core3d::document_length_unit
