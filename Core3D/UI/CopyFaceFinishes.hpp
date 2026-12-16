#pragma once

#include "OcctDocument.h"
#include <Standard_ErrorHandler.hxx>
#include <TDF_ChildIterator.hxx>
#include <TDF_LabelSequence.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

namespace core3d {

// All four tools copy faces one to one. Apply the same rules when
// capturing a source, checking it again and reading back the result.
template<class Finish>
Standard_Boolean CaptureFaceFinishes(
    const Handle(OcctDocument)& theOwner,
    const TDF_Label& theDefinition,
    const Standard_Size theMaximumLabels,
    std::vector<Finish>& theFinishes,
    int* theDiagnostic = nullptr) noexcept
{
    const auto step = [theDiagnostic](int value) {
        if (theDiagnostic) *theDiagnostic = value;
    };
    theFinishes.clear();
    step(1);
    try {
        OCC_CATCH_SIGNALS
        const Handle(TDocStd_Document) theDocument = theOwner.IsNull()
            ? Handle(TDocStd_Document)() : theOwner->Document();
        if (theDocument.IsNull() || theDefinition.IsNull()
            || theDefinition.Data() != theDocument->GetData()
            || theMaximumLabels == 0) return Standard_False;
        const auto aShapeTool = XCAFDoc_DocumentTool::ShapeTool(theDocument->Main());
        if (aShapeTool.IsNull()) return Standard_False;
        const Handle(XCAFDoc_ColorTool) aColorTool =
            XCAFDoc_DocumentTool::CheckColorTool(theDocument->Main())
            ? XCAFDoc_DocumentTool::ColorTool(theDocument->Main())
            : Handle(XCAFDoc_ColorTool)();
        const Handle(XCAFDoc_LayerTool) aLayerTool =
            XCAFDoc_DocumentTool::CheckLayerTool(theDocument->Main())
            ? XCAFDoc_DocumentTool::LayerTool(theDocument->Main())
            : Handle(XCAFDoc_LayerTool)();
        std::unordered_set<const XCAFDoc_VisMaterial*> checkedPictures;
        Standard_Size aLabelCount = 0;
        for (TDF_ChildIterator anItem(theDefinition, Standard_False);
             anItem.More(); anItem.Next()) {
            if (++aLabelCount > theMaximumLabels) {
                step(3);
                return Standard_False;
            }
            const TDF_Label& aLabel = anItem.Value();
            if (!XCAFDoc_ShapeTool::IsSubShape(aLabel)) {
                continue;
            }
            TDF_LabelSequence aLayers;
            if (aLabel.IsNull()
                || (!aColorTool.IsNull()
                    && (aColorTool->IsSet(aLabel, XCAFDoc_ColorGen)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorSurf)
                        || aColorTool->IsSet(aLabel, XCAFDoc_ColorCurv)
                        || !XCAFDoc_ColorTool::IsVisible(aLabel)))
                || (!aLayerTool.IsNull()
                    && aLayerTool->GetLayers(aLabel, aLayers)
                    && !aLayers.IsEmpty())) {
#if DEBUG
                step(aLabel.IsNull() ? 40
                    : aColorTool.IsNull() ? 45
                    : aColorTool->IsSet(aLabel, XCAFDoc_ColorGen) ? 41
                    : aColorTool->IsSet(aLabel, XCAFDoc_ColorSurf) ? 42
                    : aColorTool->IsSet(aLabel, XCAFDoc_ColorCurv) ? 43
                    : !XCAFDoc_ColorTool::IsVisible(aLabel) ? 44 : 45);
#endif
                return Standard_False;
            }
            const auto aVisual = XCAFDoc_VisMaterialTool::GetShapeMaterial(aLabel);
            if (aVisual.IsNull()) continue;
            const TopoDS_Shape aFace = XCAFDoc_ShapeTool::GetShape(aLabel);
            XCAFDoc_VisMaterialPBR aPbr;
            step(5);
            if (aFace.IsNull() || aFace.ShapeType() != TopAbs_FACE
                || !aShapeTool->IsSubShape(theDefinition, aFace)
                || !theOwner->TryPBRMaterialForLabel(aLabel, aPbr)
                || !aPbr.EmissiveTexture.IsNull()
                || !aPbr.MetallicRoughnessTexture.IsNull()
                || !aPbr.OcclusionTexture.IsNull()
                || !aPbr.NormalTexture.IsNull()
                || aPbr.BaseColor.Alpha() != 1.0f) return Standard_False;
            if (!aPbr.BaseColorTexture.IsNull()) {
                // TryPBRMaterialForLabel checked local ownership on this face.
                // Validate shared image data once per material, even on a part
                // with the same picture applied to many faces.
                if (checkedPictures.insert(aVisual.get()).second
                    && (!theOwner->SupportsScalarPBRMaterialEditingForLabel(aLabel)
                        || !Core3DValidateAuthoredTexture(aPbr.BaseColorTexture)))
                    return Standard_False;
            }
            const auto isUnit = [](const double value) {
                return std::isfinite(value) && value >= 0.0 && value <= 1.0;
            };
            step(6);
            const auto& aColor = aPbr.BaseColor.GetRGB();
            if (!isUnit(aColor.Red()) || !isUnit(aColor.Green())
                || !isUnit(aColor.Blue()) || !isUnit(aPbr.Metallic)
                || !isUnit(aPbr.Roughness) || !std::isfinite(aPbr.RefractionIndex)
                || aPbr.RefractionIndex < 1.0f || aPbr.RefractionIndex > 3.0f)
                return Standard_False;
            for (int axis = 0; axis < 3; ++axis)
                if (!std::isfinite(aPbr.EmissiveFactor[axis])
                    || aPbr.EmissiveFactor[axis] < 0.0f
                    || aPbr.EmissiveFactor[axis] > 65504.0f) return Standard_False;

            // SaveObjectPBRMaterials writes this canonical opaque form.
            // Refuse imported/custom culling, alpha or Common definitions rather
            // than silently converting them during the independent copy.
            step(8);
            Handle(XCAFDoc_VisMaterial) aCanonical = new XCAFDoc_VisMaterial();
            aCanonical->SetPbrMaterial(aPbr);
            auto common = aCanonical->ConvertToCommonMaterial();
            // On reopen Common and PBR can have distinct handles for the same
            // bytes. Their IDs and bytes were checked above. IsEqual compares
            // handles, so use the actual Common handle for that slot.
            if (!aPbr.BaseColorTexture.IsNull())
                common.DiffuseTexture = aVisual->CommonMaterial().DiffuseTexture;
            aCanonical->SetCommonMaterial(common);
            aCanonical->SetAlphaMode(Graphic3d_AlphaMode_Opaque, 0.5f);
            aCanonical->SetFaceCulling(Graphic3d_TypeOfBackfacingModel_Auto);
            if (!aVisual->IsEqual(aCanonical)) return Standard_False;
            step(9);
            for (const auto& anExisting : theFinishes)
                if (anExisting.face.IsSame(aFace)) return Standard_False;
            theFinishes.push_back({aFace, aPbr});
        }
        step(100 + static_cast<int>(std::min<std::size_t>(theFinishes.size(), 899)));
        return Standard_True;
    } catch (...) {
        step(10);
        theFinishes.clear();
        return Standard_False;
    }
}

template<class Finish>
Standard_Boolean FaceFinishesMatch(
    const std::vector<Finish>& theExpected,
    const std::vector<Finish>& theActual) noexcept
{
    if (theExpected.size() != theActual.size()) return Standard_False;
    for (const auto& expected : theExpected) {
        const auto found = std::find_if(theActual.begin(), theActual.end(),
            [&expected](const auto& actual) { return expected.face.IsEqual(actual.face); });
        if (found == theActual.end()) return Standard_False;
        const auto& a = expected.material;
        const auto& b = found->material;
        // Quantity_Color's equality is tolerant. Recovery needs the exact
        // captured scalar values as well as the same face binding.
        if (!a.IsEqual(b)
            || a.BaseColor.GetRGB().Red() != b.BaseColor.GetRGB().Red()
            || a.BaseColor.GetRGB().Green() != b.BaseColor.GetRGB().Green()
            || a.BaseColor.GetRGB().Blue() != b.BaseColor.GetRGB().Blue())
            return Standard_False;
    }
    return Standard_True;
}

// Each builder appends the copied faces in capture order. A copied face
// gets a new label. Only a picture refers back to the original material
// definition, so reopening before the copy never charges the picture twice.
template<class Finish>
Standard_Boolean StoreCopiedFaceFinishes(
    const Handle(OcctDocument)& theOwner,
    const Handle(XCAFDoc_ShapeTool)& theShapes,
    const TDF_Label& theSource,
    const std::vector<Finish>& theOriginals,
    const TDF_Label& theResult,
    const std::vector<Finish>& theCopies)
{
    if (theShapes.IsNull() || theCopies.size() != theOriginals.size())
        return Standard_False;
    std::vector<OcctPBRMaterialUpdate> updates;
    updates.reserve(theCopies.size());
    for (std::size_t i = 0; i < theCopies.size(); ++i) {
        const auto& finish = theCopies[i];
        const auto face = theShapes->AddSubShape(theResult, finish.face);
        if (face.IsNull() || !XCAFDoc_ShapeTool::GetShape(face).IsEqual(finish.face))
            return Standard_False;
        OcctPBRMaterialUpdate update{face, finish.material};
        if (!finish.material.BaseColorTexture.IsNull()
            && (!theShapes->FindSubShape(theSource, theOriginals[i].face, update.copiedPictureSource)
                || update.copiedPictureSource.IsNull()))
            return Standard_False;
        updates.push_back(update);
    }
    return updates.empty() || theOwner->SaveObjectPBRMaterials(updates);
}

} // namespace core3d
