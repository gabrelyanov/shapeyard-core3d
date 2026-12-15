#import "Core3DNativeExportOperation+Private.h"

#include "../OCCTKit/Core3DSTEPExchangeLock.h"
#include "../OCCTKit/DecalLayerPersistence.hxx"
#include "../OCCTKit/DecalLayerBake.hxx"
#include "../OCCTKit/OcctDocument.h"
#include "../OCCTKit/PatternAllLabelAuthority.hxx"
#include "../OCCTKit/EnclosurePersistence.hxx"
#include "../OCCTKit/MeshSafeTransform.hxx"
#include "../Scene/OcctSceneSnapshotBuilder.hpp"
#import "../Viewport/Core3DSceneSnapshotFactory.hpp"

#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepMesh_Context.hxx>
#include <BRepMesh_FaceDiscret.hxx>
#include <BRepMesh_MeshAlgoFactory.hxx>
#include <BRepMesh_DelaunayBaseMeshAlgo.hxx>
#include <BRepMesh_DelaunayDeflectionControlMeshAlgo.hxx>
#include <BRepMesh_NURBSRangeSplitter.hxx>
#include <Geom_BSplineSurface.hxx>
#include <algorithm>
#ifdef DEBUG
#import "../UI/Core3DViewController.h"
#import "../OCCTKit/GLViewController.h"
#include "../UI/Core3DViewer.h"
#include <zlib.h>
#include "../OCCTKit/NativeOpeningDependentReplay.hxx"
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepTools_ShapeSet.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#endif
#include <BRepTools.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <chrono>
#include <TDF_ChildIterator.hxx>
#include <TDataStd_Real.hxx>
#include <TNaming_NamedShape.hxx>
#include <TNaming_Builder.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Image_Texture.hxx>
#include <Interface_CheckIterator.hxx>
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressScope.hxx>
#include <NCollection_Map.hxx>
#include <OSD_Path.hxx>
#include <Poly_Triangulation.hxx>
#include <gp_Pln.hxx>
#include <Precision.hxx>
#include <Prs3d_Drawer.hxx>
#include <RWMesh_FaceIterator.hxx>
#include <RWObj_CafWriter.hxx>
#include <RWObj_ObjWriterContext.hxx>
#include <RWObj_ObjMaterialMap.hxx>
#include <Message_LazyProgressScope.hxx>
#include <XCAFDoc_VisMaterial.hxx>
#include <RWStl.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <APIHeaderSection_MakeHeader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <StdPrs_ToolTriangulatedShape.hxx>
#include <StepData_ConfParameters.hxx>
#include <StepData_StepModel.hxx>
#include <TDF_Tool.hxx>
#include <TDataStd_Name.hxx>
#include <TColStd_IndexedDataMapOfStringString.hxx>
#include <TDF_LabelSequence.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS.hxx>
#include <UnitsMethods.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_VisMaterialTool.hxx>
#include <Graphic3d_MaterialAspect.hxx>
#include <XCAFPrs.hxx>
#include <XCAFPrs_DocumentExplorer.hxx>
#include <XCAFPrs_IndexedDataMapOfShapeStyle.hxx>
#include <NCollection_DataMap.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <XSControl_WorkSession.hxx>

#include <atomic>
#include <array>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <locale>
#include <unordered_map>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <utility>
#include <vector>
#import <objc/runtime.h>

NSErrorDomain const Core3DNativeExportErrorDomain =
    @"Core3DNativeExportErrorDomain";

namespace core3d::scene {
bool ConsumePrivateExportTextureInstallRefusal(
    std::size_t& decodedBytes,
    std::size_t& decodedLimitBytes) noexcept;
}

namespace {

constexpr std::int64_t kMaximumSTLNodes = 1'500'000;
constexpr std::int64_t kMaximumSTLTriangles = 1'500'000;
constexpr std::uint64_t kMaximumSTLArtifactBytes =
    96ULL * 1024ULL * 1024ULL;
constexpr std::uint64_t kMaximumSTEPArtifactBytes =
    256ULL * 1024ULL * 1024ULL;

// Print sprint (pass 15 Dec 14:00 change B): which triangles of the written STL
// belong to which part, so the app can check each part on its own range.
struct STLPartRange {
    std::string entity;
    std::int64_t first = 0;
    std::int64_t count = 0;
    bool closedInModel = true;
};

struct NativeExportState {
    std::vector<STLPartRange> stlPartRanges;
    std::string snapshotPath;
    std::string snapshotCleanupPath;
    std::string packageRootPath;
    std::string cleanupPath;
    std::string primaryPath;
    ExportType exportType = ExportTypeObj;
    Core3DExportMeshQuality meshQuality = Core3DExportMeshQualityViewport;
    Core3DOBJColorConvention objColorConvention = Core3DOBJColorConventionCurrent;
    core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer sourceScene;
    bool selectedObjectsOnly = false;
    bool usesSelectedRoots = false;
    std::set<std::string> selectedEntityIdentifiers;
    //! Objects' name for a part that has none of its own ("Case 1"), keyed
    //! by entity identifier; OBJ and STEP, set before start (round 3 lamp F10).
    std::unordered_map<std::string, std::string> partNames;
    //! The project's name for the STEP header, printable ASCII; set before
    //! start; empty = "Shapeyard model".
    std::string stepTitle;
    Aspect_TypeOfDeflection deflectionType = Aspect_TOD_RELATIVE;
    Standard_Real deviationCoefficient = 0.001;
    Standard_Real deviationAngle = 20.0 * M_PI / 180.0;
    Standard_Real maximalChordialDeviation = 0.0001;
    std::atomic_bool cancelled{false};
#ifdef DEBUG
    bool debugInitialInteriorControl = false;
    std::atomic_bool debugOmitTextureReferences{false};
    std::atomic_bool debugCorruptSTLTriangleCount{false};
    std::atomic_bool debugCorruptSTEPTerminator{false};
    std::atomic_bool debugExceedSTLResourceLimit{false};
    core3d::scene::DebugPrivateExportDecalFault debugE4Fault =
        core3d::scene::DebugPrivateExportDecalFault::None;
    std::mutex debugE4Mutex;
    core3d::scene::DebugPrivateExportDecalObservation debugE4Observation;
    core3d::decal_layer::bake::publication::DebugCacheInventory
        debugE4CacheBefore;
    core3d::decal_layer::bake::publication::DebugCacheInventory
        debugE4CacheAfter;
    std::uint64_t debugTextureInstallDecodedBytes = 0;
    std::uint64_t debugTextureInstallDecodedLimitBytes = 0;
    std::mutex debugE4PhaseMutex;
    std::condition_variable debugE4PhaseCondition;
    Core3DDebugE4ExportPhase debugE4PausePhase =
        Core3DDebugE4ExportPhaseNone;
    Core3DDebugE4ExportPhase debugE4ReachedPhase =
        Core3DDebugE4ExportPhaseNone;
    bool debugE4PhaseReleased = false;
    Core3DDebugE4PhaseReached debugE4PhaseReached = nil;
#endif
    std::mutex lifecycleMutex;
    bool started = false;
    bool finished = false;
};

struct NativeExportResult {
    core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer scene;
    bool succeeded = false;
    Core3DNativeExportErrorCode errorCode =
        Core3DNativeExportErrorInternalFailure;
    std::string message;
    std::string failureStage;
    std::string failureCause;
    std::uint64_t decodedTextureBytes = 0;
    std::uint64_t decodedTextureLimitBytes = 0;
};

const char* DecalCoverageFailureCause(
    const core3d::decal_layer::bake::Status status) noexcept {
    using Status = core3d::decal_layer::bake::Status;
    switch (status) {
        case Status::Unsupported: return "unsupported";
        case Status::VisibilityInconclusive: return "visibility-inconclusive";
        case Status::Malformed: return "malformed";
        case Status::Stale: return "stale";
        case Status::Budget: return "budget";
        case Status::Baked: return nullptr;
    }
    return nullptr;
}

class NativeExportFailure final : public std::runtime_error {
public:
    NativeExportFailure(
        const Core3DNativeExportErrorCode code,
        const std::string& message)
    : std::runtime_error(message), myCode(code) {
    }

    Core3DNativeExportErrorCode Code() const noexcept {
        return myCode;
    }

private:
    Core3DNativeExportErrorCode myCode;
};

class NativeExportProgress final : public Message_ProgressIndicator {
    DEFINE_STANDARD_RTTI_INLINE(
        NativeExportProgress,
        Message_ProgressIndicator)

public:
    explicit NativeExportProgress(const std::atomic_bool* cancelled)
    : myCancelled(cancelled) {
    }

protected:
    Standard_Boolean UserBreak() override {
        return myCancelled != nullptr
            && myCancelled->load(std::memory_order_acquire)
            ? Standard_True
            : Standard_False;
    }

    void Show(
        const Message_ProgressScope&,
        const Standard_Boolean) override {
    }

private:
    const std::atomic_bool* myCancelled;
};

//! Cone part 1 (CTO 30 Nov 22:08, production pass 1 Dec 01:00): the mesher run
//! of a Fine retry that goes under the 0.01 mm floor breaks at the user's
//! Cancel or when its time is up. BRepMesh asks between faces, so one face
//! already being meshed finishes first.
class NativeExportDeadlineProgress final : public Message_ProgressIndicator {
    DEFINE_STANDARD_RTTI_INLINE(
        NativeExportDeadlineProgress,
        Message_ProgressIndicator)

public:
    NativeExportDeadlineProgress(const std::atomic_bool* cancelled,
                                 std::chrono::steady_clock::time_point deadline)
    : myCancelled(cancelled), myDeadline(deadline) {
    }

    bool TimeIsUp() const { return std::chrono::steady_clock::now() >= myDeadline; }

protected:
    Standard_Boolean UserBreak() override {
        const bool cancelled = myCancelled != nullptr
            && myCancelled->load(std::memory_order_acquire);
        return cancelled || TimeIsUp() ? Standard_True : Standard_False;
    }

    void Show(
        const Message_ProgressScope&,
        const Standard_Boolean) override {
    }

private:
    const std::atomic_bool* myCancelled;
    std::chrono::steady_clock::time_point myDeadline;
};

//! OCCT 7.8 RWMesh_FaceIterator keys a sub-shape colour as
//! subshape.Located(node location). That drops any location a face carries
//! inside its solid, so after Push-pull (whose result faces carry nested
//! locations) a painted face fell back to the object colour in OBJ only.
//! Returns true, with the label's stored shape and styles, when some styled
//! sub-shape carries such a nested location and OCCT's keying would miss it.
bool CollectNestedLocationStyles(const TDF_Label& label,
                                 TopoDS_Shape& shape,
                                 XCAFPrs_IndexedDataMapOfShapeStyle& styles) {
    if (!XCAFDoc_ShapeTool::GetShape(label, shape) || shape.IsNull()) {
        return false;
    }
    XCAFPrs::CollectStyleSettings(label, TopLoc_Location(), styles);
    for (XCAFPrs_IndexedDataMapOfShapeStyle::Iterator it(styles); it.More(); it.Next()) {
        if (!it.Key().Location().IsEqual(shape.Location())) {
            return true;
        }
    }
    return false;
}

//! Tracks exactly the effective textures encountered by OCCT's own OBJ
//! preflight traversal. The base writer calls addFaceInfo() for every nonempty
//! face it will later write, so this expectation cannot be weakened by a
//! texture-copy failure inside RWObj_ObjMaterialMap.
class ValidatedOBJWriter final : public RWObj_CafWriter {
public:
    explicit ValidatedOBJWriter(const std::shared_ptr<NativeExportState>& state)
    : RWObj_CafWriter(TCollection_AsciiString(state->primaryPath.c_str())),
      myConvention(state->objColorConvention), myState(state),
      myPositionsPath(std::filesystem::path(state->snapshotCleanupPath) / "obj-positions.bin"),
      myPositions(myPositionsPath, std::ios::binary | std::ios::trunc) {
        if (!myPositions.is_open()) {
            throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
                "The OBJ position staging file could not be opened.");
        }
        // Export lane rule (17 Nov): OBJ is the document's units with Y up, the
        // axis Blender, Unity and Roblox read, so a part stands as modelled.
        // Shapeyard is Z up: (x, y, z) is written as (x, z, -y). Units are
        // left as they are (no scale); positions, staged doubles and normals convert.
        ChangeCoordinateSystemConverter().SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup);
        ChangeCoordinateSystemConverter().SetOutputCoordinateSystem(RWMesh_CoordinateSystem_Yup);
    }

    // OCCT's context narrows positions to Float and prints six fractional
    // digits. Replace only its v records with the double positions captured
    // in the same face/node order, before the private bundle is published.
    void PreservePositions() {
        myPositions.close();
        if (!myPositions.good()) {
            throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
                "The OBJ positions could not be staged.");
        }
        const auto temporary = myState->primaryPath + ".positions.tmp";
        std::ifstream input(myState->primaryPath, std::ios::binary);
        std::ifstream positions(myPositionsPath, std::ios::binary);
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!input.is_open() || !positions.is_open() || !output.is_open()) {
            throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
                "The OBJ positions could not be retained.");
        }
        output.imbue(std::locale::classic());
        output << std::setprecision(std::numeric_limits<double>::max_digits10);
        std::string line;
        std::size_t lineCount = 0, positionCount = 0;
        const auto renames = MaterialRenames();
        while (std::getline(input, line)) {
            if ((lineCount++ % 256) == 0) {
                CheckPositionCancellation();
            }
            if (line.rfind("usemtl ", 0) == 0 && renames.count(line.substr(7)) != 0) {
                output << "usemtl " << renames.at(line.substr(7)) << '\n';
            } else if (line.rfind("v ", 0) == 0) {
                std::array<double, 3> point;
                if (!positions.read(reinterpret_cast<char*>(point.data()), sizeof(double) * point.size())) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ contains more positions than its source traversal.");
                }
                output << "v " << point[0] << ' ' << point[1] << ' ' << point[2] << '\n';
                ++positionCount;
            } else {
                output << line << '\n';
            }
        }
        output.flush();
        if (!input.eof() || !output.good() || positionCount != myPositionCount
            || positions.peek() != std::char_traits<char>::eof() || positions.bad()) {
            throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                "The OBJ did not retain every source position.");
        }
        input.close();
        positions.close();
        output.close();
        if (!output.good()) {
            throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
                "The OBJ positions could not be written.");
        }
        CheckPositionCancellation();
        std::filesystem::rename(temporary, myState->primaryPath);
    }

    //! Run before Perform: OCCT's preflight sees the location-blind styles,
    //! so a face colour only the nested-location route finds still needs
    //! the material library.
    void PrepareNestedLocationStyles(const Handle(TDocStd_Document)& document,
                                     const TDF_LabelSequence& roots) {
        for (XCAFPrs_DocumentExplorer explorer(document, roots,
                 XCAFPrs_DocumentExplorerFlags_OnlyLeafNodes);
             explorer.More() && !myNestedStylesNeedMaterials; explorer.Next()) {
            TopoDS_Shape shape;
            XCAFPrs_IndexedDataMapOfShapeStyle styles;
            if (!CollectNestedLocationStyles(explorer.Current().RefLabel, shape, styles)) {
                continue;
            }
            for (XCAFPrs_IndexedDataMapOfShapeStyle::Iterator it(styles); it.More(); it.Next()) {
                if (it.Value().IsSetColorSurf() || !it.Value().Material().IsNull()) {
                    myNestedStylesNeedMaterials = true;
                    break;
                }
            }
        }
    }

    //! The name Objects gives an unnamed root part ("Case 1"). Used only
    //! where the part has no name of its own; named parts keep theirs.
    void NameUnnamedPart(const TDF_Label& label, const std::string& name) {
        TCollection_AsciiString entry;
        TDF_Tool::Entry(label, entry);
        myPartNames[entry.ToCString()] = name;
    }

    //! Round 10 R10P-S9: materials BridgeMetalPresetMaterials made for metal
    //! presets. Their Kd stays the sRGB colour OCCT wrote for the preset
    //! before, in every convention but Linear; they only gain Pm and Pr.
    void MarkPresetMaterials(const std::vector<TDF_Label>& labels) {
        myPresetMaterials = labels;
    }

    Standard_Integer ExpectedTextureCount() const {
        return myCreatesMaterialFile ? myTextures.Extent() : 0;
    }

    using PBRScalars = std::array<double, 6>; // RGB, metallic, roughness, PBR flag
    const std::unordered_map<std::string, PBRScalars>& MaterialScalars() const {
        return myMaterialScalars;
    }

    //! CTO 30 Nov 22:08: one material naming rule in all four formats. The
    //! names OCCT chose ("mat_1", "Shapeyard PBR", "Shapeyard PBR_1") become
    //! the FBX names (ModelEditorFBXExporter colourName): "Colour_<sRGB hex>",
    //! "_2", "_3" for a second set of values under the same name. Preset
    //! names BridgeMetalPresetMaterials gave ("Chrome") are kept and reserved
    //! first; its recoloured "Colour_<hex>" names are numbered with the plain
    //! ones in first-seen order, as FBX numbers them. Every name is letters, digits and "_", so no importer
    //! splits a usemtl at a space. Old name -> new name, only for renamed ones.
    std::unordered_map<std::string, std::string> MaterialRenames() const {
        std::set<std::string> used;
        for (const auto& name : myMaterialOrder) {
            if (myMaterialBases.at(name).empty()) {
                used.insert(name);
            }
        }
        std::unordered_map<std::string, std::string> renames;
        for (const auto& name : myMaterialOrder) {
            const std::string& base = myMaterialBases.at(name);
            if (base.empty()) {
                continue;
            }
            std::string candidate = base;
            for (int suffix = 2; !used.insert(candidate).second; ++suffix) {
                candidate = base + "_" + std::to_string(suffix);
            }
            if (candidate != name) {
                renames.emplace(name, candidate);
            }
        }
        return renames;
    }

protected:
    //! Same steps as RWObj_CafWriter::writeShape (OCCT 7.8), but each face's
    //! style is found by IsSame against the shape as stored, the way
    //! XCAFDoc_ShapeTool::FindSubShape (and the screen) finds it. Labels
    //! without nested-location styles keep OCCT's own route unchanged.
    bool writeShape(RWObj_ObjWriterContext& writer,
                    RWObj_ObjMaterialMap& materials,
                    Message_LazyProgressScope& progress,
                    const TDF_Label& label,
                    const TopLoc_Location& parentTrsf,
                    const XCAFPrs_Style& parentStyle,
                    const TCollection_AsciiString& sourceName) override {
        // OCCT writes no g line for a part without a name (a Case, a
        // profile solid), so its faces fell into the previous part's group.
        // Such a part is named the way the FBX writer names it: by the name
        // Objects shows for it ("Case 1") when the editor handed one in.
        const Standard_Integer ordinal = myLeafOrdinal++;
        TCollection_AsciiString name = sourceName;
        name.LeftAdjust();
        name.RightAdjust();
        TCollection_AsciiString entry;
        TDF_Tool::Entry(label, entry);
        const auto objectsName = name.IsEmpty()
            ? myPartNames.find(entry.ToCString()) : myPartNames.end();
        if (objectsName != myPartNames.end()) {
            name = TCollection_AsciiString(objectsName->second.c_str());
        } else if (name.IsEmpty()) {
            char fallback[32];
            std::snprintf(fallback, sizeof(fallback), "Part_%04d", static_cast<int>(ordinal));
            name = TCollection_AsciiString(fallback);
        } else {
            name = sourceName;
        }
        // One "o <part name>" record per part, before its g line(s), on both
        // routes below: Blender 5.3 splits an OBJ by object, so without it
        // every part arrived as one mesh named after the file (19 Nov
        // 139841a6, held until after 5.35 in b9796edb).
        if (!writer.WriteObject(name)) {
            return false;
        }
        TopoDS_Shape shape;
        XCAFPrs_IndexedDataMapOfShapeStyle styles;
        if (!CollectNestedLocationStyles(label, shape, styles)) {
            return RWObj_CafWriter::writeShape(
                writer, materials, progress, label, parentTrsf, parentStyle, name);
        }
        // RWMesh_FaceIterator::dispatchStyles precedence: face styles first,
        // then larger shapes fill only faces still unstyled; unset fields
        // inherit the node style.
        NCollection_DataMap<TopoDS_Shape, XCAFPrs_Style, TopTools_ShapeMapHasher> faceStyles;
        for (int type = TopAbs_FACE; type >= TopAbs_COMPOUND; --type) {
            for (XCAFPrs_IndexedDataMapOfShapeStyle::Iterator it(styles); it.More(); it.Next()) {
                const TopoDS_Shape& key = it.Key();
                if (key.ShapeType() != type) {
                    continue;
                }
                XCAFPrs_Style style = it.Value();
                if (!style.IsSetColorCurv() && parentStyle.IsSetColorCurv()) {
                    style.SetColorCurv(parentStyle.GetColorCurv());
                }
                if (!style.IsSetColorSurf() && parentStyle.IsSetColorSurf()) {
                    style.SetColorSurf(parentStyle.GetColorSurfRGBA());
                }
                if (style.Material().IsNull() && !parentStyle.Material().IsNull()) {
                    style.SetMaterial(parentStyle.Material());
                }
                if (type == TopAbs_FACE) {
                    faceStyles.Bind(key, style);
                    continue;
                }
                for (TopExp_Explorer face(key, TopAbs_FACE); face.More(); face.Next()) {
                    if (!faceStyles.IsBound(face.Current())) {
                        faceStyles.Bind(face.Current(), style);
                    }
                }
            }
        }
        // Walk the stored shape (style keys) and the placed shape (what OCCT
        // writes) together: same topology, same face order as the base.
        TopExp_Explorer stored(shape, TopAbs_FACE);
        TopExp_Explorer placed(shape.Located(parentTrsf), TopAbs_FACE);
        bool toCreateGroup = true;
        for (; stored.More() && placed.More() && !progress.IsAborted();
             stored.Next(), placed.Next()) {
            const XCAFPrs_Style* style = faceStyles.Seek(stored.Current());
            RWMesh_FaceIterator face(placed.Current(), style != nullptr ? *style : parentStyle);
            if (!face.More() || toSkipFaceMesh(face)) {
                continue;
            }
            ++writer.NbFaces;
            const bool hasNormals = face.HasNormals();
            const bool hasTexCoords = face.HasTexCoords();
            if (writer.NbFaces != 1) {
                toCreateGroup = toCreateGroup
                    || hasNormals != writer.HasNormals()
                    || hasTexCoords != writer.HasTexCoords();
            }
            writer.SetNormals(hasNormals);
            writer.SetTexCoords(hasTexCoords);
            if (toCreateGroup && !writer.WriteGroup(name)) {
                return false;
            }
            toCreateGroup = false;
            TCollection_AsciiString materialName;
            if (face.HasFaceColor() || !face.FaceStyle().BaseColorTexture().IsNull()) {
                materialName = materials.AddMaterial(face.FaceStyle());
            }
            if (materialName.IsDifferent(writer.ActiveMaterial())) {
                writer.WriteActiveMaterial(materialName);
            }
            if (!writePositions(writer, progress, face)
                || (writer.HasNormals() && !writeNormals(writer, progress, face))
                || (writer.HasTexCoords() && !writeTextCoords(writer, progress, face))
                || !writeIndices(writer, progress, face)) {
                return false;
            }
            writer.FlushFace(face.NbNodes());
        }
        return true;
    }

    bool writePositions(RWObj_ObjWriterContext& writer,
                        Message_LazyProgressScope& progress,
                        const RWMesh_FaceIterator& face) override {
        // OCCT registers the effective face material before writing positions.
        // Use that exact key; material names cannot be reconstructed from labels.
        const auto& material = face.FaceStyle().Material();
        const bool hasPBR = !material.IsNull() && material->HasPbrMaterial();
        if (!writer.ActiveMaterial().IsEmpty()
            && myMaterialBases.count(writer.ActiveMaterial().ToCString()) == 0) {
            // The FBX name of this material: kept (empty) for a preset the
            // export bridged, else "Colour_" + the sRGB hex of the face's linear
            // colour, rounded as ModelEditorFBXExporter.colourName rounds it.
            const bool bridged = hasPBR && std::any_of(
                myPresetMaterials.begin(), myPresetMaterials.end(),
                [&material](const TDF_Label& label) { return material->Label().IsEqual(label); });
            std::string base;
            if (bridged) {
                // A recoloured preset ("Colour_FF6A6A", or "_2" the bridge
                // added) is numbered in the same first-seen pass as plain
                // colours, as FBX numbers it (CTO read 1 Dec 04:21 item 3);
                // only a true preset name ("Chrome") stays reserved.
                const std::string bridgedName = writer.ActiveMaterial().ToCString();
                if (bridgedName.rfind("Colour_", 0) == 0 && bridgedName.size() >= 13) {
                    base = bridgedName.substr(0, 13);
                }
            } else {
                const Quantity_Color seen = face.HasFaceColor() ? face.FaceColor().GetRGB()
                    : (!material.IsNull() ? material->BaseColor().GetRGB()
                                         : XCAFDoc_VisMaterialCommon().DiffuseColor);
                const auto srgb = [](double value) {
                    const double linear = std::min(std::max(static_cast<double>(static_cast<float>(value)), 0.0), 1.0);
                    const double encoded = linear <= 0.0031308
                        ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
                    return static_cast<int>(std::round(encoded * 255.0));
                };
                char hex[16];
                std::snprintf(hex, sizeof(hex), "%02X%02X%02X",
                    srgb(seen.Red()), srgb(seen.Green()), srgb(seen.Blue()));
                base = std::string("Colour_") + hex;
            }
            if (myMaterialOrder.size() >= 100'000) {
                throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                    "The OBJ material count exceeds the export budget.");
            }
            myMaterialOrder.emplace_back(writer.ActiveMaterial().ToCString());
            myMaterialBases.emplace(writer.ActiveMaterial().ToCString(), base);
        }
        if (!writer.ActiveMaterial().IsEmpty()
            && (hasPBR || myConvention != Core3DOBJColorConventionCurrent)) {
            // Match the writer's effective face color, including occurrence and
            // face overrides, rather than deriving material names from labels.
            Quantity_Color color = face.HasFaceColor() ? face.FaceColor().GetRGB()
                : (!material.IsNull() ? material->BaseColor().GetRGB()
                                     : XCAFDoc_VisMaterialCommon().DiffuseColor);
            double r = color.Red(), g = color.Green(), b = color.Blue();
            const bool presetMetal = hasPBR && std::any_of(
                myPresetMaterials.begin(), myPresetMaterials.end(),
                [&material](const TDF_Label& label) { return material->Label().IsEqual(label); });
            if (myConvention == Core3DOBJColorConventionEncoded
                || (presetMetal && myConvention == Core3DOBJColorConventionCurrent)) {
                color.Values(r, g, b, Quantity_TOC_sRGB);
            }
            const PBRScalars values{r, g, b,
                hasPBR ? material->PbrMaterial().Metallic : 0.0,
                hasPBR ? material->PbrMaterial().Roughness : 0.0,
                hasPBR ? 1.0 : 0.0};
            for (double value : values) {
                if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "An OBJ PBR material has invalid scalar values.");
                }
            }
            const std::string name(writer.ActiveMaterial().ToCString());
            const auto found = myMaterialScalars.find(name);
            if (found != myMaterialScalars.end() && found->second != values) {
                throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                    "An OBJ material name identifies conflicting PBR values.");
            }
            if (found == myMaterialScalars.end()) {
                if (myMaterialScalars.size() >= 100'000) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ material count exceeds the export budget.");
                }
                myMaterialScalars.emplace(name, values);
            }
        }
        // Capture placed, converted doubles before the base writer narrows
        // them. Stream into this operation's snapshot directory so memory does
        // not grow with mesh size and no scratch file enters the shared ZIP.
        for (Standard_Integer node = face.NodeLower(); node <= face.NodeUpper(); ++node) {
            if ((myPositionCount % 1024) == 0) {
                CheckPositionCancellation();
            }
            gp_XYZ point = face.NodeTransformed(node).XYZ();
            CoordinateSystemConverter().TransformPosition(point);
            const std::array<double, 3> values{point.X(), point.Y(), point.Z()};
            for (double value : values) {
                if (!std::isfinite(value)) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "An OBJ source position is nonfinite.");
                }
            }
            myPositions.write(reinterpret_cast<const char*>(values.data()), sizeof(double) * values.size());
            if (!myPositions.good()) {
                throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
                    "The OBJ positions could not be staged.");
            }
            ++myPositionCount;
        }
        return RWObj_CafWriter::writePositions(writer, progress, face);
    }

    // CTO 29 Nov 21:20 (fix list A7): a face with a picture gets its texture coordinates fitted to 0..1
    // over that face, as the editor shows it (one picture per face), instead of the surface's millimetres
    // (the picture repeated about 16 x 10 times in Godot). Faces without a picture are written as before.
    bool writeTextCoords(RWObj_ObjWriterContext& writer,
                         Message_LazyProgressScope& progress,
                         const RWMesh_FaceIterator& face) override {
        // An imported triangle mesh (a face with no surface) keeps the coordinates its file brought.
        TopLoc_Location surfaceLocation;
        if (face.FaceStyle().BaseColorTexture().IsNull()
            || BRep_Tool::Surface(face.Face(), surfaceLocation).IsNull()) {
            return RWObj_CafWriter::writeTextCoords(writer, progress, face);
        }
        double u0 = std::numeric_limits<double>::infinity(), v0 = u0, u1 = -u0, v1 = -u0;
        for (Standard_Integer node = face.NodeLower(); node <= face.NodeUpper(); ++node) {
            const gp_Pnt2d uv = face.NodeTexCoord(node);
            if (!std::isfinite(uv.X()) || !std::isfinite(uv.Y())) continue;
            u0 = std::min(u0, uv.X()); u1 = std::max(u1, uv.X());
            v0 = std::min(v0, uv.Y()); v1 = std::max(v1, uv.Y());
        }
        // CTO 30 Nov 08:13 (4): only a face whose coordinates lie outside 0..1 (0.001 of slack) is fitted; one
        // already inside is written as it is. Known gap: a pictured face smaller than 1 mm stays unfitted.
        const bool inside = u0 >= -0.001 && v0 >= -0.001 && u1 <= 1.001 && v1 <= 1.001;
        const double du = u1 - u0, dv = v1 - v0;
        const bool fitsU = !inside && std::isfinite(du) && du > 0.0;
        const bool fitsV = !inside && std::isfinite(dv) && dv > 0.0;
        for (Standard_Integer node = face.NodeLower(); node <= face.NodeUpper() && progress.More();
             ++node, progress.Next()) {
            const gp_Pnt2d uv = face.NodeTexCoord(node);
            const double u = fitsU ? (uv.X() - u0) / du : uv.X();
            const double v = fitsV ? (uv.Y() - v0) / dv : uv.Y();
            if (!writer.WriteTexCoord(Graphic3d_Vec2(static_cast<float>(u), static_cast<float>(v)))) {
                return false;
            }
        }
        return true;
    }

protected:
    void addFaceInfo(
        const RWMesh_FaceIterator& face,
        Standard_Integer& nodeCount,
        Standard_Integer& elementCount,
        Standard_Real& progressSteps,
        Standard_Boolean& createsMaterialFile) override {
        const Handle(Image_Texture)& texture =
            face.FaceStyle().BaseColorTexture();
        if (!texture.IsNull()) {
            myTextures.Add(texture);
        }
        RWObj_CafWriter::addFaceInfo(
            face,
            nodeCount,
            elementCount,
            progressSteps,
            createsMaterialFile);
        if (myNestedStylesNeedMaterials) {
            createsMaterialFile = Standard_True;
        }
        myCreatesMaterialFile = createsMaterialFile;
    }

private:
    void CheckPositionCancellation() const {
        if (myState->cancelled.load(std::memory_order_acquire)) {
            throw NativeExportFailure(Core3DNativeExportErrorCancelled,
                "OBJ export was cancelled while retaining its positions.");
        }
    }

    Core3DOBJColorConvention myConvention;
    std::vector<TDF_Label> myPresetMaterials;
    std::shared_ptr<NativeExportState> myState;
    std::filesystem::path myPositionsPath;
    std::ofstream myPositions;
    std::size_t myPositionCount = 0;
    std::unordered_map<std::string, PBRScalars> myMaterialScalars;
    std::vector<std::string> myMaterialOrder;
    std::unordered_map<std::string, std::string> myMaterialBases;
    NCollection_Map<Handle(Image_Texture)> myTextures;
    Standard_Boolean myCreatesMaterialFile = Standard_False;
    bool myNestedStylesNeedMaterials = false;
    Standard_Integer myLeafOrdinal = 0;
    std::unordered_map<std::string, std::string> myPartNames;
};

//! Rewrite only writer-owned coefficients under the captured convention.
//! Current retains legacy common coefficients. Texture references, opacity and
//! non-color scalar values remain intact; explicit modes express opacity as d.
void PreserveOBJMaterialScalars(
    const std::shared_ptr<NativeExportState>& state,
    const ValidatedOBJWriter& writer) {
    const auto& materials = writer.MaterialScalars();
    if (materials.empty()) {
        return;
    }
    auto path = std::filesystem::path(state->primaryPath);
    path.replace_extension(".mtl");
    if (!std::filesystem::is_regular_file(std::filesystem::symlink_status(path))
        || std::filesystem::file_size(path) > 32ULL * 1024ULL * 1024ULL) {
        throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
            "The OBJ material library is missing or exceeds the export budget.");
    }
    const auto temporary = path.string() + ".pbr.tmp";
    std::ifstream input(path, std::ios::binary);
    std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    output.imbue(std::locale::classic());
    output << std::setprecision(9);
    std::set<std::string> sections, colors;
    std::string line, active;
    std::size_t lineNumber = 0;
    while (std::getline(input, line)) {
        if ((++lineNumber % 256) == 0
            && state->cancelled.load(std::memory_order_acquire)) {
            throw NativeExportFailure(Core3DNativeExportErrorCancelled,
                "OBJ export was cancelled while retaining its materials.");
        }
        if (line.rfind("newmtl ", 0) == 0) {
            active = line.substr(7);
            output << line << '\n';
            const auto found = materials.find(active);
            if (found != materials.end()) {
                if (!sections.insert(active).second) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ material library repeats a PBR section.");
                }
                if (found->second[5] == 1.0) {
                    output << "Pm " << found->second[3] << '\n'
                           << "Pr " << found->second[4] << '\n';
                }
            }
        } else if (line.rfind("Kd ", 0) == 0 && materials.count(active) != 0) {
            if (!colors.insert(active).second) {
                throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                    "The OBJ material library repeats a PBR base color.");
            }
            const auto& values = materials.at(active);
            output << "Kd " << values[0] << ' ' << values[1] << ' ' << values[2] << '\n';
        } else if (state->objColorConvention != Core3DOBJColorConventionCurrent
                   && materials.count(active) != 0 && line.rfind("Tr ", 0) == 0) {
            // Preserve opacity using the widely consumed dissolve directive.
            // Blender ignores OCCT's Tr spelling. Current keeps legacy bytes;
            // explicit modes emit only d so consumers cannot apply both.
            std::istringstream values(line.substr(3));
            values.imbue(std::locale::classic());
            double transparency;
            if (!(values >> transparency) || !(values >> std::ws).eof()
                || !std::isfinite(transparency) || transparency < 0.0 || transparency > 1.0) {
                throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                    "An OBJ material opacity is malformed.");
            }
            output << "d " << (1.0 - transparency) << '\n';
        } else if (state->objColorConvention == Core3DOBJColorConventionLinear
                   && materials.count(active) != 0
                   && (line.rfind("Ka ", 0) == 0 || line.rfind("Ks ", 0) == 0)) {
            // OCCT emits these common fallback coefficients as sRGB. Convert
            // color values only: Ns, Tr, Pm, Pr and encoded images are scalars/data.
            std::istringstream values(line.substr(3));
            values.imbue(std::locale::classic());
            double rgb[3];
            if (!(values >> rgb[0] >> rgb[1] >> rgb[2]) || !(values >> std::ws).eof()) {
                throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                    "An OBJ material color is malformed.");
            }
            output << line.substr(0, 3);
            for (int channel = 0; channel < 3; ++channel) {
                const double value = rgb[channel];
                if (!std::isfinite(value) || value < 0.0 || value > 1.0) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
                        "An OBJ material color is outside its supported range.");
                }
                output << (channel == 0 ? "" : " ")
                       << (value <= 0.04045 ? value / 12.92 : std::pow((value + 0.055) / 1.055, 2.4));
            }
            output << '\n';
        } else {
            output << line << '\n';
        }
    }
    output.flush();
    if (!input.eof() || !output.good()
        || sections.size() != materials.size() || colors != sections) {
        throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
            "The OBJ material library could not retain every PBR material.");
    }
    output.close();
    input.close();
    if (!output.good()) {
        throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
            "The OBJ material library could not be written.");
    }
    // Both files belong to this private operation. Publish the complete MTL
    // before package validation; any error discards the whole private export.
    std::filesystem::rename(temporary, path);
}

//! The newmtl half of ValidatedOBJWriter::MaterialRenames (the usemtl half
//! is in PreservePositions): run last, after the PBR rows were keyed by the
//! writer's own names. The MTL is small and private to this operation.
void RenameOBJMaterialSections(
    const std::shared_ptr<NativeExportState>& state,
    const ValidatedOBJWriter& writer) {
    const auto renames = writer.MaterialRenames();
    if (renames.empty()) {
        return;
    }
    auto path = std::filesystem::path(state->primaryPath);
    path.replace_extension(".mtl");
    const auto temporary = path.string() + ".names.tmp";
    std::ifstream input(path, std::ios::binary);
    std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
    if (!input.is_open() || !output.is_open()) {
        throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
            "The OBJ material names could not be written.");
    }
    std::string line;
    std::size_t renamed = 0;
    while (std::getline(input, line)) {
        const auto found = line.rfind("newmtl ", 0) == 0
            ? renames.find(line.substr(7)) : renames.end();
        if (found != renames.end()) {
            output << "newmtl " << found->second << '\n';
            ++renamed;
        } else {
            output << line << '\n';
        }
    }
    output.flush();
    if (!input.eof() || !output.good() || renamed != renames.size()) {
        throw NativeExportFailure(Core3DNativeExportErrorInvalidArtifact,
            "The OBJ material library could not take every material name.");
    }
    input.close();
    output.close();
    if (!output.good()) {
        throw NativeExportFailure(Core3DNativeExportErrorWriterFailed,
            "The OBJ material names could not be written.");
    }
    if (state->cancelled.load(std::memory_order_acquire)) {
        throw NativeExportFailure(Core3DNativeExportErrorCancelled,
            "OBJ export was cancelled while naming its materials.");
    }
    std::filesystem::rename(temporary, path);
}

#ifdef DEBUG
std::mutex gDebugWorkerPauseMutex;
std::condition_variable gDebugWorkerPauseCondition;
bool gDebugWorkerPaused = false;

NSString *DebugE4String(const std::string& value) {
    NSString *result = [[NSString alloc]
        initWithBytes:value.data()
        length:value.size()
        encoding:NSUTF8StringEncoding];
    return result ?: @"";
}

NSArray<NSString *> *DebugE4Strings(
    const std::vector<std::string>& values) {
    NSMutableArray<NSString *> *result =
        [NSMutableArray arrayWithCapacity:values.size()];
    for (const std::string& value : values)
        [result addObject:DebugE4String(value)];
    return result;
}

NSArray<NSNumber *> *DebugE4Numbers(
    const std::vector<std::uint64_t>& values) {
    NSMutableArray<NSNumber *> *result =
        [NSMutableArray arrayWithCapacity:values.size()];
    for (const std::uint64_t value : values) [result addObject:@(value)];
    return result;
}

NSArray<NSData *> *DebugE4ByteVectors(
    const std::vector<std::vector<std::uint8_t>>& values) {
    NSMutableArray<NSData *> *result =
        [NSMutableArray arrayWithCapacity:values.size()];
    for (const auto& value : values)
        [result addObject:[NSData dataWithBytes:value.data()
            length:value.size()]];
    return result;
}

NSDictionary<NSString *, id> *DebugE4CacheDictionary(
    const core3d::decal_layer::bake::publication::DebugCacheInventory& value) {
    return @{
        @"keys": DebugE4Strings(value.keys),
        @"entryCount": @(value.keys.size()),
        @"residentBytes": @(value.residentBytes),
    };
}

NSDictionary<NSString *, id> *DebugE4ObservationDictionary(
    const core3d::scene::DebugPrivateExportDecalObservation& value,
    const core3d::decal_layer::bake::publication::DebugCacheInventory& before,
    const core3d::decal_layer::bake::publication::DebugCacheInventory& after,
    const std::uint64_t textureInstallDecodedBytes,
    const std::uint64_t textureInstallDecodedLimitBytes) {
    NSMutableArray<NSDictionary<NSString *, id> *> *mapping =
        [NSMutableArray arrayWithCapacity:value.correspondence.size()];
    for (const auto& item : value.correspondence) {
        [mapping addObject:@{
            @"ownerDefinitionIdentifier":
                DebugE4String(item.ownerDefinitionIdentifier),
            @"originalFaceIndex": @(item.originalFaceIndex),
            @"disposableFaceIndex": @(item.disposableFaceIndex),
            @"emittedPrimitiveIndex": @(item.emittedPrimitiveIndex),
            @"materialIndex": @(item.materialIndex),
        }];
    }
    NSMutableDictionary<NSString *, NSNumber *> *roleBytes =
        [NSMutableDictionary dictionaryWithCapacity:value.outputRoles.size()];
    if (value.outputRoles.size() == value.outputRoleBytes.size()) {
        for (std::size_t index = 0; index < value.outputRoles.size(); ++index) {
            roleBytes[DebugE4String(value.outputRoles[index])] =
                @(value.outputRoleBytes[index]);
        }
    }
    return @{
        @"ownerCount": @(value.ownerCount),
        @"requiredReceiverCount": @(value.requiredReceiverCount),
        @"producedReceiverCount": @(value.producedReceiverCount),
        @"savedTriangleCount": @(value.savedTriangleCount),
        @"savedCornerCount": @(value.savedCornerCount),
        @"finalTriangleCount": @(value.finalTriangleCount),
        @"finalCornerCount": @(value.finalCornerCount),
        @"operationWork": @(value.operationWork),
        @"operationResidentBytes": @(value.operationResidentBytes),
        @"aggregateBeforeBytes": @(value.aggregateBeforeBytes),
        @"aggregatePressureBytes": @(value.aggregatePressureBytes),
        @"aggregateChargedBytes": @(value.aggregateChargedBytes),
        @"aggregateLimitBytes": @(value.aggregateLimitBytes),
        @"aggregateRetainedBytes": @(value.aggregateRetainedBytes),
        @"aggregatePeakBytes": @(value.aggregatePeakBytes),
        @"aggregateDeniedRequestBytes": @(
            value.aggregateDeniedRequestBytes),
        @"aggregateDeniedAvailableBytes": @(
            value.aggregateDeniedAvailableBytes),
        @"allocationsAfterAggregateDenial": @(
            value.allocationsAfterAggregateDenial),
        @"aggregateFirstDenialSite": DebugE4String(
            value.aggregateFirstDenialSite),
        @"aggregateFirstDenialReason": DebugE4String(
            value.aggregateFirstDenialReason),
        @"terminalSettlementObserved": @(value.terminalSettlementObserved),
        @"terminalResidentBytes": @(value.terminalResidentBytes),
        @"terminalDestructionCount": @(value.terminalDestructionCount),
        @"terminalDestroyedBytes": @(value.terminalDestroyedBytes),
        @"terminalSettlementOverflow": @(value.terminalSettlementOverflow),
        @"terminalFirstFailureSite": DebugE4String(
            value.terminalFirstFailureSite),
        @"canonicalReadDigests":
            DebugE4Strings(value.canonicalReadDigests),
        @"sourceReadDigests": DebugE4Strings(value.sourceReadDigests),
        @"occluderDigest": DebugE4String(value.occluderDigest),
        @"correspondence": mapping,
        @"inputKeys": DebugE4Strings(value.inputKeys),
        @"bakeSeals": DebugE4Strings(value.bakeSeals),
        @"outputRoleBytes": roleBytes,
        @"rawEvidenceCanonicalBindingBytes":
            DebugE4ByteVectors(value.rawEvidenceCanonicalBindingBytes),
        @"savedMemberDefinitions":
            DebugE4Strings(value.savedMemberDefinitions),
        @"savedMemberOwners": DebugE4Strings(value.savedMemberOwners),
        @"savedSourceOwners": DebugE4Strings(value.savedSourceOwners),
        @"savedSourceResources": DebugE4Strings(value.savedSourceResources),
        @"savedSourceMemberIndices":
            DebugE4Numbers(value.savedSourceMemberIndices),
        @"savedSourceFaceIndices":
            DebugE4Numbers(value.savedSourceFaceIndices),
        @"savedSourceOrigins": DebugE4Numbers(value.savedSourceOrigins),
        @"savedCanonicalLengths":
            DebugE4Numbers(value.savedCanonicalLengths),
        @"savedGroupLayoutRecordState":
            DebugE4String(value.savedGroupLayoutRecordState),
        @"savedGroupLayoutRecordReason":
            DebugE4String(value.savedGroupLayoutRecordReason),
        @"savedGroupLayoutMemberDefinitions":
            DebugE4Strings(value.savedGroupLayoutMemberDefinitions),
        @"savedGroupLayoutAssignmentCornerCounts":
            DebugE4Numbers(value.savedGroupLayoutAssignmentCornerCounts),
        @"savedGroupLayoutMemberCount": @(value.savedGroupLayoutMemberCount),
        @"savedGroupLayoutAssignmentCount":
            @(value.savedGroupLayoutAssignmentCount),
        @"savedGroupLayoutResolution": @(value.savedGroupLayoutResolution),
        @"savedGroupLayoutGutter": @(value.savedGroupLayoutGutter),
        @"savedGroupLayoutChartCount": @(value.savedGroupLayoutChartCount),
        @"savedGroupLayoutNanoseconds": @(value.savedGroupLayoutNanoseconds),
        @"savedGroupLayoutPreparationNanoseconds":
            @(value.savedGroupLayoutPreparationNanoseconds),
        @"savedGroupLayoutRetainedBytes": @(value.savedGroupLayoutRetainedBytes),
        @"savedGroupLayoutOperationBytes": @(value.savedGroupLayoutOperationBytes),
        @"savedGroupLayoutStoragePeakBytes":
            DebugE4Numbers(value.savedGroupLayoutStoragePeakBytes),
        @"savedGroupLayoutStorageLimitBytes":
            DebugE4Numbers(value.savedGroupLayoutStorageLimitBytes),
        @"savedGroupLayoutBakeJobsUnsealed":
            @(value.savedGroupLayoutBakeJobsUnsealed),
        @"savedGroupCount": @(value.savedGroupCount),
        @"savedMemberCount": @(value.savedMemberCount),
        @"savedSourceCount": @(value.savedSourceCount),
        @"savedRawSlotCount": @(value.savedRawSlotCount),
        @"savedMeasuredCopyCount": @(value.savedMeasuredCopyCount),
        @"savedCorrespondenceCount": @(value.savedCorrespondenceCount),
        @"savedOriginalOnlyCount": @(value.savedOriginalOnlyCount),
        @"savedNonMemberCount": @(value.savedNonMemberCount),
        @"savedSelectedMemberCount": @(value.savedSelectedMemberCount),
        @"savedAtlasReadEntries": @(value.savedAtlasReadEntries),
        @"savedReceiverMeasuredCopyCount":
            @(value.savedReceiverMeasuredCopyCount),
        @"savedBorrowedOwnerCount": @(value.savedBorrowedOwnerCount),
        @"savedBorrowedReceiverCount":
            @(value.savedBorrowedReceiverCount),
        @"savedBorrowedReceiverCopyMatches":
            @(value.savedBorrowedReceiverCopyMatches),
        @"captureRefusalCause": DebugE4String(value.captureRefusalCause),
        @"captureRefusalBoundary": DebugE4String(value.captureRefusalBoundary),
        @"captureRefusalField": DebugE4String(value.captureRefusalField),
        @"layoutResolution": @(value.layoutResolution),
        @"layoutChartCount": @(value.layoutChartCount),
        @"failureStage": DebugE4String(value.failureStage),
        @"textureInstallDecodedBytes": @(textureInstallDecodedBytes),
        @"textureInstallDecodedLimitBytes": @(
            textureInstallDecodedLimitBytes),
        @"captureReached": @(value.captureReached),
        @"finalProductionReached": @(value.finalProductionReached),
        @"publicationReached": @(value.publicationReached),
        @"finalizationReached": @(value.finalizationReached),
        @"capturePauseReached": @(value.capturePauseReached),
        @"finalizationPauseReached": @(value.finalizationPauseReached),
        @"aggregatePressureInjected": @(value.aggregatePressureInjected),
        @"complete": @(value.complete),
        @"workerReturned": @(value.workerReturned),
        @"privateFilesClean": @(value.privateFilesClean),
        @"returnedScene": @(value.returnedScene),
        @"savedMeasuredStageComplete": @(value.savedMeasuredStageComplete),
        @"savedReceiverExpectationEmpty":
            @(value.savedReceiverExpectationEmpty),
        @"savedDetachedIdentitiesDistinct": @(
            value.savedDetachedIdentitiesDistinct),
        @"savedArtifactPresent": @(value.savedArtifactPresent),
        @"cacheBefore": DebugE4CacheDictionary(before),
        @"cacheAfter": DebugE4CacheDictionary(after),
    };
}

void WaitForDebugWorkerBarrier(
    const std::shared_ptr<NativeExportState>& state) {
    std::unique_lock<std::mutex> lock(gDebugWorkerPauseMutex);
    gDebugWorkerPauseCondition.wait(lock, [&] {
        return !gDebugWorkerPaused
            || state->cancelled.load(std::memory_order_acquire);
    });
}

void ReachDebugE4Phase(
    const std::shared_ptr<NativeExportState>& state,
    const core3d::scene::DebugPrivateExportPhase phase) {
    const Core3DDebugE4ExportPhase requested = phase
            == core3d::scene::DebugPrivateExportPhase::Capture
        ? Core3DDebugE4ExportPhaseCapture
        : Core3DDebugE4ExportPhaseFinalization;
    Core3DDebugE4PhaseReached reached = nil;
    {
        std::lock_guard<std::mutex> lock(state->debugE4PhaseMutex);
        if (state->debugE4PausePhase != requested) return;
        state->debugE4ReachedPhase = requested;
        reached = [state->debugE4PhaseReached copy];
    }
    if (reached) dispatch_async(dispatch_get_main_queue(), reached);
    std::unique_lock<std::mutex> lock(state->debugE4PhaseMutex);
    state->debugE4PhaseCondition.wait(lock, [&] {
        return state->debugE4PhaseReleased
            || state->cancelled.load(std::memory_order_acquire);
    });
}
#else
void WaitForDebugWorkerBarrier(
    const std::shared_ptr<NativeExportState>&) {
}
#endif

dispatch_queue_t NativeExportQueue() {
    static dispatch_queue_t queue;
    static dispatch_once_t onceToken;
    dispatch_once(&onceToken, ^{
        dispatch_queue_attr_t attributes =
            dispatch_queue_attr_make_with_qos_class(
                DISPATCH_QUEUE_SERIAL,
                QOS_CLASS_USER_INITIATED,
                0);
        queue = dispatch_queue_create(
            "com.shapeyard.core3d.native-export",
            attributes);
    });
    return queue;
}

void RemoveTreeNoThrow(const std::string& path) noexcept {
    if (path.empty()) {
        return;
    }
    std::error_code error;
    std::filesystem::remove_all(std::filesystem::path(path), error);
}

bool IsNonemptyRegularFile(const std::string& path) {
    struct stat info = {};
    return !path.empty()
        && ::stat(path.c_str(), &info) == 0
        && S_ISREG(info.st_mode)
        && info.st_size > 0;
}

std::string TrimASCIIWhitespace(const std::string& value) {
    const std::string whitespace = " \t\r\n";
    const std::size_t first = value.find_first_not_of(whitespace);
    if (first == std::string::npos) {
        return {};
    }
    const std::size_t last = value.find_last_not_of(whitespace);
    std::string trimmed = value.substr(first, last - first + 1);
    if (trimmed.size() >= 2
        && ((trimmed.front() == '"' && trimmed.back() == '"')
            || (trimmed.front() == '\'' && trimmed.back() == '\''))) {
        trimmed = trimmed.substr(1, trimmed.size() - 2);
    }
    return trimmed;
}

std::optional<std::string> DirectiveValue(
    const std::string& line,
    const std::string& directive) {
    if (line.size() <= directive.size()
        || line.compare(0, directive.size(), directive) != 0
        || (line[directive.size()] != ' '
            && line[directive.size()] != '\t')) {
        return std::nullopt;
    }
    return TrimASCIIWhitespace(line.substr(directive.size() + 1));
}

bool ResolveSafeArtifactReference(
    const std::filesystem::path& packageRoot,
    const std::filesystem::path& baseDirectory,
    const std::string& reference,
    std::filesystem::path& resolved) {
    if (reference.empty()) {
        return false;
    }
    const std::filesystem::path relative(reference);
    if (relative.is_absolute() || relative.has_root_name()) {
        return false;
    }
    for (const std::filesystem::path& component : relative) {
        if (component == "..") {
            return false;
        }
    }
    const std::filesystem::path normalizedRoot =
        packageRoot.lexically_normal();
    resolved = (baseDirectory / relative).lexically_normal();
    auto rootIterator = normalizedRoot.begin();
    auto resolvedIterator = resolved.begin();
    for (; rootIterator != normalizedRoot.end();
         ++rootIterator, ++resolvedIterator) {
        if (resolvedIterator == resolved.end()
            || *rootIterator != *resolvedIterator) {
            return false;
        }
    }
    return IsNonemptyRegularFile(resolved.string());
}

void ThrowIfCancelled(const std::shared_ptr<NativeExportState>& state) {
    if (state->cancelled.load(std::memory_order_acquire)) {
        throw NativeExportFailure(
            Core3DNativeExportErrorCancelled,
            "The native export was cancelled.");
    }
}

#ifdef DEBUG
bool OmitTextureReferencesForDebug(
    const std::shared_ptr<NativeExportState>& state) {
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(
             std::filesystem::path(state->packageRootPath),
             std::filesystem::directory_options::skip_permission_denied,
             error), end;
         !error && iterator != end;
         iterator.increment(error)) {
        if (!iterator->is_regular_file(error) || error
            || iterator->path().extension() != ".mtl") {
            if (error) {
                return false;
            }
            continue;
        }
        std::ifstream input(iterator->path());
        if (!input.is_open()) {
            return false;
        }
        std::vector<std::string> retainedLines;
        std::string line;
        while (std::getline(input, line)) {
            if (!DirectiveValue(line, "map_Kd").has_value()) {
                retainedLines.push_back(line);
            }
        }
        if (input.bad()) {
            return false;
        }
        input.close();
        std::ofstream output(iterator->path(), std::ios::trunc);
        if (!output.is_open()) {
            return false;
        }
        for (const std::string& retainedLine : retainedLines) {
            output << retainedLine << '\n';
        }
        if (!output.good()) {
            return false;
        }
    }
    return !error;
}
#endif

bool PlaceOBJMaterialLibraryReferenceFirst(
    const std::shared_ptr<NativeExportState>& state) {
    ThrowIfCancelled(state);
    const std::string directive = "mtllib model.mtl\n";
    std::ifstream input(state->primaryPath, std::ios::binary);
    if (!input.is_open()) {
        return false;
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    if (input.bad() || !buffer.good()) {
        return false;
    }
    std::string contents = buffer.str();
    if (contents.rfind(directive, 0) == 0) {
        return true;
    }
    const std::size_t position = contents.find(directive);
    if (position == std::string::npos
        || (position > 0 && contents[position - 1] != '\n')
        || contents.find(directive, position + directive.size())
            != std::string::npos) {
        return false;
    }
    contents.erase(position, directive.size());

    const std::filesystem::path temporaryPath =
        state->primaryPath + ".material-order.tmp";
    std::ofstream output(
        temporaryPath, std::ios::binary | std::ios::trunc);
    if (!output.is_open()) {
        return false;
    }
    output << directive << contents;
    output.flush();
    if (!output.good()) {
        return false;
    }
    output.close();
    input.close();
    ThrowIfCancelled(state);
    std::error_code error;
    std::filesystem::rename(temporaryPath, state->primaryPath, error);
    return !error;
}

bool EnsureOBJMaterialLibrary(
    const std::shared_ptr<NativeExportState>& state) {
    ThrowIfCancelled(state);
    const std::filesystem::path objectPath(state->primaryPath);
    const std::filesystem::path materialPath =
        std::filesystem::path(state->packageRootPath) / "model.mtl";
    std::error_code error;
    const bool materialExists = std::filesystem::exists(materialPath, error);
    if (error) {
        return false;
    }
    if (materialExists) {
        if (!IsNonemptyRegularFile(materialPath.string())) {
            return false;
        }
    } else {
        std::ofstream materialFile(
            materialPath, std::ios::binary | std::ios::trunc);
        if (!materialFile.is_open()) {
            return false;
        }
        materialFile << "# Shapeyard OBJ material library\n";
        if (!materialFile.good()) {
            return false;
        }
    }

    std::ifstream objectFile(objectPath, std::ios::binary);
    if (!objectFile.is_open()) {
        return false;
    }
    bool referencesRequiredLibrary = false;
    std::string line;
    while (std::getline(objectFile, line)) {
        ThrowIfCancelled(state);
        const std::optional<std::string> reference =
            DirectiveValue(line, "mtllib");
        if (reference.has_value() && *reference == "model.mtl") {
            referencesRequiredLibrary = true;
        }
    }
    if (objectFile.bad()) {
        return false;
    }
    if (referencesRequiredLibrary) {
        return true;
    }

    ThrowIfCancelled(state);
    objectFile.clear();
    objectFile.seekg(0, std::ios::beg);
    if (!objectFile.good()) {
        return false;
    }
    const std::filesystem::path temporaryPath =
        objectPath.string() + ".material.tmp";
    std::ofstream output(
        temporaryPath, std::ios::binary | std::ios::trunc);
    if (!output.is_open()) {
        return false;
    }
    output << "mtllib model.mtl\n" << objectFile.rdbuf();
    if (!output.good()) {
        return false;
    }
    output.close();
    objectFile.close();
    ThrowIfCancelled(state);
    std::filesystem::rename(temporaryPath, objectPath, error);
    if (error) {
        std::filesystem::remove(temporaryPath, error);
        return false;
    }
    return true;
}

bool ValidateOBJArtifact(
    const std::shared_ptr<NativeExportState>& state,
    const Standard_Integer expectedTextureCount) {
    ThrowIfCancelled(state);
    if (!IsNonemptyRegularFile(state->primaryPath)) {
        return false;
    }
    const std::filesystem::path packageRoot(state->packageRootPath);
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(
             packageRoot,
             std::filesystem::directory_options::skip_permission_denied,
             error), end;
         !error && iterator != end;
         iterator.increment(error)) {
        ThrowIfCancelled(state);
        const std::filesystem::file_status status =
            iterator->symlink_status(error);
        if (error || std::filesystem::is_symlink(status)) {
            return false;
        }
        if (std::filesystem::is_regular_file(status)
            && !IsNonemptyRegularFile(iterator->path().string())) {
            return false;
        }
        if (!std::filesystem::is_directory(status)
            && !std::filesystem::is_regular_file(status)) {
            return false;
        }
    }
    if (error) {
        return false;
    }

    std::ifstream objectFile(state->primaryPath);
    if (!objectFile.is_open()) {
        return false;
    }
    std::set<std::filesystem::path> materialFiles;
    std::string line;
    while (std::getline(objectFile, line)) {
        ThrowIfCancelled(state);
        const std::optional<std::string> materialReference =
            DirectiveValue(line, "mtllib");
        if (!materialReference.has_value()) {
            continue;
        }
        std::filesystem::path materialPath;
        if (!ResolveSafeArtifactReference(
                packageRoot,
                std::filesystem::path(state->primaryPath).parent_path(),
                *materialReference,
                materialPath)) {
            return false;
        }
        materialFiles.insert(materialPath.lexically_normal());
    }
    if (objectFile.bad()) {
        return false;
    }
    const std::filesystem::path requiredMaterialPath =
        (packageRoot / "model.mtl").lexically_normal();
    if (materialFiles.count(requiredMaterialPath) != 1) {
        return false;
    }

    std::set<std::filesystem::path> textureFiles;
    for (const auto& materialPath : materialFiles) {
        ThrowIfCancelled(state);
        std::ifstream materialFile(materialPath);
        if (!materialFile.is_open()) {
            return false;
        }
        while (std::getline(materialFile, line)) {
            ThrowIfCancelled(state);
            const std::optional<std::string> textureReference =
                DirectiveValue(line, "map_Kd");
            if (!textureReference.has_value()) {
                continue;
            }
            std::filesystem::path texturePath;
            if (!ResolveSafeArtifactReference(
                    packageRoot,
                    materialPath.parent_path(),
                    *textureReference,
                    texturePath)) {
                return false;
            }
            textureFiles.insert(texturePath);
        }
        if (materialFile.bad()) {
            return false;
        }
    }
    return expectedTextureCount >= 0
        && textureFiles.size()
            == static_cast<std::size_t>(expectedTextureCount);
}

bool ApplyPrivateExportTransforms(
    const Handle(OcctDocument)& document,
    const std::shared_ptr<NativeExportState>& state,
    const Message_ProgressRange& progress) {
    const auto& ocaf = document->Document();
    if (ocaf.IsNull() || !ocaf->HasOpenCommand()) { return false; }
    const auto shapeTool = XCAFDoc_DocumentTool::ShapeTool(ocaf->Main());
    if (shapeTool.IsNull()) { return false; }
    Message_ProgressScope phases(progress, "Apply export transforms", 2);
    TDF_LabelSequence roots;
    shapeTool->GetFreeShapes(roots);
    Message_ProgressScope scaling(phases.Next(), "Bake export scale", roots.Length());
    std::int64_t copiedNodes = 0, copiedTriangles = 0;
    for (Standard_Integer index = 1; index <= roots.Length(); ++index) {
        ThrowIfCancelled(state);
        if (!scaling.More()) { return false; }
        const auto& root = roots.Value(index);
        const gp_Trsf stored = document->ObjectTransformForLabel(root);
        const double factor = stored.ScaleFactor();
        if (factor != 1.0) {
            // Object scale is separate from shape placement. OCCT locations
            // reject scale, so bake it into a detached copy in this private
            // export document before applying the remaining rigid transform.
            if (!std::isfinite(factor) || factor == 0.0
                || !XCAFDoc_ShapeTool::IsSimpleShape(root)
                || XCAFDoc_ShapeTool::IsAssembly(root)
                || XCAFDoc_ShapeTool::IsReference(root)) { return false; }
            // A joined / cut part keeps its original pieces under a record that
            // only matches the unscaled result: this private copy needs geometry
            // only, so it becomes a plain part first (Astra 11 Nov 12:22: a Join
            // on a ring scaled to 0.8 could never export). The same holds for a
            // Sweep, a Tube and a planar Sweep (R16F-51: a Sweep resized by
            // Uniform scale stopped every export with "Export isn't ready").
            if (!document->ForgetRecipeRecordForScaledExport(root)) { return false; }
            const TopoDS_Shape original = shapeTool->GetShape(root);
            if (original.IsNull()) { return false; }
            const auto budgetCopiedMesh = [&](const TopoDS_Shape& shape) {
                for (TopExp_Explorer faces(shape, TopAbs_FACE); faces.More(); faces.Next()) {
                    ThrowIfCancelled(state);
                    TopLoc_Location location;
                    const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
                    if (!mesh.IsNull()) {
                        copiedNodes += mesh->NbNodes(); copiedTriangles += mesh->NbTriangles();
                        if (copiedNodes > kMaximumSTLNodes || copiedTriangles > kMaximumSTLTriangles) {
                            throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                                "Scaled geometry exceeds the supported mobile export size.");
                        }
                    }
                }
            };
            budgetCopiedMesh(original);
            core3d::profile::Record profile;
            core3d::enclosure::Record enclosure;
            if (!core3d::profile::Read(ocaf, root, profile)
                || !core3d::enclosure::Read(ocaf, root, enclosure)) { return false; }
            const TDF_Label featureLabel = !profile.label.IsNull() ? profile.label : enclosure.label;
            gp_Trsf scale;
            scale.SetScale(gp_Pnt(0, 0, 0), factor);
            // CopyMesh preserves authored UVs and handles negative scale's
            // triangle winding/normals. BRep surfaces stay analytic for STEP.
            // MeshSafeTransform: copyMesh must stay Standard_False elsewhere (OCCT 7.8.0
            // BRepTools_TrsfModification::NewTriangulation writes past the normals).
            core3d::MeshSafeTransform transformed(original, scale);
            ThrowIfCancelled(state);
            if (!transformed.IsDone() || transformed.Shape().IsNull()) { return false; }
            std::vector<std::pair<TDF_Label, TopoDS_Shape>> replacements;
            const auto captureReplacement = [&](const TDF_Label& label) {
                Handle(TNaming_NamedShape) named;
                if (!label.FindAttribute(TNaming_NamedShape::GetID(), named)) { return true; }
                const bool isFeatureBinding = !featureLabel.IsNull() && label.IsEqual(featureLabel);
                const TopoDS_Shape previous = isFeatureBinding ? named->Get() : shapeTool->GetShape(label);
                if (previous.IsNull()) { return false; }
                TopoDS_Shape replacement;
                if (isFeatureBinding && !previous.IsEqual(original)) {
                    // A stale recipe can retain a different solid. Preserve its
                    // independent binding in this private export copy instead of
                    // asking the current root's modifier to resolve an old shape.
                    budgetCopiedMesh(previous);
                    core3d::MeshSafeTransform retained(previous, scale);
                    ThrowIfCancelled(state);
                    if (!retained.IsDone()) { return false; }
                    replacement = retained.Shape();
                } else {
                    replacement = transformed.ModifiedShape(previous);
                }
                if (replacement.IsNull()) { return false; }
                replacements.emplace_back(label, replacement);
                return true;
            };
            if (!captureReplacement(root)) { return false; }
            std::size_t labelCount = 0;
            for (TDF_ChildIterator child(root, Standard_True); child.More(); child.Next()) {
                ThrowIfCancelled(state);
                if (++labelCount > 100'000 || !captureReplacement(child.Value())) { return false; }
            }
            // Replace only this root's labels. Global naming substitution can
            // also replace another occurrence sharing the original shape.
            for (const auto& replacement : replacements) {
                ThrowIfCancelled(state);
                if (!featureLabel.IsNull() && replacement.first.IsEqual(featureLabel)) {
                    // Recipe bindings admit their exact codec attributes only.
                    // ShapeTool::SetShape would add XCAFDoc_ShapeMapTool here,
                    // making subsequent private-document validation reject.
                    TNaming_Builder(replacement.first).Generated(replacement.second);
                } else {
                    shapeTool->SetShape(replacement.first, replacement.second);
                }
            }
            // Tag 8 is the persisted object-scale field read by
            // ObjectTransformForLabel. The source snapshot is never modified.
            TDataStd_Real::Set(root.FindChild(8, Standard_True), 1.0);
        }
        scaling.Next();
    }
    return document->ApplyTransforms(phases.Next());
}

bool BinarySTLFacetHasZeroArea(
    const std::array<float, 9>& vertices) noexcept {
    // An exact-zero test: the compiler must not fuse a*b - c*d into one
    // rounding, or two equal edges give a cross product of 8e-22 instead of 0
    // and a facet with two identical corners is written (desk lamp rivets, K22).
#pragma clang fp contract(off)
    const double firstToSecondX =
        static_cast<double>(vertices[3]) - vertices[0];
    const double firstToSecondY =
        static_cast<double>(vertices[4]) - vertices[1];
    const double firstToSecondZ =
        static_cast<double>(vertices[5]) - vertices[2];
    const double firstToThirdX =
        static_cast<double>(vertices[6]) - vertices[0];
    const double firstToThirdY =
        static_cast<double>(vertices[7]) - vertices[1];
    const double firstToThirdZ =
        static_cast<double>(vertices[8]) - vertices[2];
    const double crossX = firstToSecondY * firstToThirdZ
        - firstToSecondZ * firstToThirdY;
    const double crossY = firstToSecondZ * firstToThirdX
        - firstToSecondX * firstToThirdZ;
    const double crossZ = firstToSecondX * firstToThirdY
        - firstToSecondY * firstToThirdX;
    return crossX == 0.0 && crossY == 0.0 && crossZ == 0.0;
}

Handle(Poly_Triangulation) BuildBinarySTLMesh(
    const TopoDS_Shape& shape,
    const double millimetersPerUnit,
    const std::shared_ptr<NativeExportState>& state,
    const Message_ProgressRange& progress,
    const std::vector<std::int64_t>* facesPerPart = nullptr,
    std::vector<STLPartRange>* ranges = nullptr) {
    Message_ProgressScope buildScope(progress, "Flatten STL mesh", 2);
    std::int64_t nodeCount = 0;
    std::int64_t triangleCount = 0;
#ifdef DEBUG
    const bool useTestResourceLimit =
        state->debugExceedSTLResourceLimit.load(
            std::memory_order_acquire);
    const std::int64_t maximumNodes = useTestResourceLimit
        ? 1
        : kMaximumSTLNodes;
    const std::int64_t maximumTriangles = useTestResourceLimit
        ? 1
        : kMaximumSTLTriangles;
#else
    const std::int64_t maximumNodes = kMaximumSTLNodes;
    const std::int64_t maximumTriangles = kMaximumSTLTriangles;
#endif
    for (TopExp_Explorer faceExplorer(shape, TopAbs_FACE);
         faceExplorer.More();
         faceExplorer.Next()) {
        ThrowIfCancelled(state);
        TopLoc_Location location;
        const Handle(Poly_Triangulation) triangulation =
            BRep_Tool::Triangulation(
                TopoDS::Face(faceExplorer.Current()),
                location);
        if (triangulation.IsNull()
            || triangulation->NbNodes() <= 0
            || triangulation->NbTriangles() <= 0) {
            throw NativeExportFailure(
                Core3DNativeExportErrorMeshingFailed,
                "A committed face has no exportable triangulation.");
        }
        nodeCount += triangulation->NbNodes();
        triangleCount += triangulation->NbTriangles();
        const std::uint64_t artifactBytes =
            84ULL + 50ULL * static_cast<std::uint64_t>(triangleCount);
        if (nodeCount > maximumNodes
            || triangleCount > maximumTriangles
            || artifactBytes > kMaximumSTLArtifactBytes
            || nodeCount > std::numeric_limits<Standard_Integer>::max()
            || triangleCount
                > std::numeric_limits<Standard_Integer>::max()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorMeshingFailed,
                "The STL mesh exceeds the supported mobile export size.");
        }
    }
    buildScope.Next(1).Close();
    if (nodeCount <= 0 || triangleCount <= 0) {
        throw NativeExportFailure(
            Core3DNativeExportErrorNoGeometry,
            "There are no triangles to export.");
    }

    Handle(Poly_Triangulation) mesh = new Poly_Triangulation(
        static_cast<Standard_Integer>(nodeCount),
        static_cast<Standard_Integer>(triangleCount),
        Standard_False);
    Standard_Integer nodeOffset = 0;
    Standard_Integer triangleOffset = 0;
    // The compound's faces come part after part, in the order of its children;
    // facesPerPart says where each part ends (change B).
    const bool tracksParts = facesPerPart != nullptr && ranges != nullptr
        && ranges->size() == facesPerPart->size();
    std::size_t part = 0;
    std::int64_t facesLeftInPart = tracksParts && !facesPerPart->empty() ? (*facesPerPart)[0] : 0;
    const auto closeParts = [&] {
        while (tracksParts && part < facesPerPart->size() && facesLeftInPart == 0) {
            (*ranges)[part].count = triangleOffset - (*ranges)[part].first;
            ++part;
            if (part < facesPerPart->size()) {
                (*ranges)[part].first = triangleOffset;
                facesLeftInPart = (*facesPerPart)[part];
            }
        }
    };
    if (tracksParts && !ranges->empty()) { (*ranges)[0].first = 0; closeParts(); }
    for (TopExp_Explorer faceExplorer(shape, TopAbs_FACE);
         faceExplorer.More();
         faceExplorer.Next()) {
        ThrowIfCancelled(state);
        const TopoDS_Face face = TopoDS::Face(faceExplorer.Current());
        TopLoc_Location location;
        const Handle(Poly_Triangulation) triangulation =
            BRep_Tool::Triangulation(face, location);
        if (triangulation.IsNull()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorMeshingFailed,
                "The STL triangulation changed during export.");
        }
        const gp_Trsf transform = location.Transformation();
        const bool reversesWinding =
            (face.Orientation() == TopAbs_REVERSED)
            != static_cast<bool>(transform.IsNegative());
        for (Standard_Integer nodeIndex = 1;
             nodeIndex <= triangulation->NbNodes();
             ++nodeIndex) {
            if ((nodeIndex & 4095) == 0) {
                ThrowIfCancelled(state);
            }
            gp_Pnt point = triangulation->Node(nodeIndex);
            point.Transform(transform);
            // STL carries no standard unit metadata. Normalize only this
            // detached export mesh; keep the editable document in its units.
            if (millimetersPerUnit != 1.0) {
                point.SetCoord(point.X() * millimetersPerUnit,
                               point.Y() * millimetersPerUnit,
                               point.Z() * millimetersPerUnit);
            }
            const std::array<float, 3> serializedPoint = {
                static_cast<float>(point.X()),
                static_cast<float>(point.Y()),
                static_cast<float>(point.Z()),
            };
            if (!std::isfinite(serializedPoint[0])
                || !std::isfinite(serializedPoint[1])
                || !std::isfinite(serializedPoint[2])) {
                throw NativeExportFailure(
                    Core3DNativeExportErrorMeshingFailed,
                    "The STL mesh contains a non-finite vertex.");
            }
            mesh->SetNode(
                nodeOffset + nodeIndex,
                gp_Pnt(
                    serializedPoint[0],
                    serializedPoint[1],
                    serializedPoint[2]));
        }
        for (Standard_Integer triangleIndex = 1;
             triangleIndex <= triangulation->NbTriangles();
             ++triangleIndex) {
            if ((triangleIndex & 4095) == 0) {
                ThrowIfCancelled(state);
            }
            Standard_Integer first = 0;
            Standard_Integer second = 0;
            Standard_Integer third = 0;
            triangulation->Triangle(triangleIndex).Get(
                first,
                second,
                third);
            if (first < 1 || first > triangulation->NbNodes()
                || second < 1 || second > triangulation->NbNodes()
                || third < 1 || third > triangulation->NbNodes()) {
                throw NativeExportFailure(
                    Core3DNativeExportErrorMeshingFailed,
                    "The STL mesh contains an invalid triangle index.");
            }
            if (reversesWinding) {
                std::swap(second, third);
            }
            const gp_Pnt firstPoint = mesh->Node(nodeOffset + first);
            const gp_Pnt secondPoint = mesh->Node(nodeOffset + second);
            const gp_Pnt thirdPoint = mesh->Node(nodeOffset + third);
            if (BinarySTLFacetHasZeroArea({
                    static_cast<float>(firstPoint.X()),
                    static_cast<float>(firstPoint.Y()),
                    static_cast<float>(firstPoint.Z()),
                    static_cast<float>(secondPoint.X()),
                    static_cast<float>(secondPoint.Y()),
                    static_cast<float>(secondPoint.Z()),
                    static_cast<float>(thirdPoint.X()),
                    static_cast<float>(thirdPoint.Y()),
                    static_cast<float>(thirdPoint.Z()),
                })) {
                continue;
            }
            ++triangleOffset;
            mesh->SetTriangle(
                triangleOffset,
                Poly_Triangle(
                    nodeOffset + first,
                    nodeOffset + second,
                    nodeOffset + third));
        }
        nodeOffset += triangulation->NbNodes();
        if (tracksParts) { --facesLeftInPart; closeParts(); }
    }
    if (tracksParts && part != facesPerPart->size()) { ranges->clear(); }
    if (triangleOffset <= 0) {
        throw NativeExportFailure(
            Core3DNativeExportErrorNoGeometry,
            "There are no non-degenerate triangles to export.");
    }
    mesh->ResizeTriangles(triangleOffset, Standard_True);
    buildScope.Next(1).Close();
    ThrowIfCancelled(state);
    return mesh;
}

std::uint32_t ReadUInt32LittleEndian(const unsigned char *bytes) {
    return static_cast<std::uint32_t>(bytes[0])
        | (static_cast<std::uint32_t>(bytes[1]) << 8U)
        | (static_cast<std::uint32_t>(bytes[2]) << 16U)
        | (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

#ifdef DEBUG
bool CorruptSTLTriangleCountForDebug(
    const std::shared_ptr<NativeExportState>& state) {
    std::fstream output(
        state->primaryPath,
        std::ios::binary | std::ios::in | std::ios::out);
    if (!output.is_open()) {
        return false;
    }
    const std::array<unsigned char, 4> invalidTriangleCount = {};
    output.seekp(80, std::ios::beg);
    output.write(
        reinterpret_cast<const char *>(invalidTriangleCount.data()),
        static_cast<std::streamsize>(invalidTriangleCount.size()));
    output.flush();
    return output.good();
}
#endif

bool ValidateBinarySTLArtifact(
    const std::shared_ptr<NativeExportState>& state,
    const Standard_Integer expectedTriangleCount) {
    ThrowIfCancelled(state);
    struct stat info = {};
    if (::stat(state->primaryPath.c_str(), &info) != 0
        || !S_ISREG(info.st_mode)
        || info.st_size < 84) {
        return false;
    }

    const std::filesystem::path packageRoot(state->packageRootPath);
    const std::filesystem::path primaryPath(state->primaryPath);
    std::error_code error;
    std::size_t artifactCount = 0;
    for (std::filesystem::directory_iterator iterator(packageRoot, error), end;
         !error && iterator != end;
         iterator.increment(error)) {
        ThrowIfCancelled(state);
        const std::filesystem::file_status status =
            iterator->symlink_status(error);
        if (error
            || std::filesystem::is_symlink(status)
            || !std::filesystem::is_regular_file(status)
            || iterator->path().lexically_normal()
                != primaryPath.lexically_normal()) {
            return false;
        }
        ++artifactCount;
    }
    if (error || artifactCount != 1) {
        return false;
    }

    std::ifstream input(state->primaryPath, std::ios::binary);
    if (!input.is_open()) {
        return false;
    }
    std::array<unsigned char, 84> header = {};
    input.read(
        reinterpret_cast<char *>(header.data()),
        static_cast<std::streamsize>(header.size()));
    if (input.gcount() != static_cast<std::streamsize>(header.size())) {
        return false;
    }
    const std::uint32_t triangleCount =
        ReadUInt32LittleEndian(header.data() + 80);
    const std::uint64_t expectedByteCount =
        84ULL + 50ULL * static_cast<std::uint64_t>(triangleCount);
    if (expectedTriangleCount <= 0
        || triangleCount
            != static_cast<std::uint32_t>(expectedTriangleCount)
        || static_cast<std::uint64_t>(info.st_size) != expectedByteCount) {
        return false;
    }

    std::array<unsigned char, 50> triangle = {};
    for (std::uint32_t triangleIndex = 0;
         triangleIndex < triangleCount;
         ++triangleIndex) {
        if ((triangleIndex & 1023U) == 0U) {
            ThrowIfCancelled(state);
        }
        input.read(
            reinterpret_cast<char *>(triangle.data()),
            static_cast<std::streamsize>(triangle.size()));
        if (input.gcount()
            != static_cast<std::streamsize>(triangle.size())) {
            return false;
        }
        std::array<float, 12> components = {};
        for (std::size_t componentIndex = 0;
             componentIndex < components.size();
             ++componentIndex) {
            const std::size_t offset = componentIndex * sizeof(float);
            const std::uint32_t bits =
                ReadUInt32LittleEndian(triangle.data() + offset);
            float value = 0.0f;
            std::memcpy(&value, &bits, sizeof(value));
            if (!std::isfinite(value)) {
                return false;
            }
            components[componentIndex] = value;
        }
        if (BinarySTLFacetHasZeroArea({
                components[3], components[4], components[5],
                components[6], components[7], components[8],
                components[9], components[10], components[11],
            })) {
            return false;
        }
    }
    return input.peek() == std::char_traits<char>::eof()
        && !input.bad();
}

class StreamingTokenMatcher {
public:
    explicit StreamingTokenMatcher(std::string token)
    : myToken(std::move(token)) {
    }

    void Consume(const unsigned char byte) {
        if (myFound || myToken.empty()) {
            return;
        }
        if (byte == static_cast<unsigned char>(myToken[myMatched])) {
            ++myMatched;
            if (myMatched == myToken.size()) {
                myFound = true;
            }
            return;
        }
        myMatched = byte == static_cast<unsigned char>(myToken.front())
            ? 1
            : 0;
    }

    bool Found() const {
        return myFound;
    }

private:
    std::string myToken;
    std::size_t myMatched = 0;
    bool myFound = false;
};

std::string ExpectedSTEPUnitToken(const UnitsMethods_LengthUnit unit) {
    switch (unit) {
        case UnitsMethods_LengthUnit_Inch:
            return "CONVERSION_BASED_UNIT('INCH'";
        case UnitsMethods_LengthUnit_Millimeter:
            return "SI_UNIT(.MILLI.,.METRE.)";
        case UnitsMethods_LengthUnit_Foot:
            return "CONVERSION_BASED_UNIT('FOOT'";
        case UnitsMethods_LengthUnit_Mile:
            return "CONVERSION_BASED_UNIT('MILE'";
        case UnitsMethods_LengthUnit_Meter:
            return "SI_UNIT($,.METRE.)";
        case UnitsMethods_LengthUnit_Kilometer:
            return "SI_UNIT(.KILO.,.METRE.)";
        case UnitsMethods_LengthUnit_Mil:
            return "CONVERSION_BASED_UNIT('MIL'";
        case UnitsMethods_LengthUnit_Micron:
            return "SI_UNIT(.MICRO.,.METRE.)";
        case UnitsMethods_LengthUnit_Centimeter:
            return "SI_UNIT(.CENTI.,.METRE.)";
        case UnitsMethods_LengthUnit_Microinch:
            return "CONVERSION_BASED_UNIT('MICROINCH'";
        case UnitsMethods_LengthUnit_Undefined:
            return {};
    }
    return {};
}

bool HasExactSingleArtifact(
    const std::shared_ptr<NativeExportState>& state) {
    struct stat info = {};
    if (::lstat(state->primaryPath.c_str(), &info) != 0
        || !S_ISREG(info.st_mode)
        || info.st_size <= 0) {
        return false;
    }
    const std::filesystem::path packageRoot(state->packageRootPath);
    const std::filesystem::path primaryPath =
        std::filesystem::path(state->primaryPath).lexically_normal();
    std::error_code error;
    std::size_t artifactCount = 0;
    for (std::filesystem::directory_iterator iterator(packageRoot, error), end;
         !error && iterator != end;
         iterator.increment(error)) {
        ThrowIfCancelled(state);
        const std::filesystem::file_status status =
            iterator->symlink_status(error);
        if (error
            || std::filesystem::is_symlink(status)
            || !std::filesystem::is_regular_file(status)
            || iterator->path().lexically_normal() != primaryPath) {
            return false;
        }
        ++artifactCount;
    }
    return !error && artifactCount == 1;
}

bool ValidateSTEPFileContents(
    const std::shared_ptr<NativeExportState>& state,
    const std::string& path,
    const UnitsMethods_LengthUnit outputUnit,
    const bool expectedColor) {
    ThrowIfCancelled(state);
    struct stat info = {};
    if (::lstat(path.c_str(), &info) != 0
        || !S_ISREG(info.st_mode)
        || info.st_size <= 0
        || static_cast<std::uint64_t>(info.st_size)
            > kMaximumSTEPArtifactBytes) {
        return false;
    }

    const std::string unitToken = ExpectedSTEPUnitToken(outputUnit);
    if (unitToken.empty()) {
        return false;
    }
    StreamingTokenMatcher schema(
        "AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }");
    StreamingTokenMatcher shapeRepresentation(
        "SHAPE_DEFINITION_REPRESENTATION");
    StreamingTokenMatcher lengthUnit("LENGTH_UNIT()");
    StreamingTokenMatcher expectedUnit(unitToken);
    StreamingTokenMatcher rgbColor("COLOUR_RGB");
    StreamingTokenMatcher predefinedColor(
        "DRAUGHTING_PRE_DEFINED_COLOUR");
    const std::array<std::string, 4> structureTokens = {
        "HEADER;",
        "ENDSEC;",
        "DATA;",
        "ENDSEC;",
    };
    std::size_t structureStage = 0;
    std::size_t structureMatched = 0;
    enum class EntityState {
        Waiting,
        Hash,
        Digits,
        Whitespace,
    };
    EntityState entityState = EntityState::Waiting;
    bool hasEntity = false;
    const std::string requiredPrefix = "ISO-10303-21;";
    std::size_t prefixIndex = 0;
    bool prefixMatches = true;
    const std::string terminator = "END-ISO-10303-21;";
    std::string tail;
    tail.reserve(256);

    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        return false;
    }
    std::array<unsigned char, 64 * 1024> buffer = {};
    std::uint64_t byteCount = 0;
    while (input) {
        ThrowIfCancelled(state);
        input.read(
            reinterpret_cast<char *>(buffer.data()),
            static_cast<std::streamsize>(buffer.size()));
        const std::streamsize readCount = input.gcount();
        if (readCount <= 0) {
            break;
        }
        byteCount += static_cast<std::uint64_t>(readCount);
        if (byteCount > kMaximumSTEPArtifactBytes) {
            return false;
        }
        for (std::streamsize index = 0; index < readCount; ++index) {
            const unsigned char byte = buffer[static_cast<std::size_t>(index)];
            if (byte == 0) {
                return false;
            }
            if (prefixIndex < requiredPrefix.size()) {
                prefixMatches = prefixMatches
                    && byte == static_cast<unsigned char>(
                        requiredPrefix[prefixIndex]);
                ++prefixIndex;
            }
            if (structureStage < structureTokens.size()) {
                const std::string& token = structureTokens[structureStage];
                if (byte == static_cast<unsigned char>(
                        token[structureMatched])) {
                    ++structureMatched;
                    if (structureMatched == token.size()) {
                        ++structureStage;
                        structureMatched = 0;
                    }
                } else {
                    structureMatched =
                        byte == static_cast<unsigned char>(token.front())
                        ? 1
                        : 0;
                }
            }
            schema.Consume(byte);
            shapeRepresentation.Consume(byte);
            lengthUnit.Consume(byte);
            expectedUnit.Consume(byte);
            rgbColor.Consume(byte);
            predefinedColor.Consume(byte);

            if (!hasEntity) {
                if (entityState == EntityState::Waiting) {
                    if (byte == '#') {
                        entityState = EntityState::Hash;
                    }
                } else if (entityState == EntityState::Hash) {
                    if (std::isdigit(byte)) {
                        entityState = EntityState::Digits;
                    } else {
                        entityState = byte == '#'
                            ? EntityState::Hash
                            : EntityState::Waiting;
                    }
                } else if (entityState == EntityState::Digits) {
                    if (std::isdigit(byte)) {
                        continue;
                    }
                    if (byte == '=') {
                        hasEntity = true;
                    } else if (std::isspace(byte)) {
                        entityState = EntityState::Whitespace;
                    } else {
                        entityState = byte == '#'
                            ? EntityState::Hash
                            : EntityState::Waiting;
                    }
                } else {
                    if (byte == '=') {
                        hasEntity = true;
                    } else if (!std::isspace(byte)) {
                        entityState = byte == '#'
                            ? EntityState::Hash
                            : EntityState::Waiting;
                    }
                }
            }
        }
        tail.append(
            reinterpret_cast<const char *>(buffer.data()),
            static_cast<std::size_t>(readCount));
        if (tail.size() > 256) {
            tail.erase(0, tail.size() - 256);
        }
    }
    if (input.bad()
        || byteCount != static_cast<std::uint64_t>(info.st_size)
        || prefixIndex < requiredPrefix.size()
        || !prefixMatches) {
        return false;
    }

    const std::size_t lastNonWhitespace =
        tail.find_last_not_of(" \t\r\n");
    if (lastNonWhitespace == std::string::npos
        || lastNonWhitespace + 1 < terminator.size()
        || tail.compare(
            lastNonWhitespace + 1 - terminator.size(),
            terminator.size(),
            terminator) != 0) {
        return false;
    }
    return structureStage == structureTokens.size()
        && schema.Found()
        && shapeRepresentation.Found()
        && lengthUnit.Found()
        && expectedUnit.Found()
        && hasEntity
        && (!expectedColor
            || rgbColor.Found()
            || predefinedColor.Found());
}

#ifdef DEBUG
bool CorruptSTEPTerminatorForDebug(const std::string& path) {
    std::ofstream output(path, std::ios::binary | std::ios::app);
    if (!output.is_open()) {
        return false;
    }
    output << "CORRUPTED";
    output.flush();
    return output.good();
}
#endif

bool BridgeLegacySurfaceColors(
    const Handle(OcctDocument)& document,
    const Handle(TDocStd_Document)& ocafDocument,
    const TDF_LabelSequence& rootLabels,
    const char* colorTableUnavailableMessage) {
    const Handle(XCAFDoc_ColorTool) colorTool =
        XCAFDoc_DocumentTool::ColorTool(ocafDocument->Main());
    if (colorTool.IsNull()) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInvalidState,
            colorTableUnavailableMessage);
    }
    bool bridgedColor = false;
    for (Standard_Integer index = 1;
         index <= rootLabels.Length();
         ++index) {
        const TDF_Label& label = rootLabels.Value(index);
        XCAFDoc_VisMaterialPBR localPBR;
        Quantity_NameOfColor legacyColor = Quantity_NOC_GRAY80;
        if (!document->TryPBRMaterialForLabel(label, localPBR)
            && document->TryColorNameForLabel(label, legacyColor)) {
            colorTool->SetColor(
                label,
                Quantity_Color(legacyColor),
                XCAFDoc_ColorSurf);
            bridgedColor = true;
        }
    }
    return bridgedColor;
}

//! Round 10 R10P-S9: a metal preset from the Material tab (Chrome, Steel,
//! Gold ...) lives in the part's label as an OCCT material number that the
//! OBJ writer never reads, so OBJ wrote the blaster's Chrome barrel as a plain
//! grey "mat_1". In this private export copy only, give such a part the metal
//! the drawn scene shows (OcctSceneSnapshotBuilder ApplyPreset: the preset's
//! PBR colour, metallic and roughness), named after the preset, so the writer
//! emits "newmtl Chrome" with Pm and Pr. A colour picked over the preset stays
//! the face colour (BridgeLegacySurfaceColors), as on screen. Parts with an
//! authored PBR colour, plain parts and non-metal presets are not touched, so
//! their bytes stay as before.
std::vector<TDF_Label> BridgeMetalPresetMaterials(
    const Handle(OcctDocument)& document,
    const Handle(TDocStd_Document)& ocafDocument,
    const TDF_LabelSequence& rootLabels) {
    std::vector<TDF_Label> made;
    const Handle(XCAFDoc_VisMaterialTool) materialTool =
        XCAFDoc_DocumentTool::VisMaterialTool(ocafDocument->Main());
    if (materialTool.IsNull()) {
        return made;
    }
    // One material per preset and picked colour: the colour a user picks over
    // a preset is the part's colour on screen (ApplyPreset, then the colour),
    // and a VisMaterial hides the surface colour from the writer.
    // Names follow the FBX rule (CTO 30 Nov 22:08, ModelEditorFBXExporter
    // colourName): the preset's name only while the picked colour is the
    // preset's own (OcctSceneSnapshotBuilder clears presetName otherwise),
    // "Colour_<sRGB hex>" for a recoloured preset, "_2", "_3" for a second set
    // of values under the same name, only letters, digits and "_". Recoloured
    // parts with equal values share one material, as FBX shares one record.
    std::map<std::pair<int, int>, TDF_Label> presetMaterials;
    std::map<std::array<double, 6>, TDF_Label> colourMaterials;
    std::set<std::string> usedNames;
    const auto uniqueName = [&usedNames](const std::string& base) {
        std::string candidate = base;
        for (int suffix = 2; !usedNames.insert(candidate).second; ++suffix) {
            candidate = base + "_" + std::to_string(suffix);
        }
        return candidate;
    };
    for (Standard_Integer index = 1;
         index <= rootLabels.Length();
         ++index) {
        const TDF_Label& label = rootLabels.Value(index);
        XCAFDoc_VisMaterialPBR localPBR;
        Graphic3d_NameOfMaterial preset = Graphic3d_NameOfMaterial_DEFAULT;
        if (document->TryPBRMaterialForLabel(label, localPBR)
            || !document->TryMaterialNameForLabel(label, preset)
            || preset < Graphic3d_NameOfMaterial_Brass
            || preset > Graphic3d_NameOfMaterial_Transparent) {
            continue;
        }
        const Graphic3d_MaterialAspect aspect(preset);
        const Graphic3d_PBRMaterial& pbr = aspect.PBRMaterial();
        // Every preset the scene draws as a metal (ApplyPreset reads the
        // preset's PBR whatever OCCT's material type), so Metalized, an
        // ASPECT preset drawn with metal 1.0, is "Metalized" with Pm and Pr
        // as in FBX, not a plain grey "mat_1" (CTO 30 Nov 16:08).
        if (!(pbr.Metallic() > 0.5f)) {
            continue;
        }
        Quantity_NameOfColor picked = Quantity_NOC_GRAY80;
        const bool hasPicked = document->TryColorNameForLabel(label, picked)
            && picked >= Quantity_NOC_BLACK && picked <= Quantity_NOC_WHITE;
        XCAFDoc_VisMaterialPBR metal;
        metal.IsDefined = Standard_True;
        metal.BaseColor = hasPicked
            ? Quantity_ColorRGBA(Quantity_Color(picked), pbr.Color().Alpha())
            : pbr.Color();
        metal.Metallic = pbr.Metallic();
        metal.Roughness = pbr.NormalizedRoughness();
        metal.RefractionIndex = pbr.IOR();
        const bool recoloured = hasPicked
            && picked != aspect.Color().Name();
        const Quantity_Color& rgb = metal.BaseColor.GetRGB();
        TDF_Label& materialLabel = recoloured
            ? colourMaterials[{rgb.Red(), rgb.Green(), rgb.Blue(), metal.BaseColor.Alpha(),
                               metal.Metallic, metal.Roughness}]
            : presetMaterials[{
                static_cast<int>(preset), hasPicked ? static_cast<int>(picked) : -1}];
        if (materialLabel.IsNull()) {
            Handle(XCAFDoc_VisMaterial) material = new XCAFDoc_VisMaterial();
            material->SetPbrMaterial(metal);
            std::string base;
            if (!recoloured) {
                // The preset's name as FBX writes it: letters, digits, "_".
                for (const char c : std::string(aspect.MaterialName())) {
                    base += (static_cast<unsigned char>(c) < 0x80 && std::isalnum(static_cast<unsigned char>(c)))
                        || c == '_' ? c : '_';
                }
                const auto first = base.find_first_not_of('_');
                base = first == std::string::npos
                    ? std::string() : base.substr(first, base.find_last_not_of('_') - first + 1).substr(0, 72);
            }
            if (base.empty() || std::isdigit(static_cast<unsigned char>(base.front()))) {
                // "Colour_" + the sRGB hex of the linear colour, rounded as FBX rounds it.
                const auto srgb = [](double value) {
                    const double linear = std::min(std::max(static_cast<double>(static_cast<float>(value)), 0.0), 1.0);
                    const double encoded = linear <= 0.0031308
                        ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
                    return static_cast<int>(std::round(encoded * 255.0));
                };
                char hex[16];
                std::snprintf(hex, sizeof(hex), "%02X%02X%02X",
                    srgb(rgb.Red()), srgb(rgb.Green()), srgb(rgb.Blue()));
                base = std::string("Colour_") + hex;
            }
            const TCollection_AsciiString name(uniqueName(base).c_str());
            materialLabel = materialTool->AddMaterial(material, name);
            if (materialLabel.IsNull()) {
                continue;
            }
            made.push_back(materialLabel);
        }
        materialTool->SetShapeMaterial(label, materialLabel);
    }
    return made;
}

bool HasSTEPColorExpectation(
    const Handle(TDocStd_Document)& ocafDocument,
    const TDF_LabelSequence& rootLabels) {
    const Handle(XCAFDoc_ColorTool) colorTool =
        XCAFDoc_DocumentTool::ColorTool(ocafDocument->Main());
    if (colorTool.IsNull()) {
        return false;
    }
    for (Standard_Integer index = 1;
         index <= rootLabels.Length();
         ++index) {
        const TDF_Label& label = rootLabels.Value(index);
        if (colorTool->IsSet(label, XCAFDoc_ColorGen)
            || colorTool->IsSet(label, XCAFDoc_ColorSurf)
            || colorTool->IsSet(label, XCAFDoc_ColorCurv)
            || !XCAFDoc_VisMaterialTool::GetShapeMaterial(label).IsNull()) {
            return true;
        }
    }
    return false;
}

UnitsMethods_LengthUnit ConfigureSTEPUnits(
    const Handle(TDocStd_Document)& ocafDocument,
    StepData_ConfParameters& parameters,
    const Handle(StepData_StepModel)& stepModel) {
    Standard_Real metersPerUnit = 0.001;
    const Standard_Boolean hasUnit =
        XCAFDoc_DocumentTool::GetLengthUnit(
            ocafDocument,
            metersPerUnit);
    if (hasUnit
        && (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0)) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInvalidState,
            "The STEP source unit is invalid.");
    }
    if (!hasUnit) {
        metersPerUnit = 0.001;
        XCAFDoc_DocumentTool::SetLengthUnit(
            ocafDocument,
            metersPerUnit);
    }
    UnitsMethods_LengthUnit outputUnit =
        UnitsMethods::GetLengthUnitByFactorValue(
            metersPerUnit,
            UnitsMethods_LengthUnit_Meter);
    if (outputUnit == UnitsMethods_LengthUnit_Undefined) {
        outputUnit = UnitsMethods_LengthUnit_Millimeter;
    }
    const Standard_Real outputUnitMillimeters =
        UnitsMethods::GetLengthUnitScale(
            outputUnit,
            UnitsMethods_LengthUnit_Millimeter);
    if (!std::isfinite(outputUnitMillimeters)
        || outputUnitMillimeters <= 0.0) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInvalidState,
            "The STEP output unit is invalid.");
    }
    parameters.WriteUnit = outputUnit;
    stepModel->SetWriteLengthUnit(outputUnitMillimeters);
    return outputUnit;
}

void WriteSTEP(
    const std::shared_ptr<NativeExportState>& state,
    const Handle(OcctDocument)& document,
    const Handle(TDocStd_Document)& ocafDocument,
    const TDF_LabelSequence& rootLabels,
    const Message_ProgressRange& progress) {
    ThrowIfCancelled(state);
    BridgeLegacySurfaceColors(
        document,
        ocafDocument,
        rootLabels,
        "The STEP color table is unavailable.");
    const bool expectedColor =
        HasSTEPColorExpectation(ocafDocument, rootLabels);
    UnitsMethods_LengthUnit outputUnit =
        UnitsMethods_LengthUnit_Undefined;
    const std::string partialPath =
        (std::filesystem::path(state->packageRootPath)
            / ".model.step.partial").string();
    {
        std::lock_guard<std::mutex> exchangeLock(
            Core3DSTEPExchangeMutex());
        STEPCAFControl_Writer writer;
        writer.SetColorMode(Standard_True);
        writer.SetNameMode(Standard_True);
        writer.SetMaterialMode(Standard_True);
        writer.SetLayerMode(Standard_False);
        writer.SetPropsMode(Standard_False);
        writer.SetSHUOMode(Standard_False);
        writer.SetDimTolMode(Standard_False);

        StepData_ConfParameters parameters;
        parameters.WriteSchema =
            StepData_ConfParameters::WriteMode_StepSchema_AP214IS;
        parameters.WriteAssembly =
            StepData_ConfParameters::WriteMode_Assembly_Auto;
        parameters.WriteTessellated =
            StepData_ConfParameters::RWMode_Tessellated_Off;
        parameters.WriteProductName =
            TCollection_AsciiString("Shapeyard 3D");
        parameters.WriteColor = true;
        parameters.WriteName = true;
        parameters.WriteLayer = false;
        parameters.WriteProps = false;
        parameters.WriteSubshapeNames = false;
        parameters.WriteNonmanifold = false;
        parameters.WriteModelType = STEPControl_AsIs;

        const Handle(StepData_StepModel) stepModel =
            writer.ChangeWriter().Model(Standard_False);
        if (stepModel.IsNull()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorWriterFailed,
                "The STEP model could not be created.");
        }
        outputUnit = ConfigureSTEPUnits(
            ocafDocument,
            parameters,
            stepModel);
        const Standard_Boolean transferred = writer.Transfer(
            rootLabels,
            parameters,
            STEPControl_AsIs,
            nullptr,
            progress);
        ThrowIfCancelled(state);

        const Handle(XSControl_WorkSession) session =
            writer.ChangeWriter().WS();
        const Interface_CheckIterator checks = session.IsNull()
            ? Interface_CheckIterator()
            : session->TransferWriteCheckList();
        const Handle(StepData_StepModel) translatedModel =
            writer.ChangeWriter().Model(Standard_False);
        if (!transferred
            || session.IsNull()
            || translatedModel.IsNull()
            || translatedModel->NbEntities() <= 0
            || !checks.IsEmpty(Standard_True)) {
            throw NativeExportFailure(
                Core3DNativeExportErrorWriterFailed,
                "The committed geometry could not be translated to STEP.");
        }
        // The header names the project and Shapeyard, not OCCT's defaults
        // ('Open CASCADE Shape Model', 'Author', 'Open CASCADE'); round 8
        // iPhone hand test. Geometry, part names and colours are unchanged.
        // The setters edit the model's own header entities in place; each
        // is guarded so a header without that entry keeps OCCT's.
        {
            APIHeaderSection_MakeHeader header(translatedModel);
            if (header.HasFn()) {
                header.SetName(new TCollection_HAsciiString(
                    state->stepTitle.empty() ? "Shapeyard model" : state->stepTitle.c_str()));
                if (header.NbAuthor() >= 1) {
                    header.SetAuthorValue(1, new TCollection_HAsciiString(""));
                }
                if (header.NbOrganization() >= 1) {
                    header.SetOrganizationValue(1, new TCollection_HAsciiString("Shapeyard"));
                }
                header.SetOriginatingSystem(new TCollection_HAsciiString("Shapeyard 3D"));
                header.SetAuthorisation(new TCollection_HAsciiString(""));
            }
            if (header.HasFd() && header.NbDescription() >= 1) {
                header.SetDescriptionValue(1, new TCollection_HAsciiString("Shapeyard model"));
            }
        }
        if (writer.Write(partialPath.c_str()) != IFSelect_RetDone) {
            throw NativeExportFailure(
                Core3DNativeExportErrorWriterFailed,
                "The STEP writer reported a failure.");
        }
    }
    ThrowIfCancelled(state);
#ifdef DEBUG
    if (state->debugCorruptSTEPTerminator.load(
            std::memory_order_acquire)
        && !CorruptSTEPTerminatorForDebug(partialPath)) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInternalFailure,
            "The STEP corruption test seam could not be applied.");
    }
#endif
    if (!ValidateSTEPFileContents(
            state,
            partialPath,
            outputUnit,
            expectedColor)) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInvalidArtifact,
            "The STEP writer produced an invalid artifact.");
    }
    std::error_code renameError;
    std::filesystem::rename(
        std::filesystem::path(partialPath),
        std::filesystem::path(state->primaryPath),
        renameError);
    if (renameError || !HasExactSingleArtifact(state)) {
        throw NativeExportFailure(
            Core3DNativeExportErrorInvalidArtifact,
            "The STEP artifact could not be finalized safely.");
    }
    ThrowIfCancelled(state);
}

// BRepLib::UpdateDeflection measures corresponding UV/3D midpoint distance.
// The standard Delaunay optimizer instead measures distance to a triangle plane
// or link. A bilinear planar trapezoid can therefore remain at two triangles,
// with a large *tangential* midpoint discrepancy, through every normal retry.
// This final STL/OBJ/glTF retry inserts interior nodes on the ORIGINAL surface. It
// does not alter surfaces, pcurves, boundary polygons, deflection metadata or BRep.
using ExportParametricBase = BRepMesh_DelaunayDeflectionControlMeshAlgo<
    BRepMesh_NURBSRangeSplitter, BRepMesh_DelaunayBaseMeshAlgo>;

bool ExportBilinearSurface(const Handle(Geom_BSplineSurface)& spline) {
    return !spline.IsNull() && spline->UDegree()==1 && spline->VDegree()==1
        && spline->NbUPoles()==2 && spline->NbVPoles()==2
        && spline->NbUKnots()==2 && spline->NbVKnots()==2
        && !spline->IsURational() && !spline->IsVRational()
        && !spline->IsUPeriodic() && !spline->IsVPeriodic();
}

struct ExportParametricBudget {
    explicit ExportParametricBudget(unsigned limit=65536): maximumProposals(limit) {}
    const unsigned maximumProposals;
    std::atomic<unsigned> proposedNodes{0};
};

class ExportParametricMesh final : public ExportParametricBase {
public:
    ExportParametricMesh(double requested, std::shared_ptr<ExportParametricBudget> budget)
        : requested_(requested), budget_(std::move(budget)) {}
protected:
    void postProcessMesh(BRepMesh_Delaun& mesher, const Message_ProgressRange& range) override {
        Message_ProgressScope scope(range, "Refine corresponding surface points", 2);
        ExportParametricBase::postProcessMesh(mesher, scope.Next());
        if (!scope.More()) return;
        const auto surface = getDFace()->GetSurface();
        const auto spline = Handle(Geom_BSplineSurface)::DownCast(surface->Surface().Surface());
        // Bounded, non-rational single bilinear span only. No arbitrary spline,
        // rational surface, mesh-only face or UV-authoring route is admitted.
        if (!ExportBilinearSurface(spline) || !std::isfinite(requested_) || requested_<=0) return;
        const double threshold = requested_*0.5;
        const double minimum = getParameters().MinSize;
        if (!std::isfinite(threshold) || threshold<=0 || !std::isfinite(minimum) || minimum<=0) return;
        Message_ProgressScope passes(scope.Next(), "Corresponding point refinement", 10);
        for (int pass=0; pass<10 && passes.More(); ++pass) {
            const auto structure = getStructure();
            if (structure->ElementsOfDomain().Extent()>32768) return;
            Handle(IMeshData::ListOfPnt2d) nodes = new IMeshData::ListOfPnt2d(getAllocator());
            std::set<std::pair<int,int>> seenLinks;
            bool limited = false;
            const auto consider = [&](const gp_XY& uv, const gp_XYZ& linear,
                                      const std::array<gp_XYZ,3>& corners) {
                gp_Pnt exact; surface->D0(uv.X(),uv.Y(),exact);
                if (!std::isfinite(exact.X()) || !std::isfinite(exact.Y()) || !std::isfinite(exact.Z())) {
                    limited=true; return;
                }
                const double distance = (exact.XYZ()-linear).Modulus();
                if (!std::isfinite(distance)) { limited=true; return; }
                if (distance<=threshold) return;
                // Respect the existing mesher's minimum edge-length guard.
                for (const auto& corner : corners) if ((exact.XYZ()-corner).Modulus()<minimum) return;
                if (nodes->Size()>=8192 || budget_->proposedNodes.fetch_add(1)>=budget_->maximumProposals) {
                    limited=true; return;
                }
                nodes->Append(gp_Pnt2d(uv));
            };
            IMeshData::IteratorOfMapOfInteger triangles(structure->ElementsOfDomain());
            for (; triangles.More(); triangles.Next()) {
                if (!passes.More() || limited) return;
                const auto& triangle=structure->GetElement(triangles.Key());
                if (triangle.Movability()==BRepMesh_Deleted) continue;
                int indices[3]; structure->ElementNodes(triangle,indices);
                std::array<gp_XY,3> uv; std::array<gp_XYZ,3> xyz;
                for (int i=0;i<3;++i) {
                    const auto& vertex=structure->GetNode(indices[i]);
                    uv[i]=getRangeSplitter().Scale(vertex.Coord(),Standard_False).XY();
                    xyz[i]=getNodesMap()->Value(vertex.Location3d()).XYZ();
                }
                consider((uv[0]+uv[1]+uv[2])/3.0,(xyz[0]+xyz[1]+xyz[2])/3.0,xyz);
                for (int i=0;i<3 && !limited;++i) {
                    if (structure->GetLink(triangle.myEdges[i]).Movability()==BRepMesh_Frontier) continue;
                    const int j=(i+1)%3;
                    const auto key=std::minmax(indices[i],indices[j]);
                    if (!seenLinks.emplace(key.first,key.second).second) continue;
                    consider((uv[i]+uv[j])/2.0,(xyz[i]+xyz[j])/2.0,xyz);
                }
            }
            if (limited || nodes->IsEmpty()) return;
            // OCCT classifies candidates as TopAbs_IN and evaluates their actual
            // surface point before adding them with BRepMesh_Free authority.
            if (!insertNodes(nodes,mesher,passes.Next())) return;
        }
        // No success is inferred here. Standard OCCT postprocessing measures
        // the resulting mesh and the ORIGINAL requested-deflection gate decides.
    }
private:
    double requested_;
    std::shared_ptr<ExportParametricBudget> budget_;
};

class ExportParametricFactory final : public BRepMesh_MeshAlgoFactory {
public:
    explicit ExportParametricFactory(double requested, unsigned maximumProposals=65536)
        : requested_(requested), budget_(std::make_shared<ExportParametricBudget>(maximumProposals)) {}
    Handle(IMeshTools_MeshAlgo) GetAlgo(GeomAbs_SurfaceType type,
        const IMeshTools_Parameters& parameters) const override {
        if (type==GeomAbs_BSplineSurface) return new ExportParametricMesh(requested_,budget_);
        return BRepMesh_MeshAlgoFactory::GetAlgo(type,parameters);
    }
private:
    double requested_;
    std::shared_ptr<ExportParametricBudget> budget_;
};

// CTO 15 Nov 15:47: where three fillets meet, the mesher leaves one collapsed
// (zero-area) triangle on the corner patch's degenerate edge. Remove such
// triangles from each freshly meshed face of the private export document.
// Nodes are kept, so edge polygons and node indices stay valid; a face whose
// triangles would all be removed is left unchanged. Returns every collapsed
// triangle found (left out, split into a neighbour or kept); no caller uses it.
#ifdef DEBUG
// CTO 15 Dec 03:58: the same export with the weld and without it (the old pass left the
// sliver out) must enclose the same volume; XCTest turns the weld off with this switch.
std::atomic<bool> gDebugSliverWeldDisabled{false};
// Pass 15 Dec 09:03 (review 943c4c97 follow-up 1): one check must still see the refusal
// sentence; XCTest sets the export's under-floor time (seconds; below 0 = the real 10 s).
std::atomic<double> gDebugUnderFloorExportSeconds{-1.0};
#endif

// Fable review f7375c7d follow-ups 1 and 5: what the pass did, for the DEBUG line.
struct CollapsedExportTriangleCounts {
    Standard_Integer collapsed = 0;     // triangles found collapsed (left out, split or kept)
    Standard_Integer slivers = 0;       // of them: three different corners in one line
    Standard_Integer split = 0;         // slivers whose neighbour on the long edge was split
    Standard_Integer kept = 0;          // slivers with no neighbour on that edge, kept to stay closed
};

Standard_Integer RemoveCollapsedExportTriangles(
    const TopoDS_Shape& meshingShape,
    const std::shared_ptr<NativeExportState>& state,
    CollapsedExportTriangleCounts* counts = nullptr) {
    Standard_Integer removed = 0;
    for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
        ThrowIfCancelled(state);
        TopLoc_Location location;
        const Handle(Poly_Triangulation) mesh =
            BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
        if (mesh.IsNull() || !mesh->HasGeometry() || mesh->NbTriangles() <= 0) continue;
        const Standard_Integer count = mesh->NbTriangles();
        const Standard_Integer nodeCount = mesh->NbNodes();
        std::vector<Poly_Triangle> kept;
        kept.reserve(static_cast<std::size_t>(count));
        // CTO 14 Dec 19:08 (Rocket cone tips): a sliver whose three corners are
        // distinct and in one line closes a T-junction: one side has edges A-M
        // and M-B, the other side one triangle on A-B. Removing the sliver alone
        // leaves those three edges open, so the triangle on A-B is split at M.
        struct LineSliver { Standard_Integer a, b, m; Poly_Triangle triangle; };
        std::vector<LineSliver> slivers;
        Standard_Integer collapsedHere = 0;
        for (Standard_Integer index = 1; index <= count; ++index) {
            const Poly_Triangle triangle = mesh->Triangle(index);
            Standard_Integer n1 = 0, n2 = 0, n3 = 0;
            triangle.Get(n1, n2, n3);
            if (n1 < 1 || n2 < 1 || n3 < 1 || n1 > nodeCount || n2 > nodeCount || n3 > nodeCount) {
                kept.push_back(triangle);
                continue;
            }
            const gp_XYZ a = mesh->Node(n1).XYZ(), b = mesh->Node(n2).XYZ(), c = mesh->Node(n3).XYZ();
            const double ab = (b - a).SquareModulus(), ac = (c - a).SquareModulus(),
                bc = (c - b).SquareModulus();
            const double longest = std::max(ab, std::max(ac, bc));
            const double shortest = std::min(ab, std::min(ac, bc));
            const double confusion = Precision::Confusion() * Precision::Confusion();
            const bool collapsed = n1 == n2 || n1 == n3 || n2 == n3
                || !(longest > 0.0) || shortest <= confusion
                || !((b - a).Crossed(c - a).Modulus() > longest * 1e-10);
            if (!collapsed) {
                kept.push_back(triangle);
                continue;
            }
            ++collapsedHere;
            if (n1 != n2 && n1 != n3 && n2 != n3 && longest > 0.0 && shortest > confusion) {
                // Corners distinct, none on another: the middle one is opposite the longest edge.
                if (longest == ab) slivers.push_back({n1, n2, n3, triangle});
                else if (longest == ac) slivers.push_back({n1, n3, n2, triangle});
                else slivers.push_back({n2, n3, n1, triangle});
            }
        }
        // Follow-up 3: a sliver whose long edge lies on another sliver finds its neighbour only
        // after that one is split, so passes repeat until one splits nothing.
        std::vector<LineSliver> waiting = slivers;
#ifdef DEBUG
        if (gDebugSliverWeldDisabled.load(std::memory_order_acquire)) waiting.clear();
#endif
        for (bool progress = true; progress && !waiting.empty();) {
          progress = false;
          std::vector<LineSliver> unsplit;
          for (const LineSliver& sliver : waiting) {
            bool split = false;
            for (std::size_t k = 0; k < kept.size() && !split; ++k) {
                Standard_Integer t[3];
                kept[k].Get(t[0], t[1], t[2]);
                for (int e = 0; e < 3 && !split; ++e) {
                    const Standard_Integer u = t[e], v = t[(e + 1) % 3], w = t[(e + 2) % 3];
                    if (!((u == sliver.a && v == sliver.b) || (u == sliver.b && v == sliver.a))) continue;
                    if (w == sliver.m) continue;
                    // u -> v keeps its winding: (u, m, w) and (m, v, w).
                    kept[k] = Poly_Triangle(u, sliver.m, w);
                    kept.push_back(Poly_Triangle(sliver.m, v, w));
                    split = true;
                }
            }
            if (split) { progress = true; if (counts) ++counts->split; }
            else unsplit.push_back(sliver);
          }
          waiting.swap(unsplit);
        }
        // No triangle of this face on A-B (it lies on another face): keep the
        // sliver, a closed file beats one with a hole.
        for (const LineSliver& sliver : waiting) {
            kept.push_back(sliver.triangle);
            if (counts) ++counts->kept;
#if DEBUG
            const gp_Pnt pa = mesh->Node(sliver.a), pm = mesh->Node(sliver.m), pb = mesh->Node(sliver.b);
            NSLog(@"[NativeExportMeshDiagnostic] KEPT-SLIVER face-local (%.4f %.4f %.4f) (%.4f %.4f %.4f) (%.4f %.4f %.4f) location=%d",
                pa.X(), pa.Y(), pa.Z(), pm.X(), pm.Y(), pm.Z(), pb.X(), pb.Y(), pb.Z(), location.IsIdentity() ? 0 : 1);
#endif
        }
        if (counts) { counts->collapsed += collapsedHere; counts->slivers += static_cast<Standard_Integer>(slivers.size()); }
        const auto keptCount = static_cast<Standard_Integer>(kept.size());
        if (collapsedHere == 0 || keptCount == 0) continue;
        mesh->ResizeTriangles(keptCount, Standard_False);
        for (Standard_Integer index = 1; index <= keptCount; ++index) {
            mesh->SetTriangle(index, kept[static_cast<std::size_t>(index - 1)]);
        }
        removed += collapsedHere;
    }
    return removed;
}

// Round 9 R9-S17 (CTO 22 Nov 22:05, 23 Nov 00:55 A, Fine only): the whole scope
// was meshed with one fineness taken from its overall size, so a part alone came
// out finer than the same part inside the whole model. With an own-size floor
// (document units, > 0) each part, a direct child of the scope, is meshed at Fine
// by its own unplaced size, so it exports the same mesh whole or selected and
// copies that share one shape agree; the floor keeps a tiny part from blowing up
// the file. Without a floor (saved texture layouts) and at every other quality the
// scope stays one piece as before.
constexpr double kOwnSizeFloorMeters = 1.0e-5;

// Cone part 1's limit: the triangles `part` gets at Standard, which meshes the
// whole `scope` as one piece with Standard's chord coefficient and turn angle
// (Core3DExportStandardDeviationCoefficient and ...AngleDegrees, the one place
// Core3DViewController+ExportManager.mm also takes them from, CTO read 1 Dec
// 04:21 change D) and, when a face misses, retries at 0.25, 0.125 and 0.0625
// of it with interior control (refinementFactors below). Meshed on a copy with
// the same ladder, so the part's own mesh is untouched; 0 when the copy has no
// mesh.
const double kStandardDeviationCoefficient = Core3DExportStandardDeviationCoefficient;
const double kStandardDeviationAngleDegrees = Core3DExportStandardDeviationAngleDegrees;
std::int64_t StandardExportTriangles(
    const TopoDS_Shape& scope, const TopoDS_Shape& part,
    const std::shared_ptr<NativeExportState>& state) {
    Handle(Prs3d_Drawer) drawer = new Prs3d_Drawer();
    drawer->SetTypeOfDeflection(Aspect_TOD_RELATIVE);
    drawer->SetDeviationCoefficient(kStandardDeviationCoefficient);
    drawer->SetMaximalChordialDeviation(state->maximalChordialDeviation);
    const Standard_Real deflection = StdPrs_ToolTriangulatedShape::GetDeflection(scope, drawer);
    if (!std::isfinite(deflection) || deflection <= 0.0) { return 0; }
    BRepBuilderAPI_Copy copier(part, Standard_True, Standard_False);
    if (!copier.IsDone()) { return 0; }
    const TopoDS_Shape copied = copier.Shape();
    const Standard_Real angle = kStandardDeviationAngleDegrees * M_PI / 180.0;
    constexpr double standardFactors[] = {1.0, 0.25, 0.125, 0.0625};
    for (int attempt = 0; attempt < 4; ++attempt) {
        ThrowIfCancelled(state);
        if (attempt > 0) { BRepTools::Clean(copied); }
        const Standard_Real target = std::max(Precision::Confusion(), deflection * standardFactors[attempt]);
        BRepMesh_IncrementalMesh mesher;
        mesher.ChangeParameters().Deflection = target;
        mesher.ChangeParameters().Angle = angle;
        mesher.ChangeParameters().InParallel = Standard_True;
        if (attempt > 0) {
            mesher.ChangeParameters().DeflectionInterior = target;
            mesher.ChangeParameters().AngleInterior = angle;
            mesher.ChangeParameters().EnableControlSurfaceDeflectionAllSurfaces = Standard_True;
        }
        mesher.SetShape(copied);
        mesher.Perform();
        if (mesher.IsDone() && BRepTools::Triangulation(copied, deflection)) { break; }
    }
    std::int64_t triangles = 0;
    for (TopExp_Explorer faces(copied, TopAbs_FACE); faces.More(); faces.Next()) {
        TopLoc_Location location;
        const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
        if (!mesh.IsNull()) { triangles += mesh->NbTriangles(); }
    }
    return triangles;
}

void MeshPrivateExportSurfaces(
    const TopoDS_Shape& compound,
    const std::shared_ptr<NativeExportState>& state,
    const Message_ProgressRange& progress,
    const double ownSizeFloor = 0.0) {
    BRep_Builder builder;
    Message_ProgressScope whole(progress, "Prepare private export mesh", 4);
    Handle(Prs3d_Drawer) drawer = new Prs3d_Drawer();
    drawer->SetTypeOfDeflection(state->deflectionType);
    drawer->SetDeviationCoefficient(state->deviationCoefficient);
    drawer->SetDeviationAngle(state->deviationAngle);
    drawer->SetMaximalChordialDeviation(
        state->maximalChordialDeviation);
    const Standard_Real wholeDeflection =
        StdPrs_ToolTriangulatedShape::GetDeflection(
            compound,
            drawer);
    if (!std::isfinite(wholeDeflection) || wholeDeflection <= 0.0) {
        throw NativeExportFailure(
            Core3DNativeExportErrorMeshingFailed,
            "The mesh deflection is invalid.");
    }

    const bool qualityPreset = state->meshQuality != Core3DExportMeshQualityViewport;

    // Only analytic faces are remeshed. Mesh-only faces carry
    // authored triangles/UVs and never enter the mesher or Clean.
    // Everything here belongs to the deserialized private document.
    if (qualityPreset) {
        Standard_Integer faceCount = 0;
        for (TopExp_Explorer faces(compound, TopAbs_FACE); faces.More(); faces.Next()) {
            ThrowIfCancelled(state);
            if (++faceCount > 4096) {
                throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                    "Mesh quality presets support up to 4,096 faces. Use viewport quality for this model.");
            }
            const TopoDS_Face face = TopoDS::Face(faces.Current());
            if (!BRep_Tool::Surface(face).IsNull()) { BRepTools::Clean(face); }
        }
    }
    struct MeshPiece {
        TopoDS_Shape shape;
        Standard_Real deflection;
        Standard_Real angle;
    };
    std::vector<MeshPiece> pieces;
    const auto addPiece = [&](const TopoDS_Shape& source, const Standard_Real pieceDeflection,
                              const Standard_Real pieceAngle) {
        if (!qualityPreset) {
            pieces.push_back({source, pieceDeflection, pieceAngle});
            return;
        }
        TopoDS_Compound geometricFaces;
        builder.MakeCompound(geometricFaces);
        bool hasGeometricFaces = false;
        for (TopExp_Explorer faces(source, TopAbs_FACE); faces.More(); faces.Next()) {
            const TopoDS_Face face = TopoDS::Face(faces.Current());
            if (!BRep_Tool::Surface(face).IsNull()) {
                builder.Add(geometricFaces, face);
                hasGeometricFaces = true;
            }
        }
        if (hasGeometricFaces) { pieces.push_back({geometricFaces, pieceDeflection, pieceAngle}); }
    };
    const bool perPartFine = std::isfinite(ownSizeFloor) && ownSizeFloor > 0.0
        && state->deflectionType == Aspect_TOD_RELATIVE
        && state->meshQuality == Core3DExportMeshQualityFine
        && compound.ShapeType() == TopAbs_COMPOUND;
    if (perPartFine) {
        TopTools_MapOfShape seenParts;
        for (TopoDS_Iterator parts(compound); parts.More(); parts.Next()) {
            ThrowIfCancelled(state);
            const TopoDS_Shape part = parts.Value().Located(TopLoc_Location());
            if (!seenParts.Add(part)) { continue; }
            const Standard_Real own = StdPrs_ToolTriangulatedShape::GetDeflection(part, drawer);
            addPiece(part, std::max<Standard_Real>(
                std::isfinite(own) && own > 0.0 ? own : wholeDeflection, ownSizeFloor),
                state->deviationAngle);
        }
    } else if (state->meshQuality == Core3DExportMeshQualityLight
               && state->deflectionType == Aspect_TOD_RELATIVE) {
        // Light (game export step 2, CTO 30 Nov 04:07): ONE chord for the whole
        // model, Coarse's, and per part a turn angle by its size. A part's size
        // against the model's is its own relative deflection against the whole
        // one (both are 4 x coefficient x largest box side). Pieces per full turn
        // N = clamp(round(24 x part/model), 6, 24): a part half the model's size
        // keeps Coarse's 12, the biggest get up to 24, rivets and knurls 6.
        // Measured 30 Nov (real chest v3 / lamp v2 / crate, OBJ): x24 gives
        // 9,292 / 7,440 / 18,372 (Coarse 13,670 / 10,116 / 22,204); x36 put
        // the crate over the 20,000 game budget (21,722).
        // Groups (compounds) are opened so each part is sized on its own.
        constexpr double kLightSizeToPieces = 24.0, kLightMostPiecesPerTurn = 24.0, kLightFewestPiecesPerTurn = 6.0;
        TopTools_MapOfShape seenParts;
        std::vector<TopoDS_Shape> open{compound.Located(TopLoc_Location())};
        while (!open.empty()) {
            ThrowIfCancelled(state);
            const TopoDS_Shape shape = open.back();
            open.pop_back();
            if (shape.ShapeType() == TopAbs_COMPOUND) {
                for (TopoDS_Iterator children(shape); children.More(); children.Next())
                    open.push_back(children.Value().Located(TopLoc_Location()));
                continue;
            }
            if (!seenParts.Add(shape)) { continue; }
            const Standard_Real own = StdPrs_ToolTriangulatedShape::GetDeflection(shape, drawer);
            const double ratio = std::isfinite(own) && own > 0.0 ? std::min(1.0, own / wholeDeflection) : 1.0;
            const double piecesPerTurn = std::clamp(std::round(kLightSizeToPieces * ratio),
                kLightFewestPiecesPerTurn, kLightMostPiecesPerTurn);
            addPiece(shape, wholeDeflection, 2.0 * M_PI / piecesPerTurn);
        }
    } else {
        addPiece(compound, wholeDeflection, state->deviationAngle);
    }

    Message_ProgressScope piecesScope(whole.Next(4), "Refine export mesh",
        std::max<Standard_Integer>(1, static_cast<Standard_Integer>(pieces.size())));
    std::int64_t meshedNodes = 0, meshedTriangles = 0;
    CollapsedExportTriangleCounts sliverCounts;
    // Cone part 1 time limit, as the pass of 15 Dec 09:03 set it: only the time
    // of under-floor tries counts (not the ordinary meshing of other parts),
    // per part and for the whole export.
    std::chrono::steady_clock::duration underFloorExportSpent{};
    for (const MeshPiece& piece : pieces) {
        const TopoDS_Shape& meshingShape = piece.shape;
        const Standard_Real deflection = piece.deflection;
        const Standard_Real pieceAngle = piece.angle;
        Message_ProgressRange pieceRange = piecesScope.Next();
        if (!qualityPreset && BRepTools::Triangulation(meshingShape, deflection)) { continue; }
        // Four existing attempts stay byte-for-byte in order. STL, OBJ and glTF may
        // make a fifth, bounded original-surface parameter refinement attempt.
        const bool parametricRetry = qualityPreset
            && (state->exportType == ExportTypeStl
                || state->exportType == ExportTypeObj
                || state->exportType == ExportTypeGltf);
        // Viewport quality: one more attempt after clearing only the surface faces
        // whose kept mesh misses the requested deflection. The mesher reuses a
        // kept mesh up to about 10 % coarser, which the check below then refuses
        // (joined mug, 18 Nov: a saved Join's drawn ring face at 0.58 vs 0.532).
        const int maximumAttempts = qualityPreset ? (parametricRetry ? 5 : 4) : 2;
        Message_ProgressScope meshScope(pieceRange, "Refine export mesh", maximumAttempts);
        bool validMesh = false;
        // Cone part 1 (CTO 30 Nov 22:08; limit from the production pass 1 Dec
        // 01:00): at Fine per part the 0.5x and 0.25x retries may go under the
        // 0.01 mm floor for a face that missed (a small cone's side face is
        // meshed at about twice the asked fineness). Such a retry re-meshes the
        // whole part finer, so it stops, with the meshing sentence naming
        // Standard, when the part would pass both the fixed allowance below and
        // 3 x its Standard triangles, or its under-floor tries have used up the
        // part's or the export's time (only under-floor tries count). Only a try that would
        // repeat a floor-held target already tried goes under the floor; the
        // fifth (parametric) try keeps the old ladder's floor and, where its
        // test holds, runs instead of any under-floor try.
        constexpr double kUnderFloorMostStandardTimes = 3.0;
        // Row 2 (CTO 14 Dec 23:05; pass 15 Dec 09:03 item 4): a small part's valid Fine mesh
        // (Rocket: 4,116 triangles against a Standard 206) was refused by the 3x rule alone.
        // A part may always reach 30,000 triangles below the floor (Arcade: 27,906); FBX for
        // games and the Roblox GLB still step down to keep each part within 20,000.
        constexpr double kUnderFloorAlwaysAllowedTriangles = 30000.0;
        // 2 s of under-floor tries per part, 10 s per export (Sword, Chest: many identical
        // small parts used up one shared 2 s).
        constexpr auto kUnderFloorMostTime = std::chrono::seconds(2);
        constexpr auto kUnderFloorExportMostTime = std::chrono::seconds(10);
        std::chrono::steady_clock::duration underFloorPartSpent{};
        // Counted only when the part passes the fixed allowance (its meshing
        // cannot be stopped by Cancel or the time limit, so skip it when it is
        // not needed).
        std::int64_t standardTriangles = -1;
        // Change A: the floor-held targets this part already tried (plain
        // mesher, attempts 0 to 3). A try goes under the floor only when its
        // floor-held target is among them, so every target of the old tries 1
        // to 4 is still tried, in the same order, before any under-floor try.
        // The old fifth (parametric) try comes first too: when its own test
        // holds before the first under-floor try, that try is skipped and the
        // fifth try runs as before (re-read 1 Dec 10:50).
        std::vector<double> triedTargets;
        const auto refuseUnderFloor = [] {
            throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                "The committed geometry could not be meshed within the requested quality. "
                "Choose Standard and export again.");
        };
        // The fifth try's own test: a face of the mesh this part has now
        // misses the requested deflection and lies on a bilinear (twisted
        // flat) surface.
        const auto parametricTryApplies = [&]() {
            for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
                ThrowIfCancelled(state);
                const auto face = TopoDS::Face(faces.Current());
                const auto spline = Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(face));
                if (!BRepTools::Triangulation(face, deflection) && ExportBilinearSurface(spline)) { return true; }
            }
            return false;
        };
        bool fifthTryChecked = false;
        for (int attempt = 0; attempt < maximumAttempts; ++attempt) {
            ThrowIfCancelled(state);
            // Keep the original first refinement and final fallback. Before
            // the final fourfold refinement step, try a half-sized step: a
            // transformed curved face may only narrowly miss the same proof.
            // Every accepted mesh still satisfies the requested deflection.
            if (attempt == 4 && !parametricTryApplies()) { break; }
            constexpr double refinementFactors[] = {1.0, 0.25, 0.125, 0.0625, 0.0625};
            // R9-S17 follow-up (a) (CTO 23 Nov 18:54), Fine per part only: the
            // first retry asks for the requested fineness again with interior
            // control before any refinement, the deepest refinement is 4x, not
            // 16x, and no retry goes below the 0.01 mm floor. Viewport,
            // Standard, Coarse and saved texture layouts keep the row above.
            constexpr double perPartFactors[] = {1.0, 1.0, 0.5, 0.25, 0.25};
            const double factor = perPartFine ? perPartFactors[attempt] : refinementFactors[attempt];
            double target = attempt == 0 || !qualityPreset ? deflection
                : std::max(Precision::Confusion(), deflection * factor);
            bool underFloor = false;
            if (perPartFine) {
                const double floored = std::max(target, std::min(deflection, ownSizeFloor));
                underFloor = attempt >= 2 && attempt < 4 && floored > target
                    && std::find(triedTargets.begin(), triedTargets.end(), floored) != triedTargets.end();
                if (!underFloor) { target = floored; }
                if (attempt < 4) { triedTargets.push_back(target); }
            }
            // Cone part 1, re-read 1 Dec 10:50 (change A, the fifth try):
            // before this part's first under-floor try, the old ladder's
            // fifth-try test is applied to the mesh the last floor-held try
            // left. If it holds, the under-floor tries are skipped and the
            // fifth try runs as it did before, so a part that exports today
            // gets today's mesh.
            if (underFloor && !fifthTryChecked) {
                fifthTryChecked = true;
                if (parametricRetry && parametricTryApplies()) { attempt = 3; continue; }
            }
            if (attempt > 0 && !qualityPreset) {
                bool cleared = false;
                for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
                    ThrowIfCancelled(state);
                    const auto face = TopoDS::Face(faces.Current());
                    if (!BRep_Tool::Surface(face).IsNull() && !BRepTools::Triangulation(face, deflection)) {
                        BRepTools::Clean(face);
                        cleared = true;
                    }
                }
                if (!cleared) break;
            } else if (attempt > 0) { BRepTools::Clean(meshingShape); }
            std::optional<std::chrono::steady_clock::time_point> underFloorDeadline;
            auto underFloorStarted = std::chrono::steady_clock::now();
            const auto spendUnderFloor = [&] {
                const auto now = std::chrono::steady_clock::now();
                underFloorPartSpent += now - underFloorStarted;
                underFloorExportSpent += now - underFloorStarted;
                underFloorStarted = now;
            };
            if (underFloor) {
                using Clock = std::chrono::steady_clock;
                auto exportLimit = std::chrono::duration_cast<Clock::duration>(kUnderFloorExportMostTime);
#ifdef DEBUG
                if (const double seconds = gDebugUnderFloorExportSeconds.load(std::memory_order_acquire); seconds >= 0) {
                    exportLimit = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(seconds));
                }
#endif
                const auto left = std::min(
                    std::chrono::duration_cast<Clock::duration>(kUnderFloorMostTime) - underFloorPartSpent,
                    exportLimit - underFloorExportSpent);
                if (left <= Clock::duration::zero()) { refuseUnderFloor(); }
                underFloorDeadline = underFloorStarted + left;
            }
            // Cone part 2 (CTO 30 Nov 22:08): Viewport's one retry asks for half
            // the deflection, not the same again (a small cone's side face is
            // meshed at about twice the asked deflection and missed both times).
            if (!qualityPreset && attempt > 0) { target = deflection * 0.5; }
            BRepMesh_IncrementalMesh mesher;
            mesher.ChangeParameters().Deflection = target;
            mesher.ChangeParameters().Angle = pieceAngle;
            mesher.ChangeParameters().InParallel = Standard_True;
            bool controlInterior = attempt > 0;
#ifdef DEBUG
            controlInterior = controlInterior || state->debugInitialInteriorControl;
#endif
            if (controlInterior) {
                mesher.ChangeParameters().DeflectionInterior = target;
                mesher.ChangeParameters().AngleInterior = pieceAngle;
                mesher.ChangeParameters().EnableControlSurfaceDeflectionAllSurfaces = Standard_True;
            }
            mesher.SetShape(meshingShape);
            Handle(NativeExportDeadlineProgress) deadlineProgress = underFloor
                ? new NativeExportDeadlineProgress(&state->cancelled, *underFloorDeadline) : nullptr;
            Message_ProgressScope deadlineScope(
                deadlineProgress.IsNull() ? Message_ProgressRange() : deadlineProgress->Start(),
                "Refine export mesh under the floor", 1);
            const Message_ProgressRange attemptRange = underFloor ? deadlineScope.Next(1) : meshScope.Next(1);
            if (attempt == 4) {
                Handle(IMeshTools_Context) context = new BRepMesh_Context();
                context->SetFaceDiscret(new BRepMesh_FaceDiscret(new ExportParametricFactory(deflection)));
                mesher.Perform(context, attemptRange);
            } else {
                mesher.Perform(attemptRange);
            }
            ThrowIfCancelled(state);
            if (underFloor) {
                spendUnderFloor();
                if (deadlineProgress->TimeIsUp()) {
#if DEBUG
                    NSLog(@"[NativeExportMeshDiagnostic] underFloor attempt=%d time is up", attempt);
#endif
                    refuseUnderFloor();
                }
                std::int64_t pieceTriangles = 0;
                for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
                    TopLoc_Location location;
                    const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
                    if (!mesh.IsNull()) { pieceTriangles += mesh->NbTriangles(); }
                }
#if DEBUG
                NSLog(@"[NativeExportMeshDiagnostic] underFloor attempt=%d target=%.17g standardTriangles=%lld "
                      "pieceTriangles=%lld done=%d valid=%d secondsLeft=%.3f",
                    attempt, target, static_cast<long long>(standardTriangles),
                    static_cast<long long>(pieceTriangles), mesher.IsDone(),
                    BRepTools::Triangulation(meshingShape, deflection),
                    std::chrono::duration<double>(*underFloorDeadline - std::chrono::steady_clock::now()).count());
#endif
                if (pieceTriangles > kUnderFloorAlwaysAllowedTriangles) {
                    if (standardTriangles < 0) {
                        standardTriangles = StandardExportTriangles(compound, meshingShape, state);
                        spendUnderFloor();
                    }
                    if (pieceTriangles > kUnderFloorMostStandardTimes * static_cast<double>(standardTriangles)) {
                        refuseUnderFloor();
                    }
                }
            }
            if (qualityPreset) {
                std::int64_t nodes = meshedNodes, triangles = meshedTriangles;
                for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
                    ThrowIfCancelled(state);
                    TopLoc_Location location;
                    const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
                    if (!mesh.IsNull()) { nodes += mesh->NbNodes(); triangles += mesh->NbTriangles(); }
                    if (nodes > kMaximumSTLNodes || triangles > kMaximumSTLTriangles) {
                        throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                            "The export mesh is too detailed. Choose a coarser quality or export fewer objects.");
                    }
                }
            }
            validMesh = mesher.IsDone() && BRepTools::Triangulation(meshingShape, deflection);
#if DEBUG
            if (!validMesh || attempt > 0 || state->debugInitialInteriorControl) {
                NSLog(@"[NativeExportMeshDiagnostic] attempt=%d valid=%d done=%d flags=%d target=%.17g requested=%.17g",
                    attempt, validMesh, mesher.IsDone(), mesher.GetStatusFlags(), target, deflection);
                Standard_Integer diagnosticFace = 0;
                for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More() && diagnosticFace < 16; faces.Next()) {
                    TopLoc_Location location;
                    const auto face = TopoDS::Face(faces.Current());
                    const auto mesh = BRep_Tool::Triangulation(face, location);
                    const auto diagnosticSpline=Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(face));
                    NSLog(@"[NativeExportMeshDiagnostic] face=%d mesh=%d deflection=%.17g nodes=%d triangles=%d valid=%d bilinear=%d",
                        ++diagnosticFace, !mesh.IsNull(), mesh.IsNull() ? -1.0 : mesh->Deflection(),
                        mesh.IsNull() ? 0 : mesh->NbNodes(), mesh.IsNull() ? 0 : mesh->NbTriangles(),
                        BRepTools::Triangulation(face, deflection),ExportBilinearSurface(diagnosticSpline));
                }
            }
#endif
            if (validMesh) { break; }
        }
        if (!validMesh) {
            throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                "The committed geometry could not be meshed within the requested quality.");
        }
        if (qualityPreset) {
            RemoveCollapsedExportTriangles(meshingShape, state, &sliverCounts);
            for (TopExp_Explorer faces(meshingShape, TopAbs_FACE); faces.More(); faces.Next()) {
                TopLoc_Location location;
                const auto mesh = BRep_Tool::Triangulation(TopoDS::Face(faces.Current()), location);
                if (!mesh.IsNull()) { meshedNodes += mesh->NbNodes(); meshedTriangles += mesh->NbTriangles(); }
            }
        }
    }
    // Desk lamp E-MID (17 Nov): at Viewport quality the private document keeps
    // the display mesh, which carries the same collapsed fillet-corner
    // triangles; leave them out here too, as the presets, STL, FBX and USDZ do.
    if (state->meshQuality == Core3DExportMeshQualityViewport) {
        RemoveCollapsedExportTriangles(compound, state, &sliverCounts);
    }
#if DEBUG
    // One line per export (Fable review f7375c7d follow-ups 1 and 5): collapsed triangles found,
    // of them slivers in one line, split into their neighbour, kept (no neighbour on the long edge).
    NSLog(@"[NativeExportMeshDiagnostic] EXPORT-SLIVERS quality=%d collapsed=%d slivers=%d split=%d kept=%d",
        static_cast<int>(state->meshQuality), sliverCounts.collapsed, sliverCounts.slivers,
        sliverCounts.split, sliverCounts.kept);
    NSLog(@"[NativeExportMeshDiagnostic] UNDER-FLOOR-TIME quality=%d seconds=%.3f",
        static_cast<int>(state->meshQuality), std::chrono::duration<double>(underFloorExportSpent).count());
#endif
    ThrowIfCancelled(state);

    if (state->meshQuality != Core3DExportMeshQualityViewport) {
        std::int64_t nodes = 0, triangles = 0;
        for (TopExp_Explorer faces(compound, TopAbs_FACE); faces.More(); faces.Next()) {
            ThrowIfCancelled(state);
            TopLoc_Location location;
            const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(
                TopoDS::Face(faces.Current()), location);
            if (mesh.IsNull()) {
                throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                    "An export face has no mesh.");
            }
            nodes += mesh->NbNodes();
            triangles += mesh->NbTriangles();
            if (nodes > kMaximumSTLNodes || triangles > kMaximumSTLTriangles) {
                throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                    "The export mesh is too detailed. Choose a coarser quality or export fewer objects.");
            }
        }
    }

}

NativeExportResult RunNativeExport(
    const std::shared_ptr<NativeExportState>& state) noexcept {
    NativeExportResult result;
    Handle(OcctDocument) document;
    try {
        OCC_CATCH_SIGNALS
        ThrowIfCancelled(state);

        const std::filesystem::path packageRoot(state->packageRootPath);
        std::error_code fileError;
        if (!std::filesystem::is_directory(packageRoot, fileError)
            || fileError
            || !std::filesystem::is_empty(packageRoot, fileError)
            || fileError) {
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The native export directory is not empty.");
        }

        Handle(Message_ProgressIndicator) progress =
            new NativeExportProgress(&state->cancelled);
        const char *progressName = state->exportType == ExportTypeStl
            ? "STL export"
            : (state->exportType == ExportTypeStep
                ? "STEP export"
                : "OBJ export");
        Message_ProgressScope whole(
            progress->Start(),
            progressName,
            11);

        document = new OcctDocument();
        if (!document->OpenPrivateExportSnapshot(
                state->snapshotPath,
                whole.Next(1))) {
            ThrowIfCancelled(state);
            throw NativeExportFailure(
                Core3DNativeExportErrorSnapshotOpenFailed,
                "The private export snapshot could not be opened.");
        }
        ThrowIfCancelled(state);

        if (state->sourceScene) {
            // The live snapshot carries only current SYEB derivatives. Keep
            // export fail-closed before touching the empty package staging
            // root; the caller's previous destination remains outside this
            // private-snapshot transaction and is therefore preserved on any
            // stale/malformed derivative or downstream encoder failure.
            if (!core3d::scene::IsValidSceneSnapshot(*state->sourceScene)) {
                throw NativeExportFailure(
                    Core3DNativeExportErrorInvalidState,
                    "The committed appearance export derivative is invalid.");
            }
            core3d::scene::PrivateExportDerivativeFailure derivativeFailure;
            // Cone part 3: the derivative builder returns null on any exception;
            // keep the meshing step's own sentence so USDZ, FBX and GLB say what
            // STL says instead of the final-UV sentence.
            std::optional<NativeExportFailure> meshingFailure;
            if (state->meshQuality == Core3DExportMeshQualityViewport) {
                result.scene = state->sourceScene;
#ifdef DEBUG
                std::lock_guard<std::mutex> debugLock(state->debugE4Mutex);
                state->debugE4Observation.failureStage =
                    "viewport-no-private-derivative";
#endif
            } else {
#ifdef DEBUG
                core3d::scene::DebugPrivateExportDecalObservation observation;
                const auto cacheBefore =
                    core3d::decal_layer::bake::publication::DebugInventory();
                std::function<void(core3d::scene::DebugPrivateExportPhase)>
                    phaseObserver;
                {
                    std::lock_guard<std::mutex> phaseLock(
                        state->debugE4PhaseMutex);
                    if (state->debugE4PausePhase
                            != Core3DDebugE4ExportPhaseNone) {
                        phaseObserver = [state](
                            const core3d::scene::DebugPrivateExportPhase phase) {
                            ReachDebugE4Phase(state, phase);
                        };
                    }
                }
#endif
                result.scene = core3d::scene::OcctSceneSnapshotBuilder::
                    BuildPrivateExportDerivative(
                        document, *state->sourceScene,
                        state->selectedObjectsOnly,
                        [&](const TopoDS_Shape& shape) {
                            try {
                                MeshPrivateExportSurfaces(
                                    shape, state, whole.Next(4),
                                    kOwnSizeFloorMeters / state->sourceScene->metersPerUnit);
                            } catch (const NativeExportFailure& failure) {
                                meshingFailure.emplace(failure);
                                throw;
                            }
                        }, [&] {
                            return state->cancelled.load(
                                std::memory_order_acquire);
                        }, &derivativeFailure
#ifdef DEBUG
                        , state->debugE4Fault, &observation, phaseObserver
#endif
                        );
#ifdef DEBUG
                const auto cacheAfter =
                    core3d::decal_layer::bake::publication::DebugInventory();
                std::lock_guard<std::mutex> debugLock(state->debugE4Mutex);
                state->debugE4Observation = std::move(observation);
                state->debugE4CacheBefore = cacheBefore;
                state->debugE4CacheAfter = cacheAfter;
#endif
            }
            std::size_t decodedTextureBytes = 0;
            std::size_t decodedTextureLimitBytes = 0;
            const bool decodedTextureMeasurement =
                core3d::scene::ConsumePrivateExportTextureInstallRefusal(
                    decodedTextureBytes, decodedTextureLimitBytes);
            const bool decodedTextureBudgetRefusal = !result.scene
                && decodedTextureMeasurement;
#ifdef DEBUG
            if (decodedTextureLimitBytes != 0) {
                std::lock_guard<std::mutex> debugLock(state->debugE4Mutex);
                state->debugTextureInstallDecodedBytes = decodedTextureBytes;
                state->debugTextureInstallDecodedLimitBytes =
                    decodedTextureLimitBytes;
            }
#endif
            ThrowIfCancelled(state);
            if (!result.scene
                || !core3d::scene::IsValidSceneSnapshot(*result.scene)) {
                if (derivativeFailure.decalCoverageStatus.has_value()) {
                    const char* const cause = DecalCoverageFailureCause(
                        *derivativeFailure.decalCoverageStatus);
                    if (cause != nullptr && derivativeFailure.stage != nullptr) {
                        result.failureStage = derivativeFailure.stage;
                        result.failureCause = cause;
                        throw NativeExportFailure(
                            Core3DNativeExportErrorDecalCoverageRefused,
                            "Native decal coverage was refused.");
                    }
                }
                if (decodedTextureBudgetRefusal) {
                    result.failureStage = "texture-install-decoded-budget";
                    result.failureCause = "decoded-texture-budget-exceeded";
                    result.decodedTextureBytes = decodedTextureBytes;
                    result.decodedTextureLimitBytes = decodedTextureLimitBytes;
                    throw NativeExportFailure(
                        Core3DNativeExportErrorMeshingFailed,
                        "This export exceeds the decoded texture safety limit. "
                        "Reduce the saved atlas resolution or export fewer "
                        "painted objects.");
                }
                if (meshingFailure) { throw *meshingFailure; }
                throw NativeExportFailure(Core3DNativeExportErrorMeshingFailed,
                    "The private final-UV GLB appearance could not be prepared safely.");
            }
        } else {
        const Handle(TDocStd_Document)& ocafDocument = document->Document();
        if (ocafDocument.IsNull()
            || ocafDocument->HasOpenCommand()
            || !XCAFDoc_DocumentTool::CheckShapeTool(
                ocafDocument->Main())) {
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The private export document is incomplete.");
        }
		const OcctGeometryExportFormat geometryExportFormat =
			state->exportType == ExportTypeObj
				? OcctGeometryExportFormat::Obj
				: state->exportType == ExportTypeStl
					? OcctGeometryExportFormat::Stl
					: OcctGeometryExportFormat::Step;
		if (!document->CanExportGeometry(geometryExportFormat)
			&& !document->IsGeometryDocumentEmpty()) {
			throw NativeExportFailure(
				Core3DNativeExportErrorInvalidState,
				"The geometry representation cannot be exported in this format.");
		}
        ocafDocument->SetUndoLimit(1);
        ocafDocument->NewCommand();
        if (!ocafDocument->HasOpenCommand()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The private export transaction could not be opened.");
        }
        if (!ApplyPrivateExportTransforms(document, state, whole.Next(1))) {
            ThrowIfCancelled(state);
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The committed transforms could not be applied.");
        }
        ThrowIfCancelled(state);

        const Handle(XCAFDoc_ShapeTool) shapeTool =
            XCAFDoc_DocumentTool::ShapeTool(ocafDocument->Main());
        TDF_LabelSequence freeLabels;
        shapeTool->GetFreeShapes(freeLabels);
        if (freeLabels.IsEmpty()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorNoGeometry,
                "There is no committed geometry to export.");
        }
        TDF_LabelSequence rootLabels;
        std::set<std::string> matchedSelectedIdentifiers;
        // A part the user hid (its own visibility, a hidden layer, or a
        // suppressed Repeat copy) is left out, by the viewer's own rule
        // (OcctViewer EffectiveVisibility), as FBX and USDZ already do from
        // the scene's visible render items. Selected exports admit only
        // visible parts before this point.
        Handle(XCAFDoc_LayerTool) layerTool;
        if (XCAFDoc_DocumentTool::CheckLayerTool(ocafDocument->Main())) {
            layerTool = XCAFDoc_DocumentTool::LayerTool(ocafDocument->Main());
        }
        core3d::pattern_owner::RetainedPresentationIndex retainedPresentation;
        if (!state->usesSelectedRoots
            && !core3d::pattern_owner::CaptureRetainedPresentationIndex(
                ocafDocument, retainedPresentation)) {
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The hidden parts of this model could not be read.");
        }
        const auto isShownPart = [&](const TDF_Label& label) -> bool {
            bool layersVisible = true;
            TDF_LabelSequence layers;
            if (!layerTool.IsNull() && layerTool->GetLayers(label, layers)) {
                for (TDF_LabelSequence::Iterator layer(layers); layer.More(); layer.Next()) {
                    if (!layerTool->IsVisible(layer.Value())) { layersVisible = false; break; }
                }
            }
            return core3d::pattern_owner::EffectiveVisibility(
                XCAFDoc_ColorTool::IsVisible(label) == Standard_True, layersVisible,
                core3d::pattern_owner::StateForEntityIdentifier(
                    retainedPresentation, document->EntityIdentifierForLabel(label)));
        };
        for (Standard_Integer index = 1;
             index <= freeLabels.Length();
             ++index) {
            ThrowIfCancelled(state);
            const TDF_Label& label = freeLabels.Value(index);
            if (shapeTool->GetShape(label).IsNull()) {
                continue;
            }
            if (!state->usesSelectedRoots && !isShownPart(label)) {
                continue;
            }
            if (state->usesSelectedRoots) {
                const std::string identifier = document->EntityIdentifierForLabel(label);
                if (state->selectedEntityIdentifiers.count(identifier) == 0) {
                    continue;
                }
                if (!matchedSelectedIdentifiers.insert(identifier).second) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidState,
                        "A selected export identity matches more than one object.");
                }
            }
            rootLabels.Append(label);
        }
        if (state->usesSelectedRoots
            && matchedSelectedIdentifiers != state->selectedEntityIdentifiers) {
            throw NativeExportFailure(
                Core3DNativeExportErrorInvalidState,
                "The private document does not contain the exact selected objects.");
        }
        if (rootLabels.IsEmpty()) {
            throw NativeExportFailure(
                Core3DNativeExportErrorNoGeometry,
                "There is no valid committed geometry to export.");
        }

        if (state->exportType == ExportTypeStep) {
            // Fix list A8 (CTO 30 Nov 10:07): STEP holds solid parts only. A
            // mesh part is left out of the file instead of refusing STEP for
            // the whole model; a group keeps its solid parts. Only this
            // private snapshot's open export transaction is touched.
            TDF_LabelSequence solidRoots;
            std::function<void(const TDF_Label&, int)> dropMeshComponents =
                [&](const TDF_Label& assembly, const int depth) {
                if (depth > 64) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                        "A group of this model is nested too deeply for STEP.");
                }
                TDF_LabelSequence components;
                XCAFDoc_ShapeTool::GetComponents(assembly, components, Standard_False);
                for (TDF_LabelSequence::Iterator component(components);
                     component.More(); component.Next()) {
                    const Standard_Integer kinds =
                        document->GeometryKindsForRoot(component.Value());
                    if (kinds == 0) {
                        throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                            "A part of this model could not be read for STEP.");
                    }
                    if ((kinds & OcctRootHoldsSolid) == 0) {
                        shapeTool->RemoveComponent(component.Value());
                        continue;
                    }
                    if ((kinds & OcctRootHoldsMesh) != 0) {
                        TDF_Label referred;
                        if (!XCAFDoc_ShapeTool::GetReferredShape(component.Value(), referred)
                            || !XCAFDoc_ShapeTool::IsAssembly(referred)) {
                            throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                                "A part of this model could not be read for STEP.");
                        }
                        dropMeshComponents(referred, depth + 1);
                    }
                }
            };
            bool droppedInsideGroup = false;
            for (TDF_LabelSequence::Iterator root(rootLabels); root.More(); root.Next()) {
                const Standard_Integer kinds = document->GeometryKindsForRoot(root.Value());
                if (kinds == 0) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                        "A part of this model could not be read for STEP.");
                }
                if ((kinds & OcctRootHoldsSolid) == 0) {
                    continue;
                }
                if ((kinds & OcctRootHoldsMesh) != 0) {
                    if (!XCAFDoc_ShapeTool::IsAssembly(root.Value())) {
                        throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                            "A part of this model could not be read for STEP.");
                    }
                    dropMeshComponents(root.Value(), 0);
                    droppedInsideGroup = true;
                }
                solidRoots.Append(root.Value());
            }
            if (droppedInsideGroup) {
                shapeTool->UpdateAssemblies();
            }
            if (solidRoots.IsEmpty()) {
                throw NativeExportFailure(
                    Core3DNativeExportErrorNoGeometry,
                    "STEP holds solid parts only, and this model has only mesh parts to export.");
            }
            rootLabels = solidRoots;
            // A root part with no name of its own (a Case) gets the name
            // Objects shows for it ("Case 1"), so the STEP PRODUCT carries
            // it. Only this private snapshot's open export transaction is
            // touched; parts with their own name keep it (lamp F10).
            if (!state->partNames.empty()) {
                for (TDF_LabelSequence::Iterator root(rootLabels); root.More(); root.Next()) {
                    const TDF_Label& label = root.Value();
                    const auto named = state->partNames.find(
                        document->EntityIdentifierForLabel(label));
                    if (named == state->partNames.end()) {
                        continue;
                    }
                    Handle(TDataStd_Name) own;
                    if (label.FindAttribute(TDataStd_Name::GetID(), own)) {
                        TCollection_AsciiString text(own->Get());
                        text.LeftAdjust();
                        text.RightAdjust();
                        if (!text.IsEmpty()) {
                            continue;
                        }
                    }
                    TDataStd_Name::Set(label, TCollection_ExtendedString(
                        named->second.c_str(), Standard_True));
                }
            }
            WriteSTEP(
                state,
                document,
                ocafDocument,
                rootLabels,
                whole.Next(9));
        } else {
            TopoDS_Compound compound;
            BRep_Builder builder;
            builder.MakeCompound(compound);
            for (Standard_Integer index = 1;
                 index <= rootLabels.Length();
                 ++index) {
                ThrowIfCancelled(state);
                const TopoDS_Shape shape = shapeTool->GetShape(
                    rootLabels.Value(index));
                builder.Add(compound, shape);
            }

            Standard_Real floorMetersPerUnit = 0.001;
            if (!XCAFDoc_DocumentTool::GetLengthUnit(ocafDocument, floorMetersPerUnit)
                || !std::isfinite(floorMetersPerUnit) || floorMetersPerUnit <= 0.0) {
                floorMetersPerUnit = 0.001;
            }
            MeshPrivateExportSurfaces(compound, state, whole.Next(4),
                kOwnSizeFloorMeters / floorMetersPerUnit);

            if (state->exportType == ExportTypeStl) {
                Standard_Real metersPerUnit = 0.001;
                if (!XCAFDoc_DocumentTool::GetLengthUnit(ocafDocument, metersPerUnit)) {
                    metersPerUnit = 0.001;
                }
                const double millimetersPerUnit = metersPerUnit * 1000.0;
                if (!std::isfinite(millimetersPerUnit) || millimetersPerUnit <= 0.0) {
                    throw NativeExportFailure(Core3DNativeExportErrorInvalidState,
                        "The STL source unit cannot be represented in millimeters.");
                }
                Message_ProgressScope stlScope(
                    whole.Next(5),
                    "Binary STL export",
                    2);
                // Per part: its entity, how many faces it has (in the compound's
                // order) and whether the model already holds it closed (every
                // face in a shell whose every edge has two faces).
                std::vector<std::int64_t> facesPerPart;
                std::vector<STLPartRange> partRanges;
                for (Standard_Integer index = 1; index <= rootLabels.Length(); ++index) {
                    const TopoDS_Shape partShape = shapeTool->GetShape(rootLabels.Value(index));
                    STLPartRange range;
                    range.entity = document->EntityIdentifierForLabel(rootLabels.Value(index));
                    std::int64_t faces = 0, facesInShells = 0;
                    for (TopExp_Explorer f(partShape, TopAbs_FACE); f.More(); f.Next()) { ++faces; }
                    for (TopExp_Explorer sh(partShape, TopAbs_SHELL); sh.More(); sh.Next()) {
                        const TopoDS_Shell shell = TopoDS::Shell(sh.Current());
                        if (!BRep_Tool::IsClosed(shell)) { range.closedInModel = false; }
                        for (TopExp_Explorer f(shell, TopAbs_FACE); f.More(); f.Next()) { ++facesInShells; }
                    }
                    if (facesInShells != faces) { range.closedInModel = false; }
                    facesPerPart.push_back(faces);
                    partRanges.push_back(range);
                }
                const Handle(Poly_Triangulation) stlMesh =
                    BuildBinarySTLMesh(
                        compound,
                        millimetersPerUnit,
                        state,
                        stlScope.Next(1),
                        &facesPerPart,
                        &partRanges);
                state->stlPartRanges = partRanges;
                const OSD_Path outputPath(
                    TCollection_AsciiString(state->primaryPath.c_str()));
                const bool writerSucceeded = RWStl::WriteBinary(
                    stlMesh,
                    outputPath,
                    stlScope.Next(1));
                ThrowIfCancelled(state);
                if (!writerSucceeded) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorWriterFailed,
                        "The STL writer reported a failure.");
                }
#ifdef DEBUG
                if (state->debugCorruptSTLTriangleCount.load(
                        std::memory_order_acquire)
                    && !CorruptSTLTriangleCountForDebug(state)) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInternalFailure,
                        "The STL corruption test seam could not be applied.");
                }
#endif
                if (!ValidateBinarySTLArtifact(
                        state,
                        stlMesh->NbTriangles())) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidArtifact,
                        "The STL writer produced an invalid binary artifact.");
                }
            } else if (state->exportType == ExportTypeObj) {
                const auto decalClosure =
                    core3d::decal_layer::persistence::ReadExportClosure(
                        ocafDocument,
                        rootLabels,
                        [&state]() noexcept {
                            return state->cancelled.load(
                                std::memory_order_acquire);
                        });
                if (decalClosure
                    == core3d::decal_layer::persistence::ExportClosureState::Cancelled) {
                    ThrowIfCancelled(state);
                }
                if (decalClosure
                    != core3d::decal_layer::persistence::ExportClosureState::Absent) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidState,
                        "The committed decal appearance cannot be exported to OBJ safely.");
                }
                // OBJ/MTL/image writing runs only after the private document
                // has passed the same committed-appearance admission above.
                // The writer never receives a stale live-document pointer and
                // publishes the staged directory only after bundle validation.
                TColStd_IndexedDataMapOfStringString fileInfo;
                fileInfo.Add("Author", "Shapeyard 3D");
                const std::vector<TDF_Label> presetMaterials =
                    BridgeMetalPresetMaterials(document, ocafDocument, rootLabels);
                const bool bridgedLegacySurfaceColor =
                    BridgeLegacySurfaceColors(
                    document,
                    ocafDocument,
                    rootLabels,
                    "The OBJ color table is unavailable.");
                ValidatedOBJWriter writer(state);
                writer.MarkPresetMaterials(presetMaterials);
                if (!state->partNames.empty()) {
                    for (TDF_LabelSequence::Iterator root(rootLabels); root.More(); root.Next()) {
                        const auto named = state->partNames.find(
                            document->EntityIdentifierForLabel(root.Value()));
                        if (named != state->partNames.end()) {
                            writer.NameUnnamedPart(root.Value(), named->second);
                        }
                    }
                }
                writer.PrepareNestedLocationStyles(ocafDocument, rootLabels);
                const bool writerSucceeded = writer.Perform(
                    ocafDocument,
                    rootLabels,
                    nullptr,
                    fileInfo,
                    whole.Next(5));
                ThrowIfCancelled(state);
                if (!writerSucceeded) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorWriterFailed,
                        "The OBJ writer reported a failure.");
                }
                writer.PreservePositions();
                if (!EnsureOBJMaterialLibrary(state)) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ writer did not produce the required "
                        "material library.");
                }
                if (bridgedLegacySurfaceColor
                    && !PlaceOBJMaterialLibraryReferenceFirst(state)) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ material library reference could not be "
                        "placed first.");
                }
#ifdef DEBUG
                if (state->debugOmitTextureReferences.load(
                        std::memory_order_acquire)
                    && !OmitTextureReferencesForDebug(state)) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInternalFailure,
                        "The texture-omission test seam could not be applied.");
                }
#endif
                PreserveOBJMaterialScalars(state, writer);
                RenameOBJMaterialSections(state, writer);
                if (!ValidateOBJArtifact(
                        state,
                        writer.ExpectedTextureCount())) {
                    throw NativeExportFailure(
                        Core3DNativeExportErrorInvalidArtifact,
                        "The OBJ writer produced an incomplete artifact bundle.");
                }
            } else {
                throw NativeExportFailure(
                    Core3DNativeExportErrorInvalidState,
                    "The native export format is unsupported.");
            }
        }

        }

        ThrowIfCancelled(state);
        result.succeeded = true;
    } catch (const NativeExportFailure& failure) {
        result.errorCode = failure.Code();
        result.message = failure.what();
    } catch (const Standard_Failure& failure) {
        result.errorCode = state->cancelled.load(std::memory_order_acquire)
            ? Core3DNativeExportErrorCancelled
            : Core3DNativeExportErrorInternalFailure;
        result.message = failure.GetMessageString();
    } catch (const std::bad_alloc&) {
        result.errorCode = Core3DNativeExportErrorInternalFailure;
        result.message = "The native export ran out of memory.";
    } catch (const std::exception& exception) {
        result.errorCode = state->cancelled.load(std::memory_order_acquire)
            ? Core3DNativeExportErrorCancelled
            : Core3DNativeExportErrorInternalFailure;
        result.message = exception.what();
    } catch (...) {
        result.errorCode = state->cancelled.load(std::memory_order_acquire)
            ? Core3DNativeExportErrorCancelled
            : Core3DNativeExportErrorInternalFailure;
        result.message = "The native export failed unexpectedly.";
    }

    if (!document.IsNull()) {
        document->ClosePrivateExportSnapshot();
        document.Nullify();
    }
    RemoveTreeNoThrow(state->snapshotCleanupPath);
    if (!result.succeeded || state->sourceScene) {
        RemoveTreeNoThrow(state->cleanupPath);
    }
#ifdef DEBUG
    {
        std::error_code snapshotError;
        std::error_code outputError;
        const bool snapshotExists = std::filesystem::exists(
            state->snapshotCleanupPath, snapshotError);
        const bool outputExists = std::filesystem::exists(
            state->cleanupPath, outputError);
        std::lock_guard<std::mutex> debugLock(state->debugE4Mutex);
        state->debugE4Observation.workerReturned = true;
        state->debugE4Observation.privateFilesClean = !snapshotError
            && !outputError && !snapshotExists && !outputExists;
        state->debugE4Observation.returnedScene = result.scene != nullptr;
    }
#endif
    return result;
}

NSString *ErrorDescription(const NativeExportResult& result) {
    if (!result.message.empty()) {
        return [NSString stringWithUTF8String:result.message.c_str()]
            ?: @"The native export failed.";
    }
    return @"The native export failed.";
}


#ifdef DEBUG
// This is a fixed analytic-face test oracle, not a production persistence digest.
std::string DebugExportBRep(const TopoDS_Shape& shape) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    BRepTools::Write(shape, stream, Standard_False, Standard_False,
                    TopTools_FormatVersion_VERSION_3);
    if (!stream || stream.str().empty() || stream.str().size() > 128 * 1024) {
        throw std::runtime_error("Invalid bounded export-probe BRep");
    }
    return stream.str();
}

std::string DebugExportAnalyticGeometry(const TopoDS_Face& face) {
    BRepTools_ShapeSet shapes(Standard_False, Standard_False);
    shapes.SetFormatNb(TopTools_FormatVersion_VERSION_3);
    // Add recursively inserts children before the root (OCCT 7.8). This fixture
    // has exactly one face, one wire, four edges and four vertices.
    const auto count = shapes.Add(face);
    if (count != 10) throw std::runtime_error("Unexpected probe topology");
    std::ostringstream locations;
    locations.imbue(std::locale::classic());
    shapes.Locations().Write(locations);
    std::istringstream locationInput(locations.str());
    std::string label; int locationCount = -1;
    locationInput >> label >> locationCount;
    locationInput >> std::ws;
    // All geometric and topological locations of this fixed fixture are identity.
    // Refuse unexpected transforms instead of using the location writer's 15-digit
    // representation as an exact matrix proof.
    if (label != "Locations" || locationCount != 0 || !locationInput.eof()) {
        throw std::runtime_error("Unexpected probe location");
    }
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << std::setprecision(std::numeric_limits<double>::max_digits10);
    // Native geometry tables include complete surfaces, 3D curves and pcurves.
    // OCCT's GeomTools writers use 17 digits. Per-shape geometry below retains
    // vertex points, tolerances, all curve ranges and edge geometric flags.
    shapes.WriteGeometry(stream);
    std::array<int, 8> counts{};
    for (int index = 1; index <= count; ++index) {
        const auto& shape = shapes.Shape(index);
        const int type = static_cast<int>(shape.ShapeType());
        if (type < 0 || type >= static_cast<int>(counts.size())
            || !shape.Location().IsIdentity()) {
            throw std::runtime_error("Invalid probe shape");
        }
        ++counts[type];
        stream << "shape " << index << ' ' << type << ' ';
        shapes.Write(shape, stream);
        stream << ' ' << shape.Orientable() << ' ' << shape.Closed()
               << ' ' << shape.Infinite() << ' ' << shape.Convex() << '\n';
        shapes.WriteGeometry(shape, stream);
        // Free/Modified/Checked are deliberately not a private-derivative geometry
        // invariant: OCCT cache updates write operational TShape flags. The original
        // source is separately compared using the complete, unfiltered BRep bytes.
        for (TopoDS_Iterator child(shape, Standard_False, Standard_False);
             child.More(); child.Next()) {
            shapes.Write(child.Value(), stream); // exact order, orientation and link
        }
        stream << "end\n";
    }
    if (counts[TopAbs_VERTEX] != 4 || counts[TopAbs_EDGE] != 4
        || counts[TopAbs_WIRE] != 1 || counts[TopAbs_FACE] != 1
        || !stream || stream.str().empty() || stream.str().size() > 128 * 1024) {
        throw std::runtime_error("Incomplete probe geometry proof");
    }
    return stream.str();
}
#endif

} // namespace

namespace {
char kSavedGroupLayoutAliasOwnerKey;
}

@interface Core3DSavedGroupLayoutAliasOwner : NSObject {
@public
    core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer sceneAlias;
    std::weak_ptr<NativeExportState> operationIdentity;
}
- (instancetype)initWithSceneAlias:
        (core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer)scene
    operationIdentity:(const std::shared_ptr<NativeExportState>&)identity;
@end

@implementation Core3DSavedGroupLayoutAliasOwner
- (instancetype)initWithSceneAlias:
        (core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer)scene
    operationIdentity:(const std::shared_ptr<NativeExportState>&)identity {
    self = [super init];
    if (self) {
        sceneAlias = std::move(scene);
        operationIdentity = identity;
    }
    return self;
}
@end

namespace {
NSString *SavedGroupLayoutString(const std::string& value) {
    NSString *result = [[NSString alloc]
        initWithBytes:value.data()
        length:value.size()
        encoding:NSUTF8StringEncoding];
    return result ?: @"";
}

NSString *SavedGroupLayoutReasonText(
    const core3d::scene::SavedGroupAllMemberLayoutReason reason) {
    using Reason = core3d::scene::SavedGroupAllMemberLayoutReason;
    switch (reason) {
        case Reason::Present: return @"present";
        case Reason::Unavailable: return @"unavailable";
        case Reason::Overflow: return @"overflow";
        case Reason::Malformed: return @"malformed";
        case Reason::StaleSource: return @"stale-source";
        case Reason::StaleBinding: return @"stale-binding";
        case Reason::UnsupportedSurface: return @"unsupported-surface";
        case Reason::Refused: return @"refused";
    }
    return @"unavailable";
}

NSDictionary<NSString *, id> *SavedGroupLayoutDictionary(
    const core3d::scene::SavedGroupAllMemberLayoutRead& read) {
    if (!read.record) return @{
        @"schema": @"shapeyard.e4-saved-group-layout.v1",
        @"state": @"absent",
        @"reason": SavedGroupLayoutReasonText(read.reason),
        @"groupCount": @0,
    };
    NSMutableArray<NSDictionary<NSString *, id> *> *groups =
        [NSMutableArray arrayWithCapacity:read.record->groups.size()];
    for (const auto& group : read.record->groups) {
        NSMutableArray<NSString *> *definitions =
            [NSMutableArray arrayWithCapacity:group.memberDefinitions.size()];
        for (const auto& definition : group.memberDefinitions)
            [definitions addObject:SavedGroupLayoutString(definition)];
        NSMutableArray<NSNumber *> *cornerCounts =
            [NSMutableArray arrayWithCapacity:group.assignments.size()];
        for (const auto& assignment : group.assignments)
            [cornerCounts addObject:@(assignment.corners.size())];
#ifdef DEBUG
        // Passive numeric values from the record already owned by this exact
        // returned-scene alias. No layout, bake, or source recapture occurs.
        if (group.layout.charts.size() > core3d::asset_atlas::kMaximumCharts
            || group.layout.chartMembers.size() != group.layout.charts.size()
            || group.layout.chartFaces.size() != group.layout.charts.size()
            || group.layout.packed.triangles.size()
                > core3d::asset_atlas::kMaximumFinalCorners / 3U)
            return nil;
        NSMutableArray *assignments = [NSMutableArray array];
        for (const auto& assignment : group.assignments) {
            if (assignment.corners.size() > core3d::asset_atlas::kMaximumFinalCorners)
                return nil;
            [assignments addObject:@{
                @"triangleCount": @(assignment.triangleCount),
                @"corners": [NSData dataWithBytes:assignment.corners.data()
                    length:assignment.corners.size() * sizeof(std::array<double, 2>)],
            }];
        }
        NSMutableArray *charts = [NSMutableArray array];
        for (std::size_t index = 0; index < group.layout.charts.size(); ++index) {
            const auto& chart = group.layout.charts[index];
            NSMutableArray *triangles = [NSMutableArray array];
            for (const auto& triangle : chart.triangles)
                [triangles addObject:@[@(triangle.corner[0].x), @(triangle.corner[0].y),
                    @(triangle.corner[1].x), @(triangle.corner[1].y),
                    @(triangle.corner[2].x), @(triangle.corner[2].y)]];
            [charts addObject:@{
                @"member": @(group.layout.chartMembers[index].first),
                @"face": @(group.layout.chartFaces[index]),
                @"kernel": @(static_cast<int>(chart.kernel)),
                @"bounds": @[@(chart.rectMin.x), @(chart.rectMin.y),
                    @(chart.rectMax.x), @(chart.rectMax.y)],
                @"triangles": triangles,
            }];
        }
        NSMutableArray *placed = [NSMutableArray array];
        for (const auto& triangle : group.layout.packed.triangles)
            [placed addObject:@[@(triangle.chartIndex), @(triangle.triangleIndex),
                @(triangle.subChartIndex), @(triangle.faceId),
                @(triangle.uv[0].x), @(triangle.uv[0].y),
                @(triangle.uv[1].x), @(triangle.uv[1].y),
                @(triangle.uv[2].x), @(triangle.uv[2].y)]];
#endif
        [groups addObject:@{
            @"memberDefinitions": definitions,
#ifdef DEBUG
            @"assignments": assignments,
            @"charts": charts,
            @"placed": placed,
#endif
            @"memberCount": @(group.memberDefinitions.size()),
            @"assignmentCount": @(group.assignments.size()),
            @"assignmentCornerCounts": cornerCounts,
            @"resolution": @(group.atlas.resolutionTexels),
            @"gutter": @(group.atlas.gutterTexels),
            @"chartCount": @(group.layout.charts.size()),
            @"chartMembersCount": @(group.layout.chartMembers.size()),
            @"chartFacesCount": @(group.layout.chartFaces.size()),
            @"work": @{
                @"atlasRoles": @(group.work.atlasRoles),
                @"sourcePixels": @(group.work.sourcePixels),
                @"maskPixels": @(group.work.maskPixels),
                @"gutter": @(group.work.gutter),
                @"encoder": @(group.work.encoder),
            },
        }];
    }
    return @{
        @"schema": @"shapeyard.e4-saved-group-layout.v1",
        @"state": @"present",
        @"reason": @"",
        @"groupCount": @(groups.count),
        @"groups": groups,
        @"layoutNanoseconds": @(read.record->layoutNanoseconds),
        @"preparationNanoseconds": @(read.record->preparationNanoseconds),
        @"retainedBytes": @(read.record->retainedBytes),
    };
}

NSData *RawEvidenceData(const std::vector<std::uint8_t>& bytes) {
    return [NSData dataWithBytes:bytes.data() length:bytes.size()];
}

NSString *RawEvidenceDigestText(const core3d::face_image::Digest& digest) {
    static constexpr char digits[] = "0123456789abcdef";
    std::string text;
    text.reserve(digest.size() * 2U);
    for (const std::uint8_t byte : digest) {
        text.push_back(digits[byte >> 4U]);
        text.push_back(digits[byte & 0x0fU]);
    }
    return SavedGroupLayoutString(text);
}

NSDictionary<NSString *, id> *RawEvidenceDictionary(
    const core3d::scene::PrivateExportRawEvidenceRead& read) {
    if (!read.record || !read.record->complete) return nil;
    const auto& record = *read.record;
    NSMutableArray<NSDictionary<NSString *, id> *> *correspondence =
        [NSMutableArray arrayWithCapacity:record.correspondence.size()];
    for (const auto& item : record.correspondence) {
        [correspondence addObject:@{
            @"ownerDefinitionIdentifier":
                SavedGroupLayoutString(item.ownerDefinitionIdentifier),
            @"originalFaceIndex": @(item.originalFaceIndex),
            @"disposableFaceIndex": @(item.disposableFaceIndex),
            @"emittedPrimitiveIndex": @(item.emittedPrimitiveIndex),
            @"materialIndex": @(item.materialIndex),
        }];
    }
    NSMutableArray<NSDictionary<NSString *, id> *> *sources =
        [NSMutableArray array];
    NSMutableArray<NSDictionary<NSString *, id> *> *rawSlots =
        [NSMutableArray array];
    NSMutableArray<NSData *> *canonicalBindings =
        [NSMutableArray array];
    NSMutableArray<NSData *> *canonicalAtlases =
        [NSMutableArray array];
    NSMutableArray<NSData *> *canonicalBakes =
        [NSMutableArray array];
    const auto appendSource = [&](
            const core3d::painted_atlas_bake::owner::CapturedSource& source) {
        [sources addObject:@{
            @"origin": @(static_cast<std::uint8_t>(source.origin)),
#ifdef DEBUG
            @"role": @(static_cast<std::uint8_t>(source.fence.role)),
            @"colorSpace": @(static_cast<std::uint8_t>(source.fence.colorSpace)),
            @"alpha": @(static_cast<unsigned>(source.envelope.alpha)),
            @"maskAlpha": @(static_cast<unsigned>(source.maskEnvelope.alpha)),
            @"workingPNG": RawEvidenceData(source.envelope.workingBytes),
            @"originalPNG": RawEvidenceData(source.envelope.originalBytes),
            @"transform": @[@(source.fence.transform.scale[0]),
                @(source.fence.transform.scale[1]), @(source.fence.transform.offset[0]),
                @(source.fence.transform.offset[1]), @(source.fence.transform.rotationDegrees),
                @(static_cast<std::uint8_t>(source.fence.transform.wrapU)),
                @(static_cast<std::uint8_t>(source.fence.transform.wrapV))],
            @"placement": @[@(source.centerU), @(source.centerV), @(source.width),
                @(source.height), @(source.angle), @(source.opacity)],
            @"maskPNG": RawEvidenceData(source.maskEnvelope.workingBytes),
            @"maskUsesLuminance": @(source.maskUsesLuminance),
            @"maskInverted": @(source.maskInverted),
            @"maskTransform": @[@(source.maskTransform.scale[0]),
                @(source.maskTransform.scale[1]), @(source.maskTransform.offset[0]),
                @(source.maskTransform.offset[1]), @(source.maskTransform.rotationDegrees),
                @(static_cast<std::uint8_t>(source.maskTransform.wrapU)),
                @(static_cast<std::uint8_t>(source.maskTransform.wrapV))],
#endif
            @"materialSlot": @(
                static_cast<std::uint8_t>(source.materialSlot)),
            @"memberIndex": @(source.memberIndex),
            @"faceIndex": @(source.faceIndex),
            @"order": @(source.order),
            @"boundedLayer": @(source.boundedLayer),
            @"maskPresent": @(source.maskPresent),
            @"originalBytes": @(source.envelope.originalBytes.size()),
            @"workingBytes": @(source.envelope.workingBytes.size()),
        }];
    };
    for (const auto* capture : record.savedCaptures) {
        if (!capture) return nil;
        [canonicalAtlases addObject:RawEvidenceData(
            capture->canonicalAtlasBytes)];
        [canonicalBakes addObject:RawEvidenceData(
            capture->canonicalBakeBytes)];
        for (const auto& source : capture->sources.values)
            appendSource(source);
        for (const auto& slot : capture->sources.rawSlots) {
#ifdef DEBUG
            NSMutableArray *scalars = [NSMutableArray array];
            for (double value : slot.materialScalars) [scalars addObject:@(value)];
            NSMutableArray *modes = [NSMutableArray array];
            for (auto value : slot.materialModes) [modes addObject:@(value)];
#endif
            [rawSlots addObject:@{
#ifdef DEBUG
                @"materialScalars": scalars, @"materialModes": modes,
                @"shadowed": @(!slot.shadowedSource.envelope.workingBytes.empty()),
                @"shadowedPNG": RawEvidenceData(slot.shadowedSource.envelope.workingBytes),
#endif
                @"memberIndex": @(slot.memberIndex),
                @"slot": @(static_cast<std::uint8_t>(slot.slot)),
                @"present": @(slot.present),
                @"absent": @(!slot.present),
                @"originalBytes": @(slot.originalBytes),
                @"workingBytes": @(slot.workingBytes),
                @"effectiveSourceIndex": @(slot.effectiveSourceIndex),
            }];
        }
        for (const auto& binding : capture->sources.canonicalBindings)
            [canonicalBindings addObject:RawEvidenceData(binding.bytes)];
    }
#ifdef DEBUG
    const NSUInteger savedSourceCount = sources.count;
#endif
    for (const auto* transient : record.transientSources) {
        if (!transient) return nil;
        for (const auto& source : *transient) appendSource(source);
    }
    NSMutableArray<NSString *> *inputKeys =
        [NSMutableArray arrayWithCapacity:record.inputKeys.size()];
    for (const auto& value : record.inputKeys)
        [inputKeys addObject:SavedGroupLayoutString(value)];
    NSMutableArray<NSString *> *bakeSeals =
        [NSMutableArray arrayWithCapacity:record.bakeSeals.size()];
    for (const auto& value : record.bakeSeals)
        [bakeSeals addObject:SavedGroupLayoutString(value)];
    NSMutableArray<NSDictionary<NSString *, id> *> *roles =
        [NSMutableArray arrayWithCapacity:record.roleContentWitnesses.size()];
    if (record.outputRoles.size() != record.outputRoleBytes.size()
        || record.outputRoles.size()
            != record.roleContentWitnesses.size()
        || !record.returnedSceneAlias) return nil;
    for (std::size_t index = 0; index < record.outputRoles.size(); ++index) {
        const auto& witness = record.roleContentWitnesses[index];
        if (witness.returnedTextureIndex < 0
            || std::size_t(witness.returnedTextureIndex)
                >= record.returnedSceneAlias->textures.size()) return nil;
        const auto& texture = record.returnedSceneAlias->textures[
            std::size_t(witness.returnedTextureIndex)];
        [roles addObject:@{
            @"ownerDefinitionIdentifier":
                SavedGroupLayoutString(witness.ownerDefinitionIdentifier),
            @"role": SavedGroupLayoutString(record.outputRoles[index]),
            @"pngBytes": @(record.outputRoleBytes[index]),
            @"contentDigest": RawEvidenceDigestText(
                witness.contentDigest),
            @"returnedTextureIndex": @(witness.returnedTextureIndex),
            @"returnedContentIdentifier":
                SavedGroupLayoutString(texture.identifier),
        }];
    }
    return @{
        @"schema": @"shapeyard.e4-operation-raw-evidence.v1",
        @"state": @"present",
        @"complete": @YES,
        @"memberCount": @(record.memberCount),
        @"layoutCount": @(record.layoutCount),
        @"savedGroupLayoutState":
            record.savedGroupLayout ? @"present" : @"absent",
        @"savedGroupLayoutGroupCount": @(
            record.savedGroupLayout ? record.savedGroupLayout->groups.size() : 0),
        @"sources": sources,
#ifdef DEBUG
        @"savedSourceCount": @(savedSourceCount),
#endif
        @"rawSlots": rawSlots,
        @"canonicalBindingBytes": canonicalBindings,
        @"canonicalAtlasBytes": canonicalAtlases,
        @"canonicalBakeBytes": canonicalBakes,
        @"correspondence": correspondence,
        @"inputKeys": inputKeys,
        @"bakeSeals": bakeSeals,
        @"roleContentWitnesses": roles,
        @"finalNumericProvenance": @{
            @"triangleCount": @(record.finalTriangleCount),
            @"cornerCount": @(record.finalCornerCount),
            @"resolution": @(record.layoutResolution),
            @"chartCount": @(record.layoutChartCount),
        },
    };
}
}

namespace core3d::scene {
bool MeshSavedGroupLayoutPrivateSurfaces(
    const TopoDS_Shape& shape) noexcept {
    try {
        if (shape.IsNull()) return false;
        auto state = std::make_shared<NativeExportState>();
        state->exportType = ExportTypeGltf;
        state->meshQuality = Core3DExportMeshQualityFine;
        state->deflectionType = Aspect_TOD_RELATIVE;
        state->deviationCoefficient = 0.00025;
        state->deviationAngle = 7.5 * M_PI / 180.0;
        state->maximalChordialDeviation = 0.0001;
        MeshPrivateExportSurfaces(shape, state, Message_ProgressRange());
        return !state->cancelled.load(std::memory_order_acquire);
    } catch (...) {
        return false;
    }
}
#ifdef DEBUG
bool DebugMeshSavedGroupPrivateSurfaces(const TopoDS_Shape& shape) noexcept {
    return MeshSavedGroupLayoutPrivateSurfaces(shape);
}
#endif
}

@interface Core3DNativeExportArtifact ()

@property(nonatomic, readwrite, copy) NSURL *primaryURL;
@property(nonatomic, readwrite, copy) NSURL *packageRootURL;
@property(nonatomic, readwrite, copy) NSURL *cleanupURL;
@property(nonatomic, readwrite, copy, nullable) NSArray<NSDictionary<NSString *, id> *> *stlParts;

- (instancetype)initWithPrimaryURL:(NSURL *)primaryURL
                     packageRootURL:(NSURL *)packageRootURL
                         cleanupURL:(NSURL *)cleanupURL;

@end

@implementation Core3DNativeExportArtifact

- (instancetype)initWithPrimaryURL:(NSURL *)primaryURL
                     packageRootURL:(NSURL *)packageRootURL
                         cleanupURL:(NSURL *)cleanupURL {
    self = [super init];
    if (self) {
        _primaryURL = [primaryURL copy];
        _packageRootURL = [packageRootURL copy];
        _cleanupURL = [cleanupURL copy];
    }
    return self;
}

@end

@interface Core3DNativeExportOperation () {
    std::shared_ptr<NativeExportState> _state;
}
@end

@implementation Core3DNativeExportOperation

- (instancetype)initWithSnapshotURL:(NSURL *)snapshotURL
                 snapshotCleanupURL:(NSURL *)snapshotCleanupURL
                      packageRootURL:(NSURL *)packageRootURL
                          cleanupURL:(NSURL *)cleanupURL
                          exportType:(ExportType)exportType
           selectedEntityIdentifiers:(NSArray<NSString *> *)selectedEntityIdentifiers
                         meshQuality:(Core3DExportMeshQuality)meshQuality
                  objColorConvention:(Core3DOBJColorConvention)objColorConvention
                      deflectionType:(NSInteger)deflectionType
                deviationCoefficient:(double)deviationCoefficient
                       deviationAngle:(double)deviationAngle
            maximalChordialDeviation:(double)maximalChordialDeviation
                         sourceScene:(core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer)sourceScene
                 selectedObjectsOnly:(BOOL)selectedObjectsOnly {
    self = [super init];
    if (!self) {
        return nil;
    }
    if (!snapshotURL.isFileURL
        || !snapshotCleanupURL.isFileURL
        || !packageRootURL.isFileURL
        || !cleanupURL.isFileURL
        || (exportType != ExportTypeObj
            && exportType != ExportTypeStl
            && exportType != ExportTypeStep
            && exportType != ExportTypeGltf)
        || ((exportType == ExportTypeGltf) != (sourceScene != nullptr))
        || objColorConvention < Core3DOBJColorConventionCurrent
        || objColorConvention > Core3DOBJColorConventionEncoded
        || (exportType != ExportTypeObj && objColorConvention != Core3DOBJColorConventionCurrent)
        || meshQuality < Core3DExportMeshQualityViewport
        || meshQuality > Core3DExportMeshQualityLight
        || (meshQuality != Core3DExportMeshQualityViewport
            && exportType == ExportTypeStep)
        || (deflectionType != Aspect_TOD_ABSOLUTE
            && deflectionType != Aspect_TOD_RELATIVE)
        || !std::isfinite(deviationCoefficient)
        || deviationCoefficient <= 0.0
        || !std::isfinite(deviationAngle)
        || deviationAngle <= 0.0
        || !std::isfinite(maximalChordialDeviation)
        || maximalChordialDeviation <= 0.0) {
        return nil;
    }

    std::set<std::string> selectedIdentifiers;
    if (selectedEntityIdentifiers != nil) {
        if ((exportType != ExportTypeStl && exportType != ExportTypeObj && exportType != ExportTypeGltf
                && exportType != ExportTypeStep)
            || selectedEntityIdentifiers.count == 0
            || selectedEntityIdentifiers.count > 50'000) {
            return nil;
        }
        for (NSString *identifier in selectedEntityIdentifiers) {
            NSData *bytes = [identifier dataUsingEncoding:NSUTF8StringEncoding
                                    allowLossyConversion:NO];
            if (bytes.length == 0 || bytes.length > 128
                || memchr(bytes.bytes, 0, bytes.length) != nullptr) {
                return nil;
            }
            const std::string value(static_cast<const char *>(bytes.bytes), bytes.length);
            if (!selectedIdentifiers.insert(value).second) {
                return nil;
            }
        }
    }

    const char *snapshotPath = snapshotURL.path.UTF8String;
    const char *snapshotCleanupPath = snapshotCleanupURL.path.UTF8String;
    const char *packageRootPath = packageRootURL.path.UTF8String;
    const char *cleanupPath = cleanupURL.path.UTF8String;
    if (snapshotPath == nullptr
        || snapshotCleanupPath == nullptr
        || packageRootPath == nullptr
        || cleanupPath == nullptr) {
        return nil;
    }

    _state = std::make_shared<NativeExportState>();
    _state->snapshotPath = snapshotPath;
    _state->snapshotCleanupPath = snapshotCleanupPath;
    _state->packageRootPath = packageRootPath;
    _state->cleanupPath = cleanupPath;
    _state->exportType = exportType;
    _state->sourceScene = std::move(sourceScene);
    _state->selectedObjectsOnly = selectedObjectsOnly;
    _state->meshQuality = meshQuality;
    _state->objColorConvention = objColorConvention;
    _state->usesSelectedRoots = selectedEntityIdentifiers != nil;
    _state->selectedEntityIdentifiers = std::move(selectedIdentifiers);
    const char *primaryFilename = exportType == ExportTypeStl
        ? "model.stl"
        : (exportType == ExportTypeStep ? "model.step" : "model.obj");
    _state->primaryPath = (
        std::filesystem::path(packageRootPath)
        / primaryFilename
    ).string();
    _state->deflectionType =
        static_cast<Aspect_TypeOfDeflection>(deflectionType);
    _state->deviationCoefficient = deviationCoefficient;
    _state->deviationAngle = deviationAngle;
    _state->maximalChordialDeviation = maximalChordialDeviation;
    return self;
}

- (Core3DOBJColorConvention)objColorConvention {
    return _state == nullptr ? Core3DOBJColorConventionCurrent : _state->objColorConvention;
}

- (Core3DExportMeshQuality)meshQuality {
    return _state == nullptr ? Core3DExportMeshQualityViewport : _state->meshQuality;
}

- (BOOL)isCancelled {
    return _state != nullptr
        && _state->cancelled.load(std::memory_order_acquire);
}

- (void)dealloc {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    bool shouldCleanup = false;
    {
        std::lock_guard<std::mutex> lock(state->lifecycleMutex);
        if (!state->started) {
            state->started = true;
            state->finished = true;
            state->cancelled.store(true, std::memory_order_release);
            shouldCleanup = true;
        }
    }
    if (shouldCleanup) {
        dispatch_async(NativeExportQueue(), ^{
            RemoveTreeNoThrow(state->snapshotCleanupPath);
            RemoveTreeNoThrow(state->cleanupPath);
        });
    }
}

- (void)startWithCompletion:(Core3DNativeExportCompletion)completion {
    [self startWithArtifactCompletion:completion snapshotCompletion:nil];
}

- (void)startSceneSnapshotWithCompletion:(Core3DExportSceneCompletion)completion {
    [self startWithArtifactCompletion:nil snapshotCompletion:completion];
}

- (void)startWithArtifactCompletion:(Core3DNativeExportCompletion)artifactCompletion
                snapshotCompletion:(Core3DExportSceneCompletion)snapshotCompletion {
    Core3DNativeExportCompletion completion = artifactCompletion ?: ^(Core3DNativeExportArtifact *artifact, NSError *error) {
        if (snapshotCompletion) { snapshotCompletion(nil, error); }
    };
    if (artifactCompletion == nil && snapshotCompletion == nil) { return; }
    if (_state && ((_state->sourceScene != nullptr) != (snapshotCompletion != nil))) {
        dispatch_async(dispatch_get_main_queue(), ^{
            completion(nil, [NSError errorWithDomain:Core3DNativeExportErrorDomain
                code:Core3DNativeExportErrorInvalidState
                userInfo:@{NSLocalizedDescriptionKey: @"Use the completion matching the prepared export format."}]);
        });
        return;
    }
    if (completion == nil) {
        return;
    }
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        dispatch_async(dispatch_get_main_queue(), ^{
            completion(nil, [NSError
                errorWithDomain:Core3DNativeExportErrorDomain
                code:Core3DNativeExportErrorInvalidState
                userInfo:@{
                    NSLocalizedDescriptionKey:
                        @"The native export operation is unavailable."
                }]);
        });
        return;
    }

    {
        std::lock_guard<std::mutex> lock(state->lifecycleMutex);
        if (state->started) {
            dispatch_async(dispatch_get_main_queue(), ^{
                completion(nil, [NSError
                    errorWithDomain:Core3DNativeExportErrorDomain
                    code:Core3DNativeExportErrorInvalidState
                    userInfo:@{
                        NSLocalizedDescriptionKey:
                            @"The native export operation was already started."
                    }]);
            });
            return;
        }
        state->started = true;
    }

    Core3DNativeExportCompletion completionCopy = [completion copy];
    dispatch_async(NativeExportQueue(), ^{
        WaitForDebugWorkerBarrier(state);
        const NativeExportResult result = RunNativeExport(state);
        {
            std::lock_guard<std::mutex> lock(state->lifecycleMutex);
            state->finished = true;
        }

        dispatch_async(dispatch_get_main_queue(), ^{
            if (result.succeeded && result.scene) {
                if (state->cancelled.load(std::memory_order_acquire)) {
                    snapshotCompletion(nil, [NSError errorWithDomain:Core3DNativeExportErrorDomain
                        code:Core3DNativeExportErrorCancelled userInfo:nil]);
                    return;
                }
                Core3DSceneSnapshot *snapshot = Core3DCreateSceneSnapshotDTO(*result.scene);
                if (snapshot) {
                    Core3DSavedGroupLayoutAliasOwner *aliasOwner =
                        [[Core3DSavedGroupLayoutAliasOwner alloc]
                            initWithSceneAlias:result.scene
                            operationIdentity:state];
                    objc_setAssociatedObject(snapshot,
                        &kSavedGroupLayoutAliasOwnerKey, aliasOwner,
                        OBJC_ASSOCIATION_RETAIN_NONATOMIC);
                }
                snapshotCompletion(snapshot, snapshot ? nil : [NSError errorWithDomain:Core3DNativeExportErrorDomain
                    code:Core3DNativeExportErrorInvalidArtifact userInfo:nil]);
                return;
            }
            if (result.succeeded) {
                NSURL *packageRootURL = [NSURL fileURLWithPath:
                    [NSString stringWithUTF8String:
                        state->packageRootPath.c_str()]];
                NSURL *cleanupURL = [NSURL fileURLWithPath:
                    [NSString stringWithUTF8String:
                        state->cleanupPath.c_str()]];
                NSURL *primaryURL = [NSURL fileURLWithPath:
                    [NSString stringWithUTF8String:
                        state->primaryPath.c_str()]];
                Core3DNativeExportArtifact *artifact =
                    [[Core3DNativeExportArtifact alloc]
                        initWithPrimaryURL:primaryURL
                        packageRootURL:packageRootURL
                        cleanupURL:cleanupURL];
                if (!state->stlPartRanges.empty()) {
                    NSMutableArray<NSDictionary<NSString *, id> *> *parts = [NSMutableArray array];
                    for (const STLPartRange& range : state->stlPartRanges) {
                        [parts addObject:@{
                            @"entity": [NSString stringWithUTF8String:range.entity.c_str()] ?: @"",
                            @"first": @(range.first),
                            @"count": @(range.count),
                            @"closedInModel": @(range.closedInModel),
                        }];
                    }
                    artifact.stlParts = parts;
                }
                completionCopy(artifact, nil);
                return;
            }
            NSLog(@"[NativeExport] Worker failed: code=%ld message=%@",
                  static_cast<long>(result.errorCode),
                  ErrorDescription(result));
            NSMutableDictionary<NSString *, id> *userInfo =
                [@{NSLocalizedDescriptionKey: ErrorDescription(result)}
                    mutableCopy];
            if (!result.failureStage.empty()) {
                userInfo[@"Core3DNativeExportFailureStage"] =
                    [NSString stringWithUTF8String:
                        result.failureStage.c_str()] ?: @"";
            }
            if (!result.failureCause.empty()) {
                userInfo[@"Core3DNativeExportFailureCause"] =
                    [NSString stringWithUTF8String:
                        result.failureCause.c_str()] ?: @"";
            }
            if (result.decodedTextureLimitBytes != 0) {
                userInfo[@"Core3DNativeExportDecodedTextureBytes"] =
                    @(result.decodedTextureBytes);
                userInfo[@"Core3DNativeExportDecodedTextureLimitBytes"] =
                    @(result.decodedTextureLimitBytes);
            }
            NSError *error = [NSError
                errorWithDomain:Core3DNativeExportErrorDomain
                code:result.errorCode userInfo:userInfo];
            completionCopy(nil, error);
        });
    });
}

- (BOOL)setExportPartNames:(NSDictionary<NSString *, NSString *> *)partNames {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr
        || (state->exportType != ExportTypeObj && state->exportType != ExportTypeStep)
        || partNames.count > 50'000) {
        return NO;
    }
    std::unordered_map<std::string, std::string> names;
    for (NSString *entity in partNames) {
        NSString *name = [partNames[entity]
            stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
        const char *entityText = entity.UTF8String;
        const char *nameText = name.UTF8String;
        // One OBJ "g" line or one STEP string holds the name: no line
        // breaks, no NUL.
        if (entityText == nullptr || nameText == nullptr || name.length == 0
            || name.length > 256
            || [name rangeOfCharacterFromSet:NSCharacterSet.newlineCharacterSet].location != NSNotFound
            || strlen(nameText) != [name lengthOfBytesUsingEncoding:NSUTF8StringEncoding]) {
            return NO;
        }
        names[entityText] = nameText;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (state->started || state->finished
        || state->cancelled.load(std::memory_order_acquire)) {
        return NO;
    }
    state->partNames = std::move(names);
    return YES;
}

- (BOOL)setExportTitle:(NSString *)title {
    const std::shared_ptr<NativeExportState> state = _state;
    NSString *trimmed = [title
        stringByTrimmingCharactersInSet:NSCharacterSet.whitespaceAndNewlineCharacterSet];
    if (state == nullptr || state->exportType != ExportTypeStep
        || trimmed.length == 0 || trimmed.length > 256
        || [trimmed rangeOfCharacterFromSet:NSCharacterSet.newlineCharacterSet].location != NSNotFound) {
        return NO;
    }
    std::string ascii;
    ascii.reserve(trimmed.length);
    for (NSUInteger index = 0; index < trimmed.length; ++index) {
        const unichar character = [trimmed characterAtIndex:index];
        ascii.push_back(character >= 0x20 && character <= 0x7E
            ? static_cast<char>(character) : '_');
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (state->started || state->finished
        || state->cancelled.load(std::memory_order_acquire)) {
        return NO;
    }
    state->stepTitle = std::move(ascii);
    return YES;
}

- (void)cancel {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(state->lifecycleMutex);
        if (state->finished) {
            return;
        }
        state->cancelled.store(true, std::memory_order_release);
    }
#ifdef DEBUG
    gDebugWorkerPauseCondition.notify_all();
    state->debugE4PhaseCondition.notify_all();
#endif
}

#ifdef DEBUG
- (NSArray<NSNumber *> *)debugSavedFinalQualityForReturnedScene:
    (Core3DSceneSnapshot *)returnedScene {
    const std::shared_ptr<NativeExportState> state = _state;
    if (!returnedScene || !state) return nil;
    Core3DSavedGroupLayoutAliasOwner *aliasOwner = objc_getAssociatedObject(
        returnedScene, &kSavedGroupLayoutAliasOwnerKey);
    if (![aliasOwner isKindOfClass:[Core3DSavedGroupLayoutAliasOwner class]]
        || aliasOwner->operationIdentity.lock() != state
        || !aliasOwner->sceneAlias) return nil;
    const auto values = core3d::scene::OcctSceneSnapshotBuilder::
        DebugSavedFinalQualityForReturnedScene(aliasOwner->sceneAlias);
    if (values[0] < 0.0) return nil;
    return @[@(values[0]), @(values[1]), @(values[2]), @(values[3])];
}
#endif

- (NSDictionary<NSString *, id> *)
    savedGroupAllMemberLayoutRecordForReturnedScene:
        (Core3DSceneSnapshot *)returnedScene {
    const std::shared_ptr<NativeExportState> state = _state;
    if (!returnedScene || !state) return nil;
    Core3DSavedGroupLayoutAliasOwner *aliasOwner = objc_getAssociatedObject(
        returnedScene, &kSavedGroupLayoutAliasOwnerKey);
    if (![aliasOwner isKindOfClass:
            [Core3DSavedGroupLayoutAliasOwner class]]
        || aliasOwner->operationIdentity.lock() != state
        || !aliasOwner->sceneAlias) return nil;
    return SavedGroupLayoutDictionary(core3d::scene::
        OcctSceneSnapshotBuilder::SavedGroupAllMemberLayoutForReturnedScene(
            aliasOwner->sceneAlias));
}

- (NSDictionary<NSString *, id> *)
    operationOwnedRawEvidenceRecordForReturnedScene:
        (Core3DSceneSnapshot *)returnedScene {
    const std::shared_ptr<NativeExportState> state = _state;
    if (!returnedScene || !state) return nil;
    Core3DSavedGroupLayoutAliasOwner *aliasOwner = objc_getAssociatedObject(
        returnedScene, &kSavedGroupLayoutAliasOwnerKey);
    if (![aliasOwner isKindOfClass:
            [Core3DSavedGroupLayoutAliasOwner class]]
        || aliasOwner->operationIdentity.lock() != state
        || !aliasOwner->sceneAlias) return nil;
    return RawEvidenceDictionary(core3d::scene::
        OcctSceneSnapshotBuilder::OperationOwnedRawEvidenceForReturnedScene(
            aliasOwner->sceneAlias));
}

#ifdef DEBUG
- (BOOL)debugSetE4Fault:(Core3DDebugE4ExportFault)fault {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr
        || fault < Core3DDebugE4ExportFaultNone
        || fault > Core3DDebugE4ExportFaultSavedAtlasCaptureMalformedResource)
        return NO;
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (state->started || state->finished
        || state->cancelled.load(std::memory_order_acquire)
        || state->exportType != ExportTypeGltf
        || state->meshQuality == Core3DExportMeshQualityViewport)
        return NO;
    state->debugE4Fault =
        static_cast<core3d::scene::DebugPrivateExportDecalFault>(fault);
    return YES;
}

- (NSDictionary<NSString *, id> *)debugE4Observation {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) return @{};
    std::lock_guard<std::mutex> lock(state->debugE4Mutex);
    return DebugE4ObservationDictionary(
        state->debugE4Observation,
        state->debugE4CacheBefore,
        state->debugE4CacheAfter,
        state->debugTextureInstallDecodedBytes,
        state->debugTextureInstallDecodedLimitBytes);
}

- (BOOL)debugPauseAtE4Phase:(Core3DDebugE4ExportPhase)phase
                  onReached:(Core3DDebugE4PhaseReached)onReached {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr || onReached == nil
        || (phase != Core3DDebugE4ExportPhaseCapture
            && phase != Core3DDebugE4ExportPhaseFinalization)) return NO;
    std::lock_guard<std::mutex> lifecycleLock(state->lifecycleMutex);
    if (state->started || state->finished
        || state->cancelled.load(std::memory_order_acquire)
        || state->exportType != ExportTypeGltf
        || state->meshQuality == Core3DExportMeshQualityViewport) return NO;
    std::lock_guard<std::mutex> phaseLock(state->debugE4PhaseMutex);
    if (state->debugE4PausePhase != Core3DDebugE4ExportPhaseNone) return NO;
    state->debugE4PausePhase = phase;
    state->debugE4ReachedPhase = Core3DDebugE4ExportPhaseNone;
    state->debugE4PhaseReleased = false;
    state->debugE4PhaseReached = [onReached copy];
    return YES;
}

- (void)debugResumeE4Phase {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(state->debugE4PhaseMutex);
        state->debugE4PhaseReleased = true;
    }
    state->debugE4PhaseCondition.notify_all();
}

+ (NSDictionary<NSString *, id> *)debugE4SharedCacheInventory {
    return DebugE4CacheDictionary(
        core3d::decal_layer::bake::publication::DebugInventory());
}

+ (void)debugE4EvictSharedCache {
    core3d::decal_layer::bake::publication::DebugEvictAll();
}

+ (void)debugSetSliverWeldDisabled:(BOOL)disabled {
    gDebugSliverWeldDisabled.store(disabled, std::memory_order_release);
}

+ (void)debugSetUnderFloorExportSeconds:(double)seconds {
    gDebugUnderFloorExportSeconds.store(seconds, std::memory_order_release);
}

+ (NSDictionary<NSString *, id> *)debugSliverWeldOnFlatMesh:(NSArray<NSNumber *> *)points
                                                   triangles:(NSArray<NSNumber *> *)triangles {
    if (points.count % 3 != 0 || triangles.count % 3 != 0 || points.count == 0 || triangles.count == 0) return @{};
    const Standard_Integer nodes = static_cast<Standard_Integer>(points.count / 3);
    const Standard_Integer count = static_cast<Standard_Integer>(triangles.count / 3);
    Handle(Poly_Triangulation) mesh = new Poly_Triangulation(nodes, count, false);
    for (Standard_Integer i = 0; i < nodes; ++i) {
        mesh->SetNode(i + 1, gp_Pnt(points[3 * i].doubleValue, points[3 * i + 1].doubleValue, points[3 * i + 2].doubleValue));
    }
    for (Standard_Integer i = 0; i < count; ++i) {
        mesh->SetTriangle(i + 1, Poly_Triangle(triangles[3 * i].intValue, triangles[3 * i + 1].intValue,
                                               triangles[3 * i + 2].intValue));
    }
    TopoDS_Face face = BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), -1000, 1000, -1000, 1000).Face();
    BRep_Builder().UpdateFace(face, mesh);
    auto state = std::make_shared<NativeExportState>();
    CollapsedExportTriangleCounts counts;
    RemoveCollapsedExportTriangles(face, state, &counts);
    TopLoc_Location location;
    const Handle(Poly_Triangulation) result = BRep_Tool::Triangulation(face, location);
    NSMutableArray<NSNumber *> *written = [NSMutableArray array];
    for (Standard_Integer i = 1; !result.IsNull() && i <= result->NbTriangles(); ++i) {
        Standard_Integer a = 0, b = 0, c = 0;
        result->Triangle(i).Get(a, b, c);
        [written addObjectsFromArray:@[@(a), @(b), @(c)]];
    }
    return @{@"collapsed": @(counts.collapsed), @"slivers": @(counts.slivers), @"split": @(counts.split),
             @"kept": @(counts.kept), @"triangles": written};
}

+ (BOOL)debugBinarySTLFacetHasZeroArea:(NSArray<NSNumber *> *)corners {
    if (corners.count != 9) return NO;
    std::array<float, 9> values{};
    for (NSUInteger index = 0; index < 9; ++index) values[index] = corners[index].floatValue;
    return BinarySTLFacetHasZeroArea(values);
}

+ (NSDictionary<NSString *, id> *)debugParametricSTLRefinement:(double)metersPerUnit {
    NSString *stage = @"admission";
    if (![NSThread isMainThread] || (metersPerUnit!=0.001 && metersPerUnit!=1.0)) return @{@"failureStage":stage};
    try {
        const double scale=0.001/metersPerUnit, requested=0.12*scale;
        TColgp_Array2OfPnt poles(1,2,1,2);
        poles(1,1)=gp_Pnt(-10*scale,-6*scale,0); poles(2,1)=gp_Pnt(-10*scale,6*scale,0);
        poles(1,2)=gp_Pnt(-9*scale,-10*scale,60*scale); poles(2,2)=gp_Pnt(-9*scale,10*scale,60*scale);
        TColStd_Array1OfReal knots(1,2); knots(1)=0; knots(2)=1;
        TColStd_Array1OfInteger multiplicities(1,2); multiplicities(1)=2; multiplicities(2)=2;
        Handle(Geom_BSplineSurface) surface=new Geom_BSplineSurface(poles,knots,knots,multiplicities,multiplicities,1,1);
        stage = @"make-face";
        BRepBuilderAPI_MakeFace maker(surface,Precision::Confusion());
        if (!maker.IsDone()) return @{@"failureStage":stage};
        const TopoDS_Face source = maker.Face();
        stage = @"source-write";
        const auto sourceBefore = DebugExportBRep(source);
        // Production exports deserialize a separate saved OCAF document. This
        // bounded probe reproduces the geometry isolation through an actual native
        // serialize/read, rather than remeshing the object named "source".
        stage = @"private-read";
        TopoDS_Shape privateShape;
        std::istringstream snapshot(sourceBefore);
        snapshot.imbue(std::locale::classic());
        BRepTools::Read(privateShape, snapshot, BRep_Builder());
        if (snapshot.fail() || privateShape.IsNull() || privateShape.ShapeType() != TopAbs_FACE) return @{@"failureStage":stage};
        const TopoDS_Face face = TopoDS::Face(privateShape);
        stage = @"isolation";
        BRepTools_ShapeSet sourceShapes(Standard_False, Standard_False), privateShapes(Standard_False, Standard_False);
        const auto sourceCount = sourceShapes.Add(source), privateCount = privateShapes.Add(face);
        if (sourceCount != 10 || privateCount != 10) return @{@"failureStage":stage};
        bool isolated = BRep_Tool::Surface(source) != BRep_Tool::Surface(face);
        for (int a = 1; a <= sourceCount; ++a) {
            for (int b = 1; b <= privateCount; ++b) {
                isolated = isolated && !sourceShapes.Shape(a).IsPartner(privateShapes.Shape(b));
            }
        }
        if (!isolated) return @{@"failureStage":stage};
        stage = @"initial-geometry";
        const auto derivativeBefore = DebugExportAnalyticGeometry(face);
        const auto derivativeBRepBefore = DebugExportBRep(face);
        // Independent bilinear-corner interpolation error; this is not the
        // deflection of the standard mesher, which can already insert vertices.
        gp_Pnt center; surface->D0(0.5, 0.5, center);
        const gp_Pnt diagonalA((poles(1,1).XYZ() + poles(2,2).XYZ()) * 0.5);
        const gp_Pnt diagonalB((poles(2,1).XYZ() + poles(1,2).XYZ()) * 0.5);
        const double cornerGap = std::max(center.Distance(diagonalA), center.Distance(diagonalB));
        stage = @"baseline-mesh";
        BRepMesh_IncrementalMesh baseline(face,requested,Standard_False,0.1,Standard_False);
        TopLoc_Location location;
        const auto baselineMesh=BRep_Tool::Triangulation(face,location);
        if (baselineMesh.IsNull()) return @{@"failureStage":stage};
        const double baselineDeflection=baselineMesh->Deflection();
        const bool baselineRejected=!BRepTools::Triangulation(face,requested);
        stage = @"baseline-geometry";
        const auto baselineGeometry = DebugExportAnalyticGeometry(face);
        stage = @"limited-mesh";
        BRepTools::Clean(face);
        BRepMesh_IncrementalMesh limited;
        limited.SetShape(face);limited.ChangeParameters().Deflection=requested;
        limited.ChangeParameters().Angle=0.1;
        Handle(IMeshTools_Context) limitedContext=new BRepMesh_Context();
        limitedContext->SetFaceDiscret(new BRepMesh_FaceDiscret(new ExportParametricFactory(requested,0)));
        limited.Perform(limitedContext);
        const bool budgetRefused=!BRepTools::Triangulation(face,requested);
        stage = @"limited-geometry";
        const auto limitedGeometry = DebugExportAnalyticGeometry(face);
        auto state=std::make_shared<NativeExportState>();
        state->meshQuality=Core3DExportMeshQualityFine; state->exportType=ExportTypeStl;
        state->deflectionType=Aspect_TOD_ABSOLUTE;state->maximalChordialDeviation=requested;
        state->deviationAngle=0.1;
        stage = @"refinement";
        MeshPrivateExportSurfaces(face,state,Message_ProgressRange());
        const auto refined=BRep_Tool::Triangulation(face,location);
        if(refined.IsNull())return @{@"failureStage":stage};
        stage = @"refined-geometry";
        const auto refinedGeometry = DebugExportAnalyticGeometry(face);
        stage = @"cancel";
        bool cancelled=false;state->cancelled.store(true);
        try {MeshPrivateExportSurfaces(face,state,Message_ProgressRange());}
        catch(const NativeExportFailure& failure){cancelled=failure.Code()==Core3DNativeExportErrorCancelled;}
        stage = @"final-source";
        const auto sourceAfter = DebugExportBRep(source);
        const bool unchanged = sourceBefore == sourceAfter;
        stage = @"cancelled-geometry";
        const auto cancelledGeometry = DebugExportAnalyticGeometry(face);
        const bool derivativeUnchanged = derivativeBefore == baselineGeometry
            && derivativeBefore == limitedGeometry && derivativeBefore == refinedGeometry
            && derivativeBefore == cancelledGeometry;
        stage = @"diagnostics";
        NSDictionary *failureDiagnostics = @{};
        if (!unchanged || !derivativeUnchanged) {
            const auto nativeText = [](const std::string& bytes) -> NSString * {
                return [[NSString alloc] initWithBytes:bytes.data() length:bytes.size()
                    encoding:NSUTF8StringEncoding];
            };
            failureDiagnostics = @{@"sourceBefore":nativeText(sourceBefore),
                @"sourceAfter":nativeText(sourceAfter),
                @"privateBRepBefore":nativeText(derivativeBRepBefore),
                @"privateBRepAfter":nativeText(DebugExportBRep(face)),
                @"geometryBefore":nativeText(derivativeBefore),
                @"geometryAfterBaseline":nativeText(baselineGeometry),
                @"geometryAfterLimited":nativeText(limitedGeometry),
                @"geometryAfterRefinement":nativeText(refinedGeometry),
                @"geometryAfterCancellation":nativeText(cancelledGeometry)};
        }
        stage = @"eligibility-controls";
        auto rational=Handle(Geom_BSplineSurface)::DownCast(surface->Copy());rational->SetWeight(1,1,2.0);
        auto higher=Handle(Geom_BSplineSurface)::DownCast(surface->Copy());higher->IncreaseDegree(2,2);
        return @{@"baselineDone":@(baseline.IsDone() && baseline.GetStatusFlags()==0),
            @"baselineQualityRejected":@(baselineRejected),@"baselineDeflection":@(baselineDeflection),
            @"requested":@(requested),@"refinedAccepted":@(BRepTools::Triangulation(face,requested)),
            @"refinedDeflection":@(refined->Deflection()),@"sourceBRepUnchanged":@(unchanged),
            @"privateSnapshotIsolated":@(isolated),@"derivativeGeometryUnchanged":@(derivativeUnchanged),
            @"bilinearCornerGap":@(cornerGap),@"failureDiagnostics":failureDiagnostics,
            @"budgetRefused":@(budgetRefused),@"cancelled":@(cancelled),
            @"rationalRefused":@(!ExportBilinearSurface(rational)),@"higherDegreeRefused":@(!ExportBilinearSurface(higher))};
    } catch (...) {return @{@"failureStage":stage};}
}

- (BOOL)debugUseAbsoluteChordMM:(double)chordMM
                   angleDegrees:(double)angleDegrees
         initialInteriorControl:(BOOL)initialInteriorControl {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return NO;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (state->started || state->finished ||
        state->cancelled.load(std::memory_order_acquire)) {
        return NO;
    }
    if (state->exportType != ExportTypeGltf ||
        state->meshQuality != Core3DExportMeshQualityStandard) {
        return NO;
    }
    if (state->sourceScene == nullptr) {
        return NO;
    }
    if (!std::isfinite(chordMM) || !std::isfinite(angleDegrees) ||
        chordMM < 0.01 || chordMM > 10.0 ||
        angleDegrees < 1.0 || angleDegrees > 45.0) {
        return NO;
    }
    const double metersPerUnit = state->sourceScene->metersPerUnit;
    if (!std::isfinite(metersPerUnit) || metersPerUnit <= 0.0) {
        return NO;
    }
    const double chord = (chordMM / 1000.0) / metersPerUnit;
    if (!std::isfinite(chord) || chord <= 0.0) {
        return NO;
    }
    state->deflectionType = Aspect_TOD_ABSOLUTE;
    state->maximalChordialDeviation = chord;
    state->deviationAngle = angleDegrees * M_PI / 180.0;
    state->debugInitialInteriorControl = initialInteriorControl;
    return YES;
}

+ (void)debugSetWorkerPaused:(BOOL)paused {
    {
        std::lock_guard<std::mutex> lock(gDebugWorkerPauseMutex);
        gDebugWorkerPaused = paused;
    }
    if (!paused) {
        gDebugWorkerPauseCondition.notify_all();
    }
}

- (void)debugSimulateTextureReferenceOmission {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (!state->started) {
        state->debugOmitTextureReferences.store(
            true,
            std::memory_order_release);
    }
}

- (void)debugSimulateSTLTriangleCountCorruption {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (!state->started && state->exportType == ExportTypeStl) {
        state->debugCorruptSTLTriangleCount.store(
            true,
            std::memory_order_release);
    }
}

- (void)debugSimulateSTEPTerminatorCorruption {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (!state->started && state->exportType == ExportTypeStep) {
        state->debugCorruptSTEPTerminator.store(
            true,
            std::memory_order_release);
    }
}

- (void)debugSimulateSTLResourceLimitExceeded {
    const std::shared_ptr<NativeExportState> state = _state;
    if (state == nullptr) {
        return;
    }
    std::lock_guard<std::mutex> lock(state->lifecycleMutex);
    if (!state->started && state->exportType == ExportTypeStl) {
        state->debugExceedSTLResourceLimit.store(
            true,
            std::memory_order_release);
    }
}
#endif

@end

#ifdef DEBUG
// Read-only oracle view of the committed document. This performs the existing
// strict source read only; it does not mesh, bake, install, mutate, or publish.
// Its scope is explicitly distinct from the export operation's returned data.
@interface Core3DViewController (E4OracleAuthority)
- (NSDictionary<NSString *, id> *)debugE4OracleSavedAuthority;
- (NSDictionary<NSString *, id> *)debugE4OracleFaceAdmission:(NSString *)entity;
+ (NSDictionary<NSString *, id> *)debugE4OracleDecodePNG:(NSData *)encoded;
@end

@implementation Core3DViewController (E4OracleAuthority)
// Independent RGBA8 scanline decode for oracle inputs and returned PNGs. No
// image rendering, colour conversion, or premultiply/unpremultiply round trip.
+ (NSDictionary<NSString *, id> *)debugE4OracleDecodePNG:(NSData *)encoded {
    if (encoded.length < 33 || encoded.length > 64U * 1024U * 1024U) return nil;
    try {
        const auto* bytes = static_cast<const std::uint8_t*>(encoded.bytes);
        static constexpr std::uint8_t signature[8] = {137,80,78,71,13,10,26,10};
        if (!std::equal(signature, signature + 8, bytes)) return nil;
        const auto u32 = [&](std::size_t offset) -> std::uint32_t {
            return std::uint32_t(bytes[offset]) << 24 | std::uint32_t(bytes[offset+1]) << 16
                | std::uint32_t(bytes[offset+2]) << 8 | bytes[offset+3];
        };
        std::uint32_t width = 0, height = 0;
        bool header = false, end = false;
        std::vector<std::uint8_t> compressed;
        std::size_t offset = 8;
        while (offset < encoded.length) {
            if (encoded.length - offset < 12) return nil;
            const std::size_t length = u32(offset);
            if (length > encoded.length - offset - 12) return nil;
            const auto* type = bytes + offset + 4;
            const auto* data = bytes + offset + 8;
            if (std::uint32_t(crc32(0, type, uInt(length + 4))) != u32(offset + 8 + length)) return nil;
            if (std::memcmp(type, "IHDR", 4) == 0) {
                if (header || offset != 8 || length != 13) return nil;
                width = u32(offset + 8); height = u32(offset + 12);
                if (!width || !height || width > 8192 || height > 8192
                    || std::uint64_t(width) * height > 16777216
                    || data[8] != 8 || data[9] != 6 || data[10] || data[11] || data[12]) return nil;
                header = true;
            } else if (std::memcmp(type, "IDAT", 4) == 0) {
                if (!header || end) return nil;
                compressed.insert(compressed.end(), data, data + length);
            } else if (std::memcmp(type, "IEND", 4) == 0) {
                if (length || !header || compressed.empty()) return nil;
                end = true;
                offset += 12;
                break;
            } else if ((type[0] & 0x20U) == 0) return nil;
            offset += length + 12;
        }
        if (!header || !end || offset != encoded.length) return nil;
        const std::size_t row = std::size_t(width) * 4;
        std::vector<std::uint8_t> scanlines((row + 1) * height);
        uLongf decodedLength = scanlines.size();
        if (uncompress(scanlines.data(), &decodedLength, compressed.data(), compressed.size()) != Z_OK
            || decodedLength != scanlines.size()) return nil;
        std::vector<std::uint8_t> rgba(row * height);
        const auto paeth = [](int a, int b, int c) {
            const int p = a + b - c;
            const int da = std::abs(p-a), db = std::abs(p-b), dc = std::abs(p-c);
            return da <= db && da <= dc ? a : db <= dc ? b : c;
        };
        for (std::size_t y = 0; y < height; ++y) {
            const unsigned filter = scanlines[y * (row + 1)];
            if (filter > 4) return nil;
            for (std::size_t x = 0; x < row; ++x) {
                const std::size_t at = y * row + x;
                const int left = x >= 4 ? rgba[at-4] : 0;
                const int above = y ? rgba[at-row] : 0;
                const int diagonal = y && x >= 4 ? rgba[at-row-4] : 0;
                const int predictor = filter == 0 ? 0 : filter == 1 ? left
                    : filter == 2 ? above : filter == 3 ? (left+above)/2 : paeth(left,above,diagonal);
                rgba[at] = std::uint8_t(scanlines[y*(row+1)+1+x] + predictor);
            }
        }
        return @{@"width": @(width), @"height": @(height),
            @"rgba": [NSData dataWithBytes:rgba.data() length:rgba.size()]};
    } catch (...) { return nil; }
}


- (NSDictionary<NSString *, id> *)debugE4OracleFaceAdmission:(NSString *)entity {
    if (!NSThread.isMainThread || !entity.length) return nil;
    namespace dr = core3d::dependent_replay;
    namespace fs = core3d::retained_face_selector;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) wrapper = viewer ? viewer->getDocument() : Handle(OcctDocument)();
        if (wrapper.IsNull() || wrapper->Document().IsNull()
            || wrapper->Document()->HasOpenCommand()) return nil;
        const auto& document = wrapper->Document();
        const auto undos = document->GetAvailableUndos(), redos = document->GetAvailableRedos();
        TDF_LabelSequence roots;
        XCAFDoc_DocumentTool::ShapeTool(document->Main())->GetFreeShapes(roots);
        TDF_Label label;
        for (Standard_Integer index = 1; index <= roots.Length(); ++index) {
            if (wrapper->EntityIdentifierForLabel(roots.Value(index)) == std::string(entity.UTF8String)) {
                if (!label.IsNull()) return nil;
                label = roots.Value(index);
            }
        }
        if (label.IsNull()) return nil;
        const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(label);
        double unit = 0;
        Bnd_Box bounds;
        if (!dr::detail::FaceImageLengthUnit(*wrapper, unit)
            || !dr::detail::FaceImageStageBounds(shape, bounds)) return nil;
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        NSMutableArray *rows = [NSMutableArray array];
        for (Standard_Integer index = 1; index <= faces.Extent(); ++index) {
            const TopoDS_Face face = TopoDS::Face(faces.FindKey(index));
            core3d::retained_edge_treatment::ReplayBudget budget;
            dr::FaceImageGeometricReceipt derived;
            const auto status = dr::detail::DeriveFaceImageReceipt(bounds, face, unit, budget, derived);
            NSMutableDictionary *row = [@{
                @"faceIndex": @(index - 1),
                @"deriveStatus": @(static_cast<unsigned>(status)),
                @"surfaceType": @(BRepAdaptor_Surface(face, true).GetType()),
            } mutableCopy];
            NSMutableArray *curves = [NSMutableArray array];
            for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More(); edges.Next())
                [curves addObject:@(BRepAdaptor_Curve(TopoDS::Edge(edges.Current())).GetType())];
            row[@"boundaryCurveTypes"] = curves;
            if (status == dr::detail::FaceImageDeriveStatus::Derived) {
                dr::FaceImageGeometricReceipt resolved;
                TopoDS_Face matched;
                const auto refusal = dr::detail::ResolveFaceImageReceipt(shape, derived.intent,
                    unit, budget, resolved, matched);
                row[@"refusalCode"] = @(fs::RefusalCode(refusal));
                row[@"refusalMessage"] = @(fs::RefusalMessage(refusal));
                row[@"matchedSameFace"] = @(!matched.IsNull() && matched.IsSame(face));
                row[@"wireCount"] = @(derived.wireCount);
                row[@"boundaryUseCount"] = @(derived.boundaryUseCount);
                row[@"boundaryUniqueEdgeCount"] = @(derived.boundaryUniqueEdgeCount);
            }
            [rows addObject:row];
        }
        if (document->HasOpenCommand() || document->GetAvailableUndos() != undos
            || document->GetAvailableRedos() != redos) return nil;
        return @{@"faces": rows, @"metersPerUnit": @(unit),
            @"triangleMesh": @(wrapper->GeometryRepresentationForLabel(label)
                == OcctGeometryRepresentation::TriangleMesh),
            @"supportsNormal": @(wrapper->SupportsNormalTextureGeometryForLabel(label))};
    } catch (...) { return nil; }
}

- (NSDictionary<NSString *, id> *)debugE4OracleSavedAuthority {
    if (!NSThread.isMainThread) return nil;
    @try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) wrapper = viewer ? viewer->getDocument() : Handle(OcctDocument)();
        if (wrapper.IsNull() || wrapper->Document().IsNull()
            || wrapper->Document()->HasOpenCommand()) return nil;
        const auto& document = wrapper->Document();
        const auto undos = document->GetAvailableUndos();
        const auto redos = document->GetAvailableRedos();
        std::vector<core3d::asset_atlas::persistence::Record> records;
        if (!core3d::asset_atlas::persistence::ReadAll(document, records)) return nil;
        NSMutableArray *groups = [NSMutableArray array];
        for (const auto& record : records) {
            if (!record.value) return nil;
            core3d::painted_atlas_bake::owner::ExportCapture capture;
            if (core3d::painted_atlas_bake::owner::CaptureForExport(capture,
                    document, record.value->definition.key)
                != core3d::painted_atlas_bake::owner::Outcome::Prepared) return nil;
            NSMutableArray *sources = [NSMutableArray array];
            for (const auto& source : capture.sources) {
                [sources addObject:@{
                    @"memberIndex": @(source.memberIndex),
                    @"faceIndex": @(source.faceIndex),
                    @"origin": @(static_cast<unsigned>(source.origin)),
                    @"role": @(static_cast<unsigned>(source.fence.role)),
                    @"materialSlot": @(static_cast<unsigned>(source.materialSlot)),
                    @"resource": SavedGroupLayoutString(core3d::retained_solid::UUIDText(source.fence.resource)),
                    @"workingPNG": RawEvidenceData(source.envelope.workingBytes),
                    @"originalPNG": RawEvidenceData(source.envelope.originalBytes),
                    @"colorSpace": @(static_cast<unsigned>(source.fence.colorSpace)),
                    @"alpha": @(static_cast<unsigned>(source.envelope.alpha)),
                    @"transform": @[@(source.fence.transform.scale[0]), @(source.fence.transform.scale[1]),
                        @(source.fence.transform.offset[0]), @(source.fence.transform.offset[1]),
                        @(source.fence.transform.rotationDegrees), @(static_cast<unsigned>(source.fence.transform.wrapU)),
                        @(static_cast<unsigned>(source.fence.transform.wrapV))],
                }];
            }
            NSMutableArray *slots = [NSMutableArray array];
            for (const auto& slot : capture.sources.rawSlots) {
                NSMutableArray *scalars = [NSMutableArray array];
                for (double value : slot.materialScalars) [scalars addObject:@(value)];
                NSMutableArray *modes = [NSMutableArray array];
                for (auto value : slot.materialModes) [modes addObject:@(value)];
                [slots addObject:@{
                    @"memberIndex": @(slot.memberIndex),
                    @"slot": @(static_cast<unsigned>(slot.slot)),
                    @"present": @(slot.present), @"absent": @(!slot.present),
                    @"effectiveSourceIndex": @(slot.effectiveSourceIndex),
                    @"shadowed": @(!slot.shadowedSource.envelope.workingBytes.empty()),
                    @"shadowedPNG": RawEvidenceData(slot.shadowedSource.envelope.workingBytes),
                    @"materialScalars": scalars, @"materialModes": modes,
                }];
            }
            NSMutableArray *bindings = [NSMutableArray array];
            for (const auto& row : capture.sources.canonicalBindings)
                [bindings addObject:RawEvidenceData(row.bytes)];
            NSMutableArray *layerRows = [NSMutableArray array];
            NSMutableArray *layerBytes = [NSMutableArray array];
            TDF_LabelSequence roots;
            XCAFDoc_DocumentTool::ShapeTool(document->Main())->GetFreeShapes(roots);
            for (std::size_t member = 0; member < capture.savedAtlas.members.size(); ++member) {
                const auto& key = capture.savedAtlas.members[member].owner;
                const auto entity = core3d::retained_solid::UUIDText(key.entity);
                TDF_Label label;
                for (Standard_Integer index = 1; index <= roots.Length(); ++index) {
                    if (wrapper->EntityIdentifierForLabel(roots.Value(index)) == entity) {
                        if (!label.IsNull()) return nil;
                        label = roots.Value(index);
                    }
                }
                if (label.IsNull()) return nil;
                core3d::decal_layer::Definition definition;
                std::vector<std::uint8_t> canonical;
                const auto state = core3d::decal_layer::persistence::Read(document, label, definition, &canonical);
                if (state == core3d::decal_layer::persistence::ReadState::Malformed) return nil;
                [layerBytes addObject:RawEvidenceData(canonical)];
                for (std::size_t order = 0; order < definition.layers.size(); ++order) {
                    const auto& layer = definition.layers[order];
                    if (layer.placement.kind != core3d::decal_layer::PlacementKind::Face) return nil;
                    core3d::face_image::ResourceEnvelope image, mask;
                    if (!wrapper->ReadFaceImageResource(layer.image.resource, image)
                        || (layer.mask.present && !wrapper->ReadFaceImageResource(layer.mask.image.resource, mask))) return nil;
                    [layerRows addObject:@{
                        @"memberIndex": @(member), @"order": @(order),
                        @"faceIdentifier": SavedGroupLayoutString(core3d::retained_solid::UUIDText(layer.placement.face.receiver.face)),
                        @"selectorProof": RawEvidenceDigestText(layer.placement.face.receiver.selectorProof),
                        @"workingPNG": RawEvidenceData(image.workingBytes),
                        @"colorSpace": @(static_cast<unsigned>(layer.image.colorSpace)),
                        @"alpha": @(static_cast<unsigned>(layer.image.alpha)),
                        @"placement": @[@(layer.placement.face.anchorMeters[0]), @(layer.placement.face.anchorMeters[1]),
                            @(layer.widthMeters), @(layer.heightMeters), @(layer.placement.face.angleRadians), @(layer.opacity)],
                        @"maskPresent": @(layer.mask.present),
                        @"maskPNG": RawEvidenceData(mask.workingBytes),
                        @"maskColorSpace": @(static_cast<unsigned>(layer.mask.image.colorSpace)),
                        @"maskAlpha": @(static_cast<unsigned>(layer.mask.image.alpha)),
                        @"maskUsesLuminance": @(layer.mask.channel == core3d::decal_layer::MaskChannel::LinearLuminance),
                        @"maskInverted": @(layer.mask.inverted),
                        @"maskTransform": @[@(layer.mask.transform.scale[0]), @(layer.mask.transform.scale[1]),
                            @(layer.mask.transform.offset[0]), @(layer.mask.transform.offset[1]),
                            @(layer.mask.transform.rotationDegrees), @(static_cast<unsigned>(layer.mask.transform.wrapU)),
                            @(static_cast<unsigned>(layer.mask.transform.wrapV))],
                    }];
                }
            }
            [groups addObject:@{
                @"resolution": @(capture.savedAtlas.resolutionTexels),
                @"gutter": @(capture.savedAtlas.gutterTexels),
                @"memberCount": @(capture.savedAtlas.members.size()),
                @"sources": sources, @"rawSlots": slots,
                @"layers": layerRows, @"canonicalLayers": layerBytes,
                @"canonicalBindings": bindings,
                @"canonicalAtlas": RawEvidenceData(capture.canonicalAtlasBytes),
                @"canonicalBake": RawEvidenceData(capture.canonicalBakeBytes),
            }];
        }
        if (document->HasOpenCommand() || document->GetAvailableUndos() != undos
            || document->GetAvailableRedos() != redos) return nil;
        return @{@"scope": @"pre-export-committed-document-strict-read",
            @"groups": groups, @"undoCount": @(undos), @"redoCount": @(redos)};
    } @catch (...) { return nil; }
}
@end
#endif
