//
//  Core3DViewController+ExportManager.m
//  Core3D
//
//  Created by Dmitriy Zadorozhnyy on 24.04.2024.
//

#import <Foundation/Foundation.h>
#import "GLViewController.h"
#import "../Export/Core3DNativeExportOperation+Private.h"
#import "../Viewport/Core3DSceneSnapshot.h"
#import <Core3D/Core3DViewController+AvailabilityManager.h>
#import <Core3D/Core3DViewController+ExportManager.h>

#include "GLViewController+Trick.h"
#include "../OCCTKit/DecalLayerPersistence.hxx"
#include <PCDM_ReadWriter.hxx>
#include <Prs3d_Drawer.hxx>
#include <Storage_Data.hxx>
#include <Storage_HeaderData.hxx>
#include <TDocStd_FormatVersion.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <cmath>
#include <cstring>
#include <limits>
#include <sstream>
#import "../Viewport/Core3DSceneSnapshotFactory.hpp"

namespace {

NSString *DecalCoverageFailureCause(core3d::decal_layer::bake::Status status) {
    using Status = core3d::decal_layer::bake::Status;
    switch (status) {
        case Status::Unsupported: return @"unsupported";
        case Status::VisibilityInconclusive: return @"visibility-inconclusive";
        case Status::Malformed: return @"malformed";
        case Status::Stale: return @"stale";
        case Status::Budget: return @"budget";
        case Status::Baked: return nil;
    }
    return nil;
}

// Names the first committed-export admission check that refuses, or nullptr
// when export may capture the committed document. Read-only: the refusal
// cause is diagnostic evidence and never changes what is admitted.
const char *CommittedExportBlocker(
    const std::shared_ptr<core3d::Core3DViewer>& viewer) {
    if (viewer == nullptr) return "viewer-missing";
    if (viewer->hasUnresolvedOrdinaryEdit()) return "unresolved-ordinary-edit";
    const Handle(OcctDocument) document = viewer->getDocument();
    const Handle(TDocStd_Document) transaction = document.IsNull()
        ? Handle(TDocStd_Document)()
        : document->ChangeDocument();
    const auto objectInteractor = viewer->getObjectInteractor();
    const auto shapeInteractor = viewer->getShapeInteractor();
    if (transaction.IsNull()) return "document-missing";
    if (transaction->HasOpenCommand()) return "document-open-command";
    if (objectInteractor == nullptr) return "object-interactor-missing";
    if (shapeInteractor == nullptr) return "shape-interactor-missing";
    if (objectInteractor->hasUnresolvedDuplicate()) return "unresolved-duplicate";
    if (objectInteractor->hasActiveBoolean()) return "active-boolean";
    if (objectInteractor->hasUnresolvedBoolean()) return "unresolved-boolean";
    if (objectInteractor->hasUnresolvedMirrorObjects()) return "unresolved-mirror";
    if (objectInteractor->hasActiveLinearArray()) return "active-linear-array";
    if (objectInteractor->hasUnresolvedLinearArray()) return "unresolved-linear-array";
    if (objectInteractor->hasActiveRadialArray()) return "active-radial-array";
    if (objectInteractor->hasUnresolvedRadialArray()) return "unresolved-radial-array";
    if (shapeInteractor->hasActiveExtrusion()) return "active-extrusion";
    if (shapeInteractor->hasActiveBevel()) return "active-bevel";
    if (shapeInteractor->hasActiveShell()) return "active-shell";
    if (shapeInteractor->hasUnresolvedShell()) return "unresolved-shell";
    return nullptr;
}

bool CanCaptureCommittedExport(
    const std::shared_ptr<core3d::Core3DViewer>& viewer) {
    return CommittedExportBlocker(viewer) == nullptr;
}

// Names why canExportType refused for a nonempty document (diagnostic only).
const char *ExportTypeBlocker(
    const std::shared_ptr<core3d::Core3DViewer>& viewer) {
    if (viewer == nullptr) return "viewer-missing";
    const Handle(OcctDocument) document = viewer->getDocument();
    if (!document.IsNull() && document->NativeBooleanOwnerBlocksOtherWork())
        return "boolean-owner";
    if (!document.IsNull() && document->HasUnresolvedTreatmentHistoryCompanion())
        return "treatment-history-companion";
    if (viewer->hasUnresolvedOrdinaryEdit()) return "unresolved-ordinary-edit";
    if (viewer->hasUnresolvedDuplicate()) return "unresolved-duplicate";
    if (viewer->hasUnresolvedEdit()) return "array-or-mirror-committing";
    if (document.IsNull()) return "document-missing";
    if (!document->ValidateGeometryRepresentations())
        return "geometry-representation-invalid";
    if (document->SupportedGeometryExportFormats() == 0)
        return "document-formats-none";
    return "format-capability-missing";
}

bool SameCommittedPublication(Core3DSceneSnapshot *expected,
                              Core3DSceneSnapshot *current) {
    return expected != nil
        && current != nil
        && [expected.publicationSourceIdentifier
            isEqualToString:current.publicationSourceIdentifier]
        && expected.revisions.documentGeneration
            == current.revisions.documentGeneration
        && expected.revisions.modelRevision == current.revisions.modelRevision;
}

// Derive scope from one committed publication, before creating any private
// files. A missing or inconsistent selected item cannot widen the export.
NSArray<NSString *> *CaptureSelectedExportIdentifiers(Core3DSceneSnapshot *snapshot) {
    constexpr NSUInteger maximumItems = 50'000;
    constexpr NSUInteger maximumIdentifierBytes = 128;
    // "Only selected objects" (CTO 18 Nov 09:23): Object mode takes the selected whole
    // objects, exactly as before. Face, Edge or Vertex mode takes every part that owns a
    // selected element, whole (several elements of one part name it once). A valid scene
    // marks exactly those owners selected in every mode (IsValidSceneSnapshotImpl), so
    // the owner must still be a visible, selected shaded model item. The app's
    // GLB/USDZ/FBX writers keep the same rule (ModelEditorExportSelection).
    if (snapshot == nil) {
        return nil;
    }
    const Core3DSceneElementKind mode = snapshot.selectionMode;
    const BOOL ownerMode = mode == Core3DSceneElementKindFace
        || mode == Core3DSceneElementKindEdge
        || mode == Core3DSceneElementKindVertex;
    if ((mode != Core3DSceneElementKindObject && !ownerMode)
        || snapshot.selection.selectedElements.count == 0
        || snapshot.selection.selectedElements.count > maximumItems
        || snapshot.renderItems.count > maximumItems) {
        return nil;
    }
    NSMutableSet<NSString *> *selected = [NSMutableSet set];
    NSMutableArray<NSString *> *ordered = [NSMutableArray array];
    for (Core3DSceneElementIdentifier *element in snapshot.selection.selectedElements) {
        NSString *identifier = element.entityIdentifier;
        NSData *bytes = [identifier dataUsingEncoding:NSUTF8StringEncoding
                                allowLossyConversion:NO];
        if (element.kind != mode
            || (!ownerMode && element.topologyIndex != 0)
            || bytes.length == 0 || bytes.length > maximumIdentifierBytes
            || memchr(bytes.bytes, 0, bytes.length) != nullptr
            || (!ownerMode && [selected containsObject:identifier])) {
            return nil;
        }
        if ([selected containsObject:identifier]) {
            continue;
        }
        [selected addObject:identifier];
        [ordered addObject:identifier];
    }
    NSMutableSet<NSString *> *matched = [NSMutableSet set];
    for (Core3DSceneRenderItemSnapshot *item in snapshot.renderItems) {
        if (item.renderRole != Core3DSceneRenderRoleModel
            || item.coordinateSpace != Core3DSceneCoordinateSpaceWorld
            || item.renderStyle != Core3DSceneRenderStyleShaded
            || ![selected containsObject:item.entityIdentifier]) {
            continue;
        }
        if (!item.isVisible || !item.isSelected
            || [matched containsObject:item.entityIdentifier]) {
            return nil;
        }
        [matched addObject:item.entityIdentifier];
    }
    return [matched isEqualToSet:selected] ? [ordered copy] : nil;
}

} // namespace

// Shared implementation keeps every legacy overload on the same path.
@interface Core3DViewController (NativeExportPreparation)
- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality
    objColorConvention:(Core3DOBJColorConvention)objColorConvention
    error:(NSError **)error;
@end

@implementation Core3DViewController (ExportManager)

- (BOOL)requestNativeStorageVersion:(NSInteger)version
                           expected:(Core3DSceneSnapshot *)expected {
    if (![NSThread isMainThread]
        || (version != TDocStd_FormatVersion_VERSION_11
            && version != TDocStd_FormatVersion_CURRENT)
        || expected == nil
        || GLController == nil) {
        return NO;
    }
    try {
        const std::shared_ptr<core3d::Core3DViewer> viewer =
            GLController.viewer;
        const Handle(OcctDocument) document = viewer == nullptr
            ? Handle(OcctDocument)()
            : viewer->getDocument();
        if (!CanCaptureCommittedExport(viewer)
            || !viewer->canBeginCommittedEdit()
            || document.IsNull()) {
            return NO;
        }
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!SameCommittedPublication(expected, current)) {
            return NO;
        }
        const Handle(TDocStd_Document)& transaction = document->Document();
        if (transaction.IsNull() || transaction->HasOpenCommand()) {
            return NO;
        }
        const TDocStd_FormatVersion previous =
            transaction->StorageFormatVersion();
        if (previous != TDocStd_FormatVersion_VERSION_11
            && previous != TDocStd_FormatVersion_CURRENT) {
            return NO;
        }
        const TDocStd_FormatVersion requested =
            static_cast<TDocStd_FormatVersion>(version);
        if (previous == requested) {
            return YES;
        }
        transaction->ChangeStorageFormatVersion(requested);
        if (transaction->StorageFormatVersion() == requested) {
            return YES;
        }
        transaction->ChangeStorageFormatVersion(previous);
        return NO;
    } catch (...) {
        return NO;
    }
}

- (NSNumber *)nativeStorageVersionForExpectedScene:
    (Core3DSceneSnapshot *)expected {
    if (![NSThread isMainThread] || expected == nil || GLController == nil) {
        return nil;
    }
    try {
        const std::shared_ptr<core3d::Core3DViewer> viewer =
            GLController.viewer;
        const Handle(OcctDocument) document = viewer == nullptr
            ? Handle(OcctDocument)()
            : viewer->getDocument();
        if (!CanCaptureCommittedExport(viewer) || document.IsNull()) {
            return nil;
        }
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!SameCommittedPublication(expected, current)) {
            return nil;
        }
        const Handle(TDocStd_Document)& transaction = document->Document();
        if (transaction.IsNull()) {
            return nil;
        }
        return @(static_cast<NSInteger>(transaction->StorageFormatVersion()));
    } catch (...) {
        return nil;
    }
}

+ (NSNumber *)nativeStorageVersionOfAssetData:(NSData *)data {
    constexpr NSUInteger maximumBytes = 256ull * 1024ull * 1024ull;
    if (data.length == 0 || data.length > maximumBytes || data.bytes == nullptr) {
        return nil;
    }
    try {
        const std::string bytes(static_cast<const char *>(data.bytes), data.length);
        std::istringstream stream(bytes, std::ios::in | std::ios::binary);
        Handle(Storage_Data) stored;
        const TCollection_ExtendedString format =
            PCDM_ReadWriter::FileFormat(stream, stored);
        if (!stream || !format.IsEqual(TCollection_ExtendedString("BinXCAF"))
            || stored.IsNull() || stored->HeaderData().IsNull()) {
            return nil;
        }
        const TCollection_AsciiString version =
            stored->HeaderData()->StorageVersion();
        if (!version.IsIntegerValue()) {
            return nil;
        }
        const Standard_Integer value = version.IntegerValue();
        if (value != TDocStd_FormatVersion_VERSION_11
            && value != TDocStd_FormatVersion_CURRENT) {
            return nil;
        }
        return @(value);
    } catch (...) {
        return nil;
    }
}

- (NSURL *)exportWithType:(ExportType)exportType {
    // USDZ is owned by the Swift snapshot writer. Never let the legacy
    // GLController dispatch interpret the distinct destination value.
    if (exportType == ExportTypeUsdz) {
        return nil;
    }
    if (![self canExportType:exportType]) {
        return nil;
    }
    if (exportType == ExportTypeObj || exportType == ExportTypeGltf) {
        if (![NSThread isMainThread] || GLController == nil) return nil;
        try {
            const std::shared_ptr<core3d::Core3DViewer> viewer =
                GLController.viewer;
            const Handle(OcctDocument) document = viewer == nullptr
                ? Handle(OcctDocument)()
                : viewer->getDocument();
            if (!CanCaptureCommittedExport(viewer) || document.IsNull()) {
                return nil;
            }
            if (exportType == ExportTypeObj) {
                const Handle(TDocStd_Document)& ocafDocument =
                    document->Document();
                if (ocafDocument.IsNull()
                    || !XCAFDoc_DocumentTool::CheckShapeTool(
                        ocafDocument->Main())) {
                    return nil;
                }
                const Handle(XCAFDoc_ShapeTool) shapeTool =
                    XCAFDoc_DocumentTool::ShapeTool(ocafDocument->Main());
                if (shapeTool.IsNull()) return nil;
                TDF_LabelSequence roots;
                shapeTool->GetFreeShapes(roots);
                if (core3d::decal_layer::persistence::ReadExportClosure(
                        ocafDocument, roots, []() noexcept { return false; })
                    != core3d::decal_layer::persistence::ExportClosureState::Absent) {
                    return nil;
                }
            } else {
                const CGSize size = GLController.drawableSize;
                if (!std::isfinite(size.width) || !std::isfinite(size.height)
                    || size.width < 1 || size.height < 1
                    || size.width > std::numeric_limits<std::uint32_t>::max()
                    || size.height > std::numeric_limits<std::uint32_t>::max()) {
                    return nil;
                }
                const auto sourceScene = viewer->captureSceneSnapshot(
                    static_cast<std::uint32_t>(std::llround(size.width)),
                    static_cast<std::uint32_t>(std::llround(size.height)));
                if (!sourceScene
                    || !core3d::scene::IsValidSceneSnapshot(*sourceScene)) {
                    return nil;
                }
                // This synchronous API still forwards to GLController's
                // legacy glTF writer, which does not consume the validated
                // E4 snapshot above. Snapshot success is not an admission
                // token for a different writer: keep E4 strictly refused.
                const Handle(TDocStd_Document)& ocafDocument =
                    document->Document();
                if (ocafDocument.IsNull()
                    || !XCAFDoc_DocumentTool::CheckShapeTool(
                        ocafDocument->Main())) return nil;
                const Handle(XCAFDoc_ShapeTool) shapeTool =
                    XCAFDoc_DocumentTool::ShapeTool(ocafDocument->Main());
                if (shapeTool.IsNull()) return nil;
                TDF_LabelSequence roots;
                shapeTool->GetFreeShapes(roots);
                if (core3d::decal_layer::persistence::ReadExportClosure(
                        ocafDocument, roots, []() noexcept { return false; })
                    != core3d::decal_layer::persistence::
                        ExportClosureState::Absent) return nil;
            }
        } catch (...) {
            return nil;
        }
    }
    return [GLController exportWithType:exportType];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType {
    return [self prepareNativeExportOperationWithType:exportType
                                 selectedObjectsOnly:NO];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly {
    return [self prepareNativeExportOperationWithType:exportType
                                 selectedObjectsOnly:selectedObjectsOnly
                                         meshQuality:Core3DExportMeshQualityViewport];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality {
    return [self prepareNativeExportOperationWithType:exportType
                                 selectedObjectsOnly:selectedObjectsOnly
                                         meshQuality:meshQuality
                                  objColorConvention:Core3DOBJColorConventionCurrent];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality error:(NSError **)error {
    return [self prepareNativeExportOperationWithType:exportType
                                 selectedObjectsOnly:selectedObjectsOnly
                                         meshQuality:meshQuality
                                  objColorConvention:Core3DOBJColorConventionCurrent
                                               error:error];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality
    objColorConvention:(Core3DOBJColorConvention)objColorConvention {
    return [self prepareNativeExportOperationWithType:exportType
                                 selectedObjectsOnly:selectedObjectsOnly
                                         meshQuality:meshQuality
                                  objColorConvention:objColorConvention
                                               error:nil];
}

- (Core3DNativeExportOperation *)prepareNativeExportOperationWithType:
    (ExportType)exportType selectedObjectsOnly:(BOOL)selectedObjectsOnly
    meshQuality:(Core3DExportMeshQuality)meshQuality
    objColorConvention:(Core3DOBJColorConvention)objColorConvention
    error:(NSError **)error {
    if (error != nullptr) *error = nil;
    const auto refuse = [error](NSString *stage,
                                const char *cause = nullptr) -> Core3DNativeExportOperation * {
        if (error != nullptr) {
            NSMutableDictionary *info = [@{
                NSLocalizedDescriptionKey: @"Native export preparation failed.",
                @"Core3DNativeExportFailureStage": stage,
            } mutableCopy];
            if (cause != nullptr) {
                info[@"Core3DNativeExportFailureCause"] =
                    [NSString stringWithUTF8String:cause];
            }
            *error = [NSError errorWithDomain:Core3DNativeExportErrorDomain
                code:Core3DNativeExportErrorInvalidState
                userInfo:[info copy]];
        }
        return nil;
    };
    if (objColorConvention < Core3DOBJColorConventionCurrent
        || objColorConvention > Core3DOBJColorConventionEncoded
        || (exportType != ExportTypeObj && objColorConvention != Core3DOBJColorConventionCurrent)) {
        return refuse(@"obj-color-convention");
    }
    if (meshQuality < Core3DExportMeshQualityViewport
        || meshQuality > Core3DExportMeshQualityLight
        || (meshQuality != Core3DExportMeshQualityViewport
            && exportType != ExportTypeObj && exportType != ExportTypeStl && exportType != ExportTypeGltf)) {
        return refuse(@"mesh-quality");
    }
    if ((selectedObjectsOnly && exportType != ExportTypeStl && exportType != ExportTypeObj
            && exportType != ExportTypeGltf && exportType != ExportTypeStep)
        || ![NSThread isMainThread]
        || (exportType != ExportTypeObj
            && exportType != ExportTypeStl
            && exportType != ExportTypeStep
            && exportType != ExportTypeGltf)
        || GLController == nil) {
        return refuse(@"preparation-admission");
    }

    NSURL *inputRoot = nil;
    NSURL *cleanupRoot = nil;
    try {
        const std::shared_ptr<core3d::Core3DViewer> viewer =
            GLController.viewer;
        const Handle(OcctDocument) document = viewer == nullptr
            ? Handle(OcctDocument)()
            : viewer->getDocument();
        if (const char *blocker = CommittedExportBlocker(viewer)) {
            return refuse(@"committed-export-admission", blocker);
        }
        if (document.IsNull()) {
            return refuse(@"committed-export-admission", "document-missing");
        }
        if (![self canExportType:exportType]
            && !document->IsGeometryDocumentEmpty()) {
            return refuse(@"committed-export-admission", ExportTypeBlocker(viewer));
        }

        core3d::scene::OcctSceneSnapshotBuilder::SnapshotPointer sourceScene;
        if (exportType == ExportTypeGltf) {
            const CGSize size = GLController.drawableSize;
            if (!std::isfinite(size.width) || !std::isfinite(size.height)
                || size.width < 1 || size.height < 1
                || size.width > std::numeric_limits<std::uint32_t>::max()
                || size.height > std::numeric_limits<std::uint32_t>::max()) { return refuse(@"drawable-size"); }
            core3d::scene::SceneSnapshotCaptureFailure captureFailure;
            sourceScene = viewer->captureSceneSnapshot(
                static_cast<std::uint32_t>(std::llround(size.width)),
                static_cast<std::uint32_t>(std::llround(size.height)),
                &captureFailure);
            if (captureFailure.decalCoverageStatus.has_value()) {
                if (error != nullptr) {
                    *error = [NSError errorWithDomain:Core3DNativeExportErrorDomain
                        code:Core3DNativeExportErrorDecalCoverageRefused
                        userInfo:@{
                            NSLocalizedDescriptionKey: @"Native decal coverage was refused.",
                            @"Core3DNativeExportFailureStage":
                                [NSString stringWithUTF8String:captureFailure.stage],
                            @"Core3DNativeExportFailureCause":
                                DecalCoverageFailureCause(*captureFailure.decalCoverageStatus),
                        }];
                }
                return nil;
            }
            // Snapshot validation includes E4's owner/proof/face/texture
            // cardinality. A malformed, stale, unresolved or unbaked record
            // therefore refuses before the private snapshot or destination
            // staging directory is created.
            if (!sourceScene
                || !core3d::scene::IsValidSceneSnapshot(*sourceScene)) {
                return refuse(@"scene-capture");
            }
        }
        NSArray<NSString *> *selectedIdentifiers = nil;
        if (selectedObjectsOnly) {
            selectedIdentifiers = CaptureSelectedExportIdentifiers(
                sourceScene ? Core3DCreateSceneSnapshotDTO(*sourceScene) : [self captureExportSceneSnapshot]);
            if (selectedIdentifiers == nil) {
                return refuse(@"selected-export-identifiers");
            }
        }

        Aspect_TypeOfDeflection deflectionType = Aspect_TOD_RELATIVE;
        Standard_Real deviationCoefficient = 0.001;
        Standard_Real deviationAngle = 20.0 * M_PI / 180.0;
        Standard_Real maximalChordialDeviation = 0.0001;
        if (exportType != ExportTypeStep) {
            const Handle(AIS_InteractiveContext)& context =
                viewer->AisContext();
            const Handle(Prs3d_Drawer) drawer = context.IsNull()
                ? Handle(Prs3d_Drawer)()
                : context->DefaultDrawer();
            if (drawer.IsNull()) {
                return refuse(@"mesh-drawer");
            }
            deflectionType = drawer->TypeOfDeflection();
            deviationCoefficient = drawer->DeviationCoefficient();
            deviationAngle = drawer->DeviationAngle();
            maximalChordialDeviation =
                drawer->MaximalChordialDeviation();
            if ((deflectionType != Aspect_TOD_ABSOLUTE
                 && deflectionType != Aspect_TOD_RELATIVE)
                || !std::isfinite(deviationCoefficient)
                || deviationCoefficient <= 0.0
                || !std::isfinite(deviationAngle)
                || deviationAngle <= 0.0
                || !std::isfinite(maximalChordialDeviation)
                || maximalChordialDeviation <= 0.0) {
                NSLog(@"[NativeExport] Invalid mesh settings: type=%ld coefficient=%g angle=%g chord=%g",
                      static_cast<long>(deflectionType),
                      deviationCoefficient,
                      deviationAngle,
                      maximalChordialDeviation);
                return refuse(@"mesh-settings");
            }
        }

        if (meshQuality != Core3DExportMeshQualityViewport) {
            deflectionType = Aspect_TOD_RELATIVE;
            // Dimensionless chord coefficients and angles in radians. These
            // belong to the export operation, never the live AIS drawer.
            // Light starts from Coarse's chord (CTO 30 Nov 04:07); its turn
            // angle is chosen per part in the export operation.
            deviationCoefficient = (meshQuality == Core3DExportMeshQualityCoarse
                    || meshQuality == Core3DExportMeshQualityLight)
                ? 0.01 : (meshQuality == Core3DExportMeshQualityFine ? 0.00025
                    : Core3DExportStandardDeviationCoefficient);
            // Fine also resolves angular curvature on swept surfaces. A chord
            // coefficient alone can admit visibly coarser large-radius turns.
            // This remains a bounded preset, not a physical-error guarantee.
            // Fine turns at 12 degrees (CTO 17 Nov 12:47, games first): at 7.5
            // every curved surface, however small, was split every 7.5 degrees
            // and the desk lamp's shade alone was 318,838 triangles. The one
            // constant to set back to 7.5 to reverse.
            const Standard_Real fineDeviationAngleDegrees = 12.0;
            deviationAngle = ((meshQuality == Core3DExportMeshQualityCoarse
                    || meshQuality == Core3DExportMeshQualityLight)
                ? 30.0 : (meshQuality == Core3DExportMeshQualityFine
                    ? fineDeviationAngleDegrees : Core3DExportStandardDeviationAngleDegrees))
                * M_PI / 180.0;
        }

        NSFileManager *fileManager = NSFileManager.defaultManager;
        NSURL *temporaryDirectory = fileManager.temporaryDirectory;
        NSString *identifier = NSUUID.UUID.UUIDString;
        inputRoot = [temporaryDirectory URLByAppendingPathComponent:
            [@"Core3DNativeExportInput-" stringByAppendingString:identifier]
            isDirectory:YES];
        cleanupRoot = [temporaryDirectory URLByAppendingPathComponent:
            [@"Core3DNativeExportOutput-" stringByAppendingString:identifier]
            isDirectory:YES];
        NSURL *packageRoot = [cleanupRoot
            URLByAppendingPathComponent:@"contents"
            isDirectory:YES];
        NSError *directoryError = nil;
        if (![fileManager createDirectoryAtURL:inputRoot
                    withIntermediateDirectories:NO
                                     attributes:nil
                                          error:&directoryError]
            || ![fileManager createDirectoryAtURL:packageRoot
                       withIntermediateDirectories:YES
                                        attributes:nil
                                             error:&directoryError]) {
            NSLog(@"[NativeExport] Temporary directory creation failed: %@",
                  directoryError.localizedDescription);
            [fileManager removeItemAtURL:inputRoot error:nil];
            [fileManager removeItemAtURL:cleanupRoot error:nil];
            return refuse(@"temporary-directory");
        }

        NSURL *snapshotBase = [inputRoot
            URLByAppendingPathComponent:@"document.tmp"
            isDirectory:NO];
        const std::string snapshotPath = viewer->getDocument()->save(
            snapshotBase.path.UTF8String);
        if (snapshotPath.empty()) {
            NSLog(@"[NativeExport] Private document save failed");
            [fileManager removeItemAtURL:inputRoot error:nil];
            [fileManager removeItemAtURL:cleanupRoot error:nil];
            return refuse(@"private-document-save");
        }
        NSString *snapshotPathString = [NSString
            stringWithUTF8String:snapshotPath.c_str()];
        if (snapshotPathString == nil) {
            NSLog(@"[NativeExport] Private document path was not UTF-8");
            [fileManager removeItemAtURL:inputRoot error:nil];
            [fileManager removeItemAtURL:cleanupRoot error:nil];
            return refuse(@"private-document-path");
        }
        NSURL *snapshotURL = [NSURL fileURLWithPath:snapshotPathString];
        NSString *inputPrefix = [inputRoot.path stringByAppendingString:@"/"];
        NSDictionary<NSFileAttributeKey, id> *attributes = [fileManager
            attributesOfItemAtPath:snapshotURL.path
            error:nil];
        const unsigned long long snapshotByteCount =
            [attributes[NSFileSize] unsignedLongLongValue];
        if (![snapshotURL.path hasPrefix:inputPrefix]
            || ![attributes[NSFileType] isEqualToString:NSFileTypeRegular]
            || snapshotByteCount == 0
            || snapshotByteCount > 256ull * 1024ull * 1024ull) {
            NSLog(@"[NativeExport] Private document postflight failed: type=%@ bytes=%llu contained=%d",
                  attributes[NSFileType],
                  snapshotByteCount,
                  [snapshotURL.path hasPrefix:inputPrefix]);
            [fileManager removeItemAtURL:inputRoot error:nil];
            [fileManager removeItemAtURL:cleanupRoot error:nil];
            return refuse(@"private-document-postflight");
        }

        Core3DNativeExportOperation *operation =
            [[Core3DNativeExportOperation alloc]
                initWithSnapshotURL:snapshotURL
                snapshotCleanupURL:inputRoot
                packageRootURL:packageRoot
                cleanupURL:cleanupRoot
                exportType:exportType
                selectedEntityIdentifiers:selectedIdentifiers
                meshQuality:meshQuality
                objColorConvention:objColorConvention
                deflectionType:static_cast<NSInteger>(deflectionType)
                deviationCoefficient:deviationCoefficient
                deviationAngle:deviationAngle
                maximalChordialDeviation:maximalChordialDeviation
                sourceScene:sourceScene selectedObjectsOnly:selectedObjectsOnly];
        if (operation == nil) {
            NSLog(@"[NativeExport] Operation construction failed");
            [fileManager removeItemAtURL:inputRoot error:nil];
            [fileManager removeItemAtURL:cleanupRoot error:nil];
            return refuse(@"operation-construction");
        }
        return operation;
    } catch (...) {
        if (inputRoot != nil) {
            [NSFileManager.defaultManager removeItemAtURL:inputRoot error:nil];
        }
        if (cleanupRoot != nil) {
            [NSFileManager.defaultManager removeItemAtURL:cleanupRoot error:nil];
        }
        return refuse(@"preparation-exception");
    }
}

- (Core3DSceneSnapshot *)captureExportSceneSnapshot {
    if (![NSThread isMainThread] || GLController == nil) {
        return nil;
    }

    try {
        const std::shared_ptr<core3d::Core3DViewer> viewer =
            GLController.viewer;
        const Handle(OcctDocument) document = viewer == nullptr
            ? Handle(OcctDocument)()
            : viewer->getDocument();
        if (!CanCaptureCommittedExport(viewer)
            || document.IsNull()
            || (![self canExportType:ExportTypeGltf]
                && !document->IsGeometryDocumentEmpty())) {
            return nil;
        }

        return [self captureSceneSnapshot];
    } catch (...) {
        return nil;
    }
}

@end
