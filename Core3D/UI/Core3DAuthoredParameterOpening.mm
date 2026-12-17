#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <sstream>
#import "Core3DAuthoredParameterOpening.h"
#include "../OCCTKit/BooleanPartLimit.hxx"
#import "../OCCTKit/GLViewController.h"
#import "../Viewport/Core3DSceneSnapshot.h"

#include "../OCCTKit/AuthoredParameterNativeOwner.hxx"
#include "../OCCTKit/OcctDocument.h"
#include "Core3DViewer.h"
#if DEBUG
#include "../OCCTKit/PartBooleanAnalyticPlacementProof.hxx"
#include "../OCCTKit/PartBooleanCorrespondence.hxx"
#include "../OCCTKit/CompositeRecipeCodec.hxx"
#include "../OCCTKit/PartBooleanDefinition.hxx"
#include <cstring>
#endif

#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_LayerTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <TDF_Tool.hxx>
#include <cmath>
#include <memory>

@interface Core3DRectangularLoftDefinition ()
- (core3d::rectangular_loft::Definition)nativeDefinition;
@end

namespace {
using NativeOwner = core3d::authored_parameter::Owner;

NSString *AuthoredIdentifier(const core3d::retained_recipe::UUID& value) {
    return [[NSUUID alloc] initWithUUIDBytes:value.data()].UUIDString;
}

bool SameExpectedScene(Core3DSceneSnapshot *expected, Core3DSceneSnapshot *current,
                       NSString *entity) noexcept {
    if (!expected || !current || !entity
        || ![expected.publicationSourceIdentifier isEqualToString:
             current.publicationSourceIdentifier]
        || expected.revisions.documentGeneration != current.revisions.documentGeneration
        || expected.revisions.modelRevision != current.revisions.modelRevision
        || expected.revisions.presentationRevision != current.revisions.presentationRevision
        || current.selectionMode != Core3DSceneElementKindObject
        || current.selection.selectedElements.count != 1) return false;
    Core3DSceneElementIdentifier *selected = current.selection.selectedElements.firstObject;
    Core3DSceneElementIdentifier *observed = expected.selection.selectedElements.firstObject;
    return expected.selection.selectedElements.count == 1
        && selected.kind == Core3DSceneElementKindObject
        && observed.kind == selected.kind
        && [selected.entityIdentifier isEqualToString:entity]
        && [observed.entityIdentifier isEqualToString:entity]
        && observed.topologyIndex == selected.topologyIndex
        && observed.geometryRevision == selected.geometryRevision;
}

TDF_Label ExactRoot(const Handle(OcctDocument)& document,
                    const std::string& entity) noexcept {
    try {
        if (document.IsNull() || document->Document().IsNull() || entity.empty()) return {};
        const auto shapes = XCAFDoc_DocumentTool::ShapeTool(document->Document()->Main());
        if (shapes.IsNull()) return {};
        TDF_LabelSequence roots; shapes->GetFreeShapes(roots);
        TDF_Label result; unsigned matches = 0;
        for (Standard_Integer index = 1; index <= roots.Length(); ++index) {
            if (document->EntityIdentifierForLabel(roots.Value(index)) == entity) {
                result = roots.Value(index); ++matches;
            }
        }
        return matches == 1 ? result : TDF_Label();
    } catch (...) { return {}; }
}

Core3DAuthoredParameterPreparationResult PublicResult(
    core3d::authored_parameter::Refusal refusal) noexcept {
    using Refusal = core3d::authored_parameter::Refusal;
    switch (refusal) {
        case Refusal::MalformedMutation:
        case Refusal::WrongThread:
            return Core3DAuthoredParameterPreparationResultMalformedMutation;
        case Refusal::ForeignOpening:
            return Core3DAuthoredParameterPreparationResultForeignOpening;
        case Refusal::StaleOpening:
            return Core3DAuthoredParameterPreparationResultStaleOpening;
        case Refusal::Cancelled:
            return Core3DAuthoredParameterPreparationResultCancelled;
        case Refusal::RecoveryRequired:
            return Core3DAuthoredParameterPreparationResultRecoveryRequired;
        case Refusal::None:
        case Refusal::UnsupportedCapability:
            return Core3DAuthoredParameterPreparationResultUnsupportedCapability;
    }
}

core3d::authored_loft::Field NativeLoftField(Core3DAuthoredLoftField field) noexcept {
    using Field = core3d::authored_loft::Field;
    switch (field) {
        case Core3DAuthoredLoftFieldStationZ: return Field::StationZ;
        case Core3DAuthoredLoftFieldStationCenterX: return Field::StationCenterX;
        case Core3DAuthoredLoftFieldStationCenterY: return Field::StationCenterY;
        case Core3DAuthoredLoftFieldFrameTranslationX: return Field::FrameTranslationX;
        case Core3DAuthoredLoftFieldFrameTranslationY: return Field::FrameTranslationY;
        case Core3DAuthoredLoftFieldFrameTranslationZ: return Field::FrameTranslationZ;
        case Core3DAuthoredLoftFieldFrameQuaternionX: return Field::FrameQuaternionX;
        case Core3DAuthoredLoftFieldFrameQuaternionY: return Field::FrameQuaternionY;
        case Core3DAuthoredLoftFieldFrameQuaternionZ: return Field::FrameQuaternionZ;
        case Core3DAuthoredLoftFieldFrameQuaternionW: return Field::FrameQuaternionW;
        case Core3DAuthoredLoftFieldFrameSignedScale: return Field::FrameSignedScale;
    }
}

NSString *LoftStatusCode(core3d::authored_loft::Status status) {
    using Status = core3d::authored_loft::Status;
    switch (status) {
        case Status::Prepared: return @"authored.none";
        case Status::Unchanged: return @"authored.unchanged";
        case Status::Malformed: return @"authored.loft.malformed";
        case Status::UnsupportedSource: return @"authored.loft.unsupported-source";
        case Status::IdentityChanged: return @"authored.loft.identity-changed";
        case Status::FieldChanged: return @"authored.loft.field-changed";
        case Status::InvalidDefinition: return @"authored.loft.invalid-definition";
    }
}

Core3DPartBooleanValues *BooleanPublicValues(
    const core3d::part_boolean::AnalyticDefinition& definition) {
    NSMutableArray<Core3DPartBooleanInputValues *> *inputs =
        [NSMutableArray arrayWithCapacity:2];
    for (std::size_t index = 0; index < 2; ++index) {
        const auto& value = definition.inputs[index];
        const double mm = value.metersPerUnit * 1000.0;
        if (!std::isfinite(mm) || mm <= 0) return nil;
        NSString *name = [[NSString alloc] initWithBytes:value.originalName.data()
            length:value.originalName.size() encoding:NSUTF8StringEncoding];
        Core3DPartBooleanInputValues *input = [[Core3DPartBooleanInputValues alloc]
            initWithRole:index == 0 ? @"left" : @"right" name:name ?: @""
            dimensionsMM:simd_make_double3(value.dimensions[0] * mm,
                value.dimensions[1] * mm, value.dimensions[2] * mm)
            translationMM:simd_make_double3(value.translation[0] * mm,
                value.translation[1] * mm, value.translation[2] * mm)
            rotationXYZW:simd_make_double4(value.rotationXYZW[0], value.rotationXYZW[1],
                value.rotationXYZW[2], value.rotationXYZW[3])
            metersPerUnit:value.metersPerUnit
            baseColorSRGB:simd_make_double3(value.originalMaterial.baseColorSRGB[0],
                value.originalMaterial.baseColorSRGB[1], value.originalMaterial.baseColorSRGB[2])
            metallic:value.originalMaterial.metallic roughness:value.originalMaterial.roughness];
        if (!input) return nil;
        [inputs addObject:input];
    }
    return [[Core3DPartBooleanValues alloc] initWithOperation:
        static_cast<Core3DPartBooleanOperation>(definition.operation) inputs:inputs];
}

double NativeLength(double publicValue, double original, double mm) noexcept {
    // A value returned by BooleanPublicValues is an immutable native original.
    // Preserve it instead of dividing the presentation value back into native
    // units, including the sign bit of zero.
    return publicValue == original * mm ? original : publicValue / mm;
}

bool BooleanRequest(const core3d::part_boolean::AnalyticDefinition& original,
                    Core3DPartBooleanValues *values,
                    core3d::part_boolean::AnalyticDefinition& requested) noexcept {
    requested = original;
    try {
        if (![values isKindOfClass:Core3DPartBooleanValues.class]
            || values.inputs.count != 2
            || values.operation < Core3DPartBooleanOperationUnion
            || values.operation > Core3DPartBooleanOperationIntersect) return false;
        requested.operation = static_cast<core3d::part_boolean::Operation>(values.operation);
        for (NSUInteger index = 0; index < 2; ++index) {
            Core3DPartBooleanInputValues *input = values.inputs[index];
            const auto& before = original.inputs[index];
            NSString *role = index == 0 ? @"left" : @"right";
            NSString *name = [[NSString alloc] initWithBytes:before.originalName.data()
                length:before.originalName.size() encoding:NSUTF8StringEncoding];
            if (![input isKindOfClass:Core3DPartBooleanInputValues.class]
                || input.family != Core3DPartBooleanInputFamilyAnalyticRectangularPrism
                || ![input.role isEqualToString:role] || ![input.name isEqualToString:name]
                || input.metersPerUnit != before.metersPerUnit
                || input.baseColorSRGB.x != before.originalMaterial.baseColorSRGB[0]
                || input.baseColorSRGB.y != before.originalMaterial.baseColorSRGB[1]
                || input.baseColorSRGB.z != before.originalMaterial.baseColorSRGB[2]
                || input.metallic != before.originalMaterial.metallic
                || input.roughness != before.originalMaterial.roughness) return false;
            const double mm = before.metersPerUnit * 1000.0;
            if (!std::isfinite(mm) || mm <= 0) return false;
            auto& after = requested.inputs[index];
            after.dimensions = {NativeLength(input.dimensionsMM.x, before.dimensions[0], mm),
                                NativeLength(input.dimensionsMM.y, before.dimensions[1], mm),
                                NativeLength(input.dimensionsMM.z, before.dimensions[2], mm)};
            after.translation = {NativeLength(input.translationMM.x, before.translation[0], mm),
                                 NativeLength(input.translationMM.y, before.translation[1], mm),
                                 NativeLength(input.translationMM.z, before.translation[2], mm)};
            after.rotationXYZW = {input.rotationXYZW.x, input.rotationXYZW.y,
                                  input.rotationXYZW.z, input.rotationXYZW.w};
        }
        return core3d::part_boolean::Valid(requested);
    } catch (...) { requested = {}; return false; }
}

#if DEBUG
using RotationQuaternion = std::array<double, 4>;

RotationQuaternion RotationOracleQuaternion(std::size_t kind) {
    const double angle = kind == 4 ? std::acos(-1.0) / 7.0
                                   : std::acos(-1.0) / (8.0 + kind);
    const double sine = std::sin(angle / 2), cosine = std::cos(angle / 2);
    if (kind == 1) return {{sine, 0, 0, cosine}};
    if (kind == 2) return {{0, sine, 0, cosine}};
    if (kind == 3) return {{0, 0, sine, cosine}};
    const double inverseRootSix = 1.0 / std::sqrt(6.0);
    return {{sine * inverseRootSix, sine * 2 * inverseRootSix,
             sine * inverseRootSix, cosine}};
}

core3d::part_boolean::AnalyticDefinition RotationOracleFixture(
    double unit, core3d::part_boolean::Operation operation,
    std::size_t rotatedInput, const RotationQuaternion& rotation) {
    namespace pb = core3d::part_boolean;
    pb::AnalyticDefinition value;
    value.operation = operation;
    const auto reads = pb::build::FixtureReads();
    const std::array<core3d::retained_recipe::DependencyRead, 2> inputs{
        reads.leftSource, reads.rightSource};
    const std::array<std::array<double, 3>, 2> dimensions{{
        {{12, 9, 7}}, {{9, 7, 5}}}};
    const std::array<core3d::part_boolean::analytic_placement_proof::Vec, 2> centres{{
        {0, 0, 0}, {1.3, 0.7, 0.4}}};
    for (std::size_t index = 0; index < 2; ++index) {
        auto& input = value.inputs[index];
        const auto& read = inputs[index];
        input.rootNode = read.locator.node;
        input.originalSourceFeature = read.locator.sourceFeature;
        input.commitments = {read.geometry, read.recipe, read.placement,
                             read.material, read.groups};
        input.dimensions = dimensions[index];
        input.rotationXYZW = index == rotatedInput
            ? rotation : RotationQuaternion{{0, 0, 0, 1}};
        const auto half = pb::analytic_placement_proof::Rotate(
            input.rotationXYZW, {input.dimensions[0] / 2,
                                 input.dimensions[1] / 2,
                                 input.dimensions[2] / 2});
        input.translation = {{centres[index].x - half.x,
                              centres[index].y - half.y,
                              centres[index].z - half.z}};
        input.metersPerUnit = unit;
        input.originalMaterial.identifier.fill(std::uint8_t(90 + index));
        input.originalMaterial.baseColorSRGB = index == 0
            ? std::array<double, 4>{{0.8, 0.2, 0.1, 1}}
            : std::array<double, 4>{{0.1, 0.3, 0.9, 1}};
        input.originalName = index == 0 ? "left-rotation-probe" : "right-rotation-probe";
    }
    return value;
}

bool SameQuaternionBits(const RotationQuaternion& value,
    const std::array<std::uint64_t, 4>& bits) noexcept {
    for (std::size_t index = 0; index < 4; ++index) {
        std::uint64_t expected = 0;
        std::memcpy(&expected, &value[index], sizeof(double));
        if (expected != bits[index]) return false;
    }
    return true;
}

NSDictionary *RotationOracleProbe(int32_t scenario) {
    @autoreleasepool {
        namespace pb = core3d::part_boolean;
        namespace proof = pb::analytic_placement_proof;
        NSMutableDictionary *answer = [NSMutableDictionary dictionary];
        const auto reads = pb::build::FixtureReads();
        if (scenario == 0) {
            bool all = true;
            std::size_t count = 0, maximumWork = 0, minimumCells = SIZE_MAX;
            NSDictionary *firstFailure = nil;
            for (double unit : {0.001, 1.0}) {
                for (std::size_t rotatedInput = 0; rotatedInput < 2; ++rotatedInput) {
                    for (pb::Operation operation : {pb::Operation::Union,
                         pb::Operation::Subtract, pb::Operation::Intersect}) {
                        for (std::size_t rotation = 1; rotation <= 4; ++rotation) {
                            const auto definition = RotationOracleFixture(unit, operation,
                                rotatedInput, RotationOracleQuaternion(rotation));
                            const auto built = pb::build::BuildAnalytic(
                                definition, unit, reads, reads);
                            const auto proven = proof::Prove(definition, built, unit);
                            if ((!built.complete || !proven.proven()) && !firstFailure) {
                                firstFailure = @{
                                    @"unit": @(unit), @"role": @(rotatedInput),
                                    @"operation": @(static_cast<int>(operation)),
                                    @"rotation": @(rotation), @"built": @(built.complete),
                                    @"source": @(proven.sourceEquations),
                                    @"volume": @(proven.operationOracle),
                                    @"planar": @(proven.completePlanarBoundary),
                                    @"correspondence": @(proven.correspondenceComplete),
                                    @"materials": @(proven.materialsComplete),
                                    @"solid": @(proven.connectedPositiveSolid),
                                    @"coverage": @(proven.completeBoundaryCoverage),
                                    @"orientation": @(proven.outwardOrientation),
                                    @"roles": @(proven.uniqueSourceAndCutRoles),
                                    @"bounded": @(proven.boundedArrangement),
                                    @"cells": @(proven.expectedCells),
                                    @"work": @(proven.work),
                                    @"expectedVolume": @(proven.expectedVolume),
                                    @"observedVolume": @(proven.observedVolume)};
                            }
                            all = all && built.complete && proven.proven();
                            maximumWork = std::max(maximumWork, proven.work);
                            minimumCells = std::min(minimumCells, proven.expectedCells);
                            ++count;
                        }
                    }
                }
            }
            answer[@"caseCount"] = @(count);
            answer[@"maximumWork"] = @(maximumWork);
            answer[@"minimumCells"] = @(minimumCells);
            answer[@"bothUnits"] = @(count == 48);
            answer[@"bothRolesAllOperationsXYZAndMixed"] = @(all);
            if (firstFailure) answer[@"firstFailure"] = firstFailure;
            answer[@"ok"] = @(all && count == 48
                && maximumWork <= proof::MaximumWork && minimumCells > 0);
            return answer;
        }
        if (scenario == 1) {
            bool positive = true, wrongBoundaryRejected = true;
            bool equalVolume = true, materialRejected = true;
            for (double unit : {0.001, 1.0}) {
                const auto definition = RotationOracleFixture(unit,
                    pb::Operation::Intersect, 1, RotationOracleQuaternion(4));
                const auto built = pb::build::BuildAnalytic(definition, unit, reads, reads);
                positive = positive && proof::Prove(definition, built, unit).proven();
                pb::build::AnalyticBuild displaced = built;
                gp_Trsf translation; translation.SetTranslation(gp_Vec(0.375, -0.25, 0.125));
                displaced.candidate.solid = BRepBuilderAPI_Transform(
                    built.candidate.solid, translation, Standard_True).Shape();
                const auto wrong = proof::Prove(definition, displaced, unit);
                wrongBoundaryRejected = wrongBoundaryRejected && !wrong.proven()
                    && !wrong.completeBoundaryCoverage;
                equalVolume = equalVolume && pb::correspondence::Near(
                    core3d::retained_part_boolean::Volume(displaced.candidate.solid),
                    core3d::retained_part_boolean::Volume(built.candidate.solid));
                auto wrongMaterial = definition;
                wrongMaterial.materialPolicy = static_cast<pb::MaterialPolicy>(255);
                materialRejected = materialRejected
                    && !proof::Prove(wrongMaterial, built, unit).proven();
            }
            answer[@"positive"] = @(positive);
            answer[@"wrongBoundaryRejected"] = @(wrongBoundaryRejected);
            answer[@"equalVolume"] = @(equalVolume);
            answer[@"materialRejected"] = @(materialRejected);
            answer[@"ok"] = @(positive && wrongBoundaryRejected
                && equalVolume && materialRejected);
            return answer;
        }
        bool exactBits = true, signDistinct = true, identityRejected = true;
        std::size_t count = 0;
        for (double unit : {0.001, 1.0}) {
            for (std::size_t rotatedInput = 0; rotatedInput < 2; ++rotatedInput) {
                for (std::size_t rotation = 1; rotation <= 4; ++rotation) {
                    const auto quaternion = RotationOracleQuaternion(rotation);
                    const auto definition = RotationOracleFixture(unit,
                        pb::Operation::Intersect, rotatedInput, quaternion);
                    const auto built = pb::build::BuildAnalytic(definition, unit, reads, reads);
                    const auto proven = proof::Prove(definition, built, unit);
                    exactBits = exactBits && proven.proven()
                        && SameQuaternionBits(quaternion,
                            proven.quaternionBits[rotatedInput]);
                    auto negative = quaternion;
                    for (double& coordinate : negative) coordinate = -coordinate;
                    const auto negativeDefinition = RotationOracleFixture(unit,
                        pb::Operation::Intersect, rotatedInput, negative);
                    const auto negativeBuilt = pb::build::BuildAnalytic(
                        negativeDefinition, unit, reads, reads);
                    const auto negativeProof = proof::Prove(
                        negativeDefinition, negativeBuilt, unit);
                    signDistinct = signDistinct && negativeProof.proven()
                        && SameQuaternionBits(negative,
                            negativeProof.quaternionBits[rotatedInput])
                        && negativeProof.quaternionBits[rotatedInput]
                            != proven.quaternionBits[rotatedInput];
                    ++count;
                }
            }
            const auto identity = RotationOracleFixture(unit,
                pb::Operation::Intersect, 0, {{0, 0, 0, -1}});
            const auto identityBuilt = pb::build::BuildAnalytic(identity, unit, reads, reads);
            identityRejected = identityRejected
                && !proof::Prove(identity, identityBuilt, unit).proven();
        }
        answer[@"caseCount"] = @(count);
        answer[@"exactBits"] = @(exactBits);
        answer[@"qAndNegativeQRemainBitDistinct"] = @(signDistinct);
        answer[@"negativeIdentityRejected"] = @(identityRejected);
        answer[@"ok"] = @(count == 16 && exactBits && signDistinct && identityRejected);
        return answer;
    }
}

NSDictionary *RotationCountedProbe(int32_t scenario) {
    @autoreleasepool {
        namespace pb = core3d::part_boolean;
        namespace proof = pb::analytic_placement_proof;
        namespace tb = core3d::retained_topology_budget;
        const auto reads = pb::build::FixtureReads();
        NSMutableDictionary *answer = [NSMutableDictionary dictionary];
        NSMutableArray *rows = [NSMutableArray array];
        bool all = true;
        for (double unit : {0.001, 1.0}) {
            const auto definition = RotationOracleFixture(unit,
                pb::Operation::Union, 0, RotationOracleQuaternion(4));
            if (scenario == 0) {
                tb::Counter budget;
                const std::atomic_bool cancelled(false);
                const auto replay = core3d::a1_analytic_input_adapter::
                    ReplayAuthoredCounted(definition, unit, reads, reads,
                                          budget, cancelled);
                const bool rowOK = replay.proven() && replay.usedRotationProof
                    && replay.rotationProof.proven()
                    && replay.fixedPoint.fixedPoint()
                    && budget.buildStages <= tb::MaximumBuildStages
                    && budget.topologyVisits <= tb::MaximumTopologyVisits;
                all = all && rowOK;
                [rows addObject:@{
                    @"unit": @(unit), @"proven": @(replay.proven()),
                    @"rotationProof": @(replay.rotationProof.proven()),
                    @"fixedPoint": @(replay.fixedPoint.fixedPoint()),
                    @"visits": @(budget.topologyVisits),
                    @"stages": @(budget.buildStages),
                    @"visitsC25": @(budget.visitsBySite[
                        std::size_t(tb::Site::C25AnalyticInput)]),
                    @"visitsC26": @(budget.visitsBySite[
                        std::size_t(tb::Site::C26AnalyticBoolean)]),
                    @"stagesC25": @(budget.stagesBySite[
                        std::size_t(tb::Site::C25AnalyticInput)]),
                    @"stagesC26": @(budget.stagesBySite[
                        std::size_t(tb::Site::C26AnalyticBoolean)])}];
                continue;
            }

            // Exercise the counted facade in isolation so the debt is known to
            // target its first expected-arrangement reservation, rather than a
            // producer pass earlier in the full replay.
            const auto built = pb::build::BuildAnalytic(
                definition, unit, reads, reads);
            tb::Counter deniedBudget;
            tb::debug::ArmDebtHook(tb::Site::C25AnalyticInput, 1,
                proof::MaximumWork - 1, tb::MaximumBuildStages);
            proof::Proof deniedProof;
            const std::atomic_bool running(false);
            const auto denied = proof::ProveCounted(definition, built, unit,
                deniedBudget, running, deniedProof);
            tb::debug::ClearDebtHook();
            const auto eventsAtStop = deniedBudget.chargeEvents;
            const auto visitsAtStop = deniedBudget.topologyVisits;
            const auto stagesAtStop = deniedBudget.buildStages;
            const bool laterCharge = deniedBudget.visit(1,
                tb::Site::C26AnalyticBoolean);
            tb::Counter cancelledBudget;
            proof::Proof cancelledProof;
            const std::atomic_bool cancelled(true);
            const auto cancelledStatus = proof::ProveCounted(definition, built,
                unit, cancelledBudget, cancelled, cancelledProof);
            const bool rowOK = built.complete
                && denied == tb::WalkStatus::BudgetDenied
                && deniedBudget.exhausted && !deniedProof.proven()
                && deniedBudget.firstDeniedSite == tb::Site::C25AnalyticInput
                && deniedBudget.firstDeniedRequested == proof::MaximumWork
                && !laterCharge && deniedBudget.chargeEvents == eventsAtStop
                && deniedBudget.topologyVisits == visitsAtStop
                && deniedBudget.buildStages == stagesAtStop
                && cancelledStatus == tb::WalkStatus::Cancelled
                && !cancelledProof.proven() && !cancelledBudget.exhausted
                && cancelledBudget.topologyVisits == 0
                && cancelledBudget.buildStages == 0;
            all = all && rowOK;
            [rows addObject:@{
                @"unit": @(unit), @"budgetDenied": @(denied
                    == tb::WalkStatus::BudgetDenied),
                @"sticky": @(deniedBudget.exhausted && !laterCharge),
                @"zeroAfterDenial": @(deniedBudget.chargeEvents == eventsAtStop
                    && deniedBudget.topologyVisits == visitsAtStop
                    && deniedBudget.buildStages == stagesAtStop),
                @"deniedSite": @(static_cast<int>(deniedBudget.firstDeniedSite)),
                @"deniedRequested": @(deniedBudget.firstDeniedRequested),
                @"cancelled": @(cancelledStatus == tb::WalkStatus::Cancelled),
                @"cancelledZeroWork": @(cancelledBudget.topologyVisits == 0
                    && cancelledBudget.buildStages == 0)}];
        }
        answer[@"rows"] = rows;
        answer[@"bothUnits"] = @(rows.count == 2);
        answer[@"ok"] = @(all && rows.count == 2);
        return answer;
    }
}
#endif
} // namespace

@interface Core3DAuthoredParameterApplyResult ()
- (instancetype)initWithOutcome:(Core3DAuthoredParameterApplyOutcome)outcome
    refusalCode:(NSString *)refusalCode measuredUndoDelta:(NSNumber *)measuredUndoDelta;
@end

@implementation Core3DAuthoredParameterApplyResult
- (instancetype)initWithOutcome:(Core3DAuthoredParameterApplyOutcome)outcome
    refusalCode:(NSString *)refusalCode measuredUndoDelta:(NSNumber *)measuredUndoDelta {
    self = [super init];
    if (self) {
        _outcome = outcome;
        _refusalCode = [refusalCode copy];
        _measuredUndoDelta = [measuredUndoDelta copy];
    }
    return self;
}
@end

@interface Core3DAuthoredParameterRecoveryResult ()
- (instancetype)initWithOutcome:(Core3DAuthoredParameterRecoveryOutcome)outcome
    refusalCode:(NSString *)refusalCode measuredUndoDelta:(NSNumber *)measuredUndoDelta
    recoveryPhase:(Core3DAuthoredParameterRecoveryPhase)recoveryPhase;
#if DEBUG
- (void)recordDebugCountersReconcileCalls:(NSUInteger)reconcileCalls
    observationCalls:(NSUInteger)observationCalls
    observationFaultHits:(NSUInteger)observationFaultHits
    publicationCalls:(NSUInteger)publicationCalls
    recoveryCommandCalls:(NSUInteger)recoveryCommandCalls;
#endif
@end

@implementation Core3DAuthoredParameterRecoveryResult
- (instancetype)initWithOutcome:(Core3DAuthoredParameterRecoveryOutcome)outcome
    refusalCode:(NSString *)refusalCode measuredUndoDelta:(NSNumber *)measuredUndoDelta
    recoveryPhase:(Core3DAuthoredParameterRecoveryPhase)recoveryPhase {
    self = [super init];
    if (self) {
        _outcome = outcome;
        _refusalCode = [refusalCode copy];
        _measuredUndoDelta = [measuredUndoDelta copy];
        _recoveryPhase = recoveryPhase;
#if DEBUG
        _reconcileCalls = 0;
        _observationCalls = 0;
        _observationFaultHits = 0;
        _publicationCalls = 0;
        _recoveryCommandCalls = 0;
#endif
    }
    return self;
}
#if DEBUG
- (void)recordDebugCountersReconcileCalls:(NSUInteger)reconcileCalls
    observationCalls:(NSUInteger)observationCalls
    observationFaultHits:(NSUInteger)observationFaultHits
    publicationCalls:(NSUInteger)publicationCalls
    recoveryCommandCalls:(NSUInteger)recoveryCommandCalls {
    _reconcileCalls = reconcileCalls;
    _observationCalls = observationCalls;
    _observationFaultHits = observationFaultHits;
    _publicationCalls = publicationCalls;
    _recoveryCommandCalls = recoveryCommandCalls;
}
#endif
@end

//! A2-N3 host-retained native recovery issuer. The host keeps the exact
//! authored-parameter owner that produced an outcome-unknown Boolean apply so
//! the production continuation can settle the document-owned recovery record
//! after every client-held opening/operation wrapper has been released. The
//! owner holds no reference back to the host or the opening wrapper.
@interface Core3DAuthoredParameterRecoveryIssuer : NSObject {
@public
    std::shared_ptr<NativeOwner> _owner;
    const void *_ocafDocument;
    const void *_ocafData;
}
- (instancetype)initWithOwner:(std::shared_ptr<NativeOwner>)owner
    ocafDocument:(const void *)ocafDocument ocafData:(const void *)ocafData;
@end

@implementation Core3DAuthoredParameterRecoveryIssuer
- (instancetype)initWithOwner:(std::shared_ptr<NativeOwner>)owner
    ocafDocument:(const void *)ocafDocument ocafData:(const void *)ocafData {
    self = [super init];
    if (self) {
        _owner = std::move(owner);
        _ocafDocument = ocafDocument;
        _ocafData = ocafData;
    }
    return self;
}
@end

//! Per-host issuer registry: weak host keys, strong issuer values, touched
//! only on the main thread by the opening/apply/recovery paths below.
static NSMapTable<Core3DViewController *, Core3DAuthoredParameterRecoveryIssuer *>
    *Core3DAuthoredParameterRecoveryIssuers() {
    static NSMapTable *issuers;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        issuers = [NSMapTable weakToStrongObjectsMapTable];
    });
    return issuers;
}

#if DEBUG
@interface Core3DDebugAuthoredBooleanFaultReceipt ()
- (instancetype)initWithSite:(Core3DDebugAuthoredBooleanFaultSite)site
    delivery:(Core3DDebugAuthoredBooleanFaultDelivery)delivery
    hitCount:(NSUInteger)hitCount;
@end

@implementation Core3DDebugAuthoredBooleanFaultReceipt
- (instancetype)initWithSite:(Core3DDebugAuthoredBooleanFaultSite)site
    delivery:(Core3DDebugAuthoredBooleanFaultDelivery)delivery
    hitCount:(NSUInteger)hitCount {
    self = [super init];
    if (self) { _site = site; _delivery = delivery; _hitCount = hitCount; }
    return self;
}
@end

@interface Core3DDebugTreatmentNamingVersionRow ()
- (instancetype)initWithLabelEntry:(NSString *)labelEntry version:(NSInteger)version;
@end

@implementation Core3DDebugTreatmentNamingVersionRow
- (instancetype)initWithLabelEntry:(NSString *)labelEntry version:(NSInteger)version {
    self = [super init];
    if (self) { _labelEntry = [labelEntry copy]; _version = version; }
    return self;
}
@end

@interface Core3DDebugAuthoredBooleanObservation ()
- (instancetype)initWithNamingVersions:
    (NSArray<Core3DDebugTreatmentNamingVersionRow *> *)namingVersions
    availableUndos:(NSInteger)availableUndos availableRedos:(NSInteger)availableRedos
    openCommand:(BOOL)openCommand pendingCompanion:(BOOL)pendingCompanion
    pendingAfterCaptured:(BOOL)pendingAfterCaptured
    finalizedCompanions:(NSUInteger)finalizedCompanions;
@end

@implementation Core3DDebugAuthoredBooleanObservation
- (instancetype)initWithNamingVersions:
    (NSArray<Core3DDebugTreatmentNamingVersionRow *> *)namingVersions
    availableUndos:(NSInteger)availableUndos availableRedos:(NSInteger)availableRedos
    openCommand:(BOOL)openCommand pendingCompanion:(BOOL)pendingCompanion
    pendingAfterCaptured:(BOOL)pendingAfterCaptured
    finalizedCompanions:(NSUInteger)finalizedCompanions {
    self = [super init];
    if (self) {
        _namingVersions = [namingVersions copy];
        _availableUndos = availableUndos;
        _availableRedos = availableRedos;
        _hasOpenCommand = openCommand;
        _hasPendingCompanion = pendingCompanion;
        _pendingCompanionAfterCaptured = pendingAfterCaptured;
        _finalizedCompanionCount = finalizedCompanions;
    }
    return self;
}
@end
#endif

@interface Core3DAuthoredParameterOperation () {
@public
    std::shared_ptr<core3d::retained_edge_treatment::r2::Work> _work;
    void (^_completion)(Core3DAuthoredParameterApplyResult *);
    BOOL _settled;
}
- (instancetype)initWithWork:
    (std::shared_ptr<core3d::retained_edge_treatment::r2::Work>)work
    completion:(void(^)(Core3DAuthoredParameterApplyResult *))completion;
@end

@implementation Core3DAuthoredParameterOperation
- (instancetype)initWithWork:
    (std::shared_ptr<core3d::retained_edge_treatment::r2::Work>)work
    completion:(void(^)(Core3DAuthoredParameterApplyResult *))completion {
    self = [super init];
    if (self) { _work = std::move(work); _completion = [completion copy]; }
    return self;
}
- (BOOL)cancel {
    if (![NSThread isMainThread] || _settled) return NO;
    _settled = YES;
    if (_work) core3d::Core3DViewer::cancelEdgeTreatmentR2(_work);
    auto completion = _completion; _completion = nil;
    if (completion) completion([[Core3DAuthoredParameterApplyResult alloc]
        initWithOutcome:Core3DAuthoredParameterApplyOutcomeCancelled
        refusalCode:@"authored.cancelled" measuredUndoDelta:@0]);
    return YES;
}
@end

@interface Core3DAuthoredParameterOpening () {
@public
    std::shared_ptr<NativeOwner> _nativeOwner;
    NSString *_documentIdentifier;
    NSString *_entityIdentifier;
    NSString *_definitionIdentifier;
    NSData *_sourceCanonicalBytes;
    NSData *_suffixCanonicalBytes;
    double _metersPerUnit;
}
- (instancetype)initWithNativeOwner:(std::shared_ptr<NativeOwner>)owner;
@end

@implementation Core3DAuthoredParameterOpening
- (instancetype)initWithNativeOwner:(std::shared_ptr<NativeOwner>)owner {
    self = [super init];
    if (!self || !owner) return nil;
    _nativeOwner = std::move(owner);
    const auto& capture = _nativeOwner->capture();
    _documentIdentifier = [AuthoredIdentifier(capture.owner().document) copy];
    _entityIdentifier = [AuthoredIdentifier(capture.owner().entity) copy];
    _definitionIdentifier = [AuthoredIdentifier(capture.owner().definition) copy];
    _sourceCanonicalBytes = [[NSData alloc] initWithBytes:capture.sourceBytes().data()
                                                   length:capture.sourceBytes().size()];
    _suffixCanonicalBytes = [[NSData alloc] initWithBytes:capture.suffixBytes().data()
                                                   length:capture.suffixBytes().size()];
    _metersPerUnit = capture.metersPerUnit();
    return self;
}
- (NSString *)documentIdentifier { return _documentIdentifier; }
- (NSString *)entityIdentifier { return _entityIdentifier; }
- (NSString *)definitionIdentifier { return _definitionIdentifier; }
- (NSData *)sourceCanonicalBytes { return _sourceCanonicalBytes; }
- (NSData *)suffixCanonicalBytes { return _suffixCanonicalBytes; }
- (double)metersPerUnit { return _metersPerUnit; }
- (Core3DAuthoredParameterOpeningCurrentness)currentness {
    using Currentness = core3d::authored_parameter::Currentness;
    if (!_nativeOwner) return Core3DAuthoredParameterOpeningCurrentnessCancelled;
    switch (_nativeOwner->currentness()) {
        case Currentness::Current: return Core3DAuthoredParameterOpeningCurrentnessCurrent;
        case Currentness::Stale: return Core3DAuthoredParameterOpeningCurrentnessStale;
        case Currentness::Cancelled: return Core3DAuthoredParameterOpeningCurrentnessCancelled;
        case Currentness::Recovery: return Core3DAuthoredParameterOpeningCurrentnessRecovery;
    }
}
@end

@interface Core3DBooleanOriginalsEditorSession () {
@public
    std::shared_ptr<core3d::authored_parameter::BooleanOriginalsEditorSession> _session;
    Handle(OcctDocument) _document;
    __weak Core3DViewController *_host;
    NSString *_entity;
}
- (instancetype)initWithSession:
    (std::shared_ptr<core3d::authored_parameter::BooleanOriginalsEditorSession>)session
    document:(Handle(OcctDocument))document host:(Core3DViewController *)host entity:(NSString *)entity;
@end

@implementation Core3DBooleanOriginalsEditorSession
- (instancetype)initWithSession:
    (std::shared_ptr<core3d::authored_parameter::BooleanOriginalsEditorSession>)session
    document:(Handle(OcctDocument))document host:(Core3DViewController *)host entity:(NSString *)entity {
    self = [super init];
    if (!self || !session || document.IsNull() || !host) return nil;
    _session = std::move(session); _document = document; _host = host; _entity = [entity copy];
    return self;
}
- (void)dealloc {
    if (!_document.IsNull()) _document->EndBooleanOriginalsEditingSession(_session);
}
#if DEBUG
- (NSInteger)debugHandoffStage {
    return _document.IsNull() ? 0 : _document->DebugBooleanOriginalsHandoffStage(_session);
}
- (NSInteger)debugFailureSiteHit {
    return _document.IsNull() ? 0 : _document->DebugBooleanOriginalsSessionFailureHit(_session);
}
#endif
- (Core3DAuthoredParameterOpeningCurrentness)currentness {
    return _document.IsNull() ? Core3DAuthoredParameterOpeningCurrentnessStale
        : static_cast<Core3DAuthoredParameterOpeningCurrentness>(
            _document->BooleanOriginalsSessionCurrentness(_session));
}
@end

@interface Core3DBooleanOriginalsSessionResult ()
- (instancetype)initWithReply:(const core3d::authored_parameter::BooleanOriginalsSessionReply&)reply
    session:(Core3DBooleanOriginalsEditorSession *)session;
@end
@implementation Core3DBooleanOriginalsSessionResult
- (instancetype)initWithReply:(const core3d::authored_parameter::BooleanOriginalsSessionReply&)reply
    session:(Core3DBooleanOriginalsEditorSession *)session {
    self = [super init];
    if (self) {
        _status = static_cast<Core3DBooleanPairStatus>(reply.status);
        _refusal = static_cast<Core3DBooleanPairRefusal>(reply.refusal); _session = session;
    }
    return self;
}
@end

namespace {
bool SameBooleanEditorScene(Core3DSceneSnapshot *expected, Core3DSceneSnapshot *current) noexcept {
    if (!expected || !current || expected.publicationSourceIdentifier.length == 0
        || ![expected.publicationSourceIdentifier isEqualToString:current.publicationSourceIdentifier]
        || expected.revisions.documentGeneration != current.revisions.documentGeneration
        || expected.revisions.modelRevision != current.revisions.modelRevision
        || expected.revisions.presentationRevision != current.revisions.presentationRevision
        || expected.selectionMode != Core3DSceneElementKindObject
        || current.selectionMode != Core3DSceneElementKindObject
        || expected.metersPerUnit != current.metersPerUnit
        || expected.selection.selectedElements.count != current.selection.selectedElements.count) return false;
    for (NSUInteger index = 0; index < expected.selection.selectedElements.count; ++index) {
        const auto x = expected.selection.selectedElements[index];
        const auto y = current.selection.selectedElements[index];
        if (![x.entityIdentifier isEqualToString:y.entityIdentifier] || x.kind != y.kind
            || x.topologyIndex != y.topologyIndex || x.geometryRevision != y.geometryRevision) return false;
    }
    return true;
}

bool BooleanEditorAdmission(Core3DViewController *host, Core3DBooleanOriginalsEditorSession *session,
    const Handle(OcctDocument)& document, Core3DSceneSnapshot *expected, Core3DSceneSnapshot *current) {
    const CGSize size = host.viewportDrawableSize;
    return session && session->_host == host && !document.IsNull() && session->_document == document
        && SameBooleanEditorScene(expected, current)
        && std::isfinite(size.width) && std::isfinite(size.height)
        && size.width >= 1 && size.height >= 1 && size.width <= UINT32_MAX && size.height <= UINT32_MAX
        && document->ValidateBooleanOriginalsEditingSession(session->_session,
            std::uint32_t(size.width), std::uint32_t(size.height));
}
}

@interface Core3DBooleanPairOpening () {
@public
    std::shared_ptr<const core3d::authored_parameter::PairCapture> _capture;
    std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsCapture>
        _originalsCapture;
    Core3DBooleanOriginalsEditorSession *_editorSession;
    std::shared_ptr<std::atomic_bool> _cancelled;
    NSString *_targetEntityIdentifier;
    NSString *_toolEntityIdentifier;
}
- (instancetype)initWithCapture:
    (std::shared_ptr<const core3d::authored_parameter::PairCapture>)capture
    target:(NSString *)target tool:(NSString *)tool;
- (instancetype)initWithOriginalsCapture:
    (std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsCapture>)capture
    target:(NSString *)target;
@end

@implementation Core3DBooleanPairOpening
- (instancetype)initWithCapture:
    (std::shared_ptr<const core3d::authored_parameter::PairCapture>)capture
    target:(NSString *)target tool:(NSString *)tool {
    self = [super init];
    if (!self || !capture || !target || !tool) return nil;
    _capture = std::move(capture);
    _cancelled = std::make_shared<std::atomic_bool>(false);
    _targetEntityIdentifier = [target copy];
    _toolEntityIdentifier = [tool copy];
    return self;
}
- (instancetype)initWithOriginalsCapture:
    (std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsCapture>)capture
    target:(NSString *)target {
    self = [super init];
    if (!self || !capture || !target) return nil;
    _originalsCapture = std::move(capture);
    _cancelled = std::make_shared<std::atomic_bool>(false);
    _targetEntityIdentifier = [target copy];
    _toolEntityIdentifier = @"";
    return self;
}
- (void)dealloc {
    if (_cancelled) _cancelled->store(true);
}
@end

@interface Core3DBooleanPairPrepared () {
@public
    std::shared_ptr<const core3d::authored_parameter::PairPrepared> _prepared;
    std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsPrepared>
        _originalsPrepared;
    Core3DBooleanOriginalsEditorSession *_editorSession;
    NSString *_targetEntityIdentifier;
}
- (instancetype)initWithPrepared:
    (std::shared_ptr<const core3d::authored_parameter::PairPrepared>)prepared
    target:(NSString *)target;
- (instancetype)initWithOriginalsPrepared:
    (std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsPrepared>)prepared
    target:(NSString *)target;
@end

@implementation Core3DBooleanPairPrepared
- (instancetype)initWithPrepared:
    (std::shared_ptr<const core3d::authored_parameter::PairPrepared>)prepared
    target:(NSString *)target {
    self = [super init];
    if (!self || !prepared || !target) return nil;
    _prepared = std::move(prepared);
    _targetEntityIdentifier = [target copy];
    return self;
}
- (instancetype)initWithOriginalsPrepared:
    (std::shared_ptr<const core3d::authored_parameter::BooleanOriginalsPrepared>)prepared
    target:(NSString *)target {
    self = [super init];
    if (!self || !prepared || !target) return nil;
    _originalsPrepared = std::move(prepared);
    _targetEntityIdentifier = [target copy];
    return self;
}
@end

@interface Core3DBooleanOriginalsEdit () {
@public
    core3d::authored_parameter::BooleanOriginalsEdit _nativeEdit;
}
@end

@implementation Core3DBooleanOriginalsEdit
- (nullable instancetype)initWithKind:(Core3DBooleanOriginalsEditKind)kind
    role:(Core3DBooleanOriginalRole)role values:(NSArray<NSNumber *> *)values
    operation:(Core3DPartBooleanOperation)operation flag:(BOOL)flag {
    self = [super init];
    if (!self || ![values isKindOfClass:NSArray.class]
        || (role != Core3DBooleanOriginalRoleLeft
            && role != Core3DBooleanOriginalRoleRight)
        || kind < Core3DBooleanOriginalsEditKindOperation
        || kind > Core3DBooleanOriginalsEditKindVisibility) return nil;
    const NSUInteger expected = kind == Core3DBooleanOriginalsEditKindDimensions ? 3
        : kind == Core3DBooleanOriginalsEditKindPlacement ? 7
        : kind == Core3DBooleanOriginalsEditKindScalarMaterial ? 6 : 0;
    if (values.count != expected) return nil;
    _nativeEdit.kind = static_cast<
        core3d::authored_parameter::BooleanOriginalsEditKind>(kind);
    _nativeEdit.role = static_cast<core3d::part_boolean::RecipeInputRole>(role);
    _nativeEdit.operation = static_cast<core3d::part_boolean::Operation>(operation);
    _nativeEdit.flag = flag;
    for (NSUInteger index = 0; index < values.count; ++index) {
        if (![values[index] isKindOfClass:NSNumber.class]
            || !std::isfinite(values[index].doubleValue)) return nil;
        _nativeEdit.values[index] = values[index].doubleValue;
    }
    return self;
}
@end

#if DEBUG
@interface Core3DDebugBooleanPairCreationFaultReceipt () {
    std::shared_ptr<
        core3d::authored_parameter::debug::PairCreationStageFault> _fault;
}
- (instancetype)initWithFault:(std::shared_ptr<
    core3d::authored_parameter::debug::PairCreationStageFault>)fault;
@end

@implementation Core3DDebugBooleanPairCreationFaultReceipt
- (instancetype)initWithFault:(std::shared_ptr<
    core3d::authored_parameter::debug::PairCreationStageFault>)fault {
    self = [super init];
    if (!self || !fault) return nil;
    _fault = std::move(fault);
    return self;
}
- (Core3DDebugBooleanPairCreationFaultSite)site {
    return _fault ? static_cast<Core3DDebugBooleanPairCreationFaultSite>(
        _fault->site())
        : Core3DDebugBooleanPairCreationFaultSiteAfterTargetShapeWrite;
}
- (NSUInteger)hitCount { return _fault ? _fault->hits() : 0; }
@end

@interface Core3DDebugBooleanPairUnknownFaultReceipt () {
    std::shared_ptr<core3d::authored_parameter::debug::PairUnknownFault> _fault;
}
- (instancetype)initWithFault:(std::shared_ptr<
    core3d::authored_parameter::debug::PairUnknownFault>)fault;
@end

@implementation Core3DDebugBooleanPairUnknownFaultReceipt
- (instancetype)initWithFault:(std::shared_ptr<
    core3d::authored_parameter::debug::PairUnknownFault>)fault {
    self = [super init];
    if (!self || !fault) return nil;
    _fault = std::move(fault);
    return self;
}
- (Core3DDebugBooleanPairUnknownFaultSite)site {
    return _fault ? static_cast<Core3DDebugBooleanPairUnknownFaultSite>(
        _fault->site()) : Core3DDebugBooleanPairUnknownFaultSitePostClose;
}
- (NSUInteger)hitCount { return _fault ? _fault->hits() : 0; }
@end
#endif

@interface Core3DBooleanPairCaptureResult ()
- (instancetype)initWithStatus:(Core3DBooleanPairStatus)status
    refusal:(Core3DBooleanPairRefusal)refusal
    opening:(Core3DBooleanPairOpening *)opening;
@end

@implementation Core3DBooleanPairCaptureResult
- (instancetype)initWithStatus:(Core3DBooleanPairStatus)status
    refusal:(Core3DBooleanPairRefusal)refusal
    opening:(Core3DBooleanPairOpening *)opening {
    self = [super init];
    if (self) { _status = status; _refusal = refusal; _opening = opening; }
    return self;
}
@end

@interface Core3DBooleanPairPrepareResult ()
- (instancetype)initWithStatus:(Core3DBooleanPairStatus)status
    refusal:(Core3DBooleanPairRefusal)refusal
    prepared:(Core3DBooleanPairPrepared *)prepared;
@end

@implementation Core3DBooleanPairPrepareResult
- (instancetype)initWithStatus:(Core3DBooleanPairStatus)status
    refusal:(Core3DBooleanPairRefusal)refusal
    prepared:(Core3DBooleanPairPrepared *)prepared {
    self = [super init];
    if (self) { _status = status; _refusal = refusal; _prepared = prepared; }
    return self;
}
@end

@interface Core3DBooleanPairObservationResult ()
- (instancetype)initWithReply:
    (const core3d::authored_parameter::PairObservationReply&)reply;
@end

@implementation Core3DBooleanPairObservationResult
- (instancetype)initWithReply:
    (const core3d::authored_parameter::PairObservationReply&)reply {
    self = [super init];
    if (!self) return nil;
    _status = static_cast<Core3DBooleanPairStatus>(reply.status);
    _refusal = static_cast<Core3DBooleanPairRefusal>(reply.refusal);
    NSMutableArray *entities = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *features = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *recipes = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *volumes = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *bounds = [NSMutableArray arrayWithCapacity:6];
    NSMutableArray *membership = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *dimensions = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *placements = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *inputBounds = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *dimensionEditing = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *placementEditing = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *materials = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *materialPresence = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *groupMembership = [NSMutableArray arrayWithCapacity:2];
    NSMutableArray *visibility = [NSMutableArray arrayWithCapacity:2];
    if (reply.observation) {
        const auto& value = *reply.observation;
        for (std::size_t index = 0; index < 2; ++index) {
            [entities addObject:[NSString stringWithUTF8String:
                value.entityIdentifiers[index].c_str()] ?: @""];
            [features addObject:[NSString stringWithUTF8String:
                value.sourceFeatureIdentifiers[index].c_str()] ?: @""];
            [recipes addObject:[NSData dataWithBytes:value.recipeBytes[index].data()
                length:value.recipeBytes[index].size()]];
            [volumes addObject:@(value.sourceVolumes[index])];
            [membership addObject:@(value.resultMembership[index])];
            NSMutableArray *dimension = [NSMutableArray arrayWithCapacity:3];
            NSMutableArray *placement = [NSMutableArray arrayWithCapacity:7];
            NSMutableArray *material = [NSMutableArray arrayWithCapacity:6];
            for (double scalar : value.effectiveDimensions[index])
                [dimension addObject:@(scalar)];
            for (double scalar : value.effectivePlacements[index])
                [placement addObject:@(scalar)];
            for (double scalar : value.effectiveMaterials[index])
                [material addObject:@(scalar)];
            [dimensions addObject:dimension]; [placements addObject:placement];
            NSMutableArray *inputBound = [NSMutableArray arrayWithCapacity:6];
            for (double scalar : value.effectiveBounds[index]) [inputBound addObject:@(scalar)];
            [inputBounds addObject:inputBound];
            [dimensionEditing addObject:@(value.effectiveDimensionsEditable[index])];
            [placementEditing addObject:@(value.effectivePlacementsEditable[index])];
            [materials addObject:material];
            [materialPresence addObject:@(value.effectiveMaterialPresent[index])];
            [groupMembership addObject:@(value.effectiveGroupMembership[index])];
            [visibility addObject:@(value.effectiveVisibility[index])];
        }
        for (double scalar : value.resultBounds) [bounds addObject:@(scalar)];
        _originalsCanonicalBytes = [NSData dataWithBytes:value.originalsBytes.data()
            length:value.originalsBytes.size()];
        _resultVolume = value.resultVolume;
        _resultClosedLoopCount = value.resultClosedLoops;
        _metersPerUnit = value.metersPerUnit;
        _undoDepth = value.undoDepth; _redoDepth = value.redoDepth;
        _originalsDigest = [NSData dataWithBytes:value.originalsDigest.data()
            length:value.originalsDigest.size()];
        _effectiveDigest = [NSData dataWithBytes:value.effectiveDigest.data()
            length:value.effectiveDigest.size()];
        _identityDigest = [NSData dataWithBytes:value.identityDigest.data()
            length:value.identityDigest.size()];
        _resultDigest = [NSData dataWithBytes:value.resultDigest.data()
            length:value.resultDigest.size()];
        _resultVisible = value.resultVisible;
        _hasCreationGroup = value.hasCreationGroup;
        _operation = static_cast<Core3DPartBooleanOperation>(value.operation);
        _graphNodeCount = value.graphNodeCount;
        _retainedSuffixCanonicalBytes = [NSData dataWithBytes:value.suffixBytes.data()
            length:value.suffixBytes.size()];
    } else {
        _originalsCanonicalBytes = [NSData data];
        _retainedSuffixCanonicalBytes = [NSData data];
        _originalsDigest = [NSData data]; _effectiveDigest = [NSData data];
        _identityDigest = [NSData data]; _resultDigest = [NSData data];
    }
    _entityIdentifiers = entities; _sourceFeatureIdentifiers = features;
    _sourceRecipeBytes = recipes; _sourceVolumes = volumes;
    _resultBounds = bounds; _resultMembership = membership;
    _effectiveDimensions = dimensions; _effectivePlacements = placements;
    _effectiveBounds = inputBounds;
    _effectiveDimensionsEditable = dimensionEditing;
    _effectivePlacementsEditable = placementEditing;
    _effectiveMaterials = materials;
    _effectiveMaterialPresent = materialPresence;
    _effectiveGroupMembership = groupMembership;
    _effectiveVisibility = visibility;
    return self;
}
@end

@interface Core3DBooleanPairConsumptionReceipt ()
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairConsumptionReceipt&)receipt;
@end

@implementation Core3DBooleanPairConsumptionReceipt
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairConsumptionReceipt&)receipt {
    self = [super init];
    if (!self) return nil;
    _targetEntityIdentifier = [[NSString alloc]
        initWithUTF8String:receipt.targetEntityIdentifier.c_str()] ?: @"";
    _toolEntityIdentifier = [[NSString alloc]
        initWithUTF8String:receipt.toolEntityIdentifier.c_str()] ?: @"";
    _undoDelta = receipt.undoDelta;
    return self;
}
@end

@interface Core3DBooleanPairApplyResult ()
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairApplyReply&)reply;
@end


@implementation Core3DBooleanPairApplyResult
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairApplyReply&)reply {
    self = [super init];
    if (!self) return nil;
    _status = static_cast<Core3DBooleanPairApplyStatus>(reply.status);
    _refusal = static_cast<Core3DBooleanPairRefusal>(reply.refusal);
    if (reply.receipt) _receipt = [[Core3DBooleanPairConsumptionReceipt alloc]
        initWithNative:*reply.receipt];
    return self;
}
@end

@interface Core3DBooleanPairRecoveryResult ()
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairRecoveryReply&)reply;
@end

@implementation Core3DBooleanPairRecoveryResult
- (instancetype)initWithNative:
    (const core3d::authored_parameter::PairRecoveryReply&)reply {
    self = [super init];
    if (!self) return nil;
    _status = static_cast<Core3DBooleanPairRecoveryStatus>(reply.status);
    _refusal = static_cast<Core3DBooleanPairRefusal>(reply.refusal);
    _liveCompositeCount = reply.liveCompositeCount;
    if (reply.receipt) _receipt = [[Core3DBooleanPairConsumptionReceipt alloc]
        initWithNative:*reply.receipt];
    _recoveryLocked = reply.status
        == core3d::authored_parameter::PairRecoveryStatus::RecoveryRequired;
#if DEBUG
    _censusReads = reply.censusReads;
    _censusFaultHits = reply.censusFaultHits;
    _commandCalls = reply.commandCalls;
    _replayCalls = reply.replayCalls;
#endif
    return self;
}
@end

@interface Core3DBooleanPairRecoveryObservation ()
- (instancetype)initWithState:(Core3DBooleanPairRecoveryObservationState)state;
@end

@implementation Core3DBooleanPairRecoveryObservation
- (instancetype)initWithState:(Core3DBooleanPairRecoveryObservationState)state {
    self = [super init];
    if (self) _state = state;
    return self;
}
@end

//! Weak-host/strong-continuation registry. The continuation owns no host and
//! cannot move to a replacement document; exact native document/data identity
//! is rechecked on every recovery call.
@interface Core3DBooleanPairRecoveryIssuer : NSObject {
@public
    Handle(OcctDocument) _document;
    std::shared_ptr<const core3d::authored_parameter::PairRecovery> _recovery;
    const void *_ocafDocument;
    const void *_ocafData;
}
- (instancetype)initWithDocument:(const Handle(OcctDocument)&)document
    recovery:(std::shared_ptr<const core3d::authored_parameter::PairRecovery>)recovery;
@end

@implementation Core3DBooleanPairRecoveryIssuer
- (instancetype)initWithDocument:(const Handle(OcctDocument)&)document
    recovery:(std::shared_ptr<const core3d::authored_parameter::PairRecovery>)recovery {
    self = [super init];
    if (!self || document.IsNull() || !recovery) return nil;
    _document = document;
    _recovery = std::move(recovery);
    const Handle(TDocStd_Document) ocaf = document->Document();
    _ocafDocument = ocaf.IsNull() ? nullptr : ocaf.get();
    _ocafData = ocaf.IsNull() ? nullptr : ocaf->GetData().get();
    return self;
}
@end

static NSMapTable<Core3DViewController *, Core3DBooleanPairRecoveryIssuer *>
    *Core3DBooleanPairRecoveryIssuers() {
    static NSMapTable *issuers;
    static dispatch_once_t once;
    dispatch_once(&once, ^{
        issuers = [NSMapTable weakToStrongObjectsMapTable];
    });
    return issuers;
}

@implementation Core3DViewController (AuthoredParameterOpening)

- (Core3DBooleanPairCaptureResult *)openBooleanSourcesWithTargetEntityIdentifier:
    (NSString *)targetEntityIdentifier toolEntityIdentifier:(NSString *)toolEntityIdentifier
    operation:(Core3DPartBooleanOperation)operation expected:(Core3DSceneSnapshot *)expected {
    return [self openBooleanSourcesWithTargetEntityIdentifier:targetEntityIdentifier
        toolEntityIdentifier:toolEntityIdentifier operation:operation
        admitOrdinaryInputs:NO expected:expected];
}

- (Core3DBooleanPairCaptureResult *)openBooleanSourcesWithTargetEntityIdentifier:
    (NSString *)targetEntityIdentifier toolEntityIdentifier:(NSString *)toolEntityIdentifier
    operation:(Core3DPartBooleanOperation)operation admitOrdinaryInputs:(BOOL)admitOrdinaryInputs
    expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    const auto refused = ^Core3DBooleanPairCaptureResult *(PairRefusal reason) {
        return [[Core3DBooleanPairCaptureResult alloc]
            initWithStatus:Core3DBooleanPairStatusRefused
            refusal:static_cast<Core3DBooleanPairRefusal>(reason) opening:nil];
    };
    if (![NSThread isMainThread]
        || ![targetEntityIdentifier isKindOfClass:NSString.class]
        || ![toolEntityIdentifier isKindOfClass:NSString.class]
        || targetEntityIdentifier.length == 0 || toolEntityIdentifier.length == 0
        || targetEntityIdentifier.length > 128 || toolEntityIdentifier.length > 128
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(expected, current, targetEntityIdentifier)
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX)
            return refused(PairRefusal::StaleSource);
        const Handle(OcctDocument) document = viewer->getDocument();
        const std::string targetText = targetEntityIdentifier.UTF8String ?: "";
        const std::string toolText = toolEntityIdentifier.UTF8String ?: "";
        if (targetText == toolText) return refused(PairRefusal::SameSource);
        const TDF_Label target = ExactRoot(document, targetText);
        const TDF_Label tool = ExactRoot(document, toolText);
        if (target.IsNull() || tool.IsNull()) return refused(PairRefusal::UnsupportedSource);
        auto context = viewer->captureNativeOpeningContext(
            std::uint32_t(size.width), std::uint32_t(size.height),
            {targetText, toolText});
        const auto reply = document->CaptureBooleanSources(context, target, tool,
            static_cast<core3d::part_boolean::Operation>(operation),
            admitOrdinaryInputs == YES);
        Core3DBooleanPairOpening *opening = reply.capture
            ? [[Core3DBooleanPairOpening alloc] initWithCapture:reply.capture
                target:targetEntityIdentifier tool:toolEntityIdentifier] : nil;
        return [[Core3DBooleanPairCaptureResult alloc]
            initWithStatus:static_cast<Core3DBooleanPairStatus>(reply.status)
            refusal:static_cast<Core3DBooleanPairRefusal>(reply.refusal)
            opening:opening];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (BOOL)showBooleanPairPreview:(Core3DBooleanPairPrepared *)prepared
    operation:(Core3DPartBooleanOperation)operation {
    if (![NSThread isMainThread] || ![prepared isKindOfClass:Core3DBooleanPairPrepared.class]
        || !prepared->_prepared) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        TopoDS_Shape result; std::string target, tool;
        if (!viewer->getDocument()->BooleanPairPreparedPreview(
                prepared->_prepared, result, target, tool)) return NO;
        const bool shown = viewer->showBooleanPairPreview(target, tool, result,
            static_cast<int>(operation) - static_cast<int>(Core3DPartBooleanOperationUnion));
        if (shown) [gl requestRender];
        return shown ? YES : NO;
    } catch (...) { return NO; }
}

// Why the last plain preview was not shown (main thread only); empty when it was shown.
static NSString *sLastBakedBooleanPreviewRefusal = @"";

- (NSString *)lastBakedBooleanPreviewRefusal {
    return [NSThread isMainThread] ? (sLastBakedBooleanPreviewRefusal ?: @"") : @"";
}

- (BOOL)showBakedBooleanPreviewTarget:(NSString *)target tool:(NSString *)tool
    operation:(Core3DPartBooleanOperation)operation {
    if ([NSThread isMainThread]) sLastBakedBooleanPreviewRefusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![target isKindOfClass:NSString.class]
        || ![tool isKindOfClass:NSString.class]) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::string code;
        const bool shown = viewer->showBakedBooleanPreview(target.UTF8String ?: "",
            tool.UTF8String ?: "",
            static_cast<int>(operation) - static_cast<int>(Core3DPartBooleanOperationUnion), code);
        sLastBakedBooleanPreviewRefusal = shown ? @"" : ([NSString stringWithUTF8String:code.c_str()] ?: @"");
        if (shown) [gl requestRender];
        return shown ? YES : NO;
    } catch (...) { return NO; }
}

- (nullable NSString *)booleanPreviewEntityAtDrawablePoint:(CGPoint)point {
    if (![NSThread isMainThread]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return nil;
        const std::string entity = viewer->booleanPreviewTargetAt(point.x, point.y);
        return entity.empty() ? nil : [NSString stringWithUTF8String:entity.c_str()];
    } catch (...) { return nil; }
}

- (BOOL)cutRemovesNothingTarget:(NSString *)target tool:(NSString *)tool {
    if (![NSThread isMainThread] || ![target isKindOfClass:NSString.class]
        || ![tool isKindOfClass:NSString.class]) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        return viewer && viewer->cutRemovesNothing(target.UTF8String ?: "", tool.UTF8String ?: "")
            ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)showBakedBooleanPreviewTargets:(NSArray<NSString *> *)targets
    tools:(NSArray<NSString *> *)tools
    operation:(Core3DPartBooleanOperation)operation {
    if ([NSThread isMainThread]) sLastBakedBooleanPreviewRefusal = @"unsupported-source";
    // One Cut / Join takes at most 32 parts in all; say so in its own word (CTO 23 Nov 03:55).
    if ([NSThread isMainThread] && [targets isKindOfClass:NSArray.class] && [tools isKindOfClass:NSArray.class]
        && targets.count + tools.count > core3d::kMaximumBooleanParts) { sLastBakedBooleanPreviewRefusal = @"too-many-parts"; return NO; }
    if (![NSThread isMainThread] || ![targets isKindOfClass:NSArray.class]
        || ![tools isKindOfClass:NSArray.class] || targets.count == 0 || tools.count == 0
        || targets.count + tools.count > core3d::kMaximumBooleanParts) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::vector<std::string> targetEntities, toolEntities;
        for (id entity in targets) {
            if (![entity isKindOfClass:NSString.class]) return NO;
            targetEntities.emplace_back(((NSString *)entity).UTF8String ?: "");
        }
        for (id entity in tools) {
            if (![entity isKindOfClass:NSString.class]) return NO;
            toolEntities.emplace_back(((NSString *)entity).UTF8String ?: "");
        }
        std::string code;
        const bool shown = viewer->showBakedBooleanBatchPreview(targetEntities, toolEntities,
            static_cast<int>(operation) - static_cast<int>(Core3DPartBooleanOperationUnion), code);
        sLastBakedBooleanPreviewRefusal = shown ? @"" : ([NSString stringWithUTF8String:code.c_str()] ?: @"");
        if (shown) [gl requestRender];
        return shown ? YES : NO;
    } catch (...) { return NO; }
}

+ (NSInteger)maximumBooleanParts {
    return static_cast<NSInteger>(core3d::kMaximumBooleanParts);
}

- (BOOL)applyBakedBooleanTargets:(NSArray<NSString *> *)targets
    tools:(NSArray<NSString *> *)tools
    operation:(Core3DPartBooleanOperation)operation
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if ([targets isKindOfClass:NSArray.class] && [tools isKindOfClass:NSArray.class]
        && targets.count + tools.count > core3d::kMaximumBooleanParts) { if (refusal) *refusal = @"too-many-parts"; return NO; }
    if (![NSThread isMainThread] || ![targets isKindOfClass:NSArray.class]
        || ![tools isKindOfClass:NSArray.class] || targets.count == 0 || tools.count == 0
        || targets.count + tools.count > core3d::kMaximumBooleanParts) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::vector<std::string> targetEntities, toolEntities;
        for (id entity in targets) {
            if (![entity isKindOfClass:NSString.class]) return NO;
            targetEntities.emplace_back(((NSString *)entity).UTF8String ?: "");
        }
        for (id entity in tools) {
            if (![entity isKindOfClass:NSString.class]) return NO;
            toolEntities.emplace_back(((NSString *)entity).UTF8String ?: "");
        }
        std::string code;
        const bool applied = viewer->applyBakedBooleanBatch(targetEntities, toolEntities,
            static_cast<int>(operation) - static_cast<int>(Core3DPartBooleanOperationUnion), code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        if (applied) {
            const SEL checkSelections = NSSelectorFromString(@"checkSelections");
            if ([gl respondsToSelector:checkSelections])
                ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
            [gl requestRender];
        }
        return applied ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)applyBakedBooleanTarget:(NSString *)target tool:(NSString *)tool
    operation:(Core3DPartBooleanOperation)operation
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![target isKindOfClass:NSString.class]
        || ![tool isKindOfClass:NSString.class]) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::string code;
        const bool applied = viewer->applyBakedBoolean(target.UTF8String ?: "",
            tool.UTF8String ?: "",
            static_cast<int>(operation) - static_cast<int>(Core3DPartBooleanOperationUnion), code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        if (applied) {
            const SEL checkSelections = NSSelectorFromString(@"checkSelections");
            if ([gl respondsToSelector:checkSelections])
                ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
            [gl requestRender];
        }
        return applied ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)hasResizableSavedHoleOnEntity:(NSString *)entity {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    return viewer && viewer->hasResizableSavedHole(entity.UTF8String ?: "") ? YES : NO;
}

- (BOOL)isBooleanResultEntity:(NSString *)entity {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    return viewer && viewer->isBooleanResult(entity.UTF8String ?: "") ? YES : NO;
}

- (nullable NSArray<NSNumber *> *)partLocalAnchorForEntity:(NSString *)entity
    pointX:(double)px y:(double)py z:(double)pz
    directionX:(double)dx y:(double)dy z:(double)dz {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!viewer || !std::isfinite(length) || length <= 0) return nil;
        gp_Pnt point; gp_Dir direction;
        if (!viewer->partLocalAnchor(entity.UTF8String ?: "", gp_Pnt(px, py, pz),
                gp_Dir(dx / length, dy / length, dz / length), point, direction)) return nil;
        return @[@(point.X()), @(point.Y()), @(point.Z()),
                 @(direction.X()), @(direction.Y()), @(direction.Z())];
    } catch (...) { return nil; }
}

- (nullable NSArray<NSNumber *> *)partWorldAnchorForEntity:(NSString *)entity
    localX:(double)px y:(double)py z:(double)pz
    directionX:(double)dx y:(double)dy z:(double)dz {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!viewer || !std::isfinite(length) || length <= 0 || !std::isfinite(px) || !std::isfinite(py)
            || !std::isfinite(pz)) return nil;
        gp_Pnt point; gp_Dir direction;
        if (!viewer->partWorldAnchor(entity.UTF8String ?: "", gp_Pnt(px, py, pz),
                gp_Dir(dx / length, dy / length, dz / length), point, direction)) return nil;
        return @[@(point.X()), @(point.Y()), @(point.Z()),
                 @(direction.X()), @(direction.Y()), @(direction.Z())];
    } catch (...) { return nil; }
}

- (nullable NSArray<NSNumber *> *)holeAnchorForEntity:(NSString *)entity
    faceIndex:(uint32_t)faceIndex {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        gp_Pnt point; gp_Dir direction;
        if (!viewer || !viewer->holeAnchor(entity.UTF8String ?: "", faceIndex, point, direction))
            return nil;
        return @[@(point.X()), @(point.Y()), @(point.Z()),
                 @(direction.X()), @(direction.Y()), @(direction.Z())];
    } catch (...) { return nil; }
}

- (nullable NSArray<NSNumber *> *)holeSnapPointForEntity:(NSString *)entity faceIndex:(uint32_t)faceIndex
    pointX:(double)x y:(double)y z:(double)z reach:(double)reach {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]
        || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(reach) || reach < 0) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        gp_Pnt point; int kind = 0;
        if (!viewer || !viewer->holeSnap(entity.UTF8String ?: "", faceIndex, gp_Pnt(x, y, z), reach, point, kind))
            return nil;
        return @[@(point.X()), @(point.Y()), @(point.Z()), @(kind)];
    } catch (...) { return nil; }
}

- (nullable NSArray<NSNumber *> *)holePlaceFrameForEntity:(NSString *)entity faceIndex:(uint32_t)faceIndex {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        gp_Ax3 frame; double x0 = 0, x1 = 0, y0 = 0, y1 = 0;
        if (!viewer || !viewer->holePlaceFrame(entity.UTF8String ?: "", faceIndex, frame, x0, x1, y0, y1)) return nil;
        const gp_Pnt o = frame.Location(); const gp_Dir u = frame.XDirection(), v = frame.YDirection();
        return @[@(o.X()), @(o.Y()), @(o.Z()), @(u.X()), @(u.Y()), @(u.Z()), @(v.X()), @(v.Y()), @(v.Z()),
                 @(x0), @(x1), @(y0), @(y1)];
    } catch (...) { return nil; }
}

- (nullable NSString *)holeFitRefusalForEntity:(NSString *)entity faceIndex:(uint32_t)faceIndex
    pointX:(double)x y:(double)y z:(double)z radius:(double)radius {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]
        || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(radius)) return @"invalid";
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        std::string refusal;
        if (!viewer) return @"invalid";
        if (viewer->holeFits(entity.UTF8String ?: "", faceIndex, gp_Pnt(x, y, z), radius, refusal)) return nil;
        return [NSString stringWithUTF8String:refusal.c_str()] ?: @"invalid";
    } catch (...) { return @"invalid"; }
}

- (nullable NSString *)holeFitRefusalForEntity:(NSString *)entity faceIndex:(uint32_t)faceIndex
    pointX:(double)x y:(double)y z:(double)z radius:(double)radius
    ignoringX:(double)ix y:(double)iy z:(double)iz radius:(double)ignoredRadius {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class]
        || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(radius)
        || !std::isfinite(ix) || !std::isfinite(iy) || !std::isfinite(iz) || !std::isfinite(ignoredRadius)) return @"invalid";
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        std::string refusal;
        if (!viewer) return @"invalid";
        if (viewer->holeFits(entity.UTF8String ?: "", faceIndex, gp_Pnt(x, y, z), radius, gp_Pnt(ix, iy, iz),
                ignoredRadius, refusal)) return nil;
        return [NSString stringWithUTF8String:refusal.c_str()] ?: @"invalid";
    } catch (...) { return @"invalid"; }
}

- (BOOL)showRampPreviewOnEntity:(NSString *)entity brepBytes:(NSData *)bytes {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0
        || ![bytes isKindOfClass:NSData.class] || bytes.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::istringstream input(std::string(static_cast<const char *>(bytes.bytes), bytes.length));
        input.imbue(std::locale::classic());
        TopoDS_Shape shape; BRep_Builder builder;
        BRepTools::Read(shape, input, builder);
        if (shape.IsNull()) return NO;
        const bool shown = viewer->showRampPreview(entity.UTF8String ?: "", shape);
        if (shown) [gl requestRender];
        return shown ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)clearRampPreview {
    if (![NSThread isMainThread]) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    if (!viewer) return NO;
    const bool had = viewer->hasRampPreview();
    const bool cleared = viewer->clearRampPreview();
    if (had) [gl requestRender];
    return cleared ? YES : NO;
}

- (BOOL)showHolePreviewOnEntity:(NSString *)entity
    pointX:(double)px y:(double)py z:(double)pz
    directionX:(double)dx y:(double)dy z:(double)dz
    radius:(double)radius depth:(double)depth
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!viewer || !std::isfinite(length) || length <= 0) return NO;
        std::string code;
        const bool shown = viewer->showHolePreview(entity.UTF8String ?: "",
            gp_Pnt(px, py, pz), gp_Dir(dx / length, dy / length, dz / length),
            radius, depth, code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        // The OpenGL ES view presents only requested frames: without this the
        // screen kept the previous picture (Astra 11 Nov 07:06 and 08:32).
        if (shown) [gl requestRender];
        return shown ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)applyThroughHoleOnEntity:(NSString *)entity
    pointX:(double)px y:(double)py z:(double)pz
    directionX:(double)dx y:(double)dy z:(double)dz
    radius:(double)radius depth:(double)depth
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!viewer || !std::isfinite(length) || length <= 0) return NO;
        std::string code;
        const bool applied = viewer->applyThroughHole(entity.UTF8String ?: "",
            gp_Pnt(px, py, pz), gp_Dir(dx / length, dy / length, dz / length),
            radius, depth, code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        if (applied) {
            const SEL checkSelections = NSSelectorFromString(@"checkSelections");
            if ([gl respondsToSelector:checkSelections])
                ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
            [gl requestRender];
        }
        return applied ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)throughHoleStopsShortOnEntity:(NSString *)entity
    pointX:(double)px y:(double)py z:(double)pz
    directionX:(double)dx y:(double)dy z:(double)dz {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const double length = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!viewer || !std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)
            || !std::isfinite(length) || length <= 0) return NO;
        return viewer->throughHoleStopsShort(entity.UTF8String ?: "",
            gp_Pnt(px, py, pz), gp_Dir(dx / length, dy / length, dz / length)) ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)selectedFacesShareEdge {
    if (![NSThread isMainThread]) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        return viewer && viewer->selectedFacesShareEdge() ? YES : NO;
    } catch (...) { return NO; }
}

- (NSArray<NSArray<NSNumber *> *> *)roundHolesOfEntity:(NSString *)entity {
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return @[];
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return @[];
        NSMutableArray<NSArray<NSNumber *> *> *listed = [NSMutableArray array];
        for (const auto& hole : viewer->roundHoles(entity.UTF8String ?: "")) {
            if (hole.size() != 8) continue;
            [listed addObject:@[@(hole[0]), @(hole[1]), @(hole[2]), @(hole[3]), @(hole[4]),
                                @(hole[5]), @(hole[6]), @(hole[7])]];
        }
        return listed;
    } catch (...) { return @[]; }
}

- (BOOL)applyHoleRowOnEntity:(NSString *)entity
    count:(NSInteger)count spacing:(double)spacing
    nearX:(double)nx y:(double)ny z:(double)nz
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::string code;
        const bool chosen = std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz);
        const gp_Pnt nearPoint(chosen ? nx : 0, chosen ? ny : 0, chosen ? nz : 0);
        const bool counted = count >= 2 && count <= 32;
        if (!counted) code = "bad-values";
        const bool applied = counted && viewer->applyHoleRow(entity.UTF8String ?: "",
            static_cast<int>(count), spacing, chosen ? &nearPoint : nullptr, code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        if (applied) {
            const SEL checkSelections = NSSelectorFromString(@"checkSelections");
            if ([gl respondsToSelector:checkSelections])
                ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
            [gl requestRender];
        }
        return applied ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)applyHoleResizeOnEntity:(NSString *)entity
    radius:(double)radius
    nearX:(double)nx y:(double)ny z:(double)nz
    refusal:(NSString * _Nullable * _Nullable)refusal {
    if (refusal) *refusal = @"unsupported-source";
    if (![NSThread isMainThread] || ![entity isKindOfClass:NSString.class] || entity.length == 0)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        std::string code;
        const bool chosen = std::isfinite(nx) && std::isfinite(ny) && std::isfinite(nz);
        const gp_Pnt nearPoint(chosen ? nx : 0, chosen ? ny : 0, chosen ? nz : 0);
        const bool applied = viewer->applyHoleResize(entity.UTF8String ?: "",
            radius, chosen ? &nearPoint : nullptr, code);
        if (refusal) *refusal = [NSString stringWithUTF8String:code.c_str()];
        if (applied) {
            const SEL checkSelections = NSSelectorFromString(@"checkSelections");
            if ([gl respondsToSelector:checkSelections])
                ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
            [gl requestRender];
        }
        return applied ? YES : NO;
    } catch (...) { return NO; }
}

- (BOOL)clearBooleanPairPreview {
    if (![NSThread isMainThread]) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const bool cleared = viewer && viewer->clearBooleanPairPreview();
    if (cleared) [gl requestRender];
    return cleared ? YES : NO;
}

- (BOOL)clearBooleanPairPreviewLeavingNothingSelected {
    if (![NSThread isMainThread]) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const bool cleared = viewer && viewer->clearBooleanPairPreview(false);
    if (cleared) {
        const SEL checkSelections = NSSelectorFromString(@"checkSelections");
        if ([gl respondsToSelector:checkSelections])
            ((void (*)(id, SEL))[gl methodForSelector:checkSelections])(gl, checkSelections);
        [gl requestRender];
    }
    return cleared ? YES : NO;
}

- (BOOL)hasBooleanPairPreview {
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    return viewer && viewer->hasBooleanPairPreview() ? YES : NO;
}

- (Core3DBooleanPairPrepareResult *)prepareBooleanSources:
    (Core3DBooleanPairOpening *)opening expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    const auto refused = ^Core3DBooleanPairPrepareResult *(PairRefusal reason) {
        return [[Core3DBooleanPairPrepareResult alloc]
            initWithStatus:Core3DBooleanPairStatusRefused
            refusal:static_cast<Core3DBooleanPairRefusal>(reason) prepared:nil];
    };
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_capture || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(
                expected, current, opening->_targetEntityIdentifier))
            return refused(PairRefusal::StaleSource);
        if (!opening->_cancelled)
            return refused(PairRefusal::BadEncoding);
        const auto reply = viewer->getDocument()->PrepareBooleanSources(
            opening->_capture, *opening->_cancelled);
        Core3DBooleanPairPrepared *prepared = reply.prepared
            ? [[Core3DBooleanPairPrepared alloc] initWithPrepared:reply.prepared
                target:opening->_targetEntityIdentifier] : nil;
        return [[Core3DBooleanPairPrepareResult alloc]
            initWithStatus:static_cast<Core3DBooleanPairStatus>(reply.status)
            refusal:static_cast<Core3DBooleanPairRefusal>(reply.refusal)
            prepared:prepared];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (BOOL)cancelBooleanSources:(Core3DBooleanPairOpening *)opening {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_capture || !opening->_cancelled)
        return NO;
    bool expected = false;
    return opening->_cancelled->compare_exchange_strong(expected, true);
}

- (Core3DBooleanPairObservationResult *)observeBooleanSources:
    (Core3DBooleanPairOpening *)opening {
    core3d::authored_parameter::PairObservationReply reply;
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_capture) {
        reply.refusal = core3d::authored_parameter::PairRefusal::BadEncoding;
        return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
    }
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) {
            reply.refusal = core3d::authored_parameter::PairRefusal::ForeignDocument;
        } else {
            reply = viewer->getDocument()->ObserveBooleanSources(opening->_capture);
        }
    } catch (...) {
        reply.refusal = core3d::authored_parameter::PairRefusal::BadEncoding;
    }
    return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
}

- (Core3DBooleanPairApplyResult *)applyBooleanSources:
    (Core3DBooleanPairPrepared *)prepared expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    PairApplyReply reply;
    const auto refused = [&](PairRefusal refusal) {
        reply.status = PairApplyStatus::Refused;
        reply.refusal = refusal;
        return [[Core3DBooleanPairApplyResult alloc] initWithNative:reply];
    };
    if (![NSThread isMainThread]
        || ![prepared isKindOfClass:Core3DBooleanPairPrepared.class]
        || !prepared->_prepared || !prepared->_targetEntityIdentifier
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) document = viewer
            ? viewer->getDocument() : Handle(OcctDocument)();
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(expected, current,
                prepared->_targetEntityIdentifier)
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX)
            return refused(PairRefusal::StaleSource);
        reply = document->ApplyBooleanSources(prepared->_prepared,
            std::uint32_t(size.width), std::uint32_t(size.height));
        if (reply.status == PairApplyStatus::Committed) {
            // The document keeps its own copy of the result (StageIndependentClone), so the
            // part on screen must be drawn again from the document: otherwise it shows a
            // different shape object than the stored one, and the next whole-part select of
            // it (a second Join, a Hole on its face) is refused as stale (Astra 12 Nov 18:52
            // steps 37-40 and 61; tutorial reproductions A and B).
            // The redraw clears the selection; the part that stays was selected before it and
            // must be selected again, so the next step (Measure, another Join, editing the
            // originals of this result) starts from it as it did before the redraw
            // (integration 13 Nov 05:06; ai 13 Nov 10:49 A2 originals edit after a Join).
            Core3DSceneSnapshot *beforeRedraw = [self captureSceneSnapshot];
            Core3DSceneElementIdentifier *kept =
                beforeRedraw.selectionMode == Core3DSceneElementKindObject
                    && beforeRedraw.selection.selectedElements.count == 1
                ? beforeRedraw.selection.selectedElements.firstObject : nil;
            NSString *keptEntity = kept.kind == Core3DSceneElementKindObject
                ? kept.entityIdentifier : nil;
            viewer->redrawDocument();
            if (keptEntity.length > 0) {
                Core3DSceneSnapshot *afterRedraw = [self captureSceneSnapshot];
                if (afterRedraw.selectionMode == Core3DSceneElementKindObject
                    && afterRedraw.selection.selectedElements.count == 0)
                    [self selectObjectWithEntityIdentifier:keptEntity expected:afterRedraw];
            }
            [gl requestRender];
        }
        if (reply.status == PairApplyStatus::OutcomeUnknown && reply.recovery) {
            Core3DBooleanPairRecoveryIssuer *issuer =
                [[Core3DBooleanPairRecoveryIssuer alloc]
                    initWithDocument:document recovery:reply.recovery];
            if (issuer) [Core3DBooleanPairRecoveryIssuers()
                setObject:issuer forKey:self];
        }
        return [[Core3DBooleanPairApplyResult alloc] initWithNative:reply];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (Core3DBooleanPairRecoveryObservation *)observeBooleanPairRecovery {
    Core3DBooleanPairRecoveryObservationState state =
        Core3DBooleanPairRecoveryObservationStateNotOwner;
    if (![NSThread isMainThread])
        return [[Core3DBooleanPairRecoveryObservation alloc] initWithState:state];
    try {
        Core3DBooleanPairRecoveryIssuer *issuer =
            [Core3DBooleanPairRecoveryIssuers() objectForKey:self];
        if (!issuer) {
            state = Core3DBooleanPairRecoveryObservationStateAbsent;
        } else {
            GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
                ? (GLViewController *)self.glController : nil;
            const auto viewer = gl ? gl.viewer : nullptr;
            const Handle(OcctDocument) document = viewer
                ? viewer->getDocument() : Handle(OcctDocument)();
            const Handle(TDocStd_Document) ocaf = document.IsNull()
                ? Handle(TDocStd_Document)() : document->Document();
            if (!document.IsNull() && !ocaf.IsNull()
                && issuer->_document == document && issuer->_recovery
                && issuer->_ocafDocument == ocaf.get()
                && issuer->_ocafData == ocaf->GetData().get()
                && document->HasBooleanPairRecovery(issuer->_recovery))
                state = Core3DBooleanPairRecoveryObservationStateRequired;
        }
    } catch (...) {}
    return [[Core3DBooleanPairRecoveryObservation alloc] initWithState:state];
}

- (Core3DBooleanPairRecoveryResult *)recoverBooleanSources {
    using namespace core3d::authored_parameter;
    PairRecoveryReply reply;
    if (![NSThread isMainThread])
        return [[Core3DBooleanPairRecoveryResult alloc] initWithNative:reply];
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) document = viewer
            ? viewer->getDocument() : Handle(OcctDocument)();
        Core3DBooleanPairRecoveryIssuer *issuer =
            [Core3DBooleanPairRecoveryIssuers() objectForKey:self];
        const Handle(TDocStd_Document) ocaf = document.IsNull()
            ? Handle(TDocStd_Document)() : document->Document();
        if (!document.IsNull() && !ocaf.IsNull() && issuer
            && issuer->_document == document && issuer->_recovery
            && issuer->_ocafDocument == ocaf.get()
            && issuer->_ocafData == ocaf->GetData().get()) {
            reply = document->RecoverBooleanSources(issuer->_recovery);
            if (reply.status == PairRecoveryStatus::Committed
                || reply.status == PairRecoveryStatus::PriorRestored)
                [Core3DBooleanPairRecoveryIssuers() removeObjectForKey:self];
        }
    } catch (...) {
        reply.status = PairRecoveryStatus::RecoveryRequired;
        reply.refusal = PairRefusal::BadEncoding;
    }
    return [[Core3DBooleanPairRecoveryResult alloc] initWithNative:reply];
}

#if DEBUG
- (Core3DDebugBooleanPairCreationFaultReceipt *)
    debugArmBooleanPairCreationFault:(Core3DBooleanPairPrepared *)prepared
    site:(Core3DDebugBooleanPairCreationFaultSite)site {
    if (![NSThread isMainThread]
        || ![prepared isKindOfClass:Core3DBooleanPairPrepared.class]
        || !prepared->_prepared
        || site < Core3DDebugBooleanPairCreationFaultSiteAfterTargetShapeWrite
        || site > Core3DDebugBooleanPairCreationFaultSiteHistorySaturation)
        return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return nil;
        const auto fault = viewer->getDocument()->DebugArmBooleanPairCreationFault(
            prepared->_prepared,
            static_cast<core3d::authored_parameter::debug::PairCreationFaultSite>(site));
        return fault ? [[Core3DDebugBooleanPairCreationFaultReceipt alloc]
            initWithFault:fault] : nil;
    } catch (...) { return nil; }
}

- (Core3DDebugBooleanPairUnknownFaultReceipt *)
    debugArmBooleanPairUnknownFault:(Core3DBooleanPairPrepared *)prepared
    site:(NSNumber *)site {
    if (![NSThread isMainThread]
        || ![prepared isKindOfClass:Core3DBooleanPairPrepared.class]
        || !prepared->_prepared
        || ![site isKindOfClass:NSNumber.class]
        || site.integerValue < Core3DDebugBooleanPairUnknownFaultSitePostClose
        || site.integerValue > Core3DDebugBooleanPairUnknownFaultSiteAbortClose) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return nil;
        const auto fault = viewer->getDocument()->DebugArmBooleanPairUnknownFault(
            prepared->_prepared,
            static_cast<core3d::authored_parameter::debug::PairUnknownFaultSite>(
                site.integerValue));
        return fault ? [[Core3DDebugBooleanPairUnknownFaultReceipt alloc]
            initWithFault:fault] : nil;
    } catch (...) { return nil; }
}

- (Core3DDebugBooleanPairUnknownFaultReceipt *)
    debugArmBooleanPairRecoveryCensusFailure {
    if (![NSThread isMainThread]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        Core3DBooleanPairRecoveryIssuer *issuer =
            [Core3DBooleanPairRecoveryIssuers() objectForKey:self];
        if (!viewer || !issuer || !issuer->_recovery
            || issuer->_document != viewer->getDocument()) return nil;
        const auto fault = viewer->getDocument()
            ->DebugArmBooleanPairRecoveryCensusFailure(issuer->_recovery);
        return fault ? [[Core3DDebugBooleanPairUnknownFaultReceipt alloc]
            initWithFault:fault] : nil;
    } catch (...) { return nil; }
}
#endif

- (Core3DBooleanOriginalsSessionResult *)beginBooleanOriginalsEditingSessionForEntityIdentifier:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    BooleanOriginalsSessionReply reply;
    Core3DBooleanOriginalsEditorSession *session = nil;
    if (![NSThread isMainThread] || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128
        || ![expected isKindOfClass:Core3DSceneSnapshot.class]) {
        reply.refusal = PairRefusal::BadEncoding;
        return [[Core3DBooleanOriginalsSessionResult alloc] initWithReply:reply session:nil];
    }
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        if (viewer && SameExpectedScene(expected, [self captureSceneSnapshot], entityIdentifier)
            && std::isfinite(size.width) && std::isfinite(size.height)
            && size.width >= 1 && size.height >= 1 && size.width <= UINT32_MAX && size.height <= UINT32_MAX) {
            const auto document = viewer->getDocument();
            const std::string entity = entityIdentifier.UTF8String ?: "";
            const auto owner = ExactRoot(document, entity);
            const auto context = viewer->captureNativeOpeningContext(
                std::uint32_t(size.width), std::uint32_t(size.height), {entity});
            reply = document->BeginBooleanOriginalsEditingSession(context, owner,
                std::uint32_t(size.width), std::uint32_t(size.height));
            if (reply.session) session = [[Core3DBooleanOriginalsEditorSession alloc]
                initWithSession:reply.session document:document host:self entity:entityIdentifier];
        }
    } catch (...) { reply.refusal = PairRefusal::BadEncoding; }
    return [[Core3DBooleanOriginalsSessionResult alloc] initWithReply:reply session:session];
}

- (Core3DBooleanPairCaptureResult *)openBooleanOriginalsEditorWithSession:
    (Core3DBooleanOriginalsEditorSession *)session expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    BooleanOriginalsCaptureReply reply; reply.refusal = PairRefusal::StaleSource;
    Core3DBooleanPairOpening *opening = nil;
    if (![NSThread isMainThread] || ![session isKindOfClass:Core3DBooleanOriginalsEditorSession.class]
        || ![expected isKindOfClass:Core3DSceneSnapshot.class]) {
        reply.refusal = PairRefusal::BadEncoding;
    } else try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        if (viewer && BooleanEditorAdmission(self, session, viewer->getDocument(), expected, [self captureSceneSnapshot])) {
            reply = viewer->getDocument()->CaptureBooleanOriginalsForSession(session->_session,
                std::uint32_t(size.width), std::uint32_t(size.height));
            if (reply.capture) {
                opening = [[Core3DBooleanPairOpening alloc] initWithOriginalsCapture:reply.capture target:session->_entity];
                opening->_editorSession = session;
            }
        }
    } catch (...) { reply.refusal = PairRefusal::BadEncoding; }
    return [[Core3DBooleanPairCaptureResult alloc] initWithStatus:static_cast<Core3DBooleanPairStatus>(reply.status)
        refusal:static_cast<Core3DBooleanPairRefusal>(reply.refusal) opening:opening];
}

- (void)endBooleanOriginalsEditingSession:(Core3DBooleanOriginalsEditorSession *)session {
    if (![NSThread isMainThread] || ![session isKindOfClass:Core3DBooleanOriginalsEditorSession.class]
        || session->_host != self || session->_document.IsNull()) return;
    session->_document->EndBooleanOriginalsEditingSession(session->_session);
}

- (BOOL)cancelBooleanOriginalsEdit:(Core3DBooleanPairOpening *)opening {
    if (![NSThread isMainThread] || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_originalsCapture || !opening->_cancelled
        || !opening->_editorSession || opening->_editorSession->_host != self) return NO;
    opening->_cancelled->store(true);
    [self endBooleanOriginalsEditingSession:opening->_editorSession];
    return YES;
}

#if DEBUG
- (BOOL)debugArmBooleanOriginalsSessionFailure:(Core3DBooleanOriginalsEditorSession *)session
    site:(NSInteger)site {
    if (![NSThread isMainThread] || ![session isKindOfClass:Core3DBooleanOriginalsEditorSession.class]
        || session->_host != self || session->_document.IsNull()) return NO;
    return session->_document->DebugArmBooleanOriginalsSessionFailure(session->_session, int(site));
}
- (BOOL)debugSelectHiddenBooleanOwner:(NSString *)entityIdentifier {
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    return [NSThread isMainThread] && gl && gl.viewer
        && gl.viewer->debugSelectHiddenBooleanOwner(entityIdentifier.UTF8String ?: "");
}
- (NSDictionary<NSString *, NSNumber *> *)debugProbeBooleanOriginalsFences:
    (Core3DBooleanOriginalsEditorSession *)session afterPrepare:(BOOL)afterPrepare mutation:(NSInteger)mutation {
    if (![NSThread isMainThread] || ![session isKindOfClass:Core3DBooleanOriginalsEditorSession.class]
        || session->_host != self || session->_document.IsNull()) return @{};
    const auto proof = session->_document->DebugProbeBooleanOriginalsFences(session->_session, afterPrepare, int(mutation));
    NSMutableDictionary<NSString *, NSNumber *> *result = [NSMutableDictionary dictionary];
    for (const auto& item : proof) result[[NSString stringWithUTF8String:item.first.c_str()]] = @(item.second);
    return result;
}
- (BOOL)debugBooleanOriginalsRecoveryIssuerProven {
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    return [NSThread isMainThread] && gl && gl.viewer
        && gl.viewer->getDocument()->DebugBooleanOriginalsRecoveryIssuerProven();
}
- (void)debugCloseBooleanOriginalsDocument {
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    if ([NSThread isMainThread] && gl && gl.viewer) gl.viewer->getDocument()->DebugCloseBooleanOriginalsDocument();
}
#endif

- (Core3DBooleanPairCaptureResult *)openBooleanOriginalsEditorForEntityIdentifier:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    const auto refused = ^Core3DBooleanPairCaptureResult *(PairRefusal reason) {
        return [[Core3DBooleanPairCaptureResult alloc]
            initWithStatus:Core3DBooleanPairStatusRefused
            refusal:static_cast<Core3DBooleanPairRefusal>(reason) opening:nil];
    };
    if (![NSThread isMainThread]
        || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(expected, current, entityIdentifier)
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX)
            return refused(PairRefusal::StaleSource);
        const Handle(OcctDocument) document = viewer->getDocument();
        const std::string entity = entityIdentifier.UTF8String ?: "";
        const TDF_Label owner = ExactRoot(document, entity);
        if (owner.IsNull()) return refused(PairRefusal::UnsupportedSource);
        auto context = viewer->captureNativeOpeningContext(
            std::uint32_t(size.width), std::uint32_t(size.height), {entity});
        const auto reply = document->CaptureBooleanOriginals(context, owner);
        Core3DBooleanPairOpening *opening = reply.capture
            ? [[Core3DBooleanPairOpening alloc]
                initWithOriginalsCapture:reply.capture target:entityIdentifier] : nil;
        return [[Core3DBooleanPairCaptureResult alloc]
            initWithStatus:static_cast<Core3DBooleanPairStatus>(reply.status)
            refusal:static_cast<Core3DBooleanPairRefusal>(reply.refusal)
            opening:opening];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (Core3DBooleanPairPrepareResult *)prepareBooleanOriginalsEdit:
    (Core3DBooleanPairOpening *)opening edit:(Core3DBooleanOriginalsEdit *)edit
    expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    const auto refused = ^Core3DBooleanPairPrepareResult *(PairRefusal reason) {
        return [[Core3DBooleanPairPrepareResult alloc]
            initWithStatus:Core3DBooleanPairStatusRefused
            refusal:static_cast<Core3DBooleanPairRefusal>(reason) prepared:nil];
    };
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_originalsCapture || !opening->_cancelled
        || ![edit isKindOfClass:Core3DBooleanOriginalsEdit.class]
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || (opening->_editorSession
            ? !BooleanEditorAdmission(self, opening->_editorSession, viewer->getDocument(), expected, current)
            : !SameExpectedScene(expected, current, opening->_targetEntityIdentifier))) {
            if (opening->_editorSession) [self endBooleanOriginalsEditingSession:opening->_editorSession];
            return refused(PairRefusal::StaleSource);
        }
        const auto reply = viewer->getDocument()->PrepareBooleanOriginalsEdit(
            opening->_originalsCapture, edit->_nativeEdit, *opening->_cancelled);
        Core3DBooleanPairPrepared *prepared = reply.prepared
            ? [[Core3DBooleanPairPrepared alloc]
                initWithOriginalsPrepared:reply.prepared
                target:opening->_targetEntityIdentifier] : nil;
        if (prepared) prepared->_editorSession = opening->_editorSession;
        return [[Core3DBooleanPairPrepareResult alloc]
            initWithStatus:static_cast<Core3DBooleanPairStatus>(reply.status)
            refusal:static_cast<Core3DBooleanPairRefusal>(reply.refusal)
            prepared:prepared];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (Core3DBooleanPairObservationResult *)observeBooleanOriginals:
    (Core3DBooleanPairOpening *)opening {
    core3d::authored_parameter::PairObservationReply reply;
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DBooleanPairOpening.class]
        || !opening->_originalsCapture) {
        reply.refusal = core3d::authored_parameter::PairRefusal::BadEncoding;
        return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
    }
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        reply = viewer ? viewer->getDocument()->ObserveBooleanOriginals(
            opening->_originalsCapture) : reply;
        if (!viewer) reply.refusal =
            core3d::authored_parameter::PairRefusal::ForeignDocument;
    } catch (...) {
        reply.refusal = core3d::authored_parameter::PairRefusal::BadEncoding;
    }
    return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
}

- (Core3DBooleanPairObservationResult *)captureBooleanOriginalsObservationForEntityIdentifier:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    PairObservationReply reply;
    const auto refused = [&](PairRefusal reason) {
        reply.refusal = reason;
        return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
    };
    if (![NSThread isMainThread]
        || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        // This checks observation freshness only. SameExpectedScene and every
        // selection-dependent editor gate above remain unchanged.
        if (!viewer || !current || expected.publicationSourceIdentifier.length == 0
            || ![expected.publicationSourceIdentifier isEqualToString:
                 current.publicationSourceIdentifier]
            || expected.revisions.documentGeneration != current.revisions.documentGeneration
            || expected.revisions.modelRevision != current.revisions.modelRevision
            || expected.revisions.presentationRevision != current.revisions.presentationRevision)
            return refused(PairRefusal::StaleSource);
        const Handle(OcctDocument) document = viewer->getDocument();
        const TDF_Label owner = ExactRoot(document, entityIdentifier.UTF8String ?: "");
        if (owner.IsNull()) return refused(PairRefusal::UnsupportedSource);
        const auto captured = document->CaptureBooleanOriginalsObservation(owner);
        reply.status = captured.status;
        reply.refusal = captured.refusal;
        if (captured.observation) reply.observation = captured.observation->value();
        return [[Core3DBooleanPairObservationResult alloc] initWithReply:reply];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}

- (Core3DBooleanPairApplyResult *)applyBooleanOriginalsEdit:
    (Core3DBooleanPairPrepared *)prepared expected:(Core3DSceneSnapshot *)expected {
    using namespace core3d::authored_parameter;
    PairApplyReply reply;
    const auto refused = [&](PairRefusal reason) {
        reply.status = PairApplyStatus::Refused; reply.refusal = reason;
        return [[Core3DBooleanPairApplyResult alloc] initWithNative:reply];
    };
    if (![NSThread isMainThread]
        || ![prepared isKindOfClass:Core3DBooleanPairPrepared.class]
        || !prepared->_originalsPrepared || !prepared->_targetEntityIdentifier
        || ![expected isKindOfClass:Core3DSceneSnapshot.class])
        return refused(PairRefusal::BadEncoding);
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || (prepared->_editorSession
            ? !BooleanEditorAdmission(self, prepared->_editorSession, viewer->getDocument(), expected, current)
            : !SameExpectedScene(expected, current, prepared->_targetEntityIdentifier))
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX) {
            if (prepared->_editorSession) [self endBooleanOriginalsEditingSession:prepared->_editorSession];
            return refused(PairRefusal::StaleSource);
        }
        reply = viewer->getDocument()->ApplyBooleanOriginalsEdit(
            prepared->_originalsPrepared, std::uint32_t(size.width),
            std::uint32_t(size.height));
        return [[Core3DBooleanPairApplyResult alloc] initWithNative:reply];
    } catch (...) { return refused(PairRefusal::BadEncoding); }
}
#if DEBUG
- (NSInteger)debugAppendBooleanOriginalsSuffix:(NSString *)entityIdentifier
    expected:(Core3DSceneSnapshot *)expected {
    if (![NSThread isMainThread]) return 1;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(expected, current, entityIdentifier)
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX) return 1;
        const auto document = viewer->getDocument();
        const std::string entity = entityIdentifier.UTF8String ?: "";
        const TDF_Label owner = ExactRoot(document, entity);
        if (owner.IsNull()) return 1;
        auto context = viewer->captureNativeOpeningContext(
            std::uint32_t(size.width), std::uint32_t(size.height), {entity});
        return document->DebugAppendBooleanOriginalsSuffix(context, owner,
            std::uint32_t(size.width), std::uint32_t(size.height));
    } catch (...) { return 1; }
}

- (BOOL)debugFlipFirstFaceCheckedBit:(NSString *)entityIdentifier {
    if (![NSThread isMainThread]) return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        if (!viewer) return NO;
        const TDF_Label owner = ExactRoot(viewer->getDocument(),
            entityIdentifier.UTF8String ?: "");
        if (owner.IsNull()) return NO;
        TopExp_Explorer face(XCAFDoc_ShapeTool::GetShape(owner), TopAbs_FACE);
        if (!face.More() || face.Current().TShape().IsNull()) return NO;
        // A real change the proof reads. The Checked bit no longer counts: it is a
        // meshing cache that the proof leaves out (K28 / joined mug, 18 Nov).
        const Handle(TopoDS_TShape)& tshape = face.Current().TShape();
        tshape->Orientable(!tshape->Orientable());
        return YES;
    } catch (...) { return NO; }
}

- (BOOL)debugInstallBooleanSourceHiddenLayer:(NSString *)entityIdentifier {
    if (![NSThread isMainThread]
        || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128)
        return NO;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) owner = viewer ? viewer->getDocument()
                                                   : Handle(OcctDocument)();
        const Handle(TDocStd_Document) document = owner.IsNull()
            ? Handle(TDocStd_Document)() : owner->Document();
        const Handle(XCAFDoc_LayerTool) layers = document.IsNull()
            ? Handle(XCAFDoc_LayerTool)()
            : XCAFDoc_DocumentTool::LayerTool(document->Main());
        const std::string entity = entityIdentifier.UTF8String ?: "";
        const TDF_Label source = ExactRoot(owner, entity);
        if (layers.IsNull() || source.IsNull()) return NO;
        const TDF_Label layer = layers->AddLayer(
            TCollection_ExtendedString("A2 ordinary hidden layer"));
        if (layer.IsNull()) return NO;
        layers->SetVisibility(layer, Standard_False);
        layers->SetLayer(source, layer, Standard_False);
        viewer->redrawDocument();
        [gl requestRender];
        return YES;
    } catch (...) { return NO; }
}

- (BOOL)debugInstallBooleanSourceOccurrenceEncoding:(NSString *)entityIdentifier
    absentTags:(NSArray<NSNumber *> *)absentTags
    negativeZeroTags:(NSArray<NSNumber *> *)negativeZeroTags {
    if (![NSThread isMainThread]
        || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128
        || ![absentTags isKindOfClass:NSArray.class]
        || ![negativeZeroTags isKindOfClass:NSArray.class]) return NO;
    try {
        std::uint8_t absent = 0, negative = 0;
        const auto decode = [](NSArray<NSNumber *> *values,
                               std::uint8_t& mask) noexcept {
            for (id value in values) {
                if (![value isKindOfClass:NSNumber.class]) return false;
                const NSInteger tag = [value integerValue];
                if (tag < 1 || tag > 8) return false;
                const auto bit = std::uint8_t(1U << (tag - 1));
                if (mask & bit) return false;
                mask |= bit;
            }
            return true;
        };
        if (!decode(absentTags, absent) || !decode(negativeZeroTags, negative)
            || (absent & negative) != 0) return NO;
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) owner = viewer ? viewer->getDocument()
                                                   : Handle(OcctDocument)();
        const TDF_Label source = ExactRoot(owner,
            entityIdentifier.UTF8String ?: "");
        if (source.IsNull()
            || !owner->DebugRewriteDefaultObjectTransformEncoding(
                source, absent, negative)) return NO;
        viewer->redrawDocument();
        [gl requestRender];
        return YES;
    } catch (...) { return NO; }
}

- (NSInteger)debugInstallBooleanSourceMaterialCensus:(NSString *)entityIdentifier
    peer:(NSString *)peer variant:(NSInteger)variant {
    if (![NSThread isMainThread] || ![entityIdentifier isKindOfClass:NSString.class]
        || ![peer isKindOfClass:NSString.class] || entityIdentifier.length == 0
        || entityIdentifier.length > 128 || peer.length == 0 || peer.length > 128
        || variant < 1 || variant > 103) return 0;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const auto owner = viewer ? viewer->getDocument() : Handle(OcctDocument)();
        const TDF_Label source = ExactRoot(owner, entityIdentifier.UTF8String ?: "");
        const TDF_Label other = ExactRoot(owner, peer.UTF8String ?: "");
        if (source.IsNull() || other.IsNull()) return 0;
        const auto result = owner->DebugInstallBooleanSourceMaterialCensus(
            source, other, Standard_Integer(variant));
        if (result == 1) { viewer->redrawDocument(); [gl requestRender]; }
        return result;
    } catch (...) { return 0; }
}

- (NSDictionary<NSString *, id> *)debugBooleanOriginalsMaterialMetadata:
    (NSString *)entityIdentifier {
    if (![NSThread isMainThread] || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const auto owner = viewer ? viewer->getDocument() : Handle(OcctDocument)();
        const TDF_Label label = ExactRoot(owner, entityIdentifier.UTF8String ?: "");
        core3d::part_boolean::OriginalsDefinition definition;
        std::vector<std::vector<double>> native;
        if (label.IsNull() || !owner->DebugReadBooleanOriginalsMaterials(label, definition, native))
            return nil;
        const auto table = [](const auto& state) -> NSDictionary * {
            NSMutableArray *entries = [NSMutableArray array];
            NSMutableArray *rows = [NSMutableArray array];
            NSMutableArray *references = [NSMutableArray array];
            NSMutableArray *flags = [NSMutableArray array];
            for (const auto& row : state.materials) {
                [entries addObject:[NSString stringWithUTF8String:row.labelEntry.c_str()]];
                std::vector<double> values{double(row.faceCulling), double(row.alphaMode),
                    row.alphaCutoff, double(row.pbrDefined), double(row.commonDefined)};
                values.insert(values.end(), row.pbr.begin(), row.pbr.end());
                values.insert(values.end(), row.common.begin(), row.common.end());
                [rows addObject:[NSData dataWithBytes:values.data() length:values.size() * sizeof(double)]];
            }
            for (const auto& input : state.inputs) {
                const auto& a = input.metadata.appearance;
                [references addObject:@(a.material ? int(*a.material) : -1)];
                [flags addObject:@[@(a.legacyMaterialPresent), @(a.legacyColorPresent),
                    @(a.localPBRMarkerPresent), @(a.legacyMaterial), @(a.legacyColor)]];
            }
            return @{ @"entries": entries, @"rows": rows,
                @"references": references, @"flags": flags };
        };
        NSMutableArray *nativeRows = [NSMutableArray array];
        for (const auto& values : native)
            [nativeRows addObject:[NSData dataWithBytes:values.data() length:values.size() * sizeof(double)]];
        return @{ @"original": table(definition.originals),
            @"effective": table(definition.effective), @"nativeRows": nativeRows };
    } catch (...) { return nil; }
}

- (NSDictionary<NSString *, id> *)debugBooleanSourceMetadata:
    (NSArray<NSString *> *)entityIdentifiers {
    if (![NSThread isMainThread]
        || ![entityIdentifiers isKindOfClass:NSArray.class]
        || entityIdentifiers.count == 0 || entityIdentifiers.count > 2) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) owner = viewer ? viewer->getDocument()
                                                   : Handle(OcctDocument)();
        if (owner.IsNull() || owner->Document().IsNull()
            || owner->Document()->HasOpenCommand()) return nil;
        NSMutableArray<NSNumber *> *presence = [NSMutableArray array];
        NSMutableArray<NSArray<NSNumber *> *> *scalarBits = [NSMutableArray array];
        NSMutableArray *materialEntries = [NSMutableArray array];
        NSMutableArray<NSNumber *> *legacyMaterial = [NSMutableArray array];
        NSMutableArray<NSNumber *> *legacyColor = [NSMutableArray array];
        NSMutableArray<NSNumber *> *legacyMaterialValues = [NSMutableArray array];
        NSMutableArray<NSNumber *> *legacyColorValues = [NSMutableArray array];
        NSMutableArray<NSNumber *> *localPBR = [NSMutableArray array];
        NSMutableArray<NSData *> *materialValues = [NSMutableArray array];
        std::vector<TDF_Label> labels;
        for (id raw in entityIdentifiers) {
            if (![raw isKindOfClass:NSString.class]) return nil;
            NSString *entity = (NSString *)raw;
            if (entity.length == 0 || entity.length > 128) return nil;
            const TDF_Label label = ExactRoot(owner, entity.UTF8String ?: "");
            OcctExactLabelReceipt exact;
            if (label.IsNull() || !owner->CaptureExactFreeLabel(label, exact)) return nil;
            std::uint8_t mask = 0;
            NSMutableArray<NSNumber *> *bits = [NSMutableArray array];
            for (std::size_t index = 0; index < 8; ++index) {
                if (exact.visibility.object.object.present[index])
                    mask |= std::uint8_t(1U << index);
                std::uint64_t word = 0;
                const double value = exact.visibility.object.object.scalars[index];
                std::memcpy(&word, &value, sizeof(word));
                [bits addObject:@(word)];
            }
            [presence addObject:@(mask)];
            [scalarBits addObject:bits];
            if (exact.appearance.materialLabel.IsNull()) {
                [materialEntries addObject:NSNull.null];
            } else {
                TCollection_AsciiString entry;
                TDF_Tool::Entry(exact.appearance.materialLabel, entry);
                [materialEntries addObject:[NSString stringWithUTF8String:entry.ToCString()]];
            }
            labels.push_back(exact.appearance.materialLabel);
            [legacyMaterial addObject:@(exact.appearance.legacyPresent[0])];
            [legacyColor addObject:@(exact.appearance.legacyPresent[1])];
            [legacyMaterialValues addObject:@(exact.appearance.legacyValues[0])];
            [legacyColorValues addObject:@(exact.appearance.legacyValues[1])];
            [localPBR addObject:@(exact.appearance.localPBR)];
            [materialValues addObject:[NSData dataWithBytes:exact.appearance.visualValues.data()
                length:exact.appearance.visualValues.size() * sizeof(double)]];
        }
        const BOOL sameMaterial = labels.size() == 2 && !labels[0].IsNull()
            && !labels[1].IsNull() && labels[0].IsEqual(labels[1]);
        return @{ @"presenceMasks": presence, @"scalarBits": scalarBits,
            @"materialEntries": materialEntries, @"legacyMaterialPresent": legacyMaterial,
            @"legacyColorPresent": legacyColor, @"localPBRMarkerPresent": localPBR,
            @"legacyMaterialValues": legacyMaterialValues, @"legacyColorValues": legacyColorValues,
            @"materialValues": materialValues, @"sameMaterialLabel": @(sameMaterial) };
    } catch (...) { return nil; }
}
#endif
- (Core3DAuthoredParameterRecoveryResult *)recoverAuthoredBooleanParameter {
    Core3DAuthoredParameterRecoveryOutcome outcome =
        Core3DAuthoredParameterRecoveryOutcomeNotOwner;
    NSString *code = @"authored.recovery-not-owner";
    NSNumber *delta = nil;
    Core3DAuthoredParameterRecoveryPhase phase =
        Core3DAuthoredParameterRecoveryPhaseNone;
#if DEBUG
    NSUInteger reconcileCalls = 0, observationCalls = 0, observationFaultHits = 0;
    NSUInteger publicationCalls = 0, recoveryCommandCalls = 0;
#endif
    if ([NSThread isMainThread]) {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) document = viewer
            ? viewer->getDocument() : Handle(OcctDocument)();
        Core3DAuthoredParameterRecoveryIssuer *issuer =
            [Core3DAuthoredParameterRecoveryIssuers() objectForKey:self];
        // A2-N3: only the retained issuer of the one outstanding transaction
        // may continue, and only while it still belongs to this host's exact
        // current native document, data and generation. A foreign or replaced
        // host/document, a missing issuer and a superseded authority all fail
        // closed as not-owner without observing or mutating the document.
        const Handle(TDocStd_Document) ocafDocument =
            document.IsNull() ? Handle(TDocStd_Document)() : document->Document();
        const void *ocafData = ocafDocument.IsNull()
            ? nullptr : ocafDocument->GetData().get();
        if (!document.IsNull() && !ocafDocument.IsNull() && issuer && issuer->_owner
            && issuer->_ocafDocument == ocafDocument.get()
            && issuer->_ocafData == ocafData
            && issuer->_owner->belongsTo(document)) {
            const auto result = issuer->_owner->reconcileBoolean();
            using RecoveryOutcome = core3d::authored_parameter::BooleanRecoveryOutcome;
            switch (result.outcome) {
                case RecoveryOutcome::Committed:
                    outcome = Core3DAuthoredParameterRecoveryOutcomeCommitted;
                    phase = Core3DAuthoredParameterRecoveryPhaseCompanionSettled;
                    break;
                case RecoveryOutcome::PriorRestored:
                    outcome = Core3DAuthoredParameterRecoveryOutcomePriorRestored;
                    phase = Core3DAuthoredParameterRecoveryPhaseCompanionSettled;
                    break;
                case RecoveryOutcome::RecoveryRequired:
                    // The retained record is still pending native
                    // classification; the lock stays and no delta is exposed.
                    outcome = Core3DAuthoredParameterRecoveryOutcomeRecoveryRequired;
                    phase = Core3DAuthoredParameterRecoveryPhasePending;
                    break;
                case RecoveryOutcome::NotOwner:
                    outcome = Core3DAuthoredParameterRecoveryOutcomeNotOwner;
                    phase = Core3DAuthoredParameterRecoveryPhaseNone;
                    break;
            }
            code = [NSString stringWithUTF8String:result.code.c_str()];
            if (result.measuredUndoDelta
                && (outcome == Core3DAuthoredParameterRecoveryOutcomeCommitted
                    || outcome == Core3DAuthoredParameterRecoveryOutcomePriorRestored))
                delta = @(*result.measuredUndoDelta);
#if DEBUG
            reconcileCalls = result.reconcileCalls;
            observationCalls = result.observationCalls;
            observationFaultHits = result.observationFaultHits;
            publicationCalls = result.publicationCalls;
            recoveryCommandCalls = result.recoveryCommandCalls;
#endif
        }
    }
    Core3DAuthoredParameterRecoveryResult *receipt =
        [[Core3DAuthoredParameterRecoveryResult alloc]
            initWithOutcome:outcome refusalCode:code measuredUndoDelta:delta
            recoveryPhase:phase];
#if DEBUG
    [receipt recordDebugCountersReconcileCalls:reconcileCalls
        observationCalls:observationCalls observationFaultHits:observationFaultHits
        publicationCalls:publicationCalls recoveryCommandCalls:recoveryCommandCalls];
#endif
    return receipt;
}

- (Core3DAuthoredParameterOpening *)openAuthoredParameterForEntityIdentifier:
    (NSString *)entityIdentifier expected:(Core3DSceneSnapshot *)expected {
    if (![NSThread isMainThread] || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const std::shared_ptr<core3d::Core3DViewer> viewer = gl ? gl.viewer : nullptr;
        const CGSize size = self.viewportDrawableSize;
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !SameExpectedScene(expected, current, entityIdentifier)
            || !std::isfinite(size.width) || !std::isfinite(size.height)
            || size.width < 1 || size.height < 1
            || size.width > UINT32_MAX || size.height > UINT32_MAX) return nil;
        const Handle(OcctDocument) document = viewer->getDocument();
        const std::string entity = entityIdentifier.UTF8String ?: "";
        const TDF_Label ownerLabel = ExactRoot(document, entity);
        if (ownerLabel.IsNull()) return nil;
        const std::uint32_t width = std::uint32_t(size.width);
        const std::uint32_t height = std::uint32_t(size.height);
        auto context = viewer->captureNativeOpeningContext(width, height, {entity});
        if (!context) return nil;
        auto capture = document->CaptureAuthoredParameterAuthority(ownerLabel, *context);
        auto owner = NativeOwner::Open(document, std::move(context), std::move(capture),
                                       width, height);
        if (!owner) return nil;
        // A2-N3: a genuinely fresh native opening is only possible once no
        // recovery lock is pending, so any host-retained recovery issuer is
        // superseded here; a late duplicate continuation must never settle or
        // cancel the newer operation that follows this opening.
        [Core3DAuthoredParameterRecoveryIssuers() removeObjectForKey:self];
        return [[Core3DAuthoredParameterOpening alloc]
            initWithNativeOwner:std::move(owner)];
    } catch (...) { return nil; }
}

- (Core3DAuthoredParameterPreparationResult)prepareAuthoredParameterOpening:
    (Core3DAuthoredParameterOpening *)opening
    mutationKind:(Core3DAuthoredParameterMutationKind)mutationKind {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner)
        return Core3DAuthoredParameterPreparationResultMalformedMutation;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer ? viewer->getDocument() : Handle(OcctDocument)();
    if (!opening->_nativeOwner->belongsTo(document))
        return Core3DAuthoredParameterPreparationResultForeignOpening;
    core3d::authored_parameter::Mutation mutation;
    mutation.capability = static_cast<core3d::authored_parameter::Capability>(mutationKind);
    return PublicResult(opening->_nativeOwner->prepare(mutation));
}

- (Core3DPartBooleanValues *)describeAuthoredBooleanParameterOpening:
    (Core3DAuthoredParameterOpening *)opening expected:(Core3DSceneSnapshot *)expected {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner
        || ![expected isKindOfClass:Core3DSceneSnapshot.class]) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) document = viewer
            ? viewer->getDocument() : Handle(OcctDocument)();
        Core3DSceneSnapshot *current = [self captureSceneSnapshot];
        if (!viewer || !opening->_nativeOwner->belongsTo(document)
            || opening->_nativeOwner->currentness()
                != core3d::authored_parameter::Currentness::Current
            || !SameExpectedScene(expected, current, opening.entityIdentifier)) return nil;
        core3d::part_boolean::AnalyticDefinition definition;
        return opening->_nativeOwner->describeBoolean(definition)
            ? BooleanPublicValues(definition) : nil;
    } catch (...) { return nil; }
}

- (BOOL)cancelAuthoredParameterOpening:(Core3DAuthoredParameterOpening *)opening {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer ? viewer->getDocument() : Handle(OcctDocument)();
    return opening->_nativeOwner->belongsTo(document) && opening->_nativeOwner->cancel();
}

#if DEBUG
- (BOOL)debugReportNextAuthoredParameterCloseUnproven:
    (Core3DAuthoredParameterOpening *)opening {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer
        ? viewer->getDocument() : Handle(OcctDocument)();
    return opening->_nativeOwner->belongsTo(document)
        && opening->_nativeOwner->debugReportNextCloseUnproven();
}

- (BOOL)debugArmAuthoredBooleanStageFault:(Core3DAuthoredParameterOpening *)opening
    site:(Core3DDebugAuthoredBooleanFaultSite)site
    delivery:(Core3DDebugAuthoredBooleanFaultDelivery)delivery {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner) return NO;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer
        ? viewer->getDocument() : Handle(OcctDocument)();
    namespace abd = core3d::authored_parameter::debug;
    return opening->_nativeOwner->belongsTo(document)
        && opening->_nativeOwner->debugArmAuthoredBooleanStageFault(
            static_cast<abd::AuthoredBooleanFaultSite>(site),
            static_cast<abd::AuthoredBooleanFaultDelivery>(delivery));
}

- (Core3DDebugAuthoredBooleanFaultReceipt *)debugAuthoredBooleanStageFaultReceipt:
    (Core3DAuthoredParameterOpening *)opening {
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner) return nil;
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer
        ? viewer->getDocument() : Handle(OcctDocument)();
    if (!opening->_nativeOwner->belongsTo(document)) return nil;
    core3d::authored_parameter::debug::AuthoredBooleanFaultReceipt native;
    if (!opening->_nativeOwner->debugAuthoredBooleanStageFaultReceipt(native)) return nil;
    return [[Core3DDebugAuthoredBooleanFaultReceipt alloc]
        initWithSite:static_cast<Core3DDebugAuthoredBooleanFaultSite>(native.site)
        delivery:static_cast<Core3DDebugAuthoredBooleanFaultDelivery>(native.delivery)
        hitCount:native.hits];
}

- (Core3DDebugAuthoredBooleanObservation *)debugObserveAuthoredBooleanStateForEntityIdentifier:
    (NSString *)entityIdentifier {
    if (![NSThread isMainThread] || ![entityIdentifier isKindOfClass:NSString.class]
        || entityIdentifier.length == 0 || entityIdentifier.length > 128) return nil;
    try {
        GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
            ? (GLViewController *)self.glController : nil;
        const auto viewer = gl ? gl.viewer : nullptr;
        const Handle(OcctDocument) document = viewer
            ? viewer->getDocument() : Handle(OcctDocument)();
        if (!viewer || document.IsNull()) return nil;
        const TDF_Label ownerLabel = ExactRoot(document, entityIdentifier.UTF8String ?: "");
        if (ownerLabel.IsNull()) return nil;
        core3d::authored_parameter::debug::AuthoredBooleanObservation native;
        if (!document->DebugObserveAuthoredBooleanState(ownerLabel, native)) return nil;
        NSMutableArray<Core3DDebugTreatmentNamingVersionRow *> *rows =
            [NSMutableArray arrayWithCapacity:native.naming.size()];
        for (const auto& row : native.naming) {
            NSString *entry = [[NSString alloc] initWithBytes:row.labelEntry.data()
                length:row.labelEntry.size() encoding:NSUTF8StringEncoding];
            if (!entry) return nil;
            [rows addObject:[[Core3DDebugTreatmentNamingVersionRow alloc]
                initWithLabelEntry:entry version:row.version]];
        }
        return [[Core3DDebugAuthoredBooleanObservation alloc]
            initWithNamingVersions:rows
            availableUndos:native.availableUndos availableRedos:native.availableRedos
            openCommand:native.openCommand pendingCompanion:native.pendingCompanion
            pendingAfterCaptured:native.pendingAfterCaptured
            finalizedCompanions:native.finalizedCompanions];
    } catch (...) { return nil; }
}
#endif

- (Core3DAuthoredParameterOperation *)applyAuthoredLoftParameterOpening:
    (Core3DAuthoredParameterOpening *)opening
    stationIdentifier:(uint32_t)stationIdentifier
    field:(Core3DAuthoredLoftField)field
    definition:(Core3DRectangularLoftDefinition *)definition
    expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DAuthoredParameterApplyResult *))completion {
    const auto settle = ^Core3DAuthoredParameterOperation *(
        Core3DAuthoredParameterApplyOutcome outcome, NSString *code, NSNumber *delta) {
        auto operation = [[Core3DAuthoredParameterOperation alloc]
            initWithWork:std::shared_ptr<core3d::retained_edge_treatment::r2::Work>()
            completion:completion];
        operation->_settled = YES;
        if (completion) completion([[Core3DAuthoredParameterApplyResult alloc]
            initWithOutcome:outcome refusalCode:code measuredUndoDelta:delta]);
        operation->_completion = nil;
        return operation;
    };
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner
        || ![definition isKindOfClass:Core3DRectangularLoftDefinition.class]
        || ![expected isKindOfClass:Core3DSceneSnapshot.class]
        || field < Core3DAuthoredLoftFieldStationZ
        || field > Core3DAuthoredLoftFieldFrameSignedScale)
        return settle(Core3DAuthoredParameterApplyOutcomeRefused,
                      @"authored.loft.malformed", @0);
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer ? viewer->getDocument() : Handle(OcctDocument)();
    if (!viewer || !opening->_nativeOwner->belongsTo(document))
        return settle(Core3DAuthoredParameterApplyOutcomeRefused,
                      @"authored.foreign-opening", @0);

    core3d::retained_edge_treatment::r2::Edit mutation;
    const auto authoredStatus = opening->_nativeOwner->prepareLoft(stationIdentifier,
        NativeLoftField(field), [definition nativeDefinition], mutation);
    if (authoredStatus == core3d::authored_loft::Status::Unchanged) {
        opening->_nativeOwner->cancel();
        return settle(Core3DAuthoredParameterApplyOutcomeUnchanged,
                      LoftStatusCode(authoredStatus), @0);
    }
    if (authoredStatus != core3d::authored_loft::Status::Prepared)
        return settle(Core3DAuthoredParameterApplyOutcomeRefused,
                      LoftStatusCode(authoredStatus), @0);

    const CGSize size = self.viewportDrawableSize;
    if (!std::isfinite(size.width) || !std::isfinite(size.height)
        || size.width < 1 || size.height < 1
        || size.width > UINT32_MAX || size.height > UINT32_MAX)
        return settle(Core3DAuthoredParameterApplyOutcomeRefused,
                      @"authored.stale-opening", @0);
    core3d::ObjectFrameIdentity identity;
    identity.entityIdentifier = opening.entityIdentifier.UTF8String ?: "";
    identity.publicationSourceIdentifier = expected.publicationSourceIdentifier.UTF8String ?: "";
    identity.documentGeneration = expected.revisions.documentGeneration;
    identity.modelRevision = expected.revisions.modelRevision;
    core3d::retained_edge_treatment::Refusal refusal;
    auto work = viewer->prepareEdgeTreatmentEditR2(
        opening->_nativeOwner->retainedSnapshot(), mutation, identity,
        expected.revisions.presentationRevision, std::uint32_t(size.width),
        std::uint32_t(size.height), refusal);
    opening->_nativeOwner->cancel();
    if (!work)
        return settle(Core3DAuthoredParameterApplyOutcomeRefused,
            [NSString stringWithUTF8String:
                core3d::retained_edge_treatment::RefusalCode(refusal)], @0);

    auto operation = [[Core3DAuthoredParameterOperation alloc]
        initWithWork:work completion:completion];
    auto geometry = core3d::Core3DViewer::edgeTreatmentGeometryR2(work);
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{
        core3d::retained_edge_treatment::Refusal buildRefusal;
        auto built = core3d::Core3DViewer::buildEdgeTreatmentR2(geometry, buildRefusal);
        dispatch_async(dispatch_get_main_queue(), ^{
            if (operation->_settled) return;
            operation->_settled = YES;
            core3d::retained_edge_treatment::CommitResult result;
            if (built) result = viewer->commitEdgeTreatmentR2(work, built);
            else result.refusal = buildRefusal;
            Core3DAuthoredParameterApplyOutcome outcome;
            using Outcome = core3d::retained_edge_treatment::CommitOutcome;
            switch (result.outcome) {
                case Outcome::Committed:
                    outcome = Core3DAuthoredParameterApplyOutcomeCommitted; break;
                case Outcome::Unchanged:
                    outcome = Core3DAuthoredParameterApplyOutcomeUnchanged; break;
                case Outcome::Cancelled:
                    outcome = Core3DAuthoredParameterApplyOutcomeCancelled; break;
                case Outcome::OutcomeUnknown:
                    outcome = Core3DAuthoredParameterApplyOutcomeOutcomeUnknown; break;
                case Outcome::Refused:
                case Outcome::Busy:
                    outcome = Core3DAuthoredParameterApplyOutcomeRefused; break;
            }
            NSNumber *delta = result.measuredUndoDelta
                ? @(*result.measuredUndoDelta) : nil;
            auto answer = [[Core3DAuthoredParameterApplyResult alloc]
                initWithOutcome:outcome
                refusalCode:[NSString stringWithUTF8String:
                    core3d::retained_edge_treatment::RefusalCode(result.refusal)]
                measuredUndoDelta:delta];
            auto callback = operation->_completion;
            operation->_completion = nil;
            operation->_work.reset();
            if (callback) callback(answer);
        });
    });
    return operation;
}

- (Core3DAuthoredParameterOperation *)applyAuthoredBooleanParameterOpening:
    (Core3DAuthoredParameterOpening *)opening
    mutationKind:(Core3DAuthoredParameterMutationKind)mutationKind
    inputIndex:(NSUInteger)inputIndex
    values:(Core3DPartBooleanValues *)values
    expected:(Core3DSceneSnapshot *)expected
    completion:(void(^)(Core3DAuthoredParameterApplyResult *))completion {
    auto operation = [[Core3DAuthoredParameterOperation alloc]
        initWithWork:std::shared_ptr<core3d::retained_edge_treatment::r2::Work>()
        completion:completion];
    const auto settle = ^(Core3DAuthoredParameterApplyOutcome outcome,
                          NSString *code, NSNumber *delta) {
        operation->_settled = YES;
        auto callback = operation->_completion;
        operation->_completion = nil;
        if (callback) callback([[Core3DAuthoredParameterApplyResult alloc]
            initWithOutcome:outcome refusalCode:code measuredUndoDelta:delta]);
    };
    if (![NSThread isMainThread]
        || ![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner || inputIndex > 1
        || ![expected isKindOfClass:Core3DSceneSnapshot.class]
        || (mutationKind != Core3DAuthoredParameterMutationKindBooleanAnalyticInput
            && mutationKind != Core3DAuthoredParameterMutationKindBooleanOperation
            && mutationKind != Core3DAuthoredParameterMutationKindBooleanPlacement)) {
        settle(Core3DAuthoredParameterApplyOutcomeRefused,
               @"authored.boolean.malformed", @0);
        return operation;
    }
    GLViewController *gl = [self.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)self.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer ? viewer->getDocument() : Handle(OcctDocument)();
    Core3DSceneSnapshot *current = [self captureSceneSnapshot];
    if (!viewer || !opening->_nativeOwner->belongsTo(document)
        || !SameExpectedScene(expected, current, opening.entityIdentifier)) {
        settle(Core3DAuthoredParameterApplyOutcomeRefused,
               @"authored.stale-opening", @0);
        return operation;
    }
    core3d::part_boolean::AnalyticDefinition original, requested;
    if (!opening->_nativeOwner->describeBoolean(original)
        || !BooleanRequest(original, values, requested)) {
        settle(Core3DAuthoredParameterApplyOutcomeRefused,
               @"authored.boolean.malformed", @0);
        return operation;
    }
    const auto result = opening->_nativeOwner->applyBoolean(
        static_cast<core3d::authored_parameter::Capability>(mutationKind),
        inputIndex, requested);
    Core3DAuthoredParameterApplyOutcome outcome;
    using NativeOutcome = core3d::authored_parameter::ApplyOutcome;
    if (result.outcome == NativeOutcome::OutcomeUnknown) {
        // A2-N3: the transaction's terminal state is unproven and the
        // document-owned recovery record is pending. Retain this exact
        // issuing owner on the host, bound to the exact native document and
        // data identities, so the production continuation can settle the
        // retained native record after the opening wrapper is released; the
        // issuer is superseded by the next fresh opening and cannot act on a
        // replaced document with matching textual identifiers.
        const Handle(TDocStd_Document) ocafDocument = document->Document();
        [Core3DAuthoredParameterRecoveryIssuers() setObject:
            [[Core3DAuthoredParameterRecoveryIssuer alloc]
                initWithOwner:opening->_nativeOwner
                ocafDocument:ocafDocument.IsNull() ? nullptr : ocafDocument.get()
                ocafData:ocafDocument.IsNull() ? nullptr
                    : ocafDocument->GetData().get()]
            forKey:self];
    }
    switch (result.outcome) {
        case NativeOutcome::Committed:
            outcome = Core3DAuthoredParameterApplyOutcomeCommitted; break;
        case NativeOutcome::Unchanged:
            outcome = Core3DAuthoredParameterApplyOutcomeUnchanged; break;
        case NativeOutcome::Cancelled:
            outcome = Core3DAuthoredParameterApplyOutcomeCancelled; break;
        case NativeOutcome::OutcomeUnknown:
            outcome = Core3DAuthoredParameterApplyOutcomeOutcomeUnknown; break;
        case NativeOutcome::Refused:
            outcome = Core3DAuthoredParameterApplyOutcomeRefused; break;
    }
    NSNumber *delta = result.measuredUndoDelta ? @(*result.measuredUndoDelta) : nil;
    settle(outcome, [NSString stringWithUTF8String:result.code.c_str()], delta);
    return operation;
}
@end

#if DEBUG
extern "C" void *Core3DDebugA1AnalyticRotationOracleProbe(int32_t scenario) {
    return (__bridge_retained void *)RotationOracleProbe(scenario);
}
extern "C" void *Core3DDebugA1AnalyticRotationCountedProbe(int32_t scenario) {
    return (__bridge_retained void *)RotationCountedProbe(scenario);
}
extern "C" bool Core3DDebugA2ArmAbortSettlementUnproven(void *openingObject) {
    Core3DAuthoredParameterOpening *opening =
        (__bridge Core3DAuthoredParameterOpening *)openingObject;
    return [opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        && opening->_nativeOwner
        && opening->_nativeOwner->debugArmNextAbortSettlementUnproven();
}
extern "C" bool Core3DDebugA2ArmRecoveryObservationFailure(void *openingObject) {
    Core3DAuthoredParameterOpening *opening =
        (__bridge Core3DAuthoredParameterOpening *)openingObject;
    return [opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        && opening->_nativeOwner
        && opening->_nativeOwner->debugArmNextRecoveryObservationFailure();
}
extern "C" void *Core3DDebugA2AuthoredBooleanRecoveryProbe(
    void *openingObject, void *hostObject) {
    Core3DAuthoredParameterOpening *opening =
        (__bridge Core3DAuthoredParameterOpening *)openingObject;
    Core3DViewController *host = (__bridge Core3DViewController *)hostObject;
    if (![opening isKindOfClass:Core3DAuthoredParameterOpening.class]
        || !opening->_nativeOwner || ![host isKindOfClass:Core3DViewController.class]) {
        return (__bridge_retained void *)@{
            @"outcome": @3, @"code": @"authored.recovery-not-owner"
        };
    }
    GLViewController *gl = [host.glController isKindOfClass:GLViewController.class]
        ? (GLViewController *)host.glController : nil;
    const auto viewer = gl ? gl.viewer : nullptr;
    const Handle(OcctDocument) document = viewer
        ? viewer->getDocument() : Handle(OcctDocument)();
    if (!opening->_nativeOwner->belongsTo(document)) {
        return (__bridge_retained void *)@{
            @"outcome": @3, @"code": @"authored.recovery-not-owner"
        };
    }
    const auto result = opening->_nativeOwner->reconcileBoolean();
    NSMutableDictionary *answer = [@{
        @"outcome": @(static_cast<NSInteger>(result.outcome)),
        @"code": [NSString stringWithUTF8String:result.code.c_str()],
        @"reconcileCalls": @(result.reconcileCalls),
        @"observationCalls": @(result.observationCalls),
        @"observationFaultHits": @(result.observationFaultHits),
        @"publicationCalls": @(result.publicationCalls),
        @"recoveryCommandCalls": @(result.recoveryCommandCalls),
    } mutableCopy];
    if (result.measuredUndoDelta)
        answer[@"measuredUndoDelta"] = @(*result.measuredUndoDelta);
    return (__bridge_retained void *)answer;
}

namespace {
core3d::retained_recipe::UUID I16UUID(std::uint8_t seed) {
    core3d::retained_recipe::UUID value{};
    for (std::size_t index = 0; index < value.size(); ++index)
        value[index] = std::uint8_t(seed + index);
    return value;
}

core3d::retained_recipe::Digest I16Digest(std::uint8_t seed) {
    core3d::retained_recipe::Digest value{};
    for (std::size_t index = 0; index < value.size(); ++index)
        value[index] = std::uint8_t(seed + index);
    return value;
}

core3d::part_boolean::SignatureCommitments I16Commitments(std::uint8_t seed) {
    using core3d::part_boolean::SignatureCommitments;
    return SignatureCommitments{I16Digest(seed), I16Digest(std::uint8_t(seed + 1)),
        I16Digest(std::uint8_t(seed + 2)), I16Digest(std::uint8_t(seed + 3)),
        I16Digest(std::uint8_t(seed + 4))};
}

core3d::part_boolean::OriginalsDefinition I16Fixture(double unit) {
    namespace pb = core3d::part_boolean;
    pb::OriginalsDefinition value;
    value.operation = pb::Operation::Subtract;
    value.originals.creationOperation = value.operation;
    value.owner = {I16UUID(1), I16UUID(21), I16UUID(41)};
    value.booleanNode = I16UUID(61); value.feature = I16UUID(81);
    value.carrierMetersPerUnit = unit;

    pb::ScalarMaterialRow material;
    material.labelEntry = "0:1:4"; material.faceCulling = 2;
    material.alphaMode = 1; material.alphaCutoff = 0.5;
    material.pbrDefined = true; material.commonDefined = true;
    material.pbr = {{1, 0.25, 0.5, 1, 0.1, 0.2, 0.3, 0.4, 0.6, 1.45}};
    material.common = {{0.1,0.1,0.1, 0.5,0.4,0.3, 0.8,0.8,0.8,
                        0.2,0.1,0.0, 0.75,0.125}};
    pb::GroupRow group; group.identifier = "group-stable-1";
    group.name.attributePresent = true; group.name.codeUnits = {'G','r','o','u','p'};
    group.originPresent = true; group.origin = {{1, 2, 3}};
    group.members.push_back({value.owner.document, I16UUID(101), I16UUID(121)});
    pb::LayerRow layer; layer.labelEntry = "0:2:7";
    layer.name.attributePresent = true; layer.name.codeUnits = {'L','a','y','e','r'};
    layer.invisibleAttributePresent = true;
    value.originals.materials = {material}; value.originals.groups = {group};
    value.originals.layers = {layer};
    value.effective.materials = {material}; value.effective.groups = {group};
    value.effective.layers = {layer};

    for (std::size_t index = 0; index < 2; ++index) {
        auto& original = value.originals.inputs[index];
        auto& effective = value.effective.inputs[index];
        original.role = effective.role = index == 0
            ? pb::RecipeInputRole::Left : pb::RecipeInputRole::Right;
        original.sourceNode = effective.sourceNode = I16UUID(std::uint8_t(141 + index * 20));
        original.sourceLocalID = index + 1; original.shapeSlot = std::uint32_t(index);
        original.original = {value.owner.document, I16UUID(std::uint8_t(181 + index * 20)),
            I16UUID(std::uint8_t(201 + index * 20)), I16UUID(std::uint8_t(221 + index * 20))};
        original.recipeKind = pb::RecipeInputFamily::Profile;
        original.recipeSchema = 4; original.recipeBytes = {0x53,0x59,0x4c,0x56,1,std::uint8_t(index)};
        original.sourceMetersPerUnit = unit; original.carrierMetersPerUnit = unit;
        original.projection.dimensions = {{40 + double(index), 30, 20}};
        original.projection.translation = {{index == 0 ? -0.0 : 12.0, 2, 3}};
        original.commitments = effective.commitments = I16Commitments(std::uint8_t(11 + index * 10));
        effective.originalSourceFeature = original.original.sourceFeature;
        effective.geometry.dimensions = original.projection.dimensions;
        effective.geometry.translation = original.projection.translation;
        effective.geometry.rotationXYZW = original.projection.rotationXYZW;
        effective.sourceMetersPerUnit = unit;
        auto configureMetadata = [index](pb::CompleteMetadata& metadata) {
            metadata.name.attributePresent = index != 0;
            metadata.name.codeUnits = {};
            metadata.occurrence.presenceMask = index == 0 ? 0 : 0xff;
            if (index != 0) {
                metadata.occurrence.values = {{-0.0, 0, 0, -0.0, 0, 0, 1, 1}};
            }
            metadata.appearance.legacyMaterialPresent = true;
            metadata.appearance.legacyMaterial = 7;
            metadata.appearance.localPBRMarkerPresent = true;
            metadata.appearance.material = 0;
            metadata.groups = {0}; metadata.invisibleAttributePresent = index != 0;
            metadata.layerLinkPresent = true; metadata.layers = {0};
        };
        configureMetadata(original.metadata); configureMetadata(effective.metadata);
    }
    return value;
}
} // namespace

namespace core3d::part_boolean::owner::i16_n_read {
std::map<std::string, bool> Probe(
    ::core3d::part_boolean::OriginalsDefinition fixture) noexcept;
}

extern "C" void *Core3DDebugI16OriginalsCodecProbe(double unit) {
    namespace pb = core3d::part_boolean;
    namespace cr = core3d::composite_recipe;
    NSMutableDictionary<NSString *, NSNumber *> *checks = [NSMutableDictionary dictionary];
    const auto put = [&](NSString *key, bool value) { checks[key] = @(value); };
    try {
        const pb::OriginalsDefinition fixture = I16Fixture(unit);
        std::vector<std::uint8_t> bytes, exact;
        pb::OriginalsDefinition decoded;
        const bool encoded = pb::EncodeOriginals(fixture, bytes);
        const bool decodedOK = encoded && pb::DecodeOriginals(bytes, decoded)
            && pb::EncodeOriginals(decoded, exact) && exact == bytes;
        put(@"canonical-roundtrip", decodedOK);
        put(@"bounded-16384", encoded && bytes.size() <= pb::MaximumPayloadBytes);
        put(@"both-unit-carrier-bits", decodedOK
            && pb::SameDoubleBits(decoded.carrierMetersPerUnit, unit));
        put(@"signed-zero-preserved", decodedOK
            && std::signbit(decoded.originals.inputs[0].projection.translation[0])
            && std::signbit(decoded.originals.inputs[1].metadata.occurrence.values[0]));
        put(@"absent-versus-present-empty-name", decodedOK
            && !decoded.originals.inputs[0].metadata.name.attributePresent
            && decoded.originals.inputs[1].metadata.name.attributePresent
            && decoded.originals.inputs[1].metadata.name.codeUnits.empty());
        put(@"material-sharing-groups-layers", decodedOK
            && decoded.originals.materials.size() == 1
            && decoded.originals.inputs[0].metadata.appearance.material == 0
            && decoded.originals.inputs[1].metadata.appearance.material == 0
            && decoded.originals.groups.size() == 1 && decoded.originals.layers.size() == 1);
        put(@"typed-original-effective-separation", decodedOK
            && pb::correspondence::EffectiveMatchesOriginalAtCreation(
                decoded.originals.inputs[0].projection, decoded.effective.inputs[0].geometry));

        std::vector<std::uint8_t> originalsBefore, originalsAfter;
        pb::EncodeOriginalStateBlock(decoded.originals, originalsBefore);
        decoded.effective.inputs[0].geometry.dimensions[0] += 1;
        pb::EncodeOriginalStateBlock(decoded.originals, originalsAfter);
        put(@"effective-edit-keeps-frozen-block", originalsBefore == originalsAfter);

        auto malformed = bytes; if (malformed.size() > 4) malformed[4] = 9;
        pb::OriginalsDefinition refused;
        put(@"unknown-version-refused", !pb::DecodeOriginals(malformed, refused));
        malformed = bytes; if (!malformed.empty()) malformed.pop_back();
        put(@"truncation-refused", !pb::DecodeOriginals(malformed, refused));
        malformed = bytes; malformed.push_back(0);
        put(@"extra-byte-refused", !pb::DecodeOriginals(malformed, refused));
        malformed = bytes; if (!malformed.empty()) malformed.back() ^= 1;
        put(@"bad-digest-refused", !pb::DecodeOriginals(malformed, refused));
        malformed.assign(pb::MaximumPayloadBytes + 1, 0);
        put(@"aggregate-overflow-refused", !pb::DecodeOriginals(malformed, refused));

        auto invalid = fixture; invalid.originals.schema = 2;
        put(@"unknown-schema-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.effective.inputs[0].family = pb::InputFamily::ShellProfile;
        put(@"unknown-family-tag-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.inputs[0].recipeBytes.assign(
            pb::MaximumRecipeBytes + 1, 1);
        put(@"oversized-length-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.inputs[0].metadata.groups = {0, 0};
        put(@"duplicate-reference-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.inputs[0].metadata.layers = {7};
        put(@"dangling-reference-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.inputs[0].original.document = I16UUID(250);
        put(@"owner-binding-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.inputs[0].shapeSlot = 1;
        put(@"duplicate-slot-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.effective.inputs[0].role = pb::RecipeInputRole::Right;
        put(@"role-binding-refused", !pb::EncodeOriginals(invalid, exact));
        invalid = fixture; invalid.originals.materials.push_back(invalid.originals.materials[0]);
        invalid.originals.materials.back().ordinal = 1;
        put(@"duplicate-table-provenance-refused", !pb::EncodeOriginals(invalid, exact));

        const auto& registry = core3d::retained_feature::ProductionRegistry();
        const auto* descriptor = registry.find({cr::PartBooleanFeatureKind,
                                                cr::PartBooleanOriginalsFeatureCodec});
        put(@"production-descriptor-readable", descriptor != nullptr && registry.valid());
        put(@"execution-callbacks-empty", descriptor && !descriptor->execution.installed()
            && !descriptor->execution.buildDetached && !descriptor->execution.proveFamily
            && !descriptor->execution.verifyFixedPoint
            && !descriptor->execution.editorRouteInstalled
            && !descriptor->execution.dependencyRouteInstalled);
        put(@"unknown-registry-key-refused", registry.find(
            {cr::PartBooleanFeatureKind, UINT32_MAX}) == nullptr);
        put(@"legacy-availability-not-recorded",
            pb::AvailabilityForCodec(pb::LegacyCodecVersion)
                == pb::OriginalsAvailability::LegacyNotRecorded);
        put(@"v4-availability-complete",
            pb::AvailabilityForCodec(pb::OriginalsCodecVersion)
                == pb::OriginalsAvailability::Complete);

        cr::FeatureNode feature;
        feature.node = fixture.booleanNode; feature.feature = fixture.feature;
        feature.kind = cr::PartBooleanFeatureKind;
        feature.codecVersion = cr::PartBooleanOriginalsFeatureCodec;
        feature.parameters = bytes;
        std::vector<cr::Node> sources;
        for (std::size_t index = 0; index < 2; ++index) {
            const auto& original = fixture.originals.inputs[index];
            cr::SourceNode source; source.node = original.sourceNode;
            source.localID = original.sourceLocalID; source.original = original.original;
            source.recipe.kind = cr::RecipeKind(std::uint8_t(original.recipeKind));
            source.recipe.schema = original.recipeSchema; source.recipe.bytes = original.recipeBytes;
            source.inputToCarrier.sourceMetersPerUnit = original.sourceMetersPerUnit;
            source.inputToCarrier.carrierMetersPerUnit = original.carrierMetersPerUnit;
            source.inputToCarrier.matrix = original.sourceRootToCarrier;
            source.commitments = {original.commitments.geometry, original.commitments.recipe,
                original.commitments.placement, original.commitments.material,
                original.commitments.groups};
            source.shapeSlot = original.shapeSlot; sources.push_back({source});
            feature.inputs.push_back(source.node);
        }
        put(@"canonical-production-binding", cr::CanonicalOriginalsFeature(feature, sources));
        std::get<cr::SourceNode>(sources[0].value).shapeSlot = 1;
        put(@"mismatched-source-binding-refused",
            !cr::CanonicalOriginalsFeature(feature, sources));
    } catch (...) { checks[@"probe-exception-free"] = @NO; }
    return (__bridge_retained void *)[checks copy];
}

extern "C" void *Core3DDebugI16NReadProbe(double unit) {
    NSMutableDictionary<NSString *, NSNumber *> *checks = [NSMutableDictionary dictionary];
    for (const auto& row : core3d::part_boolean::owner::i16_n_read::Probe(
             I16Fixture(unit)))
        checks[[NSString stringWithUTF8String:row.first.c_str()]] = @(row.second);
    return (__bridge_retained void *)[checks copy];
}
#endif
