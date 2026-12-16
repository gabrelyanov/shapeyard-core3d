//
//  ShapeInteractor.cpp
//  Core3D
//
//  Created by Dmitry Sukhorukov on 19.04.2024.
//

#include "ShapeInteractor.hpp"
#include "../OCCTKit/Core3DSTEPExchangeLock.h"
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <StdSelect_BRepOwner.hxx>
#include <BRep_Tool.hxx>
#include <TopoDS.hxx>
#include <Geom_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <StlAPI_Writer.hxx>
#include <RWObj_CafWriter.hxx>
#include <RWGltf_CafWriter.hxx>
#include <STEPControl_Writer.hxx>
#include <Interface_Static.hxx>
#include <TCollection_AsciiString.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <Geom_Conic.hxx>
#include <Geom_Line.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_Conic.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_OffsetCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom2d_OffsetCurve.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <Geom_SurfaceOfRevolution.hxx>
#include <Geom_ElementarySurface.hxx>
#include <Geom_Plane.hxx>
#include "PlaneFrameSettle.hpp"
#include "PeriodicFaceEdgeGuard.hxx"
#include "CheckedBitsGuard.hxx"
#include <BRepClass_FaceClassifier.hxx>
#include <Geom_BSplineCurve.hxx>
#include <BRepFeat_MakePrism.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepFeat_SplitShape.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <gp_Pln.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <BRepTools.hxx>
#include <BinTools.hxx>
#include <BinTools_FormatVersion.hxx>
#include <TopTools_FormatVersion.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopLoc_Location.hxx>
#include <gp_Ax3.hxx>
#include <gp_Trsf.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Prs3d_Drawer.hxx>
#include <StdPrs_ToolTriangulatedShape.hxx>
#include <TColStd_ListIteratorOfListOfInteger.hxx>
#include <TColStd_ListOfInteger.hxx>
#include <Standard_Failure.hxx>
#include <Standard_ErrorHandler.hxx>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <cfloat>
#include <cstdio>
#include <istream>
#include <locale>
#include <ostream>
#include <set>
#include <sstream>
#include <streambuf>
#include <unordered_set>
#include <vector>

#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopoDS_Iterator.hxx>

#include "../Export/obj/vectornd.h"
#include "../Export/obj/geometry.h"
#include "../Export/obj/importstl.h"
#include "../Export/obj/exportobj.h"

namespace core3d {
	namespace {
		// Synchronous v1 admission is intentionally far below the absolute
		// hostile-input requirements (8192/256). This keeps a local feature on
		// the UI thread bounded while worker/generation-token support is built.
		//! Unique subshapes of the source, the working copy and the result.
		//! The largest measured need (fix list A2, 29 Nov, run
		//! push-pull-20261129-180947-91432) is 455: a 100 x 60 x 30 mm Case,
		//! all edges rounded 0.8 mm, two 50 x 62 x 0.8 mm slots cut. 1,024 is
		//! about twice that and was this cap's value until M12-3 (1 Dec): the
		//! joined hollow square bottle (shelled, flat and round Bevel, shoulder
		//! and neck joined, bore cut) needs 1,264; 2,560 is about twice that.
		constexpr Standard_Size kMaximumExtrusionSourceSubshapes = 2560;
		//! Push-pull's own admission budget, counted by occurrence (each edge
		//! once per face, each vertex once per edge) like Shell's 1,024, which
		//! it borrowed until fix list A2 (29 Nov): a 50 mm cube with a 3 mm
		//! bevel, eight 4 x 3 x 20 mm pockets and one 0.3 mm rounded lip needs
		//! 1,038 (1,006 before the round), the slotted rounded Case above
		//! 1,037, so every face of them was refused ("Tap one flat face of a
		//! solid"). 2,048 is about twice the larger need: the offer check runs
		//! a full validity check on the main thread at every tool-list
		//! refresh, so the cap stays near what real parts need (CTO 29 Nov
		//! 16:50). Shell keeps its own cap. M12-3 (1 Dec): the joined hollow
		//! square bottle needs 3,546 (every face refused); 8,192 is about twice
		//! that, and opening its front costs 22 ms (Debug, iPad simulator).
		constexpr Standard_Size kMaximumExtrusionSourceOccurrences = 8192;
		constexpr Standard_Size kMaximumExtrusionProfileEdges = 64;
		constexpr Standard_Real kMaximumExtrusionDistance = 100.0;
		constexpr std::size_t kMaximumExtrusionWorkingShapeBytes =
			8U * 1024U * 1024U;
		constexpr Standard_Integer kAdaptivePixelTolerance = -1;
		constexpr Standard_Integer kExpandedTopologyPixelTolerance = 32;

		//! Consume the Bevel admission budget by occurrence, not unique TShape.
		//! This must run before any source-wide map, curve inspection, or BRep
		//! validation so shared/adversarial topology cannot amplify UI-thread work.
		Standard_Boolean ConsumeBevelSourceTopologyBudget(
			const TopoDS_Shape& shape,
			const Standard_Size perSourceLimit,
			const Standard_Size aggregateLimit,
			Standard_Size& aggregateCount,
			Standard_Size& sourceCount) noexcept {
			sourceCount = 0;
			if (shape.IsNull() || perSourceLimit == 0
				|| aggregateLimit == 0
				|| aggregateCount > aggregateLimit) {
				return Standard_False;
			}
			try {
				OCC_CATCH_SIGNALS
				std::vector<TopoDS_Shape> pending{shape};
				while (!pending.empty()) {
					const TopoDS_Shape current = pending.back();
					pending.pop_back();
					if (current.IsNull()
						|| ++sourceCount
							> perSourceLimit
						|| ++aggregateCount
							> aggregateLimit) {
						sourceCount = 0;
						return Standard_False;
					}
					for (TopoDS_Iterator child(
							 current, Standard_True, Standard_True);
						 child.More(); child.Next()) {
						const Standard_Size sourceRemaining =
							perSourceLimit - sourceCount;
						const Standard_Size aggregateRemaining =
							aggregateLimit - aggregateCount;
						if (pending.size() + 1U
								> static_cast<std::size_t>(sourceRemaining)
							|| pending.size() + 1U
								> static_cast<std::size_t>(aggregateRemaining)) {
							sourceCount = 0;
							return Standard_False;
						}
						pending.push_back(child.Value());
					}
				}
				return sourceCount > 0;
			} catch (...) {
				sourceCount = 0;
				return Standard_False;
			}
		}

		Standard_Boolean UsesExpandedTopologyPixelTolerance(
			const ShapeSelectionMode mode) noexcept {
			return mode == ShapeSelectionMode::Edge
				|| mode == ShapeSelectionMode::Vertex;
		}

		Standard_Boolean IsBRepModelingLabel(
			const Handle(OcctDocument)& document,
			const TDF_Label& label,
			const Standard_Boolean allowSavedCut = Standard_False) noexcept {
			if (document.IsNull() || label.IsNull()) {
				return Standard_False;
			}
			if (!document->IsEditableFreeSimpleDefinitionLabel(label)
                || (!document->HasNoSavedSweepForTopology(label)
                    && !(allowSavedCut && document->CanBakeSavedCutForFaceEdit(label)))) {
				return Standard_False;
			}
			const OcctGeometryRepresentation representation =
				document->GeometryRepresentationForLabel(label);
			return representation
					== OcctGeometryRepresentation::LegacyUnknown
				|| representation == OcctGeometryRepresentation::BRep;
		}

		enum class ExtrusionDocumentState {
			Unavailable,
			OpenCommand,
			OriginalShape,
			CandidateShape,
			OtherClosedShape,
		};

		ExtrusionDocumentState InspectExtrusionDocumentState(
			const Handle(OcctDocument)& wrapper,
			const TDF_Label& label,
			const TopoDS_Shape& original,
			const TopoDS_Shape& candidate) noexcept {
			try {
				OCC_CATCH_SIGNALS
				const Handle(TDocStd_Document) document = wrapper.IsNull()
					? Handle(TDocStd_Document)()
					: wrapper->Document();
				if (document.IsNull() || label.IsNull()
					|| label.Data() != document->GetData()) {
					return ExtrusionDocumentState::Unavailable;
				}
				if (document->HasOpenCommand()) {
					return ExtrusionDocumentState::OpenCommand;
				}
				const TopoDS_Shape stored =
					XCAFDoc_ShapeTool::GetShape(label);
				if (stored.IsNull()) {
					return ExtrusionDocumentState::OtherClosedShape;
				}
				if (!candidate.IsNull() && stored.IsEqual(candidate)) {
					return ExtrusionDocumentState::CandidateShape;
				}
				if (!original.IsNull() && stored.IsEqual(original)) {
					return ExtrusionDocumentState::OriginalShape;
				}
				return ExtrusionDocumentState::OtherClosedShape;
			} catch (...) {
				return ExtrusionDocumentState::Unavailable;
			}
		}

		Standard_Boolean CountBoundedTopology(
			const TopoDS_Shape& shape,
			const Standard_Size maximum,
			Standard_Size& subshapeCount,
			Standard_Size& solidCount) {
			subshapeCount = 0;
			solidCount = 0;
			if (shape.IsNull() || maximum == 0) {
				return Standard_False;
			}
			TopTools_IndexedMapOfShape visited;
			std::vector<TopoDS_Shape> pending;
			pending.push_back(shape);
			while (!pending.empty()) {
				const TopoDS_Shape current = pending.back();
				pending.pop_back();
				if (current.IsNull() || visited.Contains(current)) {
					continue;
				}
				visited.Add(current);
				if (static_cast<Standard_Size>(visited.Extent()) > maximum) {
					return Standard_False;
				}
				if (current.ShapeType() == TopAbs_SOLID) {
					++solidCount;
				}
				for (TopoDS_Iterator child(current, Standard_True, Standard_True);
					 child.More(); child.Next()) {
					if (pending.size()
						>= static_cast<std::size_t>(maximum)) {
						return Standard_False;
					}
					pending.push_back(child.Value());
				}
			}
			subshapeCount = static_cast<Standard_Size>(visited.Extent());
			return Standard_True;
		}

		Standard_Boolean CountBoundedProfileEdges(
			const TopoDS_Face& face,
			Standard_Size& edgeCount) {
			edgeCount = 0;
			if (face.IsNull()) {
				return Standard_False;
			}
			TopTools_IndexedMapOfShape edges;
			for (TopExp_Explorer edge(face, TopAbs_EDGE);
				 edge.More(); edge.Next()) {
				edges.Add(edge.Current());
				if (static_cast<Standard_Size>(edges.Extent())
					> kMaximumExtrusionProfileEdges) {
					return Standard_False;
				}
			}
			edgeCount = static_cast<Standard_Size>(edges.Extent());
			return edgeCount > 0;
		}

		class ExtrusionGeometryBuffer final : public std::streambuf {
			std::vector<char> _bytes;
			std::size_t _extent = 0;

		public:
			ExtrusionGeometryBuffer()
				: _bytes(kMaximumExtrusionWorkingShapeBytes) {
				setp(_bytes.data(), _bytes.data() + _bytes.size());
			}

			std::size_t size() const noexcept {
				return std::max(
					_extent,
					static_cast<std::size_t>(pptr() - pbase()));
			}

			const char* data() const noexcept { return _bytes.data(); }

			void prepareToRead() noexcept {
				_extent = size();
				setg(_bytes.data(), _bytes.data(), _bytes.data() + _extent);
			}

		protected:
			int_type overflow(int_type) override {
				return traits_type::eof();
			}

			pos_type seekoff(
				off_type offset,
				std::ios_base::seekdir direction,
				std::ios_base::openmode mode) override {
				_extent = size();
				const bool input = (mode & std::ios_base::in) != 0;
				const bool output = (mode & std::ios_base::out) != 0;
				if (!input && !output) {
					return pos_type(off_type(-1));
				}
				const off_type current = input
					? off_type(gptr() - eback())
					: off_type(pptr() - pbase());
				const off_type origin = direction == std::ios_base::beg
					? 0
					: direction == std::ios_base::cur
						? current
						: off_type(_extent);
				const off_type position = origin + offset;
				if (position < 0
					|| position > off_type(input ? _extent : _bytes.size())) {
					return pos_type(off_type(-1));
				}
				if (input) {
					setg(eback(), eback() + position, eback() + _extent);
				} else {
					setp(_bytes.data(), _bytes.data() + _bytes.size());
					pbump(static_cast<int>(position));
				}
				return pos_type(position);
			}

			pos_type seekpos(
				pos_type position,
				std::ios_base::openmode mode) override {
				return seekoff(
					off_type(position), std::ios_base::beg, mode);
			}
		};

		Standard_Boolean WriteExtrusionGeometryCommitment(
			const TopoDS_Shape& shape,
			ExtrusionGeometryBuffer& buffer) {
			if (shape.IsNull()) {
				return Standard_False;
			}
			std::ostream stream(&buffer);
			stream.imbue(std::locale::classic());
			BRepTools::Write(
				shape,
				stream,
				Standard_False,
				Standard_False,
				TopTools_FormatVersion_VERSION_3);
			return stream.good() && buffer.size() > 0
				&& buffer.size() < kMaximumExtrusionWorkingShapeBytes;
		}

		// BinTools rebuilds every gp_Dir / gp_Dir2d it reads and re-normalises it,
		// which can change the last bit of a slanted direction. These restore the
		// detached copy's frames by value from the source, through trimmed and
		// offset wrappers, so the raw V3 proof can pass. A type mismatch (or a
		// shared handle) is a refusal; unknown leaf types are left to the proof.
		Standard_Boolean RestoreDetachedCurveFrame(
			const Handle(Geom_Curve)& original,
			const Handle(Geom_Curve)& copied,
			Standard_Integer depth = 0) {
			if (original.IsNull() && copied.IsNull()) return Standard_True;
			if (original.IsNull() || copied.IsNull() || copied == original
				|| copied->DynamicType() != original->DynamicType()
				|| depth > 8) {
				return Standard_False;
			}
			if (!Handle(Geom_Line)::DownCast(original).IsNull()) {
				const Handle(Geom_Line) line = Handle(Geom_Line)::DownCast(original);
				Handle(Geom_Line)::DownCast(copied)->SetPosition(line->Position());
			} else if (!Handle(Geom_Conic)::DownCast(original).IsNull()) {
				const Handle(Geom_Conic) conic = Handle(Geom_Conic)::DownCast(original);
				Handle(Geom_Conic)::DownCast(copied)->SetPosition(conic->Position());
			} else if (!Handle(Geom_TrimmedCurve)::DownCast(original).IsNull()) {
				const Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(original);
				return RestoreDetachedCurveFrame(
					trimmed->BasisCurve(),
					Handle(Geom_TrimmedCurve)::DownCast(copied)->BasisCurve(),
					depth + 1);
			} else if (!Handle(Geom_OffsetCurve)::DownCast(original).IsNull()) {
				const Handle(Geom_OffsetCurve) offset = Handle(Geom_OffsetCurve)::DownCast(original);
				const Handle(Geom_OffsetCurve) copiedOffset =
					Handle(Geom_OffsetCurve)::DownCast(copied);
				copiedOffset->SetDirection(offset->Direction());
				return RestoreDetachedCurveFrame(
					offset->BasisCurve(), copiedOffset->BasisCurve(), depth + 1);
			}
			return Standard_True;
		}

		Standard_Boolean RestoreDetachedCurve2dFrame(
			const Handle(Geom2d_Curve)& original,
			const Handle(Geom2d_Curve)& copied,
			Standard_Integer depth = 0) {
			if (original.IsNull() && copied.IsNull()) return Standard_True;
			if (original.IsNull() || copied.IsNull() || copied == original
				|| copied->DynamicType() != original->DynamicType()
				|| depth > 8) {
				return Standard_False;
			}
			if (!Handle(Geom2d_Line)::DownCast(original).IsNull()) {
				const Handle(Geom2d_Line) line = Handle(Geom2d_Line)::DownCast(original);
				Handle(Geom2d_Line)::DownCast(copied)->SetPosition(line->Position());
			} else if (!Handle(Geom2d_Conic)::DownCast(original).IsNull()) {
				const Handle(Geom2d_Conic) conic = Handle(Geom2d_Conic)::DownCast(original);
				Handle(Geom2d_Conic)::DownCast(copied)->SetAxis(conic->Position());
			} else if (!Handle(Geom2d_TrimmedCurve)::DownCast(original).IsNull()) {
				const Handle(Geom2d_TrimmedCurve) trimmed = Handle(Geom2d_TrimmedCurve)::DownCast(original);
				return RestoreDetachedCurve2dFrame(
					trimmed->BasisCurve(),
					Handle(Geom2d_TrimmedCurve)::DownCast(copied)->BasisCurve(),
					depth + 1);
			} else if (!Handle(Geom2d_OffsetCurve)::DownCast(original).IsNull()) {
				const Handle(Geom2d_OffsetCurve) offset = Handle(Geom2d_OffsetCurve)::DownCast(original);
				return RestoreDetachedCurve2dFrame(
					offset->BasisCurve(),
					Handle(Geom2d_OffsetCurve)::DownCast(copied)->BasisCurve(),
					depth + 1);
			}
			return Standard_True;
		}

		Standard_Boolean RestoreDetachedSurfaceFrame(
			const Handle(Geom_Surface)& original,
			const Handle(Geom_Surface)& copied,
			Standard_Integer depth = 0) {
			if (original.IsNull() && copied.IsNull()) return Standard_True;
			if (original.IsNull() || copied.IsNull() || copied == original
				|| copied->DynamicType() != original->DynamicType()
				|| depth > 8) {
				return Standard_False;
			}
			if (!Handle(Geom_ElementarySurface)::DownCast(original).IsNull()) {
				const Handle(Geom_ElementarySurface) elementary = Handle(Geom_ElementarySurface)::DownCast(original);
				Handle(Geom_ElementarySurface)::DownCast(copied)
					->SetPosition(elementary->Position());
			} else if (!Handle(Geom_RectangularTrimmedSurface)::DownCast(original).IsNull()) {
				const Handle(Geom_RectangularTrimmedSurface) trimmed = Handle(Geom_RectangularTrimmedSurface)::DownCast(original);
				return RestoreDetachedSurfaceFrame(
					trimmed->BasisSurface(),
					Handle(Geom_RectangularTrimmedSurface)::DownCast(copied)
						->BasisSurface(),
					depth + 1);
			} else if (!Handle(Geom_OffsetSurface)::DownCast(original).IsNull()) {
				const Handle(Geom_OffsetSurface) offset = Handle(Geom_OffsetSurface)::DownCast(original);
				return RestoreDetachedSurfaceFrame(
					offset->BasisSurface(),
					Handle(Geom_OffsetSurface)::DownCast(copied)->BasisSurface(),
					depth + 1);
			} else if (!Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(original).IsNull()) {
				const Handle(Geom_SurfaceOfLinearExtrusion) extrusion = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(original);
				const Handle(Geom_SurfaceOfLinearExtrusion) copiedExtrusion =
					Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(copied);
				copiedExtrusion->SetDirection(extrusion->Direction());
				return RestoreDetachedCurveFrame(
					extrusion->BasisCurve(), copiedExtrusion->BasisCurve(),
					depth + 1);
			} else if (!Handle(Geom_SurfaceOfRevolution)::DownCast(original).IsNull()) {
				const Handle(Geom_SurfaceOfRevolution) revolution = Handle(Geom_SurfaceOfRevolution)::DownCast(original);
				const Handle(Geom_SurfaceOfRevolution) copiedRevolution =
					Handle(Geom_SurfaceOfRevolution)::DownCast(copied);
				copiedRevolution->SetAxis(revolution->Axis());
				return RestoreDetachedCurveFrame(
					revolution->BasisCurve(), copiedRevolution->BasisCurve(),
					depth + 1);
			}
			return Standard_True;
		}

		// Debug evidence only: names the V3 section where the detached copy first
		// differs from the source (71 locations, 72 2D curves, 73 3D curves,
		// 74 polygons, 75 surfaces, 76 triangulations, 77 shapes, 78 length;
		// 72x/73x/75x add the type number of the record that differs).
		Standard_Integer ExtrusionCommitmentMismatchStage(
			const ExtrusionGeometryBuffer& source,
			const ExtrusionGeometryBuffer& working) {
			const std::size_t length = std::min(source.size(), working.size());
			std::size_t mismatch = 0;
			while (mismatch < length
				&& source.data()[mismatch] == working.data()[mismatch]) {
				++mismatch;
			}
			if (mismatch == length) {
				return 78;
			}
			const std::string prefix(source.data(), mismatch);
			const char* names[] = {
				"\nLocations", "\nCurve2ds", "\nCurves", "\nPolygon", "\nSurfaces",
				"\nTriangulations", "\nTShapes"};
			Standard_Integer stage = 77;
			std::size_t best = std::string::npos;
			for (Standard_Integer index = 0; index < 7; ++index) {
				const std::size_t at = prefix.rfind(names[index]);
				if (at != std::string::npos
					&& (best == std::string::npos || at > best)) {
					best = at;
					stage = 71 + index;
				}
			}
			// In the 2D curve, 3D curve and surface tables each record starts
			// on its own line with its type number: report 7xx = section, type.
			if (stage == 72 || stage == 73 || stage == 75) {
				const std::size_t lineStart = prefix.rfind('\n');
				if (lineStart != std::string::npos && lineStart + 1 < source.size()) {
					const char type = source.data()[lineStart + 1];
					if (type >= '1' && type <= '9') {
						stage = stage * 10 + (type - '0');
					}
				}
			}
			return stage;
		}

		Standard_Boolean DetachExtrusionSource(
			const TopoDS_Shape& source,
			const TopoDS_Face& selectedFace,
			TopoDS_Shape& workingSource,
			TopoDS_Face& workingFace,
			Standard_Integer& failureStage) {
			workingSource.Nullify();
			workingFace.Nullify();
			try {
				OCC_CATCH_SIGNALS
				Standard_Size sourceCount = 0;
				Standard_Size sourceSolidCount = 0;
				if (!CountBoundedTopology(
						source,
						kMaximumExtrusionSourceSubshapes,
						sourceCount,
						sourceSolidCount)) {
					failureStage = 11;
					return Standard_False;
				}
				TopTools_IndexedMapOfShape sourceFaces;
				TopExp::MapShapes(source, TopAbs_FACE, sourceFaces);
				Standard_Integer selectedFaceIndex = 0;
				for (Standard_Integer index = 1;
					 index <= sourceFaces.Extent(); ++index) {
					if (!sourceFaces.FindKey(index).IsEqual(selectedFace)) {
						continue;
					}
					if (selectedFaceIndex != 0) {
						failureStage = 12;
						return Standard_False;
					}
					selectedFaceIndex = index;
				}
				if (selectedFaceIndex == 0) {
					failureStage = 12;
					return Standard_False;
				}

				ExtrusionGeometryBuffer transfer;
				std::ostream writer(&transfer);
				writer.imbue(std::locale::classic());
				BinTools::Write(
					source,
					writer,
					Standard_False,
					Standard_False,
					BinTools_FormatVersion_VERSION_4);
				if (!writer.good() || transfer.size() == 0
					|| transfer.size()
						>= kMaximumExtrusionWorkingShapeBytes) {
					failureStage = 61;
					return Standard_False;
				}
				transfer.prepareToRead();
				std::istream reader(&transfer);
				reader.imbue(std::locale::classic());
				BinTools::Read(workingSource, reader);
				if (!reader.good() || workingSource.IsNull()
					|| workingSource.IsSame(source)) {
					workingSource.Nullify();
					failureStage = 62;
					return Standard_False;
				}

				Standard_Size workingCount = 0;
				Standard_Size workingSolidCount = 0;
				if (!CountBoundedTopology(
						workingSource,
						kMaximumExtrusionSourceSubshapes,
						workingCount,
						workingSolidCount)
					|| workingCount != sourceCount
					|| workingSolidCount != sourceSolidCount) {
					workingSource.Nullify();
					failureStage = 63;
					return Standard_False;
				}
				TopTools_IndexedMapOfShape workingFaces;
				TopExp::MapShapes(
					workingSource, TopAbs_FACE, workingFaces);
				if (workingFaces.Extent() != sourceFaces.Extent()
					|| selectedFaceIndex > workingFaces.Extent()) {
					workingSource.Nullify();
					failureStage = 12;
					return Standard_False;
				}
				workingFace = TopoDS::Face(
					workingFaces.FindKey(selectedFaceIndex));
				if (workingFace.IsNull() || workingFace.IsSame(selectedFace)
					|| workingFace.Orientation()
						!= selectedFace.Orientation()) {
					workingSource.Nullify();
					workingFace.Nullify();
					failureStage = 12;
					return Standard_False;
				}

                // BinTools reconstructs a conic's gp_Ax2 from its directions;
                // that can change signed zeros before any modeling runs.
                // Preserve the frame by value on the detached curve only.
                // The complete raw V3 comparison below still proves the copy.
                // Both maps are bounded by the source/working census above.
                TopTools_IndexedMapOfShape sourceEdges, workingEdges;
                TopExp::MapShapes(source, TopAbs_EDGE, sourceEdges);
                TopExp::MapShapes(workingSource, TopAbs_EDGE, workingEdges);
                if (sourceEdges.Extent() != workingEdges.Extent()) {
                    workingSource.Nullify();
                    workingFace.Nullify();
                    failureStage = 64;
                    return Standard_False;
                }
                for (Standard_Integer index = 1; index <= sourceEdges.Extent(); ++index) {
                    TopLoc_Location sourceLocation, workingLocation;
                    Standard_Real first = 0, last = 0;
                    const auto original = Handle(Geom_Conic)::DownCast(
                        BRep_Tool::Curve(TopoDS::Edge(sourceEdges(index)), sourceLocation, first, last));
                    if (original.IsNull()) continue;
                    const auto copied = Handle(Geom_Conic)::DownCast(
                        BRep_Tool::Curve(TopoDS::Edge(workingEdges(index)), workingLocation, first, last));
                    if (copied.IsNull() || copied == original
                        || copied->DynamicType() != original->DynamicType()) {
                        workingSource.Nullify();
                        workingFace.Nullify();
                        failureStage = 65;
                        return Standard_False;
                    }
                    copied->SetPosition(original->Position());
                }

                // BinTools reconstructs elementary surface gp_Ax3 frames in
                // the same way. A scaled, positioned cylinder followed by a
                // Boolean cut exposes signed-zero differences on its annular
                // plane/cylinder faces even after every conic edge is exact.
                // Restore only the detached surface frames by value; the raw
                // V3 comparison below remains the authority for every byte.
                for (Standard_Integer index = 1; index <= sourceFaces.Extent(); ++index) {
                    TopLoc_Location sourceLocation, workingLocation;
                    const auto original = Handle(Geom_ElementarySurface)::DownCast(
                        BRep_Tool::Surface(
                            TopoDS::Face(sourceFaces(index)), sourceLocation));
                    if (original.IsNull()) continue;
                    const auto copied = Handle(Geom_ElementarySurface)::DownCast(
                        BRep_Tool::Surface(
                            TopoDS::Face(workingFaces(index)), workingLocation));
                    if (copied.IsNull() || copied == original
                        || copied->DynamicType() != original->DynamicType()) {
                        workingSource.Nullify();
                        workingFace.Nullify();
                        failureStage = 66;
                        return Standard_False;
                    }
                    copied->SetPosition(original->Position());
                }

                // A flat Bevel leaves slanted straight edges. BinTools rebuilds a
                // line's gp_Dir (3D) and every pcurve's gp_Dir2d / gp_Ax22d from
                // stored components and re-normalises them, which can change the
                // last bit (flat-bevelled box, 20 Nov: Push-pull refused here).
                // Restore 3D lines and the 2D lines/conics on each face by value,
                // pairing faces by index and edges by the identical traversal
                // order of the mirrored topology. Bounded by the census above;
                // the raw V3 comparison below still proves every byte.
                for (Standard_Integer index = 1; index <= sourceEdges.Extent(); ++index) {
                    TopLoc_Location sourceLocation, workingLocation;
                    Standard_Real first = 0, last = 0;
                    const Handle(Geom_Curve) original =
                        BRep_Tool::Curve(TopoDS::Edge(sourceEdges(index)), sourceLocation, first, last);
                    if (original.IsNull()) continue;
                    const Handle(Geom_Curve) copied =
                        BRep_Tool::Curve(TopoDS::Edge(workingEdges(index)), workingLocation, first, last);
                    if (!RestoreDetachedCurveFrame(original, copied)) {
                        workingSource.Nullify();
                        workingFace.Nullify();
                        failureStage = 67;
                        return Standard_False;
                    }
                }
                for (Standard_Integer index = 1; index <= sourceFaces.Extent(); ++index) {
                    TopLoc_Location sourceLocation, workingLocation;
                    const Handle(Geom_Surface) original = BRep_Tool::Surface(
                        TopoDS::Face(sourceFaces(index)), sourceLocation);
                    if (original.IsNull()) continue;
                    if (!RestoreDetachedSurfaceFrame(original, BRep_Tool::Surface(
                            TopoDS::Face(workingFaces(index)), workingLocation))) {
                        workingSource.Nullify();
                        workingFace.Nullify();
                        failureStage = 66;
                        return Standard_False;
                    }
                }
                for (Standard_Integer index = 1; index <= sourceFaces.Extent(); ++index) {
                    const TopoDS_Face& sourceFace = TopoDS::Face(sourceFaces(index));
                    const TopoDS_Face& detachedFace = TopoDS::Face(workingFaces(index));
                    TopExp_Explorer sourceEdge(sourceFace, TopAbs_EDGE);
                    TopExp_Explorer workingEdge(detachedFace, TopAbs_EDGE);
                    for (; sourceEdge.More() && workingEdge.More();
                         sourceEdge.Next(), workingEdge.Next()) {
                        const TopoDS_Edge& sourceFaceEdge = TopoDS::Edge(sourceEdge.Current());
                        const TopoDS_Edge& workingFaceEdge = TopoDS::Edge(workingEdge.Current());
                        if (sourceFaceEdge.Orientation() != workingFaceEdge.Orientation()) {
                            workingSource.Nullify();
                            workingFace.Nullify();
                            failureStage = 68;
                            return Standard_False;
                        }
                        Standard_Real first = 0, last = 0;
                        Standard_Boolean sourceStored = Standard_False;
                        Standard_Boolean workingStored = Standard_False;
                        const Handle(Geom2d_Curve) original = BRep_Tool::CurveOnSurface(
                            sourceFaceEdge, sourceFace, first, last, &sourceStored);
                        if (original.IsNull() || !sourceStored) continue;
                        const Handle(Geom2d_Curve) copied = BRep_Tool::CurveOnSurface(
                            workingFaceEdge, detachedFace, first, last, &workingStored);
                        if (!workingStored
                            || !RestoreDetachedCurve2dFrame(original, copied)) {
                            workingSource.Nullify();
                            workingFace.Nullify();
                            failureStage = 69;
                            return Standard_False;
                        }
                    }
                    if (sourceEdge.More() || workingEdge.More()) {
                        workingSource.Nullify();
                        workingFace.Nullify();
                        failureStage = 70;
                        return Standard_False;
                    }
                }

				ExtrusionGeometryBuffer sourceCommitment;
				ExtrusionGeometryBuffer workingCommitment;
				if (!WriteExtrusionGeometryCommitment(
						source, sourceCommitment)
					|| !WriteExtrusionGeometryCommitment(
						workingSource, workingCommitment)
					|| sourceCommitment.size()
						!= workingCommitment.size()
					|| !std::equal(
						sourceCommitment.data(),
						sourceCommitment.data()
							+ sourceCommitment.size(),
						workingCommitment.data())) {
					// A flat Bevel leaves slanted straight edges whose directions
					// BinTools re-normalises, so the binary copy above can differ
					// in the last bit (flat-bevelled box, 20 Nov: Push-pull refused
					// at this stage). Then a geometry copy (BRepBuilderAPI_Copy
					// duplicates every curve and surface by value) is tried; it is
					// taken only if it passes the same byte-for-byte proof.
					{
						TopoDS_Shape copied;
						{
							BRepBuilderAPI_Copy copier(
								source, Standard_True, Standard_False);
							copied = copier.Shape();
						}
						Standard_Size copiedCount = 0;
						Standard_Size copiedSolidCount = 0;
						TopTools_IndexedMapOfShape copiedFaces;
						if (!copied.IsNull()) {
							TopExp::MapShapes(copied, TopAbs_FACE, copiedFaces);
						}
						ExtrusionGeometryBuffer copiedCommitment;
						if (!copied.IsNull() && !copied.IsSame(source)
							&& CountBoundedTopology(copied,
								kMaximumExtrusionSourceSubshapes,
								copiedCount, copiedSolidCount)
							&& copiedCount == sourceCount
							&& copiedSolidCount == sourceSolidCount
							&& copiedFaces.Extent() == sourceFaces.Extent()
							&& WriteExtrusionGeometryCommitment(
								copied, copiedCommitment)
							&& copiedCommitment.size() == sourceCommitment.size()
							&& std::equal(
								sourceCommitment.data(),
								sourceCommitment.data()
									+ sourceCommitment.size(),
								copiedCommitment.data())) {
							const TopoDS_Face copiedFace = TopoDS::Face(
								copiedFaces.FindKey(selectedFaceIndex));
							if (!copiedFace.IsNull()
								&& !copiedFace.IsSame(selectedFace)
								&& copiedFace.Orientation()
									== selectedFace.Orientation()) {
								workingSource = copied;
								workingFace = copiedFace;
								return Standard_True;
							}
						}
					}
#if DEBUG
                    const auto length = std::min(sourceCommitment.size(), workingCommitment.size());
                    std::size_t mismatch = 0;
                    while (mismatch < length && sourceCommitment.data()[mismatch] == workingCommitment.data()[mismatch]) ++mismatch;
                    const auto start = mismatch > 20 ? mismatch - 20 : 0;
                    char original[81] = {}, detached[81] = {};
                    for (std::size_t index = 0; index < 80; ++index) {
                        if (start + index < sourceCommitment.size()) {
                            const char value = sourceCommitment.data()[start + index];
                            original[index] = value == '\n' ? '|' : value;
                        }
                        if (start + index < workingCommitment.size()) {
                            const char value = workingCommitment.data()[start + index];
                            detached[index] = value == '\n' ? '|' : value;
                        }
                    }
                    const std::string prefix(sourceCommitment.data(), mismatch);
                    const auto curves = prefix.rfind("Curves ");
                    const auto surfaces = prefix.rfind("Surfaces ");
                    const char* section = surfaces != std::string::npos && (curves == std::string::npos || surfaces > curves) ? "surfaces" : "curves";
                    fprintf(stderr, "BASE_DETACH section=%s source=%zu working=%zu first=%zu source=[%s] working=[%s]\n",
                        section, sourceCommitment.size(), workingCommitment.size(), mismatch, original, detached);
#endif
					workingSource.Nullify();
					workingFace.Nullify();
					failureStage = ExtrusionCommitmentMismatchStage(
						sourceCommitment, workingCommitment);
					return Standard_False;
				}
				return Standard_True;
			} catch (...) {
				workingSource.Nullify();
				workingFace.Nullify();
				failureStage = 79;
				return Standard_False;
			}
		}

		Standard_Boolean StraightFaceEdgeDirection(
			const TopoDS_Edge& edge, gp_Dir& direction) noexcept {
			try {
				const BRepAdaptor_Curve curve(edge);
				if (curve.GetType() == GeomAbs_Line) {
					direction = curve.Line().Direction();
					return Standard_True;
				}
				// Dimension edits turn lines into splines too. Prove the entire
				// bounded control polygon is straight, including trimmed edges.
				if (curve.GetType() != GeomAbs_BSplineCurve
					|| curve.NbPoles() < 2 || curve.NbPoles() > 64)
					return Standard_False;
				const gp_Pnt first = curve.Value(curve.FirstParameter());
				const gp_Pnt last = curve.Value(curve.LastParameter());
				if (first.Distance(last) <= Precision::Confusion())
					return Standard_False;
				const gp_Lin line(first, gp_Dir(gp_Vec(first, last)));
				const Handle(Geom_BSplineCurve) spline = curve.BSpline();
				if (spline.IsNull()) return Standard_False;
				for (Standard_Integer i = 1; i <= spline->NbPoles(); ++i) {
					const Standard_Real weight = spline->Weight(i);
					const Standard_Real distance = line.Distance(spline->Pole(i));
					if (!std::isfinite(weight) || weight <= 0.0
						|| !std::isfinite(distance) || distance > Precision::Confusion())
						return Standard_False;
				}
				direction = line.Direction();
				return Standard_True;
			} catch (...) {
				return Standard_False;
			}
		}

		//! Straight, non-degenerate boundary edges of a face, deduplicated, in
		//! explorer order. A copy made by BRepBuilderAPI_Copy keeps this order.
		std::vector<TopoDS_Edge> StraightFaceEdges(const TopoDS_Face& face) {
			std::vector<TopoDS_Edge> result;
			TopTools_IndexedMapOfShape seen;
			for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
				const TopoDS_Edge& edge = TopoDS::Edge(it.Current());
				if (seen.Contains(edge) || BRep_Tool::Degenerated(edge)) {
					continue;
				}
				seen.Add(edge);
				gp_Dir direction;
				if (StraightFaceEdgeDirection(edge, direction)) {
					result.push_back(edge);
				}
			}
			return result;
		}

		gp_Pnt FaceCentroid(const TopoDS_Face& face) {
			GProp_GProps properties;
			BRepGProp::SurfaceProperties(face, properties);
			return properties.CentreOfMass();
		}

		//! What Split measures its line from: a point, and the direction the
		//! line runs in.
		struct SplitReference {
			gp_Pnt middle;
			gp_Dir along;
			Standard_Real length = 0.0;
		};

		//! The sides a flat face can be split from, in a fixed order. A face
		//! with straight edges: those edges, as before (same order, same
		//! indices). A face with none (K10: the round cap of a switch, a
		//! cylinder's end): the four sides of the tightest box around the face
		//! that is square to the part's own axes, so that "From the left edge,
		//! 6 mm" on a 12 mm cap cuts it in half. The order and the box depend
		//! only on the face's geometry, so the preview's detached copy and the
		//! menu agree on every index.
		std::vector<SplitReference> FaceSplitReferences(const TopoDS_Face& face) {
			std::vector<SplitReference> result;
			for (const TopoDS_Edge& edge : StraightFaceEdges(face)) {
				SplitReference reference;
				if (!StraightFaceEdgeDirection(edge, reference.along)) {
					continue;
				}
				const BRepAdaptor_Curve curve(edge);
				reference.middle = curve.Value(
					0.5 * (curve.FirstParameter() + curve.LastParameter()));
				GProp_GProps length;
				BRepGProp::LinearProperties(edge, length);
				reference.length = length.Mass();
				result.push_back(reference);
			}
			if (!result.empty()) {
				return result;
			}
			gp_Pln plane;
			if (!TryFaceOperationPlane(face, plane)) {
				return result;
			}
			const gp_Vec normal(plane.Axis().Direction());
			// The part's axis that lies flattest in the face, then the next.
			const Standard_Real lean[3] = {
				std::abs(normal.X()), std::abs(normal.Y()), std::abs(normal.Z())};
			int order[3] = {0, 1, 2};
			std::stable_sort(order, order + 3, [&](const int a, const int b) {
				return lean[a] < lean[b];
			});
			const auto axis = [](const int k) {
				return gp_Vec(k == 0 ? 1.0 : 0.0, k == 1 ? 1.0 : 0.0, k == 2 ? 1.0 : 0.0);
			};
			gp_Vec across = axis(order[0]) - normal * axis(order[0]).Dot(normal);
			if (across.Magnitude() <= Precision::Confusion()) {
				return result;
			}
			across.Normalize();
			gp_Vec up = normal.Crossed(across);
			if (up.Dot(axis(order[1])) < 0.0) {
				up.Reverse();
			}
			// The face seen in its own frame: X across, Y up, Z out of the plane.
			gp_Trsf toFrame;
			toFrame.SetTransformation(gp_Ax3(
				plane.Location(), gp_Dir(across.Crossed(up)), gp_Dir(across)));
			Bnd_Box box;
			BRepBndLib::AddOptimal(
				face.Moved(TopLoc_Location(toFrame)), box,
				Standard_False, Standard_False);
			if (box.IsVoid() || box.IsOpen()) {
				return result;
			}
			Standard_Real x0, y0, z0, x1, y1, z1;
			box.Get(x0, y0, z0, x1, y1, z1);
			if (!(x1 - x0 > Precision::Confusion())
				|| !(y1 - y0 > Precision::Confusion())) {
				return result;
			}
			const gp_Trsf fromFrame = toFrame.Inverted();
			const auto side = [&](const Standard_Real x, const Standard_Real y,
								  const gp_Vec& along, const Standard_Real length) {
				SplitReference reference;
				reference.middle = gp_Pnt(x, y, 0.0).Transformed(fromFrame);
				reference.along = gp_Dir(along);
				reference.length = length;
				result.push_back(reference);
			};
			side(x0, 0.5 * (y0 + y1), up, y1 - y0);
			side(x1, 0.5 * (y0 + y1), up, y1 - y0);
			side(0.5 * (x0 + x1), y0, across, x1 - x0);
			side(0.5 * (x0 + x1), y1, across, x1 - x0);
			return result;
		}

		//! Split one planar face of a solid by a straight line parallel to one
		//! of its sides (FaceSplitReferences), `offset` model units inside the
		//! face. The result is the same solid with one more face; the volume
		//! is unchanged.
		Standard_Boolean BuildFaceSplitCandidate(
			const TopoDS_Shape& source,
			const TopoDS_Face& face,
			const Standard_Integer edgeIndex,
			const Standard_Real offset,
			TopoDS_Shape& candidate,
			Standard_Size& candidateSubshapeCount,
			Standard_Size& candidateSolidCount,
			Standard_Integer& failureStage) {
			candidate.Nullify();
			candidateSubshapeCount = 0;
			candidateSolidCount = 0;
			failureStage = 0;
			if (source.IsNull() || face.IsNull() || edgeIndex < 0
				|| !std::isfinite(offset)
				|| offset <= Precision::Confusion()
				|| offset > kMaximumExtrusionDistance) {
				failureStage = 21;
				return Standard_False;
			}
			try {
				OCC_CATCH_SIGNALS
				TopoDS_Shape workingSource;
				TopoDS_Face workingFace;
				if (!DetachExtrusionSource(
						source, face, workingSource, workingFace,
						failureStage)) {
					return Standard_False;
				}
				gp_Pln plane;
				if (!TryFaceOperationPlane(workingFace, plane)) {
					failureStage = 22;
					return Standard_False;
				}
				const std::vector<SplitReference> references =
					FaceSplitReferences(workingFace);
				if (static_cast<std::size_t>(edgeIndex) >= references.size()) {
					failureStage = 23;
					return Standard_False;
				}
				const gp_Dir along = references[edgeIndex].along;
				const gp_Pnt middle = references[edgeIndex].middle;
				gp_Vec inward = gp_Vec(plane.Axis().Direction())
					.Crossed(gp_Vec(along));
				if (inward.Magnitude() <= Precision::Confusion()) {
					failureStage = 24;
					return Standard_False;
				}
				inward.Normalize();
				if (gp_Vec(middle, FaceCentroid(workingFace)).Dot(inward) < 0.0) {
					inward.Reverse();
				}
				const gp_Pnt origin = middle.Translated(inward * offset);
				BRepAlgoAPI_Section section(
					workingFace, gp_Pln(origin, gp_Dir(inward)), Standard_False);
				section.ComputePCurveOn1(Standard_True);
				section.Approximation(Standard_False);
				section.Build();
				if (!section.IsDone() || section.Shape().IsNull()) {
					failureStage = 25;
					return Standard_False;
				}
				BRepFeat_SplitShape splitter(workingSource);
				Standard_Integer sectionEdges = 0;
				for (TopExp_Explorer it(section.Shape(), TopAbs_EDGE);
					 it.More(); it.Next()) {
					splitter.Add(TopoDS::Edge(it.Current()), workingFace);
					++sectionEdges;
				}
				if (sectionEdges == 0) {
					// The line misses the face: the offset is too large.
					failureStage = 26;
					return Standard_False;
				}
				splitter.Build();
				if (!splitter.IsDone() || splitter.Shape().IsNull()) {
					failureStage = 27;
					return Standard_False;
				}
				TopoDS_Shape raw = splitter.Shape();
				if (raw.ShapeType() == TopAbs_COMPOUND
					|| raw.ShapeType() == TopAbs_COMPSOLID) {
					Standard_Integer solids = 0;
					for (TopExp_Explorer it(raw, TopAbs_SOLID); it.More(); it.Next()) {
						if (++solids == 1) {
							candidate = it.Current();
						}
					}
					if (solids != 1) {
						candidate.Nullify();
						failureStage = 28;
						return Standard_False;
					}
				} else if (raw.ShapeType() == TopAbs_SOLID) {
					candidate = raw;
				} else {
					failureStage = 28;
					return Standard_False;
				}
				TopTools_IndexedMapOfShape before, after;
				TopExp::MapShapes(workingSource, TopAbs_FACE, before);
				TopExp::MapShapes(candidate, TopAbs_FACE, after);
				if (after.Extent() <= before.Extent()) {
					// The line lies on the boundary: nothing was split.
					candidate.Nullify();
					failureStage = 29;
					return Standard_False;
				}
				if (!CountBoundedTopology(
						candidate,
						kMaximumExtrusionSourceSubshapes,
						candidateSubshapeCount,
						candidateSolidCount)
					|| candidateSolidCount != 1) {
					candidate.Nullify();
					failureStage = 30;
					return Standard_False;
				}
				const BRepCheck_Analyzer topologyOnly(candidate, Standard_False);
				if (!topologyOnly.IsValid()) {
					candidate.Nullify();
					failureStage = 31;
					return Standard_False;
				}
				return Standard_True;
			} catch (...) {
				candidate.Nullify();
				candidateSubshapeCount = 0;
				candidateSolidCount = 0;
				failureStage = 32;
				return Standard_False;
			}
		}

		// Slanted plane frames are settled for the file in PlaneFrameSettle.hpp
		// (shared with the flat Bevel).
		using plane_frames::SettlePlaneFramesForFile;

		// A face can hold a lone point as well as its outlines: where a ball only
		// touches a flat face, the cut leaves the ball's pole as such a point on the
		// curved face. The document stores no point directly under a face, so a pull
		// of a part like that was refused at Apply (cube minus sphere notch, CTO
		// 12 Dec, C4). Leave those points out the way Join and Subtract already do
		// (DropLooseBooleanPieces): rebuild only the faces, shells and solids above
		// them, each built FORWARD at the origin and then given back its own
		// orientation and placement.
		TopoDS_Shape WithoutPointsOnFaces(
			const TopoDS_Shape& shape, Standard_Integer& dropped) {
			if (shape.IsNull() || shape.ShapeType() > TopAbs_FACE) return shape;
			const Standard_Boolean isFace = shape.ShapeType() == TopAbs_FACE;
			Standard_Boolean changed = Standard_False;
			std::vector<TopoDS_Shape> kept;
			for (TopoDS_Iterator child(shape, Standard_False, Standard_False);
				child.More(); child.Next()) {
				const TopoDS_Shape& value = child.Value();
				if (isFace && value.ShapeType() == TopAbs_VERTEX) {
					++dropped;
					changed = Standard_True;
					continue;
				}
				const TopoDS_Shape made = isFace
					? value : WithoutPointsOnFaces(value, dropped);
				if (!made.IsEqual(value)) changed = Standard_True;
				kept.push_back(made);
			}
			if (!changed) return shape;
			TopoDS_Shape copy = shape.EmptyCopied();
			copy.Orientation(TopAbs_FORWARD);
			copy.Location(TopLoc_Location());
			BRep_Builder builder;
			for (const TopoDS_Shape& value : kept) builder.Add(copy, value);
			copy.Closed(shape.Closed());
			copy.Orientable(shape.Orientable());
			copy.Location(shape.Location());
			copy.Orientation(shape.Orientation());
			return copy;
		}

		// The cleaned shape is used only when it is still one valid solid of the
		// same volume; otherwise the original goes on and is judged as before.
		TopoDS_Shape WithoutLoosePointsOnFaces(const TopoDS_Shape& shape) noexcept {
			try {
				OCC_CATCH_SIGNALS
				Standard_Integer dropped = 0;
				const TopoDS_Shape cleaned = WithoutPointsOnFaces(shape, dropped);
				if (dropped == 0 || cleaned.IsNull()) return shape;
				Standard_Integer solids = 0;
				for (TopExp_Explorer solid(cleaned, TopAbs_SOLID); solid.More();
					solid.Next()) {
					++solids;
				}
				GProp_GProps before;
				GProp_GProps after;
				BRepGProp::VolumeProperties(shape, before);
				BRepGProp::VolumeProperties(cleaned, after);
				const Standard_Real scale =
					std::max(1.0, std::abs(before.Mass()));
				if (solids != 1
					|| std::abs(after.Mass() - before.Mass()) > 1.0e-6 * scale
					|| !BRepCheck_Analyzer(cleaned, Standard_True).IsValid()) {
					return shape;
				}
				return cleaned;
			} catch (...) {
				return shape;
			}
		}

		// The saved file holds shapes in the binary format, and a few values come
		// back from it changed only in sign (a -0 direction component reads as 0),
		// which changes a face's fingerprint after a reopen. Keep the result exactly
		// as the file will: round trip until the bytes no longer change.
		// A slanted face (flat Bevel) can need more than three round trips before
		// its frames stop moving; allow eight. When the bytes never settle, `why`
		// names it for the debug state: 3000 + the V3 section/type where the last
		// two passes differ (7x/7xx as in ExtrusionCommitmentMismatchStage), 4000 +
		// the same when the passes repeat an earlier state (a cycle: no fixed
		// point), 3001 read gave nothing, 3002 write failed, 3003 exception.
		Standard_Boolean FileStableResult(
			TopoDS_Shape& shape, Standard_Integer& why) noexcept {
			why = 0;
			try {
				std::string currentBytes;
				{
					std::ostringstream writer;
					BinTools::Write(shape, writer);
					if (!writer.good()) { why = 3002; return Standard_False; }
					currentBytes = writer.str();
				}
				std::vector<std::string> seen{currentBytes};
				TopoDS_Shape previous = shape;
				Standard_Boolean settled = Standard_False;
				for (int pass = 0; pass < 8; ++pass) {
					std::istringstream reader(currentBytes);
					TopoDS_Shape back;
					BinTools::Read(back, reader);
					if (back.IsNull()) { why = 3001; return Standard_False; }
					std::ostringstream writer;
					BinTools::Write(back, writer);
					if (!writer.good()) { why = 3002; return Standard_False; }
					previous = shape;
					shape = back;
					if (writer.str() == currentBytes) return Standard_True;
					currentBytes = writer.str();
					if (std::find(seen.begin(), seen.end(), currentBytes) != seen.end()) {
						// A cycle: settle the flipping plane frames once, start over.
						if (!settled) {
							settled = Standard_True;
							// Planes and (M12-3) circle and ellipse frames.
							if (SettlePlaneFramesForFile(shape)
									+ plane_frames::SettleConicFramesForFile(shape) == 0) {
								std::ostringstream again;
								BinTools::Write(shape, again);
								if (!again.good()) { why = 3002; return Standard_False; }
								currentBytes = again.str();
								seen.assign(1, currentBytes);
								pass = -1;
								continue;
							}
						}
						why = 4000;
						break;
					}
					seen.push_back(currentBytes);
				}
				if (why == 0) why = 3000;
				ExtrusionGeometryBuffer before, after;
				if (WriteExtrusionGeometryCommitment(previous, before)
					&& WriteExtrusionGeometryCommitment(shape, after)) {
					why += ExtrusionCommitmentMismatchStage(before, after);
				}
				return Standard_False;
			} catch (...) {
				why = 3003;
				return Standard_False;
			}
		}

		Standard_Boolean BuildExtrusionCandidate(
			const TopoDS_Shape& source,
			const TopoDS_Face& face,
			const Standard_Real distance,
			TopoDS_Shape& candidate,
			Standard_Size& candidateSubshapeCount,
			Standard_Size& candidateSolidCount,
			Standard_Integer& failureStage,
			Standard_Integer& featureStatus,
			Standard_Integer& candidateShapeType,
			Standard_Size& rawDirectChildCount,
			Standard_Integer& rawDirectChildShapeType,
			Standard_Boolean& historyHasModified,
			Standard_Boolean& historyHasGenerated,
			Standard_Boolean& historyFaceDeleted) {
			candidate.Nullify();
			candidateSubshapeCount = 0;
			candidateSolidCount = 0;
			failureStage = 0;
			featureStatus = static_cast<Standard_Integer>(BRepFeat_OK);
			candidateShapeType = -1;
			rawDirectChildCount = 0;
			rawDirectChildShapeType = -1;
			historyHasModified = Standard_False;
			historyHasGenerated = Standard_False;
			historyFaceDeleted = Standard_False;
			const Standard_Real magnitude = std::abs(distance);
			if (source.IsNull() || face.IsNull()
				|| !std::isfinite(distance)
				|| magnitude <= Precision::Confusion()
				|| magnitude > kMaximumExtrusionDistance) {
				failureStage = 1;
				return Standard_False;
			}
			try {
				OCC_CATCH_SIGNALS
				TopoDS_Shape workingSource;
				TopoDS_Face workingFace;
				if (!DetachExtrusionSource(
						source,
						face,
						workingSource,
						workingFace,
						failureStage)) {
					return Standard_False;
				}
				gp_Pln plane;
				if (!TryFaceOperationPlane(workingFace, plane)
					|| (workingFace.Orientation() != TopAbs_FORWARD
						&& workingFace.Orientation() != TopAbs_REVERSED)) {
					failureStage = 2;
					return Standard_False;
				}
				gp_Dir outward = plane.Axis().Direction();
				if (workingFace.Orientation() == TopAbs_REVERSED) {
					outward.Reverse();
				}
				const Standard_Boolean isProtrusion = distance > 0.0;
				if (!isProtrusion) {
					outward.Reverse();
				}
				// BRepFeat's local prism refuses a face whose neighbours meet it at a
				// slant (the top of a box bevelled flat on every edge, 20 Nov: "a
				// tool that refuses" is a founder-priority fault). Only when it
				// refused, the same prism is built on its own and joined to the
				// solid (pull) or cut from it (push); the result must be one valid
				// solid that gained (pull) or lost (push) material, else it refuses.
				const auto booleanCandidate = [&]() -> Standard_Boolean {
					try {
						OCC_CATCH_SIGNALS
						const TopoDS_Face base = TopoDS::Face(
							workingFace.Oriented(TopAbs_FORWARD));
						BRepPrimAPI_MakePrism prism(
							base, gp_Vec(outward) * magnitude,
							Standard_True, Standard_True);
						if (!prism.IsDone() || prism.Shape().IsNull()) {
							return Standard_False;
						}
						TopoDS_Shape tool = prism.Shape();
						GProp_GProps toolProps;
						BRepGProp::VolumeProperties(tool, toolProps);
						if (!std::isfinite(toolProps.Mass())
							|| std::abs(toolProps.Mass()) <= Precision::Confusion()) {
							return Standard_False;
						}
						if (toolProps.Mass() < 0.0) {
							tool.Reverse();
						}
						TopoDS_Shape raw;
						if (isProtrusion) {
							BRepAlgoAPI_Fuse join(workingSource, tool);
							if (!join.IsDone() || join.HasErrors()) {
								return Standard_False;
							}
							raw = join.Shape();
						} else {
							BRepAlgoAPI_Cut cut(workingSource, tool);
							if (!cut.IsDone() || cut.HasErrors()) {
								return Standard_False;
							}
							raw = cut.Shape();
						}
						TopoDS_Shape solid;
						for (TopExp_Explorer each(raw, TopAbs_SOLID);
							 each.More(); each.Next()) {
							if (!solid.IsNull()) {
								return Standard_False;	// more than one solid
							}
							solid = each.Current();
						}
						Standard_Size count = 0;
						Standard_Size solids = 0;
						if (solid.IsNull()
							|| !CountBoundedTopology(solid,
								kMaximumExtrusionSourceSubshapes, count, solids)
							|| solids != 1
							|| !BRepCheck_Analyzer(solid, Standard_True).IsValid()) {
							return Standard_False;
						}
						GProp_GProps before;
						GProp_GProps after;
						BRepGProp::VolumeProperties(workingSource, before);
						BRepGProp::VolumeProperties(solid, after);
						const Standard_Real change = after.Mass() - before.Mass();
						if (!std::isfinite(change)
							|| (isProtrusion ? change : -change)
								<= Precision::Confusion()) {
							return Standard_False;	// nothing was added or taken
						}
						candidate = solid;
						candidateSubshapeCount = count;
						candidateSolidCount = solids;
						return Standard_True;
					} catch (...) {
						return Standard_False;
					}
				};
				const auto refusedByFeature =
					[&](const Standard_Integer stage) -> Standard_Boolean {
					failureStage = stage;
					candidate.Nullify();
					if (!booleanCandidate()) {
						candidate.Nullify();
						candidateSubshapeCount = 0;
						candidateSolidCount = 0;
						return Standard_False;
					}
					failureStage = 0;
					return Standard_True;
				};
				BRepFeat_MakePrism feature(
					workingSource,
					workingFace,
					workingFace,
					outward,
					isProtrusion ? 1 : 0,
					Standard_True);
				feature.Perform(magnitude);
				#ifdef DEBUG
				try {
					OCC_CATCH_SIGNALS
					featureStatus = static_cast<Standard_Integer>(
						feature.CurrentStatusError());
				} catch (...) {
					featureStatus = -1;
				}
				#endif
				if (!feature.IsDone()) {
					return refusedByFeature(3);
				}
				const TopoDS_Shape rawCandidate = feature.Shape();
				if (rawCandidate.IsNull()) {
					return refusedByFeature(4);
				}
				candidateShapeType = static_cast<Standard_Integer>(
					rawCandidate.ShapeType());
				Standard_Size rawSubshapeCount = 0;
				Standard_Size rawSolidCount = 0;
				if (!CountBoundedTopology(
						rawCandidate,
						kMaximumExtrusionSourceSubshapes,
						rawSubshapeCount,
						rawSolidCount)) {
					failureStage = 6;
					return Standard_False;
				}
				if (rawCandidate.ShapeType() == TopAbs_SOLID) {
					candidate = rawCandidate;
				} else if (rawCandidate.ShapeType() == TopAbs_COMPOUND
					|| rawCandidate.ShapeType() == TopAbs_COMPSOLID) {
					for (TopoDS_Iterator child(
							rawCandidate, Standard_True, Standard_True);
						 child.More(); child.Next()) {
						++rawDirectChildCount;
						if (rawDirectChildCount == 1) {
							rawDirectChildShapeType =
								static_cast<Standard_Integer>(
									child.Value().ShapeType());
							candidate = child.Value();
						}
						if (rawDirectChildCount > 1) {
							break;
						}
					}
					if (rawDirectChildCount != 1 || candidate.IsNull()
						|| candidate.ShapeType() != TopAbs_SOLID) {
						return refusedByFeature(5);
					}
				} else {
					return refusedByFeature(5);
				}
				if (!CountBoundedTopology(
						candidate,
						kMaximumExtrusionSourceSubshapes,
						candidateSubshapeCount,
						candidateSolidCount)) {
					failureStage = 6;
					return Standard_False;
				}
				if (candidateSolidCount != 1) {
					return refusedByFeature(7);
				}
				// BRepFeat_Form reuses one mutable scratch list for both history
				// accessors. Snapshot each answer before invoking the next one.
				historyHasModified =
					!feature.Modified(workingFace).IsEmpty();
				historyHasGenerated =
					!feature.Generated(workingFace).IsEmpty();
				historyFaceDeleted = feature.IsDeleted(workingFace);
				if (candidate.IsSame(workingSource)
					|| candidate.IsEqual(workingSource)
					|| (!historyHasModified && !historyHasGenerated
						&& !historyFaceDeleted)) {
					return refusedByFeature(8);
				}
				// A pulled face leaves each side as two faces in one plane (the old
				// side and the new strip above it); Bevel then failed on that seam
				// (phone stand 56, CTO 17 Nov 05:13). Merge only those seams: every
				// edge the source had away from the pulled face is kept, so a Split
				// line elsewhere stays where the user drew it. The merge is an extra:
				// it has its own catch, so if OCCT fails inside it the un-merged
				// solid is kept and the Push-pull still applies (Fable review K11).
				// OCCT's face merge looped for ever when two patches of one round
				// face met there (a box with one rounded upright corner, its top
				// pulled up: base 11 Dec). Every edge of a curved face is now kept
				// (PeriodicFaceEdgeGuard.hxx, C2 root cause 12 Dec), so the flat
				// sides still merge and a round face is never merged.
				if (isProtrusion) {
					try {
					OCC_CATCH_SIGNALS
					TopTools_IndexedMapOfShape faceEdges;
					TopExp::MapShapes(workingFace, TopAbs_EDGE, faceEdges);
					TopTools_IndexedMapOfShape sourceEdges;
					TopExp::MapShapes(workingSource, TopAbs_EDGE, sourceEdges);
					TopTools_MapOfShape keep;
					for (TopExp_Explorer edge(candidate, TopAbs_EDGE);
						 edge.More(); edge.Next()) {
						if (faceEdges.Contains(edge.Current())) {
							continue;
						}
						if (sourceEdges.Contains(edge.Current())) {
							keep.Add(edge.Current());
							continue;
						}
						// An edge the pull made is merged away only when it lies on the
						// pulled face's old border (a side meets its own new strip
						// there). The seam between two strips that rise from a Split
						// side stays, so each half keeps its own face and colour.
						const TopoDS_Edge& made = TopoDS::Edge(edge.Current());
						Standard_Real first = 0.0;
						Standard_Real last = 0.0;
						Handle(Geom_Curve) curve =
							BRep_Tool::Curve(made, first, last);
						if (curve.IsNull()) {
							keep.Add(made);
							continue;
						}
						const gp_Pnt middle = curve->Value((first + last) / 2.0);
						const Standard_Real reach = 10.0 * std::max(
							BRep_Tool::Tolerance(made), Precision::Confusion());
						Standard_Boolean onBorder = Standard_False;
						const TopoDS_Vertex probe =
							BRepBuilderAPI_MakeVertex(middle).Vertex();
						for (Standard_Integer index = 1;
							 index <= faceEdges.Extent() && !onBorder; ++index) {
							BRepExtrema_DistShapeShape distance(
								probe, faceEdges(index));
							onBorder = distance.IsDone()
								&& distance.Value() <= reach;
						}
						if (!onBorder) {
							keep.Add(made);
						}
					}
					ShapeUpgrade_UnifySameDomain unify(
						candidate, Standard_True, Standard_True, Standard_False);
					unify.AllowInternalEdges(Standard_False);
					unify.KeepShapes(keep);
					KeepPeriodicFaceEdges(unify, candidate);
					unify.Build();
					const TopoDS_Shape unified = unify.Shape();
					Standard_Size unifiedCount = 0;
					Standard_Size unifiedSolids = 0;
					if (!unified.IsNull()
						&& unified.ShapeType() == TopAbs_SOLID
						&& CountBoundedTopology(unified,
							kMaximumExtrusionSourceSubshapes,
							unifiedCount, unifiedSolids)
						&& unifiedSolids == 1
						&& BRepCheck_Analyzer(unified, Standard_True).IsValid()) {
						candidate = unified;
						candidateSubshapeCount = unifiedCount;
						candidateSolidCount = unifiedSolids;
					}
					} catch (...) {
						// candidate is still the checked, un-merged solid.
					}
				}
				// The OCCT contract explicitly defines GeomControls=false as a
				// topological-only check. It runs only after the candidate is bounded.
				const BRepCheck_Analyzer topologyOnly(
					candidate, Standard_False);
				if (!topologyOnly.IsValid()) {
					failureStage = 9;
					return Standard_False;
				}
				return Standard_True;
			} catch (...) {
				candidate.Nullify();
				candidateSubshapeCount = 0;
				candidateSolidCount = 0;
				failureStage = 10;
				return Standard_False;
			}
		}

			bool CanExportCommittedDocument(
				const Handle(OcctDocument)& document,
				const std::string& filename,
				const OcctGeometryExportFormat format,
				const bool hasActiveTransientOperation) {
				const Handle(TDocStd_Document) transaction = document.IsNull()
					? Handle(TDocStd_Document)()
					: document->ChangeDocument();
				if (filename.empty() || hasActiveTransientOperation
					|| transaction.IsNull()
					|| transaction->HasOpenCommand()
					|| !document->CanExportGeometry(format)) {
				if (!filename.empty()) {
					std::remove(filename.c_str());
				}
				return false;
			}
			return true;
		}

		void AbortOpenCommandNoThrow(
			const Handle(TDocStd_Document)& document) noexcept {
			try {
				if (!document.IsNull() && document->HasOpenCommand()) {
					document->AbortCommand();
				}
			} catch (...) {
			}
		}
	}

	    ShapeInteractor::ShapeInteractor(Handle(Core3DContext) context, Handle(Core3DView) view, Handle(OcctDocument) doc)
	    : Interactor(context, view, doc),
	      _bevelController(std::make_shared<BevelOperationController>(
	          context, doc)),
	      _shellController(std::make_shared<ShellOperationController>(
	          context, doc)) {
	    }

	ShapeInteractor::~ShapeInteractor() noexcept {
		if (!cancelShell()) {
			(void)cancelShell();
		}
		if (!cancelExtrusion()) {
			(void)cancelExtrusion();
		}
		try {
			cancelChamfer();
		} catch (...) {
		}
	}

	Standard_Boolean
	ShapeInteractor::tryCaptureExactlyOneSelectedPlanarFace(
		FaceOperationSourceProof& theProof) const noexcept {
		theProof = FaceOperationSourceProof();
		if (myContext.IsNull()
			|| getSelectionMode() != ShapeSelectionMode::Face
			|| _topAbsSelMode != TopAbs_FACE
			|| !selectionModeAuthorityIsExact()) {
			return Standard_False;
		}
		try {
			OCC_CATCH_SIGNALS
			Standard_Size aRawSelectedOwnerCount = 0;
			Handle(AIS_Shape) aPresentation;
			TopoDS_Face aFace;
			for (myContext->InitSelected(); myContext->MoreSelected();
				 myContext->NextSelected()) {
				if (++aRawSelectedOwnerCount != 1) {
					return Standard_False;
				}
				const Handle(SelectMgr_EntityOwner) anOwner =
					myContext->SelectedOwner();
				const Handle(AIS_InteractiveObject) aSelectedInteractive =
					myContext->SelectedInteractive();
				const Handle(StdSelect_BRepOwner) aBRepOwner =
					Handle(StdSelect_BRepOwner)::DownCast(anOwner);
				aPresentation =
					Handle(AIS_Shape)::DownCast(aSelectedInteractive);
				if (anOwner.IsNull() || !anOwner->HasSelectable()
					|| aBRepOwner.IsNull() || !aBRepOwner->IsSelected()
					|| !aBRepOwner->HasShape()
					|| aBRepOwner->Shape().ShapeType() != TopAbs_FACE
					|| aSelectedInteractive.IsNull()
					|| aPresentation.IsNull()
					|| aPresentation->Shape().IsNull()
					|| anOwner->Selectable() != aSelectedInteractive
					|| !myContext->IsDisplayed(aPresentation)) {
					return Standard_False;
				}
				aFace = TopoDS::Face(aBRepOwner->Shape());
			}
			if (aRawSelectedOwnerCount != 1 || aPresentation.IsNull()
				|| aFace.IsNull()) {
				return Standard_False;
			}

			return TryPrepareFaceOperationSource(
				myContext,
				myDoc,
				aPresentation,
				aFace,
				kMaximumExtrusionSourceOccurrences,
				ShellOperationController::
					kMaximumStyledSubshapeLabels,
				theProof, Standard_True, Standard_True, Standard_True);
		} catch (...) {
			theProof = FaceOperationSourceProof();
			return Standard_False;
		}
	}

    Standard_Boolean ShapeInteractor::tryCaptureSelectedShellFaces(
        FaceOperationSourceProof& proof) const noexcept {
        proof = FaceOperationSourceProof();
        if (myContext.IsNull() || getSelectionMode() != ShapeSelectionMode::Face
            || _topAbsSelMode != TopAbs_FACE || !selectionModeAuthorityIsExact())
            return Standard_False;
        try {
            Handle(AIS_Shape) presentation;
            std::vector<TopoDS_Face> faces;
            for (myContext->InitSelected(); myContext->MoreSelected(); myContext->NextSelected()) {
                if (faces.size() >= ShellOperationController::kMaximumOpeningFaces)
                    return Standard_False;
                const auto interactive = myContext->SelectedInteractive();
                const auto owner = Handle(StdSelect_BRepOwner)::DownCast(myContext->SelectedOwner());
                const auto selected = Handle(AIS_Shape)::DownCast(interactive);
                if (owner.IsNull() || !owner->HasSelectable() || !owner->IsSelected()
                    || !owner->HasShape() || owner->Shape().ShapeType() != TopAbs_FACE
                    || selected.IsNull() || owner->Selectable() != interactive
                    || !myContext->IsDisplayed(selected)
                    || (!presentation.IsNull() && presentation != selected))
                    return Standard_False;
                presentation = selected;
                faces.push_back(TopoDS::Face(owner->Shape()));
            }
            return TryPrepareShellOperationSource(myContext, myDoc, presentation, faces, proof);
        } catch (...) {
            return Standard_False;
        }
    }

    Standard_Boolean ShapeInteractor::selectedFacesShareEdge() const noexcept {
        if (myContext.IsNull() || getSelectionMode() != ShapeSelectionMode::Face
            || _topAbsSelMode != TopAbs_FACE) return Standard_False;
        try {
            OCC_CATCH_SIGNALS
            Handle(AIS_InteractiveObject) part;
            TopTools_IndexedMapOfShape usedEdges;
            Standard_Size faces = 0;
            Standard_Boolean shared = Standard_False;
            for (myContext->InitSelected(); myContext->MoreSelected(); myContext->NextSelected()) {
                if (++faces > 64) return Standard_False;
                const auto interactive = myContext->SelectedInteractive();
                const auto owner = Handle(StdSelect_BRepOwner)::DownCast(myContext->SelectedOwner());
                if (owner.IsNull() || interactive.IsNull() || !owner->HasShape()
                    || owner->Shape().ShapeType() != TopAbs_FACE
                    || (!part.IsNull() && part != interactive)) return Standard_False;
                part = interactive;
                TopTools_IndexedMapOfShape edges;
                TopExp::MapShapes(owner->Shape(), TopAbs_EDGE, edges);
                for (Standard_Integer j = 1; j <= edges.Extent(); ++j) {
                    if (usedEdges.Contains(edges(j))) shared = Standard_True;
                    usedEdges.Add(edges(j));
                }
            }
            return faces >= 2 && shared;
        } catch (...) {
            return Standard_False;
        }
    }

    Standard_Boolean ShapeInteractor::toggleDetectedShellOpening() noexcept {
        if (myContext.IsNull() || _shellController == nullptr
            || _shellController->previewState() != ShellPreviewState::Selecting
            || !selectionModeAuthorityIsExact()) return Standard_False;
        try {
            const auto owner = Handle(StdSelect_BRepOwner)::DownCast(myContext->DetectedOwner());
            if (owner.IsNull() || !owner->HasSelectable() || !owner->HasShape()
                || owner->Shape().ShapeType() != TopAbs_FACE) return Standard_False;
            const auto presentation = Handle(AIS_Shape)::DownCast(owner->Selectable());
            if (!_shellController->toggleOpening(presentation, TopoDS::Face(owner->Shape())))
                return Standard_False;
            myContext->AddOrRemoveSelected(owner, Standard_False);
            return Standard_True;
        } catch (...) {
            return Standard_False;
        }
    }

	Standard_Boolean ShapeInteractor::canBeginShellSelection() const noexcept {
		if (_shellController == nullptr
			|| _shellController->hasActiveOperation()) {
			return Standard_False;
		}
		FaceOperationSourceProof aProof;
		if (!tryCaptureSelectedShellFaces(aProof)) {
			return Standard_False;
		}
		try {
			OCC_CATCH_SIGNALS
			ShellSourceSelection aSelection;
			aSelection.proof = aProof;
			aSelection.selectionMode =
				AIS_Shape::SelectionMode(_topAbsSelMode);
			return _shellController->canBegin(aSelection);
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::queryFaceOperationAdmission(
		Standard_Boolean& theCanBeginExtrusion,
		Standard_Boolean& theCanBeginShell) const noexcept {
		theCanBeginExtrusion = Standard_False;
		theCanBeginShell = Standard_False;
		FaceOperationSourceProof aProof;
		const Standard_Boolean hasSingle = tryCaptureExactlyOneSelectedPlanarFace(aProof);
        if (!hasSingle && !tryCaptureSelectedShellFaces(aProof)) {
            return Standard_False;
        }
		try {
			OCC_CATCH_SIGNALS
			if (!hasActiveExtrusion() && aProof.openingFaces.size() == 1) {
				TDF_Label aLabel;
				Standard_Size aSourceSubshapeCount = 0;
				Standard_Size aProfileEdgeCount = 0;
				theCanBeginExtrusion = tryPrepareExtrusionSelection(
					aProof,
					aLabel,
					aSourceSubshapeCount,
					aProfileEdgeCount);
			}
			// Shell is judged against its own, smaller cap, exactly as before A2.
			if (_shellController != nullptr
				&& !_shellController->hasActiveOperation()
				&& aProof.topologyNodeCount
					<= ShellOperationController::kMaximumSourceTopologyNodes) {
				ShellSourceSelection aSelection;
				aSelection.proof = aProof;
				aSelection.selectionMode =
					AIS_Shape::SelectionMode(_topAbsSelMode);
				theCanBeginShell =
					_shellController->canBegin(aSelection);
			}
			return Standard_True;
		} catch (...) {
			theCanBeginExtrusion = Standard_False;
			theCanBeginShell = Standard_False;
			return Standard_False;
		}
	}

    Standard_Boolean ShapeInteractor::captureShellOpenings(
        const std::string& entityIdentifier,
        const std::vector<ShellOpeningSelector>& selectors,
        FaceOperationSourceProof& proof) const noexcept {
        proof = FaceOperationSourceProof();
        if (myContext.IsNull() || myDoc.IsNull() || !_shellController
            || hasActiveShell() || entityIdentifier.empty()
            || myContext->NbSelected() != 1) return Standard_False;
        try {
            myContext->InitSelected();
            const auto presentation = Handle(AIS_Shape)::DownCast(myContext->SelectedInteractive());
            if (presentation.IsNull()) return Standard_False;
            const auto label = myDoc->ShapeLabel(presentation);
            if (label.IsNull() || myDoc->EntityIdentifierForLabel(label) != entityIdentifier)
                return Standard_False;
            std::vector<TopoDS_Face> faces;
            FaceOperationSourceProof captured;
            if (!TryResolveShellOpeningSelectors(presentation->Shape(), selectors, faces)
                || !TryPrepareShellOperationSource(myContext, myDoc, presentation, faces, captured))
                return Standard_False;
            ShellSourceSelection selection;
            selection.proof = captured;
            selection.selectionMode = AIS_Shape::SelectionMode(_topAbsSelMode);
            if (!_shellController->canBegin(selection)) return Standard_False;
            proof = std::move(captured);
            return Standard_True;
        } catch (...) { return Standard_False; }
    }

    Standard_Boolean ShapeInteractor::beginCapturedShell(
        const FaceOperationSourceProof& proof) noexcept {
        // Unlike touch begin, a typed request never cancels someone else's work.
        return !hasActiveShell() && beginShellSelectionImpl(proof);
    }

    Standard_Boolean ShapeInteractor::capturePushPullFace(
        const std::string& entityIdentifier,
        const ShellOpeningSelector& selector,
        FaceOperationSourceProof& proof) const noexcept {
        proof = FaceOperationSourceProof();
        if (myContext.IsNull() || myDoc.IsNull() || hasActiveExtrusion()
            || _extrusion.ownsCommand || entityIdentifier.empty()
            || myContext->NbSelected() != 1) return Standard_False;
        try {
            OCC_CATCH_SIGNALS
            myContext->InitSelected();
            const auto presentation = Handle(AIS_Shape)::DownCast(myContext->SelectedInteractive());
            if (presentation.IsNull() || !myContext->IsDisplayed(presentation)) return Standard_False;
            const auto label = myDoc->ShapeLabel(presentation);
            if (label.IsNull() || myDoc->EntityIdentifierForLabel(label) != entityIdentifier)
                return Standard_False;
            std::vector<TopoDS_Face> faces;
            if (!TryResolveShellOpeningSelectors(presentation->Shape(), {selector}, faces)
                || faces.size() != 1) return Standard_False;
            FaceOperationSourceProof captured;
            if (!TryPrepareFaceOperationSource(myContext, myDoc, presentation, faces.front(),
                    kMaximumExtrusionSourceOccurrences,
                    ShellOperationController::kMaximumStyledSubshapeLabels,
                    captured, Standard_True, Standard_True, Standard_True)) return Standard_False;
            TDF_Label admitted;
            Standard_Size subshapes = 0, profileEdges = 0;
            if (!tryPrepareExtrusionSelection(captured, admitted, subshapes, profileEdges))
                return Standard_False;
            proof = std::move(captured);
            return Standard_True;
        } catch (...) { proof = FaceOperationSourceProof(); return Standard_False; }
    }

    Standard_Boolean ShapeInteractor::beginCapturedExtrusion(
        const FaceOperationSourceProof& proof) noexcept {
        return !hasActiveExtrusion() && !_extrusion.ownsCommand
            && beginExtrusionSelectionImpl(proof);
    }

	Standard_Boolean ShapeInteractor::beginShellSelection() noexcept {
		if (myContext.IsNull() || _shellController == nullptr) {
			return Standard_False;
		}
		try {
			OCC_CATCH_SIGNALS
			FaceOperationSourceProof proof;
			if (!tryCaptureSelectedShellFaces(proof)) {
				(void)cancelShell();
				return Standard_False;
			}
			return beginShellSelectionImpl(proof);
		} catch (...) {
			(void)cancelShell();
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::beginShellSelectionImpl(
		const FaceOperationSourceProof& proof) noexcept {
		if (_shellController == nullptr || myDoc.IsNull()
			|| proof.original.IsNull() || proof.shape.IsNull()
			|| proof.solid.IsNull() || proof.openingFace.IsNull()) {
			return Standard_False;
		}
		try {
			OCC_CATCH_SIGNALS
			ShellSourceSelection selection;
			selection.proof = proof;
			selection.selectionMode =
				AIS_Shape::SelectionMode(_topAbsSelMode);
			return _shellController->begin(selection);
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::setShellThickness(
		const Standard_Real thickness) noexcept {
		return _shellController != nullptr
			&& _shellController->setThickness(thickness);
	}

	ShellApplyResult ShapeInteractor::applyShell() noexcept {
		return _shellController == nullptr
			? ShellApplyResult::NoChange
			: _shellController->apply();
	}

	Standard_Boolean ShapeInteractor::cancelShell() noexcept {
		return _shellController == nullptr || _shellController->cancel();
	}

	Standard_Boolean ShapeInteractor::canApplyShell() const noexcept {
		return _shellController != nullptr && _shellController->canApply();
	}

	Standard_Boolean ShapeInteractor::hasActiveShell() const noexcept {
		return _shellController != nullptr
			&& _shellController->hasActiveOperation();
	}

	Standard_Boolean ShapeInteractor::hasUnresolvedShell() const noexcept {
		return _shellController != nullptr
			&& _shellController->hasUnresolvedState();
	}

	Standard_Boolean ShapeInteractor::isShellSelectionFrozen() const noexcept {
		return _shellController != nullptr
			&& _shellController->isSelectionFrozen();
	}

	ShellPreviewState ShapeInteractor::shellPreviewState() const noexcept {
		return _shellController == nullptr
			? ShellPreviewState::Unavailable
			: _shellController->previewState();
	}

	std::uint64_t ShapeInteractor::shellPreviewGeneration() const noexcept {
		return _shellController == nullptr
			? 0
			: _shellController->previewGeneration();
	}

	Standard_Real ShapeInteractor::shellThickness() const noexcept {
		return _shellController == nullptr
			? 0.0
			: _shellController->thickness();
	}

	Standard_Real ShapeInteractor::shellDefaultThickness() const noexcept {
		return _shellController == nullptr
			? 0.0
			: _shellController->defaultThickness();
	}

	Standard_Real ShapeInteractor::shellMetersPerUnit() const noexcept {
		return _shellController == nullptr
			? 0.0
			: _shellController->metersPerUnit();
	}

	Standard_Real ShapeInteractor::shellRefusedRoundedEdgeRadius() const noexcept {
		return _shellController == nullptr
			? 0.0
			: _shellController->refusedRoundedEdgeRadius();
	}

	std::pair<Standard_Real, Standard_Real>
	ShapeInteractor::shellThicknessRange() const noexcept {
		return _shellController == nullptr
			? std::make_pair(0.0, 0.0)
			: _shellController->thicknessRange();
	}

	Standard_Boolean ShapeInteractor::captureShellPreview(
		ShellPreviewCapture& capture) const noexcept {
		return _shellController != nullptr
			&& _shellController->capturePreview(capture);
	}

	void ShapeInteractor::setShellPreviewStateChangedCallback(
		std::function<void()> callback) {
		if (_shellController != nullptr) {
			_shellController->setPreviewStateChangedCallback(
				std::move(callback));
		}
	}

	Standard_Boolean
	ShapeInteractor::canBeginExtrusionSelection() const noexcept {
		if (hasActiveExtrusion()) {
			return Standard_False;
		}
		FaceOperationSourceProof aProof;
		if (!tryCaptureExactlyOneSelectedPlanarFace(aProof)) {
			return Standard_False;
		}
		TDF_Label aLabel;
		Standard_Size aSourceSubshapeCount = 0;
		Standard_Size aProfileEdgeCount = 0;
		return tryPrepareExtrusionSelection(
			aProof,
			aLabel,
			aSourceSubshapeCount,
			aProfileEdgeCount);
	}

	Standard_Boolean ShapeInteractor::beginExtrusionSelection() noexcept {
		if (myContext.IsNull()) {
			return Standard_False;
		}
		try {
			OCC_CATCH_SIGNALS
			FaceOperationSourceProof proof;
			if (!tryCaptureExactlyOneSelectedPlanarFace(proof)) {
				cancelExtrusion();
				return Standard_False;
			}
			return beginExtrusionSelectionImpl(proof);
		} catch (...) {
			cancelExtrusion();
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::tryPrepareExtrusionSelection(
		const FaceOperationSourceProof& theProof,
		TDF_Label& theLabel,
		Standard_Size& theSourceSubshapeCount,
		Standard_Size& theProfileEdgeCount) const noexcept {
		theLabel = TDF_Label();
		theSourceSubshapeCount = 0;
		theProfileEdgeCount = 0;
		try {
			OCC_CATCH_SIGNALS
			if (!FaceOperationSourceProofIsCurrent(
					myContext,
					myDoc,
					theProof,
					ShellOperationController::
						kMaximumStyledSubshapeLabels, Standard_True, Standard_True)
				|| theProof.topologyNodeCount
					> kMaximumExtrusionSourceOccurrences) {
				return Standard_False;
			}
			Standard_Size aProfileEdgeCount = 0;
			if (!CountBoundedProfileEdges(
					theProof.openingFace, aProfileEdgeCount)) {
				return Standard_False;
			}
			theLabel = theProof.documentLabel;
			theSourceSubshapeCount = theProof.topologyNodeCount;
			theProfileEdgeCount = aProfileEdgeCount;
			return Standard_True;
		} catch (...) {
			theLabel = TDF_Label();
			theSourceSubshapeCount = 0;
			theProfileEdgeCount = 0;
			return Standard_False;
		}
	}

	//! Join seam, step 1 (CTO 12 Dec 18:45, option B): a Join/Cut that keeps its parts keeps the
	//! flat sides its parts share in pieces. A person sees one side and taps one piece of it: the
	//! face tools work on the part with those pieces made one face each (the plain Join's tidy with
	//! its guards: colour borders kept, pictures never, round faces never merged, every line a part
	//! already had kept), the result Apply bakes anyway. Read-only. One helper for Push-pull's begin
	//! and its Split menu, so both see the same face. False (outputs untouched): nothing to tidy or
	//! any doubt; the stored solid and the picked piece.
	static Standard_Boolean JoinedSideForFaceTool(const Handle(OcctDocument)& document,
		const TDF_Label& label, const FaceOperationSourceProof& proof,
		TopoDS_Shape& solid, TopoDS_Face& face) noexcept {
		try {
			OCC_CATCH_SIGNALS
			if (document.IsNull() || label.IsNull()
				|| !document->CanBakeBooleanResultForFaceEdit(label)) return Standard_False;
			const core3d::CheckedBitsGuard keepSourceBits({proof.shape});
			TopoDS_Shape tidied;
			std::vector<TopoDS_Face> openings;
			std::vector<Standard_Size> openingIndices;
			if (!document->TidiedBooleanResultForShell(
					label, proof.solid, {proof.openingFace}, tidied, openings, openingIndices)
				|| openings.size() != 1 || tidied.IsNull()
				|| tidied.ShapeType() != TopAbs_SOLID) return Standard_False;
			solid = tidied;
			face = openings.front();
			return Standard_True;
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::beginExtrusionSelectionImpl(
		const FaceOperationSourceProof& proof) noexcept {
		if (!cancelExtrusion() || _extrusion.IsReady()
			|| _extrusion.ownsCommand) {
			return Standard_False;
		}
#ifdef DEBUG
		_lastExtrusionApplySucceeded = Standard_False;
		_lastExtrusionResultSubshapeCount = 0;
		_lastExtrusionResultSolidCount = 0;
		_lastExtrusionFailureStage = 0;
		_lastExtrusionFeatureStatus = 0;
		_lastExtrusionCandidateShapeType = -1;
		_lastExtrusionRawDirectChildCount = 0;
		_lastExtrusionRawDirectChildShapeType = -1;
		_lastExtrusionHistoryHasModified = Standard_False;
		_lastExtrusionHistoryHasGenerated = Standard_False;
		_lastExtrusionHistoryFaceDeleted = Standard_False;
		_lastExtrusionCandidateVolume = 0.0;
		for (Standard_Real& value : _lastExtrusionCandidateBounds) {
			value = 0.0;
		}
#endif
		try {
			OCC_CATCH_SIGNALS
			TDF_Label label;
			Standard_Size sourceSubshapeCount = 0;
			Standard_Size profileEdgeCount = 0;
			if (!tryPrepareExtrusionSelection(
					proof,
					label,
					sourceSubshapeCount,
					profileEdgeCount)) {
				return Standard_False;
			}
			// Join seam, step 1 (CTO 12 Dec 18:45, option B): one piece of a joined part's flat side
			// stands for the whole side (JoinedSideForFaceTool). Read-only until Apply.
			TopoDS_Shape workingSolid = proof.solid;
			TopoDS_Face workingFace = proof.openingFace;
			// Every count the state reports comes from the solid the tool works on (Fable review
			// 65a98a00 item 4).
			Standard_Size tidiedProfileEdgeCount = 0;
			Standard_Size tidiedSubshapeCount = 0;
			Standard_Size tidiedSolidCount = 0;
			if (JoinedSideForFaceTool(myDoc, label, proof, workingSolid, workingFace)
				&& CountBoundedProfileEdges(workingFace, tidiedProfileEdgeCount)
				&& CountBoundedTopology(workingSolid, kMaximumExtrusionSourceSubshapes,
					tidiedSubshapeCount, tidiedSolidCount)
				&& tidiedSolidCount == 1) {
				profileEdgeCount = tidiedProfileEdgeCount;
				sourceSubshapeCount = tidiedSubshapeCount;
			} else {
				workingSolid = proof.solid;
				workingFace = proof.openingFace;
			}
			_extrusion.label = label;
			_extrusion.originalPresentation = proof.original;
			_extrusion.originalShape = proof.shape;
			_extrusion.sourceSolid = workingSolid;
			_extrusion.selectedFace = workingFace;
			_extrusion.transform = proof.transform;
			_extrusion.sourceSubshapeCount = sourceSubshapeCount;
			_extrusion.profileEdgeCount = profileEdgeCount;
			return Standard_True;
		} catch (...) {
			clearExtrusionSelection();
			return Standard_False;
		}
	}

	void ShapeInteractor::restoreExtrusionOriginalPresentation() noexcept {
		try {
			if (myContext.IsNull()) {
				return;
			}
			if (!_extrusion.candidatePresentation.IsNull()) {
				myContext->Remove(
					_extrusion.candidatePresentation, Standard_False);
			}
			if (!_extrusion.originalPresentation.IsNull()
				&& !_extrusion.originalShape.IsNull()) {
				_extrusion.originalPresentation->SetShape(
					_extrusion.originalShape);
				_extrusion.originalPresentation->SetLocalTransformation(
					_extrusion.transform);
				myContext->Display(
					_extrusion.originalPresentation,
					AIS_Shaded,
					_topAbsSelMode,
					Standard_False);
				setInteractiveObjectSelectionMode(
					_extrusion.originalPresentation);
			}
		} catch (...) {
		}
	}

	Standard_Boolean ShapeInteractor::discardExtrusionPreview(
		const Standard_Boolean updateViewer) noexcept {
		Standard_Boolean commandResolved = !_extrusion.ownsCommand;
		if (_extrusion.ownsCommand) {
			try {
				OCC_CATCH_SIGNALS
				const TopoDS_Shape candidate =
					_extrusion.candidatePresentation.IsNull()
						? TopoDS_Shape()
						: _extrusion.candidatePresentation->Shape();
				ExtrusionDocumentState state =
					InspectExtrusionDocumentState(
						myDoc,
						_extrusion.label,
						_extrusion.originalShape,
						candidate);
				if (state == ExtrusionDocumentState::OpenCommand) {
					const Handle(TDocStd_Document) document = myDoc.IsNull()
						? Handle(TDocStd_Document)()
						: myDoc->ChangeDocument();
					if (document.IsNull()) {
						throw Standard_Failure(
							"Unable to access extrusion transaction");
					}
#ifdef DEBUG
					if (_debugExtrusionAbortFailureCount > 0) {
						--_debugExtrusionAbortFailureCount;
						throw Standard_Failure(
							"Injected extrusion abort failure");
					}
#endif
					document->AbortCommand();
					state = InspectExtrusionDocumentState(
						myDoc,
						_extrusion.label,
						_extrusion.originalShape,
						candidate);
				}
				commandResolved =
					state == ExtrusionDocumentState::OriginalShape;
			} catch (...) {
				commandResolved = Standard_False;
			}
		}
		if (!commandResolved) {
			if (!_extrusion.commitOutcomeUnknown) {
				_extrusion.rollbackFailed = Standard_True;
			}
			return Standard_False;
		}
		_extrusion.ownsCommand = Standard_False;
		_extrusion.rollbackFailed = Standard_False;
		_extrusion.commitOutcomeUnknown = Standard_False;
		restoreExtrusionOriginalPresentation();
		_extrusion.candidatePresentation.Nullify();
		_extrusion.distance = 0.0;
		_extrusion.candidateSubshapeCount = 0;
		_extrusion.candidateSolidCount = 0;
		if (updateViewer) {
			try {
				if (!myContext.IsNull()) {
					myContext->UpdateCurrentViewer();
				}
			} catch (...) {
			}
		}
		return Standard_True;
	}

	Standard_Boolean ShapeInteractor::setExtrusionKeptName(
		const TCollection_ExtendedString& name) noexcept {
		try {
			if (!_extrusion.IsReady() || !OcctObjectNameIsValid(name)) {
				return Standard_False;
			}
			_extrusion.keptName = name;
			return Standard_True;
		} catch (...) { return Standard_False; }
	}

	void ShapeInteractor::clearExtrusionSelection() noexcept {
		_extrusion = ExtrusionSelection();
	}

    Standard_Real ShapeInteractor::extrusionMetersPerUnit() const noexcept {
        try {
            if (!_extrusion.IsReady() || myDoc.IsNull()) { return 0.0; }
            const Handle(TDocStd_Document) document = myDoc->ChangeDocument();
            if (document.IsNull()
                || _extrusion.label.Data() != document->GetData()) { return 0.0; }
            Standard_Real documentMeters = 0.001;
            const Standard_Boolean hasUnit =
                XCAFDoc_DocumentTool::GetLengthUnit(document, documentMeters);
            if ((!hasUnit && documentMeters != 0.001)
                || !std::isfinite(documentMeters) || documentMeters <= 0.0) {
                return 0.0;
            }
            const Standard_Real effective = documentMeters
                * std::abs(_extrusion.transform.ScaleFactor());
            return std::isfinite(effective) && effective > 0.0 ? effective : 0.0;
        } catch (...) {
            return 0.0;
        }
    }

	Standard_Boolean ShapeInteractor::setExtrusionValueForSelection(
		const Standard_Real distance) noexcept {
		try {
			OCC_CATCH_SIGNALS
			const Standard_Real magnitude = std::abs(distance);
			if (!std::isfinite(distance)
				|| magnitude > kMaximumExtrusionDistance) {
				(void)discardExtrusionPreview(Standard_True);
				return Standard_False;
			}
			if (magnitude <= Precision::Confusion()) {
				return discardExtrusionPreview(Standard_True);
			}
			if (!_extrusion.IsReady()) {
#ifdef DEBUG
				_lastExtrusionFailureStage = 20;	// no face was taken
#endif
				return Standard_False;
			}

			// Every recompute starts from the exact committed source. The prior
			// empty preview command is aborted before any new feature work begins.
			if (!discardExtrusionPreview(Standard_False)) {
#ifdef DEBUG
				_lastExtrusionFailureStage = 21;	// the last preview could not be dropped
#endif
				return Standard_False;
			}
			const Handle(TDocStd_Document) document = myDoc.IsNull()
				? Handle(TDocStd_Document)()
				: myDoc->ChangeDocument();
			const TDF_Label currentLabel = myDoc->ShapeLabel(
				_extrusion.originalPresentation);
			if (document.IsNull() || document->HasOpenCommand()
				|| document->GetUndoLimit() == 0
				|| _extrusion.label.Data() != document->GetData()
				|| !IsBRepModelingLabel(myDoc, _extrusion.label, Standard_True)
				|| currentLabel.IsNull()
				|| !currentLabel.IsEqual(_extrusion.label)
				|| !XCAFDoc_ShapeTool::GetShape(_extrusion.label)
					.IsEqual(_extrusion.originalShape)) {
#ifdef DEBUG
				// Which of the source checks failed (check seam): 100 + one bit each.
				Standard_Integer why = 100;
				if (document.IsNull() || document->HasOpenCommand()
					|| document->GetUndoLimit() == 0) why += 1;
				else {
					if (_extrusion.label.Data() != document->GetData()) why += 2;
					if (!IsBRepModelingLabel(myDoc, _extrusion.label, Standard_True)) why += 4;
					if (currentLabel.IsNull() || !currentLabel.IsEqual(_extrusion.label)) why += 8;
					if (!XCAFDoc_ShapeTool::GetShape(_extrusion.label)
							.IsEqual(_extrusion.originalShape)) why += 16;
				}
#endif
				cancelExtrusion();
#ifdef DEBUG
				_lastExtrusionFailureStage = why;
#endif
				return Standard_False;
			}

			TopoDS_Shape candidateShape;
			Standard_Size candidateSubshapeCount = 0;
			Standard_Size candidateSolidCount = 0;
			Standard_Integer failureStage = 0;
			Standard_Integer featureStatus = 0;
			Standard_Integer candidateShapeType = -1;
			Standard_Size rawDirectChildCount = 0;
			Standard_Integer rawDirectChildShapeType = -1;
			Standard_Boolean historyHasModified = Standard_False;
			Standard_Boolean historyHasGenerated = Standard_False;
			Standard_Boolean historyFaceDeleted = Standard_False;
			const Standard_Boolean isSplit =
				_extrusion.splitReferenceEdge >= 0;
			if (isSplit && distance < 0.0) {
				(void)discardExtrusionPreview(Standard_True);
				return Standard_False;
			}
			if (isSplit
				? !BuildFaceSplitCandidate(
					_extrusion.sourceSolid,
					_extrusion.selectedFace,
					_extrusion.splitReferenceEdge,
					distance,
					candidateShape,
					candidateSubshapeCount,
					candidateSolidCount,
					failureStage)
				: !BuildExtrusionCandidate(
					_extrusion.sourceSolid,
					_extrusion.selectedFace,
					distance,
					candidateShape,
					candidateSubshapeCount,
					candidateSolidCount,
					failureStage,
					featureStatus,
					candidateShapeType,
					rawDirectChildCount,
					rawDirectChildShapeType,
					historyHasModified,
					historyHasGenerated,
					historyFaceDeleted)) {
#ifdef DEBUG
				_lastExtrusionFailureStage = failureStage;
				_lastExtrusionFeatureStatus = featureStatus;
				_lastExtrusionCandidateShapeType = candidateShapeType;
				_lastExtrusionRawDirectChildCount =
					rawDirectChildCount;
				_lastExtrusionRawDirectChildShapeType =
					rawDirectChildShapeType;
				_lastExtrusionHistoryHasModified = historyHasModified;
				_lastExtrusionHistoryHasGenerated = historyHasGenerated;
				_lastExtrusionHistoryFaceDeleted = historyFaceDeleted;
#endif
				restoreExtrusionOriginalPresentation();
				myContext->UpdateCurrentViewer();
				return Standard_False;
			}

			{
				// Points dropped (C4): count the cleaned part again so the reported number of pieces is
				// the shape that goes on, not the one before cleaning (Fable C4 follow-up 1).
				const TopoDS_Shape cleaned = WithoutLoosePointsOnFaces(candidateShape);
				if (!cleaned.IsSame(candidateShape)) {
					candidateShape = cleaned;
					Standard_Size subshapes = 0;
					Standard_Size solids = 0;
					if (CountBoundedTopology(candidateShape,
							kMaximumExtrusionSourceSubshapes, subshapes, solids)) {
						candidateSubshapeCount = subshapes;
						candidateSolidCount = solids;
					}
				}
			}
			Standard_Integer fileStableWhy = 0;
			if (!FileStableResult(candidateShape, fileStableWhy)) {
#ifdef DEBUG
				// The result does not read back the same: 30 before 20 Nov;
				// now 3000-4999 say where and how (see FileStableResult).
				_lastExtrusionFailureStage = fileStableWhy != 0 ? fileStableWhy : 30;
#endif
				restoreExtrusionOriginalPresentation();
				myContext->UpdateCurrentViewer();
				return Standard_False;
			}
			Handle(AIS_Shape) candidate = new AIS_Shape(candidateShape);
			candidate->SetLocalTransformation(_extrusion.transform);
			myDoc->LoadObjectMeterial(_extrusion.label, candidate);
			// Mark command ownership intent before NewCommand so an exception
			// cannot strand an open command behind a false ownership bit.
			_extrusion.ownsCommand = Standard_True;
			document->NewCommand();
			_extrusion.ownsCommand = document->HasOpenCommand();
			if (!_extrusion.ownsCommand) {
#ifdef DEBUG
				_lastExtrusionFailureStage = 31;	// no command could be opened
#endif
				return Standard_False;
			}
			_extrusion.candidatePresentation = candidate;

			myContext->ClearSelected(Standard_False);
			if (isSplit) {
				// Split changes topology only: the candidate contains the whole
				// unchanged solid. Its boundary overlay also includes old splits;
				// a second source wireframe would expose periodic surface seams.
				myContext->Erase(_extrusion.originalPresentation, Standard_False);
			} else {
				myContext->Display(
					_extrusion.originalPresentation,
					AIS_WireFrame,
					_topAbsSelMode,
					Standard_False);
			}
			myContext->Deactivate(_extrusion.originalPresentation);
			myContext->Display(
				candidate,
				AIS_Shaded,
				_topAbsSelMode,
				Standard_False);
			myContext->Deactivate(candidate);
			_extrusion.distance = distance;
			_extrusion.candidateSubshapeCount = candidateSubshapeCount;
			_extrusion.candidateSolidCount = candidateSolidCount;
#ifdef DEBUG
			_lastExtrusionFailureStage = 0;
			_lastExtrusionFeatureStatus = featureStatus;
			_lastExtrusionCandidateShapeType = candidateShapeType;
			_lastExtrusionRawDirectChildCount = rawDirectChildCount;
			_lastExtrusionRawDirectChildShapeType =
				rawDirectChildShapeType;
			_lastExtrusionHistoryHasModified = historyHasModified;
			_lastExtrusionHistoryHasGenerated = historyHasGenerated;
			_lastExtrusionHistoryFaceDeleted = historyFaceDeleted;
			GProp_GProps volume;
			BRepGProp::VolumeProperties(candidateShape, volume);
			_lastExtrusionCandidateVolume = volume.Mass();
			Bnd_Box bounds;
			BRepBndLib::Add(candidateShape, bounds, Standard_False);
			if (!bounds.IsVoid()) {
				bounds.Get(
					_lastExtrusionCandidateBounds[0],
					_lastExtrusionCandidateBounds[1],
					_lastExtrusionCandidateBounds[2],
					_lastExtrusionCandidateBounds[3],
					_lastExtrusionCandidateBounds[4],
					_lastExtrusionCandidateBounds[5]);
			}
#endif
			myContext->UpdateCurrentViewer();
			return Standard_True;
		} catch (...) {
			(void)discardExtrusionPreview(Standard_True);
			return Standard_False;
		}
	}

	std::vector<std::pair<std::string, Standard_Real>>
	ShapeInteractor::extrusionSplitEdges() const noexcept {
		std::vector<std::pair<std::string, Standard_Real>> result;
		try {
			OCC_CATCH_SIGNALS
			TopoDS_Face face = _extrusion.selectedFace;
			gp_Trsf transform = _extrusion.transform;
			if (!_extrusion.IsReady()) {
				// The Split cell's native menu needs the selected face's edges
				// before the user chooses one. This capture opens no transaction.
				FaceOperationSourceProof proof;
				if (!tryCaptureExactlyOneSelectedPlanarFace(proof)) return result;
				face = proof.openingFace;
				transform = proof.transform;
				// The same face begin will work on (Fable review 65a98a00 item 2): on a joined part
				// the whole side, so the menu's sides and lengths match after begin.
				TopoDS_Shape unusedSolid;
				TopoDS_Face whole;
				if (JoinedSideForFaceTool(myDoc, proof.documentLabel, proof, unusedSolid, whole)) {
					face = whole;
				}
			}
			const gp_Pnt centroid = FaceCentroid(face);
			for (const SplitReference& reference
				 : FaceSplitReferences(face)) {
				gp_Vec side(centroid, reference.middle);
				side.Transform(transform);
				const Standard_Real components[3] = {
					side.X(), side.Y(), side.Z()};
				int axis = 0;
				for (int i = 1; i < 3; ++i) {
					if (std::abs(components[i]) > std::abs(components[axis])) {
						axis = i;
					}
				}
				std::string name(components[axis] < 0.0 ? "-" : "+");
				name += "XYZ"[axis];
				result.emplace_back(name, reference.length);
			}
		} catch (...) {
			result.clear();
		}
		return result;
	}

	Standard_Boolean ShapeInteractor::setExtrusionSplitReferenceEdge(
		const Standard_Integer index) noexcept {
		try {
			if (!_extrusion.IsReady()) {
				return Standard_False;
			}
			const Standard_Integer count = static_cast<Standard_Integer>(
				FaceSplitReferences(_extrusion.selectedFace).size());
			if (index < -1 || index >= count) {
				return Standard_False;
			}
			if (index == _extrusion.splitReferenceEdge) {
				return Standard_True;
			}
			if (!discardExtrusionPreview(Standard_True)) {
				return Standard_False;
			}
			_extrusion.splitReferenceEdge = index;
			return Standard_True;
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::extrusionPreviewExtents(
		Standard_Real& x, Standard_Real& y, Standard_Real& z) const noexcept {
		x = y = z = 0.0;
		try {
			OCC_CATCH_SIGNALS
			if (!_extrusion.IsReady() || !_extrusion.ownsCommand
				|| _extrusion.candidatePresentation.IsNull()
				|| _extrusion.candidatePresentation->Shape().IsNull()) {
				return Standard_False;
			}
			Bnd_Box bounds;
			BRepBndLib::AddOptimal(_extrusion.candidatePresentation->Shape(),
				bounds, Standard_False, Standard_False);
			if (bounds.IsVoid()) { return Standard_False; }
			Standard_Real minX = 0, minY = 0, minZ = 0, maxX = 0, maxY = 0, maxZ = 0;
			bounds.Get(minX, minY, minZ, maxX, maxY, maxZ);
			const Standard_Real dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
			if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)
				|| dx < 0 || dy < 0 || dz < 0) {
				return Standard_False;
			}
			x = dx; y = dy; z = dz;
			return Standard_True;
		} catch (...) {
			x = y = z = 0.0;
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::canApplyExtrusion() const noexcept {
		try {
			const Handle(TDocStd_Document) document = myDoc.IsNull()
				? Handle(TDocStd_Document)()
				: myDoc->Document();
			return _extrusion.IsReady()
				&& _extrusion.ownsCommand
				&& !_extrusion.rollbackFailed
				&& !_extrusion.candidatePresentation.IsNull()
				&& !_extrusion.candidatePresentation->Shape().IsNull()
				&& std::isfinite(_extrusion.distance)
				&& std::abs(_extrusion.distance) > Precision::Confusion()
				&& _extrusion.candidateSolidCount == 1
				&& !document.IsNull()
				&& document->GetUndoLimit() != 0
				&& document->HasOpenCommand()
				&& _extrusion.label.Data() == document->GetData()
				&& IsBRepModelingLabel(myDoc, _extrusion.label, Standard_True)
				&& XCAFDoc_ShapeTool::GetShape(_extrusion.label).IsEqual(
					_extrusion.originalShape);
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean
	ShapeInteractor::canRetryExtrusionResolution() const noexcept {
		try {
			return _extrusion.IsReady()
				&& _extrusion.ownsCommand
				&& _extrusion.commitOutcomeUnknown
				&& !_extrusion.candidatePresentation.IsNull()
				&& !_extrusion.candidatePresentation->Shape().IsNull();
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::hasActiveExtrusion() const noexcept {
		return _extrusion.IsReady();
	}

	Standard_Boolean ShapeInteractor::hasExtrusionPreview() const noexcept {
		return canApplyExtrusion();
	}

    Handle(AIS_Shape) ShapeInteractor::splitBoundaryPresentation() const noexcept {
        if (!_extrusion.IsReady() || _extrusion.splitReferenceEdge < 0
            || _extrusion.rollbackFailed || _extrusion.commitOutcomeUnknown) {
            return Handle(AIS_Shape)();
        }
        return _extrusion.candidatePresentation.IsNull()
            ? _extrusion.originalPresentation : _extrusion.candidatePresentation;
    }

	ExtrusionPreviewState
	ShapeInteractor::extrusionPreviewState() const noexcept {
		if (!_extrusion.IsReady()) {
			return ExtrusionPreviewState::Unavailable;
		}
		if (_extrusion.rollbackFailed) {
			return ExtrusionPreviewState::Failed;
		}
		if (_extrusion.commitOutcomeUnknown) {
			return ExtrusionPreviewState::OutcomeUnknown;
		}
		if (canApplyExtrusion()) {
			return ExtrusionPreviewState::Ready;
		}
		if (!_extrusion.candidatePresentation.IsNull()
			|| _extrusion.ownsCommand) {
			return ExtrusionPreviewState::Failed;
		}
		return ExtrusionPreviewState::Selecting;
	}

	Standard_Boolean ShapeInteractor::applyExtrusion() noexcept {
		// Debug readout only: which step refused (lastApplyFailureStage). 0 = applied.
		Standard_Integer applyStage = 0;
#ifdef DEBUG
		const auto noteStage = [this, &applyStage]() noexcept {
			_lastExtrusionApplyFailureStage = applyStage;
		};
#else
		const auto noteStage = []() noexcept {};
#endif
		const Standard_Size resultSubshapeCount =
			_extrusion.candidateSubshapeCount;
		const Standard_Size resultSolidCount =
			_extrusion.candidateSolidCount;
		try {
			OCC_CATCH_SIGNALS
			const Handle(AIS_Shape) original =
				_extrusion.originalPresentation;
			const Handle(AIS_Shape) candidate =
				_extrusion.candidatePresentation;
            const TopoDS_Shape candidateShape = candidate.IsNull()
                ? TopoDS_Shape()
                : candidate->Shape();
			const auto finishCommitted = [&]() noexcept {
				_extrusion.ownsCommand = Standard_False;
				_extrusion.rollbackFailed = Standard_False;
				_extrusion.commitOutcomeUnknown = Standard_False;
#ifdef DEBUG
				_lastExtrusionApplySucceeded = Standard_True;
				_lastExtrusionResultSubshapeCount = resultSubshapeCount;
				_lastExtrusionResultSolidCount = resultSolidCount;
#endif
				// OCAF is authoritative after the command closes. Incremental AIS
				// publication remains best-effort; the bridge redraws from OCAF.
				try {
					myContext->ClearSelected(Standard_False);
					if (!original.IsNull()) {
						myContext->Remove(original, Standard_False);
					}
					if (!candidate.IsNull()) {
						myContext->Display(
							candidate,
							AIS_Shaded,
							_topAbsSelMode,
							Standard_False);
						setInteractiveObjectSelectionMode(candidate);
					}
					myContext->UpdateCurrentViewer();
				} catch (...) {
				}
				try {
					myDoc->NotifyChanges();
				} catch (...) {
				}
				clearExtrusionSelection();
			};

			ExtrusionDocumentState state =
				InspectExtrusionDocumentState(
					myDoc,
					_extrusion.label,
					_extrusion.originalShape,
					candidateShape);
			// CommitCommand's Boolean only reports whether an undo delta was
			// appended. A prior call may have closed successfully and then thrown
			// or reported false, so reconcile the authoritative label first.
			if (_extrusion.ownsCommand
				&& state == ExtrusionDocumentState::CandidateShape
				&& myDoc->GeometryRepresentationForLabel(
					_extrusion.label) == OcctGeometryRepresentation::BRep) {
				finishCommitted();
				return Standard_True;
			}
			if (_extrusion.commitOutcomeUnknown
				&& (state == ExtrusionDocumentState::Unavailable
					|| state == ExtrusionDocumentState::OtherClosedShape)) {
				applyStage = 14; noteStage();
				return Standard_False;
			}
			if (!canApplyExtrusion()
				|| state != ExtrusionDocumentState::OpenCommand) {
				applyStage = canApplyExtrusion() ? 12 : 11; noteStage();
				(void)discardExtrusionPreview(Standard_True);
				return Standard_False;
			}
			const Handle(TDocStd_Document) document =
				myDoc->ChangeDocument();
			try {
				// Preview commands remain empty so AbortCommand is byte-neutral.
				// Publish the detached candidate only at the Apply boundary; the
				// existing OCAF command still supplies exactly one undo delta.
				// Painted faces keep their colour (desk lamp 16a, CTO 17 Nov 05:13): the
				// pushed or pulled face carries it to where it moved, a side face to the
				// longer or shorter side, a split face to both pieces. Same Undo step.
				std::vector<TDF_Label> faceLabels;
				std::vector<std::pair<TopoDS_Face, XCAFDoc_VisMaterialPBR>>
					colouredFaces;
				applyStage = 2;
				// M15-1 (CTO 1 Dec): a bevelled Case's kept-Bevel record is dropped in
				// this same command; it only rebuilds the shape it made.
				const TopoDS_Face& picked = _extrusion.selectedFace;
				OcctDocument::ExtrusionPaint paint{picked, {}, {}, {}};
				const Standard_Boolean prepared =
					myDoc->PrepareBooleanResultForFaceEdit(_extrusion.label, &paint)
					&& myDoc->DropKeptEdgeTreatmentForFaceEdit(_extrusion.label);
				if (prepared) applyStage = 3;
				if (!prepared
					|| !myDoc->CaptureFaceColours(
						_extrusion.label, 1.0, faceLabels, colouredFaces)) {
					throw Standard_Failure(
						"Unable to read the face colours before extrusion");
				}
				applyStage = 8;
				gp_Pln pickedPlane;
				const bool split = _extrusion.splitReferenceEdge >= 0;
				TopoDS_Face expectedPaint;
				if (split) expectedPaint = picked;
				if (!split && !colouredFaces.empty()
					&& TryFaceOperationPlane(picked, pickedPlane)) {
					gp_Dir outward = pickedPlane.Axis().Direction();
					if (picked.Orientation() == TopAbs_REVERSED) {
						outward.Reverse();
					}
					gp_Trsf move;
					move.SetTranslation(gp_Vec(outward) * _extrusion.distance);
					std::vector<std::pair<TopoDS_Face, XCAFDoc_VisMaterialPBR>>
						moved;
					// On a tidied joined side (option B) the picked face is the whole side, made of
					// the stored pieces: those pieces carry its look (the tidy never merges across a
					// colour border), so the first piece inside it gives the look, once.
					const auto insidePicked = [&](const TopoDS_Face& piece) {
						gp_Pln piecePlane;
						if (!TryFaceOperationPlane(piece, piecePlane)
							|| !piecePlane.Axis().IsParallel(pickedPlane.Axis(), Precision::Angular())
							|| piecePlane.Distance(pickedPlane.Location()) > Precision::Confusion() * 10.0) {
							return false;
						}
						BRepClass_FaceClassifier classifier(
							picked, FaceCentroid(piece), Precision::Confusion() * 10.0);
						return classifier.State() == TopAbs_IN;
					};
					Standard_Boolean pickedIsStored = Standard_False;
					for (const auto& entry : colouredFaces) {
						if (entry.first.IsSame(picked)) { pickedIsStored = Standard_True; break; }
					}
					Standard_Boolean pieceTaken = Standard_False;
					for (const auto& [face, material] : colouredFaces) {
						if (!face.IsSame(picked)) {
							if (pickedIsStored || pieceTaken || !insidePicked(face)) continue;
							pieceTaken = Standard_True;
						}
						const TopoDS_Shape placed =
							BRepBuilderAPI_Transform(face.IsSame(picked) ? face : picked, move, Standard_True)
								.Shape();
						if (!placed.IsNull()
							&& placed.ShapeType() == TopAbs_FACE) {
							moved.emplace_back(TopoDS::Face(placed), material);
							expectedPaint = moved.back().first;
						}
					}
					const auto grown = myDoc->GrownFaceLooks(
						_extrusion.originalShape, candidateShape, colouredFaces);
					colouredFaces.insert(
						colouredFaces.begin(), moved.begin(), moved.end());
					colouredFaces.insert(
						colouredFaces.end(), grown.begin(), grown.end());
				}
				applyStage = 4;
				const Standard_Boolean replaced =
					myDoc->ReplaceShape(_extrusion.label, candidate);
				if (replaced) applyStage = 5;
				if (!replaced
					|| !myDoc->CarryFaceColours(_extrusion.label,
						candidateShape, faceLabels, colouredFaces,
						Standard_True)) {
					throw Standard_Failure(
						"Unable to replace extrusion result geometry");
				}
				if ((paint.material.localPBR || !paint.picture.IsNull())
					&& !myDoc->CheckExtrusionPaint(
						_extrusion.label, expectedPaint, paint, split)) {
					throw Standard_Failure("Unable to keep the face finish");
				}
				// Lamp S6-F3 (20 Nov): an unnamed Case is shown as "Case 1" only while it holds its
				// Case record, which this edit replaces; the shown name is stored in the same step.
				applyStage = 6;
				if (!_extrusion.keptName.IsEmpty()) {
					OcctObjectNameState named;
					if (!myDoc->CaptureObjectNameStateForLabel(_extrusion.label, named)) {
						throw Standard_Failure("Unable to read the part's name");
					}
					const Standard_Boolean unnamed = !named.namePresent || named.name.IsEmpty()
						|| named.name.IsEqual(TCollection_ExtendedString(
							myDoc->EntityIdentifierForLabel(_extrusion.label).c_str(), Standard_True));
					if (unnamed && !myDoc->SetObjectNameForLabel(_extrusion.label, _extrusion.keptName)) {
						throw Standard_Failure("Unable to keep the part's name");
					}
				}
				applyStage = 7;
				if (myDoc->GeometryRepresentationForLabel(_extrusion.label)
					!= OcctGeometryRepresentation::BRep) {
					throw Standard_Failure(
						"Extrusion result is not persisted as BRep");
				}
				applyStage = 9;
				Standard_Boolean commitReported =
					document->CommitCommand();
#ifdef DEBUG
				const Standard_Integer commitMode =
					_debugExtrusionCommitMode;
				_debugExtrusionCommitMode = 0;
				if (commitMode == 1) {
					commitReported = Standard_False;
				} else if (commitMode == 2) {
					throw Standard_Failure(
						"Injected extrusion commit exception after close");
				}
#endif
				(void)commitReported;
			} catch (...) {
				// State reconciliation below distinguishes open/rolled-back from
				// a command that closed before the exception escaped.
			}
#ifdef DEBUG
			if (_debugExtrusionPostCommitInspectFailureCount > 0) {
				--_debugExtrusionPostCommitInspectFailureCount;
				state = ExtrusionDocumentState::Unavailable;
			} else
#endif
			{
				state = InspectExtrusionDocumentState(
					myDoc,
					_extrusion.label,
					_extrusion.originalShape,
					candidateShape);
			}
			if (state == ExtrusionDocumentState::CandidateShape
				&& myDoc->GeometryRepresentationForLabel(
					_extrusion.label) == OcctGeometryRepresentation::BRep) {
				applyStage = 0; noteStage();
				finishCommitted();
				return Standard_True;
			}
			if (state == ExtrusionDocumentState::OpenCommand
				|| state == ExtrusionDocumentState::OriginalShape) {
				noteStage();
				(void)discardExtrusionPreview(Standard_True);
				return Standard_False;
			}
			applyStage = 10; noteStage();
			// Unknown state must not be visually rewritten as the old shape or
			// committed a second time while closed. Keep Apply enabled solely as
			// a retryable state-inspection action.
			_extrusion.rollbackFailed = Standard_False;
			_extrusion.commitOutcomeUnknown = Standard_True;
			return Standard_False;
		} catch (...) {
			applyStage = 100 + applyStage; noteStage();
			(void)discardExtrusionPreview(Standard_True);
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::cancelExtrusion() noexcept {
		if (!discardExtrusionPreview(Standard_True)) {
			return Standard_False;
		}
		clearExtrusionSelection();
		return Standard_True;
	}

	void DiscardSmoothEdgesFromMixedBevelPick(
		const TopoDS_Shape& theShape,
		std::vector<TopoDS_Edge>& theEdges,
		std::vector<Standard_Size>* theTopologyIndices = nullptr) {
		if (theEdges.size() < 2) return;
		TopTools_IndexedDataMapOfShapeListOfShape aFacesOfEdge;
		TopExp::MapShapesAndAncestors(
			theShape, TopAbs_EDGE, TopAbs_FACE, aFacesOfEdge);
		std::vector<TopoDS_Edge> aSharpEdges;
		std::vector<Standard_Size> aSharpTopologyIndices;
		aSharpEdges.reserve(theEdges.size());
		if (theTopologyIndices != nullptr) {
			aSharpTopologyIndices.reserve(theTopologyIndices->size());
		}
		for (Standard_Size anIndex = 0; anIndex < theEdges.size(); ++anIndex) {
			if (!IsSmoothBevelEdge(aFacesOfEdge, theEdges[anIndex])) {
				aSharpEdges.push_back(theEdges[anIndex]);
				if (theTopologyIndices != nullptr) {
					aSharpTopologyIndices.push_back((*theTopologyIndices)[anIndex]);
				}
			}
		}
		if (!aSharpEdges.empty()) {
			theEdges = std::move(aSharpEdges);
			if (theTopologyIndices != nullptr) {
				*theTopologyIndices = std::move(aSharpTopologyIndices);
			}
		}
	}

#ifdef DEBUG
	Standard_Boolean ShapeInteractor::debugBeginShellSelection(
		const Handle(AIS_Shape)& presentation,
		const TopoDS_Face& face) noexcept {
		FaceOperationSourceProof proof;
		return TryPrepareFaceOperationSource(
			myContext,
			myDoc,
			presentation,
			face,
			ShellOperationController::kMaximumSourceTopologyNodes,
			ShellOperationController::kMaximumStyledSubshapeLabels,
			proof, Standard_True)
			&& beginShellSelectionImpl(proof);
	}

    Standard_Boolean ShapeInteractor::debugBeginShellSelection(
        const std::string& entityIdentifier,
        const std::vector<Standard_Size>& indices) noexcept {
        if (myContext.IsNull() || myDoc.IsNull() || entityIdentifier.empty()
            || indices.empty() || indices.size() > ShellOperationController::kMaximumOpeningFaces)
            return Standard_False;
        try {
            if (hasActiveShell() && !cancelShell()) return Standard_False;
            Handle(AIS_Shape) presentation;
            AIS_ListOfInteractive displayed;
            myContext->DisplayedObjects(AIS_KOI_Shape, -1, displayed);
            for (AIS_ListIteratorOfListOfInteractive object(displayed); object.More(); object.Next()) {
                const TDF_Label label = myDoc->ShapeLabel(object.Value());
                if (label.IsNull() || myDoc->EntityIdentifierForLabel(label) != entityIdentifier) continue;
                const auto candidate = Handle(AIS_Shape)::DownCast(object.Value());
                if (!presentation.IsNull() || candidate.IsNull()) return Standard_False;
                presentation = candidate;
            }
            if (presentation.IsNull()) return Standard_False;
            std::vector<TopoDS_Face> faces;
            for (const auto index : indices) {
                TopoDS_Face face;
                if (!TryResolveCanonicalFaceTopologyIndexBounded(presentation->Shape(), index,
                        ShellOperationController::kMaximumSourceTopologyNodes, face)) return Standard_False;
                faces.push_back(face);
            }
            FaceOperationSourceProof proof;
            return TryPrepareShellOperationSource(myContext, myDoc, presentation, faces, proof)
                && beginShellSelectionImpl(proof);
        } catch (...) {
            return Standard_False;
        }
    }

	ShellPreviewDebugState ShapeInteractor::debugShellState() const noexcept {
		return _shellController == nullptr
			? ShellPreviewDebugState()
			: _shellController->debugPreviewState();
	}

	void ShapeInteractor::debugSetShellWorkerBlocked(
		const Standard_Boolean blocked) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetWorkerBlocked(blocked);
		}
	}

	void ShapeInteractor::debugSetMaximumShellCaptureTopologyNodes(
		const Standard_Size limit) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetMaximumCaptureTopologyNodes(limit);
		}
	}

	void ShapeInteractor::debugSetMaximumShellResultTopologyNodes(
		const Standard_Size limit) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetMaximumResultTopologyNodes(limit);
		}
	}

	void ShapeInteractor::debugSetShellTransactionFailureCount(
		const Standard_Size count) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetTransactionFailureCount(count);
		}
	}

	void ShapeInteractor::debugSetShellAbortFailureCount(
		const Standard_Size count) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetAbortFailureCount(count);
		}
	}

	void ShapeInteractor::debugSetShellPreviewEraseFailureCount(
		const Standard_Size count) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetPreviewEraseFailureCount(count);
		}
	}

	void ShapeInteractor::debugSetShellCommitMode(
		const Standard_Integer mode) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetCommitMode(mode);
		}
	}

	void ShapeInteractor::debugSetShellPostCommitInspectFailureCount(
		const Standard_Size count) noexcept {
		if (_shellController != nullptr) {
			_shellController->debugSetPostCommitInspectFailureCount(count);
		}
	}

	Standard_Boolean
	ShapeInteractor::debugMutateShellSourcePersistedTransform() noexcept {
		return _shellController != nullptr
			&& _shellController->debugMutateSourcePersistedTransform();
	}

	Standard_Boolean
	ShapeInteractor::debugMutateShellSourcePersistedShape() noexcept {
		return _shellController != nullptr
			&& _shellController->debugMutateSourcePersistedShape();
	}

	Standard_Boolean ShapeInteractor::debugBeginExtrusionSelection(
		const Handle(AIS_Shape)& presentation,
		const TopoDS_Face& face) noexcept {
		FaceOperationSourceProof proof;
		return TryPrepareFaceOperationSource(
			myContext,
			myDoc,
			presentation,
			face,
			kMaximumExtrusionSourceOccurrences,
			ShellOperationController::kMaximumStyledSubshapeLabels,
			proof, Standard_True, Standard_True, Standard_True)
			&& beginExtrusionSelectionImpl(proof);
	}

		ExtrusionDebugState ShapeInteractor::debugExtrusionState() const noexcept {
		ExtrusionDebugState state;
		try {
			OCC_CATCH_SIGNALS
			state.selectionReady = _extrusion.IsReady();
			state.previewActive = hasExtrusionPreview();
			state.canApply = canApplyExtrusion();
			state.resolutionRetryable =
				canRetryExtrusionResolution();
			const Handle(TDocStd_Document) aDocument = myDoc.IsNull()
				? Handle(TDocStd_Document)()
				: myDoc->Document();
			state.commandOpen = !aDocument.IsNull()
				&& aDocument->HasOpenCommand();
			state.lastApplySucceeded = _lastExtrusionApplySucceeded;
			state.distance = _extrusion.distance;
			state.sourceSubshapeCount = _extrusion.sourceSubshapeCount;
			state.profileEdgeCount = _extrusion.profileEdgeCount;
			state.candidateSubshapeCount = _extrusion.IsReady()
				? _extrusion.candidateSubshapeCount
				: _lastExtrusionResultSubshapeCount;
			state.candidateSolidCount = _extrusion.IsReady()
				? _extrusion.candidateSolidCount
				: _lastExtrusionResultSolidCount;
			state.lastFailureStage = _lastExtrusionFailureStage;
			state.lastApplyFailureStage = _lastExtrusionApplyFailureStage;
			state.lastFeatureStatus = _lastExtrusionFeatureStatus;
			state.lastCandidateShapeType =
				_lastExtrusionCandidateShapeType;
			state.rawDirectChildCount =
				_lastExtrusionRawDirectChildCount;
			state.rawDirectChildShapeType =
				_lastExtrusionRawDirectChildShapeType;
			state.historyHasModified =
				_lastExtrusionHistoryHasModified;
			state.historyHasGenerated =
				_lastExtrusionHistoryHasGenerated;
			state.historyFaceDeleted =
				_lastExtrusionHistoryFaceDeleted;
			state.candidateVolume = _lastExtrusionCandidateVolume;
			state.candidateMinX = _lastExtrusionCandidateBounds[0];
			state.candidateMinY = _lastExtrusionCandidateBounds[1];
			state.candidateMinZ = _lastExtrusionCandidateBounds[2];
			state.candidateMaxX = _lastExtrusionCandidateBounds[3];
			state.candidateMaxY = _lastExtrusionCandidateBounds[4];
			state.candidateMaxZ = _lastExtrusionCandidateBounds[5];
		} catch (...) {
			// DEBUG telemetry is strictly observational and must never terminate
			// a test host if OCCT reports a signal or document access failure.
		}
			return state;
		}

		Standard_Boolean ShapeInteractor::debugBeginBevelSelection(
			const Handle(AIS_Shape)& presentation,
			const std::vector<Standard_Size>& edgeTopologyIndices) noexcept {
			return debugBeginBevelSelection(
				std::vector<Handle(AIS_Shape)>{presentation},
				std::vector<std::vector<Standard_Size>>{
					edgeTopologyIndices});
		}

		Standard_Boolean ShapeInteractor::debugBeginBevelSelection(
			const std::vector<Handle(AIS_Shape)>& presentations,
			const std::vector<std::vector<Standard_Size>>&
				edgeTopologyIndices) noexcept {
			if (_bevelController == nullptr || presentations.empty()
				|| presentations.size() != edgeTopologyIndices.size()
				|| presentations.size()
					> BevelOperationController::kMaxSourceBodies) {
				return Standard_False;
			}
			try {
				OCC_CATCH_SIGNALS
				std::vector<BevelSourceSelection> aSources;
				aSources.reserve(presentations.size());
				Standard_Size anAggregateEdgeCount = 0;
				Standard_Size anAggregateTopologyCount = 0;
				const Standard_Size anAggregateTopologyLimit =
					_bevelController->maximumCaptureTopologyNodes();
				const Standard_Size aPerSourceTopologyLimit = std::min(
					BevelOperationController::kMaxSourceTopologyNodes,
					anAggregateTopologyLimit);
				for (Standard_Size aSourceIndex = 0;
					 aSourceIndex < presentations.size(); ++aSourceIndex) {
					const Handle(AIS_Shape)& aPresentation =
						presentations[aSourceIndex];
					const std::vector<Standard_Size>& aTopologyIndices =
						edgeTopologyIndices[aSourceIndex];
					if (aPresentation.IsNull()
						|| aPresentation->Shape().IsNull()
						|| aTopologyIndices.empty()
						|| aTopologyIndices.size()
							> BevelOperationController::MaxSelectedEdges()
						|| anAggregateEdgeCount
							> BevelOperationController::MaxSelectedEdges()
								- aTopologyIndices.size()) {
						return Standard_False;
					}
					anAggregateEdgeCount += aTopologyIndices.size();
					Standard_Size aSourceTopologyCount = 0;
					if (!ConsumeBevelSourceTopologyBudget(
							aPresentation->Shape(),
							aPerSourceTopologyLimit,
							anAggregateTopologyLimit,
							anAggregateTopologyCount,
							aSourceTopologyCount)) {
						return Standard_False;
					}
					// The occurrence proof above intentionally precedes this map.
					TopTools_IndexedMapOfShape anEdges;
					TopExp::MapShapes(
						aPresentation->Shape(), TopAbs_EDGE, anEdges);
					std::vector<TopoDS_Edge> aCaptured;
					aCaptured.reserve(aTopologyIndices.size());
					std::set<Standard_Size> aUniqueIndices;
					for (const Standard_Size anIndex : aTopologyIndices) {
						if (anIndex
								>= static_cast<Standard_Size>(anEdges.Extent())
							|| !aUniqueIndices.insert(anIndex).second) {
							return Standard_False;
						}
						aCaptured.push_back(TopoDS::Edge(
							anEdges(static_cast<Standard_Integer>(anIndex + 1))));
					}
					std::vector<Standard_Size> aCapturedTopologyIndices =
						aTopologyIndices;
					DiscardSmoothEdgesFromMixedBevelPick(
						aPresentation->Shape(), aCaptured,
						&aCapturedTopologyIndices);
					BevelSourceSelection aSource;
					aSource.original = aPresentation;
					aSource.documentLabel = myDoc->ShapeLabel(aPresentation);
					aSource.edges = std::move(aCaptured);
					aSource.edgeTopologyIndices =
						std::move(aCapturedTopologyIndices);
					aSource.selectionMode =
						AIS_Shape::SelectionMode(_topAbsSelMode);
					if (!captureRetainedBevelSource(aSource)) {
						return Standard_False;
					}
					aSources.push_back(std::move(aSource));
				}
				return _bevelController->begin(aSources);
			} catch (...) {
				return Standard_False;
			}
		}

		BevelPreviewDebugState ShapeInteractor::debugBevelState() const noexcept {
			return _bevelController == nullptr
				? BevelPreviewDebugState()
				: _bevelController->debugPreviewState();
		}

		void ShapeInteractor::debugSetBevelWorkerBlocked(
			const Standard_Boolean blocked) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetWorkerBlocked(blocked);
			}
		}

		void ShapeInteractor::debugSetMaximumBevelCaptureTopologyNodes(
			const Standard_Size limit) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetMaximumCaptureTopologyNodes(limit);
			}
		}

		void ShapeInteractor::debugSetMaximumBevelResultTopologyNodes(
			const Standard_Size limit) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetMaximumResultTopologyNodes(limit);
			}
		}

		void ShapeInteractor::debugSetMaximumBevelResultSolids(
			const Standard_Size limit) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetMaximumResultSolids(limit);
			}
		}

		void ShapeInteractor::debugSetBevelTransactionFailureCount(
			const Standard_Size count) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetTransactionFailureCount(count);
			}
		}

		void ShapeInteractor::debugSetBevelCancelDiscardFailureCount(
			const Standard_Size count) noexcept {
			if (_bevelController != nullptr) {
				_bevelController->debugSetCancelDiscardFailureCount(count);
			}
		}

		Standard_Boolean
		ShapeInteractor::debugMutateFirstBevelSourcePersistedTransform() noexcept {
			return _bevelController != nullptr
				&& _bevelController
					->debugMutateFirstSourcePersistedTransform();
		}
#endif

	Standard_Boolean ShapeInteractor::captureRetainedBevelSource(
		BevelSourceSelection& theSelection) const noexcept {
		if (myDoc.IsNull() || theSelection.documentLabel.IsNull()
			|| theSelection.original.IsNull()
			|| theSelection.original->Shape().IsNull()) {
			return Standard_False;
		}
		try {
			const OcctRetainedRecipeCoverage aCoverage =
				myDoc->RetainedRecipeCoverageForLabel(
					theSelection.documentLabel);
			if (aCoverage == OcctRetainedRecipeCoverage::Absent) {
				return Standard_True;
			}
			// A fresh Join/Cut result: bevelled as a plain solid, its Boolean record baked in
			// the Bevel command (no retained treatment capture).
			TDF_Label aBooleanRecord;
			if (myDoc->BooleanResultRecordForBake(theSelection.documentLabel, aBooleanRecord)) {
				theSelection.retainedCapture.reset();
				return Standard_True;
			}
			// A standalone saved Hole, or an ordinary saved Join/Cut (a drilled
			// plate after its keyhole Cut), takes the plain route: the controller
			// bakes that record inside its Apply command and Undo restores it.
			if (aCoverage
					== OcctRetainedRecipeCoverage::PresentOutsideP4Coverage
				&& myDoc->CanBakeRecordForFaceEdit(
					theSelection.documentLabel)) {
				theSelection.retainedCapture.reset();
				return Standard_True;
			}
			// Spin Bevel (CTO 1 Dec 07:00): a part made with Spin is bevelled as the
			// solid it is; its Spin record stays, not current after the Apply. Also
			// when that record is already not current (a second Bevel, or after a
			// stretch; CTO 1 Dec 10:50).
			Standard_Boolean aSpinCurrent = Standard_False;
			if ((aCoverage == OcctRetainedRecipeCoverage::CurrentProfile
					|| aCoverage
						== OcctRetainedRecipeCoverage::PresentOutsideP4Coverage)
				&& myDoc->IsSpunProfileForPlainBevel(
					theSelection.documentLabel, aSpinCurrent)) {
				theSelection.retainedCapture.reset();
				return Standard_True;
			}
			if ((aCoverage != OcctRetainedRecipeCoverage::CurrentProfile
					&& aCoverage
						!= OcctRetainedRecipeCoverage::PresentOutsideP4Coverage)
				|| !_retainedBevelAdapter) {
				return Standard_False;
			}
			retained_edge_treatment::Refusal aRefusal;
			theSelection.retainedCapture = _retainedBevelAdapter
				.CaptureRetainedBevelSelection(
					theSelection.documentLabel,
					theSelection.original->Shape(),
					theSelection.edges,
					aRefusal);
			return bool(theSelection.retainedCapture);
		} catch (...) {
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::tryCaptureBevelSelection(
		std::vector<BevelSourceSelection>& theSelection,
		Standard_Boolean* theOverEdgeLimit,
		Standard_Boolean* theTooDetailed,
		Standard_Boolean* theAllRound) const noexcept {
		theSelection.clear();
		if (theOverEdgeLimit != nullptr) {
			*theOverEdgeLimit = Standard_False;
		}
		if (theTooDetailed != nullptr) {
			*theTooDetailed = Standard_False;
		}
		if (theAllRound != nullptr) {
			*theAllRound = Standard_False;
		}
		if (myContext.IsNull() || myDoc.IsNull()
			|| _bevelController == nullptr
			|| !selectionModeAuthorityIsExact()) {
			return Standard_False;
		}

		TopAbs_ShapeEnum anExpectedOwnerType = TopAbs_SHAPE;
		switch (getSelectionMode()) {
			case ShapeSelectionMode::WholeShape:
				anExpectedOwnerType = TopAbs_SHAPE;
				break;
			case ShapeSelectionMode::Face:
				anExpectedOwnerType = TopAbs_FACE;
				break;
			case ShapeSelectionMode::Edge:
				anExpectedOwnerType = TopAbs_EDGE;
				break;
			case ShapeSelectionMode::Vertex:
			case ShapeSelectionMode::Wire:
				return Standard_False;
		}
		if (_topAbsSelMode != anExpectedOwnerType) {
			return Standard_False;
		}

		struct CapturedSource {
			Handle(AIS_Shape) presentation;
			// The solid Bevel works on, and the shape the part shows (a
			// compound around that solid for a Ramp).
			TopoDS_Shape shape;
			TopoDS_Shape presentedShape;
			BevelSourceSelection selection;
			TopTools_IndexedMapOfShape edges;
			TopTools_IndexedMapOfShape faces;
			TopTools_IndexedMapOfShape selectedTopology;
			// Built once per part, on first need (CTO 22 Nov 22:05).
			TopTools_IndexedDataMapOfShapeListOfShape facesOfEdge;
			bool facesOfEdgeMapped = false;
		};

		try {
			OCC_CATCH_SIGNALS
			const Handle(TDocStd_Document) aDocument = myDoc->Document();
			if (aDocument.IsNull() || aDocument->HasOpenCommand()
				|| aDocument->GetUndoLimit() == 0) {
				return Standard_False;
			}
			std::vector<std::unique_ptr<CapturedSource>> aSources;
			aSources.reserve(BevelOperationController::kMaxSourceBodies);
			Standard_Size aRawOwnerCount = 0;
			Standard_Size anAggregateTopologyCount = 0;
			Standard_Size anAggregateEdgeCount = 0;
			const Standard_Size anAggregateTopologyLimit =
				_bevelController->maximumCaptureTopologyNodes();
			const Standard_Size aPerSourceTopologyLimit = std::min(
				BevelOperationController::kMaxSourceTopologyNodes,
				anAggregateTopologyLimit);

			for (myContext->InitSelected(); myContext->MoreSelected();
				 myContext->NextSelected()) {
				if (++aRawOwnerCount
					> BevelOperationController::MaxSelectedEdges()) {
					return Standard_False;
				}
				const Handle(SelectMgr_EntityOwner) anOwner =
					myContext->SelectedOwner();
				const Handle(AIS_InteractiveObject) aSelectedInteractive =
					myContext->SelectedInteractive();
				const Handle(StdSelect_BRepOwner) aBRepOwner =
					Handle(StdSelect_BRepOwner)::DownCast(anOwner);
				const Handle(AIS_Shape) aPresentation =
					Handle(AIS_Shape)::DownCast(aSelectedInteractive);
				if (anOwner.IsNull() || !anOwner->HasSelectable()
					|| aSelectedInteractive.IsNull()
					|| aBRepOwner.IsNull() || !aBRepOwner->IsSelected()
					|| !aBRepOwner->HasShape()
					|| aPresentation.IsNull()
					|| aPresentation->Shape().IsNull()
					|| anOwner->Selectable() != aSelectedInteractive
					|| !myContext->IsDisplayed(aPresentation)) {
					return Standard_False;
				}

				CapturedSource* aSource = nullptr;
				for (const std::unique_ptr<CapturedSource>& aCandidate
					 : aSources) {
					if (aCandidate->presentation == aPresentation) {
						aSource = aCandidate.get();
						break;
					}
				}
				if (aSource == nullptr) {
					if (aSources.size()
						>= BevelOperationController::kMaxSourceBodies) {
						return Standard_False;
					}
					// R9-C3 Ramp (CTO 23 Nov 00:55): a part stored as a compound around
					// its one solid (a Ramp, an App Store 5.34.1 Union) is bevelled on
					// that solid, as the controller does (BevelOperationController).
					const TopoDS_Shape aPresentedShape = aPresentation->Shape();
					TopoDS_Shape aShape = aPresentedShape;
					while (!aShape.IsNull() && aShape.ShapeType() == TopAbs_COMPOUND) {
						TopoDS_Iterator anOnly(aShape);
						if (!anOnly.More()) break;
						const TopoDS_Shape aChild = anOnly.Value();
						anOnly.Next();
						if (anOnly.More()) break;
						aShape = aChild;
					}
					const TDF_Label aLabel = myDoc->ShapeLabel(aPresentation);
					const TopoDS_Shape aStoredShape =
						XCAFDoc_ShapeTool::GetShape(aLabel);
					Standard_Size aSourceTopologyCount = 0;
					if (aShape.ShapeType() != TopAbs_SOLID
						|| aLabel.IsNull()
						|| aLabel.Data() != aDocument->GetData()
						|| !IsBRepModelingLabel(myDoc, aLabel, Standard_True)
						|| !myDoc->IsPresentationEditable(aPresentation)
						|| aStoredShape.IsNull()
						|| !aStoredShape.IsEqual(aPresentedShape)) {
						return Standard_False;
					}
					if (!ConsumeBevelSourceTopologyBudget(
							aShape,
							aPerSourceTopologyLimit,
							anAggregateTopologyLimit,
							anAggregateTopologyCount,
							aSourceTopologyCount)) {
						// CTO 23 Nov 00:55 (3b): a solid part past Bevel's piece budget
						// keeps Bevel offered, dimmed with the same reason as the
						// edge limit.
#ifdef DEBUG
						{
							Standard_Size aFull = 0, aFaces = 0, anEdges = 0;
							std::vector<TopoDS_Shape> aPending{aShape};
							while (!aPending.empty() && aFull < 1'000'000) {
								const TopoDS_Shape aCurrent = aPending.back();
								aPending.pop_back();
								++aFull;
								if (aCurrent.ShapeType() == TopAbs_FACE) ++aFaces;
								if (aCurrent.ShapeType() == TopAbs_EDGE) ++anEdges;
								for (TopoDS_Iterator aChild(aCurrent, Standard_True, Standard_True);
									 aChild.More(); aChild.Next()) {
									aPending.push_back(aChild.Value());
								}
							}
							fprintf(stderr, "BEVEL_BUDGET too detailed: pieces=%zu (per part %zu, all %zu) faces=%zu edgeUses=%zu\n",
								static_cast<size_t>(aFull), static_cast<size_t>(aPerSourceTopologyLimit),
								static_cast<size_t>(anAggregateTopologyLimit), static_cast<size_t>(aFaces),
								static_cast<size_t>(anEdges));
						}
#endif
						if (theOverEdgeLimit != nullptr) {
							*theOverEdgeLimit = Standard_True;
						}
						if (theTooDetailed != nullptr) {
							*theTooDetailed = Standard_True;
						}
						return Standard_False;
					}

					auto aCaptured = std::make_unique<CapturedSource>();
					aCaptured->presentation = aPresentation;
					aCaptured->shape = aShape;
					aCaptured->presentedShape = aPresentedShape;
					aCaptured->selection.original = aPresentation;
					aCaptured->selection.documentLabel = aLabel;
					aCaptured->selection.selectionMode =
						AIS_Shape::SelectionMode(_topAbsSelMode);
					// The occurrence cap above deliberately precedes these maps.
					TopExp::MapShapes(aShape, TopAbs_EDGE, aCaptured->edges);
					if (aCaptured->edges.IsEmpty()) {
						return Standard_False;
					}
					if (_topAbsSelMode == TopAbs_FACE) {
						TopExp::MapShapes(aShape, TopAbs_FACE, aCaptured->faces);
						if (aCaptured->faces.IsEmpty()) {
							return Standard_False;
						}
					}
					aSource = aCaptured.get();
					aSources.push_back(std::move(aCaptured));
				}

				const TopoDS_Shape anOwnedShape = aBRepOwner->Shape();
				TopoDS_Shape aCanonicalSelectedShape;
				if (_topAbsSelMode == TopAbs_SHAPE) {
					if (!anOwnedShape.IsEqual(aSource->presentedShape)) {
						return Standard_False;
					}
					aCanonicalSelectedShape = aSource->shape;
				} else if (_topAbsSelMode == TopAbs_FACE) {
					if (anOwnedShape.ShapeType() != TopAbs_FACE) {
						return Standard_False;
					}
					const Standard_Integer anIndex =
						aSource->faces.FindIndex(anOwnedShape);
					if (anIndex <= 0) {
						return Standard_False;
					}
					aCanonicalSelectedShape =
						aSource->faces.FindKey(anIndex);
					// Face-derived edges may be normalized only after proving the
					// selected Face owner's canonical orientation exactly.
					if (!aCanonicalSelectedShape.IsEqual(anOwnedShape)) {
						return Standard_False;
					}
				} else {
					if (anOwnedShape.ShapeType() != TopAbs_EDGE) {
						return Standard_False;
					}
					const Standard_Integer anIndex =
						aSource->edges.FindIndex(anOwnedShape);
					if (anIndex <= 0) {
						return Standard_False;
					}
					aCanonicalSelectedShape =
						aSource->edges.FindKey(anIndex);
					// Direct Edge selection preserves canonical orientation; unlike
					// Face/Object-derived edges it is never silently reversed.
					if (!aCanonicalSelectedShape.IsEqual(anOwnedShape)) {
						return Standard_False;
					}
				}
				if (aCanonicalSelectedShape.IsNull()
					|| aSource->selectedTopology.Contains(
						aCanonicalSelectedShape)) {
					return Standard_False;
				}
				aSource->selectedTopology.Add(aCanonicalSelectedShape);

				Standard_Size anOwnerEligibleEdgeCount = 0;
				Standard_Size anOwnerSmoothEdgeCount = 0;
				const auto captureEdge = [&](const TopoDS_Edge& anEdge) {
					const Standard_Integer anIndex =
						anEdge.IsNull() ? 0 : aSource->edges.FindIndex(anEdge);
					if (anIndex <= 0) {
						return Standard_False;
					}
					const TopoDS_Edge aCanonicalEdge = TopoDS::Edge(
						aSource->edges.FindKey(anIndex));
					if (aCanonicalEdge.IsNull()) {
						return Standard_False;
					}
					if (!IsBevelEdgeEligible(aCanonicalEdge)) {
						return Standard_True;
					}
					// R9-C3 (CTO 22 Nov 18:47): Object and Face mode take the sharp
					// edges only; where a round already meets a side no Bevel can
					// be made, and those edges used up the 64-edge limit. An edge
					// picked on its own is kept: its Bevel says why it cannot.
					if (_topAbsSelMode != TopAbs_EDGE) {
						if (!aSource->facesOfEdgeMapped) {
							TopExp::MapShapesAndAncestors(aSource->shape, TopAbs_EDGE,
								TopAbs_FACE, aSource->facesOfEdge);
							aSource->facesOfEdgeMapped = true;
						}
						if (IsSmoothBevelEdge(aSource->facesOfEdge, aCanonicalEdge)) {
							// A round made by Bevel meets another face; a seam that closes one
							// face on itself (a sphere, a cylinder's side) is not a round.
							const Standard_Integer aFacesIndex =
								aSource->facesOfEdge.FindIndex(aCanonicalEdge);
							if (aFacesIndex > 0) {
								const TopTools_ListOfShape& aFaces =
									aSource->facesOfEdge.FindFromIndex(aFacesIndex);
								if (aFaces.Extent() == 2
									&& !aFaces.First().IsSame(aFaces.Last())) {
									++anOwnerSmoothEdgeCount;
								}
							}
							return Standard_True;
						}
					}
					++anOwnerEligibleEdgeCount;
					for (const TopoDS_Edge& anExisting
						 : aSource->selection.edges) {
						if (anExisting.IsSame(aCanonicalEdge)) {
							return Standard_True;
						}
					}
					if (anAggregateEdgeCount
						>= BevelOperationController::MaxSelectedEdges()) {
						if (theOverEdgeLimit != nullptr) {
							*theOverEdgeLimit = Standard_True;
						}
						return Standard_False;
					}
					++anAggregateEdgeCount;
					aSource->selection.edges.push_back(aCanonicalEdge);
					return Standard_True;
				};

				if (_topAbsSelMode == TopAbs_EDGE) {
					if (!captureEdge(TopoDS::Edge(aCanonicalSelectedShape))) {
						return Standard_False;
					}
				} else {
					Standard_Size anEdgeOccurrenceCount = 0;
					for (TopExp_Explorer anEdge(
							 aCanonicalSelectedShape, TopAbs_EDGE);
						 anEdge.More(); anEdge.Next()) {
						if (++anEdgeOccurrenceCount
								> BevelOperationController::
									kMaxSourceTopologyNodes) {
							if (theOverEdgeLimit != nullptr) {
								*theOverEdgeLimit = Standard_True;
							}
							if (theTooDetailed != nullptr) {
								*theTooDetailed = Standard_True;
							}
							return Standard_False;
						}
						if (!captureEdge(TopoDS::Edge(anEdge.Current()))) {
							return Standard_False;
						}
					}
				}
				if (anOwnerEligibleEdgeCount == 0) {
					// Round 10 R10P-S1: every edge is already round (a cube after one round
					// Bevel). Bevel stays in the column, dimmed with its reason, instead of
					// leaving it.
					if (anOwnerSmoothEdgeCount > 0 && _topAbsSelMode != TopAbs_EDGE) {
						if (theOverEdgeLimit != nullptr) {
							*theOverEdgeLimit = Standard_True;
						}
						if (theAllRound != nullptr) {
							*theAllRound = Standard_True;
						}
					}
					return Standard_False;
				}
			}

			if (aRawOwnerCount == 0 || aSources.empty()
				|| anAggregateEdgeCount == 0) {
				return Standard_False;
			}
			std::vector<BevelSourceSelection> aResult;
			aResult.reserve(aSources.size());
			for (const std::unique_ptr<CapturedSource>& aSource : aSources) {
				if (aSource->selection.edges.empty()) {
					return Standard_False;
				}
				if (_topAbsSelMode == TopAbs_EDGE) {
					DiscardSmoothEdgesFromMixedBevelPick(
						aSource->shape, aSource->selection.edges);
				}
				BevelSourceSelection aSelection = aSource->selection;
				if (!captureRetainedBevelSource(aSelection)) {
					return Standard_False;
				}
				aResult.push_back(std::move(aSelection));
			}
			theSelection = std::move(aResult);
			return Standard_True;
		} catch (...) {
			theSelection.clear();
			return Standard_False;
		}
	}

	Standard_Boolean ShapeInteractor::canBeginBevelSelection() const noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		return tryCaptureBevelSelection(aSelection)
			&& _bevelController->canBegin(aSelection);
	}

	Standard_Boolean ShapeInteractor::bevelSelectionOverEdgeLimit() const noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		Standard_Boolean anOverLimit = Standard_False;
		return !tryCaptureBevelSelection(aSelection, &anOverLimit) && anOverLimit;
	}

	Standard_Boolean ShapeInteractor::bevelSelectionTooDetailed() const noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		Standard_Boolean aTooDetailed = Standard_False;
		return !tryCaptureBevelSelection(aSelection, nullptr, &aTooDetailed) && aTooDetailed;
	}

	Standard_Boolean ShapeInteractor::bevelSelectionAllRound() const noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		Standard_Boolean anAllRound = Standard_False;
		return !tryCaptureBevelSelection(aSelection, nullptr, nullptr, &anAllRound) && anAllRound;
	}

	Standard_Boolean ShapeInteractor::canBeginRoundSelection() const noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		return tryCaptureBevelSelection(aSelection)
			&& aSelection.size() == 1
			&& _bevelController->canBeginRound(aSelection);
	}

	Standard_Boolean
	ShapeInteractor::beginRoundSelectionFromCurrentSelection() noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		if (!tryCaptureBevelSelection(aSelection)
			|| aSelection.size() != 1
			|| !_bevelController->beginRound(aSelection)) {
			return Standard_False;
		}
		_detectedEdges.clear();
		_detectedEdges.resize(1);
		return Standard_True;
	}

	Standard_Boolean ShapeInteractor::setRoundRadiusForSelection(
		const Standard_Real radius) noexcept {
		return _bevelController != nullptr
			&& _bevelController->setRoundRadius(radius);
	}

	Standard_Real ShapeInteractor::roundMetersPerUnit() const noexcept {
		return _bevelController == nullptr
			? 0.0 : _bevelController->roundMetersPerUnit();
	}

	Standard_Real ShapeInteractor::roundMaximumRadiusMM() const noexcept {
		return _bevelController == nullptr
			? 0.0 : _bevelController->roundMaximumRadiusMM();
	}

	Standard_Real ShapeInteractor::bevelMetersPerUnit() const noexcept {
		return _bevelController == nullptr
			? 0.0 : _bevelController->bevelMetersPerUnit();
	}

	BevelFailureObservation
	ShapeInteractor::roundFailureObservation() const noexcept {
		return _bevelController == nullptr
			? BevelFailureObservation{}
			: _bevelController->failureObservation();
	}

	Standard_Boolean
	ShapeInteractor::beginBevelSelectionFromCurrentSelection() noexcept {
		if (_bevelController == nullptr) {
			return Standard_False;
		}
		std::vector<BevelSourceSelection> aSelection;
		if (!tryCaptureBevelSelection(aSelection)
			|| !_bevelController->begin(aSelection)) {
			// Core3DViewer calls this after every in-tool selection toggle. Once
			// the live selection is invalid/empty, a pristine Selecting ledger is
			// no longer authoritative. Retained preview states are never retired.
			if (_bevelController->retireIdleSelectingSelection()) {
				_detectedEdges.clear();
			}
			return Standard_False;
		}
		_detectedEdges.clear();
		_detectedEdges.resize(aSelection.size());
		return Standard_True;
	}

	Standard_Boolean ShapeInteractor::setChamferValueForSelection(
		const Standard_Real value) {
		return _bevelController != nullptr
			&& _bevelController->setValue(value / 100.0);
	}

	BevelApplyResult ShapeInteractor::applyBevel() noexcept {
		const BevelApplyResult aResult = _bevelController == nullptr
			? BevelApplyResult::NoChange
			: _bevelController->apply();
		if (aResult != BevelApplyResult::NoChange) {
			_detectedEdges.clear();
		}
		return aResult;
	}

	Standard_Boolean ShapeInteractor::canApplyBevel() const noexcept {
		return _bevelController != nullptr && _bevelController->canApply();
	}

	Standard_Boolean ShapeInteractor::hasActiveBevel() const noexcept {
		return _bevelController != nullptr
			&& _bevelController->hasActiveOperation();
	}

	Standard_Boolean ShapeInteractor::isBevelSelectionFrozen() const noexcept {
		return _bevelController != nullptr
			&& _bevelController->isSelectionFrozen();
	}

	BevelPreviewState ShapeInteractor::bevelPreviewState() const noexcept {
		return _bevelController == nullptr
			? BevelPreviewState::Selecting
			: _bevelController->previewState();
	}

	std::uint64_t ShapeInteractor::bevelPreviewGeneration() const noexcept {
		return _bevelController == nullptr
			? 0
			: _bevelController->previewGeneration();
	}

	Standard_Boolean ShapeInteractor::captureBevelPreview(
		BevelPreviewCapture& capture) const noexcept {
		return _bevelController != nullptr
			&& _bevelController->capturePreview(capture);
	}

	void ShapeInteractor::setBevelPreviewStateChangedCallback(
		std::function<void()> callback) {
		if (_bevelController != nullptr) {
			_bevelController->setPreviewStateChangedCallback(
				std::move(callback));
		}
	}

	void ShapeInteractor::setRetainedBevelAdapter(
		RetainedBevelAdapter adapter) noexcept {
		_retainedBevelAdapter = std::move(adapter);
		if (_bevelController != nullptr) {
			_bevelController->setRetainedAdapter(_retainedBevelAdapter);
		}
	}

	Standard_Boolean ShapeInteractor::cancelChamfer() noexcept {
		const Standard_Boolean didCancel = _bevelController == nullptr
			|| _bevelController->cancel();
		if (didCancel) {
			_detectedEdges.clear();
		}
		return didCancel;
	}

	Standard_Boolean ShapeInteractor::resetWireframeTemplateShape() noexcept {
		// Legacy call sites use this when deselecting or changing tools. Those
		// lifecycle edges are Cancel, never an implicit geometry commit.
		return cancelChamfer();
	}

    Standard_Size ShapeInteractor::saveSelectionEdges(bool preventRechamfer) {
		// The frozen v1 contract always rejects already-ineligible topology.
		// Keep the legacy parameter ABI, but do not let it weaken admission.
		(void)preventRechamfer;
		return beginBevelSelectionFromCurrentSelection()
			? static_cast<Standard_Size>(_detectedEdges.size())
			: 0;
	}

	    const size_t ShapeInteractor::getNumberOfDetectedEdges() const {
	        return _detectedEdges.size();
	    }

#ifdef DEBUG
    TopologySelectionDebugState
    ShapeInteractor::debugTopologySelectionState() const noexcept
    {
        TopologySelectionDebugState state;
        state.acceptedMode = _previousSelectionMode;
        if (myContext.IsNull() || myDoc.IsNull()
            || myDoc->Document().IsNull()) {
            return state;
        }

        const auto kindMatchesMode = [](const ShapeSelectionMode mode,
                                        const TopologySelectionDebugElementKind
                                            kind) noexcept {
            switch (mode) {
                case ShapeSelectionMode::WholeShape:
                    return kind
                        == TopologySelectionDebugElementKind::Object;
                case ShapeSelectionMode::Face:
                    return kind == TopologySelectionDebugElementKind::Face;
                case ShapeSelectionMode::Edge:
                    return kind == TopologySelectionDebugElementKind::Edge;
                case ShapeSelectionMode::Vertex:
                    return kind
                        == TopologySelectionDebugElementKind::Vertex;
                case ShapeSelectionMode::Wire:
                    return false;
            }
            return false;
        };
        const auto clearSingleSelection = [&state]() noexcept {
            state.selectedKind =
                TopologySelectionDebugElementKind::None;
            state.topologyIndex = -1;
            state.representation = OcctGeometryRepresentation::Invalid;
            state.entityIdentifier.clear();
            state.singleSelectionExact = Standard_False;
        };

        try {
            OCC_CATCH_SIGNALS
            state.hasDetected = myContext->HasDetected();
            if (!selectionModeAuthorityIsExact()) {
                return state;
            }
            Standard_Boolean allSelectionsMatchMode = Standard_True;
            for (myContext->InitSelected(); myContext->MoreSelected();
                 myContext->NextSelected()) {
                ++state.rawSelectedOwnerCount;
                const Handle(SelectMgr_EntityOwner) owner =
                    myContext->SelectedOwner();
                const Handle(AIS_Shape) presentation =
                    Handle(AIS_Shape)::DownCast(
                        myContext->SelectedInteractive());
                if (owner.IsNull() || !owner->HasSelectable()
                    || presentation.IsNull()
                    || presentation->Shape().IsNull()
                    || owner->Selectable() != presentation) {
                    ++state.invalidSelectedOwnerCount;
                    allSelectionsMatchMode = Standard_False;
                    continue;
                }

                const TDF_Label label = myDoc->ShapeLabel(presentation);
                if (label.IsNull()) {
                    ++state.invalidSelectedOwnerCount;
                    allSelectionsMatchMode = Standard_False;
                    continue;
                }
                const OcctGeometryRepresentation representation =
                    myDoc->GeometryRepresentationForLabel(label);
                const std::string entityIdentifier =
                    myDoc->EntityIdentifierForLabel(label);
                if (representation
                        == OcctGeometryRepresentation::Invalid
                    || entityIdentifier.empty()) {
                    ++state.invalidSelectedOwnerCount;
                    allSelectionsMatchMode = Standard_False;
                    continue;
                }

                TopologySelectionDebugElementKind kind =
                    TopologySelectionDebugElementKind::None;
                Standard_Integer topologyIndex = -1;
                Standard_Boolean exact = Standard_False;
                if (_previousSelectionMode
                    == ShapeSelectionMode::WholeShape) {
                    // Object identity is the accepted selection authority, not
                    // the root TopoDS type. A valid BRep definition may itself
                    // be a Face, Wire, Edge, or Vertex and still represents one
                    // document object in WholeShape mode.
                    kind = TopologySelectionDebugElementKind::Object;
                    topologyIndex = 0;
                    exact = Standard_True;
                } else if (representation
                    != OcctGeometryRepresentation::TriangleMesh) {
                    const Handle(StdSelect_BRepOwner) brepOwner =
                        Handle(StdSelect_BRepOwner)::DownCast(owner);
                    if (!brepOwner.IsNull() && brepOwner->HasShape()) {
                        const TopoDS_Shape selectedShape = brepOwner->Shape();
                        TopAbs_ShapeEnum topologyType = TopAbs_SHAPE;
                        switch (_previousSelectionMode) {
                            case ShapeSelectionMode::Face:
                                kind =
                                    TopologySelectionDebugElementKind::Face;
                                topologyType = TopAbs_FACE;
                                break;
                            case ShapeSelectionMode::Edge:
                                kind =
                                    TopologySelectionDebugElementKind::Edge;
                                topologyType = TopAbs_EDGE;
                                break;
                            case ShapeSelectionMode::Vertex:
                                kind =
                                    TopologySelectionDebugElementKind::Vertex;
                                topologyType = TopAbs_VERTEX;
                                break;
                            case ShapeSelectionMode::WholeShape:
                            case ShapeSelectionMode::Wire:
                                break;
                        }
                        if (topologyType != TopAbs_SHAPE
                            && selectedShape.ShapeType() == topologyType) {
                            TopTools_IndexedMapOfShape topology;
                            Standard_Size visitedOccurrences = 0;
                            for (TopExp_Explorer item(
                                     presentation->Shape(), topologyType);
                                 item.More(); item.Next()) {
                                if (++visitedOccurrences
                                        > ShellOperationController::
                                            kMaximumSourceTopologyNodes) {
                                    break;
                                }
                                topology.Add(item.Current());
                                if (!item.Current().IsSame(selectedShape)) {
                                    continue;
                                }
                                const Standard_Integer oneBasedIndex =
                                    topology.FindIndex(selectedShape);
                                if (oneBasedIndex > 0) {
                                    topologyIndex = oneBasedIndex - 1;
                                    exact = topology.FindKey(oneBasedIndex)
                                        .IsEqual(selectedShape);
                                }
                                break;
                            }
                        }
                    }
                }

                ++state.selectedCount;
                allSelectionsMatchMode = allSelectionsMatchMode
                    && kindMatchesMode(_previousSelectionMode, kind);
                if (state.selectedCount == 1) {
                    state.selectedKind = kind;
                    state.topologyIndex = topologyIndex;
                    state.representation = representation;
                    state.entityIdentifier = entityIdentifier;
                    state.singleSelectionExact = exact;
                }
            }

            if (state.rawSelectedOwnerCount != 1
                || state.selectedCount != 1
                || state.invalidSelectedOwnerCount != 0) {
                clearSingleSelection();
            }
            state.selectionMatchesMode = allSelectionsMatchMode;
            state.ready = Standard_True;
            return state;
        } catch (...) {
            TopologySelectionDebugState failed;
            failed.acceptedMode = _previousSelectionMode;
            return failed;
        }
    }
#endif

    ShapeSelectionModeChangeResult ShapeInteractor::setSelectionMode(
        const ShapeSelectionMode mode) noexcept
    {
        if (!myDoc.IsNull()) myDoc->ObserveNativePlanningInteraction();
        if (myContext.IsNull() || myDoc.IsNull()
            || myDoc->Document().IsNull()) {
            return ShapeSelectionModeChangeResult::NotReady;
        }

        TopAbs_ShapeEnum selectionShapeType = TopAbs_SHAPE;
        switch (mode) {
            case ShapeSelectionMode::WholeShape:
                selectionShapeType = TopAbs_SHAPE;
                break;
            case ShapeSelectionMode::Face:
                selectionShapeType = TopAbs_FACE;
                break;
            case ShapeSelectionMode::Edge:
                selectionShapeType = TopAbs_EDGE;
                break;
            case ShapeSelectionMode::Vertex:
                selectionShapeType = TopAbs_VERTEX;
                break;
            case ShapeSelectionMode::Wire:
                selectionShapeType = TopAbs_WIRE;
                break;
            default:
                return ShapeSelectionModeChangeResult::Unsupported;
        }
        if (_previousSelectionMode == mode
            && selectionModeAuthorityIsExact()) {
            return ShapeSelectionModeChangeResult::Succeeded;
        }

        // Resolve the retained Bevel presentation before touching any active
        // selection mode. The committed originals can be redisplayed by this
        // reconciliation, so the transactional presentation set is captured
        // only after it succeeds.
        if (!resetWireframeTemplateShape()) {
            return ShapeSelectionModeChangeResult::PresentationFailure;
        }

        struct PresentationSelectionModes {
            Handle(AIS_InteractiveObject) presentation;
            std::vector<Standard_Integer> modes;
        };
        AIS_ListOfInteractive displayedObjects;
        std::vector<PresentationSelectionModes> previousPresentations;
        Standard_Integer previousPixelTolerance =
            kAdaptivePixelTolerance;
        try {
            OCC_CATCH_SIGNALS
            myContext->DisplayedObjects(displayedObjects);
            previousPresentations.reserve(
                static_cast<std::size_t>(displayedObjects.Size()));
            for (AIS_ListIteratorOfListOfInteractive anIterator(
                     displayedObjects);
                 anIterator.More(); anIterator.Next()) {
                PresentationSelectionModes snapshot;
                snapshot.presentation = anIterator.Value();
                TColStd_ListOfInteger activeModes;
                myContext->ActivatedModes(
                    snapshot.presentation, activeModes);
                snapshot.modes.reserve(
                    static_cast<std::size_t>(activeModes.Extent()));
                for (TColStd_ListIteratorOfListOfInteger modeIterator(
                         activeModes);
                     modeIterator.More(); modeIterator.Next()) {
                    snapshot.modes.push_back(modeIterator.Value());
                }
                previousPresentations.push_back(std::move(snapshot));
            }
            const Handle(StdSelect_ViewerSelector3d)& selector =
                myContext->MainSelector();
            if (selector.IsNull()) {
                return ShapeSelectionModeChangeResult::PresentationFailure;
            }
            const Standard_Integer rawPixelTolerance =
                selector->CustomPixelTolerance();
            previousPixelTolerance = rawPixelTolerance < 0
                ? kAdaptivePixelTolerance : rawPixelTolerance;
        } catch (...) {
            return ShapeSelectionModeChangeResult::PresentationFailure;
        }

        const auto modesMatch = [&](const PresentationSelectionModes& snapshot)
            -> Standard_Boolean {
            TColStd_ListOfInteger activeModes;
            myContext->ActivatedModes(snapshot.presentation, activeModes);
            std::vector<Standard_Integer> actualModes;
            actualModes.reserve(
                static_cast<std::size_t>(activeModes.Extent()));
            for (TColStd_ListIteratorOfListOfInteger modeIterator(activeModes);
                 modeIterator.More(); modeIterator.Next()) {
                actualModes.push_back(modeIterator.Value());
            }
            std::sort(actualModes.begin(), actualModes.end());
            std::vector<Standard_Integer> expectedModes = snapshot.modes;
            std::sort(expectedModes.begin(), expectedModes.end());
            return actualModes == expectedModes;
        };
        const auto restorePreviousPresentation = [&]() noexcept {
            Standard_Boolean restoredEveryPresentation = Standard_True;
            try {
                OCC_CATCH_SIGNALS
                for (const PresentationSelectionModes& snapshot :
                     previousPresentations) {
                    myContext->Deactivate(snapshot.presentation);
                    for (const Standard_Integer activeMode : snapshot.modes) {
                        myContext->SetSelectionModeActive(
                            snapshot.presentation,
                            activeMode,
                            Standard_True,
                            AIS_SelectionModesConcurrency_Multiple,
                            Standard_True);
                    }
                    restoredEveryPresentation =
                        modesMatch(snapshot) && restoredEveryPresentation;
                }
                myContext->SetPixelTolerance(previousPixelTolerance);
                const Handle(StdSelect_ViewerSelector3d)& selector =
                    myContext->MainSelector();
                restoredEveryPresentation = restoredEveryPresentation
                    && !selector.IsNull()
                    && selector->CustomPixelTolerance()
                        == previousPixelTolerance;
            } catch (...) {
                restoredEveryPresentation = Standard_False;
            }
            if (!restoredEveryPresentation) {
                // The retained enum is no longer publishable when the exact
                // presentation snapshot cannot be restored. Remove owners so
                // neither selected nor hover identity can leak across the
                // fail-closed poisoned state; the same mode can later repair.
                try {
                    OCC_CATCH_SIGNALS
                    myContext->ClearDetected(Standard_False);
                    myContext->ClearSelected(Standard_True);
                } catch (...) {
                }
            }
            return restoredEveryPresentation;
        };

        for (AIS_ListIteratorOfListOfInteractive anIterator(displayedObjects);
             anIterator.More(); anIterator.Next()) {
            if (!trySetInteractiveObjectSelectionMode(
                    anIterator.Value(), mode, selectionShapeType)) {
                (void)restorePreviousPresentation();
                return ShapeSelectionModeChangeResult::PresentationFailure;
            }
        }

        try {
            OCC_CATCH_SIGNALS
            // Whole-shape/face selection uses OCCT's adaptive default. Its raw
            // CustomPixelTolerance() value is negative even though the fresh
            // effective tolerance is 2. Passing 2 here can be a no-op in OCCT
            // and must not be mistaken for an explicit custom value.
            myContext->SetPixelTolerance(
                UsesExpandedTopologyPixelTolerance(mode)
                    ? kExpandedTopologyPixelTolerance
                    : kAdaptivePixelTolerance);
#ifdef DEBUG
            if (_debugSelectionModeVerificationFailureCount > 0) {
                --_debugSelectionModeVerificationFailureCount;
                throw Standard_Failure(
                    "Injected selection-mode verification failure");
            }
#endif
            if (!selectionModeAuthorityMatches(
                    mode, selectionShapeType)) {
                throw Standard_Failure(
                    "Selection presentation authority mismatch");
            }

            // Do not explicitly clear owners until every requested presentation
            // and picker tolerance has been proven. OCCT may already invalidate
            // transient detection while reconfiguring selection modes; rollback
            // restores modes and tolerance but cannot fabricate that hover owner.
            myContext->ClearDetected(Standard_False);
            myContext->ClearSelected(Standard_True);
            if (!selectionModeAuthorityMatches(
                    mode, selectionShapeType)) {
                throw Standard_Failure(
                    "Selection authority changed while clearing owners");
            }
        } catch (...) {
            (void)restorePreviousPresentation();
            return ShapeSelectionModeChangeResult::PresentationFailure;
        }

        _previousSelectionMode = mode;
        _topAbsSelMode = selectionShapeType;
        return ShapeSelectionModeChangeResult::Succeeded;
    }

	void ShapeInteractor::setInteractiveObjectSelectionMode(
        const Handle(AIS_InteractiveObject) aio)
    {
        (void)trySetInteractiveObjectSelectionMode(
            aio, _previousSelectionMode, _topAbsSelMode);
	}

    Standard_Boolean ShapeInteractor::trySetInteractiveObjectSelectionMode(
        const Handle(AIS_InteractiveObject)& aio,
        const ShapeSelectionMode mode,
        const TopAbs_ShapeEnum topAbsMode) noexcept
    {
        if (myContext.IsNull() || myDoc.IsNull()
            || myDoc->Document().IsNull() || aio.IsNull()) {
            return Standard_False;
        }
        try {
            OCC_CATCH_SIGNALS
            if (!myDoc->IsPresentationEditable(aio)) {
                myContext->Deactivate(aio);
                return interactiveObjectSelectionModeMatches(
                    aio, mode, topAbsMode);
            }
            const TDF_Label aLabel = myDoc->ShapeLabel(aio);
            const OcctGeometryRepresentation aRepresentation =
                myDoc->GeometryRepresentationForLabel(aLabel);
            if (aRepresentation == OcctGeometryRepresentation::Invalid) {
                myContext->Deactivate(aio);
                return interactiveObjectSelectionModeMatches(
                    aio, mode, topAbsMode);
            }

            myContext->Deactivate(aio);
            if (aRepresentation
                == OcctGeometryRepresentation::TriangleMesh) {
                // Mesh imports expose no editable BRep subshape topology.
                // In every subshape mode they are fully deactivated, while a
                // mixed document may continue selecting its BRep contents.
                if (mode == ShapeSelectionMode::WholeShape) {
                    myContext->SetSelectionModeActive(
                        aio,
                        AIS_Shape::SelectionMode(TopAbs_SHAPE),
                        Standard_True,
                        AIS_SelectionModesConcurrency_Single,
                        Standard_True);
                }
                return interactiveObjectSelectionModeMatches(
                    aio, mode, topAbsMode);
            }

            myContext->SetSelectionModeActive(
                aio,
                AIS_Shape::SelectionMode(topAbsMode),
                Standard_True,
                AIS_SelectionModesConcurrency_Single,
                Standard_True);
            return interactiveObjectSelectionModeMatches(
                aio, mode, topAbsMode);
        } catch (...) {
            // Never leave the presentation active in a possibly half-applied
            // requested mode. The transition owner subsequently attempts to
            // restore the prior mode across the complete displayed set.
            try {
                OCC_CATCH_SIGNALS
                myContext->Deactivate(aio);
            } catch (...) {
            }
            return Standard_False;
        }
    }

    Standard_Boolean ShapeInteractor::interactiveObjectSelectionModeMatches(
        const Handle(AIS_InteractiveObject)& aio,
        const ShapeSelectionMode mode,
        const TopAbs_ShapeEnum topAbsMode) const noexcept
    {
        if (myContext.IsNull() || myDoc.IsNull()
            || myDoc->Document().IsNull() || aio.IsNull()) {
            return Standard_False;
        }
        try {
            OCC_CATCH_SIGNALS
            const TDF_Label label = myDoc->ShapeLabel(aio);
            const OcctGeometryRepresentation representation =
                myDoc->GeometryRepresentationForLabel(label);
            // Transient operation and gizmo presentations are outside the
            // committed document topology authority.
            if (representation == OcctGeometryRepresentation::Invalid) {
                return Standard_True;
            }

            std::vector<Standard_Integer> expectedModes;
            if (myDoc->IsPresentationEditable(aio)) {
                if (representation
                    == OcctGeometryRepresentation::TriangleMesh) {
                    if (mode == ShapeSelectionMode::WholeShape) {
                        expectedModes.push_back(
                            AIS_Shape::SelectionMode(TopAbs_SHAPE));
                    }
                } else if (representation
                        == OcctGeometryRepresentation::BRep
                    || representation
                        == OcctGeometryRepresentation::LegacyUnknown) {
                    expectedModes.push_back(
                        AIS_Shape::SelectionMode(topAbsMode));
                } else {
                    return Standard_False;
                }
            }

            TColStd_ListOfInteger activeModes;
            myContext->ActivatedModes(aio, activeModes);
            std::vector<Standard_Integer> actualModes;
            actualModes.reserve(
                static_cast<std::size_t>(activeModes.Extent()));
            for (TColStd_ListIteratorOfListOfInteger anIterator(activeModes);
                 anIterator.More(); anIterator.Next()) {
                actualModes.push_back(anIterator.Value());
            }
            std::sort(expectedModes.begin(), expectedModes.end());
            std::sort(actualModes.begin(), actualModes.end());
            return actualModes == expectedModes;
        } catch (...) {
            return Standard_False;
        }
    }

    Standard_Boolean ShapeInteractor::selectionModeAuthorityMatches(
        const ShapeSelectionMode mode,
        const TopAbs_ShapeEnum topAbsMode) const noexcept
    {
        if (myContext.IsNull() || myDoc.IsNull()
            || myDoc->Document().IsNull()) {
            return Standard_False;
        }
        try {
            OCC_CATCH_SIGNALS
            AIS_ListOfInteractive displayedObjects;
            myContext->DisplayedObjects(displayedObjects);
            for (AIS_ListIteratorOfListOfInteractive anIterator(
                     displayedObjects);
                 anIterator.More(); anIterator.Next()) {
                if (!interactiveObjectSelectionModeMatches(
                        anIterator.Value(), mode, topAbsMode)) {
                    return Standard_False;
                }
            }
            const Handle(StdSelect_ViewerSelector3d)& selector =
                myContext->MainSelector();
            if (selector.IsNull()) {
                return Standard_False;
            }
            const Standard_Integer rawPixelTolerance =
                selector->CustomPixelTolerance();
            return UsesExpandedTopologyPixelTolerance(mode)
                ? rawPixelTolerance == kExpandedTopologyPixelTolerance
                : rawPixelTolerance < 0;
        } catch (...) {
            return Standard_False;
        }
    }

    Standard_Boolean
    ShapeInteractor::selectionModeAuthorityIsExact() const noexcept
    {
        return selectionModeAuthorityMatches(
            _previousSelectionMode, _topAbsSelMode);
    }

    Standard_Boolean
    ShapeInteractor::applyRetainedSelectionModeToPresentation(
        const Handle(AIS_InteractiveObject)& thePresentation) noexcept
    {
        return trySetInteractiveObjectSelectionMode(
            thePresentation, _previousSelectionMode, _topAbsSelMode);
    }

    Standard_Boolean
    ShapeInteractor::selectionModeAuthorityIsExactIgnoring(
        const std::vector<Handle(AIS_Shape)>& theSuspendedPresentations)
        const noexcept
    {
        if (theSuspendedPresentations.empty() || myContext.IsNull()
            || myDoc.IsNull() || myDoc->Document().IsNull()) {
            return Standard_False;
        }
        try {
            OCC_CATCH_SIGNALS
            std::unordered_set<const AIS_InteractiveObject*> expected;
            expected.reserve(theSuspendedPresentations.size());
            for (const Handle(AIS_Shape)& aPresentation :
                 theSuspendedPresentations) {
                if (aPresentation.IsNull()
                    || !expected.insert(aPresentation.get()).second) {
                    return Standard_False;
                }
            }

            std::unordered_set<const AIS_InteractiveObject*> observed;
            observed.reserve(expected.size());
            AIS_ListOfInteractive displayedObjects;
            myContext->DisplayedObjects(displayedObjects);
            for (AIS_ListIteratorOfListOfInteractive anIterator(
                     displayedObjects);
                 anIterator.More(); anIterator.Next()) {
                const Handle(AIS_InteractiveObject)& aPresentation =
                    anIterator.Value();
                if (!aPresentation.IsNull()
                    && expected.find(aPresentation.get()) != expected.end()) {
                    TColStd_ListOfInteger activeModes;
                    myContext->ActivatedModes(aPresentation, activeModes);
                    if (!activeModes.IsEmpty()
                        || !observed.insert(aPresentation.get()).second) {
                        return Standard_False;
                    }
                    continue;
                }
                if (!interactiveObjectSelectionModeMatches(
                        aPresentation,
                        _previousSelectionMode,
                        _topAbsSelMode)) {
                    return Standard_False;
                }
            }
            if (observed.size() != expected.size()) {
                return Standard_False;
            }

            const Handle(StdSelect_ViewerSelector3d)& selector =
                myContext->MainSelector();
            if (selector.IsNull()) {
                return Standard_False;
            }
            const Standard_Integer rawPixelTolerance =
                selector->CustomPixelTolerance();
            return UsesExpandedTopologyPixelTolerance(
                       _previousSelectionMode)
                ? rawPixelTolerance == kExpandedTopologyPixelTolerance
                : rawPixelTolerance < 0;
        } catch (...) {
            return Standard_False;
        }
    }

    Standard_Boolean
    ShapeInteractor::captureExtrusionSelectionModeSuspendedPresentations(
        std::vector<Handle(AIS_Shape)>& thePresentations) const noexcept
    {
        thePresentations.clear();
        const ExtrusionPreviewState aState = extrusionPreviewState();
        const Standard_Boolean ownsRetainedState =
            (aState == ExtrusionPreviewState::Ready
                && canApplyExtrusion())
            || (aState == ExtrusionPreviewState::OutcomeUnknown
                && canRetryExtrusionResolution());
        if (!ownsRetainedState || myContext.IsNull()
            || _extrusion.originalPresentation.IsNull()
            || _extrusion.candidatePresentation.IsNull()
            || _extrusion.originalPresentation
                == _extrusion.candidatePresentation) {
            return Standard_False;
        }
        try {
            OCC_CATCH_SIGNALS
            const auto appendSuspended =
                [&](const Handle(AIS_Shape)& aPresentation) {
                    TColStd_ListOfInteger activeModes;
                    if (aPresentation.IsNull()
                        || aPresentation->Shape().IsNull()
                        || !myContext->IsDisplayed(aPresentation)) {
                        return Standard_False;
                    }
                    myContext->ActivatedModes(aPresentation, activeModes);
                    if (!activeModes.IsEmpty()) {
                        return Standard_False;
                    }
                    thePresentations.push_back(aPresentation);
                    return Standard_True;
                };
            if (!appendSuspended(_extrusion.originalPresentation)
                || !appendSuspended(_extrusion.candidatePresentation)) {
                thePresentations.clear();
                return Standard_False;
            }
            return thePresentations.size() == 2;
        } catch (...) {
            thePresentations.clear();
            return Standard_False;
        }
    }

    Standard_Boolean
    ShapeInteractor::captureShellSelectionModeSuspendedPresentations(
        std::vector<Handle(AIS_Shape)>& thePresentations) const noexcept
    {
        thePresentations.clear();
        return _shellController != nullptr
            && _shellController
                ->captureSelectionModeSuspendedPresentations(
                    thePresentations);
    }

    const ShapeSelectionMode ShapeInteractor::getSelectionMode() const {
        return _previousSelectionMode;
    }

    const Standard_Boolean ShapeInteractor::isEmptyOfDisplayedObjects() const {
        AIS_ListOfInteractive objects;
        myContext->DisplayedObjects(objects);
        return objects.IsEmpty();
    }

    const Standard_Size ShapeInteractor::getNumberOfDisplayedShapes() const {
        AIS_ListOfInteractive objects;
        myContext->DisplayedObjects(AIS_KOI_Shape, -1, objects);
        return objects.Size();
    }

    void ShapeInteractor::exportShapes() {
        AIS_ListOfInteractive objects;
        myContext->DisplayedObjects(AIS_KOI_Shape, -1, objects);
        AIS_ListIteratorOfListOfInteractive iobject(objects);

        while (iobject.More()) {
            printf(">>> Export shape\n");

            std::vector<TopoDS_Face>   faces;
            std::vector<TopoDS_Edge>   edges;
            std::vector<TopoDS_Vertex> vertices;
            TopoDS_Shape myShape = Handle(AIS_Shape)::DownCast(iobject.Value())->Shape();
            extractGeometryShapes(myShape, faces, edges, vertices);

            iobject.Next();
        }
    }

    void ShapeInteractor::extractGeometryShapes(const TopoDS_Shape &shape,
                                                std::vector<TopoDS_Face> &faces,
                                                std::vector<TopoDS_Edge> &edges,
                                                std::vector<TopoDS_Vertex> &vertices) {
        faces.resize(0);
        edges.resize(0);
        vertices.resize(0);

        TopExp_Explorer exp;
        for (exp.Init(shape, TopAbs_FACE); exp.More(); exp.Next()) {
            faces.push_back(TopoDS::Face(exp.Current()));
        }
        for (exp.Init(shape, TopAbs_EDGE); exp.More(); exp.Next()) {
            edges.push_back(TopoDS::Edge(exp.Current()));
        }
        for (exp.Init(shape, TopAbs_VERTEX); exp.More(); exp.Next()) {
            vertices.push_back(TopoDS::Vertex(exp.Current()));
            gp_Pnt pnt = BRep_Tool::Pnt(TopoDS::Vertex(exp.Current()));
            printf(">>> Vertex: %f, %f, %f\n", pnt.X(), pnt.Y(), pnt.Z());
        }
    }

    void ShapeInteractor::exportToStl(const std::string &filename, const Standard_Boolean isASCII/* = Standard_True*/) {
        if (!CanExportCommittedDocument(
					myDoc,
					filename,
					OcctGeometryExportFormat::Stl,
					hasActiveBevel() || hasActiveExtrusion()
						|| hasActiveShell())) {
            return;
        }
        AIS_ListOfInteractive objects;
        myContext->DisplayedObjects(AIS_KOI_Shape, -1, objects);
        AIS_ListIteratorOfListOfInteractive iobject(objects);

        TopoDS_Compound resultShape;
        BRep_Builder builder;
        builder.MakeCompound(resultShape);

        while (iobject.More()) {
            TopoDS_Shape shape = BRepBuilderAPI_Transform(Handle(AIS_Shape)::DownCast(iobject.Value())->Shape(),
                                                          iobject.Value()->LocalTransformation());
            builder.Add(resultShape, shape);
            iobject.Next();
        }

        StlAPI_Writer aStlWriter;
        aStlWriter.ASCIIMode() = isASCII;
        if (!aStlWriter.Write(resultShape, filename.c_str())) {
            printf("Error creating STL file: %s\n", filename.c_str());
        }
    }

    void ShapeInteractor::exportToObj(const std::string &filename) {
        if (!CanExportCommittedDocument(
					myDoc,
					filename,
					OcctGeometryExportFormat::Obj,
					hasActiveBevel() || hasActiveExtrusion()
						|| hasActiveShell())) {
            return;
        }
//#define converter2obj
#ifdef converter2obj
        const auto tmp_stl = filename + ".tmp";
        exportToStl(tmp_stl, Standard_False);

        //  create a geometry tesselation object
        Geometry tessel;
        //  fill up the tesselation object with STL data (load STL)
        tessel.visit (ImportSTL (tmp_stl));
        //  write down the tesselation object into OBJ file (save OBJ)
        tessel.visit (ExportOBJ (filename));
        printf("OBJ file: %s\n", filename.c_str());
#else
        // OBJ export writes the mesh stored in the XCAF document. RWObj_CafWriter does
        // NOT tessellate — its header states "Triangulation data should be precomputed
        // within shapes!" — so any untriangulated face makes it raise a Standard_Failure.
        // Shapes authored or edited in-session are only tessellated for on-screen display,
        // never in the document, and because the write below used to be unguarded that
        // exception unwound across the Obj-C++/Swift boundary into std::terminate, instantly
        // quitting the app. (STL is unaffected: it reads the already-tessellated display
        // shapes and StlAPI_Writer meshes internally.) Mirror the model-load / glTF paths:
        // triangulate the free shapes first, and guard the whole operation so a failure
        // yields an empty file (handled as nil upstream) instead of crashing.
        myDoc->ChangeDocument()->NewCommand();
        bool exportSucceeded = false;

        try {
            myDoc->ApplyTransforms();

            Handle(XCAFDoc_ShapeTool) shapeTool = XCAFDoc_DocumentTool::ShapeTool(myDoc->Document()->Main());
            TDF_LabelSequence labels;
            shapeTool->GetFreeShapes(labels);

            if (labels.IsEmpty()) {
                // Nothing to export. RWObj_CafWriter creates the output file at
                // construction, so an empty document would otherwise leave a
                // header-only .obj that passes the non-empty guard upstream. Bail
                // out before the writer is constructed so no file is produced.
                printf("Error creating OBJ file (no shapes to export): %s\n", filename.c_str());
            } else {
                TopoDS_Compound compound;
                BRep_Builder builder;
                builder.MakeCompound(compound);
                for (Standard_Integer i = 1; i <= labels.Length(); ++i) {
                    TopoDS_Shape shape = shapeTool->GetShape(labels.Value(i));
                    if (!shape.IsNull()) {
                        builder.Add(compound, shape);
                    }
                }

                // Use the display-relative deflection (as the load path does) instead of a
                // fixed absolute value: on a large, mm-scale scene an absolute deflection
                // explodes the triangle count and can OOM the export on iPad.
                Handle(Prs3d_Drawer) drawer = myContext->DefaultDrawer();
                Standard_Real deflection = StdPrs_ToolTriangulatedShape::GetDeflection(compound, drawer);
                if (!BRepTools::Triangulation(compound, deflection)) {
                    BRepMesh_IncrementalMesh mesher;
                    mesher.ChangeParameters().Deflection = deflection;
                    mesher.ChangeParameters().Angle = drawer->DeviationAngle();
                    mesher.ChangeParameters().InParallel = Standard_True;
                    mesher.SetShape(compound);
                    mesher.Perform();
                }

                TColStd_IndexedDataMapOfStringString aFileInfo;
                aFileInfo.Add("Author", "Shapeyard 3D");

                auto writer = RWObj_CafWriter(TCollection_AsciiString(filename.c_str()));
                // Same rule as the native OBJ export: Z up in, Y up out, no scale.
                writer.ChangeCoordinateSystemConverter().SetInputCoordinateSystem(RWMesh_CoordinateSystem_Zup);
                writer.ChangeCoordinateSystemConverter().SetOutputCoordinateSystem(RWMesh_CoordinateSystem_Yup);
                exportSucceeded = writer.Perform(myDoc->Document(), aFileInfo, Message_ProgressRange());
                if (!exportSucceeded) {
                    printf("Error creating OBJ file (writer reported failure): %s\n", filename.c_str());
                }
            }
        } catch (const Standard_Failure &theFailure) {
            printf("Error creating OBJ file (exception): %s [%s]\n", filename.c_str(), theFailure.GetMessageString());
        } catch (...) {
            printf("Error creating OBJ file (exception): %s\n", filename.c_str());
        }

        // Always roll back the transient NewCommand()/ApplyTransforms() so the live
        // document is left untouched for continued editing — even if the export above
        // threw. Leaving the command open would let a later NewCommand() commit stale
        // (double-transformed) geometry.
        AbortOpenCommandNoThrow(myDoc->ChangeDocument());

        // A failed or aborted write can leave a partial (non-empty) file behind, which
        // would pass the size check upstream and share a corrupt OBJ — remove it so
        // failure reliably surfaces as nil (no share sheet) instead.
        if (!exportSucceeded) {
            std::remove(filename.c_str());
        }
#endif
    }

    void ShapeInteractor::exportToGltf(const std::string &filename) {
        if (!CanExportCommittedDocument(
					myDoc,
					filename,
					OcctGeometryExportFormat::Gltf,
					hasActiveBevel() || hasActiveExtrusion()
						|| hasActiveShell())) {
            return;
        }
        bool exportSucceeded = false;
        try {
            // Bake presentation transforms only inside a transient command;
            // every exit below aborts it so export cannot mutate the editor.
            myDoc->ChangeDocument()->NewCommand();
            myDoc->ApplyTransforms();

            Handle(XCAFDoc_ShapeTool) shapeTool =
                XCAFDoc_DocumentTool::ShapeTool(
                    myDoc->Document()->Main());
            TDF_LabelSequence labels;
            if (!shapeTool.IsNull()) {
                shapeTool->GetFreeShapes(labels);
            }
            if (!shapeTool.IsNull() && !labels.IsEmpty()) {
                TopoDS_Compound compound;
                BRep_Builder builder;
                builder.MakeCompound(compound);
                for (Standard_Integer i = 1; i <= labels.Length(); ++i) {
                    const TopoDS_Shape shape =
                        shapeTool->GetShape(labels.Value(i));
                    if (!shape.IsNull()) {
                        builder.Add(compound, shape);
                    }
                }
                Handle(Prs3d_Drawer) drawer = myContext->DefaultDrawer();
                const Standard_Real deflection =
                    StdPrs_ToolTriangulatedShape::GetDeflection(
                        compound, drawer);
                if (!BRepTools::Triangulation(compound, deflection)) {
                    BRepMesh_IncrementalMesh mesher;
                    mesher.ChangeParameters().Deflection = deflection;
                    mesher.ChangeParameters().Angle = drawer->DeviationAngle();
                    mesher.ChangeParameters().InParallel = Standard_True;
                    mesher.SetShape(compound);
                    mesher.Perform();
                }

                TColStd_IndexedDataMapOfStringString fileInfo;
                fileInfo.Add("Author", "Shapeyard 3D");
                RWGltf_CafWriter writer(
                    TCollection_AsciiString(filename.c_str()),
                    Standard_True);
                exportSucceeded = writer.Perform(
                    myDoc->Document(),
                    fileInfo,
                    Message_ProgressRange());
            }
        } catch (const Standard_Failure& failure) {
            printf("Error creating glTF file (exception): %s [%s]\n",
                   filename.c_str(), failure.GetMessageString());
        } catch (...) {
            printf("Error creating glTF file (exception): %s\n", filename.c_str());
        }

        AbortOpenCommandNoThrow(myDoc->ChangeDocument());
        if (!exportSucceeded) {
            std::remove(filename.c_str());
        }
    }

    void ShapeInteractor::exportToStep(const std::string &filename) {
        if (!CanExportCommittedDocument(
					myDoc,
					filename,
					OcctGeometryExportFormat::Step,
					hasActiveBevel() || hasActiveExtrusion()
						|| hasActiveShell())) {
            return;
        }
        AIS_ListOfInteractive objects;
        myContext->DisplayedObjects(AIS_KOI_Shape, -1, objects);
        AIS_ListIteratorOfListOfInteractive iobject(objects);

        TopoDS_Compound resultShape;
        BRep_Builder builder;
        builder.MakeCompound(resultShape);

        while (iobject.More()) {
            TopoDS_Shape shape = BRepBuilderAPI_Transform(
                Handle(AIS_Shape)::DownCast(iobject.Value())->Shape(),
                iobject.Value()->LocalTransformation());
            builder.Add(resultShape, shape);
            iobject.Next();
        }

        {
            std::lock_guard<std::mutex> stepExchangeLock(
                Core3DSTEPExchangeMutex());
            Interface_Static::SetCVal("write.step.schema", "AP214IS");
            STEPControl_Writer stepWriter;
            stepWriter.Transfer(resultShape, STEPControl_AsIs);
            if (stepWriter.Write(filename.c_str()) != IFSelect_RetDone) {
                printf("Error creating STEP file: %s\n", filename.c_str());
            }
        }
    }
}
