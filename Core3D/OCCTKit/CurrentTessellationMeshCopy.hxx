#pragma once
// Caller must own main-thread native access and
// capture/revalidate exact source metadata, transform and opening authority.
// This only prepares private geometry. It never creates a live object, copies
// appearance, hides a source, changes selection, or opens an OCAF transaction.
#include <BRepAdaptor_Surface.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <gp_Vec.hxx>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <utility>
#include <variant>
#include <vector>

namespace core3d::meshcopy {
enum class PreparationResult { Ready, Cancelled, Unsupported, TooLarge, Invalid };
struct SourceFaceRecord {
    enum class SurfaceType { Plane, Cylinder, Torus, Other };
    SurfaceType surfaceType=SurfaceType::Other;
    // Zero-based offset of this source face's triangles in emission order.
    int firstTriangle=0,triangleCount=0;
    // True when stored winding was reversed for emission (face REVERSED xor a
    // negative-determinant source location).
    bool reversed=false;
    // Exact analytic parameters from BRepAdaptor_Surface on the retained
    // source face, never fitted from mesh nodes. The adaptor already applies
    // the face location to Plane/Cylinder/Torus exactly once; the
    // triangulation location must never be reapplied here. Empty for Other.
    std::variant<std::monostate,gp_Pln,gp_Cylinder,gp_Torus> params;
};
struct CurrentTessellationCopy {
    TopoDS_Face face;
    int sourceFaces=0,triangles=0;
    // Recorded source mesh metadata, not an independently proven geometric
    // error bound. This path performs no analytic remeshing/refinement.
    double recordedDeflection=0;
    // Exact per-source-face analytic provenance in emission order; empty
    // unless Ready. Additive metadata only: not persisted, not UVs.
    std::vector<SourceFaceRecord> faces;
};
inline PreparationResult PrepareCurrentTessellationCopy(
    const TopoDS_Shape& source, CurrentTessellationCopy& output,
    const std::atomic_bool& cancelled) noexcept {
    output={};
    constexpr int maxFaces=256,maxTriangles=4096,maxSourceNodes=12288;
    constexpr double coordinateLimit=1.0e6;
    const auto finitePoint=[](const gp_Pnt& p) {
        return std::isfinite(p.X()) && std::isfinite(p.Y()) && std::isfinite(p.Z())
            && std::abs(p.X())<=coordinateLimit && std::abs(p.Y())<=coordinateLimit
            && std::abs(p.Z())<=coordinateLimit;
    };
    const auto finiteXYZ=[](const gp_XYZ& v) {
        return std::isfinite(v.X()) && std::isfinite(v.Y()) && std::isfinite(v.Z());
    };
    struct FaceSource { Handle(Poly_Triangulation) mesh; gp_Trsf location; bool reverse=false; };
    try {
        if (cancelled.load(std::memory_order_relaxed)) return PreparationResult::Cancelled;
        if (source.IsNull()) return PreparationResult::Unsupported;
        // Boolean results may wrap a single solid. Unwrap only an exact chain
        // of one-child compounds, preserving cumulative location/orientation.
        // Never flatten a mixed compound or silently choose one of many solids.
        TopoDS_Shape solid=source;int wrapperDepth=0;
        while (solid.ShapeType()==TopAbs_COMPOUND) {
            if (++wrapperDepth>8) return PreparationResult::TooLarge;
            TopoDS_Iterator child(solid,Standard_True,Standard_True);
            if (!child.More()) return PreparationResult::Unsupported;
            const auto only=child.Value();child.Next();
            if (child.More() || only.IsNull()) return PreparationResult::Unsupported;
            solid=only;
        }
        if (solid.ShapeType()!=TopAbs_SOLID) return PreparationResult::Unsupported;
        std::vector<FaceSource> faces;faces.reserve(maxFaces);
        std::vector<SourceFaceRecord> records;records.reserve(maxFaces);
        int triangles=0,nodes=0;double deflection=0;
        for (TopExp_Explorer it(solid,TopAbs_FACE);it.More();it.Next()) {
            if (cancelled.load(std::memory_order_relaxed)) return PreparationResult::Cancelled;
            if (faces.size()==maxFaces) return PreparationResult::TooLarge;
            const auto face=TopoDS::Face(it.Current());
            if ((face.Orientation()!=TopAbs_FORWARD && face.Orientation()!=TopAbs_REVERSED)
                || BRep_Tool::Surface(face).IsNull()) return PreparationResult::Unsupported;
            TopLoc_Location location;const auto mesh=BRep_Tool::Triangulation(face,location);
            if (mesh.IsNull() || mesh->HasDeferredData() || !mesh->HasGeometry()
                || mesh->NbNodes()<=0 || mesh->NbTriangles()<=0) return PreparationResult::Unsupported;
            if (mesh->NbNodes()>maxSourceNodes-nodes || mesh->NbTriangles()>maxTriangles-triangles)
                return PreparationResult::TooLarge;
            nodes+=mesh->NbNodes();triangles+=mesh->NbTriangles();
            const auto tr=location.Transformation();
            for (int r=1;r<=3;++r) for (int c=1;c<=4;++c)
                if (!std::isfinite(tr.Value(r,c))) return PreparationResult::Invalid;
            const double d=mesh->Deflection()*std::abs(tr.ScaleFactor());
            if (!std::isfinite(d) || d<0) return PreparationResult::Invalid;
            deflection=std::max(deflection,d);
            // Validate unused stored nodes too. Later authoring must never
            // inherit a hidden nonfinite coordinate from an admitted source.
            for (int n=1;n<=mesh->NbNodes();++n) {
                if ((n&255)==0 && cancelled.load(std::memory_order_relaxed)) return PreparationResult::Cancelled;
                const auto point=mesh->Node(n);
                if (!finitePoint(point) || !finitePoint(point.Transformed(tr))) return PreparationResult::Invalid;
            }
            const bool reversed=(face.Orientation()==TopAbs_REVERSED)!=bool(tr.IsNegative());
            faces.push_back({mesh,tr,reversed});
            // Exact analytic provenance from the retained source face. The
            // adaptor already applies the face location to Plane/Cylinder/
            // Torus exactly once; never reapply the triangulation location.
            SourceFaceRecord record;
            record.firstTriangle=triangles-mesh->NbTriangles();
            record.triangleCount=mesh->NbTriangles();
            record.reversed=reversed;
            const BRepAdaptor_Surface adaptor(face);
            switch (adaptor.GetType()) {
                case GeomAbs_Plane: {
                    const auto plane=adaptor.Plane();
                    if (!finiteXYZ(plane.Location().XYZ()) || !finiteXYZ(plane.Axis().Direction().XYZ()))
                        return PreparationResult::Invalid;
                    record.surfaceType=SourceFaceRecord::SurfaceType::Plane;
                    record.params=plane;break;
                }
                case GeomAbs_Cylinder: {
                    const auto cylinder=adaptor.Cylinder();
                    if (!finiteXYZ(cylinder.Axis().Location().XYZ())
                        || !finiteXYZ(cylinder.Axis().Direction().XYZ())
                        || !std::isfinite(cylinder.Radius()))
                        return PreparationResult::Invalid;
                    record.surfaceType=SourceFaceRecord::SurfaceType::Cylinder;
                    record.params=cylinder;break;
                }
                case GeomAbs_Torus: {
                    const auto torus=adaptor.Torus();
                    if (!finiteXYZ(torus.Axis().Location().XYZ())
                        || !finiteXYZ(torus.Axis().Direction().XYZ())
                        || !std::isfinite(torus.MajorRadius()) || !std::isfinite(torus.MinorRadius()))
                        return PreparationResult::Invalid;
                    record.surfaceType=SourceFaceRecord::SurfaceType::Torus;
                    record.params=torus;break;
                }
                default: break;
            }
            records.push_back(std::move(record));
        }
        if (faces.empty() || triangles<=0) return PreparationResult::Unsupported;
        // One private, forward, mesh-only face with independent corner nodes.
        // Flat geometric normals are intentional. Parametric surface UVs are
        // not usable atlas UVs and are deliberately not copied.
        // A collapsed triangle (zero area: two different nodes on one point,
        // as at a sphere's poles) covers no surface and is left out, as FBX
        // export does; it used to refuse the whole part (fix list A10). A
        // triangle naming one node twice, and a source face left with no
        // triangle, are still refused. Shapes without collapsed triangles
        // emit exactly what they did before.
        struct Kept { gp_Pnt points[3]; gp_Vec3f normal; };
        std::vector<Kept> kept;kept.reserve(static_cast<std::size_t>(triangles));
        for (std::size_t index=0;index<faces.size();++index) {
            const auto& f=faces[index];auto& record=records[index];
            record.firstTriangle=static_cast<int>(kept.size());
            for (int t=1;t<=f.mesh->NbTriangles();++t) {
                if (cancelled.load(std::memory_order_relaxed)) return PreparationResult::Cancelled;
                int ids[3];f.mesh->Triangle(t).Get(ids[0],ids[1],ids[2]);
                for (int id:ids) if (id<1 || id>f.mesh->NbNodes()) return PreparationResult::Invalid;
                if (f.reverse) std::swap(ids[1],ids[2]);
                Kept triangle;
                for (int k=0;k<3;++k) triangle.points[k]=f.mesh->Node(ids[k]).Transformed(f.location);
                const gp_Vec edge(triangle.points[0],triangle.points[1]),other(triangle.points[0],triangle.points[2]);
                gp_Vec normal=edge.Crossed(other);const double area=normal.Magnitude();
                const double scale=edge.Magnitude()*other.Magnitude();
                if (!std::isfinite(area) || !std::isfinite(scale)) return PreparationResult::Invalid;
                if (scale<=0 || area<=scale*1.0e-12) {
                    // A triangle naming one node twice is malformed data: refused.
                    if (ids[0]==ids[1] || ids[1]==ids[2] || ids[0]==ids[2]) return PreparationResult::Invalid;
                    continue;
                }
                normal/=area;triangle.normal=gp_Vec3f{float(normal.X()),float(normal.Y()),float(normal.Z())};
                kept.push_back(triangle);
            }
            record.triangleCount=static_cast<int>(kept.size())-record.firstTriangle;
            if (record.triangleCount<=0) return PreparationResult::Invalid;
        }
        const int emitted=static_cast<int>(kept.size());
        Handle(Poly_Triangulation) result=new Poly_Triangulation(3*emitted,emitted,false,true);
        for (int triangle=0;triangle<emitted;++triangle) {
            const auto& k=kept[static_cast<std::size_t>(triangle)];
            const int first=3*triangle+1;
            for (int c=0;c<3;++c) {result->SetNode(first+c,k.points[c]);result->SetNormal(first+c,k.normal);}
            result->SetTriangle(triangle+1,Poly_Triangle(first,first+1,first+2));
        }
        if (cancelled.load(std::memory_order_relaxed)) return PreparationResult::Cancelled;
        result->Deflection(deflection);TopoDS_Face face;BRep_Builder().MakeFace(face,result);
        output={face,int(faces.size()),emitted,deflection};
        output.faces=std::move(records);return PreparationResult::Ready;
    } catch (...) {output={};return PreparationResult::Invalid;}
}
} // namespace core3d::meshcopy
