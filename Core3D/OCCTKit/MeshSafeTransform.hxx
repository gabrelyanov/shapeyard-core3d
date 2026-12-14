#pragma once
// The one place in Core3D that moves or scales a shape TOGETHER WITH ITS MESH.
//
// copyMesh must stay Standard_False in every other BRepBuilderAPI_Transform call: OCCT 7.8.0
// BRepTools_TrsfModification::NewTriangulation writes past the normals. It moves normals
// 1..NbTriangles of a list that holds one normal per point (NbNodes), so every face whose mesh
// has more triangles than points (a sphere, a ring, any face with points inside it) and carries
// normals (every shown part does: the viewer adds them) gets bytes written past the end of its
// normals: heap corruption, the same every time (boolean wheel / lamp shade crash, 13 Dec 2026;
// proof: OWNERS/boolean/OCCT780-NewTriangulation-arm64-sim.txt). The general-transform copy
// (BRepTools_GTrsfModification) walks the points and is not affected.
// ShapeyardTests testOnlyMeshSafeTransformCopiesAMeshInTheEngine fails on any other copy.
//
// How: only the faces that would be overrun are touched. Their normals are taken off a private
// copy (BRepBuilderAPI_Copy with copyGeom gives every face its own mesh), OCCT moves points, UV
// points and triangle order as before, and the normals are put back moved point by point exactly
// as OCCT moves the ones it owns (gp_Dir::Transform by inv(L) * T * L for a face at location L).
// A shape without such a face goes straight to OCCT as before, so its result is unchanged.

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec3f.hxx>

#include <memory>
#include <vector>

namespace core3d {

class MeshSafeTransform {
public:
    enum class Mesh { Copy, Drop };

    MeshSafeTransform(const TopoDS_Shape& shape, const gp_Trsf& trsf, Mesh mesh = Mesh::Copy) {
        try { Perform(shape, trsf, mesh); } catch (const Standard_Failure&) { myDone = false; }
    }

    bool IsDone() const { return myDone; }
    const TopoDS_Shape& Shape() const { return myShape; }

    // The moved shape of a sub-shape of the shape that was given (like BRepBuilderAPI_Transform).
    TopoDS_Shape ModifiedShape(const TopoDS_Shape& original) const {
        if (!myDone || !myTransform) return TopoDS_Shape();
        const TopoDS_Shape copied = myCopy ? myCopy->ModifiedShape(original) : original;
        return copied.IsNull() ? TopoDS_Shape() : myTransform->ModifiedShape(copied);
    }

    // Faces whose normals were moved here instead of by OCCT (for checks).
    int FacesMovedHere() const { return static_cast<int>(myMoved.size()); }

private:
    struct Moved {
        TopoDS_Face face;               // the face of the private copy
        Handle(Poly_Triangulation) mesh; // its own mesh
        std::vector<gp_Vec3f> normals;  // its normals before the move
        gp_Trsf trsf;                   // the transform OCCT uses for this face's mesh
    };

    static bool Overrun(const Handle(Poly_Triangulation)& mesh) {
        return !mesh.IsNull() && mesh->HasNormals() && mesh->NbTriangles() > mesh->NbNodes();
    }

    void Perform(const TopoDS_Shape& shape, const gp_Trsf& trsf, Mesh mesh) {
        myDone = false;
        if (shape.IsNull()) return;
        bool anyOverrun = false;
        if (mesh == Mesh::Copy) {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(shape, TopAbs_FACE, faces);
            for (int i = 1; i <= faces.Extent() && !anyOverrun; ++i) {
                TopLoc_Location location;
                anyOverrun = Overrun(BRep_Tool::Triangulation(TopoDS::Face(faces(i)), location));
            }
        }
        TopoDS_Shape input = shape;
        if (anyOverrun) {
            myCopy = std::make_unique<BRepBuilderAPI_Copy>(shape, Standard_True, Standard_True);
            if (!myCopy->IsDone() || myCopy->Shape().IsNull()) return;
            input = myCopy->Shape();
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(shape, TopAbs_FACE, faces);
            for (int i = 1; i <= faces.Extent(); ++i) {
                const TopoDS_Face original = TopoDS::Face(faces(i));
                const TopoDS_Shape copiedShape = myCopy->ModifiedShape(original);
                if (copiedShape.IsNull() || copiedShape.ShapeType() != TopAbs_FACE) return;
                const TopoDS_Face face = TopoDS::Face(copiedShape);
                TopLoc_Location location, originalLocation;
                const Handle(Poly_Triangulation) copied = BRep_Tool::Triangulation(face, location);
                if (!Overrun(copied)) continue;
                // The copy owns its mesh (copyGeom copies it); never take normals off a shown part's mesh.
                if (BRep_Tool::Triangulation(original, originalLocation) == copied) return;
                bool seen = false;
                for (const Moved& earlier : myMoved) seen = seen || earlier.mesh == copied;
                if (seen) continue;
                Moved moved;
                moved.face = face;
                moved.mesh = copied;
                moved.normals.reserve(copied->NbNodes());
                for (int node = 1; node <= copied->NbNodes(); ++node) {
                    gp_Vec3f normal;
                    copied->Normal(node, normal);
                    moved.normals.push_back(normal);
                }
                moved.trsf = trsf;
                if (!location.IsIdentity()) {
                    moved.trsf = location.Transformation();
                    moved.trsf.Invert();
                    moved.trsf.Multiply(trsf);
                    moved.trsf.Multiply(location.Transformation());
                }
                myMoved.push_back(std::move(moved));
            }
            for (const Moved& moved : myMoved) moved.mesh->RemoveNormals();
        }
        myTransform = std::make_unique<BRepBuilderAPI_Transform>(
            input, trsf, Standard_True, mesh == Mesh::Copy ? Standard_True : Standard_False);
        if (!myTransform->IsDone() || myTransform->Shape().IsNull()) return;
        for (const Moved& moved : myMoved) {
            const TopoDS_Shape result = myTransform->ModifiedShape(moved.face);
            if (result.IsNull() || result.ShapeType() != TopAbs_FACE) return;
            TopLoc_Location location;
            const Handle(Poly_Triangulation) target = BRep_Tool::Triangulation(TopoDS::Face(result), location);
            if (target.IsNull() || target->NbNodes() != static_cast<int>(moved.normals.size())) return;
            target->AddNormals();
            for (int node = 1; node <= target->NbNodes(); ++node) {
                const gp_Vec3f& normal = moved.normals[node - 1];
                gp_Dir direction(normal.x(), normal.y(), normal.z());
                direction.Transform(moved.trsf);
                target->SetNormal(node, direction);
            }
        }
        myShape = myTransform->Shape();
        myDone = true;
    }

    bool myDone = false;
    TopoDS_Shape myShape;
    std::unique_ptr<BRepBuilderAPI_Copy> myCopy;
    std::unique_ptr<BRepBuilderAPI_Transform> myTransform;
    std::vector<Moved> myMoved;
};

} // namespace core3d
