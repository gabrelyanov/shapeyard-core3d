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
// How: when any face carries normals, the shape is first copied privately (BRepBuilderAPI_Copy
// with copyGeom gives the copy its own meshes; the shown part's meshes are never touched). The
// normals of every such face are taken off that copy, OCCT moves points, UV points and triangle
// order as before (and turns the triangles round for a mirror), and the normals are put back on
// every result face, moved exactly as OCCT moves the ones it owns (gp_Dir::Transform, which also
// turns a normal round for a negative scale) by inv(Lresult) * T * Lcopy for that face's own
// locations. So turns, mirrors and negative scales come out right, and faces that share one mesh
// at different places (a ball copied In a row) each get their normals back. A shape whose faces
// carry no normals goes straight to OCCT as before, so its result is unchanged.

#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Dir.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec3f.hxx>

#include <atomic>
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

    // Result faces (one per place) whose normals were moved here instead of by OCCT (for checks).
    int FacesMovedHere() const { return myFacesMoved; }

    // Running totals for the whole app (checks read them before and after a step): calls, private
    // copies made (the new path) and result faces whose normals were moved here.
    struct Totals { long calls = 0, privateCopies = 0, facesMoved = 0; };
    static Totals ReadTotals() { return {Counter(0).load(), Counter(1).load(), Counter(2).load()}; }

private:
    struct Moved {
        Handle(Poly_Triangulation) mesh; // the copy's mesh of one face (maybe shared by several)
        TopLoc_Location location;        // where that face sits in the copy
        int normals = -1;                // index into mySaved
    };

    static std::vector<TopoDS_Face> Faces(const TopoDS_Shape& shape) {
        // Every face as it is met, with its full location: a mesh shared by faces at different
        // places is met once per place, and the walk order is kept by OCCT's rebuild.
        std::vector<TopoDS_Face> faces;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) faces.push_back(TopoDS::Face(it.Current()));
        return faces;
    }

    static bool HasNormals(const Handle(Poly_Triangulation)& mesh) {
        return !mesh.IsNull() && mesh->HasNormals() && mesh->NbNodes() > 0;
    }

    static std::atomic<long>& Counter(int which) {
        static std::atomic<long> counters[3];
        return counters[which];
    }

    void Perform(const TopoDS_Shape& shape, const gp_Trsf& trsf, Mesh mesh) {
        Counter(0).fetch_add(1);
        myDone = false;
        if (shape.IsNull()) return;
        const std::vector<TopoDS_Face> originals = Faces(shape);
        bool anyNormals = false;
        if (mesh == Mesh::Copy) {
            for (const TopoDS_Face& face : originals) {
                TopLoc_Location location;
                anyNormals = anyNormals || HasNormals(BRep_Tool::Triangulation(face, location));
            }
        }
        TopoDS_Shape input = shape;
        std::vector<Moved> moved;
        if (anyNormals) {
            Counter(1).fetch_add(1);
            myCopy = std::make_unique<BRepBuilderAPI_Copy>(shape, Standard_True, Standard_True);
            if (!myCopy->IsDone() || myCopy->Shape().IsNull()) return;
            input = myCopy->Shape();
            const std::vector<TopoDS_Face> copies = Faces(input);
            if (copies.size() != originals.size()) return;
            std::vector<Handle(Poly_Triangulation)> savedMeshes;
            for (size_t i = 0; i < copies.size(); ++i) {
                Moved entry;
                entry.mesh = BRep_Tool::Triangulation(copies[i], entry.location);
                if (HasNormals(entry.mesh)) {
                    // The copy owns its mesh (copyGeom copies it); never take normals off a shown part's mesh.
                    TopLoc_Location originalLocation;
                    if (BRep_Tool::Triangulation(originals[i], originalLocation) == entry.mesh) return;
                    for (size_t k = 0; k < savedMeshes.size() && entry.normals < 0; ++k)
                        if (savedMeshes[k] == entry.mesh) entry.normals = static_cast<int>(k);
                    if (entry.normals < 0) {
                        std::vector<gp_Vec3f> normals;
                        normals.reserve(entry.mesh->NbNodes());
                        for (int node = 1; node <= entry.mesh->NbNodes(); ++node) {
                            gp_Vec3f normal;
                            entry.mesh->Normal(node, normal);
                            normals.push_back(normal);
                        }
                        entry.normals = static_cast<int>(mySaved.size());
                        mySaved.push_back(std::move(normals));
                        savedMeshes.push_back(entry.mesh);
                    }
                }
                moved.push_back(std::move(entry));
            }
            for (const Handle(Poly_Triangulation)& saved : savedMeshes) saved->RemoveNormals();
        }
        myTransform = std::make_unique<BRepBuilderAPI_Transform>(
            input, trsf, Standard_True, mesh == Mesh::Copy ? Standard_True : Standard_False);
        if (!myTransform->IsDone() || myTransform->Shape().IsNull()) return;
        if (anyNormals) {
            const std::vector<TopoDS_Face> results = Faces(myTransform->Shape());
            if (results.size() != moved.size()) return;
            for (size_t i = 0; i < results.size(); ++i) {
                if (moved[i].normals < 0) continue;
                const std::vector<gp_Vec3f>& normals = mySaved[moved[i].normals];
                TopLoc_Location location;
                const Handle(Poly_Triangulation) target = BRep_Tool::Triangulation(results[i], location);
                if (target.IsNull() || target->NbNodes() != static_cast<int>(normals.size())) return;
                // The pairing by walk order must be right: the first point of the result face sits where
                // the transform puts the first point of the copy's face. If not, the move is not done.
                // The allowed distance follows the size of the points in the mesh's own frame too: a mesh
                // kept as floats (a GLB import) far from its place's origin rounds there, not in the world.
                const gp_Pnt local = moved[i].mesh->Node(1);
                const gp_Pnt want = local.Transformed(moved[i].location.Transformation()).Transformed(trsf);
                const gp_Pnt got = target->Node(1).Transformed(location.Transformation());
                const double size = 1.0 + want.XYZ().Modulus() + local.XYZ().Modulus()
                    + target->Node(1).XYZ().Modulus();
                const double allowed = (moved[i].mesh->IsDoublePrecision() ? 1.0e-6 : 1.0e-5) * size;
                if (got.Distance(want) > allowed) return;
                ++myFacesMoved;
                if (target->HasNormals()) continue; // the same mesh, already given back at another place
                // A point p of the copy's mesh sits at Lcopy * p; it ends at T * Lcopy * p, and the
                // result mesh holds it in its own frame: inv(Lresult) * T * Lcopy * p.
                gp_Trsf faceTrsf = location.Transformation().Inverted();
                faceTrsf.Multiply(trsf);
                faceTrsf.Multiply(moved[i].location.Transformation());
                target->AddNormals();
                for (int node = 1; node <= target->NbNodes(); ++node) {
                    const gp_Vec3f& normal = normals[node - 1];
                    // A stored normal of zero length has no direction (gp_Dir would throw and the whole
                    // export, unit change or Join would be refused): it stays zero, as OCCT keeps it.
                    if (normal.x() == 0.0f && normal.y() == 0.0f && normal.z() == 0.0f) {
                        target->SetNormal(node, gp_Vec3f(0.0f, 0.0f, 0.0f));
                        continue;
                    }
                    gp_Dir direction(normal.x(), normal.y(), normal.z());
                    direction.Transform(faceTrsf);
                    target->SetNormal(node, direction);
                }
            }
        }
        Counter(2).fetch_add(myFacesMoved);
        myShape = myTransform->Shape();
        myDone = true;
    }

    bool myDone = false;
    TopoDS_Shape myShape;
    std::unique_ptr<BRepBuilderAPI_Copy> myCopy;
    std::unique_ptr<BRepBuilderAPI_Transform> myTransform;
    std::vector<std::vector<gp_Vec3f>> mySaved;
    int myFacesMoved = 0;
};

} // namespace core3d
