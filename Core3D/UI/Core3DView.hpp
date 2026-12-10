//
//  Core3dView.hpp
//  Core3D
//
//  Created by Dmitry Sukhorukov on 04.06.2024.
//

#ifndef Core3dView_hpp
#define Core3dView_hpp

#include <V3d_View.hxx>
#include <Image_PixMap.hxx>

DEFINE_STANDARD_HANDLE(Core3DView, Standard_Transient)

class Core3DView : public V3d_View {
public:
    Standard_EXPORT Core3DView(const Handle(V3d_Viewer)& theViewer,
                               const V3d_TypeOfView theType);

    //! Onscreen rendering is owned by GLView's CADisplayLink. OCCT may request
    //! redraws from many modeling APIs; these overrides convert those requests
    //! into invalidation until RenderFrame() opens the one legal draw boundary.
    Standard_EXPORT void Redraw() const Standard_OVERRIDE;
    Standard_EXPORT void RedrawImmediate() const Standard_OVERRIDE;
    Standard_EXPORT void RenderFrame() const;
    //! Lesson picture (BASE-THUMB-COST, 9 Dec): OCCT's ToPixMap draws through
    //! Redraw(), which outside RenderFrame() only asks for a screen frame, so
    //! the off-screen picture stayed undrawn (black or leftover memory). This
    //! opens the draw boundary for the off-screen shot only, without MSAA or
    //! OIT (the former separate picture viewer used neither), and restores
    //! the view's rendering settings. Nothing is presented.
    Standard_EXPORT Standard_Boolean RenderToPixMap(Image_PixMap& theImage,
                                                    const Standard_Integer theWidth,
                                                    const Standard_Integer theHeight);

#if DEBUG
    //! Round 10 (founder a, d), picture checks only: YES draws with OCCT's own fitted near plane
    //! (before the repair), NO (default) with the near plane lifted toward the model.
    Standard_EXPORT static void debugSetLegacyNearPlane(bool legacy);
    //! Fable review 22 P2, checks only: YES lifts the near plane from the model alone (before the repair).
    Standard_EXPORT static void debugSetNearPlaneIgnoresFloor(bool ignore);
#endif

    Standard_EXPORT void StartRotation(const Standard_Integer X,
                                       const Standard_Integer Y,
                                       const Standard_Real zRotationThreshold);
    
    Standard_EXPORT void Rotation (const Standard_Integer X,
                                   const Standard_Integer Y);
    
    Standard_EXPORT void OrientedRotate (const Standard_Real ax, const Standard_Real ay, const Standard_Real az,
                                const Standard_Real X, const Standard_Real Y, const Standard_Real Z, const Standard_Boolean Start);
    

    //! Presentation-only lesson lighting; never persisted with a document.
    bool lessonLightingEnabled() const { return myLessonLightingEnabled; }
    bool hasUsedLessonLighting() const { return myHasUsedLessonLighting; }
    void setLessonLightingEnabled(bool enabled) {
        myLessonLightingEnabled = enabled;
        myHasUsedLessonLighting = myHasUsedLessonLighting || enabled;
        InvalidateAndRequestFrame();
    }

private:
    bool myLessonLightingEnabled = false;
    bool myHasUsedLessonLighting = false;
    void InvalidateAndRequestFrame() const;
    //! Fits the depth range for one drawn frame; returns OCCT's own near/far to restore afterwards.
    bool FitDepthRangeForFrame(Standard_Real& theOcctNear, Standard_Real& theOcctFar) const;

    Graphic3d_Vec2 myPointStart;
    Standard_Boolean myZRotation = false;
    Standard_Integer sx = 0;
    Standard_Integer sy = 0;
    Standard_Real rx = 0.;
    Standard_Real ry = 0.;
    gp_Pnt myRotateGravity;
    Graphic3d_Vertex myGravityReferencePoint;
    Graphic3d_Vec3d myRotateStartYawPitchRoll;
    
    Handle(Graphic3d_Camera) myOrbitStartCamera;
    gp_Vec              myCamStartOpToCenter;
    gp_Vec              myCamStartOpToEye;
    mutable Standard_Boolean myIsRenderingFrame = Standard_False;
};
#endif /* Core3dView_hpp */
