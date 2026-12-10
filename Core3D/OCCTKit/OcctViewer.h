// Copyright (c) 2017 OPEN CASCADE SAS
//
// This file is part of the examples of the Open CASCADE Technology software library.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE

#ifndef OcctViewer_H
#define OcctViewer_H

#include "OcctDocument.h"
#include "NativeDocumentSession.hxx"
#include "Core3DPlatformView.hxx"
#include "CafShapePrs.h"
#include "../Common/Core3DMobileResourceLimits.h"

#include <AIS_InteractiveContext.hxx>
#include <V3d_Viewer.hxx>
#include <XSControl_WorkSession.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFPrs_Style.hxx>
#include <TDF_LabelSequence.hxx>

#include "Core3DView.hpp"
#include "Core3DContext.hpp"
#include <unordered_map>
#include <functional>
#include "Core3DNativeTangentState.hxx"

//! OCCT 3D Viewer holder.
class OcctViewer
{
    std::unordered_map<Standard_Size, core3d::render::NativeTangentArrayState> myPreparedTangentArrays;
#if DEBUG
    std::function<bool(bool)> myDebugFrameObserver;
    core3d::render::NativeTangentPreparationTrace myDebugNativeFrameFailure;
    std::uint64_t myDebugNativeFrameFailures = 0;
    std::uint64_t myDebugNativeFrameSuccesses = 0;
#endif
public:
    
    //! Empty constructor.
    Standard_EXPORT OcctViewer();
    OcctViewer(const OcctViewer&) = delete;
    OcctViewer& operator=(const OcctViewer&) = delete;
    OcctViewer(OcctViewer&&) = delete;
    OcctViewer& operator=(OcctViewer&&) = delete;
    
    //! Destructor.
    Standard_EXPORT virtual ~OcctViewer();
    
    //! Release the viewer.
    Standard_EXPORT void release() noexcept;
    
public:
    
    //! Return viewer instance.
    const Handle(V3d_Viewer)& V3dViewer() const { return myViewer; }
    
    //! Return active view.
    const Handle(V3d_View)& ActiveView() const { return myView; }

    //! Lifts the lower-left axis triad by `pixels` above its default corner
    //! offset (the editor's App Store layout keeps its bottom row there on
    //! iPad). Zero restores the default. Kept across triad redisplays.
    void setTriedronLift(int pixels);
    //! Re-applies the lift after a TriedronDisplay call.
    void applyTriedronLift();
    
    //! Interactive context.
    const Handle(AIS_InteractiveContext)& AisContext() const { return myContext; }
    
    //! Invalidate active viewer.
    void Invalidate()
    {
        if (!myView.IsNull()) {
            myView->Redraw();
        }
    }
    
public:
    
    //! Perform OCCT Viewer (re)initialization.
    Standard_EXPORT bool InitViewer (Core3DPlatformView* theWin);

    //! Resize the existing drawable without recreating the OCCT viewer.
    Standard_EXPORT void Resize();

    //! Render one frame into the currently bound application-owned framebuffer.
    Standard_EXPORT bool RenderFrame();

    //! Lesson picture (BASE-THUMB-COST, 9 Dec): draws the live view once into
    //! theImage (theWidth x theHeight) through OCCT's off-screen buffer, with
    //! the same per-frame preparation as RenderFrame(). Nothing is drawn into
    //! the screen's buffer or presented. False when it could not draw.
    Standard_EXPORT bool RenderToPixMap(Image_PixMap& theImage,
                                        Standard_Integer theWidth,
                                        Standard_Integer theHeight);
    
    Standard_EXPORT void FitAll();
    Standard_EXPORT void FitBox(const Bnd_Box& box);
    Standard_EXPORT void StartRotation(int theX, int theY);
    Standard_EXPORT void Rotation(int theX, int theY);
    Standard_EXPORT void Pan(int theX, int theY, Standard_Boolean theToStart);
    Standard_EXPORT void Zoom(int theX, int theY, double theDelta);
    //! Scale the view by a finger-spacing ratio around a drawable-pixel anchor.
    Standard_EXPORT bool ZoomByFactor(double theX, double theY, double theFactor) noexcept;
    //! Zoom with no limit on zooming out (Zoom stops while the model is about a tenth of the view).
    Standard_EXPORT void ZoomWithoutLimit(int theX, int theY, double theDelta);
    Standard_EXPORT void Select(int theX, int theY, AIS_SelectionScheme scheme = AIS_SelectionScheme::AIS_SelectionScheme_XOR);
    //! One tap resolved BEHIND a presentation that is drawn on top (the move
    //! arrows): the nearest hit at the point that belongs neither to
    //! theSkipped nor to an already selected part is toggled, as a normal tap
    //! toggles what it hits. A read-only query of the hit list: nothing is
    //! highlighted, activated or deactivated. False (and no change) when only
    //! theSkipped or selected parts lie under the point.
    Standard_EXPORT bool SelectBehind(int theX, int theY, const Handle(AIS_InteractiveObject)& theSkipped);
    
    Standard_EXPORT bool ImportSTEP(const std::string &theFilename);
#ifdef DEBUG
    // The last SelectBehind walk, one entry per hit it looked at (checks only).
    static std::string& DebugLastBehindWalk() { static std::string walk; return walk; }
    // The last SelectBehind walk's time over the hit list, milliseconds (-1: none).
    static double& DebugLastBehindWalkMilliseconds() { static double time = -1; return time; }
    // Faces the edge-on rule's exact ray tested during that walk (repeats count again).
    static int& DebugLastBehindWalkFacesTested() { static int faces = -1; return faces; }
    const auto& DebugNativeFrameFailure() const { return myDebugNativeFrameFailure; }
    std::uint64_t DebugNativeFrameFailures() const { return myDebugNativeFrameFailures; }
    std::uint64_t DebugNativeFrameSuccesses() const { return myDebugNativeFrameSuccesses; }
    std::size_t DebugPreparedTangentArrayCount() const { return myPreparedTangentArrays.size(); }
    // Observe preparation only inside the viewport-owned GL draw boundary.
    // Callback runs with the owned rendering context: false before upload, true after draw.
    void DebugSetFrameObserver(std::function<bool(bool)> callback) {
        myDebugFrameObserver = std::move(callback);
    }
    //! Test-only traversal ceiling used to exercise aggregate multi-root
    //! admission without constructing tens of thousands of AIS objects.
    void SetDebugMaximumDisplayTraversalNodes(const Standard_Size theLimit)
    {
        myMaximumDisplayTraversalNodes = theLimit > 0 ? theLimit : 1;
    }
    //! Test-only leaf-presentation ceiling used to prove admission completes
    //! before any AIS occurrence is allocated or displayed.
    void SetDebugMaximumLeafPresentations(const Standard_Size theLimit)
    {
        myMaximumLeafPresentations = theLimit > 0 ? theLimit : 1;
    }
#endif
protected:
    void clearSession(const Handle(XSControl_WorkSession)& theSession);
    
    //! Display every leaf occurrence below a root as an independent AIS
    //! presentation. XCAFPrs_DocumentExplorer supplies the resolved inherited
    //! style and the accumulated occurrence location for each leaf.
    //! False means presentation failed, including resource limits and driver
    //! exceptions; it is not evidence that persisted document bytes are invalid.
    bool displayWithChildren (const Handle(TDocStd_Document)& theDocument,
                              const TDF_Label&                theLabel,
                              const XCAFPrs_Style&            theDefaultStyle);
    //! Display a deduplicated root set with one traversal budget. Validation
    //! deduplicates document labels globally, so presentation admission must
    //! not reset its resource ceiling for every free root.
    bool displayWithChildren (const Handle(TDocStd_Document)& theDocument,
                              const TDF_LabelSequence&        theLabels,
                              const XCAFPrs_Style&            theDefaultStyle);
    void clearContext();
    
protected:
    int myTriedronLiftPixels = 0;

    
    Handle(V3d_Viewer)              myViewer;  //!< main viewer
    Handle(Core3DView)              myView;    //!< main view
    Handle(Core3DContext)           myContext; //!< interactive context containing displayed objects
    core3d::NativeDocumentSession   myDocumentSession;
    // Read-only alias preserves existing document/authority identity throughout
    // this extraction. Native operations still mutate the same OCAF document.
    const Handle(OcctDocument)&     myDoc;
    Standard_Size                   myMaximumDisplayTraversalNodes = 32'768;
    Standard_Size                   myMaximumLeafPresentations =
        core3d::limits::kMaximumLeafPresentations;
};

#endif // OcctViewer_H
