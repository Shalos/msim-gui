#pragma once

#include <span>

#include "mse/asset/assetregistry.h"
#include "mse/asset/meshdata.h"
#include "mse/render/scenerenderer.h"
#include "mse/scene/components.h"

// A camera that turns about a point it looks at: the editor's viewport camera and the exported program's free
// camera. One definition for both programs, so that the numbers of the editor's view (view.get) give the same
// picture in the exported program (--camera).
namespace mse
{
    // It looks at Target from Distance away; Yaw turns it about the world's +Y axis, Pitch lifts it (positive:
    // the camera is above the target and looks down). With Yaw 0 and Pitch 0 it stands on the +Z side and looks
    // along -Z with +Y up and +X to the right: the XY view, in which a planar model lies.
    // It is never part of a document.
    struct OrbitCamera
    {
        Vec3 Target = Vec3(0.0);
        double Yaw = 0.5;
        double Pitch = 0.35;
        double Distance = 5.0;
        bool Orthographic = false;
        // Vertical field of view of the perspective projection; the orthographic view shows the same height at
        // the target, so that switching the projection keeps the target's size.
        double FieldOfView = 0.8;
    };

    // Limits of the camera's numbers: commands refuse values beyond them, the functions below stay inside.
    inline constexpr double MinCameraDistance = 1e-6;
    inline constexpr double MaxCameraDistance = 1e12;
    inline constexpr double MinCameraFieldOfView = 0.05;
    inline constexpr double MaxCameraFieldOfView = 2.8;
    // Largest pitch: straight down or up.
    inline constexpr double MaxCameraPitch = 1.5707963267948966;

    // The camera's orientation: its axes are the rotated +X (right), +Y (up) and +Z (towards the viewer).
    Quat getOrbitRotation(const OrbitCamera& camera);
    Vec3 getOrbitPosition(const OrbitCamera& camera);
    // Height of the picture at the target in world units.
    double getOrbitViewHeight(const OrbitCamera& camera);
    // The view for a picture of the given width over height. Near and far planes follow the distance.
    RenderView makeOrbitView(const OrbitCamera& camera, double aspect);
    // Turns the camera about the target: yaw about +Y, pitch up (both radians; the pitch stops at straight up/down).
    void orbitCamera(OrbitCamera& camera, double yaw, double pitch);
    // Moves the target (and the camera with it) in the picture's plane, in world units.
    void panCamera(OrbitCamera& camera, double right, double up);
    // Multiplies the distance (factor > 0; below 1 comes closer).
    void zoomCamera(OrbitCamera& camera, double factor);
    // Puts the camera where makeFramingView looks from: at the box's center from the front right above, far
    // enough to show all of it, in perspective with that view's field of view. A box that is not valid is
    // framed as the unit sphere at the origin (as makeFramingView does).
    void frameCamera(OrbitCamera& camera, const Bounds& bounds, double aspect);
    // Looks at the center of a sphere from far enough to show all of it; the direction stays.
    void focusCamera(OrbitCamera& camera, const Vec3& center, double radius);

    // A sphere around something to look at.
    struct FocusSphere
    {
        bool Valid = false;
        Vec3 Center = Vec3(0.0);
        double Radius = 1.0;
    };

    // The sphere around the given entities and their descendants: their origins, the boxes of their visible
    // meshes, and the points their joints, spring-dampers and points of interest use. With no entity: the whole
    // scene - what it shows (bodies, meshes, joints, force elements, points); where lights, cameras and empty
    // entities stand counts only if there is nothing else. Not valid if there is nothing (an empty scene).
    FocusSphere computeFocusSphere(const Scene& scene, AssetRegistry& assets, std::span<const Entity> entities);

    // The view a model is first looked at through - what the editor's viewport shows after a file was opened and
    // what the exported program starts with (and returns to with its key F):
    //   - a planar mechanism (isPlanarMechanism): along -Z onto its plane, orthographic, the model's focus sphere
    //     filling the picture's height with a margin of a fifth;
    //   - anything else: `spatial` turned to the model's focus sphere (focusCamera: the direction stays).
    // `spatial` is the camera a model that is not planar is looked at with, and the one the planar view is
    // derived from (its field of view). A scene with nothing in it leaves the target and the distance.
    OrbitCamera makeModelCamera(const Scene& scene, AssetRegistry& assets, const OrbitCamera& spatial = OrbitCamera());
}
