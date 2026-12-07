#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "mse/asset/assetregistry.h"
#include "mse/editor/uistate.h"
#include "mse/render/mechanismoverlay.h"
#include "mse/render/orbitcamera.h"
#include "mse/scene/scene.h"

// Geometry the viewport and the view commands share: how points of the world map to pixels of the viewport's
// picture, and when a view needs to be brought to a model. Where the things of a scene are is the engine's
// (isPlanarMechanism, getBodyPoint: mse/render/mechanismoverlay.h; FocusSphere, computeFocusSphere:
// mse/render/orbitcamera.h), which the exported program uses too. Private to the editor library.
namespace mse::editor
{
    // The rule by which the view is brought to a model without being asked (when a simulation run or a playback
    // starts): the model is "out of view" if the center of its sphere falls outside the picture or behind the eye,
    // "small" if the sphere's diameter is less than FramingMinFraction of the picture's smaller side, and "fine"
    // otherwise. Only a view that is not fine is changed.
    inline constexpr double FramingMinFraction = 0.25;

    enum class FramingNeed : uint8_t
    {
        FINE,
        OUT_OF_VIEW,
        SMALL
    };

    FramingNeed getFramingNeed(const EditorCamera& camera, const FocusSphere& sphere, double width, double height);

    // The view's matrices for a picture of the given size.
    struct ViewportTransform
    {
        Mat4 ViewProjection = Mat4(1.0);
        Mat4 InverseViewProjection = Mat4(1.0);
        double Width = 1.0;
        double Height = 1.0;
    };

    ViewportTransform makeViewportTransform(const RenderView& view, double width, double height);
    // The pixel of the picture (origin top left, x right, y down) a world point falls on, and its depth (0 near,
    // 1 far). Returns false for a point behind the eye of a perspective view (pixel and depth are then not set).
    bool projectToViewport(const ViewportTransform& transform, const Vec3& world, double& x, double& y, double& depth);
    // The ray through a pixel of the picture: a point on the near plane and the unit direction away from the eye.
    void unprojectFromViewport(const ViewportTransform& transform, double x, double y, Vec3& origin, Vec3& direction);
    // World length of one pixel of the picture at a world point; 0 for a point behind the eye.
    double getWorldPerPixel(const ViewportTransform& transform, const Vec3& world);
}
