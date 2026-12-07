#pragma once

#include <cstdint>
#include <vector>

#include "mse/render/scenerenderer.h"
#include "mse/scene/scene.h"

// A model drawn as its mechanism in lit shapes (docs/architecture.md, "The mechanism's shapes"): bodies as bars, plates and
// blocks among the points their joints, spring-dampers, points of interest and attachment points use, joints by type
// (cylinders, rails, balls, crosses, rods, cubes), spring-dampers as coils with a damper's tube, points of interest and
// attachment points as small balls. Ground is an inertial reference frame rather than a rigid body, so in automatic
// mode it emits no 3D shape (its 2D hatched ground symbols and coordinate frame are drawn by mechanismoverlay.h); a
// custom Visual or visible Mesh on ground is still drawn. The draws go to the scene renderer
// (SceneRenderer::SetGeneratedDraws), so the shapes are shaded, shadowed and picked like meshes. One definition for
// the editor's viewport and the exported program, which give it the same options: both show the same picture.
// Drivers are no shape: they keep their glyph of the mechanism's overlay (mechanismoverlay.h).
//
// Sizes are fractions of the mechanism's extent E (computeMechanismExtent), so that a small and a large model look
// alike; E is taken from the scene as it was opened and stays while the mechanism moves. The values below are the
// look the user approved (D101, D111): they may change, the rules may not.
namespace mse
{
    // --- sizes, as fractions of E ---
    // The width and depth of a bar (a planar plate's thickness along z).
    inline constexpr double ShapeBarWidth = 0.025;
    // A revolute joint's cylinder (spatial) and disc (planar), the cylindrical joint's cylinder.
    inline constexpr double ShapeJointRadius = 0.04;
    inline constexpr double ShapeJointLength = 0.12;
    inline constexpr double ShapePlanarJointLength = 0.10;
    // A spherical joint, and every joint whose axis is zero.
    inline constexpr double ShapeBallRadius = 0.06;
    // The block of a body on the j side of a prismatic joint: along the joint's axis, across it.
    inline constexpr double ShapeSliderLength = 0.12;
    inline constexpr double ShapeSliderWidth = 0.07;
    // A prismatic joint's rail on body i runs along the axis from the joint's point on body i to the slider's point
    // (the point on body j projected onto the axis), and on by this margin beyond both ends (its cross-section is a
    // bar's): half the slider's block and 0.04 E more, so the block never reaches past the rail's end.
    inline constexpr double ShapeRailMargin = 0.5 * ShapeSliderLength + 0.04;
    // The cube of a fixed joint, and the block at the origin of a moving body with no point but its origin, or with one
    // point besides it (a bar to the point as well).
    inline constexpr double ShapeFixedSize = 0.11;
    inline constexpr double ShapeBlockSize = 0.06;
    // The arms of a universal joint's cross (their radius is half a joint's).
    inline constexpr double ShapeUniversalLength = 0.16;
    // A distance joint: the balls at its ends (its rod is a quarter of a bar's width).
    inline constexpr double ShapeDistanceBallRadius = 0.03;
    // A spring-damper's coil (its wire: GeneratedCoilWire) and its damper's tube along the middle third.
    inline constexpr double ShapeCoilRadius = 0.03;
    // A coil's turns: as many as make the pitch ShapeCoilPitch times the coil's radius (the wire is scaled with the
    // pitch: a fixed number of turns makes a long spring's wire flat), at least ShapeCoilMinTurns and at most
    // ShapeCoilMaxTurns (a longer spring gets a longer pitch).
    inline constexpr double ShapeCoilPitch = 1.0;
    inline constexpr uint32_t ShapeCoilMinTurns = 3;
    inline constexpr uint32_t ShapeCoilMaxTurns = 48;
    inline constexpr double ShapeDamperRadius = 0.012;
    // A point of interest; an attachment point.
    inline constexpr double ShapePointRadius = 0.015;
    inline constexpr double ShapeAttachmentRadius = 0.012;

    // --- the rules' limits, as fractions of E (areas of E squared) ---
    // Points of a body closer than this are one point; a spring-damper shorter than it is not drawn.
    inline constexpr double ShapeMergeDistance = 1e-6;
    // A planar plate of a smaller area is collinear: a bar between its two farthest points.
    inline constexpr double ShapeMinimumPlateArea = 1e-9;
    // A custom Visual's size component of 0 is drawn this thin (a flat plate keeps its normals: the review of Phase 21).
    inline constexpr double ShapeMinimumCustomSize = 1e-6;
    // Most draws one call makes: one more than the renderer draws (SceneRenderer::MaxGeneratedDraws), so that it still
    // sees and reports the excess; the rest is not made (rule 9).
    inline constexpr uint32_t MaxMechanismDraws = SceneRenderer::MaxGeneratedDraws + 1;

    // --- colours: linear base colours of a dielectric, and its roughness ---
    inline constexpr double ShapeBodyColor[3] = {0.55, 0.58, 0.64};
    inline constexpr double ShapeGroundColor[3] = {0.35, 0.36, 0.38};
    inline constexpr double ShapeJointColor[3] = {1.0, 0.62, 0.10};
    inline constexpr double ShapeSpringColor[3] = {0.30, 0.75, 0.95};
    inline constexpr double ShapeForceColor[3] = {0.48, 0.78, 0.36};
    inline constexpr double ShapeDamperColor[3] = {0.20, 0.22, 0.25};
    inline constexpr double ShapePointColor[3] = {1.0, 0.35, 0.80};
    inline constexpr double ShapeAttachmentColor[3] = {0.30, 0.87, 0.26};
    inline constexpr double ShapeRoughness = 0.6;

    // Default opacity of generated element shapes (joints, points of interest, attachment points) attached to
    // meshed bodies when rendering in Meshes mode (used by editor, runtime, and thumbnails).
    inline constexpr double DefaultMeshedElementOpacity = 0.0;

    struct MechanismShapeOptions
    {
        // E of the scene as it was opened (computeMechanismExtent of the document, of the pack's scene).
        double Extent = 1.0;
        // The bodies' bars, plates and blocks, the ground's anchors, the sliders' blocks (the editor's switch
        // "links": bodies as their links).
        bool Bodies = true;
        // Joints, spring-dampers, points of interest, attachment points (the editor's switch "glyphs").
        bool Elements = true;
        // Every draw carries its entity for a pick (the editor); false: NullEntity (the exported program).
        bool Pickable = true;
        // Emit simplified body shapes even for bodies that have a visible MeshComponent (used in Simplified/Both
        // modes when body meshes are suppressed in SceneRenderer).
        bool IgnoreMeshes = false;
        // Opacity multiplier [0, 1] applied in Meshes mode (!IgnoreMeshes) to joints, points of interest and
        // attachment points whose attached bodies have visible meshes (spring-dampers are unaffected).
        double MeshedElementOpacity = 1.0;
    };

    // E: the diagonal of the box around every body's origin and every resolved point of a joint, spring-damper, point
    // of interest and attachment point, in world coordinates at the scene's poses; 1 (a model unit) if that is 0 or
    // not finite.
    double computeMechanismExtent(const Scene& opened);

    // Fills `draws` (cleared first) with the mechanism's shapes of `shown` (during a run its copy), in the order of
    // the entities. A draw's owner is the entity whose shape it is (a slider's block belongs to its body, a rail to
    // its joint). At most MaxMechanismDraws (a body gives at most one draw per point, a joint at most three, a
    // spring-damper at most ShapeCoilMaxTurns + 1). A draw whose matrix is not finite in single precision (a body
    // whose pose is not, a Visual size of 1e300) is not made; neither is a body whose origin is not finite.
    void buildMechanismShapes(const Scene& shown, const MechanismShapeOptions& options, std::vector<GeneratedDraw>& draws);
}
