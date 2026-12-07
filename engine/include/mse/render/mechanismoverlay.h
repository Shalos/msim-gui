#pragma once

#include <cstdint>
#include <span>
#include <string_view>

#include "mse/render/overlay.h"
#include "mse/render/scenerenderer.h"
#include "mse/scene/scene.h"

// A model drawn as its mechanism: bodies as lines from their origin to the points their joints, spring-dampers and
// points of interest use and to their attachment points (as MotionSim's animation draws links), with their axes;
// joints, drivers, spring-dampers, points of interest and attachment points as glyphs. A model without any mesh reads through these alone. Sizes of glyphs are in pixels, so they
// read the same at every zoom. One definition for the editor's viewport and the exported program: both show the
// same picture of the same scene.
namespace mse
{
    // The colors the two programs share beyond the mechanism itself: the axes (the editor's grid uses them for the
    // lines through the origin) and the selection (the editor's collider wireframes).
    inline constexpr OverlayColor MechanismAxisX = {224, 72, 72, 255};
    inline constexpr OverlayColor MechanismAxisY = {96, 200, 88, 255};
    inline constexpr OverlayColor MechanismAxisZ = {84, 128, 236, 255};
    inline constexpr OverlayColor MechanismSelectedColor = {255, 160, 40, 255};

    struct MechanismOverlayOptions
    {
        // The axes of every body.
        bool Axes = true;
        // Joints by type, drivers, the coils of spring-dampers, points of interest.
        bool Glyphs = true;
        // A body without a visible mesh as lines from its origin to the points something attaches to.
        bool Links = true;
        // With Glyphs: lights and cameras too (an editor's view of the scene; the exported program passes false).
        bool SceneGlyphs = true;
        // Shapes carry their entity for a pick (the editor); false: nothing of the batch can be picked.
        bool Pickable = true;
        // The mechanism's wires: with Links the lines of moving bodies, with Glyphs the glyphs of joints,
        // spring-dampers, points of interest and attachment points. False where the mechanism's shapes show them
        // (mechanismshapes.h; the modes "meshes" and "shapes"): the batch keeps the axes, the 2D hatched ground
        // symbols (with Links, when ground has no visible mesh or when IgnoreMeshes is true, and Visual is AUTO),
        // the drivers' glyphs, with Glyphs the red line of a joint pulled apart (the wires draw it with the joint's
        // glyph) and, with SceneGlyphs, lights and cameras. The red line runs, with or without the wires, from the
        // joint's point on body i - for a prismatic or cylindrical joint the point on body j projected onto the
        // joint's axis - to its point on body j where they are more than two pixels apart; a fixed joint, which
        // holds body i where it was defined, and a distance joint have none.
        bool Wires = true;
        // Treat bodies as having no visible mesh (used when body meshes are suppressed in Simplified/Wireframe modes)
        // so moving bodies still draw wire links and ground still draws its 2D hatched symbol.
        bool IgnoreMeshes = false;
        // Pixels of the picture per pixel of the screen (OverlayBuilder's pixelScale): the resolution scale the
        // picture is drawn at, so that glyphs and lines keep their size on screen.
        double PixelScale = 1.0;
    };

    // Appends the mechanism of `scene` to `batch` (which is not cleared), on top of everything, for one view and
    // one picture size. The poses are the scene's: during a run the run's copy is given. `selected`: entities,
    // sorted, whose shapes are drawn in the selection's color (the exported program passes none). Nothing is
    // added when Axes, Glyphs and Links are all off.
    void buildMechanismOverlay(const Scene& scene, const MechanismOverlayOptions& options, const RenderView& view, uint32_t width, uint32_t height, std::span<const Entity> selected, OverlayBatch& batch);

    // The world position of a point given in the coordinates of the body `body` names; the point itself if the
    // entity does not exist (a dangling reference still draws somewhere sensible: at the world's origin plus the
    // point).
    Vec3 getBodyPoint(const Scene& scene, const Uuid& body, const Vec3& point);
    // The world position of an element's point on the body `body` names: the attachment point's (mse/scene/
    // attachment.h: P on its body's pose without the scale, where the simulation puts it) if `point` is set and
    // resolves, else getBodyPoint of the typed `typedPoint`. `second` selects the second point (Q = P - A, or the
    // typed `typedSecond`).
    Vec3 getBodyPoint(const Scene& scene, const Uuid& body, const Uuid& point, const Vec3& typedPoint, const Vec3& typedSecond = Vec3(0.0), bool second = false);

    // True for a planar model with at least one body: a mechanism in the XY plane, which is looked at from +Z and
    // gets its grid in that plane. A scene without bodies (an imported model on a ground) stands on XZ.
    bool isPlanarMechanism(const Scene& scene);

    // True if `entity` or any of its ancestors has a BodyComponent (including ground): a mesh attached to a body
    // rather than a standalone scene prop.
    bool isBodyMeshEntity(const Scene& scene, Entity entity);

    // True if `body` has a visible MeshComponent (with a non-empty asset) on itself or on any non-body descendant
    // (stops descending at any child entity that has its own BodyComponent).
    bool bodyHasVisibleMesh(const Scene& scene, Entity body);

    // True if the scene has a body that is not the ground and shows no mesh (neither on itself nor on any non-body
    // descendant): a body that only the mechanism's shapes or lines show.
    bool hasBodyWithoutMesh(const Scene& scene);

    // How the mechanism is drawn:
    //   MESHES  full CAD/primitive body meshes, with simplified shapes as fallback for meshless bodies and for joints/elements
    //   SHAPES  simplified blocky mechanism shapes for all bodies (suppressing body meshes)
    //   WIRES   stick-and-glyph wireframe mechanism overlay (suppressing body meshes)
    //   BOTH    simplified shapes + wireframe overlay together (suppressing body meshes)
    //   OFF     no mechanism overlay or generated shapes (standalone/runtime only)
    //   AUTO    MESHES if the scene has a body without a mesh (hasBodyWithoutMesh), OFF otherwise (standalone/runtime)
    enum class MechanismMode : uint8_t
    {
        AUTO,
        OFF,
        MESHES,
        SHAPES,
        WIRES,
        BOTH
    };

    // "auto", "off", "meshes", "shapes", "wires", "both".
    std::string_view getMechanismModeName(MechanismMode mode);
    // False if the name is none of the six (`mode` is then not changed). "on", what packs and commands said before
    // the shapes, is read as WIRES (the picture they showed).
    bool parseMechanismMode(std::string_view name, MechanismMode& mode);
    // AUTO made MESHES or OFF for the scene (hasBodyWithoutMesh); every other mode is itself.
    MechanismMode resolveMechanismMode(MechanismMode mode, const Scene& scene);
    // Whether the mode draws anything of the mechanism for the scene: resolveMechanismMode is not OFF.
    bool isMechanismDrawn(MechanismMode mode, const Scene& scene);
    // MESHES, SHAPES or BOTH; WIRES or BOTH.
    bool drawsMechanismShapes(MechanismMode mode);
    bool drawsMechanismWires(MechanismMode mode);
    // True for SHAPES, WIRES and BOTH: body meshes (isBodyMeshEntity) are suppressed in favor of simplified shapes
    // and/or wireframe links. False for MESHES, OFF and AUTO.
    bool suppressesBodyMeshes(MechanismMode mode);
    // The mode after a press of the exported program's key M: meshes, shapes, wires, both, off, meshes again (AUTO
    // advances to MESHES).
    MechanismMode getNextMechanismMode(MechanismMode mode);
}
