#pragma once

#include <cstdint>
#include <vector>

#include "mse/editor/uistate.h"
#include "mse/render/mechanismshapes.h"
#include "mse/render/overlay.h"
#include "mse/render/scenerenderer.h"
#include "mse/scene/scene.h"

// What the viewport draws over a scene, as a batch of the overlay pass: the editor's grid and the mechanism of the
// model; and the mechanism's shapes, as generated draws of the scene renderer. The mechanism is the engine's
// (mse/render/mechanismoverlay.h, mechanismshapes.h), which the exported program draws too.
namespace mse::editor
{
    // Fills an overlay batch (cleared first) with what the viewport draws over a scene: the grid, the axes of the
    // bodies, glyphs for joints, drivers, spring-dampers, points of interest, lights and cameras, and for a body
    // without a mesh lines from its origin to the points its joints, spring-dampers and points of interest use - of
    // the mechanism only the axes and the drivers' glyphs where the mode draws no wires.
    // `selected` are the entities, sorted, drawn in the highlight color. Every shape but the grid carries its
    // entity for a pick.
    void buildSceneOverlay(const Scene& scene, const ViewportOverlays& overlays, const EditorCamera& camera, const RenderView& view, uint32_t width, uint32_t height, const std::vector<Entity>& selected, OverlayBatch& batch, double pixelScale = 1.0);

    // Fills `draws` (cleared first) with the mechanism's shapes of `shown` as the viewport draws them: none unless
    // the mode draws shapes (SHAPES, BOTH); the bodies' with Links, the elements' with Glyphs; every draw carries its
    // entity. `extent` is computeMechanismExtent of the document (not of a run's copy: the sizes stay while the
    // mechanism moves, and are the exported program's, whose pack holds the document).
    void buildSceneShapes(const Scene& shown, double extent, const ViewportOverlays& overlays, std::vector<GeneratedDraw>& draws);
}
