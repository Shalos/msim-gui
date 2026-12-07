#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "mse/asset/meshdata.h"

// Meshes generated in code: the shapes the editor draws bodies, joints, springs and gizmos with, and what a Mesh
// component names as "primitive:<name>". Every function returns one submesh with normals, tangents (generateTangents)
// and texture coordinates, front faces counter-clockwise seen from outside. Y is up. Segment counts are clamped to
// [MinPrimitiveSegments, MaxPrimitiveSegments], sizes to finite values of at least 0.
namespace mse
{
    inline constexpr uint32_t MinPrimitiveSegments = 3;
    // 1024 segments around give a sphere of about a million triangles; nothing the editor draws needs more.
    inline constexpr uint32_t MaxPrimitiveSegments = 1024;

    // Centered at the origin; poles on the Y axis. `segments` around, `rings` from pole to pole (at least 2).
    // u runs around (0 at +X, growing towards -Z), v from the north pole (0) to the south pole (1).
    MeshData makeSphere(float radius = 0.5f, uint32_t segments = 32, uint32_t rings = 16);
    // Centered at the origin, 24 vertices (4 per face), every face with the whole texture.
    MeshData makeBox(const glm::vec3& size = glm::vec3(1.0f));
    // Centered at the origin, axis Y, with both caps.
    MeshData makeCylinder(float radius = 0.5f, float height = 1.0f, uint32_t segments = 32);
    // A cylinder of the given height (without the caps) with a half sphere on each end; axis Y, centered.
    MeshData makeCapsule(float radius = 0.25f, float height = 0.5f, uint32_t segments = 32, uint32_t rings = 8);
    // In the XZ plane, centered at the origin, facing +Y; visible from above only (a material can be double sided).
    MeshData makePlane(float sizeX = 1.0f, float sizeZ = 1.0f);
    // From the origin along +Y: a shaft and a cone-shaped head whose tip is at `length`.
    MeshData makeArrow(float length = 1.0f, float shaftRadius = 0.02f, float headLength = 0.2f, float headRadius = 0.06f, uint32_t segments = 16);
    // Three arrows from the origin: X red, Y green, Z blue (vertex colors).
    MeshData makeAxisTriad(float length = 1.0f, float shaftRadius = 0.02f, uint32_t segments = 16);
    // A helix of wire around the Y axis from y = 0 to y = `length` with flat ends: the picture of a spring. A spring
    // between two points is drawn by scaling Y to the distance.
    MeshData makeSpringCoil(float radius = 0.1f, float length = 1.0f, float turns = 8.0f, float wireRadius = 0.01f, uint32_t segmentsPerTurn = 16, uint32_t wireSegments = 8);
    // A prism on the right triangle (0, 0), (1, 0), (0, 1) of the XY plane, from z = -0.5 to z = 0.5, with flat
    // faces: any triangle extruded along its normal is an affine image of it (the plates of the mechanism's shapes,
    // mse/render/mechanismshapes.h). Not one of the names below: no Mesh component draws it.
    MeshData makeWedge();

    // The names makePrimitive knows: "sphere", "box", "cylinder", "capsule", "plane", "arrow", "axis_triad",
    // "spring_coil".
    std::span<const std::string_view> getPrimitiveNames();
    // The primitive of that name with the default parameters above; nothing for an unknown name.
    std::optional<MeshData> makePrimitive(std::string_view name);
}
