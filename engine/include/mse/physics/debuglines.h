#pragma once

#include <cstdint>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/components.h"

// The colliders and contacts of a collision world as line segments, for a viewport or a test to draw. World
// coordinates, colliders at their current poses.
namespace mse
{
    enum class DebugLineKind : uint8_t
    {
        COLLIDER,
        CONTACT_POINT,
        CONTACT_NORMAL
    };

    struct DebugLine
    {
        Vec3 From = Vec3(0.0);
        Vec3 To = Vec3(0.0);
        // The collider's entity; for a contact the entity of collider A.
        Uuid Entity;
        DebugLineKind Kind = DebugLineKind::COLLIDER;
    };

    struct DebugLineOptions
    {
        // Segments of a full circle (clamped to 4 ... 256).
        uint32_t CircleSegments = 24;
        // A plane is drawn as a square of this half size around its origin, with a grid of PlaneGridLines lines
        // each way and its normal of length PlaneHalfSize / 4 at the origin.
        double PlaneHalfSize = 1.0;
        uint32_t PlaneGridLines = 5;
        // A contact point is drawn as three segments of this half length along the world axes.
        double ContactMarkerHalfSize = 0.01;
        // A contact normal is drawn from the point, this long.
        double ContactNormalLength = 0.1;
        // Most lines one call adds.
        uint32_t MaxLines = 200000;
    };

    // Appends the wireframes of all colliders, in collider order. A sphere is three great circles; a box its 12
    // edges; a capsule and a cylinder their circles and four side lines; a plane a square with a grid and its
    // normal; a convex hull the edges of its faces, each once; a mesh the three edges of every triangle (an edge
    // that two triangles share comes twice). Returns false if MaxLines cut the list: the lines of one collider are
    // either all there or not at all.
    bool collectColliderLines(const PhysicsWorld& world, const DebugLineOptions& options, std::vector<DebugLine>& lines);

    // Appends, for every point of every contact of the last Update, a marker (CONTACT_POINT, three segments) and
    // the normal (CONTACT_NORMAL, one segment from the point towards collider B). Returns false if MaxLines cut
    // the list: the four lines of one point are either all there or not at all.
    bool collectContactLines(const PhysicsWorld& world, const DebugLineOptions& options, std::vector<DebugLine>& lines);
}
