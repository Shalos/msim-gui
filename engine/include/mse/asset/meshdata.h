#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include <glm/glm.hpp>

namespace mse
{
    // A vertex as the renderer draws it (64 bytes). Position, normal and tangent are in the mesh's own coordinates;
    // Tangent[3] is the handedness (+1 or -1): bitangent = cross(normal, tangent.xyz) * handedness, as in glTF.
    // Uv has its origin at the top left of the image (glTF). Color is linear and multiplies the base color.
    struct Vertex
    {
        float Position[3] = {0.0f, 0.0f, 0.0f};
        float Normal[3] = {0.0f, 1.0f, 0.0f};
        float Tangent[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        float Uv[2] = {0.0f, 0.0f};
        float Color[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    };

    // An axis-aligned box. Empty until a point is added.
    struct Bounds
    {
        glm::vec3 Min = glm::vec3(0.0f);
        glm::vec3 Max = glm::vec3(0.0f);
        bool Valid = false;

        void Add(const glm::vec3& point);
        void Add(const Bounds& other);
        glm::vec3 GetCenter() const;
        // Half the diagonal.
        float GetRadius() const;
        // The box around the eight corners after the transformation.
        Bounds Transformed(const glm::mat4& matrix) const;
    };

    // A part of a mesh that is drawn with one material: a range of triangles (three indices each). The indices are
    // relative to FirstVertex.
    struct Submesh
    {
        std::string Name;
        uint32_t FirstIndex = 0;
        uint32_t IndexCount = 0;
        uint32_t FirstVertex = 0;
        uint32_t VertexCount = 0;
        // Index into the owning model's materials; -1: none.
        int32_t Material = -1;
        Bounds Box;
    };

    // Triangle meshes in one vertex and one index array. Front faces are counter-clockwise.
    struct MeshData
    {
        std::vector<Vertex> Vertices;
        std::vector<uint32_t> Indices;
        std::vector<Submesh> Submeshes;

        uint64_t GetByteSize() const;
    };

    Bounds computeBounds(std::span<const Vertex> vertices);

    // Largest absolute coordinate a mesh keeps: squares of such values still fit a float (1e36 < 3.4e38), so
    // lengths, cross products of unit-scaled vectors and bounds stay finite. Importers set larger ones to 0.
    inline constexpr float MaxCoordinate = 1e18f;

    // The vector scaled to length 1, or `fallback` if it is zero or not finite. Scales by the largest component
    // first, so vectors with very small or very large components (whose squares would underflow or overflow)
    // are normalized exactly as well.
    glm::vec3 safeNormalize(const glm::vec3& vector, const glm::vec3& fallback);

    // Replaces indexed triangles by three vertices of their own per triangle (indices 0, 1, 2, ...), each with the
    // triangle's geometric normal: the "flat normals" glTF asks for when a mesh has none. A triangle without area
    // gets the normal (0, 1, 0). `indices` must be a multiple of 3 long and in range.
    void computeFlatNormals(std::vector<Vertex>& vertices, std::vector<uint32_t>& indices);

    // Computes the tangents of indexed triangles from positions, normals and texture coordinates.
    // Method: for every triangle the direction in which u grows (and the one in which v grows) from the solution of
    // the 2x2 system of its edges and UV differences, summed per vertex weighted by nothing but the triangle's size
    // in that system (Lengyel, "Computing Tangent Space Basis Vectors for an Arbitrary Mesh"); then per vertex
    // Gram-Schmidt against the normal, and the handedness from the sign of dot(cross(n, t), -dP/dv): glTF's v grows
    // downwards in the image, and the bitangent (the green axis of a normal map) points upwards in it.
    // This is not MikkTSpace: a normal map baked against MikkTSpace tangents shows small differences where the
    // UV mapping is sheared. A vertex whose triangles give no direction (degenerate UVs) gets an arbitrary unit
    // tangent perpendicular to its normal with handedness +1. Returns false if no triangle gave a direction.
    bool generateTangents(std::span<Vertex> vertices, std::span<const uint32_t> indices);

    // Adds a submesh to a mesh; `indices` are relative to the first of `vertices`. Returns its index.
    uint32_t appendSubmesh(MeshData& mesh, std::string name, std::span<const Vertex> vertices, std::span<const uint32_t> indices, int32_t material = -1);
}
