#include "meshdata.h"

#include <algorithm>
#include <cmath>

namespace mse
{
    namespace
    {
        glm::vec3 toVec3(const float* values)
        {
            return glm::vec3(values[0], values[1], values[2]);
        }

        // A unit vector perpendicular to a unit vector: the cross product with the coordinate axis the vector is
        // least aligned with.
        glm::vec3 anyPerpendicular(const glm::vec3& n)
        {
            const glm::vec3 axis = std::fabs(n.x) < 0.57f ? glm::vec3(1.0f, 0.0f, 0.0f) : (std::fabs(n.y) < 0.57f ? glm::vec3(0.0f, 1.0f, 0.0f) : glm::vec3(0.0f, 0.0f, 1.0f));
            return glm::normalize(glm::cross(axis, n));
        }
    }

    void Bounds::Add(const glm::vec3& point)
    {
        if(!Valid)
        {
            Min = point;
            Max = point;
            Valid = true;
            return;
        }
        Min = glm::min(Min, point);
        Max = glm::max(Max, point);
    }

    void Bounds::Add(const Bounds& other)
    {
        if(other.Valid)
        {
            Add(other.Min);
            Add(other.Max);
        }
    }

    glm::vec3 Bounds::GetCenter() const
    {
        return (Min + Max) * 0.5f;
    }

    float Bounds::GetRadius() const
    {
        return glm::length(Max - Min) * 0.5f;
    }

    Bounds Bounds::Transformed(const glm::mat4& matrix) const
    {
        Bounds result;
        if(!Valid)
        {
            return result;
        }
        for(uint32_t corner = 0; corner < 8; ++corner)
        {
            const glm::vec3 point((corner & 1) != 0 ? Max.x : Min.x, (corner & 2) != 0 ? Max.y : Min.y, (corner & 4) != 0 ? Max.z : Min.z);
            result.Add(glm::vec3(matrix * glm::vec4(point, 1.0f)));
        }
        return result;
    }

    uint64_t MeshData::GetByteSize() const
    {
        return Vertices.size() * sizeof(Vertex) + Indices.size() * sizeof(uint32_t);
    }

    glm::vec3 safeNormalize(const glm::vec3& vector, const glm::vec3& fallback)
    {
        //each component on its own: a maximum would step over a component that is not a number
        if(!std::isfinite(vector.x) || !std::isfinite(vector.y) || !std::isfinite(vector.z))
        {
            return fallback;
        }
        const float largest = std::max(std::fabs(vector.x), std::max(std::fabs(vector.y), std::fabs(vector.z)));
        if(!(largest > 0.0f))
        {
            return fallback;
        }
        const glm::vec3 scaled = vector / largest;
        return scaled / glm::length(scaled);
    }

    Bounds computeBounds(std::span<const Vertex> vertices)
    {
        Bounds bounds;
        for(const Vertex& vertex : vertices)
        {
            bounds.Add(toVec3(vertex.Position));
        }
        return bounds;
    }

    void computeFlatNormals(std::vector<Vertex>& vertices, std::vector<uint32_t>& indices)
    {
        std::vector<Vertex> flat;
        flat.reserve(indices.size());
        for(uint64_t i = 0; i + 2 < indices.size(); i += 3)
        {
            Vertex corners[3] = {vertices[indices[i]], vertices[indices[i + 1]], vertices[indices[i + 2]]};
            const glm::vec3 a = toVec3(corners[0].Position);
            //the edges are scaled to unit size first: their cross product then neither overflows nor underflows
            const glm::vec3 e1 = safeNormalize(toVec3(corners[1].Position) - a, glm::vec3(0.0f));
            const glm::vec3 e2 = safeNormalize(toVec3(corners[2].Position) - a, glm::vec3(0.0f));
            const glm::vec3 cross = glm::cross(e1, e2);
            //edges that are parallel to within float precision span no plane
            const glm::vec3 normal = glm::length(cross) > 1e-6f ? safeNormalize(cross, glm::vec3(0.0f, 1.0f, 0.0f)) : glm::vec3(0.0f, 1.0f, 0.0f);
            for(Vertex& corner : corners)
            {
                corner.Normal[0] = normal.x;
                corner.Normal[1] = normal.y;
                corner.Normal[2] = normal.z;
                flat.push_back(corner);
            }
        }
        vertices = std::move(flat);
        indices.resize(vertices.size());
        for(uint32_t i = 0; i < indices.size(); ++i)
        {
            indices[i] = i;
        }
    }

    bool generateTangents(std::span<Vertex> vertices, std::span<const uint32_t> indices)
    {
        std::vector<glm::vec3> tangents(vertices.size(), glm::vec3(0.0f));
        std::vector<glm::vec3> bitangents(vertices.size(), glm::vec3(0.0f));
        bool any = false;
        for(uint64_t i = 0; i + 2 < indices.size(); i += 3)
        {
            const uint32_t corners[3] = {indices[i], indices[i + 1], indices[i + 2]};
            if(corners[0] >= vertices.size() || corners[1] >= vertices.size() || corners[2] >= vertices.size())
            {
                continue;
            }
            const Vertex& a = vertices[corners[0]];
            const Vertex& b = vertices[corners[1]];
            const Vertex& c = vertices[corners[2]];
            //edges e1 = b - a, e2 = c - a and their UV differences: e1 = du1 * T + dv1 * B, e2 = du2 * T + dv2 * B
            const glm::vec3 e1 = toVec3(b.Position) - toVec3(a.Position);
            const glm::vec3 e2 = toVec3(c.Position) - toVec3(a.Position);
            const float du1 = b.Uv[0] - a.Uv[0];
            const float dv1 = b.Uv[1] - a.Uv[1];
            const float du2 = c.Uv[0] - a.Uv[0];
            const float dv2 = c.Uv[1] - a.Uv[1];
            const float determinant = du1 * dv2 - du2 * dv1;
            if(determinant == 0.0f || !std::isfinite(determinant))
            {
                continue;
            }
            const float r = 1.0f / determinant;
            const glm::vec3 tangent = (e1 * dv2 - e2 * dv1) * r;
            const glm::vec3 bitangent = (e2 * du1 - e1 * du2) * r;
            if(!std::isfinite(tangent.x + tangent.y + tangent.z + bitangent.x + bitangent.y + bitangent.z))
            {
                continue;
            }
            for(uint32_t corner : corners)
            {
                tangents[corner] += tangent;
                bitangents[corner] += bitangent;
            }
            any = true;
        }
        for(uint64_t i = 0; i < vertices.size(); ++i)
        {
            Vertex& vertex = vertices[i];
            const glm::vec3 n = safeNormalize(toVec3(vertex.Normal), glm::vec3(0.0f, 1.0f, 0.0f));
            //Gram-Schmidt: the part of the summed tangent's direction that is perpendicular to the normal
            const glm::vec3 direction = safeNormalize(tangents[i], glm::vec3(0.0f));
            glm::vec3 t = direction - n * glm::dot(n, direction);
            float handedness = 1.0f;
            //a summed tangent along the normal (within float precision) gives no direction either
            if(glm::length(t) > 1e-6f)
            {
                t = safeNormalize(t, glm::vec3(0.0f));
                //bitangents[i] is dP/dv with v growing downwards in the image (glTF); the bitangent of the tangent
                //frame is the direction that goes up in the image, -dP/dv
                handedness = glm::dot(glm::cross(n, t), bitangents[i]) > 0.0f ? -1.0f : 1.0f;
            }
            else
            {
                t = anyPerpendicular(n);
            }
            vertex.Tangent[0] = t.x;
            vertex.Tangent[1] = t.y;
            vertex.Tangent[2] = t.z;
            vertex.Tangent[3] = handedness;
        }
        return any;
    }

    uint32_t appendSubmesh(MeshData& mesh, std::string name, std::span<const Vertex> vertices, std::span<const uint32_t> indices, int32_t material)
    {
        Submesh submesh;
        submesh.Name = std::move(name);
        submesh.FirstIndex = static_cast<uint32_t>(mesh.Indices.size());
        submesh.IndexCount = static_cast<uint32_t>(indices.size());
        submesh.FirstVertex = static_cast<uint32_t>(mesh.Vertices.size());
        submesh.VertexCount = static_cast<uint32_t>(vertices.size());
        submesh.Material = material;
        submesh.Box = computeBounds(vertices);
        mesh.Vertices.insert(mesh.Vertices.end(), vertices.begin(), vertices.end());
        mesh.Indices.insert(mesh.Indices.end(), indices.begin(), indices.end());
        mesh.Submeshes.push_back(std::move(submesh));
        return static_cast<uint32_t>(mesh.Submeshes.size() - 1);
    }
}
