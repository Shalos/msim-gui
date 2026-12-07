#include "meshprimitives.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <numbers>
#include <string>
#include <vector>

namespace mse
{
    namespace
    {
        constexpr float Pi = std::numbers::pi_v<float>;

        const std::array<std::string_view, 8> PrimitiveNames = {"sphere", "box", "cylinder", "capsule", "plane", "arrow", "axis_triad", "spring_coil"};

        uint32_t clampSegments(uint32_t segments, uint32_t minimum = MinPrimitiveSegments)
        {
            return std::clamp(segments, minimum, MaxPrimitiveSegments);
        }

        float clampSize(float value)
        {
            return std::isfinite(value) ? std::max(0.0f, value) : 0.0f;
        }

        // Collects the vertices and triangles of one primitive.
        struct Builder
        {
            std::vector<Vertex> Vertices;
            std::vector<uint32_t> Indices;

            uint32_t Add(const glm::vec3& position, const glm::vec3& normal, const glm::vec2& uv, const glm::vec4& color = glm::vec4(1.0f))
            {
                Vertex vertex;
                vertex.Position[0] = position.x;
                vertex.Position[1] = position.y;
                vertex.Position[2] = position.z;
                vertex.Normal[0] = normal.x;
                vertex.Normal[1] = normal.y;
                vertex.Normal[2] = normal.z;
                vertex.Uv[0] = uv.x;
                vertex.Uv[1] = uv.y;
                vertex.Color[0] = color.r;
                vertex.Color[1] = color.g;
                vertex.Color[2] = color.b;
                vertex.Color[3] = color.a;
                Vertices.push_back(vertex);
                return static_cast<uint32_t>(Vertices.size() - 1);
            }

            void Triangle(uint32_t a, uint32_t b, uint32_t c)
            {
                Indices.push_back(a);
                Indices.push_back(b);
                Indices.push_back(c);
            }

            // a, b, c, d counter-clockwise seen from outside.
            void Quad(uint32_t a, uint32_t b, uint32_t c, uint32_t d)
            {
                Triangle(a, b, c);
                Triangle(a, c, d);
            }

            // A grid of (columns + 1) x (rows + 1) vertices added row by row starting at `first` becomes quads. Seen
            // from outside the columns must run to the right and the rows downwards.
            void Grid(uint32_t first, uint32_t columns, uint32_t rows)
            {
                for(uint32_t r = 0; r < rows; ++r)
                {
                    for(uint32_t c = 0; c < columns; ++c)
                    {
                        const uint32_t a = first + r * (columns + 1) + c;
                        const uint32_t b = a + columns + 1;
                        Quad(a, b, b + 1, a + 1);
                    }
                }
            }

            MeshData Finish(std::string name)
            {
                generateTangents(Vertices, Indices);
                MeshData mesh;
                appendSubmesh(mesh, std::move(name), Vertices, Indices);
                return mesh;
            }
        };

        // The direction around the Y axis at step s of `segments`: +X at 0, towards -Z first, so that with v going
        // down the surface (u, v) is the texture seen the right way round from outside. Step `segments` is step 0
        // again, exactly: the two ends of the seam have the same position.
        glm::vec3 around(uint32_t s, uint32_t segments)
        {
            const float angle = static_cast<float>(s % segments) / static_cast<float>(segments) * 2.0f * Pi;
            return glm::vec3(std::cos(angle), 0.0f, -std::sin(angle));
        }

        // Part of a sphere: rings from polar angle `from` to `to` (0 is +Y), centered at (0, centerY, 0).
        // v runs from v0 to v1.
        void addSphereBand(Builder& builder, float radius, float centerY, float from, float to, float v0, float v1, uint32_t segments, uint32_t rings)
        {
            const uint32_t first = static_cast<uint32_t>(builder.Vertices.size());
            for(uint32_t r = 0; r <= rings; ++r)
            {
                const float t = static_cast<float>(r) / static_cast<float>(rings);
                const float polar = from + (to - from) * t;
                //exactly 0 at the poles (sin of the float nearest to pi is -8.7e-8), so a pole is one point
                const float sinPolar = std::fabs(std::sin(polar)) < 1e-6f ? 0.0f : std::sin(polar);
                for(uint32_t s = 0; s <= segments; ++s)
                {
                    const float u = static_cast<float>(s) / static_cast<float>(segments);
                    const glm::vec3 normal = around(s, segments) * sinPolar + glm::vec3(0.0f, std::cos(polar), 0.0f);
                    builder.Add(normal * radius + glm::vec3(0.0f, centerY, 0.0f), normal, glm::vec2(u, v0 + (v1 - v0) * t));
                }
            }
            builder.Grid(first, segments, rings);
        }

        // The side of a cone or cylinder around Y between two rings, with the normals of a surface of revolution.
        void addSide(Builder& builder, float radius0, float y0, float radius1, float y1, float v0, float v1, uint32_t segments, const glm::vec4& color = glm::vec4(1.0f))
        {
            const uint32_t first = static_cast<uint32_t>(builder.Vertices.size());
            // The normal of the generating line from (radius0, y0) to (radius1, y1): perpendicular to it, outwards.
            const glm::vec2 line(radius1 - radius0, y1 - y0);
            const float lineLength = glm::length(line);
            const glm::vec2 lineNormal = lineLength > 0.0f ? glm::vec2(line.y, -line.x) / lineLength : glm::vec2(1.0f, 0.0f);
            // y0 is the upper ring: the line runs downwards, and (line.y, -line.x) then points inwards.
            const float sign = y0 > y1 ? -1.0f : 1.0f;
            for(uint32_t r = 0; r < 2; ++r)
            {
                for(uint32_t s = 0; s <= segments; ++s)
                {
                    const float u = static_cast<float>(s) / static_cast<float>(segments);
                    const glm::vec3 direction = around(s, segments);
                    const glm::vec3 normal = glm::normalize(direction * (lineNormal.x * sign) + glm::vec3(0.0f, lineNormal.y * sign, 0.0f));
                    builder.Add(direction * (r == 0 ? radius0 : radius1) + glm::vec3(0.0f, r == 0 ? y0 : y1, 0.0f), normal, glm::vec2(u, r == 0 ? v0 : v1), color);
                }
            }
            builder.Grid(first, segments, 1);
        }

        // A disc around the Y axis at height y, facing up or down.
        void addCap(Builder& builder, float radius, float y, bool up, uint32_t segments, const glm::vec4& color = glm::vec4(1.0f))
        {
            const glm::vec3 normal(0.0f, up ? 1.0f : -1.0f, 0.0f);
            const uint32_t center = builder.Add(glm::vec3(0.0f, y, 0.0f), normal, glm::vec2(0.5f, 0.5f), color);
            const uint32_t first = static_cast<uint32_t>(builder.Vertices.size());
            for(uint32_t s = 0; s <= segments; ++s)
            {
                const glm::vec3 direction = around(s, segments);
                //the texture seen from the side the cap faces: x to the right, and z down (up cap) or up (down cap)
                builder.Add(direction * radius + glm::vec3(0.0f, y, 0.0f), normal, glm::vec2(0.5f + 0.5f * direction.x, 0.5f + (up ? 0.5f : -0.5f) * direction.z), color);
            }
            for(uint32_t s = 0; s < segments; ++s)
            {
                if(up)
                {
                    builder.Triangle(center, first + s, first + s + 1);
                }
                else
                {
                    builder.Triangle(center, first + s + 1, first + s);
                }
            }
        }

        void addArrow(Builder& builder, float length, float shaftRadius, float headLength, float headRadius, uint32_t segments, const glm::vec4& color)
        {
            const float head = std::min(headLength, length);
            const float shaft = length - head;
            addCap(builder, shaftRadius, 0.0f, false, segments, color);
            addSide(builder, shaftRadius, shaft, shaftRadius, 0.0f, 0.0f, 0.5f, segments, color);
            addCap(builder, headRadius, shaft, false, segments, color);
            addSide(builder, 0.0f, length, headRadius, shaft, 0.5f, 1.0f, segments, color);
        }

        // Rotates the vertices from index `first` on: Y to X (about Z by -90 degrees) or Y to Z (about X by +90).
        void turnFromY(Builder& builder, uint32_t first, bool toX)
        {
            for(uint64_t i = first; i < builder.Vertices.size(); ++i)
            {
                Vertex& vertex = builder.Vertices[i];
                for(float* v : {vertex.Position, vertex.Normal})
                {
                    const glm::vec3 old(v[0], v[1], v[2]);
                    const glm::vec3 turned = toX ? glm::vec3(old.y, -old.x, old.z) : glm::vec3(old.x, -old.z, old.y);
                    v[0] = turned.x;
                    v[1] = turned.y;
                    v[2] = turned.z;
                }
            }
        }
    }

    MeshData makeSphere(float radius, uint32_t segments, uint32_t rings)
    {
        Builder builder;
        addSphereBand(builder, clampSize(radius), 0.0f, 0.0f, Pi, 0.0f, 1.0f, clampSegments(segments), clampSegments(rings, 2));
        return builder.Finish("sphere");
    }

    MeshData makeBox(const glm::vec3& size)
    {
        const glm::vec3 half = glm::vec3(clampSize(size.x), clampSize(size.y), clampSize(size.z)) * 0.5f;
        Builder builder;
        // Per face: the normal, the direction of u and the direction in which v grows (downwards in the texture).
        const glm::vec3 faces[6][3] = {
            {{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}, {0.0f, -1.0f, 0.0f}},
            {{-1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, -1.0f, 0.0f}},
            {{0.0f, 1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
            {{0.0f, -1.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, -1.0f}},
            {{0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}},
            {{0.0f, 0.0f, -1.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}},
        };
        for(const glm::vec3* face : faces)
        {
            const glm::vec3 n = face[0] * half;
            const glm::vec3 right = face[1] * half;
            const glm::vec3 down = face[2] * half;
            const uint32_t a = builder.Add(n - right - down, face[0], glm::vec2(0.0f, 0.0f));
            const uint32_t b = builder.Add(n - right + down, face[0], glm::vec2(0.0f, 1.0f));
            const uint32_t c = builder.Add(n + right + down, face[0], glm::vec2(1.0f, 1.0f));
            const uint32_t d = builder.Add(n + right - down, face[0], glm::vec2(1.0f, 0.0f));
            builder.Quad(a, b, c, d);
        }
        return builder.Finish("box");
    }

    MeshData makeCylinder(float radius, float height, uint32_t segments)
    {
        const float r = clampSize(radius);
        const float half = clampSize(height) * 0.5f;
        const uint32_t n = clampSegments(segments);
        Builder builder;
        addSide(builder, r, half, r, -half, 0.0f, 1.0f, n);
        addCap(builder, r, half, true, n);
        addCap(builder, r, -half, false, n);
        return builder.Finish("cylinder");
    }

    MeshData makeCapsule(float radius, float height, uint32_t segments, uint32_t rings)
    {
        const float r = clampSize(radius);
        const float half = clampSize(height) * 0.5f;
        const uint32_t n = clampSegments(segments);
        const uint32_t m = clampSegments(rings, 1);
        // v by arc length along the profile: quarter circle, line, quarter circle.
        const float arc = 0.5f * Pi * r;
        const float total = std::max(2.0f * arc + 2.0f * half, 1e-30f);
        Builder builder;
        addSphereBand(builder, r, half, 0.0f, 0.5f * Pi, 0.0f, arc / total, n, m);
        addSide(builder, r, half, r, -half, arc / total, 1.0f - arc / total, n);
        addSphereBand(builder, r, -half, 0.5f * Pi, Pi, 1.0f - arc / total, 1.0f, n, m);
        return builder.Finish("capsule");
    }

    MeshData makePlane(float sizeX, float sizeZ)
    {
        const float x = clampSize(sizeX) * 0.5f;
        const float z = clampSize(sizeZ) * 0.5f;
        const glm::vec3 normal(0.0f, 1.0f, 0.0f);
        Builder builder;
        const uint32_t a = builder.Add(glm::vec3(-x, 0.0f, -z), normal, glm::vec2(0.0f, 0.0f));
        const uint32_t b = builder.Add(glm::vec3(-x, 0.0f, z), normal, glm::vec2(0.0f, 1.0f));
        const uint32_t c = builder.Add(glm::vec3(x, 0.0f, z), normal, glm::vec2(1.0f, 1.0f));
        const uint32_t d = builder.Add(glm::vec3(x, 0.0f, -z), normal, glm::vec2(1.0f, 0.0f));
        builder.Quad(a, b, c, d);
        return builder.Finish("plane");
    }

    MeshData makeArrow(float length, float shaftRadius, float headLength, float headRadius, uint32_t segments)
    {
        Builder builder;
        addArrow(builder, clampSize(length), clampSize(shaftRadius), clampSize(headLength), clampSize(headRadius), clampSegments(segments), glm::vec4(1.0f));
        return builder.Finish("arrow");
    }

    MeshData makeAxisTriad(float length, float shaftRadius, uint32_t segments)
    {
        const float l = clampSize(length);
        const float r = clampSize(shaftRadius);
        const uint32_t n = clampSegments(segments);
        Builder builder;
        addArrow(builder, l, r, 0.2f * l, 3.0f * r, n, glm::vec4(1.0f, 0.0f, 0.0f, 1.0f));
        turnFromY(builder, 0, true);
        addArrow(builder, l, r, 0.2f * l, 3.0f * r, n, glm::vec4(0.0f, 1.0f, 0.0f, 1.0f));
        const uint32_t third = static_cast<uint32_t>(builder.Vertices.size());
        addArrow(builder, l, r, 0.2f * l, 3.0f * r, n, glm::vec4(0.0f, 0.0f, 1.0f, 1.0f));
        turnFromY(builder, third, false);
        return builder.Finish("axis_triad");
    }

    MeshData makeSpringCoil(float radius, float length, float turns, float wireRadius, uint32_t segmentsPerTurn, uint32_t wireSegments)
    {
        const float coilRadius = clampSize(radius);
        const float coilLength = clampSize(length);
        const float wire = clampSize(wireRadius);
        // At most 256 turns: with the largest segment count that is 262144 rings, still a bounded mesh.
        const float coilTurns = std::isfinite(turns) ? std::clamp(turns, 0.25f, 256.0f) : 1.0f;
        const uint32_t around_ = clampSegments(segmentsPerTurn);
        const uint32_t ring = clampSegments(wireSegments);
        const uint32_t steps = std::max(1u, static_cast<uint32_t>(std::ceil(coilTurns * static_cast<float>(around_))));

        Builder builder;
        const uint32_t first = static_cast<uint32_t>(builder.Vertices.size());
        glm::vec3 startCenter(0.0f);
        glm::vec3 startTangent(0.0f);
        glm::vec3 endCenter(0.0f);
        glm::vec3 endTangent(0.0f);
        for(uint32_t i = 0; i <= steps; ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(steps);
            const float angle = t * coilTurns * 2.0f * Pi;
            const glm::vec3 radial(std::cos(angle), 0.0f, -std::sin(angle));
            const glm::vec3 center = radial * coilRadius + glm::vec3(0.0f, t * coilLength, 0.0f);
            //derivative of the center line by t, and the frame of the wire's cross-section around it
            glm::vec3 tangent = glm::vec3(-std::sin(angle), 0.0f, -std::cos(angle)) * (coilRadius * coilTurns * 2.0f * Pi) + glm::vec3(0.0f, coilLength, 0.0f);
            const float tangentLength = glm::length(tangent);
            tangent = tangentLength > 0.0f ? tangent / tangentLength : glm::vec3(0.0f, 1.0f, 0.0f);
            const glm::vec3 side = glm::normalize(glm::cross(tangent, radial));
            for(uint32_t k = 0; k <= ring; ++k)
            {
                //the last vertex of the ring is the first again, exactly
                const float a = static_cast<float>(k % ring) / static_cast<float>(ring) * 2.0f * Pi;
                const glm::vec3 normal = radial * std::cos(a) + side * std::sin(a);
                builder.Add(center + normal * wire, normal, glm::vec2(static_cast<float>(k) / static_cast<float>(ring), t * coilTurns));
            }
            if(i == 0)
            {
                startCenter = center;
                startTangent = tangent;
            }
            endCenter = center;
            endTangent = tangent;
        }
        // Rows run along the wire and columns around it; going around from radial towards side with the wire's
        // direction as the third axis is counter-clockwise from outside when rows are taken as "right".
        for(uint32_t i = 0; i < steps; ++i)
        {
            for(uint32_t k = 0; k < ring; ++k)
            {
                const uint32_t a = first + i * (ring + 1) + k;
                const uint32_t b = a + ring + 1;
                builder.Quad(a, a + 1, b + 1, b);
            }
        }
        // Flat ends.
        for(uint32_t end = 0; end < 2; ++end)
        {
            const glm::vec3 center = end == 0 ? startCenter : endCenter;
            const glm::vec3 normal = end == 0 ? -startTangent : endTangent;
            const uint32_t row = first + (end == 0 ? 0 : steps) * (ring + 1);
            const uint32_t centerIndex = builder.Add(center, normal, glm::vec2(0.5f, 0.5f));
            const uint32_t rim = static_cast<uint32_t>(builder.Vertices.size());
            for(uint32_t k = 0; k <= ring; ++k)
            {
                const Vertex& source = builder.Vertices[row + k];
                builder.Add(glm::vec3(source.Position[0], source.Position[1], source.Position[2]), normal, glm::vec2(source.Uv[0], 0.0f));
            }
            for(uint32_t k = 0; k < ring; ++k)
            {
                if(end == 0)
                {
                    builder.Triangle(centerIndex, rim + k + 1, rim + k);
                }
                else
                {
                    builder.Triangle(centerIndex, rim + k, rim + k + 1);
                }
            }
        }
        return builder.Finish("spring_coil");
    }

    MeshData makeWedge()
    {
        Builder builder;
        const glm::vec3 corners[3] = {{0.0f, 0.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
        // A flat face of three or four corners with its outward normal; the corners are given in an order that is
        // counter-clockwise seen from outside.
        const auto face = [&builder](std::initializer_list<glm::vec3> points, const glm::vec3& normal)
        {
            const uint32_t first = static_cast<uint32_t>(builder.Vertices.size());
            for(const glm::vec3& point : points)
            {
                builder.Add(point, normal, glm::vec2(point.x, point.y));
            }
            builder.Triangle(first, first + 1, first + 2);
            if(points.size() == 4)
            {
                builder.Triangle(first, first + 2, first + 3);
            }
        };
        const glm::vec3 top(0.0f, 0.0f, 0.5f);
        const glm::vec3 bottom(0.0f, 0.0f, -0.5f);
        face({corners[0] + top, corners[1] + top, corners[2] + top}, glm::vec3(0.0f, 0.0f, 1.0f));
        face({corners[0] + bottom, corners[2] + bottom, corners[1] + bottom}, glm::vec3(0.0f, 0.0f, -1.0f));
        //the sides: along each edge of the triangle, the outward normal in the plane
        face({corners[0] + bottom, corners[1] + bottom, corners[1] + top, corners[0] + top}, glm::vec3(0.0f, -1.0f, 0.0f));
        face({corners[1] + bottom, corners[2] + bottom, corners[2] + top, corners[1] + top}, glm::normalize(glm::vec3(1.0f, 1.0f, 0.0f)));
        face({corners[2] + bottom, corners[0] + bottom, corners[0] + top, corners[2] + top}, glm::vec3(-1.0f, 0.0f, 0.0f));
        return builder.Finish("wedge");
    }

    std::span<const std::string_view> getPrimitiveNames()
    {
        return PrimitiveNames;
    }

    std::optional<MeshData> makePrimitive(std::string_view name)
    {
        if(name == "sphere")
        {
            return makeSphere();
        }
        if(name == "box")
        {
            return makeBox();
        }
        if(name == "cylinder")
        {
            return makeCylinder();
        }
        if(name == "capsule")
        {
            return makeCapsule();
        }
        if(name == "plane")
        {
            return makePlane();
        }
        if(name == "arrow")
        {
            return makeArrow();
        }
        if(name == "axis_triad")
        {
            return makeAxisTriad();
        }
        if(name == "spring_coil")
        {
            return makeSpringCoil();
        }
        return std::nullopt;
    }
}
