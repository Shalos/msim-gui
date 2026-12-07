#include "colliderbuild.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <unordered_map>

#include "joltsetup.h"
#include "mse/physics/collidercheck.h"

namespace mse
{
    namespace
    {
        // How far the three axes of a world matrix may be from perpendicular (the cosine of the angle between two
        // of them), and how much the scales of a shape that needs equal ones may differ, relative to the largest.
        // 1e-6: far above what a chain of 256 double-precision transforms accumulates (about 1e-13), far below
        // what a user sets on purpose.
        constexpr double ShearTolerance = 1.0e-6;
        constexpr double ScaleTolerance = 1.0e-6;

        const char* const ComponentName = "Collider";

        struct IssueList
        {
            std::vector<SceneIssue>& Issues;
            bool Failed = false;

            void Add(IssueSeverity severity, const Uuid& entity, const char* field, std::string message)
            {
                Failed = Failed || severity == IssueSeverity::ERROR;
                if(Issues.size() + 1 < MaxSceneIssues)
                {
                    Issues.push_back({severity, entity, ComponentName, field, std::move(message)});
                }
                else if(Issues.size() + 1 == MaxSceneIssues)
                {
                    Issues.push_back({severity, entity, ComponentName, "", "there are more issues; they are not listed"});
                }
            }
        };

        bool isFinite(const Mat4& matrix)
        {
            for(int32_t column = 0; column < 4; column++)
            {
                for(int32_t row = 0; row < 4; row++)
                {
                    if(!std::isfinite(matrix[column][row]))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        // The axes of a world matrix at length 1 as a rotation; the lengths are not checked here.
        Quat rotationOf(const Mat4& world)
        {
            glm::dmat3 axes(world);
            for(int32_t column = 0; column < 3; column++)
            {
                const double length = glm::length(axes[column]);
                if(length > 0.0)
                {
                    axes[column] /= length;
                }
            }
            return glm::normalize(glm::quat_cast(axes));
        }

        // Position, rotation and scale of a world matrix that a shape can take: finite, no axis of length 0, not
        // mirrored, axes perpendicular. Returns false and sets `error`.
        bool decompose(const Mat4& world, Vec3& position, Quat& rotation, Vec3& scale, std::string& error)
        {
            if(!isFinite(world))
            {
                error = "the entity's world transform is not finite";
                return false;
            }
            const glm::dmat3 axes(world);
            scale = Vec3(glm::length(axes[0]), glm::length(axes[1]), glm::length(axes[2]));
            if(!(scale.x > 0.0) || !(scale.y > 0.0) || !(scale.z > 0.0) || !std::isfinite(scale.x + scale.y + scale.z))
            {
                error = std::format("the entity's world scale is [{}, {}, {}]: a collider needs a scale greater than 0 on every axis", scale.x, scale.y, scale.z);
                return false;
            }
            const Vec3 x = axes[0] / scale.x;
            const Vec3 y = axes[1] / scale.y;
            const Vec3 z = axes[2] / scale.z;
            const double shear = std::max(std::abs(glm::dot(x, y)), std::max(std::abs(glm::dot(y, z)), std::abs(glm::dot(x, z))));
            if(!(shear <= ShearTolerance))
            {
                error = std::format("the entity's world transform is sheared (its axes are {} from perpendicular): a rotated entity under a parent with different scales on its axes cannot carry a collider", shear);
                return false;
            }
            if(glm::dot(glm::cross(x, y), z) < 0.0)
            {
                error = "the entity's world transform is mirrored (a negative scale): a collider cannot be mirrored";
                return false;
            }
            position = Vec3(world[3]);
            rotation = rotationOf(world);
            return true;
        }

        // The size a primitive is built with: Collider.size times the scale, if the shape can take the scale.
        bool scaledSize(ColliderShape kind, const Vec3& size, const Vec3& scale, Vec3& result, std::string& error)
        {
            const double largest = std::max(scale.x, std::max(scale.y, scale.z));
            switch(kind)
            {
            case ColliderShape::SPHERE:
            case ColliderShape::CAPSULE:
                if(std::max(std::abs(scale.x - scale.y), std::max(std::abs(scale.y - scale.z), std::abs(scale.x - scale.z))) > ScaleTolerance * largest)
                {
                    error = std::format("a {} needs the same scale on all axes; the entity's world scale is [{}, {}, {}]", kind == ColliderShape::SPHERE ? "sphere" : "capsule", scale.x, scale.y, scale.z);
                    return false;
                }
                result = size * ((scale.x + scale.y + scale.z) / 3.0);
                return true;
            case ColliderShape::CYLINDER:
                if(std::abs(scale.x - scale.z) > ScaleTolerance * largest)
                {
                    error = std::format("a cylinder needs the same scale in x and z; the entity's world scale is [{}, {}, {}]", scale.x, scale.y, scale.z);
                    return false;
                }
                result = Vec3(size.x * 0.5 * (scale.x + scale.z), size.y * scale.y, 0.0);
                return true;
            case ColliderShape::BOX:
                result = size * scale;
                return true;
            default:
                result = Vec3(0.0);
                return true;
            }
        }

        ShapePose relativeTo(const ShapePose& frame, const ShapePose& pose)
        {
            const Quat inverse = glm::conjugate(frame.Rotation);
            return {inverse * (pose.Position - frame.Position), glm::normalize(inverse * pose.Rotation)};
        }
    }

    bool pairPassesFilter(const BuiltWorld& world, const BuiltCollider& first, const BuiltCollider& second)
    {
        if(first.Info.Body == second.Info.Body)
        {
            // Both static, or both on one body: they cannot move against each other.
            return false;
        }
        if(((first.Info.Mask >> second.Info.Layer) & 1) == 0 || ((second.Info.Mask >> first.Info.Layer) & 1) == 0)
        {
            return false;
        }
        if(first.Owner != NoBody && second.Owner != NoBody && !(first.Info.CollideConnected && second.Info.CollideConnected))
        {
            const uint64_t key = (static_cast<uint64_t>(std::min(first.Owner, second.Owner)) << 32) | std::max(first.Owner, second.Owner);
            if(std::binary_search(world.Connections.begin(), world.Connections.end(), key))
            {
                return false;
            }
        }
        return true;
    }

    bool pairHasTest(const BuiltCollider& first, const BuiltCollider& second)
    {
        return first.Shape.Class == ShapeClass::CONVEX || second.Shape.Class == ShapeClass::CONVEX;
    }

    bool buildColliders(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues, BuiltWorld& world)
    {
        ensureJoltReady();
        world = BuiltWorld();
        IssueList list{issues};
        const std::vector<Entity> entities = scene.GetEntitiesInOrder();

        // Every entity with a Body is an owner; the moving ones get a body index once they carry a collider.
        std::unordered_map<Uuid, uint32_t> ownerOf;
        std::vector<Entity> ownerEntities;
        std::vector<uint32_t> bodyOfOwner;
        for(const Entity entity : entities)
        {
            if(scene.TryGet<BodyComponent>(entity) != nullptr)
            {
                ownerOf.emplace(scene.GetId(entity), static_cast<uint32_t>(world.Owners.size()));
                world.Owners.push_back(scene.GetId(entity));
                ownerEntities.push_back(entity);
            }
        }
        bodyOfOwner.assign(world.Owners.size(), NoBody);

        uint64_t enabled = 0;
        Uuid firstBeyond;
        for(const Entity entity : entities)
        {
            const ColliderComponent* collider = scene.TryGet<ColliderComponent>(entity);
            if(collider == nullptr || !collider->Enabled)
            {
                continue;
            }
            enabled++;
            if(enabled > limits.MaxColliders)
            {
                if(enabled == static_cast<uint64_t>(limits.MaxColliders) + 1)
                {
                    firstBeyond = scene.GetId(entity);
                }
                continue;
            }
            const Uuid& id = scene.GetId(entity);
            BuiltCollider built;
            built.Info.Entity = id;
            built.Info.Name = scene.GetName(entity);
            built.Info.Shape = collider->Shape;
            built.Info.Layer = collider->Layer;
            built.Info.Mask = collider->Mask;
            built.Info.CollideConnected = collider->CollideConnected;
            built.Info.Response = collider->Response;
            bool usable = true;
            std::string error;
            if(collider->Layer < 0 || collider->Layer > 15)
            {
                list.Add(IssueSeverity::ERROR, id, "layer", std::format("the layer is {}: it must be 0 to 15", collider->Layer));
                usable = false;
            }
            if(collider->Mask < 0 || collider->Mask > 65535)
            {
                list.Add(IssueSeverity::ERROR, id, "mask", std::format("the mask is {}: it must be 0 to 65535", collider->Mask));
                usable = false;
            }
            const double quaternionLength = glm::length(collider->Rotation);
            if(!std::isfinite(quaternionLength) || !(quaternionLength > 0.0))
            {
                list.Add(IssueSeverity::ERROR, id, "rotation", "the rotation is not a quaternion of a length greater than 0");
                usable = false;
            }
            if(!std::isfinite(collider->Offset.x + collider->Offset.y + collider->Offset.z))
            {
                list.Add(IssueSeverity::ERROR, id, "offset", "the offset is not finite");
                usable = false;
            }
            Vec3 position;
            Quat rotation;
            Vec3 scale;
            const Mat4 worldMatrix = scene.GetWorldMatrix(entity);
            if(!decompose(worldMatrix, position, rotation, scale, error))
            {
                list.Add(IssueSeverity::ERROR, id, "shape", error);
                usable = false;
            }
            if(!usable)
            {
                continue;
            }
            const bool geometry = collider->Shape == ColliderShape::CONVEX_HULL || collider->Shape == ColliderShape::MESH;
            if(geometry)
            {
                std::shared_ptr<const ModelAsset> model;
                if(collider->Mesh.empty())
                {
                    error = "a convex hull or mesh shape needs a mesh";
                }
                else if(assets == nullptr)
                {
                    error = "the mesh '" + collider->Mesh + "' cannot be loaded: there is no asset registry";
                }
                else
                {
                    model = assets->GetModel(collider->Mesh);
                    if(model == nullptr)
                    {
                        error = "the mesh '" + collider->Mesh + "' cannot be loaded: " + assets->GetError(collider->Mesh);
                    }
                }
                std::vector<std::string> warnings;
                if(model == nullptr || !makeGeometryShape(model->Geometry, collider->Shape, scale, limits, built.Shape, error, warnings))
                {
                    list.Add(IssueSeverity::ERROR, id, "mesh", error);
                    continue;
                }
                for(std::string& warning : warnings)
                {
                    list.Add(IssueSeverity::WARNING, id, "mesh", std::move(warning));
                }
            }
            else
            {
                Vec3 size;
                if(!scaledSize(collider->Shape, collider->Size, scale, size, error))
                {
                    list.Add(IssueSeverity::ERROR, id, "shape", error);
                    continue;
                }
                if(!makePrimitiveShape(collider->Shape, size, built.Shape, error))
                {
                    list.Add(IssueSeverity::ERROR, id, "size", error);
                    continue;
                }
            }
            built.Info.Size = built.Shape.Size;
            built.Info.Elements = built.Shape.Elements;
            built.World.Position = Vec3(worldMatrix * Vec4(collider->Offset, 1.0));
            built.World.Rotation = glm::normalize(rotation * (collider->Rotation / quaternionLength));
            if(!std::isfinite(built.World.Position.x + built.World.Position.y + built.World.Position.z))
            {
                list.Add(IssueSeverity::ERROR, id, "offset", "the position of the shape is not finite");
                continue;
            }
            built.Local = built.World;

            // The nearest entity with a Body, from the collider's entity upwards.
            Entity owner = entity;
            for(uint32_t depth = 0; depth < MaxHierarchyDepth && owner != NullEntity && scene.TryGet<BodyComponent>(owner) == nullptr; depth++)
            {
                owner = scene.GetParent(owner);
            }
            if(owner != NullEntity && scene.TryGet<BodyComponent>(owner) != nullptr)
            {
                built.Owner = ownerOf.at(scene.GetId(owner));
                built.Info.BodyEntity = scene.GetId(owner);
            }
            world.Colliders.push_back(std::move(built));
        }
        if(enabled > limits.MaxColliders)
        {
            list.Add(IssueSeverity::ERROR, firstBeyond, "", std::format("the scene has {} enabled colliders; a collision world takes at most {}", enabled, limits.MaxColliders));
        }

        // Bodies in scene order (the order of the owners), then the colliders' poses relative to them.
        for(const BuiltCollider& collider : world.Colliders)
        {
            if(collider.Owner != NoBody && !scene.TryGet<BodyComponent>(ownerEntities[collider.Owner])->Ground)
            {
                bodyOfOwner[collider.Owner] = 0;
            }
        }
        for(uint32_t owner = 0; owner < world.Owners.size(); owner++)
        {
            if(bodyOfOwner[owner] != NoBody)
            {
                const Mat4 matrix = scene.GetWorldMatrix(ownerEntities[owner]);
                bodyOfOwner[owner] = static_cast<uint32_t>(world.Bodies.size());
                world.Bodies.push_back({world.Owners[owner], {Vec3(matrix[3]), rotationOf(matrix)}});
            }
        }
        for(BuiltCollider& collider : world.Colliders)
        {
            if(collider.Owner != NoBody && bodyOfOwner[collider.Owner] != NoBody)
            {
                collider.Info.Body = bodyOfOwner[collider.Owner];
                collider.Local = relativeTo(world.Bodies[collider.Info.Body].Pose, collider.World);
            }
        }

        // Joints connect owners.
        for(const Entity entity : entities)
        {
            const JointComponent* joint = scene.TryGet<JointComponent>(entity);
            if(joint == nullptr)
            {
                continue;
            }
            const auto first = ownerOf.find(joint->BodyI);
            const auto second = ownerOf.find(joint->BodyJ);
            if(first != ownerOf.end() && second != ownerOf.end() && first->second != second->second)
            {
                world.Connections.push_back((static_cast<uint64_t>(std::min(first->second, second->second)) << 32) | std::max(first->second, second->second));
            }
        }
        std::sort(world.Connections.begin(), world.Connections.end());
        world.Connections.erase(std::unique(world.Connections.begin(), world.Connections.end()), world.Connections.end());

        // Pairs the rules would let through but for which there is no test: said once, with the first such pair.
        std::vector<uint32_t> notConvex;
        for(uint32_t i = 0; i < world.Colliders.size(); i++)
        {
            if(world.Colliders[i].Shape.Class != ShapeClass::CONVEX)
            {
                notConvex.push_back(i);
            }
        }
        bool found = false;
        for(uint64_t i = 0; i < notConvex.size() && !found; i++)
        {
            for(uint64_t j = i + 1; j < notConvex.size() && !found; j++)
            {
                const BuiltCollider& first = world.Colliders[notConvex[i]];
                const BuiltCollider& second = world.Colliders[notConvex[j]];
                if(pairPassesFilter(world, first, second))
                {
                    found = true;
                    list.Add(IssueSeverity::WARNING, first.Info.Entity, "shape",
                             std::format("'{}' and '{}' can move against each other but are never tested: a mesh or plane is tested against convex shapes (sphere, box, capsule, cylinder, convex hull) only", first.Info.Name, second.Info.Name));
                }
            }
        }
        return !list.Failed;
    }

    bool checkColliders(const Scene& scene, AssetRegistry* assets, const PhysicsLimits& limits, std::vector<SceneIssue>& issues)
    {
        BuiltWorld world;
        return buildColliders(scene, assets, limits, issues, world);
    }

    bool checkColliderGeometry(const MeshData& mesh, ColliderShape shape, const Vec3& scale, const PhysicsLimits& limits, std::string& error, std::vector<std::string>& warnings)
    {
        ColliderShapeData data;
        return makeGeometryShape(mesh, shape, scale, limits, data, error, warnings);
    }
}
