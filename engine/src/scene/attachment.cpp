#include "attachment.h"

#include <cmath>

#include <glm/gtc/quaternion.hpp>

namespace mse
{
    namespace
    {
        // The bits of the identity quaternion (1, 0, 0, 0); -0.0 counts as 0, as it turns nothing either.
        bool isIdentity(const Quat& rotation)
        {
            return rotation.w == 1.0 && rotation.x == 0.0 && rotation.y == 0.0 && rotation.z == 0.0;
        }

        Vec3 rotate(const Quat& rotation, const Vec3& v)
        {
            return glm::mat3_cast(glm::normalize(rotation)) * v;
        }
    }

    Entity findAttachmentBody(const Scene& scene, Entity entity)
    {
        //the depth bounds the walk (Scene keeps it below MaxHierarchyDepth)
        Entity current = scene.GetParent(entity);
        for(uint32_t depth = 0; current != NullEntity && depth < MaxHierarchyDepth; ++depth)
        {
            if(scene.TryGet<BodyComponent>(current) != nullptr)
            {
                return current;
            }
            current = scene.GetParent(current);
        }
        return NullEntity;
    }

    Vec3 getAttachmentBodyScale(const Scene& scene, Entity body)
    {
        if(scene.GetParent(body) == NullEntity)
        {
            //a root: its numbers, bit for bit (the body's pose takes a root's numbers as well)
            return scene.TryGet<TransformComponent>(body)->Scale;
        }
        const Mat4 world = scene.GetWorldMatrix(body);
        return Vec3(glm::length(Vec3(world[0])), glm::length(Vec3(world[1])), glm::length(Vec3(world[2])));
    }

    AttachmentStatus resolveAttachmentPoint(const Scene& scene, Entity point, AttachedPoint& resolved)
    {
        resolved = AttachedPoint();
        if(point == NullEntity || !scene.IsValid(point))
        {
            return AttachmentStatus::MISSING;
        }
        resolved.Point = point;
        const AttachmentPointComponent* attachment = scene.TryGet<AttachmentPointComponent>(point);
        if(attachment == nullptr)
        {
            return AttachmentStatus::NOT_A_POINT;
        }
        const Entity body = findAttachmentBody(scene, point);
        if(body == NullEntity)
        {
            return AttachmentStatus::NO_BODY;
        }
        const TransformComponent& own = *scene.TryGet<TransformComponent>(point);
        Vec3 v = own.Position;
        Quat rotation = own.Rotation;
        bool turned = !isIdentity(own.Rotation);
        //up through the entities between the point and its body
        for(Entity current = scene.GetParent(point); current != body; current = scene.GetParent(current))
        {
            const TransformComponent& transform = *scene.TryGet<TransformComponent>(current);
            v = transform.Position + rotate(transform.Rotation, transform.Scale * v);
            turned = turned || !isIdentity(transform.Rotation);
            rotation = glm::normalize(transform.Rotation) * glm::normalize(rotation);
        }
        resolved.Body = body;
        resolved.P = getAttachmentBodyScale(scene, body) * v;
        resolved.A = turned ? rotate(rotation, attachment->Axis) : attachment->Axis;
        return AttachmentStatus::RESOLVED;
    }

    AttachmentStatus resolveAttachmentPoint(const Scene& scene, const Uuid& point, AttachedPoint& resolved)
    {
        if(point.IsNil())
        {
            resolved = AttachedPoint();
            return AttachmentStatus::UNSET;
        }
        return resolveAttachmentPoint(scene, scene.FindEntity(point), resolved);
    }

    Vec3 getAttachmentSecondPoint(const AttachedPoint& point)
    {
        return point.P - point.A;
    }

    const FieldInfo* findPointField(const ComponentInfo& component, std::string_view bodyField)
    {
        for(const FieldInfo& field : component.Fields)
        {
            if(field.BodyField != nullptr && bodyField == field.BodyField)
            {
                return &field;
            }
        }
        return nullptr;
    }

    bool getElementPoint(const Scene& scene, const Uuid& point, const Vec3& typedP, const Vec3& typedQ, Vec3& p, Vec3& q, Entity& body)
    {
        p = typedP;
        q = typedQ;
        body = NullEntity;
        AttachedPoint resolved;
        if(resolveAttachmentPoint(scene, point, resolved) != AttachmentStatus::RESOLVED)
        {
            return false;
        }
        p = resolved.P;
        q = getAttachmentSecondPoint(resolved);
        body = resolved.Body;
        return true;
    }

    Vec3 getAttachmentWorldPosition(const Scene& scene, Entity body, const Vec3& point)
    {
        if(body == NullEntity || !scene.IsValid(body))
        {
            return point;
        }
        const Mat4 world = scene.GetWorldMatrix(body);
        Vec3 axes[3];
        for(int32_t c = 0; c < 3; ++c)
        {
            const Vec3 column(world[c]);
            const double length = glm::length(column);
            axes[c] = length > 0.0 ? column / length : column;
        }
        return Vec3(world[3]) + axes[0] * point.x + axes[1] * point.y + axes[2] * point.z;
    }

    std::string checkAttachmentPoint(const Scene& scene, const Uuid& point, const Uuid& elementBody, std::string_view bodyFieldName)
    {
        AttachedPoint resolved;
        const AttachmentStatus status = resolveAttachmentPoint(scene, point, resolved);
        if(status == AttachmentStatus::NO_BODY)
        {
            return "the point '" + scene.GetName(resolved.Point) + "' is not below a body: an attachment point must be a child of a body's entity or of one of its descendants";
        }
        if(status != AttachmentStatus::RESOLVED)
        {
            return {};
        }
        const Entity body = elementBody.IsNil() ? NullEntity : scene.FindEntity(elementBody);
        if(body == resolved.Body)
        {
            return {};
        }
        const std::string where = "the point '" + scene.GetName(resolved.Point) + "' is on '" + scene.GetName(resolved.Body) + "', but " + std::string(bodyFieldName);
        if(body == NullEntity)
        {
            return where + (elementBody.IsNil() ? " is not set" : " names no entity") + ": link the point again";
        }
        return where + " is '" + scene.GetName(body) + "': link the point again or move it below '" + scene.GetName(body) + "'";
    }
}
