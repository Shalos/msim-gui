#include "orbitcamera.h"

#include <algorithm>
#include <cmath>

#include "mse/render/mechanismoverlay.h"

namespace mse
{
    namespace
    {
        // The near plane as a part of the distance, and the far plane as a multiple of it: the target is always
        // well inside, and a 32-bit depth buffer resolves the range.
        constexpr double NearFraction = 0.01;
        constexpr double FarFactor = 1000.0;

        // A box in double precision that grows by points.
        struct Box
        {
            bool Valid = false;
            Vec3 Min = Vec3(0.0);
            Vec3 Max = Vec3(0.0);

            void Add(const Vec3& point)
            {
                if(!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                {
                    return;
                }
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
        };

        // `box` grows by what the entity shows; an entity that shows nothing of its own (no body, mesh, joint,
        // force element or point: a group, a light, a camera) adds its origin to `places` instead.
        void addEntity(const Scene& scene, AssetRegistry& assets, Entity entity, Box& box, Box& places)
        {
            const Mat4 world = scene.GetWorldMatrix(entity);
            //An entity that only holds a constraint, a force element or a point has a transform that means
            //nothing: what it shows is at the points on its bodies.
            const bool element = scene.TryGet<JointComponent>(entity) != nullptr || scene.TryGet<SpringDamperComponent>(entity) != nullptr || scene.TryGet<PointOfInterestComponent>(entity) != nullptr || scene.TryGet<DriverComponent>(entity) != nullptr
                                 || scene.TryGet<AttachmentPointComponent>(entity) != nullptr || scene.TryGet<ForceComponent>(entity) != nullptr;
            const bool content = scene.TryGet<BodyComponent>(entity) != nullptr || scene.TryGet<MeshComponent>(entity) != nullptr;
            if(content)
            {
                box.Add(Vec3(world[3]));
            }
            else if(!element)
            {
                places.Add(Vec3(world[3]));
            }
            if(const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity); mesh != nullptr && mesh->Visible && !mesh->Asset.empty())
            {
                if(const std::shared_ptr<const ModelAsset> model = assets.GetModel(mesh->Asset))
                {
                    const std::vector<Submesh>& submeshes = model->Geometry.Submeshes;
                    for(uint64_t i = 0; i < submeshes.size(); ++i)
                    {
                        if((mesh->Submesh < 0 || static_cast<uint64_t>(mesh->Submesh) == i) && submeshes[i].Box.Valid)
                        {
                            const Bounds transformed = submeshes[i].Box.Transformed(glm::mat4(world));
                            box.Add(Vec3(transformed.Min));
                            box.Add(Vec3(transformed.Max));
                        }
                    }
                }
            }
            if(const JointComponent* joint = scene.TryGet<JointComponent>(entity))
            {
                box.Add(getBodyPoint(scene, joint->BodyI, joint->PointI, joint->Pi));
                box.Add(getBodyPoint(scene, joint->BodyJ, joint->PointJ, joint->Pj));
            }
            if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity))
            {
                box.Add(getBodyPoint(scene, spring->BodyI, spring->PointI, spring->Pi));
                box.Add(getBodyPoint(scene, spring->BodyJ, spring->PointJ, spring->Pj));
            }
            if(const PointOfInterestComponent* point = scene.TryGet<PointOfInterestComponent>(entity))
            {
                box.Add(getBodyPoint(scene, point->Body, point->Point, point->Position));
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                box.Add(Vec3(world[3]));
            }
            if(const DriverComponent* driver = scene.TryGet<DriverComponent>(entity))
            {
                box.Add(getBodyPoint(scene, driver->Body, Vec3(0.0)));
            }
            // Global Gravity forces have no spatial location and must never distort camera auto-framing.
            if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity); force != nullptr && force->Type != ForceType::GRAVITY)
            {
                if(!force->BodyI.IsNil())
                {
                    box.Add(getBodyPoint(scene, force->BodyI, force->PointI, force->Pi));
                }
                if(!force->BodyJ.IsNil())
                {
                    box.Add(getBodyPoint(scene, force->BodyJ, force->PointJ, force->Pj));
                }
            }
        }
    }

    Quat getOrbitRotation(const OrbitCamera& camera)
    {
        return glm::angleAxis(camera.Yaw, Vec3(0.0, 1.0, 0.0)) * glm::angleAxis(-camera.Pitch, Vec3(1.0, 0.0, 0.0));
    }

    Vec3 getOrbitPosition(const OrbitCamera& camera)
    {
        return camera.Target + getOrbitRotation(camera) * Vec3(0.0, 0.0, camera.Distance);
    }

    double getOrbitViewHeight(const OrbitCamera& camera)
    {
        return 2.0 * camera.Distance * std::tan(0.5 * camera.FieldOfView);
    }

    RenderView makeOrbitView(const OrbitCamera& camera, double aspect)
    {
        CameraComponent component;
        component.Projection = camera.Orthographic ? CameraProjection::ORTHOGRAPHIC : CameraProjection::PERSPECTIVE;
        component.FieldOfView = camera.FieldOfView;
        component.OrthographicSize = getOrbitViewHeight(camera);
        component.NearPlane = camera.Distance * NearFraction;
        component.FarPlane = camera.Distance * FarFactor;
        Mat4 world = glm::mat4_cast(getOrbitRotation(camera));
        world[3] = glm::dvec4(getOrbitPosition(camera), 1.0);
        return makeCameraView(world, component, aspect);
    }

    void orbitCamera(OrbitCamera& camera, double yaw, double pitch)
    {
        //the yaw stays in one turn, so that it does not lose digits over a long session
        camera.Yaw = std::remainder(camera.Yaw + yaw, 2.0 * 3.141592653589793);
        camera.Pitch = std::clamp(camera.Pitch + pitch, -MaxCameraPitch, MaxCameraPitch);
    }

    void panCamera(OrbitCamera& camera, double right, double up)
    {
        const Quat rotation = getOrbitRotation(camera);
        camera.Target += rotation * Vec3(right, up, 0.0);
    }

    void zoomCamera(OrbitCamera& camera, double factor)
    {
        if(factor > 0.0 && std::isfinite(factor))
        {
            camera.Distance = std::clamp(camera.Distance * factor, MinCameraDistance, MaxCameraDistance);
        }
    }

    void frameCamera(OrbitCamera& camera, const Bounds& bounds, double aspect)
    {
        // The framing view is the one definition of where a scene is looked at from; the camera's numbers are
        // read off it: the target is the point the view looks at, the angles are those of the way back to the eye.
        const RenderView view = makeFramingView(bounds, aspect);
        const Vec3 center = bounds.Valid ? Vec3(bounds.GetCenter()) : Vec3(0.0);
        const double distance = glm::length(view.Position - center);
        if(!(distance > 0.0) || !std::isfinite(distance))
        {
            return;
        }
        const Vec3 back = -view.Direction;
        camera.Target = view.Position + view.Direction * distance;
        camera.Yaw = std::atan2(back.x, back.z);
        camera.Pitch = std::asin(std::clamp(back.y, -1.0, 1.0));
        camera.Distance = std::clamp(distance, MinCameraDistance, MaxCameraDistance);
        camera.Orthographic = false;
        // A perspective projection's second diagonal element is 1 / tan(field of view / 2).
        const double scale = std::fabs(view.Projection[1][1]);
        if(scale > 0.0 && std::isfinite(scale))
        {
            camera.FieldOfView = std::clamp(2.0 * std::atan(1.0 / scale), MinCameraFieldOfView, MaxCameraFieldOfView);
        }
    }

    void focusCamera(OrbitCamera& camera, const Vec3& center, double radius)
    {
        if(!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z))
        {
            return;
        }
        camera.Target = center;
        const double safeRadius = radius > 1e-9 && std::isfinite(radius) ? radius : 1.0;
        //the sphere fits the vertical field of view with a margin of a fifth
        camera.Distance = std::clamp(1.2 * safeRadius / std::sin(0.5 * camera.FieldOfView), MinCameraDistance, MaxCameraDistance);
    }

    FocusSphere computeFocusSphere(const Scene& scene, AssetRegistry& assets, std::span<const Entity> entities)
    {
        Box box;
        Box places;
        if(entities.empty())
        {
            for(Entity entity : scene.GetEntitiesInOrder())
            {
                addEntity(scene, assets, entity, box, places);
            }
            //the whole scene is what it shows; where its lights and cameras stand counts only if it shows nothing
            if(!box.Valid)
            {
                box = places;
            }
        }
        else
        {
            for(Entity root : entities)
            {
                if(scene.IsValid(root))
                {
                    for(Entity entity : scene.GetSubtree(root))
                    {
                        addEntity(scene, assets, entity, box, places);
                    }
                }
            }
            //entities that were named are looked at wherever they are
            if(places.Valid)
            {
                box.Add(places.Min);
                box.Add(places.Max);
            }
        }
        FocusSphere sphere;
        if(!box.Valid)
        {
            return sphere;
        }
        sphere.Valid = true;
        sphere.Center = 0.5 * (box.Min + box.Max);
        const double radius = 0.5 * glm::length(box.Max - box.Min);
        //a single point (one body at its origin) still gets a view of a sensible size
        sphere.Radius = radius > 1e-9 && std::isfinite(radius) ? radius : 1.0;
        return sphere;
    }

    OrbitCamera makeModelCamera(const Scene& scene, AssetRegistry& assets, const OrbitCamera& spatial)
    {
        OrbitCamera camera = spatial;
        if(isPlanarMechanism(scene))
        {
            camera.Yaw = 0.0;
            camera.Pitch = 0.0;
            camera.Orthographic = true;
        }
        const FocusSphere sphere = computeFocusSphere(scene, assets, {});
        if(sphere.Valid)
        {
            focusCamera(camera, sphere.Center, sphere.Radius);
        }
        return camera;
    }
}
