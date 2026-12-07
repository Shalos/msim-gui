#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <entt/entity/registry.hpp>

#include "mse/core/uuid.h"
#include "mse/scene/components.h"
#include "mse/scene/reflection.h"
#include "mse/scene/state.h"

namespace mse
{
    // Handle of an entity inside one Scene. It is not stable across scenes or files: store the entity's Uuid instead.
    using Entity = entt::entity;
    inline constexpr Entity NullEntity{entt::null};

    // Sibling index meaning "after the last sibling".
    inline constexpr uint32_t AtEnd = 0xffffffffu;
    // Most entities a scene holds. The registry's 32-bit handles have 20 bits for the entity (1048575).
    inline constexpr uint32_t MaxEntities = 1000000;
    // Deepest hierarchy (a root is at depth 1). It bounds every walk up or down the hierarchy.
    inline constexpr uint32_t MaxHierarchyDepth = 256;

    // The scene: entities with components (an EnTT registry), a hierarchy, and the simulation settings.
    //
    // Every entity has an Id (never nil, unique in the scene), a Name, a Hierarchy and a Transform. Other components
    // are added and removed through the reflection table (ComponentInfo) or, in code that knows the type, through the
    // templates below. Entities refer to each other by Uuid; a reference may name an entity that does not exist
    // (after its target was deleted): validateScene reports it, nothing retargets it.
    //
    // Order: the roots have an order, and so have the children of every entity. GetEntitiesInOrder walks the
    // hierarchy depth first in that order; files are written in it, and the simulation model is built in it.
    //
    // Functions that take an Entity expect one that IsValid; an invalid one is a programmer error (MSE_ASSERT) and
    // gives a harmless result.
    class Scene
    {
        public:
        Scene();
        ~Scene();
        Scene(const Scene&) = delete;
        Scene& operator=(const Scene&) = delete;

        // Creates an entity as the child of `parent` (or as a root) at sibling position `index`. `id` nil: a new
        // random identifier. Returns NullEntity if the identifier is in use, the scene is full, or the hierarchy
        // would get deeper than MaxHierarchyDepth.
        Entity CreateEntity(std::string_view name, const Uuid& id = Uuid(), Entity parent = NullEntity, uint32_t index = AtEnd);
        // Destroys the entity and all its descendants. References to them stay as they are.
        void DestroyEntity(Entity entity);
        // Copies the entity and its descendants with new identifiers; the copy becomes the next sibling of the
        // original and its name gets the suffix " copy". References between the copied entities point to the copies,
        // all others stay. Returns NullEntity if the scene would get too large.
        Entity DuplicateEntity(Entity entity);

        bool IsValid(Entity entity) const;
        // NullEntity if there is none.
        Entity FindEntity(const Uuid& id) const;
        std::vector<Entity> FindEntitiesByName(std::string_view name) const;
        uint32_t GetEntityCount() const;
        // All entities, depth first: every root in order, each followed by its descendants.
        std::vector<Entity> GetEntitiesInOrder() const;
        // The entity followed by its descendants, depth first.
        std::vector<Entity> GetSubtree(Entity entity) const;

        const Uuid& GetId(Entity entity) const;
        const std::string& GetName(Entity entity) const;
        void SetName(Entity entity, std::string_view name);

        // NullEntity for a root.
        Entity GetParent(Entity entity) const;
        std::vector<Entity> GetChildren(Entity entity) const;
        std::vector<Entity> GetRoots() const;
        // Position among the siblings (among the roots for a root).
        uint32_t GetSiblingIndex(Entity entity) const;
        // 1 for a root.
        uint32_t GetDepth(Entity entity) const;
        // Moves the entity (with its descendants) under `parent` (NullEntity: makes it a root) at sibling position
        // `index`, counted without the entity itself. Returns false and changes nothing if `parent` is the entity or
        // one of its descendants, or if the hierarchy would get deeper than MaxHierarchyDepth.
        bool SetParent(Entity entity, Entity parent, uint32_t index = AtEnd);

        // Translation * rotation * scale of the Transform (the rotation normalized).
        Mat4 GetLocalMatrix(Entity entity) const;
        // The product of the local matrices from the root down to the entity.
        Mat4 GetWorldMatrix(Entity entity) const;

        // Components through the reflection table. `component` must not be the singleton SimSettings.
        bool HasComponent(Entity entity, const ComponentInfo& component) const;
        // The existing component or a new one with default values.
        void* AddComponent(Entity entity, const ComponentInfo& component);
        // Returns false if the entity has none or the component is required.
        bool RemoveComponent(Entity entity, const ComponentInfo& component);
        // nullptr if the entity has none.
        void* GetComponent(Entity entity, const ComponentInfo& component);
        const void* GetComponent(Entity entity, const ComponentInfo& component) const;

        // Components by type. TryGet returns nullptr if the entity has none; Add returns the existing one or a new one.
        template <typename T>
        T* TryGet(Entity entity)
        {
            return mRegistry.try_get<T>(entity);
        }
        template <typename T>
        const T* TryGet(Entity entity) const
        {
            return mRegistry.try_get<T>(entity);
        }
        template <typename T>
        T& Add(Entity entity)
        {
            return mRegistry.get_or_emplace<T>(entity);
        }

        SimSettings& GetSettings();
        const SimSettings& GetSettings() const;
        // The model kind of the settings: one bit of ModeAll.
        ModeMask GetMode() const;

        // Editor data: what an editor keeps with the model and the simulation never reads (plot definitions, the
        // settings of an analysis panel). A JSON object, empty by default; the scene only carries it - it is
        // written as the member "editor" of a model file when it is not empty (docs/model-format.md) and read
        // back as it is, members a program does not know included. SetEditorData ignores a value that is no
        // object.
        const Json& GetEditorData() const;
        void SetEditorData(Json data);

        // Saved simulation state snapshots and the active StartState (nil = built-in "Model definition").
        const std::vector<SimStateSnapshot>& GetStates() const;
        const SceneStates& GetSceneStates() const;
        void SetSceneStates(SceneStates states);
        const Uuid& GetStartState() const;
        void SetStartState(const Uuid& id);
        const SimStateSnapshot* FindState(const Uuid& id) const;
        const SimStateSnapshot* FindStateByName(std::string_view name) const;

        // For views over component types. Entities are created and destroyed, and the hierarchy changed, only through
        // the functions above.
        entt::registry& GetRegistry();
        const entt::registry& GetRegistry() const;

        // A copy with the same identifiers, order, components, settings and editor data (for a simulation run to
        // work on).
        std::unique_ptr<Scene> Clone() const;

        private:
        std::vector<Uuid>& SiblingsOf(const Uuid& parent);
        void Unlink(Entity entity);
        uint32_t GetHeight(Entity entity) const;

        entt::registry mRegistry;
        std::unordered_map<Uuid, Entity> mById;
        std::vector<Uuid> mRoots;  // in order
        SimSettings mSettings;
        SceneStates mStates;
        Json mEditorData = Json::object();
    };
}
