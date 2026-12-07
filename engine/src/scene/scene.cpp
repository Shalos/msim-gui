#include "scene.h"

#include <algorithm>

#include <glm/gtc/matrix_transform.hpp>

#include "mse/core/asserts.h"

namespace mse
{
    namespace
    {
        const Uuid NilId;
        const std::string EmptyName;

        // Copies every component the table lists from one entity to another, except the identifier and the hierarchy
        // links, which the scene sets itself.
        void copyComponents(const entt::registry& from, Entity source, entt::registry& to, Entity target)
        {
            for(const ComponentInfo& info : getComponentTable())
            {
                if(info.Singleton || info.Key || std::string_view(info.Name) == "Hierarchy")
                {
                    continue;
                }
                if(!info.Has(from, source))
                {
                    continue;
                }
                //both may be the same registry: fetch the source after the target exists
                void* copy = info.Emplace(to, target);
                info.Copy(info.GetConst(from, source), copy);
            }
        }
    }

    Scene::Scene() = default;
    Scene::~Scene() = default;

    Entity Scene::CreateEntity(std::string_view name, const Uuid& id, Entity parent, uint32_t index)
    {
        if(GetEntityCount() >= MaxEntities || (!id.IsNil() && mById.contains(id)))
        {
            return NullEntity;
        }
        if(parent != NullEntity && (!IsValid(parent) || GetDepth(parent) >= MaxHierarchyDepth))
        {
            return NullEntity;
        }
        Uuid newId = id;
        while(newId.IsNil() || mById.contains(newId))
        {
            newId = Uuid::Generate();
        }
        const Entity entity = mRegistry.create();
        mRegistry.emplace<IdComponent>(entity).Value = newId;
        mRegistry.emplace<NameComponent>(entity).Name = std::string(name);
        HierarchyComponent& hierarchy = mRegistry.emplace<HierarchyComponent>(entity);
        mRegistry.emplace<TransformComponent>(entity);
        mById.emplace(newId, entity);
        hierarchy.Parent = parent != NullEntity ? GetId(parent) : NilId;
        std::vector<Uuid>& siblings = SiblingsOf(hierarchy.Parent);
        const uint64_t position = std::min<uint64_t>(index, siblings.size());
        siblings.insert(siblings.begin() + static_cast<int64_t>(position), newId);
        return entity;
    }

    void Scene::DestroyEntity(Entity entity)
    {
        MSE_ASSERT(IsValid(entity), "DestroyEntity: no such entity");
        if(!IsValid(entity))
        {
            return;
        }
        const std::vector<Entity> subtree = GetSubtree(entity);
        Unlink(entity);
        for(Entity member : subtree)
        {
            mById.erase(GetId(member));
            mRegistry.destroy(member);
        }
    }

    Entity Scene::DuplicateEntity(Entity entity)
    {
        MSE_ASSERT(IsValid(entity), "DuplicateEntity: no such entity");
        if(!IsValid(entity))
        {
            return NullEntity;
        }
        const std::vector<Entity> subtree = GetSubtree(entity);
        if(GetEntityCount() + subtree.size() > MaxEntities)
        {
            return NullEntity;
        }
        std::unordered_map<Uuid, Uuid> copies;  // original -> copy
        std::vector<Entity> created;
        created.reserve(subtree.size());
        for(Entity original : subtree)
        {
            Entity parent = GetParent(original);
            uint32_t index = AtEnd;
            std::string name = GetName(original);
            if(original == entity)
            {
                index = GetSiblingIndex(original) + 1;
                //the name with " copy", within the 256 bytes a name may have (the reflection table's limit): a longer
                //one is cut at the start of a UTF-8 character first (the copy of a name of 252 bytes and more failed)
                constexpr uint64_t MaxCopyNameBytes = 256 - 5;
                if(name.size() > MaxCopyNameBytes)
                {
                    uint64_t cut = MaxCopyNameBytes;
                    while(cut > 0 && (static_cast<uint8_t>(name[cut]) & 0xC0) == 0x80)
                    {
                        cut--;
                    }
                    name.resize(cut);
                }
                name += " copy";
            }
            else
            {
                //the parent was copied before its child: the subtree is in depth-first order
                parent = FindEntity(copies.at(GetId(parent)));
            }
            const Entity copy = CreateEntity(name, Uuid(), parent, index);
            MSE_ASSERT(copy != NullEntity, "DuplicateEntity: the copy of an existing entity could not be created");
            copyComponents(mRegistry, original, mRegistry, copy);
            //the components include the original's name
            SetName(copy, name);
            copies.emplace(GetId(original), GetId(copy));
            created.push_back(copy);
        }
        //references inside the copied subtree follow the copies
        for(Entity copy : created)
        {
            for(const ComponentInfo& info : getComponentTable())
            {
                if(info.Singleton || info.Required)
                {
                    continue;
                }
                void* instance = info.Get(mRegistry, copy);
                if(instance == nullptr)
                {
                    continue;
                }
                for(const FieldInfo& field : info.Fields)
                {
                    if(field.Type == FieldType::ENTITIES)
                    {
                        //every element that names an entity of the subtree names its copy
                        EntityList list = std::get<EntityList>(field.Get(instance));
                        for(Uuid& element : list)
                        {
                            if(const auto found = copies.find(element); found != copies.end())
                            {
                                element = found->second;
                            }
                        }
                        field.Set(instance, list);
                        continue;
                    }
                    if(field.Type != FieldType::ENTITY)
                    {
                        continue;
                    }
                    const FieldValue value = field.Get(instance);
                    const auto found = copies.find(std::get<Uuid>(value));
                    if(found != copies.end())
                    {
                        field.Set(instance, found->second);
                    }
                }
            }
        }
        return created.front();
    }

    bool Scene::IsValid(Entity entity) const
    {
        return entity != NullEntity && mRegistry.valid(entity);
    }

    Entity Scene::FindEntity(const Uuid& id) const
    {
        const auto found = mById.find(id);
        return found == mById.end() ? NullEntity : found->second;
    }

    std::vector<Entity> Scene::FindEntitiesByName(std::string_view name) const
    {
        std::vector<Entity> result;
        for(Entity entity : GetEntitiesInOrder())
        {
            if(GetName(entity) == name)
            {
                result.push_back(entity);
            }
        }
        return result;
    }

    uint32_t Scene::GetEntityCount() const
    {
        return static_cast<uint32_t>(mById.size());
    }

    std::vector<Entity> Scene::GetEntitiesInOrder() const
    {
        std::vector<Entity> result;
        result.reserve(mById.size());
        for(const Uuid& root : mRoots)
        {
            const std::vector<Entity> subtree = GetSubtree(FindEntity(root));
            result.insert(result.end(), subtree.begin(), subtree.end());
        }
        return result;
    }

    std::vector<Entity> Scene::GetSubtree(Entity entity) const
    {
        std::vector<Entity> result;
        if(!IsValid(entity))
        {
            return result;
        }
        //depth first without recursion: the stack holds the entities still to visit, the next one on top
        std::vector<Entity> pending = {entity};
        while(!pending.empty())
        {
            const Entity current = pending.back();
            pending.pop_back();
            result.push_back(current);
            const std::vector<Uuid>& children = mRegistry.get<HierarchyComponent>(current).Children;
            for(auto child = children.rbegin(); child != children.rend(); ++child)
            {
                pending.push_back(FindEntity(*child));
            }
        }
        return result;
    }

    const Uuid& Scene::GetId(Entity entity) const
    {
        MSE_ASSERT(IsValid(entity), "GetId: no such entity");
        return IsValid(entity) ? mRegistry.get<IdComponent>(entity).Value : NilId;
    }

    const std::string& Scene::GetName(Entity entity) const
    {
        MSE_ASSERT(IsValid(entity), "GetName: no such entity");
        return IsValid(entity) ? mRegistry.get<NameComponent>(entity).Name : EmptyName;
    }

    void Scene::SetName(Entity entity, std::string_view name)
    {
        MSE_ASSERT(IsValid(entity), "SetName: no such entity");
        if(IsValid(entity))
        {
            mRegistry.get<NameComponent>(entity).Name = std::string(name);
        }
    }

    Entity Scene::GetParent(Entity entity) const
    {
        MSE_ASSERT(IsValid(entity), "GetParent: no such entity");
        if(!IsValid(entity))
        {
            return NullEntity;
        }
        const Uuid& parent = mRegistry.get<HierarchyComponent>(entity).Parent;
        return parent.IsNil() ? NullEntity : FindEntity(parent);
    }

    std::vector<Entity> Scene::GetChildren(Entity entity) const
    {
        std::vector<Entity> result;
        MSE_ASSERT(IsValid(entity), "GetChildren: no such entity");
        if(IsValid(entity))
        {
            for(const Uuid& child : mRegistry.get<HierarchyComponent>(entity).Children)
            {
                result.push_back(FindEntity(child));
            }
        }
        return result;
    }

    std::vector<Entity> Scene::GetRoots() const
    {
        std::vector<Entity> result;
        result.reserve(mRoots.size());
        for(const Uuid& root : mRoots)
        {
            result.push_back(FindEntity(root));
        }
        return result;
    }

    uint32_t Scene::GetSiblingIndex(Entity entity) const
    {
        MSE_ASSERT(IsValid(entity), "GetSiblingIndex: no such entity");
        if(!IsValid(entity))
        {
            return 0;
        }
        const Entity parent = GetParent(entity);
        const std::vector<Uuid>& siblings = parent == NullEntity ? mRoots : mRegistry.get<HierarchyComponent>(parent).Children;
        const auto found = std::find(siblings.begin(), siblings.end(), GetId(entity));
        return static_cast<uint32_t>(found - siblings.begin());
    }

    uint32_t Scene::GetDepth(Entity entity) const
    {
        uint32_t depth = 0;
        //bounded even if the links were ever inconsistent
        while(IsValid(entity) && depth <= MaxHierarchyDepth)
        {
            depth++;
            entity = GetParent(entity);
        }
        return depth;
    }

    uint32_t Scene::GetHeight(Entity entity) const
    {
        uint32_t height = 0;
        for(Entity member : GetSubtree(entity))
        {
            height = std::max(height, GetDepth(member));
        }
        return height - GetDepth(entity) + 1;
    }

    bool Scene::SetParent(Entity entity, Entity parent, uint32_t index)
    {
        MSE_ASSERT(IsValid(entity), "SetParent: no such entity");
        if(!IsValid(entity) || (parent != NullEntity && !IsValid(parent)))
        {
            return false;
        }
        if(parent != NullEntity)
        {
            //the new parent must not be the entity or below it
            for(Entity ancestor = parent; ancestor != NullEntity; ancestor = GetParent(ancestor))
            {
                if(ancestor == entity)
                {
                    return false;
                }
            }
            if(GetDepth(parent) + GetHeight(entity) > MaxHierarchyDepth)
            {
                return false;
            }
        }
        Unlink(entity);
        HierarchyComponent& hierarchy = mRegistry.get<HierarchyComponent>(entity);
        hierarchy.Parent = parent != NullEntity ? GetId(parent) : NilId;
        std::vector<Uuid>& siblings = SiblingsOf(hierarchy.Parent);
        const uint64_t position = std::min<uint64_t>(index, siblings.size());
        siblings.insert(siblings.begin() + static_cast<int64_t>(position), GetId(entity));
        return true;
    }

    Mat4 Scene::GetLocalMatrix(Entity entity) const
    {
        MSE_ASSERT(IsValid(entity), "GetLocalMatrix: no such entity");
        if(!IsValid(entity))
        {
            return Mat4(1.0);
        }
        const TransformComponent& transform = mRegistry.get<TransformComponent>(entity);
        const Mat4 translation = glm::translate(Mat4(1.0), transform.Position);
        const Mat4 rotation = glm::mat4_cast(glm::normalize(transform.Rotation));
        return glm::scale(translation * rotation, transform.Scale);
    }

    Mat4 Scene::GetWorldMatrix(Entity entity) const
    {
        Mat4 world(1.0);
        uint32_t depth = 0;
        //from the entity up to its root: each parent's matrix goes on the left
        while(IsValid(entity) && depth <= MaxHierarchyDepth)
        {
            world = GetLocalMatrix(entity) * world;
            entity = GetParent(entity);
            depth++;
        }
        return world;
    }

    bool Scene::HasComponent(Entity entity, const ComponentInfo& component) const
    {
        MSE_ASSERT(!component.Singleton, "HasComponent: SimSettings belongs to the scene, not to an entity");
        return !component.Singleton && IsValid(entity) && component.Has(mRegistry, entity);
    }

    void* Scene::AddComponent(Entity entity, const ComponentInfo& component)
    {
        MSE_ASSERT(!component.Singleton && IsValid(entity), "AddComponent: no such entity, or SimSettings");
        if(component.Singleton || !IsValid(entity))
        {
            return nullptr;
        }
        return component.Emplace(mRegistry, entity);
    }

    bool Scene::RemoveComponent(Entity entity, const ComponentInfo& component)
    {
        if(component.Singleton || component.Required || !IsValid(entity) || !component.Has(mRegistry, entity))
        {
            return false;
        }
        component.Remove(mRegistry, entity);
        return true;
    }

    void* Scene::GetComponent(Entity entity, const ComponentInfo& component)
    {
        if(component.Singleton || !IsValid(entity))
        {
            return nullptr;
        }
        return component.Get(mRegistry, entity);
    }

    const void* Scene::GetComponent(Entity entity, const ComponentInfo& component) const
    {
        if(component.Singleton || !IsValid(entity))
        {
            return nullptr;
        }
        return component.GetConst(mRegistry, entity);
    }

    SimSettings& Scene::GetSettings()
    {
        return mSettings;
    }

    const SimSettings& Scene::GetSettings() const
    {
        return mSettings;
    }

    ModeMask Scene::GetMode() const
    {
        return getMode(mSettings);
    }

    entt::registry& Scene::GetRegistry()
    {
        return mRegistry;
    }

    const entt::registry& Scene::GetRegistry() const
    {
        return mRegistry;
    }

    const Json& Scene::GetEditorData() const
    {
        return mEditorData;
    }

    void Scene::SetEditorData(Json data)
    {
        if(data.is_object())
        {
            mEditorData = std::move(data);
        }
    }

    const std::vector<SimStateSnapshot>& Scene::GetStates() const
    {
        return mStates.Items;
    }

    const SceneStates& Scene::GetSceneStates() const
    {
        return mStates;
    }

    void Scene::SetSceneStates(SceneStates states)
    {
        mStates = std::move(states);
    }

    const Uuid& Scene::GetStartState() const
    {
        return mStates.StartState;
    }

    void Scene::SetStartState(const Uuid& id)
    {
        mStates.StartState = id;
    }

    const SimStateSnapshot* Scene::FindState(const Uuid& id) const
    {
        if(id.IsNil())
        {
            return nullptr;
        }
        for(const SimStateSnapshot& state : mStates.Items)
        {
            if(state.Id == id)
            {
                return &state;
            }
        }
        return nullptr;
    }

    const SimStateSnapshot* Scene::FindStateByName(std::string_view name) const
    {
        for(const SimStateSnapshot& state : mStates.Items)
        {
            if(state.Name == name)
            {
                return &state;
            }
        }
        return nullptr;
    }

    std::unique_ptr<Scene> Scene::Clone() const
    {
        std::unique_ptr<Scene> copy = std::make_unique<Scene>();
        copy->mSettings = mSettings;
        copy->mStates = mStates;
        copy->mEditorData = mEditorData;
        for(Entity entity : GetEntitiesInOrder())
        {
            const Entity parent = GetParent(entity);
            const Entity copiedParent = parent == NullEntity ? NullEntity : copy->FindEntity(GetId(parent));
            const Entity copied = copy->CreateEntity(GetName(entity), GetId(entity), copiedParent, AtEnd);
            MSE_ASSERT(copied != NullEntity, "Clone: an entity of a valid scene could not be created in the copy");
            copyComponents(mRegistry, entity, copy->mRegistry, copied);
        }
        return copy;
    }

    std::vector<Uuid>& Scene::SiblingsOf(const Uuid& parent)
    {
        if(parent.IsNil())
        {
            return mRoots;
        }
        return mRegistry.get<HierarchyComponent>(FindEntity(parent)).Children;
    }

    void Scene::Unlink(Entity entity)
    {
        const Uuid id = GetId(entity);
        std::vector<Uuid>& siblings = SiblingsOf(mRegistry.get<HierarchyComponent>(entity).Parent);
        siblings.erase(std::remove(siblings.begin(), siblings.end(), id), siblings.end());
    }
}
