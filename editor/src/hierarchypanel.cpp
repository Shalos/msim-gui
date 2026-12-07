#include "panels.h"

#include <algorithm>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstring>
#include <unordered_map>

#include <glm/geometric.hpp>
#include <imgui_internal.h>

#include "ui/modelkinds.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/editor/nodegraph.h"
#include "mse/scene/attachment.h"
#include "mse/scene/scenevalidation.h"

// The model tree (docs/architecture.md, "The model tree and the non-entity selection"). Which folder an entity is in follows from its components
// (classify below); a row is nested under the nearest ancestor that is in the same folder; rows are
// in scene order, which is model order. Every row is a named item: an entity's row is "hierarchy/<name>" (numbered
// "#k" from the second entity of a name in scene order; a name that starts with '@' gets one more), every other row
// "hierarchy/@/...".
namespace mse::editor
{
    std::vector<Uuid> getSelectionRoots(const Scene& scene, const std::vector<Uuid>& selection)
    {
        std::vector<Uuid> roots;
        for(const Uuid& id : selection)
        {
            const Entity entity = scene.FindEntity(id);
            if(entity == NullEntity)
            {
                continue;
            }
            bool underSelected = false;
            for(Entity parent = scene.GetParent(entity); parent != NullEntity && !underSelected; parent = scene.GetParent(parent))
            {
                underSelected = std::find(selection.begin(), selection.end(), scene.GetId(parent)) != selection.end();
            }
            if(!underSelected)
            {
                roots.push_back(id);
            }
        }
        return roots;
    }

    void runDestroy(UiContext& context, const std::vector<Uuid>& entities)
    {
        if(entities.empty())
        {
            return;
        }
        Json params = Json::object();
        params["entity"] = entities.front().ToString();
        if(entities.size() > 1)
        {
            Json more = Json::array();
            for(uint64_t i = 1; i < entities.size(); ++i)
            {
                more.push_back(entities[i].ToString());
            }
            params["entities"] = std::move(more);
        }
        context.Run("entity.destroy", std::move(params));
    }

    namespace
    {
        // The entity is a body or lies below one (an attachment point or a part of a body may stand there).
        bool liesOnBody(const Scene& scene, Entity entity)
        {
            for(Entity above = entity; above != NullEntity; above = scene.GetParent(above))
            {
                if(scene.TryGet<BodyComponent>(above) != nullptr)
                {
                    return true;
                }
            }
            return false;
        }

        using Folder = HierarchyPanel::Folder;

        // The payload of a dragged entity: the text of its identifier.
        constexpr const char* DragType = "mse-entity";
        constexpr uint32_t UuidTextSize = 36;
        constexpr const char* AssetDragType = "mse-asset";
        // Frames a rename field has to take the keyboard before "it has not got it" means "it gave it up".
        constexpr uint32_t RenameGraceFrames = 3;
        // Longest driver expression a row's detail shows (32 characters).
        constexpr uint64_t MaxDetailExpression = 32;
        // Height of the strip above a row onto which an entity is dropped to stand before it, at scale 1.
        constexpr float StripHeight = 4.0f;

        constexpr uint32_t FolderCount = 8;
        constexpr const char* FolderNames[FolderCount] = {"bodies", "joints", "forces", "drivers", "sensors", "signals", "scripts", "scene"};
        constexpr const char* FolderLabels[FolderCount] = {"Bodies", "Joints", "Forces", "Drivers", "Sensors", "Signals", "Scripts", "Scene"};

        // The groups of entries of a create menu (DrawCreateMenu's mask).
        constexpr uint32_t CreateEmpty = 1;
        constexpr uint32_t CreateBodies = 2;
        constexpr uint32_t CreateGround = 4;
        constexpr uint32_t CreateJoints = 8;
        constexpr uint32_t CreateDrivers = 16;
        constexpr uint32_t CreateForces = 32;
        constexpr uint32_t CreateSensors = 64;
        constexpr uint32_t CreatePoints = 128;
        constexpr uint32_t CreateBlocks = 256;
        constexpr uint32_t CreateScripts = 512;
        constexpr uint32_t CreateScene = 1024;
        constexpr uint32_t CreateAll = CreateEmpty | CreateBodies | CreateGround | CreateJoints | CreateDrivers | CreateForces | CreateSensors | CreatePoints | CreateBlocks | CreateScripts | CreateScene;
        // What a folder's add button offers.
        constexpr uint32_t FolderCreate[FolderCount] = {CreateBodies, CreateJoints, CreateForces, CreateDrivers, CreateSensors, CreateBlocks, CreateScripts, CreateScene};
        constexpr ui::Icon FolderIcons[FolderCount] = {ui::Icon::BODY, ui::Icon::JOINT, ui::Icon::SPRING_DAMPER, ui::Icon::DRIVER, ui::Icon::SENSOR, ui::Icon::SIGNALS, ui::Icon::SCRIPT, ui::Icon::SCENE};
        constexpr ui::Kind FolderKinds[FolderCount] = {ui::Kind::BODY, ui::Kind::JOINT, ui::Kind::FORCE, ui::Kind::DRIVER, ui::Kind::SENSOR, ui::Kind::BLOCK, ui::Kind::SCRIPT, ui::Kind::SCENE};

        // What an entity is, by its components in the order of docs/architecture.md, "The model tree and the non-entity selection".
        enum class EntityKind : uint8_t
        {
            GROUND,
            BODY,
            POINT,
            JOINT,
            FORCE,
            DRIVER,
            SENSOR,
            BLOCK,
            SCRIPT,
            SCENE_OBJECT,
            PART,
            GROUP
        };

        bool containsIgnoringCase(const std::string& text, const std::string& part)
        {
            const auto lower = [](char c)
            {
                return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
            };
            return std::search(text.begin(), text.end(), part.begin(), part.end(), [&lower](char a, char b)
                               {
                                   return lower(a) == lower(b);
                               })
                   != text.end();
        }

        // The file name of an asset reference without its directories (a primitive's name without "primitive:").
        std::string fileNameOf(const std::string& asset)
        {
            if(asset.rfind("primitive:", 0) == 0)
            {
                return asset.substr(10);
            }
            const uint64_t slash = asset.find_last_of("/\\");
            return slash == std::string::npos ? asset : asset.substr(slash + 1);
        }

        std::string nameOf(const Scene& scene, const Uuid& id)
        {
            const Entity entity = id.IsNil() ? NullEntity : scene.FindEntity(id);
            return entity != NullEntity ? scene.GetName(entity) : (id.IsNil() ? std::string("none") : std::string("?"));
        }

        EntityKind classify(const Scene& scene, Entity entity, bool belowBody)
        {
            if(const BodyComponent* body = scene.TryGet<BodyComponent>(entity))
            {
                return body->Ground ? EntityKind::GROUND : EntityKind::BODY;
            }
            if(scene.TryGet<AttachmentPointComponent>(entity) != nullptr)
            {
                return EntityKind::POINT;
            }
            if(scene.TryGet<JointComponent>(entity) != nullptr)
            {
                return EntityKind::JOINT;
            }
            if(scene.TryGet<SpringDamperComponent>(entity) != nullptr || scene.TryGet<ForceComponent>(entity) != nullptr)
            {
                return EntityKind::FORCE;
            }
            if(scene.TryGet<DriverComponent>(entity) != nullptr)
            {
                return EntityKind::DRIVER;
            }
            if(scene.TryGet<PointOfInterestComponent>(entity) != nullptr)
            {
                return EntityKind::SENSOR;
            }
            if(scene.TryGet<BlockComponent>(entity) != nullptr)
            {
                return EntityKind::BLOCK;
            }
            if(scene.TryGet<ScriptComponent>(entity) != nullptr)
            {
                return EntityKind::SCRIPT;
            }
            if(scene.TryGet<LightComponent>(entity) != nullptr || scene.TryGet<CameraComponent>(entity) != nullptr || scene.TryGet<EnvironmentComponent>(entity) != nullptr)
            {
                return EntityKind::SCENE_OBJECT;
            }
            if(scene.TryGet<MeshComponent>(entity) != nullptr || scene.TryGet<ColliderComponent>(entity) != nullptr || scene.TryGet<VisualComponent>(entity) != nullptr || scene.TryGet<MaterialComponent>(entity) != nullptr)
            {
                return belowBody ? EntityKind::PART : EntityKind::SCENE_OBJECT;
            }
            return EntityKind::GROUP;
        }

        Folder folderOfKind(EntityKind kind, bool belowBody, bool nearestBodyIsGround)
        {
            switch(kind)
            {
            case EntityKind::GROUND:
                return Folder::GROUND;
            case EntityKind::BODY:
                return Folder::BODIES;
            case EntityKind::POINT:
            case EntityKind::PART:
                return belowBody && nearestBodyIsGround ? Folder::GROUND : Folder::BODIES;
            case EntityKind::JOINT:
                return Folder::JOINTS;
            case EntityKind::FORCE:
                return Folder::FORCES;
            case EntityKind::DRIVER:
                return Folder::DRIVERS;
            case EntityKind::SENSOR:
                return Folder::SENSORS;
            case EntityKind::BLOCK:
                return Folder::SIGNALS;
            case EntityKind::SCRIPT:
                return Folder::SCRIPTS;
            case EntityKind::SCENE_OBJECT:
            case EntityKind::GROUP:
                break;
            }
            return Folder::SCENE;
        }

        // The kind's words, for the filter and the alias row's detail.
        const char* kindWord(EntityKind kind)
        {
            constexpr const char* Words[] = {"ground", "body", "point", "joint", "spring-damper", "driver", "sensor", "block", "script", "scene object", "part", "group"};
            return Words[static_cast<uint32_t>(kind)];
        }

        Json createParams(const char* name, const Uuid& parent)
        {
            Json params = Json::object();
            params["name"] = name;
            if(!parent.IsNil())
            {
                params["parent"] = parent.ToString();
            }
            params["select"] = true;
            params["components"] = Json::object();
            return params;
        }

        void moveEntity(UiContext& context, const Uuid& entity, const Uuid& parent, int64_t index)
        {
            Json params = Json::object();
            params["entity"] = entity.ToString();
            params["parent"] = parent.IsNil() ? Json(nullptr) : Json(parent.ToString());
            if(index >= 0)
            {
                params["index"] = index;
            }
            context.Run("hierarchy.reparent", std::move(params));
        }

        // A file dragged from the asset browser: imported under `parent` (nil: as a root).
        void acceptAsset(UiContext& context, const Uuid& parent)
        {
            if(const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(AssetDragType))
            {
                Json params = Json::object();
                params["asset"] = std::string(static_cast<const char*>(payload->Data), static_cast<uint64_t>(payload->DataSize));
                if(!parent.IsNil())
                {
                    params["parent"] = parent.ToString();
                }
                context.Run("asset.import", std::move(params));
            }
        }

        // The entity of a payload that is being dragged over the target (peek: not yet dropped), or nil.
        Uuid peekEntity()
        {
            if(const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(DragType, ImGuiDragDropFlags_AcceptPeekOnly | ImGuiDragDropFlags_AcceptNoDrawDefaultRect))
            {
                if(payload->DataSize == static_cast<int32_t>(UuidTextSize))
                {
                    const std::optional<Uuid> id = Uuid::Parse(std::string_view(static_cast<const char*>(payload->Data), UuidTextSize));
                    if(id.has_value())
                    {
                        return *id;
                    }
                }
            }
            return Uuid();
        }

        bool acceptEntity()
        {
            return ImGui::AcceptDragDropPayload(DragType) != nullptr;
        }

        // A refused drop: the cursor says so and the tooltip why.
        void refuseDrop(const std::string& reason)
        {
            ImGui::SetMouseCursor(ImGuiMouseCursor_NotAllowed);
            ImGui::SetTooltip("%s", reason.c_str());
        }

        // The item name of an entity row: "hierarchy/<name>", one more '@' before a name that starts with one (so no
        // entity row equals a "hierarchy/@/..." item), "#<k>" from the second entity of the name on.
        std::string entityItem(const std::string& prefix, const std::string& name, uint32_t number)
        {
            return prefix + (name.starts_with('@') ? "@" : "") + name + (number <= 1 ? std::string() : "#" + std::to_string(number));
        }

        std::string parameterValueText(const Property& property)
        {
            if(const double* number = std::get_if<double>(&property.Value))
            {
                return ui::shortNumber(*number);
            }
            if(const bool* flag = std::get_if<bool>(&property.Value))
            {
                return *flag ? "true" : "false";
            }
            return std::get<std::string>(property.Value);
        }

        // A name "p<k>" no parameter has (Add parameter).
        std::string newParameterName(const PropertyList& parameters)
        {
            for(uint32_t k = 1;; ++k)
            {
                const std::string name = "p" + std::to_string(k);
                if(std::none_of(parameters.begin(), parameters.end(), [&name](const Property& property)
                                {
                                    return property.Name == name;
                                }))
                {
                    return name;
                }
            }
        }

        Json parametersJson(const PropertyList& parameters, const std::string& leaveOut)
        {
            Json json = Json::object();
            for(const Property& property : parameters)
            {
                if(property.Name == leaveOut)
                {
                    continue;
                }
                if(const double* number = std::get_if<double>(&property.Value))
                {
                    json[property.Name] = *number;
                }
                else if(const bool* flag = std::get_if<bool>(&property.Value))
                {
                    json[property.Name] = *flag;
                }
                else
                {
                    json[property.Name] = std::get<std::string>(property.Value);
                }
            }
            return json;
        }
    }

    void HierarchyPanel::StartRename(const Uuid& entity)
    {
        mRenaming = entity;
        mRenamingParameter.clear();
        mRenamingGroup.clear();
        mRenameFrames = 0;
    }

    void HierarchyPanel::DrawCreateEntries(UiContext& context, const std::string& prefix)
    {
        DrawCreateMenu(context, prefix, Uuid(), CreateAll, false);
    }

    void HierarchyPanel::DrawCreateMenu(UiContext& context, const std::string& prefix, const Uuid& parent, uint32_t groups, bool flat)
    {
        const ModeMask mode = context.GetScene().GetMode();
        // an entry's icon: its kind's (the glyph's text)
        const auto icon = [](ui::Icon glyph)
        {
            return ui::getIconGlyphText(glyph);
        };
        // a submenu of entries, or the entries themselves in a menu of one kind (a folder's)
        const auto group = [&](const char* label, const char* item, ui::Icon glyph, const auto& entries)
        {
            if(flat)
            {
                entries();
                return;
            }
            if(ImGui::BeginMenuEx(label, icon(glyph)))
            {
                entries();
                ImGui::EndMenu();
            }
            context.Item(prefix + item, label);
        };
        if((groups & CreateEmpty) != 0 && context.MenuItem(prefix + "empty", "Empty entity"))
        {
            context.Run("entity.create", createParams("Entity", parent));
        }
        if((groups & CreateBodies) != 0 && context.MenuItem(prefix + "body", "Body", nullptr, false, true, icon(ui::Icon::BODY)))
        {
            Json params = createParams("Body", parent);
            params["components"]["Body"] = Json::object();
            context.Run("entity.create", std::move(params));
        }
        if((groups & CreateGround) != 0 && context.MenuItem(prefix + "ground", "Ground", nullptr, false, true, icon(ui::Icon::GROUND)))
        {
            Json params = createParams("Ground", parent);
            params["components"]["Body"]["ground"] = true;
            context.Run("entity.create", std::move(params));
        }
        if((groups & CreateJoints) != 0)
        {
            group("Joint", "joint", ui::Icon::JOINT, [&]()
                  {
                      const FieldInfo* type = findField(*findComponent("Joint"), "type");
                      for(uint64_t i = 0; i < type->EnumValues.size(); ++i)
                      {
                          const EnumValueInfo& value = type->EnumValues[i];
                          //a joint type the model kind does not have is shown, greyed; a folder offers those of its model
                          const bool usable = (value.Modes & mode) != 0;
                          if(flat && !usable)
                          {
                              continue;
                          }
                          const std::string label = getEnumValueLabel(value);
                          if(context.MenuItem(prefix + "joint/" + value.Name, label.c_str(), nullptr, false, usable, icon(ui::jointIcon(static_cast<JointType>(i)))))
                          {
                              Json params = createParams((std::string(value.Name) + " joint").c_str(), parent);
                              params["components"]["Joint"]["type"] = value.Name;
                              context.Run("entity.create", std::move(params));
                          }
                      }
                  });
        }
        if((groups & CreateDrivers) != 0 && context.MenuItem(prefix + "driver", "Driver", nullptr, false, true, icon(ui::Icon::DRIVER)))
        {
            Json params = createParams("Driver", parent);
            params["components"]["Driver"] = Json::object();
            context.Run("entity.create", std::move(params));
        }
        if((groups & CreateForces) != 0)
        {
            if(context.MenuItem(prefix + "spring_damper", "Spring-damper", nullptr, false, true, icon(ui::Icon::SPRING_DAMPER)))
            {
                Json params = createParams("Spring-damper", parent);
                params["components"]["SpringDamper"] = Json::object();
                context.Run("entity.create", std::move(params));
            }
            group("Force", "force", ui::Icon::GRAVITY, [&]()
                  {
                      const FieldInfo* type = findField(*findComponent("Force"), "type");
                      const SimSettings& settings = context.GetScene().GetSettings();
                      for(uint64_t i = 0; i < type->EnumValues.size(); ++i)
                      {
                          const EnumValueInfo& value = type->EnumValues[i];
                          const bool usable = (value.Modes & mode) != 0;
                          if(flat && !usable)
                          {
                              continue;
                          }
                          const ForceType forceType = static_cast<ForceType>(i);
                          const std::string label = getEnumValueLabel(value);
                          if(context.MenuItem(prefix + "force/" + value.Name, label.c_str(), nullptr, false, usable, icon(ui::forceIcon(forceType))))
                          {
                              Json params = createParams(label.c_str(), parent);
                              Json forceJson = Json::object();
                              forceJson["type"] = value.Name;
                              if(forceType == ForceType::GRAVITY)
                              {
                                  const Vec3 g = settings.Gravity;
                                  if(glm::length(g) > 0.0 && std::isfinite(g.x) && std::isfinite(g.y) && std::isfinite(g.z))
                                  {
                                      forceJson["acceleration"] = Json::array({g.x, g.y, g.z});
                                  }
                              }
                              params["components"]["Force"] = std::move(forceJson);
                              context.Run("entity.create", std::move(params));
                          }
                      }
                  });
        }
        if((groups & CreateSensors) != 0 && context.MenuItem(prefix + "point", "Sensor", nullptr, false, true, icon(ui::Icon::SENSOR)))
        {
            Json params = createParams("Point", parent);
            params["components"]["PointOfInterest"] = Json::object();
            context.Run("entity.create", std::move(params));
        }
        // an attachment point is a place on a body: offered on a body's entity (point.add makes it its child)
        const Entity parentEntity = parent.IsNil() ? NullEntity : context.GetScene().FindEntity(parent);
        const bool onBody = parentEntity != NullEntity && context.GetScene().TryGet<BodyComponent>(parentEntity) != nullptr;
        if((groups & CreatePoints) != 0 && context.MenuItem(prefix + "attachment_point", "Attachment point", nullptr, false, onBody, icon(ui::Icon::POINT)))
        {
            Json params = Json::object();
            params["body"] = parent.ToString();
            params["select"] = true;
            context.Run("point.add", std::move(params));
        }
        if((groups & CreateBlocks) != 0)
        {
            group("Signal block", "block", ui::Icon::BLOCK, [&]()
                  {
                      const FieldInfo* kind = findField(*findComponent("Block"), "kind");
                      for(uint64_t i = 0; i < kind->EnumValues.size(); ++i)
                      {
                          const EnumValueInfo& value = kind->EnumValues[i];
                          const std::string label = getEnumValueLabel(value);
                          if(context.MenuItem(prefix + "block/" + value.Name, label.c_str(), nullptr, false, true, icon(ui::blockIcon(static_cast<BlockKind>(i)))))
                          {
                              //named as the diagram names a new block
                              Json params = createParams((std::string(value.Name) + " block").c_str(), parent);
                              params["components"]["Block"]["kind"] = value.Name;
                              context.Run("entity.create", std::move(params));
                          }
                      }
                  });
        }
        if((groups & CreateScripts) != 0 && context.MenuItem(prefix + "script", "Script", nullptr, false, true, icon(ui::Icon::SCRIPT)))
        {
            //a Script whose file is still to be chosen
            Json params = createParams("Script", parent);
            params["components"]["Script"] = Json::object();
            context.Run("entity.create", std::move(params));
        }
        if((groups & CreateScene) != 0)
        {
            if(!flat)
            {
                ImGui::Separator();
            }
            group("Light", "light", ui::Icon::LIGHT, [&]()
                  {
                      for(const char* kind : {"directional", "point", "spot"})
                      {
                          const std::string label = std::string(1, static_cast<char>(kind[0] - 'a' + 'A')) + (kind + 1) + (flat ? " light" : "");
                          if(context.MenuItem(prefix + "light/" + kind, label.c_str(), nullptr, false, true, flat ? icon(ui::Icon::LIGHT) : nullptr))
                          {
                              Json params = createParams((std::string(kind) + " light").c_str(), parent);
                              params["components"]["Light"]["type"] = kind;
                              context.Run("entity.create", std::move(params));
                          }
                      }
                  });
            if(context.MenuItem(prefix + "camera", "Camera", nullptr, false, true, icon(ui::Icon::CAMERA)))
            {
                Json params = createParams("Camera", parent);
                params["components"]["Camera"] = Json::object();
                context.Run("entity.create", std::move(params));
            }
            if(context.MenuItem(prefix + "environment", "Environment", nullptr, false, true, icon(ui::Icon::ENVIRONMENT)))
            {
                Json params = createParams("Environment", parent);
                params["components"]["Environment"] = Json::object();
                context.Run("entity.create", std::move(params));
            }
            group("Mesh", "mesh", ui::Icon::MESH, [&]()
                  {
                      for(const char* shape : {"sphere", "box", "cylinder", "capsule", "plane", "arrow", "axis_triad", "spring_coil"})
                      {
                          std::string label = std::string(1, static_cast<char>(shape[0] - 'a' + 'A')) + (shape + 1);
                          std::replace(label.begin(), label.end(), '_', ' ');
                          if(context.MenuItem(prefix + "mesh/" + shape, (label + (flat ? " mesh" : "")).c_str(), nullptr, false, true, flat ? icon(ui::Icon::MESH) : nullptr))
                          {
                              Json params = createParams(shape, parent);
                              params["components"]["Mesh"]["asset"] = std::string("primitive:") + shape;
                              params["components"]["Material"] = Json::object();
                              context.Run("entity.create", std::move(params));
                          }
                      }
                  });
        }
    }

    bool HierarchyPanel::IsOpen(const Row& row) const
    {
        const bool toggled = mToggled.contains(row.Key);
        //Parameters and an owner's signals are closed by default, every other row open
        const bool byDefault = row.Kind != RowKind::PARAMETERS && row.Kind != RowKind::SIGNALS;
        return byDefault != toggled;
    }

    void HierarchyPanel::SetOpen(const Row& row, bool open)
    {
        if(IsOpen(row) == open)
        {
            return;
        }
        if(mToggled.erase(row.Key) == 0)
        {
            mToggled.insert(row.Key);
        }
        mShownDirty = true;
    }

    HierarchyPanel::Folder HierarchyPanel::FolderOf(const Uuid& entity) const
    {
        const int32_t row = FindRow(entity);
        return row >= 0 ? mRows[static_cast<uint64_t>(row)].In : Folder::NONE;
    }

    int32_t HierarchyPanel::FindRow(const Uuid& entity) const
    {
        const auto found = mRowOf.find(entity);
        return found != mRowOf.end() ? static_cast<int32_t>(found->second) : -1;
    }

    void HierarchyPanel::Rebuild(UiContext& context)
    {
        const EditorSession& session = context.GetSession();
        const Scene& scene = session.GetScene();
        const SimSettings& settings = scene.GetSettings();
        mRows.clear();
        mShownDirty = true;

        // what validation says, by entity: the badges
        std::vector<SceneIssue> issues = validateScene(scene);
        for(const SceneIssue& issue : context.GetColliderIssues())
        {
            if(issues.size() < MaxSceneIssues)
            {
                issues.push_back(issue);
            }
        }

        // the diagram's groups (docs/architecture.md, "Groups"): their members, and each member entity's group
        const NodeGraph groupGraph = buildNodePorts(scene);
        std::unordered_map<Uuid, std::string> memberGroup;
        mGroupTooltips.clear();
        for(const GraphGroup& group : groupGraph.Groups)
        {
            mGroupTooltips[group.Name] = "In the diagram group '" + group.Name + "'";
            for(const uint32_t m : group.Members)
            {
                if(groupGraph.Nodes[m].Parameter.empty())
                {
                    memberGroup[groupGraph.Nodes[m].Id] = group.Name;
                }
            }
        }

        // the issues by entity: bit 0 an error, bit 1 a warning
        std::unordered_map<Uuid, uint32_t> issueKinds;
        for(const SceneIssue& issue : issues)
        {
            issueKinds[issue.Entity] |= issue.Severity == IssueSeverity::ERROR ? 1u : 2u;
        }

        // 1. every entity's kind and folder, in scene order (depth first)
        const std::vector<Entity> order = scene.GetEntitiesInOrder();
        std::unordered_map<Entity, uint32_t> position;
        position.reserve(order.size());
        for(uint32_t i = 0; i < order.size(); ++i)
        {
            position[order[i]] = i;
        }
        std::vector<EntityKind> kinds(order.size(), EntityKind::GROUP);
        std::vector<Folder> folders(order.size(), Folder::SCENE);
        std::vector<int32_t> parents(order.size(), -1);
        std::vector<bool> belowBody(order.size(), false);
        std::vector<bool> nearestBodyIsGround(order.size(), false);
        for(uint32_t i = 0; i < order.size(); ++i)
        {
            const Entity parent = scene.GetParent(order[i]);
            if(parent != NullEntity)
            {
                const uint32_t p = position[parent];
                parents[i] = static_cast<int32_t>(p);
                if(const BodyComponent* parentBody = scene.TryGet<BodyComponent>(parent))
                {
                    belowBody[i] = true;
                    nearestBodyIsGround[i] = parentBody->Ground;
                }
                else
                {
                    belowBody[i] = belowBody[p];
                    nearestBodyIsGround[i] = nearestBodyIsGround[p];
                }
            }
            kinds[i] = classify(scene, order[i], belowBody[i]);
            folders[i] = folderOfKind(kinds[i], belowBody[i], nearestBodyIsGround[i]);
        }
        // the sources folded into their owners' signal ports (docs/architecture.md, "Signal ports and folded sources"): no rows of the Signals folder,
        // listed under their owner's row in its "signals (n)" row
        std::unordered_map<uint32_t, std::vector<uint32_t>> foldedOf;
        std::vector<bool> folded(order.size(), false);
        for(const FoldedSource& fold : findFoldedSources(scene))
        {
            const uint32_t source = position[fold.Source];
            folded[source] = true;
            folders[source] = Folder::NONE;
            foldedOf[position[fold.Owner]].push_back(source);
        }
        // a group goes where all its descendants go, if that is one bucket (Folder::BODIES..SCENE or Folder::GROUND);
        // under its nearest body if it lies below one; else Scene; without descendants of another kind, with its parent
        // (a root: Scene). Children come after their parent in scene order, so a pass from the end collects each
        // group's buckets.
        std::vector<uint32_t> descendantFolders(order.size(), 0);
        for(uint32_t k = static_cast<uint32_t>(order.size()); k-- > 0;)
        {
            if(kinds[k] != EntityKind::GROUP && !folded[k])
            {
                descendantFolders[k] |= 1u << static_cast<uint32_t>(folders[k]);
            }
            if(parents[k] >= 0)
            {
                descendantFolders[static_cast<uint32_t>(parents[k])] |= descendantFolders[k];
            }
        }
        for(uint32_t i = 0; i < order.size(); ++i)
        {
            if(kinds[i] != EntityKind::GROUP)
            {
                continue;
            }
            const uint32_t below = descendantFolders[i];
            const Folder bodyBucket = nearestBodyIsGround[i] ? Folder::GROUND : Folder::BODIES;
            if(below != 0 && (below & (below - 1)) == 0)
            {
                folders[i] = static_cast<Folder>(std::countr_zero(below));
            }
            else if(below != 0)
            {
                folders[i] = belowBody[i] ? bodyBucket : Folder::SCENE;
            }
            else
            {
                folders[i] = parents[i] >= 0 ? folders[static_cast<uint32_t>(parents[i])] : (belowBody[i] ? bodyBucket : Folder::SCENE);
            }
        }

        // the item numbers: the k-th entity of a name in scene order
        std::unordered_map<std::string, uint32_t> seen;
        std::vector<uint32_t> numbers(order.size(), 1);
        for(uint32_t i = 0; i < order.size(); ++i)
        {
            numbers[i] = ++seen[scene.GetName(order[i])];
        }

        const std::string massUnit = getUnitLabel(UnitKind::MASS, settings);
        const std::string stiffnessUnit = getUnitLabel(UnitKind::STIFFNESS, settings);
        const auto entityRow = [&](uint32_t i, bool alias, uint32_t aliasNumber) -> Row
        {
            const Entity entity = order[i];
            Row row;
            row.Kind = alias ? RowKind::ALIAS : RowKind::ENTITY;
            row.In = alias ? Folder::SCRIPTS : folders[i];
            row.Id = scene.GetId(entity);
            row.Label = scene.GetName(entity);
            row.Item = alias ? entityItem("hierarchy/@/alias/", row.Label, aliasNumber) : entityItem("hierarchy/", row.Label, numbers[i]);
            row.Key = (alias ? "alias:" : "") + row.Id.ToString();
            const EntityKind kind = kinds[i];
            row.Words = kindWord(kind);
            ui::Kind colour = ui::Kind::SCENE;
            switch(kind)
            {
            case EntityKind::GROUND:
                row.Ground = true;
                row.Body = true;
                row.Glyph = ui::Icon::GROUND;
                colour = ui::Kind::GROUND;
                row.Detail = "ground";
                break;
            case EntityKind::BODY:
            {
                const BodyComponent& body = *scene.TryGet<BodyComponent>(entity);
                row.Body = true;
                row.Glyph = ui::Icon::BODY;
                colour = ui::Kind::BODY;
                row.Detail = ui::shortNumber(body.Mass) + (massUnit.empty() ? "" : " " + ui::formatUnit(massUnit));
                break;
            }
            case EntityKind::POINT:
                row.Glyph = ui::Icon::POINT;
                colour = ui::Kind::BODY;
                row.Detail = "point";
                row.Words += " attachment";
                break;
            case EntityKind::JOINT:
            {
                const JointComponent& joint = *scene.TryGet<JointComponent>(entity);
                row.Glyph = ui::jointIcon(joint.Type);
                colour = ui::Kind::JOINT;
                const std::string type = ui::enumName("Joint", "type", static_cast<int64_t>(joint.Type));
                row.Detail = type + " - " + nameOf(scene, joint.BodyI) + " / " + nameOf(scene, joint.BodyJ);
                row.Words += " " + type;
                break;
            }
            case EntityKind::FORCE:
            {
                colour = ui::Kind::FORCE;
                if(const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity))
                {
                    row.Glyph = ui::Icon::SPRING_DAMPER;
                    row.Detail = "k " + ui::shortNumber(spring->Stiffness) + (stiffnessUnit.empty() ? "" : " " + ui::formatUnit(stiffnessUnit));
                    row.Words += " spring damper force";
                }
                else if(const ForceComponent* force = scene.TryGet<ForceComponent>(entity))
                {
                    row.Glyph = ui::forceIcon(force->Type);
                    row.Detail = ui::forceDetail(*force, settings);
                    row.Words += " force " + ui::enumName("Force", "type", static_cast<int64_t>(force->Type));
                    if(force->Type != ForceType::GRAVITY && !force->BodyI.IsNil())
                    {
                        row.Words += " " + nameOf(scene, force->BodyI);
                    }
                    if(force->Type != ForceType::GRAVITY && force->Type != ForceType::DRAG && !force->BodyJ.IsNil())
                    {
                        row.Words += " " + nameOf(scene, force->BodyJ);
                    }
                }
                break;
            }
            case EntityKind::DRIVER:
            {
                const DriverComponent& driver = *scene.TryGet<DriverComponent>(entity);
                row.Glyph = ui::Icon::DRIVER;
                colour = ui::Kind::DRIVER;
                row.Detail = ui::enumName("Driver", "coordinate", static_cast<int64_t>(driver.Coordinate)) + " = " + driver.Expression;
                if(row.Detail.size() > MaxDetailExpression)
                {
                    row.Detail = row.Detail.substr(0, MaxDetailExpression - 3) + "...";
                }
                break;
            }
            case EntityKind::SENSOR:
                row.Glyph = ui::Icon::SENSOR;
                colour = ui::Kind::SENSOR;
                row.Detail = "on " + nameOf(scene, scene.TryGet<PointOfInterestComponent>(entity)->Body);
                row.Words += " point of interest";
                break;
            case EntityKind::BLOCK:
            {
                const BlockComponent& block = *scene.TryGet<BlockComponent>(entity);
                row.Glyph = ui::blockIcon(block.Kind);
                colour = ui::Kind::BLOCK;
                row.Detail = ui::blockDetail(block);
                row.Words += " signal " + ui::enumName("Block", "kind", static_cast<int64_t>(block.Kind));
                break;
            }
            case EntityKind::SCRIPT:
            {
                const std::string& asset = scene.TryGet<ScriptComponent>(entity)->Asset;
                row.Glyph = ui::Icon::SCRIPT;
                colour = ui::Kind::SCRIPT;
                row.Detail = asset.empty() ? std::string("no file") : fileNameOf(asset);
                break;
            }
            case EntityKind::SCENE_OBJECT:
            case EntityKind::PART:
                if(const LightComponent* light = scene.TryGet<LightComponent>(entity))
                {
                    row.Glyph = ui::Icon::LIGHT;
                    row.Detail = ui::enumName("Light", "type", static_cast<int64_t>(light->Type)) + " light";
                    row.Words += " light";
                }
                else if(const CameraComponent* camera = scene.TryGet<CameraComponent>(entity))
                {
                    row.Glyph = ui::Icon::CAMERA;
                    row.Detail = ui::enumName("Camera", "projection", static_cast<int64_t>(camera->Projection));
                    row.Words += " camera";
                }
                else if(const EnvironmentComponent* environment = scene.TryGet<EnvironmentComponent>(entity))
                {
                    row.Glyph = ui::Icon::ENVIRONMENT;
                    row.Detail = environment->Hdri.empty() ? std::string("environment") : fileNameOf(environment->Hdri);
                    row.Words += " environment";
                }
                else if(const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity))
                {
                    row.Glyph = ui::Icon::MESH;
                    row.Detail = mesh->Asset.empty() ? std::string("mesh") : fileNameOf(mesh->Asset);
                    row.Words += " mesh";
                }
                else if(const ColliderComponent* collider = scene.TryGet<ColliderComponent>(entity))
                {
                    row.Glyph = ui::Icon::COLLIDER;
                    row.Detail = "collider " + ui::enumName("Collider", "shape", static_cast<int64_t>(collider->Shape));
                    row.Words += " collider";
                }
                else
                {
                    row.Glyph = ui::Icon::VISUAL;
                    row.Detail = "shape";
                }
                colour = kind == EntityKind::PART ? ui::Kind::BODY : ui::Kind::SCENE;
                break;
            case EntityKind::GROUP:
                row.Glyph = ui::Icon::FOLDER;
                row.Detail = "group";
                break;
            }
            row.IconColor = ui::getKindColor(colour);
            if(alias)
            {
                row.Detail = std::string("on ") + kindWord(kind);
                row.Glyph = ui::Icon::SCRIPT;
                row.IconColor = ui::getKindColor(ui::Kind::SCRIPT);
                row.Words = "script alias";
                return row;
            }
            // the badges: what validation says, bindings, switched off, a script or a collider of an entity of another kind
            const ThemeColors& colors = getThemeColors();
            const auto found = issueKinds.find(row.Id);
            bool error = found != issueKinds.end() && (found->second & 1u) != 0;
            const bool warning = found != issueKinds.end() && (found->second & 2u) != 0;
            //an attachment point below no body is in Bodies at the top level, with the error validation gives it
            if(kind == EntityKind::POINT && !belowBody[i])
            {
                error = true;
            }
            const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
            const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(entity);
            const ForceComponent* force = scene.TryGet<ForceComponent>(entity);
            const ColliderComponent* collider = scene.TryGet<ColliderComponent>(entity);
            const ScriptComponent* script = scene.TryGet<ScriptComponent>(entity);
            const MeshComponent* mesh = scene.TryGet<MeshComponent>(entity);
            const VisualComponent* visual = scene.TryGet<VisualComponent>(entity);
            const bool off = (spring != nullptr && !spring->Enabled) || (force != nullptr && !force->Enabled) || (collider != nullptr && !collider->Enabled) || (script != nullptr && !script->Enabled) || (mesh != nullptr && !mesh->Visible) || (visual != nullptr && visual->Mode == VisualMode::HIDDEN);
            const auto badge = [&row](ui::Icon glyph, ImU32 color, std::string_view tooltip, const char* word)
            {
                row.Badges.push_back({glyph, color, tooltip});
                row.BadgeText += (row.BadgeText.empty() ? "" : " ") + std::string(word);
            };
            if(error)
            {
                badge(ui::Icon::ERROR, colors.StatusError, "Has an error: Properties says where", "error");
            }
            else if(warning)
            {
                badge(ui::Icon::WARNING, colors.StatusWarning, "Has a warning: Properties says where", "warning");
            }
            if(bindings != nullptr && !bindings->Fields.empty())
            {
                badge(ui::Icon::BOUND, colors.KindParameter, "Fields bound to parameters", "bound");
            }
            if(off)
            {
                badge(ui::Icon::HIDDEN, colors.TextSecondary, "Switched off or hidden", "off");
            }
            if(script != nullptr && kind != EntityKind::SCRIPT)
            {
                badge(ui::Icon::SCRIPT, ui::getKindColor(ui::Kind::SCRIPT), "Has a script", "script");
            }
            if(collider != nullptr && (kind == EntityKind::BODY || kind == EntityKind::GROUND))
            {
                badge(ui::Icon::COLLIDER, colors.TextSecondary, "Has a collider", "collider");
            }
            if(const auto inGroup = memberGroup.find(row.Id); inGroup != memberGroup.end())
            {
                badge(ui::Icon::GROUP, ui::getKindColor(ui::Kind::GROUP), mGroupTooltips[inGroup->second], "group");
            }
            return row;
        };

        // 2. the document's rows
        {
            Row root;
            root.Kind = RowKind::DOCUMENT;
            root.Item = "hierarchy/@/document";
            const std::filesystem::path& path = session.GetPath();
            root.Label = path.empty() ? std::string("Untitled") : path.filename().string();
            root.Detail = std::string(settings.Dimension == ModelDimension::PLANAR ? "planar" : "spatial") + ", " + (settings.Analysis == AnalysisType::KINEMATIC ? "kinematic" : "dynamic");
            root.Glyph = ui::Icon::PANEL_TREE;
            root.Key = "@document";
            root.HasChildren = true;
            root.Words = "model document";
            mRows.push_back(std::move(root));
            Row settingsRow;
            settingsRow.Kind = RowKind::SETTINGS;
            settingsRow.Depth = 1;
            settingsRow.Parent = 0;
            settingsRow.Item = "hierarchy/@/settings";
            settingsRow.Label = "Settings";
            //the unit names themselves (the preset is only a record of where they came from) and the angles' unit
            settingsRow.Detail = settings.LengthUnit + ", " + settings.ForceUnit + ", " + settings.TimeUnit + ", " + ui::enumName("SimSettings", "angle_display", static_cast<int64_t>(settings.AngleDisplay));
            settingsRow.Glyph = ui::Icon::SETTINGS;
            settingsRow.Key = "@settings";
            settingsRow.Words = "settings units gravity dimension analysis";
            mRows.push_back(std::move(settingsRow));
            Row solverRow;
            solverRow.Kind = RowKind::SOLVER;
            solverRow.Depth = 1;
            solverRow.Parent = 0;
            solverRow.Item = "hierarchy/@/solver";
            solverRow.Label = "Solver";
            solverRow.Detail = "h " + ui::shortNumber(settings.StepSize) + " " + settings.TimeUnit + ", " + ui::shortNumber(settings.EndTime) + " " + settings.TimeUnit;
            solverRow.Glyph = ui::Icon::SOLVER;
            solverRow.Key = "@solver";
            solverRow.Words = "solver step stabilization tolerance";
            mRows.push_back(std::move(solverRow));
            Row parametersRow;
            parametersRow.Kind = RowKind::PARAMETERS;
            parametersRow.Depth = 1;
            parametersRow.Parent = 0;
            parametersRow.Item = "hierarchy/@/parameters";
            parametersRow.Label = "Parameters";
            parametersRow.Detail = std::to_string(settings.Parameters.size());
            parametersRow.Glyph = ui::Icon::PARAMETERS;
            parametersRow.IconColor = ui::getKindColor(ui::Kind::PARAMETER);
            parametersRow.Key = "@parameters";
            parametersRow.HasChildren = !settings.Parameters.empty();
            parametersRow.Words = "parameters";
            const int32_t parametersIndex = static_cast<int32_t>(mRows.size());
            mRows.push_back(std::move(parametersRow));
            for(const Property& property : settings.Parameters)
            {
                Row parameter;
                parameter.Kind = RowKind::PARAMETER;
                parameter.Depth = 2;
                parameter.Parent = parametersIndex;
                parameter.Parameter = property.Name;
                parameter.Item = "hierarchy/@/parameter/" + property.Name;
                parameter.Label = property.Name;
                parameter.Detail = parameterValueText(property);
                parameter.Glyph = ui::Icon::PARAMETER;
                parameter.IconColor = ui::getKindColor(ui::Kind::PARAMETER);
                parameter.Key = "@parameter:" + property.Name;
                parameter.Words = "parameter";
                mRows.push_back(std::move(parameter));
            }
            // the diagram's groups (docs/architecture.md, "Groups"), while there are some: a row each, "<n> nodes, collapsed"
            if(!groupGraph.Groups.empty())
            {
                Row groupsRow;
                groupsRow.Kind = RowKind::GROUPS;
                groupsRow.Depth = 1;
                groupsRow.Parent = 0;
                groupsRow.Item = "hierarchy/@/groups";
                groupsRow.Label = "Diagram groups";
                groupsRow.Detail = std::to_string(groupGraph.Groups.size());
                groupsRow.Glyph = ui::Icon::GROUP;
                groupsRow.IconColor = ui::getKindColor(ui::Kind::GROUP);
                groupsRow.Key = "@groups";
                groupsRow.HasChildren = true;
                groupsRow.Words = "diagram groups";
                const int32_t groupsIndex = static_cast<int32_t>(mRows.size());
                mRows.push_back(std::move(groupsRow));
                for(const GraphGroup& group : groupGraph.Groups)
                {
                    Row row;
                    row.Kind = RowKind::GROUP;
                    row.Depth = 2;
                    row.Parent = groupsIndex;
                    row.Group = group.Name;
                    for(const uint32_t m : group.Members)
                    {
                        if(groupGraph.Nodes[m].Parameter.empty())
                        {
                            row.Members.push_back(groupGraph.Nodes[m].Id);
                        }
                    }
                    row.Item = "hierarchy/@/group/" + group.Name;
                    row.Label = group.Name;
                    row.Detail = std::to_string(group.Members.size()) + (group.Members.size() == 1 ? " node" : " nodes") + (group.Collapsed ? ", collapsed" : "");
                    row.Glyph = ui::Icon::GROUP;
                    row.IconColor = ui::getKindColor(ui::Kind::GROUP);
                    row.Key = "@group:" + group.Name;
                    row.Words = "diagram group";
                    mRows.push_back(std::move(row));
                }
            }
        }

        // 3. the ground (at depth 0, outside the folders) and the folders: each member nested under its nearest
        // ancestor in the same bucket
        std::unordered_map<std::string, uint32_t> aliasSeen;
        const auto emitBucket = [&](Folder folder, bool withHeader)
        {
            // the members, in scene order, with their tree parent among them (an index into members) and children
            struct Member
            {
                uint32_t Entity;
                bool Alias;
                int32_t Parent;
                std::vector<uint32_t> Children;
            };
            std::vector<Member> members;
            std::vector<int32_t> memberOf(order.size(), -1);
            uint32_t count = 0;
            for(uint32_t i = 0; i < order.size(); ++i)
            {
                const bool alias = folder == Folder::SCRIPTS && kinds[i] != EntityKind::SCRIPT && scene.TryGet<ScriptComponent>(order[i]) != nullptr;
                if((folded[i] || folders[i] != folder) && !alias)
                {
                    continue;
                }
                int32_t parent = -1;
                for(int32_t a = parents[i]; a >= 0 && parent < 0; a = parents[static_cast<uint32_t>(a)])
                {
                    parent = memberOf[static_cast<uint32_t>(a)];
                }
                memberOf[i] = static_cast<int32_t>(members.size());
                members.push_back({i, alias, parent, {}});
                if(parent >= 0)
                {
                    members[static_cast<uint32_t>(parent)].Children.push_back(static_cast<uint32_t>(members.size() - 1));
                }
                // the folder's count: the entities of its kind (Scripts: the Script components)
                const EntityKind kind = kinds[i];
                const bool counted = withHeader && (folder == Folder::SCRIPTS ? scene.TryGet<ScriptComponent>(order[i]) != nullptr : (folder == Folder::BODIES ? kind == EntityKind::BODY : (folder == Folder::SCENE ? kind == EntityKind::SCENE_OBJECT : kind != EntityKind::GROUP)));
                count += counted ? 1u : 0u;
            }
            if(members.empty() && (!withHeader || folder == Folder::SCRIPTS || folder == Folder::SCENE))
            {
                return;
            }
            int32_t rootParent = -1;
            uint32_t rootDepth = 0;
            if(withHeader)
            {
                const uint32_t f = static_cast<uint32_t>(folder);
                Row header;
                header.Kind = RowKind::FOLDER;
                header.In = folder;
                header.Item = std::string("hierarchy/@/folder/") + FolderNames[f];
                header.Label = FolderLabels[f];
                header.Glyph = FolderIcons[f];
                header.IconColor = ui::getKindColor(FolderKinds[f]);
                header.Key = std::string("folder:") + FolderNames[f];
                header.HasChildren = !members.empty();
                header.Count = count;
                header.Words = FolderNames[f];
                if(folder == Folder::SIGNALS && !foldedOf.empty())
                {
                    // the folded sources listed under their owners
                    uint64_t taps = 0;
                    for(const auto& [owner, sources] : foldedOf)
                    {
                        taps += sources.size();
                    }
                    header.Detail = "+ " + std::to_string(taps) + (taps == 1 ? " tap" : " taps");
                }
                rootParent = static_cast<int32_t>(mRows.size());
                rootDepth = 1;
                mRows.push_back(std::move(header));
            }
            std::vector<uint32_t> tops;
            for(uint32_t m = 0; m < members.size(); ++m)
            {
                if(members[m].Parent < 0)
                {
                    tops.push_back(m);
                }
            }
            // depth first, with an explicit stack (the scene's depth is bounded by MaxHierarchyDepth)
            struct Pending
            {
                uint32_t Member;
                int32_t ParentRow;
                uint32_t Depth;
            };
            std::vector<Pending> stack;
            for(uint64_t t = tops.size(); t-- > 0;)
            {
                stack.push_back({tops[t], rootParent, rootDepth});
            }
            while(!stack.empty())
            {
                const Pending next = stack.back();
                stack.pop_back();
                const Member& member = members[next.Member];
                uint32_t aliasNumber = 1;
                if(member.Alias)
                {
                    aliasNumber = ++aliasSeen[scene.GetName(order[member.Entity])];
                }
                Row row = entityRow(member.Entity, member.Alias, aliasNumber);
                const EntityKind memberKind = kinds[member.Entity];
                row.Part = !member.Alias && (memberKind == EntityKind::POINT || memberKind == EntityKind::PART);
                row.Counted = withHeader && !member.Alias && (folder == Folder::SCRIPTS ? scene.TryGet<ScriptComponent>(order[member.Entity]) != nullptr : (folder == Folder::BODIES ? memberKind == EntityKind::BODY : (folder == Folder::SCENE ? memberKind == EntityKind::SCENE_OBJECT : memberKind != EntityKind::GROUP)));
                row.Depth = next.Depth;
                row.Parent = next.ParentRow;
                row.HasChildren = !member.Children.empty();
                const auto sources = member.Alias ? foldedOf.end() : foldedOf.find(member.Entity);
                row.HasChildren = row.HasChildren || sources != foldedOf.end();
                const int32_t index = static_cast<int32_t>(mRows.size());
                const std::string ownerItem = row.Item;
                const Folder ownerFolder = row.In;
                mRows.push_back(std::move(row));
                if(sources != foldedOf.end() && next.Depth + 1 < MaxHierarchyDepth)
                {
                    // the owner's "signals (n)" row (closed until opened) and a row per folded source: its quantity and
                    // what takes it
                    Row group;
                    group.Kind = RowKind::SIGNALS;
                    group.In = ownerFolder;
                    group.Depth = next.Depth + 1;
                    group.Parent = index;
                    group.Item = ownerItem + "/signals";
                    group.Label = "signals (" + std::to_string(sources->second.size()) + ")";
                    group.Glyph = ui::Icon::SIGNALS;
                    group.IconColor = ui::getKindColor(ui::Kind::BLOCK);
                    group.Key = "signals:" + scene.GetId(order[member.Entity]).ToString();
                    group.HasChildren = true;
                    group.Words = "signals";
                    const int32_t groupIndex = static_cast<int32_t>(mRows.size());
                    mRows.push_back(std::move(group));
                    for(const uint32_t source : sources->second)
                    {
                        Row signal = entityRow(source, false, 1);
                        signal.In = ownerFolder;
                        signal.Depth = next.Depth + 2;
                        signal.Parent = groupIndex;
                        signal.Glyph = ui::Icon::SIGNALS;
                        const BlockComponent& block = *scene.TryGet<BlockComponent>(order[source]);
                        std::string consumers;
                        //the blocks that take it, in scene order
                        for(const Entity other : order)
                        {
                            const BlockComponent* taker = scene.TryGet<BlockComponent>(other);
                            if(taker != nullptr && std::find(taker->Inputs.begin(), taker->Inputs.end(), signal.Id) != taker->Inputs.end())
                            {
                                consumers += (consumers.empty() ? "" : ", ") + scene.GetName(other);
                            }
                            if(consumers.size() > MaxDetailExpression)
                            {
                                break;
                            }
                        }
                        signal.Detail = block.Quantity + " -> " + (consumers.empty() ? std::string("not connected") : consumers);
                        signal.Words += " signal source " + block.Quantity;
                        mRows.push_back(std::move(signal));
                    }
                }
                if(next.Depth < MaxHierarchyDepth)
                {
                    for(uint64_t c = member.Children.size(); c-- > 0;)
                    {
                        stack.push_back({member.Children[c], index, next.Depth + 1});
                    }
                }
            }
        };
        emitBucket(Folder::GROUND, false);
        for(uint32_t f = 0; f < FolderCount; ++f)
        {
            emitBucket(static_cast<Folder>(f), true);
        }

        mRowOf.clear();
        for(uint32_t i = 0; i < mRows.size(); ++i)
        {
            if(mRows[i].Kind == RowKind::ENTITY)
            {
                mRowOf[mRows[i].Id] = i;
            }
        }
        // the open states of rows that are gone go too: the list stays bounded by the rows
        std::unordered_set<std::string> keys;
        for(const Row& row : mRows)
        {
            keys.insert(row.Key);
        }
        std::erase_if(mToggled, [&keys](const std::string& key)
                      {
                          return !keys.contains(key);
                      });
        mRowsScene = &scene;
        mRowsSerial = session.GetChangeCount();
        mRowsPath = session.GetPath();
    }

    bool HierarchyPanel::IsRowSelected(const UiContext& context, const Row& row) const
    {
        (void)context;
        switch(row.Kind)
        {
        case RowKind::ENTITY:
        case RowKind::ALIAS:
            return mSelected.contains(row.Id);
        case RowKind::SETTINGS:
            return mInspected.Kind == InspectedKind::SETTINGS;
        case RowKind::SOLVER:
            return mInspected.Kind == InspectedKind::SOLVER;
        case RowKind::PARAMETERS:
            return mInspected.Kind == InspectedKind::PARAMETERS;
        case RowKind::PARAMETER:
            return mInspected.Kind == InspectedKind::PARAMETER && mInspected.Parameter == row.Parameter;
        default:
            break;
        }
        return false;
    }

    void HierarchyPanel::UpdateShown(const UiContext& context)
    {
        const EditorSession& session = context.GetSession();
        // a change of the selection opens the rows above its rows and scrolls the first into view
        const bool selectionChanged = session.GetSelectionSerial() != mSeenSelectionSerial;
        if(selectionChanged)
        {
            mSeenSelectionSerial = session.GetSelectionSerial();
            //a rename in place ends when its entity is no longer selected
            const std::vector<Uuid>& selection = session.GetSelection();
            if(!mRenaming.IsNil() && std::find(selection.begin(), selection.end(), mRenaming) == selection.end())
            {
                mRenaming = Uuid();
            }
            for(const Row& row : mRows)
            {
                if(row.Kind != RowKind::ENTITY || !IsRowSelected(context, row))
                {
                    continue;
                }
                for(int32_t a = row.Parent; a >= 0; a = mRows[static_cast<uint64_t>(a)].Parent)
                {
                    SetOpen(mRows[static_cast<uint64_t>(a)], true);
                }
            }
        }
        if(!mShownDirty && mShownFilter == mFilter && !selectionChanged)
        {
            return;
        }
        mShown.clear();
        if(mFilter.empty())
        {
            uint32_t closedDepth = ~0u;
            for(uint32_t i = 0; i < mRows.size(); ++i)
            {
                const Row& row = mRows[i];
                if(row.Depth > closedDepth)
                {
                    continue;
                }
                closedDepth = ~0u;
                mShown.push_back(i);
                if(row.HasChildren && !IsOpen(row))
                {
                    closedDepth = row.Depth;
                }
            }
        }
        else
        {
            // the matches with their ancestors, the structure kept; folders count their matching entities of their kind
            std::vector<bool> shown(mRows.size(), false);
            mMatching.fill(0);
            for(uint32_t i = 0; i < mRows.size(); ++i)
            {
                const Row& row = mRows[i];
                if(row.Kind == RowKind::FOLDER || row.Kind == RowKind::DOCUMENT)
                {
                    continue;
                }
                if(containsIgnoringCase(row.Label, mFilter) || containsIgnoringCase(row.Detail, mFilter) || containsIgnoringCase(row.Words, mFilter))
                {
                    if(row.Counted && static_cast<uint32_t>(row.In) < FolderCount)
                    {
                        ++mMatching[static_cast<uint32_t>(row.In)];
                    }
                    for(int32_t a = static_cast<int32_t>(i); a >= 0 && !shown[static_cast<uint64_t>(a)]; a = mRows[static_cast<uint64_t>(a)].Parent)
                    {
                        shown[static_cast<uint64_t>(a)] = true;
                    }
                }
            }
            for(uint32_t i = 0; i < mRows.size(); ++i)
            {
                if(shown[i])
                {
                    mShown.push_back(i);
                }
            }
        }
        // a selected row scrolls into view after a change of the selection
        if(selectionChanged)
        {
            mScrollTo = -1;
            for(uint32_t s = 0; s < mShown.size() && mScrollTo < 0; ++s)
            {
                const Row& row = mRows[mShown[s]];
                if(row.Kind == RowKind::ENTITY && IsRowSelected(context, row))
                {
                    mScrollTo = static_cast<int32_t>(s);
                }
            }
        }
        mShownFilter = mFilter;
        mShownDirty = false;
    }

    void HierarchyPanel::Select(UiContext& context, uint32_t index, bool add)
    {
        const Row& row = mRows[index];
        mCursorKey = row.Key;
        Json params = Json::object();
        switch(row.Kind)
        {
        case RowKind::ENTITY:
        case RowKind::ALIAS:
            params["entities"] = Json::array({row.Id.ToString()});
            //a click on the only selected row runs selection.set too: Properties returns to its page (the serial)
            context.Run(add ? "selection.add" : "selection.set", std::move(params));
            return;
        case RowKind::SETTINGS:
            params["item"] = "settings";
            break;
        case RowKind::SOLVER:
            params["item"] = "solver";
            break;
        case RowKind::PARAMETERS:
            params["item"] = "parameters";
            break;
        case RowKind::PARAMETER:
            params["item"] = "parameter";
            params["parameter"] = row.Parameter;
            break;
        case RowKind::GROUP:
        {
            // a group: its members selected and shown in the diagram (docs/architecture.md, "Groups")
            Json list = Json::array();
            for(const Uuid& id : row.Members)
            {
                list.push_back(id.ToString());
            }
            params["entities"] = list;
            context.Run("selection.set", params);
            if(!row.Members.empty())
            {
                context.Run("node.focus", std::move(params));
            }
            return;
        }
        default:
            return;
        }
        context.Run("ui.inspect", std::move(params));
    }

    void HierarchyPanel::HandleDrop(UiContext& context, uint32_t index, bool strip)
    {
        const Row& target = mRows[index];
        const Scene& scene = context.GetScene();
        if(!ImGui::BeginDragDropTarget())
        {
            return;
        }
        const Uuid dragged = peekEntity();
        if(!dragged.IsNil())
        {
            const Folder from = FolderOf(dragged);
            const int32_t draggedRow = FindRow(dragged);
            const bool draggedPart = draggedRow >= 0 && mRows[static_cast<uint64_t>(draggedRow)].Part;
            const bool draggedGround = draggedRow >= 0 && mRows[static_cast<uint64_t>(draggedRow)].Ground;
            const Entity moved = scene.FindEntity(dragged);
            std::string refused;
            Uuid parent;
            int64_t at = -1;
            const char* const fromLabel = static_cast<uint32_t>(from) < FolderCount ? FolderLabels[static_cast<uint32_t>(from)] : (from == Folder::GROUND ? "the ground" : "its folder");
            const auto staysReason = [&]()
            {
                return (from == Folder::GROUND ? std::string("this stays under the ground") : "this stays in " + std::string(fromLabel)) + "; drop it on a body to make it the body's child";
            };
            if(target.Kind == RowKind::ENTITY && target.Id == dragged)
            {
                refused = "an entity cannot be dropped on itself";
            }
            else if(target.Kind == RowKind::ENTITY && [&]()
                    {
                        //the target below the dragged entity: it would become its own descendant
                        for(Entity above = scene.FindEntity(target.Id); above != NullEntity; above = scene.GetParent(above))
                        {
                            if(above == moved)
                            {
                                return true;
                            }
                        }
                        return false;
                    }())
            {
                refused = "an entity cannot become a child of one of its own descendants";
            }
            else if(target.Kind == RowKind::FOLDER && draggedPart)
            {
                refused = "an attachment point or a part of a body stays with a body; drop it on another body";
            }
            else if(target.Kind == RowKind::FOLDER)
            {
                if(draggedGround)
                {
                    refused = "the ground stays outside the folders";
                }
                else if(target.In != from)
                {
                    refused = staysReason();
                }
                else
                {
                    //a root after the folder's last root (the index counts the roots without the moved entity)
                    const std::vector<Entity> roots = scene.GetRoots();
                    int64_t position = 0;
                    for(const Entity root : roots)
                    {
                        if(root == moved)
                        {
                            continue;
                        }
                        ++position;
                        if(FolderOf(scene.GetId(root)) == target.In)
                        {
                            at = position;
                        }
                    }
                }
            }
            else if(target.Kind == RowKind::ENTITY && strip)
            {
                const Entity beforeParent = scene.GetParent(scene.FindEntity(target.Id));
                const bool partOnBodyStrip = draggedPart && (target.In == Folder::BODIES || target.In == Folder::GROUND);
                if(draggedGround && target.In != Folder::GROUND)
                {
                    refused = "the ground stays outside the folders";
                }
                else if(target.In != from && !partOnBodyStrip)
                {
                    refused = staysReason();
                }
                else if(draggedPart && !liesOnBody(scene, beforeParent))
                {
                    //before a row whose parent is no body nor below one: the point or part would leave its body
                    refused = "an attachment point or a part of a body stays with a body; drop it on another body";
                }
                else
                {
                    //before the row: its parent in the scene, at its sibling index (without the moved entity)
                    const Entity before = scene.FindEntity(target.Id);
                    parent = beforeParent != NullEntity ? scene.GetId(beforeParent) : Uuid();
                    at = static_cast<int64_t>(scene.GetSiblingIndex(before));
                    if(moved != NullEntity && scene.GetParent(moved) == beforeParent && scene.GetSiblingIndex(moved) < scene.GetSiblingIndex(before))
                    {
                        --at;
                    }
                }
            }
            else if(target.Kind == RowKind::ENTITY)
            {
                if(target.In != from && !target.Body)
                {
                    refused = draggedGround ? std::string("the ground stays outside the folders") : staysReason();
                }
                parent = target.Id;
            }
            else
            {
                refused = "an entity cannot be dropped here";
            }
            if(!refused.empty())
            {
                refuseDrop(refused);
            }
            else if(acceptEntity())
            {
                moveEntity(context, dragged, parent, at);
            }
            else
            {
                //the default highlight of a drop target that takes it (the peek drew none)
                ImGui::GetWindowDrawList()->AddRect(GImGui->DragDropTargetRect.Min, GImGui->DragDropTargetRect.Max, getThemeColors().Accent, 0.0f, 2.0f);
            }
        }
        if(target.Kind == RowKind::ENTITY && !strip)
        {
            acceptAsset(context, target.Id);
        }
        ImGui::EndDragDropTarget();
    }

    void HierarchyPanel::DrawRow(UiContext& context, uint32_t index, bool selected, bool dimmed)
    {
        const Row& row = mRows[index];
        const ThemeSizes scaled = getScaledThemeSizes(getThemeScale());
        //identified by its key, not its place: a popup of the row (a folder's add menu) survives a rebuild
        ImGui::PushID(row.Key.c_str());
        // the strip above the row: dropping an entity there puts it before the row (scene order is model order)
        const float strip = std::floor(StripHeight * getThemeScale());
        // a selected row drawn out of view records its row's item only (Visible false), so that a large selection
        // stays within MaxUiItems: no strip, chevron, detail or badges, no drag and drop
        const bool onScreen = ImGui::IsRectVisible(ImVec2(std::max(ImGui::GetContentRegionAvail().x, 1.0f), strip + scaled.RowHeight));
        ImGui::InvisibleButton("##before", ImVec2(std::max(ImGui::GetContentRegionAvail().x, 1.0f), strip));
        if(row.Kind == RowKind::ENTITY && onScreen)
        {
            context.Item(row.Item + "/before");
            HandleDrop(context, index, true);
        }
        const bool renaming = (row.Kind == RowKind::ENTITY && !mRenaming.IsNil() && mRenaming == row.Id) || (row.Kind == RowKind::PARAMETER && !mRenamingParameter.empty() && mRenamingParameter == row.Parameter) || (row.Kind == RowKind::GROUP && !mRenamingGroup.empty() && mRenamingGroup == row.Group);
        ui::TreeRowDesc desc;
        desc.Depth = row.Depth;
        desc.HasChildren = row.HasChildren && mFilter.empty() && onScreen;
        desc.Open = IsOpen(row);
        desc.Selected = selected;
        desc.Dimmed = dimmed;
        desc.Folder = row.Kind == RowKind::FOLDER;
        desc.Secondary = row.Kind == RowKind::ALIAS;
        desc.Glyph = row.Glyph;
        desc.IconColor = row.IconColor;
        desc.Label = renaming ? std::string_view() : std::string_view(row.Label);
        desc.Detail = renaming ? std::string_view() : std::string_view(row.Detail);
        desc.Badges = row.Badges;
        std::string countText;
        if(row.Kind == RowKind::FOLDER)
        {
            if(mFilter.empty())
            {
                desc.Count = static_cast<int32_t>(row.Count);
            }
            else
            {
                countText = std::to_string(mMatching[static_cast<uint32_t>(row.In)]) + " / " + std::to_string(row.Count);
                desc.CountText = countText;
            }
        }
        //the header's item says what it holds: "Bodies (4)"; a row being renamed keeps its name as the item's text
        const std::string itemText = row.Kind == RowKind::FOLDER ? row.Label + " (" + (countText.empty() ? std::to_string(row.Count) : countText) + ")" : row.Label;
        desc.ItemText = itemText;
        const ui::TreeRowResult result = ui::treeRow(context, row.Item, desc);
        const ImVec2 rowMin = ImGui::GetItemRectMin();
        const ImVec2 rowMax = ImGui::GetItemRectMax();
        if(!row.Detail.empty() && onScreen)
        {
            context.ItemRect(row.Item + "/detail", rowMin, rowMax, false, true, row.Detail);
        }
        if(!row.BadgeText.empty() && onScreen)
        {
            context.ItemRect(row.Item + "/badges", rowMin, rowMax, false, true, row.BadgeText);
        }
        const ImGuiIO& io = ImGui::GetIO();
        if(result.Toggled)
        {
            SetOpen(row, !IsOpen(row));
        }
        else if(result.Clicked && !renaming)
        {
            if(row.Kind == RowKind::FOLDER || row.Kind == RowKind::DOCUMENT || row.Kind == RowKind::SIGNALS || row.Kind == RowKind::GROUPS)
            {
                SetOpen(row, !IsOpen(row));
            }
            else if(io.KeyCtrl && (row.Kind == RowKind::ENTITY || row.Kind == RowKind::ALIAS))
            {
                Json params = Json::object();
                params["entities"] = Json::array({row.Id.ToString()});
                context.Run(selected ? "selection.remove" : "selection.add", std::move(params));
            }
            else
            {
                Select(context, index, false);
            }
        }
        // the second release of a double click renames (a click: released where pressed, without a drag)
        if(result.Clicked && !renaming && !result.Toggled && io.MouseClickedLastCount[ImGuiMouseButton_Left] == 2)
        {
            if(row.Kind == RowKind::ENTITY)
            {
                StartRename(row.Id);
            }
            else if(row.Kind == RowKind::PARAMETER)
            {
                mRenaming = Uuid();
                mRenamingParameter = row.Parameter;
                mRenameFrames = 0;
            }
            else if(row.Kind == RowKind::GROUP)
            {
                mRenaming = Uuid();
                mRenamingParameter.clear();
                mRenamingGroup = row.Group;
                mRenameFrames = 0;
            }
        }
        if(result.ContextMenu)
        {
            mContextRow = static_cast<int32_t>(index);
            mContextKey = row.Key;
            if((row.Kind == RowKind::ENTITY || row.Kind == RowKind::ALIAS) && !selected)
            {
                //the menu acts on the row it was opened on
                Select(context, index, false);
            }
            //opened where the menu is drawn (DrawContextMenu, outside the row's identifier)
            mOpenContext = true;
        }
        if(row.Kind == RowKind::ENTITY && onScreen && ImGui::BeginDragDropSource())
        {
            const std::string idText = row.Id.ToString();
            ImGui::SetDragDropPayload(DragType, idText.c_str(), UuidTextSize);
            ImGui::TextUnformatted(row.Label.c_str());
            ImGui::EndDragDropSource();
        }
        if((row.Kind == RowKind::ENTITY || row.Kind == RowKind::FOLDER) && onScreen)
        {
            HandleDrop(context, index, false);
        }
        // a folder's add button and the Parameters row's, at the right end of the row
        const float side = ui::getButtonSide(ui::ButtonSize::PANEL);
        if((row.Kind == RowKind::FOLDER || row.Kind == RowKind::PARAMETERS) && onScreen)
        {
            const float right = rowMax.x - scaled.Space2 - (row.Kind == RowKind::FOLDER ? ImGui::GetFont()->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, (countText.empty() ? std::to_string(row.Count) : countText).c_str()).x + scaled.Space2 : 0.0f);
            const ImVec2 back = ImGui::GetCursorScreenPos();
            ImGui::SetCursorScreenPos(ImVec2(right - side, rowMin.y + 0.5f * (rowMax.y - rowMin.y - side)));
            const std::string add = row.Kind == RowKind::FOLDER ? row.Item + "/add" : std::string("hierarchy/@/parameters/add");
            if(row.Kind == RowKind::FOLDER)
            {
                if(ui::iconButton(context, add, ui::Icon::ADD, "Add", "Add to " + row.Label, {}, true, false, ui::ButtonSize::PANEL))
                {
                    ImGui::OpenPopup("folder-add");
                }
                if(ImGui::BeginPopup("folder-add"))
                {
                    ui::closePopupOnEscape();
                    DrawCreateMenu(context, add + "/", Uuid(), FolderCreate[static_cast<uint32_t>(row.In)], true);
                    ImGui::EndPopup();
                }
            }
            else if(ui::iconButton(context, add, ui::Icon::ADD, "Add parameter", "Add a parameter", {}, true, false, ui::ButtonSize::PANEL))
            {
                const PropertyList& parameters = context.GetScene().GetSettings().Parameters;
                const std::string name = newParameterName(parameters);
                Json value = parametersJson(parameters, std::string());
                value[name] = 0.0;
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = std::move(value);
                context.Run("settings.set", std::move(params));
                SetOpen(row, true);
            }
            //back below the row (the next row's strip is the next item): every row as high as every other
            ImGui::SetCursorScreenPos(back);
        }
        if(renaming)
        {
            // the field over the label, as wide as the row's rest
            const float labelX = rowMin.x + static_cast<float>(row.Depth) * scaled.Indent + scaled.IconSmall + scaled.Space1 + (row.Glyph != ui::Icon::NONE ? scaled.Icon + scaled.Space2 : 0.0f);
            const ImVec2 back = ImGui::GetCursorScreenPos();
            ImGui::SetCursorScreenPos(ImVec2(labelX, rowMin.y + 0.5f * (rowMax.y - rowMin.y - ImGui::GetFrameHeight())));
            if(mRenameFrames == 0)
            {
                ImGui::SetKeyboardFocusHere();
            }
            std::string committed;
            const bool changed = context.TextField("hierarchy/rename", "##rename", row.Label, committed, std::max(rowMax.x - labelX - scaled.Space2, 40.0f));
            if(changed && !committed.empty())
            {
                Json params = Json::object();
                if(row.Kind == RowKind::PARAMETER)
                {
                    params["from"] = row.Parameter;
                    params["to"] = committed;
                    context.Run("settings.rename_parameter", std::move(params));
                }
                else if(row.Kind == RowKind::GROUP)
                {
                    params["group"] = row.Group;
                    params["name"] = committed;
                    context.Run("node.rename_group", std::move(params));
                }
                else
                {
                    params["entity"] = row.Id.ToString();
                    params["name"] = committed;
                    context.Run("entity.rename", std::move(params));
                }
            }
            //The field ends the renaming when it lets go of the keyboard (enter, escape, a click elsewhere). It gets
            //the keyboard a frame or two after it was asked for.
            if(mRenameFrames >= RenameGraceFrames && !ImGui::IsItemActive())
            {
                mRenaming = Uuid();
                mRenamingParameter.clear();
                mRenamingGroup.clear();
            }
            mRenameFrames = std::min(mRenameFrames + 1, RenameGraceFrames);
            //back below the row (the next row's strip is the next item): every row as high as every other
            ImGui::SetCursorScreenPos(back);
        }
        ImGui::PopID();
    }

    void HierarchyPanel::DrawContextMenu(UiContext& context)
    {
        if(!ImGui::BeginPopup("hierarchy-context"))
        {
            return;
        }
        ui::closePopupOnEscape();
        // the row the menu was opened on, found again by its key (the rows may have been rebuilt since)
        int32_t index = mContextRow >= 0 && static_cast<uint64_t>(mContextRow) < mRows.size() && mRows[static_cast<uint64_t>(mContextRow)].Key == mContextKey ? mContextRow : -1;
        for(uint64_t i = 0; i < mRows.size() && index < 0; ++i)
        {
            index = mRows[i].Key == mContextKey ? static_cast<int32_t>(i) : -1;
        }
        if(index < 0)
        {
            ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            return;
        }
        const Row row = mRows[static_cast<uint64_t>(index)];
        const Scene& scene = context.GetScene();
        const std::string prefix = "hierarchy/context/";
        const auto entities = [&row]()
        {
            Json params = Json::object();
            params["entities"] = Json::array({row.Id.ToString()});
            return params;
        };
        if(row.Kind == RowKind::ENTITY || row.Kind == RowKind::ALIAS)
        {
            const Entity entity = scene.FindEntity(row.Id);
            const std::string idText = row.Id.ToString();
            if(context.MenuItem(prefix + "rename", "Rename", "F2", false, true, ui::getIconGlyphText(ui::Icon::RENAME)))
            {
                StartRename(row.Id);
            }
            if(context.MenuItem(prefix + "duplicate", "Duplicate", "Ctrl+D", false, true, ui::getIconGlyphText(ui::Icon::DUPLICATE)))
            {
                Json params = Json::object();
                params["entity"] = idText;
                params["select"] = true;
                context.Run("entity.duplicate", std::move(params));
            }
            if(context.MenuItem(prefix + "delete", "Delete", "Del", false, true, ui::getIconGlyphText(ui::Icon::DELETE)))
            {
                Json params = Json::object();
                params["entity"] = idText;
                context.Run("entity.destroy", std::move(params));
            }
            ImGui::Separator();
            if(context.MenuItem(prefix + "focus", "Focus in viewport", "F", false, true, ui::getIconGlyphText(ui::Icon::FOCUS)))
            {
                context.Run("view.focus", entities());
            }
            if(context.MenuItem(prefix + "show_in_diagram", "Show in diagram", nullptr, false, true, ui::getIconGlyphText(ui::Icon::PANEL_DIAGRAM)))
            {
                context.Run("node.focus", entities());
            }
            if(context.MenuItem(prefix + "make_root", "Make a root", nullptr, false, entity != NullEntity && scene.GetParent(entity) != NullEntity))
            {
                moveEntity(context, row.Id, Uuid(), -1);
            }
            // what fits the kind
            const BodyComponent* body = entity != NullEntity ? scene.TryGet<BodyComponent>(entity) : nullptr;
            if(body != nullptr)
            {
                ImGui::Separator();
                if(context.MenuItem(prefix + "add_point", "Add attachment point", nullptr, false, true, ui::getIconGlyphText(ui::Icon::POINT)))
                {
                    Json params = Json::object();
                    params["body"] = idText;
                    params["select"] = true;
                    context.Run("point.add", std::move(params));
                }
                if(context.MenuItem(prefix + "add_driver", "Add driver", nullptr, false, !body->Ground, ui::getIconGlyphText(ui::Icon::DRIVER)))
                {
                    Json params = createParams((row.Label + " driver").c_str(), Uuid());
                    params["components"]["Driver"]["body"] = idText;
                    context.Run("entity.create", std::move(params));
                }
                if(context.MenuItem(prefix + "add_sensor", "Add sensor", nullptr, false, true, ui::getIconGlyphText(ui::Icon::SENSOR)))
                {
                    Json params = createParams((row.Label + " sensor").c_str(), Uuid());
                    params["components"]["PointOfInterest"]["body"] = idText;
                    context.Run("entity.create", std::move(params));
                }
            }
            const JointComponent* joint = entity != NullEntity ? scene.TryGet<JointComponent>(entity) : nullptr;
            const SpringDamperComponent* spring = entity != NullEntity ? scene.TryGet<SpringDamperComponent>(entity) : nullptr;
            if(joint != nullptr || spring != nullptr)
            {
                const Uuid first = joint != nullptr ? joint->BodyI : spring->BodyI;
                const Uuid second = joint != nullptr ? joint->BodyJ : spring->BodyJ;
                ImGui::Separator();
                if(context.MenuItem(prefix + "select_bodies", "Select bodies", nullptr, false, !first.IsNil() || !second.IsNil(), ui::getIconGlyphText(ui::Icon::BODY)))
                {
                    Json list = Json::array();
                    for(const Uuid& id : {first, second})
                    {
                        if(!id.IsNil() && scene.FindEntity(id) != NullEntity)
                        {
                            list.push_back(id.ToString());
                        }
                    }
                    Json params = Json::object();
                    params["entities"] = std::move(list);
                    context.Run("selection.set", std::move(params));
                }
            }
            const BlockComponent* block = entity != NullEntity ? scene.TryGet<BlockComponent>(entity) : nullptr;
            if(block != nullptr && block->Kind == BlockKind::SCOPE)
            {
                // its window: the first MaxScopeTabs scopes in scene order have one (closed by default)
                std::vector<ScopeDefinition> scopes;
                collectScopes(scene, scopes);
                uint32_t tab = 0;
                for(uint32_t k = 0; k < scopes.size() && k < MaxScopeTabs && tab == 0; ++k)
                {
                    tab = scopes[k].Entity == row.Id ? k + 1 : 0;
                }
                const bool isOpen = tab > 0 && isScopeOpen(context.GetUi(), row.Id);
                ImGui::Separator();
                if(context.MenuItem(prefix + "show_scope", "Show scope window", nullptr, isOpen, tab > 0, ui::getIconGlyphText(ui::Icon::BLOCK_SCOPE)))
                {
                    Json params = Json::object();
                    params["tab"] = tab;
                    if(isOpen)
                    {
                        params["open"] = false;
                        context.Run("scope.set_open", std::move(params));
                    }
                    else
                    {
                        context.Run("scope.focus", std::move(params));
                    }
                }
            }
            ImGui::Separator();
            if(ImGui::BeginMenuEx("Create child", ui::getIconGlyphText(ui::Icon::ADD)))
            {
                DrawCreateMenu(context, prefix + "create/", row.Id, CreateAll, false);
                ImGui::EndMenu();
            }
            context.Item(prefix + "create", "Create child");
        }
        else if(row.Kind == RowKind::FOLDER)
        {
            if(ImGui::BeginMenuEx("Add", ui::getIconGlyphText(ui::Icon::ADD)))
            {
                DrawCreateMenu(context, row.Item + "/add/", Uuid(), FolderCreate[static_cast<uint32_t>(row.In)], true);
                ImGui::EndMenu();
            }
            context.Item(prefix + "add", "Add");
            const auto setAll = [this, &row](bool open)
            {
                for(const Row& other : mRows)
                {
                    if(other.In == row.In && other.Kind != RowKind::FOLDER && other.HasChildren)
                    {
                        SetOpen(other, open);
                    }
                }
                SetOpen(row, true);
            };
            if(context.MenuItem(prefix + "collapse_all", "Collapse all"))
            {
                setAll(false);
            }
            if(context.MenuItem(prefix + "expand_all", "Expand all"))
            {
                setAll(true);
            }
        }
        else if(row.Kind == RowKind::SETTINGS || row.Kind == RowKind::SOLVER)
        {
            if(context.MenuItem(prefix + "show", "Show"))
            {
                Select(context, static_cast<uint32_t>(index), false);
            }
        }
        else if(row.Kind == RowKind::PARAMETERS)
        {
            if(context.MenuItem(prefix + "add_parameter", "Add parameter", nullptr, false, true, ui::getIconGlyphText(ui::Icon::ADD)))
            {
                const PropertyList& parameters = scene.GetSettings().Parameters;
                const std::string name = newParameterName(parameters);
                Json value = parametersJson(parameters, std::string());
                value[name] = 0.0;
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = std::move(value);
                context.Run("settings.set", std::move(params));
                SetOpen(row, true);
            }
        }
        else if(row.Kind == RowKind::GROUP)
        {
            // a diagram group's menu (docs/architecture.md, "Groups")
            Json params = Json::object();
            params["group"] = row.Group;
            if(context.MenuItem(prefix + "rename_group", "Rename", "F2", false, true, ui::getIconGlyphText(ui::Icon::RENAME)))
            {
                mRenaming = Uuid();
                mRenamingParameter.clear();
                mRenamingGroup = row.Group;
                mRenameFrames = 0;
            }
            const bool collapsed = row.Detail.find("collapsed") != std::string::npos;
            if(!collapsed && context.MenuItem(prefix + "collapse_group", "Collapse", nullptr, false, true, ui::getIconGlyphText(ui::Icon::CHEVRON_RIGHT)))
            {
                context.Run("node.collapse", params);
            }
            if(collapsed && context.MenuItem(prefix + "expand_group", "Expand", nullptr, false, true, ui::getIconGlyphText(ui::Icon::CHEVRON_DOWN)))
            {
                context.Run("node.expand", params);
            }
            if(context.MenuItem(prefix + "ungroup", "Ungroup", nullptr, false, true, ui::getIconGlyphText(ui::Icon::GROUP)))
            {
                context.Run("node.ungroup", params);
            }
        }
        else if(row.Kind == RowKind::PARAMETER)
        {
            if(context.MenuItem(prefix + "rename", "Rename", "F2", false, true, ui::getIconGlyphText(ui::Icon::RENAME)))
            {
                mRenaming = Uuid();
                mRenamingParameter = row.Parameter;
                mRenameFrames = 0;
            }
            if(context.MenuItem(prefix + "delete", "Delete", "Del", false, true, ui::getIconGlyphText(ui::Icon::DELETE)))
            {
                //the list without it: its bindings go in the same step (settings.set)
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = parametersJson(scene.GetSettings().Parameters, row.Parameter);
                context.Run("settings.set", std::move(params));
            }
            if(context.MenuItem(prefix + "uses", "Show uses", nullptr, false, true, ui::getIconGlyphText(ui::Icon::LINK)))
            {
                Select(context, static_cast<uint32_t>(index), false);
            }
        }
        ImGui::EndPopup();
    }

    void HierarchyPanel::HandleKeys(UiContext& context)
    {
        const ImGuiIO& io = ImGui::GetIO();
        if(!ImGui::IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) || io.WantTextInput)
        {
            return;
        }
        const EditorSession& session = context.GetSession();
        const Scene& scene = session.GetScene();
        if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false))
        {
            mFocusFilter = true;
            return;
        }
        // the current row: the row clicked or moved to last while it is selected, else the first shown row that is
        // selected (an entity's, else the page Properties shows)
        int32_t current = -1;
        int32_t cursor = -1;
        for(uint32_t s = 0; s < mShown.size(); ++s)
        {
            const Row& row = mRows[mShown[s]];
            const bool page = row.Kind != RowKind::ENTITY && row.Kind != RowKind::ALIAS;
            if(IsRowSelected(context, row) && (mInspected.Kind == InspectedKind::ENTITY ? !page : page))
            {
                current = current < 0 ? static_cast<int32_t>(s) : current;
                cursor = row.Key == mCursorKey ? static_cast<int32_t>(s) : cursor;
            }
        }
        current = cursor >= 0 ? cursor : current;
        const auto selectable = [this](uint32_t shown)
        {
            const RowKind kind = mRows[mShown[shown]].Kind;
            //the diagram groups' rows are no stops of the keys: a group's row selects its members and shows them in the
            //diagram, which takes the keyboard
            return kind != RowKind::FOLDER && kind != RowKind::DOCUMENT && kind != RowKind::SIGNALS && kind != RowKind::GROUPS && kind != RowKind::GROUP;
        };
        const auto moveTo = [&](int32_t step, bool extend)
        {
            int32_t s = current;
            for(uint32_t tries = 0; tries < mShown.size(); ++tries)
            {
                s += step;
                if(s < 0 || s >= static_cast<int32_t>(mShown.size()))
                {
                    return;
                }
                const RowKind kind = mRows[mShown[static_cast<uint32_t>(s)]].Kind;
                if(selectable(static_cast<uint32_t>(s)) && (!extend || kind == RowKind::ENTITY))
                {
                    Select(context, mShown[static_cast<uint32_t>(s)], extend);
                    mScrollTo = s;
                    return;
                }
            }
        };
        if(ImGui::IsKeyPressed(ImGuiKey_DownArrow))
        {
            //without a current row: the first selectable row
            moveTo(1, io.KeyShift);
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_UpArrow) && current >= 0)
        {
            moveTo(-1, io.KeyShift);
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_Home) || ImGui::IsKeyPressed(ImGuiKey_End))
        {
            const bool home = ImGui::IsKeyPressed(ImGuiKey_Home);
            for(uint32_t t = 0; t < mShown.size(); ++t)
            {
                const uint32_t s = home ? t : static_cast<uint32_t>(mShown.size()) - 1 - t;
                if(selectable(s))
                {
                    Select(context, mShown[s], false);
                    mScrollTo = static_cast<int32_t>(s);
                    break;
                }
            }
        }
        if(current < 0)
        {
            return;
        }
        const uint32_t index = mShown[static_cast<uint32_t>(current)];
        const Row row = mRows[index];
        if(ImGui::IsKeyPressed(ImGuiKey_LeftArrow))
        {
            if(row.HasChildren && IsOpen(row))
            {
                SetOpen(row, false);
            }
            else if(row.Parent >= 0)
            {
                const uint32_t parent = static_cast<uint32_t>(row.Parent);
                const RowKind kind = mRows[parent].Kind;
                if(kind != RowKind::FOLDER && kind != RowKind::DOCUMENT && kind != RowKind::SIGNALS)
                {
                    Select(context, parent, false);
                }
            }
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_RightArrow))
        {
            if(row.HasChildren && !IsOpen(row))
            {
                SetOpen(row, true);
            }
            else if(row.HasChildren && static_cast<uint64_t>(current) + 1 < mShown.size() && mRows[mShown[static_cast<uint32_t>(current) + 1]].Parent == static_cast<int32_t>(index))
            {
                Select(context, mShown[static_cast<uint32_t>(current) + 1], false);
            }
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_Enter, false) || ImGui::IsKeyPressed(ImGuiKey_KeypadEnter, false))
        {
            //Properties takes the keyboard
            Json params = Json::object();
            params["panel"] = "inspector";
            context.Run("ui.focus", std::move(params));
        }
        else if(row.Kind != RowKind::ENTITY && row.Kind != RowKind::ALIAS && row.Kind != RowKind::PARAMETER && !(row.Kind == RowKind::GROUP && ImGui::IsKeyPressed(ImGuiKey_F2, false)))
        {
            //the keys that act on a row act on entity and parameter rows only (Edit's entries act on the selection; F2
            //renames a group's row too)
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_F2, false))
        {
            if(row.Kind == RowKind::PARAMETER)
            {
                mRenaming = Uuid();
                mRenamingParameter = row.Parameter;
                mRenameFrames = 0;
            }
            else if(row.Kind == RowKind::GROUP)
            {
                mRenaming = Uuid();
                mRenamingParameter.clear();
                mRenamingGroup = row.Group;
                mRenameFrames = 0;
            }
            else if(!session.GetSelection().empty())
            {
                StartRename(session.GetSelection().front());
            }
        }
        else if(ImGui::IsKeyPressed(ImGuiKey_Delete, false))
        {
            if(row.Kind == RowKind::PARAMETER)
            {
                Json params = Json::object();
                params["field"] = "parameters";
                params["value"] = parametersJson(scene.GetSettings().Parameters, row.Parameter);
                context.Run("settings.set", std::move(params));
            }
            else
            {
                //a selected descendant of a selected entity goes with its ancestor; one step for the selection
                runDestroy(context, getSelectionRoots(scene, session.GetSelection()));
            }
        }
        else if(io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D, false) && row.Kind != RowKind::PARAMETER && !session.GetSelection().empty())
        {
            Json params = Json::object();
            params["entity"] = session.GetSelection().front().ToString();
            params["select"] = true;
            context.Run("entity.duplicate", std::move(params));
        }
        else if(!io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_F, false) && !session.GetSelection().empty())
        {
            Json params = Json::object();
            Json list = Json::array();
            for(const Uuid& id : session.GetSelection())
            {
                list.push_back(id.ToString());
            }
            params["entities"] = std::move(list);
            context.Run("view.focus", std::move(params));
        }
    }

    void HierarchyPanel::Draw(UiContext& context, bool& open)
    {
        if(ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::HIERARCHY)].Window, &open))
        {
            const ImVec2 position = ImGui::GetWindowPos();
            context.ItemRect("hierarchy", position, ImVec2(position.x + ImGui::GetWindowSize().x, position.y + ImGui::GetWindowSize().y), true, true);
            const EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            if(mRowsScene != &scene || mRowsSerial != session.GetChangeCount() || mRowsPath != session.GetPath())
            {
                Rebuild(context);
            }
            // what is selected (when it changed) and the page Properties shows (once per frame)
            if(mSelectedSerial != session.GetChangeCount())
            {
                mSelected.clear();
                mSelected.insert(session.GetSelection().begin(), session.GetSelection().end());
                mSelectedSerial = session.GetChangeCount();
            }
            mInspected = getInspected(session);

            if(ui::iconButton(context, "hierarchy/create", ui::Icon::ADD, "Create", "Create an entity", {}, true, false, ui::ButtonSize::PANEL))
            {
                ImGui::OpenPopup("hierarchy-create");
            }
            if(ImGui::BeginPopup("hierarchy-create"))
            {
                ui::closePopupOnEscape();
                DrawCreateMenu(context, "hierarchy/create/", Uuid(), CreateAll, false);
                ImGui::EndPopup();
            }
            ui::sameRow(context);
            //the filter: the rows whose name, detail or kind contains the text, with their ancestors, while it is typed;
            //Escape empties it
            if(context.GetLiveText("hierarchy/filter") != nullptr && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
            {
                mFilter.clear();
            }
            if(mFocusFilter)
            {
                ImGui::SetKeyboardFocusHere();
                mFocusFilter = false;
            }
            ui::searchField(context, "hierarchy/filter", mFilter, "Filter");
            UpdateShown(context);

            //rows of the theme's row height, a row and the drop strip above it close together
            const float spacing = std::floor(2.0f * getThemeScale());
            ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, spacing));
            const float footer = ImGui::GetTextLineHeightWithSpacing() + spacing;
            if(ImGui::BeginChild("tree", ImVec2(0.0f, -footer)))
            {
                //a row's height with its strip, as the clipper measured it (every row is as high)
                const float stride = mRowStride > 0.0f ? mRowStride : std::floor(StripHeight * getThemeScale()) + 2.0f * spacing + getScaledThemeSizes(getThemeScale()).RowHeight;
                if(mScrollTo >= 0)
                {
                    //the row in view: scrolled only if it is not already
                    const float top = static_cast<float>(mScrollTo) * stride;
                    if(top < ImGui::GetScrollY() || top + stride > ImGui::GetScrollY() + ImGui::GetWindowHeight())
                    {
                        ImGui::SetScrollY(std::max(0.0f, top - 0.5f * ImGui::GetWindowHeight()));
                    }
                    mScrollTo = -1;
                }
                const bool entityPage = getInspected(session).Kind == InspectedKind::ENTITY;
                ImGuiListClipper clipper;
                clipper.Begin(static_cast<int32_t>(mShown.size()));
                // every selected row is drawn and recorded, on screen or not (Visible false): what aims at the
                // selection finds its rows
                for(uint32_t s = 0; s < mShown.size(); ++s)
                {
                    const Row& row = mRows[mShown[s]];
                    if((row.Kind == RowKind::ENTITY || row.Kind == RowKind::ALIAS) && IsRowSelected(context, row))
                    {
                        clipper.IncludeItemByIndex(static_cast<int32_t>(s));
                    }
                }
                while(clipper.Step())
                {
                    for(int32_t s = clipper.DisplayStart; s < clipper.DisplayEnd; ++s)
                    {
                        const Row& row = mRows[mShown[static_cast<uint32_t>(s)]];
                        const bool selected = IsRowSelected(context, row);
                        const bool entityRow = row.Kind == RowKind::ENTITY || row.Kind == RowKind::ALIAS;
                        DrawRow(context, mShown[static_cast<uint32_t>(s)], selected, selected && entityRow && !entityPage);
                    }
                }
                mRowStride = clipper.ItemsHeight > 0.0f ? clipper.ItemsHeight : mRowStride;
                clipper.End();
                // The space below the rows: dropping an entity there makes it the last root; a click on it empties the
                // selection.
                const ImVec2 rest = ImGui::GetContentRegionAvail();
                ImGui::InvisibleButton("##end", ImVec2(std::max(rest.x, 1.0f), std::max(rest.y, 24.0f)));
                context.Item("hierarchy/end");
                if(ImGui::IsItemClicked(ImGuiMouseButton_Left) && !session.GetSelection().empty())
                {
                    context.Run("selection.clear");
                }
                if(ImGui::BeginDragDropTarget())
                {
                    const Uuid dragged = peekEntity();
                    if(!dragged.IsNil() && FindRow(dragged) >= 0 && mRows[static_cast<uint64_t>(FindRow(dragged))].Part)
                    {
                        //a root is below no body
                        refuseDrop("an attachment point or a part of a body stays with a body; drop it on another body");
                    }
                    else if(!dragged.IsNil() && acceptEntity())
                    {
                        moveEntity(context, dragged, Uuid(), -1);
                    }
                    acceptAsset(context, Uuid());
                    ImGui::EndDragDropTarget();
                }
                if(mOpenContext)
                {
                    ImGui::OpenPopup("hierarchy-context");
                    mOpenContext = false;
                }
                DrawContextMenu(context);
                HandleKeys(context);
            }
            ImGui::EndChild();
            ImGui::PopStyleVar();
            // the footer: how many entities, and that the order in each folder is the model's
            const std::string note = std::to_string(scene.GetEntityCount()) + " entities, in model order";
            const ThemeSizes scaled = getScaledThemeSizes(getThemeScale());
            const ImVec2 at = ImGui::GetCursorScreenPos();
            ImGui::Dummy(ImVec2(std::min(ImGui::GetContentRegionAvail().x, ImGui::GetFont()->CalcTextSizeA(scaled.FontSmall, FLT_MAX, 0.0f, note.c_str()).x), ImGui::GetTextLineHeight()));
            ImGui::GetWindowDrawList()->AddText(ImGui::GetFont(), scaled.FontSmall, at, getThemeColors().TextSecondary, note.c_str());
            context.Item("hierarchy/note", note);
        }
        ImGui::End();
    }
}
