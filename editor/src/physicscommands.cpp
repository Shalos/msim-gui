#include "physicscommands.h"

#include <cmath>
#include <limits>

#include "commandsets.h"
#include "mse/physics/contact.h"
#include "mse/scene/reflection.h"
#include "mse/sim/simrunner.h"

// The commands of the collision world: physics.* (the colliders, the contacts and contact events of a run, and
// questions about the geometry: rays, overlaps, sweeps).
//
// All of them are read-only: they change neither the document nor the run. A command that asks about geometry
// takes the world of the current run if there is one - the bodies where the simulation has them - and otherwise
// builds the world of the document for the request (buildDocumentWorld). Nothing is kept between requests, so there
// is nothing to invalidate when the document changes; a request on a built world takes 3.5 us for the scene of the
// command examples (1.4 us on a run's world) and 0.3 ms for 1000 boxes, as physicscommand_test prints it for an
// optimized build. The result says which world answered.
//
// Bounds: every list has a parameter that limits it (max_colliders, max_contacts, max_events, max_hits) with a hard
// upper bound, and the result says when there was more (truncated). Entities are named by identifier and name.
namespace mse::editor
{
    namespace
    {
        constexpr int64_t DefaultCollidersListed = 100;
        // PhysicsLimits::MaxColliders: every collider of a world fits one response (about 0.5 kB each).
        constexpr int64_t MaxCollidersListed = 4096;
        constexpr int64_t DefaultContactsListed = 100;
        // PhysicsLimits::MaxContacts: every touching pair of a step fits one response (about 1 kB with four points).
        constexpr int64_t MaxContactsListed = 4096;
        static_assert(MaxCollidersListed == PhysicsLimits().MaxColliders && MaxContactsListed == PhysicsLimits().MaxContacts);
        constexpr int64_t DefaultEventsListed = 100;
        // About 0.5 kB each: 5 MB of text, inside a protocol line. More than a step can have (two per touching pair).
        constexpr int64_t MaxEventsListed = 10000;
        // Text from the request is quoted in messages up to this many bytes.
        constexpr uint64_t MaxQuotedBytes = 64;
        // A time is matched to a step within this part of the step size (the analysis commands do the same with
        // samples): a step's time is a sum of steps and need not be the decimal number a caller writes.
        constexpr double TimeSlack = 1e-3;

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        Json vectorJson(const Vec3& v)
        {
            return Json::array({numberOrNull(v.x), numberOrNull(v.y), numberOrNull(v.z)});
        }

        Json quaternionJson(const Quat& q)
        {
            return Json::array({numberOrNull(q.w), numberOrNull(q.x), numberOrNull(q.y), numberOrNull(q.z)});
        }

        std::string quoted(const std::string& text)
        {
            return "'" + text.substr(0, MaxQuotedBytes) + (text.size() > MaxQuotedBytes ? "...'" : "'");
        }

        // The name of an enumeration value of the Collider component, from the reflection table.
        std::string colliderEnumName(std::string_view field, uint32_t index)
        {
            const ComponentInfo* component = findComponent("Collider");
            const FieldInfo* info = component != nullptr ? findField(*component, field) : nullptr;
            return info != nullptr && index < info->EnumValues.size() ? std::string(info->EnumValues[index].Name) : std::string();
        }

        const char* phaseName(ContactPhase phase)
        {
            return phase == ContactPhase::BEGIN ? "begin" : (phase == ContactPhase::PERSIST ? "persist" : "end");
        }

        // "the document's colliders cannot be built: <first error> (N errors in all; physics.validate lists them)"
        std::string firstColliderError(const std::vector<SceneIssue>& issues)
        {
            uint32_t errors = 0;
            std::string first;
            for(const SceneIssue& issue : issues)
            {
                if(issue.Severity == IssueSeverity::ERROR)
                {
                    if(errors == 0)
                    {
                        first = (issue.Component.empty() ? "" : issue.Component + (issue.Field.empty() ? "" : "." + issue.Field) + ": ") + issue.Message;
                    }
                    errors++;
                }
            }
            return "the document's colliders cannot be built: " + first + (errors > 1 ? " (" + std::to_string(errors) + " errors in all; physics.validate lists them)" : "");
        }

        // The world a request asks: the run's, or the document's built for this request.
        struct SelectedWorld
        {
            const PhysicsWorld* World = nullptr;
            // Owns World unless it is the run's.
            std::unique_ptr<PhysicsWorld> Built;
            // The scene the world's entities are in: the run's copy, or the document.
            const Scene* Source = nullptr;
            bool OfRun = false;
            // Entity and name by collider index.
            std::vector<ContactLogCollider> Colliders;

            const char* Name() const
            {
                return OfRun ? "run" : "document";
            }
        };

        // Returns false after context.Fail if the document's colliders cannot be built.
        bool selectWorld(CommandContext& context, SelectedWorld& selected)
        {
            EditorSession& session = context.GetSession();
            SimRunner& runner = session.GetSimRunner();
            std::vector<SceneIssue> issues;
            if(runner.GetState() != SimState::IDLE)
            {
                selected.OfRun = true;
                selected.Source = runner.GetScene();
                selected.World = runner.GetPhysicsWorld();
                if(selected.World == nullptr)
                {
                    //a run without colliders, or started without physics, has no world: an empty one answers for
                    //it, so that a request is checked the same way and finds nothing
                    const Scene empty;
                    selected.Built = PhysicsWorld::Create(empty, nullptr, PhysicsLimits(), issues);
                    selected.World = selected.Built.get();
                }
            }
            else
            {
                selected.Built = buildDocumentWorld(session, issues);
                selected.Source = &session.GetScene();
                selected.World = selected.Built.get();
            }
            if(selected.World == nullptr)
            {
                return context.Fail(firstColliderError(issues));
            }
            const uint32_t count = selected.World->GetColliderCount();
            selected.Colliders.reserve(count);
            for(uint32_t index = 0; index < count; ++index)
            {
                const ColliderInfo& info = selected.World->GetCollider(index);
                selected.Colliders.push_back({info.Entity, info.Name});
            }
            return true;
        }

        bool requireRun(CommandContext& context)
        {
            if(context.GetSession().GetSimRunner().GetState() == SimState::IDLE)
            {
                return context.FailCode(ErrorNoRun, "there is no run: sim.start begins one");
            }
            return true;
        }

        // A parameter that bounds a list: from 1 to `highest`.
        bool readLimit(CommandContext& context, std::string_view key, int64_t fallback, int64_t highest, uint32_t& limit)
        {
            const int64_t value = context.GetInteger(key, fallback);
            if(value < 1 || value > highest)
            {
                return context.FailParam(key, "must be between 1 and " + std::to_string(highest));
            }
            limit = static_cast<uint32_t>(value);
            return true;
        }

        // A required list of `count` numbers (3 or 4). Whether they are finite is the collision world's to say.
        bool readNumbers(CommandContext& context, std::string_view key, uint32_t count, double* out)
        {
            const Json* value = context.Find(key);
            bool numbers = value != nullptr && value->is_array() && value->size() == count;
            if(numbers)
            {
                uint32_t index = 0;
                for(const Json& item : *value)
                {
                    numbers = numbers && jsonToDouble(item, out[index]);
                    index++;
                }
            }
            if(!numbers)
            {
                return context.FailParam(key, count == 3 ? "expected three numbers [x, y, z]" : "expected four numbers [w, x, y, z]");
            }
            return true;
        }

        bool readVector(CommandContext& context, std::string_view key, Vec3& vector)
        {
            double values[3] = {};
            if(!readNumbers(context, key, 3, values))
            {
                return false;
            }
            vector = Vec3(values[0], values[1], values[2]);
            return true;
        }

        // The entity the parameter `key` names among colliders (of a world, or of a recording's log): by identifier,
        // or by a name that only one of their entities has. `where` is "the run", "the document" or "the recording".
        // The document's entities are not asked: a run and a recording have their own, and the document may have
        // changed since.
        bool resolveColliderEntity(CommandContext& context, std::string_view key, std::span<const ContactLogCollider> colliders, std::string_view where, Uuid& entity)
        {
            const std::string text = context.GetString(key);
            const std::optional<Uuid> id = Uuid::Parse(text);
            uint32_t matches = 0;
            for(const ContactLogCollider& collider : colliders)
            {
                if(id.has_value() ? collider.Entity == *id : collider.Name == text)
                {
                    entity = collider.Entity;
                    matches++;
                }
            }
            if(matches == 1)
            {
                return true;
            }
            const std::string place(where);
            if(matches == 0)
            {
                return context.FailParam(key, "no collider of " + place + " belongs to an entity " + (id.has_value() ? "with the identifier " + text : "named " + quoted(text)));
            }
            return context.FailParam(key, std::to_string(matches) + " colliders of " + place + " belong to entities named " + quoted(text) + "; use the identifier");
        }

        // "layers", "ignore" and "max_hits" of a query.
        bool readQueryFilter(CommandContext& context, const SelectedWorld& selected, int64_t defaultHits, QueryFilter& filter, uint32_t& maxHits)
        {
            const int64_t layers = context.GetInteger("layers", 65535);
            if(layers < 0 || layers > 65535)
            {
                return context.FailParam("layers", "must be between 0 and 65535");
            }
            filter.Layers = static_cast<uint32_t>(layers);
            if(context.Find("ignore") != nullptr && !resolveColliderEntity(context, "ignore", selected.Colliders, selected.OfRun ? "the run" : "the document", filter.Ignore))
            {
                return false;
            }
            return readLimit(context, "max_hits", defaultHits, MaxQueryHits, maxHits);
        }

        // "shape", "size", "position" and "rotation" of an overlap or a sweep.
        bool readQueryShape(CommandContext& context, QueryShape& shape)
        {
            //the schema lets through only names of the four shapes a query can have
            const std::string name = context.GetString("shape");
            bool known = false;
            for(const ColliderShape candidate : {ColliderShape::SPHERE, ColliderShape::BOX, ColliderShape::CAPSULE, ColliderShape::CYLINDER})
            {
                if(colliderEnumName("shape", static_cast<uint32_t>(candidate)) == name)
                {
                    shape.Shape = candidate;
                    known = true;
                }
            }
            if(!known)
            {
                return context.FailParam("shape", "the shape of a query is a sphere, box, capsule or cylinder");
            }
            if(!readVector(context, "size", shape.Size) || !readVector(context, "position", shape.Position))
            {
                return false;
            }
            if(context.Find("rotation") != nullptr)
            {
                double values[4] = {};
                if(!readNumbers(context, "rotation", 4, values))
                {
                    return false;
                }
                shape.Rotation = Quat(values[0], values[1], values[2], values[3]);
            }
            return true;
        }

        // Fails the request with the collision world's message about a query, on the parameter the message is
        // about. The world's messages begin with their subject ("the origin must be finite", "the distance must be
        // ..."); what is left is about the size of the shape. `shape` is nullptr for a ray, which has none.
        bool failQuery(CommandContext& context, const std::string& error, const QueryShape* shape)
        {
            const std::string_view message = error;
            if(message.starts_with("the origin"))
            {
                return context.FailParam("origin", error);
            }
            if(message.starts_with("the direction"))
            {
                return context.FailParam("direction", error);
            }
            if(message.starts_with("the distance"))
            {
                return context.FailParam("max_distance", error);
            }
            if(message.starts_with("the number of hits"))
            {
                return context.FailParam("max_hits", error);
            }
            if(shape == nullptr)
            {
                return context.Fail(error);
            }
            if(message.starts_with("the position"))
            {
                //one message for both: "the position must be finite and the rotation a quaternion of a length ..."
                const bool finite = std::isfinite(shape->Position.x) && std::isfinite(shape->Position.y) && std::isfinite(shape->Position.z);
                return context.FailParam(finite ? "rotation" : "position", error);
            }
            return context.FailParam("size", error);
        }

        Json nameOrNull(std::span<const ContactLogCollider> colliders, uint32_t index)
        {
            return index < colliders.size() ? Json(colliders[index].Name) : Json(nullptr);
        }

        Json entityOrNull(std::span<const ContactLogCollider> colliders, uint32_t index)
        {
            return index < colliders.size() ? Json(colliders[index].Entity.ToString()) : Json(nullptr);
        }

        // The two colliders of a contact or an event: index, entity and name each.
        void writePair(std::span<const ContactLogCollider> colliders, uint32_t a, uint32_t b, Json& item)
        {
            item["collider_a"] = a;
            item["entity_a"] = entityOrNull(colliders, a);
            item["name_a"] = nameOrNull(colliders, a);
            item["collider_b"] = b;
            item["entity_b"] = entityOrNull(colliders, b);
            item["name_b"] = nameOrNull(colliders, b);
        }

        bool pairHasEntity(std::span<const ContactLogCollider> colliders, uint32_t a, uint32_t b, const Uuid& entity)
        {
            return (a < colliders.size() && colliders[a].Entity == entity) || (b < colliders.size() && colliders[b].Entity == entity);
        }

        // The collider a hit names: index, entity and name.
        void writeHitCollider(const SelectedWorld& selected, uint32_t collider, Json& item)
        {
            item["collider"] = collider;
            item["entity"] = entityOrNull(selected.Colliders, collider);
            item["name"] = nameOrNull(selected.Colliders, collider);
        }

        bool physicsValidate(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Scene& scene = session.GetScene();
            std::vector<SceneIssue> issues;
            const std::unique_ptr<PhysicsWorld> world = buildDocumentWorld(session, issues);
            uint32_t errors = 0;
            uint32_t warnings = 0;
            Json list = sceneIssuesJson(scene, issues, errors, warnings);
            uint32_t enabled = 0;
            for(const Entity entity : scene.GetEntitiesInOrder())
            {
                const ColliderComponent* collider = scene.TryGet<ColliderComponent>(entity);
                enabled += collider != nullptr && collider->Enabled ? 1 : 0;
            }
            uint32_t fixed = 0;
            for(uint32_t index = 0; world != nullptr && index < world->GetColliderCount(); ++index)
            {
                fixed += world->GetCollider(index).Body == NoBody ? 1 : 0;
            }
            Json& result = context.Result();
            result["valid"] = world != nullptr;
            result["errors"] = errors;
            result["warnings"] = warnings;
            result["issues"] = std::move(list);
            result["colliders"] = enabled;
            result["moving_bodies"] = world != nullptr ? Json(world->GetBodyCount()) : Json(nullptr);
            result["static_colliders"] = world != nullptr ? Json(fixed) : Json(nullptr);
            return true;
        }

        bool physicsColliders(CommandContext& context)
        {
            uint32_t limit = 0;
            SelectedWorld selected;
            if(!readLimit(context, "max_colliders", DefaultCollidersListed, MaxCollidersListed, limit) || !selectWorld(context, selected))
            {
                return false;
            }
            const PhysicsWorld& world = *selected.World;
            const uint32_t count = world.GetColliderCount();
            uint32_t fixed = 0;
            Json list = Json::array();
            for(uint32_t index = 0; index < count; ++index)
            {
                const ColliderInfo& info = world.GetCollider(index);
                const bool moving = info.Body != NoBody;
                fixed += moving ? 0 : 1;
                if(index >= limit)
                {
                    continue;
                }
                const Entity body = moving && selected.Source != nullptr ? selected.Source->FindEntity(info.BodyEntity) : NullEntity;
                Vec3 position(0.0);
                Quat rotation(1.0, 0.0, 0.0, 0.0);
                world.GetColliderPose(index, position, rotation);
                const ColliderBounds bounds = world.GetColliderBounds(index);
                Json item = Json::object();
                item["index"] = index;
                item["entity"] = info.Entity.ToString();
                item["name"] = info.Name;
                item["shape"] = colliderEnumName("shape", static_cast<uint32_t>(info.Shape));
                item["body"] = moving ? Json(info.BodyEntity.ToString()) : Json(nullptr);
                item["body_name"] = body != NullEntity ? Json(selected.Source->GetName(body)) : Json(nullptr);
                item["layer"] = info.Layer;
                item["mask"] = info.Mask;
                item["collide_connected"] = info.CollideConnected;
                item["response"] = colliderEnumName("response", static_cast<uint32_t>(info.Response));
                item["size"] = vectorJson(info.Size);
                item["elements"] = info.Elements;
                item["position"] = vectorJson(position);
                item["rotation"] = quaternionJson(rotation);
                item["bounds_min"] = bounds.Infinite ? Json(nullptr) : vectorJson(bounds.Min);
                item["bounds_max"] = bounds.Infinite ? Json(nullptr) : vectorJson(bounds.Max);
                list.push_back(std::move(item));
            }
            Json& result = context.Result();
            result["world"] = selected.Name();
            result["count"] = count;
            result["moving_bodies"] = world.GetBodyCount();
            result["static_colliders"] = fixed;
            result["truncated"] = count > list.size();
            result["colliders"] = std::move(list);
            return true;
        }

        bool physicsContacts(CommandContext& context)
        {
            uint32_t limit = 0;
            SelectedWorld selected;
            if(!readLimit(context, "max_contacts", DefaultContactsListed, MaxContactsListed, limit) || !requireRun(context) || !selectWorld(context, selected))
            {
                return false;
            }
            Uuid entity;
            const bool byEntity = context.Find("entity") != nullptr;
            if(byEntity && !resolveColliderEntity(context, "entity", selected.Colliders, "the run", entity))
            {
                return false;
            }
            uint32_t matching = 0;
            Json list = Json::array();
            for(const Contact& contact : selected.World->GetContacts())
            {
                if(byEntity && !pairHasEntity(selected.Colliders, contact.ColliderA, contact.ColliderB, entity))
                {
                    continue;
                }
                matching++;
                if(list.size() >= limit)
                {
                    continue;
                }
                Json item = Json::object();
                writePair(selected.Colliders, contact.ColliderA, contact.ColliderB, item);
                item["phase"] = phaseName(contact.Phase);
                item["position"] = vectorJson(contact.Position);
                item["normal"] = vectorJson(contact.Normal);
                item["depth"] = numberOrNull(contact.Depth);
                item["approach_speed"] = numberOrNull(contact.ApproachSpeed);
                item["max_depth"] = numberOrNull(contact.MaxDepth);
                item["begin_step"] = contact.BeginStep;
                item["begin_time"] = numberOrNull(contact.BeginTime);
                Json points = Json::array();
                for(uint32_t point = 0; point < contact.PointCount && point < MaxContactPoints; ++point)
                {
                    Json pointItem = Json::object();
                    pointItem["position"] = vectorJson(contact.Points[point].Position);
                    pointItem["normal"] = vectorJson(contact.Points[point].Normal);
                    pointItem["depth"] = numberOrNull(contact.Points[point].Depth);
                    points.push_back(std::move(pointItem));
                }
                item["points"] = std::move(points);
                list.push_back(std::move(item));
            }
            const SimRunner& runner = context.GetSession().GetSimRunner();
            Json& result = context.Result();
            result["step"] = runner.GetStepCount();
            result["time"] = numberOrNull(runner.GetTime());
            result["count"] = matching;
            result["truncated"] = matching > list.size();
            result["contacts"] = std::move(list);
            return true;
        }

        bool physicsEvents(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const SimRunner& runner = session.GetSimRunner();
            uint32_t limit = 0;
            if(!readLimit(context, "max_events", DefaultEventsListed, MaxEventsListed, limit))
            {
                return false;
            }
            double from = -std::numeric_limits<double>::infinity();
            double to = std::numeric_limits<double>::infinity();
            if(context.Find("from") != nullptr)
            {
                from = context.GetNumber("from");
                if(!std::isfinite(from))
                {
                    return context.FailParam("from", "must be a finite number");
                }
            }
            if(context.Find("to") != nullptr)
            {
                to = context.GetNumber("to");
                if(!std::isfinite(to))
                {
                    return context.FailParam("to", "must be a finite number");
                }
                if(to < from)
                {
                    return context.FailParam("to", "must not be before from");
                }
            }
            //the events of the run's current step, or the recorded ones of the session's results
            const bool ofStep = context.GetString("source", runner.GetState() != SimState::IDLE ? "step" : "recording") == "step";
            SelectedWorld selected;
            std::shared_ptr<SimRecording> results;
            std::span<const ContactEvent> events;
            std::span<const ContactLogCollider> colliders;
            double stepSize = 0.0;
            if(ofStep)
            {
                if(!requireRun(context) || !selectWorld(context, selected))
                {
                    return false;
                }
                events = selected.World->GetEvents();
                colliders = selected.Colliders;
                stepSize = runner.GetModel()->GetInfo().StepSize;
            }
            else
            {
                results = session.GetResults();
                if(results == nullptr)
                {
                    return context.FailCode(ErrorNoResults, "there are no results: run the simulation (sim.run) or load a results file (results.load)");
                }
                events = results->GetContactLog().GetEvents();
                colliders = results->GetContactLog().GetColliders();
                stepSize = results->GetInfo().StepSize;
            }
            Uuid entity;
            const bool byEntity = context.Find("entity") != nullptr;
            if(byEntity && !resolveColliderEntity(context, "entity", colliders, ofStep ? "the run" : "the recording", entity))
            {
                return false;
            }
            const bool byPhase = context.Find("phase") != nullptr;
            const std::string phase = context.GetString("phase");
            const double slack = std::isfinite(stepSize) && stepSize > 0.0 ? TimeSlack * stepSize : 0.0;
            uint32_t matching = 0;
            Json list = Json::array();
            for(const ContactEvent& event : events)
            {
                if(!(event.Time >= from - slack && event.Time <= to + slack) || (byPhase && phase != phaseName(event.Phase)) || (byEntity && !pairHasEntity(colliders, event.ColliderA, event.ColliderB, entity)))
                {
                    continue;
                }
                matching++;
                if(list.size() >= limit)
                {
                    continue;
                }
                Json item = Json::object();
                item["step"] = event.Step;
                item["time"] = numberOrNull(event.Time);
                item["phase"] = phaseName(event.Phase);
                writePair(colliders, event.ColliderA, event.ColliderB, item);
                item["position"] = vectorJson(event.Position);
                item["normal"] = vectorJson(event.Normal);
                item["depth"] = numberOrNull(event.Depth);
                item["approach_speed"] = numberOrNull(event.ApproachSpeed);
                item["max_depth"] = numberOrNull(event.MaxDepth);
                item["begin_step"] = event.BeginStep;
                item["begin_time"] = numberOrNull(event.BeginTime);
                list.push_back(std::move(item));
            }
            Json& result = context.Result();
            result["source"] = ofStep ? "step" : "recording";
            result["count"] = matching;
            result["truncated"] = matching > list.size();
            result["events"] = std::move(list);
            return true;
        }

        bool physicsRaycast(CommandContext& context)
        {
            Vec3 origin(0.0);
            Vec3 direction(0.0);
            SelectedWorld selected;
            QueryFilter filter;
            uint32_t maxHits = 1;
            if(!readVector(context, "origin", origin) || !readVector(context, "direction", direction) || !selectWorld(context, selected) || !readQueryFilter(context, selected, 1, filter, maxHits))
            {
                return false;
            }
            std::vector<RayHit> hits;
            bool truncated = false;
            std::string error;
            if(!selected.World->CastRay(origin, direction, context.GetNumber("max_distance"), filter, maxHits, hits, truncated, error))
            {
                return failQuery(context, error, nullptr);
            }
            Json list = Json::array();
            for(const RayHit& hit : hits)
            {
                Json item = Json::object();
                writeHitCollider(selected, hit.Collider, item);
                item["distance"] = numberOrNull(hit.Distance);
                item["position"] = vectorJson(hit.Position);
                item["normal"] = vectorJson(hit.Normal);
                list.push_back(std::move(item));
            }
            context.Result()["world"] = selected.Name();
            context.Result()["truncated"] = truncated;
            context.Result()["hits"] = std::move(list);
            return true;
        }

        bool physicsOverlap(CommandContext& context)
        {
            QueryShape shape;
            SelectedWorld selected;
            QueryFilter filter;
            uint32_t maxHits = 1;
            if(!readQueryShape(context, shape) || !selectWorld(context, selected) || !readQueryFilter(context, selected, MaxQueryHits, filter, maxHits))
            {
                return false;
            }
            std::vector<OverlapHit> hits;
            bool truncated = false;
            std::string error;
            if(!selected.World->Overlap(shape, filter, maxHits, hits, truncated, error))
            {
                return failQuery(context, error, &shape);
            }
            Json list = Json::array();
            for(const OverlapHit& hit : hits)
            {
                Json item = Json::object();
                writeHitCollider(selected, hit.Collider, item);
                item["depth"] = numberOrNull(hit.Depth);
                item["position"] = vectorJson(hit.Position);
                item["normal"] = vectorJson(hit.Normal);
                list.push_back(std::move(item));
            }
            context.Result()["world"] = selected.Name();
            context.Result()["truncated"] = truncated;
            context.Result()["hits"] = std::move(list);
            return true;
        }

        bool physicsSweep(CommandContext& context)
        {
            QueryShape shape;
            Vec3 direction(0.0);
            SelectedWorld selected;
            QueryFilter filter;
            uint32_t maxHits = 1;
            if(!readQueryShape(context, shape) || !readVector(context, "direction", direction) || !selectWorld(context, selected) || !readQueryFilter(context, selected, 1, filter, maxHits))
            {
                return false;
            }
            std::vector<SweepHit> hits;
            bool truncated = false;
            std::string error;
            if(!selected.World->Sweep(shape, direction, context.GetNumber("max_distance"), filter, maxHits, hits, truncated, error))
            {
                return failQuery(context, error, &shape);
            }
            Json list = Json::array();
            for(const SweepHit& hit : hits)
            {
                Json item = Json::object();
                writeHitCollider(selected, hit.Collider, item);
                item["distance"] = numberOrNull(hit.Distance);
                item["position"] = vectorJson(hit.Position);
                item["normal"] = vectorJson(hit.Normal);
                list.push_back(std::move(item));
            }
            context.Result()["world"] = selected.Name();
            context.Result()["truncated"] = truncated;
            context.Result()["hits"] = std::move(list);
            return true;
        }
    }

    std::unique_ptr<PhysicsWorld> buildDocumentWorld(EditorSession& session, std::vector<SceneIssue>& issues)
    {
        return PhysicsWorld::Create(session.GetScene(), &session.GetAssets(), PhysicsLimits(), issues);
    }

    Json sceneIssuesJson(const Scene& scene, std::span<const SceneIssue> issues, uint32_t& errors, uint32_t& warnings)
    {
        Json list = Json::array();
        errors = 0;
        warnings = 0;
        for(const SceneIssue& issue : issues)
        {
            const bool isError = issue.Severity == IssueSeverity::ERROR;
            (isError ? errors : warnings)++;
            const Entity found = issue.Entity.IsNil() ? NullEntity : scene.FindEntity(issue.Entity);
            Json item = Json::object();
            item["severity"] = isError ? "error" : "warning";
            item["entity"] = issue.Entity.IsNil() ? Json(nullptr) : Json(issue.Entity.ToString());
            item["component"] = issue.Component;
            item["field"] = issue.Field;
            item["message"] = issue.Message;
            item["name"] = found != NullEntity ? Json(scene.GetName(found)) : Json(nullptr);
            list.push_back(std::move(item));
        }
        return list;
    }

    void registerPhysicsCommands(CommandRegistry& registry)
    {
        const auto vector = [](std::string_view description)
        {
            return arraySchema(anySchema("Number."), description);
        };
        const auto inputVector = [](std::string_view description)
        {
            return arraySchema(numberSchema("Number."), description);
        };
        const Json worldName = enumSchema({"run", "document"}, "The world that answered: that of the current run, with the bodies where the simulation has them, or one built from the document for this request.");
        const Json layers = integerSchema("Only colliders whose layer has its bit set here: bit i (value 2^i) stands for layer i (default 65535: all).");
        const Json ignore = entitySchema("An entity whose collider is left out: its identifier, or its name if only one collider's entity in that world has it.");
        const Json queryShape = enumSchema({"sphere", "box", "capsule", "cylinder"}, "Kind of shape.");
        const Json querySize = inputVector("Size of the shape [x, y, z], as Collider.size: half extents of a box; radius in x of a sphere; radius in x and half height in y of a cylinder or capsule (axis Y).");
        const Json queryPosition = inputVector("World position of the shape's origin [x, y, z].");
        const Json queryRotation = inputVector("World orientation of the shape as a quaternion [w, x, y, z] (default: none); it need not be normalized.");
        const Json colliderA = integerSchema("Index of collider A in its world (physics.colliders); A is the one with the smaller index.");
        const Json entityA = anySchema("Identifier of A's entity.");
        const Json nameA = anySchema("Name of A's entity.");
        const Json colliderB = integerSchema("Index of collider B.");
        const Json entityB = anySchema("Identifier of B's entity.");
        const Json nameB = anySchema("Name of B's entity.");
        const Json hitEntity = anySchema("Identifier of the collider's entity.");
        const Json hitName = anySchema("Name of the collider's entity.");

        registry.Register({"physics.validate",
                           "Checks the colliders of the document as the collision world builds them. Errors: sizes and scales a shape cannot take, a convex hull or mesh whose mesh asset cannot be loaded or gives no shape, more colliders than the limit of 4096. Warnings: "
                           "what a shape lost on the way (a hull reduced to 256 vertices, triangles without area) and pairs that can meet but are never tested (mesh or plane against mesh or plane). sim.validate includes these issues, and sim.start "
                           "refuses a model with such an error.",
                           objectSchema({}),
                           objectSchema({{"valid", booleanSchema("True if the collision world can be built (warnings allowed).")},
                                         {"errors", integerSchema("Number of errors.")},
                                         {"warnings", integerSchema("Number of warnings.")},
                                         {"issues", arraySchema(objectSchema({{"severity", enumSchema({"error", "warning"}, "Kind of issue.")},
                                                                              {"entity", entityOrNullSchema("Identifier of the collider's entity, or null for the colliders as a whole.")},
                                                                              {"name", anySchema("Name of the entity, or null.")},
                                                                              {"component", stringSchema("Component name: Collider; may be empty.")},
                                                                              {"field", stringSchema("Field name; may be empty.")},
                                                                              {"message", stringSchema("What is wrong.")}}),
                                                                "The issues in scene order; at most 1000.")},
                                         {"colliders", integerSchema("Enabled colliders of the document.")},
                                         {"moving_bodies", anySchema("Bodies that move and carry a collider; null if the world cannot be built.")},
                                         {"static_colliders", anySchema("Colliders that do not move: under the ground body or under no body; null if the world cannot be built.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           physicsValidate});
        registry.Register({"physics.colliders",
                           "Lists the colliders of the collision world: of the current run if there is one, otherwise of a world built from the document. A run's colliders are where the current step has them. A collider's index is its place among the enabled colliders in scene "
                           "order; contacts, events and hits name colliders by it. A run without colliders, or started with physics off, has none.",
                           objectSchema({{"max_colliders", integerSchema("Most colliders listed (default 100, at most 4096)."), false}}),
                           objectSchema({{"world", worldName},
                                         {"count", integerSchema("Colliders of the world.")},
                                         {"moving_bodies", integerSchema("Bodies that move and carry a collider.")},
                                         {"static_colliders", integerSchema("Colliders that do not move.")},
                                         {"truncated", booleanSchema("True if the world has more colliders than are listed.")},
                                         {"colliders", arraySchema(objectSchema({{"index", integerSchema("Index of the collider.")},
                                                                                 {"entity", stringSchema("Identifier of its entity.")},
                                                                                 {"name", stringSchema("Name of its entity.")},
                                                                                 {"shape", stringSchema("Kind of shape, as Collider.shape.")},
                                                                                 {"body", anySchema("Identifier of the entity with the Body it moves with; null for a static collider.")},
                                                                                 {"body_name", anySchema("Name of that entity, or null.")},
                                                                                 {"layer", integerSchema("Collision layer, 0 to 15.")},
                                                                                 {"mask", integerSchema("The layers it collides with, bit i for layer i.")},
                                                                                 {"collide_connected", booleanSchema("Whether it is tested against shapes of a body that a joint connects with its own.")},
                                                                                 {"response", stringSchema("What a contact does, as Collider.response: none or penalty.")},
                                                                                 {"size", vector("Collider.size times the entity's world scale; for a convex hull and a mesh the half extents of the box around the geometry in the shape's axes.")},
                                                                                 {"elements", integerSchema("Vertices of a convex hull, triangles of a mesh, otherwise 0.")},
                                                                                 {"position", vector("World position of the shape's origin [x, y, z].")},
                                                                                 {"rotation", vector("World orientation of the shape as a quaternion [w, x, y, z].")},
                                                                                 {"bounds_min", anySchema("Lowest corner [x, y, z] of the box around the shape, world axes; null for a plane, which has none.")},
                                                                                 {"bounds_max", anySchema("Highest corner of that box; null for a plane.")}}),
                                                                   "The colliders by index.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"max_colliders": 10})"),
                           physicsColliders});
        registry.Register({"physics.contacts",
                           "Lists the pairs of colliders that touch at the current step of the run, ordered by their indices. A contact is an overlap found at a step: nothing is reported before two shapes touch, and nothing that happens between two steps. "
                           "Needs a run (sim.start).",
                           objectSchema({{"max_contacts", integerSchema("Most contacts listed (default 100, at most 4096)."), false}, {"entity", entitySchema("Only contacts of this entity's collider: its identifier, or its name if only one collider's entity in the run has it."), false}}),
                           objectSchema({{"step", integerSchema("The step of the run the contacts belong to.")},
                                         {"time", numberSchema("Its simulated time.")},
                                         {"count", integerSchema("Touching pairs that match.")},
                                         {"truncated", booleanSchema("True if more match than are listed.")},
                                         {"contacts", arraySchema(objectSchema({{"collider_a", colliderA},
                                                                                {"entity_a", entityA},
                                                                                {"name_a", nameA},
                                                                                {"collider_b", colliderB},
                                                                                {"entity_b", entityB},
                                                                                {"name_b", nameB},
                                                                                {"phase", enumSchema({"begin", "persist"}, "begin at the first step of the contact, persist afterwards.")},
                                                                                {"position", vector("World position of the deepest point, midway between the two surfaces.")},
                                                                                {"normal", vector("Unit normal there, from A to B.")},
                                                                                {"depth", anySchema("How far the shapes overlap there along the normal.")},
                                                                                {"approach_speed", anySchema("Velocity of A's body relative to B's at the point along the normal: above 0 while they close in.")},
                                                                                {"max_depth", anySchema("The deepest the pair has been since the contact began.")},
                                                                                {"begin_step", integerSchema("Step at which the contact began.")},
                                                                                {"begin_time", anySchema("Time at which it began.")},
                                                                                {"points", arraySchema(objectSchema({{"position", vector("World position of the point.")}, {"normal", vector("Unit normal, from A to B.")}, {"depth", anySchema("Depth at the point.")}}),
                                                                                                       "The points of the contact, at most 4, deepest first.")}}),
                                                                  "The contacts, ordered by (A, B).")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"entity": "slider"})"),
                           physicsContacts});
        registry.Register({"physics.events",
                           "Lists contact events: what happened at the current step of the run, or the begin and the end of every contact that the results hold. With source step: what happened to pairs of colliders at the current step of the run (begin, persist, end); needs a run. With source recording: the begin and end events the session's results hold - those of "
                           "the current or last run, every step looked at, or of a loaded results file - in the order of the steps; they name entities as the run knew them, so this works after sim.stop and without the model. A contact begins at the first "
                           "step at which two shapes overlap: never early, less than one step late.",
                           objectSchema({{"source", enumSchema({"step", "recording"}, "Where the events come from (default: step while there is a run, otherwise recording)."), false},
                                         {"from", numberSchema("Only events at or after this time; a time is matched to a step's within a thousandth of the step size."), false},
                                         {"to", numberSchema("Only events at or before this time."), false},
                                         {"entity", entitySchema("Only events of this entity's collider: its identifier, or its name if only one collider's entity of the run or the recording has it."), false},
                                         {"phase", enumSchema({"begin", "persist", "end"}, "Only events of this phase (a recording holds no persist events)."), false},
                                         {"max_events", integerSchema("Most events listed (default 100, at most 10000)."), false}}),
                           objectSchema({{"source", enumSchema({"step", "recording"}, "Where the events come from.")},
                                         {"count", integerSchema("Events that match.")},
                                         {"truncated", booleanSchema("True if more match than are listed: the first max_events are; from, to, entity and phase narrow the list.")},
                                         {"events", arraySchema(objectSchema({{"step", integerSchema("Step of the event.")},
                                                                              {"time", anySchema("Its simulated time.")},
                                                                              {"phase", enumSchema({"begin", "persist", "end"}, "What happened to the pair at that step.")},
                                                                              {"collider_a", colliderA},
                                                                              {"entity_a", entityA},
                                                                              {"name_a", nameA},
                                                                              {"collider_b", colliderB},
                                                                              {"entity_b", entityB},
                                                                              {"name_b", nameB},
                                                                              {"position", vector("World position of the step's deepest point; for end that of the last step at which the pair touched.")},
                                                                              {"normal", vector("Unit normal there, from A to B.")},
                                                                              {"depth", anySchema("Depth there.")},
                                                                              {"approach_speed", anySchema("Velocity of A's body relative to B's at the point along the normal: above 0 while they close in.")},
                                                                              {"max_depth", anySchema("The deepest so far in this contact; for end of the whole contact.")},
                                                                              {"begin_step", integerSchema("Step at which the contact began.")},
                                                                              {"begin_time", anySchema("Time at which it began.")}}),
                                                                "The events in the order of the steps, within a step ordered by (A, B).")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"source": "recording", "phase": "begin", "max_events": 10})"),
                           physicsEvents});
        registry.Register({"physics.raycast",
                           "Casts a ray into the collision world and returns the colliders it meets, each at its first point, nearest first. The world is the current run's, or without a run one built from the document. Static colliders are included. A ray that starts inside a convex "
                           "shape or below a plane hits it at distance 0; a mesh is hit from the front of its triangles only.",
                           objectSchema({{"origin", inputVector("Start of the ray [x, y, z], world coordinates.")},
                                         {"direction", inputVector("Direction of the ray [x, y, z]; any length but 0.")},
                                         {"max_distance", numberSchema("Length of the ray; greater than 0.")},
                                         {"max_hits", integerSchema("Most hits returned (default 1: the nearest; at most 256)."), false},
                                         {"layers", layers, false},
                                         {"ignore", ignore, false}}),
                           objectSchema({{"world", worldName},
                                         {"truncated", booleanSchema("True if the ray meets more colliders than were returned.")},
                                         {"hits", arraySchema(objectSchema({{"collider", integerSchema("Index of the collider.")},
                                                                            {"entity", hitEntity},
                                                                            {"name", hitName},
                                                                            {"distance", anySchema("Distance from the origin along the ray.")},
                                                                            {"position", vector("World position of the hit.")},
                                                                            {"normal", vector("Outward unit normal of the surface there; against the ray for a hit at distance 0.")}}),
                                                              "The hits, nearest first (equal distances: by collider index).")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"origin": [0.4, 1.0, 0.0], "direction": [0.0, -1.0, 0.0], "max_distance": 10.0})"),
                           physicsRaycast});
        registry.Register({"physics.overlap",
                           "Returns the colliders that a shape overlaps in the collision world. The world is the current run's, or without a run one built from the document. The shape is a sphere, box, capsule or cylinder placed anywhere; it is not part of the world. Static colliders are included.",
                           objectSchema({{"shape", queryShape}, {"size", querySize}, {"position", queryPosition}, {"rotation", queryRotation, false}, {"max_hits", integerSchema("Most hits returned (default and at most 256)."), false}, {"layers", layers, false}, {"ignore", ignore, false}}),
                           objectSchema({{"world", worldName},
                                         {"truncated", booleanSchema("True if the shape overlaps more colliders than were returned.")},
                                         {"hits", arraySchema(objectSchema({{"collider", integerSchema("Index of the collider.")},
                                                                            {"entity", hitEntity},
                                                                            {"name", hitName},
                                                                            {"depth", anySchema("How far the shape and the collider overlap at the deepest point.")},
                                                                            {"position", vector("World position of that point, midway between the two surfaces.")},
                                                                            {"normal", vector("Unit normal there, from the shape to the collider.")}}),
                                                              "The hits by collider index.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"shape": "sphere", "size": [0.05, 0.05, 0.05], "position": [0.4, 0.0, 0.0]})"),
                           physicsOverlap});
        registry.Register({"physics.sweep",
                           "Moves a shape along a line through the collision world, without turning it, and returns the colliders it touches, each at the first contact, nearest first. The world is the current run's, or without a run one built from the document. A collider the shape "
                           "overlaps at the start is hit at distance 0. Static colliders are included.",
                           objectSchema({{"shape", queryShape},
                                         {"size", querySize},
                                         {"position", inputVector("World position of the shape's origin at the start [x, y, z].")},
                                         {"rotation", queryRotation, false},
                                         {"direction", inputVector("Direction of the movement [x, y, z]; any length but 0.")},
                                         {"max_distance", numberSchema("Length of the movement; greater than 0.")},
                                         {"max_hits", integerSchema("Most hits returned (default 1: the nearest; at most 256)."), false},
                                         {"layers", layers, false},
                                         {"ignore", ignore, false}}),
                           objectSchema({{"world", worldName},
                                         {"truncated", booleanSchema("True if the shape touches more colliders than were returned.")},
                                         {"hits", arraySchema(objectSchema({{"collider", integerSchema("Index of the collider.")},
                                                                            {"entity", hitEntity},
                                                                            {"name", hitName},
                                                                            {"distance", anySchema("How far the shape's origin has moved at the first contact.")},
                                                                            {"position", vector("World position of the point of contact.")},
                                                                            {"normal", vector("Unit normal there, from the shape to the collider.")}}),
                                                              "The hits, nearest first (equal distances: by collider index).")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"shape": "sphere", "size": [0.02, 0.02, 0.02], "position": [0.4, 0.5, 0.0], "direction": [0.0, -1.0, 0.0], "max_distance": 2.0})"),
                           physicsSweep});
    }
}
