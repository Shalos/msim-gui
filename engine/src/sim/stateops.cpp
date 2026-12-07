#include "stateops.h"

#include <cmath>
#include <unordered_map>
#include <utility>

#include <glm/gtc/quaternion.hpp>
#include <glm/matrix.hpp>

#include "modelplan.h"
#include "mse/sim/bindings.h"
#include "mse/sim/modelbuild.h"

namespace mse
{
    namespace
    {
        constexpr double MinQuatNormSquared = 1e-24;
        constexpr double UnitQuatTolerance = 1e-12;
        constexpr double MinInvertibleDet = 1e-18;
        constexpr double AssemblyTolerance = 1e-6;

        bool isFiniteVec3(const Vec3& v)
        {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        Quat preserveUnitQuat(const Quat& q)
        {
            const double normSq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if(!std::isfinite(normSq) || normSq < MinQuatNormSquared)
            {
                return Quat(1.0, 0.0, 0.0, 0.0);
            }
            if(std::fabs(normSq - 1.0) > UnitQuatTolerance)
            {
                const double invNorm = 1.0 / std::sqrt(normSq);
                return Quat(q.w * invNorm, q.x * invNorm, q.y * invNorm, q.z * invNorm);
            }
            return q;
        }
    }

    SimStateSnapshot captureStateFromScene(const Scene& scene, const Uuid& id, std::string name, std::string notes)
    {
        SimStateSnapshot snap;
        snap.Id = id;
        snap.Name = std::move(name);
        snap.Notes = std::move(notes);
        snap.Dimension = scene.GetSettings().Dimension;
        snap.Analysis = scene.GetSettings().Analysis;
        snap.Time = 0.0;
        snap.HasVelocities = (snap.Analysis == AnalysisType::DYNAMIC);

        const ModelPlan plan = planModel(scene);
        snap.Bodies.reserve(plan.Bodies.size());
        for(Entity entity : plan.Bodies)
        {
            const BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body == nullptr || body->Ground)
            {
                continue;
            }
            if(snap.Bodies.size() >= MaxStateBodies)
            {
                break;
            }
            const BodyPose pose = getBodyPose(scene, entity);
            BodyStateEntry entry;
            entry.EntityId = scene.GetId(entity);
            entry.Name = scene.GetName(entity);
            entry.Position = pose.Position;
            entry.Rotation = preserveUnitQuat(pose.Rotation);
            entry.Angle = snap.Dimension == ModelDimension::PLANAR ? pose.Angle : 0.0;
            if(snap.HasVelocities)
            {
                if(snap.Dimension == ModelDimension::PLANAR)
                {
                    entry.LinearVelocity = Vec3(body->LinearVelocity.x, body->LinearVelocity.y, 0.0);
                    entry.AngularVelocity = Vec3(0.0, 0.0, body->AngularVelocity.z);
                }
                else
                {
                    entry.LinearVelocity = body->LinearVelocity;
                    entry.AngularVelocity = body->AngularVelocity;
                }
            }
            snap.Bodies.push_back(std::move(entry));
        }
        return snap;
    }

    bool captureStateFromRecording(const Scene& scene, const SimRecording& recording, uint32_t sample, const Uuid& id, std::string name, std::string notes, SimStateSnapshot& out, std::string& error)
    {
        error.clear();
        if(sample >= recording.GetSampleCount())
        {
            error = "recording sample " + std::to_string(sample) + " is out of range (recording has " + std::to_string(recording.GetSampleCount()) + " samples)";
            return false;
        }
        const std::span<const double> frame = recording.GetFrame(sample);
        const SimModelInfo& info = recording.GetInfo();
        const SimFrameLayout& layout = recording.GetLayout();
        if(frame.size() < layout.Size)
        {
            error = "recording frame is incomplete";
            return false;
        }

        const double time = frame[layout.Time];
        if(!std::isfinite(time))
        {
            error = "recording sample has a non-finite time";
            return false;
        }

        SimStateSnapshot snap;
        snap.Id = id;
        snap.Name = std::move(name);
        snap.Notes = std::move(notes);
        snap.Dimension = info.Dimension;
        snap.Analysis = info.Analysis;
        snap.Time = time;
        snap.HasVelocities = true;

        bool allVelocitiesFinite = true;
        snap.Bodies.reserve(info.Bodies.size());
        for(uint32_t i = 0; i < info.Bodies.size(); ++i)
        {
            const SimBodyInfo& body = info.Bodies[i];
            if(body.Ground)
            {
                continue;
            }
            if(snap.Bodies.size() >= MaxStateBodies)
            {
                error = "recording has more than " + std::to_string(MaxStateBodies) + " non-ground bodies";
                return false;
            }
            const uint32_t qOff = layout.Position + i * layout.Positions;
            const uint32_t qdOff = layout.Velocity + i * layout.Velocities;
            if(qOff + layout.Positions > frame.size() || qdOff + layout.Velocities > frame.size())
            {
                error = "recording frame layout does not match its body count";
                return false;
            }

            BodyStateEntry entry;
            entry.EntityId = body.Id;
            entry.Name = body.Name;
            if(info.Dimension == ModelDimension::PLANAR)
            {
                const double x = frame[qOff + 0];
                const double y = frame[qOff + 1];
                const double phi = frame[qOff + 2];
                if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(phi))
                {
                    error = "recording sample has non-finite pose for body '" + body.Name + "'";
                    return false;
                }
                double z = 0.0;
                const Entity sceneEntity = scene.FindEntity(body.Id);
                if(sceneEntity != NullEntity)
                {
                    const double sceneZ = scene.GetWorldMatrix(sceneEntity)[3].z;
                    if(std::isfinite(sceneZ))
                    {
                        z = sceneZ;
                    }
                }
                entry.Position = Vec3(x, y, z);
                entry.Angle = phi;
                const double half = 0.5 * phi;
                entry.Rotation = Quat(std::cos(half), 0.0, 0.0, std::sin(half));

                const double vx = frame[qdOff + 0];
                const double vy = frame[qdOff + 1];
                const double wz = frame[qdOff + 2];
                if(std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz))
                {
                    entry.LinearVelocity = Vec3(vx, vy, 0.0);
                    entry.AngularVelocity = Vec3(0.0, 0.0, wz);
                }
                else
                {
                    allVelocitiesFinite = false;
                }
            }
            else
            {
                const double x = frame[qOff + 0];
                const double y = frame[qOff + 1];
                const double z = frame[qOff + 2];
                const double e0 = frame[qOff + 3];
                const double e1 = frame[qOff + 4];
                const double e2 = frame[qOff + 5];
                const double e3 = frame[qOff + 6];
                if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(e0) || !std::isfinite(e1) || !std::isfinite(e2) || !std::isfinite(e3))
                {
                    error = "recording sample has non-finite pose for body '" + body.Name + "'";
                    return false;
                }
                const double normSq = e0 * e0 + e1 * e1 + e2 * e2 + e3 * e3;
                if(!std::isfinite(normSq) || normSq < MinQuatNormSquared)
                {
                    error = "recording sample has degenerate quaternion for body '" + body.Name + "'";
                    return false;
                }
                entry.Position = Vec3(x, y, z);
                entry.Rotation = preserveUnitQuat(Quat(e0, e1, e2, e3));
                entry.Angle = 0.0;

                // Raw velocity vector in SimRecording stores body-local omega' directly (matching Body.AngularVelocity).
                const double vx = frame[qdOff + 0];
                const double vy = frame[qdOff + 1];
                const double vz = frame[qdOff + 2];
                const double wx = frame[qdOff + 3];
                const double wy = frame[qdOff + 4];
                const double wz = frame[qdOff + 5];
                if(std::isfinite(vx) && std::isfinite(vy) && std::isfinite(vz) && std::isfinite(wx) && std::isfinite(wy) && std::isfinite(wz))
                {
                    entry.LinearVelocity = Vec3(vx, vy, vz);
                    entry.AngularVelocity = Vec3(wx, wy, wz);
                }
                else
                {
                    allVelocitiesFinite = false;
                }
            }
            snap.Bodies.push_back(std::move(entry));
        }

        if(!allVelocitiesFinite)
        {
            snap.HasVelocities = false;
            for(BodyStateEntry& entry : snap.Bodies)
            {
                entry.LinearVelocity = Vec3(0.0);
                entry.AngularVelocity = Vec3(0.0);
            }
        }

        out = std::move(snap);
        return true;
    }

    bool applyStateToScene(Scene& scene, const SimStateSnapshot& state, bool applyVelocities, StateMatchReport* report, std::string& error)
    {
        error.clear();
        StateMatchReport localReport;
        localReport.SnapshotBodyCount = static_cast<uint32_t>(state.Bodies.size());

        const ModelDimension sceneDim = scene.GetSettings().Dimension;
        if(state.Dimension != sceneDim)
        {
            localReport.DimensionMismatch = true;
            if(report != nullptr)
            {
                *report = std::move(localReport);
            }
            error = "state snapshot dimension does not match the model dimension";
            return false;
        }

        std::unordered_map<Uuid, uint32_t> byId;
        std::unordered_map<std::string, uint32_t> nameCounts;
        std::unordered_map<std::string, uint32_t> byName;
        for(uint32_t i = 0; i < state.Bodies.size(); ++i)
        {
            const BodyStateEntry& entry = state.Bodies[i];
            if(!entry.EntityId.IsNil())
            {
                byId.emplace(entry.EntityId, i);
            }
            ++nameCounts[entry.Name];
        }
        for(uint32_t i = 0; i < state.Bodies.size(); ++i)
        {
            const BodyStateEntry& entry = state.Bodies[i];
            if(nameCounts[entry.Name] == 1)
            {
                byName.emplace(entry.Name, i);
            }
        }

        std::vector<uint8_t> snapshotUsed(state.Bodies.size(), 0);
        // planModel walks Scene::GetEntitiesInOrder() (depth-first: parents always before children).
        const ModelPlan plan = planModel(scene);
        for(Entity entity : plan.Bodies)
        {
            BodyComponent* body = scene.TryGet<BodyComponent>(entity);
            if(body == nullptr || body->Ground)
            {
                continue;
            }
            ++localReport.ModelBodyCount;

            uint32_t matchedIndex = ~0u;
            const Uuid entityId = scene.GetId(entity);
            if(const auto it = byId.find(entityId); it != byId.end())
            {
                matchedIndex = it->second;
                ++localReport.MatchedById;
            }
            else if(const auto itName = byName.find(scene.GetName(entity)); itName != byName.end())
            {
                matchedIndex = itName->second;
                ++localReport.MatchedByName;
            }
            else
            {
                localReport.MissingInSnapshot.push_back(scene.GetName(entity));
                continue;
            }

            snapshotUsed[matchedIndex] = 1;
            const BodyStateEntry& entry = state.Bodies[matchedIndex];
            if(!isFiniteVec3(entry.Position) || !std::isfinite(entry.Angle) || !std::isfinite(entry.Rotation.w) || !std::isfinite(entry.Rotation.x) || !std::isfinite(entry.Rotation.y) || !std::isfinite(entry.Rotation.z))
            {
                error = "state snapshot has non-finite pose for body '" + entry.Name + "'";
                if(report != nullptr)
                {
                    *report = std::move(localReport);
                }
                return false;
            }

            Vec3 worldPos = entry.Position;
            Quat worldRot = preserveUnitQuat(entry.Rotation);
            if(sceneDim == ModelDimension::PLANAR)
            {
                const double existingZ = scene.GetWorldMatrix(entity)[3].z;
                worldPos = Vec3(entry.Position.x, entry.Position.y, std::isfinite(existingZ) ? existingZ : 0.0);
                const double half = 0.5 * entry.Angle;
                worldRot = Quat(std::cos(half), 0.0, 0.0, std::sin(half));
            }

            TransformComponent& transform = *scene.TryGet<TransformComponent>(entity);
            const Entity parent = scene.GetParent(entity);
            if(parent == NullEntity)
            {
                transform.Position = worldPos;
                transform.Rotation = worldRot;
            }
            else
            {
                const Mat4 parentWorld = scene.GetWorldMatrix(parent);
                const double det = glm::determinant(parentWorld);
                if(!std::isfinite(det) || std::fabs(det) < MinInvertibleDet)
                {
                    error = "cannot apply state to child body '" + scene.GetName(entity) + "': parent transform is not invertible";
                    if(report != nullptr)
                    {
                        *report = std::move(localReport);
                    }
                    return false;
                }
                transform.Position = Vec3(glm::inverse(parentWorld) * Vec4(worldPos, 1.0));
                glm::dmat3 axes(parentWorld);
                for(uint32_t column = 0; column < 3; ++column)
                {
                    const double len = glm::length(axes[column]);
                    if(len > 0.0)
                    {
                        axes[column] /= len;
                    }
                }
                transform.Rotation = glm::normalize(glm::inverse(glm::quat_cast(axes)) * worldRot);
            }

            if(sceneDim == ModelDimension::PLANAR)
            {
                body->UseAngle = true;
                body->Angle = entry.Angle;
            }

            if(applyVelocities && state.HasVelocities)
            {
                if(!isFiniteVec3(entry.LinearVelocity) || !isFiniteVec3(entry.AngularVelocity))
                {
                    error = "state snapshot has non-finite velocity for body '" + entry.Name + "'";
                    if(report != nullptr)
                    {
                        *report = std::move(localReport);
                    }
                    return false;
                }
                if(sceneDim == ModelDimension::PLANAR)
                {
                    body->LinearVelocity = Vec3(entry.LinearVelocity.x, entry.LinearVelocity.y, 0.0);
                    body->AngularVelocity = Vec3(0.0, 0.0, entry.AngularVelocity.z);
                }
                else
                {
                    body->LinearVelocity = entry.LinearVelocity;
                    body->AngularVelocity = entry.AngularVelocity;
                }
            }
        }

        for(uint32_t i = 0; i < state.Bodies.size(); ++i)
        {
            if(snapshotUsed[i] == 0)
            {
                localReport.ExtraInSnapshot.push_back(state.Bodies[i].Name);
            }
        }
        if(report != nullptr)
        {
            *report = std::move(localReport);
        }
        return true;
    }

    bool prepareStartScene(Scene& scene, const std::optional<Uuid>& overrideState, StateMatchReport* report, std::string& error)
    {
        error.clear();
        applyBindings(scene);
        const Uuid effectiveId = overrideState.has_value() ? *overrideState : scene.GetStartState();
        if(effectiveId.IsNil())
        {
            return true;
        }
        const SimStateSnapshot* snapshot = scene.FindState(effectiveId);
        if(snapshot == nullptr)
        {
            error = "start state " + effectiveId.ToString() + " does not exist in the scene";
            return false;
        }
        const SimStateSnapshot snapshotCopy = *snapshot;
        const bool applyVelocities = (scene.GetSettings().Analysis == AnalysisType::DYNAMIC);
        return applyStateToScene(scene, snapshotCopy, applyVelocities, report, error);
    }

    StateAssemblyReport evaluateStateAssembly(const Scene& scene, const SimStateSnapshot& state)
    {
        StateAssemblyReport out;
        std::unique_ptr<Scene> copy = scene.Clone();
        applyBindings(*copy);
        const bool applyVelocities = (copy->GetSettings().Analysis == AnalysisType::DYNAMIC);
        std::string applyError;
        if(!applyStateToScene(*copy, state, applyVelocities, &out.Match, applyError))
        {
            out.Checked = false;
            out.Valid = false;
            out.Message = std::move(applyError);
            return out;
        }

        ModelReport buildReport;
        std::unique_ptr<SimModel> model = SimModel::Create(*copy, buildReport);
        out.Checked = true;
        if(model == nullptr)
        {
            out.Valid = false;
            for(const SceneIssue& issue : buildReport.Issues)
            {
                if(issue.Severity == IssueSeverity::ERROR)
                {
                    out.Message = issue.Message;
                    break;
                }
            }
            if(out.Message.empty())
            {
                out.Message = "model could not be built at this state";
            }
            return out;
        }

        out.Valid = buildReport.Valid;
        out.MaxConstraintError = buildReport.InitialConstraintError;
        out.MaxVelocityError = buildReport.InitialVelocityError;

        const SimFrameLayout& layout = model->GetLayout();
        const SimModelInfo& info = model->GetInfo();
        std::vector<double> frame(layout.Size, 0.0);
        if(model->WriteFrame(frame))
        {
            const uint32_t rowCount = info.GetRowCount();
            double worstErr = -1.0;
            uint32_t worstRow = 0;
            for(uint32_t row = 0; row < rowCount; ++row)
            {
                const double e = std::fabs(frame[layout.ConstraintError + row]);
                if(std::isfinite(e) && e > worstErr)
                {
                    worstErr = e;
                    worstRow = row;
                }
            }
            if(rowCount > 0 && worstErr > 0.0)
            {
                for(const SimConstraintInfo& constraint : info.Constraints)
                {
                    if(worstRow >= constraint.FirstRow && worstRow < constraint.FirstRow + constraint.RowCount)
                    {
                        out.WorstConstraint = constraint.Name;
                        break;
                    }
                }
            }
        }

        if(out.MaxConstraintError <= AssemblyTolerance && (!applyVelocities || out.MaxVelocityError <= AssemblyTolerance))
        {
            out.Message = "Assembled";
        }
        else if(out.MaxConstraintError > AssemblyTolerance)
        {
            out.Message = "Constraint violation at '" + (out.WorstConstraint.empty() ? std::string("constraint") : out.WorstConstraint) + "'";
        }
        else
        {
            out.Message = "Initial velocity constraint mismatch";
        }
        return out;
    }
}
