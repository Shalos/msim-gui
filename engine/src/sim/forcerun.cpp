#include "forcerun.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <unordered_map>

#include <glm/gtc/quaternion.hpp>

#include "mse/core/json.h"
#include "mse/scene/attachment.h"
#include "mse/scene/scene.h"
#include "mse/sim/modelbuild.h"

namespace mse
{
    namespace
    {
        constexpr double TwoPi = 2.0 * std::numbers::pi;
        constexpr double StiffnessStepLimit = 0.2;
        constexpr double DampingStepLimit = 0.1;

        bool isFiniteVec(const Vec3& v)
        {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        }

        Vec3 resolveLocalPoint(const Scene& scene, const Uuid& pointId, const Uuid& bodyId, const Vec3& typed)
        {
            if(pointId.IsNil())
            {
                return typed;
            }
            AttachedPoint resolved;
            if(resolveAttachmentPoint(scene, pointId, resolved) == AttachmentStatus::RESOLVED && scene.GetId(resolved.Body) == bodyId)
            {
                return resolved.P;
            }
            return typed;
        }

        double spatialTwistAngleWrapped(const Quat& qi, const Quat& qj, const Vec3& axisLocalI)
        {
            const Quat qRel = glm::normalize(glm::conjugate(qi) * qj);
            const double proj = qRel.x * axisLocalI.x + qRel.y * axisLocalI.y + qRel.z * axisLocalI.z;
            return std::remainder(2.0 * std::atan2(proj, qRel.w), TwoPi);
        }

        void addWarning(ModelReport& report, const Uuid& entity, const char* field, std::string message)
        {
            if(report.Issues.size() < MaxSceneIssues)
            {
                report.Issues.push_back({IssueSeverity::WARNING, entity, "Force", field, std::move(message)});
            }
        }

        void addError(ModelReport& report, const Uuid& entity, const char* field, std::string message)
        {
            report.Valid = false;
            if(report.Issues.size() < MaxSceneIssues)
            {
                report.Issues.push_back({IssueSeverity::ERROR, entity, "Force", field, std::move(message)});
            }
        }

        double minMovingMass(const SimModelInfo& info, uint32_t bodyI, uint32_t bodyJ)
        {
            double m = 0.0;
            const auto consider = [&](uint32_t idx)
            {
                if(idx != NoBody && idx < info.Bodies.size() && !info.Bodies[idx].Ground && info.Bodies[idx].Mass > 0.0)
                {
                    m = m > 0.0 ? std::min(m, info.Bodies[idx].Mass) : info.Bodies[idx].Mass;
                }
            };
            consider(bodyI);
            consider(bodyJ);
            return m;
        }

        double minMovingInertia(const SimModelInfo& info, uint32_t bodyI, uint32_t bodyJ, bool planar)
        {
            double inertia = 0.0;
            const auto consider = [&](uint32_t idx)
            {
                if(idx != NoBody && idx < info.Bodies.size() && !info.Bodies[idx].Ground)
                {
                    const Vec3& in = info.Bodies[idx].Inertia;
                    const double val = planar ? in.z : std::min({in.x, in.y, in.z});
                    if(val > 0.0)
                    {
                        inertia = inertia > 0.0 ? std::min(inertia, val) : val;
                    }
                }
            };
            consider(bodyI);
            consider(bodyJ);
            return inertia;
        }
    }

    bool ForceSystem::Prepare(const Scene& scene, const SimModelInfo& info, ModelReport& report, std::vector<SimForceInfo>& recordedForces, bool skipInvalid)
    {
        mPlanar = info.Dimension == ModelDimension::PLANAR;
        mForces.clear();
        mStates.clear();
        mWrenches.clear();
        mHadForce.clear();
        recordedForces.clear();

        if(info.Analysis != AnalysisType::DYNAMIC)
        {
            return true;
        }

        std::unordered_map<Uuid, uint32_t> bodyIndex;
        bodyIndex.reserve(info.Bodies.size());
        for(uint32_t i = 0; i < info.Bodies.size(); ++i)
        {
            bodyIndex.emplace(info.Bodies[i].Id, i);
        }

        std::vector<ExpressionParameter> parameters;
        parameters.reserve(info.Parameters.size());
        for(const SimParameterInfo& param : info.Parameters)
        {
            parameters.push_back({param.Name, param.Value});
        }

        const double h = info.StepSize;
        for(Entity entity : scene.GetEntitiesInOrder())
        {
            const ForceComponent* force = scene.TryGet<ForceComponent>(entity);
            if(force == nullptr || !force->Enabled || force->Type == ForceType::GRAVITY)
            {
                continue;
            }
            const Uuid id = scene.GetId(entity);
            if(mForces.size() >= MaxRecordedForces)
            {
                if(skipInvalid)
                {
                    break;
                }
                addError(report, id, "", "the scene has more than " + std::to_string(MaxRecordedForces) + " active Force elements");
                return false;
            }

            const auto itI = bodyIndex.find(force->BodyI);
            if(itI == bodyIndex.end())
            {
                if(skipInvalid)
                {
                    continue;
                }
                addError(report, id, "body_i", "force action body is not in the model");
                return false;
            }
            uint32_t idxJ = NoBody;
            if(!force->BodyJ.IsNil())
            {
                const auto itJ = bodyIndex.find(force->BodyJ);
                if(itJ == bodyIndex.end())
                {
                    if(skipInvalid)
                    {
                        continue;
                    }
                    addError(report, id, "body_j", "force reaction body is not in the model");
                    return false;
                }
                idxJ = itJ->second;
            }
            else if(force->Type == ForceType::TORSIONAL_SPRING_DAMPER || force->Type == ForceType::BUSHING)
            {
                if(skipInvalid)
                {
                    continue;
                }
                addError(report, id, "body_j", "this force type requires a reaction body");
                return false;
            }

            PreparedForce entry;
            entry.Entity = id;
            entry.Name = scene.GetName(entity);
            entry.Type = force->Type;
            entry.BodyI = itI->second;
            entry.BodyJ = idxJ;
            entry.Pi = resolveLocalPoint(scene, force->PointI, force->BodyI, force->Pi);
            entry.Pj = !force->BodyJ.IsNil() ? resolveLocalPoint(scene, force->PointJ, force->BodyJ, force->Pj) : force->Pj;
            if(mPlanar)
            {
                entry.Pi.z = 0.0;
                entry.Pj.z = 0.0;
            }
            entry.Frame = force->Frame;
            entry.Force = mPlanar ? Vec3(force->Force.x, force->Force.y, 0.0) : force->Force;
            entry.Torque = mPlanar ? Vec3(0.0, 0.0, force->Torque.z) : force->Torque;

            if(force->Type == ForceType::APPLIED_FORCE || force->Type == ForceType::APPLIED_TORQUE)
            {
                if(!force->Expression.empty() && force->Expression != "1")
                {
                    ExpressionError parseError;
                    std::optional<Expression> compiled = Expression::Parse(force->Expression, parameters, parseError);
                    if(!compiled.has_value())
                    {
                        if(skipInvalid)
                        {
                            continue;
                        }
                        addError(report, id, "expression", "force expression failed to compile: " + parseError.Message);
                        return false;
                    }
                    entry.ScalarExpression = std::move(compiled);
                }
            }

            if(force->Type == ForceType::TORSIONAL_SPRING_DAMPER)
            {
                if(mPlanar)
                {
                    entry.AxisI = Vec3(0.0, 0.0, 1.0);
                }
                else
                {
                    const double len = glm::length(force->AxisI);
                    if(!(len > 1e-12))
                    {
                        if(skipInvalid)
                        {
                            continue;
                        }
                        addError(report, id, "axis_i", "the action axis must not be zero");
                        return false;
                    }
                    entry.AxisI = force->AxisI / len;
                }
                entry.FreeAngle = force->FreeAngle;
                entry.Stiffness = force->Stiffness;
                entry.Damping = force->Damping;
                entry.ActuatorTorque = force->ActuatorTorque;

                const double minI = minMovingInertia(info, entry.BodyI, entry.BodyJ, mPlanar);
                if(minI > 0.0)
                {
                    if(entry.Stiffness > 0.0 && h * std::sqrt(entry.Stiffness / minI) > StiffnessStepLimit)
                    {
                        addWarning(report, id, "stiffness", "torsional stiffness is high for the step size (h * sqrt(k / I) > 0.2): lower stiffness or step size for stability");
                    }
                    if(entry.Damping > 0.0 && entry.Damping * h / minI > DampingStepLimit)
                    {
                        addWarning(report, id, "damping", "torsional damping is high for the step size (c * h / I > 0.1): lower damping or step size for stability");
                    }
                }
            }
            else if(force->Type == ForceType::BUSHING)
            {
                entry.TranslationalStiffness = mPlanar ? Vec3(force->TranslationalStiffness.x, force->TranslationalStiffness.y, 0.0) : force->TranslationalStiffness;
                entry.TranslationalDamping = mPlanar ? Vec3(force->TranslationalDamping.x, force->TranslationalDamping.y, 0.0) : force->TranslationalDamping;
                entry.RotationalStiffness = mPlanar ? Vec3(0.0, 0.0, force->RotationalStiffness.z) : force->RotationalStiffness;
                entry.RotationalDamping = mPlanar ? Vec3(0.0, 0.0, force->RotationalDamping.z) : force->RotationalDamping;

                const double minM = minMovingMass(info, entry.BodyI, entry.BodyJ);
                const double maxKt = std::max({entry.TranslationalStiffness.x, entry.TranslationalStiffness.y, entry.TranslationalStiffness.z});
                const double maxCt = std::max({entry.TranslationalDamping.x, entry.TranslationalDamping.y, entry.TranslationalDamping.z});
                if(minM > 0.0)
                {
                    if(maxKt > 0.0 && h * std::sqrt(maxKt / minM) > StiffnessStepLimit)
                    {
                        addWarning(report, id, "translational_stiffness", "bushing translational stiffness is high for the step size (h * sqrt(k / m) > 0.2)");
                    }
                    if(maxCt > 0.0 && maxCt * h / minM > DampingStepLimit)
                    {
                        addWarning(report, id, "translational_damping", "bushing translational damping is high for the step size (c * h / m > 0.1)");
                    }
                }
                const double minI = minMovingInertia(info, entry.BodyI, entry.BodyJ, mPlanar);
                const double maxKr = std::max({entry.RotationalStiffness.x, entry.RotationalStiffness.y, entry.RotationalStiffness.z});
                const double maxCr = std::max({entry.RotationalDamping.x, entry.RotationalDamping.y, entry.RotationalDamping.z});
                if(minI > 0.0)
                {
                    if(maxKr > 0.0 && h * std::sqrt(maxKr / minI) > StiffnessStepLimit)
                    {
                        addWarning(report, id, "rotational_stiffness", "bushing rotational stiffness is high for the step size (h * sqrt(k / I) > 0.2)");
                    }
                    if(maxCr > 0.0 && maxCr * h / minI > DampingStepLimit)
                    {
                        addWarning(report, id, "rotational_damping", "bushing rotational damping is high for the step size (c * h / I > 0.1)");
                    }
                }
            }
            else if(force->Type == ForceType::DRAG)
            {
                entry.FluidVelocity = mPlanar ? Vec3(force->FluidVelocity.x, force->FluidVelocity.y, 0.0) : force->FluidVelocity;
                entry.LinearDrag = force->LinearDrag;
                entry.QuadraticDrag = force->QuadraticDrag;
                entry.RotationalLinearDrag = force->RotationalLinearDrag;
                entry.RotationalQuadraticDrag = force->RotationalQuadraticDrag;

                const double minM = minMovingMass(info, entry.BodyI, NoBody);
                if(minM > 0.0 && entry.LinearDrag > 0.0 && entry.LinearDrag * h / minM > DampingStepLimit)
                {
                    addWarning(report, id, "linear_drag", "linear drag is high for the step size (c * h / m > 0.1)");
                }
                const double minI = minMovingInertia(info, entry.BodyI, NoBody, mPlanar);
                if(minI > 0.0 && entry.RotationalLinearDrag > 0.0 && entry.RotationalLinearDrag * h / minI > DampingStepLimit)
                {
                    addWarning(report, id, "rotational_linear_drag", "rotational linear drag is high for the step size (c * h / I > 0.1)");
                }
            }
            else if(force->Type == ForceType::FRICTION)
            {
                entry.Rotational = force->Rotational;
                if(mPlanar && entry.Rotational)
                {
                    entry.AxisI = Vec3(0.0, 0.0, 1.0);
                }
                else if(mPlanar)
                {
                    const double len = std::hypot(force->AxisI.x, force->AxisI.y);
                    if(!(len > 1e-12))
                    {
                        if(skipInvalid)
                        {
                            continue;
                        }
                        addError(report, id, "axis_i", "the planar sliding axis must have a non-zero x or y component");
                        return false;
                    }
                    entry.AxisI = Vec3(force->AxisI.x / len, force->AxisI.y / len, 0.0);
                }
                else
                {
                    const double len = glm::length(force->AxisI);
                    if(!(len > 1e-12))
                    {
                        if(skipInvalid)
                        {
                            continue;
                        }
                        addError(report, id, "axis_i", "the action axis must not be zero");
                        return false;
                    }
                    entry.AxisI = force->AxisI / len;
                }
                entry.CoulombForce = force->CoulombForce;
                entry.ViscousDamping = force->ViscousDamping;
                entry.TransitionSpeed = force->TransitionSpeed;

                if(entry.ViscousDamping > 0.0)
                {
                    const double eff = entry.Rotational ? minMovingInertia(info, entry.BodyI, entry.BodyJ, mPlanar) : minMovingMass(info, entry.BodyI, entry.BodyJ);
                    if(eff > 0.0 && entry.ViscousDamping * h / eff > DampingStepLimit)
                    {
                        addWarning(report, id, "viscous_damping", "viscous friction damping is high for the step size (c * h / m > 0.1)");
                    }
                }
            }

            SimForceInfo rec;
            rec.Entity = entry.Entity;
            rec.Name = entry.Name;
            rec.Type = entry.Type;
            rec.BodyI = entry.BodyI;
            rec.BodyJ = entry.BodyJ;
            recordedForces.push_back(std::move(rec));
            mForces.push_back(std::move(entry));
        }

        if(!mForces.empty())
        {
            mStates.assign(info.Bodies.size(), ForceBodyState());
            mWrenches.assign(info.Bodies.size(), ForceBodyWrench());
            mHadForce.assign(info.Bodies.size(), 0);
        }
        return true;
    }

    void ForceSystem::Reset(const SimModel& model)
    {
        std::fill(mHadForce.begin(), mHadForce.end(), static_cast<uint8_t>(0));
        for(PreparedForce& entry : mForces)
        {
            if(entry.Type == ForceType::TORSIONAL_SPRING_DAMPER && !mPlanar)
            {
                const Quat qi = model.GetBodyRotation(entry.BodyI);
                const Quat qj = model.GetBodyRotation(entry.BodyJ);
                entry.PrevWrappedAngle = spatialTwistAngleWrapped(qi, qj, entry.AxisI);
                entry.UnwrappedAngle = entry.PrevWrappedAngle;
            }
        }
    }

    bool ForceSystem::EvaluateForceElement(const PreparedForce& entry, double time, double stepSize, std::span<const ForceBodyState> states, double spatialTheta, std::vector<ForceBodyWrench>& wrenches, Vec3& recordedForce, Vec3& recordedTorque, std::string& error) const
    {
        recordedForce = Vec3(0.0);
        recordedTorque = Vec3(0.0);

        const auto addWrench = [&wrenches](uint32_t body, const Vec3& f, const Vec3& t)
        {
            if(body == NoBody || body == 0 || body >= wrenches.size())
            {
                return;
            }
            wrenches[body].Force += f;
            wrenches[body].Torque += t;
            wrenches[body].Touched = true;
        };

        const ForceBodyState& stateI = states[entry.BodyI];
        const Quat qi = stateI.Rotation;
        const Quat qj = entry.BodyJ != NoBody ? states[entry.BodyJ].Rotation : Quat(1.0, 0.0, 0.0, 0.0);

        switch(entry.Type)
        {
        case ForceType::APPLIED_FORCE:
        {
            const double scale = entry.ScalarExpression.has_value() ? entry.ScalarExpression->Evaluate(time).Value : 1.0;
            if(!std::isfinite(scale))
            {
                error = "force '" + entry.Name + "' expression evaluated to a non-finite value at t = " + formatDouble(time);
                return false;
            }
            Vec3 fw = scale * (entry.Frame == ForceFrame::LOCAL ? (qi * entry.Force) : entry.Force);
            Vec3 ri = qi * entry.Pi;
            if(mPlanar)
            {
                fw.z = 0.0;
                ri.z = 0.0;
            }
            Vec3 ti = glm::cross(ri, fw);
            if(mPlanar)
            {
                ti.x = 0.0;
                ti.y = 0.0;
            }
            addWrench(entry.BodyI, fw, ti);
            if(entry.BodyJ != NoBody)
            {
                Vec3 rj = qj * entry.Pj;
                if(mPlanar)
                {
                    rj.z = 0.0;
                }
                Vec3 tj = -glm::cross(rj, fw);
                if(mPlanar)
                {
                    tj.x = 0.0;
                    tj.y = 0.0;
                }
                addWrench(entry.BodyJ, -fw, tj);
            }
            recordedForce = fw;
            recordedTorque = ti;
            break;
        }
        case ForceType::APPLIED_TORQUE:
        {
            const double scale = entry.ScalarExpression.has_value() ? entry.ScalarExpression->Evaluate(time).Value : 1.0;
            if(!std::isfinite(scale))
            {
                error = "force '" + entry.Name + "' expression evaluated to a non-finite value at t = " + formatDouble(time);
                return false;
            }
            Vec3 tw = scale * (entry.Frame == ForceFrame::LOCAL ? (qi * entry.Torque) : entry.Torque);
            if(mPlanar)
            {
                tw.x = 0.0;
                tw.y = 0.0;
            }
            addWrench(entry.BodyI, Vec3(0.0), tw);
            if(entry.BodyJ != NoBody)
            {
                addWrench(entry.BodyJ, Vec3(0.0), -tw);
            }
            recordedTorque = tw;
            break;
        }
        case ForceType::TORSIONAL_SPRING_DAMPER:
        {
            const ForceBodyState& stateJ = states[entry.BodyJ];
            const Vec3 axisW = mPlanar ? Vec3(0.0, 0.0, 1.0) : glm::normalize(qi * entry.AxisI);
            const double theta = mPlanar ? (stateJ.Angle - stateI.Angle) : spatialTheta;
            const Vec3 wi = stateI.AngularVelocity;
            const Vec3 wj = stateJ.AngularVelocity;
            const double omega = glm::dot(wj - wi, axisW);
            const double thetaPred = theta + 0.5 * stepSize * omega;
            const double tau = entry.Stiffness * (entry.FreeAngle - thetaPred) - entry.Damping * omega + entry.ActuatorTorque;
            Vec3 tw = tau * axisW;
            if(mPlanar)
            {
                tw.x = 0.0;
                tw.y = 0.0;
            }
            addWrench(entry.BodyJ, Vec3(0.0), tw);
            addWrench(entry.BodyI, Vec3(0.0), -tw);
            recordedTorque = tw;
            break;
        }
        case ForceType::BUSHING:
        {
            const ForceBodyState& stateJ = states[entry.BodyJ];
            Vec3 piBody = stateI.Position;
            Vec3 pjBody = stateJ.Position;
            Vec3 ri = qi * entry.Pi;
            Vec3 rj = qj * entry.Pj;
            if(mPlanar)
            {
                piBody.z = 0.0;
                pjBody.z = 0.0;
                ri.z = 0.0;
                rj.z = 0.0;
            }
            const Vec3 xi = piBody + ri;
            const Vec3 xj = pjBody + rj;
            const Vec3 vi = stateI.LinearVelocity;
            const Vec3 vj = stateJ.LinearVelocity;
            const Vec3 wi = stateI.AngularVelocity;
            const Vec3 wj = stateJ.AngularVelocity;
            const Vec3 viPt = vi + glm::cross(wi, ri);
            const Vec3 vjPt = vj + glm::cross(wj, rj);

            const Quat qiInv = glm::conjugate(qi);
            const Vec3 dpLocal = qiInv * (xj - xi);
            const Vec3 dvLocal = qiInv * (vjPt - viPt);

            Quat qRel = glm::normalize(qiInv * qj);
            if(qRel.w < 0.0)
            {
                qRel = -qRel;
            }
            const Vec3 qv(qRel.x, qRel.y, qRel.z);
            const double sinHalf = glm::length(qv);
            const Vec3 dThetaLocal = sinHalf > 1e-12 ? (2.0 * std::atan2(sinHalf, qRel.w) / sinHalf) * qv : 2.0 * qv;
            const Vec3 dwLocal = qiInv * (wj - wi);

            const Vec3 dpPred = dpLocal + 0.5 * stepSize * dvLocal;
            const Vec3 dThetaPred = dThetaLocal + 0.5 * stepSize * dwLocal;

            Vec3 fl = -entry.TranslationalStiffness * dpPred - entry.TranslationalDamping * dvLocal;
            Vec3 tl = -entry.RotationalStiffness * dThetaPred - entry.RotationalDamping * dwLocal;
            if(mPlanar)
            {
                fl.z = 0.0;
                tl.x = 0.0;
                tl.y = 0.0;
            }
            Vec3 fw = qi * fl;
            Vec3 tw = qi * tl;
            if(mPlanar)
            {
                fw.z = 0.0;
                tw.x = 0.0;
                tw.y = 0.0;
            }
            Vec3 tj = tw + glm::cross(rj, fw);
            Vec3 ti = -tw - glm::cross(ri, fw);
            if(mPlanar)
            {
                tj.x = 0.0;
                tj.y = 0.0;
                ti.x = 0.0;
                ti.y = 0.0;
            }
            addWrench(entry.BodyJ, fw, tj);
            addWrench(entry.BodyI, -fw, ti);
            recordedForce = fw;
            recordedTorque = tw;
            break;
        }
        case ForceType::DRAG:
        {
            Vec3 ri = qi * entry.Pi;
            if(mPlanar)
            {
                ri.z = 0.0;
            }
            const Vec3 vi = stateI.LinearVelocity;
            const Vec3 wi = stateI.AngularVelocity;
            Vec3 vRel = (vi + glm::cross(wi, ri)) - entry.FluidVelocity;
            if(mPlanar)
            {
                vRel.z = 0.0;
            }
            const double speed = glm::length(vRel);
            Vec3 fd = -(entry.LinearDrag + entry.QuadraticDrag * speed) * vRel;
            const double wSpeed = glm::length(wi);
            Vec3 td = glm::cross(ri, fd) - (entry.RotationalLinearDrag + entry.RotationalQuadraticDrag * wSpeed) * wi;
            if(mPlanar)
            {
                fd.z = 0.0;
                td.x = 0.0;
                td.y = 0.0;
            }
            addWrench(entry.BodyI, fd, td);
            recordedForce = fd;
            recordedTorque = td;
            break;
        }
        case ForceType::FRICTION:
        {
            Vec3 axisW = mPlanar && entry.Rotational ? Vec3(0.0, 0.0, 1.0) : glm::normalize(qi * entry.AxisI);
            if(mPlanar && !entry.Rotational)
            {
                axisW.z = 0.0;
                const double len = std::hypot(axisW.x, axisW.y);
                if(len > 1e-12)
                {
                    axisW.x /= len;
                    axisW.y /= len;
                }
            }
            if(entry.Rotational)
            {
                const Vec3 wi = stateI.AngularVelocity;
                const Vec3 wj = entry.BodyJ != NoBody ? states[entry.BodyJ].AngularVelocity : Vec3(0.0);
                const double v = glm::dot(wi - wj, axisW);
                const double tauF = -(entry.CoulombForce * std::tanh(v / entry.TransitionSpeed) + entry.ViscousDamping * v);
                Vec3 tw = tauF * axisW;
                if(mPlanar)
                {
                    tw.x = 0.0;
                    tw.y = 0.0;
                }
                addWrench(entry.BodyI, Vec3(0.0), tw);
                if(entry.BodyJ != NoBody)
                {
                    addWrench(entry.BodyJ, Vec3(0.0), -tw);
                }
                recordedTorque = tw;
            }
            else
            {
                const Vec3 vi = stateI.LinearVelocity;
                const Vec3 vj = entry.BodyJ != NoBody ? states[entry.BodyJ].LinearVelocity : Vec3(0.0);
                const double v = glm::dot(vi - vj, axisW);
                const double fF = -(entry.CoulombForce * std::tanh(v / entry.TransitionSpeed) + entry.ViscousDamping * v);
                Vec3 fw = fF * axisW;
                if(mPlanar)
                {
                    fw.z = 0.0;
                }
                addWrench(entry.BodyI, fw, Vec3(0.0));
                if(entry.BodyJ != NoBody)
                {
                    addWrench(entry.BodyJ, -fw, Vec3(0.0));
                }
                recordedForce = fw;
            }
            break;
        }
        case ForceType::GRAVITY:
            break;
        }

        if(!isFiniteVec(recordedForce) || !isFiniteVec(recordedTorque))
        {
            error = "force '" + entry.Name + "' evaluated to a non-finite wrench at t = " + formatDouble(time);
            return false;
        }
        return true;
    }

    bool ForceSystem::EvaluateInitialWrenches(double stepSize, std::span<const ForceBodyState> states, std::vector<ForceBodyWrench>& outWrenches, std::string& error) const
    {
        outWrenches.assign(states.size(), ForceBodyWrench());
        if(mForces.empty())
        {
            return true;
        }
        for(const PreparedForce& entry : mForces)
        {
            double spatialTheta = 0.0;
            if(entry.Type == ForceType::TORSIONAL_SPRING_DAMPER && !mPlanar)
            {
                spatialTheta = spatialTwistAngleWrapped(states[entry.BodyI].Rotation, states[entry.BodyJ].Rotation, entry.AxisI);
            }
            Vec3 recF(0.0);
            Vec3 recT(0.0);
            if(!EvaluateForceElement(entry, 0.0, stepSize, states, spatialTheta, outWrenches, recF, recT, error))
            {
                return false;
            }
        }
        return true;
    }

    bool ForceSystem::Evaluate(double time, double stepSize, SimModel& model, std::span<double> frame, const SimFrameLayout& layout, std::string& error)
    {
        if(mForces.empty())
        {
            return true;
        }
        const std::span<const double> q = model.GetPositions();
        for(uint32_t body = 0; body < mStates.size(); ++body)
        {
            ForceBodyState& st = mStates[body];
            st.Position = model.GetBodyPosition(body);
            st.Rotation = model.GetBodyRotation(body);
            st.Angle = mPlanar ? q[body * 3u + 2u] : 0.0;
            st.LinearVelocity = model.GetBodyLinearVelocity(body);
            st.AngularVelocity = model.GetBodyAngularVelocity(body);
        }
        for(ForceBodyWrench& acc : mWrenches)
        {
            acc.Force = Vec3(0.0);
            acc.Torque = Vec3(0.0);
            acc.Touched = false;
        }

        for(uint32_t index = 0; index < mForces.size(); ++index)
        {
            PreparedForce& entry = mForces[index];
            double spatialTheta = 0.0;
            if(entry.Type == ForceType::TORSIONAL_SPRING_DAMPER && !mPlanar)
            {
                const double wrapped = spatialTwistAngleWrapped(mStates[entry.BodyI].Rotation, mStates[entry.BodyJ].Rotation, entry.AxisI);
                const double dTheta = std::remainder(wrapped - entry.PrevWrappedAngle, TwoPi);
                entry.UnwrappedAngle += dTheta;
                entry.PrevWrappedAngle = wrapped;
                spatialTheta = entry.UnwrappedAngle;
            }
            Vec3 recordedForce(0.0);
            Vec3 recordedTorque(0.0);
            if(!EvaluateForceElement(entry, time, stepSize, mStates, spatialTheta, mWrenches, recordedForce, recordedTorque, error))
            {
                return false;
            }
            const uint32_t offset = layout.Forces + index * 6u;
            if(offset + 6u <= frame.size())
            {
                frame[offset + 0u] = recordedForce.x;
                frame[offset + 1u] = recordedForce.y;
                frame[offset + 2u] = recordedForce.z;
                frame[offset + 3u] = recordedTorque.x;
                frame[offset + 4u] = recordedTorque.y;
                frame[offset + 5u] = recordedTorque.z;
            }
        }

        for(uint32_t body = 1; body < mWrenches.size(); ++body)
        {
            const ForceBodyWrench& acc = mWrenches[body];
            if(acc.Touched)
            {
                if(!model.SetElementForce(body, acc.Force, acc.Torque))
                {
                    error = "element force on body '" + model.GetInfo().Bodies[body].Name + "' is not finite at t = " + formatDouble(time);
                    return false;
                }
                mHadForce[body] = 1;
            }
            else if(mHadForce[body] != 0)
            {
                model.ClearElementForce(body);
                mHadForce[body] = 0;
            }
        }
        return true;
    }

    uint32_t ForceSystem::GetForceCount() const
    {
        return static_cast<uint32_t>(mForces.size());
    }
}
