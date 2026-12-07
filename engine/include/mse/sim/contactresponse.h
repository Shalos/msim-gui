#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"
#include "mse/sim/recording.h"

// The penalty response: the force a run applies between two colliders that overlap, when both say
// Collider.response = penalty (a collider with response none is a sensor: it reports events and feels nothing).
// Dynamic models only; a kinematic model's motion is prescribed, and no force is applied in it.
//
// The law. A contact has up to four points, and every point is a spring and a damper of its own. With the pair's
// stiffness k and damping c (the two colliders' values in series), a point of depth d whose depth grows at the rate
// v (the velocity of collider A's body minus that of B's at the point, along the normal from A to B) gives the force
//     F = max(0, k (d + PenaltyPrediction h v) + c v)
// on B's body along the normal and the opposite on A's, each with its moment about the body's origin. h is the
// step size. The force never pulls. There is no friction: the force is along the normal.
//
// Why every point has the whole stiffness. A ball has one point; a box on a plane has one at a corner, two along
// an edge and four on a face, so a box lying on a face is held four times as stiffly as on a corner (it rests at
// the depth m g / (4 k)). Sharing k out among the points of a contact instead makes the force jump whenever a
// point comes or goes (a corner at depth d carries k d; when the edge's second corner touches, the same depth
// carries half), and a force that jumps with the configuration is no spring: cubes dropped at random orientations
// then gain energy at any step size - up to 3 times what they started with, measured when the law was chosen
// (penalty_test, boxEnergy, measures the law as it is). With a spring per point the force is continuous: a point
// that comes into contact starts at depth 0.
//
// Why the prediction. The run finds the contacts after a step and msim-core holds the force constant over the next
// one, so the spring is not evaluated where the bodies are but where they were. A linear spring held this way gains
// energy with every step (the area it covers in the plane of depth and rate grows by the factor 1 + (w h)^2 / 2 per
// step, w = sqrt(k / m)). Evaluating it at the depth predicted for the middle of the step (a prediction of 1/2)
// keeps that area exactly, and anything beyond 1/2 loses energy: by about exp(-(2 p - 1) pi w h / 2) per bounce for
// a prediction p. Some loss is needed, because the step in which a contact begins is flown without any force, and
// that returns up to (w h)^2 of the energy per bounce, depending on where in the step the shapes met.
//
// What was measured (penalty_test prints it; "rate" is sqrt(k / m) h with the body's mass m):
//   - a ball on a plane never gains height for rates up to 0.5 with the prediction 0.85 (the smallest prediction
//     for which that holds is 0.57 at rate 0.2 and 0.73 at rate 0.5; with 0 or 1/2 it gains at every rate);
//   - a box meets its contacts with less than its mass (a quarter at the corner of a cube) and, on a face, four
//     springs: its contact frequencies are 2 to 3.5 times sqrt(k / m). Cubes, plates five times as wide as thick
//     and boxes three times as tall as wide, dropped at random orientations, never gain energy at rates up to 0.25
//     with the prediction 0.85 (0.75 holds to 0.2 only for the plate and the tall box, 1 to 0.3);
//   - with damping, the same holds for c h / m up to 0.1 (a plate gains at 0.15); a ball alone takes 1.
// So the limits below, which a run warns about, are rate 0.2 and c h / m 0.1. The price of the prediction is that
// a bounce is not elastic even with damping 0: a ball loses at least 2 % of its energy per bounce at rate 0.02,
// 9 % at 0.1 and 14 % at 0.2 (more, depending on where in a step the contact began). A stiffer contact needs a
// smaller step.
//
// What a recording shows of a contact force: it is part of the body's applied_force (a spatial body's moment in
// body coordinates, as msim-core reports it) and of the accelerations, from the frame of the step at which it was
// set (it acts from that step to the next). The energy signals of mse/analysis/signals.h know nothing of it.
namespace mse
{
    // How far ahead the spring looks, in steps: see above. The smallest of 0.75, 0.85 and 1 for which neither a
    // ball nor a box of the three proportions tried gains energy at a quarter above MaxPenaltyStiffnessRate.
    inline constexpr double PenaltyPrediction = 0.85;
    // sqrt(Collider.stiffness / mass of the collider's body) times the step size above which a run warns.
    inline constexpr double MaxPenaltyStiffnessRate = 0.2;
    // Collider.damping times the step size over the mass of the collider's body above which a run warns.
    inline constexpr double MaxPenaltyDampingRate = 0.1;

    // Two stiffnesses, or two dampings, in series: a b / (a + b); 0 if either is 0 (or not above 0).
    double combineInSeries(double first, double second);

    // The force of one point of a contact along the normal, never below 0: max(0, stiffness (depth + prediction
    // stepSize rate) + damping rate), with the pair's stiffness and damping.
    double computePenaltyForce(double stiffness, double damping, double depth, double rate, double stepSize, double prediction = PenaltyPrediction);

    // What a run needs to know of one collider to apply the response.
    struct PenaltyCollider
    {
        // Index of the collider's body in the model (SimModelInfo::Bodies), or NoBody: a static collider, which
        // receives no force.
        uint32_t Body = NoBody;
        // Collider.response is penalty.
        bool Responds = false;
        double Stiffness = 0.0;
        double Damping = 0.0;
    };

    // A force and a moment about the body's origin, world frame.
    struct BodyWrench
    {
        Vec3 Force = Vec3(0.0);
        Vec3 Torque = Vec3(0.0);
        // A contact has added to it since it was last cleared.
        bool Touched = false;
    };

    // The moving bodies of a world by their index in the model (SimModelInfo::Bodies), found by the bodies'
    // identifiers. Returns false if one of them is no body of the model.
    bool mapPhysicsBodies(const PhysicsWorld& world, const SimModelInfo& info, std::vector<uint32_t>& modelBodies);

    // The colliders of a world as the response sees them: each collider's body in the model and its Collider
    // component's response, stiffness and damping in `scene`, which must be the scene the world was built from.
    void collectPenaltyColliders(const Scene& scene, const PhysicsWorld& world, std::span<const uint32_t> modelBodies, std::vector<PenaltyCollider>& colliders);

    // Adds the forces of one contact to the wrenches of the two bodies (indexed like SimModelInfo::Bodies). A pair
    // of which one collider does not respond, or whose stiffness and damping in series are both 0, adds nothing
    // and returns false. `positions`, `linear` and `angular` are the bodies' origins and velocities in the world
    // frame, by model body index. Allocates nothing.
    bool addPenaltyForces(const Contact& contact, std::span<const PenaltyCollider> colliders, std::span<const Vec3> positions, std::span<const Vec3> linear, std::span<const Vec3> angular, double stepSize, std::span<BodyWrench> wrenches);

    // What a run says at its start about the colliders with a penalty response, as warnings on the entity, the
    // component "Collider" and the field: a stiffness above MaxPenaltyStiffnessRate for the mass of its body and
    // the step size (field "stiffness", with the largest stiffness that is not), a damping above
    // MaxPenaltyDampingRate (field "damping"), and a response without stiffness and damping (field "stiffness":
    // it gives no force). A static collider has no mass to compare with and is not checked. Nothing is said in a
    // kinematic model (the scene's validation refuses a penalty response there). `colliders` are
    // collectPenaltyColliders'. The list stays within MaxSceneIssues.
    void checkPenaltyResponse(const PhysicsWorld& world, const SimModelInfo& info, std::span<const PenaltyCollider> colliders, std::vector<SceneIssue>& issues);
}
