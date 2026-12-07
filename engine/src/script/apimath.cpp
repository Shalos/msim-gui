#include <cmath>

#include <glm/gtc/quaternion.hpp>

#include "binding.h"

// The math group of the script API: Vec3 and Quat. World convention (D16): right-handed, Y up; planar models live
// in the XY plane and rotate about Z. Quaternions are written w, x, y, z everywhere.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        bool runVec3New(ScriptCall& call)
        {
            call.ReturnVec3(Vec3(call.GetNumberOr(0, 0.0), call.GetNumberOr(1, 0.0), call.GetNumberOr(2, 0.0)));
            return true;
        }

        bool runVec3Length(ScriptCall& call)
        {
            call.ReturnNumber(glm::length(call.GetVec3(0)));
            return true;
        }

        bool runVec3Normalized(ScriptCall& call)
        {
            const Vec3 vector = call.GetVec3(0);
            const double length = glm::length(vector);
            if(!(length > 0.0) || !std::isfinite(length))
            {
                return call.Fail("Vec3:normalized: a vector of length {} has no direction", formatScriptNumber(length));
            }
            call.ReturnVec3(vector / length);
            return true;
        }

        bool runVec3Dot(ScriptCall& call)
        {
            call.ReturnNumber(glm::dot(call.GetVec3(0), call.GetVec3(1)));
            return true;
        }

        bool runVec3Cross(ScriptCall& call)
        {
            call.ReturnVec3(glm::cross(call.GetVec3(0), call.GetVec3(1)));
            return true;
        }

        bool runVec3Unpack(ScriptCall& call)
        {
            const Vec3 vector = call.GetVec3(0);
            call.ReturnNumber(vector.x);
            call.ReturnNumber(vector.y);
            call.ReturnNumber(vector.z);
            return true;
        }

        bool runVec3Add(ScriptCall& call)
        {
            call.ReturnVec3(call.GetVec3(0) + call.GetVec3(1));
            return true;
        }

        bool runVec3Sub(ScriptCall& call)
        {
            call.ReturnVec3(call.GetVec3(0) - call.GetVec3(1));
            return true;
        }

        bool runVec3Mul(ScriptCall& call)
        {
            const bool firstIsVector = call.GetType(0) == T::VEC3;
            const bool secondIsVector = call.GetType(1) == T::VEC3;
            if(firstIsVector == secondIsVector)
            {
                return call.Fail(firstIsVector ? "Vec3.__mul: a Vec3 times a Vec3 is not defined; use a:dot(b) or a:cross(b)" : "Vec3.__mul: one operand must be a Vec3");
            }
            call.ReturnVec3(firstIsVector ? call.GetVec3(0) * call.GetNumber(1) : call.GetVec3(1) * call.GetNumber(0));
            return true;
        }

        bool runVec3Div(ScriptCall& call)
        {
            call.ReturnVec3(call.GetVec3(0) / call.GetNumber(1));
            return true;
        }

        bool runVec3Unm(ScriptCall& call)
        {
            call.ReturnVec3(-call.GetVec3(0));
            return true;
        }

        bool runVec3Eq(ScriptCall& call)
        {
            call.ReturnBoolean(call.GetType(0) == T::VEC3 && call.GetType(1) == T::VEC3 && call.GetVec3(0) == call.GetVec3(1));
            return true;
        }

        bool runVec3ToString(ScriptCall& call)
        {
            call.ReturnString(formatScriptVec3(call.GetVec3(0)));
            return true;
        }

        bool runQuatNew(ScriptCall& call)
        {
            call.ReturnQuat(Quat(call.GetNumberOr(0, 1.0), call.GetNumberOr(1, 0.0), call.GetNumberOr(2, 0.0), call.GetNumberOr(3, 0.0)));
            return true;
        }

        bool runQuatFromAxisAngle(ScriptCall& call)
        {
            const Vec3 axis = call.GetVec3(0);
            const double length = glm::length(axis);
            if(!(length > 0.0) || !std::isfinite(length))
            {
                return call.Fail("quat.from_axis_angle: an axis of length {} has no direction", formatScriptNumber(length));
            }
            call.ReturnQuat(glm::angleAxis(call.GetNumber(1), axis / length));
            return true;
        }

        bool runQuatRotate(ScriptCall& call)
        {
            call.ReturnVec3(call.GetQuat(0) * call.GetVec3(1));
            return true;
        }

        bool runQuatInverse(ScriptCall& call)
        {
            const Quat rotation = call.GetQuat(0);
            const double squared = glm::dot(rotation, rotation);
            if(!(squared > 0.0) || !std::isfinite(squared))
            {
                return call.Fail("Quat:inverse: a quaternion of length {} has no inverse", formatScriptNumber(std::sqrt(squared)));
            }
            call.ReturnQuat(glm::conjugate(rotation) / squared);
            return true;
        }

        bool runQuatNormalized(ScriptCall& call)
        {
            const Quat rotation = call.GetQuat(0);
            const double length = glm::length(rotation);
            if(!(length > 0.0) || !std::isfinite(length))
            {
                return call.Fail("Quat:normalized: a quaternion of length {} cannot be normalized", formatScriptNumber(length));
            }
            call.ReturnQuat(rotation / length);
            return true;
        }

        bool runQuatToAxisAngle(ScriptCall& call)
        {
            const Quat given = call.GetQuat(0);
            const double length = glm::length(given);
            if(!(length > 0.0) || !std::isfinite(length))
            {
                return call.Fail("Quat:to_axis_angle: a quaternion of length {} is no rotation", formatScriptNumber(length));
            }
            const Quat rotation = given / length;
            const Vec3 imaginary(rotation.x, rotation.y, rotation.z);
            const double sine = glm::length(imaginary);
            // atan2 keeps its accuracy for small angles, where acos(w) loses half the digits
            const double angle = 2.0 * std::atan2(sine, rotation.w);
            // no rotation: every axis is right; Z is the axis planar models turn about
            call.ReturnVec3(sine > 0.0 ? imaginary / sine : Vec3(0.0, 0.0, 1.0));
            call.ReturnNumber(angle);
            return true;
        }

        bool runQuatUnpack(ScriptCall& call)
        {
            const Quat rotation = call.GetQuat(0);
            call.ReturnNumber(rotation.w);
            call.ReturnNumber(rotation.x);
            call.ReturnNumber(rotation.y);
            call.ReturnNumber(rotation.z);
            return true;
        }

        bool runQuatMul(ScriptCall& call)
        {
            if(call.GetType(0) != T::QUAT)
            {
                return call.Fail("Quat.__mul: the left operand must be a Quat (a Quat times a Quat, or a Quat times a Vec3)");
            }
            if(call.GetType(1) == T::VEC3)
            {
                call.ReturnVec3(call.GetQuat(0) * call.GetVec3(1));
            }
            else
            {
                call.ReturnQuat(call.GetQuat(0) * call.GetQuat(1));
            }
            return true;
        }

        bool runQuatEq(ScriptCall& call)
        {
            call.ReturnBoolean(call.GetType(0) == T::QUAT && call.GetType(1) == T::QUAT && call.GetQuat(0) == call.GetQuat(1));
            return true;
        }

        bool runQuatToString(ScriptCall& call)
        {
            call.ReturnString(formatScriptQuat(call.GetQuat(0)));
            return true;
        }

        bool runEntityEq(ScriptCall& call)
        {
            call.ReturnBoolean(call.GetType(0) == T::ENTITY && call.GetType(1) == T::ENTITY && call.GetEntity(0) == call.GetEntity(1));
            return true;
        }

        bool runEntityToString(ScriptCall& call)
        {
            call.ReturnString(formatScriptEntity(call.GetEntity(0)));
            return true;
        }

        constexpr uint32_t Number = static_cast<uint32_t>(T::NUMBER);
        constexpr uint32_t Vector = static_cast<uint32_t>(T::VEC3);
        constexpr uint32_t Rotation = static_cast<uint32_t>(T::QUAT);
        constexpr uint32_t Any = static_cast<uint32_t>(T::ANY);
    }

    void registerScriptMathApi(std::vector<ScriptApiFunction>& api)
    {
        api.push_back({.Name = "vec3.new",
                       .Doc = "A new vector. `vec3(x, y, z)` is the same call. The components are the fields `x`, `y`, `z`, which can be read and set.",
                       .Params = {{"x", Number, "default 0", true}, {"y", Number, "default 0", true}, {"z", Number, "default 0", true}},
                       .Returns = {{"vector", Vector, "the vector"}},
                       .Example = "local v = vec3.new(1, 2, 3)\nv.x = v.x + 1\nassert(v == vec3(2, 2, 3))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3New});
        api.push_back({.Name = "Vec3:length",
                       .Doc = "The Euclidean length.",
                       .Params = {{"self", Vector, "the vector"}},
                       .Returns = {{"length", Number, "the length"}},
                       .Example = "assert(vec3(3, 4, 0):length() == 5)",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Length});
        api.push_back({.Name = "Vec3:normalized",
                       .Doc = "The vector scaled to length 1. A vector of length zero (or one that is not finite) is an error.",
                       .Params = {{"self", Vector, "the vector"}},
                       .Returns = {{"unit", Vector, "the unit vector"}},
                       .Example = "local n = vec3(0, 0, 2):normalized()\nassert(n == vec3(0, 0, 1))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Normalized});
        api.push_back({.Name = "Vec3:dot",
                       .Doc = "The scalar product.",
                       .Params = {{"self", Vector, "the vector"}, {"other", Vector, "the other vector"}},
                       .Returns = {{"product", Number, "the scalar product"}},
                       .Example = "assert(vec3(1, 2, 3):dot(vec3(4, 5, 6)) == 32)",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Dot});
        api.push_back({.Name = "Vec3:cross",
                       .Doc = "The vector product, right-handed: X cross Y is Z.",
                       .Params = {{"self", Vector, "the vector"}, {"other", Vector, "the other vector"}},
                       .Returns = {{"product", Vector, "the vector product"}},
                       .Example = "assert(vec3(1, 0, 0):cross(vec3(0, 1, 0)) == vec3(0, 0, 1))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Cross});
        api.push_back({.Name = "Vec3:unpack",
                       .Doc = "The three components as three values.",
                       .Params = {{"self", Vector, "the vector"}},
                       .Returns = {{"x", Number, "x"}, {"y", Number, "y"}, {"z", Number, "z"}},
                       .Example = "local x, y, z = vec3(1, 2, 3):unpack()\nassert(x == 1 and y == 2 and z == 3)",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Unpack});
        api.push_back({.Name = "Vec3.__add",
                       .Doc = "`a + b`: the sum of two vectors.",
                       .Params = {{"a", Vector, "a vector"}, {"b", Vector, "a vector"}},
                       .Returns = {{"sum", Vector, "the sum"}},
                       .Example = "assert(vec3(1, 2, 3) + vec3(1, 1, 1) == vec3(2, 3, 4))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Add});
        api.push_back({.Name = "Vec3.__sub",
                       .Doc = "`a - b`: the difference of two vectors.",
                       .Params = {{"a", Vector, "a vector"}, {"b", Vector, "a vector"}},
                       .Returns = {{"difference", Vector, "the difference"}},
                       .Example = "assert(vec3(1, 2, 3) - vec3(1, 1, 1) == vec3(0, 1, 2))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Sub});
        api.push_back({.Name = "Vec3.__mul",
                       .Doc = "`v * s` and `s * v`: a vector scaled by a number. A vector times a vector is an error (use `dot` or `cross`).",
                       .Params = {{"a", Vector | T::NUMBER, "a vector or a number"}, {"b", Vector | T::NUMBER, "a number or a vector"}},
                       .Returns = {{"scaled", Vector, "the scaled vector"}},
                       .Example = "assert(vec3(1, 2, 3) * 2 == vec3(2, 4, 6))\nassert(2 * vec3(1, 2, 3) == vec3(2, 4, 6))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Mul});
        api.push_back({.Name = "Vec3.__div",
                       .Doc = "`v / s`: a vector divided by a number, component by component (a division by zero gives components that are not finite, as for numbers).",
                       .Params = {{"a", Vector, "a vector"}, {"b", Number, "a number"}},
                       .Returns = {{"scaled", Vector, "the scaled vector"}},
                       .Example = "assert(vec3(2, 4, 6) / 2 == vec3(1, 2, 3))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Div});
        api.push_back({.Name = "Vec3.__unm",
                       .Doc = "`-v`: the opposite vector.",
                       .Params = {{"a", Vector, "a vector"}},
                       .Returns = {{"opposite", Vector, "the opposite vector"}},
                       .Example = "assert(-vec3(1, -2, 3) == vec3(-1, 2, -3))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Unm});
        api.push_back({.Name = "Vec3.__eq",
                       .Doc = "`a == b`: true if both are vectors with exactly equal components. (Two vectors are different keys of a table even when they are equal.)",
                       .Params = {{"a", Any, "a value"}, {"b", Any, "a value"}},
                       .Returns = {{"equal", T::BOOLEAN, "whether they are equal"}},
                       .Example = "assert(vec3(1, 2, 3) == vec3(1, 2, 3))\nassert(vec3(1, 2, 3) ~= vec3(1, 2, 4))",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3Eq});
        api.push_back({.Name = "Vec3.__tostring",
                       .Doc = "`tostring(v)`: the text `Vec3(x, y, z)`, each number in the shortest form that reads back as the same number.",
                       .Params = {{"a", Vector, "a vector"}},
                       .Returns = {{"text", T::STRING, "the text"}},
                       .Example = "assert(tostring(vec3(1, 2.5, -3)) == \"Vec3(1.0, 2.5, -3.0)\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runVec3ToString});

        api.push_back({.Name = "quat.new",
                       .Doc = "A new quaternion from its components in the order w, x, y, z (as model files write rotations). Without arguments it is the identity. `quat(w, x, y, z)` is the same call. The components are the fields `w`, `x`, `y`, `z`. Only unit quaternions are rotations; nothing normalizes one behind the script's back.",
                       .Params = {{"w", Number, "default 1", true}, {"x", Number, "default 0", true}, {"y", Number, "default 0", true}, {"z", Number, "default 0", true}},
                       .Returns = {{"quaternion", Rotation, "the quaternion"}},
                       .Example = "local q = quat.new()\nassert(q.w == 1 and q.x == 0 and q.y == 0 and q.z == 0)\nassert(quat(0, 1, 0, 0).x == 1)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatNew});
        api.push_back({.Name = "quat.from_axis_angle",
                       .Doc = "The rotation by an angle (radians, right-handed) about an axis. The axis need not have length 1; an axis of length zero is an error.",
                       .Params = {{"axis", Vector, "the axis of rotation"}, {"angle", Number, "the angle in radians"}},
                       .Returns = {{"rotation", Rotation, "the unit quaternion"}},
                       .Example = "local q = quat.from_axis_angle(vec3(0, 0, 1), math.pi / 2)\nlocal v = q * vec3(1, 0, 0)\nassert(math.abs(v.x) < 1e-12 and math.abs(v.y - 1) < 1e-12)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatFromAxisAngle});
        api.push_back({.Name = "Quat:rotate",
                       .Doc = "The vector rotated by this quaternion (which must have length 1). `q * v` is the same.",
                       .Params = {{"self", Rotation, "the rotation"}, {"vector", Vector, "the vector to rotate"}},
                       .Returns = {{"rotated", Vector, "the rotated vector"}},
                       .Example = "local q = quat.from_axis_angle(vec3(0, 1, 0), math.pi)\nlocal v = q:rotate(vec3(1, 0, 0))\nassert(math.abs(v.x + 1) < 1e-12)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatRotate});
        api.push_back({.Name = "Quat:inverse",
                       .Doc = "The inverse: for a rotation, the rotation back. A quaternion of length zero is an error.",
                       .Params = {{"self", Rotation, "the quaternion"}},
                       .Returns = {{"inverse", Rotation, "the inverse"}},
                       .Example = "local q = quat.from_axis_angle(vec3(1, 0, 0), 0.5)\nlocal v = q:inverse() * (q * vec3(0, 1, 0))\nassert(math.abs(v.y - 1) < 1e-12)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatInverse});
        api.push_back({.Name = "Quat:normalized",
                       .Doc = "The quaternion scaled to length 1. A quaternion of length zero is an error.",
                       .Params = {{"self", Rotation, "the quaternion"}},
                       .Returns = {{"unit", Rotation, "the unit quaternion"}},
                       .Example = "local q = quat(2, 0, 0, 0):normalized()\nassert(q == quat(1, 0, 0, 0))",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatNormalized});
        api.push_back({.Name = "Quat:to_axis_angle",
                       .Doc = "Axis (length 1) and angle (radians, 0 ... 2 pi) of the rotation; the quaternion is normalized first. The identity gives the axis (0, 0, 1) and the angle 0.",
                       .Params = {{"self", Rotation, "the rotation"}},
                       .Returns = {{"axis", Vector, "the axis"}, {"angle", Number, "the angle in radians"}},
                       .Example = "local axis, angle = quat.from_axis_angle(vec3(0, 0, 2), 0.25):to_axis_angle()\nassert(axis == vec3(0, 0, 1) and math.abs(angle - 0.25) < 1e-12)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatToAxisAngle});
        api.push_back({.Name = "Quat:unpack",
                       .Doc = "The four components as four values, in the order w, x, y, z.",
                       .Params = {{"self", Rotation, "the quaternion"}},
                       .Returns = {{"w", Number, "w"}, {"x", Number, "x"}, {"y", Number, "y"}, {"z", Number, "z"}},
                       .Example = "local w, x, y, z = quat(1, 2, 3, 4):unpack()\nassert(w == 1 and x == 2 and y == 3 and z == 4)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatUnpack});
        api.push_back({.Name = "Quat.__mul",
                       .Doc = "`a * b`: the product of two quaternions (the rotation b followed by the rotation a), or `q * v`: the vector rotated by the unit quaternion.",
                       .Params = {{"a", Rotation, "a quaternion"}, {"b", Rotation | T::VEC3, "a quaternion or a vector"}},
                       .Returns = {{"product", Rotation | T::VEC3, "a quaternion, or the rotated vector"}},
                       .Example = "local quarter = quat.from_axis_angle(vec3(0, 0, 1), math.pi / 2)\nlocal half = quarter * quarter\nlocal v = half * vec3(1, 0, 0)\nassert(math.abs(v.x + 1) < 1e-12 and math.abs(v.y) < 1e-12)",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatMul});
        api.push_back({.Name = "Quat.__eq",
                       .Doc = "`a == b`: true if both are quaternions with exactly equal components (q and -q, the same rotation, are not equal).",
                       .Params = {{"a", Any, "a value"}, {"b", Any, "a value"}},
                       .Returns = {{"equal", T::BOOLEAN, "whether they are equal"}},
                       .Example = "assert(quat(1, 0, 0, 0) == quat.new())\nassert(quat(1, 0, 0, 0) ~= quat(-1, 0, 0, 0))",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatEq});
        api.push_back({.Name = "Quat.__tostring",
                       .Doc = "`tostring(q)`: the text `Quat(w, x, y, z)`.",
                       .Params = {{"a", Rotation, "a quaternion"}},
                       .Returns = {{"text", T::STRING, "the text"}},
                       .Example = "assert(tostring(quat.new()) == \"Quat(1.0, 0.0, 0.0, 0.0)\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runQuatToString});

        // The Entity type itself; its methods are registered with the scene functions.
        api.push_back({.Name = "Entity.__eq",
                       .Doc = "`a == b`: true if both are handles of the same entity. Two handles of one entity are equal, but they are different keys of a table: use `e:id()` as a key.",
                       .Params = {{"a", Any, "a value"}, {"b", Any, "a value"}},
                       .Returns = {{"equal", T::BOOLEAN, "whether they name the same entity"}},
                       .Example = "local a = scene.find(\"crank\")\nlocal b = scene.find(\"crank\")\nassert(a == b)",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityEq});
        api.push_back({.Name = "Entity.__tostring",
                       .Doc = "`tostring(e)`: the text `Entity(<identifier>)`.",
                       .Params = {{"a", T::ENTITY, "an entity"}},
                       .Returns = {{"text", T::STRING, "the text"}},
                       .Example = "local e = scene.find(\"crank\")\nassert(tostring(e):sub(1, 7) == \"Entity(\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runEntityToString});
    }
}
