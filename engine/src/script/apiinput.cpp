#include <string>

#include "mse/core/input.h"
#include "mse/core/keycodes.h"

#include "binding.h"

// The input group of the script API: keyboard and mouse as the frame that is being drawn sees them. Without a
// source of input (a headless run, ScriptEnvironment::Keys == nullptr) nothing is down and every position is 0.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        constexpr uint8_t InRuns = ScriptInRun | ScriptInRuntime;

        // The key of the name argument 0. False after Fail.
        bool readKey(ScriptCall& call, KeyCode& key)
        {
            const std::string_view name = call.GetString(0);
            if(findKeyCode(name, key))
            {
                return true;
            }
            return call.Fail("{}: there is no key '{}' (keys are \"a\" ... \"z\", \"0\" ... \"9\" and names such as \"space\", \"enter\", \"left\", \"f1\", \"left_shift\")", call.GetFunction().Name, name.substr(0, 64));
        }

        bool runInputKeyDown(ScriptCall& call)
        {
            KeyCode key = KeyCode::UNKNOWN;
            if(!readKey(call, key))
            {
                return false;
            }
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnBoolean(input != nullptr && input->IsKeyDown(key));
            return true;
        }

        bool runInputKeyPressed(ScriptCall& call)
        {
            KeyCode key = KeyCode::UNKNOWN;
            if(!readKey(call, key))
            {
                return false;
            }
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnBoolean(input != nullptr && input->WasKeyPressed(key));
            return true;
        }

        bool runInputKeyReleased(ScriptCall& call)
        {
            KeyCode key = KeyCode::UNKNOWN;
            if(!readKey(call, key))
            {
                return false;
            }
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnBoolean(input != nullptr && input->WasKeyReleased(key));
            return true;
        }

        bool runInputMouseDown(ScriptCall& call)
        {
            const int64_t button = call.GetInteger(0);
            if(button < 0 || button >= MouseButtonCount)
            {
                return call.Fail("input.mouse_down: there is no mouse button {} (0 left, 1 right, 2 middle, 3 and 4)", button);
            }
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnBoolean(input != nullptr && input->IsMouseButtonDown(static_cast<MouseButton>(button)));
            return true;
        }

        bool runInputMousePosition(ScriptCall& call)
        {
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetMouseX()) : 0.0);
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetMouseY()) : 0.0);
            return true;
        }

        bool runInputMouseDelta(ScriptCall& call)
        {
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetMouseDeltaX()) : 0.0);
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetMouseDeltaY()) : 0.0);
            return true;
        }

        bool runInputScroll(ScriptCall& call)
        {
            const Input* input = call.GetEnvironment().Keys;
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetScrollX()) : 0.0);
            call.ReturnNumber(input != nullptr ? static_cast<double>(input->GetScrollY()) : 0.0);
            return true;
        }
    }

    void registerScriptInputApi(std::vector<ScriptApiFunction>& api)
    {
        const ScriptApiParam key = {"key", T::STRING, "a key's name: `\"a\"` ... `\"z\"`, `\"0\"` ... `\"9\"`, `\"space\"`, `\"enter\"`, `\"escape\"`, `\"tab\"`, `\"left\"`, `\"right\"`, `\"up\"`, `\"down\"`, `\"f1\"` ... `\"f12\"`, `\"left_shift\"`, `\"left_control\"`, `\"left_alt\"`, `\"kp_0\"` ... (the keys of a US layout by position)"};
        api.push_back({.Name = "input.key_down",
                       .Doc = "Whether a key is held down. Input is that of the frame being drawn: use it in `on_update`. A run without a window (headless, stepping commands) has no input: nothing is down. A name that is no key is an error.",
                       .Params = {key},
                       .Returns = {{"down", T::BOOLEAN, "true while the key is held"}},
                       .Example = "local Steer = {}\nfunction Steer:on_update(dt)\n    self.left = input.key_down(\"left\") or input.key_down(\"a\")\nend\nreturn Steer",
                       .Contexts = InRuns,
                       .Run = runInputKeyDown});
        api.push_back({.Name = "input.key_pressed",
                       .Doc = "Whether a key went down during this frame. True for one frame: meaningful in `on_update` only.",
                       .Params = {key},
                       .Returns = {{"pressed", T::BOOLEAN, "true in the frame the key went down"}},
                       .Example = "local Jump = {}\nfunction Jump:on_update(dt)\n    if input.key_pressed(\"space\") then self.jump = true end\nend\nreturn Jump",
                       .Contexts = InRuns,
                       .Run = runInputKeyPressed});
        api.push_back({.Name = "input.key_released",
                       .Doc = "Whether a key went up during this frame.",
                       .Params = {key},
                       .Returns = {{"released", T::BOOLEAN, "true in the frame the key went up"}},
                       .Example = "if input.key_released(\"space\") then print(\"released\") end",
                       .Contexts = InRuns,
                       .Run = runInputKeyReleased});
        api.push_back({.Name = "input.mouse_down",
                       .Doc = "Whether a mouse button is held down.",
                       .Params = {{"button", T::INTEGER, "0 left, 1 right, 2 middle, 3, 4"}},
                       .Returns = {{"down", T::BOOLEAN, "true while the button is held"}},
                       .Example = "if input.mouse_down(0) then print(input.mouse_position()) end",
                       .Contexts = InRuns,
                       .Run = runInputMouseDown});
        api.push_back({.Name = "input.mouse_position",
                       .Doc = "The cursor's position in pixels of the window's framebuffer.",
                       .Params = {},
                       .Returns = {{"x", T::NUMBER, "from the left"}, {"y", T::NUMBER, "from the top"}},
                       .Example = "local x, y = input.mouse_position()",
                       .Contexts = InRuns,
                       .Run = runInputMousePosition});
        api.push_back({.Name = "input.mouse_delta",
                       .Doc = "How far the cursor moved during this frame, in pixels.",
                       .Params = {},
                       .Returns = {{"dx", T::NUMBER, "to the right"}, {"dy", T::NUMBER, "downwards"}},
                       .Example = "local dx, dy = input.mouse_delta()",
                       .Contexts = InRuns,
                       .Run = runInputMouseDelta});
        api.push_back({.Name = "input.scroll",
                       .Doc = "The scroll offset of this frame.",
                       .Params = {},
                       .Returns = {{"x", T::NUMBER, "horizontal"}, {"y", T::NUMBER, "vertical"}},
                       .Example = "local _, wheel = input.scroll()",
                       .Contexts = InRuns,
                       .Run = runInputScroll});
    }
}
