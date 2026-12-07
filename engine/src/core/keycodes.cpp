#include "keycodes.h"

namespace mse
{
    namespace
    {
        struct KeyName
        {
            const char* Name;
            KeyCode Key;
        };

        // The names of the keys of mse/core/keycodes.h, lower case, as the editor's input commands write them;
        // letters and digits are their character.
        constexpr KeyName KeyNames[] = {
            {"space", KeyCode::SPACE},
            {"apostrophe", KeyCode::APOSTROPHE},
            {"comma", KeyCode::COMMA},
            {"minus", KeyCode::MINUS},
            {"period", KeyCode::PERIOD},
            {"slash", KeyCode::SLASH},
            {"semicolon", KeyCode::SEMICOLON},
            {"equal", KeyCode::EQUAL},
            {"left_bracket", KeyCode::LEFT_BRACKET},
            {"backslash", KeyCode::BACKSLASH},
            {"right_bracket", KeyCode::RIGHT_BRACKET},
            {"grave_accent", KeyCode::GRAVE_ACCENT},
            {"escape", KeyCode::ESCAPE},
            {"enter", KeyCode::ENTER},
            {"tab", KeyCode::TAB},
            {"backspace", KeyCode::BACKSPACE},
            {"insert", KeyCode::INSERT},
            {"delete", KeyCode::DELETE},
            {"right", KeyCode::RIGHT},
            {"left", KeyCode::LEFT},
            {"down", KeyCode::DOWN},
            {"up", KeyCode::UP},
            {"page_up", KeyCode::PAGE_UP},
            {"page_down", KeyCode::PAGE_DOWN},
            {"home", KeyCode::HOME},
            {"end", KeyCode::END},
            {"caps_lock", KeyCode::CAPS_LOCK},
            {"scroll_lock", KeyCode::SCROLL_LOCK},
            {"num_lock", KeyCode::NUM_LOCK},
            {"print_screen", KeyCode::PRINT_SCREEN},
            {"pause", KeyCode::PAUSE},
            {"f1", KeyCode::F1},
            {"f2", KeyCode::F2},
            {"f3", KeyCode::F3},
            {"f4", KeyCode::F4},
            {"f5", KeyCode::F5},
            {"f6", KeyCode::F6},
            {"f7", KeyCode::F7},
            {"f8", KeyCode::F8},
            {"f9", KeyCode::F9},
            {"f10", KeyCode::F10},
            {"f11", KeyCode::F11},
            {"f12", KeyCode::F12},
            {"kp_0", KeyCode::KP_0},
            {"kp_1", KeyCode::KP_1},
            {"kp_2", KeyCode::KP_2},
            {"kp_3", KeyCode::KP_3},
            {"kp_4", KeyCode::KP_4},
            {"kp_5", KeyCode::KP_5},
            {"kp_6", KeyCode::KP_6},
            {"kp_7", KeyCode::KP_7},
            {"kp_8", KeyCode::KP_8},
            {"kp_9", KeyCode::KP_9},
            {"kp_decimal", KeyCode::KP_DECIMAL},
            {"kp_divide", KeyCode::KP_DIVIDE},
            {"kp_multiply", KeyCode::KP_MULTIPLY},
            {"kp_subtract", KeyCode::KP_SUBTRACT},
            {"kp_add", KeyCode::KP_ADD},
            {"kp_enter", KeyCode::KP_ENTER},
            {"kp_equal", KeyCode::KP_EQUAL},
            {"left_shift", KeyCode::LEFT_SHIFT},
            {"left_control", KeyCode::LEFT_CONTROL},
            {"left_alt", KeyCode::LEFT_ALT},
            {"left_super", KeyCode::LEFT_SUPER},
            {"right_shift", KeyCode::RIGHT_SHIFT},
            {"right_control", KeyCode::RIGHT_CONTROL},
            {"right_alt", KeyCode::RIGHT_ALT},
            {"right_super", KeyCode::RIGHT_SUPER},
            {"menu", KeyCode::MENU},
        };
    }

    bool findKeyCode(std::string_view name, KeyCode& key)
    {
        if(name.size() == 1 && name[0] >= 'a' && name[0] <= 'z')
        {
            key = static_cast<KeyCode>(static_cast<uint16_t>(KeyCode::A) + static_cast<uint16_t>(name[0] - 'a'));
            return true;
        }
        if(name.size() == 1 && name[0] >= '0' && name[0] <= '9')
        {
            key = static_cast<KeyCode>(static_cast<uint16_t>(KeyCode::D0) + static_cast<uint16_t>(name[0] - '0'));
            return true;
        }
        for(const KeyName& entry : KeyNames)
        {
            if(name == entry.Name)
            {
                key = entry.Key;
                return true;
            }
        }
        return false;
    }
}
