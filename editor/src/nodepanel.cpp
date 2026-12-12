#include "panels.h"

#include <algorithm>
#include <cmath>
#include <string_view>
#include <unordered_map>

#include <imgui_internal.h>

#include "ui/layout.h"
#include "ui/modelkinds.h"
#include "ui/theme.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/editor/diagramgroups.h"
#include "mse/editor/librarypanel.h"
#include "mse/editor/plots.h"
#include "mse/scene/attachment.h"
#include "mse/scene/blockrules.h"
#include "mse/scene/fieldbinding.h"
#include "mse/scene/scenevalidation.h"

namespace mse::editor
{
    namespace
    {
        // The canvas's colours: the theme's (ui/theme.h).
        const ui::NodeColors& nodeColors()
        {
            return ui::getNodeColors();
        }

        // A block symbol's glyphs, in pixels at zoom 1 (docs/architecture.md, "The chain layout and link geometry").
        constexpr float SymbolGlyphPixels = 13.0f;

        // A press and release within this many pixels is a click, not a drag.
        constexpr float NodeClickSlop = 3.0f;
        // Half the side of the square around a pin that takes the pointer, and of a link's handle, in pixels.
        constexpr float PinGrabPixels = 7.0f;
        constexpr float HandlePixels = 6.0f;
        // Zoom factor of one notch of the wheel.
        constexpr double NodeZoomPerNotch = 1.1;
        // The canvas's grid: a dot every GridSpacing canvas units (docs/architecture.md, "The look: theme, fonts, icons, kit"), drawn while the dots are at least
        // MinGridPixels apart (at most (1600 / 8) * (900 / 8) dots in a frame).
        constexpr double GridSpacing = 24.0;
        constexpr double MinGridPixels = 8.0;
        // Frames a message (why a link was not made) stays: three seconds at 60 frames per second.
        constexpr uint32_t MessageFrames = 180;
        // Where a field pin's value stands on its row, as parts of the node's width: between the input's label on
        // the left and an output's label on the right.
        constexpr double ValueLeft = 0.42;
        constexpr double ValueRight = 0.72;
        // A field row's label stands ValueLabelInset in from the node's left edge; a value that follows it on a row shared
        // with a right-edge port leaves ValueLabelGap after it (canvas units, at the label's size at zoom 1).
        constexpr double ValueLabelInset = 9.0;
        constexpr double ValueLabelGap = 6.0;

        //"SpringDamper" -> "spring_damper"
        std::string snakeCase(std::string_view name)
        {
            std::string text;
            for(char c : name)
            {
                if(c >= 'A' && c <= 'Z')
                {
                    if(!text.empty())
                    {
                        text += '_';
                    }
                    text += static_cast<char>(c - 'A' + 'a');
                }
                else
                {
                    text += c;
                }
            }
            return text;
        }

        //"SpringDamper" -> "Spring damper"
        std::string spacedName(std::string_view name)
        {
            std::string text;
            for(char c : name)
            {
                if(c >= 'A' && c <= 'Z' && !text.empty())
                {
                    text += ' ';
                    text += static_cast<char>(c - 'A' + 'a');
                }
                else
                {
                    text += c;
                }
            }
            return text;
        }

        bool inside(const ImVec2& point, const ImVec2& min, const ImVec2& max)
        {
            return point.x >= min.x && point.x <= max.x && point.y >= min.y && point.y <= max.y;
        }

        ImU32 withAlpha(ImU32 color, float factor)
        {
            const uint32_t alpha = static_cast<uint32_t>(static_cast<float>((color >> IM_COL32_A_SHIFT) & 0xffu) * factor);
            return (color & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT);
        }

        std::string shownValue(double value)
        {
            char text[32];
            std::snprintf(text, sizeof(text), "%.6g", value);
            return text;
        }

        // The symbol of a block's kind, as Simulink draws it, in the rectangle [min, max] of its node's body: a
        // triangle with the factor (gain), a circle with a cross (sum) or an x (product), the curve of a saturation
        // and of a dead zone, 1/s (integrator), du/dt (derivative), 1/(Ts+1) (low-pass), the formula (expression),
        // the value (constant, parameter), the entity (source), a bar (combine). Returns the symbol in words, for the
        // node's item.
        std::string drawBlockSymbol(ImDrawList* draw, ImFont* font, float fontSize, bool readable, const Scene& scene, const GraphNode& node, const ImVec2& min, const ImVec2& max)
        {
            const BlockComponent* block = scene.TryGet<BlockComponent>(node.Handle);
            if(block == nullptr)
            {
                return {};
            }
            const float w = max.x - min.x;
            const float h = max.y - min.y;
            const ImVec2 middle(0.5f * (min.x + max.x), 0.5f * (min.y + max.y));
            // the theme's look (docs/architecture.md, "The chain layout and link geometry"): 1 px strokes in the secondary text's colour, glyphs of
            // SymbolGlyphPixels at zoom 1
            const float zoom = fontSize / std::max(ImGui::GetFontSize(), 1.0f);
            const float line = std::max(1.0f, zoom);
            const float glyphSize = SymbolGlyphPixels * zoom;
            const auto text = [&](const std::string& shown, const ImVec2& at)
            {
                if(readable)
                {
                    const ImVec2 size = font->CalcTextSizeA(glyphSize, 10000.0f, 0.0f, shown.c_str());
                    draw->PushClipRect(min, max, true);
                    draw->AddText(font, glyphSize, ImVec2(at.x - 0.5f * size.x, at.y - 0.5f * size.y), nodeColors().Detail, shown.c_str());
                    draw->PopClipRect();
                }
                return shown;
            };
            const float r = 0.4f * std::min(w, h);
            switch(block->Kind)
            {
            case BlockKind::GAIN:
                draw->AddTriangle(ImVec2(middle.x - r, middle.y - r), ImVec2(middle.x - r, middle.y + r), ImVec2(middle.x + r, middle.y), nodeColors().Detail, line);
                return "gain " + text(shownValue(block->Gain), ImVec2(middle.x - 0.25f * r, middle.y));
            case BlockKind::SUM:
            case BlockKind::PRODUCT:
            {
                draw->AddCircle(middle, r, nodeColors().Detail, 0, line);
                const float c = block->Kind == BlockKind::SUM ? 0.55f * r : 0.4f * r;
                if(block->Kind == BlockKind::SUM)
                {
                    draw->AddLine(ImVec2(middle.x - c, middle.y), ImVec2(middle.x + c, middle.y), nodeColors().Detail, line);
                    draw->AddLine(ImVec2(middle.x, middle.y - c), ImVec2(middle.x, middle.y + c), nodeColors().Detail, line);
                    return "sum " + (block->Signs.empty() ? std::string("+") : block->Signs);
                }
                draw->AddLine(ImVec2(middle.x - c, middle.y - c), ImVec2(middle.x + c, middle.y + c), nodeColors().Detail, line);
                draw->AddLine(ImVec2(middle.x - c, middle.y + c), ImVec2(middle.x + c, middle.y - c), nodeColors().Detail, line);
                return "product";
            }
            case BlockKind::DIVIDE:
                draw->AddCircle(middle, r, nodeColors().Detail, 0, line);
                draw->AddLine(ImVec2(middle.x - 0.5f * r, middle.y), ImVec2(middle.x + 0.5f * r, middle.y), nodeColors().Detail, line);
                draw->AddCircleFilled(ImVec2(middle.x, middle.y - 0.35f * r), 1.2f * line, nodeColors().Detail);
                draw->AddCircleFilled(ImVec2(middle.x, middle.y + 0.35f * r), 1.2f * line, nodeColors().Detail);
                return "u1 / u2";
            case BlockKind::SATURATION:
            case BlockKind::DEAD_ZONE:
            {
                // the curve of y over u: flat, a ramp, flat (saturation); a ramp, flat, a ramp (dead zone)
                const ImVec2 axisMin(middle.x - r, middle.y - r);
                const ImVec2 axisMax(middle.x + r, middle.y + r);
                draw->AddRect(axisMin, axisMax, nodeColors().Detail, 0.0f, 1.0f);
                const bool saturation = block->Kind == BlockKind::SATURATION;
                const ImVec2 points[4] = {ImVec2(axisMin.x, saturation ? axisMax.y - 0.2f * r : axisMax.y), ImVec2(middle.x - 0.4f * r, saturation ? axisMax.y - 0.2f * r : middle.y), ImVec2(middle.x + 0.4f * r, saturation ? axisMin.y + 0.2f * r : middle.y),
                                          ImVec2(axisMax.x, saturation ? axisMin.y + 0.2f * r : axisMin.y)};
                draw->AddPolyline(points, 4, nodeColors().Detail, line);
                return std::string(saturation ? "saturation " : "dead zone ") + shownValue(block->Lower) + " to " + shownValue(block->Upper);
            }
            case BlockKind::INTEGRATOR:
            case BlockKind::LOW_PASS:
            case BlockKind::DERIVATIVE:
            case BlockKind::BIAS:
            case BlockKind::ABS:
            case BlockKind::MIN:
            case BlockKind::MAX:
            {
                draw->AddRect(ImVec2(middle.x - 1.2f * r, middle.y - 0.8f * r), ImVec2(middle.x + 1.2f * r, middle.y + 0.8f * r), nodeColors().Detail, 2.0f, line);
                std::string shown;
                switch(block->Kind)
                {
                case BlockKind::INTEGRATOR:
                    shown = block->Limited ? "1/s [" + shownValue(block->Lower) + ", " + shownValue(block->Upper) + "]" : "1/s";
                    break;
                case BlockKind::LOW_PASS:
                    shown = "1/(" + shownValue(block->TimeConstant) + "s+1)";
                    break;
                case BlockKind::DERIVATIVE:
                    shown = "du/dt";
                    break;
                case BlockKind::BIAS:
                    shown = "u + " + shownValue(block->Bias);
                    break;
                case BlockKind::ABS:
                    shown = "|u|";
                    break;
                case BlockKind::MIN:
                    shown = "min";
                    break;
                default:
                    shown = "max";
                    break;
                }
                return text(shown, middle);
            }
            case BlockKind::EXPRESSION:
                return text("f: " + block->Expression.substr(0, 48), middle);
            case BlockKind::CONSTANT:
                return text(shownValue(block->Value), middle);
            case BlockKind::PARAMETER:
                return text("= " + block->Parameter.substr(0, 64), middle);
            case BlockKind::SOURCE:
            {
                const Entity source = block->Source.IsNil() ? NullEntity : scene.FindEntity(block->Source);
                return text(source != NullEntity ? scene.GetName(source) : std::string("(no entity)"), middle);
            }
            case BlockKind::ACTUATOR:
            {
                //an arrow out into the model, and what it acts on
                const float y = middle.y - 0.4f * r;
                draw->AddLine(ImVec2(middle.x - r, y), ImVec2(middle.x + 0.55f * r, y), nodeColors().Detail, line);
                draw->AddTriangleFilled(ImVec2(middle.x + 0.55f * r, y - 0.3f * r), ImVec2(middle.x + 0.55f * r, y + 0.3f * r), ImVec2(middle.x + r, y), nodeColors().Detail);
                const std::string quantity(getActuatorQuantityName(block->TargetQuantity));
                if(getActuatorTarget(block->TargetQuantity) == ActuatorTarget::PARAMETER)
                {
                    return "actuator " + text("= " + block->Parameter.substr(0, 64), ImVec2(middle.x, middle.y + 0.45f * r));
                }
                const Entity target = block->Target.IsNil() ? NullEntity : scene.FindEntity(block->Target);
                return "actuator " + text((target != NullEntity ? scene.GetName(target) : std::string("(no entity)")) + " " + quantity, ImVec2(middle.x, middle.y + 0.45f * r));
            }
            case BlockKind::COMBINE:
            {
                //a vertical bar that the inputs' stubs meet, the output's width below it (docs/architecture.md, "The chain layout and link geometry")
                const uint32_t inputs = static_cast<uint32_t>(std::max<uint64_t>(block->Inputs.size(), 1));
                draw->AddRectFilled(ImVec2(middle.x - 0.1f * r, middle.y - 0.8f * r), ImVec2(middle.x + 0.1f * r, middle.y + 0.8f * r), nodeColors().Detail);
                for(uint32_t k = 0; k < inputs; ++k)
                {
                    const float y = middle.y - 0.8f * r + (2.0f * static_cast<float>(k) + 1.0f) * 0.8f * r / static_cast<float>(inputs);
                    draw->AddLine(ImVec2(middle.x - r, y), ImVec2(middle.x, y), nodeColors().Detail, line);
                }
                draw->AddLine(ImVec2(middle.x, middle.y), ImVec2(middle.x + r, middle.y), nodeColors().Detail, line);
                const std::string width = isKnownWidth(node.SignalWidth) ? std::to_string(node.SignalWidth) : std::string("?");
                return "combine " + text(width, ImVec2(middle.x, middle.y + 0.8f * r + 0.6f * glyphSize));
            }
            case BlockKind::SCOPE:
                break;
            case BlockKind::STEP:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                draw->AddLine(ImVec2(middle.x - 1.1f * r, middle.y + 0.55f * r), ImVec2(middle.x + 1.1f * r, middle.y + 0.55f * r), axis, 1.0f);
                const ImVec2 points[4] = {
                    ImVec2(middle.x - 1.0f * r, middle.y + 0.55f * r),
                    ImVec2(middle.x, middle.y + 0.55f * r),
                    ImVec2(middle.x, middle.y - 0.55f * r),
                    ImVec2(middle.x + 1.0f * r, middle.y - 0.55f * r),
                };
                draw->AddPolyline(points, 4, color, line);
                return "step " + shownValue(block->Initial) + " to " + shownValue(block->Amplitude);
            }
            case BlockKind::RAMP:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                draw->AddLine(ImVec2(middle.x - 1.1f * r, middle.y + 0.55f * r), ImVec2(middle.x + 1.1f * r, middle.y + 0.55f * r), axis, 1.0f);
                const ImVec2 points[3] = {
                    ImVec2(middle.x - 1.0f * r, middle.y + 0.55f * r),
                    ImVec2(middle.x - 0.35f * r, middle.y + 0.55f * r),
                    ImVec2(middle.x + 1.0f * r, middle.y - 0.6f * r),
                };
                draw->AddPolyline(points, 3, color, line);
                return "ramp " + shownValue(block->Gain);
            }
            case BlockKind::SINE:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                draw->AddLine(ImVec2(middle.x - 1.1f * r, middle.y), ImVec2(middle.x + 1.1f * r, middle.y), axis, 1.0f);
                constexpr uint32_t Samples = 25;
                ImVec2 points[Samples];
                for(uint32_t i = 0; i < Samples; ++i)
                {
                    const float u = static_cast<float>(i) / static_cast<float>(Samples - 1u);
                    const float x = middle.x + (2.0f * u - 1.0f) * 1.05f * r;
                    const float y = middle.y - std::sin(u * 6.2831853f) * 0.65f * r;
                    points[i] = ImVec2(x, y);
                }
                draw->AddPolyline(points, Samples, color, line);
                return "sine " + shownValue(block->Frequency) + " Hz";
            }
            case BlockKind::PULSE:
            {
                const ImU32 color = nodeColors().Detail;
                const float x0 = middle.x - 1.05f * r;
                const float stepW = 2.1f * r / 4.0f;
                const float yLo = middle.y + 0.5f * r;
                const float yHi = middle.y - 0.5f * r;
                const ImVec2 points[10] = {
                    ImVec2(x0, yLo),
                    ImVec2(x0 + stepW * 0.5f, yLo),
                    ImVec2(x0 + stepW * 0.5f, yHi),
                    ImVec2(x0 + stepW * 1.5f, yHi),
                    ImVec2(x0 + stepW * 1.5f, yLo),
                    ImVec2(x0 + stepW * 2.5f, yLo),
                    ImVec2(x0 + stepW * 2.5f, yHi),
                    ImVec2(x0 + stepW * 3.5f, yHi),
                    ImVec2(x0 + stepW * 3.5f, yLo),
                    ImVec2(x0 + stepW * 4.0f, yLo),
                };
                draw->AddPolyline(points, 10, color, line);
                return "pulse " + shownValue(block->Frequency) + " Hz";
            }
            case BlockKind::CLOCK:
            {
                const ImU32 color = nodeColors().Detail;
                const float cr = 0.85f * r;
                draw->AddCircle(middle, cr, color, 24, line);
                draw->AddLine(middle, ImVec2(middle.x, middle.y - 0.55f * cr), color, line);
                draw->AddLine(middle, ImVec2(middle.x + 0.42f * cr, middle.y + 0.22f * cr), color, line);
                draw->AddCircleFilled(middle, 1.4f * line, color);
                return "clock";
            }
            case BlockKind::PID:
                draw->AddRect(ImVec2(middle.x - 1.2f * r, middle.y - 0.8f * r), ImVec2(middle.x + 1.2f * r, middle.y + 0.8f * r), nodeColors().Detail, 2.0f, line);
                return text("PID", middle);
            case BlockKind::RATE_LIMITER:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                const ImVec2 axisMin(middle.x - r, middle.y - r);
                const ImVec2 axisMax(middle.x + r, middle.y + r);
                draw->AddRect(axisMin, axisMax, axis, 0.0f, 1.0f);
                draw->AddLine(ImVec2(middle.x - 0.85f * r, middle.y + 0.7f * r), ImVec2(middle.x + 0.85f * r, middle.y - 0.7f * r), color, line);
                // upper & lower slope limit ticks
                draw->AddLine(ImVec2(middle.x + 0.2f * r, middle.y - 0.75f * r), ImVec2(middle.x + 0.85f * r, middle.y - 0.75f * r), color, line);
                draw->AddLine(ImVec2(middle.x - 0.85f * r, middle.y + 0.75f * r), ImVec2(middle.x - 0.2f * r, middle.y + 0.75f * r), color, line);
                return "rate limiter " + shownValue(block->Lower) + " to " + shownValue(block->Upper);
            }
            case BlockKind::RELAY:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                draw->AddLine(ImVec2(middle.x - 1.05f * r, middle.y), ImVec2(middle.x + 1.05f * r, middle.y), axis, 1.0f);
                draw->AddLine(ImVec2(middle.x, middle.y - 0.85f * r), ImVec2(middle.x, middle.y + 0.85f * r), axis, 1.0f);
                const float rx = 0.45f * r;
                const float ry = 0.55f * r;
                // Hysteresis loop + rails
                draw->AddLine(ImVec2(middle.x - 1.0f * r, middle.y + ry), ImVec2(middle.x + rx, middle.y + ry), color, line);
                draw->AddLine(ImVec2(middle.x + rx, middle.y + ry), ImVec2(middle.x + rx, middle.y - ry), color, line);
                draw->AddLine(ImVec2(middle.x - rx, middle.y - ry), ImVec2(middle.x + 1.0f * r, middle.y - ry), color, line);
                draw->AddLine(ImVec2(middle.x - rx, middle.y - ry), ImVec2(middle.x - rx, middle.y + ry), color, line);
                return "relay " + shownValue(block->Lower) + " to " + shownValue(block->Upper);
            }
            case BlockKind::SWITCH:
            {
                const ImU32 color = nodeColors().Detail;
                const ImVec2 topIn(middle.x - 0.75f * r, middle.y - 0.55f * r);
                const ImVec2 botIn(middle.x - 0.75f * r, middle.y + 0.55f * r);
                const ImVec2 outPt(middle.x + 0.75f * r, middle.y);
                draw->AddCircleFilled(topIn, 2.0f * line, color);
                draw->AddCircleFilled(botIn, 2.0f * line, color);
                draw->AddCircleFilled(outPt, 2.0f * line, color);
                draw->AddLine(ImVec2(middle.x - 1.05f * r, topIn.y), topIn, color, line);
                draw->AddLine(ImVec2(middle.x - 1.05f * r, botIn.y), botIn, color, line);
                draw->AddLine(outPt, ImVec2(middle.x + 1.05f * r, outPt.y), color, line);
                // Wiper arm from output to upper contact + center threshold tick
                draw->AddLine(outPt, ImVec2(topIn.x + 0.15f * r, topIn.y + 0.08f * r), color, line);
                draw->AddLine(ImVec2(middle.x - 1.05f * r, middle.y), ImVec2(middle.x - 0.35f * r, middle.y), withAlpha(color, 0.55f), line);
                return "switch >= " + shownValue(block->Threshold);
            }
            case BlockKind::UNIT_DELAY:
                draw->AddRect(ImVec2(middle.x - 1.2f * r, middle.y - 0.8f * r), ImVec2(middle.x + 1.2f * r, middle.y + 0.8f * r), nodeColors().Detail, 2.0f, line);
                return text("1/z", middle);
            case BlockKind::TIME_DELAY:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 muted = withAlpha(color, 0.4f);
                draw->AddRect(ImVec2(middle.x - 1.2f * r, middle.y - 0.8f * r), ImVec2(middle.x + 1.2f * r, middle.y + 0.8f * r), color, 2.0f, line);
                // Input pulse (muted) shifted right to delayed pulse (solid)
                const float yLo = middle.y + 0.45f * r;
                const float yHi = middle.y - 0.45f * r;
                const ImVec2 inPulse[4] = {
                    ImVec2(middle.x - 0.95f * r, yLo),
                    ImVec2(middle.x - 0.65f * r, yHi),
                    ImVec2(middle.x - 0.35f * r, yHi),
                    ImVec2(middle.x - 0.05f * r, yLo),
                };
                const ImVec2 outPulse[4] = {
                    ImVec2(middle.x + 0.05f * r, yLo),
                    ImVec2(middle.x + 0.35f * r, yHi),
                    ImVec2(middle.x + 0.65f * r, yHi),
                    ImVec2(middle.x + 0.95f * r, yLo),
                };
                draw->AddPolyline(inPulse, 4, muted, line);
                draw->AddPolyline(outPulse, 4, color, line);
                return "delay " + shownValue(block->DelayTime) + " s";
            }
            case BlockKind::ZOH:
            {
                const ImU32 color = nodeColors().Detail;
                const ImU32 axis = withAlpha(color, 0.35f);
                draw->AddLine(ImVec2(middle.x - 1.1f * r, middle.y + 0.6f * r), ImVec2(middle.x + 1.1f * r, middle.y + 0.6f * r), axis, 1.0f);
                // Zero-order hold staircase waveform
                const float x0 = middle.x - 1.0f * r;
                const float s = 0.5f * r;
                const ImVec2 stairs[8] = {
                    ImVec2(x0, middle.y + 0.45f * r),
                    ImVec2(x0 + s, middle.y + 0.45f * r),
                    ImVec2(x0 + s, middle.y - 0.1f * r),
                    ImVec2(x0 + 2.0f * s, middle.y - 0.1f * r),
                    ImVec2(x0 + 2.0f * s, middle.y - 0.55f * r),
                    ImVec2(x0 + 3.0f * s, middle.y - 0.55f * r),
                    ImVec2(x0 + 3.0f * s, middle.y + 0.15f * r),
                    ImVec2(x0 + 4.0f * s, middle.y + 0.15f * r),
                };
                draw->AddPolyline(stairs, 8, color, line);
                return "zoh " + shownValue(block->SampleTime) + " s";
            }
            case BlockKind::SCRIPT:
                draw->AddRect(ImVec2(middle.x - 1.2f * r, middle.y - 0.8f * r), ImVec2(middle.x + 1.2f * r, middle.y + 0.8f * r), nodeColors().Detail, 2.0f, line);
                return text("{ }", middle);
            case BlockKind::FILE_OUTPUT:
            {
                const ImU32 color = nodeColors().Detail;
                // Document page with folded corner on the left + outgoing arrow on the right
                const float x0 = middle.x - 0.95f * r;
                const float x1 = middle.x + 0.2f * r;
                const float y0 = middle.y - 0.78f * r;
                const float y1 = middle.y + 0.78f * r;
                const float fold = 0.34f * r;
                const ImVec2 page[6] = {
                    ImVec2(x0, y0),
                    ImVec2(x1 - fold, y0),
                    ImVec2(x1, y0 + fold),
                    ImVec2(x1, y1),
                    ImVec2(x0, y1),
                    ImVec2(x0, y0),
                };
                draw->AddPolyline(page, 6, color, line);
                draw->AddLine(ImVec2(x1 - fold, y0), ImVec2(x1 - fold, y0 + fold), color, line);
                draw->AddLine(ImVec2(x1 - fold, y0 + fold), ImVec2(x1, y0 + fold), color, line);
                // Outgoing arrow
                const float ax0 = x1 + 0.12f * r;
                const float ax1 = middle.x + 1.0f * r;
                draw->AddLine(ImVec2(ax0, middle.y), ImVec2(ax1, middle.y), color, line);
                draw->AddLine(ImVec2(ax1 - 0.32f * r, middle.y - 0.32f * r), ImVec2(ax1, middle.y), color, line);
                draw->AddLine(ImVec2(ax1 - 0.32f * r, middle.y + 0.32f * r), ImVec2(ax1, middle.y), color, line);
                return block->FilePath.empty() ? std::string("file output") : block->FilePath;
            }
            case BlockKind::SOCKET_OUTPUT:
            {
                const ImU32 color = nodeColors().Detail;
                // Network node + radiating signal waves + outgoing arrow
                const ImVec2 nodeCenter(middle.x - 0.55f * r, middle.y);
                draw->AddCircle(nodeCenter, 0.42f * r, color, 16, line);
                draw->AddCircleFilled(nodeCenter, 0.14f * r, color);
                // Two outgoing wave arcs approximated as crisp 3-segment chevrons
                for(int wave = 0; wave < 2; ++wave)
                {
                    const float rx = (0.72f + 0.38f * static_cast<float>(wave)) * r;
                    const float ry = (0.42f + 0.24f * static_cast<float>(wave)) * r;
                    const ImVec2 arc[3] = {
                        ImVec2(nodeCenter.x + rx - 0.16f * r, middle.y - ry),
                        ImVec2(nodeCenter.x + rx, middle.y),
                        ImVec2(nodeCenter.x + rx - 0.16f * r, middle.y + ry),
                    };
                    draw->AddPolyline(arc, 3, color, line);
                }
                const int32_t port = block->Port == 0 ? 9000 : block->Port;
                return std::string(block->SocketProto == SocketProtocol::TCP_CLIENT ? "TCP " : "UDP ") + block->Host + ":" + std::to_string(port);
            }
            case BlockKind::MQTT_OUTPUT:
            {
                const ImU32 color = nodeColors().Detail;
                // Broadcast antenna mast + base + symmetric radiating signal waves
                const ImVec2 tip(middle.x, middle.y - 0.35f * r);
                draw->AddLine(ImVec2(middle.x, middle.y + 0.75f * r), tip, color, line);
                draw->AddLine(ImVec2(middle.x - 0.42f * r, middle.y + 0.75f * r), ImVec2(middle.x + 0.42f * r, middle.y + 0.75f * r), color, line);
                draw->AddCircleFilled(tip, 0.16f * r, color);
                for(int side = -1; side <= 1; side += 2)
                {
                    const float s = static_cast<float>(side);
                    for(int wave = 0; wave < 2; ++wave)
                    {
                        const float dx = (0.45f + 0.35f * static_cast<float>(wave)) * r;
                        const float dy = (0.34f + 0.22f * static_cast<float>(wave)) * r;
                        const ImVec2 arc[3] = {
                            ImVec2(tip.x + s * (dx - 0.14f * r), tip.y - dy),
                            ImVec2(tip.x + s * dx, tip.y),
                            ImVec2(tip.x + s * (dx - 0.14f * r), tip.y + dy),
                        };
                        draw->AddPolyline(arc, 3, color, line);
                    }
                }
                return block->Topic.empty() ? std::string("MQTT") : ("MQTT " + block->Topic);
            }
            case BlockKind::ROS2_OUTPUT:
            {
                const ImU32 color = nodeColors().Detail;
                // Iconic 3x3 ROS node dot grid
                const float spacing = 0.56f * r;
                const float dotRadius = 0.16f * r;
                for(int row = -1; row <= 1; ++row)
                {
                    for(int col = -1; col <= 1; ++col)
                    {
                        const ImVec2 pt(middle.x + static_cast<float>(col) * spacing, middle.y + static_cast<float>(row) * spacing);
                        draw->AddCircleFilled(pt, dotRadius, color, 10);
                    }
                }
                const char* proto = block->Ros2Proto == Ros2Transport::UDP_JSON ? "ROS 2 UDP" : "ROS 2";
                if(block->Topic.empty())
                {
                    return std::string(proto);
                }
                return std::string(proto) + " " + (block->Topic.front() == '/' ? block->Topic : ("/" + block->Topic));
            }
            }
            return {};
        }

        // The number a field pin stands for on its entity: a DOUBLE, or one component of a VEC3. False for a whole
        // vector and for a key that does not parse.
        bool readPinNumber(const Scene& scene, const GraphNode& node, const NodeInput& input, double& value)
        {
            BindingKey key;
            std::string ignored;
            if(!parseBindingKey(input.Field, key, ignored) || (key.Field->Type == FieldType::VEC3 && key.Axis < 0))
            {
                return false;
            }
            const void* instance = scene.GetComponent(node.Handle, *key.Component);
            if(instance == nullptr)
            {
                return false;
            }
            const FieldValue held = key.Field->Get(instance);
            value = key.Field->Type == FieldType::DOUBLE ? std::get<double>(held) : std::get<Vec3>(held)[key.Axis];
            return true;
        }

        // What a field pin shows: "= <parameter>" while it is bound, else its number (a whole vector its three).
        std::string pinText(const Scene& scene, const GraphNode& node, const NodeInput& input)
        {
            BindingKey key;
            std::string ignored;
            if(input.Parameter.empty() && (!parseBindingKey(input.Field, key, ignored) || scene.GetComponent(node.Handle, *key.Component) == nullptr))
            {
                return "?";
            }
            //(the text the layout gives the row room for)
            return getFieldRowText(scene, node.Handle, input.Field, input.Parameter);
        }

        // True if the component makes its entity a node: it has a reference field, or a reference field asks for it.
        // A port component (an attachment point) is a row of its body's node: "Add point" creates it.
        bool makesNode(const ComponentInfo& component)
        {
            if(component.Required || component.Singleton || component.Key || isPortComponent(component))
            {
                return false;
            }
            for(const FieldInfo& field : component.Fields)
            {
                if(field.Type == FieldType::ENTITY && !field.ReadOnly)
                {
                    return true;
                }
            }
            for(const ComponentInfo& other : getComponentTable())
            {
                for(const FieldInfo& field : other.Fields)
                {
                    if(field.Type == FieldType::ENTITY && !field.ReadOnly && !other.Required && field.RequiredComponent != nullptr && std::string_view(field.RequiredComponent) == component.Name)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // Sizes of the diagram's drawing (docs/architecture.md, "The chain layout and link geometry"), in canvas units unless said otherwise: a port's
        // circle, its circle while a link that could connect to it is dragged, the stripe of the kind's colour, the
        // nodes' corners, how far along its link the handle that removes it is from the port that holds it.
        constexpr double PortRadius = 4.5;
        constexpr double HighlightRadius = 7.0;
        constexpr double StripeHeight = 3.0;
        constexpr double NodeRounding = 6.0;
        constexpr double HandleDistance = 14.0;
        // Points a link is drawn and hit-tested with (a cubic curve in 24 straight pieces), how near the pointer must
        // be to count as on it (pixels), a signal's arrowhead (pixels).
        constexpr uint32_t LinkSamples = 24;
        constexpr float LinkHoverPixels = 5.0f;
        constexpr float ArrowPixels = 6.0f;
        // What is not drawn at small zoom (docs/architecture.md, "The chain layout and link geometry"): the grid at and below 0.5, the rows' labels below 0.45,
        // the header's icon and detail below 0.3. The rows' labels are drawn at this part of the text's size.
        constexpr double MinGridZoom = 0.5;
        constexpr double LabelZoom = 0.45;
        constexpr double DetailZoom = 0.3;
        constexpr float SmallTextFactor = 0.86f;
        // The opacity of a port that a link being dragged cannot connect to (0.4: the design's 40 %).
        constexpr float DimmedAlpha = 0.4f;
        // A vector link (docs/architecture.md, "The chain layout and link geometry"): two lines of VectorLineWidth pixels, their centres VectorLineOffset
        // pixels on either side of the curve, a VectorArrowPixels arrowhead; the width pill PillDistance canvas units
        // out from the port along its direction. A ground symbol's handle SymbolHandleGap canvas units past its box.
        constexpr float VectorLineWidth = 1.5f;
        constexpr float VectorLineOffset = 1.75f;
        constexpr float VectorArrowPixels = 8.0f;
        constexpr double PillDistance = 18.0;
        constexpr double SymbolHandleGap = 8.0;
        // Most rows a quick-connect list of existing entities shows (docs/architecture.md, "The diagram's measures"; a filter finds the others).
        constexpr uint32_t MaxQuickRows = 64;

        // A compact block's drawing (docs/architecture.md, "Compact blocks"-12.2): the outline of its symbol - a triangle (gain), a circle (sum,
        // product and divide while their left side has at most 3 pins), the bar of a combine, else a rounded box - in its
        // symbol area (the node without its caption band and without the tag zones of CompactTagWidth), and its pins'
        // anchors on the screen.
        enum class CompactForm : uint8_t
        {
            TRIANGLE,
            CIRCLE,
            BOX,
            BAR
        };
        struct CompactShape
        {
            CompactForm Form = CompactForm::BOX;
            ImVec2 AreaMin;
            ImVec2 AreaMax;
            ImVec2 ShapeMin;
            ImVec2 ShapeMax;
            ImVec2 Centre;
            float Radius = 0.0f;
            // the pins' anchors and sides (true: right)
            std::vector<std::pair<ImVec2, bool>> Pins;
        };

        // The screen point of a port's anchor on its side.
        ImVec2 primaryOf(const ImVec2& left, const ImVec2& right, const NodePort& port)
        {
            return port.Side == PortSide::RIGHT ? right : left;
        }

        template <typename ToScreen>
        CompactShape compactShapeOf(const GraphNode& node, const ToScreen& toScreen)
        {
            CompactShape shape;
            bool leftTag = false;
            bool rightTag = false;
            uint32_t leftPins = 0;
            for(const NodePort& port : node.Ports)
            {
                leftTag = leftTag || (port.Side == PortSide::LEFT && port.Input >= 0 && node.Inputs[static_cast<uint64_t>(port.Input)].Take > 0);
                rightTag = rightTag || (port.Side == PortSide::RIGHT && port.VectorElement > 0);
                leftPins += port.Side == PortSide::LEFT ? 1 : 0;
            }
            const double symbol = getCompactSymbolHeight(node);
            const double x0 = node.X + (leftTag ? CompactTagWidth : 0.0);
            const double x1 = node.X + node.Width - (rightTag ? CompactTagWidth : 0.0);
            shape.AreaMin = toScreen(x0, node.Y);
            shape.AreaMax = toScreen(x1, node.Y + symbol);
            const bool round = node.Block == "sum" || node.Block == "product" || node.Block == "divide";
            shape.Form = node.Block == "gain" ? CompactForm::TRIANGLE : (node.Block == "combine" ? CompactForm::BAR : (round && leftPins <= 3 ? CompactForm::CIRCLE : CompactForm::BOX));
            shape.Centre = toScreen(0.5 * (x0 + x1), node.Y + 0.5 * symbol);
            const float scale = toScreen(1.0, 0.0).x - toScreen(0.0, 0.0).x;
            switch(shape.Form)
            {
            case CompactForm::TRIANGLE:
                shape.ShapeMin = toScreen(x0 + 4.0, node.Y + 4.0);
                shape.ShapeMax = toScreen(x1 - 4.0, node.Y + symbol - 4.0);
                break;
            case CompactForm::CIRCLE:
                shape.Radius = static_cast<float>(std::min(16.0, 0.5 * symbol - 4.0)) * scale;
                shape.ShapeMin = ImVec2(shape.Centre.x - shape.Radius, shape.Centre.y - shape.Radius);
                shape.ShapeMax = ImVec2(shape.Centre.x + shape.Radius, shape.Centre.y + shape.Radius);
                break;
            case CompactForm::BOX:
            case CompactForm::BAR:
                shape.ShapeMin = toScreen(x0 + 4.0, node.Y + 4.0);
                shape.ShapeMax = toScreen(x1 - 4.0, node.Y + symbol - 4.0);
                break;
            }
            for(uint32_t p = 0; p < node.Ports.size(); ++p)
            {
                double x = 0.0;
                double y = 0.0;
                const bool right = node.Ports[p].Side == PortSide::RIGHT;
                getPortAnchor(node, p, right, x, y);
                shape.Pins.push_back({toScreen(x, y), right});
            }
            return shape;
        }

        // Where a pin's stub meets the outline, at the pin's height.
        float outlineEdge(const CompactShape& shape, float y, bool right)
        {
            switch(shape.Form)
            {
            case CompactForm::TRIANGLE:
            {
                // the base on the left; on the right the slope, at the tip in the middle
                const float half = 0.5f * (shape.ShapeMax.y - shape.ShapeMin.y);
                const float off = half > 0.0f ? std::min(std::fabs(y - shape.Centre.y) / half, 1.0f) : 0.0f;
                return right ? shape.ShapeMax.x - (shape.ShapeMax.x - shape.ShapeMin.x) * off : shape.ShapeMin.x;
            }
            case CompactForm::CIRCLE:
            {
                const float dy = std::fabs(y - shape.Centre.y);
                const float dx = dy < shape.Radius ? std::sqrt(shape.Radius * shape.Radius - dy * dy) : 0.0f;
                return right ? shape.Centre.x + dx : shape.Centre.x - dx;
            }
            case CompactForm::BAR:
                return shape.Centre.x;
            case CompactForm::BOX:
                break;
            }
            return right ? shape.ShapeMax.x : shape.ShapeMin.x;
        }

        // The pins' stubs (1 px in `stub`) and the outline: filled with `fill`, stroked in `color` (a combine's bar has no
        // outline but while it is drawn selected, hovered or failing: a rounded box around it).
        void drawCompactOutline(ImDrawList* draw, const CompactShape& shape, ImU32 fill, ImU32 color, ImU32 stub, bool marked, float thickness, float zoom)
        {
            const float line = std::max(1.0f, zoom);
            for(const auto& [at, right] : shape.Pins)
            {
                draw->AddLine(at, ImVec2(outlineEdge(shape, at.y, right), at.y), stub, line);
            }
            switch(shape.Form)
            {
            case CompactForm::TRIANGLE:
            {
                const ImVec2 a(shape.ShapeMin.x, shape.ShapeMin.y);
                const ImVec2 b(shape.ShapeMin.x, shape.ShapeMax.y);
                const ImVec2 c(shape.ShapeMax.x, shape.Centre.y);
                draw->AddTriangleFilled(a, b, c, fill);
                draw->AddTriangle(a, b, c, color, thickness);
                break;
            }
            case CompactForm::CIRCLE:
                draw->AddCircleFilled(shape.Centre, shape.Radius, fill);
                draw->AddCircle(shape.Centre, shape.Radius, color, 0, thickness);
                break;
            case CompactForm::BOX:
                draw->AddRectFilled(shape.ShapeMin, shape.ShapeMax, fill, 3.0f * zoom);
                draw->AddRect(shape.ShapeMin, shape.ShapeMax, color, 3.0f * zoom, thickness);
                break;
            case CompactForm::BAR:
                if(marked)
                {
                    draw->AddRect(shape.ShapeMin, shape.ShapeMax, color, 3.0f * zoom, thickness);
                }
                break;
            }
        }

        // The glyphs of a compact block's symbol inside its outline: a gain's factor, a sum's plus, a product's x, a
        // divide's division sign, a bias's "+ b", a constant's value, "|u|", "min", "max", a combine's bar and its width.
        // Returns the symbol in words, as drawBlockSymbol does (the item's text: "gain -40", "|u|", "u + 0.25").
        std::string drawCompactSymbol(ImDrawList* draw, ImFont* font, float fontSize, bool readable, const Scene& scene, const GraphNode& node, const CompactShape& shape)
        {
            const BlockComponent* block = scene.TryGet<BlockComponent>(node.Handle);
            if(block == nullptr)
            {
                return {};
            }
            const float zoom = fontSize / std::max(ImGui::GetFontSize(), 1.0f);
            const float line = std::max(1.0f, zoom);
            const float glyphSize = SymbolGlyphPixels * zoom;
            const ImU32 color = nodeColors().Detail;
            const auto text = [&](const std::string& shown, const ImVec2& at)
            {
                if(readable)
                {
                    const ImVec2 size = font->CalcTextSizeA(glyphSize, 10000.0f, 0.0f, shown.c_str());
                    draw->PushClipRect(shape.AreaMin, shape.AreaMax, true);
                    draw->AddText(font, glyphSize, ImVec2(at.x - 0.5f * size.x, at.y - 0.5f * size.y), color, shown.c_str());
                    draw->PopClipRect();
                }
            };
            const ImVec2 middle = shape.Centre;
            const float r = shape.Form == CompactForm::CIRCLE ? shape.Radius : 0.3f * std::min(shape.ShapeMax.x - shape.ShapeMin.x, shape.ShapeMax.y - shape.ShapeMin.y);
            switch(block->Kind)
            {
            case BlockKind::GAIN:
            {
                const std::string value = shownValue(block->Gain);
                text(value, ImVec2(shape.ShapeMin.x + 0.38f * (shape.ShapeMax.x - shape.ShapeMin.x), middle.y));
                return "gain " + value;
            }
            case BlockKind::SUM:
            {
                const float c = 0.55f * r;
                draw->AddLine(ImVec2(middle.x - c, middle.y), ImVec2(middle.x + c, middle.y), color, line);
                draw->AddLine(ImVec2(middle.x, middle.y - c), ImVec2(middle.x, middle.y + c), color, line);
                return "sum " + (block->Signs.empty() ? std::string("+") : block->Signs);
            }
            case BlockKind::PRODUCT:
            {
                const float c = 0.4f * r;
                draw->AddLine(ImVec2(middle.x - c, middle.y - c), ImVec2(middle.x + c, middle.y + c), color, line);
                draw->AddLine(ImVec2(middle.x - c, middle.y + c), ImVec2(middle.x + c, middle.y - c), color, line);
                return "product";
            }
            case BlockKind::DIVIDE:
                draw->AddLine(ImVec2(middle.x - 0.5f * r, middle.y), ImVec2(middle.x + 0.5f * r, middle.y), color, line);
                draw->AddCircleFilled(ImVec2(middle.x, middle.y - 0.35f * r), 1.2f * line, color);
                draw->AddCircleFilled(ImVec2(middle.x, middle.y + 0.35f * r), 1.2f * line, color);
                return "u1 / u2";
            case BlockKind::BIAS:
                text(getCompactValueText(scene, node), middle);
                return "u + " + shownValue(block->Bias);
            case BlockKind::CONSTANT:
            {
                const std::string value = shownValue(block->Value);
                text(value, middle);
                return value;
            }
            case BlockKind::ABS:
                text("|u|", middle);
                return "|u|";
            case BlockKind::MIN:
            case BlockKind::MAX:
            {
                const std::string shown = block->Kind == BlockKind::MIN ? "min" : "max";
                text(shown, middle);
                return shown;
            }
            case BlockKind::COMBINE:
            {
                // the bar the inputs' stubs meet, the width right of it above the output's stub
                const float half = 0.5f * (shape.ShapeMax.y - shape.ShapeMin.y);
                draw->AddRectFilled(ImVec2(middle.x - 1.5f * line, middle.y - half), ImVec2(middle.x + 1.5f * line, middle.y + half), color);
                const std::string width = isKnownWidth(node.SignalWidth) ? std::to_string(node.SignalWidth) : std::string("?");
                text(width, ImVec2(middle.x + 0.5f * (shape.AreaMax.x - middle.x), middle.y - 0.6f * glyphSize));
                return "combine " + width;
            }
            default:
                break;
            }
            return {};
        }

        // A compact block's pin text (no label, docs/architecture.md, "Compact blocks"): a sum's sign (its free input's "+" fainter), a
        // divide's x at u1 and division sign at u2, and an element's tag "[e]" - right of a left pin, left of a right one,
        // above its stub.
        void drawCompactPinText(ImDrawList* draw, ImFont* font, float size, const GraphNode& node, const NodePort& port, const ImVec2& at, float zoom, ImU32 color)
        {
            std::string tag;
            std::string sign;
            float alpha = 1.0f;
            if(port.Side == PortSide::LEFT && port.Input >= 0)
            {
                const NodeInput& input = node.Inputs[static_cast<uint64_t>(port.Input)];
                tag = input.Take > 0 ? "[" + std::to_string(input.Take) + "]" : std::string();
                if(node.Block == "sum")
                {
                    sign = input.Label.rfind("- ", 0) == 0 ? "-" : "+";
                    alpha = input.Field == "Block.inputs" ? 0.6f : 1.0f;
                }
                else if(node.Block == "divide")
                {
                    sign = input.Field == "Block.inputs.0" ? "\xC3\x97" : (input.Field == "Block.inputs.1" ? "\xC3\xB7" : "");
                }
            }
            else if(port.Side == PortSide::RIGHT && port.VectorElement > 0)
            {
                tag = "[" + std::to_string(port.VectorElement) + "]";
            }
            const std::string shown = tag + sign;
            if(shown.empty())
            {
                return;
            }
            const float width = font->CalcTextSizeA(size, 10000.0f, 0.0f, shown.c_str()).x;
            const float x = port.Side == PortSide::RIGHT ? at.x - 3.0f * zoom - width : at.x + 4.0f * zoom;
            draw->AddText(font, size, ImVec2(x, at.y - size - 0.5f * zoom), withAlpha(color, alpha), shown.c_str());
        }

        // Cuts a text with "..." so that it fits `room` pixels at `size` (whole UTF-8 characters); false if it fits as it is.
        bool fitText(ImFont* font, float size, std::string& text, float room)
        {
            if(font->CalcTextSizeA(size, 10000.0f, 0.0f, text.c_str()).x <= room)
            {
                return false;
            }
            while(!text.empty() && font->CalcTextSizeA(size, 10000.0f, 0.0f, (text + "...").c_str()).x > room)
            {
                // the last character: its continuation bytes, then its first byte
                while(!text.empty() && (static_cast<uint8_t>(text.back()) & 0xC0) == 0x80)
                {
                    text.pop_back();
                }
                if(!text.empty())
                {
                    text.pop_back();
                }
            }
            text += "...";
            return true;
        }

        float distanceToSegment(const ImVec2& p, const ImVec2& a, const ImVec2& b)
        {
            const float dx = b.x - a.x;
            const float dy = b.y - a.y;
            const float length = dx * dx + dy * dy;
            const float t = length > 0.0f ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length, 0.0f, 1.0f) : 0.0f;
            return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
        }

        // The block palette (docs/architecture.md, "The chain layout and link geometry"): the kinds in six headed sections, in one menu level, each section's
        // heading a label (no item) and a separator between them; `entry` draws one kind's row (or nothing).
        template <typename Entry>
        void drawBlockPalette(const Entry& entry)
        {
            struct Section
            {
                const char* Heading = nullptr;
                std::vector<BlockKind> Kinds;
            };
            static const Section Sections[] = {
                {"Sources", {BlockKind::SOURCE, BlockKind::CONSTANT, BlockKind::PARAMETER, BlockKind::STEP, BlockKind::RAMP, BlockKind::SINE, BlockKind::PULSE, BlockKind::CLOCK}},
                {"Math", {BlockKind::GAIN, BlockKind::BIAS, BlockKind::SUM, BlockKind::PRODUCT, BlockKind::DIVIDE, BlockKind::ABS, BlockKind::MIN, BlockKind::MAX, BlockKind::EXPRESSION, BlockKind::SCRIPT}},
                {"Limits", {BlockKind::SATURATION, BlockKind::DEAD_ZONE, BlockKind::RATE_LIMITER, BlockKind::RELAY, BlockKind::SWITCH}},
                {"Dynamics", {BlockKind::DERIVATIVE, BlockKind::INTEGRATOR, BlockKind::LOW_PASS, BlockKind::PID, BlockKind::UNIT_DELAY, BlockKind::TIME_DELAY, BlockKind::ZOH}},
                {"Vectors", {BlockKind::COMBINE}},
                {"Outputs", {BlockKind::SCOPE, BlockKind::ACTUATOR}},
            };
            const FieldInfo* type = findField(*findComponent("Block"), "kind");
            auto drawSection = [&](const Section& section, bool& first)
            {
                if(!first)
                {
                    ImGui::Separator();
                }
                first = false;
                ImGui::TextDisabled("%s", section.Heading);
                for(const BlockKind kind : section.Kinds)
                {
                    const uint64_t at = static_cast<uint64_t>(kind);
                    if(at < type->EnumValues.size())
                    {
                        entry(kind, type->EnumValues[at]);
                    }
                }
            };
            if(ImGui::BeginTable("##block_palette", 2, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV))
            {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                bool firstLeft = true;
                for(uint64_t i = 0; i < 2; ++i)
                {
                    drawSection(Sections[i], firstLeft);
                }
                ImGui::TableSetColumnIndex(1);
                bool firstRight = true;
                for(uint64_t i = 2; i < std::size(Sections); ++i)
                {
                    drawSection(Sections[i], firstRight);
                }
                ImGui::EndTable();
            }
        }

        // A small label in a rounded box (docs/architecture.md, "The chain layout and link geometry"'s width pill): `text` centred at `at`, the node's colour
        // behind it and a 1 px border.
        void drawPill(ImDrawList* draw, ImFont* font, float size, const ImVec2& at, const std::string& text, ImU32 textColor, ImU32 border, float zoom)
        {
            const ImVec2 extent = font->CalcTextSizeA(size, 10000.0f, 0.0f, text.c_str());
            const ImVec2 min(at.x - 0.5f * extent.x - 4.0f * zoom, at.y - 0.5f * extent.y - 1.0f * zoom);
            const ImVec2 max(at.x + 0.5f * extent.x + 4.0f * zoom, at.y + 0.5f * extent.y + 1.0f * zoom);
            draw->AddRectFilled(min, max, ui::getNodeColors().Body, 0.5f * (max.y - min.y));
            draw->AddRect(min, max, border, 0.5f * (max.y - min.y), 1.0f);
            draw->AddText(font, size, ImVec2(at.x - 0.5f * extent.x, at.y - 0.5f * extent.y), textColor, text.c_str());
        }

        // A ground symbol (docs/architecture.md, "Ground symbols") at a port's anchor, its stem along `direction` (+1 right, -1 left): the
        // stem, a drop straight down from its end, three bars of 14, 9 and 4 units centred on the drop at 6, 9 and 12
        // units below the anchor; a filled dot on the stem for a ground point.
        void drawGroundSymbol(ImDrawList* draw, const ImVec2& anchor, float direction, float zoom, ImU32 color, bool point)
        {
            const float line = 1.5f * std::clamp(zoom, 0.75f, 1.5f);
            const float x = anchor.x + direction * static_cast<float>(SymbolStem) * zoom;
            draw->AddLine(anchor, ImVec2(x, anchor.y), color, line);
            draw->AddLine(ImVec2(x, anchor.y), ImVec2(x, anchor.y + static_cast<float>(SymbolDrop) * zoom), color, line);
            const float bars[3][2] = {{14.0f, 6.0f}, {9.0f, 9.0f}, {4.0f, 12.0f}};
            for(const auto& bar : bars)
            {
                const float y = anchor.y + bar[1] * zoom;
                draw->AddLine(ImVec2(x - 0.5f * bar[0] * zoom, y), ImVec2(x + 0.5f * bar[0] * zoom, y), color, line);
            }
            if(point)
            {
                draw->AddCircleFilled(ImVec2(anchor.x + direction * 0.5f * static_cast<float>(SymbolStem) * zoom, anchor.y), 1.5f * zoom + 0.5f, color);
            }
        }

        // A filled triangle at `tip`, pointing from `from` to it.
        void drawArrowhead(ImDrawList* draw, const ImVec2& from, const ImVec2& tip, float size, ImU32 color)
        {
            const float dx = tip.x - from.x;
            const float dy = tip.y - from.y;
            const float length = std::hypot(dx, dy);
            if(length <= 0.0f)
            {
                return;
            }
            const float ux = dx / length;
            const float uy = dy / length;
            const ImVec2 back(tip.x - ux * size, tip.y - uy * size);
            draw->AddTriangleFilled(tip, ImVec2(back.x - uy * 0.5f * size, back.y + ux * 0.5f * size), ImVec2(back.x + uy * 0.5f * size, back.y - ux * 0.5f * size), color);
        }

        // A port (docs/architecture.md, "The chain layout and link geometry"): physical - a circle with a ring of the canvas's colour, filled while linked, a
        // ring while free; a field row or a parameter's value - a diamond; a block's input - a triangle into the node,
        // its output - a triangle out of it.
        void drawPort(ImDrawList* draw, const NodePort& port, const ImVec2& at, float radius, ImU32 color, bool linked, ImU32 canvas, float zoom)
        {
            switch(port.Kind)
            {
            case PortKind::PHYSICAL:
                draw->AddCircleFilled(at, radius + 1.5f * std::min(zoom, 1.0f), canvas);
                if(linked)
                {
                    draw->AddCircleFilled(at, radius, color);
                }
                else
                {
                    draw->AddCircle(at, radius - 0.75f, color, 0, 1.5f);
                }
                return;
            case PortKind::FIELD:
            case PortKind::PARAMETER:
                if(linked)
                {
                    draw->AddQuadFilled(ImVec2(at.x - radius, at.y), ImVec2(at.x, at.y - radius), ImVec2(at.x + radius, at.y), ImVec2(at.x, at.y + radius), color);
                }
                else
                {
                    draw->AddQuad(ImVec2(at.x - radius, at.y), ImVec2(at.x, at.y - radius), ImVec2(at.x + radius, at.y), ImVec2(at.x, at.y + radius), color, 1.5f);
                }
                return;
            case PortKind::GROUP:
                // a group's boundary port: drawn by drawBoundaryPort
                return;
            case PortKind::SIGNAL_MENU:
                // the "signals" row: a ring triangle with a "+" in front of it
                draw->AddTriangle(ImVec2(at.x - radius, at.y - radius), ImVec2(at.x - radius, at.y + radius), ImVec2(at.x + radius, at.y), color, 1.5f);
                draw->AddLine(ImVec2(at.x - 3.2f * radius, at.y), ImVec2(at.x - 1.6f * radius, at.y), color, 1.5f);
                draw->AddLine(ImVec2(at.x - 2.4f * radius, at.y - 0.8f * radius), ImVec2(at.x - 2.4f * radius, at.y + 0.8f * radius), color, 1.5f);
                return;
            case PortKind::SIGNAL:
            case PortKind::BLOCK_INPUT:
            case PortKind::BLOCK_OUTPUT:
                if(port.Width > 1)
                {
                    // a whole vector's port: a doubled outline (docs/architecture.md, "The chain layout and link geometry")
                    draw->AddTriangle(ImVec2(at.x - radius - 2.0f, at.y - radius - 2.5f), ImVec2(at.x - radius - 2.0f, at.y + radius + 2.5f), ImVec2(at.x + radius + 2.5f, at.y), color, 1.0f);
                }
                if(linked)
                {
                    draw->AddTriangleFilled(ImVec2(at.x - radius, at.y - radius), ImVec2(at.x - radius, at.y + radius), ImVec2(at.x + radius, at.y), color);
                }
                else
                {
                    draw->AddTriangle(ImVec2(at.x - radius, at.y - radius), ImVec2(at.x - radius, at.y + radius), ImVec2(at.x + radius, at.y), color, 1.5f);
                }
                return;
            }
        }

        // A collapsed group's boundary port (docs/architecture.md, "Groups"): a physical or ground port as a physical one, a value
        // coming in as a block's input, a value going out as a block's output.
        void drawBoundaryPort(ImDrawList* draw, const NodePort& port, BoundaryKind kind, const ImVec2& at, float radius, bool linked, ImU32 canvas, float zoom)
        {
            NodePort shown = port;
            shown.Kind = kind == BoundaryKind::VALUE_IN ? PortKind::BLOCK_INPUT : (kind == BoundaryKind::VALUE_OUT ? PortKind::BLOCK_OUTPUT : PortKind::PHYSICAL);
            const ImU32 color = kind == BoundaryKind::VALUE_IN || kind == BoundaryKind::VALUE_OUT ? nodeColors().LinkSignal : nodeColors().LinkPhysical;
            drawPort(draw, shown, at, radius, color, linked, canvas, zoom);
        }

        // The kind's colour of a node (the theme's kind.* tokens) and its icon.
        ui::Kind kindOf(const GraphNode& node)
        {
            switch(node.Role)
            {
            case NodeRole::BODY:
                return node.Ground ? ui::Kind::GROUND : ui::Kind::BODY;
            case NodeRole::JOINT:
                return ui::Kind::JOINT;
            case NodeRole::SPRING_DAMPER:
            case NodeRole::FORCE:
                return ui::Kind::FORCE;
            case NodeRole::DRIVER:
                return ui::Kind::DRIVER;
            case NodeRole::SENSOR:
                return ui::Kind::SENSOR;
            case NodeRole::BLOCK:
                return ui::Kind::BLOCK;
            case NodeRole::PARAMETER:
                return ui::Kind::PARAMETER;
            case NodeRole::GROUP:
                return ui::Kind::GROUP;
            case NodeRole::OTHER:
                break;
            }
            return ui::Kind::SCENE;
        }

        ui::Icon iconOf(const Scene& scene, const GraphNode& node)
        {
            switch(node.Role)
            {
            case NodeRole::BODY:
                return node.Ground ? ui::Icon::GROUND : ui::Icon::BODY;
            case NodeRole::JOINT:
            {
                const JointComponent* joint = scene.TryGet<JointComponent>(node.Handle);
                return joint != nullptr ? ui::jointIcon(joint->Type) : ui::Icon::JOINT;
            }
            case NodeRole::SPRING_DAMPER:
                return ui::Icon::SPRING_DAMPER;
            case NodeRole::FORCE:
            {
                const ForceComponent* force = scene.TryGet<ForceComponent>(node.Handle);
                return force != nullptr ? ui::forceIcon(force->Type) : ui::Icon::GRAVITY;
            }
            case NodeRole::DRIVER:
                return ui::Icon::DRIVER;
            case NodeRole::SENSOR:
                return ui::Icon::SENSOR;
            case NodeRole::BLOCK:
            {
                const BlockComponent* block = scene.TryGet<BlockComponent>(node.Handle);
                return block != nullptr ? ui::blockIcon(block->Kind) : ui::Icon::BLOCK;
            }
            case NodeRole::PARAMETER:
                return ui::Icon::PARAMETER;
            case NodeRole::GROUP:
                return ui::Icon::GROUP;
            case NodeRole::OTHER:
                break;
            }
            return ui::Icon::SCENE;
        }

        // The header's second line (as the model tree's detail, short): a body's mass or "ground", a joint's type, a
        // spring's stiffness, a driver's coordinate, "sensor", a block's kind and value, "parameter" (its value is its row).
        std::string detailOf(const Scene& scene, const GraphNode& node)
        {
            const SimSettings& settings = scene.GetSettings();
            switch(node.Role)
            {
            case NodeRole::BODY:
            {
                const BodyComponent* body = scene.TryGet<BodyComponent>(node.Handle);
                const std::string unit = getUnitLabel(UnitKind::MASS, settings);
                return body == nullptr || body->Ground ? std::string("ground") : ui::shortNumber(body->Mass) + (unit.empty() ? "" : " " + ui::formatUnit(unit));
            }
            case NodeRole::JOINT:
            {
                const JointComponent* joint = scene.TryGet<JointComponent>(node.Handle);
                return joint != nullptr ? ui::enumName("Joint", "type", static_cast<int64_t>(joint->Type)) + " joint" : node.Kind;
            }
            case NodeRole::SPRING_DAMPER:
            {
                const SpringDamperComponent* spring = scene.TryGet<SpringDamperComponent>(node.Handle);
                const std::string unit = getUnitLabel(UnitKind::STIFFNESS, settings);
                return spring != nullptr ? "k " + ui::shortNumber(spring->Stiffness) + (unit.empty() ? "" : " " + ui::formatUnit(unit)) : node.Kind;
            }
            case NodeRole::FORCE:
            {
                const ForceComponent* force = scene.TryGet<ForceComponent>(node.Handle);
                return force != nullptr ? ui::forceDetail(*force, settings) : node.Kind;
            }
            case NodeRole::DRIVER:
            {
                const DriverComponent* driver = scene.TryGet<DriverComponent>(node.Handle);
                return driver != nullptr ? "driver of " + ui::enumName("Driver", "coordinate", static_cast<int64_t>(driver->Coordinate)) : node.Kind;
            }
            case NodeRole::SENSOR:
                return "sensor";
            case NodeRole::BLOCK:
            {
                const BlockComponent* block = scene.TryGet<BlockComponent>(node.Handle);
                return block != nullptr ? ui::blockDetail(*block) : node.Kind;
            }
            case NodeRole::PARAMETER:
                return "parameter";
            case NodeRole::GROUP:
                return node.Kind;
            case NodeRole::OTHER:
                break;
            }
            return node.Kind;
        }

        // What an output's pin holds, in words, for a reader of the items: a name, or why there is no link.
        std::string outputState(const NodeGraph& graph, const NodeOutput& output)
        {
            std::string state = output.Target.IsNil() ? "(none)" : output.TargetNode < 0 ? "(missing)"
                                                               : !output.Fits            ? "(wrong kind) " + graph.Nodes[static_cast<uint64_t>(output.TargetNode)].Name
                                                                                         : graph.Nodes[static_cast<uint64_t>(output.TargetNode)].Name;
            // an actuator on a parameter links to the parameter's node
            if(!output.Parameter.empty())
            {
                state = output.TargetNode >= 0 ? "= " + output.Parameter.substr(0, 64) : "(missing) " + output.Parameter.substr(0, 64);
            }
            // a link to an attachment point: "<body>/<point>"
            if(output.Fits && !output.Point.IsNil() && output.TargetNode >= 0 && output.TargetInput >= 0)
            {
                state += "/" + graph.Nodes[static_cast<uint64_t>(output.TargetNode)].Inputs[static_cast<uint64_t>(output.TargetInput)].Label;
            }
            return state;
        }

        bool isBodyPort(const NodeGraph& graph, PortRef ref)
        {
            if(ref.Node < 0 || ref.Port < 0)
            {
                return false;
            }
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(ref.Node)];
            return node.Role == NodeRole::BODY && node.Ports[static_cast<uint64_t>(ref.Port)].Kind == PortKind::PHYSICAL;
        }

        // A port as node.connect takes it.
        Json portJson(const GraphNode& node, const std::string& port)
        {
            Json json = Json::object();
            if(node.Role == NodeRole::GROUP)
            {
                json["group"] = node.Name;
            }
            else if(node.Parameter.empty())
            {
                json["entity"] = node.Id.ToString();
            }
            else
            {
                json["parameter"] = node.Parameter;
            }
            json["port"] = port;
            return json;
        }

        // Where a link dragged from `from` and released over the node `over` goes: the port under the pointer, or -
        // over the node elsewhere - a body's row under the pointer (a point's, else the frame), a parameter's value
        // only onto the field row under the pointer, a block's output into the input row under the pointer or the
        // free input, otherwise the first of the node's ports (those of the row under the pointer first) that takes
        // it. `join`: a body's port onto another body's (the quick-connect menu joins them). `reason` is the message
        // where nothing fits (the words of the drops of the pins of before, for the same cases).
        struct Drop
        {
            PortRef Target;
            bool Join = false;
            PortRef JoinPort;
            std::string Reason;
        };
        Drop resolveDrop(const Scene& scene, const NodeGraph& graph, PortRef from, int32_t over, int32_t overPort, double y)
        {
            Drop drop;
            const GraphNode& node = graph.Nodes[static_cast<uint64_t>(over)];
            const GraphNode& start = graph.Nodes[static_cast<uint64_t>(from.Node)];
            const NodePort& dragged = start.Ports[static_cast<uint64_t>(from.Port)];
            const auto tryPort = [&](int32_t port, std::string& reason)
            {
                Connection connection;
                if(planConnection(scene, graph, from, {over, port}, connection, reason))
                {
                    drop.Target = {over, port};
                    return true;
                }
                if(isBodyPort(graph, from) && isBodyPort(graph, {over, port}))
                {
                    drop.Join = true;
                    drop.JoinPort = {over, port};
                    return true;
                }
                return false;
            };
            // the row under the pointer; on a compact block the row of a left pin within a quarter of the pin pitch of
            // it, else none (a drop on its body goes to its free input: docs/architecture.md, "Compact blocks")
            double row = std::floor((y - node.Y - NodeTitleHeight) / NodeRowHeight);
            if(node.Compact)
            {
                row = -1.0;
                double nearest = 0.25 * CompactPinPitch;
                for(uint32_t p = 0; p < node.Ports.size(); ++p)
                {
                    const double distance = std::fabs(node.Y + getPortOffset(node, static_cast<int32_t>(p)) - y);
                    if(node.Ports[p].Side == PortSide::LEFT && distance < nearest)
                    {
                        nearest = distance;
                        row = static_cast<double>(node.Ports[p].Row);
                    }
                }
            }
            std::string reason;
            if(node.Role == NodeRole::GROUP && overPort < 0)
            {
                // a collapsed group takes a link only at a physical boundary port (docs/architecture.md, "Groups")
                drop.Reason = "no link: expand the group to connect inside it";
                return drop;
            }
            if(overPort >= 0)
            {
                if(!tryPort(overPort, reason))
                {
                    drop.Reason = dragged.Kind == PortKind::PARAMETER ? std::string("no binding: drop the parameter on the row of a field (Fields shows a field of the selected node as a pin)") : "no link: " + reason;
                }
                return drop;
            }
            std::vector<int32_t> candidates;
            // (a parameter's value goes onto the field row under the pointer, also on a body: the next branch)
            if(node.Role == NodeRole::BODY && dragged.Kind != PortKind::PARAMETER)
            {
                // the row under the pointer if it is a point's, else the frame
                int32_t frame = -1;
                for(uint32_t p = 0; p < node.Ports.size(); ++p)
                {
                    if(node.Ports[p].Kind != PortKind::PHYSICAL)
                    {
                        continue;
                    }
                    frame = node.Ports[p].Name == "frame" ? static_cast<int32_t>(p) : frame;
                    if(node.Ports[p].Name != "frame" && static_cast<double>(node.Ports[p].Row) == row)
                    {
                        candidates.push_back(static_cast<int32_t>(p));
                    }
                }
                if(candidates.empty() && frame >= 0)
                {
                    candidates.push_back(frame);
                }
            }
            else if(dragged.Kind == PortKind::PARAMETER)
            {
                for(uint32_t p = 0; p < node.Ports.size(); ++p)
                {
                    if(node.Ports[p].Kind == PortKind::FIELD && static_cast<double>(node.Ports[p].Row) == row)
                    {
                        candidates.push_back(static_cast<int32_t>(p));
                    }
                }
            }
            else if(dragged.Kind == PortKind::BLOCK_OUTPUT || dragged.Kind == PortKind::SIGNAL)
            {
                int32_t free = -1;
                for(uint32_t p = 0; p < node.Ports.size(); ++p)
                {
                    if(node.Ports[p].Kind != PortKind::BLOCK_INPUT || node.Ports[p].Name == "source")
                    {
                        continue;
                    }
                    free = node.Ports[p].Name == "in" ? static_cast<int32_t>(p) : free;
                    if(node.Ports[p].Name != "in" && static_cast<double>(node.Ports[p].Row) == row)
                    {
                        candidates.push_back(static_cast<int32_t>(p));
                    }
                }
                if(candidates.empty() && free >= 0)
                {
                    candidates.push_back(free);
                }
            }
            else
            {
                for(const bool inRow : {true, false})
                {
                    for(uint32_t p = 0; p < node.Ports.size(); ++p)
                    {
                        if((static_cast<double>(node.Ports[p].Row) == row) == inRow)
                        {
                            candidates.push_back(static_cast<int32_t>(p));
                        }
                    }
                }
            }
            std::string first;
            for(const int32_t port : candidates)
            {
                if(tryPort(port, reason))
                {
                    return drop;
                }
                first = first.empty() ? reason : first;
            }
            // nothing takes it: the reason, in the words of the drops of before
            const bool element = dragged.Kind == PortKind::PHYSICAL && dragged.Output >= 0 && start.Block.empty();
            if(element && node.Role != NodeRole::BODY)
            {
                const NodeOutput& output = start.Outputs[static_cast<uint64_t>(dragged.Output)];
                drop.Reason = "no link: " + getPinName(output) + " needs a " + (output.Asks.empty() ? std::string("node") : output.Asks) + ", and '" + node.Name.substr(0, 64) + "' has no " + (output.Asks.empty() ? std::string("such") : output.Asks) + " component";
            }
            else if(dragged.Kind == PortKind::BLOCK_OUTPUT && node.Block.empty())
            {
                drop.Reason = "no link: a block's output goes into another block that takes inputs (a free pin, or the input row to replace)";
            }
            else if(dragged.Kind == PortKind::SIGNAL && node.Block.empty())
            {
                drop.Reason = "no link: a signal goes into a block that takes inputs (a free pin, or the input row to replace)";
            }
            else if(dragged.Kind == PortKind::PARAMETER)
            {
                drop.Reason = "no binding: drop the parameter on the row of a field (Fields shows a field of the selected node as a pin)";
            }
            else if(dragged.Name == "source" && (!node.Block.empty() || !node.Parameter.empty()))
            {
                drop.Reason = "no link: a source reads a body, a joint, a driver, a spring-damper or a point of interest - drop it on that entity's node";
            }
            else
            {
                drop.Reason = "no link: " + (first.empty() ? std::string("'") + node.Name.substr(0, 64) + "' has no port that takes it" : first);
            }
            return drop;
        }
    }

    void NodeEditorPanel::DrawCreateMenu(UiContext& context)
    {
        // One entry per component that makes a node, from the reflection table; a component with a "ground" flag
        // also offers the ground, one with a "type" its types (greyed where the model kind has none). The entity
        // is created by entity.create, as the hierarchy's menu does.
        const ModeMask mode = context.GetScene().GetMode();
        const auto create = [this, &context](const std::string& name, const char* component, Json fields)
        {
            Json params = Json::object();
            params["name"] = name;
            params["select"] = true;
            params["components"] = Json::object();
            params["components"][component] = std::move(fields);
            if(mCreateAtPointer)
            {
                Json layout = Json::object();
                layout["x"] = mCreateX;
                layout["y"] = mCreateY;
                params["components"]["NodeLayout"] = std::move(layout);
            }
            context.Run("entity.create", std::move(params));
        };
        for(const ComponentInfo& component : getComponentTable())
        {
            if(!makesNode(component))
            {
                continue;
            }
            const std::string item = "nodes/create/" + snakeCase(component.Name);
            const std::string label = spacedName(component.Name);
            //a joint's types, a block's kinds (the palette of blocks: headed sections, docs/architecture.md, "The chain layout and link geometry")
            const FieldInfo* type = findField(component, "type") != nullptr ? findField(component, "type") : findField(component, "kind");
            if(type != nullptr && type->Type == FieldType::ENUM && std::string_view(component.Name) == "Block")
            {
                if(ImGui::BeginMenu(label.c_str()))
                {
                    drawBlockPalette([&](BlockKind kind, const EnumValueInfo& value)
                                     {
                                         if(context.MenuItem(item + "/" + value.Name, getEnumValueLabel(value).c_str(), nullptr, false, (value.Modes & mode) != 0, ui::getIconGlyphText(ui::blockIcon(kind))))
                                         {
                                             Json fields = Json::object();
                                             fields[type->Name] = value.Name;
                                             if(kind == BlockKind::SCRIPT)
                                             {
                                                 fields["script_code"] = ui::DefaultScriptBlockCode;
                                             }
                                             create(std::string(value.Name) + " block", component.Name, std::move(fields));
                                         }
                                     });
                    ImGui::EndMenu();
                }
                context.Item(item, label);
                continue;
            }
            if(type != nullptr && type->Type == FieldType::ENUM && std::string_view(component.Name) == "Force")
            {
                if(ImGui::BeginMenu(label.c_str()))
                {
                    for(uint64_t i = 0; i < type->EnumValues.size(); ++i)
                    {
                        const EnumValueInfo& value = type->EnumValues[i];
                        const ForceType forceType = static_cast<ForceType>(i);
                        const std::string entryLabel = getEnumValueLabel(value);
                        if(context.MenuItem(item + "/" + value.Name, entryLabel.c_str(), nullptr, false, (value.Modes & mode) != 0, ui::getIconGlyphText(ui::forceIcon(forceType))))
                        {
                            Json fields = Json::object();
                            fields[type->Name] = value.Name;
                            create(entryLabel, component.Name, std::move(fields));
                        }
                    }
                    ImGui::EndMenu();
                }
                context.Item(item, label);
                continue;
            }
            if(type != nullptr && type->Type == FieldType::ENUM)
            {
                if(ImGui::BeginMenu(label.c_str()))
                {
                    for(const EnumValueInfo& value : type->EnumValues)
                    {
                        if(context.MenuItem(item + "/" + value.Name, value.Name, nullptr, false, (value.Modes & mode) != 0))
                        {
                            Json fields = Json::object();
                            fields[type->Name] = value.Name;
                            std::string lower = label;
                            lower[0] = static_cast<char>(lower[0] >= 'A' && lower[0] <= 'Z' ? lower[0] - 'A' + 'a' : lower[0]);
                            create(std::string(value.Name) + " " + lower, component.Name, std::move(fields));
                        }
                    }
                    ImGui::EndMenu();
                }
                context.Item(item, label);
                continue;
            }
            if(context.MenuItem(item, label.c_str()))
            {
                create(label, component.Name, Json::object());
            }
            if(const FieldInfo* ground = findField(component, "ground"); ground != nullptr && ground->Type == FieldType::BOOL)
            {
                if(context.MenuItem("nodes/create/ground", "Ground"))
                {
                    Json fields = Json::object();
                    fields["ground"] = true;
                    create("Ground", component.Name, std::move(fields));
                }
            }
        }
    }

    void NodeEditorPanel::DrawScopePreview(UiContext& context, ImDrawList* draw, const GraphNode& node, const ImVec2& min, const ImVec2& max, const std::string& name, bool visible)
    {
        draw->AddRectFilled(min, max, nodeColors().Screen, 2.0f);
        draw->AddRect(min, max, nodeColors().Border, 2.0f);
        // a node off the canvas's view costs nothing: its preview is made only where it is seen (rule 20)
        if(!visible)
        {
            context.ItemRect(name + "/preview", min, max, false, false, "not shown");
            return;
        }
        ScopeDefinition scope;
        if(!makeScopeDefinition(context.GetScene(), context.GetSession().GetBlockWidths(), node.Handle, scope))
        {
            return;
        }
        const EditorSession& session = context.GetSession();
        const SimRunner& runner = session.GetSimRunner();
        const SimState runState = runner.GetState();
        const bool runActive = runState == SimState::RUNNING || runState == SimState::PAUSED;
        const std::shared_ptr<SimRecording> recording = runner.GetRecording();
        const bool recordingEmpty = recording == nullptr || recording->GetSampleCount() == 0;
        const ScopeRing* ring = (runActive && (!runner.IsRecording() || recordingEmpty) && session.GetBlockRun() != nullptr) ? session.GetBlockRun()->FindScopeRing(node.Id) : nullptr;
        const bool useRing = ring != nullptr && ring->Count > 0 && ring->Width > 0;

        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        std::vector<PlotSeries> series;
        double from = 0.0;
        double to = 0.0;
        bool hasWindow = false;
        if(useRing)
        {
            ScopeRingCache* ringCache = nullptr;
            for(ScopeRingCache& entry : mScopeRingCaches)
            {
                if(entry.Entity == node.Id)
                {
                    ringCache = &entry;
                    break;
                }
            }
            if(ringCache == nullptr)
            {
                if(mScopeRingCaches.size() >= MaxScopeTabs)
                {
                    mScopeRingCaches.erase(mScopeRingCaches.begin());
                }
                mScopeRingCaches.push_back(ScopeRingCache{node.Id});
                ringCache = &mScopeRingCaches.back();
            }
            if(ringCache->Source != ring || ringCache->WriteCount != ring->WriteCount)
            {
                ring->CopyOrdered(ringCache->Times, ringCache->Flat);
                const uint32_t width = ring->Width;
                const uint64_t samples = ringCache->Times.size();
                ringCache->Channels.resize(width);
                for(uint32_t ch = 0; ch < width; ++ch)
                {
                    ringCache->Channels[ch].resize(samples);
                    for(uint64_t s = 0; s < samples; ++s)
                    {
                        ringCache->Channels[ch][s] = ringCache->Flat[s * width + ch];
                    }
                }
                ringCache->Source = ring;
                ringCache->WriteCount = ring->WriteCount;
            }
            if(!ringCache->Times.empty())
            {
                to = ringCache->Times.back();
                from = scope.Span > 0.0 ? std::max(ringCache->Times.front(), to - scope.Span) : ringCache->Times.front();
                hasWindow = true;
            }
            series.resize(scope.Plot.Curves.size());
            for(uint32_t k = 0; k < scope.Plot.Curves.size(); ++k)
            {
                series[k].Label = scope.Plot.Curves[k].Label.empty() ? scope.Plot.Curves[k].Signal : scope.Plot.Curves[k].Label;
                series[k].Color = scope.Plot.Curves[k].Color;
                if(k < ringCache->Channels.size() && !ringCache->Times.empty())
                {
                    series[k].X = &ringCache->Times;
                    series[k].Y = &ringCache->Channels[k];
                }
            }
        }
        else
        {
            resolvePlot(cache, scope.Plot, series);
            hasWindow = getScopeWindow(cache, scope, from, to);
        }
        std::string shown = "no results";
        if(hasWindow)
        {
            // the points of every curve, then their common range of values
            std::vector<std::vector<double>> xs(series.size());
            std::vector<std::vector<double>> ys(series.size());
            double low = 0.0;
            double high = 0.0;
            bool any = false;
            uint32_t points = 0;
            for(uint32_t k = 0; k < series.size(); ++k)
            {
                collectScopePreview(series[k], from, to, xs[k], ys[k]);
                points += static_cast<uint32_t>(xs[k].size());
                for(const double value : ys[k])
                {
                    low = any ? std::min(low, value) : value;
                    high = any ? std::max(high, value) : value;
                    any = true;
                }
            }
            const double width = to > from ? to - from : 1.0;
            const double height = high > low ? high - low : 1.0;
            const float inset = 3.0f;
            draw->PushClipRect(min, max, true);
            for(uint32_t k = 0; k < series.size(); ++k)
            {
                std::vector<ImVec2> line;
                for(uint64_t n = 0; n < xs[k].size(); ++n)
                {
                    const float x = min.x + inset + static_cast<float>((xs[k][n] - from) / width) * (max.x - min.x - 2.0f * inset);
                    const float y = max.y - inset - static_cast<float>((ys[k][n] - low) / height) * (max.y - min.y - 2.0f * inset);
                    line.push_back(ImVec2(x, y));
                }
                const uint32_t color = series[k].Color;
                if(line.size() >= 2)
                {
                    draw->AddPolyline(line.data(), static_cast<int32_t>(line.size()), IM_COL32((color >> 16) & 0xff, (color >> 8) & 0xff, color & 0xff, 255), 1.5f);
                }
            }
            draw->PopClipRect();
            char text[160];
            std::snprintf(text, sizeof(text), "%u points of %u curves, t %.6g to %.6g", points, static_cast<uint32_t>(series.size()), from, to);
            shown = text;
        }
        context.ItemRect(name + "/preview", min, max, visible, false, shown);
    }

    void NodeEditorPanel::DrawFieldsMenu(UiContext& context, const Uuid& id)
    {
        // Every field of the entity's components that can be bound, and each component of a vector: checked while
        // its node shows it (node.expose toggles it). A bound field is a pin either way.
        const Scene& scene = context.GetScene();
        const Entity entity = scene.FindEntity(id);
        if(entity == NullEntity)
        {
            return;
        }
        const NodeLayoutComponent* layout = scene.TryGet<NodeLayoutComponent>(entity);
        const BindingsComponent* bindings = scene.TryGet<BindingsComponent>(entity);
        bool any = false;
        for(const ComponentInfo& component : getComponentTable())
        {
            if(component.Singleton || !scene.HasComponent(entity, component))
            {
                continue;
            }
            for(const FieldInfo& field : component.Fields)
            {
                if(field.Binding == FieldBinding::NONE)
                {
                    continue;
                }
                for(int32_t axis = -1; axis < (field.Type == FieldType::VEC3 ? 3 : 0); ++axis)
                {
                    const std::string key = makeBindingKey(component, field, axis);
                    bool exposed = false;
                    for(const Property& property : layout != nullptr ? layout->Exposed : PropertyList())
                    {
                        exposed = exposed || property.Name == key;
                    }
                    const std::string* bound = bindings != nullptr ? findBinding(*bindings, key) : nullptr;
                    const std::string label = key + (bound != nullptr ? "  (= " + *bound + ")" : std::string()) + (field.Binding == FieldBinding::START ? "  start" : "");
                    if(context.MenuItem("nodes/fields/" + key, label.c_str(), nullptr, exposed))
                    {
                        Json params = Json::object();
                        params["entity"] = id.ToString();
                        params["field"] = key;
                        params["exposed"] = !exposed;
                        context.Run("node.expose", std::move(params));
                    }
                    any = true;
                }
            }
        }
        if(!any)
        {
            ImGui::TextDisabled("no field of this node can be bound");
            context.Item("nodes/fields/none", "no field of this node can be bound");
        }
    }

    void NodeEditorPanel::OpenQuickMenu(const GraphNode& from, const std::string& port, const GraphNode* to, const std::string& toPort, double x, double y)
    {
        mQuickNode = from.Id;
        mQuickParameter = from.Parameter;
        mQuickPort = port;
        mQuickTo = to != nullptr ? to->Id : Uuid();
        mQuickToPort = to != nullptr ? toPort : std::string();
        mQuickX = x;
        mQuickY = y;
        mQuickFilter.clear();
        mQuickTake = 0;
        mQuickOpen = true;
    }

    void NodeEditorPanel::DrawSignalsMenu(UiContext& context)
    {
        // Every property of the node's signals (a whole one of more than one variable, then its elements, in a
        // submenu-free list): checked while its port is shown, disabled while it has a link - the same state and
        // command as the Signals of Properties (node.show_port).
        const int32_t index = findGraphNode(mGraph, mSignalsNode);
        if(index < 0 || mGraph.Nodes[static_cast<uint64_t>(index)].Signals.empty())
        {
            ImGui::CloseCurrentPopup();
            return;
        }
        const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(index)];
        uint32_t earlier = 0;
        for(int32_t i = 0; i < index; ++i)
        {
            earlier += mGraph.Nodes[static_cast<uint64_t>(i)].Parameter.empty() && mGraph.Nodes[static_cast<uint64_t>(i)].Name == node.Name ? 1 : 0;
        }
        const std::string prefix = "nodes/" + node.Name + (earlier > 0 ? "#" + std::to_string(earlier + 1) : std::string()) + "/signals/menu/";
        const std::string title = "Signals of " + node.Name;
        ImGui::TextDisabled("%s", title.c_str());
        context.Item(prefix.substr(0, prefix.size() - 1), title, false);
        ImGui::Separator();
        const auto entry = [&](const std::string& quantity, const std::string& label)
        {
            const std::string port = "signal/" + quantity;
            const int32_t shown = findPort(node, port);
            const bool linked = shown >= 0 && !node.Ports[static_cast<uint64_t>(shown)].Enabled;
            //(the item's text says whether it is checked: "[x] <label>")
            const bool chosen = ImGui::MenuItem(label.c_str(), nullptr, shown >= 0, !linked);
            context.Item(prefix + port, std::string(shown >= 0 ? "[x] " : "[ ] ") + label, !linked);
            if(chosen)
            {
                Json params = Json::object();
                params["entity"] = node.Id.ToString();
                params["port"] = port;
                params["shown"] = shown < 0;
                context.Run("node.show_port", std::move(params));
            }
        };
        for(const SignalProperty& property : node.Signals)
        {
            if(property.Variables.size() > 1)
            {
                entry(property.Name, property.Name + " (" + std::to_string(property.Variables.size()) + " values)");
            }
            for(const SignalVariable& variable : property.Variables)
            {
                entry(property.Name + "." + variable.Name, (property.Variables.size() > 1 ? "    " : "") + property.Name + "." + variable.Name);
            }
        }
    }

    void NodeEditorPanel::DrawQuickMenu(UiContext& context)
    {
        // The entries of docs/architecture.md, "Quick-connect" for the port the link came from (with docs/architecture.md, "Signal ports and folded sources": a
        // signal port's and the "signals" row's, the Take row of a whole vector port): each creates and links in one
        // step (node.create_linked, the new node at the release point) or links to what is there (node.connect).
        const Scene& scene = context.GetScene();
        const int32_t index = mQuickParameter.empty() ? findGraphNode(mGraph, mQuickNode) : findParameterNode(mGraph, mQuickParameter);
        if(index < 0)
        {
            ImGui::CloseCurrentPopup();
            return;
        }
        // the port: one the node shows, or one it offers (a signal chosen from the "signals" row's list)
        NodeGraph offered;
        offered.Nodes.push_back(mGraph.Nodes[static_cast<uint64_t>(index)]);
        const int32_t portIndex = offerPort(offered, 0, mQuickPort);
        if(portIndex < 0)
        {
            ImGui::CloseCurrentPopup();
            return;
        }
        const GraphNode& node = offered.Nodes[0];
        const NodePort& port = node.Ports[static_cast<uint64_t>(portIndex)];
        const ModeMask mode = scene.GetMode();
        // a whole vector port: the element taken (0: all of it); the port a link of that element starts at
        const bool whole = (port.Kind == PortKind::SIGNAL || port.Kind == PortKind::BLOCK_OUTPUT) && port.VectorElement == 0 && port.Width > 1;
        const uint32_t take = whole && mQuickTake <= port.Width ? mQuickTake : 0;
        std::string takenPort = mQuickPort;
        if(take > 0 && port.Kind == PortKind::BLOCK_OUTPUT)
        {
            takenPort = getElementPortName(take);
        }
        else if(take > 0)
        {
            const SignalProperty* property = findSignalProperty(node.Signals, port.Quantity);
            takenPort = property != nullptr ? "signal/" + port.Quantity + "." + property->Variables[take - 1].Name : mQuickPort;
        }
        const Json from = portJson(node, mQuickPort);
        const Json at = Json::array({mQuickX, mQuickY});
        bool any = false;
        const auto create = [&](const std::string& suffix, const std::string& label, ui::Icon icon, Json what, bool withTo)
        {
            any = true;
            if(context.MenuItem("nodes/quick/" + suffix, label.c_str(), nullptr, false, true, ui::getIconGlyphText(icon)))
            {
                Json params = Json::object();
                params["from"] = from;
                params["create"] = std::move(what);
                params["at"] = at;
                if(take > 0)
                {
                    params["take"] = take;
                }
                if(withTo)
                {
                    Json to = Json::object();
                    to["entity"] = mQuickTo.ToString();
                    to["port"] = mQuickToPort;
                    params["to"] = std::move(to);
                }
                context.Run("node.create_linked", std::move(params));
            }
        };
        const auto connect = [&](const std::string& suffix, const std::string& label, ui::Icon icon, const GraphNode& other, const std::string& otherPort)
        {
            any = true;
            if(context.MenuItem("nodes/quick/" + suffix, label.c_str(), nullptr, false, true, ui::getIconGlyphText(icon)))
            {
                Json params = Json::object();
                params["from"] = portJson(node, takenPort);
                params["to"] = portJson(other, otherPort);
                context.Run("node.connect", std::move(params));
            }
        };
        const auto kind = [](const char* name, const std::string& type = std::string())
        {
            Json what = Json::object();
            what["kind"] = name;
            if(!type.empty())
            {
                what["type"] = type;
            }
            return what;
        };
        // the joints of the model's kind
        const auto joints = [&](bool withTo)
        {
            const FieldInfo* type = findField(*findComponent("Joint"), "type");
            for(uint64_t i = 0; i < type->EnumValues.size(); ++i)
            {
                const EnumValueInfo& value = type->EnumValues[i];
                if((value.Modes & mode) != 0)
                {
                    create("joint/" + std::string(value.Name), getEnumValueLabel(value) + " joint", ui::jointIcon(static_cast<JointType>(i)), kind("joint", value.Name), withTo);
                }
            }
        };
        // the nodes of a list of existing ones with their item names ("<name>#2" from the second equal name on), at
        // most MaxQuickRows, those matching the filter
        const auto existing = [&](auto&& wanted, auto&& entry)
        {
            std::string committed;
            if(context.TextField("nodes/quick/filter", "##quick-filter", mQuickFilter, committed, 180.0f))
            {
                mQuickFilter = committed;
            }
            const char* live = context.GetLiveText("nodes/quick/filter");
            const std::string filter = live != nullptr ? std::string(live) : mQuickFilter;
            std::unordered_map<std::string, uint32_t> seen;
            uint32_t rows = 0;
            for(uint32_t i = 0; i < mGraph.Nodes.size(); ++i)
            {
                const GraphNode& other = mGraph.Nodes[i];
                const uint32_t earlier = seen[other.Name]++;
                if(static_cast<int32_t>(i) == index || other.Folded || !wanted(other) || (!filter.empty() && other.Name.find(filter) == std::string::npos))
                {
                    continue;
                }
                if(rows++ >= MaxQuickRows)
                {
                    ImGui::TextDisabled("more: type to filter");
                    context.Item("nodes/quick/more", "more: type to filter");
                    break;
                }
                entry(other, other.Name + (earlier > 0 ? "#" + std::to_string(earlier + 1) : std::string()));
            }
        };
        // what takes a value (docs/architecture.md, "The chain layout and link geometry"'s palette without the sources: one menu level, headed sections),
        // then a new scope, the existing scopes and the existing blocks' free inputs; an actuator only while one
        // value goes (a single element taken)
        const auto takers = [&](bool single)
        {
            drawBlockPalette([&](BlockKind blockKind, const EnumValueInfo& value)
                             {
                                 if(getBlockInputCount(blockKind).Max == 0 || blockKind == BlockKind::SCOPE || (blockKind == BlockKind::ACTUATOR && !single))
                                 {
                                     return;
                                 }
                                 create("block/" + std::string(value.Name), getEnumValueLabel(value), ui::blockIcon(blockKind), kind("block", value.Name), false);
                             });
            ImGui::Separator();
            create("scope", "New scope", ui::Icon::BLOCK_SCOPE, kind("scope"), false);
            ImGui::Separator();
            existing([](const GraphNode& other)
                     {
                         return !other.Block.empty() && findPort(other, "in") >= 0;
                     },
                     [&](const GraphNode& other, const std::string& item)
                     {
                         if(other.Block == "scope")
                         {
                             connect("scope_add/" + item, "Add to scope " + other.Name, ui::Icon::BLOCK_SCOPE, other, "in");
                         }
                         else
                         {
                             connect("input/" + item, "Into " + other.Name, ui::Icon::BLOCK, other, "in");
                         }
                     });
        };
        // where the link comes from, as the menu's title
        const std::string title = "From " + node.Name + ": " + (port.Kind == PortKind::SIGNAL ? port.Quantity : port.Label);
        ImGui::TextDisabled("%s", title.c_str());
        context.Item("nodes/quick/title", title, false);
        ImGui::Separator();
        if(whole)
        {
            // the Take row (docs/architecture.md, "Quick-connect"): all n values (first), or one element; the menu stays open
            ImGui::TextDisabled("Take");
            context.Item("nodes/quick/take", "Take", false);
            for(uint32_t e = 0; e <= port.Width; ++e)
            {
                std::string label;
                if(e == 0)
                {
                    label = "all " + std::to_string(port.Width) + " values";
                }
                else
                {
                    const std::string element = port.Kind == PortKind::SIGNAL ? findSignalProperty(node.Signals, port.Quantity)->Variables[e - 1].Name : (e <= node.ElementLabels.size() ? node.ElementLabels[e - 1] : std::string());
                    label = std::to_string(e) + (element.empty() ? std::string() : ": " + element);
                }
                ImGui::SameLine();
                if(ImGui::Selectable(label.c_str(), e == take, ImGuiSelectableFlags_NoAutoClosePopups, ImVec2(context.TextWidth(label), 0.0f)))
                {
                    mQuickTake = e;
                }
                context.Item("nodes/quick/take/" + (e == 0 ? std::string("all") : std::to_string(e)), label);
            }
            ImGui::NewLine();
            ImGui::Separator();
        }
        const bool bodyPort = node.Role == NodeRole::BODY && port.Kind == PortKind::PHYSICAL;
        if(!mQuickTo.IsNil())
        {
            // a body's port on another body's: what joins them
            ImGui::TextDisabled("Connect with");
            context.Item("nodes/quick/connect_with", "Connect with", false);
            joints(true);
            create("spring_damper", "Spring-damper", ui::Icon::SPRING_DAMPER, kind("spring_damper"), true);
        }
        else if(bodyPort)
        {
            joints(false);
            create("spring_damper", "Spring-damper", ui::Icon::SPRING_DAMPER, kind("spring_damper"), false);
            if(port.Name == "frame")
            {
                create("driver", "Driver", ui::Icon::DRIVER, kind("driver"), false);
            }
            create("point", "Sensor", ui::Icon::SENSOR, kind("sensor"), false);
            if(port.Name == "frame")
            {
                create("attachment_point", "Attachment point here", ui::Icon::POINT, kind("attachment_point"), false);
                ImGui::Separator();
                const FieldInfo* type = findField(*findComponent("Joint"), "type");
                for(const EnumValueInfo& value : type->EnumValues)
                {
                    if((value.Modes & mode) != 0)
                    {
                        Json what = kind("body");
                        what["through"] = value.Name;
                        std::string words = getEnumValueLabel(value);
                        words[0] = static_cast<char>(words[0] >= 'A' && words[0] <= 'Z' ? words[0] - 'A' + 'a' : words[0]);
                        create("body_through/" + std::string(value.Name), "Body through a " + words + " joint", ui::Icon::BODY, std::move(what), false);
                    }
                }
            }
        }
        else if(port.Kind == PortKind::PHYSICAL && port.Output >= 0 && node.Block.empty())
        {
            const bool element = node.Role == NodeRole::JOINT || node.Role == NodeRole::SPRING_DAMPER || node.Role == NodeRole::FORCE;
            if(element)
            {
                create("body", "New body", ui::Icon::BODY, kind("body"), false);
                int32_t ground = -1;
                for(uint32_t i = 0; i < mGraph.Nodes.size() && ground < 0; ++i)
                {
                    ground = mGraph.Nodes[i].Role == NodeRole::BODY && mGraph.Nodes[i].Ground ? static_cast<int32_t>(i) : -1;
                }
                if(ground >= 0)
                {
                    connect("ground", "Ground", ui::Icon::GROUND, mGraph.Nodes[static_cast<uint64_t>(ground)], "frame");
                }
                else
                {
                    create("ground", "Ground", ui::Icon::GROUND, kind("ground"), false);
                }
                ImGui::Separator();
            }
            existing([](const GraphNode& other)
                     {
                         return other.Role == NodeRole::BODY;
                     },
                     [&](const GraphNode& other, const std::string& item)
                     {
                         connect("link/" + item, other.Name, other.Ground ? ui::Icon::GROUND : ui::Icon::BODY, other, "frame");
                     });
        }
        else if(port.Kind == PortKind::SIGNAL_MENU)
        {
            // the "signals" row (docs/architecture.md, "Signal ports and folded sources"): the node's quantities first - whole properties, then each
            // property's elements in a submenu -; a choice makes the menu the one of that signal port
            for(const SignalProperty& property : node.Signals)
            {
                if(property.Variables.size() > 1)
                {
                    any = true;
                    const std::string label = property.Name + " (" + std::to_string(property.Variables.size()) + " values)";
                    if(ImGui::Selectable(label.c_str(), false, ImGuiSelectableFlags_NoAutoClosePopups))
                    {
                        mQuickPort = "signal/" + property.Name;
                        mQuickTake = 0;
                    }
                    context.Item("nodes/quick/quantity/" + property.Name, label);
                }
            }
            ImGui::Separator();
            for(const SignalProperty& property : node.Signals)
            {
                const auto element = [&](const SignalVariable& variable)
                {
                    any = true;
                    const std::string quantity = property.Name + "." + variable.Name;
                    if(ImGui::Selectable(quantity.c_str(), false, ImGuiSelectableFlags_NoAutoClosePopups))
                    {
                        mQuickPort = "signal/" + quantity;
                        mQuickTake = 0;
                    }
                    context.Item("nodes/quick/quantity/" + quantity, quantity);
                };
                if(property.Variables.size() == 1)
                {
                    element(property.Variables[0]);
                    continue;
                }
                const bool opened = ImGui::BeginMenu((property.Name + " elements").c_str());
                context.Item("nodes/quick/quantity/" + property.Name + "/elements", property.Name + " elements");
                if(opened)
                {
                    for(const SignalVariable& variable : property.Variables)
                    {
                        element(variable);
                    }
                    ImGui::EndMenu();
                }
            }
        }
        else if(port.Kind == PortKind::SIGNAL || port.Kind == PortKind::BLOCK_OUTPUT)
        {
            // what takes a value from a signal port or a block's output
            takers(port.Width == 1 || take > 0);
        }
        else if(port.Kind == PortKind::BLOCK_INPUT && port.Name != "source")
        {
            // what gives a value: the signals of the mechanism's nodes (a folded source each), a constant, a
            // parameter, the outputs of existing blocks
            const bool signalsOpen = ImGui::BeginMenu("Signal of");
            context.Item("nodes/quick/signal", "Signal of");
            if(signalsOpen)
            {
                any = true;
                std::unordered_map<std::string, uint32_t> seen;
                uint32_t rows = 0;
                for(const GraphNode& other : mGraph.Nodes)
                {
                    const uint32_t earlier = seen[other.Name]++;
                    if(other.Signals.empty())
                    {
                        continue;
                    }
                    if(rows++ >= MaxQuickRows)
                    {
                        ImGui::TextDisabled("more: name the entity in Properties");
                        break;
                    }
                    const std::string item = other.Name + (earlier > 0 ? "#" + std::to_string(earlier + 1) : std::string());
                    const bool open = ImGui::BeginMenu(item.c_str());
                    context.Item("nodes/quick/signal/" + item, other.Name);
                    if(!open)
                    {
                        continue;
                    }
                    for(const SignalProperty& property : other.Signals)
                    {
                        for(int32_t v = property.Variables.size() > 1 ? -1 : 0; v < static_cast<int32_t>(property.Variables.size()); ++v)
                        {
                            const std::string quantity = v < 0 ? property.Name : property.Name + "." + property.Variables[static_cast<uint64_t>(v)].Name;
                            if(context.MenuItem("nodes/quick/signal/" + item + "/" + quantity, quantity.c_str()))
                            {
                                Json params = Json::object();
                                params["from"] = portJson(other, "signal/" + quantity);
                                params["to"] = from;
                                context.Run("node.connect", std::move(params));
                            }
                        }
                    }
                    ImGui::EndMenu();
                }
                ImGui::EndMenu();
            }
            create("constant", "Constant", ui::Icon::BLOCK_CONSTANT, kind("block", "constant"), false);
            for(const Property& property : scene.GetSettings().Parameters)
            {
                if(std::holds_alternative<double>(property.Value))
                {
                    Json what = kind("block", "parameter");
                    what["parameter"] = property.Name;
                    create("parameter/" + property.Name, "Parameter " + property.Name, ui::Icon::PARAMETER, std::move(what), false);
                }
            }
            ImGui::Separator();
            existing([](const GraphNode& other)
                     {
                         return !other.Block.empty() && other.HasOutput;
                     },
                     [&](const GraphNode& other, const std::string& item)
                     {
                         connect("output/" + item, "From " + other.Name, ui::Icon::BLOCK, other, "out");
                     });
        }
        if(!any)
        {
            ImGui::TextDisabled("Nothing to create from here: drop it on a port");
            context.Item("nodes/quick/none", "Nothing to create from here: drop it on a port");
        }
    }

    void NodeEditorPanel::GroupSelection(UiContext& context, const std::vector<Uuid>& entities)
    {
        Json nodes = Json::array();
        for(const Uuid& id : entities)
        {
            const int32_t n = findGraphNode(mGraph, id);
            if(n >= 0 && !mGraph.Nodes[static_cast<uint64_t>(n)].Folded && nodes.size() < MaxGroupMembers)
            {
                nodes.push_back(Json::object({{"entity", id.ToString()}}));
            }
        }
        if(nodes.empty())
        {
            return;
        }
        Json params = Json::object();
        params["nodes"] = std::move(nodes);
        context.Run("node.group", std::move(params));
        // the name node.group gives (the first free one), renamed in place on its header once it is drawn
        for(uint32_t k = 1; k <= MaxDiagramGroups + 1; ++k)
        {
            const std::string name = k == 1 ? std::string("group") : "group " + std::to_string(k);
            if(findGraphGroup(mGraph, name) < 0)
            {
                mRenamingGroup = name;
                mGroupRenameFrames = 0;
                break;
            }
        }
    }

    void NodeEditorPanel::DrawGroupMenu(UiContext& context)
    {
        // a group's menu (docs/architecture.md, "Groups"): Rename, Collapse or Expand, Ungroup, Select members
        const int32_t g = findGraphGroup(mGraph, mMenuGroup);
        if(g < 0)
        {
            ImGui::CloseCurrentPopup();
            return;
        }
        const GraphGroup& group = mGraph.Groups[static_cast<uint64_t>(g)];
        const std::string item = std::string("nodes/") + GroupNodePrefix + group.Name + "/menu";
        const ImVec2 at = ImGui::GetWindowPos();
        context.ItemRect(item, at, ImVec2(at.x + ImGui::GetWindowSize().x, at.y + ImGui::GetWindowSize().y), true, false, group.Name);
        Json params = Json::object();
        params["group"] = group.Name;
        if(context.MenuItem(item + "/rename", "Rename", nullptr, false, !group.Collapsed, ui::getIconGlyphText(ui::Icon::RENAME)))
        {
            mRenamingGroup = group.Name;
            mGroupRenameFrames = 0;
        }
        if(context.MenuItem(item + "/toggle", group.Collapsed ? "Expand" : "Collapse", nullptr, false, true, ui::getIconGlyphText(group.Collapsed ? ui::Icon::CHEVRON_DOWN : ui::Icon::CHEVRON_RIGHT)))
        {
            context.Run(group.Collapsed ? "node.expand" : "node.collapse", params);
        }
        if(context.MenuItem(item + "/ungroup", "Ungroup", "Ctrl+Shift+G", false, true, ui::getIconGlyphText(ui::Icon::GROUP)))
        {
            context.Run("node.ungroup", params);
        }
        if(context.MenuItem(item + "/select", "Select members", nullptr, false, true, ui::getIconGlyphText(ui::Icon::SELECT)))
        {
            Json list = Json::array();
            for(const uint32_t m : group.Members)
            {
                if(mGraph.Nodes[m].Parameter.empty())
                {
                    list.push_back(mGraph.Nodes[m].Id.ToString());
                }
            }
            Json select = Json::object();
            select["entities"] = std::move(list);
            context.Run("selection.set", std::move(select));
        }
    }

    void NodeEditorPanel::DrawNodeMenu(UiContext& context)
    {
        // a node's menu: Group (the selection if the node is in it, else the node), and for a source block
        // (docs/architecture.md, "Signal ports and folded sources") Show as node (a folded source placed by hand beside its port: node.move) or
        // Fold into port (a source placed by hand that would fold: node.auto_layout of it)
        const Scene& scene = context.GetScene();
        const int32_t index = findGraphNode(mGraph, mMenuNode);
        if(index < 0)
        {
            ImGui::CloseCurrentPopup();
            return;
        }
        const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(index)];
        const ImVec2 at = ImGui::GetWindowPos();
        context.ItemRect("nodes/context", at, ImVec2(at.x + ImGui::GetWindowSize().x, at.y + ImGui::GetWindowSize().y), true, false, node.Name);
        if(node.Folded)
        {
            const GraphNode& owner = mGraph.Nodes[static_cast<uint64_t>(node.FoldNode)];
            const std::string label = "Show '" + node.Name.substr(0, 64) + "' as node";
            if(context.MenuItem("nodes/context/show_as_node", label.c_str(), nullptr, false, true, ui::getIconGlyphText(ui::Icon::BLOCK)))
            {
                // beside its port, right of its entity's node
                double x = 0.0;
                double y = 0.0;
                if(node.FoldPort >= 0)
                {
                    getPortAnchor(owner, static_cast<uint32_t>(node.FoldPort), true, x, y);
                }
                Json item = Json::object();
                item["entity"] = node.Id.ToString();
                item["x"] = owner.X + owner.Width + NodeColumnGap;
                item["y"] = y - NodeTitleHeight - 0.5 * NodeRowHeight;
                Json params = Json::object();
                params["nodes"] = Json::array({std::move(item)});
                context.Run("node.move", std::move(params));
            }
            return;
        }
        const std::vector<Uuid>& selection = context.GetSession().GetSelection();
        const bool inSelection = std::find(selection.begin(), selection.end(), node.Id) != selection.end();
        if(context.MenuItem("nodes/context/group", inSelection && selection.size() > 1 ? "Group selected nodes" : "Group", "Ctrl+G", false, true, ui::getIconGlyphText(ui::Icon::GROUP)))
        {
            GroupSelection(context, inSelection ? selection : std::vector<Uuid>{node.Id});
        }
        // a source placed by hand that would be drawn as its entity's port without its place
        const Entity entity = scene.FindEntity(node.Id);
        const BlockComponent* block = entity != NullEntity ? scene.TryGet<BlockComponent>(entity) : nullptr;
        if(block != nullptr && block->Kind == BlockKind::SOURCE && node.Stored && scene.GetChildren(entity).empty())
        {
            const int32_t owner = findGraphNode(mGraph, block->Source);
            const bool foldable = owner >= 0 && mGraph.Nodes[static_cast<uint64_t>(owner)].Block.empty() && !getSignalPortName(mGraph.Nodes[static_cast<uint64_t>(owner)].Signals, block->Quantity).empty();
            if(context.MenuItem("nodes/context/fold_into_port", "Fold into port", nullptr, false, foldable, ui::getIconGlyphText(ui::Icon::AUTO_LAYOUT)))
            {
                Json params = Json::object();
                params["entities"] = Json::array({node.Id.ToString()});
                context.Run("node.auto_layout", std::move(params));
            }
        }
        if(block != nullptr && block->Kind == BlockKind::SCOPE)
        {
            std::vector<ScopeDefinition> scopes;
            collectScopes(scene, scopes);
            uint32_t tab = 0;
            for(uint32_t k = 0; k < scopes.size() && k < MaxScopeTabs && tab == 0; ++k)
            {
                tab = scopes[k].Entity == node.Id ? k + 1 : 0;
            }
            const bool isOpen = tab > 0 && isScopeOpen(context.GetUi(), node.Id);
            ImGui::Separator();
            if(context.MenuItem("nodes/context/show_scope", "Show scope window", nullptr, isOpen, tab > 0, ui::getIconGlyphText(ui::Icon::BLOCK_SCOPE)))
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
    }

    void NodeEditorPanel::Draw(UiContext& context, bool& open)
    {
        if(!ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::NODES)].Window, &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect("nodes", windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true);
        const EditorSession& session = context.GetSession();
        const Scene& scene = context.GetScene();
        const NodeEditorView view = context.GetUi().Nodes;
        // The graph is built again when the document changed, and what validation says about the entities with it.
        if(mGraphScene != &scene || mGraphSerial != session.GetChangeCount())
        {
            mGraph = buildNodeGraph(scene);
            mGraphScene = &scene;
            mGraphSerial = session.GetChangeCount();
            mInputNames.clear();
            mPortLinks.clear();
            for(const GraphNode& node : mGraph.Nodes)
            {
                mInputNames.push_back(getInputPinNames(node));
                mPortLinks.emplace_back(node.Ports.size());
            }
            for(const GraphLink& link : mGraph.Links)
            {
                //(a link of a collapsed group's member is drawn as its boundary link)
                if(link.Hidden)
                {
                    continue;
                }
                const auto note = [this](uint32_t node, int32_t port, uint32_t other)
                {
                    if(port >= 0)
                    {
                        std::string& text = mPortLinks[node][static_cast<uint64_t>(port)];
                        text += (text.empty() ? "" : ", ") + mGraph.Nodes[other].Name;
                    }
                };
                note(link.FromNode, link.FromPort, link.ToNode);
                note(link.ToNode, link.ToPort, link.FromNode);
            }
            mErrorEntities.clear();
            for(const SceneIssue& issue : validateScene(scene))
            {
                if(issue.Severity == IssueSeverity::ERROR && !issue.Entity.IsNil() && std::find(mErrorEntities.begin(), mErrorEntities.end(), issue.Entity) == mErrorEntities.end())
                {
                    mErrorEntities.push_back(issue.Entity);
                }
            }
        }
        const std::vector<Uuid>& selection = session.GetSelection();
        const auto isSelected = [&selection](const Uuid& id)
        {
            return std::find(selection.begin(), selection.end(), id) != selection.end();
        };

        // --- the tool row ---
        ui::beginToolbar(context, "nodes/toolbar", ui::ToolbarStyle::PANEL);
        if(ui::iconButton(context, "nodes/add", ui::Icon::ADD, "Add", "Add a node", "Shift+A", true, false, ui::ButtonSize::PANEL))
        {
            mCreateAtPointer = false;
            ImGui::OpenPopup("##nodes-create");
        }
        if(ui::iconButton(context, "nodes/auto_layout", ui::Icon::AUTO_LAYOUT, "Auto layout", "Arrange the diagram", {}, true, false, ui::ButtonSize::PANEL))
        {
            context.Run("node.auto_layout");
        }
        if(ui::iconButton(context, "nodes/auto_layout_selection", ui::Icon::LAYOUT_SELECTION, "Auto layout selection", "Arrange the selected nodes", {}, !selection.empty(), false, ui::ButtonSize::PANEL, "Nothing is selected"))
        {
            Json params = Json::object();
            params["entities"] = Json::array();
            for(const Uuid& id : selection)
            {
                params["entities"].push_back(id.ToString());
            }
            context.Run("node.auto_layout", std::move(params));
        }
        // an attachment point on the one selected body (point.add): a new row of its node
        const Entity selectedBody = selection.size() == 1 ? scene.FindEntity(selection[0]) : NullEntity;
        const bool canAddPoint = selectedBody != NullEntity && scene.TryGet<BodyComponent>(selectedBody) != nullptr;
        if(ui::iconButton(context, "nodes/add_point", ui::Icon::POINT, "Add point", "Add an attachment point to the selected body", {}, canAddPoint, false, ui::ButtonSize::PANEL, "Select one body first"))
        {
            Json params = Json::object();
            params["body"] = selection[0].ToString();
            params["select"] = true;
            context.Run("point.add", std::move(params));
        }
        // the fields of the one selected entity that its node can show as pins (node.expose)
        const bool canExpose = selection.size() == 1 && findGraphNode(mGraph, selection[0]) >= 0;
        if(ui::iconButton(context, "nodes/fields", ui::Icon::FIELDS, "Fields", "Show fields of the selected node as pins", {}, canExpose, false, ui::ButtonSize::PANEL, "Select one node first"))
        {
            ImGui::OpenPopup("##nodes-fields");
        }
        bool fit = ui::iconButton(context, "nodes/fit", ui::Icon::FIT, "Fit", "Show every node", "F", !mGraph.Nodes.empty(), false, ui::ButtonSize::PANEL, "No nodes");
        char status[96];
        //(a folded source is drawn as its entity's port: no node)
        uint32_t shownNodes = 0;
        for(const GraphNode& node : mGraph.Nodes)
        {
            //(nor a collapsed group's member: its group is one node)
            shownNodes += node.Folded || node.Hidden ? 0 : 1;
        }
        std::snprintf(status, sizeof(status), "%u nodes%s   %.0f %%", shownNodes, mGraph.Truncated ? " (more are not shown)" : "", view.Zoom * 100.0);
        ui::toolbarSeparator(context);
        ui::placeWidget(context, context.TextWidth(status));
        ImGui::AlignTextToFramePadding();
        ImGui::TextDisabled("%s", status);
        context.Item("nodes/status", status);
        if(mMessageFrames > 0)
        {
            --mMessageFrames;
            context.Row(context.TextWidth(mMessage));
            ImGui::AlignTextToFramePadding();
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(nodeColors().Error), "%s", mMessage.c_str());
            context.Item("nodes/message", mMessage);
        }
        ui::endToolbar(context);

        // --- the canvas ---
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        ImVec2 size = ImGui::GetContentRegionAvail();
        size.x = std::max(size.x, 16.0f);
        size.y = std::max(size.y, 16.0f);
        const ImVec2 corner(origin.x + size.x, origin.y + size.y);
        if(!mRenamingGroup.empty())
        {
            // a group's name typed in place is drawn over the canvas later: the pointer over the field is the field's
            // (a click there moves the caret and does not reach the canvas)
            ImGui::SetNextItemAllowOverlap();
        }
        ImGui::InvisibleButton("##nodes-canvas", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        context.ItemRect("nodes/canvas", origin, corner, true, true);
        bool libraryGhost = false;
        LibraryDragPayload libraryGhostPayload = {};
        double libraryGhostX = 0.0;
        double libraryGhostY = 0.0;
        double libraryGhostW = BlockNodeWidth;
        double libraryGhostH = NodeTitleHeight + NodeRowHeight * 2.0;
        if(ImGui::BeginDragDropTarget())
        {
            if(const ImGuiPayload* payload = ImGui::AcceptDragDropPayload(LibraryDragType, ImGuiDragDropFlags_AcceptBeforeDelivery | ImGuiDragDropFlags_AcceptNoDrawDefaultRect))
            {
                if(payload->Data != nullptr && payload->DataSize == static_cast<int32_t>(sizeof(LibraryDragPayload)))
                {
                    std::memcpy(&libraryGhostPayload, payload->Data, sizeof(LibraryDragPayload));
                    libraryGhostW = libraryGhostPayload.Kind == LibraryItemKind::BODY ? BodyNodeWidth : (libraryGhostPayload.Kind == LibraryItemKind::BLOCK ? BlockNodeWidth : ElementNodeWidth);
                    libraryGhostH = NodeTitleHeight + NodeRowHeight * 2.0;
                    const ImVec2 dropPos = ImGui::GetIO().MousePos;
                    libraryGhostX = view.PanX + static_cast<double>(dropPos.x - origin.x) / view.Zoom - 0.5 * libraryGhostW;
                    libraryGhostY = view.PanY + static_cast<double>(dropPos.y - origin.y) / view.Zoom - 0.5 * libraryGhostH;
                    if(payload->IsDelivery())
                    {
                        if(const LibraryCatalogItem* item = findLibraryItem(libraryGhostPayload.Key))
                        {
                            context.Run("entity.create", buildLibraryCreateParams(*item, libraryGhostX, libraryGhostY, true));
                        }
                    }
                    else
                    {
                        libraryGhost = true;
                    }
                }
            }
            ImGui::EndDragDropTarget();
        }
        const bool hovered = ImGui::IsItemHovered();
        const ImGuiIO& io = ImGui::GetIO();
        const ImVec2 mouse = io.MousePos;
        const float zoom = static_cast<float>(view.Zoom);
        const auto toScreen = [&](double x, double y)
        {
            return ImVec2(origin.x + static_cast<float>((x - view.PanX) * view.Zoom), origin.y + static_cast<float>((y - view.PanY) * view.Zoom));
        };
        const auto canvasX = [&](float x)
        {
            return view.PanX + static_cast<double>(x - origin.x) / view.Zoom;
        };
        const auto canvasY = [&](float y)
        {
            return view.PanY + static_cast<double>(y - origin.y) / view.Zoom;
        };
        // the keys of the diagram, with the pointer over the canvas: F fits, Shift+A adds at the pointer
        if(hovered && !io.WantTextInput && !io.KeyCtrl)
        {
            if(ImGui::IsKeyPressed(ImGuiKey_F, false) && !io.KeyShift && !mGraph.Nodes.empty())
            {
                fit = true;
            }
            if(ImGui::IsKeyPressed(ImGuiKey_A, false) && io.KeyShift)
            {
                mCreateAtPointer = true;
                mCreateX = canvasX(mouse.x);
                mCreateY = canvasY(mouse.y);
                ImGui::OpenPopup("##nodes-create");
            }
        }
        if(fit)
        {
            // The view that shows every node with a margin of 30 canvas units, not larger than life.
            double minX = 1e300;
            double minY = 1e300;
            double maxX = -1e300;
            double maxY = -1e300;
            for(const GraphNode& node : mGraph.Nodes)
            {
                if(node.Hidden)
                {
                    continue;
                }
                minX = std::min(minX, node.X);
                minY = std::min(minY, node.Y);
                maxX = std::max(maxX, node.X + node.Width);
                maxY = std::max(maxY, node.Y + node.Height);
            }
            // the expanded groups' frames
            for(const GraphGroup& group : mGraph.Groups)
            {
                if(!group.Collapsed && !group.Members.empty())
                {
                    minX = std::min(minX, group.X);
                    minY = std::min(minY, group.Y);
                    maxX = std::max(maxX, group.X + group.Width);
                    maxY = std::max(maxY, group.Y + group.Height);
                }
            }
            // and the ground symbols beside the elements' ports (docs/architecture.md, "The diagram's measures": the Fit shows them)
            for(const GraphLink& link : mGraph.Links)
            {
                if(link.Hidden)
                {
                    continue;
                }
                double x0 = 0.0;
                double y0 = 0.0;
                double x1 = 0.0;
                double y1 = 0.0;
                if(getGroundSymbolBox(mGraph, link, x0, y0, x1, y1))
                {
                    minX = std::min(minX, x0);
                    minY = std::min(minY, y0);
                    maxX = std::max(maxX, x1);
                    maxY = std::max(maxY, y1);
                }
            }
            const double fitted = std::clamp(std::min(static_cast<double>(size.x) / (maxX - minX + 60.0), static_cast<double>(size.y) / (maxY - minY + 60.0)), MinNodeZoom, 1.0);
            Json params = Json::object();
            params["pan"] = Json::array({minX - 30.0, minY - 30.0});
            params["zoom"] = fitted;
            context.Run("node.set_view", std::move(params));
        }

        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->PushClipRect(origin, corner, true);
        // the canvas, and a grid of dots every GridSpacing canvas units above zoom MinGridZoom, while they are far
        // enough apart to read
        draw->AddRectFilled(origin, corner, nodeColors().Canvas);
        if(const double spacing = GridSpacing * view.Zoom; spacing >= MinGridPixels && view.Zoom > MinGridZoom)
        {
            const float dot = std::max(1.0f, std::min(1.5f, zoom * 1.5f));
            for(double x = std::ceil(view.PanX / GridSpacing) * GridSpacing; (x - view.PanX) * view.Zoom < static_cast<double>(size.x); x += GridSpacing)
            {
                for(double y = std::ceil(view.PanY / GridSpacing) * GridSpacing; (y - view.PanY) * view.Zoom < static_cast<double>(size.y); y += GridSpacing)
                {
                    const ImVec2 at = toScreen(x, y);
                    draw->AddRectFilled(ImVec2(at.x - 0.5f * dot, at.y - 0.5f * dot), ImVec2(at.x + 0.5f * dot, at.y + 0.5f * dot), nodeColors().Grid);
                }
            }
        }

        // --- names, and the port a link is dragged from ---
        // (equal names get a number from the second on, as in the hierarchy; a collapsed group's node "group:<name>")
        std::vector<std::string> names = getNodeNames(mGraph);
        for(std::string& name : names)
        {
            name = "nodes/" + name;
        }
        const auto findNode = [this](const Uuid& id, const std::string& parameter)
        {
            return parameter.empty() ? findGraphNode(mGraph, id) : findParameterNode(mGraph, parameter);
        };
        PortRef dragFrom;
        if(mLinking)
        {
            dragFrom.Node = findNode(mLinkNode, mLinkParameter);
            dragFrom.Port = dragFrom.Node >= 0 ? findPort(mGraph.Nodes[static_cast<uint64_t>(dragFrom.Node)], mLinkPort) : -1;
            if(dragFrom.Port < 0)
            {
                mLinking = false;
            }
        }
        const bool dragging = mLinking && (std::fabs(mouse.x - mLinkPress.x) > NodeClickSlop || std::fabs(mouse.y - mLinkPress.y) > NodeClickSlop);

        // the text sizes at this zoom, and what is drawn of it
        ImFont* font = ImGui::GetFont();
        ImFont* heading = ui::getHeadingFont() != nullptr ? ui::getHeadingFont() : font;
        const float fontSize = ImGui::GetFontSize() * zoom;
        const float smallSize = fontSize * SmallTextFactor;
        const bool readable = fontSize >= 6.0f;
        const bool labels = readable && view.Zoom >= LabelZoom;
        const bool details = readable && view.Zoom >= DetailZoom;
        // Where a field row's value begins (canvas units): at ValueLeft of the node's width, or - on a row it shares
        // with a port on the right edge (a signal port, the "signals" row) - right after its own label, so that the
        // value has the room up to that port's label (the row's value moves, the node keeps its width).
        const auto valueLeftOf = [&](const GraphNode& node, const NodePort& field)
        {
            double left = node.X + ValueLeft * node.Width;
            for(const NodePort& other : node.Ports)
            {
                if(other.Side == PortSide::RIGHT && other.Row == field.Row)
                {
                    const double label = static_cast<double>(font->CalcTextSizeA(ImGui::GetFontSize() * SmallTextFactor, 10000.0f, 0.0f, field.Label.c_str()).x);
                    left = std::min(left, node.X + ValueLabelInset + label + ValueLabelGap);
                }
            }
            return left;
        };
        // where a field row's value ends (canvas units): ValueRight of the node, or, on a row shared with a right-edge
        // port, that port's label (the value may reach it: docs/architecture.md, "The chain layout and link geometry") - the value's click area and its item
        const auto valueRightOf = [&](const GraphNode& node, const NodePort& field)
        {
            double right = valueLeftOf(node, field) < node.X + ValueLeft * node.Width ? node.X + node.Width : node.X + ValueRight * node.Width;
            for(const NodePort& other : node.Ports)
            {
                if(other.Side == PortSide::RIGHT && other.Row == field.Row)
                {
                    const std::string otherLabel = other.Label + (other.Kind == PortKind::SIGNAL && other.Width > 1 ? " " + std::to_string(other.Width) : std::string());
                    const double label = static_cast<double>(font->CalcTextSizeA(ImGui::GetFontSize() * SmallTextFactor, 10000.0f, 0.0f, otherLabel.c_str()).x);
                    right = std::min(right, node.X + node.Width - label - (other.Kind == PortKind::SIGNAL_MENU ? 21.0 : 11.0));
                }
            }
            return std::max(right, valueLeftOf(node, field));
        };

        // --- the groups (docs/architecture.md, "Groups"): an expanded group's frame under the links and the nodes, its header
        // with the chevron, the name (renamed in place) and the count; what of the groups is under the pointer: an
        // expanded group's header, a chevron ---
        int32_t hoverHeader = -1;
        int32_t hoverToggle = -1;
        const auto groupItem = [](const GraphGroup& group)
        {
            return std::string("nodes/") + GroupNodePrefix + group.Name;
        };
        // a group is drawn selected while exactly its members are (its entities')
        const auto groupSelected = [&](const GraphGroup& group)
        {
            uint32_t entities = 0;
            for(const uint32_t m : group.Members)
            {
                if(mGraph.Nodes[m].Parameter.empty())
                {
                    ++entities;
                    if(!isSelected(mGraph.Nodes[m].Id))
                    {
                        return false;
                    }
                }
            }
            return entities > 0 && entities == selection.size();
        };
        const auto groupCount = [](const GraphGroup& group)
        {
            return std::to_string(group.Members.size()) + (group.Members.size() == 1 ? " node" : " nodes");
        };
        // the chevron's square at a header's left (the header's top left corner on the screen)
        const auto toggleRect = [&](const ImVec2& topLeft, ImVec2& min, ImVec2& max)
        {
            min = ImVec2(topLeft.x + 4.0f * zoom, topLeft.y + 5.0f * zoom);
            max = ImVec2(min.x + 14.0f * zoom, min.y + 14.0f * zoom);
        };
        bool renamedGroup = false;
        for(uint32_t g = 0; g < mGraph.Groups.size(); ++g)
        {
            const GraphGroup& group = mGraph.Groups[g];
            if(group.Collapsed || group.Members.empty())
            {
                continue;
            }
            const ImVec2 min = toScreen(group.X, group.Y);
            const ImVec2 max = toScreen(group.X + group.Width, group.Y + group.Height);
            const ImVec2 headerMax(max.x, min.y + static_cast<float>(GroupHeaderHeight) * zoom);
            const bool visible = max.x >= origin.x && min.x <= corner.x && max.y >= origin.y && min.y <= corner.y;
            const bool selectedGroup = groupSelected(group);
            const float rounding = static_cast<float>(NodeRounding) * zoom;
            draw->AddRectFilled(min, max, getThemeColors().BgGroup, rounding);
            draw->AddRect(min, max, selectedGroup ? nodeColors().Selected : getThemeColors().BorderSubtle, rounding, selectedGroup ? 2.0f : 1.0f);
            ImVec2 toggleMin;
            ImVec2 toggleMax;
            toggleRect(min, toggleMin, toggleMax);
            const std::string item = groupItem(group);
            if(readable && visible)
            {
                ui::drawIcon(draw, ui::Icon::CHEVRON_DOWN, toggleMin, toggleMax, 14.0f * zoom, nodeColors().Detail);
                const float textX = toggleMax.x + 4.0f * zoom;
                if(mRenamingGroup == group.Name)
                {
                    // the name typed in place: Enter renames (node.rename_group), leaving the field ends it
                    const ImVec2 back = ImGui::GetCursorScreenPos();
                    ImGui::SetCursorScreenPos(ImVec2(textX, min.y + 0.5f * (headerMax.y - min.y - ImGui::GetFrameHeight())));
                    if(mGroupRenameFrames == 0)
                    {
                        ImGui::SetKeyboardFocusHere();
                    }
                    std::string committed;
                    if(context.TextField(item + "/rename", "##group-rename", group.Name, committed, std::max(headerMax.x - textX - 8.0f * zoom, 60.0f)) && !committed.empty() && committed != group.Name)
                    {
                        Json params = Json::object();
                        params["group"] = group.Name;
                        params["name"] = committed;
                        context.Run("node.rename_group", std::move(params));
                    }
                    if(mGroupRenameFrames >= 3 && !ImGui::IsItemActive())
                    {
                        mRenamingGroup.clear();
                    }
                    mGroupRenameFrames = std::min(mGroupRenameFrames + 1, 3u);
                    ImGui::SetCursorScreenPos(back);
                    //(the canvas's own extent: the field moved the cursor, an empty item ends there)
                    ImGui::Dummy(ImVec2(0.0f, 0.0f));
                    renamedGroup = true;
                }
                else
                {
                    draw->PushClipRect(min, headerMax, true);
                    draw->AddText(heading, fontSize, ImVec2(textX, min.y + 0.5f * (headerMax.y - min.y - fontSize)), nodeColors().Title, group.Name.c_str());
                    const std::string count = groupCount(group);
                    const float nameWidth = heading->CalcTextSizeA(fontSize, 10000.0f, 0.0f, group.Name.c_str()).x;
                    draw->AddText(font, smallSize, ImVec2(textX + nameWidth + 8.0f * zoom, min.y + 0.5f * (headerMax.y - min.y - smallSize)), nodeColors().Detail, count.c_str());
                    draw->PopClipRect();
                }
            }
            context.ItemRect(item, min, headerMax, visible, true, group.Name);
            context.ItemRect(item + "/frame", min, max, visible, false, groupCount(group));
            context.ItemRect(item + "/toggle", toggleMin, toggleMax, visible && inside(toggleMin, origin, corner), true, "collapse");
            if(selectedGroup)
            {
                context.ItemRect(item + "/selected", min, headerMax, visible, false, "selected");
            }
            if(hovered && inside(mouse, min, headerMax))
            {
                hoverHeader = static_cast<int32_t>(g);
                hoverToggle = inside(mouse, toggleMin, toggleMax) ? static_cast<int32_t>(g) : hoverToggle;
            }
        }
        if(!renamedGroup && !mRenamingGroup.empty() && mGroupRenameFrames >= 3)
        {
            // the group is gone, off the canvas or too small to read (a group just made is waited for a few frames)
            mRenamingGroup.clear();
        }
        else if(!renamedGroup && !mRenamingGroup.empty())
        {
            mGroupRenameFrames = std::min(mGroupRenameFrames + 1, 3u);
        }

        // --- what is under the pointer: a port, a node (the one drawn last is on top), a link ---
        // (a folded source is drawn as its owner's port: it takes no pointer of its own)
        int32_t hoverNode = -1;
        int32_t hoverPort = -1;
        for(uint32_t i = 0; hovered && i < mGraph.Nodes.size(); ++i)
        {
            const GraphNode& node = mGraph.Nodes[i];
            if(node.Folded || node.Hidden)
            {
                continue;
            }
            if(inside(mouse, toScreen(node.X, node.Y), toScreen(node.X + node.Width, node.Y + node.Height)))
            {
                hoverNode = static_cast<int32_t>(i);
                hoverPort = -1;
            }
            // a port's square reaches past the node's edge: it takes a drop for its node
            for(uint32_t p = 0; p < node.Ports.size(); ++p)
            {
                for(const bool right : {false, true})
                {
                    if((node.Ports[p].Side == PortSide::LEFT && right) || (node.Ports[p].Side == PortSide::RIGHT && !right))
                    {
                        continue;
                    }
                    double x = 0.0;
                    double y = 0.0;
                    getPortAnchor(node, p, right, x, y);
                    const ImVec2 at = toScreen(x, y);
                    if(inside(mouse, ImVec2(at.x - PinGrabPixels, at.y - PinGrabPixels), ImVec2(at.x + PinGrabPixels, at.y + PinGrabPixels)))
                    {
                        hoverNode = static_cast<int32_t>(i);
                        hoverPort = static_cast<int32_t>(p);
                    }
                }
            }
        }

        // --- ground symbols (docs/architecture.md, "Ground symbols"): each ground link as a symbol beside its element's port, its box and
        // its handle in screen coordinates ---
        const float half = HandlePixels * std::clamp(zoom, 0.5f, 1.0f);
        struct Symbol
        {
            ImVec2 Min;
            ImVec2 Max;
            ImVec2 Anchor;
            float Direction = 1.0f;
            ImVec2 Handle;
            bool Point = false;
        };
        std::vector<Symbol> symbols(mGraph.Links.size());
        int32_t hoverSymbol = -1;
        int32_t symbolHandle = -1;
        for(uint32_t l = 0; l < mGraph.Links.size(); ++l)
        {
            const GraphLink& link = mGraph.Links[l];
            double x0 = 0.0;
            double y0 = 0.0;
            double x1 = 0.0;
            double y1 = 0.0;
            if(link.Hidden || !getGroundSymbolBox(mGraph, link, x0, y0, x1, y1))
            {
                continue;
            }
            Symbol& symbol = symbols[l];
            const LinkCurve stem = getLinkCurve(mGraph, link);
            symbol.Direction = stem.X3 >= stem.X0 ? 1.0f : -1.0f;
            symbol.Anchor = toScreen(stem.X0, stem.Y0);
            symbol.Min = toScreen(x0, y0);
            symbol.Max = toScreen(x1, y1);
            symbol.Handle = toScreen(stem.X0 + static_cast<double>(symbol.Direction) * (SymbolReach + SymbolHandleGap), stem.Y0 + 0.5 * SymbolHeight - SymbolTop);
            symbol.Point = link.ToPort >= 0 && mGraph.Nodes[link.ToNode].Ports[static_cast<uint64_t>(link.ToPort)].Name != "frame";
            // the handle belongs to its symbol: clickable where it is (as a link's), drawn while the symbol is hovered
            if(hovered && hoverPort < 0 && !mLinking && inside(mouse, ImVec2(symbol.Handle.x - half, symbol.Handle.y - half), ImVec2(symbol.Handle.x + half, symbol.Handle.y + half)))
            {
                symbolHandle = static_cast<int32_t>(l);
            }
            if(hovered && hoverPort < 0 && inside(mouse, symbol.Min, symbol.Max))
            {
                hoverSymbol = static_cast<int32_t>(l);
            }
        }
        if(symbolHandle >= 0)
        {
            hoverSymbol = symbolHandle;
        }
        if(hoverSymbol >= 0)
        {
            hoverNode = -1;
        }

        // --- links, under the nodes: each as drawn (sampled), its handle next to the port that holds it ---
        struct Shown
        {
            ImVec2 Points[LinkSamples + 1];
            ImVec2 Handle;
            std::string HandleItem;
            std::string HandleText;
            bool AtFrom = true;
        };
        std::vector<Shown> links(mGraph.Links.size());
        int32_t hoverLink = -1;
        int32_t handleLink = -1;
        for(uint32_t l = 0; l < mGraph.Links.size(); ++l)
        {
            const GraphLink& link = mGraph.Links[l];
            if(link.GroundSymbol || link.Hidden)
            {
                continue;
            }
            const LinkCurve curve = getLinkCurve(mGraph, link);
            Shown& drawn = links[l];
            for(uint32_t s = 0; s <= LinkSamples; ++s)
            {
                double x = 0.0;
                double y = 0.0;
                evaluateLinkCurve(curve, static_cast<double>(s) / static_cast<double>(LinkSamples), x, y);
                drawn.Points[s] = toScreen(x, y);
            }
            // the end that holds the reference: an element's port, an actuator's target; a block's input; a field row
            const GraphNode& from = mGraph.Nodes[link.FromNode];
            const GraphNode& to = mGraph.Nodes[link.ToNode];
            const bool heldAtFrom = link.Kind == LinkKind::PHYSICAL || (link.Kind == LinkKind::SIGNAL && link.FromPort >= 0 && from.Ports[static_cast<uint64_t>(link.FromPort)].Output >= 0);
            drawn.AtFrom = heldAtFrom;
            // the handle: along the curve from that end, by HandleDistance canvas units, at least clear of the port
            const float reach = std::max(static_cast<float>(HandleDistance) * zoom, PinGrabPixels + 3.0f + half);
            float walked = 0.0f;
            drawn.Handle = heldAtFrom ? drawn.Points[0] : drawn.Points[LinkSamples];
            for(uint32_t s = 1; s <= LinkSamples; ++s)
            {
                const ImVec2& a = drawn.Points[heldAtFrom ? s - 1 : LinkSamples - s + 1];
                const ImVec2& b = drawn.Points[heldAtFrom ? s : LinkSamples - s];
                const float step = std::hypot(b.x - a.x, b.y - a.y);
                if(walked + step >= reach && step > 0.0f)
                {
                    const float t = (reach - walked) / step;
                    drawn.Handle = ImVec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
                    break;
                }
                walked += step;
                drawn.Handle = b;
            }
            if(!link.StandsFor.empty())
            {
                // a group's boundary link: no handle (node.disconnect at the group's port removes what it stands for)
            }
            else if(heldAtFrom)
            {
                const NodeOutput& output = from.Outputs[static_cast<uint64_t>(from.Ports[static_cast<uint64_t>(link.FromPort)].Output)];
                drawn.HandleItem = names[link.FromNode] + "/out/" + getPinName(output) + "/unlink";
                drawn.HandleText = output.Parameter.empty() ? to.Name : output.Parameter;
            }
            else if(link.ToPort >= 0)
            {
                const uint32_t input = static_cast<uint32_t>(to.Ports[static_cast<uint64_t>(link.ToPort)].Input);
                drawn.HandleItem = names[link.ToNode] + "/in/" + mInputNames[link.ToNode][input] + (link.Kind == LinkKind::BINDING ? "/unbind" : "/unlink");
                drawn.HandleText = link.Kind == LinkKind::BINDING ? to.Inputs[input].Parameter : from.Name;
            }
            if(hovered && hoverPort < 0 && symbolHandle < 0 && !mLinking && !drawn.HandleItem.empty() && inside(mouse, ImVec2(drawn.Handle.x - half, drawn.Handle.y - half), ImVec2(drawn.Handle.x + half, drawn.Handle.y + half)))
            {
                handleLink = static_cast<int32_t>(l);
            }
            if(hovered && hoverPort < 0 && hoverSymbol < 0 && !mLinking)
            {
                for(uint32_t s = 0; s < LinkSamples && hoverLink < 0; ++s)
                {
                    if(distanceToSegment(mouse, drawn.Points[s], drawn.Points[s + 1]) <= LinkHoverPixels)
                    {
                        hoverLink = static_cast<int32_t>(l);
                    }
                }
            }
        }
        if(handleLink >= 0)
        {
            // a link's handle comes before a ground symbol it lies on (a symbol's handle before both)
            hoverLink = handleLink;
            hoverNode = -1;
            hoverSymbol = -1;
        }
        // a link is shown highlighted with its two ports while it or one of its ports is under the pointer
        const auto linkActive = [&](uint32_t l)
        {
            const GraphLink& link = mGraph.Links[l];
            return static_cast<int32_t>(l) == hoverLink || (hoverPort >= 0 && ((static_cast<int32_t>(link.FromNode) == hoverNode && link.FromPort == hoverPort) || (static_cast<int32_t>(link.ToNode) == hoverNode && link.ToPort == hoverPort)));
        };
        // the ground port a symbol under the pointer stands for: its symbols and that port highlighted
        const GraphLink* hoveredGround = hoverSymbol >= 0 ? &mGraph.Links[static_cast<uint64_t>(hoverSymbol)] : nullptr;
        const auto portActive = [&](uint32_t node, uint32_t port)
        {
            if(hoveredGround != nullptr && hoveredGround->ToNode == node && hoveredGround->ToPort == static_cast<int32_t>(port))
            {
                return true;
            }
            if(hoverLink < 0)
            {
                return false;
            }
            const GraphLink& link = mGraph.Links[static_cast<uint64_t>(hoverLink)];
            return (link.FromNode == node && link.FromPort == static_cast<int32_t>(port)) || (link.ToNode == node && link.ToPort == static_cast<int32_t>(port));
        };
        // a width pill once per output port that sends a vector or a signal of unknown width (docs/architecture.md, "The chain layout and link geometry")
        std::vector<std::vector<uint8_t>> pilled(mGraph.Nodes.size());
        for(uint32_t l = 0; l < mGraph.Links.size(); ++l)
        {
            const GraphLink& link = mGraph.Links[l];
            const Shown& drawn = links[l];
            if(link.GroundSymbol || link.Hidden)
            {
                continue;
            }
            const bool active = linkActive(l);
            const bool signal = link.Kind == LinkKind::SIGNAL;
            ImU32 color = link.Kind == LinkKind::PHYSICAL ? nodeColors().LinkPhysical : (signal ? nodeColors().LinkSignal : nodeColors().LinkBinding);
            color = !link.Fits || link.WidthFault ? nodeColors().LinkFault : (active ? nodeColors().Selected : color);
            color = mLinking ? withAlpha(color, DimmedAlpha) : color;
            const float scale = std::clamp(zoom, 0.75f, 1.5f) * (active ? 1.5f : 1.0f);
            if(signal && link.Width > 1)
            {
                // a vector: two parallel lines, their centres VectorLineOffset pixels on either side of the curve
                for(const float side : {-1.0f, 1.0f})
                {
                    ImVec2 offset[LinkSamples + 1];
                    for(uint32_t s = 0; s <= LinkSamples; ++s)
                    {
                        const ImVec2& a = drawn.Points[s > 0 ? s - 1 : 0];
                        const ImVec2& b = drawn.Points[s < LinkSamples ? s + 1 : LinkSamples];
                        const float length = std::max(std::hypot(b.x - a.x, b.y - a.y), 1e-6f);
                        const float shift = side * VectorLineOffset * std::clamp(zoom, 0.75f, 1.5f);
                        offset[s] = ImVec2(drawn.Points[s].x - (b.y - a.y) / length * shift, drawn.Points[s].y + (b.x - a.x) / length * shift);
                    }
                    draw->AddPolyline(offset, static_cast<int32_t>(LinkSamples + 1), color, VectorLineWidth * scale);
                }
            }
            else
            {
                draw->AddPolyline(drawn.Points, static_cast<int32_t>(LinkSamples + 1), color, (link.Kind == LinkKind::BINDING ? 1.5f : 2.0f) * scale);
            }
            // a signal's arrowhead at the input it goes into (8 px for a vector)
            if(signal && !drawn.AtFrom)
            {
                drawArrowhead(draw, drawn.Points[LinkSamples - 1], drawn.Points[LinkSamples], (link.Width > 1 ? VectorArrowPixels : ArrowPixels) * std::clamp(zoom, 0.6f, 1.5f), color);
            }
            // the width pill of the port it starts at, and a link that takes an element its start shows no port of:
            // "[e]" at its input
            const bool readsEntity = link.ToPort >= 0 && mGraph.Nodes[link.ToNode].Ports[static_cast<uint64_t>(link.ToPort)].Name == "source";
            if(signal && !readsEntity && link.FromPort >= 0 && (link.Width > 1 || link.Width == 0) && labels)
            {
                std::vector<uint8_t>& marks = pilled[link.FromNode];
                marks.resize(mGraph.Nodes[link.FromNode].Ports.size(), 0);
                if(marks[static_cast<uint64_t>(link.FromPort)] == 0)
                {
                    marks[static_cast<uint64_t>(link.FromPort)] = 1;
                    const NodePort& start = mGraph.Nodes[link.FromNode].Ports[static_cast<uint64_t>(link.FromPort)];
                    const std::string text = start.Width > 0 ? std::to_string(start.Width) : std::string("?");
                    double px = 0.0;
                    double py = 0.0;
                    getPortAnchor(mGraph.Nodes[link.FromNode], static_cast<uint32_t>(link.FromPort), link.FromRight, px, py);
                    const ImVec2 at = toScreen(px + (link.FromRight ? PillDistance : -PillDistance), py);
                    drawPill(draw, font, smallSize, at, text, start.Width > 0 ? nodeColors().Title : nodeColors().Detail, nodeColors().LinkSignal, zoom);
                    context.ItemRect(names[link.FromNode] + "/port/" + start.Name + "/width", ImVec2(at.x - 8.0f * zoom, at.y - 7.0f * zoom), ImVec2(at.x + 8.0f * zoom, at.y + 7.0f * zoom), inside(at, origin, corner), false, text);
                }
            }
            if(signal && link.ElementPill && labels)
            {
                const ImVec2& end = drawn.Points[LinkSamples];
                const ImVec2 at(end.x - static_cast<float>(PillDistance) * zoom, end.y - 9.0f * zoom);
                const std::string text = "[" + std::to_string(link.Take) + "]";
                drawPill(draw, font, smallSize, at, text, nodeColors().Detail, link.WidthFault ? nodeColors().LinkFault : nodeColors().LinkSignal, zoom);
                context.ItemRect(names[link.ToNode] + "/port/" + mGraph.Nodes[link.ToNode].Ports[static_cast<uint64_t>(link.ToPort)].Name + "/take", ImVec2(at.x - 10.0f * zoom, at.y - 7.0f * zoom), ImVec2(at.x + 10.0f * zoom, at.y + 7.0f * zoom), inside(at, origin, corner), false, text);
            }
            if(drawn.HandleItem.empty())
            {
                continue;
            }
            // the handle that removes the link, shown while the link or its port is under the pointer
            const ImVec2 handleMin(drawn.Handle.x - half, drawn.Handle.y - half);
            const ImVec2 handleMax(drawn.Handle.x + half, drawn.Handle.y + half);
            if(active && !mLinking)
            {
                const bool overHandle = static_cast<int32_t>(l) == handleLink;
                draw->AddRectFilled(handleMin, handleMax, overHandle ? nodeColors().LinkFault : nodeColors().Handle, 2.0f);
                draw->AddRect(handleMin, handleMax, color, 2.0f);
                draw->AddLine(ImVec2(drawn.Handle.x - 0.5f * half, drawn.Handle.y - 0.5f * half), ImVec2(drawn.Handle.x + 0.5f * half, drawn.Handle.y + 0.5f * half), nodeColors().HandleMark);
                draw->AddLine(ImVec2(drawn.Handle.x - 0.5f * half, drawn.Handle.y + 0.5f * half), ImVec2(drawn.Handle.x + 0.5f * half, drawn.Handle.y - 0.5f * half), nodeColors().HandleMark);
            }
            context.ItemRect(drawn.HandleItem, handleMin, handleMax, inside(drawn.Handle, origin, corner), true, drawn.HandleText);
        }
        // the ground symbols: a stem, a drop, three bars (a point's with a dot on the stem); highlighted while one of
        // the same ground port is under the pointer or the ground is selected; the handle while it is under the pointer
        for(uint32_t l = 0; l < mGraph.Links.size(); ++l)
        {
            const GraphLink& link = mGraph.Links[l];
            if(!link.GroundSymbol || link.Hidden)
            {
                continue;
            }
            const Symbol& symbol = symbols[l];
            const GraphNode& element = mGraph.Nodes[link.FromNode];
            const GraphNode& ground = mGraph.Nodes[link.ToNode];
            const NodePort& groundPort = ground.Ports[static_cast<uint64_t>(link.ToPort)];
            const bool active = (hoveredGround != nullptr && hoveredGround->ToNode == link.ToNode && hoveredGround->ToPort == link.ToPort) || (hoverPort >= 0 && ((hoverNode == static_cast<int32_t>(link.FromNode) && hoverPort == link.FromPort) || (hoverNode == static_cast<int32_t>(link.ToNode) && hoverPort == link.ToPort))) || isSelected(ground.Id);
            ImU32 color = active ? nodeColors().Selected : nodeColors().LinkPhysical;
            color = mLinking ? withAlpha(color, DimmedAlpha) : color;
            drawGroundSymbol(draw, symbol.Anchor, symbol.Direction, zoom, color, symbol.Point);
            const NodePort& port = element.Ports[static_cast<uint64_t>(link.FromPort)];
            const std::string item = names[link.FromNode] + "/port/" + port.Name + "/ground";
            const std::string text = groundPort.Name == "frame" ? std::string("ground: frame") : "ground: " + groundPort.Label;
            context.ItemRect(item, symbol.Min, symbol.Max, inside(symbol.Min, origin, corner) && inside(symbol.Max, origin, corner), true, text);
            if(active)
            {
                context.ItemRect(item + "/highlighted", symbol.Min, symbol.Max, inside(symbol.Min, origin, corner), false, "highlighted");
            }
            const ImVec2 handleMin(symbol.Handle.x - half, symbol.Handle.y - half);
            const ImVec2 handleMax(symbol.Handle.x + half, symbol.Handle.y + half);
            if(hoverSymbol == static_cast<int32_t>(l) && !mLinking)
            {
                draw->AddRectFilled(handleMin, handleMax, symbolHandle == static_cast<int32_t>(l) ? nodeColors().LinkFault : nodeColors().Handle, 2.0f);
                draw->AddRect(handleMin, handleMax, color, 2.0f);
                draw->AddLine(ImVec2(symbol.Handle.x - 0.5f * half, symbol.Handle.y - 0.5f * half), ImVec2(symbol.Handle.x + 0.5f * half, symbol.Handle.y + 0.5f * half), nodeColors().HandleMark);
                draw->AddLine(ImVec2(symbol.Handle.x - 0.5f * half, symbol.Handle.y + 0.5f * half), ImVec2(symbol.Handle.x + 0.5f * half, symbol.Handle.y - 0.5f * half), nodeColors().HandleMark);
            }
            // the handle by its new item and by the item of the link's handle of before (rule 14)
            const bool handleVisible = inside(symbol.Handle, origin, corner);
            context.ItemRect(item + "/unlink", handleMin, handleMax, handleVisible, true, text);
            if(port.Output >= 0)
            {
                const NodeOutput& output = element.Outputs[static_cast<uint64_t>(port.Output)];
                context.ItemRect(names[link.FromNode] + "/out/" + getPinName(output) + "/unlink", handleMin, handleMax, handleVisible, true, ground.Name);
            }
        }

        // what a link dragged now could connect to: every port, with the reason where it cannot
        std::vector<std::vector<uint8_t>> compatible(mGraph.Nodes.size());
        std::vector<std::vector<std::string>> refusal(mGraph.Nodes.size());
        if(mLinking)
        {
            for(uint32_t i = 0; i < mGraph.Nodes.size(); ++i)
            {
                compatible[i].assign(mGraph.Nodes[i].Ports.size(), 0);
                refusal[i].assign(mGraph.Nodes[i].Ports.size(), std::string());
                for(uint32_t p = 0; !mGraph.Nodes[i].Hidden && p < mGraph.Nodes[i].Ports.size(); ++p)
                {
                    Connection connection;
                    if(planConnection(scene, mGraph, dragFrom, {static_cast<int32_t>(i), static_cast<int32_t>(p)}, connection, refusal[i][p]))
                    {
                        compatible[i][p] = 1;
                    }
                    // a body's port on another body's: the quick-connect menu makes the joint between them
                    else if(isBodyPort(mGraph, dragFrom) && isBodyPort(mGraph, {static_cast<int32_t>(i), static_cast<int32_t>(p)}) && static_cast<int32_t>(i) != dragFrom.Node)
                    {
                        compatible[i][p] = 2;
                    }
                }
            }
        }

        // the ground symbols at each port of a ground body: its elements' names, for the port's hint and tooltip
        std::vector<std::vector<std::string>> groundUsers(mGraph.Nodes.size());
        for(const GraphLink& link : mGraph.Links)
        {
            if(link.GroundSymbol && !link.Hidden)
            {
                std::vector<std::string>& users = groundUsers[link.ToNode];
                users.resize(mGraph.Nodes[link.ToNode].Ports.size());
                std::string& text = users[static_cast<uint64_t>(link.ToPort)];
                const NodePort& end = mGraph.Nodes[link.FromNode].Ports[static_cast<uint64_t>(link.FromPort)];
                text += (text.empty() ? "" : ", ") + mGraph.Nodes[link.FromNode].Name + (end.Name == "body" ? std::string() : " (" + end.Label + ")");
            }
        }
        // --- nodes ---
        for(uint32_t i = 0; i < mGraph.Nodes.size(); ++i)
        {
            const GraphNode& node = mGraph.Nodes[i];
            if(node.Folded && !node.Hidden)
            {
                // a folded source: its items of before at the port it is drawn as (docs/architecture.md, "Signal ports and folded sources")
                const GraphNode& owner = mGraph.Nodes[static_cast<uint64_t>(node.FoldNode)];
                if(node.FoldPort >= 0)
                {
                    double ax = 0.0;
                    double ay = 0.0;
                    getPortAnchor(owner, static_cast<uint32_t>(node.FoldPort), true, ax, ay);
                    const ImVec2 at = toScreen(ax, ay);
                    const bool shownHere = inside(at, origin, corner);
                    const ImVec2 rowMin = toScreen(owner.X + 0.5 * owner.Width, ay - 0.5 * NodeRowHeight);
                    const ImVec2 rowMax(at.x + PinGrabPixels, toScreen(ax, ay + 0.5 * NodeRowHeight).y);
                    const ImVec2 grabMin(at.x - PinGrabPixels, at.y - PinGrabPixels);
                    const ImVec2 grabMax(at.x + PinGrabPixels, at.y + PinGrabPixels);
                    const NodePort& port = owner.Ports[static_cast<uint64_t>(node.FoldPort)];
                    context.ItemRect(names[i], rowMin, rowMax, shownHere, true, "source block");
                    context.ItemRect(names[i] + "/out/value", grabMin, grabMax, shownHere, true, "y");
                    context.ItemRect(names[i] + "/in/Block.source", grabMin, grabMax, shownHere, true, owner.Name);
                    context.ItemRect(names[i] + "/symbol", rowMin, rowMax, shownHere, false, port.Label);
                    for(const NodePort& own : node.Ports)
                    {
                        context.ItemRect(names[i] + "/port/" + own.Name, grabMin, grabMax, shownHere, true, port.Label);
                    }
                }
                continue;
            }
            if(node.Hidden)
            {
                // a member of a collapsed group: its group's node stands for it
                continue;
            }
            if(node.Role == NodeRole::GROUP)
            {
                // a collapsed group (docs/architecture.md, "Groups"): one node with its boundary ports - the header with the chevron,
                // the group icon, the name and "<n> nodes", the stripe of kind.group, a doubled border
                const GraphGroup& group = mGraph.Groups[static_cast<uint64_t>(node.Group)];
                const ImVec2 min = toScreen(node.X, node.Y);
                const ImVec2 max = toScreen(node.X + node.Width, node.Y + node.Height);
                const bool visible = max.x >= origin.x && min.x <= corner.x && max.y >= origin.y && min.y <= corner.y;
                const bool selectedGroup = groupSelected(group);
                const float rounding = static_cast<float>(NodeRounding) * zoom;
                const float titleBottom = min.y + static_cast<float>(NodeTitleHeight) * zoom;
                draw->AddRectFilled(min, max, nodeColors().Body, rounding);
                draw->AddRectFilled(min, ImVec2(max.x, titleBottom), nodeColors().Header, rounding, ImDrawFlags_RoundTop);
                draw->AddRectFilled(min, ImVec2(max.x, min.y + std::max(static_cast<float>(StripeHeight) * zoom, 1.0f)), ui::getKindColor(ui::Kind::GROUP), rounding, ImDrawFlags_RoundTop);
                draw->AddLine(ImVec2(min.x, titleBottom), ImVec2(max.x, titleBottom), nodeColors().Border);
                draw->AddRect(min, max, selectedGroup ? nodeColors().Selected : nodeColors().Border, rounding, selectedGroup ? 2.0f : 1.0f);
                draw->AddRect(ImVec2(min.x + 2.0f, min.y + 2.0f), ImVec2(max.x - 2.0f, max.y - 2.0f), nodeColors().Border, std::max(rounding - 2.0f, 0.0f), 1.0f);
                ImVec2 toggleMin;
                ImVec2 toggleMax;
                toggleRect(min, toggleMin, toggleMax);
                if(readable && visible)
                {
                    draw->PushClipRect(ImVec2(std::max(min.x, origin.x), std::max(min.y, origin.y)), ImVec2(std::min(max.x, corner.x), std::min(titleBottom, corner.y)), true);
                    ui::drawIcon(draw, ui::Icon::CHEVRON_RIGHT, toggleMin, toggleMax, 14.0f * zoom, nodeColors().Detail);
                    float textX = toggleMax.x + 3.0f * zoom;
                    if(details)
                    {
                        const float iconSize = 14.0f * zoom;
                        ui::drawIcon(draw, ui::Icon::GROUP, ImVec2(textX, min.y + 5.0f * zoom), ImVec2(textX + iconSize, min.y + 5.0f * zoom + iconSize), iconSize, ui::getKindColor(ui::Kind::GROUP));
                        textX += iconSize + 4.0f * zoom;
                    }
                    draw->AddText(heading, fontSize, ImVec2(textX, min.y + (details ? 3.0f : 8.0f) * zoom), nodeColors().Title, node.Name.c_str());
                    if(details)
                    {
                        draw->AddText(font, smallSize, ImVec2(textX, min.y + 4.0f * zoom + fontSize), nodeColors().Detail, groupCount(group).c_str());
                    }
                    draw->PopClipRect();
                }
                context.ItemRect(names[i], min, max, visible, true, node.Name);
                context.ItemRect(names[i] + "/toggle", toggleMin, toggleMax, visible && inside(toggleMin, origin, corner), true, "expand");
                if(selectedGroup)
                {
                    context.ItemRect(names[i] + "/selected", min, ImVec2(max.x, titleBottom), visible, false, "selected");
                }
                if(hovered && inside(mouse, toggleMin, toggleMax))
                {
                    hoverToggle = node.Group;
                }
                for(uint32_t p = 0; p < node.Ports.size(); ++p)
                {
                    const NodePort& port = node.Ports[p];
                    const BoundaryKind kind = group.PortKinds[p];
                    double lx = 0.0;
                    double ly = 0.0;
                    double rx = 0.0;
                    double ry = 0.0;
                    getPortAnchor(node, p, false, lx, ly);
                    getPortAnchor(node, p, true, rx, ry);
                    const ImVec2 left = toScreen(lx, ly);
                    const ImVec2 right = toScreen(rx, ry);
                    const std::string& linkedTo = mPortLinks[i][p];
                    const bool active = portActive(i, p) || (hoverNode == static_cast<int32_t>(i) && hoverPort == static_cast<int32_t>(p));
                    const bool highlighted = mLinking && dragging && compatible[i][p] != 0;
                    for(const bool onRight : {false, true})
                    {
                        if((port.Side == PortSide::LEFT && onRight) || (port.Side == PortSide::RIGHT && !onRight))
                        {
                            continue;
                        }
                        const ImVec2 at = onRight ? right : left;
                        drawBoundaryPort(draw, port, kind, at, (highlighted ? static_cast<float>(HighlightRadius) : static_cast<float>(PortRadius)) * zoom, !linkedTo.empty(), nodeColors().Canvas, zoom);
                        if(highlighted || active)
                        {
                            draw->AddCircle(at, static_cast<float>(HighlightRadius) * zoom + 2.0f, nodeColors().Selected, 0, 1.5f);
                        }
                    }
                    if(labels)
                    {
                        // a value in and a value out on one row (docs/architecture.md, "Groups") share it: each label keeps to its half
                        const bool fromRight = port.Side == PortSide::RIGHT;
                        bool shared = false;
                        for(const NodePort& other : node.Ports)
                        {
                            shared = shared || (&other != &port && other.Row == port.Row);
                        }
                        const ImVec2 size2 = font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, port.Label.c_str());
                        const float x = fromRight ? right.x - size2.x - 9.0f * zoom : left.x + 9.0f * zoom;
                        const float middle = 0.5f * (min.x + max.x);
                        const float clipLeft = shared && fromRight ? middle + 2.0f * zoom : min.x;
                        const float clipRight = shared && !fromRight ? middle - 2.0f * zoom : max.x;
                        draw->PushClipRect(ImVec2(std::max(clipLeft, origin.x), std::max(min.y, origin.y)), ImVec2(std::min(clipRight, corner.x), std::min(max.y, corner.y)), true);
                        draw->AddText(font, smallSize, ImVec2(x, left.y - 0.5f * smallSize), nodeColors().Detail, port.Label.c_str());
                        draw->PopClipRect();
                    }
                    std::string state;
                    if(mLinking && dragging)
                    {
                        state = compatible[i][p] == 1 ? "compatible" : "not compatible: " + refusal[i][p];
                    }
                    else
                    {
                        state = port.Label + ": " + (linkedTo.empty() ? std::string("free") : linkedTo);
                    }
                    const ImVec2 primary = port.Side == PortSide::RIGHT ? right : left;
                    const ImVec2 a0(primary.x - PinGrabPixels, primary.y - PinGrabPixels);
                    const ImVec2 a1(primary.x + PinGrabPixels, primary.y + PinGrabPixels);
                    context.ItemRect(names[i] + "/port/" + port.Name, a0, a1, inside(primary, origin, corner), true, state);
                    if(active)
                    {
                        context.ItemRect(names[i] + "/port/" + port.Name + "/highlighted", a0, a1, inside(primary, origin, corner), false, "highlighted");
                    }
                }
                continue;
            }
            const ImVec2 min = toScreen(node.X, node.Y);
            const ImVec2 max = toScreen(node.X + node.Width, node.Y + node.Height);
            const bool visible = max.x >= origin.x && min.x <= corner.x && max.y >= origin.y && min.y <= corner.y;
            const bool selected = node.Parameter.empty() && isSelected(node.Id);
            const bool failing = node.Parameter.empty() && std::find(mErrorEntities.begin(), mErrorEntities.end(), node.Id) != mErrorEntities.end();
            const ui::Kind kind = kindOf(node);
            const float rounding = static_cast<float>(NodeRounding) * zoom;
            const float titleBottom = min.y + static_cast<float>(NodeTitleHeight) * zoom;
            // a compact block (docs/architecture.md, "Compact blocks"): its symbol's outline and glyphs, its caption, no header
            const CompactShape shape = node.Compact ? compactShapeOf(node, toScreen) : CompactShape();
            if(node.Compact)
            {
                const ImU32 outline = failing ? nodeColors().Error : (selected ? nodeColors().Selected : (hoverNode == static_cast<int32_t>(i) && hoverPort < 0 ? nodeColors().Detail : nodeColors().Border));
                drawCompactOutline(draw, shape, nodeColors().Body, outline, nodeColors().Detail, failing || selected || (hoverNode == static_cast<int32_t>(i) && hoverPort < 0), selected || failing ? 2.0f : 1.0f, zoom);
            }
            else
            {
                draw->AddRectFilled(min, max, nodeColors().Body, rounding);
                draw->AddRectFilled(min, ImVec2(max.x, titleBottom), nodeColors().Header, rounding, ImDrawFlags_RoundTop);
                draw->AddRectFilled(min, ImVec2(max.x, min.y + std::max(static_cast<float>(StripeHeight) * zoom, 1.0f)), ui::getKindColor(kind), rounding, ImDrawFlags_RoundTop);
                draw->AddLine(ImVec2(min.x, titleBottom), ImVec2(max.x, titleBottom), nodeColors().Border);
                draw->AddRect(min, max, failing ? nodeColors().Error : (selected ? nodeColors().Selected : nodeColors().Border), rounding, selected || failing ? 2.0f : 1.0f);
            }
            if(node.Compact && visible)
            {
                if(failing && readable)
                {
                    const float iconSize = 12.0f * zoom;
                    ui::drawIcon(draw, ui::Icon::ERROR, ImVec2(shape.AreaMax.x - iconSize, shape.AreaMin.y), ImVec2(shape.AreaMax.x, shape.AreaMin.y + iconSize), iconSize, nodeColors().Error);
                }
            }
            else if(readable && visible)
            {
                // the header: the kind's icon, the name, and below it the detail
                draw->PushClipRect(ImVec2(std::max(min.x, origin.x), std::max(min.y, origin.y)), ImVec2(std::min(max.x, corner.x), std::min(titleBottom, corner.y)), true);
                const float inset = 6.0f * zoom;
                const float iconSize = 14.0f * zoom;
                float textX = min.x + inset;
                if(details)
                {
                    ui::drawIcon(draw, iconOf(scene, node), ImVec2(textX, min.y + 5.0f * zoom), ImVec2(textX + iconSize, min.y + 5.0f * zoom + iconSize), iconSize, ui::getKindColor(kind));
                    textX += iconSize + 4.0f * zoom;
                }
                const float right = max.x - inset - (failing ? iconSize + 2.0f * zoom : 0.0f);
                draw->PushClipRect(ImVec2(textX, min.y), ImVec2(std::max(textX, right), titleBottom), true);
                draw->AddText(heading, fontSize, ImVec2(textX, min.y + (details ? 3.0f : 8.0f) * zoom), nodeColors().Title, node.Name.c_str());
                if(details)
                {
                    const std::string detail = detailOf(scene, node);
                    draw->AddText(font, smallSize, ImVec2(textX, min.y + 4.0f * zoom + fontSize), nodeColors().Detail, detail.c_str());
                }
                draw->PopClipRect();
                if(failing)
                {
                    ui::drawIcon(draw, ui::Icon::ERROR, ImVec2(max.x - inset - iconSize, min.y + 5.0f * zoom), ImVec2(max.x - inset, min.y + 5.0f * zoom + iconSize), iconSize, nodeColors().Error);
                }
                draw->PopClipRect();
            }
            context.ItemRect(names[i], min, max, visible, true, node.Kind);
            if(failing)
            {
                const float iconSize = 12.0f * zoom;
                const ImVec2 errorMin = node.Compact ? ImVec2(shape.AreaMax.x - iconSize, shape.AreaMin.y) : ImVec2(max.x - 20.0f * zoom, min.y);
                const ImVec2 errorMax = node.Compact ? ImVec2(shape.AreaMax.x, shape.AreaMin.y + iconSize) : ImVec2(max.x, titleBottom);
                context.ItemRect(names[i] + "/error", errorMin, errorMax, visible, false, "the model check reports an error");
            }
            // the ports, their labels, and the items of today's pins at the ports that replace them
            const std::vector<std::string>& inputNames = mInputNames[i];
            for(uint32_t p = 0; p < node.Ports.size(); ++p)
            {
                const NodePort& port = node.Ports[p];
                double lx = 0.0;
                double ly = 0.0;
                double rx = 0.0;
                double ry = 0.0;
                getPortAnchor(node, p, false, lx, ly);
                getPortAnchor(node, p, true, rx, ry);
                const ImVec2 left = toScreen(lx, ly);
                const ImVec2 right = toScreen(rx, ry);
                // what it is linked to
                const std::string& linkedTo = mPortLinks[i][p];
                const bool linked = !linkedTo.empty();
                const bool highlighted = mLinking && dragging && compatible[i][p] != 0;
                const bool dimmed = mLinking && dragging && compatible[i][p] == 0 && !(dragFrom.Node == static_cast<int32_t>(i) && dragFrom.Port == static_cast<int32_t>(p));
                bool active = portActive(i, p) || (hoverNode == static_cast<int32_t>(i) && hoverPort == static_cast<int32_t>(p));
                // the port of a folded source that is selected (in the tree: docs/architecture.md, "Signal ports and folded sources")
                for(uint32_t f = 0; !active && port.Kind == PortKind::SIGNAL && f < mGraph.Nodes.size(); ++f)
                {
                    active = mGraph.Nodes[f].Folded && mGraph.Nodes[f].FoldNode == static_cast<int32_t>(i) && mGraph.Nodes[f].FoldPort == static_cast<int32_t>(p) && isSelected(mGraph.Nodes[f].Id);
                }
                const float radius = (highlighted ? static_cast<float>(HighlightRadius) : static_cast<float>(PortRadius)) * zoom;
                ImU32 color = port.Kind == PortKind::PHYSICAL ? nodeColors().LinkPhysical : (port.Kind == PortKind::FIELD || port.Kind == PortKind::PARAMETER ? nodeColors().FieldPin : nodeColors().LinkSignal);
                color = dimmed ? withAlpha(color, DimmedAlpha) : color;
                for(const bool onRight : {false, true})
                {
                    if((port.Side == PortSide::LEFT && onRight) || (port.Side == PortSide::RIGHT && !onRight))
                    {
                        continue;
                    }
                    const ImVec2 at = onRight ? right : left;
                    drawPort(draw, port, at, radius, color, linked, nodeColors().Canvas, zoom);
                    if(highlighted || active)
                    {
                        draw->AddCircle(at, static_cast<float>(HighlightRadius) * zoom + 2.0f, nodeColors().Selected, 0, 1.5f);
                    }
                }
                if(labels && node.Compact)
                {
                    // a compact block's pin: no label - a sum's sign, a divide's x or division sign, an element's tag "[e]"
                    drawCompactPinText(draw, font, smallSize, node, port, primaryOf(left, right, port), zoom, dimmed ? withAlpha(nodeColors().Detail, DimmedAlpha) : nodeColors().Detail);
                }
                else if(labels && port.Kind != PortKind::PARAMETER)
                {
                    // the row's label inside the node, next to its port (a two-sided one's from the left); a parameter's
                    // row shows its value instead; a whole vector port's label has its width after it, fainter
                    const bool fromRight = port.Side == PortSide::RIGHT;
                    const std::string width = port.Kind == PortKind::SIGNAL && port.Width > 1 ? " " + std::to_string(port.Width) : std::string();
                    const ImVec2 size2 = font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, (port.Label + width).c_str());
                    const float y = left.y - 0.5f * smallSize;
                    //(the "signals" row's "+" stands left of its triangle)
                    const float x = fromRight ? right.x - size2.x - (port.Kind == PortKind::SIGNAL_MENU ? 19.0f : 9.0f) * zoom : left.x + 9.0f * zoom;
                    const ImU32 labelColor = dimmed ? withAlpha(nodeColors().Detail, DimmedAlpha) : nodeColors().Detail;
                    draw->PushClipRect(ImVec2(std::max(min.x, origin.x), std::max(min.y, origin.y)), ImVec2(std::min(max.x, corner.x), std::min(max.y, corner.y)), true);
                    draw->AddText(font, smallSize, ImVec2(x, y), labelColor, port.Label.c_str());
                    if(!width.empty())
                    {
                        draw->AddText(font, smallSize, ImVec2(x + font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, port.Label.c_str()).x, y), withAlpha(labelColor, 0.6f), width.c_str());
                    }
                    // a used port of the ground: a small ground symbol inside the node beside it (no link is drawn)
                    if(p < groundUsers[i].size() && !groundUsers[i][p].empty())
                    {
                        drawGroundSymbol(draw, ImVec2(right.x - 20.0f * zoom, left.y - 3.0f * zoom), 1.0f, 0.6f * zoom, nodeColors().LinkPhysical, false);
                    }
                    draw->PopClipRect();
                }
                // the port's item, and its anchors' (a two-sided port's left and right)
                std::string state;
                if(mLinking && dragging)
                {
                    state = compatible[i][p] == 1 ? "compatible" : (compatible[i][p] == 2 ? "compatible: connect with a joint" : "not compatible: " + refusal[i][p]);
                }
                else
                {
                    state = port.Label + ": " + (linked ? linkedTo : std::string("free"));
                }
                const ImVec2 primary = port.Side == PortSide::RIGHT ? right : left;
                const auto anchorRect = [](const ImVec2& at, ImVec2& from, ImVec2& to)
                {
                    from = ImVec2(at.x - PinGrabPixels, at.y - PinGrabPixels);
                    to = ImVec2(at.x + PinGrabPixels, at.y + PinGrabPixels);
                };
                ImVec2 a0;
                ImVec2 a1;
                anchorRect(primary, a0, a1);
                context.ItemRect(names[i] + "/port/" + port.Name, a0, a1, inside(primary, origin, corner), true, state);
                if(active)
                {
                    // drawn in the accent (under the pointer, or a port of the link, the ground symbol under it)
                    context.ItemRect(names[i] + "/port/" + port.Name + "/highlighted", a0, a1, inside(primary, origin, corner), false, "highlighted");
                }
                if(port.Side == PortSide::BOTH)
                {
                    anchorRect(left, a0, a1);
                    context.ItemRect(names[i] + "/port/" + port.Name + "/left", a0, a1, inside(left, origin, corner), true, state);
                    anchorRect(right, a0, a1);
                    context.ItemRect(names[i] + "/port/" + port.Name + "/right", a0, a1, inside(right, origin, corner), true, state);
                }
                // today's items: an output's pin, an input's row, a block's and a parameter's output
                anchorRect(primary, a0, a1);
                if(port.Output >= 0)
                {
                    const NodeOutput& output = node.Outputs[static_cast<uint64_t>(port.Output)];
                    context.ItemRect(names[i] + "/out/" + getPinName(output), a0, a1, inside(primary, origin, corner), true, outputState(mGraph, output));
                }
                else if(port.Input >= 0)
                {
                    const NodeInput& input = node.Inputs[static_cast<uint64_t>(port.Input)];
                    std::string text = input.Label;
                    if(input.Signal)
                    {
                        text = input.Entity.IsNil() ? std::string("(none)") : (input.SourceNode >= 0 ? mGraph.Nodes[static_cast<uint64_t>(input.SourceNode)].Name : std::string("(missing)"));
                    }
                    else if(!input.Field.empty())
                    {
                        text = pinText(scene, node, input);
                    }
                    context.ItemRect(names[i] + "/in/" + inputNames[static_cast<uint64_t>(port.Input)], a0, a1, inside(primary, origin, corner), true, text);
                }
                else if(port.Kind == PortKind::BLOCK_OUTPUT || port.Kind == PortKind::PARAMETER)
                {
                    double value = 0.0;
                    const std::string text = port.Kind == PortKind::BLOCK_OUTPUT ? std::string("y") : (findNumberParameter(scene.GetSettings(), node.Parameter, value) ? "= " + shownValue(value) : std::string("?"));
                    context.ItemRect(names[i] + "/out/value", a0, a1, inside(primary, origin, corner), true, text);
                    if(port.Kind == PortKind::PARAMETER && labels)
                    {
                        const ImVec2 textSize = font->CalcTextSizeA(fontSize, 10000.0f, 0.0f, text.c_str());
                        draw->AddText(font, fontSize, ImVec2(primary.x - textSize.x - 9.0f * zoom, primary.y - 0.5f * fontSize), nodeColors().Value, text.c_str());
                    }
                }
                // a field row's value in the middle of the row; an exposed number that is not bound is edited by a click
                if(port.Kind == PortKind::FIELD && port.Input >= 0)
                {
                    const NodeInput& input = node.Inputs[static_cast<uint64_t>(port.Input)];
                    const std::string text = pinText(scene, node, input);
                    const ImVec2 valueMin = toScreen(valueLeftOf(node, port), ly - 0.5 * NodeRowHeight);
                    const ImVec2 valueMax = toScreen(valueRightOf(node, port), ly + 0.5 * NodeRowHeight);
                    if(labels)
                    {
                        // a right-edge port on the same row (a signal port, the "signals" row: docs/architecture.md, "The chain layout and link geometry") keeps
                        // its label: the value is cut where that begins
                        //(on a row shared with a right-edge port the value may reach that port: it begins after its label)
                        float valueEnd = valueLeftOf(node, port) < node.X + ValueLeft * node.Width ? max.x : toScreen(node.X + ValueRight * node.Width, ly).x;
                        for(const NodePort& other : node.Ports)
                        {
                            if(other.Side == PortSide::RIGHT && other.Row == port.Row)
                            {
                                const std::string otherLabel = other.Label + (other.Kind == PortKind::SIGNAL && other.Width > 1 ? " " + std::to_string(other.Width) : std::string());
                                //(from the node's right edge, where that port is: `right` is this field row's own anchor)
                                valueEnd = std::min(valueEnd, max.x - font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, otherLabel.c_str()).x - (other.Kind == PortKind::SIGNAL_MENU ? 21.0f : 11.0f) * zoom);
                            }
                        }
                        draw->PushClipRect(valueMin, ImVec2(std::max(valueMin.x, valueEnd), valueMax.y), true);
                        draw->AddText(font, smallSize, ImVec2(valueMin.x + 2.0f * zoom, left.y - 0.5f * smallSize), input.Parameter.empty() ? nodeColors().Value : nodeColors().FieldPin, text.c_str());
                        draw->PopClipRect();
                        // a value wider than its room is drawn cut: an item says so
                        const float room = std::max(valueMin.x, valueEnd) - (valueMin.x + 2.0f * zoom);
                        if(font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, text.c_str()).x > room)
                        {
                            context.ItemRect(names[i] + "/in/" + inputNames[static_cast<uint64_t>(port.Input)] + "/value/cut", valueMin, ImVec2(std::max(valueMin.x, valueEnd), valueMax.y), false, false, text);
                        }
                    }
                    double number = 0.0;
                    const bool editable = input.Parameter.empty() && readPinNumber(scene, node, input, number);
                    context.ItemRect(names[i] + "/in/" + inputNames[static_cast<uint64_t>(port.Input)] + "/value", valueMin, valueMax, inside(valueMin, origin, corner) && inside(valueMax, origin, corner), editable, text);
                }
            }
            if(node.Compact)
            {
                // its symbol's glyphs in the area, the caption below
                const std::string symbol = drawCompactSymbol(draw, font, fontSize, readable && visible, scene, node, shape);
                context.ItemRect(names[i] + "/symbol", shape.AreaMin, shape.AreaMax, visible, false, symbol);
                const ImVec2 captionMin = toScreen(node.X, node.Y + getCompactSymbolHeight(node));
                const ImVec2 captionMax = toScreen(node.X + node.Width, node.Y + node.Height);
                std::string caption = node.Name;
                const float room = std::max(0.0f, captionMax.x - captionMin.x - 4.0f * zoom);
                //(measured only while the node is on the canvas: its cost grows with the name)
                const bool cut = visible && fitText(font, smallSize, caption, room);
                if(labels)
                {
                    const float textWidth = font->CalcTextSizeA(smallSize, 10000.0f, 0.0f, caption.c_str()).x;
                    draw->AddText(font, smallSize, ImVec2(0.5f * (captionMin.x + captionMax.x - textWidth), captionMin.y + 0.5f * (captionMax.y - captionMin.y - smallSize)), nodeColors().Detail, caption.c_str());
                }
                context.ItemRect(names[i] + "/caption", captionMin, captionMax, visible, false, node.Name);
                if(cut)
                {
                    context.ItemRect(names[i] + "/caption/cut", captionMin, captionMax, false, false, caption);
                }
            }
            else if(!node.Block.empty())
            {
                // a block's symbol right of its inputs' labels, a scope's screen with the last part of its curves
                const float inputLabels = node.Inputs.empty() ? 0.12f : 0.3f;
                const ImVec2 symbolMin = toScreen(node.X + inputLabels * node.Width, node.Y + NodeTitleHeight + 2.0);
                const ImVec2 symbolMax = toScreen(node.X + (node.HasOutput || !node.Outputs.empty() ? 0.82 : 0.96) * node.Width, node.Y + node.Height - NodePadding);
                if(node.Block != "scope")
                {
                    const std::string symbol = drawBlockSymbol(draw, font, fontSize, readable && visible, scene, node, symbolMin, symbolMax);
                    context.ItemRect(names[i] + "/symbol", symbolMin, symbolMax, visible, false, symbol);
                }
                else
                {
                    DrawScopePreview(context, draw, node, symbolMin, symbolMax, names[i], visible);
                }
            }
        }

        // --- the pointer ---
        // the field row under the pointer whose value can be edited in place, if the pointer is on its value
        const auto overValue = [&]() -> int32_t
        {
            if(hoverNode < 0 || hoverPort >= 0)
            {
                return -1;
            }
            const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
            const double x = canvasX(mouse.x);
            const double row = std::floor((canvasY(mouse.y) - node.Y - NodeTitleHeight) / NodeRowHeight);
            for(const NodePort& port : node.Ports)
            {
                double number = 0.0;
                if(port.Kind == PortKind::FIELD && port.Input >= 0 && static_cast<double>(port.Row) == row && node.Inputs[static_cast<uint64_t>(port.Input)].Parameter.empty() && readPinNumber(scene, node, node.Inputs[static_cast<uint64_t>(port.Input)], number) && x >= valueLeftOf(node, port) && x <= valueRightOf(node, port))
                {
                    return port.Input;
                }
            }
            return -1;
        };
        // a press on a collapsed group's node (not a port) or on an expanded group's header
        const int32_t pressableGroup = hoverToggle >= 0 ? -1 : (hoverNode >= 0 && hoverPort < 0 && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Role == NodeRole::GROUP ? mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Group : (hoverNode < 0 && hoverPort < 0 ? hoverHeader : -1));
        if(hovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
        {
            if(hoverToggle >= 0 && symbolHandle < 0 && handleLink < 0)
            {
                // the chevron: collapsed or expanded (docs/architecture.md, "Groups")
                const GraphGroup& group = mGraph.Groups[static_cast<uint64_t>(hoverToggle)];
                Json params = Json::object();
                params["group"] = group.Name;
                context.Run(group.Collapsed ? "node.expand" : "node.collapse", std::move(params));
            }
            else if(pressableGroup >= 0 && symbolHandle < 0 && handleLink < 0 && hoverSymbol < 0)
            {
                const GraphGroup& group = mGraph.Groups[static_cast<uint64_t>(pressableGroup)];
                if(ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
                {
                    // a double click: a collapsed group expands, an expanded group's name is renamed in place
                    if(group.Collapsed)
                    {
                        Json params = Json::object();
                        params["group"] = group.Name;
                        context.Run("node.expand", std::move(params));
                    }
                    else
                    {
                        mRenamingGroup = group.Name;
                        mGroupRenameFrames = 0;
                    }
                }
                else
                {
                    // a click on a collapsed group selects its members; a press may become a drag of the group
                    if(group.Collapsed)
                    {
                        Json list = Json::array();
                        for(const uint32_t m : group.Members)
                        {
                            if(mGraph.Nodes[m].Parameter.empty())
                            {
                                list.push_back(mGraph.Nodes[m].Id.ToString());
                            }
                        }
                        Json params = Json::object();
                        params["entities"] = std::move(list);
                        context.Run("selection.set", std::move(params));
                    }
                    mPressed = true;
                    mDragging = false;
                    mPressNode = Uuid();
                    mPressParameter.clear();
                    mPressGroup = group.Name;
                    mPressGroupX = group.X;
                    mPressGroupY = group.Y;
                    mPressPosition = mouse;
                    mPressWasSelected = false;
                }
            }
            else if(symbolHandle >= 0)
            {
                // a ground symbol's handle: the element's port is disconnected (docs/architecture.md, "Ground symbols")
                const GraphLink& link = mGraph.Links[static_cast<uint64_t>(symbolHandle)];
                const GraphNode& element = mGraph.Nodes[link.FromNode];
                context.Run("node.disconnect", portJson(element, element.Ports[static_cast<uint64_t>(link.FromPort)].Name));
            }
            else if(hoverSymbol >= 0)
            {
                // a press on a ground symbol: a drag from the element's port (it reconnects the element), a click
                // selects the ground
                const GraphLink& link = mGraph.Links[static_cast<uint64_t>(hoverSymbol)];
                const GraphNode& element = mGraph.Nodes[link.FromNode];
                mLinking = true;
                mLinkNode = element.Id;
                mLinkParameter.clear();
                mLinkPort = element.Ports[static_cast<uint64_t>(link.FromPort)].Name;
                mLinkPress = mouse;
                mSymbolGround = mGraph.Nodes[link.ToNode].Id;
            }
            else if(handleLink >= 0)
            {
                // the handle of a link: the reference goes (node.unlink of its pin), a block's input, or a binding
                const GraphLink& link = mGraph.Links[static_cast<uint64_t>(handleLink)];
                if(link.Kind == LinkKind::SIGNAL && !links[static_cast<uint64_t>(handleLink)].AtFrom && link.ToPort >= 0 && mGraph.Nodes[link.FromNode].Block.empty() && mGraph.Nodes[link.FromNode].Parameter.empty() && link.FromPort >= 0 && mGraph.Nodes[link.FromNode].Ports[static_cast<uint64_t>(link.FromPort)].Kind == PortKind::SIGNAL)
                {
                    // a signal link from a folded source: the input goes, and the source with it when nothing else
                    // names it (node.disconnect, one step)
                    const GraphNode& node = mGraph.Nodes[link.ToNode];
                    Json params = Json::object();
                    params["entity"] = node.Id.ToString();
                    params["port"] = node.Ports[static_cast<uint64_t>(link.ToPort)].Name;
                    context.Run("node.disconnect", std::move(params));
                }
                else if(links[static_cast<uint64_t>(handleLink)].AtFrom)
                {
                    const GraphNode& node = mGraph.Nodes[link.FromNode];
                    Json params = Json::object();
                    params["entity"] = node.Id.ToString();
                    params["pin"] = getPinName(node.Outputs[static_cast<uint64_t>(node.Ports[static_cast<uint64_t>(link.FromPort)].Output)]);
                    context.Run("node.unlink", std::move(params));
                }
                else
                {
                    const GraphNode& node = mGraph.Nodes[link.ToNode];
                    const NodeInput& input = node.Inputs[static_cast<uint64_t>(node.Ports[static_cast<uint64_t>(link.ToPort)].Input)];
                    Json params = Json::object();
                    params["entity"] = node.Id.ToString();
                    if(link.Kind == LinkKind::BINDING)
                    {
                        params["field"] = input.Field;
                        context.Run("field.unbind", std::move(params));
                    }
                    else
                    {
                        params["pin"] = input.Field;
                        context.Run("node.unlink", std::move(params));
                    }
                }
            }
            else if(hoverNode >= 0 && hoverPort >= 0)
            {
                // a press on a port starts a link from it (on the "signals" row: a click opens its list, a drag the
                // quick-connect list of the node's signals)
                const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
                mLinking = true;
                mLinkNode = node.Id;
                mLinkParameter = node.Parameter;
                mLinkPort = node.Ports[static_cast<uint64_t>(hoverPort)].Name;
                mLinkPress = mouse;
                mSymbolGround = Uuid();
            }
            else if(const int32_t value = overValue(); value >= 0)
            {
                // a click on an exposed field's value edits it in place
                const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
                mValueEntity = node.Id;
                mValueKey = node.Inputs[static_cast<uint64_t>(value)].Field;
                ImGui::OpenPopup("##nodes-value");
            }
            else if(hoverNode >= 0 && !mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Parameter.empty())
            {
                // a parameter's node is no entity: a press may become a drag, it selects nothing
                mPressed = true;
                mDragging = false;
                mPressNode = Uuid();
                mPressGroup.clear();
                mPressParameter = mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Parameter;
                mPressPosition = mouse;
                mPressWasSelected = false;
            }
            else if(hoverNode >= 0)
            {
                // a press on a node selects it and may become a drag (a double click on a scope opens its plot window)
                const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
                mPressParameter.clear();
                mPressGroup.clear();
                const bool selected = isSelected(node.Id);
                Json params = Json::object();
                params["entities"] = Json::array({node.Id.ToString()});
                if(io.KeyCtrl)
                {
                    context.Run(selected ? "selection.remove" : "selection.add", std::move(params));
                }
                else if(!selected)
                {
                    context.Run("selection.set", std::move(params));
                }
                const BlockComponent* block = !io.KeyCtrl && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && node.Handle != NullEntity ? scene.TryGet<BlockComponent>(node.Handle) : nullptr;
                if(block != nullptr && block->Kind == BlockKind::SCOPE)
                {
                    std::vector<ScopeDefinition> scopes;
                    collectScopes(scene, scopes);
                    uint32_t tab = 0;
                    for(uint32_t k = 0; k < scopes.size() && k < MaxScopeTabs && tab == 0; ++k)
                    {
                        tab = scopes[k].Entity == node.Id ? k + 1 : 0;
                    }
                    if(tab > 0)
                    {
                        Json scopeParams = Json::object();
                        scopeParams["tab"] = tab;
                        context.Run("scope.focus", std::move(scopeParams));
                    }
                    else
                    {
                        mMessage = "only the first " + std::to_string(MaxScopeTabs) + " scopes have plot windows";
                        mMessageFrames = MessageFrames;
                    }
                    mPressed = false;
                    mDragging = false;
                }
                else
                {
                    mPressed = !io.KeyCtrl;
                    mDragging = false;
                    mPressNode = node.Id;
                    mPressPosition = mouse;
                    mPressWasSelected = selected;
                }
            }
            else if(hoverLink < 0)
            {
                // the empty canvas: a box selection, or a click that clears the selection
                mBoxing = true;
                mBoxMoved = false;
                mBoxStart = mouse;
            }
        }
        if(mPressed)
        {
            const float dx = mouse.x - mPressPosition.x;
            const float dy = mouse.y - mPressPosition.y;
            if(!mDragging && ImGui::IsMouseDown(ImGuiMouseButton_Left) && (std::fabs(dx) > NodeClickSlop || std::fabs(dy) > NodeClickSlop))
            {
                // the drag begins: it moves the pressed node, and with it the other selected nodes if it was one
                // of them; one merge token makes all of it one step of undo
                mDragging = true;
                mDragToken = context.NewMergeToken();
                mDragNodes.clear();
                for(const GraphNode& node : mGraph.Nodes)
                {
                    //(a folded source goes with its entity's node: it is no node of its own; a group's press moves the
                    //group; a collapsed group's members are not drawn)
                    const bool pressed = !mPressGroup.empty() || node.Hidden || node.Role == NodeRole::GROUP ? false : (!mPressParameter.empty() ? node.Parameter == mPressParameter : node.Parameter.empty() && !node.Folded && (node.Id == mPressNode || (mPressWasSelected && isSelected(node.Id))));
                    if(pressed)
                    {
                        DraggedNode dragged;
                        dragged.Id = node.Id;
                        dragged.Parameter = node.Parameter;
                        dragged.X = node.X;
                        dragged.Y = node.Y;
                        if(node.Group >= 0)
                        {
                            const GraphGroup& group = mGraph.Groups[static_cast<uint64_t>(node.Group)];
                            dragged.Group = group.Name;
                            dragged.Framed = !group.Collapsed;
                            dragged.FrameX0 = group.X;
                            dragged.FrameY0 = group.Y;
                            dragged.FrameX1 = group.X + group.Width;
                            dragged.FrameY1 = group.Y + group.Height;
                        }
                        mDragNodes.push_back(std::move(dragged));
                    }
                }
                mDragLastX = 0.0f;
                mDragLastY = 0.0f;
            }
            if(mDragging && (dx != mDragLastX || dy != mDragLastY) && !mPressGroup.empty())
            {
                // a group's drag: node.move with "group" (docs/architecture.md, "Groups")
                mDragLastX = dx;
                mDragLastY = dy;
                Json item = Json::object();
                item["group"] = mPressGroup;
                item["x"] = mPressGroupX + static_cast<double>(dx) / view.Zoom;
                item["y"] = mPressGroupY + static_cast<double>(dy) / view.Zoom;
                Json params = Json::object();
                params["nodes"] = Json::array({std::move(item)});
                params["merge"] = mDragToken;
                context.Run("node.move", std::move(params));
            }
            else if(mDragging && (dx != mDragLastX || dy != mDragLastY))
            {
                mDragLastX = dx;
                mDragLastY = dy;
                Json params = Json::object();
                params["nodes"] = Json::array();
                for(const DraggedNode& node : mDragNodes)
                {
                    Json item = Json::object();
                    if(node.Parameter.empty())
                    {
                        item["entity"] = node.Id.ToString();
                    }
                    else
                    {
                        item["parameter"] = node.Parameter;
                    }
                    item["x"] = node.X + static_cast<double>(dx) / view.Zoom;
                    item["y"] = node.Y + static_cast<double>(dy) / view.Zoom;
                    params["nodes"].push_back(std::move(item));
                }
                params["merge"] = mDragToken;
                context.Run("node.move", std::move(params));
            }
            if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
            {
                // a click on one of several selected nodes, without a drag, selects it alone
                if(!mDragging && mPressWasSelected && selection.size() > 1 && mPressGroup.empty())
                {
                    Json params = Json::object();
                    params["entities"] = Json::array({mPressNode.ToString()});
                    context.Run("selection.set", std::move(params));
                }
                // with Shift held, nodes dragged into an expanded group's frame join it, out of their own group's frame
                // (as it was when the drag began) leave it (docs/architecture.md, "Groups")
                if(mDragging && mPressGroup.empty() && io.KeyShift)
                {
                    const double x = canvasX(mouse.x);
                    const double y = canvasY(mouse.y);
                    std::vector<std::pair<std::string, Json>> adds;
                    std::vector<std::pair<std::string, Json>> removes;
                    const auto note = [](std::vector<std::pair<std::string, Json>>& lists, const std::string& group, const Json& item)
                    {
                        for(auto& entry : lists)
                        {
                            if(entry.first == group)
                            {
                                entry.second.push_back(item);
                                return;
                            }
                        }
                        lists.push_back({group, Json::array({item})});
                    };
                    for(const DraggedNode& dragged : mDragNodes)
                    {
                        Json item = Json::object();
                        if(dragged.Parameter.empty())
                        {
                            item["entity"] = dragged.Id.ToString();
                        }
                        else
                        {
                            item["parameter"] = dragged.Parameter;
                        }
                        std::string into;
                        for(const GraphGroup& group : mGraph.Groups)
                        {
                            if(into.empty() && !group.Collapsed && !group.Members.empty() && group.Name != dragged.Group && x >= group.X && x <= group.X + group.Width && y >= group.Y && y <= group.Y + group.Height)
                            {
                                into = group.Name;
                            }
                        }
                        if(!into.empty())
                        {
                            note(adds, into, item);
                        }
                        else if(dragged.Framed && !(x >= dragged.FrameX0 && x <= dragged.FrameX1 && y >= dragged.FrameY0 && y <= dragged.FrameY1))
                        {
                            note(removes, dragged.Group, item);
                        }
                    }
                    for(auto& [group, nodes] : removes)
                    {
                        Json params = Json::object();
                        params["group"] = group;
                        params["nodes"] = std::move(nodes);
                        context.Run("node.group_remove", std::move(params));
                    }
                    for(auto& [group, nodes] : adds)
                    {
                        Json params = Json::object();
                        params["group"] = group;
                        params["nodes"] = std::move(nodes);
                        context.Run("node.group_add", std::move(params));
                    }
                }
                mPressed = false;
                mDragging = false;
                mPressGroup.clear();
            }
        }
        if(mBoxing)
        {
            mBoxMoved = mBoxMoved || std::fabs(mouse.x - mBoxStart.x) > NodeClickSlop || std::fabs(mouse.y - mBoxStart.y) > NodeClickSlop;
            const ImVec2 boxMin(std::min(mouse.x, mBoxStart.x), std::min(mouse.y, mBoxStart.y));
            const ImVec2 boxMax(std::max(mouse.x, mBoxStart.x), std::max(mouse.y, mBoxStart.y));
            if(mBoxMoved)
            {
                draw->AddRectFilled(boxMin, boxMax, nodeColors().DropRow);
                draw->AddRect(boxMin, boxMax, nodeColors().Selected);
                context.ItemRect("nodes/box", boxMin, boxMax, true, false, "box selection");
            }
            if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
            {
                mBoxing = false;
                if(mBoxMoved)
                {
                    // the nodes of entities wholly inside the box (Ctrl: added to the selection)
                    Json list = Json::array();
                    for(const GraphNode& node : mGraph.Nodes)
                    {
                        const ImVec2 min = toScreen(node.X, node.Y);
                        const ImVec2 max = toScreen(node.X + node.Width, node.Y + node.Height);
                        if(node.Parameter.empty() && !node.Folded && !node.Hidden && node.Role != NodeRole::GROUP && min.x >= boxMin.x && max.x <= boxMax.x && min.y >= boxMin.y && max.y <= boxMax.y && list.size() < MaxGraphNodes)
                        {
                            list.push_back(node.Id.ToString());
                        }
                    }
                    Json params = Json::object();
                    params["entities"] = std::move(list);
                    context.Run(io.KeyCtrl ? "selection.add" : "selection.set", std::move(params));
                }
                else if(!selection.empty())
                {
                    context.Run("selection.clear");
                }
            }
        }
        // one end of a link in words: "crank: frame"
        const auto describeEnd = [this](uint32_t node, int32_t port)
        {
            const GraphNode& end = mGraph.Nodes[node];
            return end.Name + (port >= 0 ? ": " + end.Ports[static_cast<uint64_t>(port)].Label : std::string());
        };
        std::string tooltip;
        // a press of this frame may have started a link
        if(mLinking && dragFrom.Port < 0)
        {
            dragFrom.Node = findNode(mLinkNode, mLinkParameter);
            dragFrom.Port = dragFrom.Node >= 0 ? findPort(mGraph.Nodes[static_cast<uint64_t>(dragFrom.Node)], mLinkPort) : -1;
            mLinking = dragFrom.Port >= 0;
        }
        if(mLinking)
        {
            // the link being dragged: from its port to the pointer; released on a port or a node it is made (the
            // reason is shown where it cannot be), on the empty canvas the quick-connect menu opens
            const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(dragFrom.Node)];
            double x = 0.0;
            double y = 0.0;
            getPortAnchor(node, static_cast<uint32_t>(dragFrom.Port), canvasX(mouse.x) >= node.X + 0.5 * node.Width, x, y);
            const ImVec2 from = toScreen(x, y);
            Drop drop;
            // over a ground symbol: as over the ground's port it stands for (docs/architecture.md, "Ground symbols")
            int32_t overNode = hoverNode;
            int32_t overPort = hoverPort;
            if(hoverSymbol >= 0)
            {
                overNode = static_cast<int32_t>(mGraph.Links[static_cast<uint64_t>(hoverSymbol)].ToNode);
                overPort = mGraph.Links[static_cast<uint64_t>(hoverSymbol)].ToPort;
            }
            const bool onOther = overNode >= 0 && overNode != dragFrom.Node;
            if(onOther)
            {
                drop = resolveDrop(scene, mGraph, dragFrom, overNode, overPort, canvasY(mouse.y));
                tooltip = drop.Reason;
            }
            // the link being dragged, as a link is drawn: leaving its port along the port's direction (a two-sided one
            // toward the pointer), arriving at the pointer from the other side
            const PortSide side = node.Ports[static_cast<uint64_t>(dragFrom.Port)].Side;
            const float direction = side == PortSide::RIGHT || (side == PortSide::BOTH && canvasX(mouse.x) >= node.X + 0.5 * node.Width) ? 1.0f : -1.0f;
            const float bend = std::max(static_cast<float>(LinkBendMin) * zoom, std::min(static_cast<float>(LinkBendMax) * zoom, static_cast<float>(LinkBendFactor) * std::fabs(mouse.x - from.x)));
            const ImU32 dragColor = onOther && drop.Target.Port < 0 && !drop.Join ? nodeColors().LinkFault : nodeColors().Selected;
            draw->AddBezierCubic(from, ImVec2(from.x + direction * bend, from.y), ImVec2(mouse.x - direction * bend, mouse.y), mouse, dragColor, 2.0f);
            draw->AddCircleFilled(mouse, 3.0f, dragColor);
            if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
            {
                mLinking = false;
                const Uuid pressedSymbol = mSymbolGround;
                mSymbolGround = Uuid();
                if(!dragging && !pressedSymbol.IsNil())
                {
                    // a click on a ground symbol: the ground is selected
                    Json params = Json::object();
                    params["entities"] = Json::array({pressedSymbol.ToString()});
                    context.Run("selection.set", std::move(params));
                }
                else if(!dragging && node.Ports[static_cast<uint64_t>(dragFrom.Port)].Kind == PortKind::SIGNAL_MENU)
                {
                    // a click on the "signals" row: the list of the node's signals, each shown or not
                    mSignalsNode = node.Id;
                    ImGui::OpenPopup("##nodes-signals");
                }
                else if(!dragging)
                {
                    // a click on a port: nothing
                }
                else if(onOther && drop.Target.Port >= 0)
                {
                    const GraphNode& over = mGraph.Nodes[static_cast<uint64_t>(drop.Target.Node)];
                    Json params = Json::object();
                    params["from"] = portJson(node, mLinkPort);
                    params["to"] = portJson(over, over.Ports[static_cast<uint64_t>(drop.Target.Port)].Name);
                    context.Run("node.connect", std::move(params));
                    mMessageFrames = 0;
                }
                else if(onOther && drop.Join)
                {
                    // a body's port on another body's: the menu of the elements that join them
                    const GraphNode& other = mGraph.Nodes[static_cast<uint64_t>(drop.JoinPort.Node)];
                    OpenQuickMenu(node, mLinkPort, &other, other.Ports[static_cast<uint64_t>(drop.JoinPort.Port)].Name, canvasX(mouse.x), canvasY(mouse.y));
                }
                else if(onOther)
                {
                    mMessage = drop.Reason;
                    mMessageFrames = MessageFrames;
                }
                else if(hovered && hoverLink < 0)
                {
                    OpenQuickMenu(node, mLinkPort, nullptr, std::string(), canvasX(mouse.x), canvasY(mouse.y));
                }
            }
        }
        else if(hoverSymbol >= 0)
        {
            // a ground symbol: what it stands for, and what a drag does
            const GraphLink& link = mGraph.Links[static_cast<uint64_t>(hoverSymbol)];
            const NodePort& port = mGraph.Nodes[link.ToNode].Ports[static_cast<uint64_t>(link.ToPort)];
            tooltip = (port.Name == "frame" ? std::string("ground: frame") : "ground: point '" + port.Label + "'") + (symbolHandle >= 0 ? std::string(" (click to remove the link)") : std::string(", drag to connect elsewhere"));
        }
        else if(hoverNode >= 0 && hoverPort >= 0)
        {
            // a port: its label and what it is linked to
            const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
            const NodePort& port = node.Ports[static_cast<uint64_t>(hoverPort)];
            std::string linked;
            for(const GraphLink& link : mGraph.Links)
            {
                if(link.FromNode == static_cast<uint32_t>(hoverNode) && link.FromPort == hoverPort)
                {
                    linked += (linked.empty() ? "" : ", ") + describeEnd(link.ToNode, link.ToPort);
                }
                else if(link.ToNode == static_cast<uint32_t>(hoverNode) && link.ToPort == hoverPort)
                {
                    linked += (linked.empty() ? "" : ", ") + describeEnd(link.FromNode, link.FromPort);
                }
            }
            tooltip = node.Name + " - " + port.Label + (linked.empty() ? std::string(": not linked (drag from it to link)") : ": linked to " + linked);
            if(static_cast<uint64_t>(hoverPort) < groundUsers[static_cast<uint64_t>(hoverNode)].size() && !groundUsers[static_cast<uint64_t>(hoverNode)][static_cast<uint64_t>(hoverPort)].empty())
            {
                tooltip = node.Name + " - " + port.Label + ": used by: " + groundUsers[static_cast<uint64_t>(hoverNode)][static_cast<uint64_t>(hoverPort)];
            }
            if(port.Kind == PortKind::SIGNAL)
            {
                // the source blocks the port stands for (a tap: one that no input takes)
                std::string sources;
                for(const GraphNode& other : mGraph.Nodes)
                {
                    if(other.Folded && other.FoldNode == hoverNode && other.FoldPort == hoverPort)
                    {
                        sources += (sources.empty() ? "" : ", ") + other.Name;
                    }
                }
                tooltip += (port.Width > 1 ? ", " + std::to_string(port.Width) + " values" : std::string()) + (sources.empty() ? std::string() : " (source block " + sources + ")");
            }
            else if(port.Kind == PortKind::SIGNAL_MENU)
            {
                tooltip = node.Name + " - signals: click to choose the ports shown, drag to link one";
            }
        }
        else if(hoverLink >= 0)
        {
            const GraphLink& link = mGraph.Links[static_cast<uint64_t>(hoverLink)];
            // a vector: its width and its elements' labels (docs/architecture.md, "The chain layout and link geometry": "bob: position - k, 3 values (x, y, phi)")
            std::string values;
            if(link.Kind == LinkKind::SIGNAL && link.Width > 1 && link.FromPort >= 0)
            {
                const GraphNode& from = mGraph.Nodes[link.FromNode];
                const NodePort& start = from.Ports[static_cast<uint64_t>(link.FromPort)];
                std::vector<std::string> elementNames;
                if(const SignalProperty* property = start.Kind == PortKind::SIGNAL ? findSignalProperty(from.Signals, start.Quantity) : nullptr)
                {
                    for(const SignalVariable& variable : property->Variables)
                    {
                        elementNames.push_back(variable.Name);
                    }
                }
                else if(start.Kind == PortKind::BLOCK_OUTPUT)
                {
                    elementNames = from.ElementLabels;
                }
                std::string list;
                for(const std::string& name : elementNames)
                {
                    list += (list.empty() ? "" : ", ") + (name.empty() ? std::string("?") : name);
                }
                values = ", " + std::to_string(link.Width) + " values" + (list.empty() ? std::string() : " (" + list + ")");
            }
            tooltip = describeEnd(link.FromNode, link.FromPort) + " - " + describeEnd(link.ToNode, link.ToPort) + values + (handleLink >= 0 ? " (click to remove the link)" : std::string());
        }
        else if(hoverNode >= 0 && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Compact)
        {
            // a compact block (docs/architecture.md, "Compact blocks"): its whole name and what its header would say
            const GraphNode& node = mGraph.Nodes[static_cast<uint64_t>(hoverNode)];
            tooltip = node.Name + ": " + detailOf(scene, node);
        }
        if(!tooltip.empty() && hovered)
        {
            ImGui::SetTooltip("%s", tooltip.c_str());
            context.ItemRect("nodes/tooltip", mouse, ImVec2(mouse.x + context.TextWidth(tooltip), mouse.y + ImGui::GetFontSize()), true, false, tooltip);
        }
        // Delete and Ctrl+D, with the pointer over the canvas: the selected nodes' entities are destroyed
        // (entity.destroy, as the hierarchy does it) or the first is duplicated. While the model tree has the keyboard
        // focus these keys are the tree's (it acts on the same selection): one key press is one command.
        const ImGuiWindow* focused = ImGui::GetCurrentContext()->NavWindow;
        const bool treeHasKeys = focused != nullptr && focused->RootWindow != nullptr && std::string_view(focused->RootWindow->Name).ends_with("###hierarchy");
        const bool editingKeys = hovered && !io.WantTextInput && !treeHasKeys;
        if(editingKeys && ImGui::IsKeyPressed(ImGuiKey_Delete, false))
        {
            //a selected descendant of a selected entity goes with its ancestor; one step for the selection
            std::vector<Uuid> nodes;
            for(const Uuid& id : getSelectionRoots(context.GetSession().GetScene(), selection))
            {
                if(findGraphNode(mGraph, id) >= 0)
                {
                    nodes.push_back(id);
                }
            }
            runDestroy(context, nodes);
        }
        // Ctrl+G groups the selected nodes (the name field opens on the new group's header), Ctrl+Shift+G ungroups the
        // group of the first selected node in a group (docs/architecture.md, "Groups")
        if(editingKeys && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_G, false) && !selection.empty())
        {
            if(io.KeyShift)
            {
                for(const Uuid& id : selection)
                {
                    const int32_t n = findGraphNode(mGraph, id);
                    if(n >= 0 && mGraph.Nodes[static_cast<uint64_t>(n)].Group >= 0)
                    {
                        Json params = Json::object();
                        params["group"] = mGraph.Groups[static_cast<uint64_t>(mGraph.Nodes[static_cast<uint64_t>(n)].Group)].Name;
                        context.Run("node.ungroup", std::move(params));
                        break;
                    }
                }
            }
            else
            {
                GroupSelection(context, selection);
            }
        }
        if(editingKeys && io.KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_D, false) && !selection.empty() && findGraphNode(mGraph, selection.front()) >= 0)
        {
            Json params = Json::object();
            params["entity"] = selection.front().ToString();
            params["select"] = true;
            context.Run("entity.duplicate", std::move(params));
        }
        // the view: the wheel zooms about the pointer, a middle or right drag moves the canvas
        if(hovered && io.MouseWheel != 0.0f)
        {
            const double zoomed = std::clamp(view.Zoom * std::pow(NodeZoomPerNotch, static_cast<double>(io.MouseWheel)), MinNodeZoom, MaxNodeZoom);
            Json params = Json::object();
            params["pan"] = Json::array({canvasX(mouse.x) - static_cast<double>(mouse.x - origin.x) / zoomed, canvasY(mouse.y) - static_cast<double>(mouse.y - origin.y) / zoomed});
            params["zoom"] = zoomed;
            context.Run("node.set_view", std::move(params));
        }
        for(ImGuiMouseButton button : {ImGuiMouseButton_Middle, ImGuiMouseButton_Right})
        {
            if(hovered && ImGui::IsMouseClicked(button) && mPanButton < 0)
            {
                // what a right press is on: a group (its node or header), a folded source's port, a node; its release
                // without a drag opens that one's menu (the create menu on the empty canvas)
                mRightGroup.clear();
                mRightNode = Uuid();
                if(button == ImGuiMouseButton_Right)
                {
                    if(pressableGroup >= 0)
                    {
                        mRightGroup = mGraph.Groups[static_cast<uint64_t>(pressableGroup)].Name;
                    }
                    else if(hoverNode >= 0 && hoverPort >= 0 && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Role == NodeRole::GROUP)
                    {
                        // a collapsed group's boundary port: its group's menu (docs/architecture.md, "Groups")
                        mRightGroup = mGraph.Groups[static_cast<uint64_t>(mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Group)].Name;
                    }
                    else if(hoverNode >= 0 && hoverPort >= 0 && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Ports[static_cast<uint64_t>(hoverPort)].Kind == PortKind::SIGNAL)
                    {
                        for(const GraphNode& other : mGraph.Nodes)
                        {
                            if(mRightNode.IsNil() && other.Folded && other.FoldNode == hoverNode && other.FoldPort == hoverPort)
                            {
                                mRightNode = other.Id;
                            }
                        }
                    }
                    if(mRightGroup.empty() && mRightNode.IsNil() && hoverNode >= 0 && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Parameter.empty() && mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Role != NodeRole::GROUP)
                    {
                        mRightNode = mGraph.Nodes[static_cast<uint64_t>(hoverNode)].Id;
                    }
                }
                mPanButton = button;
                mPanMoved = false;
                mPanPosition = mouse;
                mPanX = view.PanX;
                mPanY = view.PanY;
            }
        }
        if(mPanButton >= 0)
        {
            const float dx = mouse.x - mPanPosition.x;
            const float dy = mouse.y - mPanPosition.y;
            mPanMoved = mPanMoved || std::fabs(dx) > NodeClickSlop || std::fabs(dy) > NodeClickSlop;
            const double panX = mPanX - static_cast<double>(dx) / view.Zoom;
            const double panY = mPanY - static_cast<double>(dy) / view.Zoom;
            if(mPanMoved && ImGui::IsMouseDown(mPanButton) && (panX != view.PanX || panY != view.PanY))
            {
                Json params = Json::object();
                params["pan"] = Json::array({panX, panY});
                context.Run("node.set_view", std::move(params));
            }
            if(!ImGui::IsMouseDown(mPanButton))
            {
                // a right click without a drag on a group opens its menu, on a node (or a folded source's port) the node
                // menu, elsewhere the menu that creates a node where the pointer is
                if(mPanButton == ImGuiMouseButton_Right && !mPanMoved && hovered && !mRightGroup.empty())
                {
                    mMenuGroup = mRightGroup;
                    ImGui::OpenPopup("##nodes-group");
                }
                else if(mPanButton == ImGuiMouseButton_Right && !mPanMoved && hovered && !mRightNode.IsNil())
                {
                    mMenuNode = mRightNode;
                    ImGui::OpenPopup("##nodes-context");
                }
                else if(mPanButton == ImGuiMouseButton_Right && !mPanMoved && hovered)
                {
                    mCreateAtPointer = true;
                    mCreateX = canvasX(mouse.x);
                    mCreateY = canvasY(mouse.y);
                    ImGui::OpenPopup("##nodes-create");
                }
                mPanButton = -1;
            }
        }
        if(libraryGhost)
        {
            const ImVec2 gMin = toScreen(libraryGhostX, libraryGhostY);
            const ImVec2 gMax = toScreen(libraryGhostX + libraryGhostW, libraryGhostY + libraryGhostH);
            const float gRound = static_cast<float>(NodeRounding) * zoom;
            const ui::Kind gKind = libraryGhostPayload.Kind == LibraryItemKind::BODY ? ui::Kind::BODY
                                 : (libraryGhostPayload.Kind == LibraryItemKind::JOINT ? ui::Kind::JOINT
                                 : ((libraryGhostPayload.Kind == LibraryItemKind::SPRING_DAMPER || libraryGhostPayload.Kind == LibraryItemKind::FORCE) ? ui::Kind::FORCE
                                 : (libraryGhostPayload.Kind == LibraryItemKind::DRIVER ? ui::Kind::DRIVER
                                 : (libraryGhostPayload.Kind == LibraryItemKind::SENSOR ? ui::Kind::SENSOR
                                 : (libraryGhostPayload.Kind == LibraryItemKind::SCENE_SCRIPT ? ui::Kind::SCRIPT : ui::Kind::BLOCK)))));
            const ImU32 gAccent = ui::getKindColor(gKind);
            draw->AddRectFilled(gMin, gMax, withAlpha(nodeColors().Body, 0.72f), gRound);
            draw->AddRectFilled(gMin, ImVec2(gMax.x, gMin.y + static_cast<float>(StripeHeight) * zoom), withAlpha(gAccent, 0.85f), gRound);
            draw->AddRect(gMin, gMax, gAccent, gRound, std::max(1.5f, 1.5f * zoom));
            if(zoom >= DetailZoom && libraryGhostPayload.Label[0] != '\0')
            {
                const float gFont = ImGui::GetFontSize() * zoom;
                draw->AddText(ImGui::GetFont(), gFont, ImVec2(gMin.x + 8.0f * zoom, gMin.y + (static_cast<float>(StripeHeight) + 5.0f) * zoom), withAlpha(nodeColors().Title, 0.9f), libraryGhostPayload.Label);
            }
            context.ItemRect("nodes/library_ghost", gMin, gMax, true, false, libraryGhostPayload.Label);
        }
        draw->PopClipRect();
        if(mQuickOpen)
        {
            mQuickOpen = false;
            ImGui::SetNextWindowPos(toScreen(mQuickX, mQuickY));
            ImGui::OpenPopup("##nodes-quick");
        }
        if(ImGui::BeginPopup("##nodes-quick"))
        {
            // a menu taller than the room below the release point moves up (and left) into the window
            const ImVec2 display = ImGui::GetIO().DisplaySize;
            const ImVec2 menuSize = ImGui::GetWindowSize();
            const ImVec2 menuAt = ImGui::GetWindowPos();
            const ImVec2 clamped(std::max(0.0f, std::min(menuAt.x, display.x - menuSize.x)), std::max(0.0f, std::min(menuAt.y, display.y - menuSize.y)));
            if(clamped.x != menuAt.x || clamped.y != menuAt.y)
            {
                ImGui::SetWindowPos(clamped);
            }
            const ImVec2 at = ImGui::GetWindowPos();
            context.ItemRect("nodes/quick", at, ImVec2(at.x + ImGui::GetWindowSize().x, at.y + ImGui::GetWindowSize().y), true, true, mQuickPort);
            DrawQuickMenu(context);
            ui::closePopupOnEscape();
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-create"))
        {
            DrawCreateMenu(context);
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-group"))
        {
            DrawGroupMenu(context);
            ui::closePopupOnEscape();
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-context"))
        {
            DrawNodeMenu(context);
            ui::closePopupOnEscape();
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-signals"))
        {
            DrawSignalsMenu(context);
            ui::closePopupOnEscape();
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-fields"))
        {
            if(selection.size() == 1)
            {
                DrawFieldsMenu(context, selection[0]);
            }
            ImGui::EndPopup();
        }
        if(ImGui::BeginPopup("##nodes-value"))
        {
            // the value of an exposed field, typed in place: field.set of the field (a vector's other components
            // stay)
            const int32_t index = findGraphNode(mGraph, mValueEntity);
            const int32_t row = index >= 0 ? findFieldRow(mGraph.Nodes[static_cast<uint64_t>(index)], mValueKey) : -1;
            double number = 0.0;
            BindingKey key;
            std::string ignored;
            if(row < 0 || !readPinNumber(scene, mGraph.Nodes[static_cast<uint64_t>(index)], mGraph.Nodes[static_cast<uint64_t>(index)].Inputs[static_cast<uint64_t>(row)], number) || !parseBindingKey(mValueKey, key, ignored))
            {
                ImGui::CloseCurrentPopup();
            }
            else
            {
                ImGui::TextUnformatted(mValueKey.c_str());
                if(ImGui::IsWindowAppearing())
                {
                    ImGui::SetKeyboardFocusHere();
                }
                std::string committed;
                if(context.TextField("nodes/value", "##value", formatDouble(number), committed, 140.0f))
                {
                    std::string error;
                    const std::optional<Json> typed = parseJson(committed, error);
                    double value = 0.0;
                    if(typed.has_value() && jsonToDouble(*typed, value) && std::isfinite(value))
                    {
                        Json params = Json::object();
                        params["entity"] = mValueEntity.ToString();
                        params["component"] = key.Component->Name;
                        params["field"] = key.Field->Name;
                        if(key.Field->Type == FieldType::VEC3)
                        {
                            Vec3 vector = std::get<Vec3>(key.Field->Get(scene.GetComponent(mGraph.Nodes[static_cast<uint64_t>(index)].Handle, *key.Component)));
                            vector[key.Axis] = value;
                            params["value"] = Json::array({vector.x, vector.y, vector.z});
                        }
                        else
                        {
                            params["value"] = value;
                        }
                        context.Run("field.set", std::move(params));
                        ImGui::CloseCurrentPopup();
                    }
                    else
                    {
                        mMessage = "no value: '" + committed.substr(0, 64) + "' is no number";
                        mMessageFrames = MessageFrames;
                    }
                }
            }
            ImGui::EndPopup();
        }
        ImGui::End();
    }
}
