#include "panels.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "ui/layout.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"
#include "mse/app/uifont.h"

// The panels that show results: the timeline of the playback (and, further down, the table of the points of
// interest and the frequency analysis).
namespace mse::editor
{
    namespace
    {
        // The scrub bar: the height of its track, the radius of its thumb, and how far in from the bar's ends the
        // first and the last sample lie, in pixels at scale 1; its least width.
        constexpr float ScrubTrack = 8.0f;
        constexpr float ScrubThumb = 6.0f;
        constexpr float ScrubInset = 4.0f;
        constexpr float MinScrubWidth = 60.0f;
        // Widths of the fields at scale 1.
        constexpr float SampleFieldWidth = 56.0f;
        constexpr float SpeedFieldWidth = 56.0f;
    }

    namespace
    {
        // The text with every digit replaced by the digit that is widest in the current font: the widest text of
        // that form, whatever its digits.
        std::string widestDigits(const char* text)
        {
            char widest = '0';
            float width = 0.0f;
            for(char digit = '0'; digit <= '9'; ++digit)
            {
                const char one[2] = {digit, 0};
                const float measured = ImGui::CalcTextSize(one).x;
                if(measured > width)
                {
                    width = measured;
                    widest = digit;
                }
            }
            std::string result(text);
            for(char& c : result)
            {
                c = (c >= '0' && c <= '9') ? widest : c;
            }
            return result;
        }
    }

    uint32_t getScrubSample(float x, float left, float right, uint32_t samples)
    {
        if(samples < 2 || !(right > left))
        {
            return 0;
        }
        const double part = std::clamp(static_cast<double>(x - left) / static_cast<double>(right - left), 0.0, 1.0);
        return static_cast<uint32_t>(std::lround(part * static_cast<double>(samples - 1)));
    }

    void TimelinePanel::Draw(UiContext& context, bool& open)
    {
        const ThemeSizes sizes = getScaledThemeSizes(getThemeScale());
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        //one row of the transport's height: the buttons in the middle of it
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(sizes.Space2, std::max(0.0f, std::floor(0.5f * (ui::getTransportHeight() - ui::getBarContentHeight(sizes.PanelButton))))));
        const bool shownWindow = ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::TIMELINE)].Window, &open, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
        ImGui::PopStyleVar();
        if(!shownWindow)
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect("timeline", windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true);
        const EditorSession& session = context.GetSession();
        const PlaybackState& playback = session.GetPlayback();
        const std::shared_ptr<SimRecording>& results = session.GetResults();
        const uint32_t samples = results != nullptr ? results->GetSampleCount() : 0;
        const SimState run = session.GetSimRunner().GetState();
        const bool running = run == SimState::RUNNING || run == SimState::PAUSED;
        // Playback is possible with results and without a run in progress (the state table of the architecture
        // document); the buttons are greyed otherwise and the state says why.
        const bool usable = samples > 0 && !running;
        const uint32_t sample = playback.Active ? std::min(playback.Sample, samples > 0 ? samples - 1 : 0) : 0;
        const std::string_view reason = running ? "A run is in progress" : "No results: run the simulation first";

        // what is shown, in words: the whole sentence is the item's text, the bar shows the short form
        std::string state;
        std::string shortState;
        char text[160];
        if(samples == 0)
        {
            state = "no results";
            shortState = "No results";
        }
        else if(running)
        {
            state = "a run is in progress";
            shortState = "Run in progress";
        }
        else if(playback.Active)
        {
            std::snprintf(text, sizeof(text), "%s sample %u of %u   t = %.6g", playback.Playing ? "playing" : "showing", sample, samples, results->GetTime(sample));
            state = text;
            std::snprintf(text, sizeof(text), "%u / %u", sample, samples);
            shortState = text;
        }
        else
        {
            std::snprintf(text, sizeof(text), "%u samples, t = %.6g ... %.6g", samples, results->GetTime(0), results->GetTime(samples - 1));
            state = text;
            std::snprintf(text, sizeof(text), "%u samples", samples);
            shortState = text;
        }
        if(session.AreResultsFromFile())
        {
            state += "   (loaded results)";
            shortState += " (loaded)";
        }
        if(session.AreResultsStale())
        {
            state += "   the document changed since this run";
        }
        if(playback.Active && playback.MissingBodies > 0)
        {
            state += "   " + std::to_string(playback.MissingBodies) + " bodies of the results are not in the document";
        }
        char timeText[48];
        std::snprintf(timeText, sizeof(timeText), "t = %.3f s", samples > 0 && playback.Active ? results->GetTime(sample) : 0.0);

        // the room: what is left for the scrub bar after the buttons, the fields and the toggles; the time and the
        // state are left out of a row too narrow for them
        const float side = ui::getButtonSide(ui::ButtonSize::PANEL);
        //the spacing of a panel's toolbar (ui::beginToolbar), which the row is drawn with
        const float gap = 0.5f * sizes.Space1;
        const float buttons = 6.0f * (side + gap);
        const float fields = SampleFieldWidth * scale + SpeedFieldWidth * scale + 2.0f * (side + gap) + 4.0f * gap;
        // the widths of the time and the state are those of their longest form (the last sample's): the scrub bar
        // keeps its length while the sample changes, so a drag along it maps the pointer to the samples the same way
        // from its start to its end
        char widestTime[48];
        std::snprintf(widestTime, sizeof(widestTime), "t = %.3f s", samples > 0 ? results->GetTime(samples - 1) : 0.0);
        char widestSample[64];
        std::snprintf(widestSample, sizeof(widestSample), "%u / %u", samples, samples);
        // (the time in the monospaced font it is drawn in; the sample's digits - proportional in the text font - as
        // the widest digit)
        ImGui::PushFont(getMonospaceFont(), 0.0f);
        const float timeWidth = std::max(ImGui::CalcTextSize(timeText).x, ImGui::CalcTextSize(widestTime).x) + gap;
        ImGui::PopFont();
        const std::string widestState = widestDigits(widestSample);
        const float stateWidth = std::max(ImGui::CalcTextSize(shortState.c_str()).x, playback.Active ? ImGui::CalcTextSize(widestState.c_str()).x : 0.0f) + gap;
        const float available = ImGui::GetContentRegionAvail().x;
        float scrub = available - buttons - fields;
        const bool showTime = scrub - timeWidth >= MinScrubWidth * scale;
        scrub -= showTime ? timeWidth : 0.0f;
        const bool showState = scrub - stateWidth >= MinScrubWidth * scale;
        scrub -= showState ? stateWidth : 0.0f;
        scrub = std::max(scrub - gap, MinScrubWidth * scale);

        ui::beginToolbar(context, "timeline/toolbar", ui::ToolbarStyle::PANEL);
        if(ui::iconButton(context, "timeline/first", ui::Icon::FIRST, "|<", "First sample", {}, usable, false, ui::ButtonSize::PANEL, reason))
        {
            Json params = Json::object();
            params["sample"] = 0;
            context.Run("playback.seek", std::move(params));
        }
        if(ui::iconButton(context, "timeline/back", ui::Icon::BACK, "<", "One sample back", {}, usable, false, ui::ButtonSize::PANEL, reason))
        {
            Json params = Json::object();
            params["samples"] = -1;
            context.Run("playback.step", std::move(params));
        }
        if(playback.Active && playback.Playing)
        {
            if(ui::iconButton(context, "timeline/pause", ui::Icon::PAUSE, "Pause", "Pause the playback", {}, true, true, ui::ButtonSize::PANEL))
            {
                context.Run("playback.pause");
            }
        }
        else if(ui::iconButton(context, "timeline/play", ui::Icon::PLAY, "Play", "Play the recording", {}, usable, false, ui::ButtonSize::PANEL, reason))
        {
            context.Run("playback.play");
        }
        if(ui::iconButton(context, "timeline/forward", ui::Icon::STEP, ">", "One sample forward", {}, usable, false, ui::ButtonSize::PANEL, reason))
        {
            Json params = Json::object();
            params["samples"] = 1;
            context.Run("playback.step", std::move(params));
        }
        if(ui::iconButton(context, "timeline/last", ui::Icon::LAST, ">|", "Last sample", {}, usable, false, ui::ButtonSize::PANEL, reason))
        {
            Json params = Json::object();
            params["sample"] = samples > 0 ? samples - 1 : 0;
            context.Run("playback.seek", std::move(params));
        }
        if(ui::iconButton(context, "timeline/stop", ui::Icon::STOP, "Stop", "Stop the playback: back to the model", {}, playback.Active, false, ui::ButtonSize::PANEL, "No playback"))
        {
            context.Run("playback.stop");
        }

        // the scrub bar: a press or a drag shows the sample under the pointer
        ui::placeWidget(context, scrub);
        const ImVec2 cursor = ImGui::GetCursorScreenPos();
        const ImVec2 origin(cursor.x, cursor.y);
        const float height = side;
        ImGui::BeginDisabled(!usable);
        ImGui::InvisibleButton("##scrub", ImVec2(scrub, height));
        ImGui::EndDisabled();
        const bool active = usable && ImGui::IsItemActive();
        const float thumb = ScrubThumb * scale;
        const float left = origin.x + ScrubInset * scale;
        const float right = origin.x + scrub - ScrubInset * scale;
        char shown[32];
        std::snprintf(shown, sizeof(shown), "%u", sample);
        context.ItemRect("timeline/scrub", origin, ImVec2(origin.x + scrub, origin.y + height), true, usable, playback.Active ? shown : "");
        if(active)
        {
            const uint32_t target = getScrubSample(ImGui::GetIO().MousePos.x, left, right, samples);
            if(!playback.Active || target != playback.Sample)
            {
                Json params = Json::object();
                params["sample"] = target;
                context.Run("playback.seek", std::move(params));
            }
        }
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const float middle = origin.y + 0.5f * height;
        const float track = 0.5f * ScrubTrack * scale;
        draw->AddRectFilled(ImVec2(left, middle - track), ImVec2(right, middle + track), usable ? colors.BgButtonActive : colors.BgButton, track);
        if(playback.Active && samples > 1)
        {
            const float x = left + (right - left) * static_cast<float>(sample) / static_cast<float>(samples - 1);
            draw->AddRectFilled(ImVec2(left, middle - track), ImVec2(x, middle + track), colors.Accent, track);
            draw->AddCircleFilled(ImVec2(x, middle), thumb, colors.TextPrimary);
            draw->AddCircle(ImVec2(x, middle), thumb, colors.Accent, 0, 1.5f * scale);
        }

        // the sample and its time, the speed, loop and trails
        std::string committed;
        if(ui::numberField(context, "timeline/sample", playback.Active ? std::to_string(sample) : std::string(), committed, {}, SampleFieldWidth, usable))
        {
            char* end = nullptr;
            const double typed = std::strtod(committed.c_str(), &end);
            if(end != committed.c_str() && *end == 0 && typed >= 0.0 && typed < static_cast<double>(samples) && typed == std::floor(typed))
            {
                Json params = Json::object();
                params["sample"] = static_cast<uint32_t>(typed);
                context.Run("playback.seek", std::move(params));
            }
        }
        if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            ImGui::SetTooltip("The sample shown");
        }
        if(showTime)
        {
            ui::placeWidget(context, timeWidth - gap);
            ImGui::AlignTextToFramePadding();
            ImGui::PushFont(getMonospaceFont(), 0.0f);
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
            ImGui::TextUnformatted(timeText);
            ImGui::PopStyleColor();
            ImGui::PopFont();
        }
        char speedText[32];
        std::snprintf(speedText, sizeof(speedText), "%g", playback.Speed);
        if(ui::numberField(context, "timeline/speed", speedText, committed, "\xC3\x97", SpeedFieldWidth))
        {
            char* end = nullptr;
            const double typed = std::strtod(committed.c_str(), &end);
            if(end != committed.c_str() && *end == 0 && typed >= MinPlaybackSpeed && typed <= MaxPlaybackSpeed)
            {
                Json params = Json::object();
                params["speed"] = typed;
                context.Run("playback.set", std::move(params));
            }
        }
        if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            ImGui::SetTooltip("Playback speed");
        }
        bool loop = playback.Loop;
        if(ui::toggle(context, "timeline/loop", "Loop", loop, ui::Icon::LOOP))
        {
            Json params = Json::object();
            params["loop"] = loop;
            context.Run("playback.set", std::move(params));
        }
        bool trails = context.GetUi().Overlays.Trails;
        if(ui::toggle(context, "timeline/trails", "Trails of the sensors", trails, ui::Icon::TRAILS))
        {
            Json params = Json::object();
            params["trails"] = trails;
            context.Run("view.set_overlays", std::move(params));
        }
        // the state at the right end; its item says it in full
        if(showState)
        {
            ui::toolbarSpacer(context, stateWidth - gap);
            ui::placeWidget(context, stateWidth - gap);
            ImGui::AlignTextToFramePadding();
            ImGui::PushStyleColor(ImGuiCol_Text, colors.TextSecondary);
            ImGui::TextUnformatted(shortState.c_str());
            ImGui::PopStyleColor();
            context.Item("timeline/state", state);
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("%s", state.c_str());
            }
        }
        else
        {
            //no room: a mark without extent at the row's end, with the sentence
            const ImVec2 mark(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y);
            context.ItemRect("timeline/state", mark, mark, true, true, state);
        }
        ui::endToolbar(context);
        ImGui::End();
    }
}
