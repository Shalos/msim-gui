#include "panels.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdlib>

#include <implot.h>

#include "ui/layout.h"
#include "ui/widgets.h"

#include "mse/app/theme.h"

// The plot panels, the frequency analysis and the table of the points of interest. Each reads the session's
// results through the results cache and changes its state only through plot.*, spectrum.* and points.* commands.
namespace mse::editor
{
    namespace
    {
        // Frames without a change of a plot's limits after which the next change begins a new step of undo: half a
        // second at 60 frames per second.
        constexpr uint64_t LimitsMergeFrames = 30;
        // Least height of a plot in pixels, its axis labels and title included: below that ImPlot's tick labels
        // run into each other. A panel that is lower scrolls. The spectrum panel's two plots each keep theirs.
        constexpr float MinPlotHeight = 170.0f;
        constexpr float MinSpectrumPlotHeight = 130.0f;
        // A plot panel at least this wide puts its controls into a column of ControlsWidth on the left of the plot
        // (the plot then keeps at least BesideWidth - ControlsWidth); a narrower one puts them above it. These two
        // are pixels at every UI scale - the plot's room is what a readable plot needs, whatever the scale; at a
        // larger scale the column's rows wrap. The lists' widths below are at UI scale 1 (times the scale where they
        // are used, so that their text is not cut).
        // (350: a signal's three lists and its label stand on one row).
        constexpr float BesideWidth = 650.0f;
        constexpr float ControlsWidth = 350.0f;
        // The widths of a signal's three lists: the object, the property, the variable (pixels).
        constexpr float ObjectListWidth = 130.0f;
        constexpr float PropertyListWidth = 110.0f;
        constexpr float VariableListWidth = 64.0f;
        // The spectrum's list of windows.
        constexpr float WindowListWidth = 110.0f;
        // Pixels between two rows of a plot's controls, at UI scale 1 (the theme's gap is 6).
        constexpr float ControlsRowGap = 3.0f;

        ImVec4 toColor(uint32_t color)
        {
            return ImVec4(static_cast<float>((color >> 16) & 0xff) / 255.0f, static_cast<float>((color >> 8) & 0xff) / 255.0f, static_cast<float>(color & 0xff) / 255.0f, 1.0f);
        }

        void hashText(uint64_t& hash, const std::string& text)
        {
            for(char c : text)
            {
                hash = (hash ^ static_cast<uint8_t>(c)) * 1099511628211ull;
            }
            hash = (hash ^ 0xffu) * 1099511628211ull;
        }

        template <typename T>
        void hashValue(uint64_t& hash, const T& value)
        {
            const uint8_t* bytes = reinterpret_cast<const uint8_t*>(&value);  // bytes as characters
            for(uint64_t i = 0; i < sizeof(T); ++i)
            {
                hash = (hash ^ bytes[i]) * 1099511628211ull;
            }
        }

        // The three lists that choose a signal: object, property, variable ("time" is an object of its own).
        // `name` is the signal chosen now. Returns true, and the new name, when the user chose another.
        // The signals of a catalogue, none without one (the selector's lists are drawn greyed then).
        const std::vector<SignalInfo>& signalsOf(const SignalCatalogue* catalogue)
        {
            static const std::vector<SignalInfo> none;
            return catalogue != nullptr ? catalogue->GetSignals() : none;
        }

        bool drawSignalSelector(UiContext& context, const std::string& prefix, const SignalCatalogue* catalogue, const std::string& name, std::string& chosen)
        {
            const SignalInfo* current = catalogue != nullptr ? catalogue->Find(name) : nullptr;
            const std::string object = current != nullptr ? (current->Name == "time" ? std::string("time") : current->Object) : std::string();
            const std::string property = current != nullptr ? current->Property : std::string();
            const std::string variable = current != nullptr ? current->Variable : std::string();
            bool changed = false;
            // the first signal that fits what is chosen so far
            const auto pick = [&](const std::string& wantedObject, const std::string& wantedProperty, const std::string& wantedVariable)
            {
                for(const SignalInfo& signal : signalsOf(catalogue))
                {
                    const std::string signalObject = signal.Name == "time" ? std::string("time") : signal.Object;
                    if(signalObject == wantedObject && (wantedProperty.empty() || signal.Property == wantedProperty) && (wantedVariable.empty() || signal.Variable == wantedVariable))
                    {
                        chosen = signal.Name;
                        changed = true;
                        return;
                    }
                }
            };
            ImGui::BeginDisabled(catalogue == nullptr);
            ImGui::SetNextItemWidth(ObjectListWidth * getThemeScale());
            const bool objectOpen = ImGui::BeginCombo(("##object" + prefix).c_str(), object.empty() ? (name.empty() ? "(signal)" : name.c_str()) : object.c_str());
            context.Item(prefix + "/object", object, catalogue != nullptr);
            if(objectOpen)
            {
                std::string last;
                for(const SignalInfo& signal : signalsOf(catalogue))
                {
                    const std::string signalObject = signal.Name == "time" ? std::string("time") : signal.Object;
                    if(signalObject == last)
                    {
                        continue;
                    }
                    last = signalObject;
                    if(ImGui::Selectable(signalObject.c_str(), signalObject == object))
                    {
                        pick(signalObject, "", "");
                    }
                    context.Item(prefix + "/object/option/" + signalObject, signalObject);
                }
                ImGui::EndCombo();
            }
            context.Row(PropertyListWidth * getThemeScale());
            ImGui::SetNextItemWidth(PropertyListWidth * getThemeScale());
            const bool propertyOpen = ImGui::BeginCombo(("##property" + prefix).c_str(), property.c_str());
            context.Item(prefix + "/property", property, catalogue != nullptr);
            if(propertyOpen)
            {
                std::string last;
                for(const SignalInfo& signal : signalsOf(catalogue))
                {
                    if(signal.Object != object || signal.Property == last || signal.Name == "time")
                    {
                        continue;
                    }
                    last = signal.Property;
                    if(ImGui::Selectable(signal.Property.c_str(), signal.Property == property))
                    {
                        pick(object, signal.Property, "");
                    }
                    context.Item(prefix + "/property/option/" + signal.Property, signal.Property);
                }
                ImGui::EndCombo();
            }
            context.Row(VariableListWidth * getThemeScale());
            ImGui::SetNextItemWidth(VariableListWidth * getThemeScale());
            const bool variableOpen = ImGui::BeginCombo(("##variable" + prefix).c_str(), variable.c_str());
            context.Item(prefix + "/variable", variable, catalogue != nullptr);
            if(variableOpen)
            {
                for(const SignalInfo& signal : signalsOf(catalogue))
                {
                    if(signal.Object != object || signal.Property != property || signal.Name == "time")
                    {
                        continue;
                    }
                    if(ImGui::Selectable(signal.Variable.c_str(), signal.Variable == variable))
                    {
                        pick(object, property, signal.Variable);
                    }
                    context.Item(prefix + "/variable/option/" + signal.Variable, signal.Variable);
                }
                ImGui::EndCombo();
            }
            ImGui::EndDisabled();
            return changed && chosen != name;
        }

        bool sameLimit(double a, double b)
        {
            return std::fabs(a - b) <= 1e-9 * std::max(std::max(std::fabs(a), std::fabs(b)), 1e-300);
        }
    }

    void PlotPanel::Draw(UiContext& context, bool& open, uint32_t index)
    {
        const PanelId panel = static_cast<PanelId>(static_cast<uint32_t>(PanelId::PLOT_1) + index);
        const std::string prefix = "plot" + std::to_string(index + 1);
        if(!ImGui::Begin(getPanels()[static_cast<uint32_t>(panel)].Window, &open))
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect(prefix, windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true);
        const EditorSession& session = context.GetSession();
        const PlotDefinition& plot = session.GetPlots()[index];
        const auto withPlot = [index]()
        {
            Json params = Json::object();
            params["plot"] = index + 1;
            return params;
        };
        if(!plot.Used)
        {
            ImGui::TextDisabled("This plot is not in use.");
            if(ui::button(context, prefix + "/create", "Create the plot", ui::Icon::ADD, true, true))
            {
                context.Run("plot.create", withPlot());
            }
            ImGui::End();
            return;
        }
        // The cache is the session's: reading it computes what is missing and nothing else (the panels are given
        // the session to read; the cache is its memory of what was computed).
        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        const SignalCatalogue* catalogue = cache.GetCatalogue();
        std::vector<PlotSeries> series;
        resolvePlot(cache, plot, series);

        // --- the plot's toolbar, over the whole panel: its switches, its actions, the export ---
        ui::beginToolbar(context, prefix + "/toolbar", ui::ToolbarStyle::PANEL);
        const struct
        {
            const char* Name;
            bool Value;
            ui::Icon Glyph;
            const char* Tooltip;
        } flags[] = {{"grid", plot.Grid, ui::Icon::GRID, "Grid"}, {"equal", plot.Equal, ui::Icon::EQUAL_AXES, "Equal axes"}, {"log_x", plot.LogX, ui::Icon::LOG_X, "Logarithmic x axis"}, {"log_y", plot.LogY, ui::Icon::LOG_Y, "Logarithmic y axis"}, {"hold", plot.Hold, ui::Icon::PIN, "Hold: keep the curves of earlier runs"}};
        for(const auto& flag : flags)
        {
            bool value = flag.Value;
            if(ui::toggle(context, prefix + "/" + flag.Name, flag.Tooltip, value, flag.Glyph))
            {
                Json params = withPlot();
                params[flag.Name] = value;
                context.Run("plot.set", std::move(params));
            }
        }
        ui::toolbarSeparator(context);
        if(ui::iconButton(context, prefix + "/fit", ui::Icon::FIT, "Fit", "Fit the axes to the data", {}, !plot.Fit, false, ui::ButtonSize::PANEL, "The axes fit the data"))
        {
            Json params = withPlot();
            params["fit"] = true;
            context.Run("plot.set", std::move(params));
        }
        if(ui::iconButton(context, prefix + "/clear_held", ui::Icon::CLEAR, "Clear held", "Clear the held curves", {}, !plot.Held.empty(), false, ui::ButtonSize::PANEL, "No held curves"))
        {
            Json params = withPlot();
            params["clear_held"] = true;
            context.Run("plot.set", std::move(params));
        }
        if(ui::iconButton(context, prefix + "/remove", ui::Icon::DELETE, "Remove plot", {}, {}, true, false, ui::ButtonSize::PANEL))
        {
            context.Run("plot.remove", withPlot());
        }
        ui::toolbarSeparator(context);
        // the export: a file name, then CSV and PNG
        if(mPath.empty())
        {
            mPath = prefix;
        }
        std::string committed;
        ui::placeWidget(context, 140.0f * getThemeScale());
        if(context.TextField(prefix + "/path", "##path", mPath, committed, 140.0f * getThemeScale()))
        {
            mPath = committed;
        }
        const char* livePath = context.GetLiveText(prefix + "/path");
        const std::string path = livePath != nullptr ? std::string(livePath) : mPath;
        if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
        {
            ImGui::SetTooltip("The file name of an export, without its extension");
        }
        if(ui::iconButton(context, prefix + "/csv", ui::Icon::CSV, "CSV", "Write the curves as CSV (<file>.csv)", {}, !plot.Curves.empty() && !path.empty(), false, ui::ButtonSize::PANEL, "No curve, or no file name"))
        {
            Json params = withPlot();
            params["path"] = path + ".csv";
            context.Run("plot.export_csv", std::move(params));
        }
        if(ui::iconButton(context, prefix + "/png", ui::Icon::IMAGE, "PNG", "Write the plot as a picture (<file>.png)", {}, !path.empty(), false, ui::ButtonSize::PANEL, "No file name"))
        {
            // the picture is taken by a command that draws frames: it cannot run inside this frame, so the
            // layer executes it between two frames
            Json params = withPlot();
            params["path"] = path + ".png";
            context.RunBetweenFrames("plot.export_png", std::move(params));
        }
        ui::endToolbar(context);
        ImGui::Separator();

        // In a panel that is wide enough the controls stand in a column on the left and the plot takes the whole
        // height next to them; in a narrow one they are rows above the plot. Either way a row wraps at the edge.
        const bool beside = ImGui::GetContentRegionAvail().x >= BesideWidth;
        //the controls' rows close together: the dock is low, and the plot keeps its room
        ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(ImGui::GetStyle().ItemSpacing.x, std::floor(ControlsRowGap * getThemeScale())));
        if(beside)
        {
            ImGui::BeginChild("##controls", ImVec2(ControlsWidth, 0.0f));
        }

        // --- the cursor's readout: first, where it shows without scrolling the controls ---
        if(plot.CursorActive)
        {
            const CursorReading reading = readCursor(series, plot.CursorX);
            std::string text = "cursor: no data";
            if(reading.Valid)
            {
                char number[64];
                std::snprintf(number, sizeof(number), "cursor: sample %u, %s = %.9g", reading.Sample, plot.X.c_str(), reading.X);
                text = number;
                uint32_t curve = 0;
                for(const PlotSeries& entry : series)
                {
                    if(!entry.Held && curve < reading.Values.size())
                    {
                        std::snprintf(number, sizeof(number), "%.9g", reading.Values[curve]);
                        text += "   " + entry.Label + " = " + number;
                        context.ItemRect(prefix + "/cursor/" + std::to_string(curve), ImGui::GetCursorScreenPos(), ImGui::GetCursorScreenPos(), true, true, number);
                        curve++;
                    }
                }
            }
            // the button first: the line of values can be longer than the panel is wide
            if(ui::iconButton(context, prefix + "/cursor/clear", ui::Icon::CLOSE, "Clear cursor", "Remove the cursor", {}, true, false, ui::ButtonSize::PANEL))
            {
                Json params = withPlot();
                params["x"] = nullptr;
                context.Run("plot.cursor", std::move(params));
            }
            //the line of values can be longer than the panel is wide: it goes below the button then, and wraps
            context.Row(context.TextWidth(text));
            ImGui::PushTextWrapPos(0.0f);
            ImGui::TextUnformatted(text.c_str());
            ImGui::PopTextWrapPos();
            context.Item(prefix + "/cursor", text);
        }

        // --- the settings row ---
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("X");
        ImGui::SameLine();
        std::string chosen;
        if(drawSignalSelector(context, prefix + "/x", catalogue, plot.X, chosen))
        {
            Json params = withPlot();
            params["x"] = chosen;
            context.Run("plot.set", std::move(params));
        }


        // --- a new curve: a signal from the lists, or an expression ---
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("Y");
        ImGui::SameLine();
        if(drawSignalSelector(context, prefix + "/add", catalogue, mAddSignal, chosen))
        {
            mAddSignal = chosen;
        }
        context.NextOnRow();
        if(ui::button(context, prefix + "/add/curve", "Add curve", ui::Icon::ADD, !mAddSignal.empty() && plot.Curves.size() < MaxPlotCurves))
        {
            Json params = withPlot();
            params["signal"] = mAddSignal;
            context.Run("plot.add_curve", std::move(params));
        }
        context.NextOnRow();
        const std::string expressionItem = prefix + "/add/expression";
        if(context.TextField(expressionItem, "##expression", mExpression, committed, 260.0f))
        {
            mExpression = committed;
        }
        // the expression is read while it is typed: its error shows at once, the plot changes only by the button
        const char* live = context.GetLiveText(expressionItem);
        const std::string typed = live != nullptr ? std::string(live) : mExpression;
        std::string expressionError;
        if(!typed.empty())
        {
            std::string expression;
            std::vector<std::pair<std::string, std::string>> variables;
            if(expandCurveExpression(typed, expression, variables, expressionError) && catalogue != nullptr)
            {
                cache.GetDerived(expression, variables, expressionError);
            }
        }
        context.NextOnRow();
        if(ui::button(context, prefix + "/add/expression_curve", "Add expression", ui::Icon::ADD, !typed.empty() && expressionError.empty() && plot.Curves.size() < MaxPlotCurves))
        {
            Json params = withPlot();
            params["expression"] = typed;
            context.Run("plot.add_curve", std::move(params));
        }
        if(!expressionError.empty())
        {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(getThemeColors().StatusError), "%s", expressionError.c_str());
            context.Item(prefix + "/add/error", expressionError);
        }

        // --- the curves ---
        uint32_t current = 0;
        for(uint32_t i = 0; i < series.size(); ++i)
        {
            const PlotSeries& entry = series[i];
            ImGui::PushID(static_cast<int32_t>(i));
            if(i > 0)
            {
                //a curve - its swatch, its label, its remove button - stays together; the next one goes on a new
                //line where the row is full
                const std::string shown = entry.Error.empty() ? entry.Label : entry.Label + ": " + entry.Error;
                const float spacing = ImGui::GetStyle().ItemSpacing.x;
                context.Row(ImGui::GetFrameHeight() + spacing + context.TextWidth(shown) + (entry.Held ? 0.0f : spacing + ui::getButtonSide(ui::ButtonSize::PANEL)));
            }
            const std::string item = prefix + (entry.Held ? "/held/" + std::to_string(i - static_cast<uint32_t>(plot.Curves.size())) : "/curve/" + std::to_string(i));
            float color[3] = {toColor(entry.Color).x, toColor(entry.Color).y, toColor(entry.Color).z};
            if(ImGui::ColorEdit3("##color", color, ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoLabel | ImGuiColorEditFlags_NoTooltip) && !entry.Held)
            {
                char text[8];
                std::snprintf(text, sizeof(text), "#%02x%02x%02x", static_cast<uint32_t>(std::lround(color[0] * 255.0f)), static_cast<uint32_t>(std::lround(color[1] * 255.0f)), static_cast<uint32_t>(std::lround(color[2] * 255.0f)));
                Json params = withPlot();
                params["curve"] = i;
                params["color"] = text;
                context.Run("plot.set_curve", std::move(params));
            }
            context.Item(item + "/color");
            ImGui::SameLine();
            //a label can be an expression longer than the panel is wide: it wraps
            ImGui::PushTextWrapPos(0.0f);
            if(entry.Error.empty())
            {
                ImGui::TextUnformatted(entry.Label.c_str());
            }
            else
            {
                ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(getThemeColors().StatusError), "%s: %s", entry.Label.c_str(), entry.Error.c_str());
            }
            ImGui::PopTextWrapPos();
            context.Item(item, entry.Error.empty() ? entry.Label : entry.Label + ": " + entry.Error);
            if(!entry.Held)
            {
                ImGui::SameLine();
                if(ui::iconButton(context, item + "/remove", ui::Icon::CLOSE, "Remove the curve", {}, {}, true, false, ui::ButtonSize::PANEL))
                {
                    Json params = withPlot();
                    params["curve"] = i;
                    context.Run("plot.remove_curve", std::move(params));
                }
                current++;
            }
            ImGui::PopID();
        }
        if(session.AreResultsStale())
        {
            context.Row(context.TextWidth("the document changed since this run"));
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("the document changed since this run");
            context.Item(prefix + "/stale", "the document changed since this run");
        }

        ImGui::PopStyleVar();
        if(beside)
        {
            ImGui::EndChild();
            ImGui::SameLine();
            //the plot in a region of its own, as high as the panel
            ImGui::BeginChild("##plotarea", ImVec2(0.0f, 0.0f));
        }

        // --- the plot ---
        // The limits: all data while the plot fits (computed again only when the data or the axes changed), else
        // the definition's. They go to ImPlot through linked variables; what ImPlot leaves in them after the user
        // dragged or zoomed becomes the definition's limits by a command.
        uint64_t key = 14695981039346656037ull;
        hashValue(key, cache.GetGeneration());
        hashValue(key, cache.GetSampleCount());
        hashText(key, plot.X);
        hashValue(key, plot.LogX);
        hashValue(key, plot.LogY);
        for(const PlotSeries& entry : series)
        {
            hashValue(key, entry.X);
            hashValue(key, entry.Y);
            hashValue(key, entry.X != nullptr ? entry.X->size() : 0);
        }
        if(plot.Fit && key != mFitKey)
        {
            computePlotLimits(series, plot.LogX, plot.LogY, mFitLimits);
            mFitKey = key;
        }
        const double wanted[4] = {plot.Fit ? mFitLimits[0] : plot.XMin, plot.Fit ? mFitLimits[1] : plot.XMax, plot.Fit ? mFitLimits[2] : plot.YMin, plot.Fit ? mFitLimits[3] : plot.YMax};
        double linked[4] = {wanted[0], wanted[1], wanted[2], wanted[3]};
        mDrawnPoints = 0;
        //No legend of ImPlot's: the list of curves with its swatches is the legend, and a legend next to the plot
        //takes the plot's width away when a label is long (an expression).
        ImPlotFlags plotFlags = ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect | ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend;
        if(plot.Equal)
        {
            plotFlags |= ImPlotFlags_Equal;
        }
        // the plot takes what is left of the panel, and at least MinPlotHeight (the panel scrolls then)
        if(ImPlot::BeginPlot(plot.Title.empty() ? "##plot" : plot.Title.c_str(), ImVec2(-1.0f, std::max(ImGui::GetContentRegionAvail().y, MinPlotHeight)), plotFlags))
        {
            const ImPlotAxisFlags axisFlags = plot.Grid ? ImPlotAxisFlags_None : ImPlotAxisFlags_NoGridLines;
            ImPlot::SetupAxes(plot.X.c_str(), nullptr, axisFlags, axisFlags);
            ImPlot::SetupAxisScale(ImAxis_X1, plot.LogX ? ImPlotScale_Log10 : ImPlotScale_Linear);
            ImPlot::SetupAxisScale(ImAxis_Y1, plot.LogY ? ImPlotScale_Log10 : ImPlotScale_Linear);
            ImPlot::SetupAxisLinks(ImAxis_X1, &linked[0], &linked[1]);
            ImPlot::SetupAxisLinks(ImAxis_Y1, &linked[2], &linked[3]);
            ImPlot::SetupFinish();
            const ImVec2 plotPosition = ImPlot::GetPlotPos();
            const ImVec2 plotSize = ImPlot::GetPlotSize();
            const uint32_t columns = static_cast<uint32_t>(std::max(plotSize.x, 1.0f));
            if(mDrawn.size() != series.size())
            {
                mDrawn.resize(series.size());
            }
            for(uint32_t i = 0; i < series.size(); ++i)
            {
                const PlotSeries& entry = series[i];
                if(entry.X == nullptr || entry.Y == nullptr)
                {
                    continue;
                }
                // the points of the picture: computed again when the data, the X range or the width changed
                uint64_t drawnKey = 14695981039346656037ull;
                hashValue(drawnKey, cache.GetGeneration());
                hashValue(drawnKey, entry.X);
                hashValue(drawnKey, entry.Y);
                hashValue(drawnKey, entry.X->size());
                hashValue(drawnKey, linked[0]);
                hashValue(drawnKey, linked[1]);
                hashValue(drawnKey, columns);
                hashValue(drawnKey, plot.LogX);
                DrawnCurve& drawn = mDrawn[i];
                if(drawn.Key != drawnKey)
                {
                    drawn.Key = drawnKey;
                    if(plot.LogX)
                    {
                        // columns are even in the logarithm of X
                        mScratch.resize(entry.X->size());
                        for(uint64_t k = 0; k < entry.X->size(); ++k)
                        {
                            mScratch[k] = (*entry.X)[k] > 0.0 ? std::log10((*entry.X)[k]) : std::nan("");
                        }
                        decimatePoints(mScratch, *entry.Y, std::log10(std::max(linked[0], 1e-300)), std::log10(std::max(linked[1], 1e-300)), columns, drawn.X, drawn.Y);
                        for(double& value : drawn.X)
                        {
                            value = std::pow(10.0, value);
                        }
                    }
                    else
                    {
                        decimatePoints(*entry.X, *entry.Y, linked[0], linked[1], columns, drawn.X, drawn.Y);
                    }
                }
                ImPlotSpec spec;
                spec.LineColor = toColor(entry.Color);
                spec.LineWeight = entry.Held ? 1.0f : 1.6f;
                ImGui::PushID(static_cast<int32_t>(i));
                ImPlot::PlotLine(entry.Label.c_str(), drawn.X.data(), drawn.Y.data(), static_cast<int32_t>(drawn.X.size()), spec);
                ImGui::PopID();
                mDrawnPoints += static_cast<uint32_t>(drawn.X.size());
            }
            if(plot.CursorActive)
            {
                const CursorReading reading = readCursor(series, plot.CursorX);
                if(reading.Valid)
                {
                    ImPlotSpec spec;
                    spec.LineColor = ImGui::ColorConvertU32ToFloat4(getThemeColors().TextSecondary);
                    ImPlot::PlotInfLines("##cursor", &reading.X, 1, spec);
                }
            }
            // a click (a press and release without travel) puts the cursor there
            if(ImPlot::IsPlotHovered() && ImGui::IsMouseReleased(ImGuiMouseButton_Left))
            {
                const ImVec2 travel = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0.0f);
                if(travel.x == 0.0f && travel.y == 0.0f)
                {
                    Json params = withPlot();
                    params["x"] = ImPlot::GetPlotMousePos().x;
                    context.Run("plot.cursor", std::move(params));
                }
            }
            ImPlot::EndPlot();
            char text[64];
            std::snprintf(text, sizeof(text), "%u curves, %u points drawn", current, mDrawnPoints);
            context.ItemRect(prefix + "/plot", plotPosition, ImVec2(plotPosition.x + plotSize.x, plotPosition.y + plotSize.y), true, true, text);
            // the user moved the axes (a drag, the wheel, a double click): the limits become the definition's
            if(std::isfinite(linked[0]) && std::isfinite(linked[1]) && std::isfinite(linked[2]) && std::isfinite(linked[3]) && linked[1] > linked[0] && linked[3] > linked[2] && (!sameLimit(linked[0], wanted[0]) || !sameLimit(linked[1], wanted[1]) || !sameLimit(linked[2], wanted[2]) || !sameLimit(linked[3], wanted[3])))
            {
                // equal axes: ImPlot fits the limits to the picture's shape itself, which is no user input
                if(!plot.Equal || ImGui::IsWindowHovered(ImGuiHoveredFlags_ChildWindows))
                {
                    Json params = withPlot();
                    params["limits"] = Json::array({linked[0], linked[1], linked[2], linked[3]});
                    //a drag or a turn of the wheel changes the limits frame after frame: one step of undo
                    const uint64_t frame = context.GetUi().Frame;
                    if(mLimitsToken.empty() || frame > mLimitsFrame + LimitsMergeFrames)
                    {
                        mLimitsToken = context.NewMergeToken();
                    }
                    mLimitsFrame = frame;
                    params["merge"] = mLimitsToken;
                    context.Run("plot.set", std::move(params));
                }
            }
        }
        if(beside)
        {
            ImGui::EndChild();
        }
        ImGui::End();
    }

    void ScopePanel::Draw(UiContext& context, bool& open, uint32_t index, const ScopeDefinition& scope, ImGuiID dock)
    {
        const std::string prefix = "scope" + std::to_string(index + 1);
        const std::string title = "Scope: " + scope.Name + "###" + prefix;
        if(dock != 0)
        {
            ImGui::SetNextWindowDockID(dock, ImGuiCond_FirstUseEver);
        }
        if(context.GetUi().FocusScope == index + 1)
        {
            ImGui::SetNextWindowFocus();
            context.ClearScopeFocusRequest();
        }
        if(!ImGui::Begin(title.c_str(), &open, ImGuiWindowFlags_NoFocusOnAppearing))
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect(prefix, windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true, scope.Name);
        const EditorSession& session = context.GetSession();
        const SimRunner& runner = session.GetSimRunner();
        const SimState runState = runner.GetState();
        const bool runActive = runState == SimState::RUNNING || runState == SimState::PAUSED;
        const std::shared_ptr<SimRecording> recording = runner.GetRecording();
        const bool recordingEmpty = recording == nullptr || recording->GetSampleCount() == 0;
        const ScopeRing* ring = (runActive && (!runner.IsRecording() || recordingEmpty) && session.GetBlockRun() != nullptr) ? session.GetBlockRun()->FindScopeRing(scope.Entity) : nullptr;
        const bool useRing = ring != nullptr && ring->Count > 0 && ring->Width > 0;

        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        std::vector<PlotSeries> series;
        double from = 0.0;
        double to = 0.0;
        bool window = false;
        if(useRing)
        {
            if(mRingSource != ring || mRingWriteCount != ring->WriteCount)
            {
                ring->CopyOrdered(mRingTimes, mRingFlat);
                const uint32_t width = ring->Width;
                const uint64_t samples = mRingTimes.size();
                mRingChannels.resize(width);
                for(uint32_t ch = 0; ch < width; ++ch)
                {
                    mRingChannels[ch].resize(samples);
                    for(uint64_t s = 0; s < samples; ++s)
                    {
                        mRingChannels[ch][s] = mRingFlat[s * width + ch];
                    }
                }
                mRingSource = ring;
                mRingWriteCount = ring->WriteCount;
            }
            if(!mRingTimes.empty())
            {
                to = mRingTimes.back();
                from = scope.Span > 0.0 ? std::max(mRingTimes.front(), to - scope.Span) : mRingTimes.front();
                window = true;
            }
            series.resize(scope.Plot.Curves.size());
            for(uint32_t k = 0; k < scope.Plot.Curves.size(); ++k)
            {
                series[k].Label = scope.Plot.Curves[k].Label.empty() ? scope.Plot.Curves[k].Signal : scope.Plot.Curves[k].Label;
                series[k].Color = scope.Plot.Curves[k].Color;
                if(k < mRingChannels.size() && !mRingTimes.empty())
                {
                    series[k].X = &mRingTimes;
                    series[k].Y = &mRingChannels[k];
                }
                else
                {
                    series[k].Error = "no live channel";
                }
            }
        }
        else
        {
            resolvePlot(cache, scope.Plot, series);
            window = getScopeWindow(cache, scope, from, to);
        }
        char range[160];
        if(window)
        {
            if(useRing)
            {
                std::snprintf(range, sizeof(range), "t %.6g to %.6g%s", from, to, scope.Span > 0.0 ? " (live, last span)" : " (live)");
            }
            else
            {
                std::snprintf(range, sizeof(range), "t %.6g to %.6g%s", from, to, scope.Span > 0.0 ? " (the last span)" : " (the whole run)");
            }
        }
        else
        {
            std::snprintf(range, sizeof(range), "no results: a run records the scope's inputs");
        }
        ImGui::TextDisabled("%s", range);
        context.Item(prefix + "/range", range);
        // the curves, each with its swatch: the legend
        for(uint32_t k = 0; k < series.size(); ++k)
        {
            context.NextOnRow();
            const ImVec4 color = toColor(series[k].Color);
            ImGui::ColorButton(("##swatch" + std::to_string(k)).c_str(), color, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker, ImVec2(ImGui::GetTextLineHeight(), ImGui::GetTextLineHeight()));
            ImGui::SameLine();
            const std::string label = series[k].Label + (series[k].Y == nullptr ? " (" + series[k].Error + ")" : std::string());
            ImGui::TextUnformatted(label.c_str());
            context.Item(prefix + "/curve/" + std::to_string(k), label);
        }
        uint32_t drawn = 0;
        if(ImPlot::BeginPlot(("##" + prefix).c_str(), ImVec2(-1.0f, std::max(ImGui::GetContentRegionAvail().y, MinPlotHeight)), ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect | ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend))
        {
            // the inputs of what is drawn: when they are the ones of the last frame, its points and range are reused
            uint64_t key = 1469598103934665603ull;
            const auto mix = [&key](uint64_t value)
            {
                key = (key ^ value) * 1099511628211ull;
            };
            mix(window ? 1 : 0);
            mix(useRing ? 1 : 0);
            if(useRing)
            {
                mix(reinterpret_cast<uintptr_t>(ring));
                mix(ring->WriteCount);
            }
            mix(std::bit_cast<uint64_t>(from));
            mix(std::bit_cast<uint64_t>(to));
            for(const PlotSeries& entry : series)
            {
                mix(reinterpret_cast<uintptr_t>(entry.X));  // reinterpret_cast: the storage's address identifies the series
                mix(reinterpret_cast<uintptr_t>(entry.Y));  // reinterpret_cast: as above
                mix(entry.X != nullptr ? entry.X->size() : 0);
            }
            const bool fresh = key != mKey;
            if(fresh)
            {
                // the window's time, and the values the curves take in it: from the first sample at `from` on
                mLow = 0.0;
                mHigh = 1.0;
                mAny = false;
                for(const PlotSeries& entry : series)
                {
                    if(!window || entry.X == nullptr || entry.Y == nullptr)
                    {
                        continue;
                    }
                    const uint64_t first = static_cast<uint64_t>(std::lower_bound(entry.X->begin(), entry.X->end(), from) - entry.X->begin());
                    for(uint64_t n = first; n < entry.X->size(); ++n)
                    {
                        const double value = (*entry.Y)[n];
                        if(std::isfinite(value))
                        {
                            mLow = mAny ? std::min(mLow, value) : value;
                            mHigh = mAny ? std::max(mHigh, value) : value;
                            mAny = true;
                        }
                    }
                }
            }
            const double low = mLow;
            const double high = mHigh;
            const bool any = mAny;
            const double margin = any && high > low ? 0.05 * (high - low) : 0.5;
            ImPlot::SetupAxes("time", nullptr);
            ImPlot::SetupAxisLimits(ImAxis_X1, window ? from : 0.0, window && to > from ? to : (window ? from + 1.0 : 1.0), ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, low - margin, high + margin, ImPlotCond_Always);
            ImPlot::SetupFinish();
            const ImVec2 plotPosition = ImPlot::GetPlotPos();
            const ImVec2 plotSize = ImPlot::GetPlotSize();
            const uint32_t columns = static_cast<uint32_t>(std::max(plotSize.x, 1.0f));
            if(fresh || columns != mColumns || mCurvesX.size() != series.size())
            {
                mColumns = columns;
                mCurvesX.resize(series.size());
                mCurvesY.resize(series.size());
                for(uint32_t k = 0; k < series.size(); ++k)
                {
                    mCurvesX[k].clear();
                    mCurvesY[k].clear();
                    if(window && series[k].X != nullptr && series[k].Y != nullptr)
                    {
                        decimatePoints(*series[k].X, *series[k].Y, from, to > from ? to : from + 1.0, columns, mCurvesX[k], mCurvesY[k]);
                    }
                }
                mKey = key;
            }
            for(uint32_t k = 0; window && k < series.size(); ++k)
            {
                if(series[k].X == nullptr || series[k].Y == nullptr)
                {
                    continue;
                }
                ImPlotSpec spec;
                spec.LineColor = toColor(series[k].Color);
                spec.LineWeight = 1.6f;
                ImGui::PushID(static_cast<int32_t>(k));
                ImPlot::PlotLine(series[k].Label.c_str(), mCurvesX[k].data(), mCurvesY[k].data(), static_cast<int32_t>(mCurvesX[k].size()), spec);
                ImGui::PopID();
                drawn += static_cast<uint32_t>(mCurvesX[k].size());
            }
            ImPlot::EndPlot();
            char text[64];
            std::snprintf(text, sizeof(text), "%u curves, %u points drawn", static_cast<uint32_t>(series.size()), drawn);
            context.ItemRect(prefix + "/plot", plotPosition, ImVec2(plotPosition.x + plotSize.x, plotPosition.y + plotSize.y), true, true, text);
        }
        ImGui::End();
    }

    uint32_t PlotPanel::GetDrawnPoints() const
    {
        return mDrawnPoints;
    }

    void SpectrumPanel::Draw(UiContext& context, bool& open)
    {
        if(!ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::SPECTRUM)].Window, &open))
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect("spectrum", windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true);
        const EditorSession& session = context.GetSession();
        const SpectrumSettings& settings = session.GetSpectrum();
        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        //as the plot panel: the controls in a column on the left where the panel is wide enough
        const bool beside = ImGui::GetContentRegionAvail().x >= BesideWidth;
        if(beside)
        {
            ImGui::BeginChild("##controls", ImVec2(ControlsWidth, 0.0f));
        }
        std::string chosen;
        if(drawSignalSelector(context, "spectrum/signal", cache.GetCatalogue(), settings.Signal, chosen))
        {
            Json params = Json::object();
            params["signal"] = chosen;
            context.Run("spectrum.set", std::move(params));
        }
        context.Row(WindowListWidth * getThemeScale());
        ImGui::SetNextItemWidth(WindowListWidth * getThemeScale());
        const std::string window(getWindowName(settings.Window));
        const bool windowOpen = ImGui::BeginCombo("##window", window.c_str());
        context.Item("spectrum/window", window);
        if(windowOpen)
        {
            for(WindowType type : {WindowType::RECTANGULAR, WindowType::HANN, WindowType::HAMMING, WindowType::BLACKMAN, WindowType::FLAT_TOP})
            {
                const std::string name(getWindowName(type));
                if(ImGui::Selectable(name.c_str(), type == settings.Window))
                {
                    Json params = Json::object();
                    params["window"] = name;
                    context.Run("spectrum.set", std::move(params));
                }
                context.Item("spectrum/window/option/" + name, name);
            }
            ImGui::EndCombo();
        }
        const std::pair<const char*, bool> flags[] = {{"remove_mean", settings.RemoveMean}, {"log_x", settings.LogX}, {"log_y", settings.LogY}};
        for(const std::pair<const char*, bool>& flag : flags)
        {
            context.NextOnRow();
            bool value = flag.second;
            if(ui::toggle(context, std::string("spectrum/") + flag.first, flag.first, value))
            {
                Json params = Json::object();
                params[flag.first] = value;
                context.Run("spectrum.set", std::move(params));
            }
        }
        // the range of time, and an expression instead of a signal
        const std::pair<const char*, double> range[] = {{"from", settings.From}, {"to", settings.To}};
        bool firstBound = true;
        for(const std::pair<const char*, double>& bound : range)
        {
            //a label stays with its field; the pair goes on a new line where the row is full
            if(!firstBound)
            {
                context.Row(context.TextWidth(bound.first) + ImGui::GetStyle().ItemSpacing.x + 80.0f);
            }
            firstBound = false;
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(bound.first);
            ImGui::SameLine();
            char text[32];
            std::snprintf(text, sizeof(text), "%.9g", bound.second);
            std::string committed;
            if(context.TextField(std::string("spectrum/") + bound.first, (std::string("##") + bound.first).c_str(), text, committed, 80.0f))
            {
                char* end = nullptr;
                const double typed = std::strtod(committed.c_str(), &end);
                if(end != committed.c_str() && *end == 0 && std::isfinite(typed))
                {
                    Json params = Json::object();
                    params[bound.first] = typed;
                    context.Run("spectrum.set", std::move(params));
                }
            }
        }
        context.Row(context.TextWidth("expression") + ImGui::GetStyle().ItemSpacing.x + 260.0f);
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted("expression");
        ImGui::SameLine();
        std::string committed;
        if(context.TextField("spectrum/expression", "##expression", settings.Expression, committed, 260.0f) && !committed.empty())
        {
            Json params = Json::object();
            params["expression"] = committed;
            context.Run("spectrum.set", std::move(params));
        }

        // the spectrum: computed again only when the results or the settings changed
        uint64_t key = 14695981039346656037ull;
        hashValue(key, cache.GetGeneration());
        hashValue(key, cache.GetSampleCount());
        hashText(key, settings.Signal);
        hashText(key, settings.Expression);
        hashValue(key, settings.From);
        hashValue(key, settings.To);
        hashValue(key, settings.Window);
        hashValue(key, settings.RemoveMean);
        if(key != mKey)
        {
            mKey = key;
            mResult = evaluateSpectrum(cache, settings);
        }
        // the reason there is no spectrum, or its numbers in words: with the controls, wrapped at the edge
        const bool failed = !mResult.Error.empty();
        char text[256];
        ImGui::PushTextWrapPos(0.0f);
        if(failed)
        {
            ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(getThemeColors().StatusError), "%s", mResult.Error.c_str());
            context.Item("spectrum/failure", mResult.Error);
        }
        else
        {
            const Spectrum& values = mResult.Values;
            std::snprintf(text, sizeof(text), "%u samples   sampling rate %.9g   resolution %.9g   peak %.9g at %.9g (phase %.4g rad)", values.SampleCount, mResult.SampleRate, values.Resolution, mResult.PeakBin > 0 ? values.Amplitude[mResult.PeakBin] : 0.0, mResult.PeakBin > 0 ? values.Frequency[mResult.PeakBin] : 0.0,
                          mResult.PeakBin > 0 ? values.Phase[mResult.PeakBin] : 0.0);
            ImGui::TextUnformatted(text);
            context.Item("spectrum/readout", text);
        }
        ImGui::PopTextWrapPos();
        if(beside)
        {
            ImGui::EndChild();
            ImGui::SameLine();
            //the plots in a region of their own: they stack in it, and it scrolls if it is too low for both
            ImGui::BeginChild("##plots", ImVec2(0.0f, 0.0f));
        }
        if(failed)
        {
            if(beside)
            {
                ImGui::EndChild();
            }
            ImGui::End();
            return;
        }
        const Spectrum& spectrum = mResult.Values;
        // a logarithmic axis cannot show the constant part's frequency 0 (nor an amplitude of 0): from bin 1
        const uint32_t firstBin = settings.LogX ? 1 : 0;
        const int32_t bins = static_cast<int32_t>(std::min<uint64_t>(spectrum.Frequency.size(), MaxDrawnPoints)) - static_cast<int32_t>(firstBin);
        //each of the two plots keeps a height at which its axis is readable; a panel too low for both scrolls
        const float height = std::max(0.5f * (ImGui::GetContentRegionAvail().y - ImGui::GetStyle().ItemSpacing.y), MinSpectrumPlotHeight);
        const char* const names[2] = {"amplitude", "phase"};
        for(uint32_t part = 0; part < 2 && bins > 0; ++part)
        {
            if(ImPlot::BeginPlot((std::string("##") + names[part]).c_str(), ImVec2(-1.0f, height), ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect | ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend))
            {
                ImPlot::SetupAxes("frequency", names[part], ImPlotAxisFlags_AutoFit, ImPlotAxisFlags_AutoFit);
                ImPlot::SetupAxisScale(ImAxis_X1, settings.LogX ? ImPlotScale_Log10 : ImPlotScale_Linear);
                ImPlot::SetupAxisScale(ImAxis_Y1, settings.LogY && part == 0 ? ImPlotScale_Log10 : ImPlotScale_Linear);
                ImPlot::SetupFinish();
                const ImVec2 plotPosition = ImPlot::GetPlotPos();
                const ImVec2 plotSize = ImPlot::GetPlotSize();
                ImPlotSpec spec;
                //the theme's plot colours (the spectrum is no document data; a curve's colour is, and keeps its palette)
                spec.LineColor = ImGui::ColorConvertU32ToFloat4(getThemeColors().Plot[part]);
                spec.LineWeight = 1.5f;
                ImPlot::PlotLine(names[part], spectrum.Frequency.data() + firstBin, (part == 0 ? spectrum.Amplitude.data() : spectrum.Phase.data()) + firstBin, bins, spec);
                ImPlot::EndPlot();
                std::snprintf(text, sizeof(text), "%d bins", bins);
                context.ItemRect(std::string("spectrum/") + names[part], plotPosition, ImVec2(plotPosition.x + plotSize.x, plotPosition.y + plotSize.y), true, true, text);
            }
        }
        if(beside)
        {
            ImGui::EndChild();
        }
        ImGui::End();
    }

    void PointsPanel::Draw(UiContext& context, bool& open)
    {
        if(!ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::POINTS)].Window, &open))
        {
            ImGui::End();
            return;
        }
        const ImVec2 windowPosition = ImGui::GetWindowPos();
        context.ItemRect("points", windowPosition, ImVec2(windowPosition.x + ImGui::GetWindowSize().x, windowPosition.y + ImGui::GetWindowSize().y), true, true);
        const EditorSession& session = context.GetSession();
        const std::shared_ptr<SimRecording>& results = session.GetResults();
        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        const uint32_t samples = cache.GetSampleCount();
        if(results == nullptr || samples == 0)
        {
            ImGui::TextDisabled("no results");
            context.Item("points/state", "no results");
            ImGui::End();
            return;
        }
        // the sample: the playback's, else the newest (a running simulation's present state)
        const PlaybackState& playback = session.GetPlayback();
        const uint32_t sample = playback.Active ? std::min(playback.Sample, samples - 1) : samples - 1;
        const SimModelInfo& info = results->GetInfo();
        const SimSettings& sceneSettings = context.GetScene().GetSettings();
        char text[160];
        std::snprintf(text, sizeof(text), "sample %u   t = %.9g", sample, results->GetTime(sample));
        ImGui::TextUnformatted(text);
        context.Item("points/state", text);
        // export: the table, or the history of the selected point
        if(mPath.empty())
        {
            mPath = "points";
        }
        context.NextOnRow();
        std::string committed;
        if(context.TextField("points/path", "##path", mPath, committed, 140.0f))
        {
            mPath = committed;
        }
        const char* livePath = context.GetLiveText("points/path");
        const std::string path = livePath != nullptr ? std::string(livePath) : mPath;
        context.NextOnRow();
        if(ui::iconButton(context, "points/csv", ui::Icon::TABLE, "Table as CSV", "Write the table as CSV (<file>.csv)", {}, !info.Points.empty() && !path.empty(), false, ui::ButtonSize::PANEL, "No sensors, or no file name"))
        {
            Json params = Json::object();
            params["path"] = path + ".csv";
            params["sample"] = sample;
            context.Run("points.export_csv", std::move(params));
        }
        const std::vector<Uuid>& selection = session.GetSelection();
        std::string selectedPoint;
        for(const SimPointInfo& point : info.Points)
        {
            if(std::find(selection.begin(), selection.end(), point.Id) != selection.end() && selectedPoint.empty())
            {
                selectedPoint = point.Id.ToString();
            }
        }
        context.NextOnRow();
        if(ui::iconButton(context, "points/history", ui::Icon::CSV, "History of the selected point as CSV", "Write the selected sensor's history as CSV (<file>_history.csv)", {}, !selectedPoint.empty() && !path.empty(), false, ui::ButtonSize::PANEL, "Select a sensor first"))
        {
            Json params = Json::object();
            params["path"] = path + "_history.csv";
            params["point"] = selectedPoint;
            context.Run("points.export_csv", std::move(params));
        }
        const std::string units[3] = {getUnitLabel(UnitKind::LENGTH, sceneSettings), getUnitLabel(UnitKind::VELOCITY, sceneSettings), getUnitLabel(UnitKind::ACCELERATION, sceneSettings)};
        const bool planar = info.Dimension == ModelDimension::PLANAR;
        const uint32_t axes = planar ? 2 : 3;
        // The numbers of the sample, and each column's width: its widest text (the header, a point's name, a
        // number). The widths are the columns' weights, given every frame: without them Dear ImGui (1.93.0) divides
        // the columns' measured widths by their sum in the table's first frame, when both are 0, and the NaN
        // reaches the window's content size, which it converts to an integer (undefined behaviour; the undefined
        // behaviour sanitizer stops the program there). With them the columns are as wide as Dear ImGui would
        // measure them in later frames.
        const char* const groups[3] = {"", "v", "a"};
        const char* const axisNames[3] = {"x", "y", "z"};
        const uint32_t columns = 1 + 3 * axes;
        std::vector<std::string> headers(columns);
        std::vector<float> widths(columns, 0.0f);
        headers[0] = "point";
        for(uint32_t group = 0; group < 3; ++group)
        {
            for(uint32_t axis = 0; axis < axes; ++axis)
            {
                std::snprintf(text, sizeof(text), "%s%s [%s]", groups[group], axisNames[axis], units[group].c_str());
                headers[1 + group * axes + axis] = text;
            }
        }
        // a model has few points of interest: the cells of all of them, one row per point that has kinematics
        std::vector<std::string> cells;
        for(uint32_t point = 0; point < info.Points.size(); ++point)
        {
            const PointKinematics* kinematics = cache.GetPoint(point);
            if(kinematics == nullptr)
            {
                continue;
            }
            const std::vector<double>* groupsData[3] = {kinematics->Position, kinematics->Velocity, kinematics->Acceleration};
            cells.push_back(info.Points[point].Name);
            for(uint32_t group = 0; group < 3; ++group)
            {
                for(uint32_t axis = 0; axis < axes; ++axis)
                {
                    const double value = sample < groupsData[group][axis].size() ? groupsData[group][axis][sample] : std::nan("");
                    std::snprintf(text, sizeof(text), "%.9g", value);
                    cells.push_back(text);
                }
            }
        }
        for(uint64_t cell = 0; cell < cells.size() + columns; ++cell)
        {
            const std::string& shownText = cell < columns ? headers[cell] : cells[cell - columns];
            float& width = widths[cell % columns];
            width = std::max(width, context.TextWidth(shownText));
        }
        if(ImGui::BeginTable("##points", static_cast<int32_t>(columns), ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp))
        {
            for(uint32_t column = 0; column < columns; ++column)
            {
                ImGui::TableSetupColumn(headers[column].c_str(), ImGuiTableColumnFlags_WidthStretch, std::max(1.0f, widths[column]));
            }
            ImGui::TableHeadersRow();
            std::vector<std::string> shown;
            // at most MaxUiItems rows are named; a model has few points of interest
            uint64_t row = 0;
            for(uint32_t point = 0; point < info.Points.size(); ++point)
            {
                const PointKinematics* kinematics = cache.GetPoint(point);
                if(kinematics == nullptr)
                {
                    continue;
                }
                const std::string& name = info.Points[point].Name;
                const uint32_t earlier = static_cast<uint32_t>(std::count(shown.begin(), shown.end(), name));
                shown.push_back(name);
                const std::string item = "points/" + name + (earlier > 0 ? "#" + std::to_string(earlier + 1) : std::string());
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                ImGui::PushID(static_cast<int32_t>(point));
                const bool selected = std::find(selection.begin(), selection.end(), info.Points[point].Id) != selection.end();
                // a row is the point's entity: a click selects it, as in the hierarchy
                if(ImGui::Selectable(name.c_str(), selected, ImGuiSelectableFlags_SpanAllColumns))
                {
                    Json params = Json::object();
                    params["entities"] = Json::array({info.Points[point].Id.ToString()});
                    context.Run(ImGui::GetIO().KeyCtrl ? (selected ? "selection.remove" : "selection.add") : "selection.set", std::move(params));
                }
                context.Item(item, selected ? "selected" : "");
                ImGui::PopID();
                const std::vector<double>* groupsData[3] = {kinematics->Position, kinematics->Velocity, kinematics->Acceleration};
                const char* const groupItems[3] = {"position", "velocity", "acceleration"};
                for(uint32_t group = 0; group < 3; ++group)
                {
                    for(uint32_t axis = 0; axis < axes; ++axis)
                    {
                        ImGui::TableNextColumn();
                        const double value = sample < groupsData[group][axis].size() ? groupsData[group][axis][sample] : std::nan("");
                        ImGui::TextUnformatted(cells[row * columns + 1 + group * axes + axis].c_str());
                        //the item's text is the number as the shortest text that reads back as the same double
                        context.Item(item + "/" + groupItems[group] + "/" + axisNames[axis], formatDouble(value));
                    }
                }
                ++row;
            }
            ImGui::EndTable();
        }
        ImGui::End();
    }
}
