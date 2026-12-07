#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <limits>
#include <optional>

#include "mse/core/fileio.h"
#include "mse/editor/plots.h"

// The commands of the plots (plot.*), of the frequency analysis (spectrum.*) and of the table of the points of
// interest (points.*). They change the session's plot definitions and settings, never the document; what they
// return are the numbers the panels draw, read through the results cache.
namespace mse::editor
{
    namespace
    {
        // Most values a list of a result holds; longer data are thinned evenly (as the analysis commands do).
        constexpr uint32_t MaxResultValues = 100000;

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        const char* const MergeDoc = "Consecutive executions with the same string on the same plot become one step of undo (for a drag of the axes).";

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        // The position of a member in an object (the number of members if it has none of that name).
        uint32_t memberIndex(const Json& object, std::string_view key)
        {
            uint32_t index = 0;
            for(auto member = object.begin(); member != object.end(); ++member)
            {
                if(member.key() == key)
                {
                    return index;
                }
                ++index;
            }
            return index;
        }

        // Makes the session's plot definitions and the spectrum's settings - as the command has just changed them -
        // the document's: one edit per member of the scene's editor data that differs ("plots", "spectrum"). The
        // edits are what undo takes back and what a model file saves; a command that changed nothing applies none.
        bool commitDefinitions(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const Json& before = session.GetScene().GetEditorData();
            const Json after = writePlotEditorData(before, session.GetPlots(), session.GetSpectrum());
            for(const char* key : {"plots", "spectrum"})
            {
                const Json* old = jsonFind(before, key);
                const Json* now = jsonFind(after, key);
                if((old == nullptr) == (now == nullptr) && (old == nullptr || *old == *now))
                {
                    continue;
                }
                SceneEdit edit;
                edit.Kind = EditKind::EDITOR_DATA;
                edit.Field = key;
                edit.EditorBefore = old != nullptr ? *old : Json(nullptr);
                edit.EditorAfter = now != nullptr ? *now : Json(nullptr);
                //where the member stands among the others, so that undo puts a removed member back in its place
                edit.IndexBefore = memberIndex(before, key);
                edit.IndexAfter = memberIndex(after, key);
                if(!context.Apply(edit))
                {
                    //the session shows what the document holds again
                    session.SyncEditorData(false);
                    return false;
                }
            }
            return true;
        }

        // The plot a command names by its number 1 ... MaxPlots; it must be in use unless `any`.
        PlotDefinition* findPlot(CommandContext& context, bool any, uint32_t& index)
        {
            const int64_t number = context.GetInteger("plot", 0);
            if(number < 1 || number > static_cast<int64_t>(MaxPlots))
            {
                context.FailParam("plot", "there are the plots 1 to " + std::to_string(MaxPlots));
                return nullptr;
            }
            index = static_cast<uint32_t>(number - 1);
            PlotDefinition& plot = context.GetSession().GetPlots()[index];
            if(!plot.Used && !any)
            {
                context.FailParam("plot", "plot " + std::to_string(number) + " is not in use: plot.create makes one");
                return nullptr;
            }
            return &plot;
        }

        void openPlotPanel(EditorSession& session, uint32_t index, bool open)
        {
            session.GetUi().PanelOpen[static_cast<uint32_t>(PanelId::PLOT_1) + index] = open;
        }

        Json plotJson(const PlotDefinition& plot, uint32_t index)
        {
            Json json = Json::object();
            json["plot"] = index + 1;
            json["title"] = plot.Title;
            json["x"] = plot.X;
            Json curves = Json::array();
            for(const PlotCurve& curve : plot.Curves)
            {
                Json item = Json::object();
                item["label"] = curve.Label;
                item["signal"] = curve.Signal;
                item["expression"] = curve.Expression;
                item["color"] = formatPlotColor(curve.Color);
                curves.push_back(std::move(item));
            }
            json["curves"] = std::move(curves);
            Json held = Json::array();
            for(const HeldCurve& curve : plot.Held)
            {
                Json item = Json::object();
                item["label"] = curve.Label;
                item["samples"] = curve.X.size();
                held.push_back(std::move(item));
            }
            json["held"] = std::move(held);
            json["grid"] = plot.Grid;
            json["equal"] = plot.Equal;
            json["log_x"] = plot.LogX;
            json["log_y"] = plot.LogY;
            json["hold"] = plot.Hold;
            json["fit"] = plot.Fit;
            json["limits"] = Json::array({plot.XMin, plot.XMax, plot.YMin, plot.YMax});
            json["cursor"] = plot.CursorActive ? Json(plot.CursorX) : Json(nullptr);
            return json;
        }

        bool checkText(CommandContext& context, const char* key, const std::string& text)
        {
            if(text.size() > MaxPlotTextLength)
            {
                return context.FailParam(key, "longer than " + std::to_string(MaxPlotTextLength) + " bytes");
            }
            return true;
        }

        // A signal name a command gives: with results it must exist; without, any name is taken (a plot can be
        // defined before the run).
        bool checkSignal(CommandContext& context, const char* key, const std::string& name)
        {
            ResultsCache& cache = context.GetSession().GetResultsCache();
            if(name.empty())
            {
                return context.FailParam(key, "a signal's name is expected");
            }
            if(cache.GetCatalogue() != nullptr && !cache.HasSignal(name))
            {
                return context.FailParam(key, "the results have no signal '" + name.substr(0, 96) + "'; analysis.signals lists them");
            }
            return checkText(context, key, name);
        }

        bool checkExpression(CommandContext& context, const char* key, const std::string& text)
        {
            std::string expression;
            std::vector<std::pair<std::string, std::string>> variables;
            std::string error;
            if(text.empty() || !expandCurveExpression(text, expression, variables, error))
            {
                return context.FailParam(key, text.empty() ? "an expression is expected" : error);
            }
            ResultsCache& cache = context.GetSession().GetResultsCache();
            if(cache.GetCatalogue() != nullptr && cache.GetDerived(expression, variables, error) == nullptr)
            {
                return context.FailParam(key, error);
            }
            return checkText(context, key, text);
        }

        bool plotCreate(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const std::string x = context.GetString("x", "time");
            if(!checkSignal(context, "x", x) || !checkText(context, "title", context.GetString("title")))
            {
                return false;
            }
            const int64_t wanted = context.GetInteger("plot", 0);
            if(context.Find("plot") != nullptr && (wanted < 1 || wanted > static_cast<int64_t>(MaxPlots) || session.GetPlots()[static_cast<uint64_t>(wanted - 1)].Used))
            {
                return context.FailParam("plot", wanted < 1 || wanted > static_cast<int64_t>(MaxPlots) ? "there are the plots 1 to " + std::to_string(MaxPlots) : "plot " + std::to_string(wanted) + " is in use");
            }
            for(uint32_t i = 0; i < MaxPlots; ++i)
            {
                PlotDefinition& plot = session.GetPlots()[i];
                if(!plot.Used && (wanted == 0 || wanted == static_cast<int64_t>(i) + 1))
                {
                    plot = PlotDefinition();
                    plot.Used = true;
                    plot.Title = context.GetString("title");
                    plot.X = x;
                    if(!commitDefinitions(context))
                    {
                        return false;
                    }
                    openPlotPanel(session, i, true);
                    session.GetUi().FocusRequested = true;
                    session.GetUi().FocusPanel = static_cast<PanelId>(static_cast<uint32_t>(PanelId::PLOT_1) + i);
                    context.Result()["plot"] = i + 1;
                    return true;
                }
            }
            return context.Fail("all " + std::to_string(MaxPlots) + " plots are in use: plot.remove frees one");
        }

        bool plotRemove(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* plot = findPlot(context, false, index);
            if(plot == nullptr)
            {
                return false;
            }
            *plot = PlotDefinition();
            if(!commitDefinitions(context))
            {
                return false;
            }
            openPlotPanel(context.GetSession(), index, false);
            return true;
        }

        // The curve a command gives as "signal" or "expression".
        bool readCurveSource(CommandContext& context, PlotCurve& curve, bool required)
        {
            const bool hasSignal = context.Find("signal") != nullptr;
            const bool hasExpression = context.Find("expression") != nullptr;
            if(hasSignal == hasExpression)
            {
                return hasSignal || required ? context.FailParam("signal", "give either the signal or the expression") : true;
            }
            if(hasSignal)
            {
                curve.Signal = context.GetString("signal");
                curve.Expression.clear();
                return checkSignal(context, "signal", curve.Signal);
            }
            curve.Expression = context.GetString("expression");
            curve.Signal.clear();
            return checkExpression(context, "expression", curve.Expression);
        }

        bool readCurveLook(CommandContext& context, PlotCurve& curve)
        {
            if(context.Find("label") != nullptr)
            {
                curve.Label = context.GetString("label");
                if(!checkText(context, "label", curve.Label))
                {
                    return false;
                }
            }
            if(context.Find("color") != nullptr && !parsePlotColor(context.GetString("color"), curve.Color))
            {
                return context.FailParam("color", "expected \"#rrggbb\"");
            }
            return true;
        }

        bool plotAddCurve(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* plot = findPlot(context, false, index);
            if(plot == nullptr)
            {
                return false;
            }
            if(plot->Curves.size() >= MaxPlotCurves)
            {
                return context.Fail("a plot has at most " + std::to_string(MaxPlotCurves) + " curves");
            }
            PlotCurve curve;
            curve.Color = getDefaultCurveColor(static_cast<uint32_t>(plot->Curves.size()));
            if(!readCurveSource(context, curve, true) || !readCurveLook(context, curve))
            {
                return false;
            }
            plot->Curves.push_back(std::move(curve));
            context.Result()["curve"] = plot->Curves.size() - 1;
            return commitDefinitions(context);
        }

        PlotCurve* findCurve(CommandContext& context, PlotDefinition& plot)
        {
            const int64_t curve = context.GetInteger("curve", -1);
            if(curve < 0 || curve >= static_cast<int64_t>(plot.Curves.size()))
            {
                context.FailParam("curve", "the plot has " + std::to_string(plot.Curves.size()) + " curves, counted from 0");
                return nullptr;
            }
            return &plot.Curves[static_cast<uint64_t>(curve)];
        }

        bool plotSetCurve(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* plot = findPlot(context, false, index);
            PlotCurve* curve = plot != nullptr ? findCurve(context, *plot) : nullptr;
            if(curve == nullptr)
            {
                return false;
            }
            PlotCurve changed = *curve;
            if(!readCurveSource(context, changed, false) || !readCurveLook(context, changed))
            {
                return false;
            }
            *curve = std::move(changed);
            return commitDefinitions(context);
        }

        bool plotRemoveCurve(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* plot = findPlot(context, false, index);
            PlotCurve* curve = plot != nullptr ? findCurve(context, *plot) : nullptr;
            if(curve == nullptr)
            {
                return false;
            }
            plot->Curves.erase(plot->Curves.begin() + (curve - plot->Curves.data()));
            context.Result()["curves"] = plot->Curves.size();
            return commitDefinitions(context);
        }

        bool plotSet(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* found = findPlot(context, false, index);
            if(found == nullptr)
            {
                return false;
            }
            PlotDefinition plot = *found;
            if(context.Find("title") != nullptr)
            {
                plot.Title = context.GetString("title");
                if(!checkText(context, "title", plot.Title))
                {
                    return false;
                }
            }
            if(context.Find("x") != nullptr)
            {
                plot.X = context.GetString("x");
                if(!checkSignal(context, "x", plot.X))
                {
                    return false;
                }
            }
            const std::pair<const char*, bool*> flags[] = {{"grid", &plot.Grid}, {"equal", &plot.Equal}, {"log_x", &plot.LogX}, {"log_y", &plot.LogY}, {"hold", &plot.Hold}, {"fit", &plot.Fit}};
            for(const std::pair<const char*, bool*>& flag : flags)
            {
                if(const Json* value = context.Find(flag.first))
                {
                    jsonToBool(*value, *flag.second);
                }
            }
            if(const Json* limits = context.Find("limits"))
            {
                double values[4] = {};
                bool valid = limits->size() == 4;
                for(uint32_t i = 0; valid && i < 4; ++i)
                {
                    valid = jsonToDouble((*limits)[i], values[i]) && std::isfinite(values[i]);
                }
                if(!valid || !(values[1] > values[0]) || !(values[3] > values[2]))
                {
                    return context.FailParam("limits", "expected [x_min, x_max, y_min, y_max] with x_min < x_max and y_min < y_max");
                }
                plot.XMin = values[0];
                plot.XMax = values[1];
                plot.YMin = values[2];
                plot.YMax = values[3];
                //limits that are given are meant to be shown
                if(context.Find("fit") == nullptr)
                {
                    plot.Fit = false;
                }
            }
            if(context.Find("clear_held") != nullptr)
            {
                bool clear = false;
                jsonToBool(*context.Find("clear_held"), clear);
                if(clear)
                {
                    plot.Held.clear();
                }
            }
            *found = std::move(plot);
            //consecutive changes of one plot with the same merge token (a drag of its axes) are one step
            context.SetMergeTarget("plot" + std::to_string(index + 1));
            if(!commitDefinitions(context))
            {
                return false;
            }
            context.Result() = plotJson(*found, index);
            return true;
        }

        bool plotGet(CommandContext& context)
        {
            Json plots = Json::array();
            const std::array<PlotDefinition, MaxPlots>& all = context.GetSession().GetPlots();
            if(context.Find("plot") != nullptr)
            {
                uint32_t index = 0;
                const PlotDefinition* plot = findPlot(context, false, index);
                if(plot == nullptr)
                {
                    return false;
                }
                plots.push_back(plotJson(*plot, index));
            }
            else
            {
                for(uint32_t i = 0; i < MaxPlots; ++i)
                {
                    if(all[i].Used)
                    {
                        plots.push_back(plotJson(all[i], i));
                    }
                }
            }
            context.Result()["plots"] = std::move(plots);
            context.Result()["max_plots"] = MaxPlots;
            return true;
        }

        // Removes entries in ui.OpenScopes whose entity is no longer among the document's first MaxScopeTabs scopes,
        // keeping OpenScopes bounded by MaxScopeTabs even in headless runs that draw no frames (rules 9 and 19).
        void pruneOpenScopes(UiState& ui, const std::vector<ScopeDefinition>& scopes)
        {
            const uint64_t limit = std::min<uint64_t>(scopes.size(), MaxScopeTabs);
            std::erase_if(ui.OpenScopes, [&scopes, limit](const Uuid& id)
                          {
                              for(uint64_t i = 0; i < limit; ++i)
                              {
                                  if(scopes[i].Entity == id)
                                  {
                                      return false;
                                  }
                              }
                              return true;
                          });
        }

        bool scopeList(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            std::vector<ScopeDefinition> scopes;
            collectScopes(session.GetScene(), scopes);
            ResultsCache& cache = session.GetResultsCache();
            Json list = Json::array();
            for(uint32_t i = 0; i < scopes.size(); ++i)
            {
                const ScopeDefinition& scope = scopes[i];
                Json item = Json::object();
                item["entity"] = scope.Entity.ToString();
                item["name"] = scope.Name;
                item["tab"] = i < MaxScopeTabs ? Json(i + 1) : Json(nullptr);
                item["open"] = i < MaxScopeTabs && isScopeOpen(session.GetUi(), scope.Entity);
                item["span"] = scope.Span;
                std::vector<PlotSeries> series;
                resolvePlot(cache, scope.Plot, series);
                double from = 0.0;
                double to = 0.0;
                const bool window = getScopeWindow(cache, scope, from, to);
                Json curves = Json::array();
                for(uint32_t k = 0; k < series.size(); ++k)
                {
                    Json curve = Json::object();
                    curve["label"] = series[k].Label;
                    curve["signal"] = scope.Plot.Curves[k].Signal;
                    curve["error"] = series[k].Y != nullptr ? Json(nullptr) : Json(series[k].Error);
                    //the samples in the window and the last value
                    uint32_t samples = 0;
                    double last = std::numeric_limits<double>::quiet_NaN();
                    if(window && series[k].X != nullptr && series[k].Y != nullptr)
                    {
                        for(uint64_t n = 0; n < series[k].X->size(); ++n)
                        {
                            if((*series[k].X)[n] >= from)
                            {
                                samples++;
                                last = (*series[k].Y)[n];
                            }
                        }
                    }
                    curve["samples"] = samples;
                    curve["last"] = numberOrNull(last);
                    curves.push_back(std::move(curve));
                }
                item["curves"] = std::move(curves);
                item["from"] = window ? Json(from) : Json(nullptr);
                item["to"] = window ? Json(to) : Json(nullptr);
                list.push_back(std::move(item));
            }
            context.Result()["scopes"] = std::move(list);
            context.Result()["max_tabs"] = MaxScopeTabs;
            return true;
        }

        bool scopeSetOpen(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            std::vector<ScopeDefinition> scopes;
            collectScopes(session.GetScene(), scopes);
            const uint64_t count = std::min<uint64_t>(scopes.size(), MaxScopeTabs);
            const int64_t tab = context.GetInteger("tab");
            if(tab < 1 || tab > static_cast<int64_t>(count))
            {
                return context.FailParam("tab", "the document has " + std::to_string(count) + " scope tabs (scope.list lists them)");
            }
            bool open = false;
            jsonToBool(*context.Find("open"), open);
            UiState& ui = session.GetUi();
            pruneOpenScopes(ui, scopes);
            const ScopeDefinition& scope = scopes[static_cast<uint64_t>(tab - 1)];
            const bool changed = setScopeOpen(ui, scope.Entity, open);
            if(!open && ui.FocusScope == static_cast<uint32_t>(tab))
            {
                ui.FocusScope = 0;
            }
            context.Result()["open"] = open;
            context.Result()["changed"] = changed;
            context.Result()["name"] = scope.Name;
            return true;
        }

        bool scopeFocus(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            std::vector<ScopeDefinition> scopes;
            collectScopes(session.GetScene(), scopes);
            const uint64_t count = std::min<uint64_t>(scopes.size(), MaxScopeTabs);
            const int64_t tab = context.GetInteger("tab");
            if(tab < 1 || tab > static_cast<int64_t>(count))
            {
                return context.FailParam("tab", "the document has " + std::to_string(count) + " scope tabs (scope.list lists them)");
            }
            UiState& ui = session.GetUi();
            pruneOpenScopes(ui, scopes);
            const ScopeDefinition& scope = scopes[static_cast<uint64_t>(tab - 1)];
            setScopeOpen(ui, scope.Entity, true);
            ui.FocusScope = static_cast<uint32_t>(tab);
            context.Result()["name"] = scope.Name;
            return true;
        }

        Json valuesJson(const std::vector<double>& values, uint64_t stride)
        {
            Json json = Json::array();
            for(uint64_t i = 0; i < values.size(); i += stride)
            {
                json.push_back(numberOrNull(values[i]));
            }
            return json;
        }

        bool plotData(CommandContext& context)
        {
            uint32_t index = 0;
            const PlotDefinition* plot = findPlot(context, false, index);
            if(plot == nullptr)
            {
                return false;
            }
            const int64_t maxPoints = context.GetInteger("max_points", MaxResultValues);
            if(maxPoints < 2 || maxPoints > static_cast<int64_t>(MaxResultValues))
            {
                return context.FailParam("max_points", "expected 2 to " + std::to_string(MaxResultValues));
            }
            ResultsCache& cache = context.GetSession().GetResultsCache();
            std::vector<PlotSeries> series;
            resolvePlot(cache, *plot, series);
            const uint64_t samples = cache.GetSampleCount();
            const uint64_t stride = std::max<uint64_t>((samples + static_cast<uint64_t>(maxPoints) - 1) / static_cast<uint64_t>(maxPoints), 1);
            Json curves = Json::array();
            Json held = Json::array();
            for(const PlotSeries& entry : series)
            {
                Json item = Json::object();
                item["label"] = entry.Label;
                item["color"] = formatPlotColor(entry.Color);
                item["failure"] = entry.Error.empty() ? Json(nullptr) : Json(entry.Error);
                const uint64_t own = entry.Held && entry.X != nullptr ? std::max<uint64_t>((entry.X->size() + static_cast<uint64_t>(maxPoints) - 1) / static_cast<uint64_t>(maxPoints), 1) : stride;
                item["x"] = entry.X != nullptr ? valuesJson(*entry.X, own) : Json::array();
                item["y"] = entry.Y != nullptr ? valuesJson(*entry.Y, own) : Json::array();
                (entry.Held ? held : curves).push_back(std::move(item));
            }
            context.Result()["plot"] = index + 1;
            context.Result()["x"] = plot->X;
            context.Result()["samples"] = samples;
            context.Result()["stride"] = stride;
            context.Result()["curves"] = std::move(curves);
            context.Result()["held"] = std::move(held);
            context.Result()["stale"] = context.GetSession().AreResultsStale();
            return true;
        }

        bool plotCursor(CommandContext& context)
        {
            uint32_t index = 0;
            PlotDefinition* plot = findPlot(context, false, index);
            if(plot == nullptr)
            {
                return false;
            }
            const Json* x = context.Find("x");
            if(x == nullptr || x->is_null())
            {
                plot->CursorActive = false;
                context.Result()["active"] = false;
                return true;
            }
            double value = 0.0;
            if(!jsonToDouble(*x, value) || !std::isfinite(value))
            {
                return context.FailParam("x", "expected a number, or null to take the cursor away");
            }
            plot->CursorActive = true;
            plot->CursorX = value;
            std::vector<PlotSeries> series;
            resolvePlot(context.GetSession().GetResultsCache(), *plot, series);
            const CursorReading reading = readCursor(series, value);
            context.Result()["active"] = true;
            context.Result()["found"] = reading.Valid;
            context.Result()["sample"] = reading.Valid ? Json(reading.Sample) : Json(nullptr);
            context.Result()["x"] = reading.Valid ? numberOrNull(reading.X) : Json(nullptr);
            Json values = Json::array();
            uint32_t curve = 0;
            for(const PlotSeries& entry : series)
            {
                if(!entry.Held)
                {
                    Json item = Json::object();
                    item["label"] = entry.Label;
                    item["value"] = reading.Valid && curve < reading.Values.size() ? numberOrNull(reading.Values[curve]) : Json(nullptr);
                    values.push_back(std::move(item));
                    curve++;
                }
            }
            context.Result()["values"] = std::move(values);
            return true;
        }

        bool plotExportCsv(CommandContext& context)
        {
            uint32_t index = 0;
            const PlotDefinition* plot = findPlot(context, false, index);
            if(plot == nullptr)
            {
                return false;
            }
            std::vector<PlotSeries> series;
            resolvePlot(context.GetSession().GetResultsCache(), *plot, series);
            for(const PlotSeries& entry : series)
            {
                if(!entry.Error.empty())
                {
                    return context.Fail("the curve '" + entry.Label.substr(0, 96) + "' has no data: " + entry.Error);
                }
            }
            if(series.empty())
            {
                return context.Fail("the plot has no curves");
            }
            std::string tooLarge;
            if(!checkPlotCsvSize(series, tooLarge))
            {
                return context.Fail(tooLarge);
            }
            const std::filesystem::path path = context.GetString("path");
            const std::string text = writePlotCsv(*plot, series);
            if(!writeTextFile(path, text))
            {
                return context.FailAt("path", ErrorFile, "cannot write '" + path.string().substr(0, 200) + "'");
            }
            context.Result()["path"] = path.string();
            context.Result()["bytes"] = text.size();
            context.Result()["columns"] = std::count(text.begin(), text.begin() + static_cast<int64_t>(text.find('\n')), ',') + 1;
            return true;
        }

        bool plotExportPng(CommandContext& context)
        {
            uint32_t index = 0;
            if(findPlot(context, false, index) == nullptr)
            {
                return false;
            }
            // The picture is the plot as the panel draws it: the panel is brought to the front, three frames are
            // drawn, and the rectangle of the plot is cut from the frame (ui.screenshot does both).
            EditorSession& session = context.GetSession();
            const std::string panel = "plot" + std::to_string(index + 1);
            const CommandRegistry& registry = context.GetRegistry();
            openPlotPanel(session, index, true);
            Json focus = Json::object();
            focus["panel"] = panel;
            Json frames = Json::object();
            frames["count"] = 3;
            Json shot = Json::object();
            shot["path"] = context.GetString("path");
            shot["item"] = panel + "/plot";
            CommandOutcome outcome = registry.Execute(session, "ui.focus", focus);
            if(outcome.Status == CommandStatus::OK)
            {
                outcome = registry.Execute(session, "ui.frames", frames);
            }
            if(outcome.Status == CommandStatus::OK)
            {
                outcome = registry.Execute(session, "ui.screenshot", shot);
            }
            if(outcome.Status != CommandStatus::OK)
            {
                //the code of the command that failed (needs_frames, file_error) is this command's
                return outcome.Path == "path" ? context.FailAt("path", outcome.Code, outcome.Error) : context.FailCode(outcome.Code, outcome.Error);
            }
            context.Result() = outcome.Result;
            return true;
        }

        // --- spectrum ---

        Json spectrumSettingsJson(const SpectrumSettings& settings)
        {
            Json json = Json::object();
            json["signal"] = settings.Signal;
            json["expression"] = settings.Expression;
            json["from"] = settings.From;
            json["to"] = settings.To;
            json["window"] = std::string(getWindowName(settings.Window));
            json["remove_mean"] = settings.RemoveMean;
            json["log_x"] = settings.LogX;
            json["log_y"] = settings.LogY;
            return json;
        }

        bool spectrumSet(CommandContext& context)
        {
            SpectrumSettings settings = context.GetSession().GetSpectrum();
            if(context.Find("signal") != nullptr && context.Find("expression") != nullptr)
            {
                return context.FailParam("signal", "give either the signal or the expression");
            }
            if(context.Find("signal") != nullptr)
            {
                settings.Signal = context.GetString("signal");
                settings.Expression.clear();
                //an empty signal takes the choice away (the state of a model in which none was made)
                if(!settings.Signal.empty() && !checkSignal(context, "signal", settings.Signal))
                {
                    return false;
                }
            }
            if(context.Find("expression") != nullptr)
            {
                settings.Expression = context.GetString("expression");
                settings.Signal.clear();
                if(!checkExpression(context, "expression", settings.Expression))
                {
                    return false;
                }
            }
            settings.From = context.GetNumber("from", settings.From);
            settings.To = context.GetNumber("to", settings.To);
            if(!std::isfinite(settings.From) || !std::isfinite(settings.To))
            {
                return context.FailParam("from", "expected times");
            }
            if(context.Find("window") != nullptr)
            {
                findWindow(context.GetString("window"), settings.Window);
            }
            const std::pair<const char*, bool*> flags[] = {{"remove_mean", &settings.RemoveMean}, {"log_x", &settings.LogX}, {"log_y", &settings.LogY}};
            for(const std::pair<const char*, bool*>& flag : flags)
            {
                if(const Json* value = context.Find(flag.first))
                {
                    jsonToBool(*value, *flag.second);
                }
            }
            context.GetSession().GetSpectrum() = settings;
            context.Result()["settings"] = spectrumSettingsJson(settings);
            return commitDefinitions(context);
        }

        bool spectrumGet(CommandContext& context)
        {
            const int64_t maxBins = context.GetInteger("max_bins", MaxResultValues);
            if(maxBins < 1 || maxBins > static_cast<int64_t>(MaxResultValues))
            {
                return context.FailParam("max_bins", "expected 1 to " + std::to_string(MaxResultValues));
            }
            EditorSession& session = context.GetSession();
            const SpectrumResult spectrum = evaluateSpectrum(session.GetResultsCache(), session.GetSpectrum());
            Json& result = context.Result();
            result["settings"] = spectrumSettingsJson(session.GetSpectrum());
            result["failure"] = spectrum.Error.empty() ? Json(nullptr) : Json(spectrum.Error);
            const bool valid = spectrum.Error.empty();
            const uint64_t bins = valid ? std::min<uint64_t>(spectrum.Values.Frequency.size(), static_cast<uint64_t>(maxBins)) : 0;
            result["samples"] = valid ? spectrum.Values.SampleCount : 0;
            result["first_sample"] = spectrum.First;
            result["last_sample"] = spectrum.Last;
            result["sample_period"] = valid ? Json(spectrum.SamplePeriod) : Json(nullptr);
            result["sample_rate"] = valid ? Json(spectrum.SampleRate) : Json(nullptr);
            result["resolution"] = valid ? Json(spectrum.Values.Resolution) : Json(nullptr);
            result["bins"] = valid ? spectrum.Values.Frequency.size() : 0;
            Json frequency = Json::array();
            Json amplitude = Json::array();
            Json phase = Json::array();
            for(uint64_t bin = 0; bin < bins; ++bin)
            {
                frequency.push_back(spectrum.Values.Frequency[bin]);
                amplitude.push_back(numberOrNull(spectrum.Values.Amplitude[bin]));
                phase.push_back(numberOrNull(spectrum.Values.Phase[bin]));
            }
            result["frequency"] = std::move(frequency);
            result["amplitude"] = std::move(amplitude);
            result["phase"] = std::move(phase);
            Json peak = Json::object();
            const bool hasPeak = valid && spectrum.PeakBin > 0;
            peak["bin"] = hasPeak ? Json(spectrum.PeakBin) : Json(nullptr);
            peak["frequency"] = hasPeak ? Json(spectrum.Values.Frequency[spectrum.PeakBin]) : Json(nullptr);
            peak["amplitude"] = hasPeak ? numberOrNull(spectrum.Values.Amplitude[spectrum.PeakBin]) : Json(nullptr);
            peak["phase"] = hasPeak ? numberOrNull(spectrum.Values.Phase[spectrum.PeakBin]) : Json(nullptr);
            result["peak"] = std::move(peak);
            return true;
        }

        // --- points of interest ---

        // The sample the table shows unless one is given: the playback's, else the newest.
        bool readTableSample(CommandContext& context, ResultsCache& cache, uint32_t& sample)
        {
            const uint32_t samples = cache.GetSampleCount();
            if(cache.GetCatalogue() == nullptr || samples == 0)
            {
                return context.FailCode(ErrorNoResults, "there are no results: run a simulation or load results");
            }
            const PlaybackState& playback = context.GetSession().GetPlayback();
            sample = playback.Active ? std::min(playback.Sample, samples - 1) : samples - 1;
            if(context.Find("sample") != nullptr)
            {
                const int64_t given = context.GetInteger("sample");
                if(given < 0 || given >= static_cast<int64_t>(samples))
                {
                    return context.FailParam("sample", "there is no such sample: the results have " + std::to_string(samples));
                }
                sample = static_cast<uint32_t>(given);
            }
            return true;
        }

        Json vectorJson(const std::vector<double> values[3], uint32_t sample)
        {
            Json json = Json::array();
            for(uint32_t axis = 0; axis < 3; ++axis)
            {
                json.push_back(sample < values[axis].size() ? numberOrNull(values[axis][sample]) : Json(nullptr));
            }
            return json;
        }

        bool pointsTable(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            ResultsCache& cache = session.GetResultsCache();
            uint32_t sample = 0;
            if(!readTableSample(context, cache, sample))
            {
                return false;
            }
            const SimModelInfo& info = session.GetResults()->GetInfo();
            Json rows = Json::array();
            for(uint32_t point = 0; point < info.Points.size(); ++point)
            {
                const PointKinematics* kinematics = cache.GetPoint(point);
                if(kinematics == nullptr)
                {
                    continue;
                }
                Json row = Json::object();
                row["name"] = info.Points[point].Name;
                row["entity"] = info.Points[point].Id.ToString();
                row["body"] = info.Points[point].Body < info.Bodies.size() ? info.Bodies[info.Points[point].Body].Name : std::string();
                row["position"] = vectorJson(kinematics->Position, sample);
                row["velocity"] = vectorJson(kinematics->Velocity, sample);
                row["acceleration"] = vectorJson(kinematics->Acceleration, sample);
                rows.push_back(std::move(row));
            }
            context.Result()["sample"] = sample;
            context.Result()["time"] = session.GetResults()->GetTime(sample);
            context.Result()["points"] = std::move(rows);
            return true;
        }

        bool pointsExportCsv(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            ResultsCache& cache = session.GetResultsCache();
            uint32_t sample = 0;
            if(!readTableSample(context, cache, sample))
            {
                return false;
            }
            const SimModelInfo& info = session.GetResults()->GetInfo();
            const auto number = [](const std::vector<double>& values, uint32_t at)
            {
                return at < values.size() && std::isfinite(values[at]) ? formatDouble(values[at]) : std::string();
            };
            const auto quoted = [](const std::string& name)
            {
                std::string text = "\"";
                for(char c : name)
                {
                    text += c;
                    if(c == '"')
                    {
                        text += '"';
                    }
                }
                return text + "\"";
            };
            const auto columns = [&number](const PointKinematics& kinematics, uint32_t at)
            {
                std::string text;
                for(const std::vector<double>* group : {kinematics.Position, kinematics.Velocity, kinematics.Acceleration})
                {
                    for(uint32_t axis = 0; axis < 3; ++axis)
                    {
                        text += "," + number(group[axis], at);
                    }
                }
                return text;
            };
            const char* const header = ",x,y,z,vx,vy,vz,ax,ay,az\n";
            std::string text;
            uint32_t rows = 0;
            if(context.Find("point") != nullptr)
            {
                // the whole history of one point: a line per sample
                const std::string name = context.GetString("point");
                const PointKinematics* kinematics = nullptr;
                for(uint32_t point = 0; point < info.Points.size(); ++point)
                {
                    if(info.Points[point].Name == name || info.Points[point].Id.ToString() == name)
                    {
                        kinematics = cache.GetPoint(point);
                    }
                }
                if(kinematics == nullptr)
                {
                    return context.FailParam("point", "the results have no point of interest '" + name.substr(0, 96) + "'");
                }
                const std::vector<double>* times = cache.GetSeries("time");
                text = std::string("time") + header;
                for(uint32_t at = 0; at < cache.GetSampleCount(); ++at)
                {
                    text += number(*times, at) + columns(*kinematics, at) + "\n";
                    rows++;
                }
            }
            else
            {
                // the table: a line per point, at the sample
                text = std::string("point") + header;
                for(uint32_t point = 0; point < info.Points.size(); ++point)
                {
                    if(const PointKinematics* kinematics = cache.GetPoint(point))
                    {
                        text += quoted(info.Points[point].Name) + columns(*kinematics, sample) + "\n";
                        rows++;
                    }
                }
            }
            const std::filesystem::path path = context.GetString("path");
            if(!writeTextFile(path, text))
            {
                return context.FailAt("path", ErrorFile, "cannot write '" + path.string().substr(0, 200) + "'");
            }
            context.Result()["path"] = path.string();
            context.Result()["rows"] = rows;
            context.Result()["sample"] = sample;
            return true;
        }
    }

    void registerPlotCommands(CommandRegistry& registry)
    {
        const Json plotNumber = integerSchema("The plot's number, from 1.");
        const Json signalParam = stringSchema("A signal's name (analysis.signals lists them).");
        const Json expressionParam = stringSchema("An expression over signals, each in braces: \"{slider.position.x} - 0.05 * cos({crank.position.phi})\"; t is the time, and the run's parameters can be used.");
        const Json colorParam = stringSchema("The curve's color: \"#rrggbb\".");
        const Json curveSchema = objectSchema({{"label", stringSchema("The legend's text; empty: the signal or expression.")}, {"signal", stringSchema("The signal, or empty.")}, {"expression", stringSchema("The expression, or empty.")}, {"color", colorParam}});
        const Json plotSchema = objectSchema({{"plot", plotNumber},
                                              {"title", stringSchema("The title.")},
                                              {"x", stringSchema("The signal on the X axis.")},
                                              {"curves", arraySchema(curveSchema, "The curves.")},
                                              {"held", arraySchema(objectSchema({{"label", stringSchema("The legend's text.")}, {"samples", integerSchema("Number of points kept.")}}), "Curves kept from earlier results.")},
                                              {"grid", booleanSchema("Grid lines.")},
                                              {"equal", booleanSchema("The same scale on both axes.")},
                                              {"log_x", booleanSchema("Logarithmic X axis.")},
                                              {"log_y", booleanSchema("Logarithmic Y axis.")},
                                              {"hold", booleanSchema("Keep the curves of results that are replaced.")},
                                              {"fit", booleanSchema("The axes show all data; else the limits.")},
                                              {"limits", arraySchema(numberSchema("An axis value."), "[x_min, x_max, y_min, y_max], used while fit is false.")},
                                              {"cursor", anySchema("The cursor's X value, or null.")}});
        const Json seriesSchema = objectSchema({{"label", stringSchema("The legend's text.")}, {"color", colorParam}, {"failure", anySchema("Why the curve has no data, or null.")}, {"x", arraySchema(anySchema("A number, or null where the value is not finite."), "The X values.")}, {"y", arraySchema(anySchema("A number or null."), "The Y values.")}});
        registry.Register({"plot.create",
                           "Takes the first free plot, opens its panel and returns its number. A plot shows curves of the session's results against a signal on the X axis. Its definition - not its data - is part of the document: it is saved with the model as editor data, which the simulation does not read, and creating or changing a plot is a step of undo.",
                           objectSchema({{"title", stringSchema("The title."), false}, {"x", stringSchema("The signal on the X axis; time if not given."), false}, {"plot", integerSchema("A particular free plot, by its number, instead of the first."), false}}),
                           objectSchema({{"plot", plotNumber}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"title": "slider against crank angle", "x": "crank.position.phi"})"),
                           plotCreate});
        registry.Register({"plot.remove", "Frees a plot: its curves are dropped and its panel closes. Undo brings the definition back, not the held curves.", objectSchema({{"plot", plotNumber}}), objectSchema({}), CommandEffect::UNDOABLE, example(R"({"plot": 1})"), plotRemove});
        registry.Register({"plot.add_curve",
                           "Adds a curve to a plot: a signal, or an expression over signals. With results present the signal must exist and the expression must evaluate.",
                           objectSchema({{"plot", plotNumber}, {"signal", signalParam, false}, {"expression", expressionParam, false}, {"label", stringSchema("The legend's text."), false}, {"color", colorParam, false}}),
                           objectSchema({{"curve", integerSchema("The curve's index in the plot, from 0.")}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"plot": 1, "signal": "slider.position.x"})"),
                           plotAddCurve});
        registry.Register({"plot.set_curve",
                           "Changes a curve of a plot: what it shows, its label, its color.",
                           objectSchema({{"plot", plotNumber}, {"curve", integerSchema("The curve's index, from 0.")}, {"signal", signalParam, false}, {"expression", expressionParam, false}, {"label", stringSchema("The legend's text."), false}, {"color", colorParam, false}}),
                           objectSchema({}),
                           CommandEffect::UNDOABLE,
                           example(R"({"plot": 1, "curve": 0, "color": "#ff8800", "label": "slider"})"),
                           plotSetCurve});
        registry.Register({"plot.remove_curve", "Removes a curve from a plot.", objectSchema({{"plot", plotNumber}, {"curve", integerSchema("The curve's index, from 0.")}}), objectSchema({{"curves", integerSchema("Number of curves left.")}}), CommandEffect::UNDOABLE, example(R"({"plot": 1, "curve": 0})"), plotRemoveCurve});
        registry.Register({"plot.set",
                           "Sets a plot's title, X signal, grid, equal axes, logarithmic axes, hold, fit and limits; clear_held drops the curves kept from earlier results (they are not part of the document: that is no step of undo). Giving limits switches fit off.",
                           objectSchema({{"plot", plotNumber},
                                         {"title", stringSchema("The title."), false},
                                         {"x", stringSchema("The signal on the X axis."), false},
                                         {"grid", booleanSchema("Grid lines."), false},
                                         {"equal", booleanSchema("The same scale on both axes."), false},
                                         {"log_x", booleanSchema("Logarithmic X axis."), false},
                                         {"log_y", booleanSchema("Logarithmic Y axis."), false},
                                         {"hold", booleanSchema("Keep the curves of results that are replaced, at most 8."), false},
                                         {"fit", booleanSchema("The axes show all data."), false},
                                         {"limits", arraySchema(numberSchema("An axis value."), "[x_min, x_max, y_min, y_max]."), false},
                                         {"clear_held", booleanSchema("True drops the held curves."), false},
                                         {"merge", stringSchema(MergeDoc), false}}),
                           plotSchema,
                           CommandEffect::UNDOABLE,
                           example(R"({"plot": 1, "grid": false, "limits": [0.0, 2.0, 0.2, 0.5]})"),
                           plotSet});
        registry.Register({"plot.get", "Returns the definitions of the plots in use, or of one.", objectSchema({{"plot", plotNumber, false}}), objectSchema({{"plots", arraySchema(plotSchema, "The plots.")}, {"max_plots", integerSchema("How many plots there can be.")}}), CommandEffect::READ_ONLY, example("{}"), plotGet});
        registry.Register({"scope.list",
                           "Returns the scope blocks of the document (the Block component of kind scope) in scene order: the first eight can open a live plot window docked with the plots (closed by default; scope.set_open or scope.focus opens one). A scope's curves are the outputs of its inputs (the channels block.<identifier>.value of the session's results) against time, over the last span seconds of the results (span 0: all of them).",
                           objectSchema({}),
                           objectSchema({{"scopes",
                                          arraySchema(objectSchema({{"entity", stringSchema("The scope's entity.")},
                                                                    {"name", stringSchema("Its name: the tab's title.")},
                                                                    {"tab", anySchema("The number of its tab, 1 to 8, or null for a scope beyond the eighth.")},
                                                                    {"open", booleanSchema("Whether the scope's plot window is open (false by default and for a scope beyond the eighth).")},
                                                                    {"span", numberSchema("Seconds shown before the last sample; 0: the whole run.")},
                                                                    {"from", anySchema("The first time shown, or null without results.")},
                                                                    {"to", anySchema("The last time shown (the last sample's), or null.")},
                                                                    {"curves", arraySchema(objectSchema({{"label", stringSchema("The input block's name.")}, {"signal", stringSchema("The channel.")}, {"error", anySchema("Why the curve has no data (no results, a channel the results do not have), or null.")}, {"samples", integerSchema("Samples in the window.")}, {"last", anySchema("The value of the last sample in the window, or null.")}}), "One per input.")}}),
                                                      "The scopes.")},
                                         {"max_tabs", integerSchema("How many scopes get a tab.")}}),
                           CommandEffect::READ_ONLY,
                           example("{}"),
                           scopeList});
        registry.Register({"scope.set_open",
                           "Opens or closes a scope block's live plot window (closed by default; the scope's node preview in the diagram still updates while closed).",
                           objectSchema({{"tab", integerSchema("The tab: 1 to 8, as scope.list numbers them.")}, {"open", booleanSchema("True to open the scope's plot window, false to close it.")}}),
                           objectSchema({{"open", booleanSchema("Whether the scope's plot window is open now.")}, {"changed", booleanSchema("False if the window was already in that state.")}, {"name", stringSchema("The scope's name.")}}),
                           CommandEffect::SESSION,
                           example(R"({"tab": 1, "open": true})"),
                           scopeSetOpen});
        registry.Register({"scope.focus",
                           "Opens a scope's plot window if closed and brings it to the front of its dock in the next frame (a program that draws frames).",
                           objectSchema({{"tab", integerSchema("The tab: 1 to 8, as scope.list numbers them.")}}),
                           objectSchema({{"name", stringSchema("The scope's name.")}}),
                           CommandEffect::SESSION,
                           example(R"({"tab": 1})"),
                           scopeFocus});
        registry.Register({"plot.data",
                           "Returns what a plot shows as numbers: for every curve its X and Y values, one per sample of the results - exactly the signals' values (the picture is thinned for drawing, this is not, unless there are more samples than max_points: then every stride-th).",
                           objectSchema({{"plot", plotNumber}, {"max_points", integerSchema("Most values per list, 2 to 100000 (the default)."), false}}),
                           objectSchema({{"plot", plotNumber},
                                         {"x", stringSchema("The signal on the X axis.")},
                                         {"samples", integerSchema("Number of samples of the results.")},
                                         {"stride", integerSchema("Every stride-th sample is returned; 1: all.")},
                                         {"curves", arraySchema(seriesSchema, "The curves.")},
                                         {"held", arraySchema(seriesSchema, "The curves kept from earlier results.")},
                                         {"stale", booleanSchema("True if the document changed since the run of these results started.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"plot": 1})"),
                           plotData});
        registry.Register({"plot.cursor",
                           "Puts a plot's cursor at an X value and returns the sample it snaps to - the one whose X is nearest - with the value of every curve at that sample. null takes the cursor away.",
                           objectSchema({{"plot", plotNumber}, {"x", anySchema("The X value, or null.")}}),
                           objectSchema({{"active", booleanSchema("Whether the plot has a cursor now.")},
                                         {"found", booleanSchema("False if the plot has no data to snap to."), false},
                                         {"sample", anySchema("The sample, or null."), false},
                                         {"x", anySchema("The X value of that sample, or null."), false},
                                         {"values", arraySchema(objectSchema({{"label", stringSchema("The curve.")}, {"value", anySchema("Its value at the sample, or null.")}}), "The curves' values."), false}}),
                           CommandEffect::SESSION,
                           example(R"({"plot": 1, "x": 0.75})"),
                           plotCursor});
        registry.Register({"plot.export_csv",
                           "Writes exactly the data a plot shows as CSV: a column for the X signal and one per curve, a line per sample, numbers that read back as the same doubles; held curves follow as pairs of columns.",
                           objectSchema({{"plot", plotNumber}, {"path", pathSchema("The file to write.")}}),
                           objectSchema({{"path", stringSchema("The file written.")}, {"bytes", integerSchema("Its size.")}, {"columns", integerSchema("Number of columns.")}}),
                           CommandEffect::SESSION,
                           example(R"({"plot": 1, "path": "plot.csv"})"),
                           plotExportCsv});
        registry.Register({"plot.export_png",
                           "Writes the picture of a plot as its panel draws it: the panel is brought to the front, three frames are drawn, and the plot's rectangle of the frame is written. Needs frames.",
                           objectSchema({{"plot", plotNumber}, {"path", pathSchema("The PNG file to write.")}}),
                           objectSchema({{"path", stringSchema("The file written.")}, {"width", integerSchema("Width in pixels.")}, {"height", integerSchema("Height in pixels.")}}),
                           CommandEffect::SESSION,
                           example(R"({"plot": 1, "path": "plot.png"})"),
                           plotExportPng});

        const Json spectrumSettings = objectSchema({{"signal", stringSchema("The signal, or empty.")},
                                                    {"expression", stringSchema("The expression, or empty.")},
                                                    {"from", numberSchema("Start of the range of time.")},
                                                    {"to", numberSchema("End of the range; not above from: all of the results.")},
                                                    {"window", enumSchema({"rectangular", "hann", "hamming", "blackman", "flat_top"}, "The window function.")},
                                                    {"remove_mean", booleanSchema("The mean is subtracted first.")},
                                                    {"log_x", booleanSchema("Logarithmic frequency axis.")},
                                                    {"log_y", booleanSchema("Logarithmic amplitude axis.")}});
        registry.Register({"spectrum.set",
                           "Sets what the frequency analysis panel shows: the signal or expression, the range of time, the window function, whether the mean is removed, and the axes. An empty signal takes the choice away. The settings are saved with the model as editor data (not at all while they are the default ones); changing them is a step of undo.",
                           objectSchema({{"signal", signalParam, false},
                                         {"expression", expressionParam, false},
                                         {"from", numberSchema("Start of the range of time."), false},
                                         {"to", numberSchema("End of the range; not above from: all."), false},
                                         {"window", enumSchema({"rectangular", "hann", "hamming", "blackman", "flat_top"}, "The window function."), false},
                                         {"remove_mean", booleanSchema("Subtract the mean first."), false},
                                         {"log_x", booleanSchema("Logarithmic frequency axis."), false},
                                         {"log_y", booleanSchema("Logarithmic amplitude axis."), false}}),
                           objectSchema({{"settings", spectrumSettings}}),
                           CommandEffect::UNDOABLE,
                           example(R"({"signal": "slider.position.x", "window": "hann", "from": 0.0, "to": 2.0})"),
                           spectrumSet});
        registry.Register({"spectrum.get",
                           "Returns the spectrum the frequency analysis panel shows: the single-sided amplitude and phase of the chosen signal over the range, computed by the analysis library (as analysis.fft), with the sampling rate, the frequency resolution and the peak. If there is no spectrum - no results, too few samples, samples that are not evenly spaced - failure says why and the lists are empty.",
                           objectSchema({{"max_bins", integerSchema("Most bins returned, from the lowest; 100000 if not given."), false}}),
                           objectSchema({{"settings", spectrumSettings},
                                         {"failure", anySchema("Why there is no spectrum, or null.")},
                                         {"samples", integerSchema("Number of samples analysed.")},
                                         {"first_sample", integerSchema("The first sample of the range.")},
                                         {"last_sample", integerSchema("The last sample of the range.")},
                                         {"sample_period", anySchema("Time between two samples, or null.")},
                                         {"sample_rate", anySchema("Samples per unit of time, or null.")},
                                         {"resolution", anySchema("Distance of two bins: 1 / (samples x period), or null.")},
                                         {"bins", integerSchema("Number of bins of the spectrum.")},
                                         {"frequency", arraySchema(numberSchema("A frequency."), "The bins' frequencies.")},
                                         {"amplitude", arraySchema(anySchema("An amplitude."), "The amplitudes: a sine of amplitude A shows A.")},
                                         {"phase", arraySchema(anySchema("A phase in radians."), "The phases, of a cosine.")},
                                         {"peak", objectSchema({{"bin", anySchema("The bin of the largest amplitude above the constant part, or null.")}, {"frequency", anySchema("Its frequency.")}, {"amplitude", anySchema("Its amplitude.")}, {"phase", anySchema("Its phase.")}})}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"max_bins": 64})"),
                           spectrumGet});

        const Json vector = arraySchema(anySchema("A number, or null."), "[x, y, z] in the world frame; a planar model's z is 0.");
        registry.Register({"points.table",
                           "Returns the table of the points of interest at a sample: position, velocity and acceleration of every point, in the model's units. Without a sample: the one the playback shows, else the newest (the running simulation's).",
                           objectSchema({{"sample", integerSchema("The sample, from 0."), false}}),
                           objectSchema({{"sample", integerSchema("The sample.")},
                                         {"time", numberSchema("Its time.")},
                                         {"points", arraySchema(objectSchema({{"name", stringSchema("The point's name.")}, {"entity", stringSchema("Its entity's identifier.")}, {"body", stringSchema("The name of its body.")}, {"position", vector}, {"velocity", vector}, {"acceleration", vector}}), "The points, in model order.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"sample": 100})"),
                           pointsTable});
        registry.Register({"points.export_csv",
                           "Writes the table of the points of interest at a sample as CSV (a line per point), or with 'point' the whole history of one point (a line per sample: time, position, velocity, acceleration).",
                           objectSchema({{"path", pathSchema("The file to write.")}, {"point", stringSchema("A point's name or identifier: its history instead of the table."), false}, {"sample", integerSchema("The sample of the table."), false}}),
                           objectSchema({{"path", stringSchema("The file written.")}, {"rows", integerSchema("Number of data lines.")}, {"sample", integerSchema("The sample of the table.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "rod_midpoint.csv", "point": "rod_midpoint"})"),
                           pointsExportCsv});
    }
}
