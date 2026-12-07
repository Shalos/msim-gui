#include "plots.h"

#include <algorithm>
#include <cmath>

#include "mse/analysis/blockplan.h"
#include "mse/analysis/signals.h"
#include "mse/core/json.h"

namespace mse::editor
{
    uint32_t getDefaultCurveColor(uint32_t index)
    {
        //eight colors that stay apart on a dark background
        static constexpr uint32_t Colors[8] = {0x4fa3ff, 0xff8c42, 0x5fd068, 0xf25f5c, 0xc792ea, 0xe6c84f, 0x4dd0c8, 0xf78fb3};
        return Colors[index % 8];
    }

    bool expandCurveExpression(const std::string& text, std::string& expression, std::vector<std::pair<std::string, std::string>>& variables, std::string& error)
    {
        expression.clear();
        variables.clear();
        for(uint64_t i = 0; i < text.size(); ++i)
        {
            if(text[i] != '{')
            {
                expression += text[i];
                continue;
            }
            const uint64_t end = text.find('}', i);
            if(end == std::string::npos)
            {
                error = "position " + std::to_string(i) + ": the brace is not closed";
                return false;
            }
            const std::string signal = text.substr(i + 1, end - i - 1);
            if(signal.empty())
            {
                error = "position " + std::to_string(i) + ": a signal's name is expected between the braces";
                return false;
            }
            std::string name;
            for(const std::pair<std::string, std::string>& variable : variables)
            {
                if(variable.second == signal)
                {
                    name = variable.first;
                }
            }
            if(name.empty())
            {
                if(variables.size() >= MaxDerivedVariables)
                {
                    error = "more than " + std::to_string(MaxDerivedVariables) + " signals";
                    return false;
                }
                name = "signal" + std::to_string(variables.size() + 1);
                variables.emplace_back(name, signal);
            }
            expression += name;
            i = end;
        }
        return true;
    }

    // A scope's tab is a plot: its inputs' values together are bounded as a plot's curves (E5 of blockwidths.h).
    static_assert(MaxScopeValues == MaxPlotCurves);

    void collectScopes(const Scene& scene, std::vector<ScopeDefinition>& scopes)
    {
        BlockWidths widths;
        std::vector<WidthIssue> issues;
        inferBlockWidths(scene, widths, issues);
        collectScopes(scene, widths, scopes);
    }

    void collectScopes(const Scene& scene, const BlockWidths& widths, std::vector<ScopeDefinition>& scopes)
    {
        scopes.clear();
        for(const Entity entity : scene.GetEntitiesInOrder())
        {
            ScopeDefinition scope;
            if(scopes.size() < MaxBlocks && makeScopeDefinition(scene, widths, entity, scope))
            {
                scopes.push_back(std::move(scope));
            }
        }
    }

    bool makeScopeDefinition(const Scene& scene, Entity entity, ScopeDefinition& scope)
    {
        const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
        if(block == nullptr || block->Kind != BlockKind::SCOPE)
        {
            return false;
        }
        BlockWidths widths;
        std::vector<WidthIssue> issues;
        inferBlockWidths(scene, widths, issues);
        return makeScopeDefinition(scene, widths, entity, scope);
    }

    bool makeScopeDefinition(const Scene& scene, const BlockWidths& widths, Entity entity, ScopeDefinition& scope)
    {
        const BlockComponent* block = scene.TryGet<BlockComponent>(entity);
        if(block == nullptr || block->Kind != BlockKind::SCOPE)
        {
            return false;
        }
        scope = ScopeDefinition();
        scope.Entity = scene.GetId(entity);
        scope.Name = scene.GetName(entity);
        scope.Span = block->Span;
        scope.Plot.Used = true;
        scope.Plot.Title = scope.Name;
        scope.Plot.X = "time";
        const auto add = [&scope](std::string signal, std::string label)
        {
            if(scope.Plot.Curves.size() < MaxPlotCurves)
            {
                PlotCurve curve;
                curve.Signal = std::move(signal);
                curve.Label = std::move(label);
                curve.Color = getDefaultCurveColor(static_cast<uint32_t>(scope.Plot.Curves.size()));
                scope.Plot.Curves.push_back(std::move(curve));
            }
        };
        for(uint32_t k = 0; k < block->Inputs.size() && k < MaxPlotCurves; ++k)
        {
            const Entity input = scene.FindEntity(block->Inputs[k]);
            const std::string id = block->Inputs[k].ToString();
            const std::string name = input != NullEntity ? scene.GetName(input) : id;
            //a vector's channels are value1 ... value<n>, a signal of one value's is value
            const uint32_t width = widths.WidthOf(block->Inputs[k]);
            const uint32_t element = getInputElement(*block, k);
            const auto channel = [&](uint32_t e)
            {
                return "block." + id + (isKnownWidth(width) && width > 1 ? ".value" + std::to_string(e) : std::string(".value"));
            };
            if(element > 0)
            {
                add(channel(element), name + "[" + std::to_string(element) + "]");
            }
            else if(isKnownWidth(width) && width > 1)
            {
                const uint32_t index = widths.IndexOf(block->Inputs[k]);
                for(uint32_t e = 1; e <= width; ++e)
                {
                    const std::string& label = widths.Labels[index][e - 1];
                    add(channel(e), name + "[" + std::to_string(e) + "]" + (label.empty() ? "" : " " + label));
                }
            }
            else
            {
                add(channel(1), name);
            }
        }
        return true;
    }

    bool getScopeWindow(ResultsCache& cache, const ScopeDefinition& scope, double& from, double& to)
    {
        const std::vector<double>* times = cache.GetCatalogue() != nullptr ? cache.GetSeries("time") : nullptr;
        if(times == nullptr || times->empty())
        {
            return false;
        }
        to = times->back();
        from = scope.Span > 0.0 ? std::max(times->front(), to - scope.Span) : times->front();
        return true;
    }

    void collectScopePreview(const PlotSeries& series, double from, double to, std::vector<double>& x, std::vector<double>& y)
    {
        x.clear();
        y.clear();
        if(series.X == nullptr || series.Y == nullptr)
        {
            return;
        }
        //the samples of the window; four points at most per column
        const std::vector<double>& times = *series.X;
        const uint64_t first = static_cast<uint64_t>(std::lower_bound(times.begin(), times.end(), from) - times.begin());
        const std::span<const double> windowX(times.data() + first, times.size() - first);
        const std::span<const double> windowY(series.Y->data() + first, series.Y->size() - first);
        //15 columns and the one the last sample may fall into: 16 of four points
        decimatePoints(windowX, windowY, from, to, MaxScopePreviewPoints / 4 - 1, x, y);
        if(x.size() > MaxScopePreviewPoints)
        {
            x.resize(MaxScopePreviewPoints);
            y.resize(MaxScopePreviewPoints);
        }
    }

    void resolvePlot(ResultsCache& cache, const PlotDefinition& plot, std::vector<PlotSeries>& series)
    {
        series.clear();
        const std::vector<double>* x = cache.GetCatalogue() != nullptr ? cache.GetSeries(plot.X) : nullptr;
        for(const PlotCurve& curve : plot.Curves)
        {
            PlotSeries entry;
            entry.Label = !curve.Label.empty() ? curve.Label : !curve.Signal.empty() ? curve.Signal
                                                                                     : curve.Expression;
            entry.Color = curve.Color;
            if(cache.GetCatalogue() == nullptr)
            {
                entry.Error = "there are no results";
            }
            else if(x == nullptr)
            {
                entry.Error = "there is no signal '" + plot.X.substr(0, 96) + "' for the X axis";
            }
            else if(!curve.Signal.empty())
            {
                entry.Y = cache.GetSeries(curve.Signal);
                if(entry.Y == nullptr)
                {
                    entry.Error = "there is no signal '" + curve.Signal.substr(0, 96) + "'";
                }
            }
            else
            {
                std::string expression;
                std::vector<std::pair<std::string, std::string>> variables;
                if(expandCurveExpression(curve.Expression, expression, variables, entry.Error))
                {
                    entry.Y = cache.GetDerived(expression, variables, entry.Error);
                }
            }
            entry.X = entry.Y != nullptr ? x : nullptr;
            series.push_back(std::move(entry));
        }
        for(const HeldCurve& held : plot.Held)
        {
            PlotSeries entry;
            entry.Label = held.Label;
            entry.Color = held.Color;
            entry.Held = true;
            entry.X = &held.X;
            entry.Y = &held.Y;
            series.push_back(std::move(entry));
        }
    }

    void decimatePoints(std::span<const double> x, std::span<const double> y, double xMin, double xMax, uint32_t columns, std::vector<double>& outX, std::vector<double>& outY)
    {
        const uint64_t count = std::min(x.size(), y.size());
        columns = std::max<uint32_t>(columns, 1);
        const double width = xMax - xMin;
        for(;;)
        {
            outX.clear();
            outY.clear();
            //the run of samples in one column: where it began, its lowest, its highest, its last
            bool open = false;
            double column = 0.0;
            uint64_t first = 0;
            uint64_t low = 0;
            uint64_t high = 0;
            uint64_t last = 0;
            const auto close = [&]()
            {
                if(!open)
                {
                    return;
                }
                //the four samples in the order they occur, each once
                uint64_t picks[4] = {first, std::min(low, high), std::max(low, high), last};
                uint64_t previous = ~0ull;
                for(uint64_t pick : picks)
                {
                    if(pick != previous)
                    {
                        outX.push_back(x[pick]);
                        outY.push_back(y[pick]);
                    }
                    previous = pick;
                }
                open = false;
            };
            for(uint64_t i = 0; i < count; ++i)
            {
                if(!std::isfinite(x[i]) || !std::isfinite(y[i]))
                {
                    close();
                    continue;
                }
                const double at = width > 0.0 ? std::floor((x[i] - xMin) / width * static_cast<double>(columns)) : 0.0;
                if(open && at == column)
                {
                    low = y[i] < y[low] ? i : low;
                    high = y[i] > y[high] ? i : high;
                    last = i;
                    continue;
                }
                close();
                open = true;
                column = at;
                first = i;
                low = i;
                high = i;
                last = i;
            }
            close();
            if(outX.size() <= MaxDrawnPoints || columns == 1)
            {
                return;
            }
            columns = std::max<uint32_t>(columns / 2, 1);
        }
    }

    bool computePlotLimits(std::span<const PlotSeries> series, bool logX, bool logY, double limits[4])
    {
        double low[2] = {0.0, 0.0};
        double high[2] = {0.0, 0.0};
        bool any = false;
        for(const PlotSeries& entry : series)
        {
            if(entry.X == nullptr || entry.Y == nullptr)
            {
                continue;
            }
            const uint64_t count = std::min(entry.X->size(), entry.Y->size());
            for(uint64_t i = 0; i < count; ++i)
            {
                const double point[2] = {(*entry.X)[i], (*entry.Y)[i]};
                if(!std::isfinite(point[0]) || !std::isfinite(point[1]) || (logX && !(point[0] > 0.0)) || (logY && !(point[1] > 0.0)))
                {
                    continue;
                }
                for(uint32_t axis = 0; axis < 2; ++axis)
                {
                    low[axis] = any ? std::min(low[axis], point[axis]) : point[axis];
                    high[axis] = any ? std::max(high[axis], point[axis]) : point[axis];
                }
                any = true;
            }
        }
        if(!any)
        {
            limits[0] = 0.0;
            limits[1] = 1.0;
            limits[2] = 0.0;
            limits[3] = 1.0;
            return false;
        }
        const bool logarithmic[2] = {logX, logY};
        for(uint32_t axis = 0; axis < 2; ++axis)
        {
            double a = low[axis];
            double b = high[axis];
            if(logarithmic[axis])
            {
                //a margin of 5 % of the decades shown; one decade around a single value
                const double span = b > a ? std::log10(b / a) : 1.0;
                const double factor = std::pow(10.0, (b > a ? 0.05 : 0.5) * span);
                a /= factor;
                b *= factor;
            }
            else
            {
                const double span = b > a ? b - a : std::max(std::fabs(a), 1.0);
                a -= (b > a ? 0.05 : 0.5) * span;
                b += (high[axis] > low[axis] ? 0.05 : 0.5) * span;
            }
            limits[2 * axis] = a;
            limits[2 * axis + 1] = b;
        }
        return true;
    }

    CursorReading readCursor(std::span<const PlotSeries> series, double x)
    {
        CursorReading reading;
        const std::vector<double>* axis = nullptr;
        for(const PlotSeries& entry : series)
        {
            if(!entry.Held && entry.X != nullptr && axis == nullptr)
            {
                axis = entry.X;
            }
        }
        if(axis == nullptr || !std::isfinite(x))
        {
            return reading;
        }
        double best = 0.0;
        for(uint32_t i = 0; i < axis->size(); ++i)
        {
            const double distance = std::fabs((*axis)[i] - x);
            if(std::isfinite(distance) && (!reading.Valid || distance < best))
            {
                reading.Valid = true;
                reading.Sample = i;
                best = distance;
            }
        }
        if(!reading.Valid)
        {
            return reading;
        }
        reading.X = (*axis)[reading.Sample];
        for(const PlotSeries& entry : series)
        {
            if(!entry.Held)
            {
                reading.Values.push_back(entry.Y != nullptr && reading.Sample < entry.Y->size() ? (*entry.Y)[reading.Sample] : std::nan(""));
            }
        }
        return reading;
    }

    namespace
    {
        std::string csvField(const std::string& text)
        {
            if(text.find_first_of(",\"\n\r") == std::string::npos)
            {
                return text;
            }
            std::string quoted = "\"";
            for(char c : text)
            {
                quoted += c;
                if(c == '"')
                {
                    quoted += '"';
                }
            }
            return quoted + "\"";
        }

        std::string csvNumber(double value)
        {
            return std::isfinite(value) ? formatDouble(value) : std::string();
        }
    }

    bool checkPlotCsvSize(std::span<const PlotSeries> series, std::string& error)
    {
        uint64_t rows = 0;
        uint64_t columns = 1;
        for(const PlotSeries& entry : series)
        {
            columns += entry.Held ? 2 : 1;
            rows = std::max<uint64_t>(rows, entry.X != nullptr ? entry.X->size() : 0);
            rows = std::max<uint64_t>(rows, entry.Y != nullptr ? entry.Y->size() : 0);
        }
        //a number takes at most 24 characters and its separator (as SignalCatalogue::WriteCsv counts)
        constexpr uint64_t BytesPerValue = 25;
        if((rows + 1) * columns * BytesPerValue > MaxCsvBytes)
        {
            error = "the table of " + std::to_string(rows) + " samples and " + std::to_string(columns) + " columns would be larger than " + std::to_string(MaxCsvBytes) + " bytes: plot fewer curves or export fewer signals with results.export_csv";
            return false;
        }
        return true;
    }

    std::string writePlotCsv(const PlotDefinition& plot, std::span<const PlotSeries> series)
    {
        std::string text = csvField(plot.X);
        uint64_t rows = 0;
        const std::vector<double>* axis = nullptr;
        for(const PlotSeries& entry : series)
        {
            if(entry.Held)
            {
                text += "," + csvField(entry.Label + " x") + "," + csvField(entry.Label + " y");
                rows = std::max<uint64_t>(rows, entry.X->size());
            }
            else
            {
                text += "," + csvField(entry.Label);
                if(entry.X != nullptr)
                {
                    axis = entry.X;
                    rows = std::max<uint64_t>(rows, entry.X->size());
                }
            }
        }
        text += "\n";
        for(uint64_t row = 0; row < rows; ++row)
        {
            text += axis != nullptr && row < axis->size() ? csvNumber((*axis)[row]) : std::string();
            for(const PlotSeries& entry : series)
            {
                if(entry.Held)
                {
                    text += "," + (row < entry.X->size() ? csvNumber((*entry.X)[row]) : std::string()) + "," + (row < entry.Y->size() ? csvNumber((*entry.Y)[row]) : std::string());
                }
                else
                {
                    text += "," + (entry.Y != nullptr && row < entry.Y->size() ? csvNumber((*entry.Y)[row]) : std::string());
                }
            }
            text += "\n";
        }
        return text;
    }

    void holdPlotCurves(ResultsCache& cache, PlotDefinition& plot)
    {
        std::vector<PlotSeries> series;
        resolvePlot(cache, plot, series);
        for(const PlotSeries& entry : series)
        {
            if(entry.Held || entry.X == nullptr || entry.Y == nullptr || entry.X->empty())
            {
                continue;
            }
            HeldCurve held;
            held.Label = entry.Label + " (held)";
            //a held curve is drawn darker than the curve it was
            held.Color = ((entry.Color >> 1) & 0x7f7f7f) + 0x303030;
            const uint64_t count = std::min(entry.X->size(), entry.Y->size());
            const uint64_t stride = (count + MaxHeldSamples - 1) / MaxHeldSamples;
            for(uint64_t i = 0; i < count; i += std::max<uint64_t>(stride, 1))
            {
                held.X.push_back((*entry.X)[i]);
                held.Y.push_back((*entry.Y)[i]);
            }
            plot.Held.push_back(std::move(held));
        }
        if(plot.Held.size() > MaxHeldCurves)
        {
            plot.Held.erase(plot.Held.begin(), plot.Held.begin() + static_cast<int64_t>(plot.Held.size() - MaxHeldCurves));
        }
    }

    SpectrumResult evaluateSpectrum(ResultsCache& cache, const SpectrumSettings& settings)
    {
        SpectrumResult result;
        if(cache.GetCatalogue() == nullptr || cache.GetSampleCount() == 0)
        {
            result.Error = "there are no results";
            return result;
        }
        const std::vector<double>* values = nullptr;
        if(!settings.Signal.empty())
        {
            values = cache.GetSeries(settings.Signal);
            if(values == nullptr)
            {
                result.Error = "there is no signal '" + settings.Signal.substr(0, 96) + "'";
            }
        }
        else if(!settings.Expression.empty())
        {
            std::string expression;
            std::vector<std::pair<std::string, std::string>> variables;
            if(expandCurveExpression(settings.Expression, expression, variables, result.Error))
            {
                values = cache.GetDerived(expression, variables, result.Error);
            }
        }
        else
        {
            result.Error = "no signal is chosen";
        }
        const std::vector<double>* times = cache.GetSeries("time");
        if(values == nullptr || times == nullptr)
        {
            return result;
        }
        //the samples of the range
        const uint32_t count = static_cast<uint32_t>(std::min(values->size(), times->size()));
        uint32_t first = 0;
        uint32_t last = count - 1;
        if(settings.To > settings.From)
        {
            while(first < count && (*times)[first] < settings.From)
            {
                ++first;
            }
            while(last > first && (*times)[last] > settings.To)
            {
                --last;
            }
        }
        if(first >= count || last < first + 3)
        {
            result.Error = "too few samples in the range: a spectrum needs at least 4";
            return result;
        }
        //evenly spaced: every step is the first one, within a millionth of it
        const double period = (*times)[first + 1] - (*times)[first];
        for(uint32_t i = first + 1; i <= last; ++i)
        {
            const double step = (*times)[i] - (*times)[i - 1];
            if(!(period > 0.0) || !(std::fabs(step - period) <= 1e-6 * period))
            {
                result.Error = "the samples are not evenly spaced (at sample " + std::to_string(i) + "): no spectrum";
                return result;
            }
        }
        for(uint32_t i = first; i <= last; ++i)
        {
            if(!std::isfinite((*values)[i]))
            {
                result.Error = "the signal has no value at sample " + std::to_string(i) + ": no spectrum";
                return result;
            }
        }
        SpectrumOptions options;
        options.Window = settings.Window;
        options.RemoveMean = settings.RemoveMean;
        if(!computeSpectrum(std::span<const double>(values->data() + first, last - first + 1), period, options, result.Values, result.Error))
        {
            if(result.Error.empty())
            {
                result.Error = "the spectrum could not be computed";
            }
            return result;
        }
        result.SamplePeriod = period;
        result.SampleRate = 1.0 / period;
        result.First = first;
        result.Last = last;
        for(uint32_t bin = 1; bin < result.Values.Amplitude.size(); ++bin)
        {
            if(result.PeakBin == 0 || result.Values.Amplitude[bin] > result.Values.Amplitude[result.PeakBin])
            {
                result.PeakBin = bin;
            }
        }
        return result;
    }

    std::string formatPlotColor(uint32_t color)
    {
        char text[8];
        std::snprintf(text, sizeof(text), "#%06x", color & 0xffffffu);
        return text;
    }

    bool parsePlotColor(const std::string& text, uint32_t& color)
    {
        if(text.size() != 7 || text[0] != '#')
        {
            return false;
        }
        uint32_t value = 0;
        for(uint32_t i = 1; i < 7; ++i)
        {
            const char c = text[i];
            int32_t digit = -1;
            if(c >= '0' && c <= '9')
            {
                digit = c - '0';
            }
            else if(c >= 'a' && c <= 'f')
            {
                digit = c - 'a' + 10;
            }
            else if(c >= 'A' && c <= 'F')
            {
                digit = c - 'A' + 10;
            }
            if(digit < 0)
            {
                return false;
            }
            value = value * 16 + static_cast<uint32_t>(digit);
        }
        color = value;
        return true;
    }

    Json plotDefinitionToJson(const PlotDefinition& plot, uint32_t index)
    {
        Json json = Json::object();
        json["plot"] = index + 1;
        json["title"] = plot.Title;
        json["x"] = plot.X;
        Json curves = Json::array();
        for(const PlotCurve& curve : plot.Curves)
        {
            Json item = Json::object();
            //one of the two: a curve is a signal, or an expression over signals
            if(curve.Signal.empty())
            {
                item["expression"] = curve.Expression;
            }
            else
            {
                item["signal"] = curve.Signal;
            }
            item["label"] = curve.Label;
            item["color"] = formatPlotColor(curve.Color);
            curves.push_back(std::move(item));
        }
        json["curves"] = std::move(curves);
        json["grid"] = plot.Grid;
        json["equal"] = plot.Equal;
        json["log_x"] = plot.LogX;
        json["log_y"] = plot.LogY;
        json["hold"] = plot.Hold;
        json["fit"] = plot.Fit;
        json["limits"] = Json::array({plot.XMin, plot.XMax, plot.YMin, plot.YMax});
        return json;
    }

    Json spectrumSettingsToJson(const SpectrumSettings& settings)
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

    Json writePlotEditorData(Json data, const std::array<PlotDefinition, MaxPlots>& plots, const SpectrumSettings& spectrum)
    {
        if(!data.is_object())
        {
            data = Json::object();
        }
        Json list = Json::array();
        for(uint32_t i = 0; i < MaxPlots; ++i)
        {
            if(plots[i].Used)
            {
                list.push_back(plotDefinitionToJson(plots[i], i));
            }
        }
        data.erase("plots");
        if(!list.empty())
        {
            data["plots"] = std::move(list);
        }
        data.erase("spectrum");
        const Json settings = spectrumSettingsToJson(spectrum);
        if(settings != spectrumSettingsToJson(SpectrumSettings()))
        {
            data["spectrum"] = settings;
        }
        return data;
    }

    namespace
    {
        void warnEditorData(std::vector<std::string>& warnings, std::string text)
        {
            if(warnings.size() < MaxEditorDataWarnings)
            {
                warnings.push_back(std::move(text));
            }
        }

        // A text member: absent leaves the default; a value that is no text, or too long, is a fault.
        bool readEditorText(const Json& json, const char* key, std::string& text)
        {
            const Json* member = jsonFind(json, key);
            if(member == nullptr)
            {
                return true;
            }
            std::string value;
            if(!jsonToString(*member, value) || value.size() > MaxPlotTextLength)
            {
                return false;
            }
            text = std::move(value);
            return true;
        }

        void readEditorFlag(const Json& json, const char* key, bool& flag, const std::string& where, std::vector<std::string>& warnings)
        {
            const Json* member = jsonFind(json, key);
            if(member != nullptr && !jsonToBool(*member, flag))
            {
                warnEditorData(warnings, where + ": \"" + key + "\" is not a boolean; its default is used");
            }
        }

        bool readEditorCurve(const Json& json, PlotCurve& curve)
        {
            if(!json.is_object())
            {
                return false;
            }
            const bool hasSignal = jsonFind(json, "signal") != nullptr;
            const bool hasExpression = jsonFind(json, "expression") != nullptr;
            if(hasSignal == hasExpression || !readEditorText(json, "signal", curve.Signal) || !readEditorText(json, "expression", curve.Expression) || !readEditorText(json, "label", curve.Label))
            {
                return false;
            }
            if(curve.Signal.empty() && curve.Expression.empty())
            {
                return false;
            }
            if(const Json* color = jsonFind(json, "color"))
            {
                std::string text;
                if(!jsonToString(*color, text) || !parsePlotColor(text, curve.Color))
                {
                    return false;
                }
            }
            return true;
        }
    }

    void readPlotEditorData(const Json& data, std::array<PlotDefinition, MaxPlots>& plots, SpectrumSettings& spectrum, std::vector<std::string>& warnings)
    {
        std::array<bool, MaxPlots> named = {};
        const Json* list = data.is_object() ? jsonFind(data, "plots") : nullptr;
        if(list != nullptr && !list->is_array())
        {
            warnEditorData(warnings, "editor.plots is not an array and was skipped");
            list = nullptr;
        }
        if(list != nullptr)
        {
            uint32_t position = 0;
            for(const Json& entry : *list)
            {
                const std::string where = "editor.plots[" + std::to_string(position++) + "]";
                int64_t number = 0;
                const Json* numberJson = entry.is_object() ? jsonFind(entry, "plot") : nullptr;
                if(numberJson == nullptr || !jsonToInt(*numberJson, number) || number < 1 || number > static_cast<int64_t>(MaxPlots) || named[static_cast<uint64_t>(number - 1)])
                {
                    warnEditorData(warnings, where + ": \"plot\" must be a number from 1 to " + std::to_string(MaxPlots) + " that no other entry has; the plot was skipped");
                    continue;
                }
                const uint32_t index = static_cast<uint32_t>(number - 1);
                PlotDefinition plot;
                plot.Used = true;
                if(!readEditorText(entry, "title", plot.Title) || !readEditorText(entry, "x", plot.X) || plot.X.empty())
                {
                    warnEditorData(warnings, where + ": \"title\" and \"x\" must be texts of at most " + std::to_string(MaxPlotTextLength) + " bytes; the plot was skipped");
                    continue;
                }
                if(const Json* curves = jsonFind(entry, "curves"); curves != nullptr && curves->is_array())
                {
                    uint32_t curveIndex = 0;
                    for(const Json& curveJson : *curves)
                    {
                        PlotCurve curve;
                        curve.Color = getDefaultCurveColor(static_cast<uint32_t>(plot.Curves.size()));
                        if(plot.Curves.size() >= MaxPlotCurves)
                        {
                            warnEditorData(warnings, where + ": more than " + std::to_string(MaxPlotCurves) + " curves; the rest was skipped");
                            break;
                        }
                        if(readEditorCurve(curveJson, curve))
                        {
                            plot.Curves.push_back(std::move(curve));
                        }
                        else
                        {
                            warnEditorData(warnings, where + ".curves[" + std::to_string(curveIndex) + "] is not a curve (a \"signal\" or an \"expression\", a \"label\", a \"color\" as \"#rrggbb\") and was skipped");
                        }
                        ++curveIndex;
                    }
                }
                else if(jsonFind(entry, "curves") != nullptr)
                {
                    warnEditorData(warnings, where + ": \"curves\" is not an array; the plot has no curves");
                }
                readEditorFlag(entry, "grid", plot.Grid, where, warnings);
                readEditorFlag(entry, "equal", plot.Equal, where, warnings);
                readEditorFlag(entry, "log_x", plot.LogX, where, warnings);
                readEditorFlag(entry, "log_y", plot.LogY, where, warnings);
                readEditorFlag(entry, "hold", plot.Hold, where, warnings);
                readEditorFlag(entry, "fit", plot.Fit, where, warnings);
                if(const Json* limits = jsonFind(entry, "limits"))
                {
                    double values[4] = {};
                    bool valid = limits->is_array() && limits->size() == 4;
                    for(uint32_t i = 0; valid && i < 4; ++i)
                    {
                        valid = jsonToDouble((*limits)[i], values[i]) && std::isfinite(values[i]);
                    }
                    if(valid && values[1] > values[0] && values[3] > values[2])
                    {
                        plot.XMin = values[0];
                        plot.XMax = values[1];
                        plot.YMin = values[2];
                        plot.YMax = values[3];
                    }
                    else
                    {
                        warnEditorData(warnings, where + ": \"limits\" is not [x_min, x_max, y_min, y_max] with x_min < x_max and y_min < y_max; the plot fits its data");
                        plot.Fit = true;
                    }
                }
                //what is not saved stays what it was
                plot.Held = std::move(plots[index].Held);
                plot.CursorActive = plots[index].CursorActive;
                plot.CursorX = plots[index].CursorX;
                plots[index] = std::move(plot);
                named[index] = true;
            }
        }
        for(uint32_t i = 0; i < MaxPlots; ++i)
        {
            if(!named[i])
            {
                plots[i] = PlotDefinition();
            }
        }

        SpectrumSettings settings;
        const Json* spectrumJson = data.is_object() ? jsonFind(data, "spectrum") : nullptr;
        if(spectrumJson != nullptr && !spectrumJson->is_object())
        {
            warnEditorData(warnings, "editor.spectrum is not an object and was skipped");
            spectrumJson = nullptr;
        }
        if(spectrumJson != nullptr)
        {
            const std::string where = "editor.spectrum";
            if(!readEditorText(*spectrumJson, "signal", settings.Signal) || !readEditorText(*spectrumJson, "expression", settings.Expression) || (!settings.Signal.empty() && !settings.Expression.empty()))
            {
                warnEditorData(warnings, where + ": \"signal\" and \"expression\" must be texts, and one of them empty; neither is used");
                settings.Signal.clear();
                settings.Expression.clear();
            }
            double from = settings.From;
            double to = settings.To;
            const Json* fromJson = jsonFind(*spectrumJson, "from");
            const Json* toJson = jsonFind(*spectrumJson, "to");
            if((fromJson != nullptr && (!jsonToDouble(*fromJson, from) || !std::isfinite(from))) || (toJson != nullptr && (!jsonToDouble(*toJson, to) || !std::isfinite(to))))
            {
                warnEditorData(warnings, where + ": \"from\" and \"to\" must be finite numbers; the whole time is analysed");
            }
            else
            {
                settings.From = from;
                settings.To = to;
            }
            if(const Json* window = jsonFind(*spectrumJson, "window"))
            {
                std::string name;
                if(!jsonToString(*window, name) || !findWindow(name, settings.Window))
                {
                    warnEditorData(warnings, where + ": \"window\" names no window function; its default is used");
                    settings.Window = SpectrumSettings().Window;
                }
            }
            readEditorFlag(*spectrumJson, "remove_mean", settings.RemoveMean, where, warnings);
            readEditorFlag(*spectrumJson, "log_x", settings.LogX, where, warnings);
            readEditorFlag(*spectrumJson, "log_y", settings.LogY, where, warnings);
        }
        spectrum = settings;
    }
}
