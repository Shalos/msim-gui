#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "mse/analysis/spectrum.h"
#include "mse/core/json.h"
#include "mse/editor/playback.h"
#include "mse/editor/uistate.h"
#include "mse/scene/blockwidths.h"

// What the plot panels and the frequency analysis show, as state of the session behind the plot.* and spectrum.*
// commands, and the functions that turn it into numbers. A plot is a definition (which signals against which);
// its data are read from the session's results through the results cache at every use, so a plot follows a run
// that is being recorded and shows the next run without being told. The definitions are saved with the model: they
// are the members "plots" and "spectrum" of the scene's editor data (docs/model-format.md), which the simulation
// never reads; the cursor and the held curves are not saved.
namespace mse::editor
{
    inline constexpr uint32_t MaxPlotCurves = 16;
    // Curves of earlier results a plot keeps ("hold"), and the samples of each (longer ones are thinned evenly).
    inline constexpr uint32_t MaxHeldCurves = 8;
    inline constexpr uint32_t MaxHeldSamples = 200000;
    // Most points a curve is drawn with: beyond that the picture's columns are widened (decimatePoints).
    inline constexpr uint32_t MaxDrawnPoints = 65536;
    inline constexpr uint32_t MaxPlotTextLength = 1024;

    struct PlotCurve
    {
        // What the legend shows; the signal or expression if empty.
        std::string Label;
        // A signal's name, or - if Signal is empty - an expression over signals, each written in braces:
        // "{slider.position.x} - 0.05 * cos({crank.position.phi})". `t` is the time.
        std::string Signal;
        std::string Expression;
        // 0xRRGGBB
        uint32_t Color = 0;
    };

    struct HeldCurve
    {
        std::string Label;
        uint32_t Color = 0;
        std::vector<double> X;  // bounded by MaxHeldSamples
        std::vector<double> Y;
    };

    struct PlotDefinition
    {
        // False: the plot is free (plot.create takes the first free one).
        bool Used = false;
        std::string Title;
        // The signal on the X axis.
        std::string X = "time";
        std::vector<PlotCurve> Curves;  // bounded by MaxPlotCurves
        std::vector<HeldCurve> Held;  // bounded by MaxHeldCurves
        bool Grid = true;
        bool Equal = false;
        bool LogX = false;
        bool LogY = false;
        // Keep the curves of results that are replaced, next to the new ones.
        bool Hold = false;
        // The axes show all data; else the limits below.
        bool Fit = true;
        double XMin = 0.0;
        double XMax = 1.0;
        double YMin = 0.0;
        double YMax = 1.0;
        // The cursor: an X value; readCursor gives the sample it snaps to and every curve's value there.
        bool CursorActive = false;
        double CursorX = 0.0;
    };

    // A curve of a plot with its data: pointers into the results cache (valid until the cache drops its content)
    // or into the definition's held curves.
    struct PlotSeries
    {
        std::string Label;
        uint32_t Color = 0;
        bool Held = false;
        // nullptr with Error set: the signal does not exist, or the expression is wrong.
        const std::vector<double>* X = nullptr;
        const std::vector<double>* Y = nullptr;
        std::string Error;
    };

    // The color the n-th curve of a plot gets unless it is given one.
    uint32_t getDefaultCurveColor(uint32_t index);
    // Turns "{a.b.c} + 2 * {d.e.f}" into an expression over variables and the (variable, signal) pairs that
    // SignalCatalogue::EvaluateExpression takes. Returns false and sets `error` for an unclosed or empty brace or
    // more than MaxDerivedVariables signals.
    bool expandCurveExpression(const std::string& text, std::string& expression, std::vector<std::pair<std::string, std::string>>& variables, std::string& error);
    // The series of a plot: its curves on the session's results (in order), then its held curves. Without
    // results the current curves have no data and say so.
    void resolvePlot(ResultsCache& cache, const PlotDefinition& plot, std::vector<PlotSeries>& series);

    // The points a curve is drawn with on a picture `columns` pixels wide that shows xMin ... xMax: the samples in
    // order, with every run of consecutive samples that fall into one pixel column replaced by its first sample,
    // its lowest, its highest and its last (in the order they occur) - so an extreme of a single sample is never
    // lost, and a curve of any length costs a bounded number of points. Samples that are not finite end a run and
    // are left out. If more than MaxDrawnPoints would result, the columns are widened until they do not.
    void decimatePoints(std::span<const double> x, std::span<const double> y, double xMin, double xMax, uint32_t columns, std::vector<double>& outX, std::vector<double>& outY);

    // The limits that show all finite data of the series with a margin of 5 % (a logarithmic axis: only values
    // above 0). Returns false, and limits 0 ... 1, if there is nothing to show.
    bool computePlotLimits(std::span<const PlotSeries> series, bool logX, bool logY, double limits[4]);

    struct CursorReading
    {
        bool Valid = false;
        // The sample whose X is nearest to the cursor (the first of several equally near), and its X.
        uint32_t Sample = 0;
        double X = 0.0;
        // The value of every current curve at that sample (NaN for a curve without data).
        std::vector<double> Values;
    };
    CursorReading readCursor(std::span<const PlotSeries> series, double x);

    // The plotted data as CSV: a header line with the X signal and the curves' labels, one line per sample with
    // the numbers that read back as the same doubles (an empty field for a value that is not finite); the held
    // curves follow as pairs of columns "<label> x", "<label> y" (shorter ones leave their fields empty).
    std::string writePlotCsv(const PlotDefinition& plot, std::span<const PlotSeries> series);
    // False with `error` if the CSV of these curves could be larger than MaxCsvBytes (the bound results.export_csv
    // keeps: 25 bytes per value, the header line counted as a row). plot.export_csv checks it before writing.
    bool checkPlotCsvSize(std::span<const PlotSeries> series, std::string& error);
    // Copies the current curves' data into the plot's held curves (the oldest go beyond MaxHeldCurves; data
    // longer than MaxHeldSamples are thinned evenly). Called before the session's results are replaced.
    void holdPlotCurves(ResultsCache& cache, PlotDefinition& plot);

    // --- scopes ---

    // MaxScopeTabs is defined in uistate.h.
    // Most points a scope's node shows of each curve.
    inline constexpr uint32_t MaxScopePreviewPoints = 64;

    // A scope block (the Block component of kind scope) as a plot: a plot definition derived from the block, not
    // stored anywhere. Its curves are the channels of its inputs - "block.<identifier>.value" (the name the
    // catalogue gives every block channel), labelled with the input's name; one curve per element of an input that is
    // a vector, "block.<identifier>.value<e>" labelled "<name>[<e>]" (and the element's label where it has one); one
    // curve on the element's channel, labelled "<name>[<e>]", for an input that takes one element (Block.elements) -
    // at most MaxPlotCurves, against time; the plot shows the last Span seconds of the results (0: all of them).
    struct ScopeDefinition
    {
        Uuid Entity;
        std::string Name;
        double Span = 0.0;
        PlotDefinition Plot;
    };

    // The document's scope blocks, in scene order (at most MaxBlocks; mse/analysis/blockplan.h), and one of them:
    // false for an entity that is no scope block.
    // The widths of the blocks' signals (mse/scene/blockwidths.h) are the scene's, given or inferred here.
    void collectScopes(const Scene& scene, std::vector<ScopeDefinition>& scopes);
    void collectScopes(const Scene& scene, const BlockWidths& widths, std::vector<ScopeDefinition>& scopes);
    bool makeScopeDefinition(const Scene& scene, Entity entity, ScopeDefinition& scope);
    bool makeScopeDefinition(const Scene& scene, const BlockWidths& widths, Entity entity, ScopeDefinition& scope);

    // The time a scope shows on the cache's results: from max(first, last - span) to the last sample's time (span 0:
    // from the first). False without results or samples.
    bool getScopeWindow(ResultsCache& cache, const ScopeDefinition& scope, double& from, double& to);

    // The points of a scope's node for one of its series: at most MaxScopePreviewPoints of the window, decimated as
    // a picture 15 columns wide (decimatePoints keeps each column's first, lowest, highest and last sample; the last
    // sample may open a 16th).
    void collectScopePreview(const PlotSeries& series, double from, double to, std::vector<double>& x, std::vector<double>& y);

    // --- the frequency analysis ---

    struct SpectrumSettings
    {
        // A signal's name, or an expression as a plot curve's.
        std::string Signal;
        std::string Expression;
        // The part of the time that is analysed; To <= From: all of it.
        double From = 0.0;
        double To = 0.0;
        WindowType Window = WindowType::HANN;
        bool RemoveMean = true;
        bool LogX = false;
        bool LogY = false;
    };

    struct SpectrumResult
    {
        // Empty: Values holds the spectrum. Else why there is none (no results, no such signal, too few samples,
        // samples that are not evenly spaced).
        std::string Error;
        Spectrum Values;
        double SamplePeriod = 0.0;
        // 1 / SamplePeriod
        double SampleRate = 0.0;
        // The first and last sample analysed.
        uint32_t First = 0;
        uint32_t Last = 0;
        // The bin of the largest amplitude above bin 0 (the constant part), or 0 if there is none.
        uint32_t PeakBin = 0;
    };
    // The spectrum of the settings' signal on the cache's results: mse::computeSpectrum on the samples of the
    // range - the mathematics is the analysis library's, nothing is computed here but the choice of samples.
    SpectrumResult evaluateSpectrum(ResultsCache& cache, const SpectrumSettings& settings);

    // --- the definitions as editor data of the model ---

    // Most lines readPlotEditorData reports.
    inline constexpr uint32_t MaxEditorDataWarnings = 32;

    // "#rrggbb" of a color 0xRRGGBB, and back (false for anything else).
    std::string formatPlotColor(uint32_t color);
    bool parsePlotColor(const std::string& text, uint32_t& color);

    // One plot as the editor data holds it: {"plot": n (from 1), "title", "x", "curves": [{"signal" or
    // "expression", "label", "color": "#rrggbb"}], "grid", "equal", "log_x", "log_y", "hold", "fit", "limits":
    // [x_min, x_max, y_min, y_max]} - every member, in this order. Not the cursor, not the held curves.
    Json plotDefinitionToJson(const PlotDefinition& plot, uint32_t index);
    // {"signal", "expression", "from", "to", "window" (mse::getWindowName), "remove_mean", "log_x", "log_y"}
    Json spectrumSettingsToJson(const SpectrumSettings& settings);
    // `data` (a scene's editor data) with the definitions written into it: "plots" is the array of the plots in
    // use, in order, and is absent if none is; "spectrum" is absent if the settings are the default ones. Other
    // members stay. A model in which nothing was defined so gets no editor data from the plots.
    Json writePlotEditorData(Json data, const std::array<PlotDefinition, MaxPlots>& plots, const SpectrumSettings& spectrum);
    // The reverse: the plots named in "plots" become these definitions (a plot's cursor and held curves stay),
    // every other plot becomes unused; the spectrum's settings become those of "spectrum", or the default ones.
    // The data come from a file: a plot or curve that is not of the form above, has a number that is not finite
    // or a text that is too long, names a plot twice or beyond MaxPlots, or a curve beyond MaxPlotCurves, is left
    // out and named in `warnings`; a member of the wrong type falls back to its default with a warning. A signal
    // the model does not have is no fault here: such a curve is a curve without data (resolvePlot says why).
    void readPlotEditorData(const Json& data, std::array<PlotDefinition, MaxPlots>& plots, SpectrumSettings& spectrum, std::vector<std::string>& warnings);
}
