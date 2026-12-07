#include "commandsets.h"

#include <cmath>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/fileio.h"
#include "mse/core/json.h"
#include "mse/editor/playback.h"
#include "mse/editor/uistate.h"
#include "mse/sim/jacobian.h"

// The commands of the constraint Jacobian visualizer (jacobian.*): querying the evaluated matrix and SVD diagnostics,
// updating the panel's view state, and exporting the matrix as CSV.
namespace mse::editor
{
    namespace
    {
        // Default and upper bound on the number of matrix entries returned by jacobian.get (Rule 9).
        constexpr uint32_t DefaultMaxJacobianEntries = 4096;
        constexpr uint32_t MaxJacobianEntries = 100000;
        // Entries with |value| and |delta| at or below this are omitted when include_zeros is false.
        constexpr double EntryZeroThreshold = 1e-15;

        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        Json numberOrNull(double value)
        {
            return std::isfinite(value) ? Json(value) : Json(nullptr);
        }

        bool getBool(const CommandContext& context, std::string_view key, bool defaultValue = false)
        {
            const Json* member = context.Find(key);
            bool value = defaultValue;
            if(member != nullptr)
            {
                jsonToBool(*member, value);
            }
            return value;
        }

        std::string csvEscape(std::string_view text)
        {
            bool needsQuotes = false;
            for(char ch : text)
            {
                if(ch == ',' || ch == '"' || ch == '\n' || ch == '\r')
                {
                    needsQuotes = true;
                    break;
                }
            }
            if(!needsQuotes)
            {
                return std::string(text);
            }
            std::string out;
            out.reserve(text.size() + 2);
            out.push_back('"');
            for(char ch : text)
            {
                if(ch == '"')
                {
                    out.push_back('"');
                }
                out.push_back(ch);
            }
            out.push_back('"');
            return out;
        }

        bool resolveMatrixParam(CommandContext& context, SimMatrixKind& outKind, SimMatrixKind defaultKind = SimMatrixKind::JACOBIAN)
        {
            outKind = defaultKind;
            if(context.Find("matrix") == nullptr)
            {
                return true;
            }
            const std::string name = context.GetString("matrix");
            if(!parseSimMatrixKind(name, outKind))
            {
                return context.FailParam("matrix", "expected one of: jacobian, mass, augmented, forces, constraint_rhs, system_rhs");
            }
            return true;
        }

        // Validates the optional "sample" parameter for jacobian.get and jacobian.export_csv.
        bool resolveSampleParam(CommandContext& context, std::optional<uint32_t>& requestedSample)
        {
            requestedSample.reset();
            if(context.Find("sample") == nullptr)
            {
                return true;
            }
            const int64_t sample = context.GetInteger("sample", -1);
            if(sample < 0)
            {
                return context.FailParam("sample", "expected a sample index of at least 0");
            }
            const std::shared_ptr<SimRecording>& recording = context.GetSession().GetResults();
            if(recording == nullptr || recording->GetSampleCount() == 0)
            {
                return context.FailCode(ErrorNoResults, "there are no results: run a simulation or load results");
            }
            if(static_cast<uint64_t>(sample) >= recording->GetSampleCount())
            {
                return context.FailParam("sample", "sample " + std::to_string(sample) + " is out of range (0 to " + std::to_string(recording->GetSampleCount() - 1) + ")");
            }
            requestedSample = static_cast<uint32_t>(sample);
            return true;
        }

        bool jacobianGet(CommandContext& context)
        {
            SimMatrixKind matrixKind = SimMatrixKind::JACOBIAN;
            if(!resolveMatrixParam(context, matrixKind))
            {
                return false;
            }
            std::optional<uint32_t> requestedSample;
            if(!resolveSampleParam(context, requestedSample))
            {
                return false;
            }
            const bool hideGround = getBool(context, "hide_ground", false);
            const bool includeZeros = getBool(context, "include_zeros", false);
            const int64_t maxEntriesParam = context.GetInteger("max_entries", static_cast<int64_t>(DefaultMaxJacobianEntries));
            if(maxEntriesParam < 1 || maxEntriesParam > static_cast<int64_t>(MaxJacobianEntries))
            {
                return context.FailParam("max_entries", "expected an integer from 1 to " + std::to_string(MaxJacobianEntries));
            }
            const uint32_t maxEntries = static_cast<uint32_t>(maxEntriesParam);

            EditorSession& session = context.GetSession();
            ResultsCache& cache = session.GetResultsCache();
            const PlaybackState& playback = session.GetPlayback();
            JacobianSnapshot snapshot;
            std::string error;
            if(!cache.GetMatrixSnapshot(matrixKind, session.GetScene(), session.GetChangeCount(), requestedSample, playback.Active, playback.Sample, snapshot, error))
            {
                return context.Fail(error);
            }

            const SimJacobianModel& model = *snapshot.Model;
            const SimRecording* recPtr = snapshot.FromRecording ? session.GetResults().get() : nullptr;
            const SimMatrixMetrics metrics = model.ComputeMatrixMetrics(matrixKind, snapshot.Values, snapshot.HasPrevious ? &snapshot.PreviousValues : nullptr, hideGround, recPtr);

            const auto& rowMeta = model.GetMatrixRows(matrixKind);
            const auto& colMeta = model.GetMatrixCols(matrixKind);

            Json rowsJson = Json::array();
            for(const SimMatrixAxisEntry& row : rowMeta)
            {
                if(hideGround && row.Ground)
                {
                    continue;
                }
                Json item = Json::object();
                item["row"] = row.Index;
                item["entity"] = row.EntityId.IsNil() ? std::string() : row.EntityId.ToString();
                item["name"] = row.EntityName;
                item["kind"] = row.KindTag;
                item["label"] = row.Label;
                item["ground"] = row.Ground;
                rowsJson.push_back(std::move(item));
            }

            Json colsJson = Json::array();
            for(const SimMatrixAxisEntry& col : colMeta)
            {
                if(hideGround && col.Ground)
                {
                    continue;
                }
                Json item = Json::object();
                item["col"] = col.Index;
                item["entity"] = col.EntityId.IsNil() ? std::string() : col.EntityId.ToString();
                item["name"] = col.EntityName;
                item["kind"] = col.KindTag;
                item["label"] = col.Label;
                item["ground"] = col.Ground;
                colsJson.push_back(std::move(item));
            }

            Json metricsJson = Json::object();
            metricsJson["rows"] = metrics.Rows;
            metricsJson["cols"] = metrics.Cols;
            metricsJson["non_zeros"] = metrics.NonZeros;
            metricsJson["structural_non_zeros"] = metrics.StructuralNonZeros;
            metricsJson["max_abs"] = numberOrNull(metrics.MaxAbs);
            metricsJson["max_delta"] = numberOrNull(metrics.MaxDelta);
            metricsJson["rank"] = metrics.Rank;
            metricsJson["dof"] = metrics.DegreesOfFreedom;
            metricsJson["redundant"] = metrics.RedundantConstraints;
            metricsJson["condition"] = numberOrNull(metrics.ConditionNumber);
            metricsJson["min_singular"] = numberOrNull(metrics.MinSingularValue);
            metricsJson["max_singular"] = numberOrNull(metrics.MaxSingularValue);
            metricsJson["svd_computed"] = metrics.SvdComputed;
            metricsJson["positive_definite"] = metrics.PositiveDefinite;
            metricsJson["trace"] = numberOrNull(metrics.Trace);
            metricsJson["norm_qe"] = numberOrNull(metrics.NormQe);
            metricsJson["norm_qc"] = numberOrNull(metrics.NormQc);
            metricsJson["norm_qnet"] = numberOrNull(metrics.NormQnet);
            metricsJson["max_pos_error"] = numberOrNull(metrics.MaxPosError);
            metricsJson["max_vel_error"] = numberOrNull(metrics.MaxVelError);
            metricsJson["norm_gamma"] = numberOrNull(metrics.NormGamma);
            metricsJson["norm_qd_stab"] = numberOrNull(metrics.NormQdStab);
            metricsJson["norm_rhs"] = numberOrNull(metrics.NormRhs);
            metricsJson["norm_sol"] = numberOrNull(metrics.NormSol);
            metricsJson["max_solve_residual"] = numberOrNull(metrics.MaxSolveResidual);
            metricsJson["stabilization_enabled"] = metrics.StabilizationEnabled;
            metricsJson["stabilization_alpha"] = numberOrNull(metrics.StabilizationAlpha);
            metricsJson["stabilization_beta"] = numberOrNull(metrics.StabilizationBeta);
            metricsJson["kinematic"] = metrics.Kinematic;

            Json entriesJson = Json::array();
            bool truncated = false;
            const uint32_t fullCols = static_cast<uint32_t>(colMeta.size());
            for(const SimMatrixAxisEntry& row : rowMeta)
            {
                if(hideGround && row.Ground)
                {
                    continue;
                }
                for(const SimMatrixAxisEntry& col : colMeta)
                {
                    if(hideGround && col.Ground)
                    {
                        continue;
                    }
                    const uint64_t idx = static_cast<uint64_t>(row.Index) * fullCols + col.Index;
                    const double val = snapshot.Values[idx];
                    const double delta = snapshot.HasPrevious ? (val - snapshot.PreviousValues[idx]) : 0.0;
                    const bool active = !std::isfinite(val) || std::fabs(val) > EntryZeroThreshold || std::fabs(delta) > EntryZeroThreshold;
                    if(!includeZeros && !active)
                    {
                        continue;
                    }
                    if(entriesJson.size() >= maxEntries)
                    {
                        truncated = true;
                        break;
                    }
                    Json entry = Json::object();
                    entry["row"] = row.Index;
                    entry["col"] = col.Index;
                    entry["value"] = numberOrNull(val);
                    entry["delta"] = numberOrNull(delta);
                    entriesJson.push_back(std::move(entry));
                }
                if(truncated)
                {
                    break;
                }
            }

            Json& result = context.Result();
            result["matrix"] = std::string(getSimMatrixKindName(matrixKind));
            result["source"] = snapshot.FromRecording ? "recording" : "initial";
            result["sample"] = snapshot.FromRecording ? Json(snapshot.Sample) : Json(nullptr);
            result["time"] = numberOrNull(snapshot.Time);
            result["rows"] = std::move(rowsJson);
            result["cols"] = std::move(colsJson);
            result["metrics"] = std::move(metricsJson);
            result["entries"] = std::move(entriesJson);
            result["truncated"] = truncated;
            return true;
        }

        bool jacobianSetView(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            UiState& ui = session.GetUi();

            // Validate every parameter atomically before mutating UiState.
            std::optional<SimMatrixKind> newMatrix;
            if(context.Find("matrix") != nullptr)
            {
                SimMatrixKind parsed = SimMatrixKind::JACOBIAN;
                if(!parseSimMatrixKind(context.GetString("matrix"), parsed))
                {
                    return context.FailParam("matrix", "expected one of: jacobian, mass, augmented, forces, constraint_rhs, system_rhs");
                }
                newMatrix = parsed;
            }

            std::optional<JacobianColorMode> newMode;
            if(context.Find("mode") != nullptr)
            {
                JacobianColorMode parsed = JacobianColorMode::ACTIVITY;
                if(!findJacobianColorMode(context.GetString("mode"), parsed))
                {
                    return context.FailParam("mode", "expected one of: activity, value, delta, sparsity");
                }
                newMode = parsed;
            }

            std::optional<double> newZoom;
            if(context.Find("zoom") != nullptr)
            {
                const double zoom = context.GetNumber("zoom", DefaultJacobianZoom);
                if(!std::isfinite(zoom) || zoom < MinJacobianZoom || zoom > MaxJacobianZoom)
                {
                    return context.FailParam("zoom", "expected a number from 0.2 to 4");
                }
                newZoom = zoom;
            }

            std::optional<bool> newHideGround;
            if(context.Find("hide_ground") != nullptr)
            {
                newHideGround = getBool(context, "hide_ground", false);
            }

            std::optional<bool> newHideZeroRows;
            if(context.Find("hide_zero_rows") != nullptr)
            {
                newHideZeroRows = getBool(context, "hide_zero_rows", false);
            }

            std::optional<bool> newShowPlot;
            if(context.Find("show_plot") != nullptr)
            {
                newShowPlot = getBool(context, "show_plot", false);
            }

            std::optional<bool> newFocusPlot;
            if(context.Find("focus_plot") != nullptr)
            {
                newFocusPlot = getBool(context, "focus_plot", false);
            }

            const bool clearSelection = getBool(context, "clear_selection", false);
            const SimMatrixKind defaultCellMatrix = newMatrix.value_or(ui.Jacobian.ActiveMatrix);

            std::optional<std::vector<JacobianCell>> newSelection;
            if(const Json* cells = context.Find("selected_cells"); cells != nullptr)
            {
                if(cells->size() > MaxJacobianSelectedCells)
                {
                    return context.FailParam("selected_cells", "at most " + std::to_string(MaxJacobianSelectedCells) + " cells can be selected");
                }

                ResultsCache& cache = session.GetResultsCache();
                std::shared_ptr<const SimJacobianModel> model = cache.GetRecordingJacobianModel(&session.GetScene(), session.GetChangeCount());
                if(model == nullptr)
                {
                    std::string ignored;
                    model = cache.GetJacobianModel(session.GetScene(), session.GetChangeCount(), ignored);
                }

                std::vector<JacobianCell> validated;
                validated.reserve(cells->size());
                for(uint32_t i = 0; i < cells->size(); ++i)
                {
                    const Json& item = (*cells)[i];
                    SimMatrixKind cellMatrix = defaultCellMatrix;
                    if(const Json* matJson = jsonFind(item, "matrix"); matJson != nullptr)
                    {
                        std::string matName;
                        if(!jsonToString(*matJson, matName) || !parseSimMatrixKind(matName, cellMatrix))
                        {
                            return context.FailParam("selected_cells[" + std::to_string(i) + "].matrix", "expected one of: jacobian, mass, augmented, forces, constraint_rhs, system_rhs");
                        }
                    }
                    int64_t rowVal = -1;
                    int64_t colVal = -1;
                    const Json* rowJson = jsonFind(item, "row");
                    const Json* colJson = jsonFind(item, "col");
                    if(rowJson == nullptr || !jsonToInt(*rowJson, rowVal) || rowVal < 0)
                    {
                        return context.FailParam("selected_cells[" + std::to_string(i) + "].row", "expected a row index of at least 0");
                    }
                    if(colJson == nullptr || !jsonToInt(*colJson, colVal) || colVal < 0)
                    {
                        return context.FailParam("selected_cells[" + std::to_string(i) + "].col", "expected a column index of at least 0");
                    }
                    if(model != nullptr)
                    {
                        const uint32_t maxR = model->GetMatrixRowCount(cellMatrix);
                        const uint32_t maxC = model->GetMatrixColCount(cellMatrix);
                        if(static_cast<uint64_t>(rowVal) >= maxR)
                        {
                            return context.FailParam("selected_cells[" + std::to_string(i) + "].row", "row " + std::to_string(rowVal) + " is out of range (0 to " + std::to_string(maxR > 0 ? maxR - 1 : 0) + ")");
                        }
                        if(static_cast<uint64_t>(colVal) >= maxC)
                        {
                            return context.FailParam("selected_cells[" + std::to_string(i) + "].col", "column " + std::to_string(colVal) + " is out of range (0 to " + std::to_string(maxC > 0 ? maxC - 1 : 0) + ")");
                        }
                    }
                    const JacobianCell cell{cellMatrix, static_cast<uint32_t>(rowVal), static_cast<uint32_t>(colVal)};
                    bool duplicate = false;
                    for(const JacobianCell& existing : validated)
                    {
                        if(existing == cell)
                        {
                            duplicate = true;
                            break;
                        }
                    }
                    if(!duplicate)
                    {
                        validated.push_back(cell);
                    }
                }
                newSelection = std::move(validated);
            }

            bool changed = false;
            if(newMatrix.has_value() && ui.Jacobian.ActiveMatrix != *newMatrix)
            {
                ui.Jacobian.ActiveMatrix = *newMatrix;
                changed = true;
            }
            if(newMode.has_value() && ui.Jacobian.Mode != *newMode)
            {
                ui.Jacobian.Mode = *newMode;
                changed = true;
            }
            if(newZoom.has_value() && ui.Jacobian.Zoom != *newZoom)
            {
                ui.Jacobian.Zoom = *newZoom;
                changed = true;
            }
            if(newHideGround.has_value() && ui.Jacobian.HideGround != *newHideGround)
            {
                ui.Jacobian.HideGround = *newHideGround;
                changed = true;
            }
            if(newHideZeroRows.has_value() && ui.Jacobian.HideZeroRows != *newHideZeroRows)
            {
                ui.Jacobian.HideZeroRows = *newHideZeroRows;
                changed = true;
            }
            if(clearSelection && !ui.Jacobian.SelectedCells.empty())
            {
                ui.Jacobian.SelectedCells.clear();
                changed = true;
            }
            if(newSelection.has_value() && ui.Jacobian.SelectedCells != *newSelection)
            {
                ui.Jacobian.SelectedCells = std::move(*newSelection);
                changed = true;
            }
            if(newShowPlot.has_value())
            {
                if(ui.Jacobian.ShowPlot != *newShowPlot)
                {
                    ui.Jacobian.ShowPlot = *newShowPlot;
                    changed = true;
                }
                if(!*newShowPlot)
                {
                    ui.FocusJacobianPlot = false;
                }
            }
            if(newFocusPlot.has_value())
            {
                if(*newFocusPlot)
                {
                    if(!newShowPlot.has_value() && !ui.Jacobian.ShowPlot)
                    {
                        ui.Jacobian.ShowPlot = true;
                        changed = true;
                    }
                    if(ui.Jacobian.ShowPlot)
                    {
                        ui.FocusJacobianPlot = true;
                    }
                }
                else
                {
                    ui.FocusJacobianPlot = false;
                }
            }

            Json cellsJson = Json::array();
            for(const JacobianCell& cell : ui.Jacobian.SelectedCells)
            {
                Json item = Json::object();
                item["matrix"] = std::string(getSimMatrixKindName(cell.Matrix));
                item["row"] = cell.Row;
                item["col"] = cell.Col;
                cellsJson.push_back(std::move(item));
            }

            Json& result = context.Result();
            result["matrix"] = std::string(getSimMatrixKindName(ui.Jacobian.ActiveMatrix));
            result["mode"] = std::string(jacobianColorModeName(ui.Jacobian.Mode));
            result["zoom"] = ui.Jacobian.Zoom;
            result["hide_ground"] = ui.Jacobian.HideGround;
            result["hide_zero_rows"] = ui.Jacobian.HideZeroRows;
            result["show_plot"] = ui.Jacobian.ShowPlot;
            result["selected_cells"] = std::move(cellsJson);
            result["changed"] = changed;
            return true;
        }

        bool jacobianExportCsv(CommandContext& context)
        {
            SimMatrixKind matrixKind = SimMatrixKind::JACOBIAN;
            if(!resolveMatrixParam(context, matrixKind))
            {
                return false;
            }
            std::optional<uint32_t> requestedSample;
            if(!resolveSampleParam(context, requestedSample))
            {
                return false;
            }
            const bool hideGround = getBool(context, "hide_ground", false);
            const std::filesystem::path path = context.GetString("path");

            EditorSession& session = context.GetSession();
            ResultsCache& cache = session.GetResultsCache();
            const PlaybackState& playback = session.GetPlayback();
            JacobianSnapshot snapshot;
            std::string error;
            if(!cache.GetMatrixSnapshot(matrixKind, session.GetScene(), session.GetChangeCount(), requestedSample, playback.Active, playback.Sample, snapshot, error))
            {
                return context.Fail(error);
            }

            const SimJacobianModel& model = *snapshot.Model;
            const auto& rowMeta = model.GetMatrixRows(matrixKind);
            const auto& colMeta = model.GetMatrixCols(matrixKind);
            std::vector<uint32_t> keptCols;
            keptCols.reserve(colMeta.size());
            const char* rowHeader = (matrixKind == SimMatrixKind::JACOBIAN || matrixKind == SimMatrixKind::CONSTRAINT_RHS) ? "row,constraint,dof"
                                    : (matrixKind == SimMatrixKind::MASS || matrixKind == SimMatrixKind::FORCES)           ? "row,body,dof"
                                                                                                                           : "row,entity,dof";
            std::string text = rowHeader;
            for(const SimMatrixAxisEntry& col : colMeta)
            {
                if(hideGround && col.Ground)
                {
                    continue;
                }
                keptCols.push_back(col.Index);
                text.push_back(',');
                text += col.IsQuantity ? csvEscape(col.Label) : csvEscape(col.EntityName + "." + col.Label);
            }
            text.push_back('\n');

            uint32_t rowCount = 0;
            const uint32_t fullCols = static_cast<uint32_t>(colMeta.size());
            for(const SimMatrixAxisEntry& row : rowMeta)
            {
                if(hideGround && row.Ground)
                {
                    continue;
                }
                text += std::to_string(row.Index);
                text.push_back(',');
                text += csvEscape(row.EntityName);
                text.push_back(',');
                text += csvEscape(row.Label);
                for(uint32_t col : keptCols)
                {
                    text.push_back(',');
                    const double val = snapshot.Values[static_cast<uint64_t>(row.Index) * fullCols + col];
                    text += std::isfinite(val) ? formatDouble(val) : "NaN";
                }
                text.push_back('\n');
                rowCount++;
            }

            if(!writeTextFile(path, text))
            {
                return context.FailAt("path", ErrorFile, "cannot write '" + path.string().substr(0, 200) + "'");
            }

            Json& result = context.Result();
            result["matrix"] = std::string(getSimMatrixKindName(matrixKind));
            result["path"] = path.string();
            result["rows"] = rowCount;
            result["cols"] = static_cast<uint32_t>(keptCols.size());
            result["sample"] = snapshot.FromRecording ? Json(snapshot.Sample) : Json(nullptr);
            result["time"] = numberOrNull(snapshot.Time);
            return true;
        }
    }

    void registerJacobianCommands(CommandRegistry& registry)
    {
        const Json matrixKindSchema = enumSchema({"jacobian", "mass", "augmented", "forces", "constraint_rhs", "system_rhs"},
                                                 "Computational matrix or vector table: jacobian (Cq), mass (M), augmented ([[M, Cq^T], [Cq, 0]]), forces ([Qe, Qc, Qnet, qdd]), constraint_rhs ([C, -Ct, Cd, gamma, Qd_stab, lambda]), or system_rhs ([RHS, Sol, Res]).");

        const Json rowSchema = objectSchema({{"row", integerSchema("Zero-based global row index.")},
                                             {"entity", stringSchema("Entity identifier of the owning constraint or body.")},
                                             {"name", stringSchema("Entity name of the owning constraint or body.")},
                                             {"kind", enumSchema({"ground", "joint", "driver", "body"}, "Row kind.")},
                                             {"label", stringSchema("Local equation or coordinate label (e.g. x, y, phi, trans, rot, ax1, wx').")},
                                             {"ground", booleanSchema("True for the ground body or its implicit fixed constraint.")}},
                                            "Metadata for one matrix row.");

        const Json colSchema = objectSchema({{"col", integerSchema("Zero-based global column index.")},
                                             {"entity", stringSchema("Entity identifier of the owning body or constraint, or empty for quantity columns.")},
                                             {"name", stringSchema("Entity name or quantity group name.")},
                                             {"kind", enumSchema({"body", "ground", "joint", "driver", "quantity"}, "Column kind.")},
                                             {"label", stringSchema("Coordinate or quantity label (e.g. x, y, phi, wx', Qe, Qc, C, gamma, RHS, Sol, Res).")},
                                             {"ground", booleanSchema("True for the fixed ground body or ground constraint columns.")}},
                                            "Metadata for one matrix column.");

        const Json metricsSchema = objectSchema({{"rows", integerSchema("Number of matrix rows evaluated.")},
                                                 {"cols", integerSchema("Number of matrix columns evaluated.")},
                                                 {"non_zeros", integerSchema("Count of entries with magnitude above 1e-15.")},
                                                 {"structural_non_zeros", integerSchema("Count of entries in the structural sparsity pattern.")},
                                                 {"max_abs", anySchema("Maximum absolute entry value, or null.")},
                                                 {"max_delta", anySchema("Maximum absolute change from the preceding sample, or null.")},
                                                 {"rank", integerSchema("Numerical rank from Jacobi SVD (jacobian/augmented) or diagonal count (mass); 0 otherwise.")},
                                                 {"dof", integerSchema("Instantaneous degrees of freedom (cols - rank, for jacobian).")},
                                                 {"redundant", integerSchema("Redundant constraint equations (rows - rank, for jacobian).")},
                                                 {"condition", anySchema("Condition number (max_singular / min_singular), or null if singular or skipped.")},
                                                 {"min_singular", anySchema("Smallest singular value / diagonal magnitude, or null.")},
                                                 {"max_singular", anySchema("Largest singular value / diagonal magnitude, or null.")},
                                                 {"svd_computed", booleanSchema("True if SVD (jacobian/augmented <= 128) or exact diagonal spectrum (mass) was computed.")},
                                                 {"positive_definite", booleanSchema("True if all evaluated mass matrix diagonals are strictly positive (mass).")},
                                                 {"trace", anySchema("Sum of diagonal mass/inertia entries (mass), or null.")},
                                                 {"norm_qe", anySchema("Euclidean 2-norm of applied generalized forces Qe (forces).")},
                                                 {"norm_qc", anySchema("Euclidean 2-norm of constraint generalized forces Qc (forces).")},
                                                 {"norm_qnet", anySchema("Euclidean 2-norm of net generalized forces Qnet (forces).")},
                                                 {"max_pos_error", anySchema("Infinity-norm ||C||_inf of position constraint residual (constraint_rhs).")},
                                                 {"max_vel_error", anySchema("Infinity-norm ||Cd||_inf of velocity constraint residual (constraint_rhs).")},
                                                 {"norm_gamma", anySchema("Euclidean 2-norm of raw acceleration RHS gamma (constraint_rhs).")},
                                                 {"norm_qd_stab", anySchema("Euclidean 2-norm of stabilized acceleration RHS Qd_stab (constraint_rhs).")},
                                                 {"norm_rhs", anySchema("Euclidean 2-norm of augmented system RHS vector b (system_rhs).")},
                                                 {"norm_sol", anySchema("Euclidean 2-norm of augmented system solution vector x (system_rhs).")},
                                                 {"max_solve_residual", anySchema("Infinity-norm ||A*x - b||_inf of the linear system solve residual (system_rhs).")},
                                                 {"stabilization_enabled", booleanSchema("True if Baumgarte stabilization is active for the evaluated model.")},
                                                 {"stabilization_alpha", anySchema("Baumgarte velocity damping gain alpha.")},
                                                 {"stabilization_beta", anySchema("Baumgarte position stiffness gain beta.")},
                                                 {"kinematic", booleanSchema("True if the evaluated model is a kinematic analysis.")}},
                                                "Matrix sparsity, spectral, and vector-norm diagnostics.");

        const Json entrySchema = objectSchema({{"row", integerSchema("Zero-based global row index.")},
                                               {"col", integerSchema("Zero-based global column index.")},
                                               {"value", anySchema("Entry value, or null if non-finite.")},
                                               {"delta", anySchema("Change from the preceding sample, or null if non-finite.")}},
                                              "One matrix entry.");

        const Json cellSchema = objectSchema({{"matrix", matrixKindSchema, false},
                                              {"row", integerSchema("Zero-based global row index.")},
                                              {"col", integerSchema("Zero-based global column index.")}},
                                             "A selected matrix cell (matrix defaults to the active matrix).");

        registry.Register({"jacobian.get",
                           "Evaluates a computational matrix or vector table (jacobian Cq, mass M, augmented KKT A, generalized forces Q, constraint RHS, or system RHS/solution/residual) and its diagnostics at a recorded sample, the active playback sample, the latest sample, or the scene's initial pose when no results exist.",
                           objectSchema({{"matrix", matrixKindSchema, false},
                                         {"sample", integerSchema("Recorded sample index from 0; omit to use the playback sample, latest sample, or initial pose."), false},
                                         {"hide_ground", booleanSchema("Exclude the ground body's rows and columns."), false},
                                         {"include_zeros", booleanSchema("Include zero entries in the returned entries list."), false},
                                         {"max_entries", integerSchema("Maximum entries returned (1 to 100000; default 4096)."), false}}),
                           objectSchema({{"matrix", matrixKindSchema},
                                         {"source", enumSchema({"initial", "recording"}, "Whether the matrix was evaluated from the initial pose or a recording.")},
                                         {"sample", anySchema("Recorded sample index, or null for the initial pose.")},
                                         {"time", anySchema("Simulation time of the evaluated state, or null.")},
                                         {"rows", arraySchema(rowSchema, "Row metadata in matrix order.")},
                                         {"cols", arraySchema(colSchema, "Column metadata in matrix order.")},
                                         {"metrics", metricsSchema},
                                         {"entries", arraySchema(entrySchema, "Evaluated matrix entries, bounded by max_entries.")},
                                         {"truncated", booleanSchema("True if more entries existed than max_entries allowed.")}}),
                           CommandEffect::READ_ONLY,
                           example(R"({"matrix": "jacobian"})"),
                           jacobianGet});

        registry.Register({"jacobian.set_view",
                           "Configures the Matrices inspector's view state: active matrix, color mode, cell zoom, ground/zero-row filters, selected cells for time-history plotting (from one or multiple matrices), and the Matrix Signals plot window visibility.",
                           objectSchema({{"matrix", matrixKindSchema, false},
                                         {"mode", enumSchema({"activity", "value", "delta", "sparsity"}, "Heatmap color mapping mode."), false},
                                         {"zoom", numberSchema("Cell zoom factor from 0.2 to 4."), false},
                                         {"hide_ground", booleanSchema("Hide the ground body's rows and columns."), false},
                                         {"hide_zero_rows", booleanSchema("Hide rows whose entries are all zero."), false},
                                         {"show_plot", booleanSchema("Open or close the Matrix Signals time-history plot window."), false},
                                         {"focus_plot", booleanSchema("Bring the Matrix Signals time-history plot window to the front."), false},
                                         {"clear_selection", booleanSchema("Clear all selected cells before applying selected_cells."), false},
                                         {"selected_cells", arraySchema(cellSchema, "Cells to select for time-history plotting (at most 16)."), false}}),
                           objectSchema({{"matrix", matrixKindSchema},
                                         {"mode", enumSchema({"activity", "value", "delta", "sparsity"}, "Active heatmap color mapping mode.")},
                                         {"zoom", numberSchema("Active cell zoom factor.")},
                                         {"hide_ground", booleanSchema("Whether ground rows and columns are hidden.")},
                                         {"hide_zero_rows", booleanSchema("Whether zero rows are hidden.")},
                                         {"show_plot", booleanSchema("Whether the Matrix Signals plot window is open.")},
                                         {"selected_cells", arraySchema(cellSchema, "Currently selected cells.")},
                                         {"changed", booleanSchema("True if any view setting changed.")}}),
                           CommandEffect::SESSION,
                           example(R"({"matrix": "jacobian", "mode": "value", "zoom": 1.25, "selected_cells": [{"matrix": "jacobian", "row": 3, "col": 3}], "show_plot": true})"),
                           jacobianSetView});

        registry.Register({"jacobian.export_csv",
                           "Writes an evaluated computational matrix or vector table (default: jacobian) at a recorded sample (or the initial pose) as a CSV file with full-precision doubles and row/column headers.",
                           objectSchema({{"path", pathSchema("The CSV file to write.")},
                                         {"matrix", matrixKindSchema, false},
                                         {"sample", integerSchema("Recorded sample index from 0; omit to use the playback sample, latest sample, or initial pose."), false},
                                         {"hide_ground", booleanSchema("Exclude the ground body's rows and columns."), false}}),
                           objectSchema({{"matrix", matrixKindSchema},
                                         {"path", stringSchema("The file written.")},
                                         {"rows", integerSchema("Number of matrix rows written.")},
                                         {"cols", integerSchema("Number of matrix columns written.")},
                                         {"sample", anySchema("Recorded sample index, or null for the initial pose.")},
                                         {"time", anySchema("Simulation time of the exported matrix, or null.")}}),
                           CommandEffect::SESSION,
                           example(R"({"path": "jacobian.csv", "matrix": "jacobian"})"),
                           jacobianExportCsv});
    }
}
