#include "panels.h"

#include <algorithm>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include <imgui_internal.h>
#include <implot.h>

#include "mse/app/theme.h"
#include "mse/app/uifont.h"
#include "mse/editor/playback.h"
#include "mse/editor/plots.h"
#include "mse/sim/jacobian.h"
#include "ui/layout.h"
#include "ui/theme.h"

namespace mse::editor
{
    namespace
    {
        // Base cell dimensions at zoom = 1.0 and UI scale = 1.0.
        constexpr float BaseCellWidth = 54.0f;
        constexpr float BaseCellWidthVector = 72.0f;
        constexpr float BaseCellHeight = 24.0f;
        constexpr float MinCellPixels = 6.0f;
        // Minimum scaled cell dimensions before numeric text is rendered inside cells.
        constexpr float MinTextCellWidth = 42.0f;
        constexpr float MinTextCellHeight = 16.0f;
        // Sticky header dimensions at UI scale = 1.0.
        constexpr float LeftHeaderWidth = 132.0f;
        constexpr float MinLeftHeaderWidth = 96.0f;
        constexpr float BodyTierHeight = 22.0f;
        constexpr float DofTierHeight = 18.0f;
        constexpr float QuantityHeaderHeight = 26.0f;
        // Hard caps on per-frame recorded canvas items so DroppedItems stays 0 (MaxUiItems = 4096).
        constexpr uint32_t MaxRecordedRowItems = 256;
        constexpr uint32_t MaxRecordedColItems = 256;
        constexpr uint32_t MaxRecordedCellItems = 256;
        // Minimum plot height for the lower-docked Matrix Signals graph.
        constexpr float MinJacobianPlotHeight = 120.0f;
        // Threshold for treating an entry or delta as zero in visuals.
        constexpr double VisualZeroThreshold = 1e-12;

        ImU32 blendColor(ImU32 bg, ImU32 fg, float t)
        {
            const float k = std::clamp(t, 0.0f, 1.0f);
            const ImVec4 a = ImGui::ColorConvertU32ToFloat4(bg);
            const ImVec4 b = ImGui::ColorConvertU32ToFloat4(fg);
            return ImGui::ColorConvertFloat4ToU32(ImVec4(a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.z + (b.z - a.z) * k, 1.0f));
        }

        ImU32 withAlpha(ImU32 color, float alpha)
        {
            ImVec4 c = ImGui::ColorConvertU32ToFloat4(color);
            c.w = std::clamp(alpha, 0.0f, 1.0f);
            return ImGui::ColorConvertFloat4ToU32(c);
        }

        bool containsCaseInsensitive(std::string_view haystack, std::string_view needle)
        {
            if(needle.empty())
            {
                return true;
            }
            if(needle.size() > haystack.size())
            {
                return false;
            }
            for(uint64_t i = 0; i + needle.size() <= haystack.size(); ++i)
            {
                bool match = true;
                for(uint64_t j = 0; j < needle.size(); ++j)
                {
                    const unsigned char a = static_cast<unsigned char>(haystack[i + j]);
                    const unsigned char b = static_cast<unsigned char>(needle[j]);
                    if(std::tolower(a) != std::tolower(b))
                    {
                        match = false;
                        break;
                    }
                }
                if(match)
                {
                    return true;
                }
            }
            return false;
        }

        std::string formatCellValue(double value)
        {
            if(!std::isfinite(value))
            {
                return "NaN";
            }
            if(std::fabs(value) <= VisualZeroThreshold)
            {
                return "0";
            }
            char buf[32];
            const double av = std::fabs(value);
            if(av >= 100.0 || av < 0.01)
            {
                std::snprintf(buf, sizeof(buf), "%.2g", value);
            }
            else
            {
                std::snprintf(buf, sizeof(buf), "%.3g", value);
            }
            return buf;
        }

        std::string formatExactValue(double value)
        {
            if(!std::isfinite(value))
            {
                return "NaN";
            }
            char buf[48];
            std::snprintf(buf, sizeof(buf), "%.6g", value);
            return buf;
        }

        const char* matrixKindFormulaTooltip(SimMatrixKind kind)
        {
            switch(kind)
            {
            case SimMatrixKind::JACOBIAN:
                return "Constraint Jacobian Cq (J x B): partial derivatives of constraints C(q, t) with respect to generalized velocity coordinates";
            case SimMatrixKind::MASS:
                return "Generalized Mass Matrix M (B x B): diagonal body masses and principal moments of inertia";
            case SimMatrixKind::AUGMENTED:
                return "Augmented KKT System Matrix A = [[M, Cq^T], [Cq, 0]] ((B + J) x (B + J))";
            case SimMatrixKind::FORCES:
                return "Generalized Forces & Accelerations (B x 4): Applied Qe, Constraint Qc = -Cq^T*lambda, Net Qnet = Qe + Qc, Acceleration qdd";
            case SimMatrixKind::CONSTRAINT_RHS:
                return "Constraint Equation Terms (J x 6): Position error C, Velocity RHS -Ct, Velocity error Cd, Raw accel RHS gamma, Stabilized Qd_stab, Multiplier lambda";
            case SimMatrixKind::SYSTEM_RHS:
                return "Augmented Linear System A*x = b ((B + J) x 3): RHS b = [Qe; Qd_stab], Solution x = [qdd; lambda], Residual A*x - b";
            }
            return "";
        }

        const char* quantityColumnTooltip(SimMatrixKind kind, uint32_t col)
        {
            if(kind == SimMatrixKind::FORCES)
            {
                switch(col)
                {
                case 0:
                    return "Qe: Applied/external generalized force (gravity, body loads, Force elements, spring-dampers, contacts, 3D gyroscopic torque)";
                case 1:
                    return "Qc: Total constraint reaction generalized force (-Cq^T * lambda)";
                case 2:
                    return "Qnet: Net generalized force (Qe + Qc = M * qdd)";
                default:
                    return "qdd: Generalized acceleration";
                }
            }
            if(kind == SimMatrixKind::CONSTRAINT_RHS)
            {
                switch(col)
                {
                case 0:
                    return "C: Position constraint residual C(q, t)";
                case 1:
                    return "-Ct: Velocity constraint right-hand side nu = -dC/dt (non-zero for time-varying drivers)";
                case 2:
                    return "Cd: Velocity constraint residual Cq * qd + Ct";
                case 3:
                    return "gamma: Raw acceleration constraint right-hand side -(Cq*qd)_q * qd - 2*Cqt*qd - Ctt";
                case 4:
                    return "Qd_stab: Stabilized acceleration RHS = gamma - 2*alpha*Cd - beta^2*C (equals gamma when stabilization is off or kinematic)";
                default:
                    return "lambda: Constraint Lagrange multiplier";
                }
            }
            if(kind == SimMatrixKind::SYSTEM_RHS)
            {
                switch(col)
                {
                case 0:
                    return "RHS (b): Augmented linear system right-hand side [Qe; Qd_stab]";
                case 1:
                    return "Sol (x): Augmented linear system solution [qdd; lambda]";
                default:
                    return "Res (A*x - b): Linear solve residual [M*qdd + Cq^T*lambda - Qe; Cq*qdd - Qd_stab]";
                }
            }
            return "";
        }

        ImU32 axisStripeColor(const ThemeColors& colors, const SimMatrixAxisEntry& entry)
        {
            if(entry.Ground)
            {
                return colors.KindGround;
            }
            if(entry.IsBody)
            {
                return colors.KindBody;
            }
            if(entry.IsConstraint)
            {
                switch(entry.ConstraintKind)
                {
                case SimConstraintKind::GROUND:
                    return colors.KindGround;
                case SimConstraintKind::JOINT:
                    return colors.KindJoint;
                default:
                    return colors.KindDriver;
                }
            }
            return colors.Accent;
        }

        Json cellsToJson(const std::vector<JacobianCell>& cells)
        {
            Json arr = Json::array();
            for(const JacobianCell& cell : cells)
            {
                Json item = Json::object();
                item["matrix"] = std::string(getSimMatrixKindName(cell.Matrix));
                item["row"] = cell.Row;
                item["col"] = cell.Col;
                arr.push_back(std::move(item));
            }
            return arr;
        }

        int32_t findSelectedCellIndex(const std::vector<JacobianCell>& selected, SimMatrixKind matrix, uint32_t row, uint32_t col)
        {
            for(uint32_t i = 0; i < selected.size(); ++i)
            {
                if(selected[i].Matrix == matrix && selected[i].Row == row && selected[i].Col == col)
                {
                    return static_cast<int32_t>(i);
                }
            }
            return -1;
        }

        void selectEntity(UiContext& context, const std::unordered_set<Uuid>& selectedSet, const Uuid& entityId, bool ctrl)
        {
            if(entityId.IsNil())
            {
                return;
            }
            Json params = Json::object();
            params["entities"] = Json::array({entityId.ToString()});
            if(!ctrl)
            {
                context.Run("selection.set", std::move(params));
            }
            else if(selectedSet.find(entityId) != selectedSet.end())
            {
                context.Run("selection.remove", std::move(params));
            }
            else
            {
                context.Run("selection.add", std::move(params));
            }
        }

        void pinSelectedCellsToPlot1(UiContext& context, const SimJacobianModel& model, const std::vector<JacobianCell>& cells)
        {
            if(cells.empty())
            {
                return;
            }
            const PlotDefinition& plot1 = context.GetSession().GetPlots()[0];
            uint32_t count = plot1.Used ? static_cast<uint32_t>(plot1.Curves.size()) : 0;
            if(!plot1.Used)
            {
                bool allJacobian = true;
                for(const JacobianCell& cell : cells)
                {
                    if(cell.Matrix != SimMatrixKind::JACOBIAN)
                    {
                        allJacobian = false;
                        break;
                    }
                }
                Json createParams = Json::object();
                createParams["plot"] = 1;
                createParams["title"] = allJacobian ? "Jacobian" : "Matrices";
                context.Run("plot.create", std::move(createParams));
            }
            for(const JacobianCell& cell : cells)
            {
                if(count >= MaxPlotCurves)
                {
                    break;
                }
                const std::string signal = makeMatrixSignal(cell.Matrix, cell.Row, cell.Col);
                bool alreadyPresent = false;
                if(plot1.Used)
                {
                    for(const PlotCurve& curve : plot1.Curves)
                    {
                        if(curve.Signal == signal)
                        {
                            alreadyPresent = true;
                            break;
                        }
                    }
                }
                if(alreadyPresent)
                {
                    continue;
                }
                Json addParams = Json::object();
                addParams["plot"] = 1;
                addParams["signal"] = signal;
                addParams["label"] = makeMatrixLabel(model, cell.Matrix, cell.Row, cell.Col);
                context.Run("plot.add_curve", std::move(addParams));
                ++count;
            }
            Json focusParams = Json::object();
            focusParams["panel"] = "plot1";
            context.Run("ui.focus", std::move(focusParams));
        }

        ImU32 computeCellFillColor(const ThemeColors& colors, JacobianColorMode mode, bool structural, double value, double delta, double maxAbs, double maxDelta, bool& highActivity)
        {
            highActivity = false;
            if(!structural)
            {
                return colors.BgCanvas;
            }
            const double av = std::isfinite(value) ? std::fabs(value) : 0.0;
            const double ad = std::isfinite(delta) ? std::fabs(delta) : 0.0;
            const double refAbs = std::max(maxAbs, 1e-12);
            const double refDelta = std::max(maxDelta, 1e-12);

            switch(mode)
            {
            case JacobianColorMode::ACTIVITY:
            {
                if(av <= VisualZeroThreshold && ad <= VisualZeroThreshold)
                {
                    return colors.BgPanel;
                }
                const ImU32 signColor = value >= 0.0 ? colors.Plot[0] : colors.Plot[1];
                ImU32 base = blendColor(colors.BgPanel, signColor, 0.20f);
                const float act = static_cast<float>(std::clamp(std::log10(1.0 + 99.0 * ad / refDelta) / 2.0, 0.0, 1.0));
                if(act > 0.02f)
                {
                    base = blendColor(base, colors.StatusWarning, 0.55f * act);
                    highActivity = act > 0.25f;
                }
                return base;
            }
            case JacobianColorMode::VALUE:
            {
                if(av <= VisualZeroThreshold)
                {
                    return colors.BgPanel;
                }
                const ImU32 signColor = value >= 0.0 ? colors.Plot[0] : colors.Plot[1];
                const float mag = static_cast<float>(std::clamp(std::log10(1.0 + 9.0 * av / refAbs), 0.0, 1.0));
                return blendColor(colors.BgPanel, signColor, 0.16f + 0.58f * mag);
            }
            case JacobianColorMode::DELTA:
            {
                if(ad <= VisualZeroThreshold)
                {
                    return colors.BgPanel;
                }
                const float act = static_cast<float>(std::clamp(std::log10(1.0 + 99.0 * ad / refDelta) / 2.0, 0.0, 1.0));
                if(act < 0.5f)
                {
                    return blendColor(colors.BgPanel, colors.StatusWarning, act * 1.4f);
                }
                return blendColor(colors.StatusWarning, colors.StatusError, (act - 0.5f) * 1.6f);
            }
            case JacobianColorMode::SPARSITY:
            default:
            {
                if(av > VisualZeroThreshold)
                {
                    return blendColor(colors.BgPanel, colors.Accent, 0.65f);
                }
                return blendColor(colors.BgPanel, colors.BorderStrong, 0.60f);
            }
            }
        }

        std::string truncateTextToWidth(std::string_view text, float maxWidth)
        {
            if(text.empty() || maxWidth <= 4.0f)
            {
                return {};
            }
            const float full = ImGui::CalcTextSize(text.data(), text.data() + text.size()).x;
            if(full <= maxWidth)
            {
                return std::string(text);
            }
            constexpr std::string_view Ellipsis = "...";
            const float ellipsisW = ImGui::CalcTextSize(Ellipsis.data(), Ellipsis.data() + Ellipsis.size()).x;
            if(ellipsisW >= maxWidth)
            {
                return {};
            }
            uint64_t lo = 0;
            uint64_t hi = text.size();
            while(lo < hi)
            {
                const uint64_t mid = (lo + hi + 1) / 2;
                const float w = ImGui::CalcTextSize(text.data(), text.data() + mid).x + ellipsisW;
                if(w <= maxWidth)
                {
                    lo = mid;
                }
                else
                {
                    hi = mid - 1;
                }
            }
            std::string out(text.substr(0, lo));
            out += Ellipsis;
            return out;
        }
    }

    void JacobianPanel::Draw(UiContext& context, bool& open, ImGuiID centerDock)
    {
        if(centerDock != 0)
        {
            ImGui::SetNextWindowDockID(centerDock, ImGuiCond_FirstUseEver);
        }
        if(!ImGui::Begin(getPanels()[static_cast<uint32_t>(PanelId::JACOBIAN)].Window, &open))
        {
            ImGui::End();
            return;
        }
        const ImVec2 winPos = ImGui::GetWindowPos();
        const ImVec2 winSize = ImGui::GetWindowSize();
        context.ItemRect("jacobian", winPos, ImVec2(winPos.x + winSize.x, winPos.y + winSize.y), true, true);

        const EditorSession& session = context.GetSession();
        const UiState& uiState = context.GetUi();
        const JacobianView& view = uiState.Jacobian;
        const SimMatrixKind activeKind = view.ActiveMatrix;
        const bool heterogeneous = isSimMatrixHeterogeneous(activeKind);
        const ThemeColors& colors = getThemeColors();
        const float scale = getThemeScale();
        const ThemeSizes sizes = getScaledThemeSizes(scale);

        if(mLastActiveMatrix != activeKind)
        {
            mLastActiveMatrix = activeKind;
            mScrollX = 0.0f;
            mScrollY = 0.0f;
            mHasAnchor = false;
            mHasContextCell = false;
            mCsvPath = std::string(getSimMatrixKindName(activeKind));
        }

        // Refresh cached entity selection set only when selection changes.
        if(mSelectionSerial != session.GetSelectionSerial())
        {
            mSelectedEntities.clear();
            for(const Uuid& id : session.GetSelection())
            {
                mSelectedEntities.insert(id);
            }
            mSelectionSerial = session.GetSelectionSerial();
        }

        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        const PlaybackState& playback = session.GetPlayback();
        JacobianSnapshot snapshot;
        std::string snapshotError;
        const bool hasSnapshot = cache.GetMatrixSnapshot(activeKind, session.GetScene(), session.GetChangeCount(), std::nullopt, playback.Active, playback.Sample, snapshot, snapshotError);

        // Compute visible row/column lists and per-column heatmap scales ahead of toolbar so Fit knows dimensions.
        mVisibleRows.clear();
        mVisibleCols.clear();
        mColMaxAbs.clear();
        mColMaxDelta.clear();
        SimMatrixMetrics metrics;
        if(hasSnapshot && snapshot.Model != nullptr)
        {
            const SimJacobianModel& model = *snapshot.Model;
            const uint64_t cacheGen = cache.GetGeneration();
            const uint64_t sceneChange = session.GetChangeCount();
            const uint64_t valueCount = static_cast<uint64_t>(snapshot.Values.size());
            const bool metricsFresh = mHasMetrics &&
                mMetricsKind == activeKind &&
                mMetricsModel == snapshot.Model.get() &&
                mMetricsFromRecording == snapshot.FromRecording &&
                mMetricsSample == snapshot.Sample &&
                mMetricsHasPrevious == snapshot.HasPrevious &&
                mMetricsGeneration == cacheGen &&
                mMetricsSceneChange == sceneChange &&
                mMetricsHideGround == view.HideGround &&
                mMetricsValueCount == valueCount;
            if(!metricsFresh)
            {
                const SimRecording* recPtr = snapshot.FromRecording ? session.GetResults().get() : nullptr;
                mMetrics = model.ComputeMatrixMetrics(activeKind, snapshot.Values, snapshot.HasPrevious ? &snapshot.PreviousValues : nullptr, view.HideGround, recPtr);
                mMetricsKind = activeKind;
                mMetricsModel = snapshot.Model.get();
                mMetricsFromRecording = snapshot.FromRecording;
                mMetricsSample = snapshot.Sample;
                mMetricsHasPrevious = snapshot.HasPrevious;
                mMetricsGeneration = cacheGen;
                mMetricsSceneChange = sceneChange;
                mMetricsHideGround = view.HideGround;
                mMetricsValueCount = valueCount;
                mHasMetrics = true;
            }
            metrics = mMetrics;

            const auto& rowMeta = model.GetMatrixRows(activeKind);
            const auto& colMeta = model.GetMatrixCols(activeKind);
            const uint32_t fullRows = static_cast<uint32_t>(rowMeta.size());
            const uint32_t fullCols = static_cast<uint32_t>(colMeta.size());

            std::vector<uint8_t> rowActive(fullRows, 0);
            std::vector<uint8_t> colActive(fullCols, 0);
            if(view.HideZeroRows)
            {
                for(uint32_t r = 0; r < fullRows; ++r)
                {
                    for(uint32_t c = 0; c < fullCols; ++c)
                    {
                        const double v = snapshot.Values[static_cast<uint64_t>(r) * fullCols + c];
                        if(std::isfinite(v) && std::fabs(v) > VisualZeroThreshold)
                        {
                            rowActive[r] = 1;
                            colActive[c] = 1;
                        }
                    }
                }
            }

            std::vector<uint32_t> candRows;
            candRows.reserve(fullRows);
            for(const SimMatrixAxisEntry& row : rowMeta)
            {
                if(view.HideGround && row.Ground)
                {
                    continue;
                }
                if(view.HideZeroRows && rowActive[row.Index] == 0)
                {
                    continue;
                }
                candRows.push_back(row.Index);
            }

            std::vector<uint32_t> candCols;
            candCols.reserve(fullCols);
            for(const SimMatrixAxisEntry& col : colMeta)
            {
                if(view.HideGround && col.Ground)
                {
                    continue;
                }
                if(view.HideZeroRows && !col.IsQuantity && colActive[col.Index] == 0)
                {
                    continue;
                }
                candCols.push_back(col.Index);
            }

            if(mFilter.empty())
            {
                mVisibleRows = std::move(candRows);
                mVisibleCols = std::move(candCols);
            }
            else if(heterogeneous)
            {
                // On heterogeneous vector tables: match row entities/labels and optionally quantity column names.
                std::vector<uint32_t> matchedRows;
                std::vector<uint32_t> matchedCols;
                for(uint32_t r : candRows)
                {
                    const SimMatrixAxisEntry& row = rowMeta[r];
                    if(containsCaseInsensitive(row.EntityName, mFilter) || containsCaseInsensitive(row.Label, mFilter))
                    {
                        matchedRows.push_back(r);
                    }
                }
                for(uint32_t c : candCols)
                {
                    const SimMatrixAxisEntry& col = colMeta[c];
                    if(containsCaseInsensitive(col.Label, mFilter) || containsCaseInsensitive(col.EntityName, mFilter))
                    {
                        matchedCols.push_back(c);
                    }
                }
                if(!matchedRows.empty() && !matchedCols.empty())
                {
                    mVisibleRows = std::move(matchedRows);
                    mVisibleCols = std::move(matchedCols);
                }
                else if(!matchedRows.empty())
                {
                    mVisibleRows = std::move(matchedRows);
                    mVisibleCols = std::move(candCols);
                }
                else if(!matchedCols.empty())
                {
                    mVisibleRows = std::move(candRows);
                    mVisibleCols = std::move(matchedCols);
                }
            }
            else
            {
                std::vector<uint8_t> rowMatch(fullRows, 0);
                std::vector<uint8_t> colMatch(fullCols, 0);
                bool anyRowMatch = false;
                bool anyColMatch = false;
                for(uint32_t r : candRows)
                {
                    const SimMatrixAxisEntry& row = rowMeta[r];
                    if(containsCaseInsensitive(row.EntityName, mFilter) || containsCaseInsensitive(row.Label, mFilter))
                    {
                        rowMatch[r] = 1;
                        anyRowMatch = true;
                    }
                }
                for(uint32_t c : candCols)
                {
                    const SimMatrixAxisEntry& col = colMeta[c];
                    if(containsCaseInsensitive(col.EntityName, mFilter) || containsCaseInsensitive(col.Label, mFilter))
                    {
                        colMatch[c] = 1;
                        anyColMatch = true;
                    }
                }

                for(uint32_t r : candRows)
                {
                    bool keep = rowMatch[r] != 0;
                    if(!keep && anyColMatch)
                    {
                        for(uint32_t c : candCols)
                        {
                            if(colMatch[c] != 0 && model.IsMatrixStructural(activeKind, r, c))
                            {
                                keep = true;
                                break;
                            }
                        }
                    }
                    if(keep)
                    {
                        mVisibleRows.push_back(r);
                    }
                }
                for(uint32_t c : candCols)
                {
                    bool keep = colMatch[c] != 0;
                    if(!keep && anyRowMatch)
                    {
                        for(uint32_t r : candRows)
                        {
                            if(rowMatch[r] != 0 && model.IsMatrixStructural(activeKind, r, c))
                            {
                                keep = true;
                                break;
                            }
                        }
                    }
                    if(keep)
                    {
                        mVisibleCols.push_back(c);
                    }
                }

                // Fallbacks when a matching row/col only couples to hidden cols/rows (e.g., ground hidden).
                if(anyRowMatch && mVisibleCols.empty())
                {
                    mVisibleCols = std::move(candCols);
                }
                if(anyColMatch && mVisibleRows.empty())
                {
                    mVisibleRows = std::move(candRows);
                }
            }

            if(heterogeneous)
            {
                mColMaxAbs.assign(fullCols, 0.0);
                mColMaxDelta.assign(fullCols, 0.0);
                for(uint32_t r = 0; r < fullRows; ++r)
                {
                    if(view.HideGround && rowMeta[r].Ground)
                    {
                        continue;
                    }
                    for(uint32_t c = 0; c < fullCols; ++c)
                    {
                        const uint64_t idx = static_cast<uint64_t>(r) * fullCols + c;
                        const double v = snapshot.Values[idx];
                        if(std::isfinite(v))
                        {
                            mColMaxAbs[c] = std::max(mColMaxAbs[c], std::fabs(v));
                            if(snapshot.HasPrevious && std::isfinite(snapshot.PreviousValues[idx]))
                            {
                                mColMaxDelta[c] = std::max(mColMaxDelta[c], std::fabs(v - snapshot.PreviousValues[idx]));
                            }
                        }
                    }
                }
            }
        }
        else
        {
            mHasMetrics = false;
            mMetricsModel = nullptr;
        }

        // --- Top Toolbar ---
        ui::beginToolbar(context, "jacobian/toolbar", ui::ToolbarStyle::PANEL);
        {
            // Matrix selector combo (wraps cleanly at narrow widths).
            const float comboW = std::min(150.0f * scale, std::max(ImGui::GetContentRegionAvail().x, 60.0f * scale));
            ui::placeWidget(context, comboW);
            ImGui::SetNextItemWidth(comboW);
            const std::string activeTitle(getSimMatrixKindTitle(activeKind));
            const bool matrixOpen = ImGui::BeginCombo("##jacobian_matrix", activeTitle.c_str());
            context.Item("jacobian/matrix", activeTitle);
            if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
            {
                ImGui::SetTooltip("%s", matrixKindFormulaTooltip(activeKind));
            }
            if(matrixOpen)
            {
                for(uint32_t k = 0; k < SimMatrixKindCount; ++k)
                {
                    const SimMatrixKind candidate = static_cast<SimMatrixKind>(k);
                    const std::string candTitle(getSimMatrixKindTitle(candidate));
                    const bool selected = (candidate == activeKind);
                    if(ImGui::Selectable(candTitle.c_str(), selected))
                    {
                        if(!selected)
                        {
                            Json params = Json::object();
                            params["matrix"] = std::string(getSimMatrixKindName(candidate));
                            context.Run("jacobian.set_view", std::move(params));
                        }
                    }
                    context.Item(std::string("jacobian/matrix/") + std::string(getSimMatrixKindName(candidate)), candTitle);
                    if(ImGui::IsItemHovered(ImGuiHoveredFlags_DelayShort))
                    {
                        ImGui::SetTooltip("%s", matrixKindFormulaTooltip(candidate));
                    }
                }
                ImGui::EndCombo();
            }

            ui::toolbarSeparator(context);

            static constexpr ui::Segment ModeSegments[4] = {
                {"jacobian/mode/activity", "Activity", ui::Icon::NONE, "Highlight moving entries by |delta| with sign tint"},
                {"jacobian/mode/value", "Value", ui::Icon::NONE, "Diverging sign heatmap scaled by log |value|"},
                {"jacobian/mode/delta", "Delta", ui::Icon::NONE, "Highlight magnitude of change |delta|"},
                {"jacobian/mode/sparsity", "Sparsity", ui::Icon::NONE, "Show structural vs active non-zero pattern"}
            };
            uint32_t modeIdx = static_cast<uint32_t>(view.Mode);
            if(ui::segmentedControl(context, "jacobian/mode", ModeSegments, modeIdx, true, ui::ButtonSize::PANEL))
            {
                Json params = Json::object();
                params["mode"] = std::string(jacobianColorModeName(static_cast<JacobianColorMode>(modeIdx)));
                context.Run("jacobian.set_view", std::move(params));
            }

            ui::toolbarSeparator(context);

            if(ui::iconButton(context, "jacobian/zoom_out", ui::Icon::ZOOM_OUT, "Zoom out", "Zoom out matrix cells", {}, view.Zoom > MinJacobianZoom + 1e-6, false, ui::ButtonSize::PANEL, "Minimum zoom reached"))
            {
                Json params = Json::object();
                params["zoom"] = std::clamp(view.Zoom / 1.25, MinJacobianZoom, MaxJacobianZoom);
                context.Run("jacobian.set_view", std::move(params));
            }
            char zoomText[24];
            std::snprintf(zoomText, sizeof(zoomText), "%u%%", static_cast<uint32_t>(std::lround(view.Zoom * 100.0)));
            if(ui::button(context, "jacobian/zoom_reset", zoomText, ui::Icon::NONE, true, false, "Reset zoom to 100%"))
            {
                Json params = Json::object();
                params["zoom"] = DefaultJacobianZoom;
                context.Run("jacobian.set_view", std::move(params));
            }
            if(ui::iconButton(context, "jacobian/zoom_in", ui::Icon::ZOOM_IN, "Zoom in", "Zoom in matrix cells", {}, view.Zoom < MaxJacobianZoom - 1e-6, false, ui::ButtonSize::PANEL, "Maximum zoom reached"))
            {
                Json params = Json::object();
                params["zoom"] = std::clamp(view.Zoom * 1.25, MinJacobianZoom, MaxJacobianZoom);
                context.Run("jacobian.set_view", std::move(params));
            }
            const bool canFit = hasSnapshot && !mVisibleRows.empty() && !mVisibleCols.empty();
            if(ui::iconButton(context, "jacobian/zoom_fit", ui::Icon::FIT, "Fit matrix", "Fit visible matrix into canvas", {}, canFit, false, ui::ButtonSize::PANEL, "No visible cells to fit"))
            {
                const float baseW = heterogeneous ? BaseCellWidthVector : BaseCellWidth;
                const float availW = std::max(ImGui::GetContentRegionAvail().x, 120.0f);
                const float availH = std::max(ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeight() * 3.0f, 100.0f);
                const float leftW = std::clamp(LeftHeaderWidth * scale, MinLeftHeaderWidth * scale, availW * 0.35f);
                const float topH = heterogeneous ? std::round(QuantityHeaderHeight * scale) : std::round((BodyTierHeight + DofTierHeight) * scale);
                const float gridW = std::max(availW - leftW - sizes.Space2, 40.0f);
                const float gridH = std::max(availH - topH - sizes.Space2, 40.0f);
                const double zx = static_cast<double>(gridW) / (static_cast<double>(mVisibleCols.size()) * baseW * scale);
                const double zy = static_cast<double>(gridH) / (static_cast<double>(mVisibleRows.size()) * BaseCellHeight * scale);
                const double fitZoom = std::clamp(std::min(zx, zy), MinJacobianZoom, MaxJacobianZoom);
                mScrollX = 0.0f;
                mScrollY = 0.0f;
                Json params = Json::object();
                params["zoom"] = fitZoom;
                context.Run("jacobian.set_view", std::move(params));
            }

            ui::toolbarSeparator(context);

            bool hideGround = view.HideGround;
            if(ui::toggleChip(context, "jacobian/hide_ground", "Hide ground", hideGround))
            {
                Json params = Json::object();
                params["hide_ground"] = hideGround;
                context.Run("jacobian.set_view", std::move(params));
            }
            bool hideZeroRows = view.HideZeroRows;
            if(ui::toggleChip(context, "jacobian/hide_zero_rows", "Active only", hideZeroRows))
            {
                Json params = Json::object();
                params["hide_zero_rows"] = hideZeroRows;
                context.Run("jacobian.set_view", std::move(params));
            }

            ui::toolbarSeparator(context);

            ui::searchField(context, "jacobian/filter", mFilter, "Filter...", 104.0f);

            ui::toolbarSeparator(context);

            const bool canPin = hasSnapshot && snapshot.FromRecording && !view.SelectedCells.empty();
            if(ui::iconButton(context, "jacobian/pin_plot", ui::Icon::PANEL_PLOT, "Pin to Plot", "Pin selected cells to Plot 1", {}, canPin, false, ui::ButtonSize::PANEL, "Select cells with simulation results to pin"))
            {
                pinSelectedCellsToPlot1(context, *snapshot.Model, view.SelectedCells);
            }
            if(ui::iconButton(context, "jacobian/clear_cells", ui::Icon::CLEAR, "Clear cells", "Clear selected matrix cells", {}, !view.SelectedCells.empty(), false, ui::ButtonSize::PANEL, "No cells selected"))
            {
                Json params = Json::object();
                params["clear_selection"] = true;
                params["show_plot"] = false;
                context.Run("jacobian.set_view", std::move(params));
            }
            if(ui::iconButton(context, "jacobian/export_csv", ui::Icon::CSV, "Export CSV", "Export active matrix to CSV", {}, hasSnapshot, false, ui::ButtonSize::PANEL, "No matrix available"))
            {
                mOpenCsvPopup = true;
            }
        }
        ui::endToolbar(context);

        // Inline CSV export popup.
        if(mOpenCsvPopup)
        {
            ImGui::OpenPopup("##jacobian_csv_popup");
            mOpenCsvPopup = false;
        }
        if(ImGui::BeginPopup("##jacobian_csv_popup"))
        {
            ui::closePopupOnEscape();
            ImGui::Text("Export %s CSV", std::string(getSimMatrixKindTitle(activeKind)).c_str());
            std::string committed;
            if(context.TextField("jacobian/csv_path", "##csv_path", mCsvPath, committed, 180.0f * scale))
            {
                mCsvPath = committed;
            }
            const char* live = context.GetLiveText("jacobian/csv_path");
            const std::string pathVal = live != nullptr ? std::string(live) : mCsvPath;
            ui::sameRow(context);
            if(ui::button(context, "jacobian/csv_write", "Write", ui::Icon::CSV, !pathVal.empty(), true))
            {
                Json params = Json::object();
                params["matrix"] = std::string(getSimMatrixKindName(activeKind));
                params["path"] = pathVal.ends_with(".csv") ? pathVal : (pathVal + ".csv");
                params["hide_ground"] = view.HideGround;
                context.Run("jacobian.export_csv", std::move(params));
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndPopup();
        }

        ImGui::Separator();

        if(!hasSnapshot || snapshot.Model == nullptr)
        {
            const std::string msg = snapshotError.empty() ? "No computational matrices available for this scene." : snapshotError;
            ui::emptyState(context, "jacobian/empty", ui::Icon::GRID, msg);
            ImGui::End();
            return;
        }

        const SimJacobianModel& model = *snapshot.Model;
        const auto& rowMeta = model.GetMatrixRows(activeKind);
        const auto& colMeta = model.GetMatrixCols(activeKind);
        const uint32_t fullCols = static_cast<uint32_t>(colMeta.size());

        // --- Context-Aware Diagnostics Chip Bar (wraps cleanly at narrow widths) ---
        {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "%u x %u%s", metrics.Rows, metrics.Cols, view.HideGround ? " free" : "");
            ui::statusChip(context, "jacobian/status/dims", ui::ChipKind::NEUTRAL, ui::Icon::GRID, buf, buf, matrixKindFormulaTooltip(activeKind));

            const auto drawNnzChip = [&]()
            {
                ui::sameRow(context);
                const uint64_t totalCells = static_cast<uint64_t>(metrics.Rows) * metrics.Cols;
                const double density = totalCells > 0 ? (100.0 * static_cast<double>(metrics.NonZeros) / static_cast<double>(totalCells)) : 0.0;
                std::snprintf(buf, sizeof(buf), "%u nnz (%.1f%%)", metrics.NonZeros, density);
                ui::statusChip(context, "jacobian/status/nnz", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Active non-zero entries");
            };

            const auto drawCondChip = [&](const char* prefix)
            {
                ui::sameRow(context);
                if(metrics.SvdComputed)
                {
                    ui::ChipKind condKind = ui::ChipKind::OK;
                    if(!std::isfinite(metrics.ConditionNumber) || metrics.ConditionNumber >= 1e6)
                    {
                        condKind = ui::ChipKind::ERROR;
                    }
                    else if(metrics.ConditionNumber >= 1e3)
                    {
                        condKind = ui::ChipKind::WARNING;
                    }
                    if(!std::isfinite(metrics.ConditionNumber))
                    {
                        std::snprintf(buf, sizeof(buf), "Singular");
                    }
                    else
                    {
                        std::snprintf(buf, sizeof(buf), "%s %.3g", prefix, metrics.ConditionNumber);
                    }
                    char condTip[128];
                    std::snprintf(condTip, sizeof(condTip), "sigma_max = %.4g, sigma_min = %.4g", metrics.MaxSingularValue, metrics.MinSingularValue);
                    ui::statusChip(context, "jacobian/status/cond", condKind, condKind == ui::ChipKind::ERROR ? ui::Icon::ERROR : ui::Icon::NONE, buf, buf, condTip);
                }
                else
                {
                    ui::statusChip(context, "jacobian/status/cond", ui::ChipKind::NEUTRAL, ui::Icon::NONE, "cond -", "cond -", "SVD skipped above 128 x 128");
                }
            };

            switch(activeKind)
            {
            case SimMatrixKind::JACOBIAN:
            {
                ui::sameRow(context);
                if(metrics.SvdComputed)
                {
                    const bool redundant = metrics.RedundantConstraints > 0;
                    if(redundant)
                    {
                        std::snprintf(buf, sizeof(buf), "Rank %u · %u redundant", metrics.Rank, metrics.RedundantConstraints);
                    }
                    else
                    {
                        std::snprintf(buf, sizeof(buf), "Rank %u · Full", metrics.Rank);
                    }
                    ui::statusChip(context, "jacobian/status/rank", redundant ? ui::ChipKind::WARNING : ui::ChipKind::OK, redundant ? ui::Icon::WARNING : ui::Icon::OK, buf, buf, "Numerical rank from one-sided Jacobi SVD");
                }
                else
                {
                    ui::statusChip(context, "jacobian/status/rank", ui::ChipKind::NEUTRAL, ui::Icon::INFO, "Rank -", "Rank -", "SVD skipped above 128 x 128");
                }

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "DOF %u", metrics.DegreesOfFreedom);
                ui::statusChip(context, "jacobian/status/dof", ui::ChipKind::NEUTRAL, ui::Icon::DEGREES_OF_FREEDOM, buf, buf, "Instantaneous degrees of freedom (cols - rank)");

                drawCondChip("cond");
                drawNnzChip();
                break;
            }
            case SimMatrixKind::MASS:
            {
                ui::sameRow(context);
                if(metrics.PositiveDefinite)
                {
                    std::snprintf(buf, sizeof(buf), "SPD · Rank %u", metrics.Rank);
                    ui::statusChip(context, "jacobian/status/rank", ui::ChipKind::OK, ui::Icon::OK, buf, buf, "Mass matrix is symmetric positive definite");
                }
                else
                {
                    std::snprintf(buf, sizeof(buf), "Rank %u · Not SPD", metrics.Rank);
                    ui::statusChip(context, "jacobian/status/rank", ui::ChipKind::ERROR, ui::Icon::ERROR, buf, buf, "One or more diagonal mass/inertia entries are zero or negative");
                }
                drawCondChip("cond(M)");

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "tr %.3g", metrics.Trace);
                ui::statusChip(context, "jacobian/status/trace", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Trace of evaluated diagonal mass/inertia matrix");

                drawNnzChip();
                break;
            }
            case SimMatrixKind::AUGMENTED:
            {
                ui::sameRow(context);
                if(metrics.SvdComputed)
                {
                    const bool fullRank = metrics.Rank == std::min(metrics.Rows, metrics.Cols);
                    std::snprintf(buf, sizeof(buf), "Rank %u · %s", metrics.Rank, fullRank ? "Full" : "Deficient");
                    ui::statusChip(context, "jacobian/status/rank", fullRank ? ui::ChipKind::OK : ui::ChipKind::WARNING, fullRank ? ui::Icon::OK : ui::Icon::WARNING, buf, buf, "Numerical rank of augmented KKT matrix A");
                }
                else
                {
                    ui::statusChip(context, "jacobian/status/rank", ui::ChipKind::NEUTRAL, ui::Icon::INFO, "Rank -", "Rank -", "SVD skipped above 128 x 128");
                }
                drawCondChip("cond(A)");
                drawNnzChip();
                break;
            }
            case SimMatrixKind::FORCES:
            {
                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||Qe|| %.3g", metrics.NormQe);
                ui::statusChip(context, "jacobian/status/norm_qe", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of applied generalized forces Qe");

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||Qc|| %.3g", metrics.NormQc);
                ui::statusChip(context, "jacobian/status/norm_qc", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of constraint generalized forces Qc");

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||Qnet|| %.3g", metrics.NormQnet);
                ui::statusChip(context, "jacobian/status/norm_qnet", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of net generalized forces Qe + Qc");

                drawNnzChip();
                break;
            }
            case SimMatrixKind::CONSTRAINT_RHS:
            {
                ui::sameRow(context);
                const ui::ChipKind posKind = metrics.MaxPosError >= 1e-3 ? ui::ChipKind::ERROR : (metrics.MaxPosError >= 1e-6 ? ui::ChipKind::WARNING : ui::ChipKind::OK);
                std::snprintf(buf, sizeof(buf), "||C||inf %.2g", metrics.MaxPosError);
                ui::statusChip(context, "jacobian/status/pos_err", posKind, posKind == ui::ChipKind::OK ? ui::Icon::OK : (posKind == ui::ChipKind::WARNING ? ui::Icon::WARNING : ui::Icon::ERROR), buf, buf, "Max position constraint violation ||C||_inf");

                ui::sameRow(context);
                const ui::ChipKind velKind = metrics.MaxVelError >= 1e-2 ? ui::ChipKind::ERROR : (metrics.MaxVelError >= 1e-5 ? ui::ChipKind::WARNING : ui::ChipKind::OK);
                std::snprintf(buf, sizeof(buf), "||Cd||inf %.2g", metrics.MaxVelError);
                ui::statusChip(context, "jacobian/status/vel_err", velKind, ui::Icon::NONE, buf, buf, "Max velocity constraint violation ||Cq*qd + Ct||_inf");

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||Qd_stab|| %.3g", metrics.NormQdStab);
                ui::statusChip(context, "jacobian/status/qd_stab", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of stabilized acceleration RHS");

                ui::sameRow(context);
                if(metrics.Kinematic)
                {
                    ui::statusChip(context, "jacobian/status/stab", ui::ChipKind::NEUTRAL, ui::Icon::INFO, "Kinematic (no stab)", "Kinematic (no stab)", "Kinematic analysis solves Cq*qdd = gamma without Baumgarte terms");
                }
                else if(metrics.StabilizationEnabled)
                {
                    std::snprintf(buf, sizeof(buf), "Stab a=%.3g b=%.3g", metrics.StabilizationAlpha, metrics.StabilizationBeta);
                    ui::statusChip(context, "jacobian/status/stab", ui::ChipKind::NEUTRAL, ui::Icon::INFO, buf, buf, "Baumgarte stabilization gains alpha and beta");
                }
                else
                {
                    ui::statusChip(context, "jacobian/status/stab", ui::ChipKind::NEUTRAL, ui::Icon::INFO, "Stab off", "Stab off", "Baumgarte stabilization is disabled");
                }
                break;
            }
            case SimMatrixKind::SYSTEM_RHS:
            {
                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||b|| %.3g", metrics.NormRhs);
                ui::statusChip(context, "jacobian/status/norm_rhs", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of RHS vector b = [Qe; Qd_stab]");

                ui::sameRow(context);
                std::snprintf(buf, sizeof(buf), "||x|| %.3g", metrics.NormSol);
                ui::statusChip(context, "jacobian/status/norm_sol", ui::ChipKind::NEUTRAL, ui::Icon::NONE, buf, buf, "Euclidean 2-norm of solution vector x = [qdd; lambda]");

                ui::sameRow(context);
                const ui::ChipKind resKind = metrics.MaxSolveResidual >= 1e-4 ? ui::ChipKind::ERROR : (metrics.MaxSolveResidual >= 1e-7 ? ui::ChipKind::WARNING : ui::ChipKind::OK);
                std::snprintf(buf, sizeof(buf), "||Ax-b||inf %.2g", metrics.MaxSolveResidual);
                ui::statusChip(context, "jacobian/status/res", resKind, resKind == ui::ChipKind::OK ? ui::Icon::OK : (resKind == ui::ChipKind::WARNING ? ui::Icon::WARNING : ui::Icon::ERROR), buf, buf, "Infinity-norm of linear solve residual A*x - b");

                drawNnzChip();
                break;
            }
            }

            ui::sameRow(context);
            if(snapshot.FromRecording)
            {
                std::snprintf(buf, sizeof(buf), "t = %.3f s (%u/%u)", snapshot.Time, snapshot.Sample, cache.GetSampleCount());
                ui::statusChip(context, "jacobian/status/time", ui::ChipKind::RUN, ui::Icon::TIME, buf, buf, "Active recorded sample");
            }
            else
            {
                ui::statusChip(context, "jacobian/status/time", ui::ChipKind::NEUTRAL, ui::Icon::TIME, "Initial pose (t = 0)", "Initial pose (t = 0)", "Evaluated at scene initial poses");
            }
        }

        // --- Interactive Matrix Canvas ---
        const float footerHeight = ImGui::GetTextLineHeight() + sizes.Space2;
        const float canvasHeight = std::max(ImGui::GetContentRegionAvail().y - footerHeight, 80.0f);
        bool hoveredValid = false;
        uint32_t hoveredRow = 0;
        uint32_t hoveredCol = 0;

        ImGui::PushStyleColor(ImGuiCol_ChildBg, colors.BgCanvas);
        ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        if(ImGui::BeginChild("##jacobian_canvas", ImVec2(-1.0f, canvasHeight), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse))
        {
            const ImVec2 canvasMin = ImGui::GetCursorScreenPos();
            const ImVec2 canvasSize = ImGui::GetContentRegionAvail();
            const ImVec2 canvasMax(canvasMin.x + std::max(canvasSize.x, 1.0f), canvasMin.y + std::max(canvasSize.y, 1.0f));
            context.ItemRect("jacobian/canvas", canvasMin, canvasMax, true, true);

            if(mVisibleRows.empty() || mVisibleCols.empty())
            {
                ui::emptyState(context, "jacobian/empty_filtered", ui::Icon::FILTER, "No matrix entries match the current filter.");
            }
            else
            {
                ImGui::InvisibleButton("##jacobian_canvas_hit", ImVec2(std::max(canvasSize.x, 1.0f), std::max(canvasSize.y, 1.0f)),
                                       ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
                const bool canvasHovered = ImGui::IsItemHovered();
                const ImVec2 mouse = ImGui::GetIO().MousePos;
                const bool ctrlHeld = ImGui::GetIO().KeyCtrl;
                const bool shiftHeld = ImGui::GetIO().KeyShift;

                const float leftW = std::clamp(LeftHeaderWidth * scale, MinLeftHeaderWidth * scale, std::max(canvasSize.x * 0.35f, 48.0f));
                const float bodyTierH = std::round(BodyTierHeight * scale);
                const float dofTierH = std::round(DofTierHeight * scale);
                const float topH = heterogeneous ? std::round(QuantityHeaderHeight * scale) : (bodyTierH + dofTierH);
                const ImVec2 gridMin(canvasMin.x + leftW, canvasMin.y + topH);
                const float gridViewW = std::max(canvasMax.x - gridMin.x, 1.0f);
                const float gridViewH = std::max(canvasMax.y - gridMin.y, 1.0f);

                const float baseW = heterogeneous ? BaseCellWidthVector : BaseCellWidth;
                const float cellW = std::max(std::round(baseW * scale * static_cast<float>(view.Zoom)), MinCellPixels);
                const float cellH = std::max(std::round(BaseCellHeight * scale * static_cast<float>(view.Zoom)), MinCellPixels);
                const uint32_t nVisRows = static_cast<uint32_t>(mVisibleRows.size());
                const uint32_t nVisCols = static_cast<uint32_t>(mVisibleCols.size());
                const float totalGridW = static_cast<float>(nVisCols) * cellW;
                const float totalGridH = static_cast<float>(nVisRows) * cellH;
                const float maxScrollX = std::max(0.0f, totalGridW - gridViewW);
                const float maxScrollY = std::max(0.0f, totalGridH - gridViewH);

                // Minimap geometry (shown when matrix overflows canvas by > 1.5x).
                const bool showMinimap = (totalGridW > gridViewW * 1.5f || totalGridH > gridViewH * 1.5f) && gridViewW >= 180.0f && gridViewH >= 120.0f;
                const float mmPad = sizes.Space2;
                const float mmW = std::min(120.0f * scale, gridViewW * 0.25f);
                const float mmH = std::min(80.0f * scale, gridViewH * 0.25f);
                const ImVec2 mmMin(canvasMax.x - mmW - mmPad, canvasMax.y - mmH - mmPad);
                const ImVec2 mmMax(canvasMax.x - mmPad, canvasMax.y - mmPad);
                const bool mouseInMinimap = showMinimap && mouse.x >= mmMin.x && mouse.x <= mmMax.x && mouse.y >= mmMin.y && mouse.y <= mmMax.y;

                // Handle minimap click/drag.
                if(canvasHovered && mouseInMinimap && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                {
                    mDraggingMinimap = true;
                }
                if(!ImGui::IsMouseDown(ImGuiMouseButton_Left))
                {
                    mDraggingMinimap = false;
                }
                if(mDraggingMinimap && showMinimap)
                {
                    const float nx = std::clamp((mouse.x - mmMin.x) / std::max(mmW, 1.0f), 0.0f, 1.0f);
                    const float ny = std::clamp((mouse.y - mmMin.y) / std::max(mmH, 1.0f), 0.0f, 1.0f);
                    mScrollX = std::clamp(nx * totalGridW - 0.5f * gridViewW, 0.0f, maxScrollX);
                    mScrollY = std::clamp(ny * totalGridH - 0.5f * gridViewH, 0.0f, maxScrollY);
                }

                // Handle middle-mouse panning.
                if(canvasHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Middle))
                {
                    mPanning = true;
                    mPanStartMouse = mouse;
                    mPanStartScrollX = mScrollX;
                    mPanStartScrollY = mScrollY;
                }
                if(!ImGui::IsMouseDown(ImGuiMouseButton_Middle))
                {
                    mPanning = false;
                }
                if(mPanning)
                {
                    mScrollX = mPanStartScrollX - (mouse.x - mPanStartMouse.x);
                    mScrollY = mPanStartScrollY - (mouse.y - mPanStartMouse.y);
                }

                // Handle scroll and Ctrl+wheel zoom anchored on mouse position.
                if(canvasHovered)
                {
                    const float wheel = ImGui::GetIO().MouseWheel;
                    const float wheelH = ImGui::GetIO().MouseWheelH;
                    if(wheel != 0.0f && ctrlHeld)
                    {
                        const double factor = wheel > 0.0f ? 1.15 : (1.0 / 1.15);
                        const double nextZoom = std::clamp(view.Zoom * factor, MinJacobianZoom, MaxJacobianZoom);
                        if(std::fabs(nextZoom - view.Zoom) > 1e-6)
                        {
                            const float relX = std::clamp(mouse.x - gridMin.x, 0.0f, gridViewW);
                            const float relY = std::clamp(mouse.y - gridMin.y, 0.0f, gridViewH);
                            const float ratio = static_cast<float>(nextZoom / view.Zoom);
                            mScrollX = (mScrollX + relX) * ratio - relX;
                            mScrollY = (mScrollY + relY) * ratio - relY;
                            Json params = Json::object();
                            params["zoom"] = nextZoom;
                            context.Run("jacobian.set_view", std::move(params));
                        }
                    }
                    else
                    {
                        if(wheel != 0.0f)
                        {
                            if(shiftHeld)
                            {
                                mScrollX -= wheel * cellW * 2.0f;
                            }
                            else
                            {
                                mScrollY -= wheel * cellH * 3.0f;
                            }
                        }
                        if(wheelH != 0.0f)
                        {
                            mScrollX -= wheelH * cellW * 2.0f;
                        }
                    }
                }

                mScrollX = std::clamp(mScrollX, 0.0f, maxScrollX);
                mScrollY = std::clamp(mScrollY, 0.0f, maxScrollY);

                const uint32_t vRow0 = static_cast<uint32_t>(std::floor(mScrollY / cellH));
                const uint32_t vRow1 = std::min<uint32_t>(nVisRows, static_cast<uint32_t>(std::ceil((mScrollY + gridViewH) / cellH)) + 1);
                const uint32_t vCol0 = static_cast<uint32_t>(std::floor(mScrollX / cellW));
                const uint32_t vCol1 = std::min<uint32_t>(nVisCols, static_cast<uint32_t>(std::ceil((mScrollX + gridViewW) / cellW)) + 1);

                // Hover detection inside the cell grid.
                uint32_t hoverVisR = 0;
                uint32_t hoverVisC = 0;
                if(canvasHovered && !mouseInMinimap && mouse.x >= gridMin.x && mouse.x < canvasMax.x && mouse.y >= gridMin.y && mouse.y < canvasMax.y)
                {
                    const float gx = mouse.x - gridMin.x + mScrollX;
                    const float gy = mouse.y - gridMin.y + mScrollY;
                    if(gx >= 0.0f && gy >= 0.0f)
                    {
                        const uint32_t vc = static_cast<uint32_t>(gx / cellW);
                        const uint32_t vr = static_cast<uint32_t>(gy / cellH);
                        if(vr < nVisRows && vc < nVisCols)
                        {
                            hoveredValid = true;
                            hoverVisR = vr;
                            hoverVisC = vc;
                            hoveredRow = mVisibleRows[vr];
                            hoveredCol = mVisibleCols[vc];
                        }
                    }
                }

                // Handle cell left-click and right-click.
                if(hoveredValid && !mDraggingMinimap && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                {
                    if(shiftHeld && mHasAnchor && mAnchorCell.Matrix == activeKind)
                    {
                        uint32_t aVisR = hoverVisR;
                        uint32_t aVisC = hoverVisC;
                        for(uint32_t vr = 0; vr < nVisRows; ++vr)
                        {
                            if(mVisibleRows[vr] == mAnchorCell.Row)
                            {
                                aVisR = vr;
                                break;
                            }
                        }
                        for(uint32_t vc = 0; vc < nVisCols; ++vc)
                        {
                            if(mVisibleCols[vc] == mAnchorCell.Col)
                            {
                                aVisC = vc;
                                break;
                            }
                        }
                        const uint32_t rMin = std::min(aVisR, hoverVisR);
                        const uint32_t rMax = std::max(aVisR, hoverVisR);
                        const uint32_t cMin = std::min(aVisC, hoverVisC);
                        const uint32_t cMax = std::max(aVisC, hoverVisC);
                        std::vector<JacobianCell> structuralCells;
                        std::vector<JacobianCell> otherCells;
                        for(uint32_t vr = rMin; vr <= rMax; ++vr)
                        {
                            for(uint32_t vc = cMin; vc <= cMax; ++vc)
                            {
                                const uint32_t gr = mVisibleRows[vr];
                                const uint32_t gc = mVisibleCols[vc];
                                if(model.IsMatrixStructural(activeKind, gr, gc))
                                {
                                    structuralCells.push_back({activeKind, gr, gc});
                                }
                                else
                                {
                                    otherCells.push_back({activeKind, gr, gc});
                                }
                            }
                        }
                        std::vector<JacobianCell> next;
                        for(const JacobianCell& c : structuralCells)
                        {
                            if(next.size() >= MaxJacobianSelectedCells)
                            {
                                break;
                            }
                            next.push_back(c);
                        }
                        for(const JacobianCell& c : otherCells)
                        {
                            if(next.size() >= MaxJacobianSelectedCells)
                            {
                                break;
                            }
                            next.push_back(c);
                        }
                        Json params = Json::object();
                        params["selected_cells"] = cellsToJson(next);
                        params["show_plot"] = !next.empty();
                        params["focus_plot"] = !next.empty();
                        context.Run("jacobian.set_view", std::move(params));
                    }
                    else if(ctrlHeld)
                    {
                        std::vector<JacobianCell> next = view.SelectedCells;
                        const int32_t existing = findSelectedCellIndex(next, activeKind, hoveredRow, hoveredCol);
                        if(existing >= 0)
                        {
                            next.erase(next.begin() + existing);
                        }
                        else if(next.size() < MaxJacobianSelectedCells)
                        {
                            next.push_back({activeKind, hoveredRow, hoveredCol});
                            mHasAnchor = true;
                            mAnchorCell = {activeKind, hoveredRow, hoveredCol};
                        }
                        Json params = Json::object();
                        params["selected_cells"] = cellsToJson(next);
                        params["show_plot"] = !next.empty();
                        params["focus_plot"] = !next.empty();
                        context.Run("jacobian.set_view", std::move(params));
                    }
                    else
                    {
                        mHasAnchor = true;
                        mAnchorCell = {activeKind, hoveredRow, hoveredCol};
                        Json params = Json::object();
                        params["selected_cells"] = cellsToJson({{activeKind, hoveredRow, hoveredCol}});
                        params["show_plot"] = true;
                        params["focus_plot"] = true;
                        context.Run("jacobian.set_view", std::move(params));
                    }
                }
                if(hoveredValid && !mDraggingMinimap && ImGui::IsMouseClicked(ImGuiMouseButton_Right))
                {
                    mHasContextCell = true;
                    mContextCell = {activeKind, hoveredRow, hoveredCol};
                    ImGui::OpenPopup("##jacobian_cell_menu");
                }

                ImDrawList* draw = ImGui::GetWindowDrawList();
                ImFont* monoFont = mse::getMonospaceFont();
                ImFont* headingFont = ui::getHeadingFont();
                const bool showCellText = cellW >= MinTextCellWidth * scale && cellH >= MinTextCellHeight * scale;
                const uint32_t splitRow = model.GetMatrixBlockSplitRow(activeKind);
                const uint32_t splitCol = model.GetMatrixBlockSplitCol(activeKind);

                // 1. Draw visible matrix cells (clipped to grid viewport).
                draw->PushClipRect(gridMin, canvasMax, true);
                uint32_t recordedCells = 0;
                for(uint32_t vr = vRow0; vr < vRow1; ++vr)
                {
                    const uint32_t gr = mVisibleRows[vr];
                    const SimMatrixAxisEntry& rowInfo = rowMeta[gr];
                    const bool rowSelected = !rowInfo.EntityId.IsNil() && mSelectedEntities.find(rowInfo.EntityId) != mSelectedEntities.end();
                    const float y0 = gridMin.y + static_cast<float>(vr) * cellH - mScrollY;
                    const float y1 = y0 + cellH;

                    for(uint32_t vc = vCol0; vc < vCol1; ++vc)
                    {
                        const uint32_t gc = mVisibleCols[vc];
                        const SimMatrixAxisEntry& colInfo = colMeta[gc];
                        const bool colSelected = !colInfo.EntityId.IsNil() && mSelectedEntities.find(colInfo.EntityId) != mSelectedEntities.end();
                        const float x0 = gridMin.x + static_cast<float>(vc) * cellW - mScrollX;
                        const float x1 = x0 + cellW;

                        const uint64_t idx = static_cast<uint64_t>(gr) * fullCols + gc;
                        const double val = snapshot.Values[idx];
                        const double delta = snapshot.HasPrevious ? (val - snapshot.PreviousValues[idx]) : 0.0;
                        const bool structural = model.IsMatrixStructural(activeKind, gr, gc);

                        const double refAbs = heterogeneous ? mColMaxAbs[gc] : metrics.MaxAbs;
                        const double refDelta = heterogeneous ? mColMaxDelta[gc] : metrics.MaxDelta;

                        bool highActivity = false;
                        ImU32 fill = computeCellFillColor(colors, view.Mode, structural, val, delta, refAbs, refDelta, highActivity);
                        if(rowSelected || colSelected)
                        {
                            fill = blendColor(fill, colors.AccentSubtle, (rowSelected && colSelected) ? 0.55f : 0.30f);
                        }
                        if(hoveredValid && (vr == hoverVisR || vc == hoverVisC))
                        {
                            fill = blendColor(fill, colors.BgHover, 0.25f);
                        }

                        draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), fill);
                        draw->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), colors.BorderSubtle);

                        if(highActivity)
                        {
                            draw->AddRect(ImVec2(x0 + 1.0f, y0 + 1.0f), ImVec2(x1 - 1.0f, y1 - 1.0f), withAlpha(colors.Accent, 0.70f), 0.0f, 1.0f);
                        }
                        if(rowSelected && colSelected)
                        {
                            draw->AddRect(ImVec2(x0 + 1.0f, y0 + 1.0f), ImVec2(x1 - 1.0f, y1 - 1.0f), colors.Accent, 0.0f, 1.5f);
                        }

                        const int32_t selIdx = findSelectedCellIndex(view.SelectedCells, activeKind, gr, gc);
                        if(selIdx >= 0)
                        {
                            const ImU32 curveColor = colors.Plot[static_cast<uint32_t>(selIdx) % 8];
                            draw->AddRect(ImVec2(x0 + 1.0f, y0 + 1.0f), ImVec2(x1 - 1.0f, y1 - 1.0f), curveColor, 0.0f, 2.0f);
                            const float dotR = std::max(2.5f * scale, 2.0f);
                            if(cellW >= 14.0f && cellH >= 12.0f)
                            {
                                draw->AddCircleFilled(ImVec2(x1 - dotR - 2.0f, y0 + dotR + 2.0f), dotR, curveColor);
                            }
                        }

                        if(hoveredValid && vr == hoverVisR && vc == hoverVisC)
                        {
                            draw->AddRect(ImVec2(x0 + 0.5f, y0 + 0.5f), ImVec2(x1 - 0.5f, y1 - 0.5f), colors.Accent, 0.0f, 1.5f);
                        }

                        if(showCellText && (structural || std::fabs(val) > VisualZeroThreshold))
                        {
                            const std::string text = formatCellValue(val);
                            const ImU32 textColor = (std::fabs(val) <= VisualZeroThreshold) ? colors.TextDisabled : colors.TextPrimary;
                            if(monoFont != nullptr)
                            {
                                ImGui::PushFont(monoFont, 0.0f);
                            }
                            const ImVec2 ts = ImGui::CalcTextSize(text.c_str());
                            const float tx = x0 + std::floor(0.5f * (cellW - ts.x));
                            const float ty = y0 + std::floor(0.5f * (cellH - ts.y));
                            draw->AddText(ImVec2(tx, ty), textColor, text.c_str());
                            if(monoFont != nullptr)
                            {
                                ImGui::PopFont();
                            }
                        }

                        // Record named items: always record selected cells, plus visible non-selected cells up to cap.
                        const float cx0 = std::max(x0, gridMin.x);
                        const float cy0 = std::max(y0, gridMin.y);
                        const float cx1 = std::min(x1, canvasMax.x);
                        const float cy1 = std::min(y1, canvasMax.y);
                        if(cx1 > cx0 && cy1 > cy0)
                        {
                            if(selIdx >= 0 || recordedCells < MaxRecordedCellItems)
                            {
                                if(selIdx < 0)
                                {
                                    ++recordedCells;
                                }
                                context.ItemRect("jacobian/cell/" + std::to_string(gr) + "_" + std::to_string(gc),
                                                 ImVec2(cx0, cy0), ImVec2(cx1, cy1), true, true, formatCellValue(val));
                            }
                        }
                    }
                }

                // Block dividers between distinct entities and prominent KKT block dividers (body vs constraint blocks).
                for(uint32_t vr = std::max<uint32_t>(vRow0, 1); vr < vRow1; ++vr)
                {
                    const uint32_t prevR = mVisibleRows[vr - 1];
                    const uint32_t currR = mVisibleRows[vr];
                    const bool isBlockSplit = splitRow > 0 && prevR < splitRow && currR >= splitRow;
                    if(isBlockSplit || rowMeta[currR].EntityId != rowMeta[prevR].EntityId || rowMeta[currR].IsBody != rowMeta[prevR].IsBody)
                    {
                        const float y = gridMin.y + static_cast<float>(vr) * cellH - mScrollY;
                        const ImU32 lineColor = isBlockSplit ? colors.Accent : colors.BorderStrong;
                        const float thickness = isBlockSplit ? 2.5f : 1.5f;
                        draw->AddLine(ImVec2(gridMin.x, y), ImVec2(std::min(canvasMax.x, gridMin.x + totalGridW - mScrollX), y), lineColor, thickness);
                    }
                }
                for(uint32_t vc = std::max<uint32_t>(vCol0, 1); vc < vCol1; ++vc)
                {
                    const uint32_t prevC = mVisibleCols[vc - 1];
                    const uint32_t currC = mVisibleCols[vc];
                    const bool isBlockSplit = splitCol > 0 && prevC < splitCol && currC >= splitCol;
                    if(isBlockSplit || (!heterogeneous && (colMeta[currC].EntityId != colMeta[prevC].EntityId || colMeta[currC].IsBody != colMeta[prevC].IsBody)))
                    {
                        const float x = gridMin.x + static_cast<float>(vc) * cellW - mScrollX;
                        const ImU32 lineColor = isBlockSplit ? colors.Accent : colors.BorderStrong;
                        const float thickness = isBlockSplit ? 2.5f : 1.5f;
                        draw->AddLine(ImVec2(x, gridMin.y), ImVec2(x, std::min(canvasMax.y, gridMin.y + totalGridH - mScrollY)), lineColor, thickness);
                    }
                }
                draw->PopClipRect();

                // 2. Pinned Left Row Headers.
                draw->PushClipRect(ImVec2(canvasMin.x, gridMin.y), ImVec2(gridMin.x, canvasMax.y), true);
                uint32_t recordedRows = 0;
                for(uint32_t vr = vRow0; vr < vRow1; ++vr)
                {
                    const uint32_t gr = mVisibleRows[vr];
                    const SimMatrixAxisEntry& rowInfo = rowMeta[gr];
                    const bool rowSelected = !rowInfo.EntityId.IsNil() && mSelectedEntities.find(rowInfo.EntityId) != mSelectedEntities.end();
                    const float y0 = gridMin.y + static_cast<float>(vr) * cellH - mScrollY;
                    const float y1 = y0 + cellH;
                    const bool rowHovered = canvasHovered && mouse.x >= canvasMin.x && mouse.x < gridMin.x && mouse.y >= std::max(y0, gridMin.y) && mouse.y < std::min(y1, canvasMax.y);

                    ImU32 bg = rowSelected ? colors.AccentSubtle : (rowHovered ? colors.BgHover : colors.BgRaised);
                    draw->AddRectFilled(ImVec2(canvasMin.x, y0), ImVec2(gridMin.x, y1), bg);
                    draw->AddRectFilled(ImVec2(canvasMin.x, y0), ImVec2(canvasMin.x + std::round(3.0f * scale), y1), axisStripeColor(colors, rowInfo));
                    draw->AddLine(ImVec2(canvasMin.x, y1), ImVec2(gridMin.x, y1), colors.BorderSubtle);

                    if(vr > 0)
                    {
                        const uint32_t prevR = mVisibleRows[vr - 1];
                        const bool isBlockSplit = splitRow > 0 && prevR < splitRow && gr >= splitRow;
                        if(isBlockSplit || rowMeta[prevR].EntityId != rowInfo.EntityId || rowMeta[prevR].IsBody != rowInfo.IsBody)
                        {
                            draw->AddLine(ImVec2(canvasMin.x, y0), ImVec2(gridMin.x, y0), isBlockSplit ? colors.Accent : colors.BorderStrong, isBlockSplit ? 2.5f : 1.5f);
                        }
                    }

                    if(cellH >= 13.0f * scale)
                    {
                        if(monoFont != nullptr)
                        {
                            ImGui::PushFont(monoFont, 0.0f);
                        }
                        const ImVec2 tagSize = ImGui::CalcTextSize(rowInfo.Label.c_str());
                        const float tagX = gridMin.x - tagSize.x - sizes.Space2;
                        const float textY = y0 + std::floor(0.5f * (cellH - tagSize.y));
                        draw->AddText(ImVec2(tagX, textY), colors.TextSecondary, rowInfo.Label.c_str());
                        if(monoFont != nullptr)
                        {
                            ImGui::PopFont();
                        }

                        const bool firstInGroup = (vr == vRow0) || (rowMeta[mVisibleRows[vr - 1]].EntityId != rowInfo.EntityId) || (rowMeta[mVisibleRows[vr - 1]].IsBody != rowInfo.IsBody);
                        if(firstInGroup)
                        {
                            const float nameX = canvasMin.x + sizes.Space2 + std::round(3.0f * scale);
                            const float maxNameW = std::max(tagX - nameX - sizes.Space1, 0.0f);
                            const std::string shownName = truncateTextToWidth(rowInfo.EntityName, maxNameW);
                            if(!shownName.empty())
                            {
                                const ImVec2 ns = ImGui::CalcTextSize(shownName.c_str());
                                draw->AddText(ImVec2(nameX, y0 + std::floor(0.5f * (cellH - ns.y))), rowSelected ? colors.TextAccent : colors.TextPrimary, shownName.c_str());
                            }
                        }
                    }

                    if(rowHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                    {
                        selectEntity(context, mSelectedEntities, rowInfo.EntityId, ctrlHeld);
                    }

                    const float cy0 = std::max(y0, gridMin.y);
                    const float cy1 = std::min(y1, canvasMax.y);
                    if(cy1 > cy0 && recordedRows < MaxRecordedRowItems)
                    {
                        ++recordedRows;
                        context.ItemRect("jacobian/row/" + std::to_string(gr), ImVec2(canvasMin.x, cy0), ImVec2(gridMin.x, cy1), true, true, rowInfo.EntityName + "." + rowInfo.Label);
                    }
                }
                draw->AddLine(ImVec2(gridMin.x - 1.0f, gridMin.y), ImVec2(gridMin.x - 1.0f, canvasMax.y), colors.BorderStrong);
                draw->PopClipRect();

                // 3. Pinned Top Column Headers.
                draw->PushClipRect(ImVec2(gridMin.x, canvasMin.y), ImVec2(canvasMax.x, gridMin.y), true);
                uint32_t recordedCols = 0;
                int32_t hoveredQuantityCol = -1;
                if(heterogeneous)
                {
                    // Single-tier crisp quantity column headers with hover tooltip.
                    for(uint32_t vc = vCol0; vc < vCol1; ++vc)
                    {
                        const uint32_t gc = mVisibleCols[vc];
                        const SimMatrixAxisEntry& colInfo = colMeta[gc];
                        const float x0 = gridMin.x + static_cast<float>(vc) * cellW - mScrollX;
                        const float x1 = x0 + cellW;
                        const float y0 = canvasMin.y;
                        const float y1 = gridMin.y;
                        const bool colHovered = canvasHovered && mouse.x >= std::max(x0, gridMin.x) && mouse.x < std::min(x1, canvasMax.x) && mouse.y >= y0 && mouse.y < y1;
                        if(colHovered)
                        {
                            hoveredQuantityCol = static_cast<int32_t>(gc);
                        }

                        draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), colHovered ? colors.BgHover : colors.BgRaised);
                        draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y0 + std::round(2.5f * scale)), colors.Plot[gc % 8]);
                        draw->AddLine(ImVec2(x1, y0), ImVec2(x1, y1), colors.BorderSubtle);

                        if(headingFont != nullptr)
                        {
                            ImGui::PushFont(headingFont, 0.0f);
                        }
                        const std::string shown = truncateTextToWidth(colInfo.Label, std::max(cellW - sizes.Space1, 0.0f));
                        if(!shown.empty())
                        {
                            const ImVec2 ts = ImGui::CalcTextSize(shown.c_str());
                            const float tx = x0 + std::floor(0.5f * (cellW - ts.x));
                            const float ty = y0 + std::floor(0.5f * (topH - ts.y)) + 1.0f;
                            draw->AddText(ImVec2(tx, ty), colors.TextPrimary, shown.c_str());
                        }
                        if(headingFont != nullptr)
                        {
                            ImGui::PopFont();
                        }

                        const float cx0 = std::max(x0, gridMin.x);
                        const float cx1 = std::min(x1, canvasMax.x);
                        if(cx1 > cx0 && recordedCols < MaxRecordedColItems)
                        {
                            ++recordedCols;
                            context.ItemRect("jacobian/col/" + std::to_string(gc), ImVec2(cx0, y0), ImVec2(cx1, y1), true, true, colInfo.Label);
                        }
                    }
                    draw->AddLine(ImVec2(gridMin.x, gridMin.y - 1.0f), ImVec2(canvasMax.x, gridMin.y - 1.0f), colors.BorderStrong);
                }
                else
                {
                    // Two-tier column headers: entity banners + local DOF tags.
                    {
                        uint32_t vc = vCol0;
                        while(vc < vCol1)
                        {
                            const SimMatrixAxisEntry& firstCol = colMeta[mVisibleCols[vc]];
                            uint32_t spanEnd = vc + 1;
                            while(spanEnd < vCol1)
                            {
                                const SimMatrixAxisEntry& nextCol = colMeta[mVisibleCols[spanEnd]];
                                if(nextCol.IsBody != firstCol.IsBody || nextCol.SourceIndex != firstCol.SourceIndex)
                                {
                                    break;
                                }
                                ++spanEnd;
                            }
                            const float x0 = gridMin.x + static_cast<float>(vc) * cellW - mScrollX;
                            const float x1 = gridMin.x + static_cast<float>(spanEnd) * cellW - mScrollX;
                            const float y0 = canvasMin.y;
                            const float y1 = canvasMin.y + bodyTierH;
                            const bool entitySelected = !firstCol.EntityId.IsNil() && mSelectedEntities.find(firstCol.EntityId) != mSelectedEntities.end();
                            const bool entityHovered = canvasHovered && mouse.x >= std::max(x0, gridMin.x) && mouse.x < std::min(x1, canvasMax.x) && mouse.y >= y0 && mouse.y < y1;

                            const ImU32 bg = entitySelected ? colors.AccentSubtle : (entityHovered ? colors.BgHover : colors.BgRaised);
                            draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), bg);
                            draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y0 + std::round(3.0f * scale)), axisStripeColor(colors, firstCol));

                            const bool isSplitAfter = splitCol > 0 && spanEnd < nVisCols && mVisibleCols[spanEnd - 1] < splitCol && mVisibleCols[spanEnd] >= splitCol;
                            draw->AddLine(ImVec2(x1, y0), ImVec2(x1, gridMin.y), isSplitAfter ? colors.Accent : colors.BorderStrong, isSplitAfter ? 2.5f : 1.5f);

                            if(headingFont != nullptr)
                            {
                                ImGui::PushFont(headingFont, 0.0f);
                            }
                            const float visX0 = std::max(x0, gridMin.x);
                            const float visX1 = std::min(x1, canvasMax.x);
                            const std::string shown = truncateTextToWidth(firstCol.EntityName, std::max(visX1 - visX0 - sizes.Space2, 0.0f));
                            if(!shown.empty())
                            {
                                const ImVec2 ts = ImGui::CalcTextSize(shown.c_str());
                                const float tx = visX0 + std::floor(0.5f * ((visX1 - visX0) - ts.x));
                                const float ty = y0 + std::floor(0.5f * (bodyTierH - ts.y)) + 1.0f;
                                draw->AddText(ImVec2(tx, ty), entitySelected ? colors.TextAccent : colors.TextPrimary, shown.c_str());
                            }
                            if(headingFont != nullptr)
                            {
                                ImGui::PopFont();
                            }

                            if(entityHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                            {
                                selectEntity(context, mSelectedEntities, firstCol.EntityId, ctrlHeld);
                            }
                            vc = spanEnd;
                        }
                    }
                    // Bottom tier: per-column DOF tags.
                    for(uint32_t vc = vCol0; vc < vCol1; ++vc)
                    {
                        const uint32_t gc = mVisibleCols[vc];
                        const SimMatrixAxisEntry& colInfo = colMeta[gc];
                        const bool colSelected = !colInfo.EntityId.IsNil() && mSelectedEntities.find(colInfo.EntityId) != mSelectedEntities.end();
                        const float x0 = gridMin.x + static_cast<float>(vc) * cellW - mScrollX;
                        const float x1 = x0 + cellW;
                        const float y0 = canvasMin.y + bodyTierH;
                        const float y1 = gridMin.y;
                        const bool dofHovered = canvasHovered && mouse.x >= std::max(x0, gridMin.x) && mouse.x < std::min(x1, canvasMax.x) && mouse.y >= y0 && mouse.y < y1;

                        const ImU32 bg = colSelected ? colors.AccentSubtle : (dofHovered ? colors.BgHover : colors.BgPanel);
                        draw->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), bg);
                        draw->AddLine(ImVec2(x1, y0), ImVec2(x1, y1), colors.BorderSubtle);

                        if(cellW >= 18.0f * scale)
                        {
                            if(monoFont != nullptr)
                            {
                                ImGui::PushFont(monoFont, 0.0f);
                            }
                            const ImVec2 ts = ImGui::CalcTextSize(colInfo.Label.c_str());
                            const float tx = x0 + std::floor(0.5f * (cellW - ts.x));
                            const float ty = y0 + std::floor(0.5f * (dofTierH - ts.y));
                            draw->AddText(ImVec2(tx, ty), colors.TextSecondary, colInfo.Label.c_str());
                            if(monoFont != nullptr)
                            {
                                ImGui::PopFont();
                            }
                        }

                        if(dofHovered && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                        {
                            selectEntity(context, mSelectedEntities, colInfo.EntityId, ctrlHeld);
                        }

                        const float cx0 = std::max(x0, gridMin.x);
                        const float cx1 = std::min(x1, canvasMax.x);
                        if(cx1 > cx0 && recordedCols < MaxRecordedColItems)
                        {
                            ++recordedCols;
                            context.ItemRect("jacobian/col/" + std::to_string(gc), ImVec2(cx0, canvasMin.y), ImVec2(cx1, gridMin.y), true, true, colInfo.EntityName + "." + colInfo.Label);
                        }
                    }
                    draw->AddLine(ImVec2(gridMin.x, canvasMin.y + bodyTierH), ImVec2(canvasMax.x, canvasMin.y + bodyTierH), colors.BorderSubtle);
                    draw->AddLine(ImVec2(gridMin.x, gridMin.y - 1.0f), ImVec2(canvasMax.x, gridMin.y - 1.0f), colors.BorderStrong);
                }
                draw->PopClipRect();

                // 4. Top-Left Corner Box showing current matrix short symbol.
                draw->AddRectFilled(canvasMin, gridMin, colors.BgRaised);
                draw->AddRect(canvasMin, gridMin, colors.BorderStrong);
                {
                    if(headingFont != nullptr)
                    {
                        ImGui::PushFont(headingFont, 0.0f);
                    }
                    const std::string cornerText(getSimMatrixKindShortLabel(activeKind));
                    const ImVec2 ts = ImGui::CalcTextSize(cornerText.c_str());
                    draw->AddText(ImVec2(canvasMin.x + std::floor(0.5f * (leftW - ts.x)), canvasMin.y + std::floor(0.5f * (topH - ts.y))), colors.TextSecondary, cornerText.c_str());
                    if(headingFont != nullptr)
                    {
                        ImGui::PopFont();
                    }
                }

                // 5. Minimap Overlay when zoomed/overflowing.
                if(showMinimap)
                {
                    draw->AddRectFilled(mmMin, mmMax, withAlpha(colors.BgPopup, 0.88f), sizes.RadiusSmall);
                    draw->AddRect(mmMin, mmMax, colors.BorderStrong, sizes.RadiusSmall);
                    const uint32_t sampleR = std::min<uint32_t>(nVisRows, 48);
                    const uint32_t sampleC = std::min<uint32_t>(nVisCols, 64);
                    for(uint32_t sr = 0; sr < sampleR; ++sr)
                    {
                        const uint32_t vr = (sr * nVisRows) / sampleR;
                        const uint32_t gr = mVisibleRows[vr];
                        for(uint32_t sc = 0; sc < sampleC; ++sc)
                        {
                            const uint32_t vc = (sc * nVisCols) / sampleC;
                            const uint32_t gc = mVisibleCols[vc];
                            if(model.IsMatrixStructural(activeKind, gr, gc))
                            {
                                const double val = snapshot.Values[static_cast<uint64_t>(gr) * fullCols + gc];
                                const float px0 = mmMin.x + (static_cast<float>(sc) / static_cast<float>(sampleC)) * mmW;
                                const float py0 = mmMin.y + (static_cast<float>(sr) / static_cast<float>(sampleR)) * mmH;
                                const float px1 = mmMin.x + (static_cast<float>(sc + 1) / static_cast<float>(sampleC)) * mmW;
                                const float py1 = mmMin.y + (static_cast<float>(sr + 1) / static_cast<float>(sampleR)) * mmH;
                                const ImU32 dotColor = std::fabs(val) > VisualZeroThreshold ? colors.Plot[0] : colors.BorderStrong;
                                draw->AddRectFilled(ImVec2(px0, py0), ImVec2(std::max(px1, px0 + 1.0f), std::max(py1, py0 + 1.0f)), dotColor);
                            }
                        }
                    }
                    const float vx0 = mmMin.x + (mScrollX / std::max(totalGridW, 1.0f)) * mmW;
                    const float vy0 = mmMin.y + (mScrollY / std::max(totalGridH, 1.0f)) * mmH;
                    const float vx1 = mmMin.x + (std::min(mScrollX + gridViewW, totalGridW) / std::max(totalGridW, 1.0f)) * mmW;
                    const float vy1 = mmMin.y + (std::min(mScrollY + gridViewH, totalGridH) / std::max(totalGridH, 1.0f)) * mmH;
                    draw->AddRect(ImVec2(vx0, vy0), ImVec2(vx1, vy1), colors.Accent, 0.0f, 1.5f);
                }

                // 6. Quantity Header Tooltip or Rich Cell Hover Tooltip.
                if(hoveredQuantityCol >= 0 && !mPanning && !mDraggingMinimap && !ImGui::IsPopupOpen("##jacobian_cell_menu"))
                {
                    const char* tip = quantityColumnTooltip(activeKind, static_cast<uint32_t>(hoveredQuantityCol));
                    if(tip != nullptr && tip[0] != '\0')
                    {
                        ImGui::SetTooltip("%s", tip);
                    }
                }
                else if(hoveredValid && !mPanning && !mDraggingMinimap && !ImGui::IsPopupOpen("##jacobian_cell_menu"))
                {
                    const SimMatrixAxisEntry& rInfo = rowMeta[hoveredRow];
                    const SimMatrixAxisEntry& cInfo = colMeta[hoveredCol];
                    const uint64_t idx = static_cast<uint64_t>(hoveredRow) * fullCols + hoveredCol;
                    const double val = snapshot.Values[idx];
                    const double prev = snapshot.HasPrevious ? snapshot.PreviousValues[idx] : val;
                    const double delta = snapshot.HasPrevious ? (val - prev) : 0.0;

                    ImGui::BeginTooltip();
                    if(cInfo.IsQuantity)
                    {
                        ImGui::Text("%s  |  %s.%s", cInfo.Label.c_str(), rInfo.EntityName.c_str(), rInfo.Label.c_str());
                        const char* desc = quantityColumnTooltip(activeKind, hoveredCol);
                        if(desc != nullptr && desc[0] != '\0')
                        {
                            ImGui::TextDisabled("%s", desc);
                        }
                    }
                    else
                    {
                        ImGui::Text("%s.%s  x  %s.%s", rInfo.EntityName.c_str(), rInfo.Label.c_str(), cInfo.EntityName.c_str(), cInfo.Label.c_str());
                    }
                    ImGui::Separator();
                    const std::string sym(getSimMatrixKindShortLabel(activeKind));
                    ImGui::Text("%s[%u, %u] = %s", sym.c_str(), hoveredRow, hoveredCol, formatExactValue(val).c_str());
                    if(snapshot.HasPrevious)
                    {
                        ImGui::Text("Previous = %s   delta = %s", formatExactValue(prev).c_str(), formatExactValue(delta).c_str());
                        if(snapshot.DeltaTime > 0.0)
                        {
                            ImGui::Text("Rate d/dt = %s", formatExactValue(delta / snapshot.DeltaTime).c_str());
                        }
                    }
                    if(activeKind == SimMatrixKind::JACOBIAN && snapshot.FromRecording)
                    {
                        const std::shared_ptr<SimRecording>& rec = session.GetResults();
                        if(rec != nullptr && snapshot.Sample < rec->GetSampleCount())
                        {
                            const SimFrameLayout& layout = rec->GetLayout();
                            const double residual = rec->GetValue(snapshot.Sample, layout.ConstraintError + hoveredRow);
                            const double lambda = rec->GetValue(snapshot.Sample, layout.Multiplier + hoveredRow);
                            ImGui::Text("Residual C = %s   Multiplier lambda = %s", formatExactValue(residual).c_str(), formatExactValue(lambda).c_str());
                        }
                    }
                    else if(activeKind == SimMatrixKind::CONSTRAINT_RHS)
                    {
                        const uint64_t rowBase = static_cast<uint64_t>(hoveredRow) * 6u;
                        const double gammaVal = snapshot.Values[rowBase + 3u];
                        const double qdStab = snapshot.Values[rowBase + 4u];
                        const double baumgarteTerm = qdStab - gammaVal;
                        ImGui::Text("Baumgarte (Qd_stab - gamma) = %s", formatExactValue(baumgarteTerm).c_str());
                    }
                    else if(activeKind == SimMatrixKind::SYSTEM_RHS)
                    {
                        const uint64_t rowBase = static_cast<uint64_t>(hoveredRow) * 3u;
                        ImGui::Text("RHS = %s   Sol = %s   Res = %s",
                                    formatExactValue(snapshot.Values[rowBase + 0u]).c_str(),
                                    formatExactValue(snapshot.Values[rowBase + 1u]).c_str(),
                                    formatExactValue(snapshot.Values[rowBase + 2u]).c_str());
                    }
                    ImGui::TextDisabled("Click: graph cell  |  Ctrl+click: multi-select  |  Right-click: menu");
                    ImGui::EndTooltip();
                }

                // 7. Right-click Context Menu.
                if(ImGui::BeginPopup("##jacobian_cell_menu"))
                {
                    ui::closePopupOnEscape();
                    if(mHasContextCell && mContextCell.Matrix == activeKind && mContextCell.Row < rowMeta.size() && mContextCell.Col < colMeta.size())
                    {
                        const SimMatrixAxisEntry& rInfo = rowMeta[mContextCell.Row];
                        const SimMatrixAxisEntry& cInfo = colMeta[mContextCell.Col];
                        if(!rInfo.EntityId.IsNil())
                        {
                            if(context.MenuItem("jacobian/menu/select_constraint", ("Select " + rInfo.EntityName).c_str()))
                            {
                                selectEntity(context, mSelectedEntities, rInfo.EntityId, false);
                            }
                        }
                        if(!cInfo.EntityId.IsNil() && cInfo.EntityId != rInfo.EntityId)
                        {
                            if(context.MenuItem("jacobian/menu/select_body", ("Select " + cInfo.EntityName).c_str()))
                            {
                                selectEntity(context, mSelectedEntities, cInfo.EntityId, false);
                            }
                        }
                        if(!rInfo.EntityId.IsNil() || !cInfo.EntityId.IsNil())
                        {
                            ImGui::Separator();
                        }
                        if(context.MenuItem("jacobian/menu/toggle_cell", "Toggle cell graph"))
                        {
                            std::vector<JacobianCell> next = view.SelectedCells;
                            const int32_t existing = findSelectedCellIndex(next, mContextCell.Matrix, mContextCell.Row, mContextCell.Col);
                            if(existing >= 0)
                            {
                                next.erase(next.begin() + existing);
                            }
                            else if(next.size() < MaxJacobianSelectedCells)
                            {
                                next.push_back(mContextCell);
                            }
                            Json params = Json::object();
                            params["selected_cells"] = cellsToJson(next);
                            params["show_plot"] = !next.empty();
                            params["focus_plot"] = !next.empty();
                            context.Run("jacobian.set_view", std::move(params));
                        }
                        if(context.MenuItem("jacobian/menu/pin_plot", "Pin selected to Plot 1", nullptr, false, snapshot.FromRecording && !view.SelectedCells.empty()))
                        {
                            pinSelectedCellsToPlot1(context, model, view.SelectedCells);
                        }
                        if(context.MenuItem("jacobian/menu/clear_cells", "Clear cell selection", nullptr, false, !view.SelectedCells.empty()))
                        {
                            Json params = Json::object();
                            params["clear_selection"] = true;
                            params["show_plot"] = false;
                            context.Run("jacobian.set_view", std::move(params));
                        }
                    }
                    ImGui::EndPopup();
                }
            }
        }
        ImGui::EndChild();
        ImGui::PopStyleVar();
        ImGui::PopStyleColor();

        // --- Compact Footer Strip ---
        std::string footerText;
        if(hoveredValid)
        {
            const double val = snapshot.Values[static_cast<uint64_t>(hoveredRow) * fullCols + hoveredCol];
            footerText = makeMatrixLabel(model, activeKind, hoveredRow, hoveredCol) + " = " + formatExactValue(val);
            if(!view.SelectedCells.empty())
            {
                footerText += "  (" + std::to_string(view.SelectedCells.size()) + " selected)";
            }
        }
        else if(!view.SelectedCells.empty())
        {
            const JacobianCell& primary = view.SelectedCells.front();
            if(primary.Matrix == activeKind && primary.Row < rowMeta.size() && primary.Col < fullCols)
            {
                const double val = snapshot.Values[static_cast<uint64_t>(primary.Row) * fullCols + primary.Col];
                footerText = makeMatrixLabel(model, primary.Matrix, primary.Row, primary.Col) + " = " + formatExactValue(val);
            }
            else if(primary.Row < model.GetMatrixRowCount(primary.Matrix) && primary.Col < model.GetMatrixColCount(primary.Matrix))
            {
                footerText = makeMatrixLabel(model, primary.Matrix, primary.Row, primary.Col);
            }
            if(view.SelectedCells.size() > 1)
            {
                footerText += "  (+" + std::to_string(view.SelectedCells.size() - 1) + " more)";
            }
        }
        else
        {
            footerText = "Click a cell to graph its time history · Ctrl+click for multi-matrix selection · Ctrl+scroll to zoom";
        }
        ui::statusText(context, "jacobian/footer", ui::ChipKind::NEUTRAL, footerText, footerText, std::max(ImGui::GetContentRegionAvail().x, 40.0f));

        ImGui::End();
    }

    void JacobianPlotPanel::Draw(UiContext& context, bool& open, ImGuiID plotDock)
    {
        if(plotDock != 0)
        {
            ImGui::SetNextWindowDockID(plotDock, ImGuiCond_FirstUseEver);
        }
        const bool wantsFocus = context.GetUi().FocusJacobianPlot;
        if(wantsFocus)
        {
            ImGui::SetNextWindowFocus();
        }
        const ImGuiWindowFlags flags = wantsFocus ? ImGuiWindowFlags_None : ImGuiWindowFlags_NoFocusOnAppearing;
        const bool visible = ImGui::Begin("Matrix Signals###jacobian_plot", &open, flags);
        if(wantsFocus)
        {
            ImGuiWindow* win = ImGui::GetCurrentWindow();
            if(win != nullptr && win->DockNode != nullptr)
            {
                win->DockNode->SelectedTabId = win->TabId;
                if(win->DockNode->TabBar != nullptr)
                {
                    win->DockNode->TabBar->NextSelectedTabId = win->TabId;
                }
                context.ClearJacobianPlotFocusRequest();
            }
            else if(plotDock == 0 || visible)
            {
                context.ClearJacobianPlotFocusRequest();
            }
        }
        if(!visible)
        {
            ImGui::End();
            return;
        }
        const ImVec2 winPos = ImGui::GetWindowPos();
        const ImVec2 winSize = ImGui::GetWindowSize();
        context.ItemRect("jacobian_plot", winPos, ImVec2(winPos.x + winSize.x, winPos.y + winSize.y), true, true);

        const EditorSession& session = context.GetSession();
        const JacobianView& view = context.GetUi().Jacobian;
        const ThemeColors& colors = getThemeColors();
        ResultsCache& cache = const_cast<EditorSession&>(session).GetResultsCache();
        const PlaybackState& playback = session.GetPlayback();

        JacobianSnapshot snapshot;
        std::string snapshotError;
        const bool hasSnapshot = cache.GetMatrixSnapshot(view.ActiveMatrix, session.GetScene(), session.GetChangeCount(), std::nullopt, playback.Active, playback.Sample, snapshot, snapshotError);
        if(!hasSnapshot || snapshot.Model == nullptr)
        {
            ui::emptyState(context, "jacobian_plot/empty", ui::Icon::PANEL_PLOT, snapshotError.empty() ? "No matrix data available." : snapshotError);
            ImGui::End();
            return;
        }

        const SimJacobianModel& model = *snapshot.Model;
        std::vector<JacobianCell> activeCells;
        activeCells.reserve(view.SelectedCells.size());
        for(const JacobianCell& cell : view.SelectedCells)
        {
            if(cell.Row < model.GetMatrixRowCount(cell.Matrix) && cell.Col < model.GetMatrixColCount(cell.Matrix))
            {
                activeCells.push_back(cell);
            }
        }

        // Top compact header row.
        char summary[64];
        std::snprintf(summary, sizeof(summary), "%u selected matrix %s", static_cast<uint32_t>(activeCells.size()), activeCells.size() == 1 ? "entry" : "entries");
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(summary);
        ui::sameRow(context);
        if(ui::button(context, "jacobian_plot/pin", "Pin to Plot 1", ui::Icon::PANEL_PLOT, snapshot.FromRecording && !activeCells.empty(), false, "Copy these curves to Plot 1"))
        {
            pinSelectedCellsToPlot1(context, model, activeCells);
        }
        ui::sameRow(context);
        if(ui::button(context, "jacobian_plot/clear", "Clear", ui::Icon::CLEAR, !view.SelectedCells.empty(), false, "Clear selected cells and close"))
        {
            Json params = Json::object();
            params["clear_selection"] = true;
            params["show_plot"] = false;
            context.Run("jacobian.set_view", std::move(params));
        }

        const std::vector<double>* times = (snapshot.FromRecording && cache.GetCatalogue() != nullptr) ? cache.GetSeries("time") : nullptr;
        std::vector<const std::vector<double>*> seriesPtrs(activeCells.size(), nullptr);
        if(snapshot.FromRecording && times != nullptr && !times->empty())
        {
            for(uint32_t k = 0; k < activeCells.size(); ++k)
            {
                seriesPtrs[k] = cache.GetSeries(makeMatrixSignal(activeCells[k].Matrix, activeCells[k].Row, activeCells[k].Col));
            }
        }

        // Color swatch legend showing each cell's label and live value from its own matrix.
        for(uint32_t k = 0; k < activeCells.size(); ++k)
        {
            const JacobianCell& cell = activeCells[k];
            const std::string label = makeMatrixLabel(model, cell.Matrix, cell.Row, cell.Col);
            double curVal = std::numeric_limits<double>::quiet_NaN();
            if(snapshot.FromRecording && seriesPtrs[k] != nullptr && snapshot.Sample < seriesPtrs[k]->size())
            {
                curVal = (*seriesPtrs[k])[snapshot.Sample];
            }
            else if(cell.Matrix == snapshot.Matrix)
            {
                const uint32_t cols = model.GetMatrixColCount(cell.Matrix);
                curVal = snapshot.Values[static_cast<uint64_t>(cell.Row) * cols + cell.Col];
            }
            else
            {
                JacobianSnapshot cellSnap;
                std::string ignored;
                if(cache.GetMatrixSnapshot(cell.Matrix, session.GetScene(), session.GetChangeCount(), std::nullopt, playback.Active, playback.Sample, cellSnap, ignored))
                {
                    const uint32_t cols = model.GetMatrixColCount(cell.Matrix);
                    const uint64_t idx = static_cast<uint64_t>(cell.Row) * cols + cell.Col;
                    if(idx < cellSnap.Values.size())
                    {
                        curVal = cellSnap.Values[idx];
                    }
                }
            }
            const std::string fullText = label + " = " + formatExactValue(curVal);
            if(k > 0)
            {
                const float itemW = ImGui::GetTextLineHeight() + ImGui::GetStyle().ItemSpacing.x + context.TextWidth(fullText);
                context.Row(itemW);
            }
            const ImVec4 swatchColor = ImGui::ColorConvertU32ToFloat4(colors.Plot[k % 8]);
            ImGui::ColorButton(("##jac_swatch" + std::to_string(k)).c_str(), swatchColor, ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker, ImVec2(ImGui::GetTextLineHeight(), ImGui::GetTextLineHeight()));
            ImGui::SameLine();
            ImGui::TextUnformatted(fullText.c_str());
            context.Item("jacobian_plot/curve/" + std::to_string(k), fullText);
        }

        if(!snapshot.FromRecording || times == nullptr || times->empty())
        {
            ui::emptyState(context, "jacobian_plot/empty", ui::Icon::PANEL_PLOT, "Run the simulation to graph these matrix entries over time.");
            ImGui::End();
            return;
        }

        const double from = times->front();
        const double to = times->back() > from ? times->back() : from + 1.0;

        // Dynamic Y-axis label: short matrix symbol if all selected cells share one matrix, else "value".
        std::string yAxisLabel = "value";
        if(!activeCells.empty())
        {
            const SimMatrixKind firstKind = activeCells.front().Matrix;
            bool sameKind = true;
            for(const JacobianCell& cell : activeCells)
            {
                if(cell.Matrix != firstKind)
                {
                    sameKind = false;
                    break;
                }
            }
            if(sameKind)
            {
                yAxisLabel = std::string(getSimMatrixKindShortLabel(firstKind));
            }
        }

        uint32_t drawnPoints = 0;
        const float plotHeight = std::max(ImGui::GetContentRegionAvail().y, MinJacobianPlotHeight);
        if(ImPlot::BeginPlot("##jacobian_plot", ImVec2(-1.0f, plotHeight), ImPlotFlags_NoMenus | ImPlotFlags_NoBoxSelect | ImPlotFlags_NoMouseText | ImPlotFlags_NoLegend))
        {
            uint64_t key = 1469598103934665603ull;
            const auto mix = [&key](uint64_t value)
            {
                key = (key ^ value) * 1099511628211ull;
            };
            mix(cache.GetGeneration());
            mix(reinterpret_cast<uintptr_t>(times));
            mix(times->size());
            for(uint32_t k = 0; k < activeCells.size(); ++k)
            {
                mix(static_cast<uint64_t>(activeCells[k].Matrix));
                mix((static_cast<uint64_t>(activeCells[k].Row) << 32) | activeCells[k].Col);
                mix(reinterpret_cast<uintptr_t>(seriesPtrs[k]));
                mix(seriesPtrs[k] != nullptr ? seriesPtrs[k]->size() : 0);
            }

            const bool fresh = key != mKey;
            if(fresh)
            {
                mLow = 0.0;
                mHigh = 1.0;
                mAny = false;
                for(const std::vector<double>* y : seriesPtrs)
                {
                    if(y == nullptr)
                    {
                        continue;
                    }
                    for(double v : *y)
                    {
                        if(std::isfinite(v))
                        {
                            mLow = mAny ? std::min(mLow, v) : v;
                            mHigh = mAny ? std::max(mHigh, v) : v;
                            mAny = true;
                        }
                    }
                }
            }

            const double margin = mAny && mHigh > mLow ? 0.08 * (mHigh - mLow) : 0.5;
            const double yMin = mLow - margin;
            const double yMax = mHigh + margin;
            ImPlot::SetupAxes("time", yAxisLabel.c_str());
            ImPlot::SetupAxisLimits(ImAxis_X1, from, to, ImPlotCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, yMin, yMax, ImPlotCond_Always);
            ImPlot::SetupFinish();

            const ImVec2 plotPos = ImPlot::GetPlotPos();
            const ImVec2 plotSize = ImPlot::GetPlotSize();
            const uint32_t columns = static_cast<uint32_t>(std::max(plotSize.x, 1.0f));
            if(fresh || columns != mColumns || mCurvesX.size() != activeCells.size())
            {
                mColumns = columns;
                mCurvesX.resize(activeCells.size());
                mCurvesY.resize(activeCells.size());
                for(uint32_t k = 0; k < activeCells.size(); ++k)
                {
                    mCurvesX[k].clear();
                    mCurvesY[k].clear();
                    if(seriesPtrs[k] != nullptr && seriesPtrs[k]->size() == times->size())
                    {
                        decimatePoints(*times, *seriesPtrs[k], from, to, columns, mCurvesX[k], mCurvesY[k]);
                    }
                }
                mKey = key;
            }

            for(uint32_t k = 0; k < activeCells.size(); ++k)
            {
                if(mCurvesX[k].empty())
                {
                    continue;
                }
                ImPlotSpec spec;
                spec.LineColor = ImGui::ColorConvertU32ToFloat4(colors.Plot[k % 8]);
                spec.LineWeight = 1.8f;
                ImGui::PushID(static_cast<int32_t>(k));
                const std::string label = makeMatrixLabel(model, activeCells[k].Matrix, activeCells[k].Row, activeCells[k].Col);
                ImPlot::PlotLine(label.c_str(), mCurvesX[k].data(), mCurvesY[k].data(), static_cast<int32_t>(mCurvesX[k].size()), spec);
                ImGui::PopID();
                drawnPoints += static_cast<uint32_t>(mCurvesX[k].size());
            }

            // Vertical sample cursor line at the active sample's time.
            {
                const double cursorX[2] = {snapshot.Time, snapshot.Time};
                const double cursorY[2] = {yMin, yMax};
                ImPlotSpec cursorSpec;
                cursorSpec.LineColor = ImGui::ColorConvertU32ToFloat4(colors.Accent);
                cursorSpec.LineWeight = 1.25f;
                ImPlot::PlotLine("##cursor", cursorX, cursorY, 2, cursorSpec);
            }

            ImPlot::EndPlot();
            char plotText[64];
            std::snprintf(plotText, sizeof(plotText), "%u curves, %u points drawn", static_cast<uint32_t>(activeCells.size()), drawnPoints);
            context.ItemRect("jacobian_plot/plot", plotPos, ImVec2(plotPos.x + plotSize.x, plotPos.y + plotSize.y), true, true, plotText);
        }
        ImGui::End();
    }
}
