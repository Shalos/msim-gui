#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/uuid.h"
#include "mse/scene/components.h"
#include "mse/scene/scene.h"
#include "mse/sim/recording.h"

namespace mse
{
    // Largest matrix dimension (rows or columns) for which ComputeMetrics computes the SVD. Keeps the per-frame
    // Jacobi sweep bounded to a small fraction of a millisecond in the editor.
    inline constexpr uint32_t MaxJacobianSvdDim = 128;
    // Maximum number of one-sided Jacobi orthogonalization sweeps in ComputeMetrics (typically converges in 6-10).
    inline constexpr uint32_t MaxJacobiSweeps = 30;

    // Computational matrix and vector tables exposed by SimJacobianModel and the Matrices panel.
    enum class SimMatrixKind : uint8_t
    {
        // J x B: constraint Jacobian Cq
        JACOBIAN = 0,
        // B x B: diagonal generalized mass/inertia matrix M
        MASS = 1,
        // (B + J) x (B + J): KKT system matrix A = [[M, Cq^T], [Cq, 0]]
        AUGMENTED = 2,
        // B x 4: [Qe, Qc, Qnet, qdd]
        FORCES = 3,
        // J x 6: [C, -Ct, Cd, gamma, Qd_stab, lambda]
        CONSTRAINT_RHS = 4,
        // (B + J) x 3: [RHS, Sol, Res] where RHS = [Qe; Qd_stab], Sol = [qdd; lambda], Res = A*x - b
        SYSTEM_RHS = 5
    };
    inline constexpr uint32_t SimMatrixKindCount = 6;

    // Canonical names ("jacobian", "mass", "augmented", "forces", "constraint_rhs", "system_rhs"), titles, short
    // corner symbols ("Cq", "M", "A", "Q", "RHS", "b,x"), and whether columns have heterogeneous physical units.
    std::string_view getSimMatrixKindName(SimMatrixKind kind);
    bool parseSimMatrixKind(std::string_view name, SimMatrixKind& kind);
    std::string_view getSimMatrixKindTitle(SimMatrixKind kind);
    std::string_view getSimMatrixKindShortLabel(SimMatrixKind kind);
    bool isSimMatrixHeterogeneous(SimMatrixKind kind);

    // Unified row or column header metadata for any SimMatrixKind.
    struct SimMatrixAxisEntry
    {
        uint32_t Index = 0;
        Uuid EntityId;
        std::string EntityName;
        std::string Label;
        // "ground", "joint", "driver", "body", or "quantity".
        std::string KindTag;
        // Original constraint kind when IsConstraint is true.
        SimConstraintKind ConstraintKind = SimConstraintKind::GROUND;
        bool Ground = false;
        bool IsBody = false;
        bool IsConstraint = false;
        bool IsQuantity = false;
        // Body index (if IsBody), constraint index (if IsConstraint), or quantity column index (if IsQuantity).
        uint32_t SourceIndex = 0;
        uint32_t LocalIndex = 0;
    };

    // Metadata for one row (constraint equation) of the constraint Jacobian Cq.
    struct SimJacobianRow
    {
        uint32_t Row = 0;
        uint32_t ConstraintIndex = 0;
        Uuid EntityId;
        std::string EntityName;
        SimConstraintKind Kind = SimConstraintKind::GROUND;
        JointType Joint = JointType::REVOLUTE;
        DriverCoordinate Coordinate = DriverCoordinate::X;
        uint32_t LocalRow = 0;
        std::string Label;
        uint32_t BodyI = 0;
        uint32_t BodyJ = 0;
        bool Ground = false;
    };

    // Metadata for one column (generalized velocity coordinate) of the constraint Jacobian Cq.
    struct SimJacobianCol
    {
        uint32_t Col = 0;
        uint32_t BodyIndex = 0;
        Uuid EntityId;
        std::string EntityName;
        uint32_t LocalCol = 0;
        std::string Label;
        bool Ground = false;
    };

    // Summary statistics and singular-value diagnostics for an evaluated Jacobian matrix (or its free-body submatrix
    // when hideGround is set).
    struct SimJacobianMetrics
    {
        uint32_t Rows = 0;
        uint32_t Cols = 0;
        uint32_t NonZeros = 0;
        uint32_t StructuralNonZeros = 0;
        double MaxAbs = 0.0;
        double MaxDelta = 0.0;
        uint32_t Rank = 0;
        uint32_t DegreesOfFreedom = 0;
        uint32_t RedundantConstraints = 0;
        double ConditionNumber = 0.0;
        double MinSingularValue = 0.0;
        double MaxSingularValue = 0.0;
        bool SvdComputed = false;
    };

    // Diagnostics for any SimMatrixKind (matrix SVD/eigenvalues on JACOBIAN/MASS/AUGMENTED; O(N) vector norms and
    // residual checks on FORCES/CONSTRAINT_RHS/SYSTEM_RHS).
    struct SimMatrixMetrics
    {
        uint32_t Rows = 0;
        uint32_t Cols = 0;
        uint32_t NonZeros = 0;
        uint32_t StructuralNonZeros = 0;
        double MaxAbs = 0.0;
        double MaxDelta = 0.0;
        uint32_t Rank = 0;
        uint32_t DegreesOfFreedom = 0;
        uint32_t RedundantConstraints = 0;
        double ConditionNumber = 0.0;
        double MinSingularValue = 0.0;
        double MaxSingularValue = 0.0;
        bool SvdComputed = false;
        bool PositiveDefinite = false;
        double Trace = 0.0;
        double NormQe = 0.0;
        double NormQc = 0.0;
        double NormQnet = 0.0;
        double MaxPosError = 0.0;
        double MaxVelError = 0.0;
        double NormGamma = 0.0;
        double NormQdStab = 0.0;
        double NormRhs = 0.0;
        double NormSol = 0.0;
        double MaxSolveResidual = 0.0;
        double StabilizationAlpha = 0.0;
        double StabilizationBeta = 0.0;
        bool Kinematic = false;
        bool StabilizationEnabled = false;
    };

    // Standalone computational matrix evaluator built from a scene's structural model plan. Evaluates msim-core's exact
    // constraint equations (Cq, C, Ct, Qd), mass matrix M, augmented KKT matrix A, generalized forces Q, constraint RHS
    // terms, and system RHS/solution/residual vectors (including overconstrained or rank-deficient models that a dynamic
    // or kinematic solver would refuse to step).
    class SimJacobianModel
    {
        public:
        ~SimJacobianModel();
        SimJacobianModel(const SimJacobianModel&) = delete;
        SimJacobianModel& operator=(const SimJacobianModel&) = delete;

        // Builds an evaluator for `scene` (applying parameter bindings to a copy if present). Validates only
        // structural prerequisites (single ground body, dimension-compatible joint and driver types, non-zero joint
        // axes, finite initial poses); overconstrained and rank-deficient models are accepted. Returns nullptr with
        // the reason in `error` if a prerequisite fails.
        static std::shared_ptr<SimJacobianModel> Create(const Scene& scene, std::string& error);

        ModelDimension GetDimension() const;
        uint32_t GetRowCount() const;
        uint32_t GetColCount() const;
        // Generalized position vector length: 3 * bodies (planar) or 7 * bodies (spatial).
        uint32_t GetPositionSize() const;

        const std::vector<SimJacobianRow>& GetRows() const;
        const std::vector<SimJacobianCol>& GetCols() const;
        // True if entry (row, col) belongs to the constraint's structural sparsity pattern.
        bool IsStructural(uint32_t row, uint32_t col) const;
        // True if `recording` has the same dimension, body list and constraint layout as this model.
        bool MatchesRecording(const SimRecording& recording) const;
        // Generalized positions q at the scene's initial body poses.
        const std::vector<double>& GetInitialPositions() const;

        // Evaluates the full Jacobian matrix Cq at generalized positions `q` (length `qCount == GetPositionSize()`),
        // writing RowCount * ColCount doubles in row-major order to `values`. Returns false if `q` is invalid.
        bool Evaluate(const double* q, uint64_t qCount, std::vector<double>& values) const;
        bool EvaluateInitial(std::vector<double>& values) const;
        bool EvaluateRecordingSample(const SimRecording& recording, uint32_t sample, std::vector<double>& values) const;

        // Evaluates a single entry Cq(row, col) across every sample of `recording`. Structurally zero entries return
        // a zero-filled vector without invoking msim-core; active entries evaluate only the owning constraint.
        bool EvaluateCellSeries(const SimRecording& recording, uint32_t row, uint32_t col, std::vector<double>& out) const;

        // Computes sparsity, magnitude, delta and one-sided Jacobi SVD diagnostics over `values` (optionally excluding
        // ground rows and columns when `hideGround` is true).
        SimJacobianMetrics ComputeMetrics(const std::vector<double>& values, const std::vector<double>* previousValues, bool hideGround) const;

        // --- Unified matrix API across all SimMatrixKind tables ---
        uint32_t GetMatrixRowCount(SimMatrixKind kind) const;
        uint32_t GetMatrixColCount(SimMatrixKind kind) const;
        const std::vector<SimMatrixAxisEntry>& GetMatrixRows(SimMatrixKind kind) const;
        const std::vector<SimMatrixAxisEntry>& GetMatrixCols(SimMatrixKind kind) const;
        bool IsMatrixStructural(SimMatrixKind kind, uint32_t row, uint32_t col) const;
        // Global row/column index where the body block transitions to the constraint block (B for AUGMENTED/SYSTEM_RHS
        // rows and AUGMENTED cols; 0 if there is no block split).
        uint32_t GetMatrixBlockSplitRow(SimMatrixKind kind) const;
        uint32_t GetMatrixBlockSplitCol(SimMatrixKind kind) const;

        // Evaluates `kind` at the scene's initial pose (t = 0) or at a recorded sample in row-major order.
        bool EvaluateMatrixInitial(SimMatrixKind kind, std::vector<double>& values) const;
        bool EvaluateMatrixSample(SimMatrixKind kind, const SimRecording& recording, uint32_t sample, std::vector<double>& values) const;
        // Evaluates a single cell (row, col) of `kind` across every sample of `recording`.
        bool EvaluateMatrixCellSeries(SimMatrixKind kind, const SimRecording& recording, uint32_t row, uint32_t col, std::vector<double>& out) const;
        // Computes kind-appropriate diagnostics (SVD for JACOBIAN/AUGMENTED, O(B) diagonal spectrum for MASS, O(N)
        // vector norms and residual metrics for FORCES/CONSTRAINT_RHS/SYSTEM_RHS).
        SimMatrixMetrics ComputeMatrixMetrics(SimMatrixKind kind, const std::vector<double>& values, const std::vector<double>* previousValues, bool hideGround, const SimRecording* recording = nullptr) const;

        private:
        struct Impl;
        SimJacobianModel();

        std::unique_ptr<Impl> mImpl;
    };
}
