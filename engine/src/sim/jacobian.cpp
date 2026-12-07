#include "jacobian.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <streambuf>
#include <vector>

#include "mse/core/expression.h"
#include "mse/scene/gravity.h"
#include "mse/sim/bindings.h"
#include "mse/sim/forcerun.h"
#include "mse/sim/stateops.h"

#include "msim/2D/IntertialSpaceData2d.h"
#include "msim/2D/constraints/constraints2d.h"
#include "msim/2D/springdamper2d.h"
#include "msim/2D/systemdata2d.h"
#include "msim/3D/IntertialSpaceData.h"
#include "msim/3D/constraints/constraints.h"
#include "msim/3D/springdamper.h"
#include "msim/3D/systemdata.h"

#include "modelplan.h"

namespace mse
{
    namespace
    {
        // Characters kept of what msim-core prints during one call.
        constexpr uint32_t CaptureCapacity = 240;
        // Entries with |Cq(r, c)| above this count as non-zero in metrics (filters floating-point rounding noise such
        // as cos(pi/2) ~ 6e-17 while keeping genuine small entries).
        constexpr double NonZeroThreshold = 1e-15;
        // Singular values at or below this are treated as identically zero for rank and condition number.
        constexpr double ZeroSingularThreshold = 1e-15;
        // Relative rank tolerance multiplier: tol = max(m, n) * RankTolFactor * sigma_max.
        constexpr double RankTolFactor = 1e-10;
        // Relative orthogonality threshold for one-sided Jacobi column rotations.
        constexpr double JacobiOrthoTolerance = 1e-15;

        class CaptureBuffer : public std::streambuf
        {
            public:
            void Reset()
            {
                mSize = 0;
            }

            protected:
            int_type overflow(int_type c) override
            {
                if(!traits_type::eq_int_type(c, traits_type::eof()) && mSize < CaptureCapacity)
                {
                    mText[mSize] = traits_type::to_char_type(c);
                    mSize++;
                }
                return traits_type::not_eof(c);
            }

            std::streamsize xsputn(const char* text, std::streamsize count) override
            {
                for(std::streamsize i = 0; i < count && mSize < CaptureCapacity; ++i)
                {
                    mText[mSize] = text[i];
                    mSize++;
                }
                return count;
            }

            private:
            char mText[CaptureCapacity] = {};
            uint32_t mSize = 0;
        };

        class CoutCapture
        {
            public:
            explicit CoutCapture(CaptureBuffer& buffer)
                : mPrevious(std::cout.rdbuf(&buffer))
            {
            }

            ~CoutCapture()
            {
                std::cout.rdbuf(mPrevious);
            }

            CoutCapture(const CoutCapture&) = delete;
            CoutCapture& operator=(const CoutCapture&) = delete;

            private:
            std::streambuf* mPrevious;
        };

        // Fallback driver callback when a driver expression fails to parse during live editing.
        double dummyDriver(double)
        {
            return 0.0;
        }

        double driverValue(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).Value;
        }

        double driverFirst(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).First;
        }

        double driverSecond(double t, void* context)
        {
            return static_cast<const Expression*>(context)->Evaluate(t).Second;
        }

        const char* constraintKindTag(SimConstraintKind kind)
        {
            switch(kind)
            {
            case SimConstraintKind::GROUND:
                return "ground";
            case SimConstraintKind::JOINT:
                return "joint";
            default:
                return "driver";
            }
        }

        ml::StaticMatrix<2, 1> toPlanar(const Vec3& v)
        {
            return ml::StaticMatrix<2, 1>(v.x, v.y);
        }

        ml::StaticMatrix<3, 1> toSpatial(const Vec3& v)
        {
            return ml::StaticMatrix<3, 1>(v.x, v.y, v.z);
        }

        const char* planarColLabel(uint32_t localCol)
        {
            switch(localCol)
            {
            case 0:
                return "x";
            case 1:
                return "y";
            default:
                return "phi";
            }
        }

        const char* spatialColLabel(uint32_t localCol)
        {
            switch(localCol)
            {
            case 0:
                return "x";
            case 1:
                return "y";
            case 2:
                return "z";
            case 3:
                return "wx'";
            case 4:
                return "wy'";
            default:
                return "wz'";
            }
        }

        const char* driverCoordLabel(DriverCoordinate coord)
        {
            switch(coord)
            {
            case DriverCoordinate::X:
                return "x";
            case DriverCoordinate::Y:
                return "y";
            case DriverCoordinate::Z:
                return "z";
            case DriverCoordinate::PHI:
                return "phi";
            case DriverCoordinate::E1:
                return "e1";
            case DriverCoordinate::E2:
                return "e2";
            default:
                return "e3";
            }
        }

        const char* rowLabelForConstraint(ModelDimension dimension, SimConstraintKind kind, JointType joint, DriverCoordinate coord, uint32_t localRow)
        {
            if(kind == SimConstraintKind::DRIVER)
            {
                return driverCoordLabel(coord);
            }
            if(dimension == ModelDimension::PLANAR)
            {
                if(kind == SimConstraintKind::GROUND || joint == JointType::FIXED)
                {
                    return planarColLabel(localRow);
                }
                if(joint == JointType::REVOLUTE)
                {
                    return localRow == 0 ? "x" : "y";
                }
                // PRISMATIC
                return localRow == 0 ? "trans" : "rot";
            }
            // SPATIAL
            if(kind == SimConstraintKind::GROUND || joint == JointType::FIXED)
            {
                return spatialColLabel(localRow);
            }
            switch(joint)
            {
            case JointType::SPHERICAL:
                return spatialColLabel(localRow);
            case JointType::REVOLUTE:
            {
                static constexpr const char* Labels[5] = {"x", "y", "z", "ax1", "ax2"};
                return Labels[localRow < 5 ? localRow : 4];
            }
            case JointType::CYLINDRICAL:
            {
                static constexpr const char* Labels[4] = {"pos1", "pos2", "ax1", "ax2"};
                return Labels[localRow < 4 ? localRow : 3];
            }
            case JointType::PRISMATIC:
            {
                static constexpr const char* Labels[5] = {"pos1", "pos2", "ax1", "ax2", "rot"};
                return Labels[localRow < 5 ? localRow : 4];
            }
            case JointType::DISTANCE:
                return "dist";
            case JointType::UNIVERSAL:
            {
                static constexpr const char* Labels[4] = {"x", "y", "z", "orth"};
                return Labels[localRow < 4 ? localRow : 3];
            }
            default:
                return spatialColLabel(localRow);
            }
        }

        bool isPlanarJointSupported(JointType type)
        {
            return type == JointType::FIXED || type == JointType::REVOLUTE || type == JointType::PRISMATIC;
        }

        bool isPlanarDriverSupported(DriverCoordinate coord)
        {
            return coord == DriverCoordinate::X || coord == DriverCoordinate::Y || coord == DriverCoordinate::PHI;
        }

        bool isSpatialDriverSupported(DriverCoordinate coord)
        {
            return coord == DriverCoordinate::X || coord == DriverCoordinate::Y || coord == DriverCoordinate::Z
                   || coord == DriverCoordinate::E1 || coord == DriverCoordinate::E2 || coord == DriverCoordinate::E3;
        }

        bool hasNonZeroAxis(const ResolvedPoint& point, bool planar)
        {
            if(planar)
            {
                const double dx = point.P.x - point.Q.x;
                const double dy = point.P.y - point.Q.y;
                return std::isfinite(dx) && std::isfinite(dy) && (dx != 0.0 || dy != 0.0);
            }
            const double dx = point.P.x - point.Q.x;
            const double dy = point.P.y - point.Q.y;
            const double dz = point.P.z - point.Q.z;
            return std::isfinite(dx) && std::isfinite(dy) && std::isfinite(dz) && (dx != 0.0 || dy != 0.0 || dz != 0.0);
        }

        template <template <class> class J>
        void appendPlanarJoint(msim::planar::systemdata& sys, const PlannedConstraint& planned)
        {
            J<double> joint;
            joint.Bodyi = planned.BodyI;
            joint.Bodyj = planned.BodyJ;
            joint.Pi = toPlanar(planned.PointI.P);
            joint.Qi = toPlanar(planned.PointI.Q);
            joint.Pj = toPlanar(planned.PointJ.P);
            joint.Qj = toPlanar(planned.PointJ.Q);
            sys.AddJoint(joint);
        }

        template <template <class> class D>
        void appendPlanarDriver(msim::planar::systemdata& sys, uint32_t bodyI, const Expression* expr)
        {
            D<double> driver;
            driver.Bodyi = bodyI;
            driver.Bodyj = 0;
            if(expr != nullptr)
            {
                driver.FtContext = driverValue;
                driver.FdtContext = driverFirst;
                driver.FddtContext = driverSecond;
                driver.Context = const_cast<Expression*>(expr);
                driver.CalcMatrices = D<double>::CalcContextMatrices;
            }
            else
            {
                driver.Ft = dummyDriver;
                driver.Fdt = dummyDriver;
                driver.Fddt = dummyDriver;
            }
            sys.AddJoint(driver);
        }

        template <template <class> class J>
        void appendSpatialJoint(msim::spatial::systemdata& sys, const PlannedConstraint& planned, double length)
        {
            J<double> joint;
            joint.Bodyi = planned.BodyI;
            joint.Bodyj = planned.BodyJ;
            joint.Pi = toSpatial(planned.PointI.P);
            joint.Qi = toSpatial(planned.PointI.Q);
            joint.Pj = toSpatial(planned.PointJ.P);
            joint.Qj = toSpatial(planned.PointJ.Q);
            joint.L = length;
            sys.AddJoint(joint);
        }

        template <template <class> class D>
        void appendSpatialDriver(msim::spatial::systemdata& sys, uint32_t bodyI, const Expression* expr)
        {
            D<double> driver;
            driver.Bodyi = bodyI;
            driver.Bodyj = 0;
            if(expr != nullptr)
            {
                driver.FtContext = driverValue;
                driver.FdtContext = driverFirst;
                driver.FddtContext = driverSecond;
                driver.Context = const_cast<Expression*>(expr);
                driver.CalcMatrices = D<double>::CalcContextMatrices;
            }
            else
            {
                driver.Ft = dummyDriver;
                driver.Fdt = dummyDriver;
                driver.Fddt = dummyDriver;
            }
            sys.AddJoint(driver);
        }

        // Marks the exact columns of row `row` that msim-core's CalcMatrices can structurally write to.
        void markStructuralRow(std::vector<uint8_t>& mask, uint32_t cols, ModelDimension dimension, const SimJacobianRow& info)
        {
            const auto mark = [&mask, cols, row = info.Row](uint32_t col)
            {
                if(col < cols)
                {
                    mask[static_cast<uint64_t>(row) * cols + col] = 1;
                }
            };

            if(dimension == ModelDimension::PLANAR)
            {
                const uint32_t bi = info.BodyI * 3;
                const uint32_t bj = info.BodyJ * 3;
                if(info.Kind == SimConstraintKind::GROUND || (info.Kind == SimConstraintKind::JOINT && info.Joint == JointType::FIXED))
                {
                    mark(bi + info.LocalRow);
                    return;
                }
                if(info.Kind == SimConstraintKind::DRIVER)
                {
                    const uint32_t offset = info.Coordinate == DriverCoordinate::X ? 0 : (info.Coordinate == DriverCoordinate::Y ? 1 : 2);
                    mark(bi + offset);
                    return;
                }
                if(info.Joint == JointType::REVOLUTE)
                {
                    mark(bi + info.LocalRow);
                    mark(bi + 2);
                    mark(bj + info.LocalRow);
                    mark(bj + 2);
                    return;
                }
                if(info.Joint == JointType::PRISMATIC)
                {
                    if(info.LocalRow == 0)
                    {
                        mark(bi + 0);
                        mark(bi + 1);
                        mark(bi + 2);
                        mark(bj + 0);
                        mark(bj + 1);
                        mark(bj + 2);
                    }
                    else
                    {
                        mark(bi + 2);
                        mark(bj + 2);
                    }
                    return;
                }
                return;
            }

            // SPATIAL
            const uint32_t bi = info.BodyI * 6;
            const uint32_t bj = info.BodyJ * 6;
            const auto markBlock6 = [&](uint32_t base)
            {
                for(uint32_t k = 0; k < 6; ++k)
                {
                    mark(base + k);
                }
            };
            const auto markRot3 = [&](uint32_t base)
            {
                mark(base + 3);
                mark(base + 4);
                mark(base + 5);
            };
            const auto markSphericalRow = [&](uint32_t localRow)
            {
                mark(bi + localRow);
                markRot3(bi);
                mark(bj + localRow);
                markRot3(bj);
            };

            if(info.Kind == SimConstraintKind::GROUND || (info.Kind == SimConstraintKind::JOINT && info.Joint == JointType::FIXED))
            {
                mark(bi + info.LocalRow);
                return;
            }
            if(info.Kind == SimConstraintKind::DRIVER)
            {
                switch(info.Coordinate)
                {
                case DriverCoordinate::X:
                    mark(bi + 0);
                    break;
                case DriverCoordinate::Y:
                    mark(bi + 1);
                    break;
                case DriverCoordinate::Z:
                    mark(bi + 2);
                    break;
                default:
                    // E1, E2, E3 drivers write all three angular velocity columns (w'x, w'y, w'z).
                    markRot3(bi);
                    break;
                }
                return;
            }
            switch(info.Joint)
            {
            case JointType::SPHERICAL:
                markSphericalRow(info.LocalRow);
                break;
            case JointType::REVOLUTE:
                if(info.LocalRow < 3)
                {
                    markSphericalRow(info.LocalRow);
                }
                else
                {
                    markRot3(bi);
                    markRot3(bj);
                }
                break;
            case JointType::CYLINDRICAL:
            case JointType::PRISMATIC:
                if(info.LocalRow < 2)
                {
                    markBlock6(bi);
                    markBlock6(bj);
                }
                else
                {
                    markRot3(bi);
                    markRot3(bj);
                }
                break;
            case JointType::DISTANCE:
                markBlock6(bi);
                markBlock6(bj);
                break;
            case JointType::UNIVERSAL:
                if(info.LocalRow < 3)
                {
                    markSphericalRow(info.LocalRow);
                }
                else
                {
                    markRot3(bi);
                    markRot3(bj);
                }
                break;
            default:
                mark(bi + info.LocalRow);
                break;
            }
        }

        // One-sided Jacobi SVD on an m x n matrix stored row-major in `mat`. Writes the min(m, n) singular values in
        // descending order to `singularValues`.
        void computeSingularValuesJacobi(const std::vector<double>& mat, uint32_t m, uint32_t n, std::vector<double>& singularValues)
        {
            singularValues.clear();
            if(m == 0 || n == 0)
            {
                return;
            }

            // Work in column-major on the tall/square orientation W (R x C with R >= C), so there are C = min(m, n)
            // columns of length R = max(m, n). Column norms after orthogonalization are the exact singular values.
            const bool transpose = m < n;
            const uint32_t rCount = transpose ? n : m;
            const uint32_t cCount = transpose ? m : n;
            // Column-major: column j starts at j * rCount.
            std::vector<double> w(static_cast<uint64_t>(rCount) * cCount, 0.0);
            if(!transpose)
            {
                for(uint32_t r = 0; r < m; ++r)
                {
                    for(uint32_t c = 0; c < n; ++c)
                    {
                        w[static_cast<uint64_t>(c) * rCount + r] = mat[static_cast<uint64_t>(r) * n + c];
                    }
                }
            }
            else
            {
                for(uint32_t r = 0; r < m; ++r)
                {
                    for(uint32_t c = 0; c < n; ++c)
                    {
                        w[static_cast<uint64_t>(r) * rCount + c] = mat[static_cast<uint64_t>(r) * n + c];
                    }
                }
            }

            for(uint32_t sweep = 0; sweep < MaxJacobiSweeps; ++sweep)
            {
                bool rotated = false;
                for(uint32_t p = 0; p + 1 < cCount; ++p)
                {
                    double* colP = w.data() + static_cast<uint64_t>(p) * rCount;
                    for(uint32_t q = p + 1; q < cCount; ++q)
                    {
                        double* colQ = w.data() + static_cast<uint64_t>(q) * rCount;
                        double alpha = 0.0;
                        double beta = 0.0;
                        double gamma = 0.0;
                        for(uint32_t k = 0; k < rCount; ++k)
                        {
                            const double vp = colP[k];
                            const double vq = colQ[k];
                            alpha += vp * vp;
                            beta += vq * vq;
                            gamma += vp * vq;
                        }
                        if(alpha == 0.0 || beta == 0.0)
                        {
                            continue;
                        }
                        if(std::fabs(gamma) <= JacobiOrthoTolerance * std::sqrt(alpha) * std::sqrt(beta))
                        {
                            continue;
                        }
                        rotated = true;
                        const double zeta = (beta - alpha) / (2.0 * gamma);
                        const double sign = zeta >= 0.0 ? 1.0 : -1.0;
                        const double t = sign / (std::fabs(zeta) + std::sqrt(1.0 + zeta * zeta));
                        const double c = 1.0 / std::sqrt(1.0 + t * t);
                        const double s = c * t;
                        for(uint32_t k = 0; k < rCount; ++k)
                        {
                            const double vp = colP[k];
                            const double vq = colQ[k];
                            colP[k] = c * vp - s * vq;
                            colQ[k] = s * vp + c * vq;
                        }
                    }
                }
                if(!rotated)
                {
                    break;
                }
            }

            singularValues.resize(cCount, 0.0);
            for(uint32_t c = 0; c < cCount; ++c)
            {
                const double* col = w.data() + static_cast<uint64_t>(c) * rCount;
                double sumSq = 0.0;
                for(uint32_t k = 0; k < rCount; ++k)
                {
                    sumSq += col[k] * col[k];
                }
                singularValues[c] = std::sqrt(sumSq);
            }
            std::sort(singularValues.begin(), singularValues.end(), std::greater<double>());
        }
    }

    std::string_view getSimMatrixKindName(SimMatrixKind kind)
    {
        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return "jacobian";
        case SimMatrixKind::MASS:
            return "mass";
        case SimMatrixKind::AUGMENTED:
            return "augmented";
        case SimMatrixKind::FORCES:
            return "forces";
        case SimMatrixKind::CONSTRAINT_RHS:
            return "constraint_rhs";
        case SimMatrixKind::SYSTEM_RHS:
            return "system_rhs";
        }
        return "jacobian";
    }

    bool parseSimMatrixKind(std::string_view name, SimMatrixKind& kind)
    {
        if(name == "jacobian")
        {
            kind = SimMatrixKind::JACOBIAN;
            return true;
        }
        if(name == "mass")
        {
            kind = SimMatrixKind::MASS;
            return true;
        }
        if(name == "augmented")
        {
            kind = SimMatrixKind::AUGMENTED;
            return true;
        }
        if(name == "forces")
        {
            kind = SimMatrixKind::FORCES;
            return true;
        }
        if(name == "constraint_rhs")
        {
            kind = SimMatrixKind::CONSTRAINT_RHS;
            return true;
        }
        if(name == "system_rhs")
        {
            kind = SimMatrixKind::SYSTEM_RHS;
            return true;
        }
        return false;
    }

    std::string_view getSimMatrixKindTitle(SimMatrixKind kind)
    {
        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return "Jacobian (Cq)";
        case SimMatrixKind::MASS:
            return "Mass Matrix (M)";
        case SimMatrixKind::AUGMENTED:
            return "System Matrix (A)";
        case SimMatrixKind::FORCES:
            return "Forces (Q)";
        case SimMatrixKind::CONSTRAINT_RHS:
            return "Constraint RHS";
        case SimMatrixKind::SYSTEM_RHS:
            return "System RHS & Sol";
        }
        return "Jacobian (Cq)";
    }

    std::string_view getSimMatrixKindShortLabel(SimMatrixKind kind)
    {
        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return "Cq";
        case SimMatrixKind::MASS:
            return "M";
        case SimMatrixKind::AUGMENTED:
            return "A";
        case SimMatrixKind::FORCES:
            return "Q";
        case SimMatrixKind::CONSTRAINT_RHS:
            return "RHS";
        case SimMatrixKind::SYSTEM_RHS:
            return "b,x";
        }
        return "Cq";
    }

    bool isSimMatrixHeterogeneous(SimMatrixKind kind)
    {
        return kind == SimMatrixKind::FORCES || kind == SimMatrixKind::CONSTRAINT_RHS || kind == SimMatrixKind::SYSTEM_RHS;
    }

    struct SimJacobianModel::Impl
    {
        struct ConstraintSignature
        {
            Uuid Id;
            SimConstraintKind Kind = SimConstraintKind::GROUND;
            JointType Type = JointType::FIXED;
            DriverCoordinate Coordinate = DriverCoordinate::X;
            uint32_t BodyI = 0;
            uint32_t BodyJ = 0;
            uint32_t FirstRow = 0;
            uint32_t RowCount = 0;
        };

        struct BodyLoad
        {
            Vec3 Force = Vec3(0.0);
            Vec3 Torque = Vec3(0.0);
        };

        ModelDimension Dimension = ModelDimension::PLANAR;
        AnalysisType Analysis = AnalysisType::DYNAMIC;
        double StepSize = 0.01;
        bool Stabilization = true;
        double Alpha = 10.0;
        double Beta = 10.0;
        Vec3 Gravity = Vec3(0.0);

        uint32_t RowCount = 0;
        uint32_t ColCount = 0;
        uint32_t PositionSize = 0;
        std::vector<Uuid> BodyIds;
        std::vector<ConstraintSignature> Constraints;
        std::vector<SimJacobianRow> Rows;
        std::vector<SimJacobianCol> Cols;
        std::vector<uint8_t> StructuralMask;
        std::vector<std::vector<uint32_t>> RowStructuralCols;
        std::vector<std::vector<uint32_t>> ColStructuralRows;
        std::vector<double> InitialPositions;
        std::vector<double> InitialVelocities;
        std::vector<double> MassDiagonal;
        std::vector<BodyLoad> BodyLoads;
        std::vector<ForceBodyState> InitialBodyStates;

        std::array<std::vector<SimMatrixAxisEntry>, SimMatrixKindCount> MatrixRows;
        std::array<std::vector<SimMatrixAxisEntry>, SimMatrixKindCount> MatrixCols;

        // Compiled driver expressions (null when not a driver or when unparseable during live editing).
        std::vector<std::unique_ptr<Expression>> DriverExpressions;
        ForceSystem Forces;

        msim::planar::systemdata PlanarSys;
        mutable msim::planar::IntertialSpaceData PlanarIS;
        msim::spatial::systemdata SpatialSys;
        mutable msim::spatial::IntertialSpaceData SpatialIS;
        mutable CaptureBuffer Captured;

        double MassDiagAt(const SimRecording* recording, uint32_t col) const
        {
            if(col >= ColCount)
            {
                return 0.0;
            }
            if(recording != nullptr)
            {
                const uint32_t colsPerBody = Dimension == ModelDimension::PLANAR ? 3u : 6u;
                const uint32_t body = col / colsPerBody;
                const uint32_t local = col % colsPerBody;
                if(body >= 1 && body < recording->GetInfo().Bodies.size())
                {
                    const SimBodyInfo& info = recording->GetInfo().Bodies[body];
                    if(Dimension == ModelDimension::PLANAR)
                    {
                        return local < 2 ? info.Mass : info.Inertia.z;
                    }
                    if(local < 3)
                    {
                        return info.Mass;
                    }
                    return local == 3 ? info.Inertia.x : (local == 4 ? info.Inertia.y : info.Inertia.z);
                }
            }
            return MassDiagonal[col];
        }

        // Evaluates all constraint equations (C, Cq, Ct, Qd) at (q, qd, time).
        bool EvalConstraints(const double* q, uint64_t qCount, const double* qd, uint64_t qdCount, double time) const
        {
            if(q == nullptr || qCount != PositionSize)
            {
                return false;
            }
            for(uint64_t i = 0; i < qCount; ++i)
            {
                if(!std::isfinite(q[i]))
                {
                    return false;
                }
            }
            if(qd != nullptr)
            {
                if(qdCount != ColCount)
                {
                    return false;
                }
                for(uint64_t i = 0; i < qdCount; ++i)
                {
                    if(!std::isfinite(qd[i]))
                    {
                        return false;
                    }
                }
            }

            Captured.Reset();
            CoutCapture capture(Captured);
            if(Dimension == ModelDimension::PLANAR)
            {
                msim::planar::IntertialSpaceData& is = PlanarIS;
                is.C.Zero();
                is.Cq.Zero();
                is.Qd.Zero();
                is.Ct.Zero();
                is.Ctt.Zero();
                is.coord.qd.Zero();
                is.dex = 0;
                is.CurrentTime = time;
                for(uint32_t i = 0; i < PositionSize; ++i)
                {
                    is.coord.q(i) = q[i];
                }
                if(qd != nullptr)
                {
                    for(uint32_t i = 0; i < ColCount; ++i)
                    {
                        is.coord.qd(i) = qd[i];
                    }
                }
                for(const auto& joint : PlanarSys.Joints)
                {
                    joint.CalcMatrices(PlanarSys, is, joint);
                }
            }
            else
            {
                msim::spatial::IntertialSpaceData& is = SpatialIS;
                is.C.Zero();
                is.Cq.Zero();
                is.Qd.Zero();
                is.Ct.Zero();
                is.Ctt.Zero();
                is.coord.qd.Zero();
                is.dex = 0;
                is.CurrentTime = time;
                for(uint32_t i = 0; i < PositionSize; ++i)
                {
                    is.coord.q(i) = q[i];
                }
                if(qd != nullptr)
                {
                    for(uint32_t i = 0; i < ColCount; ++i)
                    {
                        is.coord.qd(i) = qd[i];
                    }
                }
                for(const auto& joint : SpatialSys.Joints)
                {
                    joint.CalcMatrices(SpatialSys, is, joint);
                }
            }
            return true;
        }

        // Evaluates one owning constraint `constraintIndex` at a recorded sample (into row offset 0 of IS workspaces).
        bool EvalSingleConstraintAtSample(const SimRecording& recording, uint32_t sample, uint32_t constraintIndex, bool needVelocity) const
        {
            const std::span<const double> frame = recording.GetFrame(sample);
            const SimFrameLayout& layout = recording.GetLayout();
            const double time = frame[layout.Time];
            if(Dimension == ModelDimension::PLANAR)
            {
                const auto& joint = PlanarSys.Joints[constraintIndex];
                msim::planar::IntertialSpaceData& is = PlanarIS;
                const uint32_t bi = joint.Bodyi;
                const uint32_t bj = joint.Bodyj;
                const double* pos = frame.data() + layout.Position;
                const double* vel = frame.data() + layout.Velocity;
                for(uint32_t k = 0; k < 3; ++k)
                {
                    const double pi = pos[static_cast<uint64_t>(bi) * 3 + k];
                    const double pj = pos[static_cast<uint64_t>(bj) * 3 + k];
                    if(!std::isfinite(pi) || !std::isfinite(pj))
                    {
                        return false;
                    }
                    is.coord.q(bi * 3 + k) = pi;
                    is.coord.q(bj * 3 + k) = pj;
                    if(needVelocity)
                    {
                        const double vi = vel[static_cast<uint64_t>(bi) * 3 + k];
                        const double vj = vel[static_cast<uint64_t>(bj) * 3 + k];
                        if(!std::isfinite(vi) || !std::isfinite(vj))
                        {
                            return false;
                        }
                        is.coord.qd(bi * 3 + k) = vi;
                        is.coord.qd(bj * 3 + k) = vj;
                    }
                    else
                    {
                        is.coord.qd(bi * 3 + k) = 0.0;
                        is.coord.qd(bj * 3 + k) = 0.0;
                    }
                }
                for(uint32_t r = 0; r < joint.jointdof; ++r)
                {
                    is.C(r) = 0.0;
                    is.Qd(r) = 0.0;
                    is.Ct(r) = 0.0;
                    for(uint32_t k = 0; k < 3; ++k)
                    {
                        is.Cq(r, bi * 3 + k) = 0.0;
                        is.Cq(r, bj * 3 + k) = 0.0;
                    }
                }
                is.dex = 0;
                is.CurrentTime = time;
                joint.CalcMatrices(PlanarSys, is, joint);
            }
            else
            {
                const auto& joint = SpatialSys.Joints[constraintIndex];
                msim::spatial::IntertialSpaceData& is = SpatialIS;
                const uint32_t bi = joint.Bodyi;
                const uint32_t bj = joint.Bodyj;
                const double* pos = frame.data() + layout.Position;
                const double* vel = frame.data() + layout.Velocity;
                for(uint32_t k = 0; k < 7; ++k)
                {
                    const double pi = pos[static_cast<uint64_t>(bi) * 7 + k];
                    const double pj = pos[static_cast<uint64_t>(bj) * 7 + k];
                    if(!std::isfinite(pi) || !std::isfinite(pj))
                    {
                        return false;
                    }
                    is.coord.q(bi * 7 + k) = pi;
                    is.coord.q(bj * 7 + k) = pj;
                }
                for(uint32_t k = 0; k < 6; ++k)
                {
                    if(needVelocity)
                    {
                        const double vi = vel[static_cast<uint64_t>(bi) * 6 + k];
                        const double vj = vel[static_cast<uint64_t>(bj) * 6 + k];
                        if(!std::isfinite(vi) || !std::isfinite(vj))
                        {
                            return false;
                        }
                        is.coord.qd(bi * 6 + k) = vi;
                        is.coord.qd(bj * 6 + k) = vj;
                    }
                    else
                    {
                        is.coord.qd(bi * 6 + k) = 0.0;
                        is.coord.qd(bj * 6 + k) = 0.0;
                    }
                }
                for(uint32_t r = 0; r < joint.jointdof; ++r)
                {
                    is.C(r) = 0.0;
                    is.Qd(r) = 0.0;
                    is.Ct(r) = 0.0;
                    for(uint32_t k = 0; k < 6; ++k)
                    {
                        is.Cq(r, bi * 6 + k) = 0.0;
                        is.Cq(r, bj * 6 + k) = 0.0;
                    }
                }
                is.dex = 0;
                is.CurrentTime = time;
                joint.CalcMatrices(SpatialSys, is, joint);
            }
            return true;
        }

        // Computes Qe at the scene's initial pose (t = 0): body loads + gravity + ForceSystem + 3D gyro + SpringDampers.
        void EvalInitialQe(std::vector<double>& outQe) const
        {
            outQe.assign(ColCount, 0.0);
            const uint32_t bodyCount = static_cast<uint32_t>(BodyIds.size());
            std::vector<ForceBodyWrench> forceWrenches;
            std::string ignoredError;
            if(Analysis == AnalysisType::DYNAMIC && Forces.GetForceCount() > 0)
            {
                if(!Forces.EvaluateInitialWrenches(StepSize, InitialBodyStates, forceWrenches, ignoredError))
                {
                    forceWrenches.clear();
                }
            }

            if(Dimension == ModelDimension::PLANAR)
            {
                msim::planar::IntertialSpaceData& is = PlanarIS;
                for(uint32_t i = 0; i < PositionSize; ++i)
                {
                    is.coord.q(i) = InitialPositions[i];
                }
                for(uint32_t i = 0; i < ColCount; ++i)
                {
                    is.coord.qd(i) = InitialVelocities[i];
                }
                ml::DynamicMatrix<double> qe(ColCount, 1);
                qe.Zero();
                for(uint32_t b = 0; b < bodyCount; ++b)
                {
                    Vec3 f = BodyLoads[b].Force;
                    Vec3 t = BodyLoads[b].Torque;
                    if(b >= 1 && b < forceWrenches.size() && forceWrenches[b].Touched)
                    {
                        f += forceWrenches[b].Force;
                        t += forceWrenches[b].Torque;
                    }
                    qe(b * 3u + 0u) = f.x;
                    qe(b * 3u + 1u) = f.y;
                    qe(b * 3u + 2u) = t.z;
                }
                for(const auto& sd : PlanarSys.SpringDampers)
                {
                    sd.AddForces(is.coord, qe);
                }
                for(uint32_t i = 0; i < ColCount; ++i)
                {
                    outQe[i] = qe(i);
                }
            }
            else
            {
                msim::spatial::IntertialSpaceData& is = SpatialIS;
                for(uint32_t i = 0; i < PositionSize; ++i)
                {
                    is.coord.q(i) = InitialPositions[i];
                }
                for(uint32_t i = 0; i < ColCount; ++i)
                {
                    is.coord.qd(i) = InitialVelocities[i];
                }
                ml::DynamicMatrix<double> qe(ColCount, 1);
                qe.Zero();
                for(uint32_t b = 0; b < bodyCount; ++b)
                {
                    Vec3 f = BodyLoads[b].Force;
                    Vec3 t = BodyLoads[b].Torque;
                    if(b >= 1 && b < forceWrenches.size() && forceWrenches[b].Touched)
                    {
                        f += forceWrenches[b].Force;
                        t += forceWrenches[b].Torque;
                    }
                    qe(b * 6u + 0u) = f.x;
                    qe(b * 6u + 1u) = f.y;
                    qe(b * 6u + 2u) = f.z;
                    qe(b * 6u + 3u) = t.x;
                    qe(b * 6u + 4u) = t.y;
                    qe(b * 6u + 5u) = t.z;
                }
                // Match msim::spatial::odefunspat: transform world torque to body coordinates and subtract w' x (I * w').
                for(uint32_t idx = 1; idx < bodyCount; ++idx)
                {
                    auto A = is.coord.GetRotationMatrix(idx);
                    auto w = is.coord.Getw(idx);
                    auto skew = w.skewSymmetric3();
                    ml::StaticMatrix<3, 1> temp(qe(idx * 6u + 3u), qe(idx * 6u + 4u), qe(idx * 6u + 5u));
                    ml::StaticMatrix<3, 3> inertia;
                    inertia.Zero();
                    inertia(0, 0) = MassDiagonal[idx * 6u + 3u];
                    inertia(1, 1) = MassDiagonal[idx * 6u + 4u];
                    inertia(2, 2) = MassDiagonal[idx * 6u + 5u];
                    auto tBody = A.Transpose() * temp - skew * inertia * w;
                    qe(idx * 6u + 3u) = tBody(0);
                    qe(idx * 6u + 4u) = tBody(1);
                    qe(idx * 6u + 5u) = tBody(2);
                }
                for(const auto& sd : SpatialSys.SpringDampers)
                {
                    sd.AddForces(is.coord, qe);
                }
                for(uint32_t i = 0; i < ColCount; ++i)
                {
                    outQe[i] = qe(i);
                }
            }
        }
    };

    SimJacobianModel::SimJacobianModel()
        : mImpl(std::make_unique<Impl>())
    {
    }

    SimJacobianModel::~SimJacobianModel() = default;

    std::shared_ptr<SimJacobianModel> SimJacobianModel::Create(const Scene& scene, std::string& error)
    {
        error.clear();
        std::unique_ptr<Scene> boundCopy;
        const Scene* source = &scene;
        if(!scene.GetRegistry().view<BindingsComponent>().empty() || !scene.GetStartState().IsNil())
        {
            boundCopy = scene.Clone();
            std::string startError;
            if(!prepareStartScene(*boundCopy, std::nullopt, nullptr, startError))
            {
                error = std::move(startError);
                return nullptr;
            }
            source = boundCopy.get();
        }

        const ModelPlan plan = planModel(*source);
        if(!plan.HasGround)
        {
            if(plan.GroundCount == 0)
            {
                error = "the model has no ground body: exactly one ground body is required to evaluate the Jacobian";
            }
            else
            {
                error = "the model has " + std::to_string(plan.GroundCount) + " ground bodies: exactly one ground body is required to evaluate the Jacobian";
            }
            return nullptr;
        }

        const ModelDimension dimension = source->GetSettings().Dimension;
        const bool planar = dimension == ModelDimension::PLANAR;

        // Validate only structural prerequisites (never reject overconstrained / rank-deficient models).
        std::vector<BodyPose> poses;
        poses.reserve(plan.Bodies.size());
        for(Entity entity : plan.Bodies)
        {
            const BodyPose pose = getBodyPose(*source, entity);
            if(!std::isfinite(pose.Position.x) || !std::isfinite(pose.Position.y) || !std::isfinite(pose.Position.z)
               || !std::isfinite(pose.Angle) || !std::isfinite(pose.Rotation.w) || !std::isfinite(pose.Rotation.x)
               || !std::isfinite(pose.Rotation.y) || !std::isfinite(pose.Rotation.z))
            {
                error = "body '" + source->GetName(entity) + "' does not have a finite pose";
                return nullptr;
            }
            poses.push_back(pose);
        }

        for(const PlannedConstraint& planned : plan.Constraints)
        {
            if(planned.Kind == SimConstraintKind::JOINT)
            {
                const JointComponent* joint = source->TryGet<JointComponent>(planned.Source);
                if(joint == nullptr)
                {
                    error = "joint entity '" + source->GetName(planned.Source) + "' is missing its Joint component";
                    return nullptr;
                }
                if(planar && !isPlanarJointSupported(joint->Type))
                {
                    error = "joint '" + source->GetName(planned.Source) + "' uses a spatial joint type in a planar model";
                    return nullptr;
                }
                if(planar)
                {
                    if(joint->Type == JointType::PRISMATIC && !hasNonZeroAxis(planned.PointI, true))
                    {
                        error = "prismatic joint '" + source->GetName(planned.Source) + "' has a zero axis on body i";
                        return nullptr;
                    }
                }
                else
                {
                    if(joint->Type == JointType::REVOLUTE || joint->Type == JointType::CYLINDRICAL
                       || joint->Type == JointType::PRISMATIC || joint->Type == JointType::UNIVERSAL)
                    {
                        if(!hasNonZeroAxis(planned.PointI, false))
                        {
                            error = "joint '" + source->GetName(planned.Source) + "' has a zero axis on body i";
                            return nullptr;
                        }
                        if(!hasNonZeroAxis(planned.PointJ, false))
                        {
                            error = "joint '" + source->GetName(planned.Source) + "' has a zero axis on body j";
                            return nullptr;
                        }
                    }
                }
            }
            else if(planned.Kind == SimConstraintKind::DRIVER)
            {
                const DriverComponent* driver = source->TryGet<DriverComponent>(planned.Source);
                if(driver == nullptr)
                {
                    error = "driver entity '" + source->GetName(planned.Source) + "' is missing its Driver component";
                    return nullptr;
                }
                if(planar && !isPlanarDriverSupported(driver->Coordinate))
                {
                    error = "driver '" + source->GetName(planned.Source) + "' drives a spatial coordinate in a planar model";
                    return nullptr;
                }
                if(!planar && !isSpatialDriverSupported(driver->Coordinate))
                {
                    error = "driver '" + source->GetName(planned.Source) + "' drives a planar coordinate in a spatial model";
                    return nullptr;
                }
            }
        }

        std::shared_ptr<SimJacobianModel> model(new SimJacobianModel());
        Impl& impl = *model->mImpl;
        const SimSettings& settings = source->GetSettings();
        impl.Dimension = dimension;
        impl.Analysis = settings.Analysis;
        impl.StepSize = settings.StepSize;
        impl.Stabilization = settings.Stabilization;
        impl.Alpha = settings.Alpha;
        impl.Beta = settings.Beta;
        impl.Gravity = resolveSceneGravity(*source).Effective;

        const bool dynamic = settings.Analysis == AnalysisType::DYNAMIC;
        const uint32_t bodyCount = static_cast<uint32_t>(plan.Bodies.size());
        const uint32_t colsPerBody = planar ? 3 : 6;
        const uint32_t posPerBody = planar ? 3 : 7;
        impl.ColCount = bodyCount * colsPerBody;
        impl.PositionSize = bodyCount * posPerBody;
        impl.BodyIds.reserve(bodyCount);
        impl.Cols.reserve(impl.ColCount);
        impl.InitialPositions.reserve(impl.PositionSize);
        impl.InitialVelocities.reserve(impl.ColCount);
        impl.MassDiagonal.reserve(impl.ColCount);
        impl.BodyLoads.reserve(bodyCount);
        impl.InitialBodyStates.reserve(bodyCount);

        SimModelInfo forcePrepInfo;
        forcePrepInfo.Dimension = dimension;
        forcePrepInfo.Analysis = settings.Analysis;
        forcePrepInfo.StepSize = settings.StepSize;
        forcePrepInfo.Gravity = impl.Gravity;
        const std::vector<ExpressionParameter> expressionParams = getExpressionParameters(settings);
        for(const ExpressionParameter& p : expressionParams)
        {
            forcePrepInfo.Parameters.push_back({p.Name, p.Value});
        }

        const msim::planar::body<double> defaultPlanarGround;
        const msim::spatial::body<double> defaultSpatialGround;

        for(uint32_t b = 0; b < bodyCount; ++b)
        {
            const Entity entity = plan.Bodies[b];
            const BodyComponent& bodyComp = *source->TryGet<BodyComponent>(entity);
            const Uuid id = source->GetId(entity);
            const std::string& name = source->GetName(entity);
            const bool isGround = (b == 0);
            impl.BodyIds.push_back(id);
            for(uint32_t local = 0; local < colsPerBody; ++local)
            {
                SimJacobianCol col;
                col.Col = b * colsPerBody + local;
                col.BodyIndex = b;
                col.EntityId = id;
                col.EntityName = name;
                col.LocalCol = local;
                col.Label = planar ? planarColLabel(local) : spatialColLabel(local);
                col.Ground = isGround;
                impl.Cols.push_back(std::move(col));
            }
            const BodyPose& pose = poses[b];
            const Vec3 linVel = (!isGround && dynamic) ? bodyComp.LinearVelocity : Vec3(0.0);
            const Vec3 angVel = (!isGround && dynamic) ? bodyComp.AngularVelocity : Vec3(0.0);

            Impl::BodyLoad load;
            SimBodyInfo bodyInfo;
            bodyInfo.Id = id;
            bodyInfo.Name = name;
            bodyInfo.Ground = isGround;
            if(!isGround)
            {
                bodyInfo.Mass = bodyComp.Mass;
                bodyInfo.Inertia = bodyComp.Inertia;
                load.Force = bodyComp.Force;
                if(bodyComp.Gravity)
                {
                    load.Force += bodyComp.Mass * impl.Gravity;
                }
                load.Torque = bodyComp.Torque;
                bodyInfo.Force = load.Force;
                bodyInfo.Torque = load.Torque;
            }
            impl.BodyLoads.push_back(load);
            forcePrepInfo.Bodies.push_back(std::move(bodyInfo));

            ForceBodyState bodyState;
            if(planar)
            {
                impl.InitialPositions.push_back(pose.Position.x);
                impl.InitialPositions.push_back(pose.Position.y);
                impl.InitialPositions.push_back(pose.Angle);
                impl.InitialVelocities.push_back(linVel.x);
                impl.InitialVelocities.push_back(linVel.y);
                impl.InitialVelocities.push_back(angVel.z);
                if(isGround)
                {
                    impl.MassDiagonal.push_back(defaultPlanarGround.Mass);
                    impl.MassDiagonal.push_back(defaultPlanarGround.Mass);
                    impl.MassDiagonal.push_back(defaultPlanarGround.Inertia);
                }
                else
                {
                    impl.MassDiagonal.push_back(bodyComp.Mass);
                    impl.MassDiagonal.push_back(bodyComp.Mass);
                    impl.MassDiagonal.push_back(bodyComp.Inertia.z);
                }
                bodyState.Position = Vec3(pose.Position.x, pose.Position.y, 0.0);
                const double half = 0.5 * pose.Angle;
                bodyState.Rotation = Quat(std::cos(half), 0.0, 0.0, std::sin(half));
                bodyState.Angle = pose.Angle;
                bodyState.LinearVelocity = Vec3(linVel.x, linVel.y, 0.0);
                bodyState.AngularVelocity = Vec3(0.0, 0.0, angVel.z);
            }
            else
            {
                impl.InitialPositions.push_back(pose.Position.x);
                impl.InitialPositions.push_back(pose.Position.y);
                impl.InitialPositions.push_back(pose.Position.z);
                impl.InitialPositions.push_back(pose.Rotation.w);
                impl.InitialPositions.push_back(pose.Rotation.x);
                impl.InitialPositions.push_back(pose.Rotation.y);
                impl.InitialPositions.push_back(pose.Rotation.z);
                impl.InitialVelocities.push_back(linVel.x);
                impl.InitialVelocities.push_back(linVel.y);
                impl.InitialVelocities.push_back(linVel.z);
                impl.InitialVelocities.push_back(angVel.x);
                impl.InitialVelocities.push_back(angVel.y);
                impl.InitialVelocities.push_back(angVel.z);
                if(isGround)
                {
                    impl.MassDiagonal.push_back(defaultSpatialGround.Mass);
                    impl.MassDiagonal.push_back(defaultSpatialGround.Mass);
                    impl.MassDiagonal.push_back(defaultSpatialGround.Mass);
                    impl.MassDiagonal.push_back(defaultSpatialGround.Inertia[0]);
                    impl.MassDiagonal.push_back(defaultSpatialGround.Inertia[1]);
                    impl.MassDiagonal.push_back(defaultSpatialGround.Inertia[2]);
                }
                else
                {
                    impl.MassDiagonal.push_back(bodyComp.Mass);
                    impl.MassDiagonal.push_back(bodyComp.Mass);
                    impl.MassDiagonal.push_back(bodyComp.Mass);
                    impl.MassDiagonal.push_back(bodyComp.Inertia.x);
                    impl.MassDiagonal.push_back(bodyComp.Inertia.y);
                    impl.MassDiagonal.push_back(bodyComp.Inertia.z);
                }
                bodyState.Position = pose.Position;
                bodyState.Rotation = glm::normalize(pose.Rotation);
                bodyState.Angle = 0.0;
                bodyState.LinearVelocity = linVel;
                // Spatial BodyComponent::AngularVelocity is in body frame; ForceSystem expects world frame.
                bodyState.AngularVelocity = bodyState.Rotation * angVel;
            }
            impl.InitialBodyStates.push_back(bodyState);
        }

        // Prepare ForceSystem for t = 0 force inspection (tolerate malformed forces during live editing).
        {
            ModelReport ignoredReport;
            std::vector<SimForceInfo> ignoredForces;
            impl.Forces.Prepare(*source, forcePrepInfo, ignoredReport, ignoredForces, true);
        }

        uint32_t rowCursor = 0;
        impl.Constraints.reserve(plan.Constraints.size());
        impl.DriverExpressions.reserve(plan.Constraints.size());
        for(uint32_t c = 0; c < plan.Constraints.size(); ++c)
        {
            const PlannedConstraint& planned = plan.Constraints[c];
            const Uuid entityId = source->GetId(planned.Source);
            const std::string& entityName = source->GetName(planned.Source);
            JointType jointType = JointType::FIXED;
            DriverCoordinate driverCoord = DriverCoordinate::X;
            std::unique_ptr<Expression> compiledDriver;
            if(planned.Kind == SimConstraintKind::JOINT)
            {
                jointType = source->TryGet<JointComponent>(planned.Source)->Type;
            }
            else if(planned.Kind == SimConstraintKind::DRIVER)
            {
                const DriverComponent* driver = source->TryGet<DriverComponent>(planned.Source);
                driverCoord = driver->Coordinate;
                ExpressionError parseError;
                std::optional<Expression> parsed = Expression::Parse(driver->Expression, expressionParams, parseError);
                if(parsed.has_value())
                {
                    compiledDriver = std::make_unique<Expression>(std::move(*parsed));
                }
            }
            impl.DriverExpressions.push_back(std::move(compiledDriver));

            Impl::ConstraintSignature sig;
            sig.Id = entityId;
            sig.Kind = planned.Kind;
            sig.Type = jointType;
            sig.Coordinate = driverCoord;
            sig.BodyI = planned.BodyI;
            sig.BodyJ = planned.BodyJ;
            sig.FirstRow = rowCursor;
            sig.RowCount = planned.Rows;
            impl.Constraints.push_back(sig);

            for(uint32_t local = 0; local < planned.Rows; ++local)
            {
                SimJacobianRow row;
                row.Row = rowCursor + local;
                row.ConstraintIndex = c;
                row.EntityId = entityId;
                row.EntityName = entityName;
                row.Kind = planned.Kind;
                row.Joint = jointType;
                row.Coordinate = driverCoord;
                row.LocalRow = local;
                row.Label = rowLabelForConstraint(dimension, planned.Kind, jointType, driverCoord, local);
                row.BodyI = planned.BodyI;
                row.BodyJ = planned.BodyJ;
                row.Ground = (planned.Kind == SimConstraintKind::GROUND);
                impl.Rows.push_back(std::move(row));
            }
            rowCursor += planned.Rows;
        }
        impl.RowCount = rowCursor;

        impl.StructuralMask.assign(static_cast<uint64_t>(impl.RowCount) * impl.ColCount, 0);
        for(const SimJacobianRow& row : impl.Rows)
        {
            markStructuralRow(impl.StructuralMask, impl.ColCount, dimension, row);
        }
        impl.RowStructuralCols.resize(impl.RowCount);
        impl.ColStructuralRows.resize(impl.ColCount);
        for(uint32_t r = 0; r < impl.RowCount; ++r)
        {
            for(uint32_t c = 0; c < impl.ColCount; ++c)
            {
                if(impl.StructuralMask[static_cast<uint64_t>(r) * impl.ColCount + c] != 0)
                {
                    impl.RowStructuralCols[r].push_back(c);
                    impl.ColStructuralRows[c].push_back(r);
                }
            }
        }

        // Pre-build unified row & column metadata for all 6 SimMatrixKind tables.
        {
            std::vector<SimMatrixAxisEntry> bodyAxes;
            bodyAxes.reserve(impl.ColCount);
            for(const SimJacobianCol& col : impl.Cols)
            {
                SimMatrixAxisEntry entry;
                entry.Index = col.Col;
                entry.EntityId = col.EntityId;
                entry.EntityName = col.EntityName;
                entry.Label = col.Label;
                entry.KindTag = "body";
                entry.Ground = col.Ground;
                entry.IsBody = true;
                entry.SourceIndex = col.BodyIndex;
                entry.LocalIndex = col.LocalCol;
                bodyAxes.push_back(std::move(entry));
            }

            std::vector<SimMatrixAxisEntry> constraintAxes;
            constraintAxes.reserve(impl.RowCount);
            for(const SimJacobianRow& row : impl.Rows)
            {
                SimMatrixAxisEntry entry;
                entry.Index = row.Row;
                entry.EntityId = row.EntityId;
                entry.EntityName = row.EntityName;
                entry.Label = row.Label;
                entry.KindTag = constraintKindTag(row.Kind);
                entry.ConstraintKind = row.Kind;
                entry.Ground = row.Ground;
                entry.IsConstraint = true;
                entry.SourceIndex = row.ConstraintIndex;
                entry.LocalIndex = row.LocalRow;
                constraintAxes.push_back(std::move(entry));
            }

            std::vector<SimMatrixAxisEntry> augmentedAxes;
            augmentedAxes.reserve(static_cast<uint64_t>(impl.ColCount) + impl.RowCount);
            for(const SimMatrixAxisEntry& entry : bodyAxes)
            {
                augmentedAxes.push_back(entry);
            }
            for(SimMatrixAxisEntry entry : constraintAxes)
            {
                entry.Index = impl.ColCount + entry.Index;
                augmentedAxes.push_back(std::move(entry));
            }

            const auto makeQuantityCols = [](const char* groupName, std::initializer_list<const char*> labels)
            {
                std::vector<SimMatrixAxisEntry> cols;
                cols.reserve(labels.size());
                uint32_t idx = 0;
                for(const char* lbl : labels)
                {
                    SimMatrixAxisEntry entry;
                    entry.Index = idx;
                    entry.EntityName = groupName;
                    entry.Label = lbl;
                    entry.KindTag = "quantity";
                    entry.IsQuantity = true;
                    entry.SourceIndex = idx;
                    entry.LocalIndex = idx;
                    cols.push_back(std::move(entry));
                    ++idx;
                }
                return cols;
            };

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::JACOBIAN)] = constraintAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::JACOBIAN)] = bodyAxes;

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::MASS)] = bodyAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::MASS)] = bodyAxes;

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::AUGMENTED)] = augmentedAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::AUGMENTED)] = augmentedAxes;

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::FORCES)] = bodyAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::FORCES)] = makeQuantityCols("Forces", {"Qe", "Qc", "Qnet", "qdd"});

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::CONSTRAINT_RHS)] = constraintAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::CONSTRAINT_RHS)] = makeQuantityCols("Constraint", {"C", "-Ct", "Cd", "gamma", "Qd_stab", "lambda"});

            impl.MatrixRows[static_cast<uint32_t>(SimMatrixKind::SYSTEM_RHS)] = augmentedAxes;
            impl.MatrixCols[static_cast<uint32_t>(SimMatrixKind::SYSTEM_RHS)] = makeQuantityCols("System", {"RHS", "Sol", "Res"});
        }

        // Build msim-core systemdata and workspace directly (bypassing SimEnvironment::SimBegin so overconstrained
        // and rank-deficient systems are evaluated cleanly).
        {
            impl.Captured.Reset();
            CoutCapture capture(impl.Captured);
            const uint32_t springCount = static_cast<uint32_t>(plan.SpringDampers.size());
            if(planar)
            {
                impl.PlanarSys.ReserveData(bodyCount, static_cast<uint32_t>(plan.Constraints.size()), springCount);
                for(uint32_t b = 0; b < bodyCount; ++b)
                {
                    msim::planar::body<double> body;
                    body.Position = toPlanar(poses[b].Position);
                    body.RZRotation = poses[b].Angle;
                    if(b > 0)
                    {
                        body.Mass = impl.MassDiagonal[b * 3u];
                        body.Inertia = impl.MassDiagonal[b * 3u + 2u];
                        body.Forces = toPlanar(impl.BodyLoads[b].Force);
                        body.Torque = impl.BodyLoads[b].Torque.z;
                    }
                    impl.PlanarSys.AddBody(body);
                }
                for(uint32_t c = 0; c < plan.Constraints.size(); ++c)
                {
                    const PlannedConstraint& planned = plan.Constraints[c];
                    if(planned.Kind == SimConstraintKind::GROUND)
                    {
                        msim::planar::fixed<double> fixedJoint;
                        fixedJoint.Bodyi = planned.BodyI;
                        fixedJoint.Bodyj = 0;
                        impl.PlanarSys.AddJoint(fixedJoint);
                    }
                    else if(planned.Kind == SimConstraintKind::JOINT)
                    {
                        const JointComponent& joint = *source->TryGet<JointComponent>(planned.Source);
                        switch(joint.Type)
                        {
                        case JointType::REVOLUTE:
                            appendPlanarJoint<msim::planar::revolute>(impl.PlanarSys, planned);
                            break;
                        case JointType::PRISMATIC:
                            appendPlanarJoint<msim::planar::prismatic>(impl.PlanarSys, planned);
                            break;
                        default:
                        {
                            msim::planar::fixed<double> fixedJoint;
                            fixedJoint.Bodyi = planned.BodyI;
                            fixedJoint.Bodyj = 0;
                            impl.PlanarSys.AddJoint(fixedJoint);
                            break;
                        }
                        }
                    }
                    else
                    {
                        const DriverComponent& driver = *source->TryGet<DriverComponent>(planned.Source);
                        const Expression* expr = impl.DriverExpressions[c].get();
                        switch(driver.Coordinate)
                        {
                        case DriverCoordinate::X:
                            appendPlanarDriver<msim::planar::XDriverJoint>(impl.PlanarSys, planned.BodyI, expr);
                            break;
                        case DriverCoordinate::Y:
                            appendPlanarDriver<msim::planar::YDriverJoint>(impl.PlanarSys, planned.BodyI, expr);
                            break;
                        default:
                            appendPlanarDriver<msim::planar::RzDriverJoint>(impl.PlanarSys, planned.BodyI, expr);
                            break;
                        }
                    }
                }
                for(const PlannedSpringDamper& planned : plan.SpringDampers)
                {
                    const SpringDamperComponent* comp = source->TryGet<SpringDamperComponent>(planned.Source);
                    if(comp == nullptr)
                    {
                        continue;
                    }
                    msim::planar::SpringDamper<double> sd;
                    sd.Bodyi = planned.BodyI;
                    sd.Bodyj = planned.BodyJ;
                    sd.Pi = toPlanar(planned.PointI.P);
                    sd.Pj = toPlanar(planned.PointJ.P);
                    sd.FreeLength = comp->FreeLength;
                    sd.Stiffness = comp->Stiffness;
                    sd.Damping = comp->Damping;
                    sd.ActuatorForce = comp->ActuatorForce;
                    impl.PlanarSys.AddSpringDamper(sd);
                }
                impl.PlanarIS.C = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.PlanarIS.Cq = ml::DynamicMatrix<double>(impl.RowCount, impl.ColCount);
                impl.PlanarIS.Qd = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.PlanarIS.Ct = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.PlanarIS.Ctt = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.PlanarIS.coord.InitCoords(bodyCount);
                impl.PlanarIS.CurrentTime = 0.0;
            }
            else
            {
                impl.SpatialSys.ReserveData(bodyCount, static_cast<uint32_t>(plan.Constraints.size()), springCount);
                for(uint32_t b = 0; b < bodyCount; ++b)
                {
                    msim::spatial::body<double> body;
                    body.Position = toSpatial(poses[b].Position);
                    body.ErulerP = ml::StaticMatrix<4, 1>(poses[b].Rotation.w, poses[b].Rotation.x, poses[b].Rotation.y, poses[b].Rotation.z);
                    if(b > 0)
                    {
                        body.Mass = impl.MassDiagonal[b * 6u];
                        body.Inertia = ml::StaticMatrix<3, 1>(impl.MassDiagonal[b * 6u + 3u], impl.MassDiagonal[b * 6u + 4u], impl.MassDiagonal[b * 6u + 5u]);
                        body.Forces = toSpatial(impl.BodyLoads[b].Force);
                        body.Torques = toSpatial(impl.BodyLoads[b].Torque);
                    }
                    impl.SpatialSys.AddBody(body);
                }
                for(uint32_t c = 0; c < plan.Constraints.size(); ++c)
                {
                    const PlannedConstraint& planned = plan.Constraints[c];
                    if(planned.Kind == SimConstraintKind::GROUND)
                    {
                        msim::spatial::fixed<double> fixedJoint;
                        fixedJoint.Bodyi = planned.BodyI;
                        fixedJoint.Bodyj = 0;
                        impl.SpatialSys.AddJoint(fixedJoint);
                    }
                    else if(planned.Kind == SimConstraintKind::JOINT)
                    {
                        const JointComponent& joint = *source->TryGet<JointComponent>(planned.Source);
                        switch(joint.Type)
                        {
                        case JointType::REVOLUTE:
                            appendSpatialJoint<msim::spatial::revolute>(impl.SpatialSys, planned, joint.Length);
                            break;
                        case JointType::PRISMATIC:
                            appendSpatialJoint<msim::spatial::prismatic>(impl.SpatialSys, planned, joint.Length);
                            break;
                        case JointType::SPHERICAL:
                            appendSpatialJoint<msim::spatial::spherical>(impl.SpatialSys, planned, joint.Length);
                            break;
                        case JointType::CYLINDRICAL:
                            appendSpatialJoint<msim::spatial::cylindrical>(impl.SpatialSys, planned, joint.Length);
                            break;
                        case JointType::DISTANCE:
                            appendSpatialJoint<msim::spatial::distance>(impl.SpatialSys, planned, joint.Length);
                            break;
                        case JointType::UNIVERSAL:
                            appendSpatialJoint<msim::spatial::universal>(impl.SpatialSys, planned, joint.Length);
                            break;
                        default:
                        {
                            msim::spatial::fixed<double> fixedJoint;
                            fixedJoint.Bodyi = planned.BodyI;
                            fixedJoint.Bodyj = 0;
                            impl.SpatialSys.AddJoint(fixedJoint);
                            break;
                        }
                        }
                    }
                    else
                    {
                        const DriverComponent& driver = *source->TryGet<DriverComponent>(planned.Source);
                        const Expression* expr = impl.DriverExpressions[c].get();
                        switch(driver.Coordinate)
                        {
                        case DriverCoordinate::X:
                            appendSpatialDriver<msim::spatial::XDriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        case DriverCoordinate::Y:
                            appendSpatialDriver<msim::spatial::YDriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        case DriverCoordinate::Z:
                            appendSpatialDriver<msim::spatial::ZDriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        case DriverCoordinate::E1:
                            appendSpatialDriver<msim::spatial::E1DriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        case DriverCoordinate::E2:
                            appendSpatialDriver<msim::spatial::E2DriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        default:
                            appendSpatialDriver<msim::spatial::E3DriverJoint>(impl.SpatialSys, planned.BodyI, expr);
                            break;
                        }
                    }
                }
                for(const PlannedSpringDamper& planned : plan.SpringDampers)
                {
                    const SpringDamperComponent* comp = source->TryGet<SpringDamperComponent>(planned.Source);
                    if(comp == nullptr)
                    {
                        continue;
                    }
                    msim::spatial::SpringDamper<double> sd;
                    sd.Bodyi = planned.BodyI;
                    sd.Bodyj = planned.BodyJ;
                    sd.Pi = toSpatial(planned.PointI.P);
                    sd.Pj = toSpatial(planned.PointJ.P);
                    sd.FreeLength = comp->FreeLength;
                    sd.Stiffness = comp->Stiffness;
                    sd.Damping = comp->Damping;
                    sd.ActuatorForce = comp->ActuatorForce;
                    impl.SpatialSys.AddSpringDamper(sd);
                }
                impl.SpatialIS.C = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.SpatialIS.Cq = ml::DynamicMatrix<double>(impl.RowCount, impl.ColCount);
                impl.SpatialIS.Qd = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.SpatialIS.Ct = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.SpatialIS.Ctt = ml::DynamicMatrix<double>(impl.RowCount, 1);
                impl.SpatialIS.coord.InitCoords(bodyCount);
                impl.SpatialIS.CurrentTime = 0.0;
            }
        }

        return model;
    }

    ModelDimension SimJacobianModel::GetDimension() const
    {
        return mImpl->Dimension;
    }

    uint32_t SimJacobianModel::GetRowCount() const
    {
        return mImpl->RowCount;
    }

    uint32_t SimJacobianModel::GetColCount() const
    {
        return mImpl->ColCount;
    }

    uint32_t SimJacobianModel::GetPositionSize() const
    {
        return mImpl->PositionSize;
    }

    const std::vector<SimJacobianRow>& SimJacobianModel::GetRows() const
    {
        return mImpl->Rows;
    }

    const std::vector<SimJacobianCol>& SimJacobianModel::GetCols() const
    {
        return mImpl->Cols;
    }

    bool SimJacobianModel::IsStructural(uint32_t row, uint32_t col) const
    {
        if(row >= mImpl->RowCount || col >= mImpl->ColCount)
        {
            return false;
        }
        return mImpl->StructuralMask[static_cast<uint64_t>(row) * mImpl->ColCount + col] != 0;
    }

    bool SimJacobianModel::MatchesRecording(const SimRecording& recording) const
    {
        const SimModelInfo& info = recording.GetInfo();
        if(info.Dimension != mImpl->Dimension)
        {
            return false;
        }
        if(info.Bodies.size() != mImpl->BodyIds.size())
        {
            return false;
        }
        for(uint32_t i = 0; i < mImpl->BodyIds.size(); ++i)
        {
            if(info.Bodies[i].Id != mImpl->BodyIds[i])
            {
                return false;
            }
        }
        if(info.Constraints.size() != mImpl->Constraints.size())
        {
            return false;
        }
        for(uint32_t c = 0; c < mImpl->Constraints.size(); ++c)
        {
            const SimConstraintInfo& rec = info.Constraints[c];
            const Impl::ConstraintSignature& sig = mImpl->Constraints[c];
            if(rec.Id != sig.Id || rec.Kind != sig.Kind || rec.BodyI != sig.BodyI || rec.BodyJ != sig.BodyJ
               || rec.FirstRow != sig.FirstRow || rec.RowCount != sig.RowCount)
            {
                return false;
            }
            if(rec.Kind == SimConstraintKind::JOINT && rec.Type != sig.Type)
            {
                return false;
            }
            if(rec.Kind == SimConstraintKind::DRIVER && rec.Coordinate != sig.Coordinate)
            {
                return false;
            }
        }
        const uint64_t expectedPos = static_cast<uint64_t>(recording.GetLayout().Positions) * info.Bodies.size();
        return expectedPos == mImpl->PositionSize;
    }

    const std::vector<double>& SimJacobianModel::GetInitialPositions() const
    {
        return mImpl->InitialPositions;
    }

    bool SimJacobianModel::Evaluate(const double* q, uint64_t qCount, std::vector<double>& values) const
    {
        if(q == nullptr || qCount != mImpl->PositionSize)
        {
            return false;
        }
        for(uint64_t i = 0; i < qCount; ++i)
        {
            if(!std::isfinite(q[i]))
            {
                return false;
            }
        }

        const uint32_t rows = mImpl->RowCount;
        const uint32_t cols = mImpl->ColCount;
        values.assign(static_cast<uint64_t>(rows) * cols, 0.0);

        mImpl->Captured.Reset();
        CoutCapture capture(mImpl->Captured);
        if(mImpl->Dimension == ModelDimension::PLANAR)
        {
            msim::planar::IntertialSpaceData& is = mImpl->PlanarIS;
            is.Cq.Zero();
            is.coord.qd.Zero();
            is.dex = 0;
            is.CurrentTime = 0.0;
            for(uint32_t i = 0; i < mImpl->PositionSize; ++i)
            {
                is.coord.q(i) = q[i];
            }
            for(const auto& joint : mImpl->PlanarSys.Joints)
            {
                joint.CalcMatrices(mImpl->PlanarSys, is, joint);
            }
            for(uint32_t r = 0; r < rows; ++r)
            {
                for(uint32_t c = 0; c < cols; ++c)
                {
                    values[static_cast<uint64_t>(r) * cols + c] = is.Cq(r, c);
                }
            }
        }
        else
        {
            msim::spatial::IntertialSpaceData& is = mImpl->SpatialIS;
            is.Cq.Zero();
            is.coord.qd.Zero();
            is.dex = 0;
            is.CurrentTime = 0.0;
            for(uint32_t i = 0; i < mImpl->PositionSize; ++i)
            {
                is.coord.q(i) = q[i];
            }
            for(const auto& joint : mImpl->SpatialSys.Joints)
            {
                joint.CalcMatrices(mImpl->SpatialSys, is, joint);
            }
            for(uint32_t r = 0; r < rows; ++r)
            {
                for(uint32_t c = 0; c < cols; ++c)
                {
                    values[static_cast<uint64_t>(r) * cols + c] = is.Cq(r, c);
                }
            }
        }
        return true;
    }

    bool SimJacobianModel::EvaluateInitial(std::vector<double>& values) const
    {
        return Evaluate(mImpl->InitialPositions.data(), mImpl->InitialPositions.size(), values);
    }

    bool SimJacobianModel::EvaluateRecordingSample(const SimRecording& recording, uint32_t sample, std::vector<double>& values) const
    {
        if(!MatchesRecording(recording) || sample >= recording.GetSampleCount())
        {
            return false;
        }
        const std::span<const double> frame = recording.GetFrame(sample);
        const SimFrameLayout& layout = recording.GetLayout();
        if(frame.size() < static_cast<uint64_t>(layout.Position) + mImpl->PositionSize)
        {
            return false;
        }
        return Evaluate(frame.data() + layout.Position, mImpl->PositionSize, values);
    }

    bool SimJacobianModel::EvaluateCellSeries(const SimRecording& recording, uint32_t row, uint32_t col, std::vector<double>& out) const
    {
        if(!MatchesRecording(recording) || row >= mImpl->RowCount || col >= mImpl->ColCount)
        {
            return false;
        }
        const uint32_t samples = recording.GetSampleCount();
        out.assign(samples, 0.0);
        if(samples == 0 || !IsStructural(row, col))
        {
            return true;
        }

        const SimJacobianRow& rowInfo = mImpl->Rows[row];
        const uint32_t constraintIndex = rowInfo.ConstraintIndex;
        const uint32_t localRow = rowInfo.LocalRow;
        const SimFrameLayout& layout = recording.GetLayout();

        mImpl->Captured.Reset();
        CoutCapture capture(mImpl->Captured);
        if(mImpl->Dimension == ModelDimension::PLANAR)
        {
            const auto& joint = mImpl->PlanarSys.Joints[constraintIndex];
            msim::planar::IntertialSpaceData& is = mImpl->PlanarIS;
            is.coord.qd.Zero();
            is.CurrentTime = 0.0;
            const uint32_t bi = joint.Bodyi;
            const uint32_t bj = joint.Bodyj;
            for(uint32_t s = 0; s < samples; ++s)
            {
                const std::span<const double> frame = recording.GetFrame(s);
                const double* pos = frame.data() + layout.Position;
                bool finite = true;
                for(uint32_t k = 0; k < 3; ++k)
                {
                    const double vi = pos[static_cast<uint64_t>(bi) * 3 + k];
                    const double vj = pos[static_cast<uint64_t>(bj) * 3 + k];
                    if(!std::isfinite(vi) || !std::isfinite(vj))
                    {
                        finite = false;
                        break;
                    }
                    is.coord.q(bi * 3 + k) = vi;
                    is.coord.q(bj * 3 + k) = vj;
                }
                if(!finite)
                {
                    out[s] = std::numeric_limits<double>::quiet_NaN();
                    continue;
                }
                for(uint32_t r = 0; r < joint.jointdof; ++r)
                {
                    for(uint32_t k = 0; k < 3; ++k)
                    {
                        is.Cq(r, bi * 3 + k) = 0.0;
                        is.Cq(r, bj * 3 + k) = 0.0;
                    }
                    is.Cq(r, col) = 0.0;
                }
                is.dex = 0;
                joint.CalcMatrices(mImpl->PlanarSys, is, joint);
                out[s] = is.Cq(localRow, col);
            }
        }
        else
        {
            const auto& joint = mImpl->SpatialSys.Joints[constraintIndex];
            msim::spatial::IntertialSpaceData& is = mImpl->SpatialIS;
            is.coord.qd.Zero();
            is.CurrentTime = 0.0;
            const uint32_t bi = joint.Bodyi;
            const uint32_t bj = joint.Bodyj;
            for(uint32_t s = 0; s < samples; ++s)
            {
                const std::span<const double> frame = recording.GetFrame(s);
                const double* pos = frame.data() + layout.Position;
                bool finite = true;
                for(uint32_t k = 0; k < 7; ++k)
                {
                    const double vi = pos[static_cast<uint64_t>(bi) * 7 + k];
                    const double vj = pos[static_cast<uint64_t>(bj) * 7 + k];
                    if(!std::isfinite(vi) || !std::isfinite(vj))
                    {
                        finite = false;
                        break;
                    }
                    is.coord.q(bi * 7 + k) = vi;
                    is.coord.q(bj * 7 + k) = vj;
                }
                if(!finite)
                {
                    out[s] = std::numeric_limits<double>::quiet_NaN();
                    continue;
                }
                for(uint32_t r = 0; r < joint.jointdof; ++r)
                {
                    for(uint32_t k = 0; k < 6; ++k)
                    {
                        is.Cq(r, bi * 6 + k) = 0.0;
                        is.Cq(r, bj * 6 + k) = 0.0;
                    }
                    is.Cq(r, col) = 0.0;
                }
                is.dex = 0;
                joint.CalcMatrices(mImpl->SpatialSys, is, joint);
                out[s] = is.Cq(localRow, col);
            }
        }
        return true;
    }

    SimJacobianMetrics SimJacobianModel::ComputeMetrics(const std::vector<double>& values, const std::vector<double>* previousValues, bool hideGround) const
    {
        SimJacobianMetrics metrics;
        const uint32_t fullRows = mImpl->RowCount;
        const uint32_t fullCols = mImpl->ColCount;
        if(values.size() != static_cast<uint64_t>(fullRows) * fullCols)
        {
            return metrics;
        }
        const bool hasPrev = previousValues != nullptr && previousValues->size() == values.size();

        std::vector<uint32_t> keptRows;
        std::vector<uint32_t> keptCols;
        keptRows.reserve(fullRows);
        keptCols.reserve(fullCols);
        for(uint32_t r = 0; r < fullRows; ++r)
        {
            if(!hideGround || !mImpl->Rows[r].Ground)
            {
                keptRows.push_back(r);
            }
        }
        for(uint32_t c = 0; c < fullCols; ++c)
        {
            if(!hideGround || !mImpl->Cols[c].Ground)
            {
                keptCols.push_back(c);
            }
        }

        const uint32_t m = static_cast<uint32_t>(keptRows.size());
        const uint32_t n = static_cast<uint32_t>(keptCols.size());
        metrics.Rows = m;
        metrics.Cols = n;

        const bool wantSvd = m <= MaxJacobianSvdDim && n <= MaxJacobianSvdDim;
        std::vector<double> sub;
        if(wantSvd && m > 0 && n > 0)
        {
            sub.resize(static_cast<uint64_t>(m) * n, 0.0);
        }

        bool allFinite = true;
        for(uint32_t rr = 0; rr < m; ++rr)
        {
            const uint32_t r = keptRows[rr];
            for(uint32_t cc = 0; cc < n; ++cc)
            {
                const uint32_t c = keptCols[cc];
                const uint64_t fullIdx = static_cast<uint64_t>(r) * fullCols + c;
                const double v = values[fullIdx];
                if(mImpl->StructuralMask[fullIdx] != 0)
                {
                    metrics.StructuralNonZeros++;
                }
                if(!std::isfinite(v))
                {
                    allFinite = false;
                    continue;
                }
                const double av = std::fabs(v);
                if(av > NonZeroThreshold)
                {
                    metrics.NonZeros++;
                }
                if(av > metrics.MaxAbs)
                {
                    metrics.MaxAbs = av;
                }
                if(hasPrev)
                {
                    const double pv = (*previousValues)[fullIdx];
                    if(std::isfinite(pv))
                    {
                        const double dv = std::fabs(v - pv);
                        if(dv > metrics.MaxDelta)
                        {
                            metrics.MaxDelta = dv;
                        }
                    }
                }
                if(!sub.empty())
                {
                    sub[static_cast<uint64_t>(rr) * n + cc] = v;
                }
            }
        }

        if(!wantSvd || !allFinite)
        {
            return metrics;
        }

        metrics.SvdComputed = true;
        if(m == 0 || n == 0)
        {
            metrics.Rank = 0;
            metrics.DegreesOfFreedom = n;
            metrics.RedundantConstraints = m;
            metrics.ConditionNumber = 0.0;
            metrics.MinSingularValue = 0.0;
            metrics.MaxSingularValue = 0.0;
            return metrics;
        }

        std::vector<double> singularValues;
        computeSingularValuesJacobi(sub, m, n, singularValues);
        const double sigmaMax = singularValues.front();
        const double sigmaMin = singularValues.back();
        const double tol = sigmaMax > ZeroSingularThreshold ? static_cast<double>(std::max(m, n)) * RankTolFactor * sigmaMax : 0.0;
        uint32_t rank = 0;
        if(sigmaMax > ZeroSingularThreshold)
        {
            for(double sv : singularValues)
            {
                if(sv > tol)
                {
                    rank++;
                }
            }
        }
        metrics.Rank = rank;
        metrics.DegreesOfFreedom = n >= rank ? n - rank : 0;
        metrics.RedundantConstraints = m >= rank ? m - rank : 0;
        metrics.MaxSingularValue = sigmaMax;
        metrics.MinSingularValue = sigmaMin;
        metrics.ConditionNumber = sigmaMin > ZeroSingularThreshold ? sigmaMax / sigmaMin : std::numeric_limits<double>::infinity();
        return metrics;
    }

    uint32_t SimJacobianModel::GetMatrixRowCount(SimMatrixKind kind) const
    {
        return static_cast<uint32_t>(mImpl->MatrixRows[static_cast<uint32_t>(kind)].size());
    }

    uint32_t SimJacobianModel::GetMatrixColCount(SimMatrixKind kind) const
    {
        return static_cast<uint32_t>(mImpl->MatrixCols[static_cast<uint32_t>(kind)].size());
    }

    const std::vector<SimMatrixAxisEntry>& SimJacobianModel::GetMatrixRows(SimMatrixKind kind) const
    {
        return mImpl->MatrixRows[static_cast<uint32_t>(kind)];
    }

    const std::vector<SimMatrixAxisEntry>& SimJacobianModel::GetMatrixCols(SimMatrixKind kind) const
    {
        return mImpl->MatrixCols[static_cast<uint32_t>(kind)];
    }

    bool SimJacobianModel::IsMatrixStructural(SimMatrixKind kind, uint32_t row, uint32_t col) const
    {
        const uint32_t rows = GetMatrixRowCount(kind);
        const uint32_t cols = GetMatrixColCount(kind);
        if(row >= rows || col >= cols)
        {
            return false;
        }
        const uint32_t B = mImpl->ColCount;
        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return IsStructural(row, col);
        case SimMatrixKind::MASS:
            return row == col;
        case SimMatrixKind::AUGMENTED:
            if(row < B && col < B)
            {
                return row == col;
            }
            if(row >= B && col < B)
            {
                return IsStructural(row - B, col);
            }
            if(row < B && col >= B)
            {
                return IsStructural(col - B, row);
            }
            return false;
        case SimMatrixKind::FORCES:
        case SimMatrixKind::CONSTRAINT_RHS:
        case SimMatrixKind::SYSTEM_RHS:
            return true;
        }
        return false;
    }

    uint32_t SimJacobianModel::GetMatrixBlockSplitRow(SimMatrixKind kind) const
    {
        if(kind == SimMatrixKind::AUGMENTED || kind == SimMatrixKind::SYSTEM_RHS)
        {
            return mImpl->ColCount;
        }
        return 0;
    }

    uint32_t SimJacobianModel::GetMatrixBlockSplitCol(SimMatrixKind kind) const
    {
        if(kind == SimMatrixKind::AUGMENTED)
        {
            return mImpl->ColCount;
        }
        return 0;
    }

    bool SimJacobianModel::EvaluateMatrixInitial(SimMatrixKind kind, std::vector<double>& values) const
    {
        const uint32_t B = mImpl->ColCount;
        const uint32_t J = mImpl->RowCount;
        const uint32_t rows = GetMatrixRowCount(kind);
        const uint32_t cols = GetMatrixColCount(kind);
        values.assign(static_cast<uint64_t>(rows) * cols, 0.0);

        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return EvaluateInitial(values);

        case SimMatrixKind::MASS:
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * B + i] = mImpl->MassDiagonal[i];
            }
            return true;

        case SimMatrixKind::AUGMENTED:
        {
            if(!mImpl->EvalConstraints(mImpl->InitialPositions.data(), mImpl->InitialPositions.size(), mImpl->InitialVelocities.data(), mImpl->InitialVelocities.size(), 0.0))
            {
                return false;
            }
            const uint32_t N = B + J;
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * N + i] = mImpl->MassDiagonal[i];
            }
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            for(uint32_t r = 0; r < J; ++r)
            {
                for(uint32_t c : mImpl->RowStructuralCols[r])
                {
                    const double v = cq(r, c);
                    values[static_cast<uint64_t>(B + r) * N + c] = v;
                    values[static_cast<uint64_t>(c) * N + (B + r)] = v;
                }
            }
            return true;
        }

        case SimMatrixKind::FORCES:
        {
            std::vector<double> qe;
            mImpl->EvalInitialQe(qe);
            // Columns: [Qe, Qc=0, Qnet=Qe, qdd=0]
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * 4u + 0u] = qe[i];
                values[static_cast<uint64_t>(i) * 4u + 1u] = 0.0;
                values[static_cast<uint64_t>(i) * 4u + 2u] = qe[i];
                values[static_cast<uint64_t>(i) * 4u + 3u] = 0.0;
            }
            return true;
        }

        case SimMatrixKind::CONSTRAINT_RHS:
        {
            if(!mImpl->EvalConstraints(mImpl->InitialPositions.data(), mImpl->InitialPositions.size(), mImpl->InitialVelocities.data(), mImpl->InitialVelocities.size(), 0.0))
            {
                return false;
            }
            const bool applyStab = mImpl->Analysis == AnalysisType::DYNAMIC && mImpl->Stabilization;
            const double alpha = applyStab ? mImpl->Alpha : 0.0;
            const double beta = applyStab ? mImpl->Beta : 0.0;
            const auto& cVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.C : mImpl->SpatialIS.C;
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            const auto& ctVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Ct : mImpl->SpatialIS.Ct;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            // Columns: [C, -Ct, Cd, gamma, Qd_stab, lambda=0]
            for(uint32_t r = 0; r < J; ++r)
            {
                const double cVal = cVec(r);
                const double ctVal = ctVec(r);
                double cdVal = ctVal;
                for(uint32_t c : mImpl->RowStructuralCols[r])
                {
                    cdVal += cq(r, c) * mImpl->InitialVelocities[c];
                }
                const double gammaVal = qdVec(r);
                const double qdStab = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                const uint64_t base = static_cast<uint64_t>(r) * 6u;
                values[base + 0u] = cVal;
                values[base + 1u] = -ctVal;
                values[base + 2u] = cdVal;
                values[base + 3u] = gammaVal;
                values[base + 4u] = qdStab;
                values[base + 5u] = 0.0;
            }
            return true;
        }

        case SimMatrixKind::SYSTEM_RHS:
        {
            if(!mImpl->EvalConstraints(mImpl->InitialPositions.data(), mImpl->InitialPositions.size(), mImpl->InitialVelocities.data(), mImpl->InitialVelocities.size(), 0.0))
            {
                return false;
            }
            std::vector<double> qe;
            mImpl->EvalInitialQe(qe);
            const bool applyStab = mImpl->Analysis == AnalysisType::DYNAMIC && mImpl->Stabilization;
            const double alpha = applyStab ? mImpl->Alpha : 0.0;
            const double beta = applyStab ? mImpl->Beta : 0.0;
            const auto& cVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.C : mImpl->SpatialIS.C;
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            const auto& ctVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Ct : mImpl->SpatialIS.Ct;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            // Columns: [RHS, Sol=0, Res=0]
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * 3u + 0u] = qe[i];
            }
            for(uint32_t r = 0; r < J; ++r)
            {
                const double cVal = cVec(r);
                const double ctVal = ctVec(r);
                double cdVal = ctVal;
                for(uint32_t c : mImpl->RowStructuralCols[r])
                {
                    cdVal += cq(r, c) * mImpl->InitialVelocities[c];
                }
                const double gammaVal = qdVec(r);
                const double qdStab = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                values[static_cast<uint64_t>(B + r) * 3u + 0u] = qdStab;
            }
            return true;
        }
        }
        return false;
    }

    bool SimJacobianModel::EvaluateMatrixSample(SimMatrixKind kind, const SimRecording& recording, uint32_t sample, std::vector<double>& values) const
    {
        if(!MatchesRecording(recording) || sample >= recording.GetSampleCount())
        {
            return false;
        }
        const std::span<const double> frame = recording.GetFrame(sample);
        const SimFrameLayout& layout = recording.GetLayout();
        const uint32_t B = mImpl->ColCount;
        const uint32_t J = mImpl->RowCount;
        if(frame.size() < static_cast<uint64_t>(layout.Position) + mImpl->PositionSize
           || frame.size() < static_cast<uint64_t>(layout.Velocity) + B
           || frame.size() < static_cast<uint64_t>(layout.Acceleration) + B
           || frame.size() < static_cast<uint64_t>(layout.AppliedForce) + B
           || frame.size() < static_cast<uint64_t>(layout.ConstraintForce) + B
           || frame.size() < static_cast<uint64_t>(layout.Multiplier) + J
           || frame.size() < static_cast<uint64_t>(layout.ConstraintError) + J
           || frame.size() < static_cast<uint64_t>(layout.ConstraintVelocityError) + J)
        {
            return false;
        }

        const uint32_t rows = GetMatrixRowCount(kind);
        const uint32_t cols = GetMatrixColCount(kind);
        values.assign(static_cast<uint64_t>(rows) * cols, 0.0);

        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return EvaluateRecordingSample(recording, sample, values);

        case SimMatrixKind::MASS:
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * B + i] = mImpl->MassDiagAt(&recording, i);
            }
            return true;

        case SimMatrixKind::AUGMENTED:
        {
            if(!mImpl->EvalConstraints(frame.data() + layout.Position, mImpl->PositionSize, nullptr, 0, frame[layout.Time]))
            {
                return false;
            }
            const uint32_t N = B + J;
            for(uint32_t i = 0; i < B; ++i)
            {
                values[static_cast<uint64_t>(i) * N + i] = mImpl->MassDiagAt(&recording, i);
            }
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            for(uint32_t r = 0; r < J; ++r)
            {
                for(uint32_t c : mImpl->RowStructuralCols[r])
                {
                    const double v = cq(r, c);
                    values[static_cast<uint64_t>(B + r) * N + c] = v;
                    values[static_cast<uint64_t>(c) * N + (B + r)] = v;
                }
            }
            return true;
        }

        case SimMatrixKind::FORCES:
        {
            // Columns: [Qe, Qc, Qnet, qdd]
            for(uint32_t i = 0; i < B; ++i)
            {
                const double qe = frame[layout.AppliedForce + i];
                const double qc = frame[layout.ConstraintForce + i];
                const double qdd = frame[layout.Acceleration + i];
                const uint64_t base = static_cast<uint64_t>(i) * 4u;
                values[base + 0u] = qe;
                values[base + 1u] = qc;
                values[base + 2u] = qe + qc;
                values[base + 3u] = qdd;
            }
            return true;
        }

        case SimMatrixKind::CONSTRAINT_RHS:
        {
            const bool evalOk = mImpl->EvalConstraints(frame.data() + layout.Position, mImpl->PositionSize, frame.data() + layout.Velocity, B, frame[layout.Time]);
            const SimModelInfo& recInfo = recording.GetInfo();
            const bool applyStab = recInfo.Analysis == AnalysisType::DYNAMIC && recInfo.Stabilization;
            const double alpha = applyStab ? recInfo.Alpha : 0.0;
            const double beta = applyStab ? recInfo.Beta : 0.0;
            const auto& ctVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Ct : mImpl->SpatialIS.Ct;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            for(uint32_t r = 0; r < J; ++r)
            {
                const double cVal = frame[layout.ConstraintError + r];
                const double cdVal = frame[layout.ConstraintVelocityError + r];
                const double lamVal = frame[layout.Multiplier + r];
                const double negCt = evalOk ? -ctVec(r) : std::numeric_limits<double>::quiet_NaN();
                const double gammaVal = evalOk ? qdVec(r) : std::numeric_limits<double>::quiet_NaN();
                const double qdStab = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                const uint64_t base = static_cast<uint64_t>(r) * 6u;
                values[base + 0u] = cVal;
                values[base + 1u] = negCt;
                values[base + 2u] = cdVal;
                values[base + 3u] = gammaVal;
                values[base + 4u] = qdStab;
                values[base + 5u] = lamVal;
            }
            return true;
        }

        case SimMatrixKind::SYSTEM_RHS:
        {
            const bool evalOk = mImpl->EvalConstraints(frame.data() + layout.Position, mImpl->PositionSize, frame.data() + layout.Velocity, B, frame[layout.Time]);
            const SimModelInfo& recInfo = recording.GetInfo();
            const bool applyStab = recInfo.Analysis == AnalysisType::DYNAMIC && recInfo.Stabilization;
            const double alpha = applyStab ? recInfo.Alpha : 0.0;
            const double beta = applyStab ? recInfo.Beta : 0.0;
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            // Body rows 0..B-1: RHS = Qe, Sol = qdd, Res = M*qdd + Cq^T*lambda - Qe
            for(uint32_t i = 0; i < B; ++i)
            {
                const double qe = frame[layout.AppliedForce + i];
                const double qdd = frame[layout.Acceleration + i];
                double res = std::numeric_limits<double>::quiet_NaN();
                if(evalOk)
                {
                    double cqTLam = 0.0;
                    for(uint32_t r : mImpl->ColStructuralRows[i])
                    {
                        cqTLam += cq(r, i) * frame[layout.Multiplier + r];
                    }
                    res = mImpl->MassDiagAt(&recording, i) * qdd + cqTLam - qe;
                }
                const uint64_t base = static_cast<uint64_t>(i) * 3u;
                values[base + 0u] = qe;
                values[base + 1u] = qdd;
                values[base + 2u] = res;
            }

            // Constraint rows B..B+J-1: RHS = Qd_stab, Sol = lambda, Res = Cq*qdd - Qd_stab
            for(uint32_t r = 0; r < J; ++r)
            {
                const double cVal = frame[layout.ConstraintError + r];
                const double cdVal = frame[layout.ConstraintVelocityError + r];
                const double lamVal = frame[layout.Multiplier + r];
                const double gammaVal = evalOk ? qdVec(r) : std::numeric_limits<double>::quiet_NaN();
                const double qdStab = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                double res = std::numeric_limits<double>::quiet_NaN();
                if(evalOk)
                {
                    double cqQdd = 0.0;
                    for(uint32_t c : mImpl->RowStructuralCols[r])
                    {
                        cqQdd += cq(r, c) * frame[layout.Acceleration + c];
                    }
                    res = cqQdd - qdStab;
                }
                const uint64_t base = static_cast<uint64_t>(B + r) * 3u;
                values[base + 0u] = qdStab;
                values[base + 1u] = lamVal;
                values[base + 2u] = res;
            }
            return true;
        }
        }
        return false;
    }

    bool SimJacobianModel::EvaluateMatrixCellSeries(SimMatrixKind kind, const SimRecording& recording, uint32_t row, uint32_t col, std::vector<double>& out) const
    {
        if(!MatchesRecording(recording) || row >= GetMatrixRowCount(kind) || col >= GetMatrixColCount(kind))
        {
            return false;
        }
        const uint32_t samples = recording.GetSampleCount();
        const uint32_t B = mImpl->ColCount;
        const SimFrameLayout& layout = recording.GetLayout();
        out.assign(samples, 0.0);
        if(samples == 0)
        {
            return true;
        }

        switch(kind)
        {
        case SimMatrixKind::JACOBIAN:
            return EvaluateCellSeries(recording, row, col, out);

        case SimMatrixKind::MASS:
            if(row == col)
            {
                out.assign(samples, mImpl->MassDiagAt(&recording, row));
            }
            return true;

        case SimMatrixKind::AUGMENTED:
            if(row < B && col < B)
            {
                if(row == col)
                {
                    out.assign(samples, mImpl->MassDiagAt(&recording, row));
                }
                return true;
            }
            if(row >= B && col < B)
            {
                return EvaluateCellSeries(recording, row - B, col, out);
            }
            if(row < B && col >= B)
            {
                return EvaluateCellSeries(recording, col - B, row, out);
            }
            return true;

        case SimMatrixKind::FORCES:
            for(uint32_t s = 0; s < samples; ++s)
            {
                const std::span<const double> frame = recording.GetFrame(s);
                switch(col)
                {
                case 0:
                    out[s] = frame[layout.AppliedForce + row];
                    break;
                case 1:
                    out[s] = frame[layout.ConstraintForce + row];
                    break;
                case 2:
                    out[s] = frame[layout.AppliedForce + row] + frame[layout.ConstraintForce + row];
                    break;
                case 3:
                default:
                    out[s] = frame[layout.Acceleration + row];
                    break;
                }
            }
            return true;

        case SimMatrixKind::CONSTRAINT_RHS:
        {
            if(col == 0)
            {
                for(uint32_t s = 0; s < samples; ++s)
                {
                    out[s] = recording.GetFrame(s)[layout.ConstraintError + row];
                }
                return true;
            }
            if(col == 2)
            {
                for(uint32_t s = 0; s < samples; ++s)
                {
                    out[s] = recording.GetFrame(s)[layout.ConstraintVelocityError + row];
                }
                return true;
            }
            if(col == 5)
            {
                for(uint32_t s = 0; s < samples; ++s)
                {
                    out[s] = recording.GetFrame(s)[layout.Multiplier + row];
                }
                return true;
            }

            const SimJacobianRow& rowInfo = mImpl->Rows[row];
            const SimModelInfo& recInfo = recording.GetInfo();
            const bool applyStab = recInfo.Analysis == AnalysisType::DYNAMIC && recInfo.Stabilization;
            const double alpha = applyStab ? recInfo.Alpha : 0.0;
            const double beta = applyStab ? recInfo.Beta : 0.0;
            const auto& ctVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Ct : mImpl->SpatialIS.Ct;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            mImpl->Captured.Reset();
            CoutCapture capture(mImpl->Captured);
            for(uint32_t s = 0; s < samples; ++s)
            {
                if(!mImpl->EvalSingleConstraintAtSample(recording, s, rowInfo.ConstraintIndex, true))
                {
                    out[s] = std::numeric_limits<double>::quiet_NaN();
                    continue;
                }
                if(col == 1)
                {
                    out[s] = -ctVec(rowInfo.LocalRow);
                }
                else if(col == 3)
                {
                    out[s] = qdVec(rowInfo.LocalRow);
                }
                else
                {
                    const std::span<const double> frame = recording.GetFrame(s);
                    const double gammaVal = qdVec(rowInfo.LocalRow);
                    const double cVal = frame[layout.ConstraintError + row];
                    const double cdVal = frame[layout.ConstraintVelocityError + row];
                    out[s] = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                }
            }
            return true;
        }

        case SimMatrixKind::SYSTEM_RHS:
        {
            if(col == 0)
            {
                return row < B ? EvaluateMatrixCellSeries(SimMatrixKind::FORCES, recording, row, 0, out)
                               : EvaluateMatrixCellSeries(SimMatrixKind::CONSTRAINT_RHS, recording, row - B, 4, out);
            }
            if(col == 1)
            {
                return row < B ? EvaluateMatrixCellSeries(SimMatrixKind::FORCES, recording, row, 3, out)
                               : EvaluateMatrixCellSeries(SimMatrixKind::CONSTRAINT_RHS, recording, row - B, 5, out);
            }

            // col == 2: Res = A*x - b (exact match with EvaluateMatrixSample).
            const SimModelInfo& recInfo = recording.GetInfo();
            const bool applyStab = recInfo.Analysis == AnalysisType::DYNAMIC && recInfo.Stabilization;
            const double alpha = applyStab ? recInfo.Alpha : 0.0;
            const double beta = applyStab ? recInfo.Beta : 0.0;
            const auto& cq = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Cq : mImpl->SpatialIS.Cq;
            const auto& qdVec = (mImpl->Dimension == ModelDimension::PLANAR) ? mImpl->PlanarIS.Qd : mImpl->SpatialIS.Qd;

            mImpl->Captured.Reset();
            CoutCapture capture(mImpl->Captured);
            if(row < B)
            {
                const double massDiag = mImpl->MassDiagAt(&recording, row);
                const std::vector<uint32_t>& structRows = mImpl->ColStructuralRows[row];
                for(uint32_t s = 0; s < samples; ++s)
                {
                    const std::span<const double> frame = recording.GetFrame(s);
                    bool finite = true;
                    double cqTLam = 0.0;
                    uint32_t lastConstraint = std::numeric_limits<uint32_t>::max();
                    for(uint32_t r : structRows)
                    {
                        const SimJacobianRow& rInfo = mImpl->Rows[r];
                        if(rInfo.ConstraintIndex != lastConstraint)
                        {
                            if(!mImpl->EvalSingleConstraintAtSample(recording, s, rInfo.ConstraintIndex, false))
                            {
                                finite = false;
                                break;
                            }
                            lastConstraint = rInfo.ConstraintIndex;
                        }
                        cqTLam += cq(rInfo.LocalRow, row) * frame[layout.Multiplier + r];
                    }
                    if(!finite)
                    {
                        out[s] = std::numeric_limits<double>::quiet_NaN();
                    }
                    else
                    {
                        out[s] = massDiag * frame[layout.Acceleration + row] + cqTLam - frame[layout.AppliedForce + row];
                    }
                }
            }
            else
            {
                const uint32_t cRow = row - B;
                const SimJacobianRow& rInfo = mImpl->Rows[cRow];
                const std::vector<uint32_t>& structCols = mImpl->RowStructuralCols[cRow];
                for(uint32_t s = 0; s < samples; ++s)
                {
                    if(!mImpl->EvalSingleConstraintAtSample(recording, s, rInfo.ConstraintIndex, true))
                    {
                        out[s] = std::numeric_limits<double>::quiet_NaN();
                        continue;
                    }
                    const std::span<const double> frame = recording.GetFrame(s);
                    const double cVal = frame[layout.ConstraintError + cRow];
                    const double cdVal = frame[layout.ConstraintVelocityError + cRow];
                    const double gammaVal = qdVec(rInfo.LocalRow);
                    const double qdStab = applyStab ? (gammaVal - 2.0 * alpha * cdVal - beta * beta * cVal) : gammaVal;
                    double cqQdd = 0.0;
                    for(uint32_t c : structCols)
                    {
                        cqQdd += cq(rInfo.LocalRow, c) * frame[layout.Acceleration + c];
                    }
                    out[s] = cqQdd - qdStab;
                }
            }
            return true;
        }
        }
        return false;
    }

    SimMatrixMetrics SimJacobianModel::ComputeMatrixMetrics(SimMatrixKind kind, const std::vector<double>& values, const std::vector<double>* previousValues, bool hideGround, const SimRecording* recording) const
    {
        SimMatrixMetrics metrics;
        const auto& rowMeta = GetMatrixRows(kind);
        const auto& colMeta = GetMatrixCols(kind);
        const uint32_t fullRows = static_cast<uint32_t>(rowMeta.size());
        const uint32_t fullCols = static_cast<uint32_t>(colMeta.size());

        const AnalysisType analysis = recording != nullptr ? recording->GetInfo().Analysis : mImpl->Analysis;
        const bool stab = recording != nullptr ? recording->GetInfo().Stabilization : mImpl->Stabilization;
        metrics.Kinematic = analysis != AnalysisType::DYNAMIC;
        metrics.StabilizationEnabled = !metrics.Kinematic && stab;
        metrics.StabilizationAlpha = metrics.StabilizationEnabled ? (recording != nullptr ? recording->GetInfo().Alpha : mImpl->Alpha) : 0.0;
        metrics.StabilizationBeta = metrics.StabilizationEnabled ? (recording != nullptr ? recording->GetInfo().Beta : mImpl->Beta) : 0.0;

        if(values.size() != static_cast<uint64_t>(fullRows) * fullCols)
        {
            return metrics;
        }
        const bool hasPrev = previousValues != nullptr && previousValues->size() == values.size();

        std::vector<uint32_t> keptRows;
        std::vector<uint32_t> keptCols;
        keptRows.reserve(fullRows);
        keptCols.reserve(fullCols);
        for(uint32_t r = 0; r < fullRows; ++r)
        {
            if(!hideGround || !rowMeta[r].Ground)
            {
                keptRows.push_back(r);
            }
        }
        for(uint32_t c = 0; c < fullCols; ++c)
        {
            if(!hideGround || !colMeta[c].Ground)
            {
                keptCols.push_back(c);
            }
        }

        const uint32_t m = static_cast<uint32_t>(keptRows.size());
        const uint32_t n = static_cast<uint32_t>(keptCols.size());
        metrics.Rows = m;
        metrics.Cols = n;

        const bool useJacobiSvd = (kind == SimMatrixKind::JACOBIAN || kind == SimMatrixKind::AUGMENTED) && m <= MaxJacobianSvdDim && n <= MaxJacobianSvdDim;
        std::vector<double> sub;
        if(useJacobiSvd && m > 0 && n > 0)
        {
            sub.resize(static_cast<uint64_t>(m) * n, 0.0);
        }

        bool allFinite = true;
        for(uint32_t rr = 0; rr < m; ++rr)
        {
            const uint32_t r = keptRows[rr];
            for(uint32_t cc = 0; cc < n; ++cc)
            {
                const uint32_t c = keptCols[cc];
                const uint64_t fullIdx = static_cast<uint64_t>(r) * fullCols + c;
                const double v = values[fullIdx];
                if(IsMatrixStructural(kind, r, c))
                {
                    metrics.StructuralNonZeros++;
                }
                if(!std::isfinite(v))
                {
                    allFinite = false;
                    continue;
                }
                const double av = std::fabs(v);
                if(av > NonZeroThreshold)
                {
                    metrics.NonZeros++;
                }
                if(av > metrics.MaxAbs)
                {
                    metrics.MaxAbs = av;
                }
                if(hasPrev)
                {
                    const double pv = (*previousValues)[fullIdx];
                    if(std::isfinite(pv))
                    {
                        const double dv = std::fabs(v - pv);
                        if(dv > metrics.MaxDelta)
                        {
                            metrics.MaxDelta = dv;
                        }
                    }
                }
                if(!sub.empty())
                {
                    sub[static_cast<uint64_t>(rr) * n + cc] = v;
                }
            }
        }

        if(kind == SimMatrixKind::MASS)
        {
            if(!allFinite)
            {
                return metrics;
            }
            metrics.SvdComputed = true;
            if(m == 0)
            {
                metrics.PositiveDefinite = false;
                return metrics;
            }
            double minAbs = std::numeric_limits<double>::infinity();
            double maxAbs = 0.0;
            double trace = 0.0;
            bool allPos = true;
            for(uint32_t rr = 0; rr < m; ++rr)
            {
                const uint32_t idx = keptRows[rr];
                const double d = values[static_cast<uint64_t>(idx) * fullCols + idx];
                trace += d;
                if(!(d > ZeroSingularThreshold))
                {
                    allPos = false;
                }
                const double ad = std::fabs(d);
                minAbs = std::min(minAbs, ad);
                maxAbs = std::max(maxAbs, ad);
            }
            const double tol = maxAbs > ZeroSingularThreshold ? static_cast<double>(m) * RankTolFactor * maxAbs : 0.0;
            uint32_t rank = 0;
            if(maxAbs > ZeroSingularThreshold)
            {
                for(uint32_t rr = 0; rr < m; ++rr)
                {
                    const uint32_t idx = keptRows[rr];
                    const double ad = std::fabs(values[static_cast<uint64_t>(idx) * fullCols + idx]);
                    if(ad > tol)
                    {
                        ++rank;
                    }
                }
            }
            metrics.Rank = rank;
            metrics.Trace = trace;
            metrics.PositiveDefinite = allPos;
            metrics.MaxSingularValue = maxAbs;
            metrics.MinSingularValue = minAbs;
            metrics.ConditionNumber = minAbs > ZeroSingularThreshold ? maxAbs / minAbs : std::numeric_limits<double>::infinity();
            return metrics;
        }

        if(kind == SimMatrixKind::FORCES)
        {
            double sumQe2 = 0.0;
            double sumQc2 = 0.0;
            double sumQnet2 = 0.0;
            for(uint32_t r : keptRows)
            {
                const uint64_t base = static_cast<uint64_t>(r) * 4u;
                const double qe = values[base + 0u];
                const double qc = values[base + 1u];
                const double qnet = values[base + 2u];
                if(std::isfinite(qe))
                {
                    sumQe2 += qe * qe;
                }
                if(std::isfinite(qc))
                {
                    sumQc2 += qc * qc;
                }
                if(std::isfinite(qnet))
                {
                    sumQnet2 += qnet * qnet;
                }
            }
            metrics.NormQe = std::sqrt(sumQe2);
            metrics.NormQc = std::sqrt(sumQc2);
            metrics.NormQnet = std::sqrt(sumQnet2);
            return metrics;
        }

        if(kind == SimMatrixKind::CONSTRAINT_RHS)
        {
            double sumGamma2 = 0.0;
            double sumQdStab2 = 0.0;
            for(uint32_t r : keptRows)
            {
                const uint64_t base = static_cast<uint64_t>(r) * 6u;
                const double cVal = values[base + 0u];
                const double cdVal = values[base + 2u];
                const double gammaVal = values[base + 3u];
                const double qdStab = values[base + 4u];
                if(std::isfinite(cVal))
                {
                    metrics.MaxPosError = std::max(metrics.MaxPosError, std::fabs(cVal));
                }
                if(std::isfinite(cdVal))
                {
                    metrics.MaxVelError = std::max(metrics.MaxVelError, std::fabs(cdVal));
                }
                if(std::isfinite(gammaVal))
                {
                    sumGamma2 += gammaVal * gammaVal;
                }
                if(std::isfinite(qdStab))
                {
                    sumQdStab2 += qdStab * qdStab;
                }
            }
            metrics.NormGamma = std::sqrt(sumGamma2);
            metrics.NormQdStab = std::sqrt(sumQdStab2);
            return metrics;
        }

        if(kind == SimMatrixKind::SYSTEM_RHS)
        {
            double sumRhs2 = 0.0;
            double sumSol2 = 0.0;
            for(uint32_t r : keptRows)
            {
                const uint64_t base = static_cast<uint64_t>(r) * 3u;
                const double rhs = values[base + 0u];
                const double sol = values[base + 1u];
                const double res = values[base + 2u];
                if(std::isfinite(rhs))
                {
                    sumRhs2 += rhs * rhs;
                }
                if(std::isfinite(sol))
                {
                    sumSol2 += sol * sol;
                }
                if(std::isfinite(res))
                {
                    metrics.MaxSolveResidual = std::max(metrics.MaxSolveResidual, std::fabs(res));
                }
            }
            metrics.NormRhs = std::sqrt(sumRhs2);
            metrics.NormSol = std::sqrt(sumSol2);
            return metrics;
        }

        // JACOBIAN & AUGMENTED: Jacobi SVD when within MaxJacobianSvdDim.
        if(!useJacobiSvd || !allFinite)
        {
            return metrics;
        }
        metrics.SvdComputed = true;
        if(m == 0 || n == 0)
        {
            metrics.Rank = 0;
            metrics.DegreesOfFreedom = n;
            metrics.RedundantConstraints = m;
            return metrics;
        }

        std::vector<double> singularValues;
        computeSingularValuesJacobi(sub, m, n, singularValues);
        const double sigmaMax = singularValues.front();
        const double sigmaMin = singularValues.back();
        const double tol = sigmaMax > ZeroSingularThreshold ? static_cast<double>(std::max(m, n)) * RankTolFactor * sigmaMax : 0.0;
        uint32_t rank = 0;
        if(sigmaMax > ZeroSingularThreshold)
        {
            for(double sv : singularValues)
            {
                if(sv > tol)
                {
                    ++rank;
                }
            }
        }
        metrics.Rank = rank;
        if(kind == SimMatrixKind::JACOBIAN)
        {
            metrics.DegreesOfFreedom = n >= rank ? n - rank : 0;
            metrics.RedundantConstraints = m >= rank ? m - rank : 0;
        }
        metrics.MaxSingularValue = sigmaMax;
        metrics.MinSingularValue = sigmaMin;
        metrics.ConditionNumber = sigmaMin > ZeroSingularThreshold ? sigmaMax / sigmaMin : std::numeric_limits<double>::infinity();
        return metrics;
    }
}
