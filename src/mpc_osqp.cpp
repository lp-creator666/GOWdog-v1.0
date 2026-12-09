#include "mpc.hpp"

#if defined(QUADRUPED_WITH_OSQP)

#include <Eigen/SparseCore>
#include <osqp.h>

#include <algorithm>
#include <memory>

namespace quadruped::mpc {
namespace {

using SolverMatrix = Eigen::SparseMatrix<OSQPFloat, Eigen::ColMajor, OSQPInt>;
using SolverVector = Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>;

OSQPCscMatrix csc(SolverMatrix& matrix) {
    matrix.makeCompressed();
    OSQPCscMatrix result{};
    OSQPCscMatrix_set_data(&result, matrix.rows(), matrix.cols(), matrix.nonZeros(),
                           matrix.valuePtr(), matrix.innerIndexPtr(), matrix.outerIndexPtr());
    return result;
}

SolverVector solverBounds(const Eigen::VectorXd& bounds) {
    return bounds.unaryExpr([](double value) {
        const double inf = static_cast<double>(OSQP_INFTY);
        return static_cast<OSQPFloat>(std::clamp(value, -inf, inf));
    });
}

}  // namespace

std::optional<Eigen::VectorXd> solveQp(const QuadraticProgram& qp) {
    const Eigen::Index variables = qp.h.size();
    const Eigen::Index constraints = qp.G.rows();
    if (variables == 0 || qp.H.rows() != variables || qp.H.cols() != variables ||
        qp.G.cols() != variables || qp.lower.size() != constraints ||
        qp.upper.size() != constraints || !qp.H.allFinite() || !qp.h.allFinite() ||
        !qp.G.allFinite() || !(qp.lower.array() <= qp.upper.array()).all()) {
        return std::nullopt;
    }

    const Eigen::MatrixXd upperH = qp.H.triangularView<Eigen::Upper>();
    SolverMatrix P = upperH.cast<OSQPFloat>().sparseView();
    SolverMatrix A = qp.G.cast<OSQPFloat>().sparseView();
    auto osqpP = csc(P);
    auto osqpA = csc(A);
    const SolverVector q = qp.h.cast<OSQPFloat>();
    const SolverVector lower = solverBounds(qp.lower);
    const SolverVector upper = solverBounds(qp.upper);

    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;
    settings.eps_abs = 1e-7;
    settings.eps_rel = 1e-7;

    OSQPSolver* raw = nullptr;
    const auto setup = osqp_setup(&raw, &osqpP, q.data(), &osqpA, lower.data(), upper.data(),
                                  constraints, variables, &settings);
    const std::unique_ptr<OSQPSolver, decltype(&osqp_cleanup)> solver(raw, osqp_cleanup);
    if (setup != 0 || osqp_solve(solver.get()) != 0 || solver->info->status_val != OSQP_SOLVED) {
        return std::nullopt;
    }

    Eigen::VectorXd forces = Eigen::Map<const SolverVector>(solver->solution->x, variables).cast<double>();
    const Eigen::VectorXd applied = qp.G * forces;
    constexpr double tolerance = 1e-4;
    if (!forces.allFinite() || !(applied.array() >= qp.lower.array() - tolerance).all() ||
        !(applied.array() <= qp.upper.array() + tolerance).all()) {
        return std::nullopt;
    }
    return forces;
}

}  // namespace quadruped::mpc

#endif
