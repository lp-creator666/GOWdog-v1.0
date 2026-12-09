#include "mpc.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace quadruped::mpc {

StepModel makeStep(double dt, double mass, double Iyy, const Arms& arms) {
    Eigen::Matrix<double, 3, 8> D;
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        const double rx = arms[leg].x();
        const double rz = arms[leg].y();
        D.block<3, 2>(0, 2 * leg) <<
            1.0 / mass, 0.0,
            0.0, 1.0 / mass,
            rz / Iyy, -rx / Iyy;
    }

    StepModel model;
    model.A = MatA::Identity();
    model.A.block<3, 3>(0, 3) = dt * Eigen::Matrix3d::Identity();
    model.B.topRows<3>()    = 0.5 * dt * dt * D;
    model.B.bottomRows<3>() = dt * D;

    model.c.setZero();
    model.c(1) = -0.5 * 9.81 * dt * dt;  // 重力对 pz 的影响
    model.c(4) = -9.81 * dt;             // 重力对 vz 的影响
    return model;
}

Prediction buildPrediction(const std::vector<StepModel>& steps, const State& x0) {
    const Eigen::Index horizon = steps.size();
    Prediction prediction{Eigen::VectorXd::Zero(6 * horizon),
                          Eigen::MatrixXd::Zero(6 * horizon, 8 * horizon)};

    State freeState = x0;
    for (Eigen::Index k = 0; k < horizon; ++k) {
        const auto& step = steps[k];
        const Eigen::Index row = 6 * k;
        const Eigen::Index col = 8 * k;
        freeState = (step.A * freeState + step.c).eval();
        prediction.freeState.segment<6>(row) = freeState;
        if (k > 0) {
            prediction.forceMap.block(row, 0, 6, col) =
                step.A * prediction.forceMap.block(row - 6, 0, 6, col);
        }
        prediction.forceMap.block<6, 8>(row, col) = step.B;
    }
    return prediction;
}

Mat2 groundReactionToTorque(const Mat2& J, const Eigen::Matrix3d& bodyToPrediction) {
    Eigen::Matrix<double, 3, 2> sagittal;
    sagittal << 1.0, 0.0,
                0.0, 0.0,
                0.0, 1.0;
    return -J.transpose() * sagittal.transpose() * bodyToPrediction.transpose() * sagittal;
}

QuadraticProgram buildQp(const Prediction& prediction,
                         const std::vector<StageReference>& reference,
                         const State& stateWeights, const Force& forceWeights,
                         double jointTorqueLimit) {
    const Eigen::Index horizon = reference.size();
    const Eigen::Index numStates = 6 * horizon;
    const Eigen::Index numForces = 8 * horizon;
    if (horizon == 0 || prediction.freeState.size() != numStates ||
        prediction.forceMap.rows() != numStates || prediction.forceMap.cols() != numForces) {
        throw std::invalid_argument("MPC: prediction and reference horizons must match");
    }
    if (!stateWeights.allFinite() || !forceWeights.allFinite() ||
        stateWeights.minCoeff() < 0.0 || forceWeights.minCoeff() < 0.0 ||
        !std::isfinite(jointTorqueLimit) || jointTorqueLimit <= 0.0) {
        throw std::invalid_argument("MPC: invalid weights or joint torque limit");
    }

    constexpr int inactiveFootRows = 2;
    constexpr int activeFootRows = 5;
    Eigen::Index numConstraints = inactiveFootRows * kMaxLegs * horizon;
    for (const auto& stage : reference) {
        for (const auto& contact : stage.contacts) {
            if (contact.active) numConstraints += activeFootRows - inactiveFootRows;
        }
    }
    const double inf = std::numeric_limits<double>::infinity();
    QuadraticProgram qp;
    qp.G = Eigen::MatrixXd::Zero(numConstraints, numForces);
    qp.lower = Eigen::VectorXd::Constant(numConstraints, -inf);
    qp.upper = Eigen::VectorXd::Constant(numConstraints, inf);

    Eigen::VectorXd error = prediction.freeState;
    Eigen::VectorXd referenceForce(numForces);
    Eigen::Index nextRow = 0;
    for (Eigen::Index k = 0; k < horizon; ++k) {
        const auto& stage = reference[k];
        error.segment<6>(6 * k) -= stage.nextState;
        referenceForce.segment<8>(8 * k) = stage.force;

        for (int leg = 0; leg < kMaxLegs; ++leg) {
            const Contact& contact = stage.contacts[leg];
            const Eigen::Index row = nextRow;
            const Eigen::Index col = 8 * k + 2 * leg;
            nextRow += contact.active ? activeFootRows : inactiveFootRows;

            qp.G(row, col + 1) = 1.0;
            qp.lower(row) = 0.0;
            if (!contact.active) {
                qp.upper(row) = 0.0;
                qp.G(row + 1, col) = 1.0;
                qp.lower(row + 1) = qp.upper(row + 1) = 0.0;
                continue;
            }
            if (!std::isfinite(contact.friction) || contact.friction < 0.0) {
                throw std::invalid_argument("MPC: invalid contact friction");
            }

            qp.G.block<2, 2>(row + 1, col) <<
                1.0, -contact.friction,
               -1.0, -contact.friction;
            qp.upper.segment<2>(row + 1).setZero();
            qp.G.block<2, 2>(row + 3, col) = contact.forceToTorque;
            qp.lower.segment<2>(row + 3) = Vec2::Constant(-jointTorqueLimit) - contact.torqueBias;
            qp.upper.segment<2>(row + 3) = Vec2::Constant(jointTorqueLimit) - contact.torqueBias;
        }
    }

    const Eigen::VectorXd Q = stateWeights.replicate(horizon, 1);
    const Eigen::VectorXd R = forceWeights.replicate(horizon, 1);
    const auto& M = prediction.forceMap;
    qp.H = 2.0 * M.transpose() * Q.asDiagonal() * M;
    qp.H.diagonal() += 2.0 * R;
    qp.h = 2.0 * (M.transpose() * Q.cwiseProduct(error) - R.cwiseProduct(referenceForce));
    return qp;
}

}  // namespace quadruped::mpc
