#pragma once

#include "types.hpp"

#include <optional>
#include <vector>

namespace quadruped::mpc {

using State = Eigen::Matrix<double, 6, 1>;  // px, pz, pitch, vx, vz, wy
using Force = Eigen::Matrix<double, 8, 1>;  // FL, FR, RL, RR，每足 Fx, Fz
using MatA = Eigen::Matrix<double, 6, 6>;
using MatB = Eigen::Matrix<double, 6, 8>;
using Arms = std::array<Vec2, kMaxLegs>;

struct StepModel {
    MatA A;
    MatB B;
    State c;
};

// 力臂和地面对足端的反力均用预测坐标系的 x-z 分量表达。
StepModel makeStep(double dt, double mass, double Iyy, const Arms& arms);

struct Prediction {
    Eigen::VectorXd freeState;  // 足端力为零时各步的状态，含重力
    Eigen::MatrixXd forceMap;  // X = freeState + forceMap * U
};

Prediction buildPrediction(const std::vector<StepModel>& steps, const State& x0);

struct Contact {
    bool active = false;
    double friction = 0.0;
    Mat2 forceToTorque = Mat2::Zero();
    Vec2 torqueBias = Vec2::Zero();  // 关节侧，rear、front 顺序
};

struct StageReference {
    State nextState = State::Zero();
    Force force = Force::Zero();
    std::array<Contact, kMaxLegs> contacts;
};

struct QuadraticProgram {
    Eigen::MatrixXd H;
    Eigen::VectorXd h;
    Eigen::MatrixXd G;
    Eigen::VectorXd lower;
    Eigen::VectorXd upper;
};

Mat2 groundReactionToTorque(const Mat2& J, const Eigen::Matrix3d& bodyToPrediction);

// 最小化 0.5 * Uᵀ H U + hᵀ U，满足 lower <= G * U <= upper。
QuadraticProgram buildQp(const Prediction& prediction,
                         const std::vector<StageReference>& reference,
                         const State& stateWeights, const Force& forceWeights,
                         double jointTorqueLimit);

#ifdef QUADRUPED_WITH_OSQP
std::optional<Eigen::VectorXd> solveQp(const QuadraticProgram& qp);
#endif

}  // namespace quadruped::mpc
