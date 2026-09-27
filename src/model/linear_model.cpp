#include "model/linear_model.hpp"

namespace uav_mpc::model {

StateMatrix stateTransition(double dt_seconds) noexcept {
  StateMatrix matrix = StateMatrix::Zero();
  matrix.template block<3, 3>(0, 0).setIdentity();
  matrix.template block<3, 3>(0, 3) = dt_seconds * Eigen::Matrix3d::Identity();
  matrix.template block<3, 3>(0, 6) = (0.5 * dt_seconds * dt_seconds) * Eigen::Matrix3d::Identity();
  matrix.template block<3, 3>(3, 3).setIdentity();
  matrix.template block<3, 3>(3, 6) = dt_seconds * Eigen::Matrix3d::Identity();
  matrix.template block<3, 3>(6, 6).setIdentity();
  return matrix;
}

InputMatrix inputTransition(double dt_seconds) noexcept {
  InputMatrix matrix = InputMatrix::Zero();
  const double dt_squared = dt_seconds * dt_seconds;
  matrix.template block<3, 3>(0, 0) = (dt_squared * dt_seconds / 6.0) * Eigen::Matrix3d::Identity();
  matrix.template block<3, 3>(3, 0) = (0.5 * dt_squared) * Eigen::Matrix3d::Identity();
  matrix.template block<3, 3>(6, 0) = dt_seconds * Eigen::Matrix3d::Identity();
  return matrix;
}

}  // namespace uav_mpc::model
