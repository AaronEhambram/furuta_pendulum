#include "Controller.hpp"
#include <cmath>
#include <iostream>

Controller::Controller(FurutaPendulum &pendulum) : pendulum_(pendulum) { computeK(); }

void Controller::computeK()
{
  // Parameters
  const double &ma = pendulum_.getParameters().arm_mass;
  const double &mp = pendulum_.getParameters().pendulum_mass;
  const double &la = pendulum_.getParameters().arm_length;
  const double &lp = pendulum_.getParameters().pendulum_length;
  const double &g = pendulum_.getParameters().gravity;
  const double &J = pendulum_.getParameters().center_pillar_inertia;
  const double &M = pendulum_.getParameters().pendulum_end_mass;
  const double alpha = J + (M + 1.0 / 3.0 * ma + mp) * la * la;
  const double beta = (M + 1.0 / 3.0 * mp) * lp * lp;
  const double gamma = (M + 1.0 / 2.0 * mp) * la * lp;
  const double delta = (M + 1.0 / 2.0 * mp) * g * lp;

  // Initialize LQR Matrices
  Eigen::Matrix<double, 4U, 4U> A;
  Eigen::Matrix<double, 4U, 1U> B;
  Eigen::Matrix<double, 4U, 4U> Q;
  Eigen::Matrix<double, 1U, 1U> R;
  Eigen::Matrix<double, 4U, 4U> P;

  // Fill
  // R
  R << 1.0;
  // Q
  Q.row(0) << 0.01, 0.0, 0.0, 0.0; // 10
  Q.row(1) << 0.0, 0.1, 0.0, 0.0;
  Q.row(2) << 0.0, 0.0, 0.03, 0.0; // 3
  Q.row(3) << 0.0, 0.0, 0.0, 0.01;
  // A
  A.row(0) << 0.0, 0.0, 1.0, 0.0;
  A.row(1) << 0.0, 0.0, 0.0, 1.0;
  A.row(2) << 0.0, -delta * gamma / (alpha * beta - gamma * gamma), 0.0, 0.0;
  A.row(3) << 0.0, alpha * delta / (alpha * beta - gamma * gamma), 0.0, 0.0;
  // B
  B.row(0) << 0.0;
  B.row(1) << 0.0;
  B.row(2) << beta / (alpha * beta - gamma * gamma);
  B.row(3) << -gamma / (alpha * beta - gamma * gamma);

  // Determine P by solving the algebraic Riccati equation (ARE) using Vaughan's method
  // 1. Compute the Hamiltonian matrix H
  Eigen::Matrix<double, 8U, 8U> H;
  H.block<4, 4>(0, 0) = A;
  H.block<4, 4>(0, 4) = -B * R.inverse() * B.transpose();
  H.block<4, 4>(4, 0) = -Q;
  H.block<4, 4>(4, 4) = -A.transpose();
  // 2. Compute the eigenvalues and eigenvectors of H
  Eigen::ComplexEigenSolver<Eigen::Matrix<double, 8U, 8U>> ces;
  ces.compute(H);
  Eigen::Matrix<std::complex<double>, 8U, 8U> eigenvectors = ces.eigenvectors();
  Eigen::Matrix<std::complex<double>, 8U, 1U> eigenvalues = ces.eigenvalues();
  // 3. Select the stable eigenvalues and corresponding eigenvectors
  Eigen::Matrix<std::complex<double>, 8U, 4U> V;
  int count = 0;
  for (int i = 0; i < 8; ++i)
  {
    if (eigenvalues(i).real() < 0)
    {
      V.col(count) = eigenvectors.col(i);
      ++count;
    }
  }
  // Safety net check to ensure we have exactly 4 stable eigenvalues
  if (count != 4)
  {
    std::cerr << "Error: Expected 4 stable eigenvalues, but found " << count << std::endl;
  }
  // 4. Partition V into V1 and V2
  Eigen::Matrix<std::complex<double>, 4U, 4U> V1 = V.block<4, 4>(0, 0);
  Eigen::Matrix<std::complex<double>, 4U, 4U> V2 = V.block<4, 4>(4, 0);
  // 5. Compute P
  Eigen::Matrix<std::complex<double>, 4U, 4U> P_complex = V2 * V1.inverse();
  P = P_complex.real();
  // 6. Compute K
  K_ = R.inverse() * B.transpose() * P;
  std::cout << "LQR gain matrix K: " << std::endl << K_ << std::endl;
}

double Controller::lqrControlLaw()
{
  const double &b_phi = pendulum_.getParameters().arm_viscouse_friction;
  const double &tau_c_phi = pendulum_.getParameters().arm_coulomb_friction;

  // Determine friction torques
  const double &phi_dot = pendulum_.getState().arm_angular_velocity;
  const double epsilon = 0.05;
  double soft_sign = phi_dot / (std::abs(phi_dot) + epsilon);
  const double phi_friction = b_phi * phi_dot + tau_c_phi * soft_sign;

  // Compute the optimal torque using the LQR control law
  Eigen::Matrix<double, 4U, 1U> state_vector;
  state_vector << pendulum_.getState().arm_angle, pendulum_.getState().pendulum_angle,
      pendulum_.getState().arm_angular_velocity, pendulum_.getState().pendulum_angular_velocity;
  const double optimal_torque = -K_ * state_vector + phi_friction;
  return optimal_torque;
}

double Controller::energyBasedControlLaw()
{
  const double &ma = pendulum_.getParameters().arm_mass;
  const double &mp = pendulum_.getParameters().pendulum_mass;
  const double &la = pendulum_.getParameters().arm_length;
  const double &lp = pendulum_.getParameters().pendulum_length;
  const double &g = pendulum_.getParameters().gravity;
  const double &J = pendulum_.getParameters().center_pillar_inertia;
  const double &M = pendulum_.getParameters().pendulum_end_mass;
  const double &b_phi = pendulum_.getParameters().arm_viscouse_friction;
  const double &b_theta = pendulum_.getParameters().pendulum_viscouse_friction;
  const double &tau_c_phi = pendulum_.getParameters().arm_coulomb_friction;
  const double &tau_c_theta = pendulum_.getParameters().pendulum_coulomb_friction;

  const double &phi = pendulum_.getState().arm_angle;
  const double &theta = pendulum_.getState().pendulum_angle;
  const double &phi_dot = pendulum_.getState().arm_angular_velocity;
  const double &theta_dot = pendulum_.getState().pendulum_angular_velocity;

  const double &phi_min = pendulum_.getParameters().arm_angle_min;
  const double &phi_max = pendulum_.getParameters().arm_angle_max;

  // If the pendulum is close to the upright position and not moving much, apply a small torque to kick it up
  if (fabs(theta - M_PI) < 0.01 && fabs(theta_dot) < 0.01)
  {
    return 0.5;
  }

  const double sin_theta = sin(theta);
  const double cos_theta = cos(theta);
  const double sin_sqr_theta = sin_theta * sin_theta;
  const double cos_sqr_theta = cos_theta * cos_theta;

  const double alpha = J + (M + 1.0 / 3.0 * ma + mp) * la * la;
  const double beta = (M + 1.0 / 3.0 * mp) * lp * lp;
  const double gamma = (M + 1.0 / 2.0 * mp) * la * lp;
  const double delta = (M + 1.0 / 2.0 * mp) * g * lp;

  const double Jp = (1.0 / 3.0 * mp + M) * lp * lp;

  const double E = 0.5 * Jp * theta_dot * theta_dot + (0.5 * mp + M) * lp * g * (cos_theta - 1.0);
  const double E_desired = 0.0;
  const double k = 10.0; // Energy gain
  const double energy_error = E - E_desired;
  const double energy_sign =
      (energy_error > 0 && energy_error < 1.0) ? 1.0 : ((energy_error < 0 && energy_error > -1.0) ? -1.0 : 0.0);
  double phi_dot_dot_desired = k * energy_sign * theta_dot * cos_theta;
  const double phi_friction = b_phi * phi_dot + tau_c_phi * (phi_dot > 0 ? 1 : (phi_dot < 0 ? -1 : 0));

  if (phi <= phi_min)
  {
    phi_dot_dot_desired = phi_dot_dot_desired < 0 ? 0 : phi_dot_dot_desired; // Prevent further negative acceleration
  }
  else if (phi >= phi_max)
  {
    phi_dot_dot_desired = phi_dot_dot_desired > 0 ? 0 : phi_dot_dot_desired; // Prevent further positive acceleration
  }

  const double theta_friction = b_theta * theta_dot + tau_c_theta * (theta_dot > 0 ? 1 : (theta_dot < 0 ? -1 : 0));
  const double optimal_torque =
      phi_dot_dot_desired * (alpha + beta * sin_sqr_theta - gamma * gamma / beta * cos_sqr_theta) + phi_friction +
      sin_theta * (cos_theta * (gamma * delta / beta + gamma * cos_theta * phi_dot * phi_dot +
                                2.0 * beta * phi_dot * theta_dot) -
                   gamma * theta_dot * theta_dot) -
      gamma / beta * cos_theta * theta_friction;
  return optimal_torque;
}

void Controller::computeOptimalTorque()
{
  const double &theta = pendulum_.getState().pendulum_angle;
  double optimal_torque{0.0};
  if (fabs(theta) > 20.0 / 180.0 * M_PI)
  {
    // If the pendulum is more than 15 degrees away from upright, use energy-based control
    optimal_torque = energyBasedControlLaw();
  }
  else
  {
    // Otherwise, use LQR control
    optimal_torque = lqrControlLaw();
  }
  torque_mutex_.lock();
  optimal_torque_ = optimal_torque;
  torque_mutex_.unlock();
}

double Controller::getTorque()
{
  torque_mutex_.lock();
  double torque = optimal_torque_;
  torque_mutex_.unlock();
  return torque;
}
