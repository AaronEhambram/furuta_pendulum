#ifndef CONTROLLER_HPP
#define CONTROLLER_HPP

#include "FurutaPendulum.hpp"
#include <Eigen/Dense>
#include <mutex>

class Controller
{
public:
  Controller(FurutaPendulum &pendulum);
  void computeOptimalTorque();
  double getTorque();

private:
  void computeK();
  double energyBasedControlLaw();
  double lqrControlLaw();
  Eigen::Matrix<double, 1U, 4U> K_;
  FurutaPendulum &pendulum_;
  double optimal_torque_;
  std::mutex torque_mutex_;
};

#endif // CONTROLLER_HPP
