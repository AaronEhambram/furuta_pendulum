#ifndef PARAMETERS_HPP
#define PARAMETERS_HPP

struct Parameters
{
  float arm_length = 0.1f;
  float pendulum_length = 0.2f;
  float arm_mass = 0.157f;
  float pendulum_mass = 0.014f;
  float pendulum_end_mass = 0.089f;
  float gravity = 9.81f;
  float center_pillar_inertia = 0.000748f;
  float arm_viscouse_friction = 1e-4f;
  float pendulum_viscouse_friction = 1e-3f;
  float arm_coulomb_friction = 1e-2f;
  float pendulum_coulomb_friction = 1e-3f;
  float arm_angle_min = -150.0f;
  float arm_angle_max = 150.0f;
  float max_motor_torque = 0.36;
  float max_balancing_angle = 25.0f;
};

#endif // PARAMETERS_HPP
