#include "Controller.hpp"
#include "FurutaPendulum.hpp"
#include "Visualizer.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <mutex>
#include <thread>

std::atomic<bool> visualizer_running(true);
double maximum_torque = 0.0;
double maximum_rotation_speed = 0.0;
void run_controller(Controller &controller)
{
  while (visualizer_running)
  {
    controller.computeOptimalTorque();
    // sleep for 0.01 seconds to simulate real-time control loop
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

void run_simulation(FurutaPendulum &pendulum, Controller &controller)
{
  double dt = 0.001;
  auto last_time = std::chrono::system_clock::now();
  while (visualizer_running)
  {
    const double motor_torque =
        std::clamp(controller.getTorque(), -0.09948 * 5.0, 0.09948 * 5.0); // Use the computed optimal torque
    const double arm_distubance_torque = 0.0;                              // No disturbance for now
    double pendulum_distubance_torque = 0.0;                               // No disturbance for
    pendulum_distubance_torque += 0.1 * (static_cast<double>(rand()) / RAND_MAX - 0.5); // Random disturbance torque
    const auto current_time = std::chrono::system_clock::now();
    const std::chrono::duration<double> elapsed_time_to_last_update = current_time - last_time;
    last_time = current_time;
    for (int i = 0; i < elapsed_time_to_last_update.count() / dt; ++i)
    {
      pendulum.update(motor_torque, arm_distubance_torque, pendulum_distubance_torque, dt);
    }
    if (fabs(motor_torque) > maximum_torque)
    {
      maximum_torque = fabs(motor_torque);
    }
    const double current_rotation_speed = fabs(pendulum.getState().arm_angular_velocity);
    if (current_rotation_speed > maximum_rotation_speed)
    {
      maximum_rotation_speed = current_rotation_speed;
    }
    std::cout << "Maximum Torque: " << maximum_torque << " Nm, Maximum Rotation Speed: " << maximum_rotation_speed
              << " rad/s" << std::endl;
    // sleep for 0.01 seconds to simulate real-time
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

int main()
{
  Parameters params = {
      0.1,    0.2, 0.2, 0.1, 0.05, 9.81, 0.01, 1e-4, 1e-4, 1e-2, 1e-3, -160.0 / 180.0 * M_PI, 160.0 / 180.0 * M_PI,
      5000.0, 30.0};
  FurutaPendulum pendulum(params, {0.0, M_PI, 0.0, 0.0});
  Controller controller(pendulum);
  std::thread controller_thread(run_controller, std::ref(controller));
  std::thread simulation_thread(run_simulation, std::ref(pendulum), std::ref(controller));
  Visualizer visualizer(pendulum);
  // Run visualization on main thread (raylib requirement)
  visualizer.showSimulation();
  // Signal simulation thread to stop
  visualizer_running = false;
  simulation_thread.join();
  controller_thread.join();
  return 0;
}