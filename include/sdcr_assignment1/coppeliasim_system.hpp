#ifndef SDCR_ASSIGNMENT1__COPPELIASIM_SYSTEM_HPP_
#define SDCR_ASSIGNMENT1__COPPELIASIM_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

class RemoteAPIClient;   // forward declaration: ZeroMQ stays out of the header

namespace sdcr_assignment1 { class SimWorker; }   // runs the ZeroMQ calls with a timeout (.cpp)

namespace sdcr_assignment1
{

// ros2_control hardware interface for the UR5e cell simulated in CoppeliaSim,
// talking to the simulator over the ZeroMQ remote API.
// Adapted from the course tutorial plugin bubble_rob_control::BubbleRobSystem (Part 5).
class CoppeliaSimSystem : public hardware_interface::SystemInterface
{
public:
  CoppeliaSimSystem();
  ~CoppeliaSimSystem() override;   // defined in the .cpp, where RemoteAPIClient is complete

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;

  // Controller switching: prepare = validate (may reject), perform = commit.
  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override;
  hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  // Which command interface of a joint is claimed by a controller.
  enum class Mode { kNone, kPosition, kVelocity };

  struct Joint
  {
    std::string name;              // URDF joint name
    std::string sim_path;          // CoppeliaSim object path
    bool has_velocity{false};      // arm: true; gripper: position only
    int64_t handle{-1};
    double initial_position{0.0};  // from <param name="initial_value"> = home pose
    double position{0.0};          // state  "<name>/position"
    double velocity{0.0};          // state  "<name>/velocity"
    double position_command{0.0};  // command "<name>/position"
    double velocity_command{0.0};  // command "<name>/velocity"
    Mode mode{Mode::kNone};        // mode used by write()
    Mode requested_mode{Mode::kNone};  // result of prepare_command_mode_switch()
  };

  struct WrenchSensor
  {
    std::string name;              // URDF sensor name
    std::string sim_path;          // CoppeliaSim force sensor path
    int64_t handle{-1};
    std::array<double, 6> values{};  // force.x/y/z [N], torque.x/y/z [N m]
  };

  // Logs a lost connection once and returns ERROR (read()/write() after a failed call).
  hardware_interface::return_type fail(const char * where, const std::string & why);

  // Filled in on_init() and never resized afterwards: ros2_control keeps
  // pointers to the doubles inside them.
  std::vector<Joint> joints_;
  std::vector<WrenchSensor> sensors_;

  // Set by perform_command_mode_switch(), consumed by write(): all simulator calls
  // stay in the read()/write() thread (the ZeroMQ client is not thread-safe).
  std::atomic<bool> mode_change_pending_{false};

  std::unique_ptr<SimWorker> worker_;   // owns the ZeroMQ client and its thread
  bool comm_failed_{false};             // set after the first failed/timed-out call
  std::string io_script_path_{"/world_visual/sdcr_io"};  // customization script with batched I/O
  int64_t io_script_{-1};
  rclcpp::Logger logger_{rclcpp::get_logger("CoppeliaSimSystem")};

  std::string host_{"localhost"};
  int port_{23000};
  double time_step_{0.01};   // s; must equal 1 / controller_manager update_rate
  bool lockstep_{true};
  double timeout_{1.0};      // s; longest wait for one answer from CoppeliaSim
};

}  // namespace sdcr_assignment1

#endif  // SDCR_ASSIGNMENT1__COPPELIASIM_SYSTEM_HPP_
