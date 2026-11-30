#include "sdcr_assignment1/coppeliasim_system.hpp"

#include <cmath>
#include <map>
#include <stdexcept>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "RemoteAPIClient.h"

namespace sdcr_assignment1
{
using hardware_interface::CallbackReturn;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;

namespace
{
// "elbow_joint/position" -> {"elbow_joint", "position"}
std::pair<std::string, std::string> split_interface(const std::string & full)
{
  const auto slash = full.rfind('/');
  if (slash == std::string::npos) {
    return {full, ""};
  }
  return {full.substr(0, slash), full.substr(slash + 1)};
}

const char * to_string(int mode)
{
  switch (mode) {
    case 0: return "none";
    case 1: return "position";
    default: return "velocity";
  }
}
}  // namespace

CoppeliaSimSystem::CoppeliaSimSystem() = default;
CoppeliaSimSystem::~CoppeliaSimSystem() = default;

CallbackReturn CoppeliaSimSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto & hw = info_.hardware_parameters;
  const auto param = [&hw](const std::string & key, const std::string & fallback) {
      const auto it = hw.find(key);
      return it == hw.end() ? fallback : it->second;
    };
  try {
    host_ = param("host", "localhost");
    port_ = std::stoi(param("port", "23000"));
    time_step_ = std::stod(param("time_step", "0.01"));
    lockstep_ = param("lockstep", "true") == "true";
    io_script_path_ = param("io_script", io_script_path_);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Bad hardware parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  for (const auto & j : info_.joints) {
    // Supported interface sets: arm = {position, velocity}, gripper = {position}.
    bool cmd_pos = false;
    bool cmd_vel = false;
    for (const auto & ci : j.command_interfaces) {
      if (ci.name == HW_IF_POSITION) {
        cmd_pos = true;
      } else if (ci.name == HW_IF_VELOCITY) {
        cmd_vel = true;
      } else {
        RCLCPP_FATAL(logger_, "Joint '%s': unsupported command interface '%s'",
          j.name.c_str(), ci.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!cmd_pos) {
      RCLCPP_FATAL(logger_, "Joint '%s' needs a position command interface", j.name.c_str());
      return CallbackReturn::ERROR;
    }

    Joint joint;
    joint.name = j.name;
    joint.has_velocity = cmd_vel;
    const auto path = j.parameters.find("sim_path");
    joint.sim_path = path != j.parameters.end() ? path->second : "/world_visual/" + j.name;

    // Home pose: initial_value of the position state interface (from initial_positions.yaml).
    for (const auto & si : j.state_interfaces) {
      if (si.name == HW_IF_POSITION && !si.initial_value.empty()) {
        joint.initial_position = std::stod(si.initial_value);
      }
    }
    joints_.push_back(joint);
  }

  for (const auto & s : info_.sensors) {
    if (s.state_interfaces.size() != 6) {
      RCLCPP_FATAL(logger_, "Sensor '%s' needs 6 state interfaces (force.xyz, torque.xyz)",
        s.name.c_str());
      return CallbackReturn::ERROR;
    }
    const auto path = s.parameters.find("sim_path");
    if (path == s.parameters.end()) {
      RCLCPP_FATAL(logger_, "Sensor '%s' has no 'sim_path' parameter", s.name.c_str());
      return CallbackReturn::ERROR;
    }
    sensors_.push_back(WrenchSensor{s.name, path->second, -1, {}});
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> CoppeliaSimSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j.name, HW_IF_POSITION, &j.position);
    if (j.has_velocity) {
      out.emplace_back(j.name, HW_IF_VELOCITY, &j.velocity);
    }
  }
  static const char * kWrench[6] = {"force.x", "force.y", "force.z",
    "torque.x", "torque.y", "torque.z"};
  for (auto & s : sensors_) {
    for (size_t i = 0; i < 6; ++i) {
      out.emplace_back(s.name, kWrench[i], &s.values[i]);
    }
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> CoppeliaSimSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (auto & j : joints_) {
    out.emplace_back(j.name, HW_IF_POSITION, &j.position_command);
    if (j.has_velocity) {
      out.emplace_back(j.name, HW_IF_VELOCITY, &j.velocity_command);
    }
  }
  return out;
}

CallbackReturn CoppeliaSimSystem::on_configure(const rclcpp_lifecycle::State &)
{
  // TODO(step 4.5): bounded wait - the first ZeroMQ call blocks if CoppeliaSim is not running.
  try {
    client_ = std::make_unique<RemoteAPIClient>(host_, port_);
    auto sim = client_->getObject().sim();
    for (auto & j : joints_) {
      j.handle = sim.getObject(j.sim_path);
    }
    for (auto & s : sensors_) {
      s.handle = sim.getObject(s.sim_path);
    }
    // Batched I/O: give the scene script the joint order once.
    io_script_ = sim.getObject(io_script_path_);
    json paths = json::array();
    for (const auto & j : joints_) {
      paths.push_back(j.sim_path);
    }
    json args = json::array();
    args.push_back(paths);
    args.push_back(sensors_.empty() ? std::string() : sensors_.front().sim_path);
    json n = sim.callScriptFunction("sdcr_init", io_script_, args);
    if (n.is_array() && n.size() == 1) {
      json first = n[0];   // copy first: n = n[0] would free n while reading from it
      n = std::move(first);   // a single Lua return value may arrive wrapped in a list
    }
    if (n.as<int64_t>() != static_cast<int64_t>(joints_.size())) {
      RCLCPP_FATAL(logger_, "sdcr_init in '%s' found %lld joints, expected %zu",
        io_script_path_.c_str(), static_cast<long long>(n.as<int64_t>()), joints_.size());
      return CallbackReturn::ERROR;
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Cannot reach CoppeliaSim at %s:%d or find an object: %s",
      host_.c_str(), port_, e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Connected to CoppeliaSim at %s:%d (%zu joints, %zu sensors)",
    host_.c_str(), port_, joints_.size(), sensors_.size());
  return CallbackReturn::SUCCESS;
}

void CoppeliaSimSystem::apply_mode_to_sim(const Joint & j)
{
  auto sim = client_->getObject().sim();
  if (j.mode == Mode::kVelocity) {
    sim.setObjectInt32Param(j.handle, sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity);
    sim.setJointTargetVelocity(j.handle, 0.0);
  } else {
    // kPosition, and kNone = nobody commands the joint: hold the measured position.
    sim.setObjectInt32Param(j.handle, sim.jointintparam_dynctrlmode, sim.jointdynctrl_position);
    sim.setJointTargetPosition(j.handle, j.position);
  }
}

CallbackReturn CoppeliaSimSystem::on_activate(const rclcpp_lifecycle::State &)
{
  try {
    auto sim = client_->getObject().sim();
    if (sim.getSimulationState() != sim.simulation_stopped) {
      RCLCPP_FATAL(logger_, "CoppeliaSim simulation is running: stop it (do not press Play), "
        "the plugin starts it");
      return CallbackReturn::ERROR;
    }
    sim.setFloatParam(sim.floatparam_simulation_time_step, time_step_);  // only while stopped

    // Home pose from the single source (initial_value), set while the simulation is stopped:
    // the scene file itself does not need to store it.
    for (auto & j : joints_) {
      j.position = j.initial_position;
      j.velocity = 0.0;
      j.position_command = j.initial_position;
      j.velocity_command = 0.0;
      j.mode = Mode::kNone;
      j.requested_mode = Mode::kNone;
      sim.setJointPosition(j.handle, j.initial_position);
      apply_mode_to_sim(j);   // position control, target = home
    }
    mode_change_pending_ = false;

    sim.setStepping(lockstep_);
    sim.startSimulation();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Activation failed: %s", e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Simulation started from the home pose (dt = %.4f s, lockstep %s)",
    time_step_, lockstep_ ? "on" : "off");
  return CallbackReturn::SUCCESS;
}

CallbackReturn CoppeliaSimSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  try {
    auto sim = client_->getObject().sim();
    for (auto & j : joints_) {
      j.mode = Mode::kNone;
      apply_mode_to_sim(j);   // hold where it is
    }
    sim.stopSimulation();
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Deactivation: %s", e.what());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn CoppeliaSimSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  client_.reset();
  return CallbackReturn::SUCCESS;
}

return_type CoppeliaSimSystem::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  // Start from the current modes, remove what is stopped, add what is started.
  std::map<std::string, Joint *> by_name;
  for (auto & j : joints_) {
    j.requested_mode = j.mode;
    by_name[j.name] = &j;
  }
  for (const auto & full : stop_interfaces) {
    const auto [name, iface] = split_interface(full);
    const auto it = by_name.find(name);
    if (it == by_name.end()) {
      continue;   // not one of our joints
    }
    Joint & j = *it->second;
    if ((iface == HW_IF_POSITION && j.requested_mode == Mode::kPosition) ||
      (iface == HW_IF_VELOCITY && j.requested_mode == Mode::kVelocity))
    {
      j.requested_mode = Mode::kNone;
    }
  }
  std::map<std::string, Mode> started;
  for (const auto & full : start_interfaces) {
    const auto [name, iface] = split_interface(full);
    const auto it = by_name.find(name);
    if (it == by_name.end()) {
      continue;
    }
    Joint & j = *it->second;
    const Mode wanted = iface == HW_IF_VELOCITY ? Mode::kVelocity : Mode::kPosition;
    if (wanted == Mode::kVelocity && !j.has_velocity) {
      RCLCPP_ERROR(logger_, "Rejected: '%s' has no velocity command interface", name.c_str());
      return return_type::ERROR;
    }
    if (started.count(name) && started[name] != wanted) {
      RCLCPP_ERROR(logger_, "Rejected: position and velocity both requested for '%s'",
        name.c_str());
      return return_type::ERROR;
    }
    if (j.requested_mode != Mode::kNone && j.requested_mode != wanted) {
      RCLCPP_ERROR(logger_, "Rejected: '%s' is still in %s mode; stop that controller first",
        name.c_str(), to_string(static_cast<int>(j.requested_mode)));
      return return_type::ERROR;
    }
    started[name] = wanted;
    j.requested_mode = wanted;
  }
  return return_type::OK;
}

return_type CoppeliaSimSystem::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> &)
{
  // No simulator calls here: only update the doubles, write() applies the change.
  for (auto & j : joints_) {
    if (j.requested_mode == j.mode) {
      continue;
    }
    // A newly started controller begins from "stay where you are" -> no jump.
    j.position_command = j.position;
    j.velocity_command = 0.0;
    RCLCPP_INFO(logger_, "%s: %s -> %s", j.name.c_str(),
      to_string(static_cast<int>(j.mode)), to_string(static_cast<int>(j.requested_mode)));
    j.mode = j.requested_mode;
  }
  mode_change_pending_ = true;
  return return_type::OK;
}

return_type CoppeliaSimSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  try {
    auto sim = client_->getObject().sim();
    // One round trip for all joints and the wrench (see coppeliasim/sdcr_io.lua).
    json r = sim.callScriptFunction("sdcr_read", io_script_);
    if (r.is_array() && r.size() == 1) {
      json first = r[0];   // copy first: r = r[0] would free r while reading from it
      r = std::move(first);   // a single Lua return value may arrive wrapped in a list
    }
    const json & pos = r.at("pos");
    const json & vel = r.at("vel");
    for (size_t i = 0; i < joints_.size(); ++i) {
      joints_[i].position = pos.at(i).as<double>();   // arm joints are not cyclic: no unwrapping
      joints_[i].velocity = vel.at(i).as<double>();
    }
    if (!sensors_.empty() && r.at("wrench_valid").as<bool>()) {
      const json & w = r.at("wrench");
      for (size_t i = 0; i < 6; ++i) {
        sensors_.front().values[i] = w.at(i).as<double>();
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "read() failed: %s", e.what());
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type CoppeliaSimSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  try {
    auto sim = client_->getObject().sim();
    if (mode_change_pending_.exchange(false)) {
      for (const auto & j : joints_) {
        apply_mode_to_sim(j);   // rare: per-joint calls are fine here
      }
    }
    // One round trip for all targets (see coppeliasim/sdcr_io.lua).
    json modes = json::array();
    json targets = json::array();
    for (const auto & j : joints_) {
      if (j.mode == Mode::kPosition && std::isfinite(j.position_command)) {
        modes.push_back(1);
        targets.push_back(j.position_command);
      } else if (j.mode == Mode::kVelocity && std::isfinite(j.velocity_command)) {
        modes.push_back(2);
        targets.push_back(j.velocity_command);
      } else {
        modes.push_back(0);   // kNone: the target set by apply_mode_to_sim() keeps it still
        targets.push_back(0.0);
      }
    }
    json args = json::array();
    args.push_back(modes);
    args.push_back(targets);
    sim.callScriptFunction("sdcr_write", io_script_, args);
    if (lockstep_) {
      sim.step();   // one control cycle == one physics step
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "write() failed: %s", e.what());
    return return_type::ERROR;
  }
  return return_type::OK;
}

}  // namespace sdcr_assignment1

PLUGINLIB_EXPORT_CLASS(sdcr_assignment1::CoppeliaSimSystem, hardware_interface::SystemInterface)
