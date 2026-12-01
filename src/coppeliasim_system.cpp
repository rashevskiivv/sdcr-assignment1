#include "sdcr_assignment1/coppeliasim_system.hpp"

#include <dlfcn.h>

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <tuple>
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

// Runs every ZeroMQ call in one dedicated thread, so that the caller can stop waiting after a
// timeout. The CoppeliaSim C++ client has no receive timeout: if the simulator dies, a call
// blocks forever. After a timeout the worker is "stuck" and every later run() fails at once.
// Jobs get only copies of data and return their result, so a stuck job that wakes up late
// never touches the plugin object (which may be gone by then).
class SimWorker
{
public:
  using Job = std::function<json(RemoteAPIClient &)>;

  SimWorker(const std::string & host, int port)
  : shared_(std::make_shared<Shared>())
  {
    auto shared = shared_;   // the thread owns a copy: it may outlive this object (see ~SimWorker)
    thread_ = std::thread([shared, host, port]() {
        std::unique_ptr<RemoteAPIClient> client;
        std::string init_error;
        try {
          client = std::make_unique<RemoteAPIClient>(host, port);
        } catch (const std::exception & e) {
          init_error = e.what();
        }
        std::unique_lock<std::mutex> lock(shared->mutex);
        while (true) {
          shared->cv.wait(lock, [&shared] {return shared->stop || shared->job;});
          if (shared->stop) {
            return;
          }
          Job job = std::move(shared->job);
          shared->job = nullptr;
          lock.unlock();
          json result;
          std::string error;
          try {
            if (!client) {
              throw std::runtime_error("cannot create ZeroMQ client: " + init_error);
            }
            result = job(*client);
          } catch (const std::exception & e) {
            error = e.what();
            if (error.empty()) {
              error = "unknown error";
            }
          }
          lock.lock();
          shared->result = std::move(result);
          shared->error = std::move(error);
          shared->done = true;
          shared->cv.notify_all();
        }
      });
  }

  ~SimWorker()
  {
    {
      std::lock_guard<std::mutex> lock(shared_->mutex);
      shared_->stop = true;
    }
    shared_->cv.notify_all();
    if (stuck_) {
      thread_.detach();   // blocked inside a ZeroMQ call: it cannot be joined
    } else {
      thread_.join();
    }
  }

  // Runs job in the worker thread and waits at most `timeout`.
  // Throws std::runtime_error on timeout or if the job threw.
  json run(Job job, std::chrono::milliseconds timeout)
  {
    if (stuck_) {
      throw std::runtime_error("an earlier call to CoppeliaSim never returned");
    }
    std::unique_lock<std::mutex> lock(shared_->mutex);
    shared_->job = std::move(job);
    shared_->done = false;
    shared_->cv.notify_all();
    if (!shared_->cv.wait_for(lock, timeout, [this] {return shared_->done;})) {
      stuck_ = true;
      throw std::runtime_error("no answer within " + std::to_string(timeout.count()) + " ms");
    }
    if (!shared_->error.empty()) {
      throw std::runtime_error(shared_->error);
    }
    return std::move(shared_->result);
  }

  bool stuck() const {return stuck_;}

private:
  struct Shared
  {
    std::mutex mutex;
    std::condition_variable cv;
    Job job;
    json result;
    std::string error;
    bool done{false};
    bool stop{false};
  };
  std::shared_ptr<Shared> shared_;
  std::thread thread_;
  bool stuck_{false};
};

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

// mode: 0 = none, 1 = position, 2 = velocity (same numbers as in sdcr_io.lua)
const char * mode_name(int mode)
{
  switch (mode) {
    case 0: return "none";
    case 1: return "position";
    default: return "velocity";
  }
}

// One joint's change of control mode in the simulator: (handle, mode, measured position).
using ModeChange = std::tuple<int64_t, int, double>;

// Sets the CoppeliaSim dynamic control mode and a target that keeps the joint still.
// Runs inside a SimWorker job.
void apply_mode(RemoteAPIClient & client, const ModeChange & change)
{
  auto sim = client.getObject().sim();
  const auto & [handle, mode, position] = change;
  if (mode == 2) {
    sim.setObjectInt32Param(handle, sim.jointintparam_dynctrlmode, sim.jointdynctrl_velocity);
    sim.setJointTargetVelocity(handle, 0.0);
  } else {
    // position, and none = nobody commands the joint: hold the measured position
    sim.setObjectInt32Param(handle, sim.jointintparam_dynctrlmode, sim.jointdynctrl_position);
    sim.setJointTargetPosition(handle, position);
  }
}

// Any function of this library: its address identifies the library file for dladdr().
void library_marker() {}

// Keeps this library - and libzmq, which it loads - in memory until the process exits.
// A SimWorker thread stuck in a ZeroMQ call cannot be joined; when the hardware fails to configure,
// Humble destroys the plugin and pluginlib unloads its library (dlclose). Unmapping code that the stuck
// thread and libzmq's own I/O threads still run would crash the process (SIGSEGV at a null address).
// RTLD_NODELETE: a later dlclose() does not unmap the library.
void pin_library()
{
  Dl_info info;
  if (dladdr(reinterpret_cast<void *>(&library_marker), &info) != 0 && info.dli_fname != nullptr) {
    dlopen(info.dli_fname, RTLD_NOW | RTLD_NODELETE);
  }
}

// A single Lua return value may arrive wrapped in a list.
json unwrap(json value)
{
  if (value.is_array() && value.size() == 1) {
    json first = value[0];   // copy first: value = value[0] would free value while reading it
    return first;
  }
  return value;
}
}  // namespace

CoppeliaSimSystem::CoppeliaSimSystem() = default;
CoppeliaSimSystem::~CoppeliaSimSystem() = default;   // SimWorker is complete here

CallbackReturn CoppeliaSimSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  pin_library();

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
    timeout_ = std::stod(param("timeout", "1.0"));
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
  if (sensors_.size() > 1) {
    RCLCPP_FATAL(logger_, "Only one wrench sensor is supported");
    return CallbackReturn::ERROR;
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
  comm_failed_ = false;
  worker_ = std::make_unique<SimWorker>(host_, port_);

  std::vector<std::string> joint_paths;
  for (const auto & j : joints_) {
    joint_paths.push_back(j.sim_path);
  }
  const std::string sensor_path = sensors_.empty() ? std::string() : sensors_.front().sim_path;
  const std::string script_path = io_script_path_;

  try {
    // The first call also shows whether CoppeliaSim is reachable at all (bounded wait).
    json r = worker_->run(
      [joint_paths, sensor_path, script_path](RemoteAPIClient & client) {
        auto sim = client.getObject().sim();
        json handles = json::array();
        for (const auto & p : joint_paths) {
          handles.push_back(sim.getObject(p));
        }
        const int64_t sensor = sensor_path.empty() ? -1 : sim.getObject(sensor_path);
        const int64_t script = sim.getObject(script_path);
        // Batched I/O: give the scene script the joint order once.
        json paths = json::array();
        for (const auto & p : joint_paths) {
          paths.push_back(p);
        }
        json args = json::array();
        args.push_back(paths);
        args.push_back(sensor_path);
        json out;
        out["joints"] = handles;
        out["sensor"] = sensor;
        out["script"] = script;
        out["found"] = unwrap(sim.callScriptFunction("sdcr_init", script, args));
        return out;
      },
      std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000)));

    for (size_t i = 0; i < joints_.size(); ++i) {
      joints_[i].handle = r.at("joints").at(i).as<int64_t>();
    }
    if (!sensors_.empty()) {
      sensors_.front().handle = r.at("sensor").as<int64_t>();
    }
    io_script_ = r.at("script").as<int64_t>();
    const int64_t found = r.at("found").as<int64_t>();
    if (found != static_cast<int64_t>(joints_.size())) {
      RCLCPP_FATAL(logger_, "sdcr_init in '%s' found %lld joints, expected %zu",
        io_script_path_.c_str(), static_cast<long long>(found), joints_.size());
      return CallbackReturn::ERROR;
    }
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Cannot reach CoppeliaSim at %s:%d (is it running with the scene "
      "open?) or an object is missing: %s", host_.c_str(), port_, e.what());
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(logger_, "Connected to CoppeliaSim at %s:%d (%zu joints, %zu sensors, timeout %.1f s)",
    host_.c_str(), port_, joints_.size(), sensors_.size(), timeout_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn CoppeliaSimSystem::on_activate(const rclcpp_lifecycle::State &)
{
  // Home pose from the single source (initial_value), set while the simulation is stopped:
  // the scene file itself does not need to store it.
  std::vector<std::pair<int64_t, double>> home;
  for (auto & j : joints_) {
    j.position = j.initial_position;
    j.velocity = 0.0;
    j.position_command = j.initial_position;
    j.velocity_command = 0.0;
    j.mode = Mode::kNone;
    j.requested_mode = Mode::kNone;
    home.emplace_back(j.handle, j.initial_position);
  }
  mode_change_pending_ = false;
  const double dt = time_step_;
  const bool lockstep = lockstep_;

  try {
    json r = worker_->run(
      [home, dt, lockstep](RemoteAPIClient & client) {
        auto sim = client.getObject().sim();
        json out;
        out["stopped_leftover"] = false;
        if (sim.getSimulationState() != sim.simulation_stopped) {
          // A simulation left running by a crashed or killed earlier run (or Play pressed by hand):
          // stop it, wait until CoppeliaSim has restored the scene, then start cleanly from home.
          out["stopped_leftover"] = true;
          sim.setStepping(false);   // in stepping mode the stop would wait for step() calls
          sim.stopSimulation();
          const auto start = std::chrono::steady_clock::now();
          while (sim.getSimulationState() != sim.simulation_stopped) {
            if (std::chrono::steady_clock::now() - start > std::chrono::seconds(3)) {
              throw std::runtime_error("a running simulation could not be stopped within 3 s");
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
          }
        }
        sim.setFloatParam(sim.floatparam_simulation_time_step, dt);  // only while stopped
        for (const auto & [handle, q] : home) {
          sim.setJointPosition(handle, q);
          apply_mode(client, ModeChange{handle, 0, q});   // position control, target = home
        }
        sim.setStepping(lockstep);
        sim.startSimulation();
        return out;
      },
      // longer than one call: may have to stop a leftover simulation first (up to 3 s)
      std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000) + 4000));
    if (r.at("stopped_leftover").as<bool>()) {
      RCLCPP_WARN(logger_, "The simulation was already running (left over from an earlier run or Play "
        "pressed): stopped it and restarted from the home pose");
    }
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
  if (!worker_ || worker_->stuck()) {
    return CallbackReturn::SUCCESS;   // nothing to talk to
  }
  std::vector<ModeChange> hold;
  for (auto & j : joints_) {
    j.mode = Mode::kNone;
    hold.emplace_back(j.handle, 0, j.position);
  }
  try {
    worker_->run(
      [hold](RemoteAPIClient & client) {
        for (const auto & h : hold) {
          apply_mode(client, h);   // hold where it is
        }
        client.getObject().sim().stopSimulation();
        return json();
      },
      std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000)));
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger_, "Deactivation: %s", e.what());
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn CoppeliaSimSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  worker_.reset();   // joins the worker thread, or detaches it if it is stuck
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
        name.c_str(), mode_name(static_cast<int>(j.requested_mode)));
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
      mode_name(static_cast<int>(j.mode)), mode_name(static_cast<int>(j.requested_mode)));
    j.mode = j.requested_mode;
  }
  mode_change_pending_ = true;
  return return_type::OK;
}

return_type CoppeliaSimSystem::fail(const char * where, const std::string & why)
{
  if (!comm_failed_) {
    comm_failed_ = true;
    RCLCPP_FATAL(logger_, "%s failed: %s. Lost connection to CoppeliaSim at %s:%d or the "
      "simulation was stopped; the hardware stops sending commands. Restart the launch after "
      "restarting CoppeliaSim.", where, why.c_str(), host_.c_str(), port_);
  }
  return return_type::ERROR;
}

return_type CoppeliaSimSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (comm_failed_) {
    return return_type::ERROR;
  }
  const int64_t script = io_script_;
  json r;
  try {
    // One round trip for all joints and the wrench (see coppeliasim/sdcr_io.lua).
    r = worker_->run(
      [script](RemoteAPIClient & client) {
        return unwrap(client.getObject().sim().callScriptFunction("sdcr_read", script));
      },
      std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000)));
    if (r.contains("running") && !r.at("running").as<bool>()) {
      return fail("read()", "the simulation is no longer running (Stop pressed in CoppeliaSim?)");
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
    return fail("read()", e.what());
  }
  return return_type::OK;
}

return_type CoppeliaSimSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (comm_failed_) {
    return return_type::ERROR;
  }
  // Pending mode changes (rare) and the targets of this cycle, copied for the worker.
  std::vector<ModeChange> changes;
  if (mode_change_pending_.exchange(false)) {
    for (const auto & j : joints_) {
      changes.emplace_back(j.handle, static_cast<int>(j.mode), j.position);
    }
  }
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
      modes.push_back(0);   // none: the target set by apply_mode() keeps the joint still
      targets.push_back(0.0);
    }
  }
  json args = json::array();
  args.push_back(modes);
  args.push_back(targets);
  const int64_t script = io_script_;
  const bool lockstep = lockstep_;

  try {
    worker_->run(
      [changes, args, script, lockstep](RemoteAPIClient & client) {
        for (const auto & c : changes) {
          apply_mode(client, c);
        }
        auto sim = client.getObject().sim();
        // One round trip for all targets (see coppeliasim/sdcr_io.lua).
        sim.callScriptFunction("sdcr_write", script, args);
        if (lockstep) {
          sim.step();   // one control cycle == one physics step
        }
        return json();
      },
      std::chrono::milliseconds(static_cast<int64_t>(timeout_ * 1000)));
  } catch (const std::exception & e) {
    return fail("write()", e.what());
  }
  return return_type::OK;
}

}  // namespace sdcr_assignment1

PLUGINLIB_EXPORT_CLASS(sdcr_assignment1::CoppeliaSimSystem, hardware_interface::SystemInterface)
