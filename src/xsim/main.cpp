#include "io/config.hpp"
#include "io/native_rpc/server.hpp"
#include "io/shm/shm_io.hpp"
#include "io/startup.hpp"
#include <xgc2/xrpc/bootstrap.hpp>
#include <fcntl.h>
#include <unistd.h>
#include <cstdlib>
#include <chrono>
#ifdef XSIM_ROS
#include "io/ros/runtime.hpp"
#include <ros/ros.h>
#endif
#include <csignal>
#include <cerrno>
#include <cstdint>
#include <array>
#include <iostream>
#include <limits>
#include <optional>
#include <algorithm>
namespace {
struct OwnedFd {
  int value;
  ~OwnedFd() { if (value >= 0) ::close(value); }
};
xgc2::xrpc::DirectoryGrant allocated_directory(const std::string &path, xgc2::xrpc::GrantPurpose purpose) {
  OwnedFd fd{::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC)};
  if (fd.value < 0) throw std::invalid_argument("native directory allocation is unavailable");
  return xgc2::xrpc::DirectoryGrant::from_owned_directory(fd.value, purpose);
}
xsim::Json experiment_stdin() {
  constexpr size_t limit = 8u << 20;
  std::string bytes;
  std::array<char, 8192> chunk{};
  while (std::cin.read(chunk.data(), chunk.size()) || std::cin.gcount() != 0) {
    const auto count = static_cast<size_t>(std::cin.gcount());
    if (count > limit - bytes.size()) throw std::invalid_argument("Experiment stdin exceeds 8 MiB");
    bytes.append(chunk.data(), count);
  }
  if (!std::cin.eof()) throw std::invalid_argument("Experiment stdin read failed");
  return xsim::parse_json_object(bytes);
}
volatile sig_atomic_t stopping = 0;
volatile sig_atomic_t stop_wake_fd = -1;
void signal_stop(int) {
  const int saved_errno = errno;
  stopping = 1;
  const int fd = stop_wake_fd;
  if (fd >= 0) {
    const std::uint64_t one = 1;
    const auto ignored = ::write(fd, &one, sizeof(one));
    (void)ignored;
  }
  errno = saved_errno;
}
#ifdef XSIM_ROS
xgc2::xrpc::DirectoryGrant ros_directory(const char *name) {
  const char *path = std::getenv(name);
  if (!path || *path != '/')
    throw std::invalid_argument(std::string(name) + " requires an explicit absolute directory");
  return allocated_directory(path, xgc2::xrpc::GrantPurpose::Storage);
}
struct RosShutdown {
  ~RosShutdown() { ros::shutdown(); }
};
#endif
} // namespace
int main(int argc, char **argv) {
  try {
    std::string socket, target_id, run_id, slot_id, phase_text, scene_file, io_mode, shm_name;
    unsigned sensor_initialization_timeout_ms = 10000;
    bool has_experiment_stdin = false, has_socket = false, has_target = false, has_run = false, has_sensor_timeout = false;
    bool has_slot = false, has_phase = false, has_scene = false, has_io_mode = false, has_shm_name = false, hil = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "xsim --experiment-stdin --run-id RUN --socket SOCKET --target-id TARGET [--slot SLOT] [--hil] [--phase-t0 NS] [--scene-file PATH] [--sensor-init-timeout-ms MS] [--io-mode auto|ros|shm|hybrid|none] [--shm-name NAME]\n";
        return 0;
      }
      if (arg == "--hil") {
        if (hil) throw std::invalid_argument("argument occurs more than once: " + arg);
        hil = true;
        continue;
      }
      if (arg == "--experiment-stdin") {
        if (has_experiment_stdin) throw std::invalid_argument("argument occurs more than once: " + arg);
        has_experiment_stdin = true;
        continue;
      }
      std::string *value = nullptr;
      bool *present = nullptr;
      std::string timeout;
      if (arg == "--socket") { value = &socket; present = &has_socket; }
      else if (arg == "--target-id") { value = &target_id; present = &has_target; }
      else if (arg == "--run-id") { value = &run_id; present = &has_run; }
      else if (arg == "--slot") { value = &slot_id; present = &has_slot; }
      else if (arg == "--phase-t0") { value = &phase_text; present = &has_phase; }
      else if (arg == "--scene-file") { value = &scene_file; present = &has_scene; }
      else if (arg == "--io-mode") { value = &io_mode; present = &has_io_mode; }
      else if (arg == "--shm-name") { value = &shm_name; present = &has_shm_name; }
      else if (arg == "--sensor-init-timeout-ms") { value = &timeout; present = &has_sensor_timeout; }
      else throw std::invalid_argument("unknown argument: " + arg);
      if (*present) throw std::invalid_argument("argument occurs more than once: " + arg);
      if (i + 1 >= argc || std::string(argv[i + 1]).compare(0, 2, "--") == 0)
        throw std::invalid_argument("missing value for " + arg);
      *present = true;
      *value = argv[++i];
      if (arg == "--sensor-init-timeout-ms") {
        if (timeout.empty() || timeout.find_first_not_of("0123456789") != std::string::npos || timeout.size() > 6)
          throw std::invalid_argument("sensor initialization timeout must be 1 through 600000 ms");
        sensor_initialization_timeout_ms = std::stoul(timeout);
        if (!sensor_initialization_timeout_ms || sensor_initialization_timeout_ms > 600000)
          throw std::invalid_argument("sensor initialization timeout must be 1 through 600000 ms");
      }
    }
    if (socket.empty() || target_id.empty() || run_id.empty() || !has_experiment_stdin)
      throw std::invalid_argument("--experiment-stdin, --run-id, --socket and --target-id are required");
    const auto valid_identity = [](const std::string& value) {
      return !value.empty() && value.size() <= 128 && std::all_of(value.begin(), value.end(), [](unsigned char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
               c == '-' || c == '_' || c == '.' || c == ':';
      });
    };
    if (!valid_identity(target_id) || !valid_identity(run_id))
      throw std::invalid_argument("target and run identifiers must be explicit bounded identifiers");
    if (has_slot && !slot_id.empty() && !valid_identity(slot_id))
      throw std::invalid_argument("slot must be an explicit bounded identifier");
    if (hil && slot_id.empty()) throw std::invalid_argument("HIL requires one explicit slot");
    int64_t phase_t0_ns = 0;
    const int64_t *phase_t0 = nullptr;
    if (has_phase && !phase_text.empty()) {
      try {
        std::size_t consumed = 0;
        phase_t0_ns = std::stoll(phase_text, &consumed, 10);
        if (consumed != phase_text.size()) throw std::invalid_argument("phase");
      } catch (const std::exception &) {
        throw std::invalid_argument("phase T0 must be an integer nanosecond count");
      }
      phase_t0 = &phase_t0_ns;
    }
    if (socket.front() != '/' || socket.back() == '/' || socket.find('\0') != std::string::npos)
      throw std::invalid_argument("Unix socket requires an absolute filesystem path and filename");
    const auto runtime = allocated_directory(socket.substr(0, socket.rfind('/')), xgc2::xrpc::GrantPurpose::Runtime);
    // Validate every path component without replacing the retained owner allocation.
    xsim::ensure_socket_parent(socket);
    OwnedFd runtime_fd{runtime.duplicate_fd()};
    xsim::RpcOptions rpc;
    rpc.target_id = target_id;
    rpc.run_id = run_id;
    rpc.retained_parent_fd = runtime_fd.value;
    // The management host keeps the SDK's default HTTP limits (xgc2::xrpc::HttpLimits).
    const auto frozen = experiment_stdin();
    const auto epoch_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    auto config = xsim::resolve_scene_file(xsim::experiment_config(frozen, epoch_ns, slot_id, phase_t0, hil), scene_file);
    config["run_id"] = run_id;
    if (!shm_name.empty()) config["shm_name"] = shm_name;
#ifdef XSIM_ROS
    const std::string effective_io = io_mode.empty() || io_mode == "auto" ? "ros" : io_mode;
#else
    const std::string effective_io = io_mode.empty() || io_mode == "auto" ? "none" : io_mode;
#endif
    if (effective_io != "ros" && effective_io != "shm" &&
        effective_io != "hybrid" && effective_io != "none")
      throw std::invalid_argument("unsupported --io-mode: " + effective_io);
#ifndef XSIM_ROS
    if (effective_io == "ros" || effective_io == "hybrid")
      throw std::invalid_argument("ROS IO boundary is not compiled in this xsim binary");
#endif
    rpc.robot_bindings = xsim::experiment_robot_bindings(frozen, slot_id, hil);
    rpc.frozen_experiment = true;
    const auto &epoch = config.at("epoch_ns");
    if (!epoch.is_number_integer() ||
        (epoch.is_number_unsigned() && epoch.get<uint64_t>() > uint64_t(std::numeric_limits<int64_t>::max())))
      throw std::invalid_argument("epoch_ns must be an explicit int64 integer from the frozen configuration");
#ifdef XSIM_ROS
    const bool use_ros_io = (effective_io == "ros" || effective_io == "hybrid");
    std::optional<std::array<xgc2::xrpc::DirectoryGrant, 2>> ros_directories;
    std::optional<RosShutdown> ros_shutdown;
    if (use_ros_io) {
      ros_directories.emplace(std::array<xgc2::xrpc::DirectoryGrant, 2>{
          ros_directory("ROS_HOME"), ros_directory("ROS_LOG_DIR")});
      const auto node_name = config.value("ros_node_name", std::string("xsim"));
      ros::init(argc, argv, node_name, ros::init_options::NoSigintHandler);
      ros_shutdown.emplace();
    }
#endif
    signal(SIGINT, signal_stop);
    signal(SIGTERM, signal_stop);
    const bool sync_wall_on_start = !config.value("use_sim_time", true);
    xsim::World world(config.at("epoch_ns").get<int64_t>(),
                     config.at("model_step_ns").get<int64_t>(),
                     config.at("output_period_ns").get<int64_t>(),
                     config.value("catchup_batch", 8u),
                     config.value("max_model_step_ns", int64_t(10000000)),
                     {},
                     sync_wall_on_start);
    xsim::Sensors sensors(config.value("scene", xsim::Json::object()),
                          config.value("sensor_workers", 2u),
                          std::chrono::milliseconds(sensor_initialization_timeout_ms),
                          phase_t0);
    xsim::RuntimeIO io;
    if (effective_io == "shm") {
      io = xsim::make_shm_io(config, world, sensors);
    }
#ifdef XSIM_ROS
    else if (effective_io == "ros") {
      io = xsim::make_ros_io(config, world, sensors);
    } else if (effective_io == "hybrid") {
      io = xsim::compose_runtime_io(xsim::make_shm_io(config, world, sensors),
                                    xsim::make_ros_io(config, world, sensors));
    }
#endif
    rpc.publish_receipt_clock = effective_io == "ros" && !hil && slot_id.empty() &&
        frozen.value("runMode", std::string{}) == "simulation" &&
        frozen.value("experimentType", std::string{}) != "onboard";
    xsim::Server server(config, socket, std::move(rpc), world, sensors, std::move(io));
    // Keep this descriptor until process exit: a signal handler on another
    // thread may already have read its value when the server is shutting down.
    const int signal_fd = server.duplicate_signal_wake_fd();
    if (signal_fd < 0) throw std::runtime_error("cannot duplicate stop wake descriptor");
    stop_wake_fd = signal_fd;
    server.run(stopping);
    stop_wake_fd = -1;
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "xsim: " << error.what() << '\n';
    return 1;
  }
}
