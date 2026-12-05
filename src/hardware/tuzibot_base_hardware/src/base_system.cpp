#include "zlac8015d.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/executors/single_threaded_executor.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>

namespace tuzibot
{
namespace
{
using namespace std::chrono_literals;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using ParkingService = std_srvs::srv::SetBool;
constexpr double radians_per_turn = 6.283185307179586;
constexpr auto health_period = 20ms;
constexpr auto host_timeout = 100ms;
constexpr auto reconnect_delay = 500ms;
constexpr auto power_period = 100ms;
const std::array<std::string, 2> wheel_names{"left_wheel_joint", "right_wheel_joint"};
const auto logger = rclcpp::get_logger("tuzibot_base_hardware");

struct DriveSetting
{
  DriveParameter object;
  const char * name;
  int maximum;
  bool zero_keeps_original;
  std::optional<uint32_t> requested{};
  std::optional<std::array<uint32_t, 2>> original{};
};

int integer_parameter(
  const hardware_interface::HardwareInfo & info, const std::string & name, int low, int high)
{
  const auto & input = info.hardware_parameters.at(name);
  std::size_t parsed = 0;
  const int value = std::stoi(input, &parsed);
  if (parsed != input.size() || value < low || value > high) {
    throw std::invalid_argument("参数超出范围 " + name);
  }
  return value;
}

int64_t encoder_delta(int32_t current, int32_t previous)
{
  constexpr int64_t modulus = int64_t{1} << 32;
  const int64_t delta = static_cast<int64_t>(current) - previous;
  if (delta >= modulus / 2) {
    return delta - modulus;
  }
  if (delta < -modulus / 2) {
    return delta + modulus;
  }
  return delta;
}
}  // namespace

class BaseSystem final : public hardware_interface::SystemInterface
{
public:
  ~BaseSystem() override { halt(); }

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override
  {
    if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
      return CallbackReturn::ERROR;
    }
    try {
      if (info.joints.size() != wheel_names.size()) {
        throw std::invalid_argument("底盘组件须配置两个驱动轮关节");
      }
      for (const auto & name : wheel_names) {
        const auto joint = std::find_if(
          info.joints.begin(), info.joints.end(), [&](const auto & item) {return item.name == name;});
        if (joint == info.joints.end() || joint->command_interfaces.size() != 1 ||
          joint->command_interfaces.front().name != hardware_interface::HW_IF_VELOCITY ||
          joint->state_interfaces.size() != 2 ||
          std::count_if(
            joint->state_interfaces.begin(), joint->state_interfaces.end(),
            [](const auto & item) {return item.name == hardware_interface::HW_IF_POSITION;}) != 1 ||
          std::count_if(
            joint->state_interfaces.begin(), joint->state_interfaces.end(),
            [](const auto & item) {return item.name == hardware_interface::HW_IF_VELOCITY;}) != 1)
        {
          throw std::invalid_argument("驱动轮关节接口定义有误 " + name);
        }
      }
      device_ = info.hardware_parameters.at("can_interface");
      node_id_ = integer_parameter(info, "node_id", 1, 127);
      rpm_limit_ = integer_parameter(info, "max_wheel_rpm", 1, 1000);
      if (const auto mode = info.hardware_parameters.find("can_mode");
        mode != info.hardware_parameters.end())
      {
        if (mode->second != "sdo" && mode->second != "pdo") {
          throw std::invalid_argument("can_mode 须为 sdo 或 pdo");
        }
        use_pdo_ = mode->second == "pdo";
        io_period_ = use_pdo_ ? 10ms : 20ms;
      }
      const auto parking = info.hardware_parameters.find("enable_parking");
      parking_available_ = parking != info.hardware_parameters.end() && parking->second == "true";
      for (auto & setting : drive_settings_) {
        const auto item = info.hardware_parameters.find(setting.name);
        if (item != info.hardware_parameters.end() && item->second != "keep" &&
          !(setting.zero_keeps_original && item->second == "0"))
        {
          setting.requested = integer_parameter(info, setting.name, 0, setting.maximum);
        }
      }
      for (std::size_t axis = 0; axis < wheel_names.size(); ++axis) {
        const std::string side = axis == 0 ? "left_" : "right_";
        const auto & direction = info.hardware_parameters.at(side + "direction");
        if (direction != "1" && direction != "-1") {
          throw std::invalid_argument("实车须指定经过标定的轮向 " + side + "direction");
        }
        direction_[axis] = std::stoi(direction);
        counts_per_turn_[axis] = integer_parameter(
          info, side + "counts_per_revolution", 1, 1000000000);
      }
      if (device_.empty()) {
        throw std::invalid_argument("CAN 接口名不能为空");
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger, "%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override
  {
    std::vector<hardware_interface::StateInterface> interfaces;
    for (std::size_t axis = 0; axis < wheel_names.size(); ++axis) {
      interfaces.emplace_back(wheel_names[axis], hardware_interface::HW_IF_POSITION, &position_[axis]);
      interfaces.emplace_back(wheel_names[axis], hardware_interface::HW_IF_VELOCITY, &velocity_[axis]);
    }
    return interfaces;
  }

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
  {
    std::vector<hardware_interface::CommandInterface> interfaces;
    for (std::size_t axis = 0; axis < wheel_names.size(); ++axis) {
      interfaces.emplace_back(wheel_names[axis], hardware_interface::HW_IF_VELOCITY, &command_[axis]);
    }
    return interfaces;
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    if (drive_ && drive_->stop_required()) {
      return CallbackReturn::ERROR;
    }
    try {
      position_ = {};
      velocity_ = {};
      command_ = {};
      if (!status_node_) {
        status_node_ = std::make_shared<rclcpp::Node>("tuzibot_base_status");
        can_ready_ = status_node_->create_publisher<std_msgs::msg::Bool>(
          "/tuzibot/base/can_ready", rclcpp::QoS(10).transient_local());
        power_ = status_node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          "/tuzibot/base/power", rclcpp::SensorDataQoS());
        if (parking_available_) {
          parking_state_ = status_node_->create_publisher<std_msgs::msg::Bool>(
            "/tuzibot/base/parking_state", rclcpp::QoS(1).transient_local());
          parking_service_ = status_node_->create_service<ParkingService>(
            "/tuzibot/base/set_parking",
            [this](const ParkingService::Request::SharedPtr request,
            ParkingService::Response::SharedPtr response) {handle_parking(*request, *response);});
          parking_executor_.add_node(status_node_);
        }
      }
      publish_ready(false);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger, "初始化底盘状态接口失败，%s", error.what());
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    if (worker_.joinable() || (drive_ && drive_->stop_required())) {
      return CallbackReturn::ERROR;
    }
    try {
      stop_requested_ = faulted_ = false;
      command_ = {};
      if (!connect(false)) {
        throw std::runtime_error("使能前需确认双轮零速");
      }
      worker_ = std::thread(&BaseSystem::run, this);
      publish_ready(true);
    } catch (const std::exception & error) {
      RCLCPP_ERROR(logger, "底盘使能失败，%s", error.what());
      halt();
      return CallbackReturn::ERROR;
    }
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override {return halt();}

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    const auto result = halt();
    if (result == CallbackReturn::SUCCESS) {
      drive_.reset();
      transport_.reset();
    }
    return result;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override
  {
    return on_cleanup(state);
  }

  CallbackReturn on_error(const rclcpp_lifecycle::State & state) override
  {
    return on_cleanup(state);
  }

  return_type perform_command_mode_switch(
    const std::vector<std::string> &,
    const std::vector<std::string> & stop_interfaces) override
  {
    for (const auto & name : wheel_names) {
      if (std::find(stop_interfaces.begin(), stop_interfaces.end(), name + "/velocity") !=
        stop_interfaces.end())
      {
        std::lock_guard<std::mutex> lock(mutex_);
        command_ = {};
        requested_ = {};
        break;
      }
    }
    return return_type::OK;
  }

  return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!worker_.joinable()) {
      return return_type::OK;
    }
    WheelFeedback sample;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (recovering_) {
        velocity_.fill(std::numeric_limits<double>::quiet_NaN());
        return return_type::OK;
      }
      if (faulted_ || Clock::now() - last_feedback_ >= host_timeout) {
        stop_requested_ = true;
        wake_.notify_one();
        return return_type::ERROR;
      }
      sample = sample_;
      if (rebase_) {
        previous_counts_ = sample.position;
        rebase_ = false;
      }
    }
    for (std::size_t axis = 0; axis < wheel_names.size(); ++axis) {
      const double signed_turn = direction_[axis] * radians_per_turn;
      position_[axis] += static_cast<double>(encoder_delta(sample.position[axis], previous_counts_[axis])) *
        signed_turn / counts_per_turn_[axis];
      previous_counts_[axis] = sample.position[axis];
      velocity_[axis] = sample.velocity_tenths_rpm[axis] * signed_turn / 600.0;
    }
    return return_type::OK;
  }

  return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (!worker_.joinable()) {
      return return_type::OK;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (faulted_ || stop_requested_ || !std::isfinite(command_[0]) || !std::isfinite(command_[1])) {
      stop_requested_ = true;
      wake_.notify_one();
      return return_type::ERROR;
    }
    const auto now = Clock::now();
    if (recovering_ || wait_for_zero_) {
      if (!recovering_ && command_ == std::array<double, 2>{}) {
        wait_for_zero_ = false;
      }
      last_command_ = now;
      return return_type::OK;
    }
    const double wheel_limit = rpm_limit_ * radians_per_turn / 60.0;
    const double scale = std::max(
      {wheel_limit, std::abs(command_[0]), std::abs(command_[1])});
    for (std::size_t axis = 0; axis < wheel_names.size(); ++axis) {
      // 两轮按比例同时限速，保留转向所需的轮速比。
      const double target = parked_ ? 0.0 : command_[axis] / scale * rpm_limit_ * direction_[axis];
      requested_[axis] = static_cast<int16_t>(std::lround(target));
    }
    last_command_ = now;
    return return_type::OK;
  }

private:
  void publish_ready(bool ready)
  {
    std_msgs::msg::Bool state;
    state.data = ready;
    const auto context = status_node_->get_node_base_interface()->get_context();
    try {
      if (rclcpp::ok(context)) {
        can_ready_->publish(state);
      }
    } catch (const rclcpp::exceptions::RCLError & error) {
      if (rclcpp::ok(context)) {
        RCLCPP_ERROR(logger, "发布 CAN 状态失败，%s", error.what());
      }
    }
  }

  bool connect(bool after_outage)
  {
    auto transport = std::make_unique<SocketCan>(device_, 0x580 + node_id_);
    auto drive = std::make_unique<Zlac8015d>(*transport, node_id_);
    drive_ = std::move(drive);
    transport_ = std::move(transport);
    if (!drive_->reset_link()) {
      return false;
    }
    for (auto & setting : drive_settings_) {
      if (!setting.requested) {
        continue;
      }
      if (!setting.original) {
        setting.original = drive_->read_parameter(setting.object);
      }
      drive_->set_parameter(setting.object, {*setting.requested, *setting.requested});
    }
    const bool parked = parking_available_ && drive_->parking_enabled();
    if (use_pdo_) {
      if (!original_pdo_) {
        original_pdo_ = drive_->pdo_configuration();
      }
      drive_->configure_pdo_100hz();
      pdo_transport_ = std::make_unique<SocketCan>(
        device_, std::vector<canid_t>{0x180U + node_id_, 0x280U + node_id_});
      drive_->start_node();
      const auto deadline = Clock::now() + 200ms;
      while (!drive_->fresh_pdo_feedback()) {
        drive_->accept_pdo_feedback(pdo_transport_->receive(deadline));
      }
    }
    drive_->enable(io_period_, use_pdo_);
    const auto sample = drive_->active_feedback();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      sample_ = sample;
      requested_ = {};
      sent_rpm_ = {};
      last_command_ = last_feedback_ = Clock::now();
      recovering_ = false;
      rebase_ = true;
      wait_for_zero_ = after_outage;
      parked_ = parked;
    }
    if (parking_available_) {
      publish_parking(parked);
    }
    return true;
  }

  bool reconnect(const CanLinkError & error)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      recovering_ = true;
      requested_ = {};
    }
    publish_ready(false);
    RCLCPP_WARN(logger, "CAN 断开，等待重新连接，%s", error.what());
    drive_->stop();
    while (true) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (wake_.wait_for(lock, reconnect_delay, [this]() {return stop_requested_;})) {
          return false;
        }
      }
      try {
        if (!connect(true)) {
          continue;
        }
        publish_ready(true);
        RCLCPP_INFO(logger, "CAN 已重新连接，双轮已确认零速");
        return true;
      } catch (const CanLinkError &) {
        if (drive_->stop_required()) {
          drive_->stop();
        }
      }
    }
  }

  void publish_parking(bool parked)
  {
    std_msgs::msg::Bool state;
    state.data = parked;
    parking_state_->publish(state);
  }

  void handle_parking(const ParkingService::Request & request, ParkingService::Response & response)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const std::array<int16_t, 2> zero{};
      if (stop_requested_ || faulted_ || recovering_ || wait_for_zero_ ||
        requested_ != zero || sent_rpm_ != zero ||
        std::abs(sample_.velocity_tenths_rpm[0]) > 2 ||
        std::abs(sample_.velocity_tenths_rpm[1]) > 2)
      {
        response.message = "请等两轮停稳后操作驻车";
        return;
      }
      if (parked_ == request.data) {
        response.success = true;
        return;
      }
      parked_ = true;
    }
    try {
      drive_->set_parking(request.data);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        parked_ = request.data;
      }
      publish_parking(request.data);
      response.success = true;
    } catch (const std::exception & error) {
      response.message = error.what();
      std::lock_guard<std::mutex> lock(mutex_);
      faulted_ = stop_requested_ = true;
      RCLCPP_ERROR(logger, "驻车切换失败，%s", error.what());
    }
  }

  void publish_power()
  {
    try {
      const auto sample = drive_->power();
      diagnostic_msgs::msg::DiagnosticArray message;
      message.header.stamp = status_node_->now();
      auto & status = message.status.emplace_back();
      status.name = "tuzibot_drive_power";
      status.hardware_id = "ZLAC8015D";
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      status.message = "OK";
      for (const auto & [name, value] : std::array<std::pair<const char *, double>, 3>{{
          {"voltage_v", sample.voltage}, {"left_motor_a", sample.left_motor_current},
          {"right_motor_a", sample.right_motor_current}}})
      {
        auto & field = status.values.emplace_back();
        field.key = name;
        field.value = std::to_string(value);
      }
      power_->publish(message);
    } catch (const std::exception & error) {
      RCLCPP_WARN_THROTTLE(
        logger, *status_node_->get_clock(), 5000, "驱动器供电遥测暂不可用，%s", error.what());
    }
  }

  void run_connected()
  {
    auto next_power = Clock::now();
    auto next_health = next_power;
    auto next = next_power;
    while (true) {
      next += io_period_;
      WheelFeedback sample;
      if (use_pdo_) {
        const auto now = Clock::now();
        if (now >= next_health) {
          drive_->check_active();
          next_health = std::max(next_health + health_period, now);
        }
        // 两路 TPDO 各自确认新鲜度。SDO 请求使用独立收包过滤。
        for (int pending = 0; pending < 32; ++pending) {
          const auto frame = pdo_transport_->try_receive();
          if (!frame) {
            break;
          }
          drive_->accept_pdo_feedback(*frame);
        }
        const auto feedback = drive_->fresh_pdo_feedback();
        if (!feedback) {
          throw CanLinkError("双轮位置或速度 TPDO 超时");
        }
        sample = *feedback;
      } else {
        sample = drive_->active_feedback();
      }
      std::array<int16_t, 2> rpm;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_requested_) {
          break;
        }
        if (Clock::now() - last_command_ >= host_timeout) {
          throw std::runtime_error("控制器轮速指令超时");
        }
        sample_ = sample;
        last_feedback_ = Clock::now();
        rpm = requested_;
      }
      if (use_pdo_) {
        drive_->send_pdo_velocity(rpm);
        constexpr std::array<int16_t, 2> zero{};
        if (rpm == zero && sent_rpm_ != zero) {
          drive_->confirm_zero_target();
        }
      } else {
        drive_->set_velocity(rpm);
      }
      sent_rpm_ = rpm;
      const auto now = Clock::now();
      // 每次先下达控制速度，低频查询与控制共用同一 CAN 线程。
      if (now >= next_power && now + 4ms < next) {
        next_power = now + power_period;
        publish_power();
      }
      if (parking_available_) {
        parking_executor_.spin_some(1ms);
      }
      // 超期后从当前周期恢复，避免补发一串过时的速度帧。
      if (next < Clock::now()) {
        next = Clock::now();
      }
      std::unique_lock<std::mutex> lock(mutex_);
      if (wake_.wait_until(lock, next, [this]() {return stop_requested_;})) {
        break;
      }
    }
  }

  void run()
  {
    try {
      while (true) {
        try {
          run_connected();
          break;
        } catch (const CanLinkError & error) {
          if (!reconnect(error)) {
            break;
          }
        }
      }
    } catch (const std::exception & error) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        faulted_ = true;
        recovering_ = false;
      }
      RCLCPP_ERROR(logger, "底盘通信循环停止，%s", error.what());
    }
    publish_ready(false);
    if (!drive_->stop()) {
      RCLCPP_ERROR(logger, "CAN 未确认底盘停用");
    }
  }

  CallbackReturn halt()
  {
    if (worker_.joinable()) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_requested_ = true;
      }
      wake_.notify_one();
      worker_.join();
    }
    command_ = {};
    if (can_ready_) {
      publish_ready(false);
    }
    if (drive_ && drive_->stop_required() && !drive_->stop()) {
      RCLCPP_ERROR(logger, "CAN 未确认底盘停用");
      return CallbackReturn::ERROR;
    }
    auto result = CallbackReturn::SUCCESS;
    if (original_pdo_) {
      try {
        drive_->configure_pdo(*original_pdo_);
        original_pdo_.reset();
      } catch (const std::exception & error) {
        RCLCPP_ERROR(logger, "未确认恢复驱动器 PDO 映射，%s", error.what());
        result = CallbackReturn::ERROR;
      }
    }
    pdo_transport_.reset();
    for (auto & setting : drive_settings_) {
      if (!setting.original) {
        continue;
      }
      try {
        // 只在确认停用后恢复参数，避免将低速联调值留给其他入口。
        drive_->set_parameter(setting.object, *setting.original);
        setting.original.reset();
      } catch (const std::exception & error) {
        RCLCPP_ERROR(logger, "未确认恢复 %s，%s", setting.name, error.what());
        result = CallbackReturn::ERROR;
      }
    }
    return result;
  }

  std::string device_;
  uint8_t node_id_{};
  int rpm_limit_{};
  bool use_pdo_{};
  std::chrono::milliseconds io_period_{20};
  std::array<DriveSetting, 5> drive_settings_{{
    {DriveParameter::acceleration, "driver_acceleration_ms", 32767, true},
    {DriveParameter::deceleration, "driver_deceleration_ms", 32767, true},
    {DriveParameter::speed_kp, "driver_speed_kp", 30000, false},
    {DriveParameter::speed_ki, "driver_speed_ki", 30000, false},
    {DriveParameter::speed_smoothing, "driver_speed_smoothing", 30000, false}}};
  std::array<int, 2> direction_{};
  std::array<int, 2> counts_per_turn_{};
  std::array<int32_t, 2> previous_counts_{};
  std::array<double, 2> position_{}, velocity_{}, command_{};
  std::unique_ptr<SocketCan> transport_;
  std::unique_ptr<SocketCan> pdo_transport_;
  std::optional<WheelPdoConfiguration> original_pdo_;
  std::unique_ptr<Zlac8015d> drive_;
  std::thread worker_;
  rclcpp::Node::SharedPtr status_node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr can_ready_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr power_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr parking_state_;
  rclcpp::Service<ParkingService>::SharedPtr parking_service_;
  rclcpp::executors::SingleThreadedExecutor parking_executor_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_requested_{};
  bool faulted_{};
  bool parking_available_{};
  bool parked_{};
  bool recovering_{};
  bool rebase_{};
  bool wait_for_zero_{};
  Clock::time_point last_feedback_{}, last_command_{};
  WheelFeedback sample_;
  std::array<int16_t, 2> requested_{};
  std::array<int16_t, 2> sent_rpm_{};
};
}  // namespace tuzibot

PLUGINLIB_EXPORT_CLASS(tuzibot::BaseSystem, hardware_interface::SystemInterface)
