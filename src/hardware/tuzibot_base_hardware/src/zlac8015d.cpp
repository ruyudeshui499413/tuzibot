#include "zlac8015d.hpp"

#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>

namespace tuzibot
{
namespace
{
using namespace std::chrono_literals;
constexpr uint16_t control_word = 0x6040;
constexpr uint32_t axis_state_mask = 0x006f006f;
constexpr uint32_t enabled_bits = 0x00040004;
constexpr uint32_t alarm_bits = 0x00880088;
constexpr uint16_t target_velocity = 0x60ff;
constexpr uint16_t wheel_control_mode = 0x200f;
constexpr uint32_t pdo_disabled = 1U << 31;
constexpr std::array<uint16_t, 3> pdo_comm{0x1401, 0x1800, 0x1801};
constexpr std::array<uint16_t, 3> pdo_map{0x1601, 0x1a00, 0x1a01};

std::string hex(uint32_t value)
{
  std::ostringstream out;
  out << "0x" << std::hex << value;
  return out.str();
}

int32_t signed_feedback(uint32_t raw)
{
  constexpr int64_t range = int64_t{1} << 32;
  return static_cast<int32_t>(raw < range / 2 ? raw : raw - range);
}

uint8_t parameter_width(DriveParameter parameter)
{
  return parameter == DriveParameter::acceleration || parameter == DriveParameter::deceleration ? 4 : 2;
}

uint32_t read_u32(const uint8_t * data)
{
  uint32_t value = 0;
  for (unsigned int byte = 0; byte < 4; ++byte) {
    value |= uint32_t{data[byte]} << (8 * byte);
  }
  return value;
}
}  // namespace

bool PdoChannel::operator==(const PdoChannel & other) const
{
  return std::tie(cob_id, type, count, inhibit_time, event_time, mapping) ==
         std::tie(other.cob_id, other.type, other.count, other.inhibit_time, other.event_time,
         other.mapping);
}

Zlac8015d::Zlac8015d(CanTransport & transport, uint8_t node_id)
: transport_(transport), node_id_(node_id)
{
  if (node_id == 0 || node_id > 127) {
    throw std::invalid_argument("CANopen 节点号须为 1 至 127");
  }
}

uint32_t Zlac8015d::exchange(can_frame request, uint8_t reply_code)
{
  request.can_id = 0x600 + node_id_;
  request.can_dlc = 8;
  transport_.send(request);
  const auto deadline = Clock::now() + 15ms;
  while (Clock::now() < deadline) {
    const auto reply = transport_.receive(deadline);
    if (reply.can_id != static_cast<canid_t>(0x580 + node_id_) || reply.can_dlc != 8 ||
      reply.data[1] != request.data[1] || reply.data[2] != request.data[2] ||
      reply.data[3] != request.data[3])
    {
      continue;
    }
    const auto value = read_u32(reply.data + 4);
    if (reply.data[0] == reply_code) {
      return value;
    }
    const auto index = (uint16_t{request.data[2]} << 8) | request.data[1];
    const std::string object = hex(index) + ":" + hex(request.data[3]);
    if (reply.data[0] == 0x80) {
      throw std::runtime_error("SDO " + object + " 拒绝请求，原因 " + hex(value));
    }
    throw std::runtime_error("SDO " + object + " 应答类型异常 " + hex(reply.data[0]));
  }
  throw CanLinkError("CANopen SDO 应答超时");
}

uint32_t Zlac8015d::upload(uint16_t index, uint8_t subindex, uint8_t width)
{
  can_frame frame{};
  frame.data[0] = 0x40;
  frame.data[1] = index & 0xff;
  frame.data[2] = index >> 8;
  frame.data[3] = subindex;
  return exchange(frame, 0x43 + (4 - width) * 4) & (0xffffffffU >> (8 * (4 - width)));
}

void Zlac8015d::download(uint16_t index, uint8_t subindex, uint8_t width, uint32_t value)
{
  can_frame frame{};
  frame.data[0] = 0x23 + (4 - width) * 4;
  frame.data[1] = index & 0xff;
  frame.data[2] = index >> 8;
  frame.data[3] = subindex;
  for (unsigned int byte = 0; byte < width; ++byte) {
    frame.data[4 + byte] = (value >> (8 * byte)) & 0xff;
  }
  exchange(frame, 0x60);
}

WheelFeedback Zlac8015d::feedback()
{
  WheelFeedback sample;
  for (std::size_t axis = 0; axis < 2; ++axis) {
    const auto subindex = static_cast<uint8_t>(axis + 1);
    sample.position[axis] = signed_feedback(upload(0x6064, subindex, 4));
    sample.velocity_tenths_rpm[axis] = signed_feedback(upload(0x606c, subindex, 4));
  }
  return sample;
}

uint32_t Zlac8015d::status()
{
  return upload(0x6041, 0, 4);
}

uint32_t Zlac8015d::healthy_status()
{
  const auto state = status();
  const auto fault = upload(0x603f, 0, 4);
  if (fault || (state & alarm_bits)) {
    throw std::runtime_error("驱动器报警，故障码 " + hex(fault) + "，状态字 " + hex(state));
  }
  if (stop_inputs_ && ((upload(0x2003, 0, 2) ^ inverted_inputs_) & stop_inputs_)) {
    throw std::runtime_error("驱动器外部急停有效");
  }
  return state;
}

void Zlac8015d::check_active()
{
  const auto state = healthy_status();
  if ((state & axis_state_mask) != 0x00270027) {
    throw std::runtime_error("驱动器丢失使能，状态字 " + hex(state));
  }
}

WheelFeedback Zlac8015d::active_feedback()
{
  check_active();
  return feedback();
}

bool Zlac8015d::ready_for_activation()
{
  healthy_status();
  return feedback().velocity_tenths_rpm == std::array<int32_t, 2>{};
}

WheelPdoConfiguration Zlac8015d::pdo_configuration()
{
  WheelPdoConfiguration settings{};
  for (std::size_t channel = 0; channel < settings.size(); ++channel) {
    const auto comm = pdo_comm[channel];
    const auto map = pdo_map[channel];
    auto & setting = settings[channel];
    setting.cob_id = upload(comm, 1, 4);
    setting.type = upload(comm, 2, 1);
    setting.count = upload(map, 0, 1);
    setting.mapping = {upload(map, 1, 4), upload(map, 2, 4)};
    if (channel != 0) {
      setting.inhibit_time = upload(comm, 3, 2);
      setting.event_time = upload(comm, 5, 2);
    }
  }
  return settings;
}

void Zlac8015d::configure_pdo(const WheelPdoConfiguration & settings)
{
  if ((status() & enabled_bits) || upload(control_word, 0, 2) != 0) {
    throw std::runtime_error("PDO 配置需先确认双轴停用");
  }
  nmt(0x80);
  const auto current = pdo_configuration();
  pdo_position_at_ = pdo_velocity_at_ = {};
  for (std::size_t channel = 0; channel < settings.size(); ++channel) {
    if (current[channel] == settings[channel]) {
      continue;
    }
    const auto comm = pdo_comm[channel];
    const auto map = pdo_map[channel];
    const auto & setting = settings[channel];
    download(comm, 1, 4, current[channel].cob_id | pdo_disabled);
    download(map, 0, 1, 0);
    download(map, 1, 4, setting.mapping[0]);
    download(map, 2, 4, setting.mapping[1]);
    download(comm, 2, 1, setting.type);
    if (channel != 0) {
      download(comm, 3, 2, setting.inhibit_time);
      download(comm, 5, 2, setting.event_time);
    }
    download(map, 0, 1, setting.count);
    download(comm, 1, 4, setting.cob_id);
  }
  if (pdo_configuration() != settings) {
    throw std::runtime_error("PDO 配置读回不一致");
  }
}

void Zlac8015d::configure_pdo_100hz()
{
  // 0x180x:05 的单位为 0.5 ms。每帧携带两轴有符号 32 位值。
  configure_pdo({{
    {static_cast<uint32_t>(0x300 + node_id_), 255, 2, 0, 0, {0x60ff0120, 0x60ff0220}},
    {static_cast<uint32_t>(0x180 + node_id_), 255, 2, 0, 20, {0x60640120, 0x60640220}},
    {static_cast<uint32_t>(0x280 + node_id_), 255, 2, 0, 20, {0x606c0120, 0x606c0220}}}});
}

void Zlac8015d::accept_pdo_feedback(const can_frame & frame)
{
  if (frame.can_dlc != 8) {
    return;
  }
  const std::array<int32_t, 2> values{
    signed_feedback(read_u32(frame.data)), signed_feedback(read_u32(frame.data + 4))};
  if (frame.can_id == static_cast<canid_t>(0x180 + node_id_)) {
    pdo_feedback_.position = values;
    pdo_position_at_ = Clock::now();
  } else if (frame.can_id == static_cast<canid_t>(0x280 + node_id_)) {
    pdo_feedback_.velocity_tenths_rpm = values;
    pdo_velocity_at_ = Clock::now();
  }
}

std::optional<WheelFeedback> Zlac8015d::fresh_pdo_feedback() const
{
  const auto now = Clock::now();
  if (now - pdo_position_at_ >= 40ms || now - pdo_velocity_at_ >= 40ms) {
    return std::nullopt;
  }
  return pdo_feedback_;
}

void Zlac8015d::send_pdo_velocity(std::array<int16_t, 2> rpm)
{
  can_frame frame{};
  frame.can_id = 0x300 + node_id_;
  frame.can_dlc = 8;
  for (std::size_t axis = 0; axis < rpm.size(); ++axis) {
    const auto value = static_cast<uint32_t>(static_cast<int32_t>(rpm[axis]));
    for (unsigned int byte = 0; byte < 4; ++byte) {
      frame.data[4 * axis + byte] = (value >> (8 * byte)) & 0xff;
    }
  }
  transport_.send(frame);
}

void Zlac8015d::confirm_zero_target()
{
  const auto deadline = Clock::now() + 25ms;
  do {
    if (upload(target_velocity, 1, 4) == 0 && upload(target_velocity, 2, 4) == 0) {
      return;
    }
    std::this_thread::sleep_for(2ms);
  } while (Clock::now() < deadline);
  throw std::runtime_error("两轴零速指令未生效");
}

DrivePower Zlac8015d::power()
{
  const auto voltage = upload(0x2035, 0, 2);
  const auto packed = upload(0x6077, 3, 4);
  const int32_t left = packed & 0xffff;
  const int32_t right = packed >> 16;
  return {voltage / 100.0, (left < 0x8000 ? left : left - 0x10000) / 10.0,
    (right < 0x8000 ? right : right - 0x10000) / 10.0};
}

std::array<uint32_t, 2> Zlac8015d::read_parameter(DriveParameter parameter)
{
  const auto index = static_cast<uint16_t>(parameter);
  const auto width = parameter_width(parameter);
  return {upload(index, 1, width), upload(index, 2, width)};
}

void Zlac8015d::set_parameter(
  DriveParameter parameter, const std::array<uint32_t, 2> & values)
{
  const auto index = static_cast<uint16_t>(parameter);
  const auto width = parameter_width(parameter);
  const auto current = read_parameter(parameter);
  if (current == values) {
    return;
  }
  for (uint8_t axis = 0; axis < current.size(); ++axis) {
    if (current[axis] == values[axis]) {
      continue;
    }
    const auto subindex = static_cast<uint8_t>(axis + 1);
    auto observed = current[axis];
    // 驱动器可能先应答再应用，逐轴确认，未生效时只重写该轴一次。
    for (int attempt = 0; attempt < 2 && observed != values[axis]; ++attempt) {
      download(index, subindex, width, values[axis]);
      const auto deadline = Clock::now() + 40ms;
      do {
        observed = upload(index, subindex, width);
        if (observed == values[axis]) {
          break;
        }
        std::this_thread::sleep_for(4ms);
      } while (Clock::now() < deadline);
    }
    if (observed != values[axis]) {
      throw std::runtime_error(
              "驱动器未确认参数 " + hex(index) + ":" + hex(subindex) +
              "，读值 " + std::to_string(observed) + "，要求 " + std::to_string(values[axis]));
    }
  }
  const auto observed = read_parameter(parameter);
  if (observed != values) {
    throw std::runtime_error(
            "驱动器未确认双轴参数 " + hex(index) + "，左/右读值 " +
            std::to_string(observed[0]) + "/" + std::to_string(observed[1]) +
            "，要求 " + std::to_string(values[0]) + "/" + std::to_string(values[1]));
  }
}

void Zlac8015d::start_node()
{
  nmt(0x01);
}

void Zlac8015d::nmt(uint8_t command)
{
  can_frame frame{};
  frame.can_dlc = 2;
  frame.data[0] = command;
  frame.data[1] = node_id_;
  transport_.send(frame);
}

void Zlac8015d::transition(uint16_t control, uint16_t expected)
{
  download(control_word, 0, 2, control);
  const auto end = Clock::now() + 150ms;
  do {
    if ((healthy_status() & axis_state_mask) == (uint32_t{expected} << 16 | expected)) {
      return;
    }
    std::this_thread::sleep_for(4ms);
  } while (Clock::now() < end);
  throw std::runtime_error("两轴未进入预期状态 " + hex(expected));
}

bool Zlac8015d::reset_link()
{
  // 恢复总线后的第一条命令先停用，避免旧的控制字随通信恢复而生效。
  stop_required_ = true;
  download(control_word, 0, 2, 0);
  clear_velocity();
  const auto deadline = Clock::now() + 600ms;
  do {
    const bool disabled = !(status() & enabled_bits) && upload(control_word, 0, 2) == 0 &&
      upload(target_velocity, 1, 4) == 0 && upload(target_velocity, 2, 4) == 0;
    stop_required_ = !disabled;
    if (disabled && feedback().velocity_tenths_rpm == std::array<int32_t, 2>{})
    {
      return true;
    }
    std::this_thread::sleep_for(20ms);
  } while (Clock::now() < deadline);
  if (stop_required_) {
    throw std::runtime_error("CAN 连接后未确认双轮停用");
  }
  return false;
}

void Zlac8015d::enable(std::chrono::milliseconds io_period, bool pdo_velocity)
{
  inverted_inputs_ = upload(0x2030, 1, 2);
  stop_inputs_ = 0;
  for (uint8_t input = 0; input < 2; ++input) {
    if (upload(0x2030, 2 + input, 2) == 9) {
      stop_inputs_ |= 1U << input;
    }
  }
  if ((healthy_status() & enabled_bits) || upload(control_word, 0, 2) != 0) {
    throw std::runtime_error("使能前需确认驱动器已停用");
  }
  for (uint8_t axis = 0; axis < 2; ++axis) {
    const auto hall = upload(0x2034, axis + 1, 2);
    if (hall == 0 || hall >= 7) {
      throw std::runtime_error(
              "使能前霍尔反馈异常，轴 " + std::to_string(axis + 1) +
              "，读值 " + std::to_string(hall));
    }
  }
  constexpr std::array<int32_t, 2> zero{};
  auto speeds = feedback().velocity_tenths_rpm;
  const auto standstill_deadline = Clock::now() + 200ms;
  while (speeds != zero && Clock::now() < standstill_deadline) {
    std::this_thread::sleep_for(io_period);
    speeds = feedback().velocity_tenths_rpm;
  }
  if (speeds != zero) {
    throw std::runtime_error(
            "使能前未读到双轴零速，左/右读值 " +
            std::to_string(speeds[0]) + "/" + std::to_string(speeds[1]) + "（0.1 rpm）");
  }
  if ((healthy_status() & enabled_bits) || upload(control_word, 0, 2) != 0) {
    throw std::runtime_error("确认零速期间驱动器状态改变");
  }
  const auto watchdog = std::chrono::milliseconds(upload(0x2000, 0, 2));
  if (watchdog < 2 * io_period || watchdog > 250ms) {
    throw std::runtime_error("驱动器通讯掉线保护须介于两个 CAN 更新周期及 250 ms 之间");
  }

  try {
    stop_required_ = true;
    start_node();
    // RPDO 映射 60FF:01/02 对应异步轴控制，SDO 60FF:03 对应同步双轴控制。
    const uint32_t control_mode = pdo_velocity ? 0 : 1;
    download(wheel_control_mode, 0, 2, control_mode);
    download(0x6060, 0, 1, 3);
    if (upload(wheel_control_mode, 0, 2) != control_mode || upload(0x6061, 0, 1) != 3) {
      throw std::runtime_error("驱动器未进入指定的双轴速度模式");
    }
    clear_velocity();
    confirm_zero_target();
    transition(0x06, 0x21);
    transition(0x07, 0x23);
    transition(0x0f, 0x27);
  } catch (...) {
    stop();
    throw;
  }
}

void Zlac8015d::set_velocity(std::array<int16_t, 2> rpm)
{
  // 同一帧给定两轴，低 16 位是左轮，高 16 位是右轮。
  const uint32_t packed = uint32_t{static_cast<uint16_t>(rpm[1])} << 16 |
    static_cast<uint16_t>(rpm[0]);
  download(target_velocity, 3, 4, packed);
}

void Zlac8015d::clear_velocity()
{
  // 重连时驱动器可能已经重启，按照实读的轴控制模式清零。
  if (upload(wheel_control_mode, 0, 2) == 0) {
    download(target_velocity, 1, 4, 0);
    download(target_velocity, 2, 4, 0);
  } else {
    set_velocity({0, 0});
  }
}

bool Zlac8015d::parking_enabled()
{
  const auto mode = upload(0x2026, 4, 2);
  if (mode > 1) {
    throw std::runtime_error("驻车模式读值无效");
  }
  return mode == 1;
}

void Zlac8015d::set_parking(bool enabled)
{
  if (parking_enabled() == enabled) {
    return;
  }
  download(0x2026, 4, 2, enabled ? 1 : 0);
  if (parking_enabled() != enabled) {
    throw std::runtime_error("驱动器未确认驻车模式");
  }
}

bool Zlac8015d::stop() noexcept
{
  try {
    download(control_word, 0, 2, 0);
  } catch (...) {
    // 即使控制字超时，仍尝试清零速度并核对停用状态。
  }
  try {
    clear_velocity();
    const bool stopped = !(status() & enabled_bits) && upload(control_word, 0, 2) == 0 &&
      upload(target_velocity, 1, 4) == 0 && upload(target_velocity, 2, 4) == 0;
    if (stopped) {
      stop_required_ = false;
    }
    return stopped;
  } catch (...) {
    return false;
  }
}
}  // namespace tuzibot
