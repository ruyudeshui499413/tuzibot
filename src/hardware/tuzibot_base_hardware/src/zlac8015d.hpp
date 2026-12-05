#pragma once

#include "socket_can.hpp"

#include <array>
#include <cstdint>

namespace tuzibot
{
struct WheelFeedback
{
  std::array<int32_t, 2> position{};
  std::array<int32_t, 2> velocity_tenths_rpm{};
};

struct DrivePower
{
  double voltage;
  double left_motor_current;
  double right_motor_current;
};

struct PdoChannel
{
  uint32_t cob_id;
  uint8_t type;
  uint8_t count;
  uint16_t inhibit_time;
  uint16_t event_time;
  std::array<uint32_t, 2> mapping;

  bool operator==(const PdoChannel & other) const;
};

using WheelPdoConfiguration = std::array<PdoChannel, 3>;

enum class DriveParameter : uint16_t
{
  speed_smoothing = 0x2018, speed_kp = 0x201d, speed_ki = 0x201e,
  acceleration = 0x6083, deceleration = 0x6084
};

class Zlac8015d
{
public:
  Zlac8015d(CanTransport & transport, uint8_t node_id);
  WheelFeedback feedback();
  WheelFeedback active_feedback();
  bool ready_for_activation();
  DrivePower power();
  WheelPdoConfiguration pdo_configuration();
  void configure_pdo(const WheelPdoConfiguration & settings);
  void configure_pdo_100hz();
  void start_node();
  void accept_pdo_feedback(const can_frame & frame);
  std::optional<WheelFeedback> fresh_pdo_feedback() const;
  void send_pdo_velocity(std::array<int16_t, 2> rpm);
  void check_active();
  void confirm_zero_target();
  std::array<uint32_t, 2> read_parameter(DriveParameter parameter);
  void set_parameter(DriveParameter parameter, const std::array<uint32_t, 2> & values);
  bool reset_link();
  void enable(std::chrono::milliseconds io_period, bool pdo_velocity = false);
  void set_velocity(std::array<int16_t, 2> rpm);
  bool parking_enabled();
  void set_parking(bool enabled);
  bool stop() noexcept;
  bool stop_required() const {return stop_required_;}

private:
  uint32_t upload(uint16_t index, uint8_t subindex, uint8_t width);
  void download(uint16_t index, uint8_t subindex, uint8_t width, uint32_t value);
  uint32_t exchange(can_frame request, uint8_t reply_code);
  uint32_t status();
  uint32_t healthy_status();
  void clear_velocity();
  void transition(uint16_t control, uint16_t expected);
  void nmt(uint8_t command);

  CanTransport & transport_;
  uint8_t node_id_;
  uint32_t stop_inputs_{};
  uint32_t inverted_inputs_{};
  bool stop_required_{};
  WheelFeedback pdo_feedback_{};
  Clock::time_point pdo_position_at_{}, pdo_velocity_at_{};
};
}  // namespace tuzibot
