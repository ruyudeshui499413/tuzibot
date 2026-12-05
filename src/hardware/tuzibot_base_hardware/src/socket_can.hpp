#pragma once

#include <chrono>
#include <linux/can.h>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace tuzibot
{
using Clock = std::chrono::steady_clock;

class CanLinkError : public std::runtime_error
{
public:
  using std::runtime_error::runtime_error;
};

class CanTransport
{
public:
  virtual ~CanTransport() = default;
  virtual void send(const can_frame & frame) = 0;
  virtual can_frame receive(Clock::time_point deadline) = 0;
};

class SocketCan final : public CanTransport
{
public:
  SocketCan(const std::string & device, canid_t response_id);
  SocketCan(const std::string & device, const std::vector<canid_t> & response_ids);
  ~SocketCan() override;
  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;
  void send(const can_frame & frame) override;
  can_frame receive(Clock::time_point deadline) override;
  std::optional<can_frame> try_receive();

private:
  int fd_;
};
}  // namespace tuzibot
