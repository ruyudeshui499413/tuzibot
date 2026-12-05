#include "socket_can.hpp"

#include <cerrno>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <system_error>
#include <unistd.h>

namespace tuzibot
{
namespace
{
[[noreturn]] void io_error(const char * operation)
{
  throw CanLinkError(std::system_error(errno, std::generic_category(), operation).what());
}
}  // namespace

SocketCan::SocketCan(const std::string & device, canid_t response_id)
: SocketCan(device, std::vector<canid_t>{response_id})
{}

SocketCan::SocketCan(const std::string & device, const std::vector<canid_t> & response_ids)
: fd_(::socket(AF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW))
{
  if (fd_ < 0) {
    io_error("打开 SocketCAN");
  }
  try {
    const unsigned int index = ::if_nametoindex(device.c_str());
    if (index == 0) {
      io_error("查询 CAN 接口");
    }
    std::vector<can_filter> filters;
    filters.reserve(response_ids.size());
    for (const auto id : response_ids) {
      filters.push_back({id, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG});
    }
    if (::setsockopt(
        fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), filters.size() * sizeof(can_filter)) < 0)
    {
      io_error("设置 CAN 接收过滤");
    }
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    if (::bind(fd_, reinterpret_cast<const sockaddr *>(&address), sizeof(address)) < 0) {
      io_error("绑定 CAN 接口");
    }
  } catch (...) {
    ::close(fd_);
    throw;
  }
}

SocketCan::~SocketCan()
{
  ::close(fd_);
}

void SocketCan::send(const can_frame & frame)
{
  if (::write(fd_, &frame, sizeof(frame)) != sizeof(frame)) {
    io_error("发送 CAN 帧");
  }
}

std::optional<can_frame> SocketCan::try_receive()
{
  can_frame frame{};
  ssize_t received;
  do {
    received = ::read(fd_, &frame, sizeof(frame));
  } while (received < 0 && errno == EINTR);
  if (received == sizeof(frame)) {
    return frame;
  }
  if (received < 0 && errno != EAGAIN) {
    io_error("读取 CAN 帧");
  }
  return std::nullopt;
}

can_frame SocketCan::receive(Clock::time_point deadline)
{
  while (true) {
    const auto now = Clock::now();
    if (now >= deadline) {
      break;
    }
    const auto timeout = std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
    pollfd descriptor{fd_, POLLIN, 0};
    const int result = ::poll(&descriptor, 1, static_cast<int>(timeout.count()));
    if (result == 0) {
      break;
    }
    if (result < 0) {
      if (errno == EINTR) {
        continue;
      }
      io_error("等待 CAN 帧");
    }
    if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
      throw CanLinkError("CAN 接口失效");
    }
    if (const auto frame = try_receive()) {
      return *frame;
    }
  }
  throw CanLinkError("CANopen 接收超时");
}
}  // namespace tuzibot
