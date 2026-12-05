#include "zlac8015d.hpp"

#include <gtest/gtest.h>
#include <stdexcept>
#include <map>
#include <vector>

namespace tuzibot
{
namespace
{
using namespace std::chrono_literals;

class FakeCan final : public CanTransport
{
public:
  void send(const can_frame & frame) override
  {
    if (frame.can_id == 0) {
      ASSERT_EQ(frame.can_dlc, 2);
      EXPECT_EQ(frame.data[0], 1);
      EXPECT_EQ(frame.data[1], 5);
      return;
    }
    ASSERT_EQ(frame.can_id, 0x605U);
    ASSERT_EQ(frame.can_dlc, 8);
    reply_ = frame;
    reply_.can_id = 0x585;
    const uint16_t index = (uint16_t{frame.data[2]} << 8) | frame.data[1];
    const uint8_t sub = frame.data[3];
    const auto address = std::make_pair(index, sub);
    if (frame.data[0] == 0x40) {
      reply_.data[0] = index == 0x6061 ? 0x4f :
        (index == 0x6041 || index == 0x603f || index == 0x6064 ||
        index == 0x606c || index == 0x60ff) ? 0x43 : 0x4b;
      encode(registers[address]);
      if (index == 0x606c && sub == 1 && jitter_once) {
        encode(1);
        jitter_once = false;
      }
    } else {
      uint32_t value = 0;
      for (unsigned int byte = 0; byte < 4; ++byte) {
        value |= uint32_t{frame.data[4 + byte]} << (8 * byte);
      }
      writes.emplace_back(index, sub, value);
      if (index == 0x6040 && value == 0 && reject_disable) {
        reply_.data[0] = 0x80;
        encode(0x08000000);
        return;
      }
      if (index == 0x6040) {
        const std::map<uint32_t, uint32_t> states{
          {0, 0x10601060}, {6, 0x10211021}, {7, 0x10231023}, {15, 0x10271027}};
        registers[{0x6041, 0}] = states.at(value);
        if (value == 7 && fault_on_switch_on) {
          registers[{0x603f, 0}] = 0x200;
        }
      }
      if (index == 0x6060) {
        registers[{0x6061, 0}] = value;
      }
      if (index == 0x60ff && sub == 3) {
        registers[{0x60ff, 1}] = value & 0xffff;
        registers[{0x60ff, 2}] = value >> 16;
      }
      registers[address] = value;
      reply_.data[0] = 0x60;
      encode(0);
    }
  }

  can_frame receive(Clock::time_point) override
  {
    if (disconnected) {
      throw std::runtime_error("CAN 断开");
    }
    return reply_;
  }

  std::map<std::pair<uint16_t, uint8_t>, uint32_t> registers{
    {{0x2034, 1}, 2}, {{0x2034, 2}, 2}, {{0x2000, 0}, 100}};
  std::vector<std::tuple<uint16_t, uint8_t, uint32_t>> writes;
  bool fault_on_switch_on{};
  bool reject_disable{};
  bool disconnected{};
  bool jitter_once{};

private:
  void encode(uint32_t value)
  {
    for (unsigned int byte = 0; byte < 4; ++byte) {
      reply_.data[4 + byte] = (value >> (8 * byte)) & 0xff;
    }
  }

  can_frame reply_{};
};

TEST(Zlac8015d, EnablesBothAxesAndReadsSignedFeedback)
{
  FakeCan can;
  Zlac8015d drive(can, 5);
  drive.enable(20ms);
  ASSERT_TRUE(drive.stop_required());
  can.registers[{0x6064, 1}] = 0xffffff9c;
  can.registers[{0x6064, 2}] = 16384;
  can.registers[{0x606c, 1}] = 0xffffffce;
  auto sample = drive.active_feedback();
  EXPECT_EQ(sample.position, (std::array<int32_t, 2>{-100, 16384}));
  EXPECT_EQ(sample.velocity_tenths_rpm, (std::array<int32_t, 2>{-50, 0}));
  drive.set_velocity({-5, 7});
  EXPECT_EQ(can.writes.back(), std::make_tuple(0x60ff, 3, 0x0007fffb));
  EXPECT_TRUE(drive.stop());
  EXPECT_FALSE(drive.stop_required());
  EXPECT_EQ(can.registers.at({0x6040, 0}), 0U);
  EXPECT_EQ(can.registers.at({0x60ff, 3}), 0U);
}

TEST(Zlac8015d, RejectsMissingHallAndActiveLowStop)
{
  FakeCan can;
  Zlac8015d drive(can, 5);
  can.registers[{0x2034, 1}] = 7;
  EXPECT_THROW(drive.enable(20ms), std::runtime_error);
  EXPECT_TRUE(can.writes.empty());
  can.registers[{0x2034, 1}] = 2;
  can.registers[{0x2030, 1}] = 1;
  can.registers[{0x2030, 2}] = 9;
  EXPECT_THROW(drive.enable(20ms), std::runtime_error);
  EXPECT_TRUE(can.writes.empty());
}

TEST(Zlac8015d, WaitsForBothAxesAtZeroBeforeEnabling)
{
  FakeCan can;
  can.jitter_once = true;
  Zlac8015d drive(can, 5);
  ASSERT_NO_THROW(drive.enable(20ms));
  EXPECT_FALSE(can.jitter_once);
  EXPECT_EQ(can.registers.at({0x6040, 0}), 15U);
  EXPECT_TRUE(drive.stop());
}

TEST(Zlac8015d, DisablesWhenFaultOccursDuringActivation)
{
  FakeCan can;
  can.fault_on_switch_on = true;
  Zlac8015d drive(can, 5);
  EXPECT_THROW(drive.enable(20ms), std::runtime_error);
  EXPECT_FALSE(drive.stop_required());
  EXPECT_EQ(can.registers.at({0x6040, 0}), 0U);
  EXPECT_EQ(can.registers.at({0x60ff, 3}), 0U);
  for (const auto & [index, sub, value] : can.writes) {
    EXPECT_FALSE(index == 0x6040 && sub == 0 && value == 15);
  }
}

TEST(Zlac8015d, RetainsStopRequiredWithoutConfirmation)
{
  FakeCan can;
  Zlac8015d drive(can, 5);
  drive.enable(20ms);
  can.reject_disable = true;
  EXPECT_FALSE(drive.stop());
  EXPECT_TRUE(drive.stop_required());
  can.disconnected = true;
  EXPECT_THROW(drive.active_feedback(), std::runtime_error);
  EXPECT_FALSE(drive.stop());
  EXPECT_TRUE(drive.stop_required());
}
}  // namespace
}  // namespace tuzibot
