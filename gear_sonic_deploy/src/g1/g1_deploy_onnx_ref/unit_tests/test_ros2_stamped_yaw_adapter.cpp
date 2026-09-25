#include "gtest/gtest.h"

#include "../include/input_interface/ros2_stamped_yaw_adapter.hpp"

#include <array>
#include <bit>
#include <cstdint>
#include <limits>

using sonic::Ros2StampedYawAdapter;

TEST(Ros2StampedYawAdapter, PreservesExistingPlannerYawSignAtMessageTime) {
  Ros2StampedYawAdapter yaw;
  EXPECT_DOUBLE_EQ(yaw.Accept(10.0, 0.3), 0.0);
  EXPECT_NEAR(yaw.Accept(10.02, 0.3), 0.006, 1e-12);
  // Input polling between messages must never add more yaw.
  EXPECT_NEAR(yaw.Accept(10.04, 0.3), 0.006, 1e-12);
  EXPECT_NEAR(yaw.Accept(10.06, -0.3), 0.006, 1e-12);
  EXPECT_NEAR(yaw.Accept(10.08, -0.3), -0.006, 1e-12);
}

TEST(Ros2StampedYawAdapter, HoldsThePrecedingRateAcrossEachMessageInterval) {
  Ros2StampedYawAdapter yaw;
  EXPECT_DOUBLE_EQ(yaw.Accept(0.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(0.02, 0.3), 0.0);
  EXPECT_NEAR(yaw.Accept(0.04, 0.0), 0.006, 1e-12);
  EXPECT_DOUBLE_EQ(yaw.Accept(0.06, 0.0), 0.0);
}

TEST(Ros2StampedYawAdapter, DuplicateTimestampHasNoYawAndUpdatesTheBoundaryRate) {
  Ros2StampedYawAdapter yaw;
  EXPECT_DOUBLE_EQ(yaw.Accept(1.0, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.0, -0.2), 0.0);
  EXPECT_NEAR(yaw.Accept(1.02, -0.2), -0.004, 1e-12);
}

TEST(Ros2StampedYawAdapter, ClockRollbackAndLargeGapRebaseWithoutJump) {
  Ros2StampedYawAdapter yaw;
  EXPECT_DOUBLE_EQ(yaw.Accept(1.0, 0.3), 0.0);
  EXPECT_FALSE(yaw.LastSampleRebased());
  EXPECT_NEAR(yaw.Accept(1.02, 0.3), 0.006, 1e-12);
  EXPECT_DOUBLE_EQ(yaw.Accept(0.5, 0.3), 0.0);
  EXPECT_TRUE(yaw.LastSampleRebased());
  EXPECT_NEAR(yaw.Accept(0.52, 0.3), 0.006, 1e-12);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.0, 0.3), 0.0);
  EXPECT_TRUE(yaw.LastSampleRebased());
  EXPECT_NEAR(yaw.Accept(1.02, 0.3), 0.006, 1e-12);
}

TEST(Ros2StampedYawAdapter, InvalidValuesDiscardTheOldClockAndCommand) {
  Ros2StampedYawAdapter yaw;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_DOUBLE_EQ(yaw.Accept(1.0, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(nan, 0.3), 0.0);
  EXPECT_TRUE(yaw.LastSampleRebased());
  EXPECT_DOUBLE_EQ(yaw.Accept(1.02, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.04, inf), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.06, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(-1.0, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.08, 0.3), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.10, 1.01), 0.0);
  EXPECT_DOUBLE_EQ(yaw.Accept(1.12, 0.3), 0.0);
  EXPECT_NEAR(yaw.Accept(1.14, 0.3), 0.006, 1e-12);
  yaw.Reset();
  EXPECT_DOUBLE_EQ(yaw.Accept(2.0, 0.3), 0.0);
}

TEST(Ros2StampedYawAdapter, RejectsIeeeNonFiniteBitsUnderFastMath) {
  // Construct exact bit patterns: -ffast-math may otherwise treat a floating
  // NaN/Inf comparison as unreachable and delete the check under test.
  const std::array<double, 4> invalid = {
      std::bit_cast<double>(std::uint64_t{0x7ff8000000000001ULL}),
      std::bit_cast<double>(std::uint64_t{0xfff8000000000001ULL}),
      std::bit_cast<double>(std::uint64_t{0x7ff0000000000000ULL}),
      std::bit_cast<double>(std::uint64_t{0xfff0000000000000ULL}),
  };
  for (double bad : invalid) {
    Ros2StampedYawAdapter timestamp_yaw;
    EXPECT_DOUBLE_EQ(timestamp_yaw.Accept(1.0, 0.3), 0.0);
    EXPECT_DOUBLE_EQ(timestamp_yaw.Accept(bad, 0.3), 0.0);
    EXPECT_TRUE(timestamp_yaw.LastSampleRebased());
    EXPECT_DOUBLE_EQ(timestamp_yaw.Accept(1.02, 0.3), 0.0);

    Ros2StampedYawAdapter rate_yaw;
    EXPECT_DOUBLE_EQ(rate_yaw.Accept(1.0, 0.3), 0.0);
    EXPECT_DOUBLE_EQ(rate_yaw.Accept(1.02, bad), 0.0);
    EXPECT_TRUE(rate_yaw.LastSampleRebased());
    EXPECT_DOUBLE_EQ(rate_yaw.Accept(1.04, 0.3), 0.0);
  }
}
