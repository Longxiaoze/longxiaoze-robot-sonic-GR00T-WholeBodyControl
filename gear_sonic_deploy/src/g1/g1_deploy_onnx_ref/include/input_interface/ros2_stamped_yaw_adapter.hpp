#ifndef ROS2_STAMPED_YAW_ADAPTER_HPP
#define ROS2_STAMPED_YAW_ADAPTER_HPP

#include <bit>
#include <cmath>
#include <cstdint>

namespace sonic {

/**
 * Integrate stamped ROS angular velocity into SONIC's planner heading.
 *
 * The preceding sample's rate applies over the interval ending at the new
 * sample (zero-order hold).  Preserve the ROS input handler's existing yaw
 * sign: the real G1 response is not inferred from a single transient turn.
 * Input-thread polls never advance this clock; only a new ROS timestamp can.
 */
class Ros2StampedYawAdapter {
 public:
  static constexpr double kMaximumSampleGapSeconds = 0.25;
  static constexpr double kMaximumAngularRateRadPerSecond = 1.0;

  void Reset() noexcept {
    has_previous_ = false;
    previous_timestamp_ = 0.0;
    previous_rate_ = 0.0;
    last_sample_rebased_ = false;
  }

  bool LastSampleRebased() const noexcept { return last_sample_rebased_; }

  double Accept(double timestamp, double angular_z) noexcept {
    last_sample_rebased_ = false;
    if (!IsFiniteBits(timestamp) || timestamp < 0.0 ||
        !IsFiniteBits(angular_z) ||
        std::abs(angular_z) > kMaximumAngularRateRadPerSecond) {
      Reset();
      last_sample_rebased_ = true;
      return 0.0;
    }

    if (!has_previous_ || timestamp < previous_timestamp_) {
      last_sample_rebased_ = has_previous_;
      previous_timestamp_ = timestamp;
      previous_rate_ = angular_z;
      has_previous_ = true;
      return 0.0;
    }

    const double elapsed = timestamp - previous_timestamp_;
    const double preceding_rate = previous_rate_;
    previous_timestamp_ = timestamp;
    previous_rate_ = angular_z;

    // Repeated stamps consume no simulation time.  Rebase after a long gap:
    // replaying an old velocity through a pause or missing stream is unsafe.
    if (elapsed > kMaximumSampleGapSeconds) {
      last_sample_rebased_ = true;
      return 0.0;
    }
    if (elapsed <= 0.0) {
      return 0.0;
    }
    return preceding_rate * elapsed;
  }

 private:
  // The deploy target uses -ffast-math, under which std::isfinite(x) may be
  // optimized to true even for NaN/Inf.  Inspect the IEEE-754 exponent bits
  // with integer operations so malformed ROS messages still reset the clock.
  static bool IsFiniteBits(double value) noexcept {
    constexpr std::uint64_t kExponentMask = 0x7ff0000000000000ULL;
    return (std::bit_cast<std::uint64_t>(value) & kExponentMask) != kExponentMask;
  }

  bool has_previous_ = false;
  double previous_timestamp_ = 0.0;
  double previous_rate_ = 0.0;
  bool last_sample_rebased_ = false;
};

}  // namespace sonic

#endif  // ROS2_STAMPED_YAW_ADAPTER_HPP
