// Copyright 2026 CME Research
// SPDX-License-Identifier: GPL-3.0-only

// Decides whether the velocity path is blocked by the software emergency stop
// or by a silent state machine (heartbeat loss). Header-only and free of ROS /
// TinkerForge so it can be unit tested directly.
//
// This is a SOFTWARE stop that supplements a hardware emergency stop. It is not
// a safety function in the sense of EN ISO 13849.

#ifndef CMERESEARCH_STEPPER_DRIVER__STOP_GATE_HPP_
#define CMERESEARCH_STEPPER_DRIVER__STOP_GATE_HPP_

namespace cmeresearch_stepper_driver
{

/// Blocks velocity commands while the robot is in emergency stop or the
/// robot state has not been received for `timeout_s`.
///
/// Times are seconds on a monotonic clock (message receive time, not the
/// header stamp). The heartbeat counts from `start_s` until the first robot
/// state arrives, so a driver started without any state machine also stops
/// once the timeout has passed.
class StopGate
{
public:
  enum class Reason { None, EmergencyStop, StateTimeout };

  /// timeout_s <= 0 disables the heartbeat check (e-stop still blocks).
  StopGate(double timeout_s, double start_s)
  : timeout_s_(timeout_s), last_state_s_(start_s) {}

  /// A robot state message was received at `now_s`.
  void on_robot_state(double now_s, bool emergency_stop)
  {
    last_state_s_ = now_s;
    emergency_stop_ = emergency_stop;
  }

  /// Why velocity commands are blocked at `now_s` (None: they are allowed).
  /// A latched emergency stop takes precedence over the heartbeat loss.
  Reason reason(double now_s) const
  {
    if (emergency_stop_) {
      return Reason::EmergencyStop;
    }
    if (timeout_s_ > 0.0 && now_s - last_state_s_ > timeout_s_) {
      return Reason::StateTimeout;
    }
    return Reason::None;
  }

  bool blocked(double now_s) const {return reason(now_s) != Reason::None;}

  double timeout() const {return timeout_s_;}

private:
  double timeout_s_;
  double last_state_s_;
  bool emergency_stop_ = false;
};

inline const char * to_string(StopGate::Reason reason)
{
  switch (reason) {
    case StopGate::Reason::EmergencyStop: return "emergency stop";
    case StopGate::Reason::StateTimeout: return "robot state timeout";
    case StopGate::Reason::None: break;
  }
  return "none";
}

}  // namespace cmeresearch_stepper_driver

#endif  // CMERESEARCH_STEPPER_DRIVER__STOP_GATE_HPP_
