// Copyright 2026 CME Research
// SPDX-License-Identifier: GPL-3.0-only
//
// StopGate: software e-stop and robot-state heartbeat gating of the velocity path.

#include <gtest/gtest.h>

#include "cmeresearch_stepper_driver/stop_gate.hpp"

using cmeresearch_stepper_driver::StopGate;
using Reason = cmeresearch_stepper_driver::StopGate::Reason;

namespace
{
constexpr double kStart = 100.0;
constexpr double kTimeout = 1.0;
}  // namespace

TEST(StopGate, EmergencyStopBlocksVelocity)
{
  StopGate gate(kTimeout, kStart);
  gate.on_robot_state(kStart + 0.1, false);
  EXPECT_FALSE(gate.blocked(kStart + 0.2));
  gate.on_robot_state(kStart + 0.3, true);
  EXPECT_TRUE(gate.blocked(kStart + 0.3));
  EXPECT_EQ(gate.reason(kStart + 0.4), Reason::EmergencyStop);
}

TEST(StopGate, LeavingEmergencyStopAllowsAgain)
{
  StopGate gate(kTimeout, kStart);
  gate.on_robot_state(kStart + 0.1, true);
  EXPECT_TRUE(gate.blocked(kStart + 0.2));
  gate.on_robot_state(kStart + 0.5, false);
  EXPECT_FALSE(gate.blocked(kStart + 0.5));
  EXPECT_EQ(gate.reason(kStart + 0.6), Reason::None);
}

TEST(StopGate, EmergencyStopBlocksEvenWithHeartbeatDisabled)
{
  StopGate gate(0.0, kStart);
  gate.on_robot_state(kStart, true);
  EXPECT_EQ(gate.reason(kStart + 10.0), Reason::EmergencyStop);
}

TEST(StopGate, HeartbeatTimeoutBlocks)
{
  StopGate gate(kTimeout, kStart);
  gate.on_robot_state(kStart + 0.5, false);
  EXPECT_FALSE(gate.blocked(kStart + 1.4));
  EXPECT_FALSE(gate.blocked(kStart + 1.5));   // exactly the timeout: still allowed
  EXPECT_EQ(gate.reason(kStart + 1.51), Reason::StateTimeout);
  // A new state message clears it.
  gate.on_robot_state(kStart + 2.0, false);
  EXPECT_FALSE(gate.blocked(kStart + 2.0));
}

TEST(StopGate, LatchedEmergencyStopTakesPrecedenceOverTimeout)
{
  StopGate gate(kTimeout, kStart);
  gate.on_robot_state(kStart, true);
  EXPECT_EQ(gate.reason(kStart + 5.0), Reason::EmergencyStop);
}

TEST(StopGate, TimeoutZeroDisablesHeartbeat)
{
  StopGate gate(0.0, kStart);
  EXPECT_FALSE(gate.blocked(kStart + 1000.0));   // never received a state
  gate.on_robot_state(kStart + 1.0, false);
  EXPECT_FALSE(gate.blocked(kStart + 1000.0));
}

TEST(StopGate, NegativeTimeoutDisablesHeartbeat)
{
  StopGate gate(-1.0, kStart);
  EXPECT_FALSE(gate.blocked(kStart + 1000.0));
}

TEST(StopGate, NotArmedBeforeFirstMessageUntilTimeoutSinceStart)
{
  StopGate gate(kTimeout, kStart);
  // No state machine yet: allowed during the first timeout after start ...
  EXPECT_FALSE(gate.blocked(kStart));
  EXPECT_FALSE(gate.blocked(kStart + 0.9));
  // ... then a driver without any state machine stops as well.
  EXPECT_EQ(gate.reason(kStart + 1.01), Reason::StateTimeout);
  // The first message arms the heartbeat from its receive time.
  gate.on_robot_state(kStart + 3.0, false);
  EXPECT_FALSE(gate.blocked(kStart + 3.9));
  EXPECT_TRUE(gate.blocked(kStart + 4.01));
}

TEST(StopGate, ReasonNames)
{
  EXPECT_STREQ(cmeresearch_stepper_driver::to_string(Reason::None), "none");
  EXPECT_STREQ(cmeresearch_stepper_driver::to_string(Reason::EmergencyStop), "emergency stop");
  EXPECT_STREQ(cmeresearch_stepper_driver::to_string(Reason::StateTimeout),
    "robot state timeout");
}
