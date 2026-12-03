// Copyright (c) FRC 2559, FIRST, and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "helpers/SysIdOpMode.hpp"

wpi::cmd::CommandPtr SysIdOpMode::Quasistatic(wpi::cmd::sysid::Direction direction) {
  return m_routine->Quasistatic(direction).OnlyWhile([this]() { return wpi::RobotState::GetOpModeId() == m_id; });
}

wpi::cmd::CommandPtr SysIdOpMode::Dynamic(wpi::cmd::sysid::Direction direction) {
  return m_routine->Dynamic(direction).OnlyWhile([this]() { return wpi::RobotState::GetOpModeId() == m_id; });
}
