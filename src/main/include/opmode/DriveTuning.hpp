// Copyright (c) FRC 2559, FIRST, and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandGamepad.hpp>
#include <wpi/opmode/OpMode.hpp>

#include "Constants.hpp"
#include "Robot.hpp"
#include "opmode/DriveOnly.hpp"

class DriveTuning final : public wpi::OpMode {
public:
  explicit DriveTuning(Robot& robot);

  void Start() override;
  void End() override;

private:
  Robot& robot;

  wpi::cmd::CommandGamepad m_driverController{
    OperatorConstants::DRIVER_CONTROLLER_PORT
  };

  DriveOnly driveOnly;

  wpi::cmd::CommandPtr steerOnly;
};
