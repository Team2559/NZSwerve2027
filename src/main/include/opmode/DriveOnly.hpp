// Copyright (c) FRC 2559, FIRST, and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <wpi/commands2/button/CommandGamepad.hpp>
#include <wpi/opmode/OpMode.hpp>

#include <tuple>

#include "Constants.hpp"
#include "Robot.hpp"

class DriveOnly final : public wpi::OpMode {
public:
  explicit DriveOnly(Robot& robot);

  void Start() override;
  void End() override;

  /// Process controller inputs into percentage robot velocities; returns an x,
  /// y, ω, fieldOriented tuple
  std::tuple<double, double, double, bool> GetDriveTeleopControls();

private:
  Robot& robot;

  wpi::cmd::CommandGamepad m_driverController{
    OperatorConstants::DRIVER_CONTROLLER_PORT
  };

  // Drive control mode flags for holonomic drivetrains (like swerve)
  bool m_fieldOriented = true;
  bool m_triggerSpeedEnabled = false;
  bool m_isRedAlliance = false;

  void SetupDriverBindings();
  void TeardownDriverBindings();
};
