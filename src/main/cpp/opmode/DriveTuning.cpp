// Copyright (c) FRC 2559, FIRST, and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "opmode/DriveTuning.hpp"

#include <wpi/commands2/Commands.hpp>
#include <wpi/tunables/Tunables.hpp>

DriveTuning::DriveTuning(Robot& robot) :
    robot{robot},
    driveOnly{robot},
    steerOnly{
      wpi::cmd::Run([this]() {
        const auto controls = driveOnly.GetDriveTeleopControls();

        this->robot.m_driveSubsystem.SteerTo(
          std::get<0>(controls) * DriveConstants::kMaxDriveSpeed,
          std::get<1>(controls) * DriveConstants::kMaxDriveSpeed,
          std::get<2>(controls) * DriveConstants::kMaxTurnRate,
          std::get<3>(controls)
        );
      },
                    {&robot.m_driveSubsystem})
        .WithName("Steer Only")
    } {
}

void DriveTuning::Start() {
  driveOnly.Start();
  m_driverController.Start().WhileTrue(
    robot.m_driveSubsystem.SysId()
  );
  m_driverController.Back().ToggleOnTrue(
    steerOnly.get()
  );

  wpi::tunables::Publish("Drive/Steer Only", *steerOnly.get());
}

void DriveTuning::End() {
  driveOnly.End();
}
