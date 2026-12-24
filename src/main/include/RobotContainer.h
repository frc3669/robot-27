// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once
#include <wpi/driverstation/GenericHID.hpp>
#include <wpi/driverstation/DriverStation.hpp>
#include <wpi/tunables/Selectable.hpp>
#include <wpi/math/kinematics/SwerveDriveKinematics.hpp>
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/button/CommandJoystick.hpp>

#include "Constants.h"
#include "subsystems/Swerve.h"
#include "subsystems/Turret.h"

/**
 * This class is where the bulk of the robot should be declared.  Since
 * Command-based is a "declarative" paradigm, very little robot logic should
 * actually be handled in the {@link Robot} periodic methods (other than the
 * scheduler calls).  Instead, the structure of the robot (including subsystems,
 * commands, and trigger mappings) should be declared here.
 */
class RobotContainer {
 public:
  RobotContainer();

  wpi::cmd::Command* GetAutonomousCommand();
  void ConfigureChooser();
  void ConfigureDefaultCommands();
  void InitializeOdometry();
  
 // ScoringMech m_scoringMech{&m_XKeys};

 private:
  wpi::GenericHID & m_driverController = wpi::DriverStation::GetGenericHID(0);
  wpi::cmd::CommandGenericHID m_XKeys{1};
  wpi::cmd::CommandGenericHID m_cmdDriverController{0};
  
  // subsystems...
  Swerve m_drive{0};
  // Climb m_climber{};
  Turret m_turret{&m_drive, &m_XKeys};

  // autonomous routines
  std::optional<wpi::cmd::CommandPtr> m_blueTrench;
  std::optional<wpi::cmd::CommandPtr> m_blueNeutralZone;
  std::optional<wpi::cmd::CommandPtr> m_blueDepot;
  std::optional<wpi::cmd::CommandPtr> m_redTrench;
  std::optional<wpi::cmd::CommandPtr> m_redNeutralZone;
  std::optional<wpi::cmd::CommandPtr> m_redDepot;

  wpi::tunables::Selectable<wpi::cmd::Command*> m_chooser;

  void ConfigureBindings();
  void RegisterNamedCommands();
};
