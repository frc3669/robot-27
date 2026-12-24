// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "RobotContainer.h"
#include "subsystems/Swerve.h"

#include <wpi/tunables/Tunables.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/commands2/button/Trigger.hpp>
//#include "commands/MultiSubsystem.h"
#include <pathplanner/lib/auto/AutoBuilder.h>
#include <pathplanner/lib/path/PathPlannerPath.h>
#include <pathplanner/lib/commands/PathPlannerAuto.h>
#include <pathplanner/lib/auto/NamedCommands.h>
#include <pathplanner/lib/events/EventTrigger.h>

using namespace pathplanner;

RobotContainer::RobotContainer() {
  // Configure the button bindings
  ConfigureBindings();
  RegisterNamedCommands();
  ConfigureChooser();
}

void RobotContainer::ConfigureBindings() {
  // Keypad Controls
  //
  m_XKeys.Button(1).OnTrue(m_turret.cmdOnTopEnd());
  m_XKeys.Button(2).OnTrue(m_turret.cmdOffTopEnd());
  m_XKeys.Button(3).OnTrue(m_turret.cmdRaiseIntake());
  m_XKeys.Button(4).OnTrue(m_turret.cmdRetractIntake());
  m_XKeys.Button(5).OnTrue(m_turret.cmdDeployIntake());

  // scoring mechanism button bindings
  //m_XKeys.Button(9).OnTrue(GeneralCmds::IntakeSafely(m_drive, m_scoringMech));
  //m_XKeys.Button(17).OnTrue(GeneralCmds::HomeSafely(m_drive, m_scoringMech));
  //m_XKeys.Button(6).OnTrue(GeneralCmds::HomeSafely(m_drive, m_scoringMech));
  //m_XKeys.Button(16).OnTrue(m_scoringMech.coralReset());
  //m_XKeys.Button(15).OnTrue(m_scoringMech.setCoralScoringLevel(2));
  //m_XKeys.Button(14).OnTrue(m_scoringMech.setCoralScoringLevel(3));
  //m_XKeys.Button(13).OnTrue(m_scoringMech.setCoralScoringLevel(4));
  //m_XKeys.Button(10).OnTrue(m_scoringMech.ejectCoral());
  //m_XKeys.Button(5).OnTrue(m_scoringMech.intakeAlgae());
  //m_XKeys.Button(3).OnTrue(m_scoringMech.intakeL3_5());  // 
  //m_XKeys.Button(4).OnTrue(m_scoringMech.intakeL2_5());
  //m_XKeys.Button(1).OnTrue(m_scoringMech.goBarge());
  //m_XKeys.Button(2).OnTrue(m_scoringMech.goProcessor());
  //m_XKeys.Button(8).OnTrue(m_scoringMech.ejectAlgae());
  // climber control button bindings
  //m_XKeys.Button(7).OnTrue(m_scoringMech.prepareForClimb());
  //m_XKeys.Button(18).WhileTrue(m_climber.extend());
  //m_XKeys.Button(19).WhileTrue(m_climber.retract());
  // autoscore button bindings
  //m_XKeys.Button(12).OnTrue(Score::ScoreCoral(m_drive, m_scoringMech, false));
  //m_XKeys.Button(11).OnTrue(Score::ScoreCoral(m_drive, m_scoringMech, true));
  //m_cmdDriverController.Button(3).OnTrue(m_scoringMech.intakeCoralAlgae());
}

void RobotContainer::RegisterNamedCommands() {
  NamedCommands::registerCommand("Intake DEPLOY",  m_turret.cmdDeployIntake());
  NamedCommands::registerCommand("Intake RAISE",   m_turret.cmdRaiseIntake());
  NamedCommands::registerCommand("Intake RETRACT", m_turret.cmdRetractIntake());
  NamedCommands::registerCommand("TopEnd ON",  m_turret.cmdOnTopEnd());
  NamedCommands::registerCommand("TopEnd OFF", m_turret.cmdOffTopEnd());

  //NamedCommands::registerCommand("go L4", m_scoringMech.goL4());
  //NamedCommands::registerCommand("score right pole", Score::ScoreCoralForAuto(m_drive, m_scoringMech, false));
  //NamedCommands::registerCommand("score left pole", Score::ScoreCoralForAuto(m_drive, m_scoringMech, true));
}

void RobotContainer::ConfigureChooser() {
  m_blueTrench = PathPlannerAuto("Blue Trench").ToPtr();
  //m_blueNeutralZone = PathPlannerAuto("Blue Neutral Zone").ToPtr();
  //m_blueDepot = PathPlannerAuto("Blue Depot").ToPtr();
  m_redTrench = PathPlannerAuto("Red Trench").ToPtr();
  //m_redNeutralZone = PathPlannerAuto("Red Neutral Zone").ToPtr();
  //m_redDepot = PathPlannerAuto("Red Depot").ToPtr();
  
  if (m_blueTrench.has_value() &&  m_redTrench.has_value()) {
    m_chooser.AddDefault("Blue Trench", m_blueTrench.value().get());
    //m_chooser.Add("Blue Neutral Zone", m_blueNeutralZone.value().get());
    //m_chooser.Add("Blue Depot", m_blueDepot.value().get());
    m_chooser.Add("Red Trench", m_redTrench.value().get());
  } 
  else {
    clog << "failed to get Autonomous Paths\n";
  }
  wpi::tunables::Publish("Auto Mode", m_chooser);

  m_turret.m_shooterTgtChooser.AddDefault("BLUEHub", "BLUEHub");
  m_turret.m_shooterTgtChooser.Add("BLUEDepot", "BLUEDepot");
  m_turret.m_shooterTgtChooser.Add("BLUEOutpost", "BLUEOutpost");
  m_turret.m_shooterTgtChooser.Add("REDHub", "REDHub");
  m_turret.m_shooterTgtChooser.Add("REDDepot", "REDDepot");
  m_turret.m_shooterTgtChooser.Add("REDOutpost", "REDOutpost");
  wpi::tunables::Publish("Turret/Shooter Target", m_turret.m_shooterTgtChooser);

  m_turret.m_cmdActionChooser.AddDefault("NoAction", "NoAction");
  m_turret.m_cmdActionChooser.Add("IntakeRETRACT",  "IntakeRETRACT");
  m_turret.m_cmdActionChooser.Add("IntakeRAISE",    "IntakeRAISE");
  m_turret.m_cmdActionChooser.Add("IntakeDEPLOY",   "IntakeDEPLOY");
  m_turret.m_cmdActionChooser.Add("IntakeENABLE",  "IntakeENABLE");
  m_turret.m_cmdActionChooser.Add("IntakeDISABLE","IntakeDISABLE");
  m_turret.m_cmdActionChooser.Add("SpindexerOFF", "SpindexerOFF");
  m_turret.m_cmdActionChooser.Add("SpindexerON",  "SpindexerON");
  m_turret.m_cmdActionChooser.Add("FeederOFF",    "FeederOFF");
  m_turret.m_cmdActionChooser.Add("FeederON",     "FeederON");
  m_turret.m_cmdActionChooser.Add("ShooterOFF",   "ShooterOFF");
  m_turret.m_cmdActionChooser.Add("ShooterON",    "ShooterON");
  m_turret.m_cmdActionChooser.Add("HoodOFF",      "HoodOFF");
  m_turret.m_cmdActionChooser.Add("HoodON",       "HoodON");
  m_turret.m_cmdActionChooser.Add("TurretOFF",    "TurretOFF");
  m_turret.m_cmdActionChooser.Add("TurretON",     "TurretON");
  m_turret.m_cmdActionChooser.Add("TopEndOFF",    "TopEndOFF");
  m_turret.m_cmdActionChooser.Add("TopEndON",     "TopEndON");
  m_turret.m_cmdActionChooser.Add("ShotTableOFF", "ShotTableOFF");
  m_turret.m_cmdActionChooser.Add("ShotTableON",  "ShotTableON");
  m_turret.m_cmdActionChooser.Add("CompOFF",      "CompOFF");
  m_turret.m_cmdActionChooser.Add("CompON",       "CompON");
  wpi::tunables::Publish("Turret/Mechanism Action", m_turret.m_cmdActionChooser);
}

void RobotContainer::ConfigureDefaultCommands() {
  m_drive.SetDefaultCommand(std::move(m_drive.defaultDrive()));
  //m_climber.SetDefaultCommand(std::move(m_climber.brake()));
}

wpi::cmd::Command* RobotContainer::GetAutonomousCommand() {
  // An example command will be run in autonomous
  return m_chooser.GetSelected();
}



void RobotContainer::InitializeOdometry() {
  m_turret.setTurretTarget (m_turret.m_BLUE_TgtHub);
  string selectedShooterTarget = m_turret.m_shooterTgtChooser.GetSelected();
  if (selectedShooterTarget == "BLUEHub") {
    m_turret.setTurretTarget (m_turret.m_BLUE_TgtHub);
  }
  else if (selectedShooterTarget == "REDHub") {
    m_turret.setTurretTarget (m_turret.m_RED_TgtHub);
  }
  
  m_drive.InitializeOdometry();
  
}