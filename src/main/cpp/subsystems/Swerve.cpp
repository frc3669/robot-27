#include "subsystems/Swerve.h"
#include <wpi/commands2/Commands.hpp>
#include <wpi/telemetry/Telemetry.hpp>
#include <pathplanner/lib/auto/AutoBuilder.h>
#include <pathplanner/lib/util/PathPlannerLogging.h>
#include <pathplanner/lib/controllers/PPHolonomicDriveController.h>
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/driverstation/Alliance.hpp"
#include "wpi/driverstation/MatchType.hpp"
#include "wpi/driverstation/DriverStation.hpp"
#include <thread>

using namespace SwerveConstants;
using namespace MainConst;
using namespace DriverControllerConstants;
using namespace ctre::phoenix6;
using namespace pathplanner;

Swerve::Swerve(int driverControllerPortNum) : 
        m_driverController(wpi::DriverStation::GetGenericHID(driverControllerPortNum))
{
    // add all the status signals to a list for syncronized updates
    m_gyroAngleSignal = new StatusSignal(gyro.GetYaw());
    m_statusSignals.push_back(m_gyroAngleSignal);
    for (auto & module : m_moduleList) {
        m_statusSignals.push_back(module->m_driveMotorTurns);
        m_statusSignals.push_back(module->m_driveMotorVelocity);
        m_statusSignals.push_back(module->m_encoderTurns);
    }
    // set all the swerve status signals to update really fast
    BaseStatusSignal::SetUpdateFrequencyForAll(200_Hz, m_statusSignals);
    // configure AutoBuilder
    robotConfig = RobotConfig::fromGUISettings();
    AutoBuilder::configure(
        [this]() {return getPose();},
        [this](const wpi::math::Pose2d& pose) {resetPose(pose);},
        [this]() {return getSpeeds();},
        [this](const wpi::math::ChassisVelocities& robotRelativeSpeeds) {driveRobotRelative(robotRelativeSpeeds);},
        std::make_shared<PPHolonomicDriveController>(
            SwerveConstants::translationConstants,
            SwerveConstants::rotationConstants
        ),
        robotConfig.value(),
        []() {
            // boolean supplier that controls when the path will be flipped for the red alliance
            // this year, we aren't going to flip the paths, since the field is rotationally symmetric
            // auto alliance = wpi::MatchState::GetAlliance();
            // if (alliance) {
            //     return alliance.value() == wpi::DriverStation::Alliance::kRed;
            // }
            return false;
        },
        this
    );
}


void Swerve::SimulationPeriodic() {}

void Swerve::Periodic() {
    // print some useful data to the dashboard
    wpi::telemetry::Log("Swerve/Pose/X", m_pose.X().value());
    wpi::telemetry::Log("Swerve/Pose/Y", m_pose.Y().value());
    wpi::telemetry::Log("Swerve/Pose/HeadingDegrees", m_pose.Rotation().Degrees().value());
    wpi::telemetry::Log("Swerve/TargetPose/X", m_targetPose.X().value());
    wpi::telemetry::Log("Swerve/TargetPose/Y", m_targetPose.Y().value());
    wpi::telemetry::Log("Swerve/TargetPose/HeadingDegrees", m_targetPose.Rotation().Degrees().value());
    // Show the gyro Yaw angle
    wpi::telemetry::Log("Swerve/GyroYawDegrees", (double) gyro.GetYaw().GetValue().value());
}

void Swerve::driveTeleop() {
    // invert the controls or not depending on which side of the field 
    int invert = 1;
    // we are currently using two different coordinate systems for each side, so this is not necessary
    // if (wpi::MatchState::GetAlliance() == wpi::DriverStation::Alliance::kRed) {
    //     invert = -1;
    // }
    //if (m_driverController.GetRawButton(4)) {
    //    resetRotation(0_deg);
    //}
    Eigen::Vector2d velocity(-m_driverController.GetRawAxis(1) * invert, -m_driverController.GetRawAxis(0) * invert);
    double angularVelocity = -m_driverController.GetRawAxis(4);
    /**
     * apply deadbands in such a way that it is still
     * possible to drive the robot at arbitrarily slow speeds
     **/
    if (velocity.norm() > dB) {
        velocity *= (1.0 - dB/velocity.norm())/(1.0 - dB);
    } else { velocity = Eigen::Vector2d(0, 0); }
    if (abs(angularVelocity) > dB) {
        angularVelocity *= (1.0 - dB/abs(angularVelocity))/(1.0 - dB);
    } else { angularVelocity = 0; }
    // scale the target velocity so it reaches the max
    velocity *= SwerveConstants::max_m_per_sec.value();
    angularVelocity *= SwerveConstants::max_rad_per_sec.value();
    // set the field oriented chassis speeds target
    wpi::math::ChassisVelocities rawControllerFieldOrientedSpeeds = wpi::math::ChassisVelocities{wpi::units::velocity::meters_per_second_t{velocity[0]},
                                                            wpi::units::velocity::meters_per_second_t{velocity[1]},
                                                            wpi::units::angular_velocity::radians_per_second_t{angularVelocity}};
    // get the robot oriented version of the chassis speeds target
    wpi::math::ChassisVelocities robotOrientedSpeeds = rawControllerFieldOrientedSpeeds.ToRobotRelative(m_pose.Rotation());
    // get the module states (the states contain module speed and wheel angle values for driving the modules)
    auto states = m_kinematics.ToSwerveModuleVelocities(robotOrientedSpeeds);
    // rescale the robotOriented target speeds to ensure that no module exceeds its max velocity
    double desaturationValue = Util::desaturateChassisSpeeds(robotOrientedSpeeds, states);
    // rescale the fieldOriented target speeds by the same amount we rescaled the robot oriented speeds so we can run it throught the slew limiting algorithm
    wpi::math::ChassisVelocities fieldRelativeSpeeds = rawControllerFieldOrientedSpeeds * desaturationValue;
    // run the slew limiter on the field relative speeds
    m_slewLimiter.Run(fieldRelativeSpeeds, SwerveConstants::time_to_full_speed, 0.02_s);
    // calculate the final swerve module states 
    states = m_kinematics.ToSwerveModuleVelocities(m_slewLimiter.GetSpeeds().ToRobotRelative(m_pose.Rotation()));
    // drive all the swerve modules
    for (int i = 0; i < 4; i++) {
        m_moduleList[i]->setDesiredState(states[i]);
    }
}

wpi::cmd::CommandPtr Swerve::defaultDrive() {
    return Run([this] { driveTeleop(); }).WithName("Driving Teleoperated");
}

void Swerve::driveToTargetPose() {
    auto translationError = m_targetPose.Translation() - m_pose.Translation();
    auto rotationError = m_targetPose.Rotation() - m_pose.Rotation();
    wpi::math::ChassisVelocities speeds = wpi::math::ChassisVelocities(
            translationError.X()*position_P/1_s,
            translationError.Y()*position_P/1_s,
            rotationError.Radians()*heading_P/1_s).ToRobotRelative(m_pose.Rotation());
    auto moduleStates = m_kinematics.ToSwerveModuleVelocities(speeds);
    m_kinematics.DesaturateWheelVelocities(moduleStates, max_limelight_m_per_sec);
    for (int i = 0; i < 4; i++) {
        m_moduleList[i]->setDesiredState(moduleStates[i]);
    }
}

bool Swerve::targetPoseReached() {
    return m_targetPose.Translation().Distance(m_pose.Translation()) < 0.5_in;
}

bool Swerve::targetPoseReachedFor(wpi::units::second_t settleTime) {
    if (!targetPoseReached()) {
        positionReachedTimer.Restart();
    }
    return positionReachedTimer.HasElapsed(settleTime);
}

void Swerve::driveRobotRelative(const wpi::math::ChassisVelocities & robotRelativeSpeeds) {
    auto states = m_kinematics.ToSwerveModuleVelocities(robotRelativeSpeeds);
    m_kinematics.DesaturateWheelVelocities(states, max_m_per_sec);
    for (int i = 0; i < 4; i++) {
        m_moduleList[i]->setDesiredState(states[i]);
    }
}

void Swerve::brake() {
    for (auto &module : m_moduleList) {
        module->brake();
    }
}

wpi::cmd::CommandPtr Swerve::driveToPole(const bool & isLeft) {
    return wpi::cmd::FunctionalCommand(
        [this, isLeft] { m_targetPose = getCoralScoringTargetPose(isLeft); },
        [this] { driveToTargetPose(); },
        [this] (bool x) { driveRobotRelative(wpi::math::ChassisVelocities{0_mps, 0_mps, 0_rad_per_s}); },
        [this] { return targetPoseReachedFor(0.5_s); },
        {this}
    ).ToPtr().WithName("driving to given reef pole");
}

wpi::math::Pose2d Swerve::getPose() {
    return m_poseEstimator.GetEstimatedPosition();
}

wpi::math::ChassisVelocities Swerve::getSpeeds() {
    return m_kinematics.ToChassisVelocities(m_moduleList[0]->GetState(), m_moduleList[1]->GetState(),
                                        m_moduleList[2]->GetState(), m_moduleList[3]->GetState());
}

wpi::math::ChassisVelocities Swerve::getFieldRelativeSpeeds() {
    return m_kinematics.ToChassisVelocities(m_moduleList[0]->GetState(), m_moduleList[1]->GetState(),
                                        m_moduleList[2]->GetState(), m_moduleList[3]->GetState()).ToFieldRelative(m_pose.Rotation());
}

wpi::cmd::CommandPtr Swerve::driveToPoleIntermediate(const bool & isLeft) {
    return wpi::cmd::FunctionalCommand(
        [this, isLeft] { m_targetPose = getIntermediateCoralScoringPose(isLeft); },
        [this] { driveToTargetPose(); },
        [this] (bool x) { driveRobotRelative(wpi::math::ChassisVelocities{0_mps, 0_mps, 0_rad_per_s}); },
        [this] { return targetPoseReached(); },
        {this}
    ).ToPtr().WithName("driving to intermediate coral scoring pose");
}

wpi::math::Pose2d Swerve::getCoralScoringTargetPose(bool isLeft) {
    wpi::math::Translation2d translationFromBlueReef = m_pose.Translation() - blueReefTranslation;
    wpi::math::Translation2d translationFromRedReef = m_pose.Translation() - redReefTranslation;
    wpi::math::Pose2d targetPose;
    if (translationFromBlueReef.Norm() < 2.5_m) {
        auto reefSideAngle = wpi::math::Rotation2d{60_deg * int((translationFromBlueReef.Angle().value().Degrees().value() + 390)/60)};
        auto targetTranslation = blueReefTranslation + wpi::math::Translation2d{wpi::units::meter_t{reefSideAngle.Cos()}, wpi::units::meter_t{reefSideAngle.Sin()}} * reefToRobotDistance;
        auto targetRotation = wpi::math::Rotation2d{reefSideAngle} + wpi::math::Rotation2d{180_deg};
        targetPose = wpi::math::Pose2d{targetTranslation, targetRotation};
    }
    if (translationFromRedReef.Norm() < 2.5_m) {
        auto reefSideAngle = wpi::math::Rotation2d{60_deg * int((translationFromRedReef.Angle().value().Degrees().value() + 390)/60)};
        auto targetTranslation = redReefTranslation + wpi::math::Translation2d{wpi::units::meter_t{reefSideAngle.Cos()}, wpi::units::meter_t{reefSideAngle.Sin()}} * reefToRobotDistance;
        auto targetRotation = wpi::math::Rotation2d{reefSideAngle} + wpi::math::Rotation2d{180_deg};
        targetPose = wpi::math::Pose2d{targetTranslation, targetRotation};
    }
    if (isLeft) {
        return {targetPose.Translation() + wpi::math::Translation2d{-6.5_in*targetPose.Rotation().Sin(), 6.5_in*targetPose.Rotation().Cos()}, targetPose.Rotation()};
    } else {
        return {targetPose.Translation() + wpi::math::Translation2d{6.5_in*targetPose.Rotation().Sin(), -6.5_in*targetPose.Rotation().Cos()}, targetPose.Rotation()};
    }
}

wpi::math::Pose2d Swerve::getIntermediateCoralScoringPose(bool isLeft) {
    auto targetPose = getCoralScoringTargetPose(isLeft);
    return {targetPose.Translation()
        + wpi::math::Translation2d{wpi::units::meter_t{-targetPose.Rotation().Cos()},
                             wpi::units::meter_t{-targetPose.Rotation().Sin()}} * scoringOffsetMeters,
                             targetPose.Rotation()};
}

bool Swerve::reefWithinRange() {
    wpi::math::Translation2d translationFromBlueReef = m_pose.Translation() - blueReefTranslation;
    wpi::math::Translation2d translationFromRedReef = m_pose.Translation() - redReefTranslation;
    return translationFromBlueReef.Norm() < 2.5_m || translationFromRedReef.Norm() < 2.5_m;
}

bool Swerve::safeToMoveCoralManipulator() {
    wpi::math::Translation2d translationFromBlueReef = m_pose.Translation() - blueReefTranslation;
    wpi::math::Translation2d translationFromRedReef = m_pose.Translation() - redReefTranslation;
    return (translationFromBlueReef.Norm() > wpi::units::meter_t{safeReefDistanceMeters})
        && (translationFromRedReef.Norm() > wpi::units::meter_t{safeReefDistanceMeters});
}

void Swerve::resetRotation(wpi::math::Rotation2d newRotation) {
    m_poseEstimator.ResetPosition(m_gyroAngleSignal->GetValue()*m_gyro_compensation_factor,
                                  { m_frontLeft.GetPosition(), 
                                    m_frontRight.GetPosition(),
                                    m_backLeft.GetPosition(), 
                                    m_backRight.GetPosition()},
                                  wpi::math::Pose2d{m_pose.Translation(), newRotation});
    if (wpi::MatchState::GetAlliance() == wpi::Alliance::BLUE) {
        LimelightHelpers::SetRobotOrientation("limelight-left", newRotation.Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-right", newRotation.Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-back", newRotation.Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
    } else {
        LimelightHelpers::SetRobotOrientation("limelight-left", newRotation.Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-right", newRotation.Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-back", newRotation.Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
}

void Swerve::resetPose(wpi::math::Pose2d newPose) {
    m_poseEstimator.ResetPosition(m_gyroAngleSignal->GetValue()*m_gyro_compensation_factor,
                                  { m_frontLeft.GetPosition(), 
                                    m_frontRight.GetPosition(),
                                    m_backLeft.GetPosition(), 
                                    m_backRight.GetPosition()},
                                  newPose);
    if (wpi::MatchState::GetAlliance() == wpi::Alliance::BLUE) {
        LimelightHelpers::SetRobotOrientation("limelight-left", newPose.Rotation().Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-right", newPose.Rotation().Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-back", newPose.Rotation().Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
    } else {
        LimelightHelpers::SetRobotOrientation("limelight-left", newPose.Rotation().Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-right", newPose.Rotation().Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
        LimelightHelpers::SetRobotOrientation("limelight-back", newPose.Rotation().Degrees().value()+180, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
}


void Swerve::UpdateVision(const std::string& name) {

    // Get the limelight pose, based upon team alliance (Red or Blue)
    LimelightHelpers::PoseEstimate llPose;
    if (wpi::MatchState::GetAlliance() == wpi::Alliance::BLUE) {
        LimelightHelpers::SetRobotOrientation(name, m_pose.Rotation().Degrees().value(), 0.0, 0.0, 0.0, 0.0, 0.0);
        llPose = LimelightHelpers::getBotPoseEstimate_wpiBlue_MegaTag2(name); 
    } else {
        LimelightHelpers::SetRobotOrientation(name, m_pose.Rotation().Degrees().value() + 180, 0.0, 0.0, 0.0, 0.0, 0.0);
        llPose = LimelightHelpers::getBotPoseEstimate_wpiRed_MegaTag2(name); 
    }

    // Check if the measurement is valid (e.g. if you see an April Tag)
    if (llPose.tagCount > 0 && llPose.timestampSeconds != (wpi::units::time::second_t(0)) && LimelightHelpers::getTV(name)) {
        // Convert wpi::math::Pose3d to wpi::math::Pose2d if using a 2D estimator (common for FRC swerve)
        wpi::math::Pose2d visionPose2d = llPose.pose;
        wpi::telemetry::Log("Swerve/Vision/" + name + "/X", visionPose2d.X().value());
        wpi::telemetry::Log("Swerve/Vision/" + name + "/Y", visionPose2d.Y().value());

        // Get the correct timestamp. The helper function provides an FPGA-timestamp-aligned value.
        wpi::units::second_t imageCaptureTime = wpi::units::second_t{llPose.timestampSeconds};

        // Add the vision measurement to the pose estimator
        // Make sure the vision measurement timestamp aligns with your robot's internal timebase (FPGA time is typical)
        // NOTE: Only use the Robot gyro - do not use the camera vision angle.
        m_poseEstimator.AddVisionMeasurement(visionPose2d, imageCaptureTime);
    }
}

void Swerve::OdometryThread() {
    while (true) {
        BaseStatusSignal::WaitForAll(10_ms, m_statusSignals);

        // Update the Pose Estimation from the Robot Odometry
        m_pose = m_poseEstimator.Update ( m_gyroAngleSignal->GetValue()*m_gyro_compensation_factor,
                                 { m_frontLeft.GetPosition(), 
                                   m_frontRight.GetPosition(),
                                   m_backLeft.GetPosition(), 
                                   m_backRight.GetPosition()} );

        // Adjust for each Limelight Camera
        // LEFT
        UpdateVision("limelight-left");   
        // RIGHT
        UpdateVision("limelight-right");       
        // BACK
        UpdateVision("limelight-back");

        // Get the current robot pose
        m_pose = m_poseEstimator.GetEstimatedPosition();       
    }
}

void Swerve::InitializeOdometry() {
    for (auto & module : m_moduleList) {
        module->InitializeOdometry();
    }
    LimelightHelpers::SetIMUMode("limelight-left", 0);
    LimelightHelpers::SetIMUMode("limelight-right", 0);
    LimelightHelpers::SetIMUMode("limelight-back", 0);
    std::thread odometryThread(&Swerve::OdometryThread, this);
    odometryThread.detach();
}

Swerve::~Swerve() {
    delete m_gyroAngleSignal;
}