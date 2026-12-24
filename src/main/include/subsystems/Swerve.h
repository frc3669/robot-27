#pragma once
#include <wpi/commands2/CommandPtr.hpp>
#include <wpi/commands2/SubsystemBase.hpp>
#include <wpi/hardware/discrete/DigitalInput.hpp>
#include <wpi/driverstation/GenericHID.hpp>
#include <wpi/math/estimator/SwerveDrivePoseEstimator.hpp>
#include <wpi/math/kinematics/SwerveDriveKinematics.hpp>
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>

#include <ctre/phoenix6/Pigeon2.hpp>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <ctre/phoenix6/CANBus.hpp>
#include "subsystems/SwerveModule.h"
#include <wpi/system/Timer.hpp>
//#include <wpi/Matrix.hpp>
#include <wpi/units/time.hpp>

#include <pathplanner/lib/config/RobotConfig.h>
#include "Constants.h"
#include "util.h"
#include <LimelightHelpers.h>


class Swerve : public wpi::cmd::SubsystemBase 

{
  public:
    Swerve(int driverControllerPortNum);
    void Periodic() override;
    void SimulationPeriodic() override;
    wpi::cmd::CommandPtr defaultDrive();
    void brake();
    wpi::cmd::CommandPtr driveToPole(const bool & isLeft);
    wpi::cmd::CommandPtr driveToPoleIntermediate(const bool & isLeft);
    wpi::math::ChassisVelocities getFieldRelativeSpeeds();
    void InitializeOdometry();
    bool reefWithinRange();
    bool safeToMoveCoralManipulator();
    ~Swerve();

   
    // ****************************************
    // get the current pose of the robot
    wpi::math::Pose2d getPose();

  private:
    double m_gyro_compensation_factor = 1.00;
    wpi::GenericHID & m_driverController;
    ctre::phoenix6::hardware::Pigeon2 gyro{1, ctre::phoenix6::CANBus("Swerve CAN")};
    ctre::phoenix6::StatusSignal<wpi::units::angle::degree_t> * m_gyroAngleSignal;
    std::vector<ctre::phoenix6::BaseStatusSignal*> m_statusSignals;
    wpi::Timer autoTimer;
    wpi::Timer positionReachedTimer;
    // robot swerve modules
    SwerveModule m_frontLeft  = SwerveModule(1), 
                 m_frontRight = SwerveModule(2),
                 m_backLeft   = SwerveModule(3),
                 m_backRight  = SwerveModule(4) ;
    // array of module pointers
    SwerveModule * m_moduleList[4] = { &m_frontLeft, 
                                       &m_frontRight,
                                       &m_backLeft,
                                       &m_backRight };

    wpi::math::Translation2d m_frontLeftLocation{10.5_in, 10.5_in};
    wpi::math::Translation2d m_frontRightLocation{10.5_in, -10.5_in};
    wpi::math::Translation2d m_backLeftLocation{-10.5_in, 10.5_in};
    wpi::math::Translation2d m_backRightLocation{-10.5_in, -10.5_in};
    
    /**
     * swerve kinematics object for calculating the module states
     * given the positions of the modules and the chassis speeds 
     * NOTE: THE Order is important....Changed to FL<FR< BL< BR*/
    wpi::math::SwerveDriveKinematics<4> m_kinematics 
    {
      m_frontLeftLocation, m_frontRightLocation,
      m_backLeftLocation, m_backRightLocation
    };

    wpi::math::SwerveDrivePoseEstimator<4> m_poseEstimator 
    {
      m_kinematics,
      wpi::math::Rotation2d{0.0_rad},                                // Initial Gyro Angle
      { m_frontLeft.GetPosition(), m_frontRight.GetPosition(), 
        m_backLeft.GetPosition(),  m_backRight.GetPosition() },
      wpi::math::Pose2d{0.0_m, 0.0_m, wpi::math::Rotation2d{0.0_deg}},     //Initial Field Position
      {0.1, 0.1, 0.1},                                         // State Std Devs (Trust Robot)
      {0.7, 0.7, 9999999}                                      // Vision Std Devs () - NO CAM
    };

    void UpdateVision(const std::string& name);

    std::shared_ptr<wpi::nt::NetworkTable> m_llFront;
    std::shared_ptr<wpi::nt::NetworkTable> m_llRear;

    // slew limiter object that limits the rate at which we approach the target chassis speeds
    Util::SlewLimiter m_slewLimiter;
    // current robot pose
    wpi::math::Pose2d m_pose;
    // last known limelight pose
    wpi::math::Pose2d m_lastLimelightPose;
    // target pose for autonomous positioning during teleop
    wpi::math::Pose2d m_targetPose;

    

    // rotating buffer to store past odometry positions
    wpi::math::Translation2d m_pastTranslations[100];
    // the number of translations stored in the buffer that are relavent
    int m_validPastTranslationCount = 0;
    // index of the most recent odometry translation stored in the buffer
    int m_currentTranslationIndex = 0;
    // pathplanner robot config
    std::optional<pathplanner::RobotConfig> robotConfig;

    // drive to the currently set target pose
    void driveToTargetPose();
    // returs true if the currently set target pose has been reached
    bool targetPoseReached();
    // returns true when the target pose has been withing range for the given settling time
    bool targetPoseReachedFor(wpi::units::second_t settleTime);
    // sets the robot's current rotation to the new rotation specified
    void resetRotation(wpi::math::Rotation2d newRotation);
    // sets the robot's current pose to the new pose specified
    void resetPose(wpi::math::Pose2d newPose);
    // drives the swerve using the joystick
    void driveTeleop();
    // drives the robot with the given chassis speeds
    void driveRobotRelative(const wpi::math::ChassisVelocities & robotRelativeSpeeds);
    // get the current robot relative chassis speeds
    wpi::math::ChassisVelocities getSpeeds();
    // get the current pose of the robot
    //    wpi::math::Pose2d getPose();  Made Public
    // get coral scoring target pose for the given pole side
    wpi::math::Pose2d getCoralScoringTargetPose(bool isLeft);
    // get intermediate scoring pose at a safe distance from the target to prevent the elevator from colliding
    wpi::math::Pose2d getIntermediateCoralScoringPose(bool isLeft);
    // command the swerve chassis drive to a pose on the field
    wpi::cmd::CommandPtr driveToPose(const wpi::math::Pose2d & targetPose, const wpi::units::second_t & settleTime);
    // thread that runs in the background to calculate the robot field location
    void OdometryThread();
};