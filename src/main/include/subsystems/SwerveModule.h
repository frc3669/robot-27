#pragma once
#include <ctre/phoenix6/CANcoder.hpp>
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/StatusSignal.hpp>
#include <complex.h>
#include "angleMath.h"
#include "wpi/math/kinematics/SwerveModulePosition.hpp"
#include "wpi/math/kinematics/SwerveModuleVelocity.hpp"
#include "wpi/math/controller/PIDController.hpp"
#include "wpi/math/geometry/Translation2d.hpp"

class SwerveModule {
  public:
    SwerveModule(int moduleID);
    void brake();
    void resetEncoders();
    wpi::math::SwerveModulePosition GetPosition();
    wpi::math::SwerveModuleVelocity GetState();
    wpi::math::Translation2d GetDeltaTranslation();
    void InitializeOdometry();
    void setDesiredState(wpi::math::SwerveModuleVelocity & referenceState);
    ~SwerveModule();
    
    ctre::phoenix6::StatusSignal<wpi::units::angle::turn_t> * m_driveMotorTurns;
    ctre::phoenix6::StatusSignal<wpi::units::angular_velocity::turns_per_second_t> * m_driveMotorVelocity;
    ctre::phoenix6::StatusSignal<wpi::units::angle::turn_t> * m_encoderTurns;

  private:
    int m_moduleID;
    ctre::phoenix6::hardware::TalonFX m_driveMotor;
    ctre::phoenix6::hardware::TalonFX m_steeringMotor;
    ctre::phoenix6::hardware::CANcoder m_encoder;
	  ctre::phoenix6::controls::VelocityTorqueCurrentFOC m_velocity{0_tps};
	  ctre::phoenix6::controls::PositionDutyCycle m_position{0_tr};
    wpi::units::meter_t lastWheelDistance = 0_m;
};