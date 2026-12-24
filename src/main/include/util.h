#pragma once
#include <ctre/phoenix6/TalonFX.hpp>
#include <ctre/phoenix6/TalonFXS.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/math/kinematics/SwerveModuleVelocity.hpp>
#include <wpi/system/Timer.hpp>

namespace Util {
    void configureMotor(ctre::phoenix6::hardware::TalonFX & motor, ctre::phoenix6::configs::TalonFXConfiguration const & config);
    void configureMotor(ctre::phoenix6::hardware::TalonFXS & motor, ctre::phoenix6::configs::TalonFXSConfiguration const & config);
    double desaturateChassisSpeeds(wpi::math::ChassisVelocities & robotSpeeds, wpi::util::array<wpi::math::SwerveModuleVelocity, 4U> const & states);
    class SlewLimiter {
    public:
        SlewLimiter();
        void Run(const wpi::math::ChassisVelocities &targetSpeeds, const wpi::units::time::second_t &secondsToFullSpeed, const wpi::units::time::second_t &period);
        void Reset();
        wpi::math::ChassisVelocities GetSpeeds();
    private:
        wpi::Timer cycleTimer;
        wpi::math::ChassisVelocities slewSpeeds;
    };
}