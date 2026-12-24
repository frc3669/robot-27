#pragma once
#include <math.h>
#include <complex.h>
#include <wpi/units/angle.hpp>

using namespace std;

namespace am{
    void limit(float &angle);
    void limit(double &angle);
    void limit(wpi::units::radian_t &angle);
    void limit(wpi::units::degree_t &angle);
    void limitDegrees(double &angle);
    float getProjectionSize(complex<float> a, complex<float> b);
}