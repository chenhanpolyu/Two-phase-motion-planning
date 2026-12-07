#ifndef PX4_PROPELLER_THRUST_H
#define PX4_PROPELLER_THRUST_H

#include <algorithm>
#include <cmath>

struct Px4PropellerThrust
{
  double static_thrust_coefficient;  // N per (rad/s)^2
  double effective_pitch;          // m per revolution at zero thrust

  bool valid() const
  {
    return std::isfinite(static_thrust_coefficient) && static_thrust_coefficient > 0.0 &&
           std::isfinite(effective_pitch) && effective_pitch > 0.0;
  }

  double force(double shaft_velocity, double axial_airspeed) const
  {
    constexpr double radians_per_revolution = 6.283185307179586;
    const double speed = std::abs(shaft_velocity);
    if (!std::isfinite(speed) || !std::isfinite(axial_airspeed) || speed <= 0.0)
    {
      return 0.0;
    }
    const double pitch_speed = speed * effective_pitch / radians_per_revolution;
    const double advance_factor = std::clamp(1.0 - axial_airspeed / pitch_speed, 0.0, 1.0);
    return static_thrust_coefficient * speed * speed * advance_factor;
  }
};

#endif
