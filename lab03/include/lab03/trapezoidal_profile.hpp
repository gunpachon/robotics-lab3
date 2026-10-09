#pragma once

#include <algorithm>
#include <cmath>

namespace lab03
{
// Trapezoidal time scaling of a path parameter s that goes from 0 to 1.
// v_max and a_max limit ds/dt and d2s/dt2. If v_max cannot be reached
// before the halfway point, the profile becomes triangular.
class TrapezoidalProfile
{
public:
  TrapezoidalProfile(double v_max, double a_max)
  : a_(a_max)
  {
    if (v_max * v_max / a_max > 1.0) {
      v_ = std::sqrt(a_max);
      t_acc_ = v_ / a_;
      duration_ = 2.0 * t_acc_;
    } else {
      v_ = v_max;
      t_acc_ = v_ / a_;
      duration_ = 1.0 / v_ + t_acc_;
    }
  }

  double duration() const {return duration_;}
  double accelerationTime() const {return t_acc_;}
  double peakVelocity() const {return v_;}

  double position(double t) const
  {
    t = std::clamp(t, 0.0, duration_);
    if (t < t_acc_) {
      return 0.5 * a_ * t * t;
    }
    if (t <= duration_ - t_acc_) {
      return v_ * (t - 0.5 * t_acc_);
    }
    const double r = duration_ - t;
    return 1.0 - 0.5 * a_ * r * r;
  }

  double velocity(double t) const
  {
    if (t <= 0.0 || t >= duration_) {
      return 0.0;
    }
    if (t < t_acc_) {
      return a_ * t;
    }
    if (t <= duration_ - t_acc_) {
      return v_;
    }
    return a_ * (duration_ - t);
  }

private:
  double a_;
  double v_;
  double t_acc_;
  double duration_;
};

}
