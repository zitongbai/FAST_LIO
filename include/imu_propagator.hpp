#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace propagation {
using Vec = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
using Stamp = std::int64_t;
struct Sample {
  Stamp t;
  Vec gyro, acc;
};
struct State {
  Stamp t = 0;
  Quat q = Quat::Identity();
  Vec p = Vec::Zero(), v = Vec::Zero(), bg = Vec::Zero(), ba = Vec::Zero();
  Vec gravity{0, 0, -9.81};
  double scale = 1;
};

class Propagator {
 public:
  Propagator(bool integrate = true, double horizon = .25, double gap = .03,
             double history = 1.)
      : integrate_(integrate), horizon_(horizon), gap_(gap), history_(history) {
    if (!(horizon > 0 && gap > 0 && history >= horizon + gap && std::isfinite(history)))
      throw std::invalid_argument("Invalid IMU propagation windows");
  }

  bool correct(const State& s) {
    if (s.t <= correction_ || !s.p.allFinite() || !s.v.allFinite() ||
        !s.ba.allFinite() || !s.bg.allFinite() || !s.gravity.allFinite() ||
        !(std::abs(s.q.norm()-1) < .001 && std::isfinite(s.scale) && s.scale > 0))
      return false;
    state_ = s;
    state_.q.normalize();
    if (!integrate_) state_.v.z() = 0;
    correction_ = s.t;
    // Replay without emitting historical predictions.
    for (size_t i = 1; i < samples_.size(); ++i)
      advance(samples_[i-1], samples_[i]);
    return true;
  }

  bool push(const Sample& sample) {
    if (sample.t <= 0 || !sample.gyro.allFinite() || !sample.acc.allFinite() ||
        (!samples_.empty() && sample.t <= samples_.back().t)) return false;
    samples_.push_back(sample);
    while ((sample.t - samples_.front().t)*1e-9 > history_) samples_.pop_front();
    return samples_.size() >= 2 && advance(samples_[samples_.size()-2], sample);
  }

  const State& state() const { return state_; }

 private:
  bool advance(const Sample& a, const Sample& b) {
    if (!correction_ || state_.t < a.t || state_.t >= b.t ||
        (b.t-correction_)*1e-9 > horizon_ || (b.t-a.t)*1e-9 > gap_) return false;
    // Interpolate the start of a fractional interval at scan end.
    const double w = .5 * double(b.t-state_.t) / double(b.t-a.t);
    const double dt = (b.t-state_.t)*1e-9;
    const Vec omega = w*a.gyro + (1-w)*b.gyro - state_.bg;
    const Vec delta = omega*dt;
    Quat half = Quat::Identity();
    if (delta.norm() > 1e-14)
      half = Eigen::AngleAxisd(.5*delta.norm(), delta.normalized());
    Vec acc = Vec::Zero();
    if (integrate_) {
      const Vec force = state_.scale*(w*a.acc + (1-w)*b.acc) - state_.ba;
      acc = (state_.q*half)*force + state_.gravity;
    }
    state_.p += dt*(state_.v + .5*dt*acc);
    state_.v += dt*acc;
    state_.q = (state_.q*half*half).normalized();
    state_.t = b.t;
    return state_.p.allFinite() && state_.v.allFinite() && state_.q.coeffs().allFinite();
  }

  bool integrate_;
  double horizon_, gap_, history_;
  Stamp correction_ = 0;
  State state_;
  std::deque<Sample> samples_;
};
}  // namespace propagation
