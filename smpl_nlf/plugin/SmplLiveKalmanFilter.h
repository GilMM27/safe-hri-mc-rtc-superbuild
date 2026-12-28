#pragma once

#include "SmplLiveInput.h"
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <mc_rtc/Configuration.h>
#include <mc_rtc/log/Logger.h>
#include <array>
#include <limits>

/** Estimate live SMPL joint poses and rates from timestamped observations. */
class SmplLiveKalmanFilter
{
  // Isotropic position and velocity errors share a 2x2 covariance across XYZ.
  struct Covariance
  {
    Eigen::Matrix2d p = Eigen::Matrix2d::Zero();
    void reset(double variance, double density)
    {
      p.setZero();
      p(0, 0) = variance;
      p(1, 1) = density; // Prior velocity variance over one second.
    }
    Eigen::Vector2d update(double dt, double variance, double density)
    {
      Eigen::Matrix2d f, q;
      f << 1., dt, 0., 1.;
      q << dt*dt*dt/3., dt*dt/2., dt*dt/2., dt;
      p = (f * p * f.transpose() + density * q).eval();
      const Eigen::Vector2d gain = p.col(0) / (p(0, 0) + variance);
      Eigen::Matrix2d correction = Eigen::Matrix2d::Identity();
      correction.col(0) -= gain;
      p = (correction * p * correction.transpose() + variance * gain * gain.transpose()).eval();
      return gain;
    }
  };
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  struct Rotation
  {
    Eigen::Quaterniond pose = Eigen::Quaterniond::Identity();
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero(); // Parent-frame angular velocity.
    Matrix6d covariance = Matrix6d::Zero();
  };
  static Eigen::Quaterniond exponential(const Eigen::Vector3d & rotation)
  {
    const double angle = rotation.norm();
    if(angle == 0.) return Eigen::Quaterniond::Identity();
    return Eigen::Quaterniond(Eigen::AngleAxisd(angle, rotation / angle));
  }
  // Jacobian of the left perturbation Exp(phi + dphi) Exp(-phi).
  static Eigen::Matrix3d leftJacobian(const Eigen::Vector3d & phi)
  {
    Eigen::Matrix3d skew;
    skew << 0., -phi.z(), phi.y(), phi.z(), 0., -phi.x(), -phi.y(), phi.x(), 0.;
    const double theta2 = phi.squaredNorm();
    const double theta = std::sqrt(theta2);
    const double a = theta2 < 1e-8 ? .5 - theta2/24. : (1.-std::cos(theta))/theta2;
    const double b = theta2 < 1e-8 ? 1./6. - theta2/120. : (theta-std::sin(theta))/(theta2*theta);
    return Eigen::Matrix3d::Identity() + a*skew + b*skew*skew;
  }
  void updateRotation(Rotation & joint, const Eigen::Quaterniond & measurement, double dt)
  {
    const Eigen::Vector3d phi = dt * joint.velocity;
    const auto increment = exponential(phi);
    Matrix6d f = Matrix6d::Identity();
    f.topLeftCorner<3, 3>() = increment.toRotationMatrix();
    f.topRightCorner<3, 3>() = dt * leftJacobian(phi);
    // Integrate continuous angular acceleration noise across the sample interval.
    // Three-point Gauss-Legendre quadrature is exact at zero angular velocity.
    Matrix6d q = Matrix6d::Zero();
    constexpr double nodes[] = {-.7745966692414834, 0., .7745966692414834};
    constexpr double weights[] = {5./9., 8./9., 5./9.};
    for(size_t k = 0; k < 3; ++k)
    {
      const double t = .5*dt*(1.+nodes[k]);
      Eigen::Matrix<double, 6, 3> g;
      g.topRows<3>() = t * leftJacobian(t * joint.velocity);
      g.bottomRows<3>().setIdentity();
      q += (.5*dt*weights[k]*rotationDensity_) * (g * g.transpose());
    }
    auto & p = joint.covariance;
    p = (f*p*f.transpose() + q).eval();
    const double variance = angleStd_*angleStd_;
    const Eigen::Matrix3d innovationCovariance = p.topLeftCorner<3, 3>() + variance*Eigen::Matrix3d::Identity();
    const Eigen::Matrix<double, 6, 3> gain = innovationCovariance.ldlt().solve(p.leftCols<3>().transpose()).transpose();
    joint.pose = (increment * joint.pose).normalized();
    const Eigen::AngleAxisd error(measurement * joint.pose.conjugate());
    const Vector6d correction = gain * (error.angle()*error.axis());
    joint.pose = (exponential(correction.head<3>()) * joint.pose).normalized();
    joint.velocity += correction.tail<3>();
    Matrix6d a = Matrix6d::Identity();
    a.leftCols<3>() -= gain;
    p = (a*p*a.transpose() + variance*gain*gain.transpose()).eval();
    // Re-express orientation errors about the corrected nominal quaternion.
    Matrix6d reset = Matrix6d::Identity();
    reset.topLeftCorner<3, 3>() = leftJacobian(correction.head<3>());
    p = (reset*p*reset.transpose()).eval();
    p = (.5*(p+p.transpose())).eval();
  }
  static Eigen::Quaterniond measuredRotation(const SmplLiveInput & live, size_t i)
  {
    const float * q = live.pose.data() + 3 + 4*i;
    return Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();
  }
  void seed(const SmplLiveInput & live)
  {
    position_ = Eigen::Map<const Eigen::Vector3f>(live.pose.data()).cast<double>();
    linear_ = Eigen::Vector3d::Zero();
    for(size_t i = 0; i < rotations_.size(); ++i)
    {
      rotations_[i].pose = measuredRotation(live, i);
      rotations_[i].velocity.setZero();
      rotations_[i].covariance.setZero();
      rotations_[i].covariance.diagonal().head<3>().setConstant(angleStd_*angleStd_);
      rotations_[i].covariance.diagonal().tail<3>().setConstant(rotationDensity_);
    }
    translationCovariance_.reset(positionStd_*positionStd_, translationDensity_);
    initialized_ = true;
    haveEstimate_ = true;
    velocityValid_ = false;
  }
public:
  void configure(const mc_rtc::Configuration & config)
  {
    enabled_ = false;
    if(config.has("SSMPFL") && config("SSMPFL").has("HumanKalmanFilter"))
    {
      const auto c = config("SSMPFL")("HumanKalmanFilter");
      enabled_ = c("Enabled", false);
      positionStd_ = c("RootPositionStdM", 0.02);
      angleStd_ = c("JointOrientationStdRad", 0.08);
      translationDensity_ = c("RootAccelerationNoiseDensity", 0.25);
      rotationDensity_ = c("JointAngularAccelerationNoiseDensity", 4.0);
      for(double value : {positionStd_, angleStd_, translationDensity_, rotationDensity_})
        if(!std::isfinite(value) || value <= 0. || !std::isfinite(value*value)) throw std::invalid_argument("Invalid human Kalman noise parameter");
    }
    reset();
  }
  void reset()
  {
    initialized_ = haveEstimate_ = velocityValid_ = false;
    revision_ = std::numeric_limits<uint32_t>::max();
  }
  bool enabled() const { return enabled_; }
  bool haveEstimate() const { return haveEstimate_; }
  bool velocityValid() const { return velocityValid_; }
  const Eigen::Vector3d & position() const { return position_; }
  const Eigen::Quaterniond & rotation(size_t i) const { return rotations_[i].pose; }
  Eigen::Vector3d angular(size_t i) const { return rotations_[i].pose.conjugate() * rotations_[i].velocity; }
  Eigen::Vector3d linear() const { return rotations_[0].pose.conjugate() * linear_; }

  void addLogEntries(mc_rtc::Logger & logger, const SmplLiveInput & live)
  {
    if(!enabled_) return;
    logger.addLogEntry("SMPLKalman_raw_pose", this, [&live]() {
      return std::vector<double>(live.pose.begin(), live.pose.end());
    }, true);
    logger.addLogEntry("SMPLKalman_filtered_pose", this, [this]() {
      std::vector<double> pose{position_.x(), position_.y(), position_.z()};
      pose.reserve(99);
      for(const auto & joint : rotations_)
        pose.insert(pose.end(), {joint.pose.w(), joint.pose.x(), joint.pose.y(), joint.pose.z()});
      return pose;
    }, true);
    logger.addLogEntry("SMPLKalman_velocity_valid", this, [this]() { return velocityValid_; }, true);
  }

  void update(const SmplLiveInput & live, bool paused = false)
  {
    if(!enabled_) return;
    if(paused || !live.fresh())
    {
      initialized_ = velocityValid_ = false;
      revision_ = std::numeric_limits<uint32_t>::max();
      return; // Retain the last filtered geometry until tracking resumes.
    }
    if(initialized_ && revision_ == live.revision && session_ == live.session) return;
    const double dt = live.sourceTime - sourceTime_;
    const bool contiguous = initialized_ && session_ == live.session && continuity_ == live.continuity
                            && live.previousPose.size() == 99 && std::isfinite(dt) && dt > 0.
                            && dt <= live.timeout();
    revision_ = live.revision;
    session_ = live.session;
    continuity_ = live.continuity;
    sourceTime_ = live.sourceTime;
    if(!contiguous)
    {
      seed(live);
      return;
    }
    const Eigen::Vector2d translationGain = translationCovariance_.update(dt, positionStd_*positionStd_, translationDensity_);
    position_ += dt * linear_;
    const Eigen::Vector3d innovation = Eigen::Map<const Eigen::Vector3f>(live.pose.data()).cast<double>() - position_;
    position_ += translationGain[0] * innovation;
    linear_ += translationGain[1] * innovation;
    for(size_t i = 0; i < rotations_.size(); ++i)
    {
      updateRotation(rotations_[i], measuredRotation(live, i), dt);
    }
    velocityValid_ = true;
  }
private:
  bool enabled_ = false, initialized_ = false, haveEstimate_ = false, velocityValid_ = false;
  uint32_t revision_ = std::numeric_limits<uint32_t>::max();
  double positionStd_ = .02, angleStd_ = .08, translationDensity_ = .25, rotationDensity_ = 4.;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero(), linear_ = Eigen::Vector3d::Zero();
  std::array<Rotation, 24> rotations_;
  Covariance translationCovariance_;
  uint64_t session_ = 0, continuity_ = 0;
  double sourceTime_ = 0.;
};
