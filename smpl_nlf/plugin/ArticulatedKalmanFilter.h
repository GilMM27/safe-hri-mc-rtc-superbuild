#pragma once

#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <mc_rtc/Configuration.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>

namespace smpl_nlf
{
/** Constant-velocity Kalman estimator for the floating base and revolute joints. */
class ArticulatedKalmanFilter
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
public:
  using Joints = std::map<std::string, double>;

  void configure(const mc_rtc::Configuration & safety)
  {
    const auto c = safety("HumanKalmanFilter", mc_rtc::Configuration{});
    enabled_ = c("Enabled", true);
    positionStd_ = c("RootPositionStdM", .02);
    angleStd_ = c("JointOrientationStdRad", .08);
    translationDensity_ = c("RootAccelerationNoiseDensity", .25);
    rotationDensity_ = c("JointAngularAccelerationNoiseDensity", 4.);
    for(double value : {positionStd_, angleStd_, translationDensity_, rotationDensity_})
      if(!std::isfinite(value) || value <= 0. || !std::isfinite(value * value))
        throw std::invalid_argument("Invalid human Kalman noise parameter");
  }

  bool enabled() const { return enabled_; }
  const Eigen::Vector3d & position() const { return position_; }
  const Eigen::Quaterniond & orientation() const { return root_.pose; }
  Eigen::Vector3d angular() const { return root_.pose.conjugate() * root_.velocity; }
  Eigen::Vector3d linear() const { return root_.pose.conjugate() * linear_; }
  const Joints & joints() const { return joints_; }
  const Joints & jointRates() const { return jointRates_; }

  // Called only with an accepted pose. A discontinuity reseeds the estimator;
  // no prediction-only updates occur between measurements.
  void update(const Eigen::Vector3d & position, const Eigen::Quaterniond & orientation,
              const Joints & joints, double dt, bool contiguous)
  {
    if(!contiguous)
    {
      position_ = position;
      linear_.setZero();
      root_.pose = orientation;
      root_.velocity.setZero();
      root_.covariance.setZero();
      root_.covariance.diagonal().head<3>().setConstant(angleStd_ * angleStd_);
      root_.covariance.diagonal().tail<3>().setConstant(rotationDensity_);
      translationCovariance_.reset(positionStd_ * positionStd_, translationDensity_);
      jointCovariance_.reset(angleStd_ * angleStd_, rotationDensity_);
      joints_ = joints;
      jointRates_.clear();
      for(const auto & [name, value] : joints) { jointRates_.emplace(name, 0.); }
      return;
    }

    const auto translationGain = translationCovariance_.update(dt, positionStd_ * positionStd_, translationDensity_);
    position_ += dt * linear_;
    const Eigen::Vector3d innovation = position - position_;
    position_ += translationGain[0] * innovation;
    linear_ += translationGain[1] * innovation;
    updateRotation(root_, orientation, dt);

    // All observed revolute joints have the same angular noise settings and
    // sample times, so their independent scalar filters share a covariance.
    const auto jointGain = jointCovariance_.update(dt, angleStd_ * angleStd_, rotationDensity_);
    for(const auto & [name, value] : joints)
    {
      auto & angle = joints_.at(name);
      auto & rate = jointRates_.at(name);
      angle += dt * rate;
      const double error = value - angle;
      angle += jointGain[0] * error;
      rate += jointGain[1] * error;
    }
  }

  void limitJoint(const std::string & name, double lower, double upper)
  {
    auto & angle = joints_.at(name);
    auto & rate = jointRates_.at(name);
    if(angle <= lower)
    {
      angle = lower;
      rate = std::max(0., rate);
    }
    if(angle >= upper)
    {
      angle = upper;
      rate = std::min(0., rate);
    }
  }

private:
  bool enabled_ = true;
  double positionStd_ = .02, angleStd_ = .08, translationDensity_ = .25, rotationDensity_ = 4.;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero(), linear_ = Eigen::Vector3d::Zero();
  Rotation root_;
  Joints joints_, jointRates_;
  Covariance translationCovariance_, jointCovariance_;
};
} // namespace smpl_nlf
