#include <mc_rbdyn/RobotLoader.h>
#include <mc_solver/SSMPFLConstraint.h>
#include <mc_solver/TVMQPSolver.h>
#include <mc_tvm/Robot.h>

#include <tvm/Space.h>
#include <tvm/Variable.h>
#include <tvm/function/abstract/Function.h>
#include <tvm/requirements/PriorityLevel.h>
#include <tvm/requirements/Weight.h>
#include <tvm/task_dynamics/abstract/TaskDynamics.h>

#include <RBDyn/FD.h>
#include <RBDyn/Jacobian.h>
#include <RBDyn/MultiBodyConfig.h>
#include <Eigen/Cholesky>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "DistanceFunction.h"

namespace prototype
{
std::vector<Measurement> makeBatch()
{
  const std::vector<std::string> regions = {"head", "torso", "left_upper_arm", "left_forearm", "left_hand",
    "right_upper_arm", "right_forearm", "right_hand", "left_thigh", "left_lower_leg", "left_foot",
    "right_thigh", "right_lower_leg", "right_foot"};
  const std::vector<std::string> bodies = {"half_arm_1_link", "half_arm_2_link", "forearm_link",
    "spherical_wrist_1_link", "spherical_wrist_2_link", "bracelet_link", "end_effector_link"};
  std::vector<Measurement> batch;
  for(size_t r = 0; r < regions.size(); ++r)
    for(int j = 1; j <= 7; ++j)
    {
      Measurement m;
      m.region = regions[r]; m.link = "joint_" + std::to_string(j); m.robotBody = bodies[j - 1];
      m.normal = Eigen::Vector3d(1 + 0.1 * r, 0.1 * j, 0.05 * (static_cast<int>(r) - j)).normalized();
      m.humanVelocity = Eigen::Vector3d(0.02, 0, 0); m.distance = 0.1 + 0.001 * r + 0.001 * j;
      batch.push_back(m);
    }
  return batch;
}
} // namespace prototype

int main(int argc, char ** argv)
{
  using namespace prototype;
  constexpr double dt = 0.005;
  bool soft = false, bench = false;
  for(int i = 1; i < argc; ++i)
  {
    soft |= std::string(argv[i]) == "soft";
    bench |= std::string(argv[i]) == "bench";
  }
  auto rm = mc_rbdyn::RobotLoader::get_robot_module("Kinova");
  auto em = mc_rbdyn::RobotLoader::get_robot_module("env/ground");
  auto robots = mc_rbdyn::loadRobotAndEnv(*rm, *em);
  mc_solver::TVMQPSolver solver(robots, dt);
  auto batch = makeBatch();
  std::map<std::string, RegionParameters> regions;
  for(const auto & m : batch) regions.emplace(m.region, RegionParameters{140, 75000, 0.05});
  std::vector<std::string> links;
  for(int j = 1; j <= 7; ++j) links.push_back("joint_" + std::to_string(j));
  auto baselineRobots = mc_rbdyn::loadRobotAndEnv(*rm, *em);
  mc_solver::TVMQPSolver baselineSolver(baselineRobots, dt);
  Constraint baseline(baselineSolver.robot(), links, dt, regions, 0.5, 1e-12, 1e-9, soft ? 1e-6 : 0.0);
  baselineSolver.addConstraintSet(baseline);
  baseline.setMeasurements(batch);
  Eigen::Index tight = 0;
  for(Eigen::Index i = 1; i < baseline.rows().rows(); ++i)
    if(baseline.rows().row(i).squaredNorm() > baseline.rows().row(tight).squaredNorm()) tight = i;
  const Eigen::VectorXd direction = baseline.rows().row(tight).transpose();
  const Eigen::VectorXd target = direction *
    ((baseline.bounds()[tight] + 0.1) / direction.squaredNorm());
  auto baselineAcceleration = baselineSolver.robot().tvmRobot().alphaD();
  auto baselineObjective = baselineSolver.problem().add(baselineAcceleration == target,
    {tvm::requirements::PriorityLevel(1), tvm::requirements::Weight(soft ? 1e6 : 1.0)});
  tvm::VariablePtr slackRoot;
  if(soft)
  {
    slackRoot = tvm::Space(static_cast<int>(batch.size())).createVariable("prototype virtual slack position");
    slackRoot->set(Eigen::VectorXd::Zero(batch.size()));
    tvm::dot(slackRoot)->set(Eigen::VectorXd::Zero(batch.size()));
  }
  auto f = std::make_shared<DistanceFunction>(solver.robot(), links, dt, regions, 0.5, 1e-12, 1e-9, slackRoot);
  auto task = solver.problem().add(f >= 0., BudgetDynamics(f), {tvm::requirements::PriorityLevel(0)});
  tvm::TaskWithRequirementsPtr positive, penalty;
  tvm::VariablePtr slackAcc;
  if(soft)
  {
    slackAcc = tvm::dot(slackRoot, 2);
    slackAcc->set(Eigen::VectorXd::Zero(batch.size()));
    positive = solver.problem().add(slackAcc >= 0., {tvm::requirements::PriorityLevel(0)});
    penalty = solver.problem().add(slackAcc == 0.,
      {tvm::requirements::PriorityLevel(1), tvm::requirements::Weight(1e-6 * dt * dt)});
  }
  std::reverse(batch.begin(), batch.end());
  f->setMeasurements(batch);
  std::reverse(batch.begin(), batch.end());
  auto checkModel = [&](const std::vector<Measurement> & snapshot)
  {
    baseline.setMeasurements(snapshot);
    f->setMeasurements(snapshot);
    f->updateBudget();
    const Eigen::VectorXd qdot = rbd::dofToVector(solver.robot().mb(), solver.robot().alpha());
    for(int i = 0; i < f->size(); ++i)
    {
      const double bound = f->budget()[i] - f->directionalJacobian().row(i).dot(qdot)
                           - dt * f->drift()[i];
      if((dt * f->directionalJacobian().row(i) - baseline.rows().row(i)).norm() > 1e-10
         || std::abs(bound - baseline.bounds()[i]) > 1e-8)
        throw std::runtime_error("independent local model differs from baseline");
    }
  };
  checkModel(batch);
  auto changed = batch;
  changed[6].robotPointBodyLocal = Eigen::Vector3d(0.2, 0.1, 0.1);
  changed[6].normal = Eigen::Vector3d(0.3, 0.7, 0.2);
  changed[6].distance = 0.049;
  changed[6].humanVelocity = -10.0 * changed[6].normal.normalized();
  checkModel(changed);
  if(f->budget()[6] != 0.0) throw std::runtime_error("moving-human floor failed");
  changed[6].distance = 0.051;
  changed[6].humanVelocity = Eigen::Vector3d(0.1, 0, 0);
  checkModel(changed);
  checkModel(batch);
  if(!baselineSolver.run(mc_solver::FeedbackType::None)) throw std::runtime_error("baseline QP failed");
  const Eigen::VectorXd baselineSolution = baselineAcceleration->value();
  auto acceleration = solver.robot().tvmRobot().alphaD();
  const Eigen::VectorXd initialQdot = rbd::dofToVector(solver.robot().mb(), solver.robot().alpha());
  auto objective = solver.problem().add(acceleration == target,
    {tvm::requirements::PriorityLevel(1), tvm::requirements::Weight(soft ? 1e6 : 1.0)});
  if(!solver.run(mc_solver::FeedbackType::None)) throw std::runtime_error("prototype QP failed");
  const auto qdd = acceleration->value();
  for(int i = 0; i < f->size(); ++i)
  {
    const double slack = soft ? dt * slackAcc->value()[i] : 0.0;
    const double residual = dt * f->directionalJacobian().row(i).dot(qdd)
      - (f->budget()[i] - f->directionalJacobian().row(i).dot(initialQdot) - dt * f->drift()[i]) - slack;
    if(residual > 1e-6)
    {
      std::cerr << "row=" << i << " residual=" << residual << " budget=" << f->budget()[i]
                << " baseline_bound=" << baseline.bounds()[i]
                << " baseline_residual=" << baseline.rows().row(i).dot(qdd) - baseline.bounds()[i]
                << " J_delta=" << (dt * f->directionalJacobian().row(i) - baseline.rows().row(i)).norm()
                << " drift=" << f->drift()[i] << " baseline_drift=" << baseline.rowData()[i].jacobianDrift
                << " qdd_norm=" << qdd.norm() << '\n';
      throw std::runtime_error("prototype violates SSM+PFL envelope");
    }
  }
  const double solutionDifference = (qdd - baselineSolution).norm();
  if(solutionDifference > 1e-3) throw std::runtime_error("baseline/candidate QP solutions differ");
  if(soft)
  {
    double maxSlack = 0;
    for(int i = 0; i < f->size(); ++i)
    {
      maxSlack = std::max(maxSlack, baseline.softSlack(i));
      if(std::abs(dt * slackAcc->value()[i] - baseline.softSlack(i)) > 1e-3)
        throw std::runtime_error("baseline/candidate slack differs");
    }
    if(maxSlack <= 0.01) throw std::runtime_error("soft test did not activate slack");
  }
  if(bench)
  {
    using Clock = std::chrono::steady_clock;
    auto micros = [](Clock::time_point a, Clock::time_point b)
    { return std::chrono::duration<double, std::micro>(b - a).count(); };
    struct Samples { std::vector<double> update, run; } oldTimes, newTimes;
    auto tick = [&](bool candidate, const std::vector<Measurement> & snapshot, bool record)
    {
      const auto start = Clock::now();
      if(candidate) f->setMeasurements(snapshot);
      else baseline.setMeasurements(snapshot);
      const auto updated = Clock::now();
      const bool solved = candidate ? solver.run(mc_solver::FeedbackType::None)
                                    : baselineSolver.run(mc_solver::FeedbackType::None);
      const auto ended = Clock::now();
      if(!solved) throw std::runtime_error("benchmark QP failed");
      auto & times = candidate ? newTimes : oldTimes;
      if(record)
      {
        times.update.push_back(micros(start, updated));
        times.run.push_back(micros(updated, ended));
      }
    };
    for(int i = 0; i < 40; ++i)
    {
      auto snapshot = batch;
      for(auto & m : snapshot) m.distance += 1e-5 * (i % 7);
      const bool candidateFirst = i % 2 == 0;
      tick(candidateFirst, snapshot, i >= 10);
      tick(!candidateFirst, snapshot, i >= 10);
    }
    auto report = [](const char * name, Samples & samples)
    {
      std::sort(samples.update.begin(), samples.update.end());
      std::sort(samples.run.begin(), samples.run.end());
      std::cout << name << " update_median_us=" << samples.update[15]
                << " update_p95_us=" << samples.update[28]
                << " run_median_us=" << samples.run[15]
                << " run_p95_us=" << samples.run[28] << '\n';
    };
    report("baseline", oldTimes);
    report("position", newTimes);
    return 0;
  }
  const auto taskCount = solver.problem().tasks().size();
  auto invalid = batch;
  invalid.back().distance = -1.0;
  bool rejected = false;
  try { f->setMeasurements(invalid); }
  catch(const std::domain_error &) { rejected = true; }
  if(!rejected || f->measurements().size() != batch.size())
    throw std::runtime_error("invalid batch changed published snapshot");
  rejected = false;
  try { f->setMeasurements({batch.front()}); }
  catch(const std::invalid_argument &) { rejected = true; }
  if(!rejected) throw std::runtime_error("incomplete batch accepted");
  invalid = batch;
  invalid.back() = invalid.front();
  rejected = false;
  try { f->setMeasurements(invalid); }
  catch(const std::domain_error &) { rejected = true; }
  if(!rejected) throw std::runtime_error("duplicate pair accepted");
  invalid = batch;
  invalid.back().normal.x() = std::numeric_limits<double>::quiet_NaN();
  rejected = false;
  try { f->setMeasurements(invalid); }
  catch(const std::domain_error &) { rejected = true; }
  if(!rejected) throw std::runtime_error("nonfinite normal accepted");
  f->clear(); // Controller policy: clear and skip the QP on invalid input.
  if(!f->measurements().empty() || f->directionalJacobian().norm() != 0
     || f->budget().norm() != 0) throw std::runtime_error("clear left active rows");
  if(!solver.run(mc_solver::FeedbackType::None)
     || (acceleration->value() - target).norm() > 1e-4)
    throw std::runtime_error("cleared constraint was not inactive");
  f->setMeasurements(batch);
  if(solver.problem().tasks().size() != taskCount) throw std::runtime_error("task count changed");
  if(!solver.run(mc_solver::FeedbackType::None)) throw std::runtime_error("recovery QP failed");
  const auto beforeBudget = f->budget();
  auto mobilityChanged = batch;
  mobilityChanged[6].robotPointBodyLocal = Eigen::Vector3d(0.2, 0.1, 0.1);
  f->setMeasurements(mobilityChanged);
  if(!solver.run(mc_solver::FeedbackType::None)) throw std::runtime_error("budget-update QP failed");
  if(std::abs(f->budget()[6] - beforeBudget[6]) < 1e-7)
    throw std::runtime_error("budget did not update with changed effective mass");
  std::cout << "mode=" << (soft ? "soft" : "hard") << " pairs=" << f->size()
            << " qdd_difference=" << solutionDifference << " tasks=" << taskCount << '\n';
  return 0;
}
