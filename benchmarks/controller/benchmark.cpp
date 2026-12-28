#include <mc_control/mc_global_controller.h>
#include <mc_solver/SSMPFLConstraint.h>
#include <mc_tasks/PositionTask.h>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <numeric>
#include <stdexcept>

using Clock = std::chrono::steady_clock;
using Samples = std::vector<double>;

double elapsed(Clock::time_point start)
{
  return std::chrono::duration<double, std::micro>(Clock::now() - start).count();
}

void report(const char * name, Samples samples)
{
  std::sort(samples.begin(), samples.end());
  auto percentile = [&](double p) { return samples.at(static_cast<size_t>(p * (samples.size() - 1))); };
  auto misses = std::count_if(samples.begin(), samples.end(), [](double t) { return t > 1000; });
  std::cout << name << "," << percentile(.50) << "," << percentile(.95) << "," << percentile(.99)
            << "," << samples.back() << "," << 100.0 * misses / samples.size() << '\n';
}

int main(int argc, char ** argv)
{
  if(argc != 3) throw std::runtime_error("Usage: kinova_controller_benchmark CONFIG CYCLES");
  const int cycles = std::stoi(argv[2]);
  if(cycles < 1) throw std::runtime_error("CYCLES must be positive");
  mc_control::MCGlobalController global(argv[1]);
  global.init();
  auto & ctl = global.controller();
  auto & robot = ctl.robot();
  auto * human = ctl.robots().hasRobot("human") ? &ctl.robots().robot("human") : nullptr;
  mc_solver::SSMPFLConstraint * safety = nullptr;
  for(auto * constraint : ctl.solver().constraints())
    if(auto * candidate = dynamic_cast<mc_solver::SSMPFLConstraint *>(constraint)) safety = candidate;
  if(!safety) throw std::runtime_error("SSM+PFL constraint missing");
  mc_tasks::PositionTask * task = nullptr;
  for(auto * candidate : ctl.solver().tasks())
    if(auto * position = dynamic_cast<mc_tasks::PositionTask *>(candidate)) task = position;
  if(!task) throw std::runtime_error("Position task missing");
  if(human)
  {
    human->posW(sva::PTransformd(Eigen::Vector3d(1.2, 0., 0.8)));
    const auto key = "SMPLHTracking::human";
    auto & status = ctl.datastore().make<mc_rtc::Configuration>(key);
    status.add("acquired", true);
    status.add("fresh", true);
    status.add("velocityValid", true);
    status.add("requiresFresh", true);
    status.add("age", 0.0);
  }
  const auto humanPose = human ? human->q() : std::vector<std::vector<double>>{};
  const Eigen::Vector3d initial = task->position();
  Samples full, solve, distance, assemble;
  global.running = true;
  for(int i = -500; i < cycles; ++i)
  {
    if(human)
    {
      human->q() = humanPose;
      human->forwardKinematics();
      human->forwardVelocity();
    }
    if(i == -500 || i % 1000 == 0)
      task->position(initial + Eigen::Vector3d((i / 1000) % 2 ? -.05 : .05, 0., 0.));
    std::vector<double> encoders, velocities;
    for(const auto & joint : robot.refJointOrder())
    {
      const auto index = robot.jointIndexByName(joint);
      encoders.push_back(robot.q()[index][0]);
      velocities.push_back(robot.alpha()[index][0]);
    }
    global.setEncoderValues(encoders);
    global.setEncoderVelocities(velocities);
    const auto start = Clock::now();
    if(!global.run()) throw std::runtime_error("Controller stopped");
    const double duration = elapsed(start);
    if(human && safety->rowData().size() != 98) throw std::runtime_error("Expected 98 active rows");
    if(i >= 0)
    {
      full.push_back(duration);
      solve.push_back(1000 * ctl.solver().solveAndBuildTime());
    }
  }
  // Independently measure the two main SSM+PFL operations on the final state.
  if(human)
  {
    for(int i = 0; i < cycles; ++i)
    {
      auto start = Clock::now();
      auto batch = safety->measureConvexPairs(true);
      distance.push_back(elapsed(start));
      std::vector<mc_solver::SSMPFLConstraint::Measurement> measurements;
      measurements.reserve(batch.size());
      for(const auto & item : batch) measurements.push_back(item.measurement);
      start = Clock::now();
      safety->setMeasurements(measurements);
      assemble.push_back(elapsed(start));
    }
  }
  std::cout << "stage,p50_us,p95_us,p99_us,max_us,over_1ms_pct\n";
  report("global_run", full);
  report("qp_build_solve", solve);
  if(human)
  {
    report("convex_queries", distance);
    report("constraint_assembly", assemble);
  }
}
