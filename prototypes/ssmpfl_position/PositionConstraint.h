#pragma once
#include "DistanceFunction.h"
#include <mc_rtc/Configuration.h>
#include <mc_solver/TVMQPSolver.h>
#include <tvm/Space.h>
#include <tvm/requirements/PriorityLevel.h>
#include <tvm/requirements/Weight.h>
#include <mc_rtc/gui/Checkbox.h>
#include <mc_rtc/gui/Arrow.h>

namespace prototype
{
struct PositionConstraint : mc_solver::ConstraintSet
{
  PositionConstraint(const mc_rbdyn::Robot & robot, double dt, const mc_rtc::Configuration & config) : dt_(dt)
  {
    const std::vector<std::string> links = config("Links");
    const auto regional = config("Regions");
    for(const auto & name : regional.keys())
    {
      const auto p = regional(name);
      regions_.emplace(name, RegionParameters{p("ForceMaxN"), p("StiffnessNPerM"), p("DistanceMarginM", 0.0)});
      for(const auto & link : links) pairs_.emplace_back(name, link);
    }
    weight_ = config("Weight", 0.0);
    if(weight_ > 0)
    {
      root_ = tvm::Space(static_cast<int>(pairs_.size())).createVariable("SSMPFL virtual slack");
      root_->set(Eigen::VectorXd::Zero(pairs_.size()));
      tvm::dot(root_)->set(Eigen::VectorXd::Zero(pairs_.size()));
      slack_ = tvm::dot(root_, 2);
      slack_->set(Eigen::VectorXd::Zero(pairs_.size()));
    }
    function_ = std::make_shared<DistanceFunction>(robot, links, dt, regions_, config("StoppingTimeSeconds"),
        config("MinDirectionalInverseMass", 1e-12), config("MinMassEigenvalue", 1e-9), root_);
    robot_ = &robot;
  }
  void setMeasurements(const std::vector<Measurement> & measurements)
  {
    function_->setMeasurements(measurements);
    function_->updateBudget();
    std::vector<Constraint::RowData> next;
    const auto velocity = rbd::dofToVector(robot_->mb(), robot_->alpha());
    for(int i = 0; i < function_->size(); ++i)
    {
      Constraint::RowData row;
      row.directionalJacobian = function_->directionalJacobian().row(i);
      row.robotApproach = row.directionalJacobian.dot(velocity);
      row.jacobianDrift = function_->drift()[i];
      row.robotSpeedBudget = function_->budget()[i];
      next.push_back(row);
    }
    rows_.swap(next);
  }
  void clear() { function_->clear(); rows_.clear(); }
  const auto & pairs() const { return pairs_; }
  const auto & regions() const { return regions_; }
  const auto & rowData() const { return rows_; }
  Eigen::MatrixXd rows() const { return dt_ * function_->directionalJacobian(); }
  Eigen::VectorXd bounds() const
  {
    Eigen::VectorXd result = Eigen::VectorXd::Zero(pairs_.size());
    for(size_t i = 0; i < rows_.size(); ++i)
      result[i] = rows_[i].robotSpeedBudget - rows_[i].robotApproach - dt_ * rows_[i].jacobianDrift;
    return result;
  }
  double softSlack(size_t i) const { return slack_ && !rows_.empty() ? std::max(0.0, dt_ * slack_->value()[i]) : 0.; }
  void addToSolverImpl(mc_solver::QPSolver & solver) override
  {
    auto & p = mc_solver::TVMQPSolver::from_solver(solver).problem();
    tasks_.push_back(p.add(function_ >= 0., BudgetDynamics(function_), {tvm::requirements::PriorityLevel(0)}));
    if(slack_)
    {
      tasks_.push_back(p.add(slack_ >= 0., {tvm::requirements::PriorityLevel(0)}));
      tasks_.push_back(p.add(slack_ == 0., {tvm::requirements::PriorityLevel(1), tvm::requirements::Weight(weight_ * dt_ * dt_)}));
    }
    mc_rtc::log::info("SSM+PFL POSITION DAMPER prototype active: {} pairs", pairs_.size());
    gui_ = solver.gui();
    monitored_.resize(pairs_.size(), false);
    if(gui_) for(size_t i = 0; i < pairs_.size(); ++i)
    {
      const auto & [region, link] = pairs_[i];
      gui_->addElement({"SSM+PFL", "Pairs", region}, mc_rtc::gui::Checkbox(link,
        [this, i]() { return monitored_[i]; }, [this, i]()
        {
          const auto & [region, link] = pairs_[i];
          monitored_[i] = !monitored_[i];
          if(!monitored_[i]) gui_->removeElement({"SSM+PFL", "Pair arrows", region}, link);
          else gui_->addElement({"SSM+PFL", "Pair arrows", region}, mc_rtc::gui::Arrow(link,
            [this, i]() -> Eigen::Vector3d { return function_->active() ? function_->measurements()[i].robotPointWorld : Eigen::Vector3d::Zero(); },
            [this, i]() -> Eigen::Vector3d { return function_->active() ? function_->measurements()[i].humanPointWorld : Eigen::Vector3d::Zero(); }));
        }));
    }
  }
  void removeFromSolverImpl(mc_solver::QPSolver & solver) override
  {
    for(const auto & task : tasks_) mc_solver::TVMQPSolver::from_solver(solver).problem().remove(*task);
    tasks_.clear();
    if(gui_) { gui_->removeCategory({"SSM+PFL", "Pairs"}); gui_->removeCategory({"SSM+PFL", "Pair arrows"}); }
  }
private:
  double dt_, weight_;
  const mc_rbdyn::Robot * robot_;
  tvm::VariablePtr root_, slack_;
  std::shared_ptr<DistanceFunction> function_;
  std::map<std::string, RegionParameters> regions_;
  std::vector<std::pair<std::string, std::string>> pairs_;
  std::vector<Constraint::RowData> rows_;
  std::vector<tvm::TaskWithRequirementsPtr> tasks_;
  std::shared_ptr<mc_rtc::gui::StateBuilder> gui_;
  std::vector<bool> monitored_;
};
}
