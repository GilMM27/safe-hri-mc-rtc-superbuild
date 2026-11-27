#pragma once
// The experiment uses the same position function as the mc_rtc integration.
#include <SSMPFLPositionFunction.h>
#include <mc_solver/SSMPFLConstraint.h>
namespace prototype
{
using Constraint = mc_solver::SSMPFLConstraint;
using Measurement = Constraint::Measurement;
using RegionParameters = Constraint::RegionParameters;
using DistanceFunction = mc_solver::details::DistanceFunction;
using BudgetDynamics = mc_solver::details::BudgetDynamics;
}
