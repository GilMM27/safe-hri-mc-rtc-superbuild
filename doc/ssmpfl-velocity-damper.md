# How SSMPFL uses TVM's VelocityDamper

The mc_rtc SSMPFL constraint uses TVM's second-order velocity damper to enforce a speed limit for each human-region and robot-link pair. The solver chooses joint accelerations that keep the predicted approach speed of each robot witness point within its budget for the next control tick.

## Computing the speed budget

Let `n` point from the robot witness point toward the human, and let `Jn = nᵀ * J` be the projected translational Jacobian. The current robot approach speed is `Jn * qdot`, with positive values indicating motion toward the human. SSMPFL computes the robot speed budget as

```text
vSSM = max(distance - distanceMargin, 0) / stoppingTime
vPFL = (forceMax / sqrt(stiffness)) * sqrt(max(0, Jn * M⁻¹ * Jnᵀ))
b    = max(0, vSSM + vPFL + nᵀ * humanVelocity)
```

Greater separation increases the SSM allowance. The PFL allowance depends on the region's force limit and stiffness and the robot's directional effective mass. Human motion toward the robot makes the projected human velocity negative and reduces the robot's budget.

## Feeding the budget into the damper

A conventional velocity damper takes a clearance `f` and bounds its closing rate. Within the interaction threshold `di`, TVM's second-order form requires

```text
f_dot + dt * f_ddot >= -gain * (f - ds)
gain = xi / (di - ds)
```

Here `ds` is the safety threshold. At `f = di`, the formula allows a closing rate up to `xi` in the damper input coordinates. Above `di`, the damper releases the bound.

SSMPFL registers `function_ >= 0` at hard priority with `VelocityDamper(solver.dt(), Config(100., 0., 100.))`. Its `SSMPFLPositionFunction` supplies these per-pair quantities to TVM.

| TVM input | SSMPFL value |
| --- | --- |
| Function value | `b` |
| Function velocity | `-Jn * qdot` |
| Function Jacobian | `-Jn` |
| Function normal acceleration | `-nᵀ * Jdot * qdot` |

The function value is the speed budget. Positive robot approach corresponds to a negative damper velocity. TVM combines the Jacobian times the QP's joint acceleration with the normal acceleration term.

## Unit gain and activation threshold

The configuration sets `di = 100`, `ds = 0`, and `xi = 100`, giving a gain of `100 / (100 - 0) = 1`. The damper enforces the budget directly for `b <= 100 m/s` and releases the row for budgets above that threshold. The threshold applies to the speed budget. Physical separation contributes to the budget through the SSM term.

```text
-(Jn * qdot + dt * (Jn * qddot + nᵀ * Jdot * qdot)) >= -b

Jn * qdot + dt * (Jn * qddot + nᵀ * Jdot * qdot) <= b
```

For a budget of 3 m/s, the damper receives a function value of 3 and caps the predicted approach speed at 3 m/s. The QP row is linear in `qddot` because the budget and current kinematic terms are fixed for that solve.

The implementation is in the sibling checkouts at `mc_rtc/src/mc_solver/SSMPFLConstraint.cpp`, `mc_rtc/src/mc_tvm/SSMPFLPositionFunction.cpp`, and `tvm/src/task_dynamics/VelocityDamper.cpp`.
