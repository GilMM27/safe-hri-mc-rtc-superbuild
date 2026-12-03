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

SSMPFL registers `function_ >= 0` at hard priority with `VelocityDamper(solver.dt(), Config(2., 0., 2.))`. Its `SSMPFLPositionFunction` supplies the following per-pair quantities to TVM, using `s = 1 / max(1, b)`.

| TVM input | SSMPFL value |
| --- | --- |
| Function value | `s * b` |
| Function velocity | `-s * Jn * qdot` |
| Function Jacobian | `-s * Jn` |
| Function normal acceleration | `-s * nᵀ * Jdot * qdot` |

The function value encodes the speed budget. The velocity and acceleration terms encode the robot's approach motion with a negative sign because positive approach corresponds to closing. TVM combines the Jacobian times the QP's joint acceleration with the normal acceleration term.

## Why unit gain and the scaling preserve the budget

The configuration sets `di = 2`, `ds = 0`, and `xi = 2`, so the gain is `2 / (2 - 0) = 1`. The scale keeps the encoded clearance `s * b = b / max(1, b)` in `[0, 1]`, always inside the interaction threshold. This keeps the row active even for a budget above 2. The scale multiplies both sides of the same inequality and cancels because it is positive.

```text
-s * (Jn * qdot + dt * (Jn * qddot + nᵀ * Jdot * qdot)) >= -s * b

Jn * qdot + dt * (Jn * qddot + nᵀ * Jdot * qdot) <= b
```

For a budget of 3 m/s, for example, the damper sees a function value of 1 and the approach terms scaled by one third. The resulting cap is still 3 m/s. The QP row is linear in `qddot` because the budget and the current kinematic terms are fixed for that solve. Unit gain preserves the computed cap. A different gain would multiply the cap while leaving the row linear.

The implementation is in the sibling checkouts at `mc_rtc/src/mc_solver/SSMPFLConstraint.cpp`, `mc_rtc/src/mc_tvm/SSMPFLPositionFunction.cpp`, and `tvm/src/task_dynamics/VelocityDamper.cpp`.
