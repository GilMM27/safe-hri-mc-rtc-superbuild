# Kinova controller benchmark

Run the installed controller offline with synthetic encoder feedback and a 1 ms solver timestep. The stationary-human case uses a SMPL-H model at (1.2, 0, 0.8) m and checks that all 98 SSM+PFL rows remain populated. Each case alternates between nearby tool targets after a 500-cycle warm-up. The benchmark uses the installed and per-user controller configuration, including its mass formulation and gains.

```sh
source ~/workspace/install/setup_mc_rtc.sh
cmake -S benchmarks/controller -B /tmp/kinova-controller-bench-build -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/kinova-controller-bench-build -j2
taskset -c 4-7 /tmp/kinova-controller-bench-build/kinova_controller_benchmark benchmarks/controller/standalone.yaml 5000
SMPLH_CACHE=/path/to/live/cache taskset -c 4-7 /tmp/kinova-controller-bench-build/kinova_controller_benchmark benchmarks/controller/stationary-human.yaml 5000
```

Use an existing SMPL-H cache containing `smplh_cache.bin`. Adjust the CPU mask to the hardware controller's assigned cores. For threaded logging, copy the configuration, set `Log: true`, `LogPolicy: threaded` and `LogDirectory` to an existing unique directory.

The CSV summary reports microseconds for global controller execution and QP build/solve. The stationary-human case also measures collision queries and constraint assembly independently on the final robot state. Constraint assembly includes Jacobian and effective mass calculations. The two independent operations are measured outside the global run and should be interpreted as component benchmarks. CPU scheduling, physical feedback, GUI communication, live pose processing and full pipeline resource contention can affect hardware timing.
