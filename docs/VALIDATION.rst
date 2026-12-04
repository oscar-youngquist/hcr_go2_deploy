HardPACT validation — 2026-12-02
===============================

Implemented on ``feat/go2-hardpact-cpp`` in hcr_go2_deploy and
hcr_unitree_mujoco. HCR_Genesis_PACT_Development was inspected and left unchanged.
Changes are uncommitted for review. See HARDPACT.rst for exact build/run commands
and provenance; raw output is retained locally in the Git-ignored
``docs/validation/`` directory. Extended flat-ground results and the additional
checkpoint are documented separately in EXTENDED_VALIDATION.rst.

Status
------

* Release builds pass for HardPACT, the default DACT build, and the DDS MuJoCo
  simulator. Runtime is native C++ with CPU LibTorch, Pinocchio/Eigen and ProxQP.
* ZIP, ProxSuite archive and all 151 handoff file checksums pass. The manifest
  itself is independently pinned in C++.
* Batch-1 C++ neural outputs match every fixture exactly on this host. Batch-8
  actor, latent and explicit outputs pass the strict 2e-6 absolute/relative test.
  **Batch-8 GRF/raw wrench/clipped wrench fail that strict test.** GRF maximum
  absolute difference is 6.19888e-5 N; wrench difference is 5.96046e-6 N/Nm.
  The cause has not been isolated. The unmodified exported methods are used;
  no deployment tolerance was loosened or alternate weights substituted.
  CTest intentionally remains 3/4 passing, with hardpact_neural failing.
* Mechanics, primary/recovery matrix comparisons, direct solves of exported
  matrices, objective/residual checks, contact/scaling updates, warm/cold starts,
  nonfinite fallback and pinned fallback/execution vectors pass.
* Observation raw-history semantics, reset, 50/200 Hz scheduling, held targets,
  physical torque reconstruction, nonunit gains, rejection of zero FF gains,
  yaw force/moment rotation, estimator rotation/sign/finite-difference checks,
  source/command freshness, late-result discard, damping and Unitree CRC pass.
* The hardware dry run completes 200 mocked snapshots without creating DDS
  channels or a motion-switcher client. No physical robot was actuated.
* Native headless standing, walking, QP-off comparison and a bounded disturbance
  pass through the actual controller/HardwareBridge and shared simulator actuator
  adapter, using mocked transport. DDS publication/subscription itself was built
  but not exercised end-to-end in these runs.

Numerical results
-----------------

Mechanics fixtures are four synthetic nominal-model states. Maximum mass-matrix
error is 1.80054e-6, bias error 2.18213e-5, foot-Jacobian error 2.38419e-7,
base-Jacobian error zero and acceleration-bias error 3.86742e-9. Both axes of M,
full J, h and foot bias are checked before any solver test runs.

Q assembly uses 2e-5 absolute/relative test tolerance: the initial 1e-5 test
exceeded its allowance by 1.48x on an entry in the extreme recovery case. The
observed maximum Q error is 1.1053e-4 across the matrices. This is a documented
float32-export/double-port comparison allowance, not a change to the production
rollout feasibility criterion. Other QP arrays retain 1e-5 absolute/relative
checks. D scaling, row scaling, canonical/native general rows, native torque
bounds, acceleration maps and offsets are compared. The solver still accepts
only <= .001 normalized violation after actuator projection/swing masking.

.. list-table:: Four fixture solves, constants omitted from objective
   :header-rows: 1

   * - Case
     - Stage
     - ProxQP objective
     - Export objective
     - Normalized violation
     - Max torque / force difference
   * - Nominal support
     - Primary
     - -0.0157499
     - -0.00319013
     - 0
     - .474087 Nm / 4.1757 N
   * - Two contacts / wrench
     - Primary
     - -0.0252910
     - -0.0226948
     - 1.24e-7
     - .227116 Nm / 2.05055 N
   * - Out-of-limit joints
     - Recovery
     - 4,597,098 approximately
     - 4,595,884
     - 1.26e-5
     - .0086214 Nm / .102593 N
   * - Actual actor synthetic state
     - Primary
     - -1.16507
     - -1.16507
     - 0
     - .000732267 Nm / .00828624 N

The rollout export is a 20-iteration cuPIQP solution, not an exact optimizer
oracle. ProxQP finds lower objectives in the first two cases. Recovery cost is
about .0264% higher with smaller normalized violation than the export's
2.27496e-4. The recovery gap diagnostic is about 109.1 against a 4.6-million
objective, and is reported without imposing a PPO gap gate. Pinned fallback and
post-correction-cap vectors agree exactly. Full-precision comparisons appear
in validation/core.txt. Recovery success still softens joint limits, and capped
execution does not retain the candidate's original certificate.

Closed-loop runs
----------------

The host is an Intel i7-10875H (8 cores / 16 logical CPUs), GCC 9.4.0 Release,
LibTorch CPU 2.8.0 with one inference thread, Pinocchio 2.7.0, Eigen 3.4.0,
ProxSuite 0.7.3 and MuJoCo 3.7.0. The supplied scene includes ramps beyond the
initial standing area. Physics is 1 ms, control is 5 ms, with 1 s initial PD
settling. Mock sensor timestamps advance with simulated time. These runs measure
wall time of each compute update, not a real-time DDS scheduling guarantee.

.. list-table:: Final runs
   :header-rows: 1

   * - Run
     - Duration
     - X displacement
     - Min height / max tilt
     - Deadline misses / falls
   * - Stand, QP on
     - 3 s
     - -.00151 m
     - .3094 m / .0223 rad
     - 0 / 0
   * - Walk, vx=.8, QP on
     - 5 s
     - 2.8093 m
     - .3094 m / .2776 rad
     - 0 / 0
   * - Walk, vx=.8, QP off
     - 5 s
     - 2.2364 m
     - .3095 m / .2308 rad
     - 0 / 0
   * - Walk, vx=.8, 20 N lateral push
     - 5 s
     - 2.8115 m
     - .3094 m / .2777 rad
     - 0 / 0

The push is applied for .2 s at t=1 s (4 N s impulse). All QP-on substeps in these
runs accepted primary; recovery timing below comes from synthetic fixtures.
QP-off uses the fallback stage label as a disabled-QP placeholder, not a solver
failure. An additional vx=.3 run advanced only .0696 m in 3 s; the corresponding
QP-off exploratory run advanced .0605 m. Low-speed command tracking remains a
material deployment gap. The .8 m/s command also has startup/tracking error;
survival is not evidence of accurate tracking over a wider operating envelope.

.. list-table:: Walking-run compute latency, microseconds
   :header-rows: 1

   * - Component
     - p50
     - p95
     - p99
     - Max
   * - Inference, 250 policy updates
     - 414.20
     - 784.80
     - 905.15
     - 963.25
   * - Dynamics
     - 7.99
     - 15.59
     - 30.04
     - 53.61
   * - Assembly
     - 29.56
     - 54.77
     - 79.98
     - 96.93
   * - Primary solve/update/certificate
     - 78.92
     - 144.98
     - 192.53
     - 242.34
   * - Complete controller, 1000 substeps
     - 129.47
     - 739.01
     - 1019.80
     - 1225.25
   * - Complete bridge including estimator
     - 166.22
     - 785.40
     - 1070.84
     - 1275.78

There are zero >5 ms updates in that run. The disturbance run's bridge maximum
is 1428.77 us. No CPU affinity, realtime priority or robot-computer measurements
were used. LibTorch and the general-purpose operating system are not given
hard-real-time guarantees.

.. list-table:: Dense backend benchmark, total solver microseconds
   :header-rows: 1

   * - Backend / start
     - p50
     - p95
     - p99
     - Max
   * - Primal LDLT / cold
     - 162.76
     - 1985.15
     - 2214.66
     - 2323.19
   * - Primal LDLT / warm
     - 84.62
     - 1748.23
     - 2151.49
     - 2267.55
   * - Primal-dual LDLT / cold
     - 105.57
     - 910.64
     - 1061.32
     - 1075.61
   * - Primal-dual LDLT / warm (default)
     - 86.39
     - 926.06
     - 1048.22
     - 1073.49

Each mode uses 160 changing fixture solves, including contact transitions and
resets; 40 exercise recovery. No solver measurement exceeds 5 ms. For the default
backend, recovery alone has p50=373.37, p95=1047.96, p99=max=1073.18 us. Warm
starts improve median time here, not every tail percentile. These small fixture
benchmarks do not establish recovery worst-case time on arbitrary live states.

Remaining deployment gaps and unavailable tests
----------------------------------------------

* Strict batch-8 decoder fixture parity is unresolved; the failing test remains
  visible. Batch-1 parity does not establish portability to other CPU/GPU builds.
* Real hardware transport/actuation, onboard timing, calibrated gains, motor FF
  saturation semantics, sensor latency and physical torque reconstruction have
  not been measured. The requested hardware verification used mocks only.
* Live asynchronous DDS end-to-end, GUI/gamepad interaction, TSAN race detection,
  realtime scheduling stress and long-duration/fall recovery testing were not
  run. The DDS simulator builds; packet-cache and publisher watchdog behavior
  are exercised through shared C++ code with mocked transport.
* Hardware base velocity is estimated, while training used simulator root truth
  for mechanics and planar tracking. The hardware previous-torque input is a
  timestamped reconstruction, not measured actual saturated actuator torque.
  KF flat-foot assumptions, contact sensor calibration and packet latency need
  physical evaluation. Simulator truth remains diagnostic only.
* Low-speed tracking, larger disturbances, rough terrain, nonunit actuator
  calibration, payloads and worst-case solver latency need additional validation.
  Zero effective FF gain is explicitly rejected; there is no hidden torque-to-
  position allocation or unvalidated direct-torque mode.

Changed files
-------------

hcr_go2_deploy:

* New controller/core: include/hardpact_controller.hpp, include/hardpact/core.hpp,
  src/hardpact/controller.cpp, dynamics.cpp, assembly.cpp, solver.cpp, settings.cpp.
* Bridge/interface/estimator: src/HardwareBridge.hpp and .cpp,
  include/command_watchdog.hpp, robot_interface.hpp, linear_kf_observer.hpp,
  state_machine.hpp, src/main.cpp.
* Configuration/build: params/hardpact_config.yaml, cmake/hardpact.cmake,
  CMakeLists.txt, scripts/prepare_hardpact.sh, .gitignore.
* Tests: tests/hardpact/{fixtures.hpp,core_test.cpp,neural_test.cpp,loop_test.cpp,
  bridge_test.cpp,mujoco_test.cpp}.
* Documentation: README.md, docs/HARDPACT.rst, docs/VALIDATION.rst and
  docs/validation/*.txt.

hcr_unitree_mujoco:

* simulate/src/main.cc, unitree_sdk2_bridge.h, actuator_bridge.hpp,
  go2_state_snapshot.hpp, and HARDPACT_BRIDGE.rst.

PACTController and the training repository are unchanged. No generated bundle,
solver archive, model weights, build outputs or physical-robot logs are staged.
