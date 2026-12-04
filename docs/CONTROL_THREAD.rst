HardPACT control-thread deadline fix, 2026-12-04
==============================================

The reported visual-simulation log showed healthy LowState/LowCmd traffic and
working STAND/button transitions. Each L1+A control entry instead incremented
``deadline_misses`` and returned to DAMPING. This is the completed-update 5 ms
guard, distinct from the asynchronous freshness indicator ``watchdog=ok``.
Damping slows joint motion but does not support body weight, so a deadline
stop can cause collapse even with healthy DDS traffic.

Reproduced cause
----------------

``loadPolicy()`` configured LibTorch for one inference thread and primed its
exported methods on main. Live deployment subsequently executes those methods
on Unitree's recurrent worker. The installed OpenMP/MKL runtime has settings
local to each calling OS thread. Small tensor operations can reach BLAS without
triggering ATen's lazy thread initialization, leaving that worker incorrectly
configured despite successful warmup on main.

A native mock-transport probe loaded on main, then attempted three control
entries on a new worker. They took 45.874, 23.632 and 30.278 ms, including
45.468, 23.154 and 29.910 ms of inference respectively. All three tripped the
unchanged 5 ms deadline and selected damping. Explicitly initializing ATen on
that worker reduced the three measured entries to 0.717, 1.445 and 1.353 ms,
with no deadline misses across the 600-update probe. Raw logs are retained in
``docs/validation/control_thread_2026_12_04/``.

Even calling ``at::get_num_threads()`` before the measurement initialized the
worker and masked the bug. The regression therefore does not query Torch's
thread settings on the worker before the production preparation hook. The
installed ``ATen/Parallel.h`` and runtime implementation were inspected locally;
no model, numerical settings, dependency version or solver behavior changed.

Implementation
--------------

``BasicUserController::prepareControlThread`` defaults to a no-op. HardPACT
overrides it to call ``at::init_num_threads()`` and prime the exported neural
methods on the actual owning worker. Warmup does not update history, prior
actions, previous torque or solver state. Existing PACT/DACT behavior remains
on the default hook and its original standing warmup path.

``HardwareBridge::StartControlThread`` starts the normal Unitree recurrent
worker. Its first callback prepares the runtime before entering timed control.
A promise prevents ``StartSendCmd`` from starting the publisher until that
preparation succeeds. Exceptions propagate before publication; no live first
update is exempt from its deadline. The worker remains the sole owner for all
subsequent controller/estimator/state-machine updates. SDK recurrent workers
are stopped with ``Wait()`` before releasing their callbacks or controller.

The 5 ms completion budget, 15 ms command age and 30 ms sensor age are unchanged.
Waiting for the command mutex now also counts toward the completion budget.
On failure the control thread copies a small fault record; the separate status
thread prints its state and inference/dynamics/assembly/solver/total timings
as ``[deadline] ... action=DAMPING``. This works without enabling CSV logging
and keeps console I/O out of the control callback.

Verification commands
---------------------

From ``hcr_go2_deploy``::

  cmake -S . -B build/hardpact
  cmake --build build/hardpact --target go2_deploy hardpact_thread_test \
    hardpact_bridge_test hardpact_loop_test hardpact_mujoco_test -j2
  ctest --test-dir build/hardpact \
    -R 'hardpact(_liquid)?_(loop|bridge|thread)$' --output-on-failure

``hardpact_thread_test`` uses the production recurrent-thread bootstrap,
``RobotControl`` and publisher watchdog with mocked sensor/command transport.
It supplies 500 Hz upright LowState snapshots and joystick button packets,
exercises STAND -> CTRL -> STOP -> STAND -> CTRL over eight wall-clock seconds,
and requires both control intervals to remain active without deadline misses.
It creates no DDS channels and never actuates hardware.

The MuJoCo harness also supports ``--control-thread``: it loads on main, then
prepares and runs the entire rollout on a new owner thread. Main joins before
reading statistics, so controller and physics state have no concurrent access.
It remains unpaced mock transport; the recurrent-thread test separately checks
the actual SDK timer/callback path::

  export MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin
  ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml \
    20 0.8 1 0 --visual-startup --control-thread \
    --csv docs/validation/thread_forward_new
  ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml \
    30 0 1 0 --visual-startup --control-thread --random 20261204 --hold 3 \
    --csv docs/validation/thread_random_new

Restart the compiled controller to pick up the fix::

  ./build/hardpact/run_go2_deploy.sh --config params/hardpact_liquid_config.yaml

Continue using START, L1+R2, wait at least one second, then L1+A. Simulator
configuration and joystick mappings are unchanged by this fix. This corrects
the repeatable worker initialization failure; it does not guarantee worst-case
latency on a shared desktop or explain away the separate isolated 9.7 ms
same-thread spike retained in VISUAL_STARTUP.rst.

Validation results
------------------

The HardPACT executable and test targets rebuilt successfully. The separate
``HARDPACT=OFF`` DACT executable also rebuilt successfully; its controller
implementation and configured timing are unchanged.

All six targeted CTests passed: loop, bridge and recurrent-thread checks for
both Nov29 and liquid-finetuned bundles. Each recurrent-thread test completed
1,601 control callbacks over eight seconds, recorded 2,298 active-control
sensor samples, and had zero unexpected damping samples or deadline misses.
The second control entry produced 110 policy updates. Existing bridge tests
still passed the forced 6 ms completion rejection, stale-command rejection,
damping and CRC checks. The strict neural/core fixture suites were not rerun
for this runtime-only change; their previous results remain in VALIDATION.rst
and EXTENDED_VALIDATION.rst.

The finetuned MuJoCo tests used QP ON, ``--visual-startup`` and
``--control-thread`` on the flat scene. Both completed without falls, actuator
limit violations, MuJoCo warnings or deadline misses. All 10,000 QPs accepted
primary. Complete bridge timings, including the estimator, were:

.. list-table:: Complete update timing in microseconds
   :header-rows: 1

   * - Trial
     - p50
     - p95
     - p99
     - Maximum
   * - Forward 0.8 m/s, 20 s
     - 185.5
     - 1021.0
     - 1622.4
     - 2130.8
   * - Random seed 20261204, 30 s
     - 183.8
     - 945.0
     - 1548.7
     - 2367.8

Inference maxima were 1.813 and 1.849 ms respectively. Across all 77 non-timing
CSV columns, both new trajectories matched their previously recorded
same-thread counterparts exactly at the saved precision. The 1 kHz executed
torque CSVs were identical as well. Forward mean body vx remains 0.6616 m/s for
a 0.8 m/s command; peak executed joint torque is 18.28 Nm. Random-command
vx/vy/wz tracking RMS remains 0.1988 m/s, 0.1292 m/s and 0.1658 rad/s, with a
20.17 Nm peak executed torque. This confirms unchanged control behavior for
these trajectories, not universal tracking accuracy.

The previously reported random-run joint-envelope excursion of 0.04346 rad
also remains; thread initialization does not change that execution limitation.
No physical hardware, physical gamepad or complete GUI/DDS/controller session
was exercised by these new tests. All verification transport was mocked.

Changes in this correction are limited to the controller preparation hook,
``src/hardpact/controller.cpp``, ``src/HardwareBridge.hpp/.cpp``,
``tests/hardpact/thread_test.cpp``, the worker option in
``tests/hardpact/mujoco_test.cpp``, test registration in ``cmake/hardpact.cmake``
and documentation. The deployment repository remains on
``feat/go2-hardpact-cpp``; this correction adds no simulator code changes.
