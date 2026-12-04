Nominal deadline fallback and relaxed timing, 2026-12-04
======================================================

The user explicitly requested nominal passthrough instead of damping for modest
completed-update overruns, and more tolerance of delayed sensor data. Both
shipped HardPACT YAMLs now select::

  command_deadline_ms: 10
  command_timeout_ms: 50
  lowstate_timeout_ms: 100
  hardpact_nominal_on_deadline: true

The reported 6.448 ms update is accepted without discarding its QP correction.
The reported 31.230 ms source sample is inside the new 100 ms source-age limit.
These are application-level timing changes; policy weights, 50/200 Hz nominal
cadence, 5 ms QP constraint horizon, objective weights and actuator limits are
unchanged. Tolerating delayed execution does not preserve an earlier candidate's
constraint certificate at the later physical state.

A completed CTRL update over 10 ms and no longer than 50 ms may select nominal
torque if its latest sensor and source sample are valid and the publisher has
not already latched a fault. The controller retains actor position targets,
velocity targets and gains, selects actuator-bounded nominal PD+FF total, then
reconstructs FF by subtracting physical PD once. It removes the QP correction
completely, without accumulating corrections or advancing/resetting neural
history. CTRL continues and the next update solves the QP normally.

The nominal action has no QP certificate. An update older than the command-age
limit, invalid inputs, stale source data or an already-triggered watchdog fault
still selects damping. If the solver never returns, the independent publisher
expires its prior command after 50 ms. Nominal fallback cannot renew an old
command indefinitely. Setting the flag false, or omitting it in a custom config,
retains damping on completed-update overruns. PACT/DACT use no new fallback.

``deadline_misses`` counts all completed overruns; ``nominal_fallbacks`` counts
those handled without leaving CTRL. A persistent ``[deadline]`` diagnostic says
``action=NOMINAL`` or ``action=DAMPING``. CSV ``deadline_nominal`` distinguishes
the executed nominal command from the separately retained QP candidate metrics.

Restart the controller after editing these settings. With the simulator reset::

  cd /home/hcr/Research/go2_pact_mujoco/hcr_go2_deploy
  cmake --build build/hardpact --target go2_deploy -j2
  ./build/hardpact/run_go2_deploy.sh --config params/hardpact_liquid_config.yaml

Use START, L1+R2, wait at least one second, then L1+A. No physical robot is
actuated by the mocked validation tests. Earlier reports of strict 5/15/30 ms
checks in CONTROL_THREAD.rst and WATCHDOG_RACE.rst describe the previous profile.

Validation results
------------------

The deployment executable and affected tests rebuilt successfully, as did the
separate ``HARDPACT=OFF`` DACT executable. Effective generated flags are
``-O3 -DNDEBUG -std=gnu++17`` for controller, dynamics/QP, bridge and executable.
The visual simulator is also compiled with ``-O3 -DNDEBUG``. These builds do
not enable LTO, ``-march=native`` or unsafe floating-point optimization.

All six targeted loop/bridge/recurrent-thread tests passed across both bundles.
The bridge tests exercise the reported 6.45 ms completion and 31.2299 ms source
age, bounded nominal torque reconstruction, unchanged position targets/gains,
valid CRC, continued CTRL and the next QP update. They also confirm that stale
sources, completions beyond the command-age limit, already-latched watchdog
faults and disabling nominal fallback still select damping. Both eight-second
SDK recurrent-thread tests completed both control-entry intervals without any
unexpected damping or deadline misses.

Two QP-on flat-ground MuJoCo trials used the finetuned policy, the visual startup
sequence and a separate prepared control owner. Every twentieth 5 ms update
had a synthetic start timestamp injected just beyond the 10 ms deadline. This
exercises the actual nominal-selection/packet/plant path; it does not add a
physical 11 ms delay or claim to reproduce asynchronous DDS scheduling stalls.

.. list-table:: Forced nominal fallback in closed-loop simulation
   :header-rows: 1

   * - Trial
     - Controlled duration
     - Injected/handled fallbacks
     - Minimum height
     - Maximum tilt
     - Peak executed torque, any joint
   * - Forward 0.8 m/s
     - 20 s
     - 200 / 200
     - 0.3170 m
     - 0.0872 rad
     - 18.32 Nm
   * - Random seed 20261204, 3 s holds
     - 30 s
     - 300 / 300
     - 0.3170 m
     - 0.1041 rad
     - 17.28 Nm

Both trials completed with no falls, unhandled stops, actuator-limit violations
or MuJoCo warnings. All 10,000 QP candidates accepted primary; 500 were replaced
by nominal commands at execution, also counted by the CSV flags. No measured
compute update exceeded 5 ms; the 200/300 deadline counts above are injected.
Forward complete-update p50/p95/p99/max were 283/1788/2246/3454 microseconds;
random-command times were 301/1863/2403/3129 microseconds.

Forward vx tracking RMS was 0.1639 m/s. Random-command vx/vy/wz tracking RMS
was 0.1987 m/s, 0.1254 m/s and 0.1766 rad/s. Torque reconstruction error stayed
below 1.1e-6 Nm. The random run still had a 0.04804 rad joint-envelope excursion;
nominal fallback and execution clipping do not retain a candidate certificate.

Logs and CSVs are under the ignored
``docs/validation/nominal_deadline_2026_12_04/`` directory. Reproduce from
``hcr_go2_deploy`` with::

  ctest --test-dir build/hardpact \
    -R 'hardpact(_liquid)?_(loop|bridge|thread)$' --output-on-failure
  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml \
    20 0.8 1 0 --visual-startup --control-thread --force-deadline-every 20

For the random case use ``30 0 1 0`` and append
``--random 20261204 --hold 3``. The injection flag exists only in the test
executable. There is no production fault-injection option or runtime Python.
