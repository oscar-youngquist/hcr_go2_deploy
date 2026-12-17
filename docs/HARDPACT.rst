Native Go2 HardPACT deployment
=============================

The Dec17 RSS-full model_17500 is the default in HardPACT-enabled executables,
including ``--hardpact``, via ``params/hardpact_rss_config.yaml``.
See RSS_17500.rst for its four-input physics
decoder, provenance, training randomization differences and smoke-test results.

The pinned Nov29 model_14000 and liquid-finetuned model_24000 remain explicit
choices via ``--config params/hardpact_config.yaml`` and
``--config params/hardpact_liquid_config.yaml`` respectively. Read VALIDATION.rst
and EXTENDED_VALIDATION.rst before
hardware deployment. ``--dry-run`` constructs neither DDS channels nor the
motion-switcher client. No physical robot was actuated during development.

Build and run
-------------

From ``hcr_go2_deploy`` on the validation workstation::

  ./scripts/prepare_hardpact.sh ../nov29_14000_handoff.zip
  ./scripts/prepare_hardpact.sh ../go2_rss_full_17500.zip
  cmake -S . -B build/hardpact -DHARDPACT=ON \
    -DCMAKE_BUILD_TYPE=Release -DPACT_TORCH_ROOT=/home/hcr/libtorch \
    -DCMAKE_PREFIX_PATH=/opt/openrobots
  cmake --build build/hardpact -j2
  ctest --test-dir build/hardpact --output-on-failure
  ./build/hardpact/go2_deploy --hardpact --dry-run 200

The dependency roots are machine-specific. LibTorch must use the same C++11 ABI
as Unitree SDK2, yaml-cpp and Pinocchio. The validated CPU build is LibTorch
2.8.0, Pinocchio 2.7.0, Eigen 3.4.0, MuJoCo 3.7.0, GCC 9.4.0 on x86_64.
ProxSuite **0.7.3** is header-only; the preparation script fetches its release
archive and verifies SHA256. No unpinned ProxSuite submodules are used. CMake
supplies only its generated version header. The numerical settings are in
``src/hardpact/solver.cpp``: double, primal-dual LDLT, eps_abs=eps_rel=1e-6,
40 outer and 40 inner iterations, updated Ruiz preconditioning. These are
ProxQP bounds, not a translation of cuPIQP's 20 IPM iterations. Iteration
bounds do not establish a worst-case wall-time guarantee.

Headless native simulation uses the actual HardPACTController, HardwareBridge
snapshot/command path and simulator ActuatorBridge, with an in-process mock
transport (no DDS). Simulator truth velocity is diagnostic only. The sensor
path uses IMU, joints and synthetic foot-force sensor readings. With MuJoCo
3.7, load its separately installed OBJ decoder::

  export MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin
  ./build/hardpact/hardpact_mujoco_test params/hardpact_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene.xml 3 0 1 0
  ./build/hardpact/hardpact_mujoco_test params/hardpact_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene.xml 5 0.8 1 0
  ./build/hardpact/hardpact_mujoco_test params/hardpact_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene.xml 5 0.8 0 0
  ./build/hardpact/hardpact_mujoco_test params/hardpact_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene.xml 5 0.8 1 20

Arguments after the scene are duration, body vx, QP enabled, lateral disturbance
in N. A push lasts 0.2 s starting 1 s after policy entry, bounded to 100 N by the
harness. Physics is 1 ms; the controller runs once per five physics steps.
The harness settles for 1 s with stand PD before policy entry. Adding
``--visual-startup`` first exercises the GUI's shared home-pose/reset helpers:
10 s without packets, 10 s with START-style damping, and a 1 s stand ramp.
Without that option the harness starts already positioned for standing and
does not validate the operator's startup waiting periods. ``--control-thread``
loads on main but prepares and runs the rollout on a separate worker, catching
thread-local runtime initialization differences. It stops on a
fall and returns failure on an unhandled deadline stop. Handled nominal
overruns are counted and logged separately; it does not hide watchdog damping.
Timing output includes inference, mechanics, assembly, primary, recovery,
controller and bridge p50/p95/p99/max. Bridge timing includes the estimator.

For interactive DDS simulation::

  cd ../hcr_unitree_mujoco
  cmake -S simulate -B simulate/build -DCMAKE_BUILD_TYPE=Release
  cmake --build simulate/build --target unitree_mujoco -j2
  ./simulate/build/unitree_mujoco -i 1 -n lo -r go2 -s scene_flat.xml -j 1
  # In another terminal, from hcr_go2_deploy:
  ./build/hardpact/run_go2_deploy.sh --config params/hardpact_liquid_config.yaml

The existing simulator joystick configuration applies. START enables command
publication; L1+R2 stands, L1+A enters control, L1+B stops into damping. Wait
at least one second after L1+R2 before entering control. The flat scene now
includes a blue checkerboard and lights. On initial load the simulator holds
the Go2 home pose through START's damping until the first posture/torque command.
After that handoff, STOP and stale packets always damp. To reset an episode,
stop control before resetting the viewer, then stand and enter control again.
See VISUAL_STARTUP.rst for details and remaining validation limitations. Sit/stand
wall durations remain the original 2 s/1 s despite the faster controller.
An explicit hardware interface selects DDS domain 0 and the existing motion
handoff; no interface selects loopback domain 1. Hardware execution is not
validated by the mock tests. The exact hardware-transport-free command is::

  ./build/hardpact/go2_deploy --hardpact --dry-run 200

Existing DACT configuration, act_inference API, defaults and action clipping
remain in PACTController. ``HARDPACT=OFF`` remains the default build. HardPACT
uses its own YAML, never PACTRLCfg defaults. ``--config PATH`` selects a config;
``controller: hardpact`` selects the new controller. Changing the bundle fails
closed unless one of the three pinned checksum manifests matches. Runtime Python
is absent. Select the fine-tuned policy without replacing the original bundle::

  ./scripts/prepare_hardpact.sh ../liquid_finetuned_24000_handoff.zip
  cmake --build build/hardpact -j2
  ./build/hardpact/go2_deploy --config params/hardpact_liquid_config.yaml --dry-run 200

The new export has byte-identical URDF, joint limits, portable helpers, QP
settings and archived mechanics/QP source. Its liquid TCN was a training load
surrogate; it is not a deployed controller input or runtime dependency. Both
bundles use the same native controller and full-substep execution. Always reset
rollout/solver state when changing checkpoints; these commands load at startup.

QP height reference
-------------------

Set ``hardpact_height_target: 0.38`` in the selected deployment YAML to choose
the QP's desired terrain-relative torso height in meters. It is read at startup;
restart the controller after editing it. Both shipped configs retain 0.38 m,
matching the verified export, and omitting the key uses the bundle default.
Values must be finite and positive. This explicit override changes the height
reference in both primary/recovery objectives; it does not change the learned
current-height estimate, neural inputs, stand joint targets, height gains or
other QP settings. It is a soft objective, so achieved height can differ from
the target. QP-off does not use this objective. The bundled JSON/checksums stay
unchanged; nondefault targets depart from the pinned reference configuration.

Longer flat-ground verification
-------------------------------

The native harness supports up to 600 seconds per trial, full body commands,
seeded random command holds and CSV telemetry. The dedicated flat scene reuses
the production Go2 XML with only an infinite plane; it has no obstacles::

  export MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin
  ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml 60 0 1 0 --random 42 --hold 4 \
    --range 1 0.5 1 --csv docs/validation/random_42
  ./scripts/run_hardpact_flat_verification.sh docs/validation/extended_2026_12_03

``--command vx vy wz`` selects a constant command; ``--random SEED`` samples
uniformly inside ``--range vx vy wz`` after two standing seconds. Every eighth
random segment is a stop. Commands are held for ``--hold`` seconds, default 3.
The native mt19937 integer mapping and logged command segments permit replay.
The suite runs sequentially, preserves failed trials and returns nonzero if
any trial fails. QP-off is an explicitly labeled comparison using identical
commands, with no controller retuning or automatic retries.

``PREFIX.csv`` records synchronized command/truth/estimate tracking and QP
diagnostics at 200 Hz, including requested, selected and reconstructed packet
torques. ``PREFIX.torque.csv`` records actual actuator torque every 1 ms; its
timestamp is the end of the completed physics step. Statistics distinguish
all-sample tracking from settled tracking (at least one second since a command
change, after the first two seconds). Body vx/vy and body angular wz are used,
not world velocity or Euler heading rate. Simulator truth is diagnostic only.
Torque RMS/peaks/saturation include all physics samples; inter-step PD can
change executed torque relative to the selected value at the command snapshot.
CSV formatting and file I/O are outside the measured controller/bridge update.
Timing is unpaced host compute time, not asynchronous DDS scheduling validation.

CSV timing and correction magnitude
-----------------------------------

D-pad left starts the hardware/visual-sim bridge CSV; D-pad right flushes and
closes it. Rows follow the control callbacks (nominally 200 Hz). ``inference_us``
includes observation/history, forward, physics decoders and action reconstruction
on the 50 Hz inference substeps; it is zero on held substeps. ``dynamics_us``,
``assembly_us``, ``primary_us`` and ``recovery_us`` measure those individual
phases. ``controller_us`` measures Calculate(), not the complete bridge callback
including KF, logging or publication. A skipped recovery has zero elapsed time.

There is no dedicated correction-magnitude CSV column. For CTRL rows, derive
the actual selected correction per joint in Nm from existing columns::

  nominal_bounded[j] = clamp(requested_total_torque[j], -limit[j], limit[j])
  correction[j] = selected_total_torque[j] - nominal_bounded[j]
  magnitude[j] = abs(correction[j])

The limits repeat [23.7, 23.7, 45.43] Nm per leg. Clamp the requested nominal
first: subtracting the raw request also includes actuator saturation, which is
not QP intervention. Corrections include execution caps (12/12/18 Nm per leg),
and are zero for nominal fallback/QP-off. They are selected command corrections,
not measured motor-torque differences or the uncapped solver candidate. Restrict
this calculation to CTRL rows; posture transitions are not QP execution.

Timing and state ownership
--------------------------

A single control thread owns policy history, neural predictions, Pinocchio data,
QP buffers and both solver instances. Once per four 5 ms substeps, the exported
``observation``, ``append_history``, ``forward``, ``physics`` and
``action_commands`` methods produce new held references. History is zeroed on
reset, oldest first, includes the current RAW observation, and advances once
per policy update. Only the current observation is clipped. Previous issued
clipped actor action is separate from reconstructed FF. The fixed 20 ms cadence
assumes 5 ms callbacks. The relaxed completion/freshness profile below permits
jitter; late callbacks can delay this cadence. No extra neural history updates
are inserted to compensate for a slow callback.

Policy loading/initial priming on main is followed by ``prepareControlThread``
on the actual recurrent worker. LibTorch's OpenMP/MKL settings are thread-local:
``at::set_num_threads(1)`` on main alone does not configure that worker. Explicit
``at::init_num_threads()`` and neural warmup run before timed control starts.
A promise prevents the command publisher from starting until preparation has
completed; preparation failure propagates before publication. No live first
update is exempt from the deadline, and warmup does not advance policy history.
The generic controller hook defaults to a no-op for PACT/DACT. See
CONTROL_THREAD.rst for the reproduced failure and regression results.

At every substep the fresh orientation/joints/gyro and held neural linear
velocity rebuild full floating-base mechanics, PD, normalized QP and FF. Nominal q targets and FF
actor actions are held; corrections never accumulate. All solver buffers have
fixed capacity allocated in constructors, and dynamics data are reused. LibTorch
still allocates tensors internally; this is not a certified malloc-free or
hard-real-time control system. Do not equate the measured timing percentiles
with worst-case schedulability on the Go2 computer.

The DDS state callback copies only LowState under a short mutex. The control
thread copies one timestamped state and owns robot_interface. Publication takes
a short command mutex, independent of inference/dynamics/solver work. Each
command stores production and source-state timestamps. The writer independently
checks sensor age and command age. Both shipped HardPACT YAMLs now allow 10 ms
completion time, 50 ms command age and 100 ms sensor/source age, as requested
for the desktop simulation. The control period and QP constraint horizon remain
5 ms; tolerating a late result does not extend its original numerical horizon.

``hardpact_nominal_on_deadline: true`` selects bounded nominal policy torque
when a CTRL update completes after 10 ms but within 50 ms, its sensor/source
samples are still valid, and no publisher watchdog fault is already latched.
It preserves the nominal position targets and physical gains and reconstructs
FF = bounded_nominal_total - current_PD. No QP correction is retained or
accumulated, policy history is not reset, and the state stays CTRL. The next
update attempts the QP normally. This nominal action has no QP feasibility
certificate. Set the flag to false (or omit it) to damp on completion overruns.
The flags/limits are read at startup. See NOMINAL_DEADLINE.rst for tests.

Stale/invalid inputs, already-latched watchdog faults, or completion beyond
the command-age bound still damp. A stalled solver cannot keep an old command
alive merely because sensor packets continue arriving.
The publisher keeps valid Unitree PD packet fields and recomputes CRC for damping.
Resume requires a new state-machine command. A callback process freeze or an
OS scheduling stall of the publisher itself still needs the robot's own watchdog.
These checks prevent stale commands from remaining active after computation or
communication stops. Damping slows joints but does not support body weight or
recover balance. ``watchdog=ok`` reports current freshness; a preceding soft
deadline miss remains visible in ``deadline_misses``. Handled cases increment
``nominal_fallbacks`` and mark ``deadline_nominal`` in CSV diagnostics. QP
candidate metrics are retained separately from the selected nominal torque.
On a deadline miss,
the status thread prints the latest ``[deadline]`` record with the originating
state, complete elapsed time, inference, dynamics, assembly, solver times and
the selected ``action=NOMINAL`` or ``action=DAMPING``.
Console I/O stays outside the control callback. Time waiting for the command
mutex is included when checking the deadline.
Freshness stops also leave a persistent ``[watchdog]`` record with a trip count,
failed sensor/source/command checks and their ages. Thus ``watchdog=ok`` in a
later status line does not hide an earlier stop. The publisher reads the latest
sensor timestamp before sampling its steady clock; sampling in the opposite
order could falsely classify an intervening DDS arrival as a future timestamp.
The command/source timestamps remain protected by the command mutex throughout.
See WATCHDOG_RACE.rst for the deterministic race regression and the remaining
measured scheduling limitation.

MuJoCo DDS callbacks cache packets only. The physics thread computes PD+FF from
fresh q/qd before **each** mj_step, clamps ctrl to scene actuator ranges and
publishes sensor snapshots afterward. Expired packets (100 ms) damp. Model
reload destroys the subscriber before its cache and replaces the bridge before
new steps; no DDS callback reads a freed mjData. Root truth sensors are not
injected into hardware estimation or neural contact/height.

Frames, gains and the hardware approximation
-------------------------------------------

Joints/feet are FR, FL, RR, RL; each leg is hip, thigh, calf. Pinocchio's URDF
ordering is mapped explicitly. LowState quaternion is body-to-world WXYZ;
Pinocchio q uses world XYZ, XYZW, then 12 joints. v uses BODY linear velocity,
BODY angular velocity, then canonical joint velocities. Jacobians are
LOCAL_WORLD_ALIGNED at each foot/base origin, linear first. Foot acceleration
bias uses spatial acceleration at zero generalized acceleration, deliberately
matching the archived BARD adapter. The world/body transport term is added only
where specified in the height objective. No armature or randomized mechanics
are added to the nominal URDF.

The explicit network retains its learned contact probabilities, terrain-relative
height and held velocity for height damping. Contact >= .5 determines stance.
Held GRF forces and both wrench force/moment vectors rotate by **fresh yaw**
every substep. Moments already refer to the base origin and are not shifted
again. Dynamics and planar tracking use the neural BODY linear velocity
(``explicit[:3]``, m/s with the pinned unit velocity scale), held at 50 Hz.
Height damping uses that same velocity rotated by the fresh full orientation.
Angular velocity and joint rates still come from the current sensor snapshot.
The optional KF is diagnostic only; ``torso_*_est`` CSV fields refer to the KF,
not the neural estimate. Disabling ``use_kalman_filter`` does not change control.
Earlier validation reports used KF velocity for dynamics/planar tracking and
must not be read as validation of this updated velocity source.

The 2026-12-04 neural-velocity change rebuilt the deployment and test targets.
All six original/finetuned loop, bridge and recurrent-thread tests passed,
including model-output velocity parity, 50 Hz body-frame hold, QP independence
from changed/nonfinite KF diagnostics, and startup with the KF disabled.
Finetuned QP-on flat-ground trials completed 20 s at vx=0.8 m/s and 30 s of
random commands (seed 20261204, 3 s holds), using visual startup and the prepared
control thread. All 10,000 candidates accepted primary; no falls, deadline
misses or actuator-limit violations occurred. Forward vx RMS tracking error
was 0.1811 m/s; random vx/vy/wz RMS errors were 0.2317/0.1236 m/s / 0.1663 rad/s.
The random trial still had a 0.05743 rad joint-envelope excursion. Complete
bridge p50/p95/p99/max were 344/1466/1774/2181 microseconds forward and
352/1511/1811/3063 microseconds random. Logs/CSVs are in the ignored
``docs/validation/neural_velocity_2026_12_04/`` directory. These were mocked
transport simulations on x86, not physical-robot or Jetson timing validation.

The existing KF's rotation direction was reversed. HardPACT enables corrected
body-to-world acceleration/kinematics and world-to-body velocity; DACT keeps its
legacy frame path. The internal leg equations negate thigh/calf angles and
velocities together; the canonical Jacobian matches Pinocchio and finite
differences. HardPACT updates its integration timestep from coherent arrival
timestamps, skips duplicate snapshots and bounds it to [0.5,20] ms. Its foot
force trust is an estimator input, not the QP stance classifier. The filter's
flat-foot model and foot-force calibration remain hardware validation gaps.

Training decoders consume the total torque at the **last completed physics
substep**. Hardware cannot observe this exact training quantity. The bridge
reconstructs the preceding published packet's current physical PD+FF at the
latest joint snapshot, applies the nominal actuator bounds, and timestamps it
separately from measured motor ``tau_est``. Latency, saturation dynamics, actuator
calibration and torque estimation make this an approximation. The headless
harness can supply the actual preceding MuJoCo actuator torque to the same
controller, explicitly through its simulation-only mock input. It never
substitutes measured tau_est, the current nominal action or an interval average.

The wire uses physical kp/kd and physical FF in Nm. Default HardPACT gains are
30 Nm/rad and .75 Nm/(rad/s), and motor/branch factors are one. If calibrating
nonunit gains, convert effective kp/kd and FF into these wire units once, before
the boundary. The QP endpoint rows must use those same effective gains. Native
``reconstructFF`` is tested with nonunit multipliers and explicitly rejects zero
FF availability; it never silently allocates torque into q targets. There is no
extra position or FF clipping. The only action clip is the export's +/-50.

QP and execution
----------------

Primary has x=[tau12, force12], 24 variables and 92 canonical inequalities.
Recovery adds 12 nonnegative acceleration-envelope slacks: 36 variables and 104
rows. Both ProxQP instances currently solve the complete canonical inequalities;
there is no native-bound repacking or duplicated bound penalty. Eliminated
acceleration uses LDLT solves, never M inverse. Every state updates Q/p/G/h and
recomputes solver preconditioning. Canonical row normalization and D scaling
come directly from the handoff. Constraints use .005 s, velocity objectives
.020 s. No independent acceleration limits or torque-rate constraints are added.

Warm starts belong separately to primary and recovery. Only accepted finite
results seed the next solve. Contacts changing or reset clears both. Primal and
dual guesses are transformed for changed D and row normalization; the solver
refactorizes changed matrices. The explicit recovery is the only relaxation;
ProxQP closest-primal-feasible solving is disabled.

Acceptance requires a finite original candidate, actuator projection, exact
physical swing-force masking, then <= .001 violation of all normalized rows.
Solver status alone does not decide acceptance. The duality-gap diagnostic is
reported, not required as in PPO. Invalid mechanics or an empty hard joint
envelope skip primary; invalid mechanics also reject recovery. Fallback sanitizes
nonfinite nominal torque to zero and clamps actuator bounds, with zero diagnostic
forces. It has no contact/joint certificate.

**Recovery softens joint limits.** It does not certify the hard joint envelope;
actuator, endpoint-PD-torque and friction constraints stay hard. Accepted primary
and recovery candidates execute at strength one on all four substeps, with
12/12/18 Nm per-leg correction caps around the CURRENT bounded nominal torque.
Fallback is unblended. FF is selected total minus current physical PD, preserving
nominal q targets. **Post-solve correction clipping does not retain the original
candidate's joint/endpoint certificate.** Sampled constraints also provide no
continuous-time feasibility guarantee.

Provenance
----------

Deployment base commit: 8cb3ea8c59c9a925cb6648bf168667d1c7f4c812.
Simulator base commit: 5152e3432b28e6a97a762d1cab1f2a9af754394f.
Inspected training tree: f8ff67532eb77adb733d89d20b741ca527ac37b3,
branch rescaled_qp_exps; it is unchanged.

The immutable contract is the ZIP SHA256
``32fc5cdba5b5b34d4543cb090f1a16fe3dce35840ad7ba72e96d87e5260ca642``.
Its SHA256.json itself is pinned to
``9d0d0950bf16650dd3a987e5bd7e6350527747b41c391f665cdc11be6bd41ce5``;
every listed file is verified at startup. The checkpoint hash is
``54d2ae78c344d71b04c15fb57c44ae7819a68aaee5f3fbd71cd48a2bf0fe5025``.
The ProxSuite archive hash is
``e634babff534c8812c6dbc6b022b1d01f9a2a4a9a73cf87a6dc299a4de996904``.

The additional liquid-finetuned archive SHA256 is
``e1d842e273724a534c694e69e9e0a50a5c7a2ff2a3ca250cfa867e5273b4a318``;
its manifest is
``a24042ed725447833110af2523b9f141e3747e59fc89631f1fe72f35e56c7e63``.
The exported policy SHA256 is
``1a9390991a3050dce0cda2b0328e548180c8831d278a79610f382d6e1c1a5353``;
the source training checkpoint SHA256 is
``b43b581fc1e924723dce2ff79fa55f29c80d4d1ed1d3b84f76772c06c66784cf``.

Equations and semantics are ported from the archive's README.rst,
reference_source/rsl_rl/algorithms/hard_pact_qp.py and control helpers,
reference_source/legged_gym/dynamics/bard_go2_dynamics.py and Pinocchio adapter,
portable.py, qp_settings.json and joint_limits.json. Newer training settings
are not read. The extracted bundle and dependencies are build artifacts, excluded
from Git; preparation is checksum-locked and reproducible.

Upstream solver release and API sources:
https://github.com/Simple-Robotics/proxsuite/releases/tag/v0.7.3 and the
checksum-pinned include/proxsuite/proxqp/dense/wrapper.hpp.
