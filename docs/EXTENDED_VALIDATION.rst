Extended flat-ground verification — 2026-12-03
==============================================

The liquid-finetuned model_24000 is compatible with the existing native
controller contract. The control law, inference/history cadence, estimator,
QP assembly/solver settings, gains and actuator bridge were not changed.
The loader now admits its separately pinned manifest, and
``params/hardpact_liquid_config.yaml`` explicitly selects it. The original
Nov29 policy remains the default.

The main suite completed **12 trials / 600 simulated seconds**, all on an
infinite flat plane, including 480 s of fine-tuned QP-on execution, 60 s of
fine-tuned QP-off comparison and 60 s of original-policy QP-on comparison.
There were **no falls, deadline misses, nonfinite states/torques, MuJoCo warnings
or actuator-limit violations**. This completion result is not a tracking or
joint-safety pass: slow translation and pure turning undertrack substantially,
and several fine-tuned trials exceed the physical joint-position envelope.

Checkpoint conformance
----------------------

* All 157 files listed in the new checksum manifest verify. Modified payload
  and unknown-manifest negative tests reject as intended.
* URDF, joint limits, portable.py, array-index schema, qp_settings.json and all
  archived mechanics/QP/control source are byte-identical to the old bundle.
* Loaded C++ TorchScript artifacts have identical ten public method schemas,
  dimensions, observation/action constants, default joints and force/wrench
  scaling/clipping buffers. No liquid TCN is needed or loaded for deployment.
* Fine-tuned batch-1 action, latent, explicit, GRF and both wrench outputs match
  their new fixtures exactly. Batch-8 action/latent/explicit pass; GRF and
  raw/clipped wrench fail the unchanged 2e-6 absolute/relative criterion.
  Maximum differences are 8.57115e-5 N for GRF and 4.17233e-5 N/Nm for wrench.
  The original policy's existing batch-8 decoder failure also persists.
* CTest is **6/8 passing**: both mechanics/QP suites, both controller-loop suites
  and both mock-bridge suites pass. The two neural tests fail only their batch-8
  decoder comparisons. A final neural recheck reproduces those failures.
* Primary/recovery/fallback fixtures, normalized matrices, objectives, warm/cold
  starts and contact transitions are covered by the native core tests. Recovery
  is exercised synthetically; it was never selected in these flat-ground runs.
* The fine-tuned hardware dry run completes 200 snapshots with no DDS channel
  or motion-switcher client. No physical robot was actuated.

Training metadata differs in its liquid-surrogate setup and five disabled
randomization/disturbance flags. These training settings are not substituted
into runtime physics or the unchanged numerical QP contract. The complete
comparison is in ``validation/extended_2026_12_03/bundle-comparison.txt``.
ZIP, manifest, policy and source-checkpoint SHA256 values are in HARDPACT.rst.

Test protocol
-------------

The only scene used for dynamic tests is
``hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml``. It includes the existing
Go2 robot XML and an infinite plane, with no ramps or stairs. The first smoke
attempt placed the include in the deployment tree and failed mesh resolution
before stepping; relocating the flat scene beside go2.xml fixed that harness
setup error. The corrected 4 s smoke run passed.

Physics is 1 ms; fresh-state controller/QP updates are 5 ms and neural updates
20 ms. One second of standing PD settles the robot before rollout reset. The
actual HardwareBridge and shared ActuatorBridge execute synchronously with
mock transport. The KF consumes IMU/joints/foot-force samples; root truth is
used only for diagnostics. Actual prior completed actuator torque supplies the
mock decoder input. Hardware's reconstructed-torque approximation is therefore
not fully validated by these tests.

Random trials start with 2 s standing, then sample each axis independently and
uniformly within vx +/-1 m/s, vy +/-0.5 m/s and body wz +/-1 rad/s. Commands hold
for 4 s. Every eighth segment is a stop. Seeds are 42, 104729 and 20261203,
providing 42 nonzero sampled vectors plus stop segments. A fourth trial uses
seed 42 with smaller ranges +/-0.6, +/-0.3, +/-0.6, adding 14 nonzero vectors.
The QP-off and original-policy comparisons use exactly the same per-timestamp
commands as fine-tuned seed 104729; CSV comparison confirms equality.

Tracking compares fresh truth and command in body coordinates at the same
sample, including body angular wz rather than Euler yaw derivative. All-sample
RMS includes startup and command transitions. Settled RMS excludes the first
2 s and the first second after each command change. A completed trial means
no abort condition; no arbitrary tracking threshold is used to hide errors.
Joint-envelope excursions are separately reported, not included in the
harness's duration/survival exit code.

Tracking results
----------------

.. list-table:: Body tracking RMS error; vx/vy in m/s, wz in rad/s
   :header-rows: 1

   * - Trial
     - Seconds
     - All vx / vy / wz
     - Settled vx / vy / wz
   * - Fine-tuned stand
     - 60
     - 0.0088/0.0020/0.0007
     - 0.0005/0.0000/0.0004
   * - Fine-tuned vx=0.8
     - 60
     - 0.1475/0.0419/0.0467
     - 0.1388/0.0419/0.0469
   * - Fine-tuned vx=0.3
     - 30
     - 0.2985/0.0027/0.0018
     - 0.3000/0.0001/0.0009
   * - Fine-tuned vx=-0.6
     - 30
     - 0.0683/0.0622/0.0487
     - 0.0498/0.0606/0.0487
   * - Fine-tuned vy=0.35
     - 30
     - 0.0134/0.3467/0.0036
     - 0.0006/0.3499/0.0002
   * - Fine-tuned wz=0.7
     - 30
     - 0.0264/0.0320/0.4124
     - 0.0231/0.0313/0.4187
   * - Random 42
     - 60
     - 0.1816/0.1118/0.1932
     - 0.0811/0.0823/0.1861
   * - Random 104729
     - 60
     - 0.1684/0.1152/0.1662
     - 0.0985/0.0953/0.1639
   * - Random 20261203
     - 60
     - 0.1766/0.1434/0.1510
     - 0.0995/0.1074/0.1396
   * - Random 42, smaller ranges
     - 60
     - 0.1199/0.0912/0.2287
     - 0.0955/0.0855/0.2419
   * - Random 104729, QP OFF
     - 60
     - 0.2230/0.1382/0.3855
     - 0.1516/0.1187/0.3904
   * - Original, random 104729
     - 60
     - 0.1670/0.1108/0.1305
     - 0.1013/0.0968/0.1248

.. list-table:: Constant-command steady-state means after 2 s
   :header-rows: 1

   * - Trial
     - Requested
     - Achieved along requested axis
   * - Fine-tuned vx=0.8
     - 0.8
     - 0.67231
   * - Fine-tuned vx=0.3
     - 0.3
     - 0.00004
   * - Fine-tuned vx=-0.6
     - -0.6
     - -0.58546
   * - Fine-tuned vy=0.35
     - 0.35
     - 0.00011
   * - Fine-tuned wz=0.7
     - 0.7
     - 0.30676

The slow forward and pure lateral tests essentially stop after their initial
transient. Pure turning achieves only about 0.307 rad/s for a 0.7 rad/s request.
Forward vx=0.8 achieves about 0.672 m/s with lateral drift. These are material
tracking failures despite successful duration/survival checks.

Across the three full-range fine-tuned random seeds, combined all-sample RMS
is 0.1756 / 0.1243 / 0.1710, and settled RMS is 0.0934 / 0.0955 / 0.1643.
The smaller-range trial has worse yaw RMS (0.2287), consistent with poor
low-motion behavior; this result is not excluded from the report.

For matched seed 104729, QP-on reduces RMS relative to QP-off from
0.2230 / 0.1382 / 0.3855 to 0.1684 / 0.1152 / 0.1662. However, the original
checkpoint achieves 0.1670 / 0.1108 / 0.1305 on the same command sequence.
The fine-tuned checkpoint is not uniformly better here; its yaw RMS is about
27% higher than the original on this single matched trial. This comparison
does not establish performance across a population of scenes or payloads.

.. image:: validation/extended_2026_12_03/tracking_comparison.png
   :alt: Command and measured body velocity for identical random commands

Executed torques
----------------

The following aggregates cover only the ten fine-tuned QP-on trials: 480,000
physics samples per joint. They use MuJoCo actuator_force after every completed
1 ms step, not measured-motor approximations, requested nominal torque, QP
candidate torque or selected command torque. All values are Nm.

.. list-table:: Actual executed actuator torque
   :header-rows: 1

   * - Joint
     - RMS
     - Peak absolute
     - Limit
     - Saturated samples
   * - FR_hip
     - 4.065
     - 13.475
     - 23.7
     - 0
   * - FR_thigh
     - 3.121
     - 17.859
     - 23.7
     - 0
   * - FR_calf
     - 5.606
     - 18.542
     - 45.43
     - 0
   * - FL_hip
     - 4.096
     - 15.385
     - 23.7
     - 0
   * - FL_thigh
     - 3.129
     - 16.779
     - 23.7
     - 0
   * - FL_calf
     - 5.193
     - 14.237
     - 45.43
     - 0
   * - RR_hip
     - 4.666
     - 13.216
     - 23.7
     - 0
   * - RR_thigh
     - 3.098
     - 14.028
     - 23.7
     - 0
   * - RR_calf
     - 4.625
     - 18.098
     - 45.43
     - 0
   * - RL_hip
     - 4.660
     - 16.152
     - 23.7
     - 0
   * - RL_thigh
     - 3.376
     - 15.364
     - 23.7
     - 0
   * - RL_calf
     - 3.873
     - 17.810
     - 45.43
     - 0

The global executed peak is 18.542 Nm (FR calf); requested nominal torque
reaches 26.302 Nm on RL calf and must not be confused with actual execution.
All 12 joints remain below their actuator bounds. Current-snapshot packet
PD+FF reconstructs the selected total within 1.73e-6 Nm. As fresh-state PD
changes during a held packet, actual torque differs from that snapshot's
selected total by up to 3.400 Nm within a control interval.

Correction caps activate in 19 joint-update events, all in seed 20261203:
RR hip 2, RR thigh 10, RL hip 5, RL calf 2. These are joint events, not necessarily
19 separate control timestamps. Post-solve clipping does not retain the original
candidate's joint/endpoint certificate. Recovery also softens joint limits.

.. image:: validation/extended_2026_12_03/executed_torques.png
   :alt: Per-joint executed RMS and peak torque against actuator limits

Joint-envelope violations and other failures
--------------------------------------------

No trial falls or exceeds actuator torque limits, but five fine-tuned QP-on
trials and the QP-off comparison exceed a configured joint-position envelope.
The original-policy comparison has no observed joint-envelope excursion.

.. list-table:: Maximum actual joint-position excursion beyond the configured envelope
   :header-rows: 1

   * - Trial
     - Radians
     - Degrees
   * - Fine-tuned wz=0.7
     - 0.003760
     - 0.215
   * - Random 42
     - 0.023481
     - 1.345
   * - Random 104729
     - 0.045156
     - 2.587
   * - Random 20261203
     - 0.067402
     - 3.862
   * - Random 42, smaller ranges
     - 0.006186
     - 0.354
   * - Random 104729, QP OFF
     - 0.000412
     - 0.024

A separate 60 s replay of seed 20261203 adds per-joint q/qd telemetry and
identifies the worst excursion: **RR calf at t=50.187 s**, q=-0.770358 rad,
above its -0.837760 rad upper bound by 0.067402 rad (3.862 degrees).
The entire 1 kHz executed-torque CSV matches the original trial byte for byte,
so this is a reproducible plant trajectory, not a timing-dependent retry.
The command is approximately (-0.9707, +0.1923, -0.9884).

At nearby samples the QP still accepts primary, with normalized residuals
0--1.49e-6, while the actual calf is outside its envelope. There is no recovery
selection. Thus acceptance of the nominal one-step candidate does not establish
realized plant joint bounds. The cause is not isolated here; contact/dynamics
mismatch, normalization tolerance and execution differences require further
investigation. Correction clipping is not assumed to explain every violation:
several affected trials never hit a correction cap.

The other known failing checks are the strict batch-8 neural decoder fixtures
for both checkpoints. No tolerance or solver setting was changed to obtain a
pass. Tracking/joint-envelope failures are retained alongside completed runs.

QP and timing
-------------

All 108,000 QP-enabled main-suite updates (96,000 fine-tuned, 12,000 original)
accept primary. None selects recovery or deterministic fallback. The 12,000
QP-off updates use stage 2 as the explicit disabled-QP placeholder, not failure.
The additional diagnostic replay accepts another 12,000 primary solutions.
Synthetic fixture tests remain the evidence for recovery/fallback behavior.

The table aggregates the ten fine-tuned QP-on trials. Sequential execution
avoids competing test processes. File output/statistics run outside the timed
bridge call. These are unpaced workstation compute measurements, not DDS
scheduling or onboard worst-case latency. Inference has 24,000 samples; every
other listed phase has 96,000. Recovery has no closed-loop timing samples.

.. list-table:: Compute latency in microseconds
   :header-rows: 1

   * - Phase
     - p50
     - p95
     - p99
     - Max
   * - Inference
     - 425.44
     - 644.31
     - 936.36
     - 1649.55
   * - Dynamics
     - 8.82
     - 12.69
     - 22.02
     - 87.10
   * - QP assembly
     - 32.84
     - 40.29
     - 57.05
     - 184.63
   * - Primary update/solve/certify
     - 76.46
     - 124.81
     - 149.45
     - 358.30
   * - Complete controller
     - 124.33
     - 654.75
     - 850.91
     - 2038.87
   * - Complete bridge + estimator
     - 162.81
     - 692.66
     - 892.55
     - 2131.70

No measured update exceeds 5 ms, and the independent deadline counter remains
zero. The bridge maximum is 2.132 ms. Inference/dynamics/solver ownership and
watchdog policies are unchanged. No physical-robot or live asynchronous DDS
verification was performed. Long hardware transport delays, real actuator
calibration, payload/liquid loads and thermal limits remain untested.

Reproduction and artifacts
--------------------------

From hcr_go2_deploy, after the dependencies in HARDPACT.rst are installed::

  ./scripts/prepare_hardpact.sh ../liquid_finetuned_24000_handoff.zip
  cmake -S . -B build/hardpact -DHARDPACT=ON -DCMAKE_BUILD_TYPE=Release \
    -DPACT_TORCH_ROOT=/home/hcr/libtorch -DCMAKE_PREFIX_PATH=/opt/openrobots
  cmake --build build/hardpact -j2
  ctest --test-dir build/hardpact --output-on-failure
  # Expected unresolved failures: hardpact_neural, hardpact_liquid_neural.
  ./build/hardpact/go2_deploy --config params/hardpact_liquid_config.yaml --dry-run 200
  ./scripts/run_hardpact_flat_verification.sh docs/validation/extended_2026_12_03_repeat

Exact main-suite invocations are also saved in
``validation/extended_2026_12_03/commands.sh``. The diagnostic replay command is::

  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml 60 0 1 0 \
    --random 20261203 --hold 4 \
    --csv docs/validation/extended_2026_12_03/joint_diagnostic_repeat

The report is repository documentation. Raw logs, control/1 kHz torque CSVs,
summary.json, aggregate.json, command schedules, plots and checksum comparison
remain under the Git-ignored ``docs/validation/extended_2026_12_03/`` directory.
The initial 12-trial CSVs precede the added q/qd columns; the diagnostic CSV and
subsequent harness runs include them. Independent offline CSV calculations
reproduce tracking RMS in all trials and per-joint torque RMS in the matched
seed-104729 run. Runtime control and random command generation are native C++;
Python was used only for offline artifact inspection, aggregation and plots.

Changes for this follow-up are the second checksum pin and bundle preparation,
ignored extraction/config, compatibility assertions and CTest registrations,
extended native MuJoCo telemetry/random-command harness, sequential suite script,
flat simulator scene and documentation. Both repositories retain branch
``feat/go2-hardpact-cpp``; existing work is preserved and changes are uncommitted.
