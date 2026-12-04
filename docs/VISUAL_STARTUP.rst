Go2 visual startup verification, 2026-12-04
==========================================

Both repositories remain on ``feat/go2-hardpact-cpp``. This change addresses
collapse before standing in the visual simulator. The finetuned policy, QP
settings, controller law and hardware stop behavior are unchanged. Generated
logs, CSV telemetry and the scene preview are under the already ignored
``docs/validation/visual_startup_2026_12_04/`` directory.

Cause and correction
--------------------

The visual simulator created zero joint angles rather than loading Go2's home
keyframe. The default calf angles were invalid for standing. Its actuator
fallback supplied damping, which cannot oppose static gravity. START also
initially publishes damping until the operator selects STAND. The older
headless harness bypassed both waiting periods by placing the robot in its
stand pose and actively settling it before policy entry.

A 10-second native reproduction using the real XML and actuator bridge reached
0.9281 rad (53.18 degrees) of tilt from the old zero-angle initialization.
Loading home alone still collapsed to 0.0770 m base height. Loading home and
holding its joint targets with bounded physical PD stayed at 0.2684 m with
0.0113 rad tilt. Accordingly, the GUI now loads home and holds those targets
until the first motion/posture packet. This is real joint actuation; the base
remains free and normal gravity, contacts and actuator limits apply.

The startup hold survives START's damping but never resumes after command
handoff unless explicitly reset. Native tests verify STOP, 100-ms stale-command
damping, and the case where a stand packet is immediately superseded by STOP.
Pausing now retains subscriptions and the handoff latch. GUI reset/keyframe
load invalidates cached commands once under the simulation mutex.

The flat scene uses the bundled robot XML with a blue checkerboard, skybox,
headlight, key/fill lights and a closer default camera. The plane's physical
properties are unchanged. Native MuJoCo 3.7/EGL rendered and visually inspected
``flat-scene.png``; it uses the actual XML and default free camera. Python was
used only to convert the native renderer's PPM to PNG, outside all control and
physics loops. The installed Python MuJoCo EGL renderer failed to import due
to an OpenGL.EGL.EGLDeviceEXT dependency mismatch; the native renderer works.

Validation
----------

Both ``unitree_mujoco`` and ``hardpact_mujoco_test`` built successfully.
The new ``go2_startup_test`` passed all checks without initializing DDS:

* 10 s disconnected plus 10 s START damping: minimum height 0.268052 m,
  maximum tilt 0.011281 rad (0.65 degrees).
* 1 s stand ramp plus 9 s hold: final height 0.316629 m,
  maximum tilt 0.031190 rad (1.79 degrees).
* STOP, stale packet, superseded-command handoff, explicit reset plus another
  10 s wait, and pure-torque takeover: passed; actuator limits respected.

All following controller trials used ``params/hardpact_liquid_config.yaml``,
flat ground, QP ON, the actual C++ HardPACTController/HardwareBridge with mock
transport, and ``--visual-startup`` before policy entry. The first standing
trial failed on its first policy update: 9.706 ms complete update, including
9.400 ms inference. The 5 ms watchdog rejected it before any controlled physics
step. That original failure is retained in ``stand.log``; no deadline was
loosened and no automatic policy re-entry was used. Walking and random trials
passed, and a separately recorded repeat of the standing trial also passed.
The cause of the isolated timing spike is not established; startup support
does not solve host scheduling or guarantee a 5 ms worst-case update.
Subsequent live-deployment logs showed a separate, repeatable worker-thread
inference problem; its diagnosis and correction are recorded in CONTROL_THREAD.rst.

.. list-table:: Completed trials after the startup waiting/ramp sequence
   :header-rows: 1

   * - Trial
     - Duration
     - Minimum height
     - Maximum tilt
     - Peak executed torque, any joint
     - Deadline misses
   * - Standing repeat
     - 20 s
     - 0.3170 m
     - 0.0508 rad
     - 11.03 Nm
     - 0
   * - Forward command 0.8 m/s
     - 20 s
     - 0.3170 m
     - 0.0867 rad
     - 18.28 Nm
     - 0
   * - Random seed 20261204, 3 s holds
     - 30 s
     - 0.3170 m
     - 0.1071 rad
     - 20.17 Nm
     - 0

The three completed trials had no falls, actuator-limit violations or MuJoCo
warnings; all 14,000 QPs accepted primary. Standing drift was +0.0242 m X and
-0.0158 m Y over 20 s. Forward mean body vx was 0.6616 m/s for a 0.8 m/s command;
vx/vy/wz tracking RMS was 0.1628 m/s, 0.0419 m/s and 0.0470 rad/s. Random commands
covered +/-1 m/s vx, +/-0.5 m/s vy and +/-1 rad/s yaw; tracking RMS was
0.1988 m/s, 0.1292 m/s and 0.1658 rad/s. These all-sample metrics include command
transients. Requested/selected/reconstructed torques are in the 200 Hz CSV;
executed actuator torques are in the 1 kHz ``.torque.csv``.

The random run still exhibited a 0.04346 rad joint-envelope excursion. As
documented in EXTENDED_VALIDATION.rst, completing a run and accepting primary
do not certify actual plant joint limits after execution/clipping and model
error. Maximum packet torque reconstruction error was 1.54e-6 Nm.

.. list-table:: Complete bridge compute time, microseconds (unpaced mock transport)
   :header-rows: 1

   * - Trial
     - p50
     - p95
     - p99
     - Maximum
   * - Standing repeat
     - 162.1
     - 890.6
     - 1419.9
     - 2193.9
   * - Forward
     - 178.9
     - 1031.1
     - 1564.5
     - 2696.1
   * - Random
     - 176.4
     - 964.2
     - 1437.9
     - 2296.9

The actual visual executable also loaded the scene and ran for a bounded
15-second smoke test on isolated loopback DDS domain 7 with joystick disabled.
No renderer/model/DDS initialization error was logged; timeout terminated the
test deliberately. This is not an end-to-end joystick/controller DDS test.
Physical gamepad input, interactive reset/pause button operation and physical
robot actuation were not tested. Hardware was never connected.

Rebuild and launch with visual simulation and joystick
-----------------------------------------------------

Simulator terminal::

  cd /home/hcr/Research/go2_pact_mujoco/hcr_unitree_mujoco
  cmake -S simulate -B simulate/build -DCMAKE_BUILD_TYPE=Release
  cmake --build simulate/build --target unitree_mujoco go2_startup_test -j2
  ./simulate/build/unitree_mujoco -i 1 -n lo -r go2 -s scene_flat.xml -j 1

Controller terminal (no hardware interface argument)::

  cd /home/hcr/Research/go2_pact_mujoco/hcr_go2_deploy
  cmake --build build/hardpact --target go2_deploy hardpact_mujoco_test -j2
  ./build/hardpact/run_go2_deploy.sh --config params/hardpact_liquid_config.yaml

Press START, L1+R2, wait at least one second, then L1+A. Joystick axes supply
velocity commands using the existing ``simulate/config.yaml`` gamepad mapping.
``enable_depth: 0`` remains as the user configured it. Stop with L1+B before
resetting the viewer; stand and enter control again to reset policy history.
Restart old simulator processes to load the new executable and scene.

Reproduce the native startup regression from the simulator repository::

  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./simulate/build/go2_startup_test unitree_robots/go2/scene_flat.xml

Reproduce a controller trial from the deployment repository::

  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml \
    30 0 1 0 --visual-startup --random 20261204 --hold 3 \
    --csv docs/validation/startup_random_new

Use ``20 0 1 0 --visual-startup`` for standing and
``20 0.8 1 0 --visual-startup`` for forward walking. The startup wait/ramp and
settling add 22 simulated seconds before the requested controlled duration.
