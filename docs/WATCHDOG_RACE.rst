Freshness watchdog race, 2026-12-04
=================================

The reported log returns from STAND/control entry to DAMPING with zero deadline
misses and no exception message. This excludes the completed-update deadline
as the recorded cause. A transient freshness stop can disappear from the
one-second status indicator while the state machine remains in damping.

The height setting is still 0.38 m, identical to both pinned exports. The YAML
addition does not change the default objective or learned current-height input.

Identified defect and fix
------------------------

The publisher previously sampled its monotonic clock, then loaded the latest
DDS sensor-arrival timestamp inside the guard. A callback arriving between
those operations stored a timestamp later than the captured clock value. The
strict future-timestamp check then rejected valid data and latched damping.
This is a concrete race consistent with the supplied log; the old log did not
retain enough information to establish which freshness check actually fired.

``GuardLatestCommand`` now loads the sensor timestamp before sampling the clock.
The command mutex stabilizes the command's production/source timestamps during
both operations. Arrivals after the sensor load are considered on the next
publication. Genuine future timestamps, stale sensors, stale source samples and
stale commands still fail. None of the 5/15/30 ms limits was increased.

Freshness faults now leave a persistent ``[watchdog]`` record containing a trip
count, failed sensor/source/command checks and their ages. The status thread
prints the record even if current freshness has already recovered. The control
and publisher callbacks perform no additional console I/O.

Validation
----------

Logs are retained under the ignored ``docs/validation/watchdog_race_2026_12_04``.
The native regression deterministically inserts a sensor arrival after an
early clock sample. It confirms that the old ordering rejects the valid arrival
and the production guard accepts it without latching a fault. Both checkpoints
pass this check and the existing stale-command, forced-late-result, damping and
CRC checks. The forced stale-command case emits the new watchdog diagnostic.
Both height-parameter/loop tests also pass.

Five of six targeted CTests passed. The original-checkpoint recurrent-thread
test completed both control entries with zero unexpected damping. The finetuned
recurrent-thread test recorded one genuine 5.283 ms completed update, including
4.033 ms inference, and correctly stopped. This is retained as a failed test;
it was not retried or converted to a pass. The timestamp race fix does not
establish a worst-case scheduling guarantee on this host.

A separate finetuned, QP-on flat-ground trial completed 20 seconds of walking
after the visual startup sequence, with policy loading on main and execution
on a prepared worker. There were zero deadline misses, falls or actuator-limit
violations, and all 4,000 QPs accepted primary. Complete update p50/p95/p99/max
were 167.1/889.9/1407.2/2633.1 microseconds. All 77 non-timing CSV columns matched
the pre-height-parameter reference at saved precision, and the executed-torque
CSV was byte-identical. The default height change therefore did not alter this
trajectory. Physical hardware and the user's full joystick/GUI/DDS session were
not exercised; verification used mocked transport.

Reproduce from the deployment repository::

  cmake --build build/hardpact --target go2_deploy hardpact_bridge_test \
    hardpact_thread_test hardpact_mujoco_test -j2
  ctest --test-dir build/hardpact \
    -R 'hardpact(_liquid)?_(loop|bridge|thread)$' --output-on-failure
  MUJOCO_PLUGIN_DIR=/usr/local/bin/mujoco_plugin \
    ./build/hardpact/hardpact_mujoco_test params/hardpact_liquid_config.yaml \
    ../hcr_unitree_mujoco/unitree_robots/go2/scene_flat.xml \
    20 0.8 1 0 --visual-startup --control-thread

Stop the old controller, reset the simulator, then launch the rebuilt controller
with the same YAML. Press START, L1+R2, wait at least one second, then L1+A. If it
stops again, retain the new ``[watchdog]`` or ``[deadline]`` record; a later
``watchdog=ok`` status alone does not identify the earlier stop.
