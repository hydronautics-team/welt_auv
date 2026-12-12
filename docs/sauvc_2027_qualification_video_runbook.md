# SAUVC 2027 qualification-video runbook

## Rulebook basis

This procedure targets **The Singapore AUV Challenge 2027 Rulebook**, version
**2027.4.1**, last updated **23 November 2026**. Section 6, *Video Submission*,
requires a 40–45 second video, at least 20 seconds of underwater untethered
swimming, an autonomous dive, straight swim, clockwise 180-degree turn and
return swim, followed by a person operating the kill switch underwater and
all thrusters stopping immediately. Section 10.3, *Safety*, requires the same
bright, diver-accessible kill switch to turn off the vehicle and propulsion.

Official source: <https://sauvc.org/rulebook/>

## Verified control contract

The deployed `welt_rov` automatic controller consumes `/control/data` only in
mode `2`. `linear.x/y` are relative body-frame offsets in metres, `linear.z`
is a relative positive-down depth offset in metres, and angular fields are
absolute ENU attitude targets in degrees. Loop flags `63` close all six axes.
This mission therefore never sends legacy percentage-thrust values.

Clockwise is negative yaw in REP-103 ENU. The half-turn is split into six
negative 30-degree targets, preventing the controller from selecting the
opposite shortest path at an ambiguous single 180-degree target.

## Files and defaults

The `qualification_video` FSM scenario runs:

`PRECHECK → DIVE → SETTLE → FORWARD → TURN_CLOCKWISE → RETURN → HOLD → SUCCESS`

Defaults are in
`src/sauvc/src/sauvc_missions/configs/missions/qualification_video.yaml`.
The launcher is dry-run by default, records a local rosbag, waits 15 seconds,
and then triggers the scenario without another shore command.
The two straight legs have seven-second minimum durations and the turn has a
four-second minimum, so the dive/settle/manoeuvre section cannot finish in less
than 20 seconds even if the position emulator or vehicle reaches targets early.

## Mandatory pool checklist

- [ ] Same physical vehicle and kill switch intended for the competition.
- [ ] No tether or signalling cable attached for the recorded pass.
- [ ] Thruster guards fitted; pool clear; safety observer and recovery person ready.
- [ ] Physical kill switch reachable, brightly marked and dry-tested.
- [ ] Leak check completed; enclosures and penetrators inspected.
- [ ] Battery charged and secured; maximum voltage at most 24 VDC.
- [ ] Pressure, IMU, DVL and `/core/state/odometry` fresh and plausible.
- [ ] Confirm positive depth is down and displayed depth is near zero at surface.
- [ ] Confirm a negative 30-degree target physically turns clockwise with thrusters guarded.
- [ ] Dry-run and restrained in-water run completed before untethered operation.
- [ ] Recovery route and explicit verbal abort procedure agreed.

## Dry-run (always first)

The dry run publishes only to `/control/data_test`, `/control/mode_test` and
`/control/loop_flags_test`. A small state emulator completes the sequence.

```bash
cd ~/welt_auv
./docker/run-qualification-video.sh --dry-run --build
docker compose -f docker/docker-compose.yml logs -f qualification-video
```

Inspect outputs in another shell:

```bash
export ROS_DOMAIN_ID=1
ros2 topic echo /qualification_video/state
ros2 topic echo /control/data_test
```

Expected terminal sequence includes all eight states in the order above. Bags
are written under `bags/qualification-video/` on the host.

## Restrained in-water test

Keep the physical kill switch installed and use a recoverable safety restraint
only for this test (not for the submitted untethered video). Verify depth,
clockwise sign, maximum excursion and every timeout. Pull the kill switch while
the control loops are active and verify all ten thrusters stop immediately.

## Autonomous real run

Start `welt_rov` locally on the onboard computer and confirm:

```bash
export ROS_DOMAIN_ID=1
ros2 topic hz /core/state/odometry
ros2 topic hz /core/sensors/imu
ros2 node list | grep stingray_core_control_node
```

Then, on the onboard computer, explicitly arm this launcher:

```bash
cd ~/welt_auv
SAUVC_VIDEO_REAL_CONTROL=YES \
  SAUVC_VIDEO_START_DELAY=20 \
  ./docker/run-qualification-video.sh --real
```

The mission starts locally after 20 seconds. Disconnect all tether/signalling
cables before the delay expires. Wi-Fi may be used for passive observation
only; do not send movement or FSM commands after launch.

## Abort and recovery

Stale IMU/odometry, excessive depth, a stage timeout, overall timeout, control
subscriber loss or an exception causes `ABORT`. The mission and independent
watchdog publish a zero Twist, loop flags `0`, and mode `0`. The reason is on
`/qualification_video/result` and in the rosbag.

IMU and odometry subscriptions use ROS sensor-data QoS (`best_effort`) to
match the onboard sensor publishers. A `RELIABILITY` incompatibility warning
means an old qualification-video image is running and must be rebuilt.

Software stop is not a replacement for the physical kill switch. If motion is
unexpected, operate the physical switch first and recover the vehicle. Only
after it is safe, stop the container:

```bash
docker compose -f docker/docker-compose.yml \
  --profile qualification-video stop qualification-video
```

## Video plan

- 0–5 s: wide shot showing the complete untethered vehicle.
- 5–30 s: continuous dive, straight leg, clockwise half-turn and return leg.
- 30–40 s: diver/person visibly operates the underwater physical kill switch;
  frame the vehicle so immediate thruster stop is visible.
- 40–44 s: wide shot of the stopped vehicle.

Keep every mandatory event before 45 seconds. Avoid an intro. Prefer a single
continuous wide take or edits that cannot be mistaken for substituting a
different vehicle or switch.

## Recorded topics

Each launch records odometry, IMU, DVL odometry, depth, command/mode/flags,
mission state, heartbeat and result. Camera video is deliberately excluded to
avoid storage and CPU pressure; use an independent camera for evidence.

## Known residual risks

The physical clockwise sign must still be confirmed on the actual vehicle.
The repository contains no software-visible proof of physical kill-switch
state, so only an electrical/physical test can validate it. The current
`welt_rov` thruster driver also has no command-age watchdog: it forwards a new
`/thruster/cmd` packet only when one arrives. Consequently, a complete process,
ROS or onboard power failure is not proven to produce a software zero command.
Do **not** perform the untethered run until the motor-controller timeout and
the physical kill switch have both been tested to stop every thruster. No
real-water test is claimed by this change.
