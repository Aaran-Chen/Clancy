# Motion speed throttle

## Stream flight: faster, steadier routes (2026-12-04, opt-in: it tripped the arm twice)

Aaran: "the actual motions are too slow and wobbly". What the arm really did, from
`back end/AnalyzeRouteMotion.py` over route_timing.jsonl of 2026-12-03 and 04 (260
completed routes, all at 100%):

| Measure | Value |
| --- | --- |
| lead joint's mean speed | median 155 steps/s, 12.4% of its ceiling (1050-1750) |
| lead joint's mean / peak command | 193 / 403 steps/s |
| time in the last stage (the end's settle) | median 0.94 s, 23% of all run time |
| lead command jumping back up 30%+ (a new stage) | 0.8 per second |
| measured over commanded speed (100+ steps/s) | median 0.94, 5th percentile 0, 95th 1.54 |
| speed reversals while moving (wobble) | 0.5 per second, 860 in all |
| control frames | median 31 ms, 99th percentile 47 ms, 38 over 60 ms |

The servos are asked for a quarter or less of what they can do. The pace is set by the
host's braking model (0.18 s latency, 1000 steps/s^2, 20% overshoot): at each waypoint a
joint must be able to stop inside the waypoint reach, which allows 98 steps/s with 28
steps of room, 139 with 44, 208 with 76, 316 with 140. So the command saws up at every
stage start and down toward every waypoint (the wobble you see), and the route end
creeps in at 3 steps/s per step left. The velocity loop itself lurches (1.5x its command
and stalls), which is why the model has to be this cautious in velocity mode.

Stream flight (`bridge_server.py` RouteFlights, set_motion_tuning) keeps the arm joints in
position mode during a route. Each joint's Goal_Position is the farthest point of its
checked room on the current stage (RouteStreamGoal: its waypoint, plus the waypoint
reach where it carries on), its Goal_Speed the synchronized speed. The servo's own
profile (Acceleration register) brakes it onto that goal inside the servo, so the host's
latency no longer enters where it stops, and the speed bound becomes the stream's own
(2500 steps/s^2, 0.07 s, no overshoot factor: 238 steps/s at 28 steps of room, 680 at
140). The stage structure, the fly-by rule, the route monitor, protection, every stop and
the CAD certification are unchanged; a goal is never outside the stage's checked box.
Velocity flight stays for the gripper, contact advances, calibration routes, and any
joint's stage across the encoder's 0/4095 wrap (the shoulder lift between its raised and
reaching poses: a position goal there would go the long way round). At the route end a
streamed joint at rest for 0.15 s within 16 steps (the allowance) has arrived, and counts
as settled where its load holds it (no velocity hold re-arms chasing it: on the arm the
elbow rested 15 steps short and that chase took 1 s of a 1.6 s move).

On the servo model (MeasureRouteSpeed.py, 17 recorded requests, nominal model), mean run
time at 100%: velocity 2.42 s, stream 1.35 s (Acceleration 51) or 1.50 s (30); at 18%:
3.22 s and 2.26 s. Every harsh model (late, sticky, fast, late+fast) still completes
every case inside its route. TestStreamFlight.py checks this, that every streamed goal
lies inside its stage's checked box, that no Goal_Speed 0 (the fastest profile) reaches
a position-mode joint away from its goal, that the defaults fly velocity, and the
RAM-only servo tuning.

Servo tuning (set_servo_tuning, local only): P, D, I, the velocity loop's P and I, dead
zones and the startup force, written only while the servo's Lock reads 1 so nothing is
saved to EEPROM; the values before are kept in memory and in
captures/servo_tuning_backup_<arm>.json, and `{"restore": true}` writes them back. The
arm's factory values (a wrist flex register dump, 2026-12-04): P 32, D 32, I 0, dead
zones 1/1, startup force 16, velocity P 10 and I 200.

The arm test is `back end/MotionTuningTest.py` (the right arm only, through the running
bridge, every move certified): seven moves from Home and back under each candidate
(velocity, stream at Acceleration 51 and 30, stream with D 48, with P 24 D 48, with I 1
on the lift and elbow, velocity with D 48), each twice, measuring time, overshoot,
settling, reversals, final error and temperature; it stops and restores everything on a
fault, a trip, 55 C, a swing over 12 steps after a move, or a person in the depth view.
The moves start from a test pose above the desk (Home rests in the basket).

Arm result (2026-12-04, right arm, 32 legs per candidate, `back end/TestArtifacts/
MotionTuning/20261204_100457`):

| Candidate | Mean leg | Total | Worst overshoot | Reversals | Hottest |
| --- | --- | --- | --- | --- | --- |
| velocity (the old default) | 1.169 s | 37.4 s | 4 steps | 4 | 34 C |
| stream, Acceleration 51 | 0.842 s | 27.0 s | 3 | 2 | 39 C |
| stream, Acceleration 30 | 0.851 s | 27.2 s | 4 | 2 | 46 C |
| stream 51, D 48 (lift, elbow, wrist flex) | 0.828 s | 26.5 s | 2 | 0 | 34 C |

Stream at Acceleration 51 was made the default (28% shorter moves, less overshoot and
wobble), then taken back the same day: it tripped protection twice ("Motion settling timed
out: elbow flex error 21 raw steps" during the P 24 D 48 candidate, then "elbow flex error
27 raw steps" at the factory P 32 D 32 on the first move of a confirmation pass). A loaded
elbow rests on its position hold, and more than the 16-step settle band off its target
nothing pushes it in (velocity flight's hold re-arms do), so the route waits out its settle
time and protection coasts the arm. The 32-leg test never rested that far off; some poses
do. So P 24 was not the cause either. Now a streamed joint that comes to rest at the
route end outside the band, though its profile speed would have moved it at least 8 steps
in that time (StreamStallSteps), finishes the route in velocity flight, whose hold chase
brings it in (a stream_fallback record); TestStreamFlight flies a lift its load holds 27
steps off and fails ("Motion settling timed out: shoulder lift error 27 raw steps") without
it. Stream stays opt-in (set_motion_tuning `{"flight": "stream"}`) until an arm test
confirms it. D 48 was steadier still but is a RAM register per connect, so
it is not a default either; the I 1 and velocity D 48 candidates were not run.

```powershell
& (Get-Content ".backend-python.txt") "back end/AnalyzeRouteMotion.py" "back end/captures/2026-12-04/recording/route_timing.jsonl"
& (Get-Content ".backend-python.txt") "back end/MeasureRouteSpeed.py" --flight stream
& (Get-Content ".backend-python.txt") "back end/TestStreamFlight.py"
& (Get-Content ".backend-python.txt") "back end/MotionTuningTest.py" --plan
```

## Control-loop overhead audit (2026-10-05)

The latest saved timing file contains 39 completed routes, all at 100% with
eight collision-check workers. Median planning was 0.375 s and median flying
was 2.562 s; the longest plan was 7.718 s and the longest flight 12.046 s.
These are different requests, not a before/after comparison. Turning up the
default throttle would not speed up those already-full-speed requests.

The controller was recomputing the synchronized command for all six joints
separately before writing each joint. It now calculates that command once per
locked dispatch and once when entering a new stage, using the same fresh
feedback, throttle, waypoint reach and braking limits. The result is local to
that dispatch, so it cannot survive a frame, speed change, fault or route switch.
Idle holding corrections retain their separate response.

On the simulated pill-hover request in MeasureRouteSpeed.py, eight alternating
old/new runs reduced control CPU time from a median 92.6 ms to 49.1 ms for the
whole route (47.0% less). Synchronized calculations fell from 767 to 140. Both
versions flew for exactly 131 frames, or 4.37 s at 30 Hz. This frees control-loop
CPU time; it does not claim faster physical travel. TestMotionDispatch.py
compares every simulated servo write and measured position against repeated
calculation, across waypoint changes, live throttle changes and nominal,
late, sticky and overspeed servo models.

Experiments that merged more waypoints were rejected: wider independent-joint
regions often lost their waypoint reach, increasing planning or travel time.
The motor speed ceilings, 18% startup, braking acceleration/latency, collision
certificates and protection thresholds remain unchanged. A substantial increase
in physical route speed still requires measured loaded stopping behavior on
the arm before revising the braking model; this audit did not open a serial
port, move the arm or restart the bridge.

Offline dispatch regression:

```powershell
& (Get-Content ".backend-python.txt") "back end/TestMotionDispatch.py"
```

## Throttle behavior

The Motion panel and Camera calibration window share a retro fader. It sets
10% through 100% of the expanded motion range, including during an active move.
100% is meant to sit just under what each servo can follow. The top route
ceiling is 1750 encoder steps/s (25 times the original 70; it was 1050). Joints
with a lower ceiling of their own stop there: shoulder lift 1050, elbow flex
1250, wrist flex 1650 and gripper 1050; shoulder pan and wrist roll use 1750.
The throttle takes its share of the top ceiling but never more than a joint's
own, so it stays linear until a joint reaches its ceiling. The startup setting
is 18%: 315 steps/s for every joint, physically the same as the old 30% of 1050
(the 10% minimum is now 175 steps/s, was 105). Each joint's driver cap equals
its 100% ceiling (feetech_simple JOINT_GOAL_SPEED_LIMITS), so no route command
is silently clipped. The fine-positioning floor, acceleration,
firmware velocity limit, torque limits and idle Hold profiles remain unchanged.
Actual travel time still depends on the approach slowdown, acceleration and load.
It covers Send, manual joint moves, Home and automatic calibration. Use Stop and
hold to stop.

The setting is the cruise speed of the joint with the longest time to go; the
other moving joints are slowed so they all arrive together, and a joint that
gets ahead of the slowest one is eased off. Routes pass their intermediate
waypoints without stopping, so the slowing approach happens once, at the route
end (or where a joint's own direction reverses), not at every waypoint. Near a
waypoint a joint is also capped at the speed it could still stop from inside
its checked overshoot: 32 steps plus the 16-step allowance, allowing 0.18 s of
latency, 1000 steps/s² of braking and 20% speed overshoot; or, at a tight
waypoint next to an obstacle, only the allowance, allowing a lurch to twice the
command. See Cad/BasketAvoidance.md, Execution. Final targets and direction
reversals also use this braking bound, with only the tracking allowance
available beyond the endpoint. The cruise ceiling therefore increases without
overrunning the checked stopping region. The joints are timed together at
these caps, not at their ceilings (route_executor_version synchronized-v1):
at 100% the braking cap, not the ceiling, sets the lead joint's pace, and each
joint used to brake on its own, reach the waypoint early and stand still there.

Changing speed never starts a motion, changes a goal, clears a fault or enables
torque. Idle holding corrections retain their existing response. Basket route
certificates cover independent progress of every joint, so adjusting speed does
not invalidate the checked route. Final position corrections retain a nonzero
profile speed; zero would mean unlimited speed in position mode.

Stage and calibration settling budgets account for the selected speed. A live
change rescales only the remaining budget. Moving the fader back and forth
does not restart the watchdog, and an expired deadline remains expired.

The bridge owns the setting. Page reloads read it back without overwriting it;
a bridge process restart returns to 18%. Older bridges disable the fader until
they advertise speed_control_version = throttle-v2. Commands use
set_motion_speed with a numeric percent from 10 to 100. Telemetry includes
motion_speed_percent and motion_speed_maximum_multiplier = 25. UI writes are coalesced, stale telemetry cannot snap an
active edit backwards, and unacknowledged edits revert to the last reported value.
A matching telemetry value only confirms a change after its send timer has run;
otherwise a rapid 100 -> 10 -> 100 edit could lose the final update. Send, joint
moves and Home flush a waiting speed update onto the same WebSocket before the
motion command, so a quick move starts with the latest selection. Stop and
emergency commands remain immediate.

Offline checks (no serial hardware):

```powershell
& (Get-Content ".backend-python.txt") "back end/TestMotionSpeed.py"
```

From AI Controlled WebApp:

```powershell
node TestMotionThrottle.mjs
```


Command-order regression (simulated bridge only):

```powershell
node TestMotionSpeedOrdering.mjs
```


What 100% is worth changed with the route work, not with this ceiling: on the
40-case servo model a route at 100% now averages 8.5 s where it averaged 10.8 s
(median 11.4 s to 8.3 s). That came from certifying the waypoint reach with 64
subdivisions instead of 8, so waypoints are flown past rather than stopped at,
and from a 180-step final approach ramp instead of 320. See Cad/BasketAvoidance.md.
The braking model itself was left alone: the logged hardware decelerations
(median 577 to 820, peak 1417 steps/s^2) do not justify assuming more than the
1000 steps/s^2 it already assumes.

TestMotionSpeed.py verifies the per-joint ceilings, endpoint braking, the 18% (315 steps/s) startup, unclipped driver
commands, and speed increases and decreases after a simulated move has already
begun, without replacing the route or changing its targets or torque. Protection,
Home and basket-route regressions remain required when changing these limits.

## Where the 100% ceilings come from (2026-09-30, provisional)

Nothing has been commanded above 1050 on the arm and no speed trace was kept, so
the ceilings come from the servo spec and the arm's static loads, not a
measurement. The servos are STS3215 (model 777, firmware 3.10). The Waveshare
ST3215 (12 V) is rated 45 rpm no-load (3072 steps/s) and 30 kg.cm stall at 12 V,
with a 3073 steps/s maximum speed setting. The servos report about 8.9 V
(Present_Voltage 89 in the 2026-09-28 elbow fault record) without the voltage
warning bit, which fits the 12 V model run below 12 V. Scaled to 8.9 V that is
about 2280 steps/s no-load and 22 kg.cm stall. A linear torque-speed curve at
each joint's worst static gravity moment (the link masses of the bridge's
shoulder-load estimate, which was removed on 2026-10-03, plus a 100 g object at
the jaws) leaves about 950 steps/s for the shoulder lift
(12.9 kg.cm), 1500 for the elbow (7.6), 1970 for wrist flex (3.0) and 2280 for
the unloaded joints. The ceilings sit 16-23% under those, except: shoulder
lift keeps the 1050 it has run at since 2026-09-28 (it may fall short when
lifting a fully stretched arm, which only slows the route), and the gripper
keeps 1050 because it closes onto objects.

A joint that cannot reach its ceiling does not trip anything: protection checks
progress, not speed (MotorProtection.md), routes are monitored against boxes,
and the timing and leash follow the slowest joint. The firmware velocity limit
(register 84, written 51 and 102 for the shoulder lift) is not in the public
register map; if its unit is 50 steps/s (0.732 rpm) it allows 2550, above every
ceiling. Measure each joint on the arm before raising any ceiling.

What 100% is worth on routes: on the servo model with the joints capped at the
speeds above, home to table still takes 7.9 s, mast to home 4.1 s and a 1141-step
pan move 8.7 s, the same as with the 1050 ceiling. Their commands peak at
about 390-550 steps/s because the waypoint braking cap (0.18 s, 1000 steps/s^2, 20%)
binds first; a ceiling only matters on stages longer than about 1000 steps.
Faster routes need that braking model raised, which needs measured stops on the
arm (it assumed 1500 until a route tripped on the arm on 2026-09-15). For scale, on the
model alone: 2000 steps/s^2 gives 6.7 s home to table, 3000 with 0.12 s latency 5.5 s.

## Where a route's time goes on the arm (2026-10-04)

The 27.3 cm move of 2026-10-04 15:31:57 (Home to the hover beside the pill
bottle, opening the jaws on the way, 100%) took 9.7 s from approval to its
check-in. Read off the depth camera video: about 2.3 s planning before the arm
moved, about 7.4 s flying, the check-in at once after. On the servo model the
same route plans in 1.3 s offline and flies in 5.3 s: 15 stages, the lift's
command rising to about 420 steps/s after each waypoint and braking to about
200 before the next (peak 516 of its 1050 ceiling), the braking cap above at
every one. With the reach clock cut in half, as the live bridge's shared CPU
did, it flew 6.1 s. The 4.4 cm descent after it took 2.5 s: 1.2 s planning,
0.8 s flying, then the app's old 1.5 s check-in floor.

Planning now runs its collision checks in worker processes (back end/
RouteCheckPool.py, Cad/BasketAvoidance.md), and the check-in floor is 0.3 s.
Every completed route is kept, with its plan time, flying time, each stage's
time and every control frame, in captures/<date>/recording/route_timing.jsonl
(RecordRouteTiming), so the next measurement comes from the bridge, not the
video. On the servo model the braking assumption is what is left: at 100% the
27.3 cm route flies in 5.3 s at 1000 steps/s^2 (no trip on any harsh model),
4.7 s at 1500, 4.3 s at 2000 (harsh models that brake at only 1000 trip 5 times on 4 of
19 routes; harsh models that brake as assumed, none), 3.3 s at 3000 with
0.12 s latency (trips on the matched models too). Measure the stops on the arm
(.claude/SpeedMeasurement/MeasureJointSpeed.py, bridge stopped) before raising
ROUTE_BRAKE_ACCELERATION or lowering ROUTE_BRAKE_LATENCY_S. The arm's push on
the cart stays small either way: about 0.6 N with the extended arm's centre of
mass braked at the full Acceleration register (5100 steps/s^2, which the servos
already use whenever a command steps up), against the cart's weight.

## Earlier notes (wave speed branch, 2026-12-02)

## 1.75 times faster at 100%: not reachable by the ceilings (2026-12-02)

Aaran asked for 100% to turn the joints 1.75 times faster. Nothing was changed:
on the servo model higher ceilings buy nothing, and the braking cap, which does
set the pace, is a protection. MeasureRouteSpeed.py's 17 requests at 100%:

| Variant | Flying time, all 17 | Ratio | Runs (of 68) a harsh model tripped or held |
| --- | --- | --- | --- |
| today | 41.2 s | 1.00 | 0 |
| ceilings 15% under spec (pan, roll 1940; elbow 1275; wrist 1675) | 41.2 s | 1.00 | 0 |
| every ceiling but the gripper's times 1.75 | 41.2 s | 1.00 | 0 |
| the same, braking 2000 steps/s^2 | 35.0 s | 1.18 | 1 |
| the same, braking 3000, latency 0.12 s | 29.1 s | 1.41 | 13 |
| the same, braking 5100, latency 0.10 s | 25.6 s | 1.61 | 19 |

The harsh counts include routes held after a joint left them (HoldRouteExit),
which MeasureRouteSpeed.py's own harsh column shows as completed.

What each servo can do (the spec at 8.9 V, below), against 1.75 times its ceiling:

| Joint | Ceiling | x 1.75 | Keeps at its worst load | Best possible ratio, no margin | Peak alone, long move, today |
| --- | --- | --- | --- | --- | --- |
| shoulder pan | 1750 | 3062 | 2280 | 1.30 | 1168 (braking) |
| shoulder lift | 1050 | 1838 | 950 | 0.90 | 950 (the servo) |
| elbow flex | 1250 | 2188 | 1500 | 1.20 | 1250 (the ceiling) |
| wrist flex | 1650 | 2888 | 1970 | 1.19 | 1190 (braking) |
| wrist roll | 1750 | 3062 | 2280 | 1.30 | 1739 (braking) |
| gripper | 1050 | kept | 2280 | kept: it closes onto objects | 1050 (the ceiling) |

Even without any margin no arm joint reaches 1.75 times its ceiling. 853 routes
recorded on the arm (route_timing.jsonl to 2026-12-02) commanded at most 928 pan,
1017 lift, 861 elbow, 1129 wrist flex, 1158 roll and 1050 gripper: no joint but
the gripper has run at its ceiling, so there is no evidence for a higher one.

What would have to change is ROUTE_BRAKE_ACCELERATION (1000) and then
ROUTE_BRAKE_LATENCY_S (0.18); 2000 alone gives 1.18 times. The arm's own stops
speak against it: see the 2026-11-10 check above those constants in
bridge_server.py (at 1500 the lift used 0.74 of the modelled distance, the pan,
wrist and roll have too few fast stops, and the latency cannot shrink). It needs
measured stops of every joint on the arm first. The percent scale, the 18%
startup and everything with its own percent are as they were.

The wave's swings (WaveDemo.py) are the one route that runs past the throttle:
SwingSpeedBoost, 3 times min(18%, throttle), so 54% or 945 steps/s at most. The
same braking cap holds its wrist to about 724 steps/s and 1.84 times the old mean.

## Control-loop overhead audit (2026-10-05)

The latest saved timing file contains 39 completed routes, all at 100% with
eight collision-check workers. Median planning was 0.375 s and median flying
was 2.562 s; the longest plan was 7.718 s and the longest flight 12.046 s.
These are different requests, not a before/after comparison. Turning up the
default throttle would not speed up those already-full-speed requests.

The controller was recomputing the synchronized command for all six joints
separately before writing each joint. It now calculates that command once per
locked dispatch and once when entering a new stage, using the same fresh
feedback, throttle, waypoint reach and braking limits. The result is local to
that dispatch, so it cannot survive a frame, speed change, fault or route switch.
Idle holding corrections retain their separate response.

On the simulated pill-hover request in MeasureRouteSpeed.py, eight alternating
old/new runs reduced control CPU time from a median 92.6 ms to 49.1 ms for the
whole route (47.0% less). Synchronized calculations fell from 767 to 140. Both
versions flew for exactly 131 frames, or 4.37 s at 30 Hz. This frees control-loop
CPU time; it does not claim faster physical travel. TestMotionDispatch.py
compares every simulated servo write and measured position against repeated
calculation, across waypoint changes, live throttle changes and nominal,
late, sticky and overspeed servo models.

Experiments that merged more waypoints were rejected: wider independent-joint
regions often lost their waypoint reach, increasing planning or travel time.
The motor speed ceilings, 18% startup, braking acceleration/latency, collision
certificates and protection thresholds remain unchanged. A substantial increase
in physical route speed still requires measured loaded stopping behavior on
the arm before revising the braking model; this audit did not open a serial
port, move the arm or restart the bridge.

Offline dispatch regression:

```powershell
& (Get-Content ".backend-python.txt") "back end/TestMotionDispatch.py"
```

## Throttle behavior

The Motion panel and Camera calibration window share a retro fader. It sets
10% through 100% of the expanded motion range, including during an active move.
100% is meant to sit just under what each servo can follow. The top route
ceiling is 1750 encoder steps/s (25 times the original 70; it was 1050). Joints
with a lower ceiling of their own stop there: shoulder lift 1050, elbow flex
1250, wrist flex 1650 and gripper 1050; shoulder pan and wrist roll use 1750.
The throttle takes its share of the top ceiling but never more than a joint's
own, so it stays linear until a joint reaches its ceiling. The startup setting
is 18%: 315 steps/s for every joint, physically the same as the old 30% of 1050
(the 10% minimum is now 175 steps/s, was 105). Each joint's driver cap equals
its 100% ceiling (feetech_simple JOINT_GOAL_SPEED_LIMITS), so no route command
is silently clipped. The fine-positioning floor, acceleration,
firmware velocity limit, torque limits and idle Hold profiles remain unchanged.
Actual travel time still depends on the approach slowdown, acceleration and load.
It covers Send, manual joint moves, Home and automatic calibration. Use Stop and
hold to stop.

The setting is the cruise speed of the joint with the longest time to go; the
other moving joints are slowed so they all arrive together, and a joint that
gets ahead of the slowest one is eased off. Routes pass their intermediate
waypoints without stopping, so the slowing approach happens once, at the route
end (or where a joint's own direction reverses), not at every waypoint. Near a
waypoint a joint is also capped at the speed it could still stop from inside
its checked overshoot: 32 steps plus the 16-step allowance, allowing 0.18 s of
latency, 1000 steps/s² of braking and 20% speed overshoot; or, at a tight
waypoint next to an obstacle, only the allowance, allowing a lurch to twice the
command. See Cad/BasketAvoidance.md, Execution. Final targets and direction
reversals also use this braking bound, with only the tracking allowance
available beyond the endpoint. The cruise ceiling therefore increases without
overrunning the checked stopping region. The joints are timed together at
these caps, not at their ceilings (route_executor_version synchronized-v1):
at 100% the braking cap, not the ceiling, sets the lead joint's pace, and each
joint used to brake on its own, reach the waypoint early and stand still there.

Changing speed never starts a motion, changes a goal, clears a fault or enables
torque. Idle holding corrections retain their existing response. Basket route
certificates cover independent progress of every joint, so adjusting speed does
not invalidate the checked route. Final position corrections retain a nonzero
profile speed; zero would mean unlimited speed in position mode.

Stage and calibration settling budgets account for the selected speed. A live
change rescales only the remaining budget. Moving the fader back and forth
does not restart the watchdog, and an expired deadline remains expired.

The bridge owns the setting. Page reloads read it back without overwriting it;
a bridge process restart returns to 18%. Older bridges disable the fader until
they advertise speed_control_version = throttle-v2. Commands use
set_motion_speed with a numeric percent from 10 to 100. Telemetry includes
motion_speed_percent and motion_speed_maximum_multiplier = 25. UI writes are coalesced, stale telemetry cannot snap an
active edit backwards, and unacknowledged edits revert to the last reported value.
A matching telemetry value only confirms a change after its send timer has run;
otherwise a rapid 100 -> 10 -> 100 edit could lose the final update. Send, joint
moves and Home flush a waiting speed update onto the same WebSocket before the
motion command, so a quick move starts with the latest selection. Stop and
emergency commands remain immediate.

Offline checks (no serial hardware):

```powershell
& (Get-Content ".backend-python.txt") "back end/TestMotionSpeed.py"
```

From AI Controlled WebApp:

```powershell
node TestMotionThrottle.mjs
```


Command-order regression (simulated bridge only):

```powershell
node TestMotionSpeedOrdering.mjs
```


What 100% is worth changed with the route work, not with this ceiling: on the
40-case servo model a route at 100% now averages 8.5 s where it averaged 10.8 s
(median 11.4 s to 8.3 s). That came from certifying the waypoint reach with 64
subdivisions instead of 8, so waypoints are flown past rather than stopped at,
and from a 180-step final approach ramp instead of 320. See Cad/BasketAvoidance.md.
The braking model itself was left alone: the logged hardware decelerations
(median 577 to 820, peak 1417 steps/s^2) do not justify assuming more than the
1000 steps/s^2 it already assumes.

TestMotionSpeed.py verifies the per-joint ceilings, endpoint braking, the 18% (315 steps/s) startup, unclipped driver
commands, and speed increases and decreases after a simulated move has already
begun, without replacing the route or changing its targets or torque. Protection,
Home and basket-route regressions remain required when changing these limits.

## Where the 100% ceilings come from (2026-09-30, provisional)

Nothing had been commanded above 1050 on the arm then and no speed trace was kept, so
the ceilings come from the servo spec and the arm's static loads, not a
measurement. The servos are STS3215 (model 777, firmware 3.10). The Waveshare
ST3215 (12 V) is rated 45 rpm no-load (3072 steps/s) and 30 kg.cm stall at 12 V,
with a 3073 steps/s maximum speed setting. The servos report about 8.9 V
(Present_Voltage 89 in the 2026-09-28 elbow fault record) without the voltage
warning bit, which fits the 12 V model run below 12 V. Scaled to 8.9 V that is
about 2280 steps/s no-load and 22 kg.cm stall. A linear torque-speed curve at
each joint's worst static gravity moment (the link masses of the bridge's
shoulder-load estimate, which was removed on 2026-10-03, plus a 100 g object at
the jaws) leaves about 950 steps/s for the shoulder lift
(12.9 kg.cm), 1500 for the elbow (7.6), 1970 for wrist flex (3.0) and 2280 for
the unloaded joints. The ceilings sit 16-23% under those, except: shoulder
lift keeps the 1050 it has run at since 2026-09-28 (it may fall short when
lifting a fully stretched arm, which only slows the route), and the gripper
keeps 1050 because it closes onto objects.

A joint that cannot reach its ceiling does not trip anything: protection checks
progress, not speed (MotorProtection.md), routes are monitored against boxes,
and the timing and leash follow the slowest joint. The firmware velocity limit
(register 84, written 51 and 102 for the shoulder lift) is not in the public
register map; if its unit is 50 steps/s (0.732 rpm) it allows 2550, above every
ceiling. Measure each joint on the arm before raising any ceiling.

What 100% is worth on routes: on the servo model with the joints capped at the
speeds above, home to table still takes 7.9 s, mast to home 4.1 s and a 1141-step
pan move 8.7 s, the same as with the 1050 ceiling. Their commands peak at
about 390-550 steps/s because the waypoint braking cap (0.18 s, 1000 steps/s^2, 20%)
binds first; a ceiling only matters on stages longer than about 1000 steps.
Faster routes need that braking model raised, which needs measured stops on the
arm (it assumed 1500 until a route tripped on the arm on 2026-09-15). For scale, on the
model alone: 2000 steps/s^2 gives 6.7 s home to table, 3000 with 0.12 s latency 5.5 s.

## Where a route's time goes on the arm (2026-10-04)

The 27.3 cm move of 2026-10-04 15:31:57 (Home to the hover beside the pill
bottle, opening the jaws on the way, 100%) took 9.7 s from approval to its
check-in. Read off the depth camera video: about 2.3 s planning before the arm
moved, about 7.4 s flying, the check-in at once after. On the servo model the
same route plans in 1.3 s offline and flies in 5.3 s: 15 stages, the lift's
command rising to about 420 steps/s after each waypoint and braking to about
200 before the next (peak 516 of its 1050 ceiling), the braking cap above at
every one. With the reach clock cut in half, as the live bridge's shared CPU
did, it flew 6.1 s. The 4.4 cm descent after it took 2.5 s: 1.2 s planning,
0.8 s flying, then the app's old 1.5 s check-in floor.

Planning now runs its collision checks in worker processes (back end/
RouteCheckPool.py, Cad/BasketAvoidance.md), and the check-in floor is 0.3 s.
Every completed route is kept, with its plan time, flying time, each stage's
time and every control frame, in captures/<date>/recording/route_timing.jsonl
(RecordRouteTiming), so the next measurement comes from the bridge, not the
video. On the servo model the braking assumption is what is left: at 100% the
27.3 cm route flies in 5.3 s at 1000 steps/s^2 (no trip on any harsh model),
4.7 s at 1500, 4.3 s at 2000 (harsh models that brake at only 1000 trip 5 times on 4 of
19 routes; harsh models that brake as assumed, none), 3.3 s at 3000 with
0.12 s latency (trips on the matched models too). Measure the stops on the arm
(.claude/SpeedMeasurement/MeasureJointSpeed.py, bridge stopped) before raising
ROUTE_BRAKE_ACCELERATION or lowering ROUTE_BRAKE_LATENCY_S. The arm's push on
the cart stays small either way: about 0.6 N with the extended arm's centre of
mass braked at the full Acceleration register (5100 steps/s^2, which the servos
already use whenever a command steps up), against the cart's weight.
