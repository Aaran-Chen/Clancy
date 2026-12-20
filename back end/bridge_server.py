"""FastAPI bridge for the SO-101 web control app.

This module is intentionally backend-only. It reads calibration files from this
directory and does not import the old desktop GUI package.
"""

from __future__ import annotations

import asyncio
import base64
import collections
import copy
import faulthandler
import hashlib
import itertools
import queue
import re
import uuid
import json
import logging
import math
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import cv2
import numpy as np
import serial.tools.list_ports
from contextlib import asynccontextmanager, contextmanager

from fastapi import FastAPI, Request, Response, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

import ArmPorts
import calibration
import CameraDrift
import CaptureState
import RobotReference
import RemoteAccess
import SceneSafety
import DeclaredSurfaces
import SelfCalibration
import SelfCalClicks
import object_locator
import DepthGeometry
import OrbbecCamera
import WristCamera
import SessionLog
import DiskSpace
import DatasetBridge
import SpatialGrounding
import CadKinematics as Cad
import TwoArmMotion
import DualRoute
import ArmSurface
import PeerCoast
import BottleDemo
import MountCalibration
import BottleDemoRun
import WaveDemo
import RouteRunner
import SkillPolicy
import SkillPlanner
import SkillRunner
import SkillTargetView
import BasketCollision as Collision
import HandGuide
import HandGuideCalibration
import GripStrength
import ContactStop
from GuideBus import GuideBus, DecodeSigned as GuideBusDecode
# Right after BasketCollision: its fingerprint must be of the collision code this process loaded.
import RouteCheckPool as RouteChecks

from arm_geometry import (
    DEFAULT_ARM_GEOMETRY,
    IK_JOINTS,
    arm_ik_dimensions,
    forward_joint_positions,
    forward_tip_position,
    load_arm_geometry,
    solve_tip_ik,
    wrist_tip_pitch_degrees,
)
from feetech_simple import (
    CONTROL_TABLE,
    DecodeRegisters,
    MODEL_RESOLUTION,
    FeetechMotorsBus,
    JOINT_GOAL_SPEED_LIMITS,
    Motor,
    MotorNormMode,
    NORMAL_ACCELERATION,
    NORMAL_GOAL_SPEED,
    OperatingMode,
    PortLostError,
    TUNING_RANGES,
)


BACKEND_ROOT = Path(__file__).resolve().parent
DEFAULT_HOME = BACKEND_ROOT / "home_preset.json"
DEFAULT_LIMITS = BACKEND_ROOT / "gui_limits.json"
NOTEPAD_PATH = BACKEND_ROOT / "qwen_notepad.md"


class RoutinePollFilter(logging.Filter):
    """Keeps uvicorn's access log to what happened (2026-10-07 audit 2 M4: 337 MB of api-output.log in 26 h): the
    camera frame and status polls of the live view and the session recorder, some twenty a second, and /health are
    left out. Every other request is logged as before; the launchers also cap the log (LogRotation.py)."""
    Paths = frozenset({"/depthcam/frame.jpg", "/depthcam/overlay.png", "/depthcam/status", "/depthcam/depth-at", "/health",
                       "/wristcam/frame.jpg", "/wristcam/status"})

    def filter(Self, record: logging.LogRecord) -> bool:  # logging's own name and argument
        # uvicorn's access record: (client, method, path with query, HTTP version, status).
        Args = record.args if isinstance(record.args, tuple) else ()
        return not (len(Args) >= 3 and Args[1] == "GET" and str(Args[2]).split("?", 1)[0] in Self.Paths)


logging.getLogger("uvicorn.access").addFilter(RoutinePollFilter())

MOTOR_NAMES = (
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
    "gripper",
)
# Home brings every joint to its saved value (home_preset.json), the wrist roll and the gripper too: the arm and the
# roll on one certified route, the gripper opening on the way or closing once the arm has arrived, and left alone while
# it holds an object (HomeGripperPlan, PlanHomeRoute). Until 2026-10-12 Home left the roll where it was and moved the
# gripper with the arm, a close included, so a jaw stopped by something tripped the stall protection mid-route.
HOME_MOTOR_NAMES = MOTOR_NAMES
GRIPPER_NAME = "gripper"
HOME_GRIPPER_HELD_NOTE = "Home: gripper left holding the object"
RESOLUTION = MODEL_RESOLUTION["sts3215"]

BRIDGE_FRAME_S = 1.0 / 30.0

# Two arms on one cart (2026-11-17). Each route is certified against where the other arm stands; the route stops holding
# if the other arm moves more than this on a joint (24 steps, 2.1 degrees, about 1.6 cm at full reach), and a route that
# planned while it did is not started (PeerPlanRefusal). Since 2026-11-18 the other arm is checked CAD-exact, with no
# padding (ArmSurface.PeerArm; Aaran: refuse only when sure it collides); its link boxes grown by this much on every
# joint (BasketCollision.OtherArmBoxes, the check that refused before) only find a near miss (PeerNearMiss): a warning,
# and the coast of the other arm (PeerCoast.py).
PeerToleranceRaw = 24
# Coasting the other arm for a near miss (PeerCoast.py; Aaran 2026-11-18, on by default): PeerCoast.json {"Enabled": bool},
# written by the set_peer_coast command, read once at start (never under the motor lock).
PeerCoastPath = BACKEND_ROOT / "PeerCoast.json"
PeerCoastSetting = {"Enabled": PeerCoast.DefaultEnabled}  # read from PeerCoastPath once _load_json is defined
# A coasted other arm holds again this long after the route it was coasted for ended (the same arm's next move, coming
# within it, keeps it coasting: an AI task's moves come one after another), and at the latest this long after it began.
PeerCoastLingerS = 1.5
PeerCoastMaxS = 120.0
# A hold again that could not be done (the bus, a read) is tried again this often, for this long.
PeerCoastRetryS = 0.5
PeerCoastRetryForS = 10.0
# Both arms moving at once (TwoArmMotion.py; Aaran 2026-11-17): Arms.json "Motion" is "concurrent" (a route may start
# while the other arm runs one, when their stage boxes are certified apart) or "one-at-a-time" (the fallback: a move waits
# for the other arm to stop, as before). Missing or anything else: one at a time.
TwoArmMotionModes = ("concurrent", "one-at-a-time")
# Route tokens (TwoArmMotion): which route of which arm another arm's route was checked against.
_RouteTokens = itertools.count(1)

# Servo protection monitoring. The STS3215 cuts its own torque ("unloads") when
# a condition in its Unload register fires; on this arm that register is 44 =
# overheat | overcurrent | overload. When that happens mid-move the arm drops,
# and the velocity stream would drive it straight back into the same overload
# once the servo recovers. So faults are polled a few times a second and any
# unload condition stops every motion stream immediately.
FAULT_CHECK_EVERY_FRAMES = 8  # about 4 Hz at the 30 Hz control rate
FAULT_UNLOAD_BITS = {2: "overheat", 3: "overcurrent", 5: "overload"}
FAULT_WARN_BITS = {0: "voltage", 1: "encoder"}
# The fault causes that mean a joint could not move (blocked, jammed, pushing into something): confirmed, they must be
# acknowledged before the next move (RequireTripAcknowledgement). Overheat is not one: it trips on its own temperature.
MechanicalTripCauses = ("overload", "overcurrent")
FAULT_HISTORY = 20
IK_SEND_MAX_ERROR_CM = 0.1
IK_SEND_MAX_PITCH_ERROR_DEG = 0.25
# A refusal names a wrist pitch that does reach the point; it stands back this far
# from the edge of what reaches, where rounding and servo noise flip the verdict.
IK_PITCH_HINT_MARGIN_DEG = 0.5
IK_PITCH_HINT_SECONDS = 0.6
SLIDER_GOAL_TOLERANCE_RAW = 12
# Tighter than the other joints so the gripper still closes convincingly, but
# not zero: the velocity controller's floor speed is 24 raw steps, so an exact
# match is unreachable and the gripper hunted around its target forever instead
# of parking. Holding torque toward the goal is applied either way, so grip
# strength is unaffected. 8 steps is 0.7% of the gripper's travel.
GRIPPER_GOAL_TOLERANCE_RAW = 8.0
SLIDER_VELOCITY_MIN_SPEED = 24
SLIDER_VELOCITY_MAX_SPEED = 160
SLIDER_VELOCITY_SLOW_ZONE_RAW = 320
SLIDER_VELOCITY_SPEED_DEADBAND = 10
# A route waypoint before the end is passed, without stopping, once every joint
# is this close to it or beyond it: within the waypoint reach the next leg's
# checked region extends behind it.
ROUTE_FLY_BY_TOLERANCE_RAW = 24
# A new move that arrives while the arm is finishing the last one (its final settle, or a hold correction) stops it and
# goes on when every joint is this close to where it was going. 2026-11-01: a hold correction of a few steps refused an
# approved move, and the AI's repeat of that move ended the task. The moving joints only: the same reach a route allows
# at a waypoint it passes without stopping.
MOTION_HANDOFF_NEAR_RAW = ROUTE_FLY_BY_TOLERANCE_RAW
# Distance over which a route's final approach ramps down to a stop. Shorter
# than a slider drag's: the route's own braking model already limits the
# approach to a waypoint, so this only shapes the last settle.
ROUTE_SLOW_ZONE_RAW = 180
# Between route waypoints a joint more than this far ahead of the slowest
# joint's progress is eased off, stopping entirely at the waypoint reach.
ROUTE_LEASH_SLACK_RAW = 8
ROUTE_LEASH_MINIMUM_SPAN_RAW = 16
# The leash eases a joint over at least this many seconds of its own travel. Over the waypoint reach alone it was a gain
# of about 20/s against the servos' 0.18 s of latency: the lift and the elbow took turns at zero, twice a second
# (2026-11-03). The checked region bounds each joint on its own, so how far joints drift apart is not what keeps it safe.
ROUTE_LEASH_EASE_S = 0.6
# The planner chops a straight joint-space line into legs: legs within this of the same direction are one straight run,
# flown at a steady speed through its waypoints (RouteRunEnd).
ROUTE_RUN_STRAIGHT_RAW = 4
# How far ahead of a waypoint on a straight run its stopping bound stops growing: more is faster, and the speed saws more
# between waypoints. At the fly-by tolerance (24) a run stayed at its lowest bound throughout: 94-250 steps/s on the arm.
# 120 from 2026-11-04; since 2026-11-10 none (Aaran: motion speed first): the bound is the braking model's own, at the
# true distance to each waypoint's room, and a little more saw within a leg costs nothing the servos cannot follow.
ROUTE_RUN_AHEAD_RAW = math.inf
# The route's end is approached no faster than this share of the distance left, per second. Descending on the arm
# (2026-11-03) the lift ran at 240 steps/s against 128-192 commanded and stopped 22 past the end, over its 16 of allowance.
ROUTE_END_EASE_PER_S = 3.0
# Braking model for approaching a waypoint the arm may not be allowed past yet:
# at most this long from feedback to a changed command taking effect, at least
# this much braking under load, and at most this much speed over the command.
# Sized against servo models with 4-5 frames of latency, 1000-1200 steps/s^2
# braking and a loaded shoulder that sticks and then lurches.
# Checked 2026-11-10 against the arm's own stops (route_timing.jsonl 2026-10-04..11-11, 2331 commands to 0 while moving
# 60+ steps/s). From 250+ steps/s, where braking decides the distance, the furthest went 62% of what this model allows
# at the speed it really moved (74% at 1500 steps/s^2; per joint at 1500: lift 0.74 of 233 stops, elbow 0.44 of 125,
# gripper 0.41 of 37, pan 0.47 of 16, wrist flex 0.44 of 9, wrist roll none). 1000 stays: at 1500 MeasureRouteSpeed's
# late+fast servo (braking 1000, 4 frames late, 20% over) ran the gripper off the pill-bottle hover's route
# (TestMotionDispatch), and the pan, wrist and roll have too few fast stops to vouch for. The latency cannot shrink:
# below 150 steps/s, where it decides, stops already reach the model (springs and lurches: 63 steps/s went 23). Nor the
# overshoot: a steady command of 100+ ran up to 1.35x (lift) and 2.07x (elbow), p99 1.19-1.42.
ROUTE_BRAKE_LATENCY_S = 0.18
ROUTE_BRAKE_ACCELERATION = 1000.0
ROUTE_BRAKE_OVERSHOOT = 1.2
ROUTE_BRAKE_GUARD_RAW = 4
# A loaded joint breaking out of stiction can briefly run at about twice its
# command (logged on the hardware: the elbow at roughly 300 steps/s under a
# 150 steps/s cap, overshooting a tight waypoint by 13 of its 16 steps). Tight
# waypoints have no reach to absorb that, so their approach assumes it.
ROUTE_TIGHT_BRAKE_OVERSHOOT = 2.0
# Breakaway (RouteBreakaway). A routed joint commanded toward its target at no more than ROUTE_BREAKAWAY_BELOW (twice the
# floor speed, SLIDER_VELOCITY_MIN_SPEED: a hold correction's speed up to 96 raw of error) that has not gained
# ROUTE_BREAKAWAY_PROGRESS_RAW on it for ROUTE_BREAKAWAY_S (for a slower command, twice the time that gain should take)
# is stuck in stiction: its command ramps up by ROUTE_BREAKAWAY_RAMP_PER_S2
# each second until it moves, never past the speed it could still stop from inside its checked room when it lurches free
# at twice its command (ROUTE_TIGHT_BRAKE_OVERSHOOT), nor past its ceiling or the route end's ease (RouteSpeeds). 2026-11-08
# (route_timing 03:27:22Z and 03:34:25Z, two of 17 routes): the lift reached the route end, sprang back 14 raw past the
# tolerance, and sat still for 1.5-1.9 s commanded 24 steps/s before it broke free; beyond 30 raw of error that is the
# 3 s stall trip (ProtectionStallSeconds). The gripper never breaks away: a jaw stopped while closing is a grasp.
ROUTE_BREAKAWAY_BELOW = 2 * SLIDER_VELOCITY_MIN_SPEED
ROUTE_BREAKAWAY_S = 0.3
ROUTE_BREAKAWAY_PROGRESS_RAW = 2
ROUTE_BREAKAWAY_RAMP_PER_S2 = 200.0
# Subdivision budget for trying the waypoint reach on an already certified
# stage. Most stages that look blocked at a cheap budget are only under-split:
# at 64 nearly every stage of a normal route certifies its reach and is flown
# past instead of stopped at. A stage that still misses stays tight, so the
# deeper search only costs time, and ROUTE_REACH_ASSIGN_SECONDS caps that: once
# a route has spent it, the rest of the waypoints fall back to the cheap budget.
ROUTE_REACH_CHECK_BUDGET = 64
ROUTE_REACH_CHEAP_BUDGET = 8
# 4 s since 2026-11-10 (was 1.2): planning time matters less than flying fast (Aaran); the cheap budget's misses put
# waypoints on the reduced reach, flown at half the speed.
ROUTE_REACH_ASSIGN_SECONDS = 4.0
# Where the plain waypoint reach does not certify, this smaller one is tried before the waypoint
# becomes tight. The arm still flies past (a joint trailing within the fly-by tolerance, 24, is
# inside the next stage's start: this plus the allowance), but approaches it as a tight waypoint,
# allowing a lurch to twice the command (ROUTE_TIGHT_BRAKE_OVERSHOOT).
ROUTE_REDUCED_REACH_RAW = 16
# The wider reach a joint carrying on through a waypoint may get (WideWaypointReach): this share of its
# travel on the stage before the waypoint. It costs planning time: a check that passes about 0.03 s more
# than the plain reach's, one that fails 0.1-0.2 s. It buys most where braking, not the ceiling, sets
# the pace: at 100% it took 0.4-0.9 s off 3.6-3.8 s routes from Home, at 18% 0.2 s, less than it cost.
# So it is tried only at this throttle and above, at this subdivision budget, and a route stops trying
# it after this many misses. Half the travel beat the whole of it, plan and run together (MeasureRouteSpeed).
# Since 2026-11-10 at every throttle and with no cap on misses (Aaran: motion speed first, planning time does not
# matter): at 18% the plain reach slowed every waypoint to 190 of the 315 ceiling.
ROUTE_WIDE_REACH_FRACTION = 0.5
ROUTE_WIDE_REACH_MINIMUM_PERCENT = 0
ROUTE_WIDE_REACH_BUDGET = 64
ROUTE_WIDE_REACH_MISSES = 1000
# The full reach (FullWaypointReach): the whole of that travel, still no more than the next stage's, so a straight run's
# box reaches through the next leg. Tried after every waypoint has its reach (AssignRouteReach's second pass), only where
# the half certified and only with the time ROUTE_REACH_ASSIGN_SECONDS leaves. Tried first, its checks (a box twice as
# long: 85 ms to certify alone, 250 ms to miss) pushed later waypoints to the cheap budget, where their plain reach
# missed and they took the reduced one, approached at half the speed (2026-11-10, MeasureRouteSpeed's cases and 85
# recorded routes, no check workers: 7% slower in all). At this budget, until it misses ROUTE_FULL_REACH_MISSES times.
ROUTE_FULL_REACH_FRACTION = 1.0
ROUTE_FULL_REACH_BUDGET = 64
ROUTE_FULL_REACH_MISSES = 1000
# Wall clock for the last planning attempt, and the share of it the preferred
# arm configuration gets. Splitting it evenly gave every configuration too
# little: routes that need a detour are found in the first seconds or not at all.
ROUTE_PLAN_SECONDS = 9.0
ROUTE_PLAN_FIRST_SHARE = 0.6
HOLD_PAUSED_STATUS = "Hold correction paused near an obstacle; the servos are still holding"
# A capture's arm pose is trusted only while every joint stayed within this many raw
# steps (0.7 deg) of it since the frame: about 0.4 cm at the tip tape.
CAPTURE_STILL_RAW = 8
# ...and only while the joint record (30 Hz) has no hole this long from the capture to now,
# where a move by hand could hide.
CAPTURE_TRACE_GAP_S = 0.3

# Homing drives every joint at once, so it runs slower than a single slider
# drag. Mirrors the old desktop GUI, which switched to a reduced motion profile
# for the duration of a home move.
HOME_VELOCITY_MAX_SPEED = 70
# 100% is a top route ceiling of 70 x 25 = 1750 encoder steps/s; joints with a lower
# ceiling of their own (JOINT_GOAL_SPEED_LIMITS) stop there. See Cad/MotionSpeed.md.
MotionSpeedMaximumMultiplier = 25
# 18% of 1750 is 315 steps/s: the same startup speed as the old 30% of 1050.
DefaultMotionSpeedPercent = 18
# The app enables its fader only for exactly this value: it names the throttle contract, not how routes fly.
SpeedControlVersion = "throttle-v2"
# How a route is flown (RouteSpeeds): joints timed together at their braking bounds and carried through
# waypoints. Reported in /health and the state so a bridge still running older rules can be told apart.
# v2: the route end accepts what a joint carrying on into the last stage may already have overshot (EndReach).
# v4: a joint stuck at a low speed breaks away (RouteBreakaway), inside its checked room.
# v5: a straight run's waypoints further on bound a joint by their true distance beyond the current one's capped one,
# so a waypoint with the full reach (AssignFullReach) is flown faster though one further on has less room.
# v6: no cap on the distance to the current waypoint (ROUTE_RUN_AHEAD_RAW), and the run reach (AssignRunReach).
RouteExecutorVersion = "synchronized-v6"
# How the arm joints fly a route (Cad/MotionSpeed.md, "Stream flight", 2026-12-04; Aaran: "the actual motions are too
# slow and wobbly"). "velocity": the host's 30 Hz loop drives each joint in velocity mode (above). Its braking model has
# to allow 0.18 s of host latency at every waypoint, so on the arm (route_timing 2026-12-03/04, 260 routes at 100%) the
# lead joint averaged 12% of its ceiling and its command sawed between about 100 and 450 steps/s at every stage.
# "stream": the arm joints stay in position mode and each is given, as its Goal_Position, the farthest point of its
# checked room on the current stage (RouteStreamGoal: its waypoint, plus the waypoint reach where it carries on), with the
# synchronized speed as its profile Goal_Speed. The servo's own profile (the Acceleration register) brakes it onto that
# goal at its 1 kHz loop, so no host latency enters where it stops; the stage structure, the fly-by rule, the route monitor
# (CheckMotionRoute), protection and every stop are unchanged. The gripper, contact advances and calibration routes always
# fly "velocity", and so does a route on which a joint's goals would cross the encoder's 0/4095 wrap.
RouteFlights = ("velocity", "stream")
# The tuning a route flies with (set_motion_tuning, for the arm tests in MotionTuningTest.py; kept in memory only, so a
# bridge restart is back to these). flight: "velocity". The arm test of 2026-12-04 (MotionTuningTest, right arm, 32 legs
# each) flew "stream" 28% faster (mean leg 1.17 -> 0.84 s, worst overshoot 4 -> 3 steps, reversals 4 -> 2), but a loaded
# elbow that rests on its position hold more than settle_band_raw off its target is never pushed in (velocity flight's
# hold re-arms do that), so the route waits out its settle time and protection coasts the arm: twice that day (elbow 21
# and 27 steps off). Such a joint now finishes in velocity flight's hold chase (_send_stream_locked, StreamStallSteps);
# stream stays opt-in until an arm test confirms that. acceleration: the stream's Acceleration register (100 steps/s^2
# each; the driver caps it at HARD_ACCELERATION, 51). braking/latency_s/overshoot: the stream's own speed bound toward
# its goal (RouteBrakingSpeed with these), for smoothness: the servo's profile does the stopping. settle_band_raw /
# settle_still_s: at the route end a streamed joint at rest this long within this band of its target has arrived (its
# servo's position hold keeps it; a joint the load holds off by more than the 12-step tolerance used to wait out the
# hold re-arms).
MotionTuningDefaults = {"flight": "velocity", "acceleration": 51, "braking": 2500.0, "latency_s": 0.07, "overshoot": 1.0,
                        "settle_band_raw": 16, "settle_still_s": 0.15}
MotionTuningRanges = {"acceleration": (5, 51), "braking": (300.0, 6000.0), "latency_s": (0.0, 0.3), "overshoot": (1.0, 2.5),
                      "settle_band_raw": (0, 24), "settle_still_s": (0.05, 1.0)}
# A streamed joint counts at rest while it reads within this many steps of where it came to rest.
StreamRestRaw = 2
# A streamed joint at rest at the route end is stalled (its load holds it there) once its profile speed would have
# carried it this many steps in the time it has been at rest: one held back to 1 step/s is waiting, not stalled.
StreamStallSteps = 4 * StreamRestRaw
# Closed-loop hold only auto-corrects modest drift on its own. Beyond ~45 deg
# something is very wrong (clamp snap, slipped coupling, stale target), so
# latch a fault for a human instead of driving full span unattended.
HOLD_REARM_MAX_ERROR_RAW = 512
# A routed joint confirmed a little outside its checked route (CheckMotionRoute, RouteExitConfirmed) no longer coasts
# the arm: every joint is stopped holding where it is, and the route is planned again from that pose and carried on
# (HoldRouteExit, ResumeRoute). 2026-11-10 19:25:20: the pan stuck for 0.45 s at -148 steps/s commanded, broke free at up
# to -742 steps/s and stood 18 steps past the route end, 2 past the 16-step allowance; the latch coasted every joint and
# the arm dropped with the lift and elbow still 130 and 116 steps short (three more that evening, 1 to 15 steps out).
# Margin: how far outside its checked envelope (allowance included) a joint may read and still be held. One 33 ms frame
# at that lurch's top speed is 25 steps, so a joint the last frame read inside is within it; further out it travelled
# unsupervised for longer than a frame, or something moved it, and the arm coasts as before. It is also the waypoint
# reach (BasketCollision.WaypointReachRaw), the overshoot the planner already certifies around a waypoint flown past.
ROUTE_EXIT_HOLD_MARGIN_RAW = 32
# THE SQUEEZE (2026-12-04, Aaran: "it was literally fully wrapped around the cup like 2 times"): on a gripper-only route
# (no arm joint commanded) the jaws closing on an object push the arm back through it; the crushed cup pushed the
# shoulder pan 20-22 steps (Q10 00:06:30, Q12 00:10:00, Q13 00:12:36) and the route monitor stopped the close as "left
# the checked basket route". Up to this far from where the route started, an arm joint's new place is taken as the
# route's (the hold re-anchors there and stops pushing back into the object); farther, or on any route that moves an
# arm joint, the monitor is unchanged.
GRIPPER_SQUEEZE_DRIFT_RAW = 40
# The hold before the route is planned again, then how long the arm may take to come to rest (every joint within
# ROUTE_EXIT_STILL_RAW steps over ROUTE_EXIT_STILL_S); it is not planned from a pose it is still leaving.
ROUTE_EXIT_HOLD_S = 0.5
ROUTE_EXIT_SETTLE_S = 2.0
ROUTE_EXIT_STILL_RAW = 2
ROUTE_EXIT_STILL_S = 0.1
# How often one commanded motion is resumed; the next exit holds and stays held (never a coast).
ROUTE_EXIT_RESUMES = 2
# How long the note of an exit that was not resumed stays the status (LiveStatus), unless a motion starts or stops.
RouteExitNoteSeconds = 20.0
# Reported in /health and the state, so a bridge still coasting on a route exit can be told apart.
RouteExitVersion = "hold-resume-v1"
# A holding joint that springs back off its hold point every time it is stopped was chased for ever (2026-11-11 16:08-16:10,
# a far, level-wrist hover: servo P 32, the pan 16, no I term). Stopped on the first frame within SLIDER_GOAL_TOLERANCE_RAW,
# the lift sagged back 10-14 steps and the pan 1-6, the hold re-armed them at the 24 steps/s floor, the route's settle
# breakaway lurched them back to the edge, and round again (the lift every 1.73 s, 14-18 steps peak to peak; the pan every
# 1.37 s), and a 17-step route took 11 s to have every joint inside on one frame. Now a joint re-arms at most
# HOLD_SETTLE_REARMS times at one target; after that, within HOLD_SETTLED_BAND_RAW of it, it stays in its servo's own
# position hold (settled, HoldSettledInBand) and the route counts it arrived. Further out it re-arms as before. A new
# target, route stage, Stop or Hold starts the count afresh. Not during a calibration, whose poses are measured.
HOLD_SETTLE_REARMS = 2
HOLD_SETTLED_BAND_RAW = ROUTE_EXIT_HOLD_MARGIN_RAW
# The gripper settles the same way only when something between the jaws holds it OPEN of a closing hold point (the soft
# pads pressed together, or an object), within this band: its servo's position hold keeps pressing toward the hold point
# with the close's Torque_Limit, so there is nothing to chase. 2026-11-13 18:09 "Grab the tube thing": a close to raw 595
# at Torque_Limit 600 rested at 604-605, 9-10 steps out (GRIPPER_GOAL_TOLERANCE_RAW is 8); the hold re-armed it every
# ~1.6 s for as long as it held (hold_rearm, re-arm 1 to 11), each re-arm a motion in flight, so the chained lift 6.5 s
# after the close was refused ("Wait for this motion to finish"). Held open further out, or held CLOSED of its hold point
# (an opening that something blocks), it re-arms as before. No grasp is claimed: GraspHold is the close's stall rule's.
GRIPPER_SETTLED_BAND_RAW = 24
# The diagnostic records of hold re-arms and settles (hold_rearm, hold_settled in bridge_events.jsonl): at most this many
# per joint in HoldSettleEventWindowS; the ones left out are counted into the next one recorded.
HoldSettleEventsPerWindow = 12
HoldSettleEventWindowS = 60.0
# Reported in /health and the state, so a bridge still chasing a springing joint can be told apart.
# v2 (2026-11-18): the gripper held open of a closing hold point settles too (GRIPPER_SETTLED_BAND_RAW).
HoldSettleVersion = "hold-settle-v2"
# GRAVITY FEEDFORWARD + HOLD INTEGRAL (2026-12-16, Aaran ~21:50 local: "build feedfordaid plus I", after "can you make the
# arm stop jittering"). Test Record 2 (05:16:30-05:16:51 UTC): after each stop the lift and elbow sagged 13-17 steps off
# their targets on their servos' P-only position hold (no I term, see above), past SLIDER_GOAL_TOLERANCE_RAW, and every
# hold re-arm that chased them back was a visible lurch over the cube.
# GravityFeedforward: a joint parked at its target (_stop_slider_velocity_locked) gets its Goal_Position past the target
# by the sag its gravity torque predicts at the goal pose (GravityTorques, GravityPointMasses, plus GravityHeldKg at the
# tool while the jaws hold something), so it rests on the target instead of below it.
# HoldIntegral: a holding arm joint parked that way that rests HoldIntegralMinErrorRaw or more off its target has its goal
# offset stepped HoldIntegralStepRaw toward it every HoldIntegralPeriodS, the whole offset kept within HoldOffsetLimitRaw;
# while it rests within HOLD_SETTLED_BAND_RAW the integral owns it: no hold re-arm, and a route counts it arrived. A new
# target restarts the integral at 0. Never the gripper, never during a calibration or hand guiding.
# Everything that judges a joint (reached, the stall trip, the hold drift fault, route exit, the UI) still compares its
# present position with its TRUE target (target_raw); only the Goal_Position register carries the offset.
# Each flag off restores the behaviour before them exactly.
GravityFeedforward = True
HoldIntegral = True
# gravity-ff-v3 (ParkGoalOffset): a park on its target holds where the joint stopped (within the tolerance) plus the
# feedforward, and the integral walks it in, instead of jumping there (Aaran's "one singular jerk"). Off: v2's park.
ParkWhereStopped = True
# Reported in /health and the state, so a bridge that offsets its hold goals can be told apart.
GravityFfVersion = "gravity-ff-v3"
# TUNABLE: the arm's point masses (kg, centre in cm in the link's own frame, CadKinematics.Forward's Links; the link
# "tool" is the tool point, gripper_frame_link). Aaran (2026-12-16 ~21:50, verbatim): "Just estimate the weight of each link
# and stuff. I'm like 80% sure I most likely use gyroid 15% on PLA Plus for all the plastic." A printed part (each CAD
# visual in AI Controlled WebApp/public/Cad/SO101Parts.glb) is PLA+ 1.24 g/cm3, a 1 mm shell over its surface plus 15 % of
# the volume inside, at its mesh's centroid; each servo is an STS3215, 55 g, at its own mesh's centroid. The soft fingers
# and tape, and the C920 wrist camera without its stand, are rough guesses (ASSUMED, not weighed). The per-joint K below
# absorbs a common scale error; these set the shape across poses. Only the links the pitch joints carry are listed.
GravityPointMasses = {
    "upper_arm_link": (("upper arm (printed)", 0.0513, (-6.06, 0.04, 1.82)),
                       ("elbow_flex servo", 0.055, (-11.26, -1.52, 1.86))),
    "lower_arm_link": (("lower arm (printed)", 0.0412, (-5.62, -0.03, 1.79)),
                       ("lower arm wrist mount (printed)", 0.0133, (-10.47, 0.43, 1.81)),
                       ("wrist_flex servo", 0.055, (-12.21, 0.52, 1.86))),
    "wrist_link": (("wrist (printed)", 0.025, (-0.04, -2.71, 1.99)),
                   ("wrist_roll servo", 0.055, (0.0, -4.28, 3.11))),
    "gripper_link": (("gripper body and fixed jaw (printed)", 0.0489, (-1.74, 0.01, -3.91)),
                     ("gripper servo", 0.055, (0.74, 0.02, -2.34)),
                     # Aaran (~22:20 local, verbatim): "The camera's center mass is at the start of where the TPU grippers
                     # are mounted, between the middle of those." The midpoint of the two soft fingers' root centres
                     # (Cad/PrepareSoftGripper.py Design: fixed root (-28, 52) mm, moving root (27, 60) mm turned to the
                     # jaw's mid opening, 54 deg URDF), in this frame through the URDF's wrist_roll_follower visual.
                     ("C920 wrist camera, no stand (mass ASSUMED)", 0.100, (1.25, -0.01, -4.5))),
    "moving_jaw_so101_v1_link": (("moving jaw (printed)", 0.0318, (0.63, -3.95, 1.9)),),
    "tool": (("soft fingers and tape (ASSUMED)", 0.010, (0.0, 0.0, 0.0)),),
}
GravityJointLinks = {
    "shoulder_lift": ("upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link", "tool"),
    "elbow_flex": ("lower_arm_link", "wrist_link", "gripper_link", "moving_jaw_so101_v1_link", "tool"),
    "wrist_flex": ("wrist_link", "gripper_link", "moving_jaw_so101_v1_link", "tool"),
}
# TUNABLE: what the jaws are assumed to hold while GraspHold (a constant: the item's weight is not measured).
GravityHeldKg = 0.03
# TUNABLE: sag in IK degrees per N cm of gravity torque in the IK angle's direction (GravityPointMasses), least squares
# through the origin over 2533 recorded rests since 2026-11-07 (training/FitGravitySag.py, 2026-12-16 22:25 local, the C920
# at the soft fingers' roots). Residual rms, raw steps, before -> after: lift 9.69 -> 6.69 (n 848; its hold_rearm rests
# 13.70 -> 6.90 mean), elbow 9.04 -> 7.16 (n 840; 13.60 -> 9.74), wrist 5.77 -> 5.74 (n 845: no gain, about 1 step of
# feedforward at most). Fit on dates before 2026-12-10 alone: 0.00660, 0.00744, 0.00159; held out from 2026-12-10, lift
# 10.04 -> 6.88, elbow 9.55 -> 7.62.
GravitySagDegPerNcm = {"shoulder_lift": 0.007006, "elbow_flex": 0.007578, "wrist_flex": 0.002225}
# TUNABLE: the hold integral's dead band, step and period (raw steps, s), and the whole offset's cap.
# v2 (2026-12-16, Test Record 5): a joint resting within SLIDER_GOAL_TOLERANCE_RAW that does not follow its goal (the lift
# held +3 and +7 steps off by friction while its goal wound 22-24 steps further and its load climbed 208 -> 304) stops
# winding after HoldIntegralStallSteps steps without coming 1 step closer, unwinds to the offset it last moved with, and
# stays there until its rest error changes by HoldIntegralWakeRaw. Past the tolerance it winds on to the cap, as in v1.
HoldIntegralMinErrorRaw = 5
HoldIntegralStepRaw = 2
# v3: every 0.25 s (was 0.5): a park now holds where the joint stopped, up to the 12-step tolerance short of its target,
# and the integral walks it the rest of the way in (8 steps/s).
HoldIntegralPeriodS = 0.25
HoldIntegralStallSteps = 3
HoldIntegralWakeRaw = 3
# Within StatusCorruptHoldDriftRaw (30, below): a goal register this far from the joint still reads as its own hold to the
# torque re-assert checks.
HoldOffsetLimitRaw = 30


def GravityTorques(Geometry: dict, Angles: dict[str, float], HeldKg: float = 0.0) -> dict[str, float]:
    """Gravity's torque (N cm) on each pitch joint (GravityJointLinks) at Angles (IK degrees), signed in the direction its
    IK angle rises: every point mass it carries (GravityPointMasses), HeldKg at the tool point (gripper_frame_link)."""
    Links, Frames = Cad.Forward(Geometry, Angles)
    Links = dict(Links, tool=Links[Cad.Model["ToolLink"]])
    Directions = Geometry["CadAlignment"]["Direction"]
    Torques = {}
    for Joint, Carried in GravityJointLinks.items():
        Axis, Origin = Frames[Joint][:3, 2], Frames[Joint][:3, 3]
        Weights = [(Kg, Links[Link] @ np.array([*Centre, 1.0])) for Link in Carried for _, Kg, Centre in GravityPointMasses[Link]]
        if HeldKg > 0:
            Weights.append((HeldKg, Links["tool"][:, 3]))
        Torque = sum(float(np.dot(np.cross(Where[:3] - Origin, (0.0, 0.0, -9.81 * Kg)), Axis)) for Kg, Where in Weights)
        Torques[Joint] = Torque / Directions[Joint]  # URDF angle = reference + Direction * IK angle
    return Torques
# v2-confirmed (2026-10-12): a protection reading acts only once it persists. One missed temperature reply, or one status
# reply reading torque off, a fault bit or telemetry no servo can report, coasted a healthy arm (16:17:25, 16:32:43);
# each is now read again first, and the tolerated ones go to bridge_events.jsonl as protection_glitch (MotorProtection.md).
# 2026-10-22: a corrupted status reply (ServoTelemetryImpossible) never latches on its own, even repeated: a protection_glitch,
# and the joint's position decides (StatusCorruptHoldS). The string stays as the page checks it (App.tsx).
# protection-confirmed-v3 (BridgeVersion, 2026-10-22 review round 1): no single reply anywhere stops the arm. A corrupted
# status streak (CorruptStatusPersists) confirms over time and over independent reads: torque re-read on its own and
# re-asserted, a lost hold judged against where the streak began, a grasp or a route bounded by StatusCorruptHoldS, every
# streak by StatusCorruptMaxS; over-limit temperatures persist ProtectionHotConfirmS; ReadEveryJoint re-reads status.
# Review round 3: torque read off on a joint's own re-reads stays a restart check until its Lock reads 1 (a goal write
# energised a restarted servo and hid it); the cap counts a chain of streaks; only corrupt-looking temperatures are left out
# of the hot count; a fault reading with an unanswered one confirms nothing; ReadEveryJoint re-reads an unanswered torque or
# status read; a re-assert's goal is a confirmed position re-read.
# Review round 4: while a restart check is pending nothing moves unsupervised (a route holds, a correction is stopped).
# Review round 5: that hold, run in the burst's own frame, tolerates one garbled read-back or one failed write on a joint
# whose replies read corrupted (re-read twice / written again, a protection_glitch); both re-reads disagreeing still coast.
# Review round 6 (protection-confirmed-v3.1): a velocity mode read is never outvoted by one re-read garbled to position; a
# routed joint read off its route is read again twice before it latches (RouteExitConfirmed); a suspect grasping gripper's
# squeeze is tolerant too.
ProtectionVersion = "auto-coast-v2-confirmed"
# Conservative software limits, additional to the servo's firmware protection.
ProtectionTemperatureC = 60
ProtectionRearmTemperatureC = 55
# 3.0 s since 2026-10-12 (was 2.0). The servos' own overload (over 80 % output while not moving for Protection_Time,
# then 20 % output) and overcurrent (2.0 A for 2 s, torque off) act on a hard stall about 2 s in either way, and the
# 60 C limit is polled throughout; see MotorProtection.md, Confirmed readings.
ProtectionStallSeconds = 3.0
# RISK-SCALED PROTECTION (Aaran 2026-12-14: with no pre-emptive contact refusals, "if that risk score is decently high, make
# it more likely to hit emergency stop once the motor is detected fault"): while a CLANCY QUICK route leg whose contact
# risk is RouteRunner.RiskSensitiveAt or more runs (self.RouteContactRisk), an arm joint (not the gripper: its grasp stall
# is a grasp) with no progress for RiskStallSeconds while still more than RiskStallMinRaw steps short of its target trips
# the same protection (coast) the 3 s stall does. ContactStop's figures: no free route went 0.66 s without that progress
# while more than 40 steps short; nearer the end (stiction while settling) is left to the normal 3 s rule.
RiskStallSeconds = 1.0
RiskStallMinRaw = 40
# An arm joint this close to its target never counts as stalled (the gripper keeps its own 30-step rule): live 2026-12-16
# 05:07:05 the shoulder lift, lifting a held paper ball at far reach on the ~9 V supply, sagged 34 steps short of its target
# and the 3 s stall trip coasted the arm ("it may be physically blocked"; Aaran: there was no actual fault). The servo's own
# position hold keeps pulling it there; overload, temperature and lost feedback still trip as before, and a joint blocked
# farther out still trips.
StallNearRaw = 80
# JAWS WHILE MOVING (BlendGripper): the share of a route's last stage the jaws open over (a release), or of its first stage
# they close over (the way back after one).
GRIPPER_BLEND_FRACTION = 0.4
# Present_Temperature polls of one joint that may fail in a row before protection trips, while its position still reads:
# 2 at the 0.25 s poll is at most about 0.5 s without a temperature, which takes minutes to change. A joint whose
# position fails too trips at once, as before.
ProtectionFeedbackMisses = 2
# An over-limit temperature trips only once every poll has read it over the limit (each confirmed by its re-read) for this
# long: one corrupted reply, or one plus a missed re-read, coasted a healthy arm (an 83 C byte on a 28 C servo; 90 C in the
# 2026-10-22 corruption). Real heating takes minutes against the 22 C margin to 60 C, which itself sits under the servos'
# own overheat unload, so 1 s (4 polls) gives nothing up. A poll gap over ProtectionHotGapS starts the count again.
ProtectionHotConfirmS = 1.0
ProtectionHotGapS = 0.75
# An over-limit poll that looks like the corruption itself is left out of that count (neither counted nor restarting it,
# review round 3 finding 2): a read and re-read more than ProtectionTemperatureAgreeC apart, or, while the joint's status is
# in a corrupted streak, ServoHotC or more (the 2026-10-22 replies read 89-90 C; a real reading that hot is the servo's
# own overheat protection's to act on). A steady plausible over-limit reading counts whatever the status reads: a whole
# streak discounting it hid a real 65 C for as long as the status kept reading corrupted between clean frames.
ProtectionTemperatureAgreeC = 3
# A status reply whose telemetry no servo can report, or whose telemetry did not read in full, is a corrupted reply
# (CorruptStatusReply, ServoTelemetryImpossible): Present_Load beyond its 0-1000 magnitude, or a supply under 6.0 V with
# 85 C or more. A supply over the STS3215's 14.0 V rating is a value a servo can report (one byte of dV, up to 25.5 V): a
# real over-voltage, latched like any fault bit once the re-read confirms it (until review round 1 it read as corrupted
# and, with the joints holding, never latched).
ServoLoadMaximum = 1000
# The gripper's Present_Load, read about this often while torque is on (SampleGripperLoad): a hint for the model whether
# the jaws hold something (Aaran 2026-12-04: "use pressure sensing on the gripper ... to give a data point on whether it
# is likely holding something"). Never a gate on any motion.
GRIPPER_LOAD_EVERY_S = 0.25
ServoVoltageRangeDv = (60, 140)
ServoHotC = 85
# Corrupted status replies come in streaks per joint (CorruptStatusPersists): frames whose readings include a corrupted
# one, a gap over StatusStreakGapS (about 7 frames) starting a new streak; a clean reading, Hold, Coast, Stop, a fault,
# the emergency stop, a disconnect or the end of hand guiding ends it. 2026-10-22 two corrupted replies in a row (load
# 64001, 0 V, 90 C) ended a task with every joint exactly on its target. Within a streak:
# - a route is held where it is (HoldRoute), and a gripper holding an object (GraspHold, whose position cannot show a
#   lost grip) latches, once the streak has lasted StatusCorruptHoldS;
# - a holding joint latches once it has moved StatusCorruptHoldDriftRaw further from its hold point than it was when the
#   streak began, on two frames in a row: above the 12-step deadband where an ordinary hold correction starts;
# - torque read off (bit 7: Torque_Enable is its own register, read before the telemetry) is read again on its own,
#   re-asserted once with a goal write at the joint's present position where that is safe, and latches once it has
#   stayed off on those re-reads for StatusTorqueOffConfirmS;
# - every streak latches once it has lasted StatusCorruptMaxS, whatever the position: 5 s is 150 frames of corrupted
#   replies, against the longest on record of 2, and bounds how long a fault the corruption hides (an over-voltage or a
#   fault bit the bridge cannot read) goes unlatched to seconds; the servos' own unload protections act regardless, and
#   heating takes minutes. The cap counts a chain of streaks, not only an unbroken one (review round 3 finding 2): a clean
#   frame ends a streak, but the chain goes on until the joint has read clean for StatusCorruptChainGapS, and it latches
#   past StatusCorruptMaxS once corrupted frames are at least half of its frames in the last StatusCorruptMaxS.
#   Corruption on most frames with a clean one between never reached the cap; a rare corrupted frame (the 2026-10-22
#   burst was 2) leaves most frames clean, and a fault shows on those.
# A pair of one fault reading and one failed (unanswered) reading confirms nothing either (review round 3 finding 3): it
# goes to the streak, as a corrupted one does, so a fault bit is confirmed by a plausible reading in a later frame.
StatusStreakGapS = 0.25
StatusCorruptHoldS = 2.0
StatusCorruptHoldDriftRaw = 30  # as SerialLinkHoldDriftRaw: a holding joint unwatched must stay within it
StatusTorqueOffConfirmS = 0.3
StatusCorruptMaxS = 5.0
StatusCorruptChainGapS = 1.0
# Torque re-assert: the goal is the joint's position re-read on its own twice, each within StatusReassertAgreeRaw of the
# other and of the frame's reading, and within StatusCorruptHoldDriftRaw of where the streak began, its hold point or its
# target (review round 3 finding 5: one corrupted Present_Position read, 28 on a pan at 3479, was written as the goal).
StatusReassertAgreeRaw = 8
# Restart check (review round 3 finding 1): torque read off on a joint's own re-reads during a streak is remembered
# (StatusRestartChecks) until its Lock, read on its own twice once torque reads on again, reads 1. A restarted servo keeps
# Lock 0 (only the bridge writes it, at Hold and connect), so a goal write that energised it (a hold correction, a route,
# Stop) no longer hides the restart: Lock 0 twice latches. A check whose Lock reads neither way for StatusRestartConfirmS
# latches too. Meanwhile nothing moves unsupervised (review round 4): a route or other timed motion is held where it is
# (HoldRoute, the streaks kept), and a hold correction streaming into that joint is stopped with one Goal_Speed write
# (StopForRestartCheck: 0 when Operating_Mode reads velocity twice, else 1), its stream kept to resume once the check ends.
# Skipping its writes alone left a velocity-mode joint running at its last Goal_Speed for up to the check's length.
StatusRestartConfirmS = 1.0
# Clean torque re-assert (clean-reassert-v1, 2026-11-13). Four times (2026-11-11 16:10:01 pan, 16:10:27 elbow; 2026-11-13
# 22:42:26 lift, 22:42:43 pan) a joint's Torque_Enable read 0 twice in a row with telemetry a healthy servo reports
# (status bits 0, load 0, about 9.0 V, 27 C, Lock 1, no bus failure), each in the control frame after
# _stop_slider_velocity_locked switched that joint from velocity to position mode. The bridge never wrote Torque_Enable 0
# and no protection bit was set, yet the confirmed reading latched and AutoCoast dropped all six joints. What clears the
# torque inside the servo is not known: the Operating_Mode write itself, or a reset from the stop's lurch.
# Now a confirmed reading of exactly "torque off" is re-asserted instead (ReassertCleanTorqueOff): the joint's registers
# 0-70 are read in one block first and kept in the record (Goal_Speed, Acceleration, Goal_Position, Lock and Operating_Mode
# retained or reset tells the two mechanisms apart next time), then Goal_Speed (the hold's profile), Goal_Position at the
# joint's confirmed present position, Torque_Enable 1, and Torque_Enable read back. Read on: a torque_reasserted record,
# the joint holds where it is, and a route or other timed motion is stopped holding (HoldRoute) for the page or the AI to
# plan again from where the arm is. It latches and coasts as before when the torque stays off, Lock reads 0 (a restart),
# any other status bit is set, the joint is streaming or not in position mode, its position does not confirm, or it is
# the joint's third drop within TorqueReassertWindowS. Never during Coast, the emergency stop, hand guiding, a disconnect
# or a latched fault: torque is meant to be off there. The corrupted-reply streak's own re-assert (StatusTorqueOff) is
# unchanged. Reported in /health and the state, so a bridge that still coasts on a clean torque-off can be told apart.
# clean-reassert-v2 (2026-11-18 20:20:51, the tape measure grab): the gripper's torque dropped the same clean way 45 ms
# after its grasp hold (HoldGrasp, a velocity -> position switch), and the re-assert refused it: "its position did not
# confirm (read 662, re-read 679 and 679)". Unpowered, a gripper that was squeezing an object is pushed open by the object
# and the soft pads at once (Present_Speed 750 in its register block), so its frame reading and re-reads differ by the
# rebound, and its retained goal (the squeeze, 645) is that far from where it then is: the whole arm coasted mid-grasp.
# Now a gripper in a grasp hold (GraspHold) is re-asserted after such a rebound (GripReboundRaw): its two re-reads agree
# (StatusReassertAgreeRaw; one more pair is read while the jaws still settle), they lie on the open side of the frame's
# reading and of its hold point by at most GripperReboundMaxRaw, and its retained goal is the hold's squeeze. The goal
# written is that squeeze (SqueezeGrasp's, from the hold point): the jaws close back onto the object at the grip's
# Torque_Limit, still in its register, as they held it. Everything else is as v1: any status bit, Lock 0, the third drop
# in TorqueReassertWindowS, a stream or velocity mode, a jaw that moved toward closed or past the bound, re-reads that
# disagree, latch and coast as before; every other joint keeps v1's position check unchanged.
# clean-reassert-v3 (2026-11-22): all 75 recorded drops (torque_reasserted / torque_not_reasserted in bridge_events.jsonl)
# came right after _stop_slider_velocity_locked's park, with the same registers each time: Hardware_Error_Status 0, Lock 1,
# Operating_Mode 0, load and current 0, 23-34 C, about 9 V, Goal_Speed and the hold goal (and a gripper's Torque_Limit)
# retained, the last write 19-45 ms earlier. The servo's firmware switches its own torque off on that park; the third one
# in 60 s latched and coasted the arm, mostly on shoulder_lift, and ended the task. Now:
# - the park reads Torque_Enable back once it is done (ReassertParkTorqueOff); read off with that signature (status 0, Lock
#   1 on its own re-reads, under ProtectionTemperatureC, supply in ServoVoltageRangeDv, position mode, not streaming, the
#   park's goal and speed still in the registers) and torque meant on (no Coast, emergency stop, hand guiding, fault, trip
#   or disconnect), Goal_Position is written at the hold goal, Torque_Enable 1, and read back: torque_park_reasserted;
# - a drop the frame's status check catches instead (it came after the park's read-back) whose registers still hold that
#   park's goal and speed, within TorqueParkSignatureS of it, does not count toward TorqueReassertLimit: it has its own
#   TorqueParkReassertLimit per TorqueReassertWindowS, shared with the park's own re-asserts, past which it latches as before.
# Every other drop keeps the 2-per-60-s limit; every refusal of v1/v2 (status bits, Lock 0, stream, mode, position) holds.
TorqueReassertVersion = "clean-reassert-v3"
GripperReboundMaxRaw = 150
TorqueReassertLimit = 2
TorqueReassertWindowS = 60.0
# A drop read this soon after the joint's park has the park's signature (about three control frames at 30 Hz).
TorqueParkSignatureS = 0.1
# Park-signature drops re-asserted per TorqueReassertWindowS (the park's own and the frame's) before the next one latches.
TorqueParkReassertLimit = 30
# The registers kept with a clean torque-off: 0 up to Present_Current (69-70), one READ (FeetechMotorsBus.ReadRegisters).
TorqueSnapshotRegisters = 71
# MotionPreflight reads a joint whose status reads corrupted again, up to StatusPreflightReads fresh pairs
# StatusPreflightIntervalS apart (about 0.2 s under the motor lock, the arm holding still), before refusing the move.
StatusPreflightReads = 5
StatusPreflightIntervalS = 0.04
# A control frame that starts this long after the last one ended trips protection while anything moves:
# a joint in velocity mode keeps its last speed meanwhile, unsupervised (the servos have no host timeout).
# An arm holding still (every joint in its servo's own position hold) is read again instead, and goes on
# holding when every joint agrees (ResumeAfterControlDelay): 2026-10-04 23:11:14 a 1.56 s delay with
# nothing moving coasted the arm, extended over the desk, and it dropped.
ControlHeartbeatLimitS = 0.75
# How long the plain-words note about such a delay stays as the bridge status.
ControlDelayNoteSeconds = 20.0
# Reported in /health and the state, so a bridge still coasting a still arm on a late frame can be told apart.
HeartbeatVersion = "held-still-v1"
# Control-loop stalls (2026-10-07 audit L3/S1: 1.1-1.7 s stalls recurred with nothing moving, cause unknown).
# A frame that starts this long after the last one ended, or that itself runs this long, is recorded as
# control_stall in bridge_events.jsonl with what it waited for: the motor lock (and who held it, how long),
# the frame's own steps, and the CPU or interpreter otherwise. Diagnostics only: no command changes.
ControlStallLogS = 0.3
# A motor-lock hold longer than this outside the control thread is remembered (InstrumentedLock.Holds).
ControlLockHoldNoteS = 0.05
# With no frame finished for this long, the running server dumps every thread's stack (faulthandler, which
# works even while another thread holds the interpreter lock) to captures/<date>/recording/control_stalls.log.
ControlStallDumpS = 0.5
# Off unless SO101_STALL_DUMPS=1 (2026-11-22): faulthandler's watchdog thread reads the other threads' frames without
# the interpreter lock, so a stall that ends while it writes frees a frame it is reading, and the bridge dies with an
# access violation in python312.dll (dump_frame). The crashes of 11-18 (x3), 11-20 and 11-22 each cut a dump off
# mid-line. The control_stall records in bridge_events.jsonl stay on either way.
ControlStallDumpsOn = os.environ.get("SO101_STALL_DUMPS", "0") == "1"
# A native crash (an access violation, an abort) writes every thread's stack here, beside api-error.log
# (faulthandler.enable, EnableCrashStacks): the next one names the code it died in.
BRIDGE_CRASH_LOG = BACKEND_ROOT.parent / "AI Controlled WebApp" / "bridge_crash.log"
# A motion asked for while the depth camera opens (1-7 s with the interpreter lock held: the control loop freezes)
# waits this long, off the motor lock, for the open to finish; then it is refused (BridgeController.WaitForCameraOpen).
CameraOpenWaitS = 10.0
# hold-v3: Hold holds every joint where it is, also outside its slider limits; a limit edit never moves a joint;
# a route stopped by a changed scene or configuration holds instead of coasting (2026-10-07 audit H1-H3, M8).
# hold-v4: a joint held in the middle of its excluded window reads its jitter there as jitter (not a turn); a stop that
# holds where it is keeps a grasp's squeeze; a POST /motion command that arrived before a Stop is cancelled by it
# (2026-10-08 safety review).
SafetyVersion = "hold-v4"
# Scene-bound motion: a measured scene that changes or expires mid-route stops the route holding; Home and manual
# moves are never scene-bound (2026-10-07 audit H1, M1, M10).
SceneVersion = "scene-hold-v1"
# The camera checked against the gripper tip with no calibrated desk in view (RobotReference.py); an "assumed"
# camera keeps the [UNRELIABLE] tag and the scene tripwire (Aaran's decision, 2026-10-07 audit IH1).
# robot-witnesses-v2 (2026-10-25): the basket rim decides beside the tape (either off past its limits blocks), a desk in view
# that disagrees is decided by both (nothing assumed there), and a fully verified desk pass records the rim.
RobotReferenceVersion = "robot-witnesses-v2"
# Who may use the bridge (RemoteAccess.py): this PC as before, other devices with the remote password, other sites'
# pages never; a connect from another device, or after a deliberate disconnect, only on a Connect click (2026-10-07
# audit 2 H2, M2; Aaran's decision 2).
AccessVersion = "remote-password-v1"
# Hand guiding (docs/HandGuide.md): the shoulder, elbow and wrist carry their own weight and every joint gets a little
# help in the direction the hand moves it, from a 100 Hz guide loop of its own (HandGuide.py, GuideBus.py). Any fault
# while guiding makes the whole arm go limp (Aaran's decision D1, 2026-10-10); Hold here holds it where it is.
HandGuideVersion = "guide-v1"
HandGuidePeriodS = 0.01
HandGuideStatusEvery = 4          # the torque and Lock read-back (regs 40..55), every 4th cycle
HandGuideOwnerGoneS = 3.0         # the page that started it silent this long (closed, or a phone asleep): Hold here
HandGuideHeartbeatS = 0.15        # the supervisor: the guide loop's last cycle older than this, or the loop gone: limp
HandGuideStillSteps = 2           # entry: every joint within this many steps...
HandGuideStillS = 0.5             # ...over this long (the motion trace)
HandGuideGuardPadDeg = 3.0        # the collision guard band: the measured pose, every joint padded by this
HandGuideNoStallS = 10.0          # entry refused within this long of a control stall or delay
HandGuideProfileRestoreS = 0.1    # a holding exit writes Goal_Speed 0 (the preload lands at once); the profile after this
HandGuideCalibrationFile = "hand_guide_calibration.json"
# The bridge's code contract with the page as a whole (BridgeVersion.json, which the page and RestartBridge.ps1 read
# too): 2026-10-06 the bridge ran 8f4d27a for a day under HEAD's page, and every older version string matched.
BridgeVersion = str(json.loads((Path(__file__).resolve().parent / "BridgeVersion.json").read_text(encoding="utf-8"))["Version"])
# Two arms (2026-11-17, SecondArmController): the state carries "arms" and commands take "arm". A page sends a command
# with "arm" only to a bridge that reports this: an older bridge would run it on the primary arm.
TwoArmVersion = "two-arms-v1"
# Each arm's setup the same way (2026-11-18, .claude/TwoArmUi.md): the state's "arm_setup" (the primary arm's servo
# offsets, read at connect) and each arm's setup checks, Hold refused while an arm's offsets are not 0 (HoldBlock), and
# zero_servo_offsets (ZeroServoOffsets). The page offers the zeroing only to a bridge that reports this.
ArmSetupVersion = "arm-setup-v1"
# Each arm's Cartesian target (2026-11-18, Aaran: "it will switch between each arm as I switch between which arm I'm
# controlling"): another arm takes set_target, toggle_elbow and send_ik (a tip move in its own model frame, through its own
# zero pose, limits, mount, collision world and every motion gate), POST /ik/preview takes "arm", and its ArmState carries
# "ik" (its target, elbow, tip and IK limits). The page offers another arm's target only to a bridge that reports this.
ArmIkVersion = "arm-ik-v1"
# What velocity mode does with register 31, measured on the right arm on 2026-09-12 (servo_offset_zeroing_backup.json):
# kept in every zeroing backup, so each one says why it was done.
OffsetFinding = ("Feetech STS3215 firmware 3.10 reports Present_Position = encoder - Position Correction (register 31) in "
                 "position mode but the raw encoder in velocity mode. The bridge streams motion (and Hold's sag corrections) "
                 "in velocity mode, so every mode switch looked like a jump of the offset and the controller chased it "
                 "(the right arm, zeroed 2026-09-12; the left arm moved on Hold, 2026-11-18).")
# A gripper closing on an object stalls there by design: that is the grasp. A
# commanded close that moves nothing else becomes a grasp hold after this long
# without progress, instead of a stall trip that coasts the whole arm: the jaws
# hold in position mode GRIPPER_GRASP_SQUEEZE_RAW steps past where the object
# stopped them, a bounded squeeze rather than a velocity stream at full torque.
# The squeeze stays inside the tracking allowance every route certifies
# (JointTrackingAllowanceRaw, 16), so an object slipping out mid-route never
# takes the jaws off the checked route. Fraction 0 is closed (the app's
# target_fraction 0.0).
GRIPPER_GRASP_STALL_SECONDS = 0.5
GRIPPER_GRASP_SQUEEZE_RAW = 8
# THE BOTTLE DEMO'S SQUEEZE (BottleDemoRun.py; Aaran 2026-11-17: "full-torque squeeze only during each twist, stall/heat
# protection on"). While the left jaws twist a cap and the right jaws keep the bottle from turning, a gripper holding what
# it closed on (GraspHold) presses DemoSqueezeRaw steps past its jaws instead of GRIPPER_GRASP_SQUEEZE_RAW, at
# Torque_Limit DemoSqueezeTorqueLimit: 780 of 1000, the most the servo holds without its own overload protection acting
# (over 80 % output while not moving for its Protection_Time, about 2 s: it then drops to 20 % output, the grip lets go,
# and the bridge latches the overload, MotorProtection.md). A twist takes longer than 2 s, so 1000 would end every one
# in a fault. About 22 N at each jaw against the grasp hold's 2 N. It ends with the twist (SetGraspSqueeze off), on any
# Stop, Hold, Coast or fault, and on its own after DemoSqueezeMaxS; it starts only with the gripper under
# DemoSqueezeMaxStartC (the 60 C trip is unchanged).
DemoSqueezeRaw = 120
DemoSqueezeTorqueLimit = 780
DemoSqueezeMaxS = 15.0
DemoSqueezeMaxStartC = 50
# A tip move (send_ik) may carry a gripper target that opens the jaws: the app's
# chained "gripper_before" open. One route then opens the gripper while the arm
# moves (BlendGripperIntoRoute) instead of a gripper move, a settle, and a second
# route that the still-settling gripper could refuse (2026-10-03 14:46: 3 steps of
# gripper creep during planning refused the tip move). The jaws reach the target
# this far through the arm's route time, later only when the gripper's own speed
# ceiling needs longer, at the latest on arrival. The app reads the version.
GRIPPER_WITH_TIP_OPEN_BY = 0.5
GripperWithTipVersion = "open-while-moving-v1"
# Routes planned ahead (PrePlanIk, POST /ik/preplan): once the page's target settles, the bridge plans its send_ik
# route from where the arm is, with no motion and no writes, and keeps it keyed by everything the route depends on
# (RoutePlanKey). A send_ik that matches, from where the arm still is, starts that route without planning, through
# every check a freshly planned one passes. The page pre-plans only when the state names this version.
RoutePrePlanVersion = "preplan-v1"
PREPLAN_KEEP = 2
# How long a send waits for a matching pre-plan still under way before it plans for itself (a route plans in 0.2 s to
# a few seconds; ROUTE_PLAN_SECONDS bounds the slowest search).
PREPLAN_WAIT_S = ROUTE_PLAN_SECONDS + 6.0
# How far (encoder steps, any joint) the arm may be from a pre-plan's start for a send to use it: MovedDuringPlanning's.
PREPLAN_START_TOLERANCE_RAW = 2
# Home's route planned ahead the same way (PrePlanHome, POST /home/preplan): while an arm holds still, the page asks for
# the route a Home press would take from there (it asks again every couple of seconds: planned already, the answer comes
# at once). The press starts it without planning, through every check a freshly planned Home passes, when it was planned
# for this very Home (HomePlanKey) from where the arm still is; else it plans as it always did. The page asks only when
# the state names this version.
HomePrePlanVersion = "home-preplan-v1"
# A Home pre-plan that failed is not planned again for this long while nothing changes (the page keeps asking); then
# once more, in case what refused it has passed (a planning budget that ran out on a busy PC).
HOME_PREPLAN_RETRY_S = 30.0
# USB serial link supervision (ServiceSerialLink; MotorProtection.md "Serial link drops").
# 2026-10-01 19:07 the arm's USB adapter dropped off the bus for 23 s; the bridge never
# reopened the port and every bus call failed for 15 minutes, emergency torque-off included.
SerialLinkVersion = "reopen-v1"
# A drop shorter than this while nothing moves ends with the arm holding where it was, once
# fresh reads of every joint pass. A longer one latches a fault and the arm coasts as soon as
# the link returns. The servos keep their own position loop and firmware protection meanwhile.
SerialLinkHoldWindowS = 2.0
SerialLinkReopenIntervalS = 0.1  # reopen attempts inside the hold window
SerialLinkRetryIntervalS = 0.5   # and after it, until the port comes back
# This many drops within the window trip protection even if each one recovered: a flapping link.
SerialLinkDropLimit = 3
SerialLinkDropWindowS = 60.0
# A holding joint found farther than this from where it was before the drop did not hold still.
SerialLinkHoldDriftRaw = 30
# How long the plain-words note about a drop stays as the bridge status.
SerialLinkNoteSeconds = 20.0
# A scene-bound route starts only while its measured scene stays usable this long: twice the route's estimated
# time (RouteDuration) plus this margin. Otherwise it would stop holding part way (2026-10-07 audit H1).
SceneDispatchMarginS = 10.0
BRIDGE_EVENTS_LOG = "bridge_events.jsonl"
CONTROL_STALLS_LOG = "control_stalls.log"
# Every completed route's plan time, flying time and control frames (RecordRouteTiming), beside it.
ROUTE_TIMING_LOG = "route_timing.jsonl"
# The last cycles of each hand-guiding session, per joint what it read and was asked for: how it feels, in numbers.
HAND_GUIDE_TRACE_LOG = "hand_guide_trace.jsonl"
HandGuideTraceCycles = 3000  # 30 s at 100 Hz
TASK_OBJECT_PHRASE_MAX_CHARS = 80


def SourceHash(File: Path) -> str:
    return hashlib.sha256(File.read_bytes()).hexdigest()[:12]


# The IK solver code this process loaded. ik_solver_version is the app's
# compatibility contract and changes only with the solver's behaviour; this names
# the exact source, so /health shows a bridge still running an older
# CadKinematics.py (2026-09-29: the bridge ran HEAD's solver for hours after the
# rewrite, and nothing could tell).
IkSolverSource = SourceHash(Path(Cad.__file__))


def IkSolverSourceStale() -> bool:
    try:
        return SourceHash(Path(Cad.__file__)) != IkSolverSource
    except OSError:
        return True


def RouteCheckAnswered(Future, Deadline=None, Certified=True) -> bool:
    """Whether a check worker's answer (RouteCheckPool.Pool.Submit) came by Deadline (default the request's own)
    and certified the stage (Certified) or refused it (not Certified). Never true without an answer."""
    if Future is None:
        return False
    try:
        Answer = Future.result(timeout=None if Deadline is None else max(0.0, Deadline - time.monotonic()))
    except Exception:
        Future.cancel()
        return False
    return Answer is not None and (Answer[1] is None) == Certified


def RouteReachKey(Reach) -> tuple:
    """A waypoint reach (joint -> encoder steps; empty for none) as a key: the same reach, the same key."""
    return tuple(sorted((Name, int(Steps)) for Name, Steps in (Reach or {}).items() if Steps))


def RouteNote(Route) -> str:
    """A route's note (StartMotionRoute Note) as the end of its status, then what its check beside the other arm warned
    of (PeerRouteNotes: a close pass, a coast, an unknown or stale other arm), or nothing."""
    Notes = ([Route["Note"]] if Route.get("Note") else []) + [f"Warning: {Text}" for Text in Route.get("PeerNotes") or ()]
    return "".join(f"; {Text}" for Text in Notes)


def TaskUnderWay() -> bool:
    """The bottle demo, the wave or a skill run is under way (each drives both arms: neither may coast for the other then)."""
    return any(Runner is not None and Runner.Busy()
               for Runner in (globals().get("DemoRunner"), globals().get("WaveRunner"), globals().get("SkillRun")))


# Motion faults, protection trips and motion aborts, one JSON line each in
# captures/<date>/recording/bridge_events.jsonl beside the app's ai.jsonl. The
# state message only carries the latest, and a page reload loses its log: the
# 2026-09-29 07:57 fault ended a task and its reason was gone. The control loop
# only queues a record; a writer thread does the disk work, so a slow disk never
# delays a frame, and recording never raises.
_BridgeEvents: queue.Queue = queue.Queue()
_BridgeEventWriter: threading.Thread | None = None
_BridgeEventWriterLock = threading.Lock()


def AppendBridgeEvent(Record: dict[str, Any]) -> None:
    global _BridgeEventWriter
    try:
        with _BridgeEventWriterLock:
            if _BridgeEventWriter is None or not _BridgeEventWriter.is_alive():
                _BridgeEventWriter = threading.Thread(target=_WriteBridgeEvents, name="so101-bridge-events", daemon=True)
                _BridgeEventWriter.start()
        _BridgeEvents.put(Record)
    except Exception as Exc:
        print(f"[bridge-events] could not queue {Record.get('kind')}: {Exc}", file=sys.stderr)


def _WriteBridgeEvents() -> None:
    while True:
        Record = _BridgeEvents.get()
        try:
            Directory = SessionLog.RecordingDirectory(Record.get("t"))
            Directory.mkdir(parents=True, exist_ok=True)
            # A record may name its own log (RecordRouteTiming); faults, trips and aborts go to the events log.
            with open(Directory / Record.pop("log", BRIDGE_EVENTS_LOG), "a", encoding="utf-8") as File:
                File.write(json.dumps(Record, default=str) + "\n")
        except Exception as Exc:
            print(f"[bridge-events] could not record {Record.get('kind')}: {Exc}", file=sys.stderr)
        finally:
            _BridgeEvents.task_done()


def FlushBridgeEvents(Seconds: float = 2.0) -> bool:
    """Wait until every queued record is written (or failed); False on timeout."""
    Deadline = time.monotonic() + Seconds
    while _BridgeEvents.unfinished_tasks and time.monotonic() < Deadline:
        time.sleep(0.01)
    return not _BridgeEvents.unfinished_tasks


def _make_bus(port: str) -> FeetechMotorsBus:
    deg = MotorNormMode.DEGREES
    pct = MotorNormMode.RANGE_0_100
    return FeetechMotorsBus(
        port=port,
        motors={
            "shoulder_pan": Motor(1, "sts3215", deg),
            "shoulder_lift": Motor(2, "sts3215", deg),
            "elbow_flex": Motor(3, "sts3215", deg),
            "wrist_flex": Motor(4, "sts3215", deg),
            "wrist_roll": Motor(5, "sts3215", deg),
            "gripper": Motor(6, "sts3215", pct),
        },
    )


def _load_json(path: Path) -> dict[str, Any]:
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return data if isinstance(data, dict) else {}


PeerCoastSetting["Enabled"] = _load_json(PeerCoastPath).get("Enabled", PeerCoast.DefaultEnabled) is not False


class JsonFileCache:
    """A JSON file read off the motor lock (Refresh) and handed to its holders with no disk access (Data).

    The control stalls of 2026-10-13..25 ("the motor lock, held by asyncio_N", up to 1719 ms) were WebSocket clients'
    state snapshots reading WorkspaceFrame.json under the lock, 30 times a second each, while the recorder wrote video
    to the same disk: one stat or read that waited stalled the 30 Hz loop with it. A running route read it every frame
    too (CheckMotionRoute's ConfigurationKey). Refresh reads the file again only when its mtime or size changed; a read
    that does not parse is kept but tried again at the next Refresh.
    """

    def __init__(Self, File: Path) -> None:
        Self.File = File
        Self.Entry: tuple[Any, dict[str, Any]] | None = None  # ((st_mtime_ns, st_size) or None, data): swapped whole

    def Refresh(Self) -> dict[str, Any]:
        """Off the motor lock: the file's data, read again if it changed. Shared: never change it in place."""
        try:
            Stat = Self.File.stat()
            Stamp = (Stat.st_mtime_ns, Stat.st_size)
        except OSError:
            Stamp = None
        Entry = Self.Entry
        if Entry is None or Entry[0] != Stamp:
            Data = _load_json(Self.File)
            Entry = Self.Entry = (Stamp if Data else None, Data)  # an unparsed read: read again next time
        return Entry[1]

    def Data(Self) -> dict[str, Any]:
        """The data as last refreshed, without touching the disk (only the first use reads it). Shared: never change it."""
        Entry = Self.Entry
        return Entry[1] if Entry is not None else Self.Refresh()


WorkspaceFrameFile = JsonFileCache(BACKEND_ROOT / "WorkspaceFrame.json")
# The right arm's zero pose, for the left arm's touch calibration's fingerprint (SecondArmController.MountFingerprint).
PrimaryAlignmentFile = JsonFileCache(BACKEND_ROOT / "CadAlignment.json")
# How often the running server looks for an edited WorkspaceFrame.json (WatchFiles), page connected or not.
FileWatchS = 0.25


def WorkspaceFrame() -> dict[str, Any]:
    """WorkspaceFrame.json as last read (WorkspaceFrameFile), a copy the caller may change: no disk access, so it is
    safe under the motor lock. The running server refreshes it every FileWatchS, and each state snapshot first."""
    return copy.deepcopy(WorkspaceFrameFile.Data())


def ConfigurationText(Inputs: list[Any]) -> str:
    """BridgeController.ConfigurationKey's text of its ConfigurationInputs."""
    return json.dumps(Inputs, sort_keys=True)


def WatchFiles() -> None:
    """The running server's thread re-reading WorkspaceFrame.json when it changes, so an edit mid-route still stops the
    route holding (CheckMotionRoute) with no page connected."""
    while True:
        try:
            WorkspaceFrameFile.Refresh()
        except Exception as Exc:
            print(f"[file-watch] could not read {WorkspaceFrameFile.File.name}: {Exc}", file=sys.stderr)
        time.sleep(FileWatchS)


def _normalize_deg(angle: float) -> float:
    return (float(angle) + 180.0) % 360.0 - 180.0


def _as_int(value: Any, default: int) -> int:
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


@dataclass
class ServoRuntime:
    name: str
    present_raw: int
    target_raw: int
    range_min: int
    range_max: int
    arc_inverted: bool = False
    gui_angle_raw: int | None = None
    command_raw: int | None = None
    command_speed: int = 0
    AppliedSpeedPercent: int = 100
    last_write_s: float = 0.0
    homing: bool = False
    FeedbackOk: bool = False
    HardwareRaw: int | None = None
    Holding: bool = False
    # Squeezing an object it closed on (HoldGrasp); any new goal for this servo ends it.
    GraspHold: bool = False
    # Breakaway bookkeeping on a route (RouteBreakaway): ((route, stage, target, kind), the error it must gain 2 on, since when).
    Breakaway: tuple | None = None
    # The bounded hold chase (HOLD_SETTLE_REARMS): hold re-arms at HoldRearmTarget (a new target counts from 0), and
    # whether it has settled there (left in its position hold within HOLD_SETTLED_BAND_RAW).
    HoldRearms: int = 0
    HoldRearmTarget: int | None = None
    HoldSettled: bool = False
    # When its last hold_rearm / hold_settled records were written (rate limit), and how many were left out since.
    HoldEventTimes: collections.deque = field(default_factory=lambda: collections.deque(maxlen=HoldSettleEventsPerWindow))
    HoldEventsSkipped: int = 0
    # Its last park (_stop_slider_velocity_locked): when (time.monotonic()), and the goal (turns included) and profile
    # Goal_Speed it left in its registers (ParkDropSignature, clean-reassert-v3).
    ParkedAt: float | None = None
    ParkGoalRaw: int | None = None
    ParkGoalSpeed: int | None = None
    # Stream flight (RouteFlight "stream", _send_stream_locked): the goal (turns included) and profile Goal_Speed last
    # written while it flies a route in position mode (None: not streaming), and where it last came to rest (raw, since).
    StreamGoalHw: int | None = None
    StreamSpeed: int = 0
    StreamRest: tuple | None = None
    # Its hold goal's offset from its target (GravityFeedforward, HoldIntegral): the target it was written for (None: its
    # Goal_Position register is not target + offset, and the integral leaves it alone), the feedforward and integral parts,
    # the goal register so written (turns included) and when the integral last stepped (time.monotonic()).
    HoldOffsetTarget: int | None = None
    HoldFfRaw: int = 0
    HoldIntegralRaw: int = 0
    HoldGoalHw: int | None = None
    HoldIntegralAt: float = 0.0
    # The integral's anti-windup (gravity-ff-v2): its rest error at its last step, steps since it last came closer, the
    # offset it last moved with, and the rest error it froze at (None: not frozen).
    HoldIntegralLastError: int | None = None
    HoldIntegralStalls: int = 0
    HoldMovedOffsetRaw: int = 0
    HoldIntegralFrozen: int | None = None
    HoldIntegralNoted: bool = False  # its hold_integral record written since its last park


@dataclass
class SerialLinkState:
    """The USB serial link to the servo bus: the current drop, if any, and counts (ServiceSerialLink)."""
    Down: bool = False
    LostAt: float = 0.0  # time.monotonic() of the drop
    Error: str = ""
    MovingAtLoss: bool = False
    PositionsAtLoss: dict[str, int] = field(default_factory=dict)
    Attempts: int = 0  # reopen attempts in this drop
    LastAttempt: float = 0.0
    WindowExpired: bool = False
    Drops: collections.deque = field(default_factory=lambda: collections.deque(maxlen=50))
    DropsTotal: int = 0
    Recoveries: int = 0
    Failures: int = 0  # drops that outlasted the hold window
    LastOutageS: float | None = None
    Note: str | None = None  # what happened, in plain words (LiveStatus)
    NoteAt: float = 0.0


def _NormalizePort(Port: Any) -> str:
    """Compare serial ports by substance, not spelling.

    A page refresh re-sends connect on every boot; tearing down a live,
    holding arm because of COM4 vs com4 vs an extended path spelling would
    coast the arm for nothing. Only a genuinely different port may tear down.
    """
    Text = str(Port or "").strip().upper()
    for Prefix in ("\\\\.\\", "\\??\\"):
        if Text.startswith(Prefix):
            Text = Text[len(Prefix):]
    return Text.rstrip("\\")


class InstrumentedLock:
    """The motor lock (a re-entrant lock), keeping who holds it and since when, and the long holds of late.

    For the control-stall record (BridgeController.NoteControlStall): a control frame that waited for the
    lock can say which thread held it and for how long. A hold longer than ControlLockHoldNoteS is kept in
    Holds (thread name, start and end on time.monotonic()). Costs a few microseconds per acquire.
    """

    def __init__(Self) -> None:
        Self._Lock = threading.RLock()
        Self._Depth = 0
        Self.Owner: str | None = None
        Self.OwnerIdent: int | None = None
        Self.Since = 0.0
        Self.Holds: collections.deque = collections.deque(maxlen=50)

    def acquire(Self, blocking: bool = True, timeout: float = -1) -> bool:
        if not Self._Lock.acquire(blocking, timeout):
            return False
        Self._Depth += 1
        if Self._Depth == 1:
            Self.Owner, Self.OwnerIdent, Self.Since = threading.current_thread().name, threading.get_ident(), time.monotonic()
        return True

    def release(Self) -> None:
        Self._Depth -= 1
        if Self._Depth == 0:
            Now = time.monotonic()
            if Now - Self.Since > ControlLockHoldNoteS:
                Self.Holds.append((Self.Owner, Self.Since, Now))
            Self.Owner = Self.OwnerIdent = None
        Self._Lock.release()

    __enter__ = acquire

    def __exit__(Self, *Exc) -> None:
        Self.release()

    def HeldHere(Self) -> bool:
        """Whether this thread holds the lock (then it must not start slow work, such as reading a file)."""
        return Self.OwnerIdent == threading.get_ident()

    def HoldsSince(Self, Start: float) -> list[dict[str, Any]]:
        """The long holds (and the current one) overlapping [Start, now], newest last, in plain fields."""
        Now = time.monotonic()
        Found = [(Name, Begin, End) for Name, Begin, End in list(Self.Holds) if End >= Start]
        if Self.Owner is not None:
            Found.append((Self.Owner, Self.Since, None))
        return [{"thread": Name, "held_ms": round(((End or Now) - Begin) * 1000), "ended_ms_ago": None if End is None
                 else round((Now - End) * 1000)} for Name, Begin, End in Found]


@dataclass
class HandGuideSession:
    """One hand-guiding session, or one hand-guiding calibration, while it runs (BridgeController.HandGuide)."""
    Mode: str                       # "guide", or "calibrate" (HandGuideCalibration's sweeps)
    Law: Any                        # HandGuide.HandGuideLaw, or HandGuideCalibration.CalibrationRun
    Bus: Any                        # GuideBus on the bridge's own bus
    Joints: tuple                   # the joints it drives (the gripper is kept out while it squeezes an object)
    Owner: str | None               # the page connection that started it: its heartbeats keep it going
    Access: str                     # "local" (this PC) or "password" (another device)
    Since: float                    # BridgeController.HandGuideNow() (perf_counter)
    HoldGoals: dict                 # every Goal_Position register at entry (the entry hold)
    World: Any = None               # the guard band's collision world (basket, body, camera head, rearward limit)
    Fingerprint: dict = field(default_factory=dict)
    ReferenceRaw: dict = field(default_factory=dict)
    Cycle: int = 0
    LastCycle: float = 0.0
    Misses: int = 0
    WallVerdict: tuple = (None, 0.0)
    Readings: dict = field(default_factory=dict)
    Phase: str = ""
    Notes: list = field(default_factory=list)   # what the page shows: a joint's friction help off, a warm servo
    HotSince: dict = field(default_factory=dict)  # calibration: when each joint first read at or over temp_exit_c
    Suspect: dict = field(default_factory=dict)   # calibration: (check, joint) -> bad readings in a row (persist_reads)
    StatusRecheck: bool = False                   # a torque or Lock read-back is suspect: read regs 40..55 next cycle
    Stop: threading.Event = field(default_factory=threading.Event)
    Thread: threading.Thread | None = None
    Trace: collections.deque = field(default_factory=lambda: collections.deque(maxlen=HandGuideTraceCycles))


class RouteHeld(Exception):
    """The route was stopped and the arm holds where it is, torque on: no fault (StopMotion, not latched)."""


class CorruptStatusReply(ValueError):
    """A servo status reading whose telemetry no servo can report (ServoTelemetryImpossible), or did not read in full: a
    corrupted reply, never a fault by itself (CorruptStatusPersists)."""

    def __init__(self, Text: str, Bits: int, Telemetry: dict[str, Any]) -> None:
        super().__init__(Text)
        self.Bits, self.Telemetry = Bits, Telemetry


class BridgeController:
    # Whether this arm's send_ik command takes gripper_raw, an opening its route makes on the way (GripperWithTipTarget).
    # Another arm's does not (SecondArmController.handle_command): callers that want the jaws open there move them first.
    TipMoveOpensGripper = True

    def __init__(
        self,
        home_path: Path = DEFAULT_HOME,
        limits_path: Path = DEFAULT_LIMITS,
        geometry_path: Path = DEFAULT_ARM_GEOMETRY,
        ArmId: str | None = None,
        AlignmentPath: Path | None = None,
        Mount: str | None = None,
    ) -> None:
        self.home_path = home_path
        self.limits_path = limits_path
        self.geometry_path = geometry_path
        # Which arm this controller drives (Arms.json): it connects only to that arm's USB adapter by itself, and never
        # to another arm's (ConnectRefusal). The primary arm by default: the one the whole app was built around.
        self.ArmId = ArmId or ArmPorts.PrimaryArm()
        # Arms.json as read at start: the serial-link supervisor identifies adapters with it under the motor lock (no disk).
        self.ArmsConfig = ArmPorts.LoadArms()
        self.ConnectedSerial: str | None = None
        # Its zero pose (CadAlignment): the primary arm's CadAlignment.json unless another file is named (a second arm's
        # own; SecondArmController), and the CAD mount it stands on (CollisionModel.json Mounts: "Right", "Left"). None:
        # WorkspaceFrame.json's ControlledArm, as always (ArmFrame).
        self.OwnAlignmentPath = AlignmentPath
        self.Mount = Mount
        # The other arms on the cart (the running server sets it: ArmControllers), whose poses this arm's routes are
        # checked against and which never move while this one does (PeerMotionRefusal). None: no other arm (tests, and
        # every controller built outside the running server, behave as with one arm).
        self.PeerSource: Callable[[], list[Any]] | None = None
        # The other arms' poses the route about to start was certified against (PeerPlanRefusal, then StartMotionRoute).
        self.NextRoutePeers: dict[str, dict[str, Any]] | None = None
        # What that route's check of the other arms found besides a contact (PeerRouteClash: warnings, and the other arms
        # to coast for it), carried to StartMotionRoute as NextRoutePeers is.
        self.NextRouteNotes: dict[str, Any] | None = None
        # Coasting for another arm's close pass (PeerCoast.py): a request another arm posted (its route's token; plain
        # assignment, never under two locks), taken by this arm's own control frame (ServicePeerCoast), and the coast
        # under way (whose route, since when, where every joint stood).
        self.PeerCoastRequest: dict[str, Any] | None = None
        self.PeerCoast: dict[str, Any] | None = None
        # The last route this arm started (TwoArmMotion): its token, its stage boxes (RouteEnvelopes), which of the other
        # arms' routes it was checked against, and whether it ended as planned ("Done"). Any other end (a hold, a fault, a
        # stop) leaves Done False: an arm moving beside it holds too (PeersApartConcurrent).
        self.LastRoute: dict[str, Any] | None = None
        # The bottle demo (BottleDemoRun.py): how far past its jaws a grasp hold presses (DemoSqueezeRaw while the demo's
        # squeeze is on, since SqueezeSince), the joints whose Present_Load peak a twist watches ({joint: peak}, or None),
        # solids its routes are checked against besides the other arm (the bottle, the desk: OtherArmBoxes entries), and
        # the bottle it carries (CollisionWorld's "SceneCarried", in gripper_link's frame), and how far the other arm may
        # settle beside its routes (PeerTolerances: tighter while the left works beside the right's jaws). Only the demo
        # sets them.
        self.GraspSqueezeRaw = GRIPPER_GRASP_SQUEEZE_RAW
        self.SqueezeSince: float | None = None
        self.LoadWatch: dict[str, int] | None = None
        # The gripper's last Present_Load reading (SampleGripperLoad), or None before one; when it was last read (monotonic).
        self.GripperLoad: dict[str, Any] | None = None
        self.GripperLoadAt = 0.0
        self.DemoSolids: list[dict[str, Any]] = []
        self.DemoCarried: dict[str, Any] | None = None
        self.DemoPeerTolerance: dict[str, int] | None = None
        self.lock = InstrumentedLock()
        # The measured scene the running route was certified against (BindScene/AdoptScene), only while that
        # route runs: Home, manual moves and hold corrections never use it (2026-10-07 audit M1, M10).
        self.ActiveScene: dict[str, Any] | None = None
        # A held object's envelope in gripper coordinates, kept for the next scene-bound move of a carry.
        self.SceneCarried: dict[str, Any] | None = None
        # Control-stall diagnostics (NoteControlStall): the steps of the frame running now (ms) and stalls seen.
        self.FramePhases: dict[str, float] = {}
        self.ControlStalls: collections.deque[dict[str, Any]] = collections.deque(maxlen=20)
        self._last_preview: dict[str, Any] | None = None
        self.faults: dict[str, dict[str, Any]] = {}
        self.fault_events: list[dict[str, Any]] = []
        self._refresh_count = 0
        self.last_refresh_s = 0.0
        # Each joint's position when the last control frame ended with the arm holding still, else None.
        self.HeldStillAtFrameEnd: dict[str, int] | None = None
        # Delayed control frames the arm held still through (ResumeAfterControlDelay), for review.
        self.ControlDelays: collections.deque[dict[str, Any]] = collections.deque(maxlen=20)
        self.ControlDelayNote: str | None = None
        self.ControlDelayNoteAt = 0.0
        self.bus: FeetechMotorsBus | None = None
        self.port = ""
        self.torque_enabled = False
        # The grip strength the gripper's Torque_Limit is lowered for (GripStrength.py: {"level", "torque_limit"}), from
        # the close it was asked with until the gripper next moves any other way; None: the full limit, as always before.
        self.GripStrength: dict[str, Any] | None = None
        # How the last contact advance ended (ContactStop.py, EndContactAdvance), until the next motion starts; None: the
        # arm's last motion was not one, or it was stopped some other way.
        self.ContactAdvance: dict[str, Any] | None = None
        self.status = "Bridge ready"
        self.MotionFault: str | None = None
        self.ProtectionTrip: dict[str, Any] | None = None
        # Joints a confirmed stall or overload/overcurrent stopped (RequireTripAcknowledgement), by name: no motion starts
        # until someone acknowledges it (clear_fault) or reconnects the arm. Hold does not: on 2026-11-08 23:26-23:44 the
        # wrist roll was physically blocked at raw ~2590 and Hold then the same move tripped it four times over.
        self.TripsToAcknowledge: dict[str, dict[str, Any]] = {}
        self.ProtectionTelemetry: dict[str, dict[str, Any]] = {}
        # Protection readings tolerated until confirmed (NoteProtectionGlitch): an over-limit temperature or a status reply
        # that an immediate re-read contradicted, a missed temperature reply (kept for review).
        self.ProtectionGlitches: collections.deque[dict[str, Any]] = collections.deque(maxlen=20)
        # Per joint: Present_Temperature polls failed in a row (ProtectionFeedbackMisses).
        self.TemperatureMisses: dict[str, int] = {}
        # Per joint: its streak of corrupted status replies (CorruptStatusPersists): Since, LastSeen (time.monotonic()),
        # StartRaw and the hold point it is judged against, the torque re-check's state (StatusStreakGapS).
        self.StatusCorruptStreaks: dict[str, dict[str, Any]] = {}
        # Per joint: its chain of streaks for the StatusCorruptMaxS cap (Since, LastSeen, Corrupt and Clean frames).
        self.StatusCorruptChains: dict[str, dict[str, Any]] = {}
        # Per joint: since when its torque read off on its own re-reads in a streak, until its Lock reads 1 (StatusRestartConfirmS).
        self.StatusRestartChecks: dict[str, float] = {}
        # Per joint: when (time.monotonic()) its torque was re-asserted after a clean torque-off reading, within the last
        # TorqueReassertWindowS (ReassertCleanTorqueOff: the third drop in the window latches).
        self.TorqueReasserts: dict[str, collections.deque[float]] = {}
        # Per joint: when its park-signature drops were re-asserted (ReassertParkTorqueOff, and ReassertCleanTorqueOff for
        # one with ParkDropSignature), within TorqueReassertWindowS: their own TorqueParkReassertLimit, not TorqueReassertLimit.
        self.TorqueParkReasserts: dict[str, collections.deque[float]] = {}
        # Set while Coast stops the arm just before its torque-off (toggle_torque): a park then never re-asserts torque.
        self.CoastRequested = False
        # (since, last counted) of each joint's over-limit polls (CheckMotorProtection); the joints whose last over-limit
        # poll was left out as corrupted (one protection_glitch each time that starts).
        self.TemperatureHotSince: dict[str, tuple[float, float]] = {}
        self.TemperatureDiscounted: set[str] = set()
        # Per joint: (error at the last progress, when, the target it was measured against).
        self.ProtectionProgress: dict[str, tuple[float, float, int]] = {}
        self.LastProtectionPoll = 0.0
        self.LastCoastAttempt = 0.0
        # Where RecordBridgeEvent sends each fault, trip and abort. Only the running
        # server points it at bridge_events.jsonl (_lifespan): offline imports and
        # tests trip faults on fake motors and must not write the session record.
        self.EventSink: Callable[[dict[str, Any]], None] | None = None
        # Where completed routes' timing records go (RecordRouteTiming); like EventSink, only the running server sets it.
        self.TimingSink: Callable[[dict[str, Any]], None] | None = None
        # Set by Disconnect or a page's Emergency Shutoff ({"at", "by"}), cleared only by an explicit Connect: until
        # then no page connects the arm by itself (ConnectRefusal; 2026-10-07 audit 2 M2). The running server keeps it
        # on disk (IntentSink, RemoteAccess.SaveIntent), so a restarted bridge still knows. Never under the motor lock:
        # IntentLock only keeps two disk writes apart.
        self.DisconnectIntent: dict[str, Any] | None = None
        self.IntentSink: Callable[[dict[str, Any] | None], None] | None = None
        self.IntentLock = threading.Lock()
        # The depth camera whose opens no motion may overlap (OrbbecCamera.DepthCamera's open interlock; only the running
        # server has one), and the motions being checked and planned now, during which no open starts (CameraMustWait).
        self.Camera: Any = None
        self.MotionsStarting: set[object] = set()
        # What the bridge is still starting, or None (StartupPending; only the running server sets it): no motion before.
        self.WarmUp: Callable[[], str | None] | None = None
        self.LastBridgeEvent: dict[str, Any] | None = None
        self.MotionEpoch = 0
        # Routes planned ahead of a send (PrePlanIk), newest last, at most PREPLAN_KEEP; PrePlanGeneration moves on
        # when a newer one starts or a send plans for itself, which cancels a stale one still planning.
        self.PrePlans: list[dict[str, Any]] = []
        self.PrePlanGeneration = 0
        # Home's route planned ahead (PrePlanHome) is one of PrePlans too ("Home": True, at most one, beside the send_ik
        # ones); its own generation, so a new manual target's pre-plan does not cancel it while it plans, nor it that.
        self.HomePrePlanGeneration = 0
        self.CalibrationPlans: dict[str, dict[str, Any]] = {}
        self.CalibrationActive = False
        self.CalibrationPrepareToken: str | None = None
        self.MotionDeadline = 0.0
        self.MotionTimeoutMs = 12000
        self.MotionStartedAt = 0.0
        self.MotionSpeedPercent = DefaultMotionSpeedPercent
        # How routes fly (RouteFlights, set_motion_tuning): in memory only, so a restart is back to the defaults.
        self.MotionTuning = dict(MotionTuningDefaults)
        self.LastRouteFlight = None  # the flight the last route started with (RouteFlightFor)
        # Servo registers changed for tuning (set_servo_tuning, RAM only): joint -> register -> its value before.
        self.ServoTuningOriginals: dict[str, dict[str, int]] = {}
        self.ServoTuningNow: dict[str, dict[str, int]] = {}
        self.MotionRoute = None
        # A route stopped holding after a joint left its checked route by a little (HoldRouteExit), until it is planned
        # again from where the arm holds and carried on (ResumeRoute), or None. RouteResumeThreaded: ResumeRoute runs on
        # its own thread (tests call it themselves). RouteResumeHidden: motion epoch steps the state does not show (a hold
        # that is resumed, and the resumed route's start), so the page sees one motion; an exit that is not resumed
        # shows its stop. RouteExitNote: the status of an exit that was not resumed, (text, when, the motion epoch).
        self.RouteResume: dict[str, Any] | None = None
        self.RouteResumeThreaded = True
        self.RouteResumeHidden = 0
        self.RouteExitNote: tuple[str, float, int] | None = None
        # Diagnostics: the last 40 seconds of control frames (RecordMotionTrace).
        self.MotionTrace: collections.deque = collections.deque(maxlen=1200)
        self.MotionTraceStart = time.monotonic()
        self.HoldReturnCache = None
        self.HoldCorrectionPaused = False
        self.SerialLink = SerialLinkState()
        # Hand guiding (HandGuideStart): the session while it runs, how the last one ended, the pages' heartbeats
        # (connection id -> HandGuideNow), and the calibration file. HandGuideThreaded: the guide loop runs on its own
        # thread (tests step HandGuideCycle themselves on a simulated clock).
        self.HandGuide: HandGuideSession | None = None
        self.HandGuideLast: dict[str, Any] | None = None
        self.HandGuideOwners: dict[str, float] = {}
        self.HandGuideThreaded = True
        self.HandGuideCalibrationPath = BACKEND_ROOT / HandGuideCalibrationFile
        self.HandGuideCalibrationCache: tuple[tuple[int, int] | None, dict | None] | None = None
        self.HandGuideCalibrationResult: dict[str, Any] | None = None
        self.HandGuideRestoreSpeedAt = 0.0
        # A session wrote Acceleration 0 and its coast left it so: the next Hold writes the normal profile first.
        self.HandGuideAccelerationDirty = False

        self.home_preset = self._load_home()
        self.gui_limits = _load_json(self.limits_path)
        self.arm_geometry = load_arm_geometry(self.geometry_path)
        if AlignmentPath is not None and self.arm_geometry.get("model") == "SO101Cad":
            self.arm_geometry["CadAlignment"] = self.LoadOwnAlignment()
        self.arm_dims = arm_ik_dimensions(self.arm_geometry)
        ik_settings = self.arm_geometry.get("ik", {})
        self.ik_settings = ik_settings if isinstance(ik_settings, dict) else {}
        self.elbow_mode = str(self.ik_settings.get("default_elbow", "down"))
        if self.elbow_mode not in ("up", "down"):
            self.elbow_mode = "down"

        self.servos = self._build_initial_servos()
        current_angles = self._current_ik_angles()
        self.elbow_mode = self._current_elbow_branch(current_angles)
        zero_angles = current_angles
        self.target_cm = forward_tip_position(self.arm_geometry, zero_angles)
        self.target_wrist_pitch_deg = wrist_tip_pitch_degrees(
            self.arm_geometry,
            zero_angles,
        )
        self._target_position_changed = False
        # Its servos' Position Correction (register 31) as read at this connect (ReadServoOffsets; the second arm's
        # survey sets it before this runs), when, and the zero-pose version its last offset zeroing made stale
        # (OffsetZeroing.json, ZeroPoseStale): kept in memory, so ZeroPoseRecorded and HoldBlock read no disk.
        if not hasattr(self, "ServoOffsets"):
            self.ServoOffsets: dict[str, int | None] | None = None
        self.OffsetsReadAt: str | None = None
        Stale = _load_json(self.OffsetZeroingPath).get("StaleZeroPoseVersion")
        self.ZeroPoseStaleVersion: int | None = Stale if isinstance(Stale, int) else None

    @property
    def arm_connected(self) -> bool:
        bus = self.bus
        return bool(bus is not None and bus.is_connected)

    def _load_home(self) -> dict[str, int]:
        data = _load_json(self.home_path)
        return {name: _as_int(data.get(name), RESOLUTION // 2) % RESOLUTION for name in MOTOR_NAMES}

    # ------------------------------------------------------------------
    # Two arms on one cart (2026-11-17): this arm's own zero pose and mount, and the other arms (PeerSource)
    # ------------------------------------------------------------------

    @property
    def CadAlignmentPath(self) -> Path:
        """This arm's zero-pose file: its own, else the primary arm's CadAlignment.json (under BACKEND_ROOT when asked)."""
        return self.OwnAlignmentPath or BACKEND_ROOT / "CadAlignment.json"

    @property
    def CadAlignmentBackupPath(self) -> Path:
        return self.CadAlignmentPath.with_name(self.CadAlignmentPath.stem + "Previous.json")

    def LoadOwnAlignment(self) -> dict[str, Any]:
        """This arm's zero pose from its own file (CadAlignmentPath), or with none recorded yet a placeholder
        ("Placeholder": true, "Verified": false): the primary arm's joint directions (the same SO-101 build) and mid-range
        references, so angles can be computed but mean nothing. Nothing moves an arm on a placeholder
        (SecondArmController.MotionGate), and no other arm moves while one is connected (PeerMotionRefusal)."""
        Data = _load_json(self.CadAlignmentPath)
        if isinstance(Data.get("ReferenceRaw"), dict) and isinstance(Data.get("Direction"), dict):
            return Data
        Directions = _load_json(BACKEND_ROOT / "CadAlignment.json").get("Direction")
        if not isinstance(Directions, dict):
            Directions = {**dict.fromkeys(MOTOR_NAMES, -1), GRIPPER_NAME: 1}
        return {"Version": 0, "Verified": False, "Placeholder": True,
                "Note": "No zero pose recorded for this arm: record it (Coast, pose the arm as the CAD reference, "
                        "capture_cad_reference) before anything moves it.",
                "ReferenceRaw": dict.fromkeys(MOTOR_NAMES, RESOLUTION // 2),
                "AnchorRaw": dict.fromkeys(MOTOR_NAMES, RESOLUTION // 2),
                "UrdfAtReferenceDegrees": dict.fromkeys(MOTOR_NAMES, 0.0), "Direction": dict(Directions)}

    def ZeroPoseRecorded(self) -> bool:
        """Its zero pose is recorded, and not before its servo offsets were last zeroed (ZeroPoseStale)."""
        return not self.arm_geometry.get("CadAlignment", {}).get("Placeholder") and not self.ZeroPoseStale()

    # ------------------------------------------------------------------
    # Servo offsets (Position Correction, register 31), the same for every arm (2026-11-18: Hold on the left arm, its
    # offsets 85..2030, moved it; the right arm's were zeroed by a one-off script on 2026-09-12)
    # ------------------------------------------------------------------

    # Whether this arm's connect reads its servos itself (SecondArmController.SurveyServos); otherwise handle_command
    # reads the offsets after a connect (ReadServoOffsets).
    SurveysAtConnect = False

    @property
    def ArmDataFolder(self) -> Path:
        """Where this arm keeps its own files: a second arm's folder (Arms/<id>), the primary arm's back end/."""
        return getattr(self, "DataFolder", None) or BACKEND_ROOT

    @property
    def OffsetZeroingPath(self) -> Path:
        return self.ArmDataFolder / "OffsetZeroing.json"

    def ZeroPoseStale(self) -> bool:
        """Its zero pose was recorded before its servo offsets were zeroed: what its servos report moved by the old
        offsets, so the zero pose no longer marks the CAD reference. Recording it again (a new version) clears it. No disk."""
        Stale = getattr(self, "ZeroPoseStaleVersion", None)
        Alignment = self.arm_geometry.get("CadAlignment", {})
        return Stale is not None and not Alignment.get("Placeholder") and Alignment.get("Version") == Stale

    def ReadServoOffsets(self) -> dict[str, int | None]:
        """Every servo's Position Correction (register 31), read only, under the motor lock (None: no answer)."""
        with self.lock:
            Offsets: dict[str, int | None] = {}
            for Name in MOTOR_NAMES:
                try:
                    Offsets[Name] = int(self.bus.read("Position_Offset", Name, normalize=False, num_retry=1))
                except Exception:
                    Offsets[Name] = None
            self.ServoOffsets, self.OffsetsReadAt = Offsets, time.strftime("%Y-%m-%dT%H:%M:%S")
            return Offsets

    def HoldBlock(self) -> str | None:
        """Why Hold (torque on) is refused for this arm now, or None: a servo whose Position Correction read nonzero at
        this connect. Hold's sag corrections stream in velocity mode, which ignores register 31, so a joint jumps by its
        offset (up to about 178 degrees). A second arm also while one could not be read (its moves wait on that too); the
        primary arm, whose offsets were zeroed on 2026-09-12, only on a value read. No disk access."""
        if not self.arm_connected:
            return None
        Name, Offsets = self.Label(), self.ServoOffsets
        if Offsets is None:
            return (f"Hold refused: the {Name}'s servo offsets (register 31) were not read at connect: reconnect it. "
                    "Nothing sent.") if self.SurveysAtConnect else None
        Set = {Joint: Value for Joint, Value in Offsets.items() if Value}
        if Set:
            return (f"Hold refused: the {Name}'s servos have a nonzero Position Correction (register 31: "
                    + ", ".join(f"{Joint.replace('_', ' ')} {Value}" for Joint, Value in Set.items())
                    + "). Hold's corrections switch a joint to velocity mode, which ignores it, so the arm would jump. Zero "
                    "the offsets in its Arm setup first, then record its zero pose again. Nothing sent.")
        Unread = [Joint for Joint in MOTOR_NAMES if Offsets.get(Joint) is None]
        if Unread and self.SurveysAtConnect:
            return (f"Hold refused: the {Name}'s Position Correction (register 31) could not be read on "
                    + ", ".join(Joint.replace("_", " ") for Joint in Unread) + ": reconnect it. Nothing sent.")
        return None

    def ArmSetupState(self) -> dict[str, Any]:
        """This arm's offsets as the page shows them (the state's "arm_setup" for the primary arm): read at this connect
        (None while not connected), when, whether its zero pose is stale, and why Hold is refused (None: it is not)."""
        return {"servo_offsets": dict(self.ServoOffsets) if self.arm_connected and self.ServoOffsets is not None else None,
                "offsets_read_at": self.OffsetsReadAt if self.arm_connected else None,
                "zero_pose_stale": self.ZeroPoseStale(), "hold_block": self.HoldBlock()}

    @staticmethod
    def _WriteJson(Path_: Path, Data: Any) -> None:
        """Write Data as JSON through a temporary file, so a failed write never leaves half a file."""
        Temporary = Path_.with_name(Path_.name + ".tmp")
        Temporary.write_text(json.dumps(Data, indent=2) + "\n", encoding="utf-8")
        os.replace(Temporary, Path_)

    def ZeroServoOffsets(self, Confirm: Any) -> tuple[bool, str]:
        """Write 0 to every servo's Position Correction (register 31) that is not 0, the page's Arm setup flow for any arm
        (the right arm's was a one-off script on 2026-09-12). Safeguards, in order, nothing written until all pass:
        - Confirm is exactly "ZERO <ARM>" (typed by Aaran);
        - the arm connected, its link up, nothing moving, no hand guiding or calibration, Coast pressed and every servo's
          Torque_Enable read 0 (EEPROM is written with torque off only);
        - a backup first: the offsets, the present positions and its saved files (zero pose, Home, limits) in a new
          timestamped file in its folder (ServoOffsetZeroingBackup-<arm>-<time>.json); if it cannot be written, nothing is.
        Then each servo: Lock 0, Position_Offset 0, read back, its Lock as it was. Its Home and its own limits are shifted by
        the old offsets (mod 4096), so they stay physically where they were (as on 2026-09-12); its zero pose is marked stale
        (OffsetZeroing.json): its moves wait until it is recorded again. Nothing moves."""
        Name = self.Label()
        Expected = f"ZERO {self.ArmId.upper()}"
        if not isinstance(Confirm, str) or Confirm.strip() != Expected:
            return False, f"Type {Expected} to zero the {Name}'s servo offsets. Nothing written."
        Problem = self._ZeroingRefusal()
        if Problem:
            return False, Problem
        # Read now, before anything is written (and again under the lock just before the writes).
        Files = {"CadAlignment": _load_json(self.CadAlignmentPath) or None, "home_preset": _load_json(self.home_path) or None,
                 "gui_limits": _load_json(self.limits_path) or None}
        with self.lock:
            Problem = self._ZeroingRefusal()
            if Problem:
                return False, Problem
            Before, Positions = {}, {}
            for Joint in MOTOR_NAMES:
                try:
                    Before[Joint] = int(self.bus.read("Position_Offset", Joint, normalize=False, num_retry=1))
                except Exception as Exc:
                    return False, f"Could not read the {Name}'s {Joint.replace('_', ' ')} Position Correction ({Exc}). Nothing written."
                try:
                    Positions[Joint] = int(self.bus.read("Present_Position", Joint, normalize=False, num_retry=1))
                except Exception:
                    Positions[Joint] = None
            self.ServoOffsets, self.OffsetsReadAt = dict(Before), time.strftime("%Y-%m-%dT%H:%M:%S")
        Set = {Joint: Value for Joint, Value in Before.items() if Value}
        if not Set:
            return True, f"The {Name}'s servo offsets are all 0 already: nothing to zero."
        Stamp = time.strftime("%Y-%m-%dT%H-%M-%S")
        BackupPath = self.ArmDataFolder / f"ServoOffsetZeroingBackup-{self.ArmId}-{Stamp}.json"
        Backup = {"arm": self.ArmId, "label": Name, "changed_at": time.strftime("%Y-%m-%dT%H:%M:%S"), "port": self.port,
                  "finding": OffsetFinding, "offsets_before": Before, "present_position_before": Positions,
                  "files_before": Files,
                  "config_shift": "home_preset.json and its own gui_limits.json raw values += the old offset (mod 4096) per "
                                  "zeroed servo, so every saved pose is physically unchanged; its zero pose is marked stale "
                                  "(OffsetZeroing.json) until recorded again",
                  "restore": "write offsets_before back to register 31 (Lock 0 first, torque off), put files_before back, "
                             "and delete OffsetZeroing.json"}
        try:
            self.ArmDataFolder.mkdir(parents=True, exist_ok=True)
            self._WriteJson(BackupPath, Backup)
        except OSError as Exc:
            return False, f"Could not write the backup ({BackupPath.name}: {Exc}): nothing written to the {Name}'s servos."
        Zeroed: dict[str, int] = {}
        Failure = None
        with self.lock:
            Problem = self._ZeroingRefusal()
            if Problem:
                return False, f"{Problem} (the backup {BackupPath.name} was written; no servo was)"
            for Joint, Old in Set.items():
                try:
                    Lock = int(self.bus.read("Lock", Joint, normalize=False, num_retry=1))
                except Exception:
                    Lock = 0  # a coasting servo's (disable_torque leaves Lock 0)
                try:
                    self.bus.write("Lock", Joint, 0, normalize=False, num_retry=1)
                    self.bus.write("Position_Offset", Joint, 0, normalize=False, num_retry=1)
                    Read = int(self.bus.read("Position_Offset", Joint, normalize=False, num_retry=1))
                    if Read != 0:
                        raise ConnectionError(f"read back {Read}")
                    Zeroed[Joint] = Old
                except Exception as Exc:
                    Failure = f"{Joint.replace('_', ' ')}: {Exc}"
                finally:
                    try:
                        self.bus.write("Lock", Joint, Lock, normalize=False, num_retry=1)
                    except Exception:
                        pass
                if Failure:
                    break
            self.last_refresh_s = time.monotonic()  # (the EEPROM writes held the bus: the heartbeat counts from now)
        Shifted = self._ShiftForZeroedOffsets(Zeroed, BackupPath) if Zeroed else []
        if self.SurveysAtConnect:
            self.SurveyServos()
            self.KeepSurvey()
        else:
            self.ReadServoOffsets()
        with self.lock:
            self._read_positions_locked()
            for Servo in self.servos.values():
                Servo.target_raw = Servo.present_raw
            Done = ", ".join(f"{Joint.replace('_', ' ')} {Old}" for Joint, Old in Zeroed.items()) or "none"
            Files_ = f" {' and '.join(Shifted)} shifted by the old offsets so they stay where they were." if Shifted else ""
            if Failure:
                self.status = (f"{Name.capitalize()} offset zeroing stopped at {Failure}. Zeroed: {Done}. Backup "
                               f"{BackupPath.name}.{Files_} Check the cable, then try again.")
                return False, self.status
            self.status = (f"{Name.capitalize()} servo offsets zeroed (they were {Done}); backup {BackupPath.name}.{Files_} "
                           "Record its zero pose again now: the old one was taken with the offsets in place.")
            return True, self.status

    def _ZeroingRefusal(self) -> str | None:
        """Why the offsets may not be written now, or None (ZeroServoOffsets' safeguards: connected, link up, still,
        coasting, every servo's torque read off)."""
        Name = self.Label()
        if not self.arm_connected or self.bus is None:
            return f"Connect the {Name} first: zeroing reads and writes its servos. Nothing written."
        if self.SerialLinkLost():
            return f"The {Name}'s USB serial link is down. Nothing written."
        if self.HandGuide is not None or self.CalibrationActive or self.MotionInProgress() or self.RouteResumePending():
            return f"The {Name} is moving, guided or calibrating: stop it, then press Coast. Nothing written."
        if self.torque_enabled:
            return (f"Press Coast for the {Name} first (support it: it drops): its servos' EEPROM is written only with "
                    "torque off. Nothing written.")
        On = []
        for Joint in MOTOR_NAMES:
            try:
                if int(self.bus.read("Torque_Enable", Joint, normalize=False, num_retry=1)):
                    On.append(Joint)
            except Exception as Exc:
                return f"Could not read the {Name}'s {Joint.replace('_', ' ')} torque state ({Exc}). Nothing written."
        if On:
            return (f"Torque is still on at the {Name}'s {', '.join(Joint.replace('_', ' ') for Joint in On)}: press Coast "
                    "again. Nothing written.")
        return None

    def _ShiftForZeroedOffsets(self, Zeroed: dict[str, int], BackupPath: Path) -> list[str]:
        """After zeroing, what each zeroed servo reports moved by its old offset (position mode: encoder - offset). Its
        Home and its own limits move with it (mod 4096), so they stay physically where they were, and its zero pose is
        marked stale (OffsetZeroing.json, the version it invalidates). The files that were shifted, by name."""
        Shifted = []
        Home = _load_json(self.home_path)
        if Home:
            for Joint, Old in Zeroed.items():
                if isinstance(Home.get(Joint), (int, float)):
                    Home[Joint] = (int(Home[Joint]) + Old) % RESOLUTION
            self._WriteJson(self.home_path, Home)
            Shifted.append(self.home_path.name)
        Limits = _load_json(self.limits_path)
        Own = Limits.get("motor_raw_limits") if isinstance(Limits, dict) else None
        if isinstance(Own, dict) and any(isinstance(Own.get(Joint), dict) for Joint in Zeroed):
            for Joint, Old in Zeroed.items():
                Entry = Own.get(Joint)
                if isinstance(Entry, dict):
                    for Key in ("min", "max"):
                        if isinstance(Entry.get(Key), (int, float)):
                            Entry[Key] = (int(Entry[Key]) + Old) % RESOLUTION
            self._WriteJson(self.limits_path, Limits)
            Shifted.append(self.limits_path.name)
        Alignment = self.arm_geometry.get("CadAlignment", {})
        Version = Alignment.get("Version") if not Alignment.get("Placeholder") else None
        self._WriteJson(self.OffsetZeroingPath, {"At": time.strftime("%Y-%m-%dT%H:%M:%S"), "Arm": self.ArmId, "Zeroed": Zeroed,
                                                 "StaleZeroPoseVersion": Version, "Backup": BackupPath.name,
                                                 "Note": "Record this arm's zero pose again: it was taken before these offsets were zeroed."})
        with self.lock:
            self.ZeroPoseStaleVersion = Version if isinstance(Version, int) else None
            self._reload_persistent_data()
            if hasattr(self, "HomeSaved"):
                self.HomeSaved = self.home_path.is_file()
        return Shifted

    def MountSide(self) -> str:
        """The CAD mount this arm stands on (CollisionModel.json Mounts): its own (Mount), else WorkspaceFrame.json's
        ControlledArm, as before two arms."""
        return self.Mount or WorkspaceFrameFile.Data().get("RobotFrame", {}).get("ControlledArm", "Right")

    def ArmFrame(self) -> dict[str, Any]:
        """WorkspaceFrame() with this arm as the controlled one: the basket, body and rearward checks of its own mount."""
        Frame = WorkspaceFrame()
        if self.Mount:
            Frame.setdefault("RobotFrame", {})["ControlledArm"] = self.Mount
        if getattr(self, "RouteIgnoresBasket", False):
            Frame["NoBasket"] = True  # CLANCY QUICK /run_route moves only (RouteRunner.Basket)
        if getattr(self, "RouteContactAdvisory", False) or (not RouteRunner.ContactRefusals and not getattr(self, "ScoringFullWorld", False)):
            # No pre-emptive contact refusals anywhere while RouteRunner.ContactRefusals is False (Aaran 2026-12-16:
            # Home was refused "moving jaw could contact the basket" and left the arm over the cube): every move,
            # Home included, goes; /run_route still scores the risk. Joint limits and servo protection still apply.
            Frame["NoContact"] = True
        return Frame

    def Label(self) -> str:
        """This arm's name in sentences (Arms.json, read once: never from disk under the motor lock)."""
        Name = getattr(self, "_Label", None)
        if Name is None:
            Name = self._Label = ArmPorts.ArmLabel(self.ArmId)
        return Name

    def PeerArms(self) -> list[Any]:
        """The other arms that are connected now (PeerSource; none outside the running server)."""
        Source = self.PeerSource
        if Source is None:
            return []
        return [Peer for Peer in Source() if Peer is not self and Peer.arm_connected]

    def PeerPoses(self) -> dict[str, dict[str, Any]]:
        """Where each connected other arm stands now: its raw pose (the last read of each joint; Stale when any joint's
        feedback is not fresh now: Aaran 2026-11-18, a dropout is not a collision, so it is checked where it last stood),
        joint angles (None while it has no recorded zero pose: where it stands is unknown, Placed False), geometry, mount
        and name. Reads the other arm without its lock: one frame's values, as CameraMustWait reads them."""
        Out = {}
        for Peer in self.PeerArms():
            Servos = dict(Peer.servos)
            Fresh = all(Servo.FeedbackOk for Servo in Servos.values()) and not Peer.SerialLinkLost()
            Raw = {Name: Servo.present_raw for Name, Servo in Servos.items()}
            Placed = Peer.ZeroPoseRecorded()
            Coast = Peer.PeerCoast
            Out[Peer.ArmId] = {"Raw": Raw, "Stale": not Fresh, "Placed": Placed, "Label": Peer.Label(),
                               "Side": Peer.MountSide(), "Geometry": Peer.arm_geometry,
                               "Angles": {Name: Peer._ik_angle_from_raw(Servos[Name], Raw[Name]) for Name in MOTOR_NAMES}
                                         if Placed else None,
                               # Holding, and free of a latched fault or trip: an arm that coasts may fall.
                               "Torque": bool(Peer.torque_enabled),
                               "Fault": bool(Peer.MotionFault or Peer.ProtectionTrip),
                               # Coasting for another arm's close pass (ServicePeerCoast): that arm and its route's token.
                               "CoastFor": None if Coast is None else (Coast["By"].ArmId, Coast["Token"]),
                               # Both arms at once (TwoArmMotion): the route it runs (its token), the stage boxes it can
                               # still reach on it, which routes of the other arms it was checked against, whether it is
                               # behind its timeline, and its last route (how it ended).
                               **Peer.RouteFacts()}
        return Out

    def TwoArmMotion(self) -> str:
        """Arms.json "Motion": "concurrent" (both arms may move at once) or "one-at-a-time" (the fallback)."""
        Mode = (self.ArmsConfig or {}).get("Motion") if isinstance(self.ArmsConfig, dict) else None
        return Mode if Mode in TwoArmMotionModes else "one-at-a-time"

    def Concurrent(self) -> bool:
        return self.TwoArmMotion() == "concurrent"

    def RouteFacts(self) -> dict[str, Any]:
        """What another arm needs of this arm's route to move beside it (PeerPoses), read without the lock: one frame's."""
        Route, Last = self.MotionRoute, self.LastRoute
        Token = Route.get("Token") if Route is not None else None
        return {"Route": Token, "Reservation": self.RouteReservation(Route) if Token is not None else None,
                "CheckedAgainst": dict(Route.get("CheckedAgainst") or {}) if Token is not None else {},
                "Lag": self.RouteLagReason(Route) if Token is not None else None,
                "LastRoute": None if Last is None else dict(Last)}

    def RouteEnvelopes(self, Path, Start: dict[str, int], Tight=(), Arrive=(), Reach=None) -> list[tuple[Any, Any]]:
        """Each stage's joint box (degrees, MOTOR_NAMES order): every pose the route monitor lets the arm take on that
        stage (CheckMotionRoute: the stage's start to its goal, the waypoint reach at either end, the tracking allowance),
        plus ROUTE_EXIT_HOLD_MARGIN_RAW, the most a joint confirmed outside may stand before the arm holds. Where the
        reach depends on how the route has run (RouteDisplaced), the most it can be."""
        Tight, Arrive, Reach = set(Tight or ()), set(Arrive or ()), dict(Reach or {})
        Allowance = Collision.Model["JointTrackingAllowanceRaw"] + ROUTE_EXIT_HOLD_MARGIN_RAW
        Out, Previous, Last = [], Start, len(Path) - 1
        for Index, Point in enumerate(Path):
            Flown = Index > 0 and Index - 1 not in Tight and Index - 1 not in Arrive
            Goal = ({} if Index in Tight else dict(Reach.get(Index) or {}) if Index >= Last
                    else dict(Reach.get(Index) or dict.fromkeys(MOTOR_NAMES, Collision.WaypointReachRaw)))
            Low, High = [], []
            for Name in MOTOR_NAMES:
                Servo = self.servos[Name]
                Origin, Target = self._slider_track_pos(Servo, Previous[Name]), self._slider_track_pos(Servo, Point[Name])
                StartReach, GoalReach = (Collision.WaypointReachRaw if Flown else 0), Goal.get(Name, 0)
                Lo, Hi = ((Origin - StartReach, Target + GoalReach) if Target > Origin
                          else (Target - GoalReach, Origin + StartReach) if Target < Origin
                          else (Origin - StartReach, Origin + StartReach))
                Ends = sorted((self._ik_angle_from_track(Servo, Lo - Allowance), self._ik_angle_from_track(Servo, Hi + Allowance)))
                Low.append(Ends[0])
                High.append(Ends[1])
            Out.append((Collision.Np.array(Low), Collision.Np.array(High)))
            Previous = Point
        return Out

    def RouteEndedAsPlanned(self, Route) -> None:
        """Route reached its end (or its grasp, or its contact stop): another arm moving beside it carries on
        (PeersApartConcurrent). Every other end of a route leaves LastRoute's Done False, and that arm holds."""
        Last = self.LastRoute
        if Route is not None and Last is not None and Last.get("Token") == Route.get("Token"):
            self.LastRoute = {**Last, "Done": True}

    @staticmethod
    def RouteReservation(Route) -> list[tuple[Any, Any]] | None:
        """The stage boxes a running route can still reach: its current stage on (RouteEnvelopes, taken at its start)."""
        if Route is None or "Envelopes" not in Route:
            return None
        return list(Route["Envelopes"][Route["Index"]:])

    @staticmethod
    def RouteLagReason(Route, Now: float | None = None) -> str | None:
        """Why the running route is behind its timeline (TwoArmMotion.LagReason: its stage's expected time, set as the stage
        began), or None."""
        if Route is None or "StageStartedAt" not in Route:
            return None
        Now = time.monotonic() if Now is None else Now
        return TwoArmMotion.LagReason(Now - Route["StageStartedAt"], Route["StageExpectS"], Route["Index"], len(Route["Path"]))

    def PeerTolerances(self) -> dict[str, int]:
        """How far (steps, per joint) the other arms may settle from where this arm's route was certified against them:
        PeerToleranceRaw, or the bottle demo's tighter figures while its left arm works beside the right's jaws
        (DemoPeerTolerance: BottleDemo.DemoPeerToleranceRaw)."""
        Override = getattr(self, "DemoPeerTolerance", None)
        return {Name: int((Override or {}).get(Name, PeerToleranceRaw)) for Name in MOTOR_NAMES}

    def PeerBoxes(self, Poses: dict[str, dict[str, Any]]) -> list[dict[str, Any]]:
        """The other arms' link boxes in this arm's model frame (BasketCollision.OtherArmBoxes), each grown by
        PeerTolerances on each joint: the other arm may settle that far from where it was certified and no more."""
        Boxes = []
        Degrees = {Name: Raw * 360 / RESOLUTION for Name, Raw in self.PeerTolerances().items()}
        for Pose in Poses.values():
            if Pose["Angles"] is not None:
                Boxes += Collision.OtherArmBoxes(Pose["Geometry"], Pose["Angles"], self.MountSide(), Pose["Side"],
                                                 Degrees, Pose["Label"])
        return Boxes

    def PeerMotionRefusal(self) -> str | None:
        """Why this arm may not start a motion because of another arm, or None. One arm moves at a time: each route is
        certified against where the other arms stand, which holds only while they stand still (or, both at once, beside
        a moving arm's checked route). Not knowing where the other arm stands is no refusal (Aaran 2026-11-18: refuse
        only when sure it collides): stale feedback is checked where it last stood, and an arm with no recorded zero
        pose is not checked at all; the route says so (PeerRouteNotes)."""
        for Peer in self.PeerArms():
            if self.Concurrent():
                # Both at once (TwoArmMotion): beside another arm's checked route, never beside an arm about to start one
                # (planning: its route is not known yet, and it checks this one's), one about to carry on a held route, or
                # one moving any other way (a calibration, hand guiding, a stream that is no route).
                if Peer.MotionsStarting or Peer.RouteResumePending():
                    return (f"Cannot move the {self.Label()} yet: the {Peer.Label()} is about to move. Try again in a "
                            "moment")
                if Peer.MotionInProgress():
                    Route = Peer.MotionRoute
                    if (Route is None or Route.get("Token") is None or "Envelopes" not in Route or Peer.CalibrationActive
                            or Peer.HandGuide is not None):
                        return (f"Cannot move the {self.Label()}: the {Peer.Label()} is moving without a checked route "
                                "(a calibration, hand guiding or a stream). Wait for it to stop (or press its Stop)")
                    Lag = Peer.RouteLagReason(Route)
                    if Lag:
                        return f"Cannot move the {self.Label()}: the {Peer.Label()} is behind its route's timeline ({Lag})"
            elif Peer.CameraMustWait() or Peer.RouteResumePending():
                return (f"Cannot move the {self.Label()}: the {Peer.Label()} is moving or about to. One arm moves at a "
                        "time: wait for it to stop (or press its Stop)")
            if Peer.SerialLinkLost() or not all(Servo.FeedbackOk for Servo in Peer.servos.values()):
                # Aaran, 2026-11-18 22:10: "TS DOES NOT MATTER". A momentary feedback dropout on the other (usually
                # coasting) arm refused the right arm's moves again and again. His rule: refuse only when sure it
                # collides; this is not knowing, so it warns and the route is checked against the other arm's last pose.
                AppendBridgeEvent({"kind": "peer_feedback_stale", "arm": self.ArmId if hasattr(self, "ArmId") else "right",
                                   "peer": Peer.Label(), "note": "moved anyway, checked against its last known pose"})
            # No recorded zero pose: where it stands is unknown, which is no collision either (PeerRouteNotes warns; it
            # refused every move before 2026-11-18).
        return None

    @staticmethod
    def PeersApart(Certified: dict[str, dict[str, Any]], Now: dict[str, dict[str, Any]], When: str,
                   Tolerances: dict[str, int] | None = None, CoastFor: Any = None) -> str | None:
        """Why the other arms no longer stand where a route was certified against them (When: "while this route
        planned", "during the route"), or None: one connected or disconnected, its torque went off or it latched a
        fault, or a joint moved more than PeerToleranceRaw (Tolerances: per joint instead, PeerTolerances). Its
        feedback going stale is none of these: its last pose stands. CoastFor: (this arm, its route's token): an arm
        coasting for that very route (ServicePeerCoast) turned its torque off on purpose."""
        Tolerances = Tolerances or {}
        for Id in sorted(set(Certified) | set(Now)):
            Label = (Now.get(Id) or Certified.get(Id))["Label"]
            if Id not in Certified:
                return f"the {Label} was connected {When}"
            if Id not in Now:
                return f"the {Label} was disconnected {When}"
            Was, Is = Certified[Id]["Raw"], Now[Id]["Raw"]
            if Was is None or Is is None:
                continue  # Aaran 2026-11-18: a feedback dropout on the other arm is not a collision; its last pose stands
            # Its torque went off (Coast, a trip, the emergency stop) or it latched a fault: it may fall, at once. Not
            # when it coasts for this route's close pass: it stands on its limits, and the swing guard holds it again.
            Coasting = CoastFor is not None and Now[Id].get("CoastFor") == CoastFor
            if Certified[Id].get("Torque", False) and not Now[Id].get("Torque", False) and not Coasting:
                return f"the {Label}'s torque went off {When}"
            if not Certified[Id].get("Fault", False) and Now[Id].get("Fault", False):
                return f"the {Label} latched a fault {When}"
            for Name in MOTOR_NAMES:
                Moved = abs((Is[Name] - Was[Name] + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)
                if Moved > Tolerances.get(Name, PeerToleranceRaw):
                    return f"the {Label} moved ({Name.replace('_', ' ')} {Moved} steps) {When}"
        return None

    def PeersApartConcurrent(self, Certified: dict[str, dict[str, Any]], Now: dict[str, dict[str, Any]], When: str,
                             Mine: Any = None) -> str | None:
        """PeersApart with both arms moving at once (TwoArmMotion), for a route certified against the other arms (Certified:
        each one standing, or running a route whose stage boxes it was certified apart from) while this arm runs route Mine
        (None: not started yet, at its dispatch). Why the certificate no longer holds, or None:
        - connected, disconnected, stale feedback, torque off, a new fault: as PeersApart;
        - the other arm is behind its route's timeline (RouteLagReason): both hold;
        - it runs a route that is neither the one this was checked against nor one checked against this route;
        - its route (the one this was checked against, or one checked against this) ended other than as planned (a hold,
          a fault, a stop): both hold, as asked; or ended as planned but it stands outside that route's stage boxes;
        - standing all along: it moved more than PeerToleranceRaw, as PeersApart."""
        Tolerance = PeerToleranceRaw * 360 / RESOLUTION
        for Id in sorted(set(Certified) | set(Now)):
            Label = (Now.get(Id) or Certified.get(Id))["Label"]
            if Id not in Certified:
                return f"the {Label} was connected {When}"
            if Id not in Now:
                return f"the {Label} was disconnected {When}"
            Was, Is = Certified[Id], Now[Id]
            if Was["Raw"] is None or Is["Raw"] is None:
                continue  # as PeersApart: a feedback dropout on the other arm does not hold the route
            # In PeersApart's order: a fault that coasts the arm (a trip, a latched fault) says its torque went off; not
            # a coast for this very route's close pass (ServicePeerCoast).
            if (Was.get("Torque", False) and not Is.get("Torque", False)
                    and not (Mine is not None and Is.get("CoastFor") == (self.ArmId, Mine))):
                return f"the {Label}'s torque went off {When}"
            if not Was.get("Fault", False) and Is.get("Fault", False):
                return f"the {Label} latched a fault {When}"
            if Is.get("Lag"):
                return f"the {Label} fell behind its route's timeline ({Is['Lag']}) {When}"
            Answers = lambda Facts: Mine is not None and (Facts or {}).get("CheckedAgainst", {}).get(self.ArmId) == Mine
            if Is.get("Route") is not None:
                if Is["Route"] == Was.get("Route") or (Mine is not None and Is.get("CheckedAgainst", {}).get(self.ArmId) == Mine):
                    continue
                return f"the {Label} started a route this one was not checked against {When}"
            Last = Is.get("LastRoute") or {}
            Ran = Was.get("Route") is not None and Last.get("Token") == Was["Route"]
            if Ran or Answers(Last):
                if not Last.get("Done"):
                    return f"the {Label}'s route stopped before its end {When}"
                if Is["Angles"] is not None and not TwoArmMotion.InsideStages(Is["Angles"], Last.get("Envelopes") or [], Tolerance):
                    return f"the {Label} stands outside the route it was checked along {When}"
                continue
            if Was.get("Route") is not None:
                return f"the {Label}'s route changed {When}"
            Tolerances = self.PeerTolerances()
            for Name in MOTOR_NAMES:
                Moved = abs((Is["Raw"][Name] - Was["Raw"][Name] + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)
                if Moved > Tolerances[Name]:
                    return f"the {Label} moved ({Name.replace('_', ' ')} {Moved} steps) {When}"
        return None

    def PeerRouteClash(self, Path, Start: dict[str, int] | None = None) -> str | None:
        """The planned route's check beside the other arms, after it certified against where they stand (CAD-exact,
        ArmSurface): why it may not run, or None. Called on the planning snapshot, off the motor lock.

        Both arms at once (TwoArmMotion.RouteMeeting): each of its stage boxes beside each stage box a moving arm can still
        reach on its route; refused only where they meet in the CAD (a near miss warns). It notes which routes it checked
        against (ClashChecked), and the dispatch starts the route only beside those (PeerPlanRefusal).

        Whatever else it finds is no refusal (PeerRouteNotes, kept as PeerNotes for the dispatch): the other arm's feedback
        stale or its zero pose unknown, a near miss beside a standing arm or a moving one, and which arms to coast."""
        Peers = getattr(self, "PlannedPeers", None)
        if Peers is None:
            Peers = self.PeerPoses() if self.PeerSource is not None else {}
        self.ClashChecked = self.PeerNotes = None
        if not Peers:
            return None
        Start = Start or {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Mine = self.RouteEnvelopes(Path, Start, getattr(Path, "Tight", ()), getattr(Path, "Arrive", ()), getattr(Path, "Reach", {}))
        Moving = {Id: Pose for Id, Pose in Peers.items() if Pose.get("Reservation")} if self.Concurrent() else {}
        Near: dict[str, str] = {}
        for Id, Pose in Moving.items():
            # PeerClashBudget: a two-arm route's lockstep leg (DualRoute.py: two hands on one item, the arms close by
            # design) spends fewer subdivisions on certifying them apart; everything else the full ClashBudget.
            Reason, Close = TwoArmMotion.RouteMeeting(self.arm_geometry, Mine, self.MountSide(), Pose["Geometry"],
                                                      Pose["Reservation"], Pose["Side"], Pose["Label"],
                                                      Budget=getattr(self, "PeerClashBudget", None) or TwoArmMotion.ClashBudget)
            if Reason:
                return (f"Cannot move the {self.Label()} now: its route could meet the {Pose['Label']}'s, which is moving "
                        f"({Reason}). Wait for the {Pose['Label']} to stop, then try again. No motion sent.")
            if Close:
                Near[Id] = Close
        if Moving:
            self.ClashChecked = (Path, {Id: Pose["Route"] for Id, Pose in Moving.items()})
        self.PeerNotes = (Path, self.PeerRouteNotes(Peers, Moving, Near, Path, Start, Mine))
        return None

    def PeerRouteNotes(self, Peers, Moving, Near, Path, Start, Mine) -> dict[str, Any]:
        """What a route certified beside the other arms (Peers, as planned against) should say, and which to coast:
        {"Notes": [text], "Events": [(kind, text, details)], "Coast": {peer id: why}}. Warnings only (Aaran 2026-11-18:
        estimates and not knowing warn; only a contact in the CAD refuses)."""
        Notes, Events, Coast = [], [], {}
        for Id, Pose in sorted(Peers.items()):
            Label = Pose["Label"]
            if not Pose.get("Placed", True):
                Text = (f"the {Label} has no recorded zero pose, so where it stands is unknown and this route was not "
                        "checked against it")
                Notes.append(Text)
                Events.append(("peer_unplaced", Text, {"peer": Id}))
                continue
            if Pose.get("Stale"):
                Text = f"the {Label}'s joint feedback is not fresh: checked against where it last stood"
                Notes.append(Text)
                Events.append(("peer_feedback_stale", Text, {"peer": Id, "raw": Pose["Raw"]}))
            if Id in Moving:
                if Id in Near:
                    Text = f"passes close to the {Label}'s route ({Near[Id]}); no contact in the CAD"
                    Notes.append(Text)
                    Events.append(("peer_near_miss", Text, {"peer": Id, "moving": True}))
                continue
            Close = self.PeerNearMiss(Path, Start, Mine, Pose)
            if (Pose.get("CoastFor") or (None,))[0] == self.ArmId:
                # Still coasting for this arm's last move (PeerCoastLingerS): it coasts on through this one too.
                Coast[Id] = Close or ""
                Notes.append(f"the {Label} keeps coasting through this move")
                continue
            if not Close:
                continue
            Text = (f"passes the {Label} closer than its {PeerToleranceRaw}-step margin ({Close}); no contact in the CAD")
            Peer = next((Arm for Arm in self.PeerArms() if Arm.ArmId == Id), None)
            Why = ("coasting the other arm is turned off (set_peer_coast)" if not PeerCoastSetting["Enabled"]
                   else "it is not connected" if Peer is None else Peer.CoastRefusal())
            if Why is None:
                Coast[Id] = Close
                Text += f": the {Label} coasts for this move, and holds again where it then stands"
            elif not (Peer is not None and not Peer.torque_enabled and Why.startswith("it is already coasting")):
                Text += f": the {Label} is not coasted ({Why})"
            Notes.append(Text)
            Events.append(("peer_near_miss", Text, {"peer": Id, "coast": Why is None, "why_not": Why,
                                                     "peer_raw": Pose["Raw"]}))
        return {"Notes": Notes, "Events": Events, "Coast": Coast}

    def PostPeerNotes(self, Notes: dict[str, Any], Token: str) -> None:
        """With the lock, as route Token starts: record what its check beside the other arms warned of (bridge events),
        and ask each arm to coast for it (Notes["Coast"]: PeerCoastRequest, which that arm takes in its own control frame,
        with its own lock: never taken here)."""
        for Kind, Text, Details in Notes.get("Events") or ():
            self.RecordBridgeEvent(Kind, Text, Details={**Details, "token": Token}, Diagnostic=True)
        for Id, Why in (Notes.get("Coast") or {}).items():
            Peer = next((Arm for Arm in self.PeerArms() if Arm.ArmId == Id), None)
            if Peer is not None:
                Peer.PeerCoastRequest = {"By": self, "Token": Token, "Why": Why or None, "Carry": not Why,
                                         "At": time.monotonic()}

    def PeerNearMiss(self, Path, Start, Mine, Pose) -> str | None:
        """Whether a route certified CAD-exact beside a standing other arm (Pose) passes it closer than the check that
        refused before 2026-11-18: its link boxes grown by PeerTolerances on every joint (BasketCollision.NearMissWorld).
        The route's stage boxes (Mine, RouteEnvelopes) against that arm's grown link boxes first, all at once
        (TwoArmMotion.Meeting: apart there, apart here); then each stage as the planner certifies it. Why, or None."""
        Boxes = self.PeerBoxes({"peer": Pose})
        Low = Collision.Np.array([Box["bounds"][0] for Box in Boxes])
        High = Collision.Np.array([Box["bounds"][1] for Box in Boxes])
        Frame = self.CollisionFrame()
        # (The stage boxes are the arm's links alone: a held object goes to the full check.)
        if not Frame.get("SceneCarried") and all(
                TwoArmMotion.Meeting(TwoArmMotion.LinkBounds(self.arm_geometry, StageLow, StageHigh, Collision.Np.zeros(3)),
                                     (Low, High), 0.0) is None for StageLow, StageHigh in Mine):
            return None
        World = Collision.NearMissWorld(self.arm_geometry, Frame, Boxes)
        Previous = Start
        for Index, Point in enumerate(Path):
            Begin, End, Budget, _, _ = self.EdgeCheckArguments(Previous, Point, Budget=64)
            Reason = World.EdgeReason(Begin, End, Budget=Budget)
            if Reason:
                return f"stage {Index + 1}: {Reason.replace(' could contact the ', ' within the margin of the ')}"
            Previous = Point
        return None

    def CoastRefusal(self) -> str | None:
        """Why this arm may not coast for another arm's close pass now (PeerCoast.py), or None. Read without the lock by
        the planning arm, and again with it here when the request comes (ServicePeerCoast)."""
        if not self.arm_connected or self.bus is None:
            return "it is not connected"
        if not self.torque_enabled:
            return "it is already coasting"
        if self.SerialLinkLost() or not all(Servo.FeedbackOk for Servo in self.servos.values()):
            return "its joint feedback is not fresh"
        if (self.MotionInProgress() or self.MotionsStarting or self.RouteResumePending()
                or any(Servo.command_raw is not None for Servo in self.servos.values())):
            return "it is moving"
        if self.CalibrationActive or self.HandGuide is not None:
            return "it is calibrating or hand guided"
        if self.MotionFault or self.ProtectionTrip or self.TripsToAcknowledge:
            return "it has a fault or a trip to acknowledge"
        if self.servos[GRIPPER_NAME].GraspHold or self.SqueezeSince is not None:
            return "it is holding an object"
        if getattr(self, "NoPeerCoast", None):
            # CLANCY DUAL (RouteRunner.KeepPeersHolding): in a two-arm task the standing arm holds a bag down or the item.
            return "it holds for a two-arm task"
        if TaskUnderWay():
            return "a task is under way (the bottle demo or a skill run)"
        if not self.ZeroPoseRecorded():
            return "its zero pose is not recorded"
        Block = self.HoldBlock()
        if Block:
            return f"it could not hold again afterwards ({Block})"
        return PeerCoast.SafeReason(self.arm_geometry, self._current_ik_angles(), self.LimitAhead)

    def LimitAhead(self, Joint: str, Sign: int) -> float:
        """Steps from where Joint stands to its slider limit in the direction Sign (+1: toward increasing IK angle),
        negative past it (PeerCoast.SafeReason)."""
        Servo = self.servos[Joint]
        Track = self._slider_track_pos(Servo, Servo.present_raw)
        # The IK angle runs with the track times the joint's sign (_ik_angle_from_track).
        return float(self._arc_span(Servo)) - Track if Sign * self._servo_sign(Joint) > 0 else Track

    def ServicePeerCoast(self) -> None:
        """Each control frame, with the lock: take another arm's request to coast for its close pass (PeerCoastRequest),
        and hold again, where every joint then stands, once that arm's route has ended (PeerCoastLingerS later, so its
        next move can keep the coast), at once when a joint moved PeerCoast.SwingGuardRaw from where it was coasted (the
        swing guard), and at the latest after PeerCoastMaxS. Hold, Coast, a stop or any other command of this arm's own
        ends the coast without holding again (MotionEpoch moved, or Coast pressed: toggle_torque). Never raises."""
        try:
            Request = self.PeerCoastRequest
            if Request is not None:
                self.PeerCoastRequest = None
                self.TakePeerCoastRequest(Request)
            Coast = self.PeerCoast
            if Coast is None:
                return
            Now = time.monotonic()
            By = Coast["By"]
            if Coast.get("Epoch") is not None and (Coast["Epoch"] != self.MotionEpoch or self.torque_enabled
                                                   or not self.arm_connected or self.ProtectionTrip or self.MotionFault
                                                   or self.TripsToAcknowledge):
                # Its own Hold, Coast, stop, emergency stop, fault, trip or disconnect came first: it stays as that left it
                # (a Hold here would clear a latched fault).
                self.PeerCoast = None
                return
            if Coast.get("RetryAt") is not None:
                if Now >= Coast["RetryAt"]:
                    self.HoldAfterPeerCoast(Coast.get("Why") or "a retry")
                return
            Moved = max(((self._circular_raw_distance(Servo.present_raw, Coast["From"][Name]), Name)
                         for Name, Servo in self.servos.items() if Servo.FeedbackOk), default=(0, None))
            if Moved[0] > PeerCoast.SwingGuardRaw:
                self.HoldAfterPeerCoast(f"its {Moved[1].replace('_', ' ')} moved {Moved[0]} steps while coasting (the "
                                        "swing guard)")
                return
            Route = By.MotionRoute
            if Route is not None and Route.get("Token") == Coast["Token"]:
                Coast["EndedAt"] = None
            else:
                Coast["EndedAt"] = Coast.get("EndedAt") or Now
                if Now - Coast["EndedAt"] >= PeerCoastLingerS:
                    self.HoldAfterPeerCoast(f"the {By.Label()}'s move ended")
                    return
            if Now - Coast["Since"] >= PeerCoastMaxS:
                self.HoldAfterPeerCoast(f"it coasted {PeerCoastMaxS:g} s, the longest one coast lasts")
        except Exception as Exc:  # never stops a frame
            print(f"[peer-coast] {Exc}", file=sys.stderr)

    def TakePeerCoastRequest(self, Request: dict[str, Any]) -> None:
        """Coast for Request's route ({"By": the moving arm, "Token": its route's token, "Why": the near miss}), when
        this arm may (CoastRefusal), or carry an existing coast for the same arm on to its new route."""
        By = Request["By"]
        Coast = self.PeerCoast
        if Coast is not None and Coast["By"] is By and Coast.get("RetryAt") is None:
            Coast.update(Token=Request["Token"], EndedAt=None)
            return
        if Coast is not None or Request.get("Carry"):
            return  # (a carry-on with the coast already over: that move passes nowhere near)
        if (By.MotionRoute or {}).get("Token") != Request["Token"]:
            return  # that move is already over (or this arm was disconnected meanwhile): nothing to coast for
        Why = self.CoastRefusal() if PeerCoastSetting["Enabled"] else "coasting is turned off"
        if Why:
            self.RecordBridgeEvent("peer_coast_skipped", f"Not coasted for the {By.Label()}'s close pass: {Why}",
                                   Details={"by": By.ArmId, "token": Request["Token"]}, Diagnostic=True)
            self.status = f"Not coasted for the {By.Label()}'s close pass: {Why}"
            return
        # Marked first: the moving arm reads this arm without its lock, and must see why its torque goes off.
        self.PeerCoast = {"By": By, "Token": Request["Token"], "Since": time.monotonic(), "EndedAt": None, "Epoch": None,
                          "From": {Name: Servo.present_raw for Name, Servo in self.servos.items()}, "RetryAt": None}
        Ok, Text = self.toggle_torque(False)
        if not Ok or self.torque_enabled:
            self.PeerCoast = None
            self.RecordBridgeEvent("peer_coast_skipped", f"Could not coast for the {By.Label()}'s close pass: {Text}",
                                   Details={"by": By.ArmId}, Diagnostic=True)
            return
        self.PeerCoast["Epoch"] = self.MotionEpoch
        self.status = (f"Coasting for the {By.Label()}'s close pass ({Request.get('Why')}); holds again where it stands "
                       "when that move ends")
        self.RecordBridgeEvent("peer_coast", self.status, Details={"by": By.ArmId, "token": Request["Token"],
                                                                    "from_raw": self.PeerCoast["From"]})

    def HoldAfterPeerCoast(self, Why: str) -> None:
        """Hold again after a coast for another arm's close pass: every joint where it stands now (toggle_torque's Hold,
        which never drives a joint back). Tried again every PeerCoastRetryS for PeerCoastRetryForS when it cannot."""
        Coast = self.PeerCoast
        By = Coast["By"]
        Ok, Text = self.toggle_torque(True)
        if Ok and self.torque_enabled:
            self.PeerCoast = None
            self.status = f"Holding again where it stands after the {By.Label()}'s close pass ({Why})"
            self.RecordBridgeEvent("peer_coast_end", self.status,
                                   Details={"by": By.ArmId, "raw": {Name: S.present_raw for Name, S in self.servos.items()}})
            return
        Now = time.monotonic()
        Coast.update(Why=Why, RetryAt=Now + PeerCoastRetryS, FirstFailAt=Coast.get("FirstFailAt") or Now)
        if Now - Coast["FirstFailAt"] >= PeerCoastRetryForS:
            self.PeerCoast = None
            self.status = (f"Could not hold again after the {By.Label()}'s close pass ({Text}): it stays coasting. Press "
                           "Hold when ready")
            self.RecordBridgeEvent("peer_coast_end", self.status, Details={"by": By.ArmId, "held": False})
        else:
            # Its own epoch moved with the failed Hold: the next try is still this coast's.
            Coast["Epoch"] = self.MotionEpoch

    def PeerPlanRefusal(self, Snapshot, Path=None) -> str | None:
        """At a route's dispatch, with the lock: why it may not start because the other arms are not where it was
        planned against them (Snapshot.PlannedPeers), or None, and the route will be watched against those poses. With
        another arm moving (both at once), Path must be the route Snapshot.PeerRouteClash certified beside its route."""
        Planned = getattr(Snapshot, "PlannedPeers", None) or {}
        if self.Concurrent():
            Moving = {Id: Pose["Route"] for Id, Pose in Planned.items() if Pose.get("Reservation")}
            Checked = getattr(Snapshot, "ClashChecked", None)
            if Moving and (Path is None or Checked is None or Checked[0] is not Path or Checked[1] != Moving):
                Apart = "the other arm's route was not checked against this one"
            else:
                Apart = self.PeersApartConcurrent(Planned, self.PeerPoses(), "while this route planned")
        else:
            Apart = self.PeersApart(Planned, self.PeerPoses(), "while this route planned", self.PeerTolerances())
        self.NextRoutePeers = None if Apart else Planned
        Notes = getattr(Snapshot, "PeerNotes", None)
        self.NextRouteNotes = Notes[1] if not Apart and Notes is not None and Notes[0] is Path else None
        return None if Apart is None else f"Motion cancelled: {Apart}; try again"

    def PeerMovedReason(self, Certified: dict[str, dict[str, Any]] | None, Mine: Any = None) -> str | None:
        """The route monitor's check, every frame: why the running route's certificate no longer holds because of the
        other arms, or None. Never reads the disk and takes no other lock. Mine: the running route's token."""
        if Certified is None and self.PeerSource is None:
            return None
        if self.Concurrent():
            Apart = self.PeersApartConcurrent(Certified or {}, self.PeerPoses(), "during the route", Mine)
            return None if Apart is None else f"{Apart}, so this route stops too: both arms hold"
        Apart = self.PeersApart(Certified or {}, self.PeerPoses(), "during the route", self.PeerTolerances(),
                                CoastFor=None if Mine is None else (self.ArmId, Mine))
        return None if Apart is None else f"{Apart}, so the route checked against where it stood no longer holds"

    def _saved_limit(self, name: str) -> tuple[int, int, bool]:
        limits = self.gui_limits.get("motor_raw_limits", {})
        saved = limits.get(name) if isinstance(limits, dict) else None
        if not isinstance(saved, dict):
            return 0, RESOLUTION - 1, False
        lo = max(0, min(RESOLUTION - 1, _as_int(saved.get("min"), 0)))
        hi = max(0, min(RESOLUTION - 1, _as_int(saved.get("max"), RESOLUTION - 1)))
        if lo == hi:
            return 0, RESOLUTION - 1, False
        return lo, hi, bool(saved.get("arc_inverted", False))

    def _build_initial_servos(self) -> dict[str, ServoRuntime]:
        servos: dict[str, ServoRuntime] = {}
        for name in MOTOR_NAMES:
            lo, hi, inverted = self._saved_limit(name)
            raw = self.home_preset.get(name, RESOLUTION // 2) % RESOLUTION
            servos[name] = ServoRuntime(
                name=name,
                present_raw=raw,
                target_raw=raw,
                range_min=lo,
                range_max=hi,
                arc_inverted=inverted,
            )
        for servo in servos.values():
            servo.present_raw = self._clamp_raw(servo, servo.present_raw)
            servo.target_raw = self._clamp_raw(servo, servo.target_raw)
        return servos

    def _reload_persistent_data(self) -> None:
        self.home_preset = self._load_home()
        self.gui_limits = _load_json(self.limits_path)
        for name, servo in self.servos.items():
            lo, hi, inverted = self._saved_limit(name)
            servo.range_min = lo
            servo.range_max = hi
            servo.arc_inverted = inverted
            # A target is never pulled into new limits: a holding joint outside them would be driven there,
            # unchecked (2026-10-07 audit M8). Limits apply to the next commanded move.
            if servo.gui_angle_raw is not None:
                servo.gui_angle_raw = self._clamp_raw(servo, servo.gui_angle_raw)

    @staticmethod
    def _arc_span(servo: ServoRuntime) -> int:
        if servo.arc_inverted:
            return (servo.range_min - servo.range_max) % RESOLUTION
        return (servo.range_max - servo.range_min) % RESOLUTION

    @staticmethod
    def _arc_distance_from_left(servo: ServoRuntime, raw: int) -> int:
        r = int(raw) % RESOLUTION
        if servo.arc_inverted:
            return (servo.range_min - r) % RESOLUTION
        return (r - servo.range_min) % RESOLUTION

    @classmethod
    def _contains_raw(cls, servo: ServoRuntime, raw: int) -> bool:
        span = cls._arc_span(servo)
        return span > 0 and cls._arc_distance_from_left(servo, raw) <= span

    @staticmethod
    def _circular_raw_distance(a: int, b: int) -> int:
        fwd = (int(a) % RESOLUTION - int(b) % RESOLUTION) % RESOLUTION
        bwd = (int(b) % RESOLUTION - int(a) % RESOLUTION) % RESOLUTION
        return min(fwd, bwd)

    @classmethod
    def _clamp_raw(cls, servo: ServoRuntime, raw: int) -> int:
        r = int(raw) % RESOLUTION
        if cls._contains_raw(servo, r):
            return r
        left_dist = cls._circular_raw_distance(r, servo.range_min)
        right_dist = cls._circular_raw_distance(r, servo.range_max)
        return servo.range_min if left_dist <= right_dist else servo.range_max

    @classmethod
    def _raw_to_track_fraction(cls, servo: ServoRuntime, raw: int) -> float:
        span = cls._arc_span(servo)
        if span == 0:
            return 0.0
        if cls._contains_raw(servo, raw):
            return cls._arc_distance_from_left(servo, raw) / span
        left_dist = cls._circular_raw_distance(raw, servo.range_min)
        right_dist = cls._circular_raw_distance(raw, servo.range_max)
        return 0.0 if left_dist <= right_dist else 1.0

    @classmethod
    def _fraction_to_raw(cls, servo: ServoRuntime, fraction: float) -> int:
        frac = max(0.0, min(1.0, float(fraction)))
        span = cls._arc_span(servo)
        step = round(frac * span)
        raw = servo.range_min - step if servo.arc_inverted else servo.range_min + step
        return cls._clamp_raw(servo, raw)

    @classmethod
    def _slider_track_pos(cls, servo: ServoRuntime, raw: int) -> float:
        """Position along the slider track, in raw steps from the left end.

        Feeds the velocity controller only. Unlike the display fraction, a raw
        outside the arc reports a signed overshoot past the nearer end rather
        than pinning to 0 or span — otherwise a joint parked beyond its limit
        reads as sitting exactly on the boundary and nothing ever drives it
        back into range.
        """
        span = cls._arc_span(servo)
        if span == 0:
            return 0.0
        if cls._contains_raw(servo, raw):
            return float(cls._arc_distance_from_left(servo, raw))
        left_dist = cls._circular_raw_distance(raw, servo.range_min)
        right_dist = cls._circular_raw_distance(raw, servo.range_max)
        if left_dist <= right_dist:
            return -float(left_dist)
        return float(span + right_dist)

    def _slider_track_near(self, servo: ServoRuntime, raw: int, Near: float) -> float:
        """raw's slider track position, a raw outside the arc read on whichever side of the excluded window is nearer
        the track position Near (its two readings, past either end, are a turn apart)."""
        Track = self._slider_track_pos(servo, raw)
        if self._arc_span(servo) == 0 or self._contains_raw(servo, raw):
            return Track
        Other = Track + RESOLUTION if Track < 0 else Track - RESOLUTION
        return Other if abs(Other - Near) < abs(Track - Near) else Track

    def _slider_track_present(self, servo: ServoRuntime) -> tuple[float, float]:
        """(present, target) track positions, for comparing a joint with where it is meant to be.

        _slider_track_pos reads a raw outside the arc past the NEARER end, so across the middle of the excluded window
        two raws a step apart read about a turn apart. Hold holds a hand-posed joint where it stands, also there
        (hold-v3, audit H3): a step or two of jitter then read 4094 steps off its hold point or its route and coasted
        every joint (2026-10-08 safety review, the wrist roll's 196-step window). Outside the arc the present is read
        on the side of what it is compared with: on a route, its stage's start (the route was planned from that
        reading, which keeps a route back into range going the way it was planned); holding, its hold point, which
        is read on the present's side instead when only the hold point is outside. Inside the arc nothing changes.
        """
        Route = self.MotionRoute
        Target = self._slider_track_pos(servo, servo.target_raw)
        if Route is not None and servo.name in Route["Start"]:
            Origin = self._slider_track_pos(servo, Route["Start"][servo.name])
            return self._slider_track_near(servo, servo.present_raw, Origin), Target
        if self._contains_raw(servo, servo.present_raw):
            Present = self._slider_track_pos(servo, servo.present_raw)
            return Present, self._slider_track_near(servo, servo.target_raw, Present)
        return self._slider_track_near(servo, servo.present_raw, Target), Target

    @staticmethod
    def _slider_goal_tolerance_raw(name: str) -> float:
        return GRIPPER_GOAL_TOLERANCE_RAW if name == GRIPPER_NAME else SLIDER_GOAL_TOLERANCE_RAW

    def _slider_target_reached(self, servo: ServoRuntime) -> bool:
        return abs(self._slider_track_error(servo)) <= self._slider_goal_tolerance_raw(servo.name)

    @staticmethod
    def ResetHoldSettle(Servo: ServoRuntime) -> None:
        """Start the bounded hold chase afresh (HOLD_SETTLE_REARMS): a new route stage, Stop, Hold."""
        Servo.HoldRearms, Servo.HoldRearmTarget, Servo.HoldSettled = 0, None, False

    @staticmethod
    def HoldRearmsAt(Servo: ServoRuntime) -> int:
        """The hold re-arms this joint has used at its current target (0 once its target changed)."""
        return Servo.HoldRearms if Servo.HoldRearmTarget == Servo.target_raw else 0

    def HoldSettledInBand(self, Servo: ServoRuntime) -> bool:
        """Whether the hold leaves this joint where it rests (HOLD_SETTLE_REARMS): not streaming, its re-arms at this
        target used up, and within HOLD_SETTLED_BAND_RAW of it. The gripper only when held OPEN of its hold point, within
        GRIPPER_SETTLED_BAND_RAW (GripperHeldOpen: the pads or an object between the jaws; its position hold presses on);
        held closed of it, or further out, it chases its target as before. Never during a calibration, whose poses are
        measured."""
        if self.CalibrationActive or Servo.command_raw is not None:
            return False
        if self.HoldIntegralOwns(Servo):
            return True  # its integral brings it in (HoldIntegral): no re-arm, and a route counts it arrived
        if self.HoldRearmsAt(Servo) < HOLD_SETTLE_REARMS:
            return False
        if Servo.name == GRIPPER_NAME:
            return self.GripperHeldOpen(Servo)
        return abs(self._slider_track_error(Servo)) <= HOLD_SETTLED_BAND_RAW

    @staticmethod
    def GripperHeldOpen(Servo: ServoRuntime) -> bool:
        """The gripper rests more open than its hold point, by at most GRIPPER_SETTLED_BAND_RAW steps (more closed is
        lower raw, unless its arc is inverted: SqueezeGrasp's direction)."""
        Open = (Servo.present_raw - Servo.target_raw) * (-1 if Servo.arc_inverted else 1)
        return 0 < Open <= GRIPPER_SETTLED_BAND_RAW

    def HoldOffsetApplies(self, Servo: ServoRuntime) -> bool:
        """Whether Servo's hold goal may carry an offset (GravityFeedforward, HoldIntegral): an arm joint, flags on, no
        calibration (its poses are measured) and no hand guiding."""
        return ((GravityFeedforward or HoldIntegral) and Servo.name != GRIPPER_NAME and not self.CalibrationActive
                and self.HandGuide is None)

    def HoldFeedforwardRaw(self, Servo: ServoRuntime) -> int:
        """The raw offset that aims Servo's hold goal past its target against the sag its gravity torque predicts at the
        goal pose (every joint at its target_raw; GravityHeldKg at the tool while the gripper's GraspHold), 0 when off."""
        if not GravityFeedforward or Servo.name not in GravitySagDegPerNcm:
            return 0
        try:
            Angles = {Name: self._ik_angle_from_raw(Each, Each.target_raw) for Name, Each in self.servos.items()}
            Held = GravityHeldKg if self.servos[GRIPPER_NAME].GraspHold else 0.0
            Torque = GravityTorques(self.arm_geometry, Angles, Held)[Servo.name]
        except (KeyError, TypeError, ValueError):
            return 0  # no geometry to model it with: the hold as before
        Degrees = -GravitySagDegPerNcm[Servo.name] * Torque
        RawPerDegree = RESOLUTION / 360.0 * self._servo_sign(Servo.name) * (-1 if Servo.arc_inverted else 1)
        return round(Degrees * RawPerDegree)

    def ParkGoalOffset(self, Servo: ServoRuntime, Target: int, AtTarget: bool) -> int:
        """The raw offset Servo's park writes into its Goal_Position on top of its hold point Target (the true target, which
        stays its target_raw): the gravity feedforward at a park on its target (AtTarget), plus the integral it built at
        this same target; none holding where it is. 0 with both flags off."""
        if not self.HoldOffsetApplies(Servo):
            Servo.HoldOffsetTarget, Servo.HoldFfRaw, Servo.HoldIntegralRaw = None, 0, 0
            return 0
        Servo.HoldFfRaw = self.HoldFeedforwardRaw(Servo) if AtTarget else 0
        if not AtTarget or Servo.HoldOffsetTarget != Target:
            Servo.HoldIntegralRaw = 0
            Stopped = (Servo.present_raw - Target + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2
            Route = self.MotionRoute
            # A velocity flight's last stop only: a streaming joint already sits in position mode on a goal near its target.
            Last = Route is not None and Route["Index"] >= len(Route["Path"]) - 1 and Servo.StreamGoalHw is None
            # Only a stop short of its target against gravity (the feedforward's side, or no feedforward): one on the sag
            # side sags on past it anyway, and its goal on the target keeps that drop the smaller (06:36:48 UTC left reach:
            # stopped +12, rested +19 on target - 8; where it stopped, it would rest about +31).
            Against = Stopped * Servo.HoldFfRaw > 0 or (Servo.HoldFfRaw == 0)
            if (AtTarget and HoldIntegral and ParkWhereStopped and Last and Against
                    and abs(Stopped) <= SLIDER_GOAL_TOLERANCE_RAW):
                # PARK WHERE IT STOPPED (gravity-ff-v3), at a route's last stage only (hold re-arms and stages the route
                # flies on from park on the target as before): the velocity stop leaves a joint anywhere within the tolerance of
                # its target, and a goal on the target itself made it jump there as the stiff velocity hold gave way to
                # the position hold (2026-12-17 06:35:49 UTC forward reach: the lift stopped at 820 for 830, then dropped
                # to 834 in one go; Aaran: "It's like one singular jerk and then it just stops moving"). Parked where it
                # is, plus the feedforward, it stays put; the integral then walks it onto the target 2 steps at a time.
                Servo.HoldIntegralRaw = Stopped
        Servo.HoldOffsetTarget, Servo.HoldIntegralAt = Target, time.monotonic()
        Offset = max(-HoldOffsetLimitRaw, min(HoldOffsetLimitRaw, Servo.HoldFfRaw + Servo.HoldIntegralRaw))
        Servo.HoldIntegralLastError, Servo.HoldIntegralStalls, Servo.HoldIntegralFrozen = None, 0, None
        Servo.HoldIntegralNoted = False
        Room = self.RouteGoalRoom(Servo)
        if Room is not None and Offset:
            # On a route the goal stays inside the stage's checked box (what the stream goals keep to); the rest of the
            # offset is left to the integral once the route is over.
            Way = -1 if Servo.arc_inverted else 1
            Track = self._slider_track_pos(Servo, Target)
            Kept = round((max(Room[0], min(Room[1], Track + Way * Offset)) - Track) * Way)
            Offset = Kept if Room[0] <= Track <= Room[1] and Kept * Offset >= 0 and abs(Kept) <= abs(Offset) else 0
            Servo.HoldIntegralRaw = Offset - Servo.HoldFfRaw
        Servo.HoldMovedOffsetRaw = Offset
        return Offset

    def RouteGoalRoom(self, Servo: ServoRuntime) -> tuple[float, float] | None:
        """Servo's checked box on the running route's stage (track steps, as CheckMotionRoute builds it, the tracking
        allowance left out), or None with no route."""
        Route = self.MotionRoute
        if Route is None or Servo.name not in Route.get("Start", {}):
            return None
        Reach, GoalReaches = self.RouteReachRaw(Route["Tight"], len(Route["Path"]), Route["Index"], Route["Displaced"],
                                                Route.get("Arrive", ()), Route.get("Reach"))
        Origin = self._slider_track_pos(Servo, Route["Start"][Servo.name])
        Target = self._slider_track_pos(Servo, Route["Path"][Route["Index"]][Servo.name])
        StartReach, GoalReach = Reach[Servo.name], GoalReaches.get(Servo.name, 0)
        return ((Origin - StartReach, Target + GoalReach) if Target > Origin
                else (Target - GoalReach, Origin + StartReach) if Target < Origin
                else (Origin - StartReach, Origin + StartReach))

    def HoldIntegralOwns(self, Servo: ServoRuntime) -> bool:
        """Whether HoldIntegral keeps Servo's hold: parked by an offset park at its current target (HoldOffsetTarget),
        not streaming or squeezing, and resting within HOLD_SETTLED_BAND_RAW of its true target."""
        return (HoldIntegral and Servo.HoldOffsetTarget is not None and Servo.HoldOffsetTarget == Servo.target_raw
                and Servo.command_raw is None and Servo.StreamGoalHw is None and not Servo.GraspHold
                and self.HoldOffsetApplies(Servo) and abs(self._slider_track_error(Servo)) <= HOLD_SETTLED_BAND_RAW)

    def StepHoldIntegral(self, Servo: ServoRuntime) -> None:
        """One rate-limited step of the hold integral (HoldIntegral) for a joint it owns: resting HoldIntegralMinErrorRaw
        or more off its true target, its goal register moves HoldIntegralStepRaw toward bringing it in, at most once in
        HoldIntegralPeriodS, the whole offset within HoldOffsetLimitRaw. Anti-windup (v2): inside SLIDER_GOAL_TOLERANCE_RAW a
        joint that has not come a step closer in HoldIntegralStallSteps steps is frozen there (hold_integral_frozen), its
        offset unwound to the one it last moved with, until its rest error changes by HoldIntegralWakeRaw. Only a goal
        register that still reads what the
        offset park or the last step wrote is trimmed: anything else wrote it since (a torque re-assert at its present
        position, connect), and the joint goes back to the hold's re-arms. Raises when the goal write fails."""
        Error = (Servo.present_raw - Servo.target_raw + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2
        Now = time.monotonic()
        if Now - Servo.HoldIntegralAt < HoldIntegralPeriodS:
            return
        Offset = Servo.HoldFfRaw + Servo.HoldIntegralRaw
        if Servo.HoldIntegralFrozen is not None and abs(Error - Servo.HoldIntegralFrozen) >= HoldIntegralWakeRaw:
            # It moved since it froze (pushed, or slipped): the integral follows it again.
            Servo.HoldIntegralFrozen, Servo.HoldIntegralStalls, Servo.HoldIntegralLastError = None, 0, None
        if Servo.HoldIntegralFrozen is not None:
            # Frozen inside the tolerance (anti-windup): back to the offset it last moved with, a step at a time.
            if Offset == Servo.HoldMovedOffsetRaw:
                return
            Gap = Servo.HoldMovedOffsetRaw - Offset
            New = Offset + max(-HoldIntegralStepRaw, min(HoldIntegralStepRaw, Gap))
        else:
            if abs(Error) < HoldIntegralMinErrorRaw:
                Servo.HoldIntegralLastError, Servo.HoldIntegralStalls = Error, 0
                return
            Last = Servo.HoldIntegralLastError
            Servo.HoldIntegralLastError = Error
            if Last is not None and abs(Last) - abs(Error) >= 1:
                Servo.HoldIntegralStalls, Servo.HoldMovedOffsetRaw = 0, Offset  # it follows: what moved it is kept
            elif Last is not None:
                Servo.HoldIntegralStalls += 1
            if Servo.HoldIntegralStalls >= HoldIntegralStallSteps and abs(Error) <= SLIDER_GOAL_TOLERANCE_RAW:
                # Inside the tolerance and not following its goal: friction holds it; more offset only adds load.
                Servo.HoldIntegralFrozen = Error
                Servo.HoldIntegralAt = Now
                self.NoteHoldSettle(Servo, "hold_integral_frozen", f"{Servo.name} rests {Error:+d} steps off its hold point "
                                    f"and has not followed its goal for {Servo.HoldIntegralStalls} steps: its integral "
                                    f"unwinds to {Servo.HoldMovedOffsetRaw:+d} and stops", abs(Error),
                                    {"ff_raw": Servo.HoldFfRaw, "integral_raw": Servo.HoldIntegralRaw,
                                     "moved_offset_raw": Servo.HoldMovedOffsetRaw})
                return
            New = max(-HoldOffsetLimitRaw, min(HoldOffsetLimitRaw, Offset + (-HoldIntegralStepRaw if Error > 0 else HoldIntegralStepRaw)))
        Servo.HoldIntegralAt = Now
        if New == Offset or Servo.HoldGoalHw is None:
            return  # at its limit: its position hold keeps it where it rests, inside the band
        if self.MotionRoute is None and not self.HoldReturnClear():
            return  # a return that cannot be checked: no correction beyond the servo's own hold (as the re-arm)
        try:
            Goal = int(self.bus.read("Goal_Position", Servo.name, normalize=False, num_retry=0))
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            return  # unread: tried again next period
        if self._circular_raw_distance(Goal, Servo.HoldGoalHw):
            Servo.HoldOffsetTarget = None
            return
        GoalHw = Servo.HoldGoalHw + (New - Offset)
        self.bus.write("Goal_Position", Servo.name, GoalHw, normalize=False, num_retry=0)
        First, Servo.HoldIntegralNoted = not Servo.HoldIntegralNoted, True
        Servo.HoldIntegralRaw = New - Servo.HoldFfRaw
        Servo.HoldGoalHw = Servo.ParkGoalRaw = GoalHw
        Servo.last_write_s = time.perf_counter()
        if First:
            self.NoteHoldSettle(Servo, "hold_integral", f"{Servo.name} rests {Error:+d} steps off its hold point: its hold "
                                f"integral trims its goal ({Servo.HoldFfRaw:+d} gravity feedforward, "
                                f"{Servo.HoldIntegralRaw:+d} integral)", abs(Error),
                                {"ff_raw": Servo.HoldFfRaw, "integral_raw": Servo.HoldIntegralRaw, "goal_hw": GoalHw})

    def NoteHoldSettle(self, Servo: ServoRuntime, Kind: str, Reason: str, Error: float, Extra: dict | None = None) -> None:
        """A diagnostic record of a hold re-arm or settle (hold_rearm, hold_settled in bridge_events.jsonl), at most
        HoldSettleEventsPerWindow per joint in HoldSettleEventWindowS; the ones left out are counted into the next one."""
        Now = time.monotonic()
        Times = Servo.HoldEventTimes
        if len(Times) == Times.maxlen and Now - Times[0] < HoldSettleEventWindowS:
            Servo.HoldEventsSkipped += 1
            return
        Times.append(Now)
        Skipped, Servo.HoldEventsSkipped = Servo.HoldEventsSkipped, 0
        self.RecordBridgeEvent(Kind, Reason, Servo.name,
                               {"error_raw": round(Error), "rearms": Servo.HoldRearms, "rearm_limit": HOLD_SETTLE_REARMS,
                                "band_raw": HOLD_SETTLED_BAND_RAW, "present_raw": Servo.present_raw,
                                "target_raw": Servo.target_raw, "skipped": Skipped, **(Extra or {})}, Diagnostic=True)

    def _slider_track_error(self, servo: ServoRuntime) -> float:
        if self._arc_span(servo) == 0:
            return 0.0
        Present, Target = self._slider_track_present(servo)
        return Target - Present

    def _slider_velocity_speed(self, servo: ServoRuntime, SpeedPercent: int = 100, MaximumMultiplier: int = 1) -> int:
        error = self._slider_track_error(servo)
        if abs(error) <= self._slider_goal_tolerance_raw(servo.name):
            return 0
        direction = 1 if error > 0 else -1
        max_speed = (HOME_VELOCITY_MAX_SPEED if servo.homing else SLIDER_VELOCITY_MAX_SPEED) * MaximumMultiplier
        # Raise the ceiling, keeping the fine-positioning floor unchanged.
        min_speed = min(SLIDER_VELOCITY_MIN_SPEED, max_speed)
        scale = min(1.0, abs(error) / SLIDER_VELOCITY_SLOW_ZONE_RAW)
        speed = round(max_speed * scale)
        speed = max(min_speed, min(max_speed, speed))
        return direction * max(1, round(speed * SpeedPercent / 100))

    def ActiveMotionSpeedPercent(self) -> int:
        # Idle holding corrections keep their existing response. The throttle
        # scales commanded routes without changing holding torque or strength.
        # A contact advance (ContactStop.py) runs at its own ceiling at most, whatever the throttle.
        # A skill's route (SkillRunner.py) runs at its SpeedCap at most, whatever the throttle.
        if self.MotionRoute is None:
            return 100
        if self.MotionRoute.get("Contact") is not None:
            return self.ContactSpeedPercent()
        return self.RouteSpeedPercent(self.MotionRoute.get("SpeedCap"), self.MotionRoute.get("SpeedBoost", 1))

    def RouteSpeedPercent(self, Cap, Boost=1) -> int:
        """A route's speed, percent: the throttle, at most its SpeedCap, times its SpeedBoost (the wave's swings only,
        WaveDemo.SwingSpeedBoost: they scale with the throttle but run past it), never past 100%, which is each joint's
        own ceiling (MotionSpeedCeilings). Every braking, lag and stall check runs at the speed this gives."""
        Percent = self.MotionSpeedPercent if Cap is None else min(self.MotionSpeedPercent, int(Cap))
        return min(100, round(Percent * Boost))

    def ContactSpeedPercent(self) -> int:
        """The speed a contact advance runs at (ContactStop.py): the throttle, at most ContactStop.SpeedPercent."""
        return min(self.MotionSpeedPercent, ContactStop.SpeedPercent)

    @staticmethod
    def MotionSpeedCeilings(Percent: float) -> dict[str, float]:
        """Route cruise ceiling per joint, in encoder steps/s, at Percent of full speed.

        The throttle takes its share of the top ceiling, and a joint with a lower
        100% ceiling of its own (JOINT_GOAL_SPEED_LIMITS) never goes past it, so no
        joint is asked for more than it can follow and the driver never clips a route.
        """
        Top = HOME_VELOCITY_MAX_SPEED * MotionSpeedMaximumMultiplier
        return {Name: min(Top * Percent / 100, JOINT_GOAL_SPEED_LIMITS.get(Name, Top)) for Name in MOTOR_NAMES}

    def SetMotionSpeed(self, Percent: Any) -> tuple[bool, str]:
        if isinstance(Percent, bool) or not isinstance(Percent, (int, float)) or not 10 <= Percent <= 100:
            return False, "Motion speed must be a number from 10 to 100 percent"
        with self.lock:
            # (The speed the route runs at: a contact advance's stays at its own ceiling, ContactStop.py, so its
            # budget does not shrink when the throttle is raised under it.)
            Previous = self.ActiveMotionSpeedPercent() if self.MotionRoute is not None else self.MotionSpeedPercent
            self.MotionSpeedPercent = round(Percent)
            if self.MotionRoute is not None and Previous != self.ActiveMotionSpeedPercent():
                Now = time.monotonic()
                Ratio = Previous / self.ActiveMotionSpeedPercent()
                # Rescale only unspent timeout budget. Moving the throttle back
                # and forth cannot reset a stalled motion's watchdog.
                if self.MotionDeadline > Now:
                    self.MotionDeadline = Now + (self.MotionDeadline - Now) * Ratio
                Elapsed = max(0, Now - self.MotionStartedAt)
                Remaining = max(0, self.MotionTimeoutMs / 1000 - Elapsed)
                self.MotionTimeoutMs = math.ceil((Elapsed + Remaining * Ratio) * 1000)
            # The control loop applies this on its next guarded frame. Changing
            # speed alone never starts a stream, clears a fault, or toggles torque.
            return True, f"Motion speed set to {self.MotionSpeedPercent}%"

    def _servo_sign(self, name: str) -> int:
        try:
            value = int(self.ik_settings.get("servo_signs", {}).get(name, 1))
        except (AttributeError, TypeError, ValueError):
            value = 1
        return 1 if value >= 0 else -1

    def _display_sign(self, name: str) -> int:
        try:
            value = int(self.ik_settings.get("display_signs", {}).get(name, 1))
        except (AttributeError, TypeError, ValueError):
            value = 1
        return 1 if value >= 0 else -1

    def _display_angles(self, angles: dict[str, float]) -> dict[str, float]:
        return {
            name: float(value) * self._display_sign(name)
            for name, value in angles.items()
        }

    @staticmethod
    def _display_point(point: dict[str, float]) -> dict[str, float]:
        return {"x": -float(point["x"]), "y": float(point["y"]), "z": float(point["z"])}

    @classmethod
    def _display_joints(cls, joints: list[dict[str, float]]) -> list[dict[str, float]]:
        return [cls._display_point(point) for point in joints]

    def _raw_velocity_sign(self, name: str) -> int:
        try:
            signs = self.ik_settings.get("raw_velocity_signs", {})
            value = int(signs.get(name, 1))
        except (AttributeError, TypeError, ValueError):
            value = 1
        return 1 if value >= 0 else -1

    def _motor_velocity_speed(self, servo: ServoRuntime, track_speed: int) -> int:
        raw_direction = -1 if servo.arc_inverted else 1
        return int(track_speed) * raw_direction * self._raw_velocity_sign(servo.name)

    def _ik_zero_raw(self, name: str) -> int:
        Reference = self.arm_geometry.get("CadAlignment", {}).get("ReferenceRaw", self.home_preset)
        return Reference.get(name, self.servos[name].range_min) % RESOLUTION

    def _ik_zero_offset(self, servo: ServoRuntime) -> float:
        return float(self._arc_distance_from_left(servo, self._ik_zero_raw(servo.name)))

    def _ik_angle_from_raw(self, servo: ServoRuntime, raw: int) -> float:
        return self._ik_angle_from_track(servo, self._slider_track_pos(servo, raw))

    def _ik_angle_from_track(self, servo: ServoRuntime, offset: float) -> float:
        """The IK angle of a slider track position (_slider_track_pos, or a reading of it a turn away)."""
        if self._arc_span(servo) == 0:
            return 0.0
        return (
            self._servo_sign(servo.name)
            * (offset - self._ik_zero_offset(servo))
            * 360.0
            / RESOLUTION
        )

    def _ik_raw_from_angle(self, servo: ServoRuntime, angle_deg: float) -> int:
        span = self._arc_span(servo)
        if span == 0:
            return self._clamp_raw(servo, self._ik_zero_raw(servo.name))
        sign = self._servo_sign(servo.name)
        offset = self._ik_zero_offset(servo) + float(angle_deg) * RESOLUTION / (360.0 * sign)
        return self._fraction_to_raw(servo, offset / span)

    def _current_raw_for_ik(self, servo: ServoRuntime) -> int:
        """Where a joint is for every planning and safety input: its measured position. The GUI's "current angle"
        override (gui_angle_raw) is display only: it moved the reported tip 5.3 cm, the tape check and the carried
        envelope with it, while every route still left from the measured pose (2026-10-07 audit M7)."""
        return servo.present_raw

    def _current_ik_angles(self) -> dict[str, float]:
        return {
            name: self._ik_angle_from_raw(
                self.servos[name],
                self._current_raw_for_ik(self.servos[name]),
            )
            for name in MOTOR_NAMES
        }

    def _ik_joint_limits(self) -> dict[str, tuple[float, float]]:
        limits: dict[str, tuple[float, float]] = {}
        for name in IK_JOINTS:
            servo = self.servos[name]
            a_lo = self._ik_angle_from_raw(servo, servo.range_min)
            a_hi = self._ik_angle_from_raw(servo, servo.range_max)
            limits[name] = (min(a_lo, a_hi), max(a_lo, a_hi))
        return limits

    def _current_elbow_branch(self, angles: dict[str, float]) -> str:
        if self.arm_geometry.get("model") == "SO101Cad":
            return Cad.Branch(self.arm_geometry, angles)
        upper_zero = float(self.arm_dims.get("upper_zero_deg", 0.0))
        lower_zero = float(self.arm_dims.get("lower_zero_deg", upper_zero))
        bend = _normalize_deg(lower_zero - upper_zero + float(angles.get("elbow_flex", 0.0)))
        if abs(bend) < 1e-6:
            return self.elbow_mode
        return "up" if bend > 0.0 else "down"

    def RecordBridgeEvent(self, Kind: str, Reason: str, Joint: str | None = None,
                          Details: dict[str, Any] | None = None, Diagnostic: bool = False) -> None:
        """Keep one motion fault, protection trip, motion abort or serial link event (see AppendBridgeEvent).

        Called before the stop resets anything, so the servo record shows the
        commands and route stage the arm had when it happened. Never raises.
        Diagnostic (a control stall): recorded alike, but it is not the latest
        fault, trip or abort the state reports (last_bridge_event), which the page
        reads a latched fault's details from.
        """
        try:
            Now = time.time()
            Last = self.LastBridgeEvent
            # One record per occurrence. LatchMotionFault and TripProtection record
            # with the joint and measurements, then the stop they call reports the
            # same trip again without them. Every serial link drop and recovery is its own.
            if (not Diagnostic and Last and (Last["kind"], Last["reason"]) == (Kind, Reason) and Now - Last["t"] < 1.0
                    and not Kind.startswith("serial_link")):
                return
            Route = self.MotionRoute
            Record = {"kind": Kind, "reason": Reason, "joint": Joint,
                      "details": {"servos": {Name: {"present_raw": Servo.present_raw, "target_raw": Servo.target_raw,
                                                    "command_raw": Servo.command_raw, "command_speed": Servo.command_speed,
                                                    "feedback_ok": Servo.FeedbackOk}
                                             for Name, Servo in self.servos.items()},
                                  "route_stage": None if Route is None else Route["Index"] + 1,
                                  "route_stages": None if Route is None else len(Route["Path"]),
                                  "torque": self.torque_enabled, "calibration_active": self.CalibrationActive,
                                  **(Details or {})},
                      "t": round(Now, 3),
                      "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(Now)) + f".{int(Now % 1 * 1000):03d}Z"}
            if not Diagnostic:
                self.LastBridgeEvent = Record
            if self.EventSink is not None:
                self.EventSink(Record)
        except Exception as Exc:
            print(f"[bridge-events] could not record {Kind}: {Exc}", file=sys.stderr)

    def LatchMotionFault(self, Reason: str, Joint: str | None = None, Details: dict[str, Any] | None = None) -> tuple[bool, str]:
        """StopMotion(Reason, Latch=True), recorded with the joint and the values that tripped it."""
        with self.lock:
            self.RecordBridgeEvent("motion_fault", Reason, Joint, Details)
            return self.StopMotion(Reason, Latch=True)

    def TripProtection(self, Reason: str, Joint: str | None = None, Details: dict[str, Any] | None = None) -> tuple[bool, str]:
        """AutoCoast(Reason), recorded with the joint and the values that tripped it."""
        with self.lock:
            self.RecordBridgeEvent("protection_trip", Reason, Joint, Details)
            return self.AutoCoast(Reason)

    def NoteProtectionGlitch(self, Joint: str, Register: str, Value: Any, Note: str, Details: dict[str, Any] | None = None) -> None:
        """A protection reading tolerated until it persists (ProtectionVersion v2-confirmed): kept in state.protection.glitches
        and recorded as protection_glitch in bridge_events.jsonl, so every one stays visible. A diagnostic record: it is
        never the latched fault's record the page reads (last_bridge_event)."""
        self.ProtectionGlitches.append({"servo": Joint, "register": Register, "value": Value, "note": Note, **(Details or {}),
                                        "at_s": time.time()})
        self.RecordBridgeEvent("protection_glitch", f"{Joint} {Register}: {Note}", Joint,
                               {"register": Register, "value": Value, **(Details or {})}, Diagnostic=True)

    def EndStatusStreaks(self, KeepRestartChecks: bool = False) -> None:
        """Every joint's corrupted-status streak ends (CorruptStatusPersists): Hold, Coast, Stop, a latched fault or a
        cleared one, the emergency stop, a disconnect, the end of hand guiding. A streak start left from before skipped
        the next streak's StatusCorruptHoldS window and its protection_glitch (review round 1, findings 5 and 11). Their
        chains end too. A pending restart check (StatusRestartChecks) is kept on a Stop that holds (KeepRestartChecks):
        its goal writes energise a restarted servo, the very thing the check exists to see through (round 3 finding 1)."""
        self.StatusCorruptStreaks.clear()
        self.StatusCorruptChains.clear()
        if not KeepRestartChecks:
            self.StatusRestartChecks.clear()

    def ActiveStatusStreaks(self) -> list[str]:
        """The joints whose status read corrupted within the last StatusStreakGapS (an active streak)."""
        Now = time.monotonic()
        return [Name for Name, Streak in self.StatusCorruptStreaks.items() if Now - Streak["LastSeen"] <= StatusStreakGapS]

    def StopMotion(self, Reason: str = "Motion stopped", Latch: bool = False, KeepGrasp: bool = True) -> tuple[bool, str]:
        """Stop any motion and hold every joint where it is (torque on), or with Latch coast every joint (AutoCoast).

        Holding where it is includes the grip: a gripper holding an object it closed on (GraspHold) keeps squeezing it
        (SqueezeGrasp, from where its jaws rest), unless KeepGrasp is False (Coast). Re-held at its present position
        like the other joints, its 8-step squeeze, which is the grip force, went to 0 and a carried object could slip
        out while the arm held: on Stop and hold, and since the audit H1 fix also when a route's measured scene changed
        or expired mid-carry (HoldRoute) (2026-10-08 safety review)."""
        with self.lock:
            # Any stop ends the bottle demo's squeeze: a grip kept below goes back to the grasp hold's 8 steps.
            self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
            # Joints whose replies are reading corrupted (an active streak or a pending restart check), taken before the
            # streaks end: their stop tolerates one garbled read-back or one failed write (_stop_slider_velocity_locked's
            # Tolerant, review round 5), so the burst that held the route cannot coast it through the hold's own reads.
            Suspect = set(self.ActiveStatusStreaks()) | set(self.StatusRestartChecks)
            self.EndStatusStreaks(KeepRestartChecks=not Latch)
            if Latch:
                return self.AutoCoast(Reason, Kind="motion_fault")
            if self.HandGuide is not None and not self.SerialLinkLost():
                # Hold here: every joint held where it is, the comp joints preloaded with the model's effort.
                return self.EndHandGuide("preloaded", Reason if Reason != "Motion stopped" else
                                         "Stop and hold: hand guiding ended, holding where it is" if self.HandGuide.Mode == "guide"
                                         else "Stop and hold: the hand-guiding calibration stopped, holding where it is")
            if self.ProtectionTrip:
                return False, self.status
            if self.SerialLinkLost():
                # Nothing reaches the servos. A move is stopped by latching its coast, sent the
                # moment the link returns; a still arm has nothing to stop.
                if self.MotionInProgress():
                    return self.AutoCoast(f"{Reason}: the USB serial link to the arm is down", Kind="motion_fault")
                self.status = f"{Reason}: nothing was moving. {self.SerialLinkDownText()}"
                return False, self.status
            if self.MotionRoute is not None:
                self.RecordBridgeEvent("motion_abort", Reason)
            self.MotionEpoch += 1
            self.CalibrationPlans.clear()
            self.CalibrationActive = False
            self.CalibrationPrepareToken = None
            self.MotionDeadline = 0.0
            self.MotionRoute = None
            self.ClearRouteScene()
            if Latch:
                self.MotionFault = Reason
            Errors = []
            for Servo in self.servos.values():
                Gripping, Squeezed = KeepGrasp and Servo.GraspHold, False
                if self.bus is not None:
                    Tolerant = Servo.name in Suspect
                    try:
                        if Tolerant:
                            # Velocity only when it reads velocity on its own twice: 0 to a position-mode servo is full
                            # speed, and a garbled or unanswered read must neither choose that nor coast the arm.
                            Velocity = self.ReadsVelocityTwice(Servo)[0]
                            self.WriteTolerated(Servo, "Goal_Speed", 0 if Velocity else 1, 1)
                        else:
                            Mode = self.bus.read("Operating_Mode", Servo.name, normalize=False, num_retry=1)
                            # Zero stops velocity mode but means maximum speed in
                            # position mode. Limit position speed while parking.
                            self.bus.write("Goal_Speed", Servo.name, 0 if Mode == OperatingMode.VELOCITY.value else 1,
                                           normalize=False, num_retry=1)
                        # A new position command clears firmware protection. Never
                        # write one to a faulted joint or use stale feedback to hold.
                        if (Servo.FeedbackOk and not self.faults.get(Servo.name)
                                and not getattr(self.bus, "PacketFaults", {}).get(Servo.name)):
                            if Gripping:
                                self.SqueezeGrasp(Servo, Servo.present_raw, tolerant=Tolerant)
                                Squeezed = True
                            else:
                                self._stop_slider_velocity_locked(Servo, hold_target=False, num_retry=1, tolerant=Tolerant)
                    except Exception as Exc:
                        Errors.append(f"{Servo.name}: {Exc}")
                Servo.command_raw = None
                Servo.command_speed = 0
                Servo.homing = False
                Servo.Holding = False
                self.ResetHoldSettle(Servo)
                Servo.GraspHold = Squeezed
                Servo.target_raw = Servo.present_raw
            self.status = Reason + ("; stop unconfirmed: " + "; ".join(Errors) if Errors else "")
            if Errors:
                return self.AutoCoast(self.status, Kind="motion_fault")
            elif self.MotionFault and self.MotionFault not in self.status:
                self.status += ": " + self.MotionFault
            return not Errors, self.status

    def AutoCoast(self, Reason: str, Kind: str = "protection_trip") -> tuple[bool, str]:
        """Latch a trip and remove torque without writing fresh position goals.

        Kind is how the trip is recorded: a latched StopMotion is a motion fault,
        a direct call a protection trip.
        """
        with self.lock:
            self.EndHandGuide("teardown", Reason)
            self.EndStatusStreaks()
            self.RecordBridgeEvent(Kind, Reason)
            if self.MotionRoute is not None:
                # A route that faults keeps its frames too: 2026-10-04 23:50:01's left none, and the
                # pan's overshoot that tripped it could not be measured afterwards.
                self.RecordRouteTiming(self.MotionRoute, Fault=Reason)
            self.MotionEpoch += 1
            self.MotionFault = Reason
            self.CalibrationPlans.clear()
            self.CalibrationActive = False
            self.CalibrationPrepareToken = None
            self.MotionDeadline = 0.0
            self.MotionRoute = None
            self.ClearRouteScene()
            self.ProtectionProgress.clear()
            self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
            for Servo in self.servos.values():
                Servo.command_raw = None
                Servo.command_speed = 0
                Servo.homing = Servo.Holding = Servo.GraspHold = False
                Servo.target_raw = Servo.present_raw
            if self.ProtectionTrip is None:
                self.ProtectionTrip = {"reason": Reason, "at_s": time.time(), "coast_confirmed": False, "unconfirmed": []}
            self.VerifyProtectionCoast()
            Confirmed = self.ProtectionTrip["coast_confirmed"]
            if not self.SerialLinkLost():
                self.status = "Protection tripped: " + Reason + ("; all motors coasting" if Confirmed else "; TORQUE-OFF UNCONFIRMED: " + ", ".join(self.ProtectionTrip["unconfirmed"]))
            return Confirmed, self.status

    def ClearRouteScene(self) -> None:
        """The route that bound a measured scene is over (finished, stopped, coasted): drop the scene, so Home,
        manual moves and hold corrections never use it once it is stale (2026-10-07 audit M1, M10). A held
        object's envelope (SceneCarried) stays for the carry's next scene-bound move."""
        self.ActiveScene = None
        self.HoldReturnCache = None

    def HoldRoute(self, Why: str, Details: dict[str, Any] | None = None) -> tuple[bool, str]:
        """Stop the route and hold the arm where it is, torque on, for a cause that does not make holding unsafe:
        the measured scene changed or expired, or the configuration changed. These used to latch a fault and
        coast every joint, so the arm dropped mid-route, perhaps with an object over the desk (2026-10-07 audit
        H1, H2). Recorded as a motion abort; never latched."""
        with self.lock:
            self.RecordBridgeEvent("motion_abort", f"Route stopped, holding: {Why}", Details=Details)
            return self.StopMotion(f"Motion stopped and holding where it is: {Why}")

    def HoldRouteKeepingStreaks(self, Why: str, Details: dict[str, Any] | None = None) -> tuple[bool, str]:
        """HoldRoute for a corrupted-status cause: the streaks go on (StopMotion ends them), each judged from its new hold
        point, Since kept for the cap, and so do their chains; StopMotion itself keeps a pending restart check."""
        with self.lock:
            Kept = {Each: dict(Value, HoldRaw=None, HoldTarget=None, AwayFrames=0)
                    for Each, Value in self.StatusCorruptStreaks.items()}
            Chains = {Each: dict(Value) for Each, Value in self.StatusCorruptChains.items()}
            Result = self.HoldRoute(Why, Details=Details)
            if self.torque_enabled and not self.MotionFault:
                self.StatusCorruptStreaks.update(Kept)
                self.StatusCorruptChains.update(Chains)
            return Result

    def ProtectionStatus(self) -> str:
        Trip = self.ProtectionTrip
        if self.SerialLinkLost():
            return self.SerialLinkDownText()
        return "Protection tripped: " + Trip["reason"] + ("; all motors coasting" if Trip["coast_confirmed"]
                                                         else "; TORQUE-OFF UNCONFIRMED: " + ", ".join(Trip["unconfirmed"]))

    def VerifyProtectionCoast(self) -> None:
        self.LastCoastAttempt = time.monotonic()
        Unconfirmed = []
        # A lost serial port reaches no servo: the link supervisor (ServiceSerialLink) retries
        # this the moment the port is open again.
        if self.bus is not None and self.arm_connected and not self.SerialLinkLost():
            # Stop velocity registers first, in case torque-off cannot get
            # through, and remove torque LAST: a goal write re-enables torque on
            # these servos, so a speed write after torque-off re-energized the
            # arm on every retry. Never send a position goal during fault recovery.
            self.StopSpeedsBeforeTorqueOff(self.bus)
            # The driver attempts every motor even if an earlier motor fails.
            try:
                self.bus.disable_torque(num_retry=0)
            except Exception:
                pass
            for Name in MOTOR_NAMES:
                try:
                    if int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=0)):
                        Unconfirmed.append(Name)
                except Exception:
                    Unconfirmed.append(Name)
        else:
            Unconfirmed = list(MOTOR_NAMES)
        # Software commands are disabled even if a broken cable prevents
        # physical torque-off confirmation. Never claim confirmation from that.
        self.torque_enabled = False
        if self.ProtectionTrip is not None:
            self.ProtectionTrip.update(coast_confirmed=not Unconfirmed, unconfirmed=Unconfirmed)
            self.status = self.ProtectionStatus()

    @staticmethod
    def StopSpeedsBeforeTorqueOff(Bus) -> None:
        """Before a torque-off, in case it cannot get through: a velocity-mode joint's speed to 0, a position-mode joint's
        profile speed to 1 (parked slowly). A position-mode joint that already reads torque off is left alone: on these
        servos a Goal_Speed write energises it again, and hand guiding's floating joints were powered toward their stale
        goals for 10-25 ms before the torque-off that followed (2026-10-10 review M2)."""
        for Name in MOTOR_NAMES:
            try:
                Mode = Bus.read("Operating_Mode", Name, normalize=False, num_retry=0)
                if Mode != OperatingMode.VELOCITY.value and not int(Bus.read("Torque_Enable", Name, normalize=False, num_retry=0)):
                    continue
                Bus.write("Goal_Speed", Name, 0 if Mode == OperatingMode.VELOCITY.value else 1, normalize=False, num_retry=0)
            except Exception:
                pass

    # ------------------------------------------------------------------
    # USB serial link supervision
    # ------------------------------------------------------------------

    def SerialLinkLost(self) -> bool:
        """The bus's serial port itself failed and is not open again yet (FeetechMotorsBus.Reopen)."""
        return bool(self.bus is not None and getattr(self.bus, "PortLost", None))

    def RaiseIfSerialLinkLost(self, Exc: Exception) -> None:
        """A bus call failed because the port is gone: abort this frame for ServiceSerialLink.

        Called first in the handlers that latch a fault on a failed read or write. Without it a
        lost port latched "Cannot read <joint> status" and then failed every later call.
        """
        if self.SerialLinkLost():
            raise Exc if isinstance(Exc, PortLostError) else PortLostError(str(Exc))

    def MotionInProgress(self) -> bool:
        return (self.MotionRoute is not None or self.CalibrationActive or self.HandGuide is not None
                or any(S.command_raw is not None or S.homing for S in self.servos.values()))

    def CameraMustWait(self) -> bool:
        """The depth camera's Quiet: no open while the arm moves (MotionInProgress) or a motion is being checked and
        planned (MotionsStarting). Takes no lock: the camera calls it holding its OpenLock, which the bridge takes
        inside the motor lock (MotionStartGate)."""
        return bool(self.MotionsStarting) or self.MotionInProgress()

    @contextmanager
    def MotionStartGate(self):
        """Held with the motor lock from a motion's last check (MotionPreflight refuses while the camera opens) until it
        counts as moving (CameraMustWait), so no depth-camera open can start in between (DepthCamera.OpenLock)."""
        if self.Camera is None:
            yield
            return
        with self.Camera.OpenLock:
            yield

    def MotionStartRefusal(self) -> str | None:
        """Why no motion may start now: the bridge's startup warm-up, or a depth-camera open under way. Both freeze the
        control loop for seconds (the route check workers' spawn and the first camera open: 6.1-6.8 s about 6 s after
        each bridge start on 2026-10-25), which must never land inside a route."""
        Pending = self.WarmUp() if self.WarmUp is not None else None
        if Pending:
            return (f"Cannot move yet: the bridge is still starting ({Pending}), which can freeze the motor control loop "
                    "for seconds. Try again in a few seconds")
        if self.Camera is not None and self.Camera.Opening:
            return ("Cannot move while the depth camera opens: opening it can freeze the motor control loop for seconds. "
                    "Try again in a moment")
        # Another arm moving, or standing nobody knows where. Every motion is in MotionsStarting before it gets here, and
        # each arm reads the other's, so two arms checking at once cannot both start.
        return self.PeerMotionRefusal()

    def WaitForCameraOpen(self) -> None:
        """Off the motor lock, with the motion in MotionsStarting (no new open starts): let a depth-camera open under way
        finish, up to CameraOpenWaitS, so the motion starts after it instead of being refused."""
        Deadline = time.monotonic() + CameraOpenWaitS
        while self.Camera is not None and self.Camera.Opening and time.monotonic() < Deadline:
            time.sleep(0.05)

    def MovingRefusal(self, What: str) -> str | None:
        """Why What may not happen now: the arm is moving (a route, a stream, a hold correction), or holds a route it
        is about to carry on (RouteResume). Changing Home, a joint limit or a joint reading mid-route coasted every
        joint (2026-10-07 audit H2); now it waits."""
        if self.HandGuide is not None:
            return f"Hand guiding is on: press Hold here before {What}"
        if self.MotionInProgress() or self.RouteResumePending():
            return f"Wait for the arm to stop moving (or press Stop and hold) before {What}"
        return None

    def SerialLinkDownSeconds(self) -> float:
        Link, Now = self.SerialLink, time.monotonic()
        LostAt = Link.LostAt if Link.Down else (getattr(self.bus, "PortLostAt", None) or Now)
        return max(0.0, Now - LostAt)

    def SerialLinkCounts(self) -> dict[str, Any]:
        Link, Now = self.SerialLink, time.monotonic()
        return {"port": self.port, "drops_total": Link.DropsTotal,
                "drops_recent": sum(Now - At <= SerialLinkDropWindowS for At in Link.Drops),
                "drop_window_s": SerialLinkDropWindowS, "recoveries": Link.Recoveries, "failures": Link.Failures,
                "reopen_attempts": Link.Attempts}

    def SerialLinkDownText(self) -> str:
        """What is happening while the link is down, in plain words (the bridge status)."""
        Down, Trip = self.SerialLinkDownSeconds(), self.ProtectionTrip
        if Trip and not Trip["coast_confirmed"]:
            return (f"{self.MotionFault or Trip['reason']}. The servos keep their last command until the USB serial link returns "
                    f"(down {Down:.1f} s so far); torque-off is sent the moment it does. "
                    "Support the arm and check the USB cable.")
        if Down >= SerialLinkHoldWindowS:
            return f"USB serial link to the arm down for {Down:.1f} s; still trying to reconnect: check the USB cable"
        if self.torque_enabled:
            return (f"USB serial link to the arm dropped {Down:.1f} s ago; reconnecting "
                    "(the servos keep holding their last position)")
        return f"USB serial link to the arm dropped {Down:.1f} s ago; reconnecting"

    def LiveStatus(self) -> str:
        """The status of a healthy frame: a recent serial link or control delay note stays readable for a while."""
        Link = self.SerialLink
        if Link.Note and time.monotonic() - Link.NoteAt < SerialLinkNoteSeconds:
            return Link.Note
        # A route held after a joint left it: what it waits for, or why it was not resumed (until a motion starts or stops).
        Pending, Note = self.RouteResumePending(), self.RouteExitNote
        if Pending:
            return Pending["Status"]
        if Note and Note[2] == self.MotionEpoch and time.monotonic() - Note[1] < RouteExitNoteSeconds:
            return Note[0]
        if self.ControlDelayNote and time.monotonic() - self.ControlDelayNoteAt < ControlDelayNoteSeconds:
            return self.ControlDelayNote
        return "Bridge live"

    def SerialLinkSnapshot(self) -> dict[str, Any]:
        Link, Lost = self.SerialLink, self.SerialLinkLost()
        Recent = Link.Note and time.monotonic() - Link.NoteAt < SerialLinkNoteSeconds
        return {"state": "down" if Lost else "ok", "version": SerialLinkVersion,
                "down_s": round(self.SerialLinkDownSeconds(), 2) if Lost else None,
                "error": str(self.bus.PortLost) if Lost else None,
                "reopen_error": getattr(self.bus, "ReopenError", None) if Lost else None,
                "hold_window_s": SerialLinkHoldWindowS, **self.SerialLinkCounts(),
                "last_outage_s": Link.LastOutageS, "note": Link.Note if Recent else None,
                "note_age_s": round(time.monotonic() - Link.NoteAt, 1) if Recent else None}

    def ServiceSerialLink(self) -> bool:
        """Supervise the USB serial link; True when the bus can be used this frame.

        A drop is recorded once (BeginSerialOutage), and a move in progress is latched at once:
        its velocity streams run on unsupervised. The same port is reopened every
        SerialLinkReopenIntervalS, then every SerialLinkRetryIntervalS once the hold window has
        passed, which latches a fault while holding. A reopen ends in FinishSerialOutage.
        """
        if not self.SerialLinkLost():
            return True
        Link, Now = self.SerialLink, time.monotonic()
        if not Link.Down:
            self.BeginSerialOutage()
        Down = Now - Link.LostAt
        if Now - Link.LastAttempt >= (SerialLinkReopenIntervalS if Down < SerialLinkHoldWindowS else SerialLinkRetryIntervalS):
            Link.LastAttempt = Now
            Link.Attempts += 1
            if self.ReopenOnThisArm():
                return self.FinishSerialOutage()
        if not Link.WindowExpired and Down >= SerialLinkHoldWindowS:
            Link.WindowExpired = True
            Link.Failures += 1
            Reason = (f"USB serial link to the arm dropped and could not reconnect within {SerialLinkHoldWindowS:g} s: "
                      "check the USB cable")
            Details = {"error": Link.Error, "reopen_error": getattr(self.bus, "ReopenError", None),
                       "down_s": round(Down, 2), "serial_link": self.SerialLinkCounts()}
            if self.torque_enabled and not self.ProtectionTrip:
                self.LatchMotionFault(Reason, Details=Details)
            else:
                self.RecordBridgeEvent("serial_link_failed", Reason, Details=Details)
        self.status = self.SerialLinkDownText()
        return False

    def ReopenTarget(self) -> str | None:
        """The port to reopen this arm's lost bus on, or None: never another arm's adapter.

        Both arms' adapters share one USB hub (2026-11-17): a hub that drops and comes back can come back with the COM
        numbers swapped, and reopening the old name would then drive the other arm with this arm's calibration (or send
        it this arm's coast). So the old name is reopened only while it is this arm's adapter, or not listed at all (gone:
        the reopen fails; a test's fake port). Listed as another adapter: this arm's adapter where it is listed now, else
        nothing. Gone from the listing while the adapter it was connected on (ConnectedSerial) is listed under another
        name: that name. No disk access (ArmsConfig was read at start): this runs under the motor lock."""
        Old = str(getattr(self.bus, "port", "") or self.port)
        Listing = ArmPorts.ListPorts(self.ArmsConfig)
        Serial = getattr(self, "ConnectedSerial", None)
        Mine = lambda Each: Each["arm"] == self.ArmId or bool(Serial and Each["serial_number"] == Serial)
        Here = next((Each for Each in Listing if ArmPorts.NormalizePort(Each["device"]) == ArmPorts.NormalizePort(Old)), None)
        if Here is not None and Mine(Here):
            return Old
        Elsewhere = next((Each["device"] for Each in Listing if Mine(Each)), None)
        if Here is not None:
            return Elsewhere  # another adapter on the old name: this arm's own where it is now, or nothing
        return Elsewhere if Serial and Elsewhere else Old

    def ReopenOnThisArm(self) -> bool:
        """bus.Reopen() on this arm's own adapter (ReopenTarget), following it to its new COM name; False, and the link
        stays down, when it is not to be found."""
        Target = self.ReopenTarget()
        Old = str(getattr(self.bus, "port", "") or self.port)
        if Target is None:
            Note = (f"{Old} came back as another adapter, and the {self.Label()}'s own (USB serial "
                    f"{ArmPorts.ArmSerial(self.ArmId, self.ArmsConfig) or 'unknown'}) is not plugged in: not reopened")
            if getattr(self.bus, "ReopenError", None) != Note:
                self.bus.ReopenError = Note
                self.RecordBridgeEvent("serial_link_wrong_adapter", Note, Details={"port": Old}, Diagnostic=True)
            return False
        if ArmPorts.NormalizePort(Target) != ArmPorts.NormalizePort(Old):
            self.RecordBridgeEvent("serial_link_moved", f"The {self.Label()}'s adapter came back on {Target} (was {Old})",
                                   Details={"from": Old, "to": Target}, Diagnostic=True)
            self.bus.port = self.port = Target
        return self.bus.Reopen()

    def BeginSerialOutage(self, Latch: bool = True) -> None:
        """Record a new drop. Latch: a move in progress, or the drop limit reached, trips protection."""
        Link, Bus, Now = self.SerialLink, self.bus, time.monotonic()
        Link.Down, Link.WindowExpired = True, False
        Link.LostAt = getattr(Bus, "PortLostAt", None) or Now
        Link.Error = str(getattr(Bus, "PortLost", "") or "")
        Link.MovingAtLoss = self.MotionInProgress()
        # The last fresh positions: a holding joint must still be there after the drop.
        Link.PositionsAtLoss = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        for Servo in self.servos.values():
            Servo.FeedbackOk = False  # nothing is read until the port is back
        Link.Attempts, Link.LastAttempt = 0, 0.0
        Link.DropsTotal += 1
        Link.Drops.append(Now)
        Counts = self.SerialLinkCounts()
        self.RecordBridgeEvent("serial_link_lost", f"USB serial link to the arm dropped: {Link.Error}",
                               Details={"error": Link.Error, "moving": Link.MovingAtLoss, "serial_link": Counts})
        if not Latch or self.ProtectionTrip:
            return  # an existing trip only waits for the link to send its torque-off
        Details = {"error": Link.Error, "serial_link": Counts}
        if Link.MovingAtLoss:
            self.LatchMotionFault("USB serial link to the arm dropped during a move; the move is cancelled", Details=Details)
        elif self.torque_enabled and Counts["drops_recent"] >= SerialLinkDropLimit:
            self.LatchMotionFault(f"USB serial link to the arm dropped {Counts['drops_recent']} times in "
                                  f"{SerialLinkDropWindowS:g} s: check the USB cable and port", Details=Details)

    def FinishSerialOutage(self) -> bool:
        """The port is open again: send a pending torque-off, read every joint, then say what happened.

        True when this frame may go on with its normal reads and writes: the arm held still
        through the drop and every fresh read agrees. False when the frame ends here.
        """
        Link = self.SerialLink
        Outage = time.monotonic() - Link.LostAt
        Base = f"USB serial link dropped for {Outage:.1f} s; reconnected"
        self.LastProtectionPoll = 0.0  # temperatures are stale after a drop: read in the next frame
        Trip = self.ProtectionTrip
        if Trip and not Trip["coast_confirmed"]:
            # A latched fault (a move stopped, the hold window passed, a coast or stop requested)
            # sends its torque-off first. Stop and torque-off writes only take motion away.
            self.VerifyProtectionCoast()
            if self.SerialLinkLost():
                return False  # dropped again: the same outage goes on
            self._read_positions_locked()  # fresh positions for the display; the fault is already latched
            if self.SerialLinkLost():
                return False
            Confirmed = self.ProtectionTrip["coast_confirmed"]
            self.EndSerialOutage(Base + ("; all motors coasting. Support the arm, then press Hold." if Confirmed else
                                         "; torque-off still UNCONFIRMED on " + ", ".join(self.ProtectionTrip["unconfirmed"])
                                         + ". Support the arm."),
                                 Details={"coast_confirmed": Confirmed, "fault": self.MotionFault})
            return False
        Problems, Energised, Silent = self.ReadAfterSerialOutage()
        if self.SerialLinkLost():
            return False
        Holding = self.torque_enabled
        if (Problems and Holding) or Energised:
            # Holding: anything off. Coasting: a joint that holds torque all the same (a goal
            # write that went out as the link dropped, e.g. connect's Goal_Position seed) is
            # coasted now, never left energised and unsupervised behind "torque off".
            Reason = Base + ", but " + "; ".join(Problems) + ("" if Holding else " although the arm should be coasting")
            self.EndSerialOutage(Reason + ": coasting", Details={"problems": Problems})
            self.LatchMotionFault(Reason, Details={"problems": Problems, "outage_s": round(Outage, 2),
                                                   "serial_link": self.SerialLinkCounts()})
            return False
        # "Torque off" only for joints read as off: one that did not answer is unknown.
        Note = Base + ("; holding at the last position" if Holding else
                       "; torque is off on every joint that answered" if Silent else "; the arm is coasting (torque off)")
        self.EndSerialOutage(Note + (f" ({'; '.join(Problems)})" if Problems else ""), Details={"problems": Problems})
        return True

    def ReadAfterSerialOutage(self) -> tuple[list[str], list[str], list[str]]:
        """Fresh reads of every joint after a drop, before anything commands motion.

        Returns what disagrees, the joints holding torque while the arm should coast, and the
        joints that did not answer. Position, torque, hardware status and mode, each retried
        once. A holding joint must be torqued, fault-free, in position mode and within
        SerialLinkHoldDriftRaw of where it was before the drop; holding stops at the first
        joint that does not answer, coasting reads on to find any joint still energised.
        """
        return self.ReadEveryJoint(self.SerialLink.PositionsAtLoss, "while the link was down")

    def ReadEveryJoint(self, Before: dict[str, int], While: str) -> tuple[list[str], list[str], list[str]]:
        """ReadAfterSerialOutage's reads and checks, against Before (raw positions) for a time the bridge did
        not watch the arm (While, for the drift message): after a serial link drop or a delayed control frame."""
        Problems, Holding = [], self.torque_enabled
        Energised, Silent = [], []
        for Servo in self.servos.values():
            Servo.FeedbackOk = False
        for Name in MOTOR_NAMES:
            Servo = self.servos[Name]
            try:
                # While holding, one unanswered read is not a joint that did not answer (review round 3 finding 4): a
                # position is read once more (a second failure is a problem), torque and status go to fresh status
                # readings (ConfirmedStatusProblems), the mode to two fresh reads (ConfirmedModeProblems).
                Raw = self.ReadJointRegister("Present_Position", Name, Holding)
                if isinstance(Raw, Exception):
                    Raw = int(self.bus.read("Present_Position", Name, normalize=False, num_retry=1))
                Torque = self.ReadJointRegister("Torque_Enable", Name, Holding)
                Bits = self.ReadJointRegister("Hardware_Error_Status", Name, Holding)
                Mode = self.ReadJointRegister("Operating_Mode", Name, Holding)
            except Exception as Exc:
                if self.SerialLinkLost():
                    break
                Problems.append(f"{Name} did not answer ({Exc})")
                Silent.append(Name)
                if Holding:
                    break
                continue
            Servo.present_raw, Servo.HardwareRaw, Servo.FeedbackOk = Raw % RESOLUTION, Raw, True
            Failed = isinstance(Torque, Exception) or isinstance(Bits, Exception)
            if Torque and not Holding:
                Energised.append(Name)
            if Holding and (Failed or not Torque or Bits):
                # One reading is not a fault here either (review round 1 finding 10): read again as the frame does.
                Problems.extend(self.ConfirmedStatusProblems(Name, Torque, Bits, While))
                if self.SerialLinkLost():
                    break
            else:
                if Torque != Holding:
                    Problems.append(f"{Name} torque is {'on' if Torque else 'off'}")
                if Bits:
                    Problems.append(f"{Name} reports hardware status {Bits}")
            if Holding and Mode != OperatingMode.POSITION.value:
                Problems.extend(self.ConfirmedModeProblems(Name, Mode, While))
                if self.SerialLinkLost():
                    break
            Moved = self._circular_raw_distance(Servo.present_raw, Before.get(Name, Servo.present_raw))
            if Holding and Moved > SerialLinkHoldDriftRaw:
                Problems.append(f"{Name} moved {Moved} steps {While}")
        return Problems, Energised, Silent

    def ConfirmedStatusProblems(self, Name: str, Torque: int | Exception, Bits: int | Exception, While: str) -> list[str]:
        """ReadEveryJoint's check of a holding joint whose one read showed torque off or a status bit, or did not answer
        (round 3 finding 4): two fresh status readings (ReadServoStatus), and a problem only when both show one with
        telemetry a servo can report, or when neither answered. One corrupted, contradicted or unanswered read coasted a
        holding arm after a control delay or a serial link drop (review round 1 finding 10). Anything else is a
        protection_glitch: the frame's own status check, which runs before any write, reads the joint again with its
        streak rules (CorruptStatusPersists)."""
        Readings: list[tuple[int, dict[str, Any]] | Exception] = []
        for _ in range(2):
            try:
                Readings.append(self.ReadServoStatus(Name))
            except Exception as Exc:
                if self.SerialLinkLost():
                    return []
                Readings.append(Exc)
        if all(not isinstance(Each, Exception) and Each[0] for Each in Readings):
            Confirmed = Readings[-1][0]
            return (([f"{Name} torque is off"] if Confirmed & (1 << 7) else [])
                    + ([f"{Name} reports hardware status {Confirmed & 0x7F}"] if Confirmed & 0x7F else []))
        if all(isinstance(Each, Exception) and not isinstance(Each, CorruptStatusReply) for Each in Readings):
            return [f"{Name} status did not answer ({Readings[-1]})"]
        Shown = next((Each for Each in Readings if isinstance(Each, Exception) or Each[0]), None)
        if isinstance(Torque, Exception) or isinstance(Bits, Exception):
            Register = "Torque_Enable" if isinstance(Torque, Exception) else "Hardware_Error_Status"
            Value, Note = None, f"{Register} did not answer"
        elif not Torque:
            Register, Value, Note = "Torque_Enable", 0, "torque read off"
        else:
            Register, Value, Note = "Hardware_Error_Status", Bits, f"status bits {Bits}"
        Details = {"first_read": {"torque": str(Torque) if isinstance(Torque, Exception) else int(Torque),
                                  "bits": str(Bits) if isinstance(Bits, Exception) else Bits}}
        if Shown is not None:
            Details.update(self.StatusGlitchDetails(Shown)[3])
        self.NoteProtectionGlitch(Name, Register, Value, f"{Note} {While}; read again, not confirmed", Details)
        return []

    def ReadJointRegister(self, Register: str, Name: str, Holding: bool) -> int | Exception:
        """One of ReadEveryJoint's reads: while holding, a failed read is returned (the caller reads it again) rather than
        raised; coasting, a failed read is a joint that did not answer, as is any failure once the link is lost."""
        try:
            return int(self.bus.read(Register, Name, normalize=False, num_retry=1))
        except Exception as Exc:
            if not Holding or self.SerialLinkLost():
                raise
            return Exc

    def ConfirmedModeProblems(self, Name: str, Mode: int | Exception, While: str) -> list[str]:
        """ReadEveryJoint's check of a holding joint whose one Operating_Mode read was not position mode, or did not answer:
        two fresh reads, and a problem only when both read a mode other than position, or neither answered. One corrupted
        byte there (the 10-22 corruption read Lock 28) coasted a healthy holding arm after a control delay or a serial link
        drop (review round 2 finding 3). Anything else is a protection_glitch."""
        Reads: list[int | Exception] = []
        for _ in range(2):
            try:
                Reads.append(int(self.bus.read("Operating_Mode", Name, normalize=False, num_retry=1)))
            except Exception as Exc:
                if self.SerialLinkLost():
                    return []
                Reads.append(Exc)
        if all(not isinstance(Each, Exception) and Each != OperatingMode.POSITION.value for Each in Reads):
            return [f"{Name} is not in position mode"]
        if isinstance(Mode, Exception) and all(isinstance(Each, Exception) for Each in Reads):
            return [f"{Name} Operating_Mode did not answer ({Reads[-1]})"]
        self.NoteProtectionGlitch(Name, "Operating_Mode", None if isinstance(Mode, Exception) else Mode,
                                  f"{'did not answer' if isinstance(Mode, Exception) else f'read {Mode}'} {While}; "
                                  "read again, not confirmed",
                                  {"first_read": str(Mode) if isinstance(Mode, Exception) else Mode,
                                   "reads": [str(Each) if isinstance(Each, Exception) else Each for Each in Reads]})
        return []

    def EndSerialOutage(self, Note: str, Details: dict[str, Any] | None = None) -> None:
        """Close the current drop: count it, record it and show Note as the status."""
        Link = self.SerialLink
        Outage = self.SerialLinkDownSeconds()
        Link.Down = False
        Link.Recoveries += 1
        Link.LastOutageS = round(Outage, 2)
        Link.Note, Link.NoteAt = Note, time.monotonic()
        self.RecordBridgeEvent("serial_link_recovered", Note,
                               Details={"outage_s": round(Outage, 2), "error": Link.Error,
                                        "serial_link": self.SerialLinkCounts(), **(Details or {})})
        self.status = Note

    def CheckMotorProtection(self, BeforeArm: bool = False) -> None:
        Now = time.monotonic()
        if not self.arm_connected or self.bus is None:
            return
        if BeforeArm or Now - self.LastProtectionPoll >= .25:
            self.LastProtectionPoll = Now
            for Name in MOTOR_NAMES:
                try:
                    Temperature = int(self.bus.read("Present_Temperature", Name, normalize=False, num_retry=1))
                    if not 0 <= Temperature <= 150:
                        raise ValueError("invalid temperature feedback")
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    if BeforeArm:
                        raise RuntimeError(f"Cannot verify {Name} temperature: {Exc}")
                    # One missed reply is not lost feedback: 2026-10-12 16:17:25 one coasted a healthy arm, every
                    # position reading fine. Trip once ProtectionFeedbackMisses polls in a row failed, or at once when
                    # this joint's position did not read either (the servo itself silent).
                    Misses = self.TemperatureMisses[Name] = self.TemperatureMisses.get(Name, 0) + 1
                    if Misses >= ProtectionFeedbackMisses or not self.servos[Name].FeedbackOk:
                        self.TripProtection(f"Lost {Name} protection feedback: {Exc}" + (f" ({Misses} polls in a row)" if Misses > 1 else ""),
                                            Joint=Name, Details={"error": str(Exc), "misses": Misses,
                                                                 "feedback_ok": self.servos[Name].FeedbackOk})
                        return
                    self.NoteProtectionGlitch(Name, "Present_Temperature", None, "missed reply; read again at the next poll",
                                              {"error": str(Exc), "misses": Misses, "limit": ProtectionFeedbackMisses})
                    continue
                self.TemperatureMisses[Name] = 0
                Again = Temperature  # the over-limit re-read, once taken
                Limit = ProtectionRearmTemperatureC if BeforeArm else ProtectionTemperatureC
                if Temperature >= Limit:
                    # Confirm before acting: a lone corrupted byte read 83 C on a 28 C servo and
                    # dropped the arm mid-route. Real heating takes minutes, a re-read milliseconds.
                    try:
                        Confirm = int(self.bus.read("Present_Temperature", Name, normalize=False, num_retry=1))
                        if not 0 <= Confirm <= 150:
                            raise ValueError("invalid temperature feedback")
                    except Exception as Exc:
                        # A missed re-read confirms nothing (review round 1 finding 7): it was taken as confirmation,
                        # so one corrupted reply plus one missed reply coasted the arm.
                        self.RaiseIfSerialLinkLost(Exc)
                        if BeforeArm:
                            raise RuntimeError(f"Cannot verify {Name} temperature: read {Temperature} C, re-read failed: {Exc}")
                        self.NoteProtectionGlitch(Name, "Present_Temperature", Temperature,
                                                  f"read {Temperature} C, re-read failed; read again at the next poll",
                                                  {"read_c": Temperature, "error": str(Exc)})
                        continue
                    if 0 <= Confirm < Limit:
                        self.NoteProtectionGlitch(Name, "Present_Temperature", Temperature, f"read {Temperature} C, re-read {Confirm} C",
                                                  {"read_c": Temperature, "confirmed_c": Confirm})
                        Temperature = Confirm
                    else:
                        Again = Confirm
                self.ProtectionTelemetry[Name] = {"temperature_c": Temperature, "at_s": time.time()}
                Corrupt = Name in self.ActiveStatusStreaks()
                if Temperature < Limit:
                    self.TemperatureHotSince.pop(Name, None)
                    self.TemperatureDiscounted.discard(Name)
                    continue
                if BeforeArm:
                    raise RuntimeError(f"{Name} is {Temperature} C; cool below {Limit} C before Hold")
                # Over the limit on the read and its re-read: it trips once every counted poll has said so for
                # ProtectionHotConfirmS. A poll that looks like the corruption itself is left out, neither counted nor
                # restarting the count (review round 3 finding 2): a re-read that disagrees, or, in a corrupted status
                # streak of this joint, ServoHotC or more (the 2026-10-22 replies read 90 C: review round 1 finding 6,
                # round 2 finding 2; a real reading that hot is the servo's own overheat protection's). A steady plausible
                # over-limit reading counts, streak or not: discounting every poll in a streak hid a real 65 C while the
                # status read corrupted on most frames. A gap over ProtectionHotGapS between counted polls starts again.
                Looks = (f"its re-read read {Again} C" if abs(Again - Temperature) > ProtectionTemperatureAgreeC else
                         f"{Temperature} C, as the corrupted replies read" if Corrupt and Temperature >= ServoHotC else None)
                if Looks is not None:
                    if Name not in self.TemperatureDiscounted:
                        self.TemperatureDiscounted.add(Name)
                        self.NoteProtectionGlitch(Name, "Present_Temperature", Temperature,
                                                  f"read {Temperature} C, left out of the over-limit count: {Looks}",
                                                  {"read_c": Temperature, "re_read_c": Again, "limit_c": Limit,
                                                   "status_corrupt": Corrupt, "discounted": Looks})
                    continue
                self.TemperatureDiscounted.discard(Name)
                Previous = self.TemperatureHotSince.get(Name)
                New = Previous is None or Now - Previous[1] > ProtectionHotGapS
                Since = Now if New else Previous[0]
                self.TemperatureHotSince[Name] = (Since, Now)
                if Now - Since >= ProtectionHotConfirmS:
                    self.TemperatureHotSince.pop(Name, None)
                    self.TripProtection(f"{Name} temperature {Temperature} C reached software limit {Limit} C", Joint=Name,
                                        Details={"temperature_c": Temperature, "limit_c": Limit, "hot_s": round(Now - Since, 2),
                                                 "status_corrupt": Corrupt})
                    return
                if New:
                    self.NoteProtectionGlitch(Name, "Present_Temperature", Temperature,
                                              f"read {Temperature} C twice; trips once it persists {ProtectionHotConfirmS:g} s",
                                              {"read_c": Temperature, "limit_c": Limit, "status_corrupt": Corrupt})
        if BeforeArm or not self.torque_enabled or self.MotionFault:
            return
        for Name, Servo in self.servos.items():
            Error = abs(self._slider_track_error(Servo))
            # A grasp can stop the jaws anywhere short of the target, a thin object only a few steps short.
            Grasp = Servo.command_raw is not None and self.GraspClosing(Servo)
            if Servo.command_raw is None or Error <= (self._slider_goal_tolerance_raw(Name) if Grasp
                                                      else max(30, self._slider_goal_tolerance_raw(Name) * 2)
                                                      if Name == GRIPPER_NAME else max(StallNearRaw, self._slider_goal_tolerance_raw(Name) * 2)):
                self.ProtectionProgress.pop(Name, None)
                continue
            Previous = self.ProtectionProgress.get(Name)
            # Under the grasp's lower threshold a record survives the switch to the next
            # route stage, whose farther target reads as lost progress: it starts afresh.
            if Previous is None or Error <= Previous[0] - 2 or (Grasp and Previous[2] != Servo.target_raw):
                self.ProtectionProgress[Name] = (Error, Now, Servo.target_raw)
            elif Grasp and Now - Previous[1] >= GRIPPER_GRASP_STALL_SECONDS:
                if not self.HoldGrasp(Servo, Error, Now - Previous[1]):
                    return
            elif Now - Previous[1] >= self.StallTripSeconds(Name, Error):
                Stall = self.StallTripSeconds(Name, Error)
                Reason = (f"{Name} stalled: no progress toward its target for {Stall:g} seconds "
                          + (f"(contact risk {self.RouteContactRisk:.2f} on this route leg) " if Stall < ProtectionStallSeconds else "")
                          + f"(stopped at raw {Servo.present_raw}, target {Servo.target_raw}: it may be physically blocked)")
                Details = {"error_raw": round(Error), "error_at_last_progress_raw": round(Previous[0]),
                           "stalled_s": round(Now - Previous[1], 3),
                           "present_raw": Servo.present_raw, "target_raw": Servo.target_raw}
                self.RequireTripAcknowledgement(Name, "stall", Reason, Details)
                self.TripProtection(Reason, Joint=Name, Details=dict(Details, cause="stall", acknowledge="required"))
                self.NoteTripAcknowledgement()
                return

    def StallTripSeconds(self, Name: str, Error: float) -> float:
        """How long a joint may make no progress before the stall trip (RISK-SCALED PROTECTION)."""
        Risk = float(getattr(self, "RouteContactRisk", 0.0) or 0.0)
        if Name != GRIPPER_NAME and Risk >= RouteRunner.RiskSensitiveAt and Error > RiskStallMinRaw:
            return RiskStallSeconds
        return ProtectionStallSeconds

    def GraspClosing(self, Servo: ServoRuntime) -> bool:
        """The gripper is closing on a route that moves nothing else from this stage on.

        Only such a commanded close becomes a grasp when it stalls (GRIPPER_GRASP_STALL_SECONDS).
        Opening into something, or closing while arm joints also move, keeps the stall trip. Home's close
        is such a stage: the last of its route, once the arm has arrived (PlanHomeRoute).
        """
        if Servo.name != GRIPPER_NAME or self.MotionRoute is None or self._slider_track_error(Servo) >= 0:
            return False
        return self.RouteMovesOnlyGripper()

    def RouteMovesOnlyGripper(self) -> bool:
        """The running route moves nothing but the gripper from this stage on: Home's close once the arm has arrived
        (PlanHomeRoute), or a gripper move. Every arm joint is then where the route leaves it, parked or settling there."""
        Route = self.MotionRoute
        return Route is not None and all(Point[Name] == Route["Start"][Name] for Point in Route["Path"][Route["Index"]:]
                                         for Name in MOTOR_NAMES if Name != GRIPPER_NAME)

    def HoldGrasp(self, Servo: ServoRuntime, Error: float, StalledFor: float) -> bool:
        """The gripper stopped on something while closing: hold it as a grasp instead of coasting the arm.

        The jaws stay squeezed on the object (SqueezeGrasp) and the gripper-only route ends
        there, as a completed one does. False after tripping protection, as the stall would
        have, when the hold could not be written.
        """
        Route, Present = self.MotionRoute, Servo.present_raw
        try:
            Goal = self.SqueezeGrasp(Servo, Present)
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            self.TripProtection(f"{Servo.name} stalled while closing and its grasp hold could not be written: {Exc}",
                                Joint=Servo.name, Details={"error": str(Exc), "error_raw": round(Error), "present_raw": Present})
            return False
        self.RecordBridgeEvent("grasp_hold", "Gripper stopped on an object while closing; holding it", Servo.name,
                               {"present_raw": Present, "goal_raw": Goal, "commanded_raw": Route["Path"][-1][Servo.name],
                                "squeeze_raw": GRIPPER_GRASP_SQUEEZE_RAW, "error_raw": round(Error),
                                "stalled_s": round(StalledFor, 3),
                                # The level it closed with (GripStrength.py); absent: full strength.
                                **({"grip": self.GripStrength} if self.GripStrength else {})})
        self.ProtectionProgress.pop(Servo.name, None)
        self.RouteEndedAsPlanned(Route)  # a grasp: the close met its object, as planned
        self.MotionRoute = None
        self.ClearRouteScene()
        self.CalibrationActive = False
        self.MotionDeadline = 0.0
        for Other in self.servos.values():
            Other.homing = False
        self.status = f"Gripper holding an object at raw {Present}"
        return True

    def SqueezeGrasp(self, Servo: ServoRuntime, FromRaw: int, tolerant: bool = False) -> int:
        """Hold the gripper in position mode GRIPPER_GRASP_SQUEEZE_RAW steps more closed than FromRaw.

        The servo's own position loop then presses on the object with a force bounded by
        that offset. Its target stays on the jaws (_write_active_slider_commands_locked keeps
        it there), so no correction drives them further into the object. Returns the goal.

        tolerant (StopMotion, for a gripper whose replies read corrupted) is _stop_slider_velocity_locked's: one garbled
        read-back or failed write of the squeeze is confirmed before it coasts the arm (review round 6, findings 3-4: the
        strict read-back coasted every joint mid-carry and dropped the object). Every other caller keeps it strict.
        """
        Steps = getattr(self, "GraspSqueezeRaw", GRIPPER_GRASP_SQUEEZE_RAW)  # the demo's squeeze, while on
        Closer = Steps if Servo.arc_inverted else -Steps
        Servo.target_raw = self._clamp_raw(Servo, FromRaw + Closer)
        self._stop_slider_velocity_locked(Servo, hold_target=True, num_retry=1, tolerant=tolerant)
        Goal = Servo.target_raw
        Servo.target_raw = self._clamp_raw(Servo, Servo.present_raw)
        Servo.GraspHold = True
        return Goal

    def SetGripStrength(self, Path, Start, Grip: str | None = None) -> None:
        """The gripper's Torque_Limit for a route about to start from Start (GripStrength.py). Called with the lock, before
        the route's first write.

        A route that closes the jaws and was asked with a level (Grip: a gripper move_servo's "grip") closes at that
        level's limit, written and read back here; it stays through the grasp hold that follows. Any other route that
        moves the gripper (an opening, a close without a level, a tip move or Home that opens it) gets the full limit
        back first, when it is lowered. A route that leaves the gripper where it is changes nothing: a held object keeps
        the grip it was closed with. Never above GripStrength.Full, which is what every close ran with before.
        Raises (the caller refuses the move, nothing sent) when the limit cannot be written and read back.
        """
        Servo = self.servos[GRIPPER_NAME]
        if self.bus is None or all(Point[GRIPPER_NAME] == Start[GRIPPER_NAME] for Point in Path):
            return
        Closing = self._slider_track_pos(Servo, Path[-1][GRIPPER_NAME]) < self._slider_track_pos(Servo, Start[GRIPPER_NAME])
        Level = GripStrength.Normalize(Grip) if Closing else None
        Limit = GripStrength.TorqueLimit(Level)
        if Limit >= GripStrength.Full and self.GripStrength is None:
            return  # full, as it already is: nothing to write (every move before grip strength)
        Before = self.GripStrength
        if Limit < GripStrength.Full:
            # Remembered before the write: one that reached the servo and then failed its read-back is still written
            # back to full before the gripper's next move.
            self.GripStrength = {"level": Level, "torque_limit": Limit}
        try:
            self.bus.write("Torque_Limit", GRIPPER_NAME, Limit, normalize=False, num_retry=1)
            Read = int(self.bus.read("Torque_Limit", GRIPPER_NAME, normalize=False, num_retry=1))
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            raise ValueError(f"The gripper's grip strength could not be set ({Exc}). No motion sent.") from None
        if Read != Limit:
            raise ValueError(f"The gripper's grip strength could not be set (Torque_Limit read back {Read}, not {Limit}). "
                             "No motion sent.")
        if Limit >= GripStrength.Full:
            self.GripStrength = None
        if self.GripStrength != Before:
            self.RecordBridgeEvent("grip_strength", f"Gripper closing {Level}: Torque_Limit {Limit} of {GripStrength.Full}"
                                   if self.GripStrength else f"Gripper back at full strength: Torque_Limit {Limit}",
                                   GRIPPER_NAME, {"level": Level, "torque_limit": Limit, "full": GripStrength.Full,
                                                  "before": Before}, Diagnostic=True)

    def SetGraspSqueeze(self, On: bool) -> tuple[bool, str]:
        """The bottle demo's squeeze (DemoSqueezeRaw): a gripper holding what it closed on (GraspHold) presses it at
        DemoSqueezeTorqueLimit (On), or goes back to the grasp hold's GRIPPER_GRASP_SQUEEZE_RAW (off). Refused, nothing
        written, unless the arm is connected and holding, stands still, has no fault or trip, and its gripper is in a
        grasp hold; On only with the gripper under DemoSqueezeMaxStartC. The limit is written and read back first, and
        stays until the gripper next moves (SetGripStrength) or Hold writes the full one."""
        with self.lock:
            Servo, Name = self.servos[GRIPPER_NAME], self.Label()
            if not On and (not Servo.GraspHold or not self.arm_connected or self.bus is None or not self.torque_enabled):
                # Nothing to ease: the jaws let go, or the arm stopped holding (which wrote its own goal).
                self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
                return True, f"{Name.capitalize()} gripper squeeze off (nothing held)"
            if not self.arm_connected or self.bus is None or not self.torque_enabled:
                return False, f"The {Name} is not holding: no squeeze"
            if self.MotionFault or self.ProtectionTrip or self.TripsToAcknowledge:
                return False, f"The {Name} has a fault to clear first: no squeeze"
            if self.MotionInProgress() or self.RouteResumePending():
                return False, f"The {Name} is moving: no squeeze"
            if not Servo.GraspHold:
                return False, f"The {Name}'s jaws hold nothing (no grasp hold): no squeeze"
            if On:
                Temperature = (self.ProtectionTelemetry.get(GRIPPER_NAME) or {}).get("temperature_c")
                if Temperature is None or Temperature >= DemoSqueezeMaxStartC:
                    return False, (f"The {Name}'s gripper is {Temperature if Temperature is not None else 'an unknown'} C: a "
                                   f"squeeze starts only under {DemoSqueezeMaxStartC} C. Let it cool")
                try:
                    self.bus.write("Torque_Limit", GRIPPER_NAME, DemoSqueezeTorqueLimit, normalize=False, num_retry=1)
                    Read = int(self.bus.read("Torque_Limit", GRIPPER_NAME, normalize=False, num_retry=1))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    return False, f"The {Name}'s squeeze could not be set ({Exc}): no squeeze"
                if Read != DemoSqueezeTorqueLimit:
                    return False, f"The {Name}'s gripper Torque_Limit read back {Read}, not {DemoSqueezeTorqueLimit}: no squeeze"
                self.GripStrength = {"level": "squeeze", "torque_limit": DemoSqueezeTorqueLimit}
                self.GraspSqueezeRaw, self.SqueezeSince = DemoSqueezeRaw, time.monotonic()
            else:
                self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
            try:
                Goal = self.SqueezeGrasp(Servo, Servo.present_raw)
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
                self.TripProtection(f"The {Name}'s gripper squeeze could not be written: {Exc}", Joint=GRIPPER_NAME,
                                    Details={"error": str(Exc)})
                return False, self.status
            self.RecordBridgeEvent("demo_squeeze", f"Gripper squeeze {'on' if On else 'off'}", GRIPPER_NAME,
                                   {"on": On, "goal_raw": Goal, "present_raw": Servo.present_raw,
                                    "squeeze_raw": self.GraspSqueezeRaw, "torque_limit": DemoSqueezeTorqueLimit if On else None},
                                   Diagnostic=True)
            return True, f"{Name.capitalize()} gripper squeeze {'on' if On else 'off'}"

    def CheckDemoWatch(self) -> None:
        """The bottle demo's watch, every control frame with the lock: a squeeze left on past DemoSqueezeMaxS goes back to
        the grasp hold (heat), and while LoadWatch names joints each one's Present_Load magnitude is read and its peak
        kept (the twist's load, BottleDemo.CapFree). A load that does not read is skipped: the next frame reads it."""
        if self.bus is None or not self.torque_enabled:
            return
        if self.SqueezeSince is not None and time.monotonic() - self.SqueezeSince > DemoSqueezeMaxS:
            Servo = self.servos[GRIPPER_NAME]
            self.GraspSqueezeRaw, self.SqueezeSince = GRIPPER_GRASP_SQUEEZE_RAW, None
            if Servo.GraspHold and not self.MotionFault:
                try:
                    self.SqueezeGrasp(Servo, Servo.present_raw)
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    self.TripProtection(f"The gripper's squeeze could not be eased after {DemoSqueezeMaxS:g} s: {Exc}",
                                        Joint=GRIPPER_NAME, Details={"error": str(Exc)})
                    return
            self.RecordBridgeEvent("demo_squeeze", f"Gripper squeeze eased after {DemoSqueezeMaxS:g} s", GRIPPER_NAME,
                                   {"on": False, "timeout_s": DemoSqueezeMaxS}, Diagnostic=True)
        Watch = self.LoadWatch
        if Watch is None:
            return
        for Name in list(Watch):
            try:
                Raw = int(self.bus.read("Present_Load", Name, normalize=False, num_retry=0))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                continue
            if not 0 <= Raw < 2048:
                continue  # not a load reading (11 bits)
            Magnitude = Raw & 0x3FF if Raw >= 1024 else Raw  # sign in bit 10
            if Magnitude <= ServoLoadMaximum:
                Watch[Name] = max(Watch[Name], Magnitude)

    def SampleGripperLoad(self) -> None:
        """The gripper's Present_Load every GRIPPER_LOAD_EVERY_S with torque on, with the lock: its magnitude in percent of
        the servo's maximum (0.1% steps, sign in bit 10), where the jaws were and whether the grasp hold is on. Only
        reported (state "gripper_load"): a reading that fails or is out of range is skipped, the next one replaces it."""
        if self.bus is None or not self.torque_enabled:
            return
        Now = time.monotonic()
        if Now - self.GripperLoadAt < GRIPPER_LOAD_EVERY_S:
            return
        self.GripperLoadAt = Now
        try:
            Raw = int(self.bus.read("Present_Load", GRIPPER_NAME, normalize=False, num_retry=0))
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            return
        if not 0 <= Raw < 2048:
            return
        Magnitude = Raw & 0x3FF if Raw >= 1024 else Raw
        if Magnitude > ServoLoadMaximum:
            return
        Servo = self.servos[GRIPPER_NAME]
        self.GripperLoad = {"percent": round(Magnitude / 10, 1), "raw": Raw, "present_raw": Servo.present_raw,
                            "target_raw": Servo.target_raw, "grasp_hold": bool(Servo.GraspHold), "at_s": round(time.time(), 2)}

    def PlanWaypointRoute(self, Waypoints: list[dict[str, int]]):
        """A route through given joint goals (raw; a joint a goal leaves out stays where it is), in order, each leg
        straight in joint space: the bottle demo's moves near the bottle (in along the fingers, up off the desk, the twist
        about the cap's axis), which must go exactly where they were planned, not round anything. Certified stage by stage
        as a planned route is (CertifyRoutePath: the basket, the body, the other arm, the demo's solids), with waypoint
        reach assigned as PlanMotionRoute does. Raises ValueError with the failing stage's reason."""
        Current = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Path = Collision.RoutePath([{**Current, **{Name: int(Raw) for Name, Raw in Point.items()}} for Point in Waypoints])
        if not len(Path):
            raise ValueError("No waypoints: nothing to move")
        Relief = self.CollisionWorld().StartRelief(Collision.Np.array(
            [self._ik_angle_from_raw(Servo, Servo.present_raw) for Servo in self.servos.values()]))
        self.CertifyRoutePath(Path, Relief)
        return self.AssignRouteReach(Path)

    def BlendGripper(self, Path, Raw: int, AtEnd: bool, Fraction: float = None):
        """JAWS WHILE MOVING (Aaran 2026-12-15: open jaws left over the basket hit its inside wall on the way back): a
        planned route (a RoutePath from where the arm stands) with the gripper moved to Raw during the arm's motion
        instead of as a stop of its own. AtEnd: the jaws open over the last Fraction of the final stage (a release
        into the drop); otherwise they move over the first Fraction of the first stage and stay there (closed early on
        the way back). A waypoint is put on the stage's own straight joint-space line where the jaws start (AtEnd) or
        finish moving, tight (every joint arrives there, no reach). The new route is certified stage by stage again.
        Raises ValueError as PlanWaypointRoute does."""
        Fraction = GRIPPER_BLEND_FRACTION if Fraction is None else Fraction
        Current = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Points = [dict(Point) for Point in Path]
        if not Points:
            raise ValueError("No waypoints: nothing to move")
        End = len(Points) - 1
        Before, After = (Points[End - 1] if End else Current, Points[End]) if AtEnd else (Current, Points[0])
        Share = 1.0 - Fraction if AtEnd else Fraction
        Split = {}
        for Name, Servo in self.servos.items():
            A, B = self._ik_angle_from_raw(Servo, Before[Name]), self._ik_angle_from_raw(Servo, After[Name])
            Split[Name] = Before[Name] if A == B else self._ik_raw_from_angle(Servo, A + (B - A) * Share)
        Shift = lambda Indices, At: {Index + (Index >= At) for Index in Indices}
        if AtEnd:
            Split[GRIPPER_NAME] = Before[GRIPPER_NAME]
            Points[End][GRIPPER_NAME] = int(Raw)
            Points.insert(End, Split)
            Tight = Shift(getattr(Path, "Tight", ()), End) | {End}
            Arrive = Shift(getattr(Path, "Arrive", ()), End)
            Reach = {Index: Value for Index, Value in getattr(Path, "Reach", {}).items() if Index < End}
        else:
            Split[GRIPPER_NAME] = int(Raw)
            for Point in Points:
                Point[GRIPPER_NAME] = int(Raw)
            Points.insert(0, Split)
            Tight = Shift(getattr(Path, "Tight", ()), 0) | {0}
            Arrive = Shift(getattr(Path, "Arrive", ()), 0)
            Reach = {Index + 1: Value for Index, Value in getattr(Path, "Reach", {}).items()}
        Out = Collision.RoutePath(Points, Tight, Arrive, Reach)
        self.CertifyRoutePath(Out, self.CollisionWorld().StartRelief(Collision.Np.array(
            [self._ik_angle_from_raw(Servo, Servo.present_raw) for Servo in self.servos.values()])))
        return Out

    def PrepareCalibration(self) -> dict[str, Any]:
        """Explicit retry of a stopped software timeout; never starts motion."""
        with self.lock:
            if self.HandGuide is not None:
                return {"ok": False, "error": "Hand guiding is on: press Hold here before calibration.", "state": self.state_snapshot()}
            if self.ProtectionTrip:
                return {"ok": False, "error": "Protection is latched. Resolve the cause, support the arm, then explicitly enable Hold.", "state": self.state_snapshot()}
            try:
                if not self.arm_connected or self.bus is None:
                    raise RuntimeError("Connect the arm first.")
                Recovering = bool(self.MotionFault and self.MotionFault.startswith("Motion settling timed out"))
                if self.MotionFault and not Recovering:
                    raise RuntimeError(self.MotionFault + ". Resolve the fault before calibration.")
                # A route parked between waypoints has no stream running, and the epoch bumped below ends it.
                if self.MotionRoute is not None or any(Servo.command_raw is not None for Servo in self.servos.values()):
                    raise RuntimeError("Wait for the arm to finish moving before calibration.")
                if Recovering and not self.torque_enabled:
                    raise RuntimeError("Enable Hold before retrying the motion timeout.")
                if not self._read_positions_locked():
                    raise RuntimeError("Joint feedback unavailable; calibration cannot start.")
                if not self.last_refresh_s or time.monotonic() - self.last_refresh_s > 0.5:
                    raise RuntimeError("Bridge control heartbeat is stale; calibration cannot start.")
                for Name, Servo in self.servos.items():
                    Bits = self.bus.read("Hardware_Error_Status", Name, normalize=False, num_retry=0)
                    Torque = bool(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=0))
                    if Bits or getattr(self.bus, "PacketFaults", {}).get(Name):
                        raise RuntimeError(f"{Name} reports a hardware fault; resolve it before calibration.")
                    if Torque != self.torque_enabled:
                        raise RuntimeError(f"{Name} torque state is unexpected; resolve it before calibration.")
                    if Recovering:
                        Mode = self.bus.read("Operating_Mode", Name, normalize=False, num_retry=0)
                        Goal = self.bus.read("Goal_Position", Name, normalize=False, num_retry=0)
                        Moving = self.bus.read("Moving", Name, normalize=False, num_retry=0)
                        if (Mode != OperatingMode.POSITION.value or Moving
                                or abs(Goal - Servo.HardwareRaw) > self._slider_goal_tolerance_raw(Name)):
                            raise RuntimeError(f"{Name} is not settled in Hold; cannot clear the motion timeout.")
                # Do this only after every read succeeds. No torque cycle, goal
                # write, or automatic resumption of the interrupted motion.
                self.MotionFault = None
                self.EndStatusStreaks()
                self.MotionDeadline = 0.0
                self.CalibrationPlans.clear()
                self.MotionEpoch += 1
                self.CalibrationPrepareToken = uuid.uuid4().hex
                for Name in IK_JOINTS:
                    self.servos[Name].gui_angle_raw = None
                self.status = "Ready for calibration"
                return {"ok": True, "state": self.state_snapshot()}
            except Exception as Exc:
                return {"ok": False, "error": str(Exc), "state": self.state_snapshot()}

    def MotionPreflight(self) -> None:
        Refusal = self.MotionStartRefusal()
        if Refusal:
            raise RuntimeError(Refusal)
        Coast = self.PeerCoast
        if Coast is not None and not self.torque_enabled:
            # Coasting for the other arm's close pass (ServicePeerCoast): not while that move runs; after it, this move
            # holds the arm where it stands first, as the coast's end would.
            Route = Coast["By"].MotionRoute
            if Route is not None and Route.get("Token") == Coast["Token"]:
                raise RuntimeError(f"Cannot move the {self.Label()} yet: it coasts while the {Coast['By'].Label()} "
                                   "passes close. Wait for that move to end (or press Hold)")
            self.HoldAfterPeerCoast("a move of its own was asked")
        if self.HandGuide is not None:
            raise RuntimeError("Hand guiding is on: press Hold here first")
        if self.SerialLinkLost():
            raise RuntimeError("Cannot move: " + self.SerialLinkDownText())
        Unacknowledged = self.TripAcknowledgementText()
        if Unacknowledged:
            raise RuntimeError("Cannot move: " + Unacknowledged + ("" if self.torque_enabled and not self.MotionFault else
                                                                  "; then press Hold"))
        if self.MotionFault:
            raise RuntimeError(self.MotionFault + ". Resolve the cause, then use Coast and Hold to recover.")
        if not self.arm_connected or not self.torque_enabled:
            raise RuntimeError("Connect the arm and enable Hold before moving")
        if not self._read_positions_locked():
            if self.SerialLinkLost():
                raise RuntimeError("Cannot move: " + self.SerialLinkDownText())
            raise RuntimeError(self.MotionFault or "Joint feedback unavailable")
        self._check_servo_faults_locked()
        if self.MotionFault:
            raise RuntimeError(self.MotionFault)
        # No route or Home starts on a joint whose status reads corrupted (review round 1 finding 1), but one corrupted pair
        # confirms nothing here either: refused at once, it cost the task an AI check-in and a second one ended it (review
        # round 2 finding 4). Those joints are read again, each a fresh position and status pair StatusPreflightIntervalS
        # apart (within StatusStreakGapS, so one streak), up to StatusPreflightReads times: the first clean pair ends the
        # streak and the move starts; a streak still active after them all refuses. Not while anything moves: that refuses
        # anyway, and the arm must not wait on these reads mid-route.
        Corrupt = self.ActiveStatusStreaks()
        for _ in range(StatusPreflightReads):
            if not Corrupt or self.MotionFault or self.MotionInProgress():
                break
            time.sleep(StatusPreflightIntervalS)
            if not self._read_positions_locked():
                if self.SerialLinkLost():
                    raise RuntimeError("Cannot move: " + self.SerialLinkDownText())
                raise RuntimeError(self.MotionFault or "Joint feedback unavailable")
            self._check_servo_faults_locked(Corrupt)
            Corrupt = self.ActiveStatusStreaks()
        if self.MotionFault:
            raise RuntimeError(self.MotionFault)
        if Corrupt:
            raise RuntimeError(f"Cannot move: {', '.join(Corrupt)} status replies read corrupted; the arm holds. "
                               "Try again in a moment, once they read clean")
        # A joint whose torque read off on its own re-reads is not moved until its Lock reads 1 (round 3 finding 1).
        if self.StatusRestartChecks:
            raise RuntimeError(f"Cannot move: {', '.join(self.StatusRestartChecks)} torque read off and has not yet "
                               "read back with its Lock closed; the arm holds. Try again in a moment")

    def ConfigurationKey(self) -> str:
        return ConfigurationText(self.ConfigurationInputs())

    def ConfigurationInputs(self) -> list[Any]:
        """What the configuration key is made of, taken under the lock with no disk access: Home and the geometry are
        replaced, never changed in place, so ConfigurationText can serialise them after the lock (state_snapshot)."""
        return [self.home_preset, self.arm_geometry, WorkspaceFrameFile.Data(), Collision.Model,
                [(S.name, S.range_min, S.range_max, S.arc_inverted, S.gui_angle_raw) for S in self.servos.values()]]

    def SolverSnapshot(self):
        Snapshot = copy.copy(self)
        Snapshot.servos = copy.deepcopy(self.servos)
        Snapshot.home_preset = dict(self.home_preset)
        Snapshot.arm_geometry = copy.deepcopy(self.arm_geometry)
        Snapshot.target_cm = dict(self.target_cm)
        Snapshot.bus = None
        return Snapshot

    def PlanningSnapshot(self):
        """A solver snapshot for planning a motion, called with the lock: its collision worlds end the planning
        (BasketCollision.PlanningCancelled) as soon as this controller's MotionEpoch moves on, i.e. a Stop, Hold,
        Coast, emergency stop or another route came in meanwhile (2026-10-07 audit M2). Snapshots taken from it
        keep the hook."""
        Snapshot = self.SolverSnapshot()
        Live, Epoch = self, self.MotionEpoch
        Snapshot.PlanningCancel = lambda: Live.MotionEpoch != Epoch
        # Where the other arms stand now: the route is planned around these poses, and starts only if they still hold
        # (PeerPlanRefusal).
        Snapshot.PlannedPeers = self.PeerPoses()
        return Snapshot

    def BindScene(self, SceneId=None, Required=False, Carry=None):
        """Bind server-owned geometry before solving. Called on a detached solver snapshot, outside the lock.

        Only a motion that names its scene is bound to it. Home, jogs and every other manual move name none
        and plan without a scene, however recent the last AI move's was: they used to inherit it and were
        refused once it was stale (2026-10-07 audit M1).
        """
        if Required and not SceneId:
            raise ValueError("This motion needs its measured scene; capture and approve a new plan.")
        if SceneId is None:
            self.ActiveScene = None
            return
        Scene = SceneSafety.GetValid(SceneId, calibration.camera_model())
        self.ActiveScene = Scene
        Held = copy.deepcopy(getattr(self, "SceneCarried", None))
        Jaw = self.servos["gripper"]
        if Carry is False and self._raw_to_track_fraction(Jaw, Jaw.present_raw) >= 0.8:
            Held = None  # Only discard an envelope once the jaws actually opened.
        if Carry is True and Held is None:
            Item = Scene.get("task_object")
            if not Item:
                raise ValueError("The held object's size is unknown; measure it before carrying it.")
            Frame = WorkspaceFrame()
            Bounds = SceneSafety.ModelBounds(Item, Frame)
            Links, _ = Cad.Forward(self.arm_geometry, self._current_ik_angles())
            Transform = Links["gripper_link"]
            Tip = np.array(list(forward_tip_position(self.arm_geometry, self._current_ik_angles()).values()))
            if np.linalg.norm(np.maximum(np.maximum(Bounds[0] - Tip, Tip - Bounds[1]), 0)) > 8:
                raise ValueError("The gripper is too far from the measured object to carry it.")
            Corners = np.array(list(itertools.product(*zip(Bounds[0], Bounds[1]))))
            Local = (Corners - Transform[:3, 3]) @ Transform[:3, :3]
            Held = {"bounds": [Local.min(axis=0).tolist(), Local.max(axis=0).tolist()],
                    "label": Item.get("label"), "source_revision": Scene["revision"]}
        self.SceneCarried = Held

    def BindSceneOrStale(self, SceneId=None, Required=False, Carry=None) -> str | None:
        """BindScene, except that a scene that is only too old (SceneSafety.StaleScene: still the latest, camera
        unchanged) binds none: the move is planned against the certain geometry alone (the robot's body, the other arm,
        the basket, the floor) and the reason comes back as its scene fallback warning, instead of a refusal (Aaran,
        2026-12-03: an age is no collision). Every other bind refusal stands. None when the scene was bound."""
        try:
            self.BindScene(SceneId, Required, Carry)
            return None
        except SceneSafety.StaleScene as Error:
            self.BindScene(None)
            return f"{Error} (planned without the camera's measured obstacles)"

    def CollisionFrame(self):
        Frame = self.WithPeers(self.ArmFrame())
        Scene = getattr(self, "ActiveScene", None)
        Carried = getattr(self, "DemoCarried", None)
        if Carried and not Scene:
            Frame["SceneCarried"] = Carried  # the bottle demo's bottle in the jaws (no measured scene in the demo)
        if Scene:
            Frame["SceneObstacles"] = Scene["obstacles"]
            Frame["SceneCarried"] = getattr(self, "SceneCarried", None)
            # Observed free space, and the space known to hold nothing (SceneGeometry.Build: the arm at the capture, the task's reach).
            # (Known space first: the largest boxes end SceneSafety.Covered's search soonest.)
            Frame["SceneFree"] = list(Scene.get("known_space", [])) + list(Scene.get("free_space", []))
            if Scene.get("task_object"):
                Frame["SceneFree"].append(Scene["task_object"])
        return Frame

    def WithPeers(self, Frame: dict[str, Any]) -> dict[str, Any]:
        """Frame with the other arms where they stand, as their CAD (PeerArms: checked exact, with no padding; Aaran
        2026-11-18), on a planning snapshot where they stood when it was taken (PlannedPeers), else now; and the bottle
        demo's solids (DemoSolids, OtherArmBoxes) while it runs. An arm with no recorded zero pose stands nowhere known:
        not in the frame (the route says so, PeerRouteNotes). Unchanged with no other arm connected and no demo."""
        Poses = getattr(self, "PlannedPeers", None)
        Poses = self.PeerPoses() if Poses is None else Poses
        Peers = [Collision.PeerArmEntry(Pose["Geometry"], Pose["Angles"], Pose["Side"], Pose["Label"])
                 for _, Pose in sorted(Poses.items()) if Pose.get("Angles") is not None]
        if Peers:
            Frame["PeerArms"] = Peers
        Boxes = list(getattr(self, "DemoSolids", ()) or ())
        if Boxes:
            Frame["OtherArmBoxes"] = Boxes
        return Frame

    def SceneDispatchRefusal(self, Snapshot, Start, Path) -> str | None:
        """Why a route planned on Snapshot may not start now, or None. Called with the lock, before anything is written.

        Its measured scene must still be current (SceneSafety.Check: no deep copy under the lock), and stay usable
        until the route should have finished: twice its estimated time plus SceneDispatchMarginS. A scene that
        expired mid-route used to coast the arm (2026-10-07 audit H1); it now stops the route holding, and this
        keeps that from happening on an ordinary route.
        """
        Scene = getattr(Snapshot, "ActiveScene", None)
        if not Scene:
            return None
        try:
            SceneSafety.Check(Scene["id"], calibration.camera_model())
        except ValueError as Error:
            return str(Error)
        Remaining = SceneSafety.RemainingSeconds(Scene["id"]) or 0.0
        Needed = 2 * self.RouteDuration(Start, Path) + SceneDispatchMarginS
        if Remaining < Needed:
            return (f"The measured scene expires in {max(0.0, Remaining):.0f} s, before this route would safely finish "
                    f"(about {Needed:.0f} s with margin): capture and approve a new plan.")
        return None

    def AdoptScene(self, Snapshot):
        """Take the scene and held-object envelope the route was planned with (SceneDispatchRefusal checked them)."""
        self.ActiveScene = getattr(Snapshot, "ActiveScene", None)
        self.SceneCarried = getattr(Snapshot, "SceneCarried", None)
        self.HoldReturnCache = None

    def SceneBoundRouteActive(self) -> bool:
        """A route certified against the current measured scene is running (a /locate now would revoke it), or is held
        after a joint left it and about to be planned again against that scene (RouteResume)."""
        return (self.MotionRoute is not None and bool(self.ActiveScene)) or bool((self.RouteResumePending() or {}).get("SceneId"))

    @staticmethod
    def RouteReachRaw(Tight, Count, Index, Displaced, Arrive=frozenset(), Reach=None) -> tuple[dict[str, int], dict[str, int]]:
        """Waypoint reach (encoder steps, per joint) at the start and goal ends of stage Index of a Count-waypoint route.

        Only waypoints the arm flies past get it; the route start and tight
        waypoints do not (an empty goal reach), and the route end only its end
        reach (EndReach: what a joint carrying on into the last stage may already
        have overshot), where that certified. At the start end it goes
        only to joints that may still be settling from a waypoint (Displaced:
        joint -> reach, from RouteDisplaced; a plain set means WaypointReachRaw
        each), and not after an arrive waypoint, where every joint has arrived
        before the stage starts. At the goal end it is the route's reach for that
        waypoint (Reach, from AssignRouteReach), else WaypointReachRaw for every
        joint. A goal reach beyond WaypointReachRaw is only ever given to a joint
        that carries on the same way after the waypoint, within the next stage's
        own travel: its overshoot lies inside the next stage, so the start end
        never needs more than WaypointReachRaw.
        """
        Flown = Index > 0 and Index - 1 not in Tight and Index - 1 not in Arrive
        Settling = Displaced if isinstance(Displaced, dict) else dict.fromkeys(Displaced, Collision.WaypointReachRaw)
        Start = {Name: Settling[Name] if Flown and Name in Settling else 0 for Name in MOTOR_NAMES}
        if Index in Tight:
            return Start, {}
        if Index >= Count - 1:
            # The route end: only the end reach its last stage was certified with (EndReach), if any.
            return Start, dict((Reach or {}).get(Index) or {})
        return Start, dict((Reach or {}).get(Index) or dict.fromkeys(MOTOR_NAMES, Collision.WaypointReachRaw))

    @staticmethod
    def RouteDisplaced(Displaced, Previous, Point, Tight, Reach=None) -> dict[str, int]:
        """Joints that may still be off waypoint Point, beyond the plain allowance, when the stage after it begins,
        each with the reach (encoder steps) the next stage needs at its start for it.

        A joint that moved into a waypoint the arm flies past can trail it within
        the fly-by tolerance or overshoot it within the waypoint reach (Reach,
        that waypoint's goal reach per joint; WaypointReachRaw when not given),
        and a displaced joint that then holds still stays displaced. Beyond
        WaypointReachRaw a goal reach only goes to joints carrying on, whose
        overshoot lies ahead inside the next stage, so the start needs at most
        that. At a tight (or arrive) waypoint, Tight here, every joint is within
        the allowance before the next stage starts.
        """
        if Tight:
            return {}
        Settling = dict(Displaced) if isinstance(Displaced, dict) else dict.fromkeys(Displaced, Collision.WaypointReachRaw)
        for Name in MOTOR_NAMES:
            if Point[Name] != Previous[Name]:
                Settling[Name] = min(Collision.WaypointReachRaw, (Reach or {}).get(Name, Collision.WaypointReachRaw))
        return Settling

    def ValidateMotionPath(self, Targets: dict[str, int], Relief=None,
                           Reach: tuple[dict[str, int], dict[str, int] | int] = ({}, 0), Budget: int = 256) -> None:
        """Certify the stage from where the arm is to Targets. Reach: waypoint reach (encoder steps) at the start, per
        joint, and at the goal, per joint or one value for every joint (RouteReachRaw)."""
        Present = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Start, Goal, Budget, Relief, Reach = self.EdgeCheckArguments(Present, Targets, Relief, Reach, Budget)
        Reason = self.CollisionWorld().EdgeReason(Start, Goal, Budget=Budget, Relief=Relief, Reach=Reach)
        if Reason:
            raise ValueError(Reason)

    def EdgeCheckArguments(self, From, Targets, Relief=None, Reach=({}, 0), Budget=256):
        """World.EdgeReason's arguments (start and goal angles, budget, relief, reach in degrees) for the stage from raw
        pose From to Targets, as ValidateMotionPath checks it: the same question for a check worker (RouteCheckPool)."""
        Current = {Name: self._ik_angle_from_raw(self.servos[Name], From[Name]) for Name in MOTOR_NAMES}
        Goal = {Name: self._ik_angle_from_raw(self.servos[Name], Targets.get(Name, From[Name])) for Name in MOTOR_NAMES}
        StartReach = Collision.Np.array([Reach[0].get(Name, 0) for Name in MOTOR_NAMES]) * 360 / RESOLUTION
        GoalReach = (Collision.Np.array([Reach[1].get(Name, 0) for Name in MOTOR_NAMES]) if isinstance(Reach[1], dict)
                     else Reach[1]) * 360 / RESOLUTION
        return (Collision.Np.array([Current[N] for N in MOTOR_NAMES]), Collision.Np.array([Goal[N] for N in MOTOR_NAMES]),
                Budget, Relief, (StartReach, GoalReach))

    def HoldReturnClear(self) -> bool:
        """Whether the velocity follower may drive drifted holding joints back.

        Both ends are measured poses: where the arm is and where it was holding.
        Each end keeps its own clearance instead of the full tracking allowance,
        which a pose resting beside the mast does not have. The result is cached
        per drift state so a blocked return is not re-solved at 30 Hz.

        It runs inside the control frame, under the motor lock, so it checks the
        basket, body and rearward limit only, never a measured scene: with a
        scene bound it took 121 ms on a synthetic shelf (and 5x the obstacles
        were measured live), meanwhile no feedback was read and an emergency
        stop waited for the lock (2026-10-07 audit M10). The hold point is where
        the arm just was.
        """
        Targets = {Name: Joint.target_raw for Name, Joint in self.servos.items() if Joint.Holding}
        Key = tuple((Name, Servo.present_raw // 4, Targets.get(Name)) for Name, Servo in self.servos.items())
        # The other arms where they stand (their boxes are in the world below): a verdict made beside one that has since
        # moved is not reused. Nothing with no other arm connected.
        Peers = self.PeerPoses() if self.PeerSource is not None else {}
        if Peers:
            Key += tuple((Id, None if Pose["Raw"] is None else tuple(Raw // 4 for Raw in Pose["Raw"].values()))
                         for Id, Pose in sorted(Peers.items()))
        if self.HoldReturnCache and self.HoldReturnCache[0] == Key:
            self.HoldCorrectionPaused = not self.HoldReturnCache[1]
            return self.HoldReturnCache[1]
        World = self.CollisionWorld(Scene=False)
        # Each joint read as the follower drives it (_slider_track_present): a hold point outside the arc is
        # returned to the short way, not around a turn.
        Tracks = {Name: self._slider_track_present(S) for Name, S in self.servos.items()}
        Present = Collision.Np.array([self._ik_angle_from_track(S, Tracks[Name][0]) for Name, S in self.servos.items()])
        Hold = Collision.Np.array([self._ik_angle_from_track(S, Tracks[Name][1] if Name in Targets else Tracks[Name][0])
                                   for Name, S in self.servos.items()])
        try:
            Near, Far = World.StartRelief(Present), World.StartRelief(Hold)
            Insets = [Relief["InsetCm"] for Relief in (Near, Far) if Relief]
            Relief = None if Near is None and Far is None else {
                "SlackDegrees": World.Slack if Near is None else Near["SlackDegrees"],
                "FarSlackDegrees": World.Slack if Far is None else Far["SlackDegrees"],
                "RearwardSlackCm": max(0.0, *(Relief["RearwardSlackCm"] for Relief in (Near, Far) if Relief)),
                "InsetCm": {Index: max(Inset.get(Index, 0.0) for Inset in Insets) for Inset in Insets for Index in Inset}}
            Clear = World.EdgeReason(Present, Hold, Budget=64, Relief=Relief) is None
        except ValueError:
            Clear = False
        self.HoldCorrectionPaused = not Clear
        self.HoldReturnCache = (Key, Clear)
        return Clear

    def CollisionWorld(self, Scene: bool = True):
        """The collision world: basket, body and rearward limit, plus the bound measured scene unless Scene is False.
        On a planning snapshot (PlanningSnapshot) it stops the planning once the motion was cancelled."""
        Frame = self.CollisionFrame() if Scene else self.WithPeers(self.ArmFrame())
        World = Collision.CollisionWorld(self.arm_geometry, Frame)
        World.Cancel = getattr(self, "PlanningCancel", None)
        # Its route search may ask the check workers (BasketCollision.PathScout): the very world, rebuilt there.
        World.Checks, World.CheckSource = RouteChecks.Running(), (self.arm_geometry, Frame)
        return World

    def MotionRouteCost(self):
        """Estimate leg duration from commanded speeds, not a hardware ETA.

        Intermediate waypoints are passed without stopping and every joint is
        timed to the slowest, so a leg costs its largest joint travel at cruise
        speed plus a feedback frame. The final slowing approach is common to
        every candidate route and is left out.
        """
        Ceilings = self.MotionSpeedCeilings(self.MotionSpeedPercent)
        Cruise = np.array([max(1, round(Ceilings[Name])) for Name in MOTOR_NAMES])

        def Cost(Start, Goal):
            return BRIDGE_FRAME_S + float(np.max(np.abs(Goal - Start) * RESOLUTION / 360 / Cruise))
        return Cost

    def RouteDuration(self, Start, Path):
        """Relative time of a raw route: fly-by legs plus one slowing approach at the end."""
        Cost = self.MotionRouteCost()
        Angles = [np.array([self._ik_angle_from_raw(self.servos[N], Point[N]) for N in MOTOR_NAMES])
                  for Point in (Start, *Path)]
        Approach = ROUTE_SLOW_ZONE_RAW / max(1, HOME_VELOCITY_MAX_SPEED * MotionSpeedMaximumMultiplier
                                                        * self.MotionSpeedPercent / 100)
        return sum(Cost(A, B) for A, B in zip(Angles, Angles[1:])) + Approach

    def SnapAngles(self, Values):
        """Nearest joint angles (MOTOR_NAMES order) the servos can hold exactly. Measured angles stay as they are."""
        Result = []
        for Name, Value in zip(MOTOR_NAMES, Values):
            Servo = self.servos[Name]
            Measured = self._ik_angle_from_raw(Servo, Servo.present_raw)
            Result.append(Measured if Value == Measured else self._ik_angle_from_raw(Servo, self._ik_raw_from_angle(Servo, Value)))
        return np.array(Result)

    def PlanMotionRoute(self, Targets, Seconds=5.0, LocalOnly=False, AssignReach=True):
        Current = {Name: self._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in self.servos.items()}
        Goal = {Name: self._ik_angle_from_raw(Servo, Targets.get(Name, Servo.present_raw)) for Name, Servo in self.servos.items()}
        Limits = {Name: sorted((self._ik_angle_from_raw(Servo, Servo.range_min),
                               self._ik_angle_from_raw(Servo, Servo.range_max))) for Name, Servo in self.servos.items()}
        World = self.CollisionWorld()
        Path = World.Plan(Current, Goal, Limits, Seconds=Seconds, EdgeCost=self.MotionRouteCost(), LocalOnly=LocalOnly,
                          Snap=self.SnapAngles)
        return self.RawRoute(Path, Current, World, AssignReach)

    def PlanStraightRoute(self, Targets, AssignReach=True):
        """The straight joint-space line from where the arm is to Targets (raw, as PlanMotionRoute takes them) as a
        certified route, or None when the line cannot be certified (BasketCollision.CollisionWorld.StraightLeg: the
        planner's own edge check through gates ContactStop.StraightGateDegrees apart). For a contact advance whose
        planned route went round something: the line is checked, staged and given its reach exactly as a planned route."""
        Current = {Name: self._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in self.servos.items()}
        Goal = {Name: self._ik_angle_from_raw(Servo, Targets.get(Name, Servo.present_raw)) for Name, Servo in self.servos.items()}
        World = self.CollisionWorld()
        Path = World.StraightLeg(Current, Goal, ContactStop.StraightGateDegrees, Snap=self.SnapAngles)
        if Path is None:
            return None
        try:
            return self.RawRoute(Path, Current, World, AssignReach)
        except ValueError:
            return None  # a quantized stage failed its own check: not certified, so no straight route

    def RawRoute(self, Path, Current, World, AssignReach=True):
        """A planned route (joint angles: World.Plan, World.StraightLeg) as the raw route the bridge runs, certified."""
        # Only the leading escape waypoints may leave a measured pose that lacks
        # the full tracking allowance. Once a stage passes the full check, every
        # later stage must too.
        Relief = World.StartRelief(Collision.Np.array([Current[Name] for Name in MOTOR_NAMES]))
        Result = []
        Check = self.SolverSnapshot()
        # The planner certified its snapped waypoints. If every one converts to
        # servo steps and back exactly, those certificates are for exactly this
        # route; otherwise every quantized stage is checked again.
        Exact = True
        for Angles in Path:
            Raw = {Name: Check._ik_raw_from_angle(Check.servos[Name], Angles[Name]) for Name in MOTOR_NAMES}
            # Preserve exact unchanged/returned coordinates, including a held
            # wrist outside GUI ranges. Other arm joints may temporarily move
            # away and return to the same final angle to clear the basket.
            for Name in MOTOR_NAMES:
                if Angles[Name] == Current[Name]:
                    Raw[Name] = self.servos[Name].present_raw
            Exact = Exact and all(self._ik_angle_from_raw(self.servos[Name], Raw[Name]) == Angles[Name] for Name in MOTOR_NAMES)
            Result.append(Raw)
        Result = Collision.RoutePath(Result, getattr(Path, "Tight", ()))
        if not Exact:
            self.CertifyRoutePath(Result, Relief)
        return self.AssignRouteReach(Result) if AssignReach else Result

    def CertifyRoutePath(self, Path, Relief=None):
        """Check every stage of a raw route (a RoutePath) from where the arm is, without waypoint reach.

        Only the leading stages may use the start pose's own clearance (Relief,
        World.StartRelief of where the arm is): once a stage passes the full
        check, every later stage must too, and a relieved stage's waypoints
        become tight. Raises ValueError with the failing stage's reason.

        With the check workers running (RouteCheckPool), every stage's full
        check is asked of them at once first; a stage they certified is not
        checked again, anything else is checked here as before.
        """
        Check = self.SolverSnapshot()
        Asked = self.PrefetchStageChecks(Path, Check)
        try:
            for Index, Point in enumerate(Path):
                try:
                    if not RouteCheckAnswered(Asked.get(Index), Certified=True):
                        Check.ValidateMotionPath(Point)
                    Relief = None
                except ValueError:
                    if Relief is None:
                        raise
                    Check.ValidateMotionPath(Point, Relief=Relief)
                    # The relief leaves no room for waypoint reach at either end.
                    Path.Tight.update(Waypoint for Waypoint in (Index - 1, Index) if Waypoint >= 0)
                for Name in MOTOR_NAMES:
                    Check.servos[Name].present_raw = Point[Name]
        finally:
            for Future in Asked.values():
                Future.cancel()
        return Path

    def PrefetchStageChecks(self, Path, Check) -> dict:
        """Each stage of a raw route checked in full (no relief, no reach), side by side in the check workers:
        {stage: future} (RouteCheckAnswered reads one), answered within ROUTE_REACH_ASSIGN_SECONDS; empty without
        the workers or for a route of fewer than three stages, where the round trip buys nothing."""
        Workers = RouteChecks.Running()
        if Workers is None or len(Path) < 3:
            return {}
        # One world for every request (RouteCheckPool.WorldRef): each worker builds it once, not once a request.
        Ref = Workers.WorldRef(Check.arm_geometry, Check.CollisionFrame())
        Deadline = time.monotonic() + ROUTE_REACH_ASSIGN_SECONDS
        Previous, Asked = {Name: Servo.present_raw for Name, Servo in Check.servos.items()}, {}
        for Index, Point in enumerate(Path):
            Asked[Index] = Workers.Submit((Ref, "edge", *Check.EdgeCheckArguments(Previous, Point)), Deadline)
            Previous = Point
        return Asked

    def StartRelief(self):
        """World.StartRelief at where the arm is: None when the pose has the full tracking allowance."""
        return self.CollisionWorld().StartRelief(Collision.Np.array(
            [self._ik_angle_from_raw(self.servos[Name], self.servos[Name].present_raw) for Name in MOTOR_NAMES]))

    def StartHasAllowance(self) -> bool:
        """Whether the pose a route leaves from has the full tracking allowance: every stage from it is
        then certified that far around it on every joint (no relief), and the route monitor allows the same."""
        try:
            return self.StartRelief() is None
        except ValueError:
            return False

    def MovedDuringPlanning(self, StartRaw, FullAllowance) -> bool:
        """Whether the arm left the pose a route was planned from (StartRaw) while it planned. Called with the lock.

        Every arm joint must be within 2 steps. The gripper may creep up to
        GRIPPER_GOAL_TOLERANCE_RAW while it settles on its last goal or squeezes
        a grasp, when the planned start had the full tracking allowance (16
        steps, StartHasAllowance): 2026-10-03 14:46 the gripper, 3 steps short of
        an open it had just made, crept on during planning and refused a tip move.
        """
        return self.PlanningDrift(StartRaw, FullAllowance) is not None

    def PlanningDrift(self, StartRaw, FullAllowance) -> str | None:
        """The first joint past MovedDuringPlanning's allowance, in words ("gripper 9 steps, allowed 8"), else None.

        The refusal names it: on 2026-11-11 16:09 and 11-13 22:41 it said only "Arm moved during planning", and
        which joint had moved, and so why, could not be told from the recordings.
        """
        for Name in MOTOR_NAMES:
            Drift = self._circular_raw_distance(StartRaw[Name], self.servos[Name].present_raw)
            # SAG RELIEF (Test Record 4, 05:45:06: a held release refused for shoulder_lift 3 steps while its hold
            # re-armed): inside RouteRunner.SagRelief (a held item's release and the lift after it) the arm joints may
            # drift up to SLIDER_GOAL_TOLERANCE_RAW.
            Allowed = (GRIPPER_GOAL_TOLERANCE_RAW if Name == GRIPPER_NAME and FullAllowance
                       else SLIDER_GOAL_TOLERANCE_RAW if getattr(self, "PlanningSagRelief", False) else 2)
            if Drift > Allowed:
                return f"{Name} {Drift} steps, allowed {Allowed}"
        return None

    def AssignRouteReach(self, Path):
        """Give waypoints the waypoint reach wherever the quantized route still certifies with it.

        Every stage of Path already passed without reach (or with the start
        relief, whose waypoints are tight), so this never rejects a route. A
        waypoint whose reach does not certify within the subdivision budget stays
        tight: the arm passes it within the plain allowance, slowly enough to
        stop there. When a stage does not certify even without its own reach,
        it is the reach at its start, the previous waypoint's, that does not fit:
        that waypoint becomes an arrive waypoint (its own approach keeps the
        reach it certified with; every joint arrives within the allowance before
        this stage starts, so this stage needs none at its start) and this
        waypoint's own reach is tried again. Both used to become tight: 2026-10-03,
        four of the five waypoints of the lift off the can beside the basket rim.

        Before the plain reach, each waypoint tries a wider one for the joints
        that carry on the same way after it (WideWaypointReach): their overshoot
        lies inside the next stage, so only this stage's box grows, forward along
        the leg. At 100% the braking room before each waypoint, not the ceiling,
        set the pace: with 32 steps the lift slowed from 400 to 200 steps/s at
        every one of the nine waypoints from Home to the hover over the can.
        That is tried at ROUTE_WIDE_REACH_MINIMUM_PERCENT and above, until it
        misses ROUTE_WIDE_REACH_MISSES times on the route. Once every waypoint
        has its reach, those that took it try the full reach (the whole of that
        travel) with the time left (AssignFullReach), and those that took that,
        last first, the run reach: on through the next waypoint's own reach
        (AssignRunReach).

        Where the plain reach does not certify, ROUTE_REDUCED_REACH_RAW is tried
        before the waypoint becomes tight (on 2026-10-03's descent to the can,
        two of its three tight waypoints took it).

        The route end tries an end reach (EndReach) for the joints that carry on
        into the last stage from a waypoint with more reach than their last
        travel: the route monitor then accepts in the last stage what it accepted
        in the stage before (2026-10-04 23:50:01 the switch between them tripped).
        Where it does not certify, the end keeps the plain allowance, as before.

        Long routes fall back to the cheap budget, and stop trying the wider
        reach, once ROUTE_REACH_ASSIGN_SECONDS is spent, which costs speed,
        never clearance.

        With the check workers running (RouteCheckPool, the server starts them),
        the checks this pass is likely to ask are certified ahead, side by side
        (PrefetchRouteReach), and it reads their answers instead of checking
        again. It still decides exactly as it would alone; only its time changes.
        """
        Check = self.SolverSnapshot()
        Deadline = time.monotonic() + ROUTE_REACH_ASSIGN_SECONDS
        Misses = 0 if self.MotionSpeedPercent >= ROUTE_WIDE_REACH_MINIMUM_PERCENT else ROUTE_WIDE_REACH_MISSES
        Plain = dict.fromkeys(MOTOR_NAMES, Collision.WaypointReachRaw)
        Reduced = dict.fromkeys(MOTOR_NAMES, ROUTE_REDUCED_REACH_RAW)
        Displaced, Previous = {}, {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Before = None
        Path.Reach = {}
        Workers = RouteChecks.Running()
        Known, Asked = {}, set()

        def Certifies(Point, Goal, Budget):
            Start = self.RouteReachRaw(Path.Tight, len(Path), Index, Displaced, Path.Arrive)[0]
            if not Goal and not any(Start.values()):
                return True  # Certified without reach when it was planned.
            Key = (Index, RouteReachKey(Start), RouteReachKey(Goal))
            if Key not in Known and Key[:2] not in Asked and Workers is not None and time.monotonic() < Deadline:
                # A waypoint before this came out otherwise than assumed: ask ahead again, from how it did,
                # and drop what was asked from the old assumption and has not started.
                for Stale, (_, Future) in Known.items():
                    if Stale[0] >= Index:
                        Future.cancel()
                Known.update(self.PrefetchRouteReach(Path, Check, Workers, Deadline, Index, Displaced, Previous,
                                                     Misses < ROUTE_WIDE_REACH_MISSES, Asked))
            if Key in Known:
                Found, Future = Known[Key]
                # A certificate holds whatever budget found it; a miss counts only at a budget at least this
                # one's (EdgeReason splits in a fixed order, so a larger budget only ever certifies more).
                if RouteCheckAnswered(Future, Deadline, Certified=True):
                    return True
                if Found >= Budget and RouteCheckAnswered(Future, Deadline, Certified=False):
                    return False
            try:
                Check.ValidateMotionPath(Point, Reach=(Start, Goal), Budget=Budget)
                return True
            except ValueError:
                return False

        # What each waypoint that took the half reach was certified from, for the second pass: (its stage's start, the
        # start reach it had, the half reach).
        Halves = {}
        for Index, Point in enumerate(Path):
            for Name in MOTOR_NAMES:
                Check.servos[Name].present_raw = Previous[Name]
            # Tight before any reach (a stage leaving with the start pose's own clearance): it stays tight.
            Fixed, Last = Index in Path.Tight, Index >= len(Path) - 1
            Wide = (self.WideWaypointReach(Previous, Point, Path[Index + 1])
                    if not Last and not Fixed and time.monotonic() < Deadline else None)
            # The route end takes what joints carrying on into the last stage may already have overshot.
            End = (self.EndReach(Before, Previous, Point, {} if Index - 1 in Path.Tight else Path.Reach.get(Index - 1) or Plain)
                   or None) if Last and not Fixed and Index > 0 else None
            while True:
                Chosen = None
                Tries = [End] if Last else [Wide if Misses < ROUTE_WIDE_REACH_MISSES else None, Plain, Reduced]
                for Goal in ([] if Fixed else Tries) + [{}]:
                    if Goal is None:
                        continue
                    Budget = (ROUTE_WIDE_REACH_BUDGET if Goal is Wide else
                              ROUTE_REACH_CHECK_BUDGET if time.monotonic() < Deadline else ROUTE_REACH_CHEAP_BUDGET)
                    if Certifies(Point, Goal, Budget):
                        Chosen = Goal
                        break
                    Misses += Goal is Wide
                if Chosen is not None:
                    break
                # Not even without its own reach: the reach at its start, the previous waypoint's, does not fit.
                # Arrived at, that waypoint needs none at this stage's start, and its own approach keeps the reach
                # it certified with. (Shrinking it to the reduced reach instead was slower on every measured route:
                # a fast approach and a short wait beat a slow approach flown past.)
                Path.Arrive.add(Index - 1)
                Displaced = {}
            if Chosen is Wide or Chosen is Reduced or (Chosen and Chosen is End):
                Path.Reach[Index] = Chosen
            elif not Chosen and not Last:
                Path.Tight.add(Index)
            if Chosen is Wide:
                Halves[Index] = (Previous, self.RouteReachRaw(Path.Tight, len(Path), Index, Displaced, Path.Arrive)[0], Wide)
            Displaced = self.RouteDisplaced(Displaced, Previous, Point, Index in Path.Tight or Index in Path.Arrive,
                                            Path.Reach.get(Index))
            Before, Previous = Previous, Point
        self.AssignRunReach(Path, Check, self.AssignFullReach(Path, Check, Halves, Deadline, Workers), Deadline)
        return Path

    def AssignFullReach(self, Path, Check, Halves, Deadline, Workers) -> None:
        """AssignRouteReach's second pass: each waypoint that took the half reach (Halves: index -> its stage's start,
        the start reach it was certified with, the half) tries the full one (FullWaypointReach), with the time
        ROUTE_REACH_ASSIGN_SECONDS leaves (Deadline), until ROUTE_FULL_REACH_MISSES; where it certifies, it is the
        waypoint's reach. That stage is certified again with the same start and the wider goal, by itself: no other
        stage's region depends on it. The next stage's start reach is min(WaypointReachRaw, the reach) per joint
        (RouteDisplaced), the same for the half and the full, both at least that. The full reach stays inside the next
        stage's own range, as the half does (no more than its travel), so a joint the stage before let past is inside
        the next one when it starts. The route end's reach (EndReach) was worked out from the half and covers the
        full (no more than the last stage's travel: nothing past the end). Arrive waypoints keep theirs too: their
        next stage starts with none whatever reach they had. With the check workers the tries are certified side
        by side, read in this same order: it decides as it would alone. Returns the waypoints that took it: index ->
        (its stage's start, its start reach)."""
        Tries, Upgraded = [], {}
        for Index, (From, Start, Half) in sorted(Halves.items()):
            Full = self.FullWaypointReach(From, Path[Index], Path[Index + 1], Half)
            if Full is not None:
                Tries.append((Index, From, Start, Full))
        if not Tries or time.monotonic() >= Deadline:
            return Upgraded
        Asked = {}
        if Workers is not None:
            Ref = Workers.WorldRef(Check.arm_geometry, Check.CollisionFrame())
            for Index, From, Start, Full in Tries:
                Asked[Index] = Workers.Submit((Ref, "edge", *Check.EdgeCheckArguments(From, Path[Index], None, (Start, Full),
                                                                                       ROUTE_FULL_REACH_BUDGET)), Deadline)
        Misses = 0
        try:
            for Index, From, Start, Full in Tries:
                if Misses >= ROUTE_FULL_REACH_MISSES or time.monotonic() >= Deadline:
                    break
                Future = Asked.get(Index)
                if Future is not None and RouteCheckAnswered(Future, Deadline, Certified=True):
                    Certified = True
                elif Future is not None and RouteCheckAnswered(Future, Deadline, Certified=False):
                    Certified = False
                elif time.monotonic() < Deadline:
                    for Name in MOTOR_NAMES:
                        Check.servos[Name].present_raw = From[Name]
                    try:
                        Check.ValidateMotionPath(Path[Index], Reach=(Start, Full), Budget=ROUTE_FULL_REACH_BUDGET)
                        Certified = True
                    except ValueError:
                        Certified = False
                else:
                    break
                if Certified:
                    Path.Reach[Index] = Full
                    Upgraded[Index] = (From, Start)
                else:
                    Misses += 1
        finally:
            for Future in Asked.values():
                Future.cancel()
        return Upgraded

    def GoalReachRaw(self, Path, Index) -> dict[str, int]:
        """The goal reach the route monitor gives waypoint Index of Path, per joint (RouteReachRaw's goal side): none
        at a tight waypoint, the end reach (or none) at the route end, else its reach or WaypointReachRaw."""
        if Index in Path.Tight:
            return {}
        if Index >= len(Path) - 1:
            return dict(Path.Reach.get(Index) or {})
        return dict(Path.Reach.get(Index) or dict.fromkeys(MOTOR_NAMES, Collision.WaypointReachRaw))

    def RunWaypointReach(self, Before, Point, After, Next) -> dict[str, int]:
        """The run reach for waypoint Point (raw) of a route going Before -> Point -> After, where After's goal reach is
        Next (per joint, GoalReachRaw): a joint that carries on the same way after Point gets its whole travel on the
        next stage plus After's reach (the next stage accepts it that far: After plus its reach, plus the allowance),
        every other joint and the gripper WaypointReachRaw, as WideWaypointReach gives them. So the region of the
        stage into Point reaches as far along each joint as the stage after it does, and through it as far as the
        ones after that do: a straight run's stages each reach toward its far end where that certifies."""
        Reach = {}
        for Name in MOTOR_NAMES:
            Servo = self.servos[Name]
            Here = self._slider_track_pos(Servo, Point[Name])
            Into, On = Here - self._slider_track_pos(Servo, Before[Name]), self._slider_track_pos(Servo, After[Name]) - Here
            Steps = Collision.WaypointReachRaw
            if Into * On > 0 and Name != GRIPPER_NAME:
                Steps = max(Steps, math.floor(abs(On) + Next.get(Name, 0)))
            Reach[Name] = Steps
        return Reach

    def AssignRunReach(self, Path, Check, Fulls, Deadline) -> None:
        """AssignRouteReach's third pass: each waypoint that took the full reach (Fulls: index -> its stage's start and
        start reach), last first, tries the run reach (RunWaypointReach, from the reach the waypoint after it ended
        with), with the time ROUTE_REACH_ASSIGN_SECONDS leaves (Deadline); where it certifies, it is the waypoint's
        reach. Every guarantee the full reach keeps, this keeps: the stage is certified again with its own start
        reach and the wider goal, the next stage's start reach is unchanged (min(WaypointReachRaw, the reach)), and a
        joint that stage k lets run on past its waypoint (up to its reach and the allowance) lies inside stage k+1's
        region when that begins, because stage k's reach is no more than stage k+1's travel plus stage k+1's own reach,
        joint by joint (the next waypoint's reach is final when this one's is chosen: last first). A joint that does
        not carry on, and the gripper, keep the plain reach, which the next stage's start reach covers. The braking
        bound then sees the room up to where the run's reach ends, not the next waypoint's."""
        for Index in sorted(Fulls, reverse=True):
            if time.monotonic() >= Deadline:
                return
            if Index + 1 >= len(Path) or Index in Path.Tight:
                continue
            From, Start = Fulls[Index]
            Goal = self.RunWaypointReach(From, Path[Index], Path[Index + 1], self.GoalReachRaw(Path, Index + 1))
            Have = Path.Reach.get(Index) or {}
            if all(Goal[Name] <= Have.get(Name, 0) for Name in MOTOR_NAMES):
                continue
            for Name in MOTOR_NAMES:
                Check.servos[Name].present_raw = From[Name]
            try:
                Check.ValidateMotionPath(Path[Index], Reach=(Start, Goal), Budget=ROUTE_FULL_REACH_BUDGET)
            except ValueError:
                continue
            Path.Reach[Index] = Goal

    def EndReach(self, Before, Waypoint, End, Approach) -> dict[str, int]:
        """Goal reach past the route end for the joints carrying on into its last stage (Waypoint -> End, raw).

        The stage before accepts a joint that carries on through Waypoint (Before -> Waypoint -> End, the
        same way) up to its reach there (Approach, per joint: that waypoint's reach, empty when it is
        tight) plus the allowance beyond it. The last stage used to accept it only its own travel plus the
        allowance beyond Waypoint, so where the reach was the larger, a joint the stage before rightly let
        overshoot left the checked route the moment the last stage began: 2026-10-04 23:50:01 the pan 36
        steps past its last waypoint, 19 past the route end, with a reach of 32 against 17 steps of travel.
        Each such joint gets the difference past the route end, certified with the last stage like any
        waypoint reach (AssignRouteReach), so the last stage accepts what the stage before did. Braking
        still plans every stop at the end inside the plain allowance (RouteStopRoom). Empty when none.
        """
        Reach = {}
        for Name in MOTOR_NAMES:
            Servo = self.servos[Name]
            Here = self._slider_track_pos(Servo, Waypoint[Name])
            Into, On = Here - self._slider_track_pos(Servo, Before[Name]), self._slider_track_pos(Servo, End[Name]) - Here
            Steps = math.ceil(Approach.get(Name, 0) - abs(On)) if Into * On > 0 else 0
            if Steps > 0:
                Reach[Name] = Steps
        return Reach

    def PrefetchRouteReach(self, Path, Check, Workers, Deadline, From=0, Displaced=None, Previous=None, Wide=True,
                           Asked=None) -> dict:
        """AssignRouteReach's likely checks from waypoint From on, certified side by side in the check workers.

        Its pass is serial: a waypoint's start reach depends on how the waypoints
        before it came out. Most are flown past with a reach, so each later
        waypoint's start reach is taken as that leaves it, and its tries are
        asked in AssignRouteReach's order and budgets (wide when Wide, plain,
        reduced, none; at the route end its end reach, then none), every
        waypoint's first try ahead of any second one. A
        waypoint's later tries are dropped once an earlier one certifies, as the
        pass would never ask them. Displaced and Previous: the pass's state at
        From. Returns at once {(waypoint, start reach, goal reach): (budget,
        future)}, each future answering ("ok", reason or None) or None (no
        worker answered by Deadline); Asked collects the (waypoint, start reach)
        pairs sent. Check: AssignRouteReach's snapshot.
        """
        Plain = dict.fromkeys(MOTOR_NAMES, Collision.WaypointReachRaw)
        Reduced = dict.fromkeys(MOTOR_NAMES, ROUTE_REDUCED_REACH_RAW)
        Displaced = dict(Displaced or {})
        Previous = Previous or {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Ref = Workers.WorldRef(Check.arm_geometry, Check.CollisionFrame())  # Built once per worker (RouteCheckPool.WorldRef).
        Before = Path[From - 2] if From >= 2 else {Name: Servo.present_raw for Name, Servo in self.servos.items()} if From == 1 else None
        Stages = []
        for Index in range(From, len(Path)):
            Point, Fixed, Last = Path[Index], Index in Path.Tight, Index >= len(Path) - 1
            Start = self.RouteReachRaw(Path.Tight, len(Path), Index, Displaced, Path.Arrive)[0]
            Wider = self.WideWaypointReach(Previous, Point, Path[Index + 1]) if Wide and not Last and not Fixed else None
            # The end reach as AssignRouteReach works it out, the waypoint before taken as flown past with its reach.
            End = (self.EndReach(Before, Previous, Point, {} if Index - 1 in Path.Tight else Path.Reach.get(Index - 1) or Plain)
                   or None) if Last and not Fixed and Index > 0 else None
            Tries = []
            for Goal in [Goal for Goal in ([] if Fixed else [End] if Last else [Wider, Plain, Reduced]) if Goal is not None] + [{}]:
                if not Goal and not any(Start.values()):
                    break  # Certified without reach when it was planned.
                Budget = ROUTE_WIDE_REACH_BUDGET if Goal is Wider else ROUTE_REACH_CHECK_BUDGET
                Tries.append(((Index, RouteReachKey(Start), RouteReachKey(Goal)), Budget,
                              Check.EdgeCheckArguments(Previous, Point, None, (Start, Goal), Budget)))
            if Asked is not None:
                Asked.add((Index, RouteReachKey(Start)))
            Stages.append(Tries)
            Displaced = self.RouteDisplaced(Displaced, Previous, Point, Fixed or Index in Path.Arrive)
            Before, Previous = Previous, Point
        Futures = [[None] * len(Tries) for Tries in Stages]

        def Settled(Stage, Rank, Future):
            if not Future.cancelled() and Future.result() is not None and Future.result()[1] is None:
                for Later in Futures[Stage][Rank + 1:]:
                    Later.cancel()

        Known = {}
        for Rank in range(max((len(Tries) for Tries in Stages), default=0)):
            for Stage, Tries in enumerate(Stages):
                if Rank < len(Tries):
                    Key, Budget, Arguments = Tries[Rank]
                    Futures[Stage][Rank] = Known[Key] = (Budget, Workers.Submit((Ref, "edge", *Arguments), Deadline))
        for Stage, Row in enumerate(Futures):
            Futures[Stage] = [Future for _, Future in Row]
            for Rank, Future in enumerate(Futures[Stage]):
                Future.add_done_callback(lambda Done, Stage=Stage, Rank=Rank: Settled(Stage, Rank, Done))
        return Known

    def FullWaypointReach(self, Before, Point, After, Wide=None) -> dict[str, int] | None:
        """WideWaypointReach at ROUTE_FULL_REACH_FRACTION of each carrying joint's travel (AssignRouteReach's second
        pass): None where it gives nothing beyond Wide, the half's reach (None: the plain reach)."""
        Full = self.WideWaypointReach(Before, Point, After, ROUTE_FULL_REACH_FRACTION)
        return None if Full is None or Full == Wide else Full

    def WideWaypointReach(self, Before, Point, After, Fraction=None) -> dict[str, int] | None:
        """A wider goal reach for waypoint Point (raw) of a route going Before -> Point -> After, or None.

        A joint that carries on the same way after Point gets Fraction (ROUTE_WIDE_REACH_FRACTION by default)
        of its travel on this stage, no more than its travel on the next: its
        overshoot then stays inside the next stage's own range, whatever that
        stage's goal reach, and the next stage needs no more reach at its start
        (a joint trailing Point is within the fly-by tolerance). Every other
        joint, and the gripper, keeps WaypointReachRaw. Proportional to each
        joint's travel, so it grows the box along the leg, where the arm goes
        next anyway, as the joints' timed speeds need it.
        """
        Fraction = ROUTE_WIDE_REACH_FRACTION if Fraction is None else Fraction
        Reach, Wider = {}, False
        for Name in MOTOR_NAMES:
            Servo = self.servos[Name]
            Here = self._slider_track_pos(Servo, Point[Name])
            Into, On = Here - self._slider_track_pos(Servo, Before[Name]), self._slider_track_pos(Servo, After[Name]) - Here
            Steps = Collision.WaypointReachRaw
            if Into * On > 0 and Name != GRIPPER_NAME:
                Steps = max(Steps, math.floor(min(abs(Into) * Fraction, abs(On))))
            Reach[Name] = Steps
            Wider = Wider or Steps > Collision.WaypointReachRaw
        return Reach if Wider else None

    def QuantizeCartesianPose(self, Angles, Requested, Pitch):
        """Servo targets for IK joint angles, and the angles they hold, within the CAD IK tolerances.

        Rounding each joint to its nearest servo step on its own can miss a
        tolerance the pose itself meets: 2026-09-28 22:49 a 0.236 deg solve
        rounded to 0.296 deg and was refused, while one step over on two joints
        held 0.063 cm / 0.120 deg. So when the nearest rounding misses, the
        neighbouring step of each IK joint (inside its arc) is tried, and the
        combination closest to the request within both tolerances wins. The
        nearest rounding is kept whenever it fits, so a target that planned
        before plans to the same servo target. Callers check collisions on the
        pose returned here, whichever it is.
        """
        Current = self._current_ik_angles()
        Nearest = {Name: self._ik_raw_from_angle(self.servos[Name], Angles[Name]) for Name in IK_JOINTS}

        def Measure(Targets):
            Quantized = {**Current, **{Name: self._ik_angle_from_raw(self.servos[Name], Raw) for Name, Raw in Targets.items()}}
            Tip = forward_tip_position(self.arm_geometry, Quantized)
            return (Quantized, math.dist(tuple(Tip[Axis] for Axis in ("x", "y", "z")), tuple(Requested[Axis] for Axis in ("x", "y", "z"))),
                    self._angle_delta_abs(wrist_tip_pitch_degrees(self.arm_geometry, Quantized), Pitch))

        Quantized, Error, PitchError = Measure(Nearest)
        if Error <= IK_SEND_MAX_ERROR_CM and PitchError <= IK_SEND_MAX_PITCH_ERROR_DEG:
            return Nearest, Quantized
        Best = None
        for Offsets in itertools.product((-1, 0, 1), repeat=len(IK_JOINTS)):
            Targets = {Name: (Nearest[Name] + Offset) % RESOLUTION for Name, Offset in zip(IK_JOINTS, Offsets)}
            if not any(Offsets) or not all(self._contains_raw(self.servos[Name], Targets[Name])
                                           for Name, Offset in zip(IK_JOINTS, Offsets) if Offset):
                continue
            Pose, NeighbourError, NeighbourPitchError = Measure(Targets)
            if NeighbourError > IK_SEND_MAX_ERROR_CM or NeighbourPitchError > IK_SEND_MAX_PITCH_ERROR_DEG:
                continue
            Score = NeighbourError / IK_SEND_MAX_ERROR_CM + NeighbourPitchError / IK_SEND_MAX_PITCH_ERROR_DEG
            if Best is None or Score < Best[0]:
                Best = (Score, Targets, Pose)
        if Best is not None:
            return Best[1], Best[2]
        if Error > IK_SEND_MAX_ERROR_CM:
            raise ValueError(f"Quantized servo target exceeds the CAD IK position tolerance ({Error:.3f} cm off "
                             f"at the nearest servo steps; limit {IK_SEND_MAX_ERROR_CM:g} cm)")
        raise ValueError(f"Quantized servo target exceeds the CAD IK pitch tolerance ({PitchError:.2f} deg off "
                         f"at the nearest servo steps; limit {IK_SEND_MAX_PITCH_ERROR_DEG:g} deg)")

    def BasketEntryRoute(self, Requested, Pitch, GoalTargets, Seconds=6.0, AssignReach=True):
        """Build a checked descent by lifting the final pose out of the tray.

        This computes only. The reverse of every independently certified edge
        is equally safe, even when the servos make different relative progress.
        AssignReach False leaves the waypoint reach to the caller.
        """
        World = self.CollisionWorld()
        Bounds = World.Bounds
        if not (Bounds[0, 0] <= Requested["x"] <= Bounds[1, 0]
                and Bounds[0, 1] <= Requested["y"] <= Bounds[1, 1]
                and Requested["z"] < Bounds[1, 2]):
            raise ValueError("Target does not need an entry through the basket rim")
        Deadline = time.monotonic() + Seconds
        Lift = self.SolverSnapshot()
        Goal = {Name: GoalTargets.get(Name, Servo.present_raw) for Name, Servo in Lift.servos.items()}
        for Name, Raw in Goal.items():
            Lift.servos[Name].present_raw = Raw
        Escape = [Goal]
        Height = Requested["z"]
        LastConnectionHeight = -math.inf
        # Start just above the rim, going higher only if approaching that pose
        # is still blocked. The final XYZ and wrist angle never change.
        while Height < Bounds[1, 2] + 12 and time.monotonic() < Deadline:
            Progress = False
            for Step in (2.0, 1.0, 0.5, 0.25):
                Raised = {**Requested, "z": min(Height + Step, Bounds[1, 2] + 12)}
                Current = Lift._current_ik_angles()
                Candidates = Cad.SolveCandidates(self.arm_geometry, Raised["x"], Raised["y"], Raised["z"],
                    elbow=Cad.Branch(self.arm_geometry, Current), joint_limits=self._ik_joint_limits(),
                    initial_angles=Current, preferred_angles=Current, wrist_pitch_deg=Pitch, max_iterations=30)
                Tested = set()
                for Candidate in Candidates:
                    if time.monotonic() >= Deadline:
                        break
                    if not Candidate["reachable"]:
                        continue
                    try:
                        Targets, _ = Lift.QuantizeCartesianPose(Candidate["joint_angles_degrees"], Raised, Pitch)
                        Key = tuple(Targets[Name] for Name in IK_JOINTS)
                        if Key in Tested:
                            continue
                        Tested.add(Key)
                        Lift.ValidateMotionPath(Targets)
                    except ValueError:
                        continue
                    Next = {**Escape[-1], **Targets}
                    Escape.append(Next)
                    for Name, Raw in Next.items():
                        Lift.servos[Name].present_raw = Raw
                    Height, Progress = Raised["z"], True
                    break
                if Progress:
                    break
            if not Progress:
                break
            # Start checking as soon as the tip clears the rim. A fixed tall
            # approach height can itself exceed IK reach near the mast; the
            # full arm/sweep certificate decides whether this approach is safe.
            if Height < Bounds[1, 2] + 0.25 or Height < LastConnectionHeight + 2:
                continue
            LastConnectionHeight = Height
            try:
                Approach = self.PlanMotionRoute(Escape[-1], AssignReach=False,
                                               Seconds=min(3.0, max(0.01, Deadline - time.monotonic())))
            except ValueError:
                continue
            Path = Approach + Escape[-2::-1]
            # Remove intermediate stops only after validating the exact raw
            # shortcut. This cannot reintroduce a quantization collision.
            Check, Result, Begin = self.SolverSnapshot(), [], 0
            ShortcutDeadline = min(Deadline, time.monotonic() + 0.35)
            while Begin < len(Path):
                if time.monotonic() >= ShortcutDeadline:
                    Result.extend(Path[Begin:])
                    break
                End = len(Path) - 1
                StartAngles = np.array([Check._ik_angle_from_raw(Check.servos[Name], Check.servos[Name].present_raw) for Name in MOTOR_NAMES])
                while End > Begin:
                    if time.monotonic() >= ShortcutDeadline:
                        End = Begin
                        break
                    try:
                        EndAngles = np.array([Check._ik_angle_from_raw(Check.servos[Name], Path[End][Name]) for Name in MOTOR_NAMES])
                        if World.EdgeReason(StartAngles, EndAngles, Budget=16):
                            End -= 1
                            continue
                        Check.ValidateMotionPath(Path[End])
                        break
                    except ValueError:
                        End -= 1
                # Adjacent edges were already certified during the approach
                # or reverse lift; no need to recalculate them on timeout.
                Result.append(Path[End])
                for Name in MOTOR_NAMES:
                    Check.servos[Name].present_raw = Path[End][Name]
                Begin = End + 1
            # The shortcuts above were checked without waypoint reach. Certify the exact route once more from
            # where the arm is (a leading stage that needs the start pose's own clearance leaves its waypoints
            # tight), then give each waypoint the reach wherever it certifies, as every other route gets: every
            # waypoint used to stay tight, approached slowly enough to stop inside the plain allowance (the
            # 2026-10-03 lift off the can stopped at four of five). A route that does not certify stays all tight.
            try:
                Certified = self.CertifyRoutePath(Collision.RoutePath(Result), self.StartRelief())
            except ValueError:
                return Collision.RoutePath(Result, range(len(Result)))
            return self.AssignRouteReach(Certified) if AssignReach else Certified
        raise ValueError("No checked entry over the basket rim was found at this wrist angle")

    def EndpointRefusal(self, Requested, Pitch, Candidates, Failures, World, SolveOptions) -> str:
        """Why no servo target passed PlanCartesianMotion's endpoint check, with what the app can correct.

        The bare "IK target is unreachable at this wrist angle" left the app
        nothing to do but stop the task (2026-09-29 07:58, 0.043 cm / 0.32 deg
        off). An IK or rounding refusal now says how far the closest pose misses
        and names a wrist pitch whose servo target passes this same check. A
        collision refusal is returned as it was.
        """
        if any(not Text.startswith("Quantized servo target") for Text in Failures):
            return Failures[-1]
        if Failures:
            Text = Failures[-1]
        else:
            Text = "IK target is unreachable at this wrist angle"
            if SolveOptions is None:
                return Text
            # Out of reach, SolveCandidates also offers the nearest tip at any pitch.
            Closest = min(Candidate["error_cm"] for Candidate in Candidates)
            if Closest > IK_SEND_MAX_ERROR_CM:
                return f"{Text}: the tip gets no closer than {Closest:.2f} cm to it"
            Best = min(Candidates, key=lambda Candidate: max(Candidate["error_cm"] / IK_SEND_MAX_ERROR_CM,
                                                             Candidate["wrist_pitch_error_deg"] / IK_SEND_MAX_PITCH_ERROR_DEG))
            Text += (f": the closest pose misses by {Best['error_cm']:.3f} cm and {Best['wrist_pitch_error_deg']:.2f} deg"
                     f" (limits {IK_SEND_MAX_ERROR_CM:g} cm and {IK_SEND_MAX_PITCH_ERROR_DEG:g} deg)")
        if SolveOptions is None:
            return Text
        Hint = self.NearestReachablePitch(Requested, Pitch, World, SolveOptions)
        return Text + (f"; wrist {Hint:g} deg reaches this point" if Hint is not None
                       else "; no reachable wrist angle was found near it")

    def NearestReachablePitch(self, Requested, Pitch, World, SolveOptions, Seconds=IK_PITCH_HINT_SECONDS):
        """The wrist pitch nearest Pitch whose servo target passes the endpoint check, or None.

        Steps outward in growing steps, bisects back toward the request for the
        edge, then stands IK_PITCH_HINT_MARGIN_DEG off it, never past the step
        that passed: at the edge, rounding and servo noise flip the verdict. The
        value returned is the one checked. Runs only on a refusal, off the motor
        lock, within Seconds.
        """
        Deadline = time.monotonic() + Seconds

        def Passes(Candidate):
            for Solution in Cad.SolveCandidates(self.arm_geometry, Requested["x"], Requested["y"], Requested["z"],
                                                wrist_pitch_deg=Candidate, **SolveOptions):
                if not Solution["reachable"]:
                    continue
                try:
                    _, Quantized = self.QuantizeCartesianPose(Solution["joint_angles_degrees"], Requested, Candidate)
                except ValueError:
                    continue
                if World.PoseReason(Quantized) is None:
                    return True
            return False

        Previous = 0.0
        for Step in (0.5, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0, 20.0, 30.0, 45.0, 60.0, 90.0):
            for Sign in (1, -1):
                if time.monotonic() > Deadline:
                    return None
                if not Passes(Pitch + Sign * Step):
                    continue
                # Previous (or the request itself) failed on this side.
                Inside, Outside = Step, Previous
                for _ in range(5):
                    if time.monotonic() > Deadline:
                        break
                    Middle = (Inside + Outside) / 2
                    if Passes(Pitch + Sign * Middle):
                        Inside = Middle
                    else:
                        Outside = Middle
                for Offset in (min(Step, Inside + IK_PITCH_HINT_MARGIN_DEG), Step):
                    Choice = round(_normalize_deg(Pitch + Sign * Offset), 1)
                    if Passes(Choice):
                        return Choice
                return round(_normalize_deg(Pitch + Sign * Step), 3)
            Previous = Step
        return None

    def PlanCartesianMotion(self, Requested, Pitch, InitialAngles=None, Elbow=None, AssignReach=True):
        """A certified route to the tip at Requested with the wrist at Pitch. AssignReach False leaves the waypoint
        reach to the caller (a route the gripper opening is blended into is certified and assigned again)."""
        World = self.CollisionWorld()
        Reason = World.TargetReason(Requested)
        if Reason:
            raise ValueError(Reason)
        Current = self._current_ik_angles()
        Initial = {**Current, **(InitialAngles or {})}
        for Name in ("wrist_roll", "gripper"):
            Initial[Name] = Current[Name]
        if self.arm_geometry.get("model") == "SO101Cad":
            SolveOptions = dict(elbow=Elbow or self.elbow_mode, joint_limits=self._ik_joint_limits(), initial_angles=Initial,
                                preferred_angles=Initial if InitialAngles else Current, max_iterations=70)
            Candidates = Cad.SolveCandidates(self.arm_geometry, Requested["x"], Requested["y"], Requested["z"],
                                             wrist_pitch_deg=Pitch, **SolveOptions)
        else:
            SolveOptions = None
            Preview = self._solve_preview(Requested, Pitch, Elbow, initial_angles=Initial)
            Candidates = [{"reachable": Preview["reachable"], "joint_angles_degrees": Preview["angles"]}]
        Goals, Seen, Failures = [], set(), []
        for Candidate in Candidates:
            if not Candidate["reachable"]:
                continue
            try:
                Targets, Quantized = self.QuantizeCartesianPose(Candidate["joint_angles_degrees"], Requested, Pitch)
                Reason = World.PoseReason(Quantized)
                if Reason:
                    raise ValueError(Reason)
            except ValueError as Error:
                Failures.append(str(Error))
                continue
            Key = tuple(Targets[Name] for Name in IK_JOINTS)
            # Numerically distinct solutions a few encoder steps apart are the
            # same arm configuration; planning each again only splits the time.
            if Key not in Seen and not any(max(self._circular_raw_distance(Targets[Name], Other[Name]) for Name in IK_JOINTS) <= 8
                                           for Other in Goals):
                Seen.add(Key)
                Goals.append(Targets)
        if not Goals:
            raise ValueError(self.EndpointRefusal(Requested, Pitch, Candidates, Failures, World, SolveOptions))
        # A clear endpoint says nothing about the route. Try the straight gated
        # line and small repairs for every feasible endpoint and keep the fastest,
        # then tray entry, then joint-space detours. One failing preferred
        # configuration cannot veto the others.
        Start = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Routes = []
        RepairDeadline = time.monotonic() + 2.5
        for Index, Targets in enumerate(Goals):
            try:
                Path = self.PlanMotionRoute(Targets, LocalOnly=True, AssignReach=False,
                    Seconds=max(.05, (RepairDeadline - time.monotonic()) / (len(Goals) - Index)))
            except ValueError as Error:
                Failures.append(str(Error))
                continue
            Routes.append((self.RouteDuration(Start, Path), Index, Path))
        if Routes:
            Best = min(Routes, key=lambda Item: Item[:2])[2]
            return self.AssignRouteReach(Best) if AssignReach else Best
        EntryDeadline = time.monotonic() + 6.0
        for Index, Targets in enumerate(Goals):
            if self.arm_geometry.get("model") != "SO101Cad":
                break
            try:
                return self.BasketEntryRoute(Requested, Pitch, Targets, AssignReach=AssignReach,
                    Seconds=max(0.01, (EntryDeadline - time.monotonic()) / (len(Goals) - Index)))
            except ValueError:
                pass
        # An even split gave every configuration too little to find a detour.
        # The first candidate is the preferred configuration, so it takes most
        # of the clock and the rest share what it leaves.
        Deadline = time.monotonic() + ROUTE_PLAN_SECONDS
        for Index, Targets in enumerate(Goals):
            Remaining = Deadline - time.monotonic()
            Share = Remaining if Index == len(Goals) - 1 else Remaining * ROUTE_PLAN_FIRST_SHARE
            try:
                return self.PlanMotionRoute(Targets, Seconds=max(0.01, Share), AssignReach=AssignReach)
            except ValueError as Error:
                Failures.append(str(Error))
        # By here at least one goal pose was clear, so the target itself is fine
        # and the blocker is the way there. Say which: a failure about the arm's
        # own pose is the one the operator can act on, and it was previously
        # buried behind wording that sounded like the target was unreachable.
        Blocked = next((Text for Text in Failures if Text.startswith("Current arm pose")), None)
        if Blocked:
            raise ValueError(Blocked)
        raise ValueError("This target is reachable, but no checked route gets there from where the arm is now. "
                         "Home the arm, or move it clear, and try again: " + Failures[-1])

    def GripperWithTipTarget(self, Raw) -> int | None:
        """The gripper goal a tip move carries (raw, clamped to the gripper's limits as a slider move is), or None
        when it is within the gripper's goal tolerance of where the jaws are.

        Only an opening: a gripper closing while the arm moves could stop on
        something and trip the stall protection, which coasts the whole arm
        (GraspClosing holds a stopped close only when nothing else moves), and
        the app closes before a lift, never during it. Called with the lock.
        """
        if isinstance(Raw, bool) or not isinstance(Raw, (int, float)) or not math.isfinite(Raw):
            raise ValueError("The gripper target sent with a tip move must be a raw servo position")
        Servo = self.servos[GRIPPER_NAME]
        Goal = self._clamp_raw(Servo, round(Raw))
        Opening = self._slider_track_pos(Servo, Goal) - self._slider_track_pos(Servo, Servo.present_raw)
        if Opening < -GRIPPER_GOAL_TOLERANCE_RAW:
            raise ValueError("A tip move may only open the gripper on the way; close or narrow it as its own motion")
        return Goal if Opening > GRIPPER_GOAL_TOLERANCE_RAW else None

    def GripperAtSnapshot(self, Raw):
        """A solver snapshot with the jaws already at Raw: the arm's route is planned and its end pose checked
        with the gripper as an opening leaves it, its widest on the way."""
        Snapshot = self.SolverSnapshot()
        Servo = Snapshot.servos[GRIPPER_NAME]
        Servo.present_raw = Servo.target_raw = Raw
        return Snapshot

    def RawAlongTrack(self, Name, FromRaw, ToRaw, Fraction) -> int:
        """The raw position Fraction of the way from FromRaw to ToRaw along a servo's slider track (exact at the ends)."""
        if Fraction <= 0:
            return FromRaw
        if Fraction >= 1:
            return ToRaw
        Servo = self.servos[Name]
        Start = self._slider_track_pos(Servo, FromRaw)
        Step = round(Start + Fraction * (self._slider_track_pos(Servo, ToRaw) - Start))
        return (Servo.range_min - Step if Servo.arc_inverted else Servo.range_min + Step) % RESOLUTION

    def BlendGripperIntoRoute(self, Path, Goal):
        """An arm route planned with the jaws already at Goal (GripperAtSnapshot), opening them on the way.

        The gripper leaves where it is with the arm and reaches Goal
        GRIPPER_WITH_TIP_OPEN_BY of the way through the arm's route time (each
        leg timed by its slowest arm joint at cruise, as MotionRouteCost does),
        or later when the gripper's own speed ceiling needs longer, at the latest
        on arrival. A waypoint on the arm's own line marks where it gets there;
        the gripper only widens on the way, between its start and Goal, so it
        stays inside its limits. Every stage is certified again with the jaws as
        they move on it: each stage's collision box covers the moving jaw over
        its whole swing on that stage. Should that not certify, the route opens
        the gripper where the arm is and then flies the arm's route (the old
        chain, as one motion, with nothing to settle in between), when the
        opened pose has the full tracking allowance. Raises when neither
        certifies. Either way the waypoint reach is assigned here, so Path
        need not have it (PlanCartesianMotion with AssignReach False).
        """
        Start = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Arm = [Name for Name in MOTOR_NAMES if Name != GRIPPER_NAME]
        Ceilings = self.MotionSpeedCeilings(self.MotionSpeedPercent)
        Track = lambda Name, Raw: self._slider_track_pos(self.servos[Name], Raw)
        Points, Times = [Start, *Path], [0.0]
        for Before, After in zip(Points, Points[1:]):
            Times.append(Times[-1] + max(abs(Track(Name, After[Name]) - Track(Name, Before[Name])) / max(1.0, Ceilings[Name])
                                         for Name in Arm))
        Opening = abs(Track(GRIPPER_NAME, Goal) - Track(GRIPPER_NAME, Start[GRIPPER_NAME])) / max(1.0, Ceilings[GRIPPER_NAME])
        OpenBy = min(Times[-1], max(GRIPPER_WITH_TIP_OPEN_BY * Times[-1], Opening))
        Blended, Tight = [], set()
        for Index, Point in enumerate(Path):
            Before, After = Times[Index], Times[Index + 1]
            if Before < OpenBy < After:
                Previous = Points[Index]
                Middle = {Name: self.RawAlongTrack(Name, Previous[Name], Point[Name], (OpenBy - Before) / (After - Before)) for Name in Arm}
                # Only where the arm is still well short of both ends of the leg; else the jaws reach Goal at its end.
                if all(max(abs(Track(Name, Middle[Name]) - Track(Name, End[Name])) for Name in Arm) > ROUTE_FLY_BY_TOLERANCE_RAW
                       for End in (Previous, Point)):
                    Blended.append({**Middle, GRIPPER_NAME: Goal})
            Share = 1.0 if OpenBy <= 0 else After / OpenBy
            Blended.append({**Point, GRIPPER_NAME: self.RawAlongTrack(GRIPPER_NAME, Start[GRIPPER_NAME], Goal, Share)})
            if Index in getattr(Path, "Tight", ()):
                Tight.add(len(Blended) - 1)
        Blended = Collision.RoutePath(Blended, Tight)
        Relief = self.StartRelief()
        try:
            return self.AssignRouteReach(self.CertifyRoutePath(Blended, Relief))
        except ValueError as Error:
            Blocked = Error
        # The arm's route leaves the opened pose as it was planned only with the full tracking
        # allowance there: a relieved start is certified for an exactly measured pose alone.
        if not self.GripperAtSnapshot(Goal).StartHasAllowance():
            raise Blocked
        Opened = {**Start, GRIPPER_NAME: Goal}
        self.CertifyRoutePath(Collision.RoutePath([Opened]), Relief)
        # The arm's route was certified from exactly that pose, and the gripper opens fully (a tight
        # waypoint) before the arm leaves it. Its waypoints get their reach from there.
        Path = self.GripperAtSnapshot(Goal).AssignRouteReach(Collision.RoutePath(
            Path, getattr(Path, "Tight", ()), getattr(Path, "Arrive", ()), getattr(Path, "Reach", {})))
        return Collision.RoutePath([Opened, *Path], {0, *(Index + 1 for Index in getattr(Path, "Tight", ()))},
                                   {Index + 1 for Index in getattr(Path, "Arrive", ())},
                                   {Index + 1: Reach for Index, Reach in getattr(Path, "Reach", {}).items()})

    def PlanHomeRoute(self, Targets, Gripper):
        """Home's route to Targets (every joint's saved value, limited), the gripper as HomeGripperPlan decided (Gripper),
        certified like any route. On a planning snapshot, off the lock (in preview on the controller itself).

        The arm joints and the wrist roll ride one route. An opening rides it too, as a tip move's does
        (BlendGripperIntoRoute). A close waits for the arm: the route ends with a stage that moves only the
        gripper, from the arm at Home, after an arrive waypoint there (every joint within the tight tolerance
        of Home before it starts). A jaw stopped by something on that stage becomes a grasp hold (GraspClosing:
        nothing else moves from it on) instead of the stall trip that coasted the arm when Home closed the jaws
        on the way, and the arm drags nothing it stopped on. The arm's route is planned with the jaws where
        they are, wider than where they close to, and the close is certified from Home. Held, or within the
        goal tolerance, the jaws stay where they are. Stop, Hold, Coast and the emergency stop end the route,
        the close with it. Only the gripper to move: a gripper move, as its slider makes it.
        """
        Kind, Goal = Gripper
        Arm = {Name: Raw for Name, Raw in Targets.items() if Name != GRIPPER_NAME}
        if Kind in ("open", "close") and all(Raw == self.servos[Name].present_raw for Name, Raw in Arm.items()):
            return self.PlanMotionRoute({**Arm, GRIPPER_NAME: Goal})
        if Kind == "open":
            return self.BlendGripperIntoRoute(self.GripperAtSnapshot(Goal).PlanMotionRoute(Arm, AssignReach=False), Goal)
        if Kind != "close":
            return self.PlanMotionRoute(Arm)
        Path = self.PlanMotionRoute(Arm, AssignReach=False)
        Arrived = Path[-1]
        Closed = {**Arrived, GRIPPER_NAME: Goal}
        Check = self.SolverSnapshot()
        for Name in MOTOR_NAMES:
            Check.servos[Name].present_raw = Arrived[Name]
        try:
            Check.ValidateMotionPath(Closed)
        except ValueError as Error:
            raise ValueError(f"Home: the gripper cannot close at Home: {Error}. No motion sent.") from None
        # Certified without reach, and the stage after an arrive waypoint starts with none: AssignRouteReach
        # gives the arm's approach to Home its reach and keeps the close as certified.
        return self.AssignRouteReach(Collision.RoutePath([*Path, Closed], getattr(Path, "Tight", ()),
                                                         {*getattr(Path, "Arrive", ()), len(Path) - 1}))

    def StartMotionRoute(self, Path, Calibration=False, PlannedStart=None, PlanSeconds=None, Note=None, Contact=None,
                         SpeedCap=None, SpeedBoost=1):
        """Called with the motor lock after fresh feedback and staleness checks. PlanSeconds: how long the route took
        to plan, from the command to here (RecordRouteTiming). Note: added to the route's status (Home's held gripper).
        Contact: a contact advance's monitor (ContactStop.Monitor): the route runs at its speed and ends where the arm
        meets something that resists (CheckContactAdvance). SpeedCap: the route runs at this percent at most (a skill's
        moves, SkillRunner.py), whatever the throttle. SpeedBoost: times this (RouteSpeedPercent; a route resumed after
        a hold goes on without it, at its SpeedCap)."""
        self.MotionEpoch += 1
        self.ContactAdvance = None  # the record of the last contact advance is the last motion's only
        # Every route planned ahead left from where the arm was (PrePlanIk): stale now, and one still planning stops.
        self.PrePlans, self.PrePlanGeneration = [], self.PrePlanGeneration + 1
        self.HomePrePlanGeneration += 1
        Start = PlannedStart or {Name: Servo.present_raw for Name, Servo in self.servos.items()}
        Previous, Travel = Start, 0.0
        for Point in Path:
            Travel += max(abs(self._slider_track_pos(self.servos[N], Point[N])
                              - self._slider_track_pos(self.servos[N], Previous[N])) for N in MOTOR_NAMES)
            Previous = Point
        SpeedScale = (self.RouteSpeedPercent(SpeedCap, SpeedBoost) if Contact is None else self.ContactSpeedPercent()) / 100
        self.MotionStartedAt = time.monotonic()
        # The route end takes a settling approach; tight waypoints are passed
        # slowly, the arm arrives at arrive waypoints before going on, and other
        # waypoints are flown past, each with a small allowance.
        Tight = set(getattr(Path, "Tight", ())) - {len(Path) - 1}
        Arrive = set(getattr(Path, "Arrive", ())) - Tight - {len(Path) - 1}
        self.MotionTimeoutMs = math.ceil(max(12000, Travel / HOME_VELOCITY_MAX_SPEED * 1500 + 2500
                                             + len(Tight | Arrive) * 1000 + len(Path) * 250 + 5000) / SpeedScale)
        # Where the other arms stood when it was certified (PeerPlanRefusal; a route started without it: where they stand
        # now), watched every frame (CheckMotionRoute).
        Peers, self.NextRoutePeers = (self.NextRoutePeers if self.NextRoutePeers is not None else self.PeerPoses()), None
        # What its check beside the other arms warned of, and the arms to coast for it (PeerRouteClash, PeerRouteNotes).
        PeerNotes, self.NextRouteNotes = self.NextRouteNotes or {}, None
        # Both arms at once (TwoArmMotion): this route's token, its stage boxes (what the other arm's routes are certified
        # apart from), and the other arms' routes it was certified beside (PeerRouteClash).
        Token = f"{self.ArmId}-{next(_RouteTokens)}"
        Envelopes = self.RouteEnvelopes(Path, Start, Tight, Arrive, getattr(Path, "Reach", {}))
        CheckedAgainst = {Id: Pose["Route"] for Id, Pose in Peers.items() if Pose.get("Route") is not None}
        self.MotionRoute = {"Path": list(Path), "Tight": Tight, "Arrive": Arrive, "Reach": dict(getattr(Path, "Reach", {})),
                            "Displaced": {}, "Index": 0, "Start": Start, "Origin": dict(Start), "PlanSeconds": PlanSeconds,
                            "Epoch": self.MotionEpoch, "Configuration": self.ConfigurationKey(), "Calibration": Calibration,
                            "Note": Note, "Contact": Contact, "SpeedCap": SpeedCap, "SpeedBoost": SpeedBoost,
                            "Token": Token, "Envelopes": Envelopes,
                            "CheckedAgainst": CheckedAgainst,
                            "Peers": {Id: {Key: Pose.get(Key) for Key in ("Raw", "Label", "Torque", "Fault", "Route")}
                                      for Id, Pose in Peers.items()},
                            "PeerNotes": list(PeerNotes.get("Notes") or ())}
        self.MotionRoute["Flight"] = self.LastRouteFlight = self.RouteFlightFor(self.MotionRoute)
        if self.MotionRoute["Flight"] == "stream":
            self.MotionRoute["StreamTuning"] = {Key: self.MotionTuning[Key] for Key in MotionTuningRanges}
        for Servo in self.servos.values():
            Servo.StreamGoalHw, Servo.StreamRest = None, None
        # Done only when it ends as planned (RouteEndedAsPlanned): any other end leaves it False.
        self.LastRoute = {"Token": Token, "Done": False, "Envelopes": Envelopes, "CheckedAgainst": CheckedAgainst}
        self.BeginRouteStage()
        self.PostPeerNotes(PeerNotes, Token)

    def SetMotionTuning(self, Tuning: Any) -> tuple[bool, str]:
        """Set how the next routes fly (MotionTuningDefaults; "defaults": true starts from the defaults). In memory
        only. Refused while a route runs: a route keeps the tuning it started with."""
        if not isinstance(Tuning, dict):
            return False, "Motion tuning must be an object"
        with self.lock:
            if self.MotionRoute is not None:
                return False, "Wait for this motion to finish before changing the motion tuning"
            New = dict(MotionTuningDefaults) if Tuning.get("defaults") is True else dict(self.MotionTuning)
            for Key, Value in Tuning.items():
                if Key == "defaults":
                    continue
                if Key == "flight":
                    if Value not in RouteFlights:
                        return False, f"Route flight must be one of {', '.join(RouteFlights)}"
                    New[Key] = Value
                    continue
                if Key not in MotionTuningRanges:
                    return False, f"Unknown motion tuning setting: {Key}"
                Low, High = MotionTuningRanges[Key]
                if isinstance(Value, bool) or not isinstance(Value, (int, float)) or not Low <= Value <= High:
                    return False, f"Motion tuning {Key} must be a number from {Low:g} to {High:g}"
                New[Key] = int(Value) if Key in ("acceleration", "settle_band_raw") else float(Value)
            self.MotionTuning = New
            self.RecordBridgeEvent("motion_tuning", f"routes fly {New['flight']}", Details=dict(New), Diagnostic=True)
            return True, f"Motion tuning set: {New['flight']} flight" + (
                f", acceleration {New['acceleration']}, braking {New['braking']:g}" if New["flight"] == "stream" else "")

    def ServoTuningSnapshot(self) -> dict[str, Any]:
        """The tuning registers changed from what they were (set_servo_tuning): joint -> register -> [before, now]."""
        return {Name: {Register: [Before, self.ServoTuningNow.get(Name, {}).get(Register)] for Register, Before in Registers.items()}
                for Name, Registers in self.ServoTuningOriginals.items()}

    def ServoTuningBackupPath(self) -> Path:
        return SessionLog.CapturesRoot() / f"servo_tuning_backup_{self.ArmId}.json"

    def SetServoTuning(self, Joints: Any, Restore: bool = False) -> tuple[bool, str]:
        """Change servo control-loop registers (feetech_simple TUNING_REGISTERS) on this arm, RAM only (write_tuning_ram:
        each joint's Lock must read 1), or put back what they were (Restore). The first change of a register reads and
        keeps its value before, in memory and in captures/servo_tuning_backup_<arm>.json, so a restore works after a
        bridge restart too (RAM keeps a value until the servos lose power). Refused while anything moves."""
        with self.lock:
            if self.bus is None or not self.arm_connected:
                return False, "Connect the arm first"
            if self.TimedMotionActive():
                return False, "Wait for this motion to finish before changing servo tuning"
            BackupPath = self.ServoTuningBackupPath()
            if not self.ServoTuningOriginals and BackupPath.exists():
                try:
                    self.ServoTuningOriginals = {Name: {Register: int(Value) for Register, Value in Registers.items()}
                                                 for Name, Registers in json.loads(BackupPath.read_text(encoding="utf-8")).items()}
                except Exception as Exc:
                    return False, f"Servo tuning backup {BackupPath} is unreadable: {Exc}"
            if Restore:
                Joints = {Name: dict(Registers) for Name, Registers in self.ServoTuningOriginals.items()}
                if not Joints:
                    return True, "Servo tuning: nothing to restore"
            if not isinstance(Joints, dict) or not Joints:
                return False, "Servo tuning needs joints: {joint: {register: value}}"
            for Name, Registers in Joints.items():
                if Name not in self.servos or not isinstance(Registers, dict):
                    return False, f"Unknown joint for servo tuning: {Name}"
                for Register, Value in Registers.items():
                    if Register not in TUNING_RANGES:
                        return False, f"Unknown servo tuning register: {Register}"
                    Low, High = TUNING_RANGES[Register]
                    if isinstance(Value, bool) or not isinstance(Value, int) or not Low <= Value <= High:
                        return False, f"{Name} {Register} must be a whole number from {Low} to {High}"
            Done = []
            try:
                for Name, Registers in Joints.items():
                    for Register, Value in Registers.items():
                        Kept = self.ServoTuningOriginals.setdefault(Name, {})
                        if Register not in Kept:
                            Kept[Register] = int(self.bus.read_tuning(Register, Name))
                            BackupPath.parent.mkdir(parents=True, exist_ok=True)
                            BackupPath.write_text(json.dumps(self.ServoTuningOriginals, indent=1), encoding="utf-8")
                        self.ServoTuningNow.setdefault(Name, {})[Register] = self.bus.write_tuning_ram(Register, Name, Value)
                        Done.append(f"{Name} {Register} {Value}")
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                self.RecordBridgeEvent("servo_tuning", f"servo tuning stopped: {Exc}", Details={"done": Done}, Diagnostic=True)
                return False, f"Servo tuning stopped after {len(Done)} writes: {Exc}"
            if Restore:
                self.ServoTuningOriginals, self.ServoTuningNow = {}, {}
                try:
                    BackupPath.unlink(missing_ok=True)
                except OSError:
                    pass
            self.RecordBridgeEvent("servo_tuning", ("restored: " if Restore else "set: ") + "; ".join(Done),
                                   Details={"joints": Joints, "originals": self.ServoTuningSnapshot()}, Diagnostic=True)
            return True, ("Servo tuning restored" if Restore else "Servo tuning set") + f" ({len(Done)} registers, RAM only)"

    def RouteFlightFor(self, Route: dict[str, Any]) -> str:
        """How this route's arm joints fly (RouteFlights): the tuning's flight, but "velocity" for a contact advance or a
        calibration (their stops and measured poses were tuned in velocity flight). A streamed route also gets its
        StreamStages (RouteStreamStages)."""
        if self.MotionTuning.get("flight") != "stream" or Route.get("Contact") is not None or Route.get("Calibration"):
            return "velocity"
        Route["StreamStages"] = self.RouteStreamStages(Route)
        return "stream"

    def RouteStreamStages(self, Route: dict[str, Any]) -> dict[str, set[int]]:
        """Arm joint -> the stages it streams on: those whose travel, with the reach at both ends and the tracking
        allowance around it, stays inside the encoder's 0..4095 turn. Present_Position reads within one turn and, with the
        angle limits at 0/4095, a position goal is absolute: on a stage across the wrap (the shoulder lift's, between its
        raised and reaching poses) a goal written past it would send the joint the long way round. Such a stage flies in
        velocity flight for that joint, which follows the wrap; its other stages stream."""
        Path, Out = list(Route["Path"]), {}
        for Name in self.servos:
            if Name == GRIPPER_NAME:
                continue
            Out[Name] = set()
            for Index, Point in enumerate(Path):
                Begin = (Route["Start"] if Index == 0 else Path[Index - 1])[Name] % RESOLUTION
                Delta = (Point[Name] - Begin + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2
                Reach = max([Collision.WaypointReachRaw] + [int(((Route.get("Reach") or {}).get(Each) or {}).get(Name, 0))
                                                           for Each in (Index - 1, Index)])
                # The goal goes at most the reach past the waypoint; a joint that then reads across the wrap anyway
                # (its hold overshoots) falls back to velocity flight for the stage (_send_stream_locked).
                Margin = Reach + ROUTE_BRAKE_GUARD_RAW
                if min(Begin, Begin + Delta) - Margin >= 0 and max(Begin, Begin + Delta) + Margin <= RESOLUTION - 1:
                    Out[Name].add(Index)
        return Out

    def JointStreams(self, Name: str) -> bool:
        """Whether arm joint Name streams on the active route's current stage (RouteStreamStages)."""
        Route = self.MotionRoute
        return (Route is not None and Route.get("Flight") == "stream" and Name != GRIPPER_NAME
                and Route["Index"] in Route.get("StreamStages", {}).get(Name, ()))

    def RouteStreams(self, Servo: ServoRuntime) -> bool:
        """Whether this joint flies the active route in stream flight (_send_stream_locked) this frame."""
        return Servo.homing and self.JointStreams(Servo.name)

    def RouteStreamGoal(self, Servo: ServoRuntime) -> float:
        """The track position a streamed joint is sent to on the current stage: the farthest point of its checked room
        it may reach before the stage changes. Its waypoint, plus the waypoint's goal reach (RouteReachRaw, what the route
        monitor allows past it) where the joint carries on the same way into the next stage; the waypoint itself at the
        route end, at a tight or arrive waypoint, and where it stops or turns. The tracking allowance stays in hand for
        what the servo's own hold overshoots."""
        Route = self.MotionRoute
        Path, Index, Name = Route["Path"], Route["Index"], Servo.name
        Target = self._slider_track_pos(Servo, Path[Index][Name])
        Way = Target - self._slider_track_pos(Servo, Route["Start"][Name])
        if (not Way or self.RouteStageSettles() or self.RouteWaypointArrives(Index) or not self.RouteJointContinues(Name)):
            return Target
        _, GoalReaches = self.RouteReachRaw(Route["Tight"], len(Path), Index, Route["Displaced"], Route.get("Arrive", ()),
                                            Route.get("Reach"))
        return Target + (1 if Way > 0 else -1) * max(0, GoalReaches.get(Name, 0))

    def StreamAtRest(self, Servo: ServoRuntime) -> float:
        """How long (s) this streamed joint has read within StreamRestRaw of where it came to rest (0 while it moves)."""
        Now, Here = time.monotonic(), Servo.HardwareRaw if Servo.HardwareRaw is not None else Servo.present_raw
        Rest = Servo.StreamRest
        if Rest is None or abs(Here - Rest[0]) > StreamRestRaw:
            Servo.StreamRest = (Here, Now)
            return 0.0
        return Now - Rest[1]

    def RouteWaypointArrives(self, Index) -> bool:
        """Every joint must be at route waypoint Index (within the tight tolerance) before the stage after it starts:
        a tight or arrive waypoint, whose next stage has no waypoint reach at its start."""
        Route = self.MotionRoute
        return Index in Route["Tight"] or Index in Route.get("Arrive", ())

    def BeginRouteStage(self):
        Route = self.MotionRoute
        Point = Route["Path"][Route["Index"]]
        # The offline certificate includes tracking slack around both endpoints.
        # Keep its original start; never widen the certificate by accumulating
        # measured settling errors across stages.
        if Route["Index"]:
            Reached = Route["Path"][Route["Index"] - 1]
            Route["Displaced"] = self.RouteDisplaced(Route["Displaced"], Route["Start"], Reached,
                                                     self.RouteWaypointArrives(Route["Index"] - 1),
                                                     Route.get("Reach", {}).get(Route["Index"] - 1))
            Route["Start"] = Reached
        self.CheckMotionRoute(Starting=not Route["Index"])
        if self.MotionRoute is None:
            if self.MotionFault is None and self.ProtectionTrip is None:
                raise RouteHeld(self.status)  # stopped holding (CheckMotionRoute said why): no fault to latch
            raise ValueError(self.MotionFault or "Arm left the checked route")
        Travel = {N: self._slider_track_pos(self.servos[N], Point[N]) - self._slider_track_pos(self.servos[N], Route["Start"][N])
                  for N in MOTOR_NAMES}
        Distance = max(abs(Value) for Value in Travel.values())
        self.MotionDeadline = time.monotonic() + max(12, Distance / HOME_VELOCITY_MAX_SPEED * 1.5 + 5) * 100 / self.ActiveMotionSpeedPercent()
        # Its timeline (TwoArmMotion.LagReason): with both arms moving, a stage far behind it holds both.
        Route["StageStartedAt"] = time.monotonic()
        Route["StageExpectS"] = TwoArmMotion.StageExpectS(
            Travel, self.MotionSpeedCeilings(self.ActiveMotionSpeedPercent()),
            Route["Index"] == len(Route["Path"]) - 1 or self.RouteWaypointArrives(Route["Index"]))
        RouteSpeeds = self.RouteSpeeds()
        for Name, Servo in self.servos.items():
            Servo.homing = True
            Servo.Holding = True
            self.ResetHoldSettle(Servo)
            if Servo.GraspHold and Point[Name] == Route["Start"][Name]:
                # Still holding what it grasped, and this stage leaves the gripper there: keep
                # squeezing (a new goal would let go), re-based on the planned value so the
                # squeeze stays inside this stage's tracking allowance. It still rejoins the
                # route like any parked joint if it strays past a waypoint (the object slipped).
                self.SqueezeGrasp(Servo, Point[Name])
                Servo.homing = True
            elif Point[Name] != Servo.target_raw or not self._slider_target_reached(Servo):
                self._send_slider_target_locked(Servo, Point[Name], num_retry=1, route_speeds=RouteSpeeds)
        self.status = f"Moving on basket-safe route, stage {Route['Index'] + 1}/{len(Route['Path'])}" + RouteNote(Route)

    def CheckMotionRoute(self, Starting: bool = False):
        """The route monitor, every control frame and at each stage's start (Starting: at the route's own start, from
        StartMotionRoute, whose caller is told the route did not start: such an exit holds and is never resumed)."""
        Route = self.MotionRoute
        if Route is None:
            return
        # A changed or expired scene is no collision: the route (planned clear of the robot's body, the basket and the
        # floor, and around the old scene's estimates) carries on without it (Aaran, 2026-11-08: refuse or stop a move only
        # when it surely collides). It used to stop the route holding (and before that, latch a fault and coast).
        Scene = self.ActiveScene
        if Scene and not SceneSafety.IsCurrent(Scene["id"]):
            self.ActiveScene = None
            self.RecordBridgeEvent("scene_fallback", "the measured scene changed or expired during the route; it carries on without it",
                                   Details={"scene_id": Scene["id"], "scene_revision": Scene.get("revision")}, Diagnostic=True)
        # A changed configuration, though, does make the planned route stale: it stops and the arm holds where it is (HoldRoute).
        if Route["Epoch"] != self.MotionEpoch or Route["Configuration"] != self.ConfigurationKey():
            self.HoldRoute("the arm's configuration (Home, joint limits, CAD alignment, workspace frame or collision "
                           "model) changed during the route",
                           Details={"route_epoch": Route["Epoch"], "motion_epoch": self.MotionEpoch})
            return
        # The other arm left where the route was certified against it (or one connected): stop, holding.
        PeerMoved = self.PeerMovedReason(Route.get("Peers"), Route.get("Token"))
        if PeerMoved:
            self.HoldRoute(PeerMoved, Details={"peers": {Id: Pose["Raw"] for Id, Pose in (Route.get("Peers") or {}).items()}})
            return
        # Both arms moving at once: this arm far behind its own timeline holds (and so does the other, which sees it).
        if self.Concurrent() and any(Peer.MotionRoute is not None for Peer in self.PeerArms()):
            Lag = self.RouteLagReason(Route)
            if Lag:
                self.HoldRoute(f"the {self.Label()} fell behind its route's timeline ({Lag}) while another arm moved; both "
                               "arms hold", Details={"stage": Route["Index"], "expect_s": Route.get("StageExpectS")})
                return
        # A close on an object pushing the still arm a little (GRIPPER_SQUEEZE_DRIFT_RAW): the arm joints' new places are the route's.
        if self.RouteGripperOnly(Route):
            self.ReanchorSqueezeDrift(Route)
        Point = Route["Path"][Route["Index"]]
        Allowance = Collision.Model["JointTrackingAllowanceRaw"]
        # The same region the bridge certified: the stage box, extended by the
        # waypoint reach at ends the arm flies past, plus the tracking allowance.
        # (A relieved escape stage was certified with less at its start faces;
        # tripping there would coast the arm beside the obstacle it is leaving.)
        Reach, GoalReaches = self.RouteReachRaw(Route["Tight"], len(Route["Path"]), Route["Index"], Route["Displaced"],
                                                Route.get("Arrive", ()), Route.get("Reach"))
        # Each joint's stage start and the envelope it is checked against (track steps, the allowance included).
        Envelope = {}
        for Name, Servo in self.servos.items():
            Origin, Target = self._slider_track_pos(Servo, Route["Start"][Name]), self._slider_track_pos(Servo, Point[Name])
            StartReach, GoalReach = Reach[Name], GoalReaches.get(Name, 0)
            Low, High = ((Origin - StartReach, Target + GoalReach) if Target > Origin
                         else (Target - GoalReach, Origin + StartReach) if Target < Origin
                         else (Origin - StartReach, Origin + StartReach))
            Envelope[Name] = (Origin, Low - Allowance, High + Allowance)
        for Name, Servo in self.servos.items():
            Origin, Low, High = Envelope[Name]
            Present = self._slider_track_present(Servo)[0]
            Reads = None
            if Servo.FeedbackOk and Low <= Present <= High:
                continue
            if Servo.FeedbackOk and (getattr(self, "RouteContactAdvisory", False) or not RouteRunner.ContactRefusals) and not Route.get("Calibration"):
                # NO PRE-EMPTIVE CONTACT STOPS (RouteRunner.ContactRefusals False, Aaran 2026-12-15: every route of the
                # 01:04 run was stopped within 1-2 s by 15-20 steps of servo lag): a joint off its checked route is a
                # warning with the leg's contact risk, logged once per joint per route; the route carries on. Servo
                # protection (overload, heat, the risk-scaled stall trip), Stop and the joint limits still act.
                Warned = Route.setdefault("ExitWarned", set())
                if Name not in Warned:
                    Warned.add(Name)
                    Risk = float(getattr(self, "RouteContactRisk", 0.0) or 0.0)
                    self.RecordBridgeEvent("route_exit_warning", f"{Name} left the checked basket route (not stopped: "
                                           f"contact risk {Risk:.2f})", Name,
                                           {"track_raw": Present, "allowed_track_raw": [Low, High], "stage": Route["Index"] + 1,
                                            "stages": len(Route["Path"]), "stage_start_raw": Route["Start"][Name],
                                            "stage_goal_raw": Point[Name], "contact_risk": round(Risk, 3),
                                            "advisory": True}, Diagnostic=True)
                continue
            if Servo.FeedbackOk:
                Confirmed, Reads = self.RouteExitConfirmed(Servo, Origin, Low, High, Present)
                if not Confirmed:
                    continue
            Reason = f"{Name} left the checked basket route"
            Details = {"feedback_ok": Servo.FeedbackOk, "track_raw": Present, "allowed_track_raw": [Low, High],
                       "stage_start_raw": Route["Start"][Name], "stage_goal_raw": Point[Name], "reads": Reads}
            # A little outside, at a position its re-reads confirm: stopped holding and carried on from there
            # (HoldRouteExit). Anything else coasts every joint, as before.
            if not self.HoldRouteExit(Name, Reason, Reads, Envelope, Details, Starting):
                self.LatchMotionFault(Reason, Joint=Name, Details=Details)
            return

    def RouteGripperOnly(self, Route: dict[str, Any]) -> bool:
        """Whether the route closes the gripper and moves no arm joint (a close in place, the only move whose jaws can squeeze
        an object). Decided at the route's first check and kept (ReanchorSqueezeDrift moves the arm joints' planned places
        with the arm). An opening, or any route that moves an arm joint, is not one."""
        if "GripperOnly" not in Route:
            Origin, Final, Jaws = Route["Origin"], Route["Path"][-1], self.servos[GRIPPER_NAME]
            Closing = (self._circular_raw_distance(Final[GRIPPER_NAME], Jaws.range_min)
                       < self._circular_raw_distance(Origin[GRIPPER_NAME], Jaws.range_min))
            Route["GripperOnly"] = (Final[GRIPPER_NAME] != Origin[GRIPPER_NAME] and Closing
                                    and all(Point[Name] == Origin[Name] for Point in Route["Path"] for Name in self.servos
                                            if Name != GRIPPER_NAME))
        return bool(Route["GripperOnly"])

    def ReanchorSqueezeDrift(self, Route: dict[str, Any]) -> list[str]:
        """On a gripper-only route, every arm joint pushed off its place by the jaws' squeeze, by more than half the
        tracking allowance and at most GRIPPER_SQUEEZE_DRIFT_RAW from where the route started, is re-anchored where it
        reads: the route's planned places and its hold point move there, so the hold no longer pushes it back into the
        object and the monitor checks it from there. A joint pushed farther is left alone: the monitor stops the route
        as before. The joints re-anchored this frame."""
        Anchor = Route.setdefault("SqueezeAnchor", {Name: Route["Origin"][Name] for Name in self.servos if Name != GRIPPER_NAME})
        Near = Collision.Model["JointTrackingAllowanceRaw"] // 2
        Moved = []
        for Name, Servo in self.servos.items():
            if Name == GRIPPER_NAME or not Servo.FeedbackOk or Servo.present_raw is None:
                continue
            Present = int(Servo.present_raw)
            Planned = Route["Path"][-1][Name]
            if self._circular_raw_distance(Present, Planned) <= Near:
                continue
            if self._circular_raw_distance(Present, Anchor[Name]) > GRIPPER_SQUEEZE_DRIFT_RAW:
                continue
            Raw = self._clamp_raw(Servo, Present)
            for Point in Route["Path"]:
                Point[Name] = Raw
            Route["Start"][Name] = Route["Origin"][Name] = Raw
            Servo.target_raw = Raw
            Moved.append(Name)
        if Moved:
            self.RecordBridgeEvent("squeeze_reanchor", f"the jaws' squeeze pushed {', '.join(Moved)}: held where "
                                   f"{'it reads' if len(Moved) == 1 else 'they read'} (within {GRIPPER_SQUEEZE_DRIFT_RAW} steps of the route's start)",
                                   Details={"joints": {Name: {"present_raw": self.servos[Name].present_raw, "anchor_raw": Anchor[Name]} for Name in Moved}},
                                   Diagnostic=True)
        return Moved

    def HoldRouteExit(self, Name: str, Reason: str, Reads: list[int] | None, Envelope: dict[str, tuple[float, float, float]],
                      Details: dict[str, Any], Starting: bool = False) -> bool:
        """Joint Name is confirmed outside its checked route (CheckMotionRoute). True when the arm was stopped holding
        where it is instead of coasted, the route to be planned again from there and carried on where that is possible
        (ResumeRoute); False when this exit must latch and coast as before.

        Held, torque on, when all of this is true:
        - the two re-reads of the joint agree (within StatusReassertAgreeRaw): a position it can be held at. Lost
          feedback, or re-reads that confirm no position, still coast (nothing safe to hold from);
        - every joint reads within ROUTE_EXIT_HOLD_MARGIN_RAW of its checked envelope (the joint's own re-reads too);
        - the route is not a calibration's (the page ends a calibration on the fault; unchanged).
        Why holding is the safer stop there: the arm has to stop either way, and holding is the shortest stop there is
        (each servo brakes at once and keeps its place, at most the margin outside what was checked), while a coast
        removes the brake and lets every joint fall through space nothing checked, as on 2026-11-10 19:25:20 with
        the lift and elbow mid-leg. Motor protection goes on reading the held arm: a joint pressed against something
        still trips its stall or overload protection and coasts.

        Resumed (RouteResume, at most ROUTE_EXIT_RESUMES times a motion) unless the exit came at the route's own start
        (Starting), the gripper still had travel left (its timing on the route is part of the plan), or nothing is left
        to move. The resumed route is a new route to the same joint targets, planned and certified from where the arm
        holds by the planner every move uses, around the scene the route was bound to: nothing drives the arm until
        that passes, so it is never driven outside a checked region. Not resumed, the arm holds and the page sees
        the motion stop (a new motion epoch), as on any Stop and hold."""
        Route, Servo = self.MotionRoute, self.servos[Name]
        if (Route.get("Calibration") or self.CalibrationActive or not Servo.FeedbackOk or not Reads or len(Reads) != 2
                or self._circular_raw_distance(Reads[0], Reads[1]) > StatusReassertAgreeRaw):
            return False
        Excess = {}
        for Each, Joint in self.servos.items():
            Origin, Low, High = Envelope[Each]
            Tracks = [self._slider_track_present(Joint)[0]]
            if Each == Name:
                Tracks += [self._slider_track_near(Joint, Read % RESOLUTION, Origin) for Read in Reads]
            Excess[Each] = max(max(Low - Track, Track - High, 0.0) for Track in Tracks)
        if not all(Joint.FeedbackOk for Joint in self.servos.values()) or max(Excess.values()) > ROUTE_EXIT_HOLD_MARGIN_RAW:
            return False
        Final, Origin, Resumes = Route["Path"][-1], Route["Origin"], Route.get("Resumes", 0)
        Left = {Each: abs(self._slider_track_pos(Joint, Final[Each]) - self._slider_track_present(Joint)[0])
                for Each, Joint in self.servos.items()}
        # The arm joints still short of the route's end, as a new move would name them. A joint the route never moved
        # is brought back only inside its slider limits (outside them it stays where it holds, audit H3).
        Targets = {Each: Final[Each] for Each, Joint in self.servos.items()
                   if Each != GRIPPER_NAME and Left[Each] > self._slider_goal_tolerance_raw(Each)
                   and (Final[Each] != Origin[Each] or self._contains_raw(Joint, Final[Each]))}
        Refusal = ("it left the route as the route started" if Starting else
                   f"it has left its checked route {Resumes + 1} times on this motion" if Resumes >= ROUTE_EXIT_RESUMES else
                   "the gripper was still moving on the route" if Final[GRIPPER_NAME] != Origin[GRIPPER_NAME]
                   and Left[GRIPPER_NAME] > self._slider_goal_tolerance_raw(GRIPPER_NAME) else
                   "every joint is within its tolerance of the route's end" if not Targets else None)
        Scene, Outside = self.ActiveScene, max(1, round(Excess[Name]))
        Details = {**Details, "outside_raw": {Each: round(Value) for Each, Value in Excess.items() if Value},
                   "margin_raw": ROUTE_EXIT_HOLD_MARGIN_RAW, "resumes": Resumes, "resume": Refusal or "pending"}
        # The freshest confirmed position is where it holds.
        Servo.present_raw, Servo.HardwareRaw = Reads[-1] % RESOLUTION, Reads[-1]
        self.RecordBridgeEvent("route_exit", Reason, Name, Details, Diagnostic=True)
        self.RecordRouteTiming(Route, Held=Reason)
        Stage, Stages, StartedAt = Route["Index"] + 1, len(Route["Path"]), self.MotionStartedAt
        # Stop and hold every joint where it is (a stop that cannot be confirmed coasts, as on any Stop).
        self.StopMotion(Reason)
        if self.MotionRoute is not None or self.MotionFault or self.ProtectionTrip or not self.torque_enabled:
            return True
        Held = f"{Reason} by {Outside} step{'' if Outside == 1 else 's'}; holding where it is"
        if Refusal:
            self.status = f"Motion stopped: {Held}. Not resumed: {Refusal}"
            self.RouteExitNote = (self.status, time.monotonic(), self.MotionEpoch)
            return True
        Pending = {"Token": object(), "Epoch": self.MotionEpoch, "Generation": PreemptGeneration(), "Targets": Targets,
                   "SceneId": Scene["id"] if Scene else None, "Configuration": Route["Configuration"],
                   "Note": Route.get("Note"), "Contact": Route.get("Contact"), "SpeedCap": Route.get("SpeedCap"), "Resumes": Resumes + 1, "Joint": Name, "Reason": Reason, "Stage": Stage,
                   "Stages": Stages, "HeldAt": time.monotonic(), "StartedAt": StartedAt,
                   "Status": f"Route paused: {Held}, then carrying on (stage {Stage}/{Stages})" + RouteNote(Route)}
        self.RouteResume = Pending
        self.RouteResumeHidden += 1          # the page is not shown this stop while the route is about to carry on
        self.MotionsStarting.add(Pending["Token"])  # no depth-camera open starts before the route does (CameraMustWait)
        self.status = Pending["Status"]
        if self.RouteResumeThreaded:
            threading.Thread(target=self.ResumeRoute, args=(Pending,), daemon=True, name="route-resume").start()
        return True

    def RouteResumePending(self) -> dict[str, Any] | None:
        """The held route waiting to be carried on (RouteResume), while nothing else has started or stopped a motion
        since its hold (the motion epoch); None otherwise."""
        Pending = self.RouteResume
        return Pending if Pending is not None and Pending["Epoch"] == self.MotionEpoch else None

    def RouteResumeEnds(self, Pending: dict[str, Any], Why: str) -> None:
        """Pending was not carried on: the arm goes on holding where it stopped, and the page sees the motion stop.
        Called with the lock. Recorded as a motion abort; a fault or trip latched meanwhile keeps its own status."""
        if self.RouteResume is Pending:
            self.RouteResume = None
        if self.MotionEpoch == Pending["Epoch"]:
            self.RouteResumeHidden -= 1  # nothing else stopped or started a motion since the hold: show that stop
        if self.MotionFault or self.ProtectionTrip:
            return
        Text = f"Motion stopped: {Pending['Reason']}; holding where it is. Not resumed: {Why}"
        self.RecordBridgeEvent("motion_abort", Text, Pending["Joint"],
                               {"resumes": Pending["Resumes"] - 1, "targets_raw": Pending["Targets"], "scene_id": Pending["SceneId"]})
        if self.MotionRoute is None:
            self.status = Text
            self.RouteExitNote = (Text, time.monotonic(), self.MotionEpoch)

    def AwaitRouteHold(self, Pending: dict[str, Any], Hold: float) -> None:
        """Off the motor lock: wait Hold seconds, then until the arm is at rest: over ROUTE_EXIT_STILL_S every arm joint
        within ROUTE_EXIT_STILL_RAW, the gripper within its goal tolerance (it may creep while it squeezes a grasp, as
        MovedDuringPlanning allows). Raises ValueError when the arm is still moving ROUTE_EXIT_SETTLE_S later. Returns
        at once when the resume was dropped (ResumeRoute sees that under the lock)."""
        time.sleep(Hold)
        Deadline = time.monotonic() + ROUTE_EXIT_SETTLE_S
        while self.RouteResumePending() is Pending:
            Before = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
            time.sleep(ROUTE_EXIT_STILL_S)
            if all(self._circular_raw_distance(Before[Name], Servo.present_raw)
                   <= (GRIPPER_GOAL_TOLERANCE_RAW if Name == GRIPPER_NAME else ROUTE_EXIT_STILL_RAW)
                   for Name, Servo in self.servos.items()):
                return
            if time.monotonic() > Deadline:
                raise ValueError(f"the arm did not come to rest within {Hold + ROUTE_EXIT_SETTLE_S:.1f} s of stopping")

    def ResumeRoute(self, Pending: dict[str, Any], Settle: bool = True) -> tuple[bool, str]:
        """Carry on a route held after a joint left it (HoldRouteExit): wait out the hold (Settle; tests step their own
        frames), then plan a route from where the arm holds to the joints' targets and start it, exactly as a new move
        to those targets would be (SendJointMotion): fresh feedback and status first, the planner's certificate from the
        measured pose (a start without the full allowance is left by a relieved escape stage or refused), around the
        scene the route was bound to while that is current and leaves a route (else against the certain geometry
        alone, as any move), the arm unmoved while it planned. Runs on its own thread; planning never holds the motor lock.

        Dropped without a word when anything else stopped or started a motion meanwhile (the motion epoch moved: Stop,
        Hold, Coast, a fault, a calibration). A move, Home or a settings change sent meanwhile waits, as it does while
        a route runs. When it cannot be carried on, the arm keeps holding and the page sees the motion stop
        (RouteResumeEnds). Only a write that fails as the route starts coasts, as for any move.
        (True, status) when the route was started, else (False, why)."""
        Mine = lambda: self.RouteResume is Pending and self.MotionEpoch == Pending["Epoch"]
        Preempted = lambda: PreemptGeneration() != Pending["Generation"]
        Dropped = (False, "Route resume dropped: another motion or a stop came first")
        try:
            # Planned at most twice: an arm that moved while the first route planned (still settling into its hold)
            # is waited for once more and planned from where it then rests.
            for Last in (False, True):
                if Settle:
                    self.AwaitRouteHold(Pending, 0.0 if Last else ROUTE_EXIT_HOLD_S)
                self.WaitForCameraOpen()
                with self.lock:
                    if not Mine():
                        return Dropped
                    if Preempted():
                        raise ValueError("Stop, Hold or Coast was pressed")
                    self.MotionPreflight()
                    if not Mine():
                        return Dropped
                    if self.CalibrationActive or self.MotionRoute or any(S.command_raw is not None for S in self.servos.values()):
                        raise ValueError("another motion is under way")
                    Bus, Configuration = self.bus, self.ConfigurationKey()
                    if Configuration != Pending["Configuration"]:
                        raise ValueError("the arm's configuration changed")
                    Snapshot = self.PlanningSnapshot()
                    Start = {Name: S.present_raw for Name, S in self.servos.items()}
                # Off the motor lock, as for any move: binding copies the measured scene, planning takes its time.
                # The camera's measured obstacles are estimates, here as for any move (SendJointMotion): a scene that
                # changed or expired while the arm held, or that leaves no route around its obstacles, is planned
                # without, against the certain geometry alone (the robot's body, the basket, the floor). SceneFallback: why.
                SceneFallback = None
                try:
                    Snapshot.BindScene(Pending["SceneId"], bool(Pending["SceneId"]), None)
                    Path = Snapshot.PlanMotionRoute(Pending["Targets"])
                except ValueError as Error:
                    if not Pending["SceneId"] or (getattr(Snapshot, "ActiveScene", None) and not SceneHasObstacles(Snapshot)):
                        raise
                    SceneFallback = str(Error)
                    Snapshot.BindScene(None)
                    Path = Snapshot.PlanMotionRoute(Pending["Targets"])
                FullAllowance = Snapshot.StartHasAllowance()
                Clash = Snapshot.PeerRouteClash(Path, Start)  # beside the other arm's route (both arms at once)
                if Clash:
                    raise ValueError(Clash)
                self.WaitForCameraOpen()
                with self.lock, self.MotionStartGate():
                    if not Mine():
                        return Dropped
                    if Bus is not self.bus or Configuration != self.ConfigurationKey():
                        raise ValueError("the arm's connection or configuration changed")
                    if Preempted():
                        raise ValueError("Stop, Hold or Coast was pressed")
                    self.MotionPreflight()
                    if not Mine():
                        return Dropped
                    if self.MovedDuringPlanning(Start, FullAllowance):
                        if not Last:
                            continue
                        raise ValueError("the arm moved while the route was planned again")
                    Refusal = self.PeerPlanRefusal(Snapshot, Path)
                    if Refusal:
                        raise ValueError(Refusal)
                    Refusal = self.SceneDispatchRefusal(Snapshot, Start, Path)
                    if Refusal:  # no collision: the route runs without the scene (as any move)
                        SceneFallback = SceneFallback or Refusal
                        Snapshot.ActiveScene = None
                    Planned = time.monotonic() - Pending["HeldAt"]
                    try:
                        self.AdoptScene(Snapshot)
                        self.StartMotionRoute(Path, PlannedStart=Start, PlanSeconds=Planned, Note=Pending["Note"],
                                              Contact=Pending.get("Contact"), SpeedCap=Pending.get("SpeedCap"))
                    except RouteHeld as Held:
                        self.RouteResumeEnds(Pending, f"it stopped again as it started ({Held})")
                        return False, self.status
                    except Exception as Exc:
                        self.RouteResume = None
                        self.StopMotion(f"Resumed route stopped: {Exc}", Latch=True)
                        return False, self.status
                    # One motion to the page: neither the hold's stop nor this start shows as a new motion epoch, and
                    # the time it may take covers what the motion has already taken.
                    self.RouteResume = None
                    self.RouteResumeHidden += 1
                    self.MotionRoute["Resumes"] = Pending["Resumes"]
                    self.MotionTimeoutMs += math.ceil((time.monotonic() - Pending["StartedAt"]) * 1000)
                    self.RecordBridgeEvent("route_resume", f"Route carried on after {Pending['Reason']}", Pending["Joint"],
                                           {"resumes": Pending["Resumes"], "held_s": round(Planned, 3),
                                            "targets_raw": Pending["Targets"], "start_raw": Start, "stages": len(Path),
                                            "scene_id": Pending["SceneId"], "scene_fallback": SceneFallback}, Diagnostic=True)
                    if SceneFallback:
                        self.status = (f"{self.status} Routed without the camera's measured obstacles (checked against the robot's"
                                       f" body, the basket and the floor only): {SceneFallback}")
                        self.RecordBridgeEvent("scene_fallback", SceneFallback, Diagnostic=True)
                    return True, self.status
            raise ValueError("the arm moved while the route was planned again")
        except Exception as Exc:
            with self.lock:
                if Mine():
                    self.RouteResumeEnds(Pending, str(Exc))
                    return False, self.status
            return False, f"Route resume dropped: {Exc}"
        finally:
            with self.lock:
                if self.RouteResume is Pending:  # never left pending, whatever went wrong above
                    self.RouteResume = None
                    if self.MotionEpoch == Pending["Epoch"]:
                        self.RouteResumeHidden -= 1
            self.MotionsStarting.discard(Pending["Token"])

    def RouteExitConfirmed(self, Servo: ServoRuntime, Origin: float, Low: float, High: float,
                           Track: float) -> tuple[bool, list[int]]:
        """A routed joint read outside its checked envelope (Low..High track steps): its Present_Position read again on its
        own, twice, as HoldDriftConfirmed does. (False, reads) when a re-read lies inside: a protection_glitch, and that
        re-read is kept as its position (present_raw, HardwareRaw), so the route, or the hold that follows in the same
        frame, works from a confirmed position rather than the garbled one. Else (True, reads): latch, whether the two
        re-reads agree outside it (it really left the route) or not (no answer, or reads that agree with neither each
        other nor the route: no position confirms, so there is nothing safe to route or hold from).
        Review round 6 finding 2: one garbled position read (28 on a pan at 3479, or 2090) mid-Home latched "left the
        checked basket route" and coasted every joint, also in the corrupt burst's frame that round 5 holds."""
        Reads = []
        for _ in range(2):
            try:
                Reads.append(int(self.bus.read("Present_Position", Servo.name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
        Inside = [Each for Each in Reads if Low <= self._slider_track_near(Servo, Each % RESOLUTION, Origin) <= High]
        if not Inside:
            return True, Reads
        Read = Servo.present_raw
        Servo.present_raw, Servo.HardwareRaw = Inside[-1] % RESOLUTION, Inside[-1]
        self.NoteProtectionGlitch(Servo.name, "Present_Position", Read,
                                  f"read off its checked route (track {Track:.0f}, allowed {Low:.0f} to {High:.0f}), "
                                  f"re-read {Reads}: not confirmed, the route goes on from {Servo.present_raw}",
                                  {"read_raw": Read, "reads": Reads, "allowed_track_raw": [Low, High]})
        return False, Reads

    def RouteStageSettles(self) -> bool:
        """The current waypoint is the route end, where the arm settles instead of passing."""
        Route = self.MotionRoute
        return Route["Index"] >= len(Route["Path"]) - 1

    @staticmethod
    def RouteTightToleranceRaw() -> int:
        """How close every joint must be to a tight waypoint before the next stage starts.

        The next stage has only the allowance there, and the last joint to arrive
        is usually still this far short of the waypoint when the stage switches, so
        this keeps half the allowance in hand. Logged hardware runs at 12 steps
        came within 4 steps of the monitor bound.
        """
        return Collision.Model["JointTrackingAllowanceRaw"] // 2

    def RouteWaypointPassed(self) -> bool:
        """Every joint is close enough to the current waypoint for the next stage to start without stopping.

        At a waypoint the arm flies past, a joint may be within the fly-by
        tolerance or already beyond it on its leg. Either way it lies inside the
        next stage's checked region, which extends the waypoint reach around this
        waypoint for every joint that moved into it (plus the tracking allowance).
        A joint that does not move on this leg stays displaced, or not, on the next
        leg, so it is inside that region wherever the route monitor allows it to be.
        At a tight (or arrive) waypoint the next stage has only the allowance, so
        every joint, moving or not, must be within the tight tolerance.
        """
        Route = self.MotionRoute
        Point = Route["Path"][Route["Index"]]
        Tight = self.RouteWaypointArrives(Route["Index"])
        for Name, Servo in self.servos.items():
            Target = self._slider_track_pos(Servo, Point[Name])
            Error = Target - self._slider_track_present(Servo)[0]
            Travel = Target - self._slider_track_pos(Servo, Route["Start"][Name])
            if Tight:
                # Past the waypoint and carrying on the same way: the next stage's
                # box lies ahead of it, so it need not come back.
                if abs(Error) > self.RouteTightToleranceRaw() and not (Error * Travel < 0 and self.RouteJointContinues(Name)):
                    return False
            elif abs(Error) > ROUTE_FLY_BY_TOLERANCE_RAW and Error * Travel > 0:
                return False
        return True

    def RouteJointContinues(self, Name) -> bool:
        """Whether a joint keeps moving the same way from the current waypoint into the next stage."""
        Route = self.MotionRoute
        Path, Index, Servo = Route["Path"], Route["Index"], self.servos[Name]
        if Index + 1 >= len(Path):
            return False
        Here = self._slider_track_pos(Servo, Path[Index][Name])
        return (self._slider_track_pos(Servo, Path[Index + 1][Name]) - Here) * (Here - self._slider_track_pos(Servo, Route["Start"][Name])) > 0

    @staticmethod
    def RouteBrakingSpeed(Room: float, Overshoot: float = ROUTE_BRAKE_OVERSHOOT, Latency: float | None = None,
                          Braking: float | None = None) -> float:
        """Highest speed (encoder steps/s) from which a joint can still stop within Room steps.

        Conservative for these servos under load: 0.18 s from feedback to a
        changed command taking effect, 1000 steps/s^2 of braking, and 20% speed
        overshoot by default (see ROUTE_BRAKE_LATENCY_S). Stream flight passes its own (MotionTuning).
        """
        if Room <= 0:
            return 0.0
        Latency = ROUTE_BRAKE_LATENCY_S if Latency is None else Latency
        Braking = ROUTE_BRAKE_ACCELERATION if Braking is None else Braking
        return Braking * (math.sqrt(Latency * Latency + 2 * Room / Braking) - Latency) / Overshoot

    def RouteStopRoom(self, Index, Name) -> tuple[float, float]:
        """Checked room (encoder steps) beyond route waypoint Index for joint Name if it has to stop there, and the
        speed overshoot its approach assumes: the route end and tight waypoints have only the tracking allowance,
        others the reach that waypoint's stage was certified with for that joint (an arrive waypoint's included)."""
        Route = self.MotionRoute
        Allowance = Collision.Model["JointTrackingAllowanceRaw"] - ROUTE_BRAKE_GUARD_RAW
        if Index >= len(Route["Path"]) - 1:
            return Allowance, ROUTE_BRAKE_OVERSHOOT
        if Index in Route["Tight"]:
            return Allowance, ROUTE_TIGHT_BRAKE_OVERSHOOT
        Reach = Route.get("Reach", {}).get(Index, {}).get(Name, Collision.WaypointReachRaw)
        # A reduced reach is approached as a tight waypoint is: it has little room for a lurch.
        return Reach + Allowance, ROUTE_TIGHT_BRAKE_OVERSHOOT if Reach < Collision.WaypointReachRaw else ROUTE_BRAKE_OVERSHOOT

    def RouteRunEnd(self) -> int:
        """The last waypoint of the straight run the current stage is on: the legs after it that keep its direction, up
        to and including the first waypoint the arm cannot fly past (tight, arrive or the route end). The current index
        when the route bends there or this waypoint is itself not flown past."""
        Route = self.MotionRoute
        Path, Index, End = Route["Path"], Route["Index"], Route["Index"]
        Track = {Name: (lambda Raw, Servo=Servo: self._slider_track_pos(Servo, Raw)) for Name, Servo in self.servos.items()}
        Leg = {Name: Track[Name](Path[Index][Name]) - Track[Name](Route["Start"][Name]) for Name in Track}
        Longest = max(abs(Steps) for Steps in Leg.values())
        if not Longest:
            return Index
        for Next in range(Index + 1, len(Path)):
            if self.RouteWaypointArrives(End):
                break
            Step = {Name: Track[Name](Path[Next][Name]) - Track[Name](Path[End][Name]) for Name in Track}
            Scale = max(abs(Steps) for Steps in Step.values()) / Longest
            if not Scale or any(abs(Step[Name] - Leg[Name] * Scale) > ROUTE_RUN_STRAIGHT_RAW for Name in Track):
                break
            End = Next
        return End

    def RouteSpeeds(self) -> dict[str, int]:
        """Signed track speeds for the active route leg, timed so every moving joint arrives together.

        Each joint may go no faster than its ceiling at the throttle, nor faster
        than it could still stop inside its checked region: beyond the current
        waypoint (its reach plus the allowance, only the allowance at a tight
        waypoint or the route end), and beyond the waypoint where it must stop
        at the latest (its own direction reverses, or the route ends), where it
        also ramps down over ROUTE_SLOW_ZONE_RAW. The joint with the longest time
        to go at those limits runs at its limit and the others are slowed to
        match, so they arrive together instead of each braking on its own and
        waiting at the waypoint for the slowest. Joints cruise past waypoints.

        Real servos still drift apart, so a joint that gets ahead of the slowest
        joint's progress is eased off (a leash); a joint still finishing the last
        waypoint counts as at the start of this stage, not behind it. A joint
        that carries on the same way after this waypoint keeps pace with the
        others through the fly-by tolerance instead of stopping in it; once past
        the waypoint (or inside the tolerance and about to turn) it waits for the
        others (absent from the result). At a tight or arrive waypoint every
        joint waits within the tight tolerance, or past it if it carries on.

        On a straight run (RouteRunEnd) a joint carrying on is timed to the end of the run, not to this waypoint, and
        keeps going past the waypoint: its speed stays what it could stop from at the fly-by tolerance, and falls as it
        uses up its reach beyond the waypoint, reaching zero at the edge of its checked room.
        """
        Route = self.MotionRoute
        Path, Index = Route["Path"], Route["Index"]
        Settle = self.RouteStageSettles()
        Tight = self.RouteWaypointArrives(Index)
        Percent = self.ActiveMotionSpeedPercent() / 100
        Ceilings = self.MotionSpeedCeilings(Percent * 100)
        RunEnd = self.RouteRunEnd() if not Settle and not Tight else Index
        Errors, Limits, Floors, Spans, Progress, Paces, Escapes = {}, {}, {}, {}, {}, {}, {}
        Flight = Route.get("Flight", "velocity")
        Tuning = Route.get("StreamTuning") or self.MotionTuning
        Allowance = Collision.Model["JointTrackingAllowanceRaw"] - ROUTE_BRAKE_GUARD_RAW
        for Name, Servo in self.servos.items():
            Target = self._slider_track_pos(Servo, Path[Index][Name])
            Origin = self._slider_track_pos(Servo, Route["Start"][Name])
            Present = self._slider_track_present(Servo)[0]
            Error, Spans[Name] = Target - Present, Target - Origin
            if abs(Spans[Name]) >= ROUTE_LEASH_MINIMUM_SPAN_RAW:
                Progress[Name] = max(0.0, (Present - Origin) / Spans[Name])
            # Stream flight (RouteFlights): the servo's own position profile brakes it onto its goal and breaks it out
            # of stiction, so it needs no floor speed, slow zone, end ease or breakaway, and its speed bound is the
            # stream's own braking toward its goal (the waypoint reach, none at a stop) rather than the host's.
            Stream = Flight == "stream" and self.JointStreams(Name)
            Floor = 0.0 if Stream else SLIDER_VELOCITY_MIN_SPEED * Percent
            Carrying = RunEnd > Index and Spans[Name] != 0 and self.RouteJointContinues(Name)
            if Carrying:
                Floor = 0.0
            elif Settle:
                if abs(Error) <= self._slider_goal_tolerance_raw(Name):
                    continue
                if (Stream and abs(Error) <= Tuning["settle_band_raw"]
                        and self.StreamAtRest(Servo) >= Tuning["settle_still_s"]):
                    continue
            elif Tight:
                if abs(Error) <= self.RouteTightToleranceRaw() or (Error * Spans[Name] < 0 and self.RouteJointContinues(Name)):
                    continue
            elif Error * Spans[Name] < 0:
                continue
            elif abs(Error) <= ROUTE_FLY_BY_TOLERANCE_RAW:
                if not self.RouteJointContinues(Name):
                    continue
                Floor = 0.0
            # Where this joint must stop at the latest: its next reversal, or the route end. Way: the way it is going, which
            # a joint carrying on past its waypoint keeps though its error now points back. Ahead: how far short it is.
            Way = Spans[Name] if Carrying else Error
            Ahead = Error if Way > 0 else -Error
            if Carrying and Ahead <= 0 and abs(Spans[Name]) < ROUTE_LEASH_MINIMUM_SPAN_RAW:
                # A leg too short for the leash to see waits at its waypoint: on the arm (2026-11-03) a pan or wrist with
                # legs of 11-15 steps, commanded 14-20 steps/s, lurched at 40-120 and ran off the checked route.
                continue
            Remaining, Stop = Ahead, Index
            if not Settle:
                for Next in range(Index + 1, len(Path)):
                    Step = self._slider_track_pos(Servo, Path[Next][Name]) - self._slider_track_pos(Servo, Path[Next - 1][Name])
                    if Step * Way <= 0:
                        break
                    Remaining, Stop = Remaining + abs(Step), Next
            Room, Overshoot = self.RouteStopRoom(Index, Name)
            StopRoom, StopOvershoot = self.RouteStopRoom(Stop, Name)
            if Stream:
                # Its goal stops at the reach (RouteStreamGoal): the allowance is left for its hold's overshoot.
                Room, Overshoot = max(0.0, Room - Allowance), Tuning["overshoot"]
                StopRoom, StopOvershoot = max(0.0, StopRoom - Allowance), Tuning["overshoot"]
            Errors[Name], Floors[Name] = Way, Floor
            Ramp = (math.inf if Stream
                    else max(SLIDER_VELOCITY_MIN_SPEED * Percent, Ceilings[Name] * Remaining / ROUTE_SLOW_ZONE_RAW))
            # The bounds that are not braking (the throttle's ceiling and the route end's ease; the slow zone's ramp only
            # shapes the approach), and the rooms, each with the overshoot it assumes, it must be able to stop in.
            Bounds = [Ceilings[Name]]
            Rooms = [(Remaining + StopRoom, StopOvershoot)]
            if Stop >= len(Path) - 1 and not Stream:
                Bounds.append(max(SLIDER_VELOCITY_MIN_SPEED * Percent, Remaining * ROUTE_END_EASE_PER_S))
            Brake = ((lambda Steps, Over: self.RouteBrakingSpeed(Steps, Over, Tuning["latency_s"], Tuning["braking"]))
                     if Stream else self.RouteBrakingSpeed)
            if Carrying:
                # Each waypoint of the run bounds it by its distance to that waypoint's room: the current one's stops
                # growing ROUTE_RUN_AHEAD_RAW short of it (none since 2026-11-10), one further on by the run's legs to it
                # beyond that (Ahead is negative past the current one: the distance left, exactly). A waypoint with more
                # room (a full reach) is flown faster though one further on has less; the lowest room on the run used to
                # set the pace of every stage.
                Run = abs(self._slider_track_pos(Servo, Path[RunEnd][Name]) - Target) + Ahead
                Rooms.append((min(Ahead, ROUTE_RUN_AHEAD_RAW) + Room, Overshoot))
                Along = min(Ahead, ROUTE_RUN_AHEAD_RAW)
                for Next in range(Index + 1, RunEnd):
                    Along += abs(self._slider_track_pos(Servo, Path[Next][Name]) - self._slider_track_pos(Servo, Path[Next - 1][Name]))
                    NextRoom, NextOvershoot = self.RouteStopRoom(Next, Name)
                    if Stream:
                        NextRoom, NextOvershoot = max(0.0, NextRoom - Allowance), Tuning["overshoot"]
                    Rooms.append((Along + NextRoom, NextOvershoot))
                EndRoom, EndOvershoot = self.RouteStopRoom(RunEnd, Name)
                if Stream:
                    EndRoom, EndOvershoot = max(0.0, EndRoom - Allowance), Tuning["overshoot"]
                Rooms.append((Run + EndRoom, EndOvershoot))
                Paces[Name] = max(0.0, Run)
            else:
                Rooms.append((abs(Error) + Room, Overshoot))
                Paces[Name] = abs(Error)
            Limits[Name] = max(1e-6, min([Ramp] + Bounds + [Brake(Steps, Over) for Steps, Over in Rooms]))
            # A joint breaking out of stiction may lurch to twice its command: a breakaway stays within the same rooms
            # at that overshoot, and within the ceiling and the end's ease (RouteBreakaway).
            Escapes[Name] = min(Bounds + [Brake(Steps, max(Over, ROUTE_TIGHT_BRAKE_OVERSHOOT)) for Steps, Over in Rooms])
            if Carrying and Limits[Name] < 1:
                # Out of room past its waypoint: it waits there. Timing the others to it stopped every joint until the
                # stall protection tripped (2026-11-03).
                del Errors[Name], Limits[Name], Paces[Name]
        Longest = max((Pace / Limits[Name] for Name, Pace in Paces.items()), default=0.0)
        # Joints already at or past the waypoint count as arrived; only joints
        # still travelling can hold the others back.
        Laggard = min((Value for Name, Value in Progress.items() if Name in Errors), default=1.0)
        Speeds = {}
        for Name, Error in Errors.items():
            Speed = min(Limits[Name], max(Floors[Name], Paces[Name] / Longest if Longest > 0 else 0.0))
            if Name in Progress and not Settle:
                Lead = (Progress[Name] - Laggard) * abs(Spans[Name])
                Ease = max(Collision.WaypointReachRaw - ROUTE_LEASH_SLACK_RAW, Speed * ROUTE_LEASH_EASE_S)
                Speed *= min(1.0, max(0.0, 1 - (Lead - ROUTE_LEASH_SLACK_RAW) / Ease))
            if Settle:
                Speed = max(1.0, Speed)
            Cap = Limits[Name]
            if self.servos[Name].homing:
                # Only a joint this route drives: one stopped at the route end and pulled back is a hold correction's
                # (RouteSettleBreakaway). Only a joint with the floor speed: not one carrying on through its waypoint.
                Floored = Floors[Name] > 0
                Raised = self.RouteBreakaway(self.servos[Name], abs(Error), Speed if Floored else 0.0, Escapes[Name], "route")
                if Floored and Raised > Speed:
                    Speed, Cap = Raised, Escapes[Name]
            if Speed >= 1:
                Speeds[Name] = (1 if Error > 0 else -1) * max(1, min(round(Speed), math.floor(Cap)))
        return Speeds

    def RouteBreakaway(self, Servo: ServoRuntime, Remaining: float, Speed: float, Bound: float, Kind: str) -> float:
        """The speed (steps/s, unsigned) for a routed joint commanded Speed toward a target Remaining steps away, raised
        when it is stuck in stiction (ROUTE_BREAKAWAY_S): from Speed by ROUTE_BREAKAWAY_RAMP_PER_S2 each second it has
        been stuck past its delay, never past Bound, the speed it can still stop from inside its checked room if it
        lurches free at twice its command (RouteSpeeds, RouteSettleBreakaway). Speed itself while it moves, and for a
        command outside the low speeds that stick (1 to ROUTE_BREAKAWAY_BELOW steps/s), the gripper, or without a route,
        which also ends the joint's record. Kind: which of the two commands it ("route" or "hold"). Called with the lock.

        Stuck: since its record began its error has not fallen ROUTE_BREAKAWAY_PROGRESS_RAW below the worst error seen
        since (a joint pushed further back has not progressed, but moving forward again from there is progress). The
        record is per route, stage, target and Kind, so a new stage or a stop and a new hold correction start afresh."""
        Route = self.MotionRoute
        if Route is None or Servo.name == GRIPPER_NAME or not 1 <= Speed <= ROUTE_BREAKAWAY_BELOW:
            Servo.Breakaway = None
            return Speed
        Now, Key, Record = time.monotonic(), (Route["Epoch"], Route["Index"], Servo.target_raw, Kind), Servo.Breakaway
        if Record is None or Record[0] != Key or Remaining <= Record[1] - ROUTE_BREAKAWAY_PROGRESS_RAW:
            Servo.Breakaway = (Key, Remaining, Now)
            return Speed
        if Remaining > Record[1]:
            Servo.Breakaway = (Key, Remaining, Record[2])
        Stuck = Now - Record[2] - max(ROUTE_BREAKAWAY_S, 2 * ROUTE_BREAKAWAY_PROGRESS_RAW / Speed)
        if Stuck <= 0:
            return Speed
        return max(Speed, min(Bound, Speed + ROUTE_BREAKAWAY_RAMP_PER_S2 * Stuck))

    def RouteSettleBreakaway(self, Servo: ServoRuntime, TrackSpeed: int) -> int:
        """A hold correction's signed track speed (TrackSpeed, _slider_velocity_speed) at the route end, raised by
        RouteBreakaway when the joint is stuck: 2026-11-08 the lift, stopped within the tolerance, sprang back 14 raw
        and sat for 1.5-1.9 s at the 24 steps/s floor. Bound as RouteSpeeds bounds a joint breaking away there: its
        ceiling, the end's ease, and stopping inside the route end's room (RouteStopRoom: the allowance less the guard,
        12 raw past the target, the side a correction overshoots to either way) at twice its command."""
        Route = self.MotionRoute
        Remaining = abs(self._slider_track_error(Servo))
        Percent = self.ActiveMotionSpeedPercent() / 100
        Ceiling = self.MotionSpeedCeilings(Percent * 100)[Servo.name]
        Room, Overshoot = self.RouteStopRoom(len(Route["Path"]) - 1, Servo.name)
        Bound = min(Ceiling, max(SLIDER_VELOCITY_MIN_SPEED * Percent, Remaining * ROUTE_END_EASE_PER_S),
                    self.RouteBrakingSpeed(Remaining + Room, max(Overshoot, ROUTE_TIGHT_BRAKE_OVERSHOOT)))
        Speed = self.RouteBreakaway(Servo, Remaining, abs(TrackSpeed), Bound, "hold")
        if Speed <= abs(TrackSpeed):
            return TrackSpeed
        return (1 if TrackSpeed > 0 else -1) * max(abs(TrackSpeed), min(round(Speed), math.floor(Bound)))

    def AdvanceMotionRoute(self):
        Route = self.MotionRoute
        if Route is None:
            return
        if not self.RouteStageSettles():
            if not self.RouteWaypointPassed():
                return
        elif (any(S.command_raw is not None for S in self.servos.values())
                or not all(self._slider_target_reached(S) or self.HoldSettledInBand(S) for S in self.servos.values())):
            # A joint settled within the band after its hold re-arms (HOLD_SETTLE_REARMS) counts as arrived: waiting for
            # every joint inside the tolerance on one frame took a 17-step route 11 s (2026-11-11).
            return
        Route["Index"] += 1
        if Route["Index"] >= len(Route["Path"]):
            self.RecordRouteTiming(Route)
            if Route.get("Contact") is not None:
                self.EndContactAdvance(Route, None)  # at its target, having met nothing that resists
            self.RouteEndedAsPlanned(Route)
            self.MotionRoute = None
            self.ClearRouteScene()
            self.CalibrationActive = False
            self.MotionDeadline = 0
            for Servo in self.servos.values():
                Servo.homing = False
            self.status = "Basket-safe motion complete" + RouteNote(Route)
            return
        try:
            self.BeginRouteStage()
        except RouteHeld:
            return  # stopped holding where it is; the status says why
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            self.StopMotion(f"Basket route stopped: {Exc}", Latch=True)

    def CheckContactAdvance(self) -> None:
        """The contact advance's watch (ContactStop.py), every control frame of its route, after fresh positions and the
        route monitor and before any command is written: the arm's progress toward the route's end (the stall rule), and
        every ContactStop.LoadEveryFrames frames the Present_Load of each arm joint the route moves (the load rule). On
        contact the route ends here, the arm holding where it is (EndContactAdvance). A load that does not read is no
        contact and no fault: the next reading counts. Called with the lock."""
        Route = self.MotionRoute
        Monitor = None if Route is None else Route.get("Contact")
        if Monitor is None or self.bus is None or self.MotionFault or not self.torque_enabled:
            return
        Now, End = time.monotonic(), Route["Path"][-1]
        Track = {Name: self._slider_track_pos(self.servos[Name], End[Name]) for Name in ContactStop.Joints}
        Verdict = Monitor.Progress(Now, {Name: abs(Track[Name] - self._slider_track_present(self.servos[Name])[0])
                                         for Name in ContactStop.Joints})
        if Verdict is None and Monitor.LoadDue():
            Loads = {}
            for Name in ContactStop.Joints:
                if abs(Track[Name] - self._slider_track_pos(self.servos[Name], Route["Origin"][Name])) < ContactStop.MovingMinRaw:
                    continue
                try:
                    Loads[Name] = int(self.bus.read("Present_Load", Name, normalize=False, num_retry=0))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
            Verdict = Monitor.Load(Now, Loads)
        if Verdict is not None:
            self.EndContactAdvance(Route, Verdict)

    def EndContactAdvance(self, Route, Verdict: dict[str, Any] | None) -> None:
        """A contact advance (ContactStop.py) ended: on contact (Verdict: why), or at its target having met nothing
        (None). Called with the lock.

        On contact the route ends as its plan meant it to: every joint is stopped and held where it is, torque on
        (StopMotion), nothing latched, nothing coasted, the gripper as it was. It is recorded as contact_stop in
        bridge_events.jsonl (a diagnostic record: it never replaces the last fault the page reads) and in the route's
        timing record. Either way the state's contact_advance then says how it ended, until the next motion starts
        (StartMotionRoute): where it was sent, where the tip stopped, how far short, and what the joints' loads did.
        A hold that could not be written coasts as any failed stop does, and leaves no record of an advance."""
        Monitor = Route["Contact"]
        Tip = forward_tip_position(self.arm_geometry, self._current_ik_angles())
        Target = dict(Monitor.Target or self.target_cm)
        Short = math.sqrt(sum((float(Tip[Axis]) - float(Target[Axis])) ** 2 for Axis in ("x", "y", "z")))
        Record = {"contact": Verdict is not None, **(Verdict or {}), "target_cm": Target, "wrist_pitch": Monitor.Pitch,
                  "tip_cm": {Axis: round(float(Tip[Axis]), 2) for Axis in ("x", "y", "z")}, "short_cm": round(Short, 2),
                  "at_s": round(time.time(), 3), **Monitor.Summary()}
        if Verdict is not None:
            Why = (f"{Verdict['joint']} made no progress for {Verdict['stalled_s']:g} s" if Verdict["cause"] == "stall" else
                   f"{Verdict['joint']} load {Verdict['load']} against {Verdict['baseline']} on the way")
            Reason = f"Contact advance stopped on contact ({Why}), {Short:.1f} cm short of its target; holding there"
            self.RecordBridgeEvent("contact_stop", Reason, Verdict["joint"], Record, Diagnostic=True)
            self.RecordRouteTiming(Route, Held=Reason)
            # The route ended as planned: StopMotion holds every joint where it is, and has no route to call aborted.
            self.RouteEndedAsPlanned(Route)
            self.MotionRoute = None
            self.ClearRouteScene()
            Held, _ = self.StopMotion(Reason)
            if not Held:
                return
        self.ContactAdvance = Record

    def _read_positions_locked(self) -> bool:
        """Read every joint's position; True when all six are fresh.

        Missing feedback latches a fault while holding, except when the serial port itself is
        lost: then it returns False with every joint marked stale, and the link supervisor
        (ServiceSerialLink) decides instead of one "Lost joint feedback" per frame.
        """
        if not self.arm_connected or self.bus is None:
            return False
        if self.SerialLinkLost():
            for Servo in self.servos.values():
                Servo.FeedbackOk = False
            return False
        ok_reads = 0
        for name in MOTOR_NAMES:
            self.servos[name].FeedbackOk = False
            try:
                # One immediate retry: a single dropped status packet (seen when a heavy
                # request briefly starves this loop) must not coast the whole arm. A servo
                # that is really gone fails both attempts and still trips protection below.
                raw = int(self.bus.read("Present_Position", name, normalize=False, num_retry=1))
            except Exception:
                if self.SerialLinkLost():
                    for Servo in self.servos.values():
                        Servo.FeedbackOk = False
                    return False
                continue
            servo = self.servos[name]
            # Store the position the motor actually reports. Clamping feedback
            # to the GUI limits made the bridge believe a hand-posed arm was
            # already sitting on the boundary, so Home saw zero error and never
            # moved. Limits belong on targets, not on measurements — the track
            # helpers already cope with an out-of-range present position.
            servo.present_raw = int(raw) % RESOLUTION
            servo.HardwareRaw = int(raw)
            servo.FeedbackOk = True
            ok_reads += 1
        if ok_reads != len(MOTOR_NAMES) and self.torque_enabled and not self.MotionFault:
            Missing = [Name for Name in MOTOR_NAMES if not self.servos[Name].FeedbackOk]
            self.LatchMotionFault("Lost joint feedback: " + ", ".join(Missing), Joint=Missing[0],
                                  Details={"missing": Missing})
        elif ok_reads and not self.MotionFault and self.MotionRoute is None:
            self.status = HOLD_PAUSED_STATUS if self.HoldCorrectionPaused else self.LiveStatus()
        return ok_reads == len(MOTOR_NAMES)

    def _stop_slider_velocity_locked(
        self,
        servo: ServoRuntime,
        *,
        hold_target: bool,
        num_retry: int = 0,
        tolerant: bool = False,
    ) -> None:
        """Hold servo at its target (hold_target) or where it is: stopped, position mode, the goal read back, the profile
        speed restored. Raises when the read-back disagrees or a bus call fails.

        tolerant (StopMotion, for a joint whose replies are reading corrupted: an active streak or a pending restart
        check): a mismatched, garbled or unanswered read-back is read again on its own twice and raises only when both
        re-reads also disagree (HoldDriftConfirmed's rule); a write that fails is written once more and raises only when
        that fails too. Each tolerated one is a protection_glitch. Review round 5: the route hold that round 4 runs in the
        corrupt burst's own frame read the pan back once, one more garbled byte (goal 28) raised "Hold read-back
        mismatch", and Stop coasted every joint mid-Home with no fault. A joint really in another mode still raises."""
        if self.bus is None:
            return
        ParkStarted = time.perf_counter()
        hold_raw = servo.target_raw if hold_target else servo.present_raw
        Hardware = servo.HardwareRaw if servo.HardwareRaw is not None else servo.present_raw
        # Position mode supports multiple turns. Preserve the encoder turn count
        # when holding; modulo feedback is only for the GUI and slider arcs.
        hold_raw = Hardware + ((hold_raw - servo.present_raw + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)
        # Its Goal_Position: the hold point, past it by the gravity feedforward and hold integral (ParkGoalOffset; 0 with
        # both flags off). hold_raw stays its target.
        goal_raw = hold_raw + self.ParkGoalOffset(servo, hold_raw % RESOLUTION, hold_target)

        def Write(Register: str, Value: int) -> None:
            if tolerant:
                self.WriteTolerated(servo, Register, Value, num_retry)
            else:
                self.bus.write(Register, servo.name, Value, normalize=False, num_retry=num_retry)

        if tolerant:
            PreviousVelocity = self.ReadsVelocityTwice(servo)[0]
        else:
            PreviousVelocity = (self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry)
                                == OperatingMode.VELOCITY.value)
        if PreviousVelocity:
            Write("Goal_Speed", 0)
        Write("Goal_Position", goal_raw)
        Write("Goal_Time", 0)
        Write("Operating_Mode", OperatingMode.POSITION.value)
        Write("Goal_Position", goal_raw)
        # Verify the mode and goal before allowing a nonzero velocity command
        # to become a position profile. Zero in position mode is unlimited.
        if tolerant:
            self.ConfirmHoldReadBack(servo, goal_raw, num_retry)
        else:
            Mode = self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry)
            Goal = self.bus.read("Goal_Position", servo.name, normalize=False, num_retry=num_retry)
            if Mode != OperatingMode.POSITION.value or Goal != goal_raw:
                raise RuntimeError(f"{servo.name} Hold read-back mismatch: mode {Mode}, goal {Goal}, expected {goal_raw}")
        ProfileSpeed = max(1, round(NORMAL_GOAL_SPEED * self.ActiveMotionSpeedPercent() / 100))
        Write("Goal_Speed", ProfileSpeed)
        if servo.StreamGoalHw is not None:
            # Back to the hold's profile acceleration after stream flight (MotionTuning "acceleration").
            Write("Acceleration", NORMAL_ACCELERATION)
        servo.StreamGoalHw, servo.StreamSpeed, servo.StreamRest = None, 0, None
        servo.command_raw = None
        servo.command_speed = 0
        servo.homing = False
        servo.GraspHold = False
        # The hold point is where it holds, inside its slider limits or not: clamped, the closed-loop hold drove a
        # hand-posed joint back to its limit, unchecked (2026-10-07 audit H3). Targets are limited where commanded.
        servo.target_raw = hold_raw % RESOLUTION
        servo.last_write_s = time.perf_counter()
        servo.ParkedAt, servo.ParkGoalRaw, servo.ParkGoalSpeed = time.monotonic(), goal_raw, ProfileSpeed
        servo.HoldGoalHw = goal_raw if servo.HoldOffsetTarget is not None else None
        if not tolerant:
            # A joint whose replies read corrupted (tolerant) is left to the frame's status check and its streak.
            self.ReassertParkTorqueOff(servo, goal_raw, ProfileSpeed, ParkStarted)

    def ParkReassertGate(self) -> str | None:
        """Why no torque may be re-asserted right now, or None: torque is meant on, by the bridge's own Hold, with no Coast
        under way, latched fault, pending trip, hand guiding, disconnect or lost link (ReassertCleanTorqueOff's own gate,
        plus Coast's stop just before its torque-off). Called with the lock."""
        if (not self.torque_enabled or self.CoastRequested or self.MotionFault or self.ProtectionTrip is not None
                or self.HandGuide is not None or not self.arm_connected or self.bus is None or self.SerialLinkLost()):
            return "the bridge is not holding the arm"
        return None

    def ReassertParkTorqueOff(self, Servo: ServoRuntime, HoldRaw: int, Speed: int, Started: float) -> None:
        """Right after Servo's park (_stop_slider_velocity_locked, clean-reassert-v3): Torque_Enable read back once. Read
        off with the park drop's signature, it is re-asserted at once instead of a frame later (or a coast on the third):
        - torque is meant on (ParkReassertGate: never during Coast, the emergency stop, hand guiding, a fault or a trip);
        - its status reads exactly "torque off" (ReadServoStatus: Hardware_Error_Status 0, the packet's own error byte no
          unload), its Lock 1 there and on its own re-reads twice (TorqueReassertRefusal: a restart leaves 0), position mode,
          not streaming, under ProtectionTemperatureC and a supply within ServoVoltageRangeDv;
        - its registers (TorqueOffRegisters, one block read) still hold the park's goal and profile speed, Operating_Mode 0,
          Lock 1, status 0; a bus without a block read is judged on the reads above;
        - fewer than TorqueParkReassertLimit park drops re-asserted in TorqueReassertWindowS.
        Then Goal_Position at the hold goal (a gripper's squeeze, as the park wrote it), Torque_Enable 1, read back:
        torque_park_reasserted (diagnostic). Anything else, or torque still off, records torque_park_not_reasserted and
        leaves the joint to the frame's status check, which re-asserts or latches as before. Never raises, except for a
        lost serial link."""
        Name = Servo.name
        if self.ParkReassertGate() is not None:
            return
        try:
            if int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1)):
                return
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            return  # unknown: the frame's status check reads it again
        ReadAt = time.perf_counter()
        Registers = self.TorqueOffRegisters(Name)
        Now = time.monotonic()
        Recent = self.TorqueParkReasserts.setdefault(Name, collections.deque())
        while Recent and Now - Recent[0] > TorqueReassertWindowS:
            Recent.popleft()
        Reading: tuple[int, dict[str, Any]] | None = None
        Why: str | None = None
        try:
            Reading = self.ReadServoStatus(Name)
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            Why = f"its status did not read clean: {Exc}"
        if Why is None:
            Bits, Telemetry = Reading
            if not Bits:
                return  # its torque (and status) read on again: nothing to re-assert
            Why = self.ParkDropRefusal(Servo, Bits, Telemetry, Registers, HoldRaw, Speed)
        if Why is None and len(Recent) >= TorqueParkReassertLimit:
            Why = (f"its torque dropped on its park {len(Recent) + 1} times in {TorqueReassertWindowS:g} s "
                   f"(limit {TorqueParkReassertLimit})")
        On = None
        if Why is None:
            Recent.append(Now)
            try:
                self.bus.write("Goal_Position", Name, HoldRaw, normalize=False, num_retry=1)
                self.bus.write("Torque_Enable", Name, 1, normalize=False, num_retry=1)
                On = int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                Why = f"a re-assert write or its read-back failed: {Exc}"
            else:
                if not On:
                    Why = "its torque still reads off after Goal_Position at its hold goal and Torque_Enable 1"
            if Why is not None:
                Recent.pop()
        Details = {"registers": Registers, "status": None if Reading is None else {"bits": Reading[0], **Reading[1]},
                   "hold_raw": HoldRaw, "goal_speed": Speed, "present_raw": Servo.present_raw, "torque_after": On,
                   "grasp_hold": Servo.GraspHold, "park_drops_in_window": len(Recent), "park_limit": TorqueParkReassertLimit,
                   "window_s": TorqueReassertWindowS, "timed_motion": self.TimedMotionActive(),
                   "read_off_ms_after_park_start": round((ReadAt - Started) * 1000, 1),
                   "reasserted_ms_after_park_start": round((time.perf_counter() - Started) * 1000, 1),
                   "torque_reassert_version": TorqueReassertVersion}
        if Why is not None:
            self.RecordBridgeEvent("torque_park_not_reasserted",
                                   f"{Name} torque read off right after its park, not re-asserted there: {Why}",
                                   Name, dict(Details, why=Why), Diagnostic=True)
            return
        Servo.last_write_s = time.perf_counter()
        Note = (f"torque read off right after its park (status 0, Lock 1, registers retained); re-asserted with "
                f"Goal_Position at its hold goal ({HoldRaw}) and Torque_Enable 1; torque then read on")
        self.ProtectionGlitches.append({"servo": Name, "register": "Torque_Enable", "value": 0, "note": Note,
                                        "torque_after": On, "bits": Reading[0], "goal_raw": HoldRaw, "at_s": time.time()})
        self.RecordBridgeEvent("torque_park_reasserted", f"{Name} {Note}", Name, Details, Diagnostic=True)

    def ParkDropRefusal(self, Servo: ServoRuntime, Bits: int, Telemetry: dict[str, Any], Registers: dict[str, Any],
                        HoldRaw: int, Speed: int) -> str | None:
        """Why a torque-off read right after Servo's park lacks the park drop's signature, or None (ReassertParkTorqueOff):
        status exactly "torque off", Lock 1 (in the reading, on its own re-reads, in the registers), a plausible temperature
        and supply, position mode, not streaming, and the registers still holding the park's goal and speed."""
        if Bits != 1 << 7:
            return f"it reports status bits {Bits & 0x7F}"
        Lock, Celsius, Volts = Telemetry.get("lock"), Telemetry.get("temperature_c"), Telemetry.get("voltage_dv")
        if Lock != 1:
            return f"its Lock reads {Lock}" + (": the servo restarted" if Lock == 0 else "")
        if Celsius is None or Celsius >= ProtectionTemperatureC:
            return f"its temperature reads {Celsius} C (limit {ProtectionTemperatureC} C)"
        if Volts is None or not ServoVoltageRangeDv[0] <= Volts <= ServoVoltageRangeDv[1]:
            return f"its supply reads {Volts} dV, outside {ServoVoltageRangeDv[0]}-{ServoVoltageRangeDv[1]}"
        Why = self.TorqueReassertRefusal(Servo.name, Bits)
        if Why is not None:
            return Why
        if "error" in Registers:
            return f"its registers did not read ({Registers['error']})"
        Decoded = Registers.get("decoded")
        if Decoded is not None:
            Wrong = {Register: Decoded.get(Register) for Register, Expected in
                     (("Hardware_Error_Status", 0), ("Lock", 1), ("Operating_Mode", OperatingMode.POSITION.value),
                      ("Goal_Speed", Speed)) if Decoded.get(Register) != Expected}
            Goal = Decoded.get("Goal_Position")
            if Goal is None or self._circular_raw_distance(Goal, HoldRaw) > StatusReassertAgreeRaw:
                Wrong["Goal_Position"] = Goal
            if Wrong:
                return f"its registers do not hold the park's ({Wrong}; the park wrote goal {HoldRaw}, speed {Speed})"
        return None

    def ParkDropSignature(self, Servo: ServoRuntime, Bits: int, Telemetry: list[dict[str, Any]],
                          Registers: dict[str, Any], Now: float) -> bool:
        """Whether a clean torque-off the frame's status check confirmed (ReassertCleanTorqueOff) is a park drop: within
        TorqueParkSignatureS of Servo's park, status exactly "torque off", Lock 1, a plausible temperature and supply in
        both readings, and its registers (a block read is needed: none, no signature) still holding that park's goal and
        speed with Operating_Mode 0, Lock 1 and status 0. Such a drop counts toward TorqueParkReassertLimit instead of
        TorqueReassertLimit; every other check of the re-assert is the same."""
        if Servo.ParkedAt is None or not 0 <= Now - Servo.ParkedAt <= TorqueParkSignatureS or Bits != 1 << 7:
            return False
        for Each in Telemetry:
            Celsius, Volts = Each.get("temperature_c"), Each.get("voltage_dv")
            if (Each.get("lock") != 1 or Celsius is None or Celsius >= ProtectionTemperatureC or Volts is None
                    or not ServoVoltageRangeDv[0] <= Volts <= ServoVoltageRangeDv[1]):
                return False
        Decoded = Registers.get("decoded")
        if Decoded is None or Servo.ParkGoalRaw is None:
            return False
        Goal = Decoded.get("Goal_Position")
        return (Decoded.get("Hardware_Error_Status") == 0 and Decoded.get("Lock") == 1
                and Decoded.get("Operating_Mode") == OperatingMode.POSITION.value
                and Decoded.get("Goal_Speed") == Servo.ParkGoalSpeed and Goal is not None
                and self._circular_raw_distance(Goal, Servo.ParkGoalRaw) <= StatusReassertAgreeRaw)

    def _send_slider_velocity_locked(
        self,
        servo: ServoRuntime,
        *,
        set_mode: bool = False,
        num_retry: int = 0,
        route_speeds: dict[str, int] | None = None,
    ) -> int:
        if self.bus is None:
            return servo.target_raw
        if self.RouteStreams(servo):
            return self._send_stream_locked(servo, set_mode=set_mode, num_retry=num_retry, route_speeds=route_speeds)
        if servo.StreamGoalHw is not None:
            # Streamed until now, in position mode with a goal ahead: velocity flight starts with the mode switch, never
            # with a Goal_Speed that position mode would take as its profile speed toward that goal.
            set_mode = True
        SpeedPercent = self.ActiveMotionSpeedPercent()
        Routed = self.MotionRoute is not None and servo.homing
        # Once a joint has settled, its drift corrections keep the old Hold response.
        track_speed = ((self.RouteSpeeds() if route_speeds is None else route_speeds).get(servo.name, 0) if Routed
                       else self._slider_velocity_speed(servo, SpeedPercent, 1))
        if not Routed and self.MotionRoute is not None and self.RouteStageSettles():
            # A joint that settled at the route end and was pulled back off it: its hold correction breaks away too.
            track_speed = self.RouteSettleBreakaway(servo, track_speed)
        if track_speed == 0:
            if Routed and set_mode and not self.RouteStageSettles():
                # Already close enough to an intermediate waypoint while parked:
                # keep the position hold rather than switching modes for nothing.
                servo.command_raw = None
                return servo.target_raw
            if Routed and not set_mode and not self.RouteStageSettles():
                # Wait at an intermediate waypoint in velocity mode, where zero
                # means stop. Parking in position mode would jerk the arm every waypoint.
                if servo.command_speed != 0:
                    self.bus.write("Goal_Speed", servo.name, 0, normalize=False, num_retry=num_retry)
                    servo.command_speed = 0
                servo.last_write_s = time.perf_counter()
                return servo.command_raw if servo.command_raw is not None else servo.target_raw
            self._stop_slider_velocity_locked(servo, hold_target=True, num_retry=num_retry)
            return servo.target_raw

        motor_speed = self._motor_velocity_speed(servo, track_speed)
        previous_speed = servo.command_speed
        same_direction = previous_speed == 0 or (previous_speed > 0) == (motor_speed > 0)
        speed_changed = (servo.AppliedSpeedPercent != SpeedPercent
                         or abs(motor_speed - previous_speed) >= max(1, round(SLIDER_VELOCITY_SPEED_DEADBAND * SpeedPercent / 100)))
        if not set_mode and same_direction and not speed_changed:
            servo.last_write_s = time.perf_counter()
            return servo.command_raw if servo.command_raw is not None else servo.target_raw

        if set_mode:
            servo.StreamGoalHw = None
            # Seed a current-position goal before clearing the profile speed:
            # speed zero means maximum speed while still in position mode.
            Mode = self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry)
            if Mode == OperatingMode.POSITION.value:
                Hardware = servo.HardwareRaw if servo.HardwareRaw is not None else servo.present_raw
                self.bus.write("Goal_Position", servo.name, Hardware, normalize=False, num_retry=num_retry)
            self.bus.write("Goal_Speed", servo.name, 0, normalize=False, num_retry=num_retry)
            self.bus.write(
                "Operating_Mode",
                servo.name,
                OperatingMode.VELOCITY.value,
                normalize=False,
                num_retry=num_retry,
            )
            self.bus.write("Acceleration", servo.name, NORMAL_ACCELERATION, normalize=False, num_retry=num_retry)
            if self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry) != OperatingMode.VELOCITY.value:
                raise RuntimeError(f"{servo.name} velocity mode was not confirmed")
            self.bus.write("Goal_Position", servo.name, 0, normalize=False, num_retry=num_retry)
            self.bus.write("Goal_Time", servo.name, 0, normalize=False, num_retry=num_retry)

        self.bus.write("Goal_Speed", servo.name, motor_speed, normalize=False, num_retry=num_retry)
        servo.command_raw = servo.target_raw
        servo.command_speed = motor_speed
        servo.AppliedSpeedPercent = SpeedPercent
        servo.last_write_s = time.perf_counter()
        return servo.command_raw

    def _send_stream_locked(self, servo: ServoRuntime, *, set_mode: bool = False, num_retry: int = 0,
                            route_speeds: dict[str, int] | None = None) -> int:
        """Stream flight (RouteFlights) for one routed arm joint: position mode, its goal the farthest point of its checked
        room on this stage (RouteStreamGoal), its profile speed the synchronized speed (RouteSpeeds). Writes only what
        changed: the goal moves at a stage change, the speed when it changes by the deadband. Returns its command raw.

        Never writes Goal_Speed 0 (in position mode that is the fastest profile there is): a joint the others wait for
        keeps its goal, which it reaches and holds. At the route end a joint RouteSpeeds counts arrived is parked as
        velocity flight parks it (_stop_slider_velocity_locked), which restores the hold profile."""
        Route = self.MotionRoute
        Speeds = self.RouteSpeeds() if route_speeds is None else route_speeds
        TrackSpeed = Speeds.get(servo.name, 0)
        if TrackSpeed == 0 and self.RouteStageSettles():
            Error = abs(self._slider_track_error(servo))
            self._stop_slider_velocity_locked(servo, hold_target=True, num_retry=num_retry)
            if Error > self._slider_goal_tolerance_raw(servo.name):
                # Arrived at rest within the settle band (RouteSpeeds), its load holding it off the tolerance: its
                # servo's position hold keeps it there, settled in band, as a joint is after its hold re-arms
                # (HoldSettledInBand). In the arm test of 2026-12-04 the elbow rested 15 steps short and the velocity
                # re-arm chase that followed took 1 s of a 1.6 s move.
                servo.HoldRearms, servo.HoldRearmTarget, servo.HoldSettled = HOLD_SETTLE_REARMS, servo.target_raw, True
                self.NoteHoldSettle(servo, "hold_settled", f"{servo.name} arrived at rest {Error:.0f} steps off its target "
                                    "in stream flight: its position hold keeps it", Error)
            return servo.target_raw
        Tuning = Route.get("StreamTuning") or self.MotionTuning
        if self.RouteStageSettles() and servo.StreamGoalHw is not None:
            # At the route end, a joint its load holds on its position hold outside the settle band is never pushed in
            # (2026-12-04 05:54 UTC: the elbow sat 27 steps off at its goal until "Motion settling timed out" coasted the
            # arm). Stalled there, told to move at its profile speed yet still at rest, it finishes in velocity flight,
            # whose hold chase (the floor speed and its breakaway) brings it in as on every velocity route.
            Error = abs(self._slider_track_error(servo))
            Rest = self.StreamAtRest(servo)
            if (Error > Tuning["settle_band_raw"] and Rest >= Tuning["settle_still_s"]
                    and servo.StreamSpeed * Rest >= StreamStallSteps):
                Route["StreamStages"][servo.name].discard(Route["Index"])
                self.RecordBridgeEvent("stream_fallback", f"{servo.name} came to rest {Error:.0f} steps off its target, "
                                       "outside the settle band: velocity flight's hold chase for the rest of the route",
                                       servo.name, {"stage": Route["Index"], "error_raw": round(Error),
                                                    "rest_s": round(Rest, 3), "stream_speed": servo.StreamSpeed},
                                       Diagnostic=True)
                return self._send_slider_velocity_locked(servo, set_mode=True, num_retry=num_retry)
        if servo.StreamGoalHw is None:
            # Into position mode at the profile it streams with, holding where it is first: written in this order a
            # velocity-mode joint stops (speed 0 is stop there), and a position-mode one never sees speed 0.
            Hardware = servo.HardwareRaw if servo.HardwareRaw is not None else servo.present_raw
            Mode = self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry)
            if Mode == OperatingMode.VELOCITY.value:
                self.bus.write("Goal_Speed", servo.name, 0, normalize=False, num_retry=num_retry)
            self.bus.write("Goal_Position", servo.name, Hardware, normalize=False, num_retry=num_retry)
            self.bus.write("Goal_Time", servo.name, 0, normalize=False, num_retry=num_retry)
            if Mode != OperatingMode.POSITION.value:
                self.bus.write("Operating_Mode", servo.name, OperatingMode.POSITION.value, normalize=False, num_retry=num_retry)
                self.bus.write("Goal_Position", servo.name, Hardware, normalize=False, num_retry=num_retry)
                if self.bus.read("Operating_Mode", servo.name, normalize=False, num_retry=num_retry) != OperatingMode.POSITION.value:
                    raise RuntimeError(f"{servo.name} position mode was not confirmed for stream flight")
            self.bus.write("Acceleration", servo.name, int(Tuning["acceleration"]), normalize=False, num_retry=num_retry)
            servo.StreamGoalHw, servo.StreamSpeed = Hardware, 0
        Present = self._slider_track_present(servo)[0]
        Goal = self.RouteStreamGoal(servo)
        Hardware = servo.HardwareRaw if servo.HardwareRaw is not None else servo.present_raw
        Direction = -1 if servo.arc_inverted else 1
        GoalHw = int(round(Hardware + Direction * (Goal - Present)))
        if not 0 <= GoalHw <= RESOLUTION - 1:
            # RouteStreamStages keeps a streamed stage inside one turn; a joint that still reads across the wrap (it
            # overshot the waypoint before it) finishes this stage in velocity flight, which follows the wrap.
            Route["StreamStages"][servo.name].discard(Route["Index"])
            self.RecordBridgeEvent("stream_fallback", f"{servo.name} stream goal {GoalHw} is outside the encoder turn: "
                                   "velocity flight for the rest of this stage", servo.name,
                                   {"stage": Route["Index"], "goal_hw": GoalHw, "hardware_raw": Hardware}, Diagnostic=True)
            return self._send_slider_velocity_locked(servo, set_mode=True, num_retry=num_retry)
        # Waiting (the others behind it, the leash, or at its goal): the slowest profile, 1 step/s, toward a goal inside
        # its room; velocity flight writes 0 there, which here would be the fastest.
        Speed = max(1, min(abs(int(TrackSpeed)), math.floor(self.MotionSpeedCeilings(self.ActiveMotionSpeedPercent())[servo.name])))
        Deadband = max(1, round(SLIDER_VELOCITY_SPEED_DEADBAND * self.ActiveMotionSpeedPercent() / 100))
        if Speed != servo.StreamSpeed and (set_mode or not servo.StreamSpeed or Speed == 1 or servo.StreamSpeed == 1
                                           or abs(Speed - servo.StreamSpeed) >= Deadband):
            self.bus.write("Goal_Speed", servo.name, Speed, normalize=False, num_retry=num_retry)
            servo.StreamSpeed = Speed
        if GoalHw != servo.StreamGoalHw:
            self.bus.write("Goal_Position", servo.name, GoalHw, normalize=False, num_retry=num_retry)
            servo.StreamGoalHw = GoalHw
        servo.command_raw = servo.target_raw
        # Signed as a velocity command would be, for the motion trace and the route timing log.
        servo.command_speed = self._motor_velocity_speed(servo, (1 if Goal >= Present else -1) * servo.StreamSpeed) if TrackSpeed else 0
        servo.AppliedSpeedPercent = self.ActiveMotionSpeedPercent()
        servo.last_write_s = time.perf_counter()
        return servo.command_raw

    def _send_slider_target_locked(self, servo: ServoRuntime, raw: int, *, num_retry: int = 1,
                                   route_speeds: dict[str, int] | None = None) -> int:
        """Stream a joint to raw: a certified route's waypoint or a hold point, used exactly as given. Commands are
        limited where they come in (move_servo, go_home, the IK targets); clamping here moved a joint outside its
        limits, unchanged on its route or holding there, to the limit: unplanned, unchecked (2026-10-07 audit H3)."""
        starting_stream = servo.command_raw is None
        servo.GraspHold = False
        servo.target_raw = int(raw) % RESOLUTION
        servo.command_raw = servo.target_raw
        return self._send_slider_velocity_locked(servo, set_mode=starting_stream, num_retry=num_retry, route_speeds=route_speeds)

    def _write_active_slider_commands_locked(self) -> None:
        if not self.arm_connected or self.bus is None or not self.torque_enabled or self.MotionFault:
            return
        if self.MotionDeadline and time.monotonic() > self.MotionDeadline and any(S.command_raw is not None for S in self.servos.values()):
            Errors = {S.name: round(abs(self._slider_track_error(S))) for S in self.servos.values() if S.command_raw is not None}
            Summary = "; ".join(f"{Name.replace('_', ' ')} error {Error} raw steps" for Name, Error in Errors.items())
            self.LatchMotionFault("Motion settling timed out: " + Summary, Joint=max(Errors, key=Errors.get),
                                  Details={"errors_raw": Errors, "timeout_ms": self.MotionTimeoutMs})
            return
        # The lock keeps feedback, route stage and throttle fixed throughout this dispatch.
        # Calculate the complete synchronized command once, not once for each joint. Keep
        # this local: the next frame or stage must always use fresh feedback and limits.
        if self.StatusRestartChecks and self.TimedMotionActive():
            # A joint's torque read off on its own re-reads and its Lock has not read 1 since (review round 3 finding 1).
            # Skipping only its writes left it running at its last Goal_Speed, unsupervised, while the rest of the route
            # went on without it (review round 4): the whole motion holds where it is instead, the check kept.
            Pending = list(self.StatusRestartChecks)
            self.HoldRouteKeepingStreaks(f"{', '.join(Pending)} torque read off on its own re-reads; holding until its "
                                         "Lock confirms it did not restart", Details={"joints": Pending})
            return
        RouteSpeeds = self.RouteSpeeds() if self.MotionRoute is not None else None
        for servo in self.servos.values():
            if servo.name in self.StatusRestartChecks:
                # Torque read off on its own re-reads and its Lock has not read 1 since: a goal write toward a target
                # would energise a servo that may have restarted (Lock 0, Torque_Limit and profile reset), so nothing
                # drives it until the check resolves, a frame or so later (review round 3 finding 1). A hold correction
                # still streaming into it is stopped first (review round 4), its stream kept to resume afterwards.
                if servo.command_speed and not self.StopForRestartCheck(servo):
                    break
                continue
            if servo.command_raw is None and self.MotionRoute is not None and servo.homing and not self.RouteStageSettles():
                # Flying through: a joint parked near its waypoint rejoins the route
                # as soon as it has to move, and never re-arms a hold in between.
                if RouteSpeeds.get(servo.name, 0):
                    try:
                        self._send_slider_target_locked(servo, servo.target_raw, num_retry=0, route_speeds=RouteSpeeds)
                    except Exception as exc:
                        self.RaiseIfSerialLinkLost(exc)
                        self.LatchWriteFault(servo, "motion", exc)
                        break
                continue
            if servo.command_raw is None:
                # Closed-loop hold: a holding joint that drifted off its hold
                # point (gravity sag, enable inrush) gets its stream re-armed
                # so the follower drives it back. Fault stops clear Holding,
                # so this never fights a protection trip.
                if servo.Holding and not self.MotionFault and self.torque_enabled:
                    if servo.GraspHold:
                        # The object decides where the jaws rest and the servo's own position
                        # hold keeps the bounded squeeze (SqueezeGrasp); a correction toward a
                        # target would push into the object or let it go.
                        servo.target_raw = self._clamp_raw(servo, servo.present_raw)
                        continue
                    if self.HoldIntegralOwns(servo):
                        # Resting within the band of its true target: its goal is trimmed a step at a time
                        # (HoldIntegral), never re-armed (each re-arm was a lurch, Test Record 2).
                        try:
                            self.StepHoldIntegral(servo)
                        except Exception as exc:
                            self.RaiseIfSerialLinkLost(exc)
                            self.LatchWriteFault(servo, "hold", exc)
                            break
                        continue
                    if not self._slider_target_reached(servo):
                        Error = abs(self._slider_track_error(servo))
                        if Error > HOLD_REARM_MAX_ERROR_RAW:
                            if not self.HoldDriftConfirmed(servo, Error):
                                continue  # one position read that its re-reads contradict: read again next frame
                            Error = abs(self._slider_track_error(servo))
                            self.LatchMotionFault(
                                f"{servo.name} drifted {Error:.0f} steps past its hold point - re-hold manually",
                                Joint=servo.name,
                                Details={"drift_raw": round(Error), "limit_raw": HOLD_REARM_MAX_ERROR_RAW,
                                         "present_raw": servo.present_raw, "target_raw": servo.target_raw})
                            break
                        if self.HoldSettledInBand(servo):
                            # Re-armed HOLD_SETTLE_REARMS times here and sprang back each time: its position hold keeps it
                            # where it rests, inside the band, instead of a stop and re-arm cycle without end.
                            if not servo.HoldSettled:
                                servo.HoldSettled = True
                                self.NoteHoldSettle(servo, "hold_settled", f"{servo.name} settled {Error:.0f} steps off its "
                                                    f"hold point after {servo.HoldRearms} re-arms: its position hold keeps it",
                                                    Error)
                            continue
                        # The servo's own position hold keeps pulling toward the
                        # hold point either way. A return that cannot be checked
                        # only skips the stronger velocity correction: coasting
                        # here would drop an arm resting beside the mast.
                        if self.MotionRoute is None and not self.HoldReturnClear():
                            continue
                        Rearms = self.HoldRearmsAt(servo)
                        try:
                            if self.CalibrationActive and servo.name in IK_JOINTS:
                                servo.homing = True
                            self._send_slider_target_locked(servo, servo.target_raw, num_retry=0, route_speeds=RouteSpeeds)
                        except Exception as exc:
                            self.RaiseIfSerialLinkLost(exc)
                            self.LatchWriteFault(servo, "hold", exc)
                            break
                        servo.HoldRearms, servo.HoldRearmTarget, servo.HoldSettled = Rearms + 1, servo.target_raw, False
                        self.NoteHoldSettle(servo, "hold_rearm", f"{servo.name} re-armed {Error:.0f} steps off its hold "
                                            f"point (re-arm {Rearms + 1})", Error)
                continue
            try:
                self._send_slider_velocity_locked(servo, num_retry=0, route_speeds=RouteSpeeds)
            except Exception as exc:
                self.RaiseIfSerialLinkLost(exc)
                self.LatchWriteFault(servo, "motion", exc)
                break
        if not any(Servo.command_raw is not None for Servo in self.servos.values()):
            self.MotionDeadline = 0.0
        if self.HoldCorrectionPaused and all(not S.Holding or S.command_raw is not None or self._slider_target_reached(S)
                                             or self.HoldSettledInBand(S) for S in self.servos.values()):
            self.HoldCorrectionPaused = False

    def LatchWriteFault(self, Servo: ServoRuntime, What: str, Exc: Exception) -> None:
        """A failed motion or hold write latches a fault. One the servo refused with its overload or overcurrent bit set (the
        status packet's error byte, PacketFaults) names that cause and must be acknowledged before the next move: 2026-11-08
        23:27:16 "wrist_roll motion write failed: ... Overload error!" was the wrist pushing into what blocked it."""
        # The error byte of THIS write's reply: only a reply that came ("Communication success") carries one; after a write
        # with no reply PacketFaults still holds an earlier packet's.
        Packet = int(getattr(self.bus, "PacketFaults", {}).get(Servo.name, 0) or 0) if "Communication success" in str(Exc) else 0
        Causes = [Label for Bit, Label in FAULT_UNLOAD_BITS.items() if Label in MechanicalTripCauses and Packet & (1 << Bit)]
        Reason = f"{Servo.name} {What} write failed: {Exc}"
        if not Causes:
            self.LatchMotionFault(Reason, Joint=Servo.name, Details={"error": str(Exc)})
            return
        Cause = "/".join(Causes)
        self.RequireTripAcknowledgement(Servo.name, Cause, f"{Servo.name} {Cause}: its servo refused a {What} write",
                                        {"error": str(Exc), "packet_error": Packet})
        Reason = (f"{Servo.name} {Cause}: its servo refused a {What} write ({self.TripsToAcknowledge[Servo.name]['where']}): "
                  f"{Exc}")
        self.LatchMotionFault(Reason, Joint=Servo.name, Details={"error": str(Exc), "packet_error": Packet, "cause": Cause,
                                                                 "acknowledge": "required"})
        self.NoteTripAcknowledgement()

    def TimedMotionActive(self) -> bool:
        """A route, a calibration or another timed motion is running: more than the closed-loop hold's own corrections."""
        return (self.MotionRoute is not None or self.CalibrationActive or bool(self.MotionDeadline)
                or any(Servo.homing for Servo in self.servos.values()))

    def StopForRestartCheck(self, Servo: ServoRuntime) -> bool:
        """Servo, under a pending restart check (StatusRestartChecks), is still streaming a hold correction in velocity
        mode: stop it with one Goal_Speed write and keep its stream (command_raw), which resumes once the check ends
        (review round 4: skipping its writes left it running at its last Goal_Speed for up to StatusRestartConfirmS, or
        longer while its torque re-reads go unanswered). False once it latched because the write failed.

        The write cannot jerk the joint whatever state it is in. Operating_Mode read velocity twice on its own: 0, which
        in velocity mode is stop (a healthy servo stops; a restarted one still in velocity mode is energised at speed
        0, still). Anything else (a restart reverts the mode to its EEPROM position mode, a corrupted or unanswered
        read): 1, which in position mode is the slowest profile toward its goal (a restart sets that where it is) and in
        velocity mode 1 step/s. 0 written to a position-mode servo would be full speed. Any goal-block write energises
        a restarted servo, but nothing writes its Lock: CheckRestarts still reads it 0 twice and latches the restart."""
        Velocity, Modes = self.ReadsVelocityTwice(Servo)
        Speed = 0 if Velocity else 1
        Running = Servo.command_speed
        try:
            self.bus.write("Goal_Speed", Servo.name, Speed, normalize=False, num_retry=1)
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            self.LatchMotionFault(f"{Servo.name} could not be stopped while its restart check is pending: {Exc}",
                                  Joint=Servo.name, Details={"error": str(Exc), "modes": Modes, "goal_speed": Running})
            return False
        Servo.command_speed = 0  # stopped: 1 is the slowest profile, or 1 step/s; the resumed stream writes its speed
        Servo.last_write_s = time.perf_counter()
        self.NoteProtectionGlitch(Servo.name, "Goal_Speed", Speed,
                                  "hold correction stopped while its restart check is pending (torque read off on its own "
                                  "re-reads); it resumes once its Lock reads 1",
                                  {"modes": Modes, "goal_speed_before": Running, "present_raw": Servo.present_raw,
                                   "target_raw": Servo.target_raw})
        return True

    def ReadsVelocityTwice(self, Servo: ServoRuntime) -> tuple[bool, list[int]]:
        """Servo's Operating_Mode read on its own twice: (True when both read velocity, the reads). A garbled or unanswered
        read is not velocity, so Goal_Speed 0 (full speed in position mode) is only ever written to a confirmed one."""
        Modes = []
        for _ in range(2):
            try:
                Modes.append(int(self.bus.read("Operating_Mode", Servo.name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
        return Modes == [OperatingMode.VELOCITY.value] * 2, Modes

    def WriteTolerated(self, Servo: ServoRuntime, Register: str, Value: int, NumRetry: int) -> None:
        """One write of a tolerant hold (_stop_slider_velocity_locked's tolerant): a failure (a garbled or missing status
        reply) is written once more, the same value, and raises only when that fails too; a protection_glitch otherwise."""
        try:
            self.bus.write(Register, Servo.name, Value, normalize=False, num_retry=NumRetry)
            return
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            First = Exc
        self.bus.write(Register, Servo.name, Value, normalize=False, num_retry=NumRetry)
        self.NoteProtectionGlitch(Servo.name, Register, Value,
                                  f"hold write failed once while its replies read corrupted ({First}); written again",
                                  {"error": str(First)})

    def ConfirmHoldReadBack(self, Servo: ServoRuntime, HoldRaw: int, NumRetry: int) -> None:
        """A tolerant hold's read-back: Operating_Mode must read position and Goal_Position HoldRaw. A register that reads
        otherwise (garbled, or no reply) is read again on its own twice; it raises "Hold read-back mismatch" only when
        both re-reads also disagree (a joint really in another mode, or a goal that did not take). Otherwise a
        protection_glitch: the hold stands, and the frames after it read the joint as usual.

        Operating_Mode is stricter (review round 6, .review-round5.md finding 1): position (0) is the likeliest garble, so
        one re-read reading it must not outvote velocity. It stands only with no velocity read among the re-reads, and,
        when the first read was velocity, both re-reads reading position. [1, 0, 1] and [1, 1, 0] raise: the hold would
        otherwise restore the profile speed (Goal_Speed 200) to a joint really still in velocity mode, unsupervised."""
        Bad, Tolerated = [], []
        for Register, Expected in (("Operating_Mode", OperatingMode.POSITION.value), ("Goal_Position", HoldRaw)):
            Reads = []
            for _ in range(3):
                try:
                    Reads.append(int(self.bus.read(Register, Servo.name, normalize=False, num_retry=NumRetry)))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    Reads.append(None)
                if Reads[0] == Expected:
                    break
            if Reads[0] == Expected:
                continue
            Confirmed = Expected in Reads[1:]
            if Register == "Operating_Mode":
                Velocity = OperatingMode.VELOCITY.value
                Confirmed = Confirmed and Velocity not in Reads[1:] and (Reads[0] != Velocity
                                                                         or Reads[1:] == [Expected, Expected])
            (Tolerated if Confirmed else Bad).append((Register, Reads))
        if Bad:
            raise RuntimeError(f"{Servo.name} Hold read-back mismatch: "
                               + ", ".join(f"{Register} read {Reads[0]}, re-read {Reads[1:]}" for Register, Reads in Bad)
                               + f"; expected mode {OperatingMode.POSITION.value}, goal {HoldRaw}")
        for Register, Reads in Tolerated:
            self.NoteProtectionGlitch(Servo.name, Register, Reads[0],
                                      f"hold read-back read {Reads[0]}, re-read {Reads[1:]}: not confirmed, the hold stands",
                                      {"reads": Reads, "hold_raw": HoldRaw})

    def HoldDriftConfirmed(self, Servo: ServoRuntime, Error: float) -> bool:
        """A holding joint read more than HOLD_REARM_MAX_ERROR_RAW from its hold point: its Present_Position read again on
        its own, twice. True (and the re-read kept) when both agree within StatusReassertAgreeRaw and are as far off; else a
        protection_glitch, the last re-read kept, and False. One corrupted position read (28 on a pan at 3479, review round
        3 finding 5) latched "drifted 645 steps" with the joint where it held."""
        Reads = []
        for _ in range(2):
            try:
                Reads.append(int(self.bus.read("Present_Position", Servo.name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
        Far = [self._circular_raw_distance(Each, Servo.target_raw) > HOLD_REARM_MAX_ERROR_RAW for Each in Reads]
        Read = Servo.present_raw
        if Reads:
            Servo.present_raw, Servo.HardwareRaw = Reads[-1] % RESOLUTION, Reads[-1]
        if len(Reads) == 2 and all(Far) and self._circular_raw_distance(*Reads) <= StatusReassertAgreeRaw:
            return True
        self.NoteProtectionGlitch(Servo.name, "Present_Position", Read,
                                  f"read {Error:.0f} steps off its hold point, re-read {Reads or 'no reply'}: not confirmed",
                                  {"read_raw": Read, "reads": Reads, "target_raw": Servo.target_raw})
        return False

    def refresh(self) -> None:
        Asked = time.perf_counter()
        with self.lock:
            Waited = time.perf_counter() - Asked
            Gap = time.monotonic() - self.last_refresh_s if self.last_refresh_s else 0.0
            self.FramePhases = {}
            Delayed = self.torque_enabled and Gap > ControlHeartbeatLimitS
            # Held still from the end of the last frame to now: nothing ran unsupervised, so the arm is read
            # again (ResumeAfterControlDelay) instead of coasted. A move started or stopped meanwhile trips.
            HeldThrough = Delayed and self.HeldStillAtFrameEnd is not None and self.ArmHoldsStill()
            if Delayed and not HeldThrough:
                self.TripProtection("Motor control heartbeat was delayed",
                                    Details={"gap_ms": round(Gap * 1000), "limit_ms": round(ControlHeartbeatLimitS * 1000)})
            self._refresh_count += 1
            # While the serial port is lost this frame only works on getting it back.
            if self.ServiceSerialLink():
                try:
                    if HeldThrough:
                        self.ResumeAfterControlDelay(Gap)
                    if self.HandGuide is not None:
                        self.HandGuideSupervise()
                    else:
                        self.ControlFrame()
                except PortLostError:
                    pass  # the port failed during this frame: handled right here, not 33 ms later
                if self.SerialLinkLost():
                    self.ServiceSerialLink()
            self.last_refresh_s = time.monotonic()
            self.HeldStillAtFrameEnd = ({Name: Servo.present_raw for Name, Servo in self.servos.items()}
                                        if self.ArmHoldsStill() and not self.SerialLinkLost() else None)
            self.NoteControlStall(Gap, Waited, time.perf_counter() - Asked)

    def NoteControlStall(self, Gap: float, Waited: float, Took: float) -> None:
        """Record what a late or long control frame waited for (control_stall in bridge_events.jsonl). Called with the lock.

        Gap: from the end of the last frame to the start of this one; Waited: how long this frame waited for the
        motor lock; Took: the frame from asking for the lock to now. The record names the threads that held the
        lock for more than ControlLockHoldNoteS meanwhile (InstrumentedLock.Holds) and this frame's own steps
        (FramePhases, ms): a stall the lock does not explain was the CPU, the interpreter lock or a step of the
        frame itself (then the faulthandler dump in control_stalls.log, ControlStallDumpS, shows every thread).
        Diagnostics only, for the 1.1-1.7 s stalls of 2026-10-03..07 (audit L3/S1); never changes a command.
        """
        if Gap < ControlStallLogS and Took < ControlStallLogS:
            return
        try:
            Me = threading.current_thread().name
            Since = time.monotonic() - Gap - Took
            Holds = [Hold for Hold in self.lock.HoldsSince(Since) if not (Hold["thread"] == Me and Hold["ended_ms_ago"] is None)]
            Others = [Hold for Hold in Holds if Hold["thread"] != Me]
            Cause = ("the motor lock, held by " + ", ".join(f"{Hold['thread']} ({Hold['held_ms']} ms)" for Hold in Others)
                     if Waited >= ControlStallLogS / 2 and Others else
                     "this frame's own steps" if Took - Waited >= ControlStallLogS else
                     "the CPU or the interpreter lock (the control thread was not running)")
            Details = {"gap_ms": round(Gap * 1000), "lock_wait_ms": round(Waited * 1000), "frame_ms": round(Took * 1000),
                       "phases_ms": {Name: round(Value, 1) for Name, Value in self.FramePhases.items()},
                       "lock_holds": Holds[-8:], "moving": self.MotionInProgress(), "torque": self.torque_enabled,
                       "cause": Cause}
            Record = {**Details, "at_s": round(time.time(), 3)}
            self.ControlStalls.append(Record)
            self.RecordBridgeEvent("control_stall", f"Control frame {round(max(Gap, Took) * 1000)} ms late or long: {Cause}",
                                   Details=Details, Diagnostic=True)
        except Exception as Exc:  # a diagnostic must never stop a frame
            print(f"[control-stall] could not record: {Exc}", file=sys.stderr)

    def Phase(self, Name: str, Started: float) -> float:
        """Add the time since Started (perf_counter) to this frame's step Name (FramePhases, ms); returns now."""
        Now = time.perf_counter()
        self.FramePhases[Name] = self.FramePhases.get(Name, 0.0) + (Now - Started) * 1000
        return Now

    def ArmHoldsStill(self) -> bool:
        """Torque on and nothing commanded: every joint rests in its servo's own position hold.

        No route, stream, calibration, hold correction or nonzero speed. Each STS3215 then keeps its
        Goal_Position by itself, so a control frame that comes late leaves nothing running; a joint
        in velocity mode instead keeps its last speed until the next frame (the servos have no
        timeout for a silent host).
        """
        return (self.torque_enabled and not self.MotionFault and not self.MotionInProgress()
                and all(Servo.command_speed == 0 for Servo in self.servos.values()))

    def ResumeAfterControlDelay(self, Gap: float) -> None:
        """The control loop resumed Gap seconds after its last frame, the arm holding still throughout.

        2026-10-04 23:11:14 a 1.56 s delay with nothing moving tripped the heartbeat, which coasted the
        arm extended over the desk: the trip itself dropped it. Now every joint is read again first, as
        after a serial link drop (ReadEveryJoint): torque on, no hardware fault, position mode, and within
        SerialLinkHoldDriftRaw of where it held when the last frame ended. Only then does the arm go on
        holding, and this frame still reads temperatures and status before any write. Anything else
        trips protection as the delay did before. Either way the delay is recorded.
        """
        Problems, _, _ = self.ReadEveryJoint(self.HeldStillAtFrameEnd or {}, "while the control loop was delayed")
        if self.SerialLinkLost():
            return  # the link supervisor reads every joint again once the port is back
        self.LastProtectionPoll = 0.0  # temperatures are stale too: read in this frame
        Details = {"gap_ms": round(Gap * 1000), "limit_ms": round(ControlHeartbeatLimitS * 1000), "held_still": True,
                   "problems": Problems}
        if Problems:
            self.TripProtection("Motor control heartbeat was delayed: " + "; ".join(Problems), Details=Details)
            return
        Note = f"Control loop delayed {Gap:.1f} s while the arm held still; every joint read back holding"
        self.ControlDelays.append({"gap_ms": Details["gap_ms"], "at_s": time.time()})
        self.ControlDelayNote, self.ControlDelayNoteAt = Note, time.monotonic()
        self.RecordBridgeEvent("control_delayed", Note, Details=Details)
        self.status = Note

    def ControlFrame(self) -> None:
        """One control frame: fresh feedback and protection checks before any command is written.

        Raises PortLostError when the serial port itself fails, before anything is latched.
        Each step's time goes to FramePhases (NoteControlStall reports a long frame's steps).
        """
        Mark = time.perf_counter()
        self._read_positions_locked()
        Mark = self.Phase("read_positions", Mark)
        if self.SerialLinkLost():
            return
        if self.torque_enabled:
            self._check_servo_faults_locked()
            Mark = self.Phase("servo_status", Mark)
            if self.torque_enabled:
                self.CheckMotorProtection()
                Mark = self.Phase("protection", Mark)
        if self.ProtectionTrip and not self.ProtectionTrip["coast_confirmed"] and time.monotonic() - self.LastCoastAttempt >= .5:
            self.VerifyProtectionCoast()
            Mark = self.Phase("coast_retry", Mark)
        if self.HandGuideRestoreSpeedAt and time.monotonic() >= self.HandGuideRestoreSpeedAt:
            self.HandGuideRestoreProfile()
        self.CheckMotionRoute()
        self.CheckContactAdvance()
        self.CheckDemoWatch()
        self.SampleGripperLoad()
        Mark = self.Phase("route_check", Mark)
        self._write_active_slider_commands_locked()
        Mark = self.Phase("commands", Mark)
        self.RecordMotionTrace()
        self.AdvanceMotionRoute()
        Mark = self.Phase("route_advance", Mark)
        if self.PeerCoast is not None or self.PeerCoastRequest is not None:
            self.ServicePeerCoast()
            self.Phase("peer_coast", Mark)

    def RecordRouteTiming(self, Route, Fault: str | None = None, Held: str | None = None) -> None:
        """Keep how a completed route went, one JSON line in captures/<date>/recording/route_timing.jsonl.

        Diagnostics for route speed, like RecordMotionTrace, which this copies
        from: the plan time (command to start), the flying time (start to
        settled), each stage's time, and every control frame of the route
        (seconds from its start, stage, each joint's position and command
        speed in MOTOR_NAMES order), with each waypoint's reach per joint
        (reach_raw). 2026-10-04 the time of a route on the arm could only be
        read off the camera video. A route a latched fault stopped is kept too,
        with the fault (Fault), and so is a route stopped holding after a joint
        left it (Held, HoldRouteExit); a route carried on after such a hold says
        how many times (resumes). Only the running server writes it (TimingSink);
        never raises, and changes no command.
        """
        try:
            if self.TimingSink is None:
                return
            Now, Wall = time.monotonic(), time.time()
            # Rounded as RecordMotionTrace rounds each frame's time: on Windows time.monotonic ticks every 15.6 ms, and
            # a frame in the route start's own tick rounded below an unrounded start and was dropped (audit L5/L7).
            Since = round(self.MotionStartedAt - self.MotionTraceStart, 4)
            Frames = [[round(Frame["t"] - Since, 3), Frame["stage"], [Frame["joints"][Name][0] for Name in MOTOR_NAMES],
                       [Frame["joints"][Name][1] for Name in MOTOR_NAMES]]
                      for Frame in self.MotionTrace if Frame["t"] >= Since]
            Stages: dict[int, list[float]] = {}
            for Seconds, Stage, _, _ in Frames:
                if Stage is not None:
                    Stages.setdefault(Stage, [Seconds, Seconds])[1] = Seconds
            Plan = Route.get("PlanSeconds")
            self.TimingSink({
                "kind": "route_timing", "log": ROUTE_TIMING_LOG, "t": round(Wall, 3),
                "time": time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(Wall)) + f".{int(Wall % 1 * 1000):03d}Z",
                "plan_s": None if Plan is None else round(Plan, 3), "run_s": round(Now - self.MotionStartedAt, 3),
                # How long the route took to plan ahead (PrePlanIk) when it was, before the send (plan_s: send to start).
                "preplan_s": Route.get("PrePlanSeconds"),
                "speed_percent": self.MotionSpeedPercent, "stages": len(Route["Path"]), "tight": sorted(Route["Tight"]),
                "arrive": sorted(Route.get("Arrive", ())),
                "reach": {Index: max(Reach.values()) for Index, Reach in Route.get("Reach", {}).items()},
                "reach_raw": dict(Route.get("Reach", {})),
                **({"fault": Fault, "stage_at_fault": Route["Index"]} if Fault else {}),
                **({"held": Held, "stage_at_hold": Route["Index"]} if Held else {}),
                **({"resumes": Route["Resumes"]} if Route.get("Resumes") else {}),
                # A contact advance (ContactStop.py): the speed it ran at and what its joints' loads did.
                **({"contact_advance": Route["Contact"].Summary()} if Route.get("Contact") is not None else {}),
                "stage_s": [round(Stages[Index][1] - Stages[Index][0], 3) if Index in Stages else None
                            for Index in range(len(Route["Path"]))],
                "calibration": Route.get("Calibration", False), "route_check_workers": RouteChecks.WorkerCount(),
                "route_planner_version": Collision.PlannerVersion, "route_executor_version": RouteExecutorVersion,
                "route_flight": Route.get("Flight", "velocity"),
                **({"stream_tuning": Route["StreamTuning"]} if Route.get("Flight") == "stream" else {}),
                "joints": list(MOTOR_NAMES), "start_raw": Route.get("Origin"), "waypoints_raw": Route["Path"], "frames": Frames})
        except Exception as Exc:
            print(f"[route-timing] could not record: {Exc}", file=sys.stderr)

    def RecordMotionTrace(self) -> None:
        """Keep the last seconds of commands and feedback, at the control rate.

        The route's speed limits are only as good as the servo model behind them
        (ROUTE_BRAKE_LATENCY_S and friends), and a 10 Hz poll from outside cannot
        measure a 0.1 s lag. Diagnostics only: nothing here changes a command.
        """
        if not self.arm_connected or not self.torque_enabled:
            return
        Route = self.MotionRoute
        self.MotionTrace.append({
            "t": round(time.monotonic() - self.MotionTraceStart, 4),
            "stage": None if Route is None else Route["Index"],
            "joints": {Name: (Servo.present_raw, Servo.command_speed,
                              None if Servo.command_raw is None else Servo.target_raw)
                       for Name, Servo in self.servos.items()},
        })

    def _check_servo_faults_locked(self, Names: list[str] | None = None) -> None:
        """Every joint's (or Names') hardware status and torque (ReadServoStatus), read again at once when they show anything.

        Only a reading the next one confirms latches (ProtectionVersion v2-confirmed): a fault bit or torque off read twice
        in a row (with telemetry a servo can report) latches that fault, two failed readings in a row "Cannot read". A
        bad reading the re-read contradicts is a protection_glitch: 2026-10-12 16:32:43 one reply read torque off with
        5.6 V, 90 C and load 0xF901 (the signature of every "torque unexpectedly off" recorded since 2026-09-28) and
        coasted a holding arm whose positions never sagged. A servo that really restarted keeps torque off on the re-read:
        caught one reading, a few milliseconds, later than before. Nothing is written between the two readings.

        A pair with a corrupted reply in it (CorruptStatusReply: telemetry no servo reports, or that did not read in full)
        confirms nothing, whatever the other reading said, and never latches on its own: 2026-10-22 two in a row (load
        64001, 0 V, 90 C) ended a task with every joint on its target. It starts or continues the joint's streak, which
        confirms over time and over independent reads instead (CorruptStatusPersists).
        """
        if not self.arm_connected or self.bus is None:
            if self.faults:
                self.faults = {}
            self.EndStatusStreaks()
            return
        new_unload: list[str] = []
        NewFaults: list[dict[str, Any]] = []
        Reasserted: list[str] = []

        def Read(Name: str) -> tuple[int, dict[str, Any]] | Exception:
            try:
                return self.ReadServoStatus(Name)
            except Exception as Exc:
                if self.SerialLinkLost():
                    # A fault another servo already reported in this frame is latched before the
                    # frame is abandoned. It is in self.faults by now, and later frames latch only
                    # bits they have not seen, so it would otherwise never latch.
                    self.LatchServoFaults(new_unload, NewFaults)
                    self.RaiseIfSerialLinkLost(Exc)
                return Exc

        Now = time.monotonic()
        for name in MOTOR_NAMES if Names is None else Names:
            Reading = Read(name)
            Pair = None  # the two plausible fault readings in a row that confirmed this one, when they did
            if isinstance(Reading, Exception) or Reading[0]:
                Again = Read(name)
                Failed = [Each for Each in (Reading, Again)
                          if isinstance(Each, Exception) and not isinstance(Each, CorruptStatusReply)]
                if not isinstance(Again, Exception) and not Again[0]:
                    self.NoteProtectionGlitch(name, *self.StatusGlitchDetails(Reading))
                    Reading = Again
                elif len(Failed) == 2:
                    if self.torque_enabled and not self.MotionFault:
                        self.LatchMotionFault(f"Cannot read {name} protection/torque status: {Again}", Joint=name,
                                              Details={"error": str(Again), "first_error": str(Reading)})
                    continue
                elif Failed or isinstance(Reading, CorruptStatusReply) or isinstance(Again, CorruptStatusReply):
                    # Corrupted or unanswered, then anything, or anything then corrupted or unanswered: unconfirmed
                    # (review round 1 finding 8: a plausible reading paired with a corrupted one latched, in either
                    # order; round 3 finding 3: one bad byte plus one missed reply latched, in either order).
                    Confirmed = self.CorruptStatusPersists(name, Reading, Again)
                    if Confirmed is None:
                        continue
                    Reading = Confirmed  # a fault bit with plausible telemetry, read again in a later frame of the streak
                else:
                    Pair = (Reading, Again)
                    Reading = Again  # two plausible fault readings in a row: confirmed, the latest one
            self.StatusCorruptStreaks.pop(name, None)
            Chain = self.StatusCorruptChains.get(name)
            if Chain is not None:
                if Now - Chain["LastSeen"] > StatusCorruptChainGapS:
                    del self.StatusCorruptChains[name]
                else:
                    Chain["Frames"].append((Now, False))
            bits, Telemetry = Reading
            NotReasserted = None
            if Pair is not None and bits & (1 << 7):
                # Torque read off twice in a row with telemetry a servo reports: re-asserted where that is safe, instead of
                # coasting every joint (TorqueReassertVersion); else it latches below as it always did, saying why not.
                NotReasserted = self.ReassertCleanTorqueOff(name, *Pair, Latching=bool(new_unload))
                if NotReasserted is None:
                    Reasserted.append(name)
                    self.faults.pop(name, None)
                    continue
            unload = [label for bit, label in FAULT_UNLOAD_BITS.items() if bits & (1 << bit)]
            if bits & (1 << 7):
                unload.append("torque unexpectedly off")
            warn = [label for bit, label in FAULT_WARN_BITS.items() if bits & (1 << bit)]
            Unknown = bits & ~((1 << 7) | sum(1 << Bit for Bit in (*FAULT_UNLOAD_BITS, *FAULT_WARN_BITS)))
            if Unknown:
                warn.append(f"unrecognized hardware status 0x{Unknown:02x}")
            if not unload and not warn:
                self.faults.pop(name, None)
                continue
            previous = self.faults.get(name)
            record = {"servo": name, "bits": bits, "unload": unload, "warn": warn, **Telemetry,
                      **({"not_reasserted": NotReasserted} if NotReasserted else {})}
            if previous is None or previous["bits"] != bits:
                event = dict(record, at=time.strftime("%H:%M:%S"), at_s=time.time())
                self.fault_events = (self.fault_events + [event])[-FAULT_HISTORY:]
                if unload or warn:
                    new_unload.append(f"{name.replace('_', ' ')} {'/'.join(unload + warn)}"
                                      + (f": not re-asserted, {NotReasserted}" if NotReasserted else ""))
                    NewFaults.append(record)
            self.faults[name] = record
        self.LatchServoFaults(new_unload, NewFaults)
        if Reasserted and not self.MotionFault and self.TimedMotionActive():
            Joints = ", ".join(Reasserted)
            if self.GripperStageGoesOn(Reasserted):
                # Home's close (or a gripper move): the route has nothing left for the arm, which holds as it does at
                # rest, where a re-assert stops nothing either. Stopped here, Home left the jaws open at Home and only
                # a second press closed them (2026-11-19 18:57:21 and 19:01:40: the wrist flex's park as the close began).
                self.RecordBridgeEvent("gripper_stage_kept", f"{Joints} torque dropped and was re-asserted; the arm had "
                                       "arrived and only the gripper still moves, so the route goes on",
                                       Details={"joints": Reasserted, "torque_reasserted": True}, Diagnostic=True)
            else:
                # A joint whose torque dropped mid-motion holds where it was re-asserted, not on the route's plan: the
                # motion stops holding (torque on, never a coast) and is planned again from where the arm is, by the
                # page or the AI, instead of carrying on with a servo that just lost its torque for a cause not known.
                self.HoldRouteKeepingStreaks(f"{Joints} torque dropped and was re-asserted; the motion stopped where it is",
                                             Details={"joints": Reasserted, "torque_reasserted": True})
        self.CheckRestarts(Names)

    def GripperStageGoesOn(self, Reasserted: list[str]) -> bool:
        """Whether a route goes on after these joints' torque dropped and was re-asserted (ReassertCleanTorqueOff), instead
        of stopping holding: only when it moves nothing but the gripper from this stage on (RouteMovesOnlyGripper), and
        the re-asserted joints are arm joints. A re-asserted joint was parked (never streaming), within
        StatusCorruptHoldDriftRaw of its hold point, which on such a stage is where the route leaves it; the route
        monitor goes on checking every joint against the stage's envelope each frame, and the closed-loop hold corrects
        a sag, exactly as with no route running. Every arm-moving stage, a calibration, and a gripper whose own torque
        dropped stop as before. Called with the lock."""
        return (self.MotionRoute is not None and not self.CalibrationActive and not self.MotionRoute.get("Calibration")
                and GRIPPER_NAME not in Reasserted and self.RouteMovesOnlyGripper())

    def CheckRestarts(self, Names: list[str] | None = None) -> None:
        """Each joint (of Names) whose torque read off on its own re-reads in a streak (StatusRestartChecks), once its
        torque no longer reads off: its Lock read on its own, twice (review round 3 finding 1). A goal write (a hold
        correction, a route's, Stop's) energises a restarted servo, so torque reading on again proves nothing; Lock does,
        as only the bridge closes it (Hold, connect) and a restart opens it. Both 1: no restart, the check ends. Both 0:
        latched as a restart, whatever the telemetry read. Neither for StatusRestartConfirmS: latched as unconfirmed. A
        joint whose torque still reads off is left to StatusTorqueOff's own StatusTorqueOffConfirmS."""
        Now = time.monotonic()
        for Name in list(self.StatusRestartChecks):
            if self.MotionFault or not self.torque_enabled or self.bus is None:
                return
            if Names is not None and Name not in Names:
                continue
            Streak = self.StatusCorruptStreaks.get(Name)
            if Streak is not None and Streak["TorqueOffSince"] is not None:
                continue
            Locks = []
            for _ in range(2):
                try:
                    Locks.append(int(self.bus.read("Lock", Name, normalize=False, num_retry=1)))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
            Pending = Now - self.StatusRestartChecks[Name]
            Details = {"locks": Locks, "pending_s": round(Pending, 2)}
            if len(Locks) == 2 and all(Each == 1 for Each in Locks):
                del self.StatusRestartChecks[Name]
                self.NoteProtectionGlitch(Name, "Lock", 1, "torque read off on its own re-reads, now on, Lock reads 1: "
                                          "no restart", Details)
            elif len(Locks) == 2 and all(Each == 0 for Each in Locks):
                self.LatchMotionFault(f"Servo protection/torque fault ({Name.replace('_', ' ')} restarted: its torque read "
                                      "off on its own re-reads and its Lock still reads 0)", Joint=Name, Details=Details)
                return
            elif Pending > StatusRestartConfirmS:
                self.LatchMotionFault(f"Cannot confirm {Name} did not restart: its torque read off on its own re-reads and "
                                      f"its Lock read {Locks or 'no reply'} for {Pending:.1f} s", Joint=Name, Details=Details)
                return

    def CorruptStatusPersists(self, Name: str, Reading: tuple[int, dict[str, Any]] | Exception,
                              Again: tuple[int, dict[str, Any]] | Exception) -> tuple[int, dict[str, Any]] | None:
        """Name's status pair had a corrupted reply in it: a protection_glitch (once per streak, with the telemetry), never
        a fault by itself. The streak (StatusStreakGapS) confirms over time and over independent reads instead:
        - a fault bit read with telemetry a servo can report in two frames of the streak is confirmed: returned, and
          latched as any confirmed fault;
        - torque read off is read again on its own and re-asserted (StatusTorqueOff);
        - past StatusCorruptMaxS the streak latches whatever the position;
        - on a timed route (no hold point to judge by) the route is held where it is past StatusCorruptHoldS;
        - a gripper holding an object (GraspHold: its target follows its jaws, so position cannot show a lost grip)
          latches past StatusCorruptHoldS;
        - a holding joint latches once it is StatusCorruptHoldDriftRaw further from its hold point than when the streak
          began (or its hold point last changed), two frames in a row: a resting joint (a paused hold correction, a sag
          the correction is closing) is not a lost hold (review round 1 findings 9, 12).
        Missing position feedback is not judged here: it latches "Lost joint feedback" in _read_positions_locked, which
        every caller runs first (review round 1 finding 13)."""
        Now, Servo = time.monotonic(), self.servos[Name]
        # The reading that confirms nothing: the corrupted one, else the failed one (round 3 finding 3).
        Corrupt = next((Each for Each in (Again, Reading) if isinstance(Each, CorruptStatusReply)), None) or next(
            Each for Each in (Again, Reading) if isinstance(Each, Exception))
        Shown = next((Each for Each in (Reading, Again) if not isinstance(Each, Exception)), Corrupt)
        Streak = self.StatusCorruptStreaks.get(Name)
        if Streak is None or Now - Streak["LastSeen"] > StatusStreakGapS:
            Streak = self.StatusCorruptStreaks[Name] = {
                "Since": Now, "LastSeen": Now, "StartRaw": Servo.present_raw, "HoldRaw": None, "HoldTarget": None,
                "AwayFrames": 0, "FaultBits": None, "TorqueOffSince": None, "Reasserted": False, "ReassertRefusal": None}
            Register, Value, _, Details = self.StatusGlitchDetails(Corrupt if isinstance(Corrupt, CorruptStatusReply) else Shown)
            self.NoteProtectionGlitch(Name, Register, Value,
                                      "corrupted status reply read again; watched until it reads clean"
                                      if isinstance(Corrupt, CorruptStatusReply) else
                                      "fault reading paired with an unanswered one; watched until it reads clean",
                                      dict(Details, error=str(Again), first_error=str(Reading), present_raw=Servo.present_raw,
                                           target_raw=Servo.target_raw))
        Streak["LastSeen"] = Now
        Chain = self.StatusCorruptChains.get(Name)
        if Chain is None or Now - Chain["LastSeen"] > StatusCorruptChainGapS:
            Chain = self.StatusCorruptChains[Name] = {"Since": Now, "LastSeen": Now, "Frames": collections.deque()}
        Chain["LastSeen"] = Now
        Chain["Frames"].append((Now, True))
        while Chain["Frames"][0][0] < Now - StatusCorruptMaxS:
            Chain["Frames"].popleft()
        Recent = sum(1 for _, Each in Chain["Frames"] if Each)  # of the last StatusCorruptMaxS's frames, corrupted
        Frames = len(Chain["Frames"])
        if not self.torque_enabled or self.MotionFault:
            return None
        Lasted = Now - Streak["Since"]
        Chained = Now - Chain["Since"]
        # The readings that answered (a corrupted one answered too: its bits and Torque_Enable read before its telemetry).
        Answered = [Each for Each in (Reading, Again) if not isinstance(Each, Exception) or isinstance(Each, CorruptStatusReply)]
        AnsweredBits = [Each.Bits if isinstance(Each, CorruptStatusReply) else Each[0] for Each in Answered]
        Bits = 0
        for Each in AnsweredBits:
            Bits |= Each
        Details = {"error": str(Again), "first_error": str(Reading), "telemetry": getattr(Corrupt, "Telemetry", None),
                   "corrupt_s": round(Lasted, 2), "present_raw": Servo.present_raw, "target_raw": Servo.target_raw,
                   "start_raw": Streak["StartRaw"], "chain_s": round(Chained, 2),
                   "chain_frames": {"corrupt": Recent, "clean": Frames - Recent}}
        if Bits & (1 << 7):
            Why = self.StatusTorqueOff(Name, Streak, Now, Bits)
            if Why:
                self.LatchMotionFault(f"Servo protection/torque fault ({Name.replace('_', ' ')} torque unexpectedly off: {Why})",
                                      Joint=Name, Details=dict(Details, torque_off_s=round(Now - Streak["TorqueOffSince"], 2),
                                                               reasserted=Streak["Reasserted"]))
                return None
        elif AnsweredBits:
            Streak["TorqueOffSince"] = None  # Torque_Enable, read before the telemetry, read on
        # A fault bit read with telemetry a servo can report, in two frames of the streak: confirmed over time. Torque
        # (bit 7) is left to its own re-reads above.
        Plausible = next((Each for Each in (Again, Reading) if not isinstance(Each, Exception) and Each[0] & 0x7F), None)
        if Plausible is not None:
            if Streak["FaultBits"] == Plausible[0] & 0x7F:
                return Plausible[0] & 0x7F, Plausible[1]
            Streak["FaultBits"] = Plausible[0] & 0x7F
        if Lasted > StatusCorruptMaxS:
            self.LatchMotionFault(f"Cannot read {Name} protection/torque status: its replies read corrupted for {Lasted:.1f} s "
                                  f"(limit {StatusCorruptMaxS:g} s): {Corrupt}", Joint=Name, Details=Details)
            return None
        if Chained > StatusCorruptMaxS and 2 * Recent >= Frames:
            # Corrupted on most frames, a clean one between (review round 3 finding 2): the cap holds for that too.
            self.LatchMotionFault(f"Cannot read {Name} protection/torque status: its replies read corrupted on {Recent} "
                                  f"of its last {Frames} frames, a chain of {Chained:.1f} s "
                                  f"(limit {StatusCorruptMaxS:g} s): {Corrupt}", Joint=Name, Details=Details)
            return None
        if self.MotionRoute is not None or self.MotionDeadline:
            if Lasted > StatusCorruptHoldS:
                # A route has no hold point to judge by and must not carry on blind: hold where it is, torque on.
                self.HoldRouteKeepingStreaks(f"{Name} status replies read corrupted for {Lasted:.1f} s",
                                             Details=dict(Details, joint=Name))
            return None
        if Servo.GraspHold:
            if Lasted > StatusCorruptHoldS:
                self.LatchMotionFault(f"Cannot read {Name} protection/torque status for {Lasted:.1f} s while it holds an object "
                                      f"(its position cannot show a lost grip): {Corrupt}", Joint=Name, Details=Details)
            return None
        if Streak["HoldRaw"] is None or Streak["HoldTarget"] != Servo.target_raw:
            Streak.update(HoldRaw=Servo.present_raw, HoldTarget=Servo.target_raw, AwayFrames=0)
        Away = (self._circular_raw_distance(Servo.present_raw, Servo.target_raw)
                - self._circular_raw_distance(Streak["HoldRaw"], Servo.target_raw))
        Streak["AwayFrames"] = Streak["AwayFrames"] + 1 if Away > StatusCorruptHoldDriftRaw else 0
        if Streak["AwayFrames"] >= 2:
            self.LatchMotionFault(f"Cannot read {Name} protection/torque status and it lost hold: {Away} steps further from "
                                  f"its hold point than when its replies began reading corrupted: {Corrupt}", Joint=Name,
                                  Details=dict(Details, away_raw=Away, hold_start_raw=Streak["HoldRaw"]))
        return None

    def StatusTorqueOff(self, Name: str, Streak: dict[str, Any], Now: float, Bits: int) -> str | None:
        """A corrupted status pair read Name's torque off (bit 7). Torque_Enable is its own register, read before the
        telemetry, so corrupted telemetry never throws it away (review round 1 finding 1): it is read again on its own,
        twice. Read on: nothing more. Read off: the first time in the streak it is re-asserted, where that is safe
        (TorqueReassertRefusal), with a goal write at the joint's present position (a goal write energises these servos)
        and read once more. Why to latch, once it has stayed off on these re-reads for StatusTorqueOffConfirmS, else None.
        A servo that restarted (Lock 0 on its own re-reads) is never re-asserted (review round 2 finding 1): the goal write
        energised it, nothing restored its Lock, Torque_Limit or profile, and the next route tripped mid-move on the slow
        EEPROM replies of an open lock. It stays off, so it latches StatusTorqueOffConfirmS later, the arm still holding.
        Round 3: torque read off here is remembered (StatusRestartChecks) until its Lock reads 1, as another goal write can
        energise a restarted servo first (CheckRestarts, finding 1); and the re-assert's goal is the joint's position re-read
        and confirmed on its own (ConfirmedReassertRaw, finding 5), never one unchecked reading from the burst.
        A re-assert is a visible event (torque_reasserted, and state.protection.glitches)."""
        Reads = []
        for _ in range(2):
            try:
                Reads.append(int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
        if not Reads:
            return None  # unknown: read again next frame (StatusCorruptMaxS bounds it)
        if any(Reads):
            Streak["TorqueOffSince"] = None
            return None
        if Streak["TorqueOffSince"] is None:
            Streak["TorqueOffSince"] = Now
        # Off on its own re-reads: remembered until its Lock reads 1 (CheckRestarts), whatever energises it meanwhile
        # (review round 3 finding 1: a hold correction or a route's goal write did, and the restart was never latched).
        self.StatusRestartChecks.setdefault(Name, Now)
        if not Streak["Reasserted"]:
            Streak["Reasserted"] = True
            Servo = self.servos[Name]
            Refusal = self.TorqueReassertRefusal(Name, Bits)
            Raw = None
            if Refusal is None:
                self.StatusRestartChecks.pop(Name, None)  # its Lock read 1 on its own re-reads, twice: no restart
                Raw = self.ConfirmedReassertRaw(Name, Streak)
                if isinstance(Raw, str):
                    Refusal, Raw = Raw, None
            if Refusal is None:
                On = None
                try:
                    if Servo.GraspHold:
                        self.SqueezeGrasp(Servo, Raw % RESOLUTION)  # keeps the bounded squeeze on the object
                    else:
                        self.bus.write("Goal_Position", Name, Raw, normalize=False, num_retry=1)
                    On = int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    Refusal = f"the goal write failed: {Exc}"
                Note = (f"torque read off on its own re-reads, Lock 1 (no restart); goal written at its present position "
                        f"(re-read {Raw}), torque then read {'on' if On else 'unknown' if On is None else 'off'}")
                self.ProtectionGlitches.append({"servo": Name, "register": "Torque_Enable", "value": 0, "note": Note,
                                                "torque_after": On, "bits": Bits, "goal_raw": Raw, "at_s": time.time()})
                self.RecordBridgeEvent("torque_reasserted", f"{Name} {Note}", Name,
                                       {"present_raw": Servo.present_raw, "goal_raw": Raw, "torque_after": On, "bits": Bits})
                if On:
                    Streak["TorqueOffSince"] = None
                    return None
            Streak["ReassertRefusal"] = Refusal
        Off = Now - Streak["TorqueOffSince"]
        if Off < StatusTorqueOffConfirmS:
            return None
        Refusal = Streak["ReassertRefusal"]
        return (f"read off on its own re-reads for {Off:.1f} s, "
                + (f"not re-asserted: {Refusal}" if Refusal else "also after a goal write at its present position"))

    def TorqueOffRegisters(self, Name: str) -> dict[str, Any]:
        """Name's registers 0 to TorqueSnapshotRegisters - 1 as they read now, in one READ: the raw bytes, the reply's error
        byte and the named values (DecodeRegisters), or why they did not read ("error"; "unavailable" on a test bus
        without a block read). Read before a clean torque-off is re-asserted or latched, so nothing the bridge writes
        afterwards is in it. Never raises and writes nothing."""
        Read = getattr(self.bus, "ReadRegisters", None)
        if Read is None:
            return {"unavailable": "this bus has no block read"}
        try:
            Data, Error = Read(Name, 0, TorqueSnapshotRegisters, num_retry=1)
            return {"start": 0, "bytes": [int(Each) for Each in Data], "packet_error": int(Error),
                    "decoded": DecodeRegisters(Data, 0)}
        except Exception as Exc:
            return {"error": str(Exc)}

    def ReassertCleanTorqueOff(self, Name: str, First: tuple[int, dict[str, Any]], Confirmed: tuple[int, dict[str, Any]],
                               Latching: bool = False) -> str | None:
        """Name's torque read off on two status readings in a row, each with telemetry a servo reports (First, Confirmed:
        ReadServoStatus): a clean torque-off, which used to latch and coast every joint (TorqueReassertVersion). Its torque
        is re-asserted where that is safe. Returns None once it reads on again, else why it was not re-asserted: the
        caller then latches the fault as before, with that reason.

        Before any write the joint's registers 0-70 are read in one block (TorqueOffRegisters) and kept in the record,
        re-asserted or not. Re-asserted only when all of these hold:
        - the bridge is holding the arm: torque on by its own Hold, no latched fault or trip, no hand guiding, the link up
          (Coast, the emergency stop, a disconnect and hand guiding's Release turn torque off on purpose);
        - both readings are exactly "torque off": no unload, warning or unknown status bit, in the readings or in the last
          status packet (TorqueReassertRefusal);
        - Lock read 1 in both readings and on its own re-reads, twice (a restart leaves it 0; disable_torque writes 0);
        - no other fault is latching in this frame (Latching), and it is not the joint's third drop in
          TorqueReassertWindowS (a park drop, ParkDropSignature, counts toward TorqueParkReassertLimit instead,
          clean-reassert-v3);
        - the joint is not streaming and reads position mode (TorqueReassertRefusal), and its position, read again on its
          own twice, agrees with the frame's and lies within StatusCorruptHoldDriftRaw of its hold point
          (ConfirmedReassertRaw); a gripper in a grasp hold instead: its jaws came to rest on the open side of the
          frame's reading and its hold point, within GripperReboundMaxRaw (GripReboundRaw, clean-reassert-v2: the
          object pushes them open the moment the torque goes), its retained goal the hold's squeeze, written back;
        - its registers read, and the goal still in its register lies within StatusCorruptHoldDriftRaw of that position
          (a goal write energises these servos, so the first write below drives toward that goal for a moment).
        Then: Goal_Speed (the hold's profile, as _stop_slider_velocity_locked leaves it: 0 there would be full speed),
        Goal_Position at that confirmed position (a gripper holding an object keeps its bounded squeeze, SqueezeGrasp's
        goal), Torque_Enable 1, and Torque_Enable read back. Its hold point (target_raw) is left as it is, so the
        closed-loop hold corrects a sag as after any stop. A torque_reasserted record (diagnostic: never the latched
        fault's record), or torque_not_reasserted with the same details when it latches instead."""
        Servo = self.servos[Name]
        if (not self.torque_enabled or self.MotionFault or self.ProtectionTrip is not None or self.HandGuide is not None
                or not self.arm_connected or self.bus is None or self.SerialLinkLost()):
            return "the bridge is not holding the arm"
        Registers = self.TorqueOffRegisters(Name)
        Now = time.monotonic()
        Recent = self.TorqueReasserts.setdefault(Name, collections.deque())
        while Recent and Now - Recent[0] > TorqueReassertWindowS:
            Recent.popleft()
        Bits = First[0] | Confirmed[0]
        Locks = [Each[1].get("lock") for Each in (First, Confirmed)]
        # A drop right after the joint's park, its registers as the park left them (clean-reassert-v3): counted toward
        # TorqueParkReassertLimit, not TorqueReassertLimit. Every other check below is the same.
        Park = self.ParkDropSignature(Servo, Bits, [First[1], Confirmed[1]], Registers, Now)
        ParkRecent = self.TorqueParkReasserts.setdefault(Name, collections.deque())
        while ParkRecent and Now - ParkRecent[0] > TorqueReassertWindowS:
            ParkRecent.popleft()
        Why: str | None = None
        Raw: int | str | None = None
        # A gripper in a grasp hold that sprang open off its object (GripReboundRaw): its re-reads, kept in the record.
        Rebound, ReboundReads = False, []
        if Bits & sum(1 << Bit for Bit in FAULT_UNLOAD_BITS):
            Why = f"it reports a protection unload (status bits {Bits & 0x7F})"
        elif Bits != 1 << 7:
            Why = f"it also reports status bits {Bits & 0x7F}"
        elif any(Each == 0 for Each in Locks):
            Why = "its Lock reads 0: the servo restarted"
        elif any(Each != 1 for Each in Locks):
            Why = f"its Lock did not read 1 ({Locks})"
        elif Latching:
            Why = "another joint's fault latches in this frame"
        elif Park and len(ParkRecent) >= TorqueParkReassertLimit:
            Why = (f"its torque dropped right after its park {len(ParkRecent) + 1} times in {TorqueReassertWindowS:g} s "
                   f"(limit {TorqueParkReassertLimit})")
        elif not Park and len(Recent) >= TorqueReassertLimit:
            Why = (f"its torque dropped {len(Recent) + 1} times in {TorqueReassertWindowS:g} s "
                   f"(re-asserted {len(Recent)} times already)")
        elif "error" in Registers:
            # No write to a servo whose registers did not read just now: what it would be energised toward is not known.
            Why = f"its registers did not read ({Registers['error']})"
        else:
            Why = self.TorqueReassertRefusal(Name, Bits)
            Rebound = Why is None and Servo.name == GRIPPER_NAME and Servo.GraspHold
            if Why is None:
                # A gripper in a grasp hold: the jaws the object pushed open (GripReboundRaw, clean-reassert-v2).
                Raw = (self.GripReboundRaw(Servo, ReboundReads) if Rebound
                       else self.ConfirmedReassertRaw(Name, {"StartRaw": None, "HoldRaw": None}))
                if isinstance(Raw, str):
                    Why, Raw = Raw, None
            Retained = Registers.get("decoded", {}).get("Goal_Position")
            if Why is None and Retained is not None:
                # The first write (Goal_Speed) energises these servos toward the goal still in the register, for the
                # moment until the Goal_Position write lands: only when that goal is where the joint is, or, for a
                # gripper that sprang open off its object, the hold's own squeeze it is about to be written back to.
                Target = self.GraspSqueezeGoal(Servo, Raw) if Rebound else Raw
                Off = self._circular_raw_distance(Retained, Target)
                if Off > (StatusReassertAgreeRaw if Rebound else StatusCorruptHoldDriftRaw):
                    Why, Raw = (f"its goal register ({Retained}) is {Off} steps from its grasp's squeeze ({Target})" if Rebound
                                else f"its goal register ({Retained}) is {Off} steps from where it is ({Raw})"), None
        Speed = max(1, round(NORMAL_GOAL_SPEED * self.ActiveMotionSpeedPercent() / 100))
        Goal, On = Raw, None
        if Why is None:
            if Rebound:
                # Back onto the object at the hold's squeeze, with the grip's Torque_Limit still in its register.
                Goal = self.GraspSqueezeGoal(Servo, Raw)
            elif Servo.GraspHold:
                Closer = GRIPPER_GRASP_SQUEEZE_RAW if Servo.arc_inverted else -GRIPPER_GRASP_SQUEEZE_RAW
                Squeeze = self._clamp_raw(Servo, Raw % RESOLUTION + Closer)
                Goal = Raw + ((Squeeze - Raw % RESOLUTION + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)
            (ParkRecent if Park else Recent).append(Now)
            try:
                self.bus.write("Goal_Speed", Name, Speed, normalize=False, num_retry=1)
                self.bus.write("Goal_Position", Name, Goal, normalize=False, num_retry=1)
                self.bus.write("Torque_Enable", Name, 1, normalize=False, num_retry=1)
                On = int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                Why = f"a re-assert write or its read-back failed: {Exc}"
            else:
                if not On:
                    Why = ("its torque still reads off after Goal_Speed, Goal_Position at "
                           + ("its grasp's squeeze" if Rebound else "its present position") + " and Torque_Enable 1")
        Details = {"registers": Registers, "first": {"bits": First[0], **First[1]},
                   "confirmed": {"bits": Confirmed[0], **Confirmed[1]}, "present_raw": Servo.present_raw,
                   "target_raw": Servo.target_raw, "goal_raw": Goal, "goal_speed": Speed if Goal is not None else None,
                   "torque_after": On, "grasp_hold": Servo.GraspHold, "drops_in_window": len(Recent),
                   "park_signature": Park, "park_drops_in_window": len(ParkRecent), "park_limit": TorqueParkReassertLimit,
                   "parked_ms_ago": round((Now - Servo.ParkedAt) * 1000) if Servo.ParkedAt is not None else None,
                   "window_s": TorqueReassertWindowS, "timed_motion": self.TimedMotionActive(),
                   "last_write_ms_ago": round((time.perf_counter() - Servo.last_write_s) * 1000) if Servo.last_write_s else None,
                   "torque_reassert_version": TorqueReassertVersion,
                   **({"rebound": {"frame_raw": Servo.HardwareRaw if Servo.HardwareRaw is not None else Servo.present_raw,
                                   "reads": ReboundReads, "max_raw": GripperReboundMaxRaw}} if Rebound else {})}
        if Why is not None:
            self.RecordBridgeEvent("torque_not_reasserted", f"{Name} torque read off (a clean reading), not re-asserted: {Why}",
                                   Name, dict(Details, why=Why), Diagnostic=True)
            return Why
        Servo.last_write_s = time.perf_counter()
        Note = (f"torque read off twice in a row with clean telemetry, Lock 1 (no restart); re-asserted with Goal_Speed {Speed}, "
                + (f"Goal_Position at its grasp's squeeze ({Goal}: the jaws had sprung open to {ReboundReads[-1]} off the object) "
                   if Rebound else f"Goal_Position at its present position ({Goal}) ")
                + "and Torque_Enable 1; torque then read on")
        self.ProtectionGlitches.append({"servo": Name, "register": "Torque_Enable", "value": 0, "note": Note,
                                        "torque_after": On, "bits": Bits, "goal_raw": Goal, "at_s": time.time()})
        self.RecordBridgeEvent("torque_reasserted", f"{Name} {Note}", Name, Details, Diagnostic=True)
        return None

    def TorqueReassertRefusal(self, Name: str, Bits: int) -> str | None:
        """Why a torque read off may not be re-asserted with a goal write at Name's present position, or None. A goal write
        clears the servo's own protection unload, so never on a joint that reports one (as StopMotion), never without a
        fresh position, never into a stream (its own writes energise it) or outside position mode (a velocity-mode joint
        would resume its last speed), and only with Lock read 1 on its own re-reads, twice: Hold and connect close it on
        every joint, a restart (brown-out) opens it (Lock 0), and corrupted telemetry's own Lock (28 on 2026-10-22) is
        never used (review round 2 finding 1)."""
        Servo = self.servos[Name]
        UnloadMask = sum(1 << Bit for Bit in FAULT_UNLOAD_BITS)
        if not Servo.FeedbackOk:
            return "its position did not read"
        if Bits & UnloadMask or int(getattr(self.bus, "PacketFaults", {}).get(Name) or 0) & UnloadMask:
            return "it reports a protection unload"
        if Servo.command_raw is not None:
            return "it is streaming a command"
        try:
            Mode = self.bus.read("Operating_Mode", Name, normalize=False, num_retry=1)
        except Exception as Exc:
            self.RaiseIfSerialLinkLost(Exc)
            return f"its mode did not read: {Exc}"
        if Mode != OperatingMode.POSITION.value:
            return "it is not in position mode"
        Locks = []
        for _ in range(2):
            try:
                Locks.append(int(self.bus.read("Lock", Name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
        if Locks and all(Each == 0 for Each in Locks):
            return f"its Lock read 0 on its own re-reads ({len(Locks)}): the servo restarted"
        if len(Locks) < 2 or any(Each != 1 for Each in Locks):
            return f"its Lock did not read 1 on its own re-reads ({Locks or 'no reply'})"
        return None

    def ConfirmedReassertRaw(self, Name: str, Streak: dict[str, Any]) -> int | str:
        """The goal for re-asserting Name's torque: its Present_Position read again on its own, twice, or why it did not
        confirm (review round 3 finding 5: one corrupted position read in the burst, 28 on a pan at 3479, was written as
        the goal and drove the joint 645 steps). Both re-reads must agree with each other and with the frame's reading
        within StatusReassertAgreeRaw, and lie within StatusCorruptHoldDriftRaw of where the streak began, its hold
        point or its target. Returns the last re-read (the encoder's raw value, turns included)."""
        Servo = self.servos[Name]
        Reads = []
        for _ in range(2):
            try:
                Reads.append(int(self.bus.read("Present_Position", Name, normalize=False, num_retry=1)))
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                return f"its position did not confirm (a re-read failed: {Exc})"
        Frame = Servo.HardwareRaw if Servo.HardwareRaw is not None else Servo.present_raw
        Apart = max(self._circular_raw_distance(A, B) for A, B in ((Reads[0], Reads[1]), (Reads[0], Frame), (Reads[1], Frame)))
        if Apart > StatusReassertAgreeRaw:
            return f"its position did not confirm (read {Frame}, re-read {Reads[0]} and {Reads[1]})"
        Known = [Each for Each in (Streak["StartRaw"], Streak["HoldRaw"], Servo.target_raw) if Each is not None]
        Off = min(self._circular_raw_distance(Reads[-1], Each) for Each in Known) if Known else 0
        if Off > StatusCorruptHoldDriftRaw:
            return f"its position did not confirm ({Reads[-1] % RESOLUTION} is {Off} steps from where it held)"
        return Reads[-1]

    def GraspSqueezeGoal(self, Servo: ServoRuntime, Raw: int) -> int:
        """The goal a gripper in a grasp hold squeezes its object with (SqueezeGrasp's: its hold point, target_raw, that many
        steps more closed), in Raw's turn."""
        Steps = getattr(self, "GraspSqueezeRaw", GRIPPER_GRASP_SQUEEZE_RAW)
        Squeeze = self._clamp_raw(Servo, Servo.target_raw % RESOLUTION + (Steps if Servo.arc_inverted else -Steps))
        return Raw + ((Squeeze - Raw % RESOLUTION + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)

    def GripReboundRaw(self, Servo: ServoRuntime, Reads: list[int]) -> int | str:
        """A gripper in a grasp hold whose torque dropped cleanly (clean-reassert-v2): where its jaws came to rest after
        the object and the soft pads pushed them open, or why that did not confirm. Its Present_Position read on its own
        twice, agreeing within StatusReassertAgreeRaw (one more pair where the first still moved: the jaws settling), the
        last of them on the open side of the frame's reading and of its hold point (target_raw), within
        GripperReboundMaxRaw of both (StatusReassertAgreeRaw of slack toward closed). A jaw that moved toward closed, or
        farther open than that, or never read still, is not this rebound: it latches as ConfirmedReassertRaw's would.
        Reads receives every re-read, for the record."""
        Name = Servo.name
        for _ in range(2):
            Pair = []
            for _ in range(2):
                try:
                    Pair.append(int(self.bus.read("Present_Position", Name, normalize=False, num_retry=1)))
                except Exception as Exc:
                    self.RaiseIfSerialLinkLost(Exc)
                    return f"its position did not confirm (a re-read failed: {Exc})"
            Reads.extend(Pair)
            if self._circular_raw_distance(Pair[0], Pair[1]) <= StatusReassertAgreeRaw:
                break
        else:
            return f"its position did not confirm (the jaws did not settle: re-read {', '.join(map(str, Reads))})"
        Last = Reads[-1]
        Opening = -1 if Servo.arc_inverted else 1  # closing lowers the raw value unless the arc is inverted
        Frame = Servo.HardwareRaw if Servo.HardwareRaw is not None else Servo.present_raw
        for Reference, Words in ((Frame, "the frame's reading"), (Servo.target_raw, "its grasp hold point")):
            Opened = Opening * ((Last % RESOLUTION - Reference % RESOLUTION + RESOLUTION // 2) % RESOLUTION - RESOLUTION // 2)
            if Opened < -StatusReassertAgreeRaw:
                return (f"its position did not confirm (re-read {Last % RESOLUTION}, {-Opened} steps more closed than "
                        f"{Words} {Reference % RESOLUTION}: not the jaws springing open off the object)")
            if Opened > GripperReboundMaxRaw:
                return (f"its position did not confirm (re-read {Last % RESOLUTION}, {Opened} steps more open than {Words} "
                        f"{Reference % RESOLUTION}, past the {GripperReboundMaxRaw} a grasp's rebound may take)")
        return Last

    def ReadServoStatus(self, Name: str) -> tuple[int, dict[str, Any]]:
        """One reading of Name's status: Hardware_Error_Status, bit 7 set for torque reading off while it should be on, and,
        when that shows anything, the telemetry its fault record keeps (load, supply, temperature, Lock: 0 after a restart).
        Raises when a read fails, or CorruptStatusReply when that telemetry is one no servo reports or did not read in full
        (a fault reading whose telemetry failed passed as plausible and latched: review round 1 finding 8)."""
        # One retry, as for position feedback: a single dropped packet is not a lost servo.
        Bits = int(self.bus.read("Hardware_Error_Status", Name, normalize=False, num_retry=1))
        TorqueOn = bool(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
        if self.torque_enabled and not TorqueOn:
            Bits |= 1 << 7
        Telemetry: dict[str, Any] = {}
        if Bits:
            Missing = None
            for Key, Register in (("load", "Present_Load"), ("voltage_dv", "Present_Voltage"),
                                  ("temperature_c", "Present_Temperature"), ("lock", "Lock")):
                try:
                    Telemetry[Key] = int(self.bus.read(Register, Name, normalize=False, num_retry=0))
                except Exception as Exc:
                    Missing = f"telemetry that did not read in full ({Register}: {Exc})"
                    break
            Impossible = self.ServoTelemetryImpossible(Telemetry) or Missing
            if Impossible:
                raise CorruptStatusReply(f"{Name} status {Bits} came with {Impossible}", Bits, Telemetry)
        return Bits, Telemetry

    @staticmethod
    def ServoTelemetryImpossible(Telemetry: dict[str, Any]) -> str | None:
        """What in a status reading's telemetry no servo can report, or None (ServoLoadMaximum, ServoVoltageRangeDv,
        ServoHotC). The real readings on record are 27-38 C at about 8.9 V; every "torque unexpectedly off" since
        2026-09-28 came with 89-90 C and 0-5.6 V or 15.2 V, and a load with bits over the register's range. A supply
        over the 14.0 V rating is not impossible: a servo reports up to 25.5 V, and a wrong power supply is a real fault."""
        Load, Volts, Celsius = Telemetry.get("load"), Telemetry.get("voltage_dv"), Telemetry.get("temperature_c")
        if Load is not None and abs(Load) > ServoLoadMaximum:
            return f"load {Load}, beyond the register's 0-{ServoLoadMaximum}"
        if Volts is not None and Celsius is not None and Volts < ServoVoltageRangeDv[0] and Celsius >= ServoHotC:
            return f"supply {Volts / 10:.1f} V at {Celsius} C"
        return None

    @staticmethod
    def StatusGlitchDetails(Reading: tuple[int, dict[str, Any]] | Exception) -> tuple[str, Any, str, dict[str, Any]]:
        """NoteProtectionGlitch's register, value, note and details for a status reading the re-read contradicted."""
        if isinstance(Reading, Exception) and not isinstance(Reading, CorruptStatusReply):
            Register = next((Each for Each in ("Hardware_Error_Status", "Torque_Enable") if Each in str(Reading)), "Hardware_Error_Status")
            return Register, None, "failed read; the re-read answered clean", {"error": str(Reading)}
        Bits, Telemetry = (Reading.Bits, Reading.Telemetry) if isinstance(Reading, Exception) else Reading
        Register, Value = ("Torque_Enable", 0) if Bits == 1 << 7 else ("Hardware_Error_Status", Bits & 0x7F)
        Note = f"{'torque read off' if Bits & (1 << 7) else f'status bits {Bits}'}; the re-read answered clean"
        return Register, Value, Note, {"bits": Bits, **Telemetry,
                                       **({"impossible": str(Reading)} if isinstance(Reading, Exception) else {})}

    def LatchServoFaults(self, Unload: list[str], Faults: list[dict[str, Any]]) -> None:
        if Unload and not self.MotionFault:
            Reason = f"Servo protection/torque fault ({', '.join(Unload)})"
            # A confirmed overload or overcurrent is the servo's own protection against a joint that cannot move: it must be
            # acknowledged before the next move (RequireTripAcknowledgement), which names the joint and where it stopped.
            Blocked = [Fault for Fault in Faults if set(Fault.get("unload", ())) & set(MechanicalTripCauses)]
            for Fault in Blocked:
                Name, Servo = Fault["servo"], self.servos[Fault["servo"]]
                Cause = "/".join(Each for Each in Fault["unload"] if Each in MechanicalTripCauses)
                self.RequireTripAcknowledgement(Name, Cause, f"{Name} {Cause}: its servo's {Cause} protection tripped",
                                                {"bits": Fault.get("bits"), "load": Fault.get("load"),
                                                 "voltage_dv": Fault.get("voltage_dv"), "temperature_c": Fault.get("temperature_c"),
                                                 "present_raw": Servo.present_raw, "target_raw": Servo.target_raw})
            # Stop every stream: a partly limp arm plus live velocity commands is
            # exactly how it fell and then lurched back into motion.
            self.LatchMotionFault(Reason, Joint=(Blocked or Faults)[0]["servo"],
                                  Details={"faults": Faults, **({"cause": self.TripsToAcknowledge[Blocked[0]["servo"]]["cause"],
                                                                 "acknowledge": "required"} if Blocked else {})})
            if Blocked:
                self.NoteTripAcknowledgement()

    def RequireTripAcknowledgement(self, Joint: str, Cause: str, Reason: str, Details: dict[str, Any] | None = None) -> None:
        """A confirmed stall or overload/overcurrent on Joint: no motion starts until it is acknowledged (clear_fault) or the
        arm is reconnected (MotionPreflight). Called before the trip latches, while the joint's target is still the move's.
        A one-off corrupted reading never gets here: only readings the protection rules confirmed."""
        Servo = self.servos[Joint]
        Where = (f"{Joint.replace('_', ' ')} stopped at raw {Servo.present_raw}" +
                 (f", short of its target {Servo.target_raw}" if Servo.target_raw != Servo.present_raw else ""))
        self.TripsToAcknowledge[Joint] = {"joint": Joint, "cause": Cause, "reason": Reason, "where": Where,
                                          "present_raw": Servo.present_raw, "target_raw": Servo.target_raw,
                                          "at_s": time.time(), **({"details": Details} if Details else {})}

    def TripAcknowledgementText(self) -> str | None:
        """What is waiting to be acknowledged, in plain words, or None."""
        if not self.TripsToAcknowledge:
            return None
        Trips = "; ".join(f"{Trip['joint'].replace('_', ' ')} {Trip['cause']} ({Trip['where']})"
                          for Trip in self.TripsToAcknowledge.values())
        return (f"{Trips}. Check it can move freely, then press Clear fault (or reconnect the arm) before moving again: "
                "the same move would push it into the same block")

    def NoteTripAcknowledgement(self) -> None:
        """The trip's status says what must happen before the next move."""
        Text = self.TripAcknowledgementText()
        if Text and Text not in self.status:
            self.status = f"{self.status}. Acknowledge: {Text}"

    def AcknowledgeTrips(self, By: str = "clear_fault") -> tuple[bool, str]:
        """clear_fault: the stalls and overloads waiting for acknowledgement are acknowledged; motion may start again (the
        rest of MotionPreflight still applies: Hold after a coast, a latched fault, fresh feedback). Never moves anything."""
        with self.lock:
            if not self.TripsToAcknowledge:
                return True, "No stall or overload waiting to be acknowledged"
            Trips = list(self.TripsToAcknowledge.values())
            self.TripsToAcknowledge.clear()
            Names = ", ".join(Trip["joint"].replace("_", " ") for Trip in Trips)
            Text = f"Acknowledged {Names} {'/'.join(dict.fromkeys(Trip['cause'] for Trip in Trips))}" + (
                " by reconnecting the arm" if By == "reconnect" else "") + (
                "; press Hold before moving" if self.arm_connected and not self.torque_enabled and By != "reconnect" else "")
            self.RecordBridgeEvent("trip_acknowledged", Text, Trips[0]["joint"],
                                   {"by": By, "trips": [{Key: Trip[Key] for Key in ("joint", "cause", "reason", "present_raw",
                                                                                    "target_raw", "at_s")} for Trip in Trips]},
                                   Diagnostic=True)
            if By != "reconnect":
                self.status = Text
            return True, Text

    def connect(self, port: str) -> tuple[bool, str]:
        port = str(port or "").strip()
        if not port:
            return False, "Select a serial port first"

        with self.lock:
            if self.arm_connected and port and _NormalizePort(self.port) == _NormalizePort(port):
                if self.SerialLinkLost():
                    # The supervisor is already reopening this port; try once more right now.
                    self.SerialLink.LastAttempt = 0.0
                    self.ServiceSerialLink()
                    return not self.SerialLinkLost(), self.status
                return True, f"Arm already connected on {self.port}"
            AbandonedHolding = None
            if self.arm_connected and self.SerialLinkLost():
                # The old port is gone (the adapter came back under another name, or moved).
                # Nothing can be sent through it: let its dead handle go. A latched torque-off
                # carries over and is completed on the new port below.
                Old = self.bus
                self.RecordBridgeEvent("serial_link_abandoned", f"Gave up on {self.port} for {port}: {Old.PortLost}",
                                       Details={"serial_link": self.SerialLinkCounts()})
                if self.torque_enabled and not self.ProtectionTrip:
                    AbandonedHolding = self.port  # its servos may still hold: see the connect failure below
                self.bus, self.torque_enabled, self.SerialLink.Down = None, False, False
                try:
                    Old.disconnect(disable_torque=False)
                except Exception:
                    pass
            if self.arm_connected:
                # A real port switch, not a spelling variant: coast first.
                Ok, Message = self.disconnect(disable_torque=True)
                if not Ok:
                    return False, Message
            bus = _make_bus(port)
            try:
                bus.connect()
            except Exception as exc:
                self.bus = None
                self.port = ""
                self.torque_enabled = False
                self.status = f"Connect failed: {exc}"
                if AbandonedHolding:
                    # Nothing has reached the servos behind the abandoned port since they were
                    # holding: keep their torque-off pending, so Emergency stop cannot claim a
                    # coast and the next connect sends it.
                    self.AutoCoast(f"Gave up on {AbandonedHolding} while the arm was holding, and connect on {port} "
                                   f"failed: {exc}", Kind="motion_fault")
                return False, self.status

            self.bus = bus
            self.port = port
            # The USB serial of the adapter it opened (None: a port Windows does not list, as a test's): a lost link is
            # reopened on that adapter, wherever it comes back (ReopenTarget).
            self.ConnectedSerial = next((Each["serial_number"] for Each in ArmPorts.ListPorts(self.ArmsConfig)
                                         if ArmPorts.NormalizePort(Each["device"]) == ArmPorts.NormalizePort(port)), None)
            self.torque_enabled = False
            self.SerialLink.Down = False
            self.SerialLink.Note = None

            try:
                return self._FinishConnect(bus, port)
            finally:
                # The first control frame after connect measures its heartbeat from here. Connect holds the lock
                # for bus.connect and configure_motors (about 90 transactions, 12 of them EEPROM writes), and the arm
                # can come out of it holding (the Goal_Position seeds energise it): a connect over 0.75 s tripped the
                # heartbeat on that first frame and dropped an arm that was holding (2026-10-07 audit H4). The
                # moving-state limit is untouched: nothing is commanded at the end of a connect.
                self.last_refresh_s = time.monotonic()
                self.HeldStillAtFrameEnd = ({Name: Servo.present_raw for Name, Servo in self.servos.items()}
                                            if self.ArmHoldsStill() and not self.SerialLinkLost() else None)

    def _FinishConnect(self, bus, port: str) -> tuple[bool, str]:
        """Connect's work on its new, open bus: motor profiles, persistent data, fresh positions, the torque state
        and a pending torque-off. Called with the lock, from connect only."""
        def LinkDropped() -> bool:
            """The link dropped during connect, after the Goal_Position seeds that energise joints.

            Their torque-off is latched and sent the moment the link returns, instead of the
            joints holding unsupervised behind a failed connect.
            """
            if not self.SerialLinkLost():
                return False
            self.AutoCoast(f"Connect on {port} could not be completed: the USB serial link to the arm dropped",
                           Kind="motion_fault")
            return True

        try:
            bus.configure_motors()
            self.GripStrength = None  # (configure_motors wrote every joint's full Torque_Limit)
        except Exception as Exc:
            if LinkDropped():
                return False, self.status
            self.MotionFault = f"Motor profile setup failed: {Exc}"
            self.RecordBridgeEvent("motion_fault", self.MotionFault, Details={"error": str(Exc), "port": port})
            self.status = self.MotionFault
            return False, self.status
        self._reload_persistent_data()
        for servo in self.servos.values():
            servo.gui_angle_raw = None
        if not self._read_positions_locked():
            if LinkDropped():
                return False, self.status
            self.MotionFault = "Connection has incomplete joint feedback"
            Missing = [Name for Name in MOTOR_NAMES if not self.servos[Name].FeedbackOk]
            self.RecordBridgeEvent("motion_fault", self.MotionFault, Missing[0] if Missing else None,
                                   {"missing": Missing, "port": port})
            return False, self.MotionFault
        # Fresh connection: bookkeeping follows the live arm, never a stale
        # target from before a refresh/coast sag. Otherwise the next Hold or
        # move would drive toward a ghost. Where it is, inside its limits or
        # not: a clamped target is a move nobody planned (audit H3).
        for Servo in self.servos.values():
            Servo.target_raw = Servo.present_raw
            Servo.command_raw = None
            Servo.command_speed = 0
            Servo.homing = False
            Servo.Holding = False
        try:
            TorqueStates = []
            LastExc: Exception | None = None
            for _ in range(3):
                try:
                    TorqueStates = [bool(bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
                                    for Name in MOTOR_NAMES]
                    LastExc = None
                    break
                except Exception as Exc:
                    LastExc = Exc
            if LastExc is not None:
                raise LastExc
            self.torque_enabled = all(TorqueStates)
            if any(TorqueStates) and not all(TorqueStates):
                # Takeover after an unclean handoff (killed bridge process,
                # tripped servo): normalize by coasting everything instead of
                # latching. Re-Hold still refuses while a hardware fault bit
                # persists, so no protection is bypassed.
                try:
                    bus.disable_torque(num_retry=1)
                except Exception:
                    pass
                TorqueStates = [bool(bus.read("Torque_Enable", Name, normalize=False, num_retry=1))
                                for Name in MOTOR_NAMES]
                self.torque_enabled = all(TorqueStates)
                if any(TorqueStates):
                    self.LatchMotionFault("Joint torque state did not normalize after connection",
                                          Details={"torque_on": [Name for Name, On in zip(MOTOR_NAMES, TorqueStates) if On]})
                    return False, self.status
        except Exception as Exc:
            if LinkDropped():
                return False, self.status
            self.MotionFault = f"Cannot verify joint torque: {Exc}"
            self.RecordBridgeEvent("motion_fault", self.MotionFault, Details={"error": str(Exc), "port": port})
            return False, self.MotionFault
        angles = self._current_ik_angles()
        self.target_cm = forward_tip_position(self.arm_geometry, angles)
        self.target_wrist_pitch_deg = wrist_tip_pitch_degrees(self.arm_geometry, angles)
        self.elbow_mode = self._current_elbow_branch(angles)
        if self.TripsToAcknowledge:
            self.AcknowledgeTrips("reconnect")
        self.status = f"Connected on {port}"
        Trip = self.ProtectionTrip
        if Trip and not Trip["coast_confirmed"]:
            # A latched torque-off that never reached the servos (the serial link dropped,
            # or the arm was disconnected first) completes now, and says so. It used to
            # happen silently on the first frame after connect: the arm just dropped.
            self.VerifyProtectionCoast()
            Confirmed = self.ProtectionTrip["coast_confirmed"]
            self.status = (f"Connected on {port} and sent the torque-off pending since: {Trip['reason']}. "
                           + ("All motors coasting: support the arm, then press Hold." if Confirmed
                              else "TORQUE-OFF still UNCONFIRMED: " + ", ".join(self.ProtectionTrip["unconfirmed"])))
            self.RecordBridgeEvent("pending_coast_sent", self.status, Details={"coast_confirmed": Confirmed, "port": port})
            return Confirmed, self.status
        return True, self.status

    def disconnect(self, disable_torque: bool = True) -> tuple[bool, str]:
        if disable_torque:
            return self.emergency_stop(Reason="Arm disconnected (coast)")
        with self.lock:
            self.EndHandGuide("teardown", "Arm disconnected", Release=False)  # (disconnected holding, as asked)
            self.EndStatusStreaks()
            bus = self.bus
            if self.MotionRoute is not None:
                self.RecordBridgeEvent("motion_abort", "Arm disconnected without coasting")
            self.MotionRoute = None
            self.ClearRouteScene()
            self.CalibrationPrepareToken = None
            self.MotionEpoch += 1
            self.bus = None
            self.torque_enabled = False
            self.SerialLink.Down = False
            for servo in self.servos.values():
                servo.command_raw = None
                servo.command_speed = 0
                servo.homing = False
                servo.Holding = servo.GraspHold = False
            if bus is not None:
                try:
                    bus.disconnect(disable_torque=disable_torque)
                except Exception:
                    pass
            self.status = "Arm disconnected"
            return True, self.status

    def emergency_stop(self, Reason: str = "Emergency shutoff") -> tuple[bool, str]:
        """Coast and disconnect. Reason names the caller in the record of an interrupted motion.

        Never reports a coast that did not reach the servos. A lost serial port is reopened
        first; if it stays gone the arm stays attached with the coast latched, and the link
        supervisor (ServiceSerialLink) sends it the moment the port returns.
        """
        with self.lock:
            self.EndHandGuide("teardown", Reason)
            self.EndStatusStreaks()
            if self.MotionRoute is not None:
                self.RecordBridgeEvent("motion_abort", Reason)
            self.MotionEpoch += 1
            self.CalibrationPlans.clear()
            self.CalibrationActive = False
            self.CalibrationPrepareToken = None
            self.MotionRoute = None
            self.ClearRouteScene()
            self.MotionDeadline = 0
            Errors = []
            bus = self.bus
            self.torque_enabled = False

            for servo in self.servos.values():
                servo.command_raw = None
                servo.command_speed = 0
                servo.homing = False
                servo.Holding = servo.GraspHold = False
                servo.target_raw = servo.present_raw

            Trip = self.ProtectionTrip
            if bus is None:
                self.port = ""
                if Trip and not Trip["coast_confirmed"]:
                    # It used to answer "coast and disconnected" here although nothing reached a servo.
                    self.status = (f"No arm connection, and the torque-off pending since \"{Trip['reason']}\" never reached "
                                   "the servos: they may still be holding. Connect the arm to send it, and support the arm.")
                    return False, self.status
                self.status = "Emergency shutoff - coast and disconnected"
                return True, self.status

            def Reopened() -> bool:
                if not self.SerialLink.Down:
                    self.BeginSerialOutage(Latch=False)
                self.SerialLink.LastAttempt = time.monotonic()
                self.SerialLink.Attempts += 1
                return self.ReopenOnThisArm()  # never on another arm's adapter: its coast is not this one's to send

            if self.SerialLinkLost():
                Reopened()
            if bus.is_connected and not self.SerialLinkLost():
                self.StopSpeedsBeforeTorqueOff(bus)
                try:
                    bus.disable_torque(num_retry=0)
                except Exception as Exc:
                    # The port failed during the torque-off itself: a fresh handle and one more try.
                    if self.SerialLinkLost() and Reopened():
                        try:
                            bus.disable_torque(num_retry=0)
                        except Exception as Again:
                            Errors.append(str(Again))
                    else:
                        Errors.append(str(Exc))
                if not Errors and not self.SerialLinkLost():
                    # Read the torque-off back, as VerifyProtectionCoast does: a write acknowledgement is not a
                    # coast (2026-10-07 audit L4). One more torque-off for any joint still on or silent.
                    Still = self.TorqueStillOn(bus)
                    if Still:
                        try:
                            bus.disable_torque(num_retry=1)
                        except Exception:
                            pass
                        Still = self.TorqueStillOn(bus)
                    if Still:
                        Errors.append("torque still on, or not read back, on " + ", ".join(Still))
            if self.SerialLinkLost():
                # Nothing reaches the servos. Stay attached with the coast latched: the link
                # supervisor reopens the port and sends it the moment the port returns.
                self.AutoCoast(f"{Reason}: torque-off not sent, the USB serial link to the arm is down", Kind="motion_fault")
                return False, self.status
            if self.SerialLink.Down:
                self.EndSerialOutage(f"USB serial link dropped for {self.SerialLinkDownSeconds():.1f} s; "
                                     "reconnected to send the emergency stop")

            self.bus = None
            self.port = ""
            try:
                bus.disconnect(disable_torque=False)
            except Exception:
                pass
            if Errors:
                self.status = "Emergency torque-off unconfirmed: " + "; ".join(Errors)
                self.MotionFault = self.status
                # Kept latched, so the next connect sends it and no later press claims a coast.
                if not Trip or Trip["coast_confirmed"]:
                    self.ProtectionTrip = {"reason": self.status, "at_s": time.time(), "coast_confirmed": False,
                                           "unconfirmed": list(MOTOR_NAMES)}
                self.RecordBridgeEvent("motion_fault", self.status, Details={"errors": Errors})
                return False, self.status
            if Trip and not Trip["coast_confirmed"]:
                # Every servo acknowledged its torque-off: the latched coast is done.
                Trip.update(coast_confirmed=True, unconfirmed=[])
            self.status = "Emergency shutoff - coast and disconnected"
            return True, self.status

    def JointsOutsideLimits(self) -> list[str]:
        """The joints whose measured position is outside their slider limits (hand-posed, or the limits moved)."""
        return [Name for Name, Servo in self.servos.items() if not self._contains_raw(Servo, Servo.present_raw)]

    def OutsideLimitsNote(self) -> str:
        """"; elbow flex is outside its joint limits, ..." for the status, or "" when every joint is inside its own."""
        Outside = [Name.replace("_", " ") for Name in self.JointsOutsideLimits()]
        if not Outside:
            return ""
        One = len(Outside) == 1
        return (f"; {', '.join(Outside)} {'is' if One else 'are'} outside {'its' if One else 'their'} joint limits, held where "
                f"{'it stands' if One else 'they stand'}: move {'it' if One else 'them'} back into range with "
                f"{'its slider' if One else 'their sliders'} (a checked move)")

    @staticmethod
    def TorqueStillOn(Bus) -> list[str]:
        """The joints whose Torque_Enable reads on, or does not read at all (each read retried once)."""
        Still = []
        for Name in MOTOR_NAMES:
            try:
                if int(Bus.read("Torque_Enable", Name, normalize=False, num_retry=1)):
                    Still.append(Name)
            except Exception:
                Still.append(Name)
        return Still

    def toggle_torque(self, Enable: Any = None) -> tuple[bool, str]:
        """Hold (torque on) or Coast (torque off). Enable, when a bool, says which the user pressed: the command
        then means that state, not a toggle, so it can be handled ahead of a queued or planning command without
        a second press undoing the first (2026-10-07 audit M2). Hold pressed while holding stops a motion and holds."""
        with self.lock:
            if isinstance(Enable, bool) and Enable == self.torque_enabled and self.arm_connected and not self.SerialLinkLost():
                if Enable and (self.MotionInProgress() or self.RouteResumePending()):  # (a held route is not carried on)
                    return self.StopMotion("Hold pressed: motion stopped, holding where it is")
                self.status = "Torque already on: holding" if Enable else "Torque already off: coasting"
                if not Enable and self.PeerCoast is not None:
                    # Coast pressed while it coasts for the other arm's close pass: it stays coasting, as pressed (no
                    # Hold when that move ends: ServicePeerCoast).
                    self.PeerCoast = None
                return True, self.status
            # Hold (torque on from coasting) never on an arm whose servo offsets are not 0 (HoldBlock): its corrections
            # would jump a joint by the offset. Coast, and Hold pressed while holding (a stop), are never refused here.
            Block = self.HoldBlock() if Enable is True or (Enable is None and not self.torque_enabled) else None
            if Block:
                self.status = Block
                return False, Block
            if not self.arm_connected or self.bus is None:
                self.status = "Connect Arm before enabling torque"
                return False, self.status
            if self.SerialLinkLost():
                if self.torque_enabled:
                    # Coast requested: latch it, so torque-off is sent the moment the link returns.
                    self.AutoCoast("Coast requested while the USB serial link to the arm was down")
                    return False, self.status
                # Hold re-arms only from fresh reads of every joint, which need the link.
                return False, "Cannot enable Hold: " + self.SerialLinkDownText()
            Action = "Coast" if self.torque_enabled else "Hold"
            try:
                self.MotionEpoch += 1
                self.EndStatusStreaks()
                if self.torque_enabled:
                    Guiding = self.HandGuide is not None
                    self.EndHandGuide("teardown", "Coast pressed")
                    if Guiding:
                        # Every joint was just released: StopMotion's hold writes would energise them all again first.
                        # Guiding left nothing else to stop (it starts with no route, stream or plan, and refuses them).
                        self.CalibrationPlans.clear()
                        self.CalibrationActive = False
                        self.MotionDeadline = 0.0
                        self.MotionRoute = None
                        self.ClearRouteScene()
                        for Servo in self.servos.values():
                            Servo.homing = Servo.Holding = Servo.GraspHold = False
                            Servo.target_raw = Servo.present_raw
                    else:
                        # Its parks come just before the torque-off: none re-asserts a drop (ReassertParkTorqueOff).
                        self.CoastRequested = True
                        try:
                            self.StopMotion("Coasting", KeepGrasp=False)
                        finally:
                            self.CoastRequested = False
                    self.bus.disable_torque(num_retry=1)
                    self.torque_enabled = False
                    for servo in self.servos.values():
                        servo.command_raw = None
                        servo.command_speed = 0
                    self.status = "Torque off"
                else:
                    # Point every joint at where it physically is and arm the
                    # motion profile BEFORE energising. Two reasons: torque was
                    # being enabled against whatever Goal_Position happened to
                    # be left over, which for a joint that had been in velocity
                    # mode is raw 0, and with Goal_Speed still 0 the servo would
                    # not drive to its goal at all — so Hold felt soft and the
                    # arm could be pushed around against light resistance.
                    if not self._read_positions_locked():
                        raise RuntimeError("Cannot enable Hold without fresh positions from every joint")
                    if self.ProtectionTrip:
                        self.VerifyProtectionCoast()
                        if not self.ProtectionTrip["coast_confirmed"]:
                            raise RuntimeError("Cannot rearm: torque-off is still unconfirmed")
                    self.CheckMotorProtection(BeforeArm=True)
                    for Name in MOTOR_NAMES:
                        Bits = int(self.bus.read("Hardware_Error_Status", Name, normalize=False, num_retry=1))
                        if Bits:
                            raise RuntimeError(f"Resolve {Name} hardware fault {Bits} before enabling Hold")
                    if self.HandGuideAccelerationDirty:
                        for Name in MOTOR_NAMES:
                            self.bus.write("Acceleration", Name, NORMAL_ACCELERATION, normalize=False, num_retry=1)
                        self.HandGuideAccelerationDirty = False
                    Wrist = self.servos["wrist_roll"]
                    Left = Wrist.range_max if Wrist.arc_inverted else Wrist.range_min
                    Right = Wrist.range_min if Wrist.arc_inverted else Wrist.range_max
                    # Firmware has one contiguous interval. The GUI wrist arc
                    # crosses encoder zero, so its exclusion is enforced by the
                    # bridge instead of the old, opposite narrow firmware window.
                    Minimum, Maximum = (0, RESOLUTION - 1) if Left > Right else (Left, Right)
                    self.bus.SetPositionRangeWhileCoasting("wrist_roll", Minimum, Maximum)
                    # Every joint holds exactly where it is, also one hand-posed past its slider limit: Hold used to
                    # drive such a joint back to the limit at up to 160 steps/s, with no collision check and no size
                    # limit (2026-10-07 audit H3). Bringing it back into range is an explicit, checked move.
                    for name in MOTOR_NAMES:
                        servo = self.servos[name]
                        servo.command_raw = None
                        servo.command_speed = 0
                        servo.homing = False
                        servo.target_raw = servo.present_raw
                        self._stop_slider_velocity_locked(servo, hold_target=False, num_retry=1)
                    self.bus.enable_torque(num_retry=1)
                    self.GripStrength = None  # (enable_torque wrote every joint's full Torque_Limit)
                    Off = [Name for Name in MOTOR_NAMES
                           if not int(self.bus.read("Torque_Enable", Name, normalize=False, num_retry=1))]
                    if Off:
                        try:
                            self.bus.disable_torque(num_retry=0)
                        except Exception:
                            pass
                        raise RuntimeError(f"Torque did not engage on: {', '.join(Off)}")
                    # Closed-loop hold: arm a stream at each hold point so the
                    # 30 Hz loop drives back any gravity droop (e.g. shoulder
                    # lift sag during the enable inrush) instead of leaving the
                    # joints on a one-shot goal nobody reasserts.
                    for Servo in self.servos.values():
                        Servo.Holding = True
                        self.ResetHoldSettle(Servo)
                        self._send_slider_target_locked(Servo, Servo.target_raw, num_retry=1)
                    self.MotionDeadline = 0.0
                    self.torque_enabled = True
                    self.MotionFault = None
                    self.ProtectionTrip = None
                    self.ProtectionProgress.clear()
                    self.last_refresh_s = time.monotonic()
                    self.faults = {}
                    self.status = "Torque on" + self.OutsideLimitsNote()
                    if self.TripsToAcknowledge:
                        self.status += ". Before moving, acknowledge: " + self.TripAcknowledgementText()
            except Exception as exc:
                if self.SerialLinkLost():
                    # Some goals may have gone out and energised joints: coast them once the link returns.
                    self.AutoCoast(f"{Action} could not be completed: the USB serial link to the arm dropped")
                else:
                    self.AutoCoast(f"Torque command could not be safely completed: {exc}")
                return False, self.status
            # A note such as "...; holding at the last position" describes the torque state the
            # user just changed: it must not come back as the status of the next frames.
            self.SerialLink.Note = self.ControlDelayNote = None
            return True, self.status

    def HoldIfNearlyThere(self) -> None:
        """A move has arrived while the arm finishes the last one: stop and hold when it is close enough to go on from.

        Close enough: no route, or a route on its last stage, and every moving joint within MOTION_HANDOFF_NEAR_RAW of
        its target. The gripper counts only within its own goal tolerance: stopped sooner, a closing grip would lose its
        squeeze. Further away, or during a calibration, nothing changes and the caller refuses as before.

        Only the joints still streaming stop, each held at its target and left settled there (HOLD_SETTLE_REARMS), so the
        hold does not re-arm it while the next move plans; the joints already parked keep their goals and their Holding.
        It used to be StopMotion, which re-held every joint where it stood: 2026-11-11 16:10 the parked lift and pan lost
        the offsets their goals held against the load, sagged 8 and 4 steps while the next move planned, and that move
        was refused ("Arm moved during planning", MovedDuringPlanning allows 2). A stop that cannot be written falls back
        to StopMotion (which coasts the arm when that fails too)."""
        Route = self.MotionRoute
        Moving = [Servo for Servo in self.servos.values() if Servo.command_raw is not None]
        if self.CalibrationActive or not (Route or Moving) or (Route and not self.RouteStageSettles()):
            return
        for Servo in Moving:
            Near = self._slider_goal_tolerance_raw(Servo.name) if Servo.name == GRIPPER_NAME else MOTION_HANDOFF_NEAR_RAW
            if abs(self._slider_track_error(Servo)) > Near:
                return
        Reason = "Nearly at the last target: holding, then the new move"
        try:
            for Servo in Moving:
                self._stop_slider_velocity_locked(Servo, hold_target=True, num_retry=1)
        except Exception as Exc:
            self.StopMotion(f"{Reason}; the hold could not be written ({Exc}), holding where it is")
            return
        if Route is not None:
            self.RecordBridgeEvent("motion_abort", Reason)
        self.MotionEpoch += 1
        self.CalibrationPlans.clear()
        self.CalibrationPrepareToken = None
        self.MotionDeadline = 0.0
        self.MotionRoute = None
        self.ClearRouteScene()
        for Servo in self.servos.values():
            Servo.homing = False
        for Servo in Moving:
            # Held at its target, which it was within MOTION_HANDOFF_NEAR_RAW of: settled there, inside the band.
            Servo.HoldRearms, Servo.HoldRearmTarget, Servo.HoldSettled = HOLD_SETTLE_REARMS, Servo.target_raw, True
        self.status = Reason

    def SendJointMotion(self, Targets, Label, SceneId=None, SceneRequired=False, SceneCarry=None, Home=False, Grip=None,
                        Waypoints=None, SpeedCap=None, SpeedBoost=1, GripperBlend=None):
        """A joint-space move to Targets (raw, limited). Home: Home's route (HomeGripperPlan, PlanHomeRoute).
        Grip: the grip strength a gripper close was asked with (SetGripStrength). Waypoints: through these goals (raw), in
        order, instead of a planned route (PlanWaypointRoute: the bottle demo's moves near the bottle); Targets is then
        the last of them. SpeedCap: the route's speed at most, in percent (a skill's moves: SkillPolicy.SpeedCapPercent).
        SpeedBoost: times this (RouteSpeedPercent; the wave's swings). GripperBlend: ("end" | "start", raw): the jaws
        moved to raw during the arm's motion (BlendGripper), opening over its end or closing over its start."""
        Asked = time.monotonic()
        Starting = object()
        self.MotionsStarting.add(Starting)  # no depth-camera open starts from here until the route does (or is refused)
        try:
            self.WaitForCameraOpen()
            with self.lock:
                if self.CalibrationActive:
                    raise ValueError("Stop calibration before using manual controls")
                self.MotionPreflight()
                self.HoldIfNearlyThere()
                if self.MotionRoute or self.RouteResumePending() or any(S.command_raw is not None for S in self.servos.values()):
                    raise ValueError("Wait for this motion to finish, or press Stop before another move")
                Epoch, Bus, Configuration = self.MotionEpoch, self.bus, self.ConfigurationKey()
                Snapshot = self.PlanningSnapshot()
                Start = {Name: S.present_raw for Name, S in self.servos.items()}
                Gripper, Note = self.HomeGripperPlan(Targets) if Home else (None, None)
                Held = self.servos[GRIPPER_NAME].GraspHold
                # Home's route planned ahead for this very press (PrePlanHome), from where the arm still is and with the
                # other arms where it was planned against them; anything else plans here, as it always did.
                Ready = (self.FindPrePlan(self.HomePlanKey(Targets, Gripper, Held, Configuration))
                         if Home and SceneId is None and not SceneRequired and SceneCarry is None and not Waypoints else None)
                if Ready is not None and not self.PrePlanPeersStand(Ready):
                    Ready = None
                if Ready is None:
                    self.HomePrePlanGeneration += 1  # this move plans for itself: a Home pre-plan still planning is stale
            PrePlanned = None
            if Ready is not None and Ready["Event"].wait(PREPLAN_WAIT_S) and Ready["Error"] is None:
                # Planned from Ready's start under the very same key: every check below runs on it as on a fresh route.
                PrePlanned = Ready
                Snapshot, Start = Ready["Snapshot"], Ready["StartRaw"]
                Path, SceneFallback, FullAllowance = Ready["Path"], Ready["SceneFallback"], Ready["FullAllowance"]
            else:
                if Ready is not None:
                    with self.lock:
                        self.HomePrePlanGeneration += 1  # it failed, was cancelled or is still planning: plan here instead
                # Off the motor lock: binding copies the measured scene (up to ~1400 boxes), planning takes seconds.
                # As send_ik: no route around the camera's measured obstacles (or a scene only too old) plans again
                # against the certain geometry alone.
                SceneFallback = Snapshot.BindSceneOrStale(SceneId, SceneRequired, SceneCarry)
                try:
                    Path = (Snapshot.PlanHomeRoute(Targets, Gripper) if Home else Snapshot.PlanWaypointRoute(Waypoints)
                            if Waypoints else Snapshot.PlanMotionRoute(Targets))
                except ValueError as Error:
                    if Waypoints or not SceneHasObstacles(Snapshot):
                        raise
                    SceneFallback = str(Error)
                    Snapshot.BindScene(None)
                    Path = Snapshot.PlanHomeRoute(Targets, Gripper) if Home else Snapshot.PlanMotionRoute(Targets)
                FullAllowance = Snapshot.StartHasAllowance()
            if GripperBlend is not None:
                Path = Snapshot.BlendGripper(Path, GripperBlend[1], GripperBlend[0] == "end")
            Clash = Snapshot.PeerRouteClash(Path, Start)  # beside the other arm's route (both arms at once)
            if Clash:
                raise ValueError(Clash)
            self.WaitForCameraOpen()
            with self.lock, self.MotionStartGate():
                if Epoch != self.MotionEpoch or Bus is not self.bus or Configuration != self.ConfigurationKey():
                    raise ValueError("Motion cancelled: arm state changed during route planning")
                self.MotionPreflight()
                if self.MovedDuringPlanning(Start, FullAllowance):
                    raise ValueError(f"Arm moved during planning ({self.PlanningDrift(Start, FullAllowance)}); retry from its new position")
                Refusal = self.PeerPlanRefusal(Snapshot, Path)
                if Refusal:
                    raise ValueError(Refusal)
                # Home's gripper was planned for the grip it had: holding an object, or not.
                if Home and self.servos[GRIPPER_NAME].GraspHold != Held:
                    raise ValueError("Home cancelled: the gripper's grip changed during route planning; press Home again")
                # A scene that changed or would expire mid-route is no collision: the route runs without it (as send_ik).
                Refusal = self.SceneDispatchRefusal(Snapshot, Start, Path)
                if Refusal:
                    SceneFallback = SceneFallback or Refusal
                    Snapshot.ActiveScene = None
                if QueuedCommandStale():
                    raise ValueError("Motion cancelled: Stop, Hold or Coast was pressed after it was sent")
                self.SetGripStrength(Path, Start, Grip)
                try:
                    self.AdoptScene(Snapshot)
                    self.StartMotionRoute(Path, PlannedStart=Start, PlanSeconds=time.monotonic() - Asked, Note=Note,
                                          SpeedCap=SpeedCap, SpeedBoost=SpeedBoost)
                    if PrePlanned is not None and self.MotionRoute is not None:
                        self.MotionRoute["PrePlanSeconds"] = PrePlanned["PlanSeconds"]
                except RouteHeld as Stopped:
                    return False, str(Stopped)
                except Exception as Exc:
                    self.StopMotion(f"{Label} route stopped: {Exc}", Latch=True)
                    return False, self.status
                if SceneFallback:
                    self.status = (f"{self.status} Routed without the camera's measured obstacles (checked against the robot's"
                                   f" body, the basket and the floor only): {SceneFallback}")
                    self.RecordBridgeEvent("scene_fallback", SceneFallback, Diagnostic=True)
                return True, self.status
        except Exception as Exc:
            return False, str(Exc)
        finally:
            self.MotionsStarting.discard(Starting)

    def move_servo(self, name: str, raw: Any, SceneId=None, SceneRequired=False, SceneCarry=None, Grip: Any = None,
                   SpeedCap: int | None = None) -> tuple[bool, str]:
        """One joint to raw (limited). Grip: for the gripper, the grip strength a close runs with (GripStrength.py: "gentle",
        "normal" or "firm"; None: full strength, as before). Anything else given as Grip is refused, nothing sent."""
        if name not in self.servos:
            return False, f"Unknown servo: {name}"
        if Grip is not None and name != GRIPPER_NAME:
            return False, "A grip strength goes with a gripper move only. No motion sent."
        if Grip is not None and GripStrength.Normalize(Grip) is None:
            return False, f"Unknown grip strength {Grip!r} (it is one of: {', '.join(GripStrength.Levels)}). No motion sent."
        Servo = self.servos[name]
        Target = self._clamp_raw(Servo, _as_int(raw, Servo.present_raw))
        return self.SendJointMotion({name: Target}, name.replace("_", " "), SceneId, SceneRequired, SceneCarry,
                                    Grip=GripStrength.Normalize(Grip), SpeedCap=SpeedCap)

    def HomeGripperPlan(self, Targets) -> tuple[tuple[str, int | None], str | None]:
        """How Home brings the gripper to its saved value (Targets' gripper, limited), and a note for the status.
        Called with the lock. ("open", goal): on the way, with the arm; ("close", goal): once the arm has arrived
        (PlanHomeRoute); ("stay", None): the jaws are within their goal tolerance of it; ("hold", None): they hold
        an object, so Home neither opens them (it would drop it) nor closes them further (squeezing it, or a
        stall), and its route keeps their squeeze on (BeginRouteStage), with HOME_GRIPPER_HELD_NOTE.

        Holding an object is the grasp hold (GraspHold): a commanded close that the jaws could not finish because
        something stopped them, squeezed by a bounded 8 steps since. It is the bridge's one sign that something
        is between the jaws now, the one hand guiding keeps the gripper for and its calibration refuses on, and
        the page reads it too (grasp_hold). Every stop that holds keeps it; a new gripper command, a trip, Coast,
        the emergency stop or a disconnect ends it. A close that reached its target on a soft or thin object, or
        a grip left after Coast, is not seen: Home then moves the jaws to their saved value like any other time.
        """
        Servo = self.servos[GRIPPER_NAME]
        if Servo.GraspHold:
            return ("hold", None), HOME_GRIPPER_HELD_NOTE
        Goal = Targets[GRIPPER_NAME]
        Opening = self._slider_track_pos(Servo, Goal) - self._slider_track_pos(Servo, Servo.present_raw)
        if abs(Opening) <= GRIPPER_GOAL_TOLERANCE_RAW:
            return ("stay", None), None
        return ("open" if Opening > 0 else "close", Goal), None

    def HomeTargets(self, Preset: dict[str, int]) -> dict[str, int]:
        """Home's joint targets (raw): Preset's values, limited."""
        return {Name: self._clamp_raw(self.servos[Name], Preset.get(Name, self.servos[Name].target_raw))
                for Name in HOME_MOTOR_NAMES}

    def HomePlanKey(self, Targets, Gripper, Held, Configuration) -> tuple:
        """Everything Home's route depends on but where the arm starts (FindPrePlan checks that) and where the other
        arms stand (PrePlanPeersStand): its targets, what its gripper does (HomeGripperPlan: open, close, stay or hold,
        and to where) and whether it holds an object, the configuration (the saved Home, the joint limits, the geometry,
        the workspace and the collision model), the motion epoch (a Stop, Hold, Coast or any motion moves it on), the
        throttle (the waypoint reach depends on it), the object carried, and the planner and collision model versions.
        Home names no measured scene. Called with the lock."""
        return (HomePrePlanVersion, Collision.PlannerVersion, Collision.Model["Version"], Configuration, self.MotionEpoch,
                self.MotionSpeedPercent, tuple(sorted(Targets.items())), tuple(Gripper), bool(Held),
                json.dumps(getattr(self, "SceneCarried", None), sort_keys=True, default=str))

    def PrePlanPeersStand(self, Entry: dict[str, Any]) -> bool:
        """Whether the other arms still stand where Entry's route was planned against them (its snapshot's PlannedPeers),
        by the rule its dispatch applies (PeerPlanRefusal), changing nothing. Not so, a press plans afresh against where
        they stand now instead of being refused for a plan made ahead. With an arm on a route then or now (both arms at
        once), never: that check is made beside its route as it runs. Called with the lock."""
        Planned, Now = getattr(Entry["Snapshot"], "PlannedPeers", None) or {}, self.PeerPoses()
        if any(Pose.get("Reservation") or Pose.get("Route") is not None for Pose in (*Planned.values(), *Now.values())):
            return False
        When = "since Home's route was planned ahead"
        return (self.PeersApartConcurrent(Planned, Now, When) if self.Concurrent()
                else self.PeersApart(Planned, Now, When, self.PeerTolerances())) is None

    def HomeGate(self) -> str | None:
        """Why Home may not move this arm at all yet, or None (another arm's setup: SecondArmController)."""
        return None

    def HomePrePlanSkipReason(self) -> str | None:
        """Why Home's route is not planned ahead now, or None: whatever stops any pre-plan (PrePlanSkipReason), and what
        else a Home press would be refused for outright. Reads only; the press itself runs every check. Called with the
        lock."""
        Skip = self.PrePlanSkipReason()
        if Skip:
            return Skip
        if self.RouteResumePending():
            return "a held route is about to carry on"
        if self.SerialLinkLost():
            return "the serial link is down"
        if self.TripAcknowledgementText():
            return "a trip waits to be acknowledged"
        if self.StatusRestartChecks:
            return "a joint's torque is being checked"
        if self.WarmUp is not None and self.WarmUp():
            return "the bridge is still starting"
        if self.Camera is not None and self.Camera.Opening:
            return "the depth camera is opening"
        if any(Peer.CameraMustWait() or Peer.RouteResumePending() for Peer in self.PeerArms()):
            return "another arm is moving or about to"
        return None

    def PrePlanHome(self) -> dict[str, Any]:
        """Plan the route a Home press would take now, from where the arm is, and keep it (PrePlans) for that press. No
        motion, no bus write, nothing changed but the pre-plans (the saved Home is read from disk as the press reads it,
        and not adopted); planned off the motor lock as Home plans, and skipped whenever HomeGate or HomePrePlanSkipReason
        says why.
        One Home pre-plan is kept, beside the send_ik ones: a newer one (the arm moved on, Home was saved again) replaces
        it and cancels it while it still plans, as does any move that plans for itself; a Stop, Hold, Coast or motion
        makes it stale. One that failed is kept too, so asking again does not plan again (for HOME_PREPLAN_RETRY_S).
        Returns {"ok": True, "ready", "cached" (planned or under way already), "plan_s", "stages"}, or {"ok": False,
        "skipped" or "error"}."""
        Asked = time.monotonic()
        # The disk before the motor lock (the page asks every couple of seconds): another arm's saved Home file
        # (HomeGate), and the saved Home.
        Gate = self.HomeGate()
        if Gate:
            return {"ok": False, "skipped": Gate}
        Saved = self._load_home()
        with self.lock:
            Skip = self.HomePrePlanSkipReason()
            if Skip:
                return {"ok": False, "skipped": Skip}
            Targets = self.HomeTargets(Saved)
            Configuration = self.ConfigurationKey()
            Snapshot = self.PlanningSnapshot()
            Gripper, _ = self.HomeGripperPlan(Targets)
            Key = self.HomePlanKey(Targets, Gripper, self.servos[GRIPPER_NAME].GraspHold, Configuration)
            Existing = self.FindPrePlan(Key, Failed=True)
            if Existing is not None and self.PrePlanPeersStand(Existing):
                if Existing["Error"] is None:
                    return {"ok": True, "cached": True, "ready": Existing["Event"].is_set(), "plan_s": Existing["PlanSeconds"],
                            "stages": None if Existing["Path"] is None else len(Existing["Path"])}
                if time.monotonic() - Existing["FailedAt"] < HOME_PREPLAN_RETRY_S:
                    return {"ok": False, "cached": True, "error": Existing["Error"]}
            self.HomePrePlanGeneration += 1
            Live, Epoch, Generation = self, self.MotionEpoch, self.HomePrePlanGeneration
            Snapshot.PlanningCancel = lambda: Live.MotionEpoch != Epoch or Live.HomePrePlanGeneration != Generation
            Entry = {"Key": Key, "Home": True, "Bus": self.bus, "Epoch": Epoch, "Configuration": Configuration,
                     "Snapshot": Snapshot, "StartRaw": {Name: Servo.present_raw for Name, Servo in self.servos.items()},
                     "Event": threading.Event(), "Error": None, "Path": None, "SceneFallback": None,
                     "FullAllowance": False, "PlanSeconds": None}
            self.PrePlans = [Each for Each in self.PrePlans if not Each.get("Home")] + [Entry]
        try:
            Snapshot.BindScene(None)  # Home names no measured scene (SendJointMotion)
            Path = Snapshot.PlanHomeRoute(Targets, Gripper)
            Entry.update(Path=Path, FullAllowance=Snapshot.StartHasAllowance(), PlanSeconds=round(time.monotonic() - Asked, 3))
        except Exception as Exc:
            Entry["Error"], Entry["FailedAt"] = str(Exc) or type(Exc).__name__, time.monotonic()
            with self.lock:
                if Snapshot.PlanningCancel():  # stopped, not refused: nothing to keep, and the next ask plans again
                    self.PrePlans = [Each for Each in self.PrePlans if Each is not Entry]
        finally:
            Entry["Event"].set()
        if Entry["Error"] is not None:
            return {"ok": False, "error": Entry["Error"]}
        return {"ok": True, "cached": False, "ready": True, "plan_s": Entry["PlanSeconds"], "stages": len(Entry["Path"])}

    def go_home(self) -> tuple[bool, str]:
        """Every joint to its saved Home, the wrist roll and the gripper included (PlanHomeRoute). A route planned ahead
        for this very press (PrePlanHome) starts without planning again (SendJointMotion)."""
        with self.lock:
            if self.CalibrationActive:
                return False, "Stop calibration before Home"
            # Before Home is read again from disk: a changed preset mid-route ended the route (audit H2).
            Moving = self.MovingRefusal("pressing Home")
            if Moving:
                return False, Moving
            self.home_preset = self._load_home()
            Targets = self.HomeTargets(self.home_preset)
            if not self.arm_connected or self.bus is None:
                Gripper, Note = self.HomeGripperPlan(Targets)
                try:
                    self.PlanHomeRoute(Targets, Gripper)
                except Exception as Exc:
                    return False, str(Exc)
                for Name, Raw in Targets.items():
                    if Name != GRIPPER_NAME or Gripper[0] != "hold":
                        self.servos[Name].target_raw = Raw
                return True, "Home loaded in preview" + (f"; {Note}" if Note else "")
            if not self.torque_enabled:
                if self.ProtectionTrip:
                    return False, "Protection is latched. Resolve the cause and explicitly enable Hold before Home."
                if QueuedCommandStale():
                    return False, "Home cancelled: Stop, Hold or Coast was pressed after it was sent"
                Ok, Message = self.toggle_torque()
                if not Ok:
                    return False, Message
        return self.SendJointMotion(Targets, "Home", Home=True)

    def set_home(self) -> tuple[bool, str]:
        with self.lock:
            if self.CalibrationActive:
                return False, "Stop calibration before changing Home"
            # Set Home sits between Home and Stop and hold: pressed mid-route it coasted every joint (audit H2).
            Moving = self.MovingRefusal("setting Home")
            if Moving:
                self.status = Moving
                return False, Moving
            if self.SerialLinkLost():
                return False, "Cannot save Home from stale positions: " + self.SerialLinkDownText()
            if self.arm_connected:
                self._read_positions_locked()
            data = {name: int(self.servos[name].present_raw) for name in MOTOR_NAMES}
            try:
                self.home_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
            except OSError as exc:
                self.status = f"Home save failed: {exc}"
                return False, self.status
            self.home_preset = data
            self.status = "Home saved to backend"
            return True, self.status

    def _save_gui_limits_locked(self) -> None:
        target_limits = self.gui_limits.get("target_limits_cm", {})
        if not isinstance(target_limits, dict):
            target_limits = {}
        data = {
            "slider_limit_mode": "ordered_raw_v2",
            "target_limits_cm": target_limits,
            "motor_raw_limits": {
                name: {
                    "min": servo.range_min,
                    "max": servo.range_max,
                    "arc_inverted": servo.arc_inverted,
                }
                for name, servo in self.servos.items()
            },
        }
        self.limits_path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        self.gui_limits = data

    def set_servo_limits(self, data: dict[str, Any]) -> tuple[bool, str]:
        with self.lock:
            if self.CalibrationActive:
                return False, "Stop calibration before changing joint limits"
            name = str(data.get("name", ""))
            if name not in self.servos:
                return False, f"Unknown servo: {name}"
            Moving = self.MovingRefusal("changing joint limits")
            if Moving:
                self.status = Moving
                return False, Moving

            servo = self.servos[name]
            lo = max(0, min(RESOLUTION - 1, _as_int(data.get("min"), servo.range_min)))
            hi = max(0, min(RESOLUTION - 1, _as_int(data.get("max"), servo.range_max)))
            if lo == hi:
                self.status = "Slider limits need two different raw values"
                return False, self.status

            servo.range_min = lo
            servo.range_max = hi
            servo.arc_inverted = bool(data.get("arc_inverted", servo.arc_inverted))
            # The hold point stays where it is: pulled into the new arc, the hold correction drove the joint
            # there on its own, unchecked (2026-10-07 audit M8: 150 steps). The next commanded move is limited.
            if servo.gui_angle_raw is not None:
                servo.gui_angle_raw = self._clamp_raw(servo, servo.gui_angle_raw)
            try:
                self._save_gui_limits_locked()
            except OSError as exc:
                self.status = f"Limit save failed: {exc}"
                return False, self.status

            self.status = f"{name.replace('_', ' ')} limits saved" + self.OutsideLimitsNote()
            return True, self.status

    def set_gui_angle(self, data: dict[str, Any]) -> tuple[bool, str]:
        with self.lock:
            if self.CalibrationActive:
                return False, "Stop calibration before overriding joint readings"
            name = str(data.get("name", ""))
            if name not in self.servos:
                return False, f"Unknown servo: {name}"
            Moving = self.MovingRefusal("overriding a joint reading")
            if Moving:
                self.status = Moving
                return False, Moving

            servo = self.servos[name]
            raw = data.get("raw")
            label = name.replace("_", " ")
            if raw is None:
                servo.gui_angle_raw = None
                self.status = f"{label} current angle cleared"
                return True, self.status

            fallback = servo.gui_angle_raw if servo.gui_angle_raw is not None else servo.present_raw
            servo.gui_angle_raw = self._clamp_raw(servo, _as_int(raw, fallback))
            self.status = f"{label} current angle set"
            return True, self.status

    def set_target(self, data: dict[str, Any]) -> tuple[bool, str]:
        with self.lock:
            # It moves the motion epoch, which ends a running route (audit H2): staging waits for the arm.
            Moving = self.MovingRefusal("staging a new target")
            if Moving:
                return False, Moving
            try:
                Values = [float(data[Key]) for Key in ("x", "y", "z", "wrist_pitch") if Key in data]
                if not all(math.isfinite(Value) for Value in Values):
                    raise ValueError("Nonfinite target")
            except (ValueError, TypeError):
                return False, "Target coordinates must be finite numbers"
            Requested = {Axis: float(data.get(Axis, self.target_cm[Axis])) for Axis in ("x", "y", "z")}
            Reason = self.CollisionWorld().TargetReason(Requested)
            if Reason:
                return False, Reason
            self.MotionEpoch += 1
            old = dict(self.target_cm)
            for axis in ("x", "y", "z"):
                try:
                    self.target_cm[axis] = float(data.get(axis, self.target_cm[axis]))
                except (TypeError, ValueError):
                    pass
            previous_wrist_pitch = self.target_wrist_pitch_deg
            try:
                self.target_wrist_pitch_deg = float(data.get("wrist_pitch", self.target_wrist_pitch_deg))
            except (TypeError, ValueError):
                pass
            requested_wrist_pitch = self.target_wrist_pitch_deg
            self.target_wrist_pitch_deg, wrist_pitch_reachable = self._closest_reachable_wrist_pitch(
                requested_wrist_pitch,
                self.target_cm,
                reference_pitch=previous_wrist_pitch,
            )
            self._target_position_changed = any(
                abs(self.target_cm[axis] - old[axis]) > 0.02 for axis in ("x", "y", "z")
            )
            self.status = "Target staged" if wrist_pitch_reachable else "Target staged; wrist pitch adjusted"
            return True, self.status

    def _wrist_pitch_reach_error(
        self,
        pitch_deg: float,
        target_cm: dict[str, float] | None = None,
    ) -> float:
        target = target_cm or self.target_cm
        upper = float(self.arm_dims.get("upper_len_cm", 0.0))
        forearm = float(self.arm_dims.get("forearm_len_cm", 0.0))
        distal = float(self.arm_dims.get("wrist_len_cm", 0.0)) + float(self.arm_dims.get("tip_len_cm", 0.0))
        if upper <= 0 or forearm <= 0 or distal <= 0:
            return 0.0

        radial = math.hypot(target["x"], target["y"]) - float(self.arm_dims.get("base_radial_cm", 0.0))
        z = target["z"] - float(self.arm_dims.get("base_z_cm", 0.0))
        pitch = math.radians(float(pitch_deg))
        wrist_r = radial - distal * math.cos(pitch)
        wrist_z = z - distal * math.sin(pitch)
        reach = math.hypot(wrist_r, wrist_z)
        min_reach = abs(upper - forearm) + 1e-6
        max_reach = upper + forearm - 1e-6
        if min_reach <= reach <= max_reach:
            return 0.0
        return min_reach - reach if reach < min_reach else reach - max_reach

    @staticmethod
    def _closest_equivalent_angle(angle_deg: float, reference_deg: float) -> float:
        return angle_deg + 360.0 * round((reference_deg - angle_deg) / 360.0)

    @staticmethod
    def _angle_delta_abs(a: float, b: float) -> float:
        return abs(_normalize_deg(float(a) - float(b)))

    def _closest_reachable_wrist_pitch(
        self,
        requested_pitch: float,
        target_cm: dict[str, float] | None = None,
        reference_pitch: float | None = None,
    ) -> tuple[float, bool]:
        requested = _normalize_deg(float(requested_pitch))
        if self.arm_geometry.get("model") == "SO101Cad":
            # The exact solver reports failure instead of silently changing pitch.
            return requested, True
        if self._wrist_pitch_reach_error(requested, target_cm) <= 1e-5:
            return requested, True

        # Continuity anchor: among (near-)equally reachable pitches, prefer the
        # one closest to the requested pitch AND to the pitch we are already at.
        # Without the continuity term, a downward pitch just outside reach can
        # resolve to a wrapped "equally close" pitch on the opposite side,
        # physically flipping the wrist up when the user asked for down.
        reference = _normalize_deg(
            float(self.target_wrist_pitch_deg if reference_pitch is None else reference_pitch)
        )

        def score(pitch: float) -> float:
            return (
                self._angle_delta_abs(pitch, requested)
                + 0.5 * self._angle_delta_abs(pitch, reference)
            )

        def pick_best(candidates: list[float]) -> float:
            errors = {pitch: self._wrist_pitch_reach_error(pitch, target_cm) for pitch in candidates}
            best_error = min(errors.values())
            viable = [pitch for pitch in candidates if errors[pitch] <= best_error + 0.5]
            return min(viable, key=score)

        coarse = [self._closest_equivalent_angle(float(p), requested) for p in range(-180, 181)]
        coarse_best = pick_best(coarse)
        fine = [
            self._closest_equivalent_angle(coarse_best + step / 10.0, requested)
            for step in range(-20, 21)
        ]
        return round(pick_best(fine), 1), False

    def _solve_preview(
        self,
        target_cm: dict[str, float],
        wrist_pitch_deg: float,
        elbow_mode: str | None = None,
        *,
        refresh_positions: bool = False,
        allow_unreachable: bool = True,
        # Preview and Send share the CAD position tolerance.
        tolerance_cm: float = IK_SEND_MAX_ERROR_CM,
        max_iterations: int = 30,
        initial_angles: dict[str, float] | None = None,
        reference_pitch: float | None = None,
        continuity: bool = False,
        quick: bool = False,
    ) -> dict[str, Any]:
        if refresh_positions:
            self._read_positions_locked()

        elbow = elbow_mode if elbow_mode in ("up", "down") else self.elbow_mode
        requested_wrist_pitch = float(wrist_pitch_deg)
        # reference_pitch anchors the "closest reachable pitch" search to the
        # pitch the previous preview settled on, so a drag along the table does
        # not flail between e.g. -51 and -61 deg and refold the wrist.
        effective_wrist_pitch, requested_wrist_pitch_reachable = self._closest_reachable_wrist_pitch(
            requested_wrist_pitch,
            target_cm,
            reference_pitch=reference_pitch,
        )
        current = self._current_ik_angles()
        initial = {**current, **(initial_angles or {})}
        for Name in ("wrist_roll", "gripper"):
            initial[Name] = current[Name]
        # continuity: pull the solution toward the previous preview instead of
        # toward the arm's current pose (which is what "preferred" means in a
        # cold solve).
        preferred = initial if (continuity and initial_angles is not None) else current
        World = self.CollisionWorld()
        result = solve_tip_ik(
            self.arm_geometry,
            target_cm["x"],
            target_cm["y"],
            target_cm["z"],
            elbow=elbow,
            joint_limits=self._ik_joint_limits(),
            initial_angles=initial,
            preferred_angles=preferred,
            wrist_pitch_deg=effective_wrist_pitch,
            allow_unreachable=allow_unreachable,
            tolerance_cm=tolerance_cm,
            max_iterations=max_iterations,
            quick=quick,
            # Legacy solver option; CAD ranks travel only after convergence.
            continuity_weight=3e-4 if continuity else None,
            PoseAllowed=lambda Angles: World.PoseReason(Angles) is None,
        )
        angles = result["joint_angles_degrees"]
        joints = self._display_joints(forward_joint_positions(self.arm_geometry, angles))
        error_cm = float(result.get("error_cm", math.nan))
        pitch_error = float(result.get("wrist_pitch_error_deg", math.nan))
        wrist_pitch_reachable = (
            requested_wrist_pitch_reachable
            and
            math.isfinite(pitch_error)
            and pitch_error <= 0.25
        )
        Reason = World.TargetReason(target_cm)
        if not Reason and result.get("reachable"):
            Reason = World.PoseReason(angles)
        return {
            "ok": True,
            "angles": angles,
            "joints": joints,
            "reachable": bool(result.get("reachable", False)) and not Reason,
            "collision_reason": Reason,
            "error_cm": error_cm,
            "requested_wrist_pitch": requested_wrist_pitch,
            "effective_wrist_pitch": wrist_tip_pitch_degrees(self.arm_geometry, angles),
            "wrist_pitch_reachable": wrist_pitch_reachable,
            "elbow_mode": elbow,
            "solved_elbow": result.get("elbow", elbow),
        }

    # Drag previews arrive every ~80 ms. A cold 30-iteration solve from the arm's
    # current pose costs 160-230 ms, so mid-drag the bridge could never keep up
    # and the UI fell back to its rougher client-side solver (which showed red
    # until the drag ended). Two fixes: (1) warm-start from the previous preview
    # when the new target is close to it, which converges in a handful of
    # iterations (~30 ms measured, same answer); (2) solve OUTSIDE the controller
    # lock so previews do not serialise behind each other or the refresh loop.
    PREVIEW_WARM_MAX_DISTANCE_CM = 8.0
    PREVIEW_WARM_MAX_PITCH_DELTA_DEG = 20.0
    PREVIEW_WARM_ITERATIONS = 8
    PREVIEW_COLD_ITERATIONS = 30

    def preview_ik(self, data: dict[str, Any]) -> dict[str, Any]:
        with self.lock:
            target_cm = dict(self.target_cm)
            for axis in ("x", "y", "z"):
                try:
                    target_cm[axis] = float(data.get(axis, target_cm[axis]))
                except (TypeError, ValueError):
                    pass
            try:
                wrist_pitch = float(data.get("wrist_pitch", self.target_wrist_pitch_deg))
            except (TypeError, ValueError):
                wrist_pitch = self.target_wrist_pitch_deg
            elbow_mode = data.get("elbow_mode")
            elbow = elbow_mode if elbow_mode in ("up", "down") else self.elbow_mode
            last = self._last_preview
            warm = None
            if last is not None and last["elbow"] == elbow:
                dist = math.sqrt(sum((target_cm[a] - last["target_cm"][a]) ** 2 for a in ("x", "y", "z")))
                pitch_delta = abs(self._angle_delta_abs(wrist_pitch, last["wrist_pitch"]))
                if dist <= self.PREVIEW_WARM_MAX_DISTANCE_CM and pitch_delta <= self.PREVIEW_WARM_MAX_PITCH_DELTA_DEG:
                    warm = dict(last["angles"])
            Snapshot = self.SolverSnapshot()
            Configuration = self.ConfigurationKey()
        try:
            result = Snapshot._solve_preview(
                target_cm,
                wrist_pitch,
                elbow,
                initial_angles=warm,
                max_iterations=self.PREVIEW_WARM_ITERATIONS if warm is not None else self.PREVIEW_COLD_ITERATIONS,
                reference_pitch=last["effective_pitch"] if warm is not None else None,
                continuity=warm is not None,
                quick=warm is not None,
            )
        except Exception as exc:
            return {
                "ok": False,
                "status": f"IK preview failed: {exc}",
                "target_cm": target_cm,
                "requested_wrist_pitch": wrist_pitch,
                "elbow_mode": self.elbow_mode,
            }
        # A warm solve that failed to converge gets one cold retry so a drag
        # cannot "drag along" a bad local minimum from the previous step. Skipped
        # when the previous preview was already unreachable: dragging around
        # outside the reach envelope would otherwise pay for a full 31-seed
        # sweep on every step just to confirm "still unreachable".
        if warm is not None and not result.get("reachable", False) and last is not None and last.get("reachable", True):
            try:
                cold = Snapshot._solve_preview(
                    target_cm, wrist_pitch, elbow,
                    max_iterations=self.PREVIEW_COLD_ITERATIONS,
                    initial_angles=warm, reference_pitch=last["effective_pitch"],
                    continuity=True, quick=True,
                )
                if cold.get("reachable", False) or float(cold.get("error_cm", math.inf)) < float(result.get("error_cm", math.inf)):
                    result = cold
            except Exception:
                pass
        with self.lock:
            if Configuration != self.ConfigurationKey():
                return {"ok": False, "status": "Configuration changed during IK preview"}
            self._last_preview = {
                "configuration": Configuration,
                "target_cm": dict(target_cm),
                "wrist_pitch": wrist_pitch,
                "elbow": elbow,
                "angles": dict(result["angles"]),
                "reachable": bool(result.get("reachable", False)),
                "effective_pitch": float(result.get("effective_wrist_pitch", wrist_pitch)),
                "solved_elbow": str(result.get("solved_elbow", elbow)),
            }
        result["warm_start"] = warm is not None
        return result

    # Sampling coordinates are the user's Target/Current Position frame.
    # Each solved pose and transition still passes the basket checks.
    # The sampling Z range selects observations; it is not a motion height limit.
    def WorkspaceOffset(self) -> dict[str, float]:
        Frame = WorkspaceFrameFile.Data()
        RobotFrame = Frame.get("RobotFrame")
        if RobotFrame:
            Pan = forward_joint_positions(self.arm_geometry, {})[0]
            Base = RobotFrame["ArmBasePositionCm"]
            return {"x": Pan["x"] - Base["x"], "y": Base["y"] - Pan["y"], "z": Base["z"] - Pan["z"]}
        AnchorRaw = self.arm_geometry.get("CadAlignment", {}).get("AnchorRaw", self.home_preset)
        AnchorAngles = {Name: self._ik_angle_from_raw(self.servos[Name], AnchorRaw[Name]) for Name in MOTOR_NAMES}
        Zero = forward_tip_position(self.arm_geometry, AnchorAngles)
        return {"x": float(Frame["HomeDisplayPositionCm"]["x"]) + Zero["x"],
                "y": float(Frame["HomeDisplayPositionCm"]["y"]) - Zero["y"],
                "z": float(Frame["HomeDisplayPositionCm"]["z"]) - Zero["z"]}

    def ModelPointFromVisualPoint(self, Point: dict[str, float]) -> dict[str, float]:
        Offset = self.WorkspaceOffset()
        return {"x": Point["x"] + Offset["x"], "y": Point["y"] - Offset["y"], "z": Point["z"] - Offset["z"]}

    def VisualPointFromModelPoint(self, Point: dict[str, float]) -> dict[str, float]:
        Offset = self.WorkspaceOffset()
        return {"x": Point["x"] - Offset["x"], "y": Point["y"] + Offset["y"], "z": Point["z"] + Offset["z"]}

    def SelectCalibrationCoverage(Self, Candidates, Current, PathSnapshot, Sampling):
        """Preserve spatial coverage in the final path, including preferred Y poses."""
        Remaining = set(range(len(Candidates)))
        Order = []
        Here = Current
        PreferredCount = 0
        MinimumSpacing = float(Sampling.get("MinimumSpacingCm", 0))
        PreferredRange = Sampling.get("PreferredYRangeCm", [27, 33])
        PreferredQuota = int(Sampling.get("PreferredPoseCount", 0))
        PitchCounts = {Pitch: 0 for Pitch in {Candidate.get("wrist_pitch") for Candidate in Candidates}}
        # Every pitch gets at least half of an even share, then travel decides again.
        PitchQuota = int(Sampling["PoseCount"]) // (2 * len(PitchCounts))
        while Remaining and len(Order) < int(Sampling["PoseCount"]):
            Ranked = []
            for Index in Remaining:
                Point = Candidates[Index]["actual_visual"]
                Spacing = min((math.dist(tuple(Point[Axis] for Axis in ("x", "y", "z")),
                                        tuple(Candidates[Prior]["actual_visual"][Axis] for Axis in ("x", "y", "z")))
                               for Prior in Order), default=math.inf)
                if Spacing < MinimumSpacing:
                    continue
                Preferred = PreferredRange[0] <= Point["y"] <= PreferredRange[1]
                Travel = sum(abs(float(Candidates[Index]["angles"][Name]) - float(Here.get(Name, 0)))
                             for Name in IK_JOINTS)
                # Fill the preferred band to its quota, then cover the rest of the workspace:
                # least travel alone kept every pose in whichever band the arm reached first.
                OutOfBand = not Preferred if PreferredCount < PreferredQuota else Preferred
                # Guarantee each wrist pitch a share. At one pitch the tape offset's vertical part
                # is indistinguishable from the camera height, which then biases grasp heights.
                Short = [Pitch for Pitch, Count in PitchCounts.items() if Count < PitchQuota]
                PitchSurplus = int(bool(Short) and Candidates[Index].get("wrist_pitch") not in Short)
                # Minimum spacing preserves coverage even when visiting nearby
                # joints first. Rejected transitions are retried from
                # the next accepted pose, since their starting state has changed.
                Ranked.append((OutOfBand, PitchSurplus, Travel, -Spacing if Order else 0, Index))
            Accepted = False
            for *_, Index in sorted(Ranked):
                Targets = {Name: PathSnapshot._ik_raw_from_angle(PathSnapshot.servos[Name], Candidates[Index]["angles"][Name])
                           for Name in IK_JOINTS}
                try:
                    PathSnapshot.PlanMotionRoute(Targets)
                except ValueError:
                    continue
                Order.append(Index)
                Remaining.remove(Index)
                Here = Candidates[Index]["angles"]
                PreferredCount += int(PreferredRange[0] <= Candidates[Index]["actual_visual"]["y"] <= PreferredRange[1])
                PitchCounts[Candidates[Index].get("wrist_pitch")] += 1
                for Name, Raw in Targets.items():
                    PathSnapshot.servos[Name].present_raw = Raw
                Accepted = True
                break
            if not Accepted:
                break
        return Order

    def selfcal_poses(self, View: str = "Behind") -> dict[str, Any]:
        """Plan the automatic-calibration poses for a camera looking from View.

        A camera behind the arm (the head camera, looking forward and down)
        sees the tip tape only with the gripper tilted up, WristPitchDegrees;
        a camera facing the arm uses the CalibrationSampling.Facing overrides.
        """
        with self.lock:
            current = self._current_ik_angles()
            limits = self._ik_joint_limits()
            elbow = self.elbow_mode
            Configuration = self.ConfigurationKey()
            PathSnapshot = self.SolverSnapshot()
            Sampling = WorkspaceFrame()["CalibrationSampling"]
            Offset = self.WorkspaceOffset()
        if View == "Facing":
            # A camera facing the arm keeps its own plan: it sees the tape with the gripper
            # tilted down, and its colour-only fit was tuned on nearer, lighter poses.
            Sampling = {**Sampling, **Sampling.get("Facing", {})}
        Pitches = Sampling["WristPitchDegrees"]
        candidates: list[dict[str, Any]] = []
        PreferredRange = Sampling.get("PreferredYRangeCm", [27, 33])
        BasketRejected = 0
        World = PathSnapshot.CollisionWorld()
        Seeds = {}
        SeenTargets = set()
        for VisualX in Sampling["XValuesCm"]:
            if not Sampling["MinimumXCm"] <= VisualX <= Sampling["MaximumXCm"]:
                continue
            for VisualY in Sampling["YValuesCm"]:
                for VisualZ in Sampling["ZValuesCm"]:
                    for pitch in Pitches:
                        x, y, height = VisualX + Offset["x"], VisualY - Offset["y"], VisualZ - Offset["z"]
                        try:
                            result = solve_tip_ik(
                                self.arm_geometry, x, y, height,
                                elbow=elbow, joint_limits=limits,
                                initial_angles=Seeds.get(pitch, current), preferred_angles=current,
                                wrist_pitch_deg=pitch, allow_unreachable=True,
                                tolerance_cm=IK_SEND_MAX_ERROR_CM, max_iterations=40, Scan=True,
                            )
                        except Exception:
                            continue
                        if not result.get("reachable") or float(result.get("wrist_pitch_error_deg", 99.0)) > 3.0:
                            continue
                        Seeds[pitch] = result["joint_angles_degrees"]
                        RoundedAngles = {**current, **{Name: self._ik_angle_from_raw(self.servos[Name],
                                          self._ik_raw_from_angle(self.servos[Name], result["joint_angles_degrees"][Name]))
                                         for Name in IK_JOINTS}}
                        if World.PoseReason(RoundedAngles):
                            BasketRejected += 1
                            continue
                        Actual = forward_tip_position(self.arm_geometry, RoundedAngles)
                        if (math.dist((Actual["x"], Actual["y"], Actual["z"]), (x, y, height)) > IK_SEND_MAX_ERROR_CM
                                or self._angle_delta_abs(wrist_tip_pitch_degrees(self.arm_geometry, RoundedAngles), pitch) > 0.25):
                            continue
                        ActualX, ActualY, ActualZ = Actual["x"] - Offset["x"], Actual["y"] + Offset["y"], Actual["z"] + Offset["z"]
                        if (not Sampling["MinimumXCm"] <= ActualX <= Sampling["MaximumXCm"]
                                or not (ActualY > Sampling.get("MinimumYCm", 10)
                                        and min(Sampling["ZValuesCm"]) <= ActualZ <= max(Sampling["ZValuesCm"]))):
                            continue
                        Signature = tuple(self._ik_raw_from_angle(self.servos[Name], RoundedAngles[Name]) for Name in IK_JOINTS)
                        if Signature in SeenTargets:
                            continue
                        SeenTargets.add(Signature)
                        candidates.append({
                            "x": round(x, 3), "y": round(y, 3), "z": height, "wrist_pitch": pitch,
                            "angles": RoundedAngles,
                            "visual_target": {"x": VisualX, "y": VisualY, "z": VisualZ},
                            "actual_visual": {"x": ActualX, "y": ActualY, "z": ActualZ},
                        })
        if not candidates:
            return {"ok": False, "error": "No reachable calibration poses clear the basket and load limits.",
                    "basket_or_path_rejected": BasketRejected}

        order = self.SelectCalibrationCoverage(candidates, current, PathSnapshot, Sampling)
        if len(order) < SelfCalibration.MinObservations:
            return {"ok": False, "error": "Too few calibration poses have a clear basket route within the load limits.",
                    "safe_candidates": len(candidates), "routable_poses": len(order), "basket_or_path_rejected": BasketRejected}
        poses = [
            {"x": candidates[i]["x"], "y": candidates[i]["y"], "z": candidates[i]["z"],
             "wrist_pitch": candidates[i]["wrist_pitch"], "plan_id": uuid.uuid4().hex,
             "visual_target": candidates[i]["visual_target"]}
            for i in order
        ]
        with self.lock:
            if Configuration != self.ConfigurationKey():
                return {"ok": False, "error": "Workspace configuration changed during calibration planning. Start again."}
            self.CalibrationPlans = {Pose["plan_id"]: {"angles": candidates[Index]["angles"], "configuration": Configuration,
                                                     "prepare_token": self.CalibrationPrepareToken}
                                     for Pose, Index in zip(poses, order)}
        return {"ok": True, "poses": poses, "candidates": len(candidates),
                "sampling": {"minimum_spacing_cm": Sampling.get("MinimumSpacingCm", 0),
                             "preferred_y_range_cm": PreferredRange,
                             "preferred_poses": sum(PreferredRange[0] <= candidates[Index]["actual_visual"]["y"] <= PreferredRange[1] for Index in order)}}

    def toggle_elbow(self) -> tuple[bool, str]:
        with self.lock:
            self.elbow_mode = "up" if self.elbow_mode == "down" else "down"
            self._last_preview = None
            self.status = f"Elbow {self.elbow_mode}"
            return True, self.status

    def IkPlanSeed(self, Snapshot, Requested, Pitch, Configuration):
        """send_ik's warm start, read off a planning snapshot: the last preview's angles and solved elbow when it was
        for this target (within 0.05 cm and 0.15 deg) in this configuration, else (None, the elbow mode)."""
        Last = Snapshot._last_preview
        Matches = bool(Last and Last.get("configuration") == Configuration
                       and all(abs(Requested[Axis] - Last["target_cm"][Axis]) <= 0.05 for Axis in ("x", "y", "z"))
                       and self._angle_delta_abs(Pitch, Last["wrist_pitch"]) <= 0.15)
        return (dict(Last["angles"]), Last["solved_elbow"]) if Matches else (None, Snapshot.elbow_mode)

    def PlanIkRoute(self, Snapshot, Requested, Pitch, Gripper, Seed, Plan=None, SceneId=None, SceneRequired=False,
                    SceneCarry=None):
        """send_ik's route, planned on a planning snapshot off the motor lock: (Path, SceneFallback, FullAllowance).
        PrePlanIk plans a route ahead exactly this way. Numerical solving never holds the motor feedback/emergency lock,
        nor does binding the measured scene (a deep copy of up to ~1400 boxes) or a check against it."""
        Initial, Elbow = Seed

        def PlanRoute():
            Reason = Snapshot.CollisionWorld().TargetReason(Requested)
            if Reason:
                raise ValueError(Reason)
            if Plan:
                Targets, _ = Snapshot.QuantizeCartesianPose(Plan["angles"], Requested, Pitch)
                return Snapshot.PlanMotionRoute(Targets)
            # With a gripper goal the arm's route is planned with the jaws already open, then
            # the opening is blended into it from where they are and certified again.
            Route = (Snapshot if Gripper is None else Snapshot.GripperAtSnapshot(Gripper)).PlanCartesianMotion(
                Requested, Pitch, InitialAngles=dict(Initial) if Initial is not None else None, Elbow=Elbow,
                AssignReach=Gripper is None)
            return Route if Gripper is None else Snapshot.BlendGripperIntoRoute(Route, Gripper)
        # The camera's measured obstacles are estimates: a route is planned around them when one exists, and when none
        # does the move is planned again against the certain geometry alone (the robot's body, the basket, the floor),
        # never refused for them (Aaran, 2026-11-08: refuse a move only when it surely collides). SceneFallback: why.
        # (A scene that is only too old is planned without, too: BindSceneOrStale.)
        SceneFallback = Snapshot.BindSceneOrStale(SceneId, SceneRequired, SceneCarry)
        try:
            Path = PlanRoute()
        except ValueError as Error:
            if not SceneHasObstacles(Snapshot):
                raise
            SceneFallback = str(Error)
            Snapshot.BindScene(None)
            Path = PlanRoute()
        return Path, SceneFallback, Snapshot.StartHasAllowance()

    def RoutePlanKey(self, Requested, Pitch, Gripper, Seed, Configuration, SceneId, SceneRequired, SceneCarry) -> tuple:
        """Everything a send_ik route depends on but where the arm starts (FindPrePlan checks that): the target, wrist
        pitch and gripper opening, the warm start, the scene asked for and the object carried, the configuration, the
        motion epoch (a Stop, Hold, Coast or any motion moves it on), the throttle (the waypoint reach depends on it),
        and the planner and collision model versions. Called with the lock."""
        Initial, Elbow = Seed
        return (RoutePrePlanVersion, Collision.PlannerVersion, Collision.Model["Version"], Configuration, self.MotionEpoch,
                self.MotionSpeedPercent, tuple(float(Requested[Axis]) for Axis in ("x", "y", "z")), float(Pitch), Gripper,
                None if Initial is None else tuple(sorted(Initial.items())), Elbow, SceneId, bool(SceneRequired),
                SceneCarry, json.dumps(getattr(self, "SceneCarried", None), sort_keys=True, default=str))

    def FindPrePlan(self, Key, SceneId=None, Failed=False) -> dict[str, Any] | None:
        """The newest pre-plan (PrePlanIk, PrePlanHome) for Key, planned or still planning, on this bus, from within
        PREPLAN_START_TOLERANCE_RAW of where every joint is now, and with its named scene still current; else None.
        Failed: one whose planning failed too (PrePlanHome keeps those, so it is not planned again). Called with the lock."""
        if SceneId:
            try:
                SceneSafety.Check(SceneId, calibration.camera_model())
            except ValueError:
                return None  # planned again, the bind refuses it as it always did
        for Entry in reversed(self.PrePlans):
            if (Entry["Key"] == Key and Entry["Bus"] is self.bus and (Failed or Entry["Error"] is None)
                    and all(self._circular_raw_distance(Entry["StartRaw"][Name], Servo.present_raw)
                            <= PREPLAN_START_TOLERANCE_RAW for Name, Servo in self.servos.items())):
                return Entry
        return None

    def PrePlanSkipReason(self) -> str | None:
        """Why no route is planned ahead now, or None. Called with the lock."""
        if self.HandGuide is not None:
            return "hand guiding"
        if self.CalibrationActive:
            return "calibration running"
        if self.MotionInProgress() or self.MotionsStarting:
            return "the arm is moving or a motion is starting"
        if not self.arm_connected or not self.torque_enabled:
            return "the arm is not connected and holding"
        if self.MotionFault:
            return "a motion fault is latched"
        if not all(Servo.FeedbackOk for Servo in self.servos.values()):
            return "no joint feedback"
        return None

    def PrePlanIk(self, Target: dict, GripperRaw: Any = None, SceneId=None, SceneRequired=False,
                  SceneCarry=None) -> dict[str, Any]:
        """Plan the route a send_ik with these arguments would take now, from where the arm is, and keep it (PrePlans)
        for that send. No motion, no bus write, nothing changed but the pre-plans; planned off the motor lock as send_ik
        plans, and skipped while anything moves or starts to, or hand guiding or calibration runs. A newer pre-plan
        (or a send that plans for itself) cancels one still planning; a Stop, Hold, Coast or motion makes every one
        stale. Returns {"ok": True, "ready", "cached" (one was planned or under way already), "plan_s", "stages"}, or
        {"ok": False, "skipped" or "error"}."""
        Asked = time.monotonic()
        try:
            Requested = {Axis: float(Target[Axis]) for Axis in ("x", "y", "z")}
        except (TypeError, ValueError, KeyError):
            return {"ok": False, "error": "A pre-plan needs a target with x, y and z"}
        with self.lock:
            Skip = self.PrePlanSkipReason()
            if Skip:
                return {"ok": False, "skipped": Skip}
            try:
                Pitch = float(Target.get("wrist_pitch", self.target_wrist_pitch_deg))
                if not all(math.isfinite(Value) for Value in [*Requested.values(), Pitch]):
                    raise ValueError("Motion coordinates must be finite")
                Gripper = None if GripperRaw is None else self.GripperWithTipTarget(GripperRaw)
            except (TypeError, ValueError) as Error:
                return {"ok": False, "error": str(Error)}
            Configuration = self.ConfigurationKey()
            Snapshot = self.PlanningSnapshot()
            Seed = self.IkPlanSeed(Snapshot, Requested, Pitch, Configuration)
            Key = self.RoutePlanKey(Requested, Pitch, Gripper, Seed, Configuration, SceneId, SceneRequired, SceneCarry)
            Existing = self.FindPrePlan(Key, SceneId)
            if Existing is not None:
                return {"ok": True, "cached": True, "ready": Existing["Event"].is_set(), "plan_s": Existing["PlanSeconds"],
                        "stages": None if Existing["Path"] is None else len(Existing["Path"])}
            self.PrePlanGeneration += 1
            Live, Epoch, Generation = self, self.MotionEpoch, self.PrePlanGeneration
            Snapshot.PlanningCancel = lambda: Live.MotionEpoch != Epoch or Live.PrePlanGeneration != Generation
            Entry = {"Key": Key, "Bus": self.bus, "Epoch": Epoch, "Configuration": Configuration, "Snapshot": Snapshot,
                     "StartRaw": {Name: Servo.present_raw for Name, Servo in self.servos.items()},
                     "Event": threading.Event(), "Error": None, "Path": None, "SceneFallback": None,
                     "FullAllowance": False, "PlanSeconds": None}
            Kept = [Each for Each in self.PrePlans if Each["Event"].is_set() and Each["Error"] is None and not Each.get("Home")]
            # Home's own pre-plan (PrePlanHome) stays beside them, whatever its state.
            self.PrePlans = ([Each for Each in self.PrePlans if Each.get("Home")]
                             + Kept[max(0, len(Kept) - PREPLAN_KEEP + 1):] + [Entry])
        try:
            Path, SceneFallback, FullAllowance = self.PlanIkRoute(Snapshot, Requested, Pitch, Gripper, Seed, None,
                                                                  SceneId, SceneRequired, SceneCarry)
            Entry.update(Path=Path, SceneFallback=SceneFallback, FullAllowance=FullAllowance,
                         PlanSeconds=round(time.monotonic() - Asked, 3))
        except Exception as Exc:
            Entry["Error"] = str(Exc) or type(Exc).__name__
        finally:
            Entry["Event"].set()
        if Entry["Error"] is not None:
            return {"ok": False, "error": Entry["Error"]}
        return {"ok": True, "cached": False, "ready": True, "plan_s": Entry["PlanSeconds"], "stages": len(Entry["Path"])}

    def send_ik(self, slow: bool = False, Target: dict | None = None, PlanId: str | None = None,
                GripperRaw: Any = None, SceneId=None, SceneRequired=False, SceneCarry=None,
                UntilContact: bool = False, ContactMonitor: Any = None) -> tuple[bool, str]:
        """A Cartesian move. GripperRaw: a gripper goal that opens the jaws on the way (GRIPPER_WITH_TIP_OPEN_BY).
        A route planned ahead for exactly this move from where the arm is (PrePlanIk, FindPrePlan) starts without
        planning again, through the same checks as one planned here.
        UntilContact: a contact advance (ContactStop.py): the same route, run slowly and ended, holding, where the arm
        meets something that resists. Only a short move straight to its target (the planner's stages along the one
        joint-space line), the gripper as it is: anything else is refused, nothing sent. ContactMonitor: the advance's
        monitor class (ContactStop.Monitor's signature; default ContactStop.Monitor): press_down's adds its own load rule
        (RouteRunner.PressMonitor)."""
        Asked = time.monotonic()
        Starting = object()
        self.MotionsStarting.add(Starting)  # no depth-camera open starts from here until the route does (or is refused)
        try:
            self.WaitForCameraOpen()
            with self.lock:
                if self.CalibrationActive and not PlanId:
                    raise ValueError("Stop calibration before another motion")
                self.MotionPreflight()
                if not PlanId:
                    self.HoldIfNearlyThere()
                if self.MotionRoute or self.RouteResumePending() or any(S.command_raw is not None for S in self.servos.values()):
                    raise ValueError("Wait for this motion to finish, or press Stop before another move")
                if GripperRaw is not None and PlanId:
                    raise ValueError("A calibration motion does not move the gripper")
                if UntilContact and (GripperRaw is not None or PlanId or Target is None):
                    raise ValueError("A contact advance is a tip move to a target, on its own: no gripper, no calibration plan. "
                                     "No motion sent.")
                Gripper = None if GripperRaw is None else self.GripperWithTipTarget(GripperRaw)
                Epoch, Bus, Configuration = self.MotionEpoch, self.bus, self.ConfigurationKey()
                Snapshot = self.PlanningSnapshot()
                StartRaw = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
                Plan = self.CalibrationPlans.get(PlanId) if PlanId else None
                if PlanId and (Plan is None or Plan["configuration"] != Configuration):
                    raise ValueError("Calibration plan is stale. Start calibration again.")
                # ponytail: stamped plans require a live prepare token; legacy white-box injections without the key bypass.
                if PlanId and Plan is not None and "prepare_token" in Plan:
                    if self.CalibrationPrepareToken is None or Plan["prepare_token"] != self.CalibrationPrepareToken:
                        raise ValueError("Start calibration with /selfcal/prepare before plan motion.")
                Requested = dict(self.target_cm) if Target is None else {Axis: float(Target[Axis]) for Axis in ("x", "y", "z")}
                Pitch = self.target_wrist_pitch_deg if Target is None else float(Target.get("wrist_pitch", self.target_wrist_pitch_deg))
                if Plan and Target is None:
                    Requested = forward_tip_position(Snapshot.arm_geometry, Plan["angles"])
                    Pitch = wrist_tip_pitch_degrees(Snapshot.arm_geometry, Plan["angles"])
                if not all(math.isfinite(Value) for Value in [*Requested.values(), Pitch]):
                    raise ValueError("Motion coordinates must be finite")
                if UntilContact:
                    Tip = forward_tip_position(Snapshot.arm_geometry, self._current_ik_angles())
                    Travel = math.sqrt(sum((float(Tip[Axis]) - Requested[Axis]) ** 2 for Axis in ("x", "y", "z")))
                    if Travel > ContactStop.MaxTravelCm:
                        raise ValueError(f"A contact advance goes at most {ContactStop.MaxTravelCm:g} cm; this target is "
                                         f"{Travel:.1f} cm from the tip. No motion sent.")
                Seed = (None, None) if Plan else self.IkPlanSeed(Snapshot, Requested, Pitch, Configuration)
                # A route planned ahead for this very move (calibration motions are never planned ahead).
                Ready = None if PlanId else self.FindPrePlan(
                    self.RoutePlanKey(Requested, Pitch, Gripper, Seed, Configuration, SceneId, SceneRequired, SceneCarry),
                    SceneId)
                if Ready is None:
                    self.PrePlanGeneration += 1  # this send plans for itself: a pre-plan still planning is stale
                self.HomePrePlanGeneration += 1  # and Home's, planned from where the arm is about to leave
            if Plan:
                slow = True
            PrePlanned = None
            if Ready is not None and Ready["Event"].wait(PREPLAN_WAIT_S) and Ready["Error"] is None:
                # Planned from Ready's start under the very same key: every check below runs on it as on a fresh route.
                PrePlanned = Ready
                Snapshot, StartRaw = Ready["Snapshot"], Ready["StartRaw"]
                Path, SceneFallback, FullAllowance = Ready["Path"], Ready["SceneFallback"], Ready["FullAllowance"]
            else:
                if Ready is not None:
                    with self.lock:
                        self.PrePlanGeneration += 1  # it failed, was cancelled or is still planning: plan here instead
                Path, SceneFallback, FullAllowance = self.PlanIkRoute(Snapshot, Requested, Pitch, Gripper, Seed, Plan,
                                                                      SceneId, SceneRequired, SceneCarry)
            if UntilContact:
                Along = lambda Raw: {Name: self._slider_track_pos(Servo, Raw[Name]) for Name, Servo in self.servos.items()}
                if not ContactStop.StraightRun(Along(StartRaw), [Along(Point) for Point in Path]):
                    # The planner went round something its 6 degree gates could not certify the line past. The line
                    # itself may still be clear (2026-12-02: beside the cart every real push-in was refused here):
                    # certify it through finer gates, with the same checks, before refusing. The camera's measured
                    # obstacles are estimates, as in PlanIkRoute: when only they block the line, it is certified
                    # against the certain geometry alone (the advance is slow and stops where it meets something).
                    Straight = Snapshot.PlanStraightRoute(Path[-1])
                    if Straight is None and SceneHasObstacles(Snapshot):
                        Snapshot.BindScene(None)
                        Straight = Snapshot.PlanStraightRoute(Path[-1])
                        if Straight is not None:
                            SceneFallback = SceneFallback or "the camera's measured obstacles left no straight line for the contact advance"
                    if Straight is None or not ContactStop.StraightRun(Along(StartRaw), [Along(Point) for Point in Straight]):
                        raise ValueError(f"A contact advance runs straight to its target; the checked route there ({len(Path)} "
                                         "stages) goes round something, and the straight line could not be certified. "
                                         "No motion sent.")
                    Path = Straight
            if PlanId:
                SelfCalibration.RecordEvent("BasketRoute", {"plan_id": PlanId, "start_raw": StartRaw,
                    "waypoints_raw": Path, "collision_version": Collision.Model["Version"],
                    "route_planner_version": Collision.PlannerVersion, "configuration": Configuration})
            Clash = Snapshot.PeerRouteClash(Path, StartRaw)  # beside the other arm's route (both arms at once)
            if Clash:
                raise ValueError(Clash)
            self.WaitForCameraOpen()
            with self.lock, self.MotionStartGate():
                if Epoch != self.MotionEpoch or Bus is not self.bus or Configuration != self.ConfigurationKey():
                    raise ValueError("Motion cancelled: arm state or configuration changed during planning")
                self.MotionPreflight()
                if self.MovedDuringPlanning(StartRaw, FullAllowance):
                    raise ValueError(f"Arm moved during planning ({self.PlanningDrift(StartRaw, FullAllowance)}); retry from its new position")
                Refusal = self.PeerPlanRefusal(Snapshot, Path)
                if Refusal:
                    raise ValueError(Refusal)
                # A scene that changed or would expire mid-route is no collision: the route (planned around it, so clear of
                # the certain geometry too) runs without it instead of being refused.
                Refusal = self.SceneDispatchRefusal(Snapshot, StartRaw, Path)
                if Refusal:
                    SceneFallback = SceneFallback or Refusal
                    Snapshot.ActiveScene = None
                if QueuedCommandStale():
                    raise ValueError("Motion cancelled: Stop, Hold or Coast was pressed after it was sent")
                self.SetGripStrength(Path, StartRaw)  # a route that opens the jaws on the way: full strength again
                self.CalibrationActive = bool(PlanId)
                self.target_cm, self.target_wrist_pitch_deg = Requested, Pitch
                try:
                    self.AdoptScene(Snapshot)
                    self.StartMotionRoute(Path, Calibration=slow, PlannedStart=StartRaw, PlanSeconds=time.monotonic() - Asked,
                                          Contact=(ContactMonitor or ContactStop.Monitor)(time.monotonic(), dict(Requested), Pitch)
                                          if UntilContact else None)
                    if PrePlanned is not None and self.MotionRoute is not None:
                        self.MotionRoute["PrePlanSeconds"] = PrePlanned["PlanSeconds"]
                except RouteHeld as Held:
                    return False, str(Held)
                except Exception as Exc:
                    self.StopMotion(f"Motion write failed: {Exc}", Latch=True)
                    return False, self.status
                if SceneFallback:
                    self.status = (f"{self.status} Routed without the camera's measured obstacles (checked against the robot's"
                                   f" body, the basket and the floor only): {SceneFallback}")
                    self.RecordBridgeEvent("scene_fallback", SceneFallback, Diagnostic=True)
                return True, self.status

        except Exception as Exc:
            return False, str(Exc)
        finally:
            self.MotionsStarting.discard(Starting)

    def ArmFrames(self, Angles: dict[str, float]) -> tuple[list[list[float]], list[list[float]] | None]:
        """Display-frame joints (as the app draws them) for IK angles, and the gripper link's 4x4 pose
        in the same frame (None without the CAD model). Geometry only: no servo is read.

        The link's 3x3 carries the display frame's mirrored X, so a point q fixed on the gripper sits
        at R q + t: the roll-aware tape check (RobotReference) predicts the red tape that way.
        """
        Offset = self.WorkspaceOffset()
        Joints = [[Point["x"] + Offset["x"], Point["y"] + Offset["y"], Point["z"] + Offset["z"]]
                  for Point in self._display_joints(forward_joint_positions(self.arm_geometry, Angles))]
        if self.arm_geometry.get("model") != "SO101Cad":
            return Joints, None
        Display = np.diag([-1.0, 1.0, 1.0, 1.0])
        Display[:3, 3] = [Offset["x"], Offset["y"], Offset["z"]]
        return Joints, (Display @ Cad.Forward(self.arm_geometry, Angles)[0]["gripper_link"]).tolist()

    def ArmLinkBoxes(self, Angles: dict[str, float]) -> list[dict[str, Any]] | None:
        """The collision model's link boxes (CollisionModel.json ArmBoxes, the moving jaw at its angle) at IK
        angles, display frame: {"name", "centre", "axes" (columns: the box's axes), "half"} (cm), or None
        without the CAD model; and the mounting collar's whole pan revolution (BasketCollision.CollarSweep),
        where the arm's fixed base and shoulder stand ("fixed": the servo cables hang about it). The measured
        scene leaves the arm's own points out with them (SceneGeometry.Build)."""
        if self.arm_geometry.get("model") != "SO101Cad":
            return None
        Offset = self.WorkspaceOffset()
        Display = np.diag([-1.0, 1.0, 1.0, 1.0])
        Display[:3, 3] = [Offset["x"], Offset["y"], Offset["z"]]
        Links, _ = Cad.Forward(self.arm_geometry, Angles)
        Boxes = []
        for Box in Collision.Model["ArmBoxes"]:
            Transform, Bounds = Display @ Links[Box["Link"]], np.asarray(Box["BoundsCm"], dtype=np.float64)
            if Box["Link"] == "shoulder_link":
                Sweep = Collision.CollarSweep(Bounds)
                Low, High = Display[:3, :3] @ Sweep[0] + Display[:3, 3], Display[:3, :3] @ Sweep[1] + Display[:3, 3]
                Boxes.append({"name": f"{Box['Name']} revolution", "centre": ((Low + High) / 2).round(3).tolist(),
                              "axes": np.eye(3).tolist(), "half": (np.abs(High - Low) / 2).round(3).tolist(), "fixed": True})
            Boxes.append({"name": Box["Name"], "centre": (Transform[:3, :3] @ Bounds.mean(axis=0) + Transform[:3, 3]).round(3).tolist(),
                          "axes": Transform[:3, :3].round(6).tolist(), "half": ((Bounds[1] - Bounds[0]) / 2).round(3).tolist()})
        return Boxes

    def CaptureArmPose(self, CaptureTime: float | None, ReferenceRaw: dict[str, int] | None = None) -> dict[str, Any]:
        """Display-frame joints (as the app draws them) for a capture taken at CaptureTime
        (wall clock), when the arm has held still since; else {"ok": False, "reason"}.

        /locate checks the camera against the gripper's tape and masks the arm out of the
        measurements with this pose, so a pose from after the arm moved must not be used.
        gripper_link is the gripper link's pose from the same angles (ArmFrames). ReferenceRaw,
        raw steps for some servos (the calibration's wrist roll, RobotReference.ReferenceRaw),
        adds "reference": the same pose with those servos there ({"servos_raw", "joints",
        "gripper_link"}), where the roll-aware tape check takes the tape's place on the gripper.
        """
        with self.lock:
            if self.HandGuide is not None:
                # No camera capture while guiding (docs/HandGuide.md D5): a hand moves the arm between the frame and now.
                return {"ok": False, "reason": "hand guiding"}
            if not self.arm_connected or not all(Servo.FeedbackOk for Servo in self.servos.values()):
                return {"ok": False, "reason": "arm not connected"}
            # The joint record runs only while torque is on (RecordMotionTrace): a limp arm
            # moved by hand after the capture would leave no trace.
            if not self.torque_enabled:
                return {"ok": False, "reason": "torque off"}
            if self.MotionRoute is not None or any(Servo.command_raw is not None for Servo in self.servos.values()):
                return {"ok": False, "reason": "arm moving"}
            Raw = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
            Age = max(0.0, time.time() - CaptureTime) if CaptureTime is not None else 0.0
            Now = time.monotonic() - self.MotionTraceStart
            Since = Now - Age - 0.2
            Trace = list(self.MotionTrace)
            Angles = self._current_ik_angles()
            Pinned = {Name: int(Value) for Name, Value in (ReferenceRaw or {}).items() if Name in self.servos}
            PinnedAngles = {**Angles, **{Name: self._ik_angle_from_raw(self.servos[Name], Value) for Name, Value in Pinned.items()}}
        if not Trace or Trace[0]["t"] > Since:
            return {"ok": False, "reason": "no joint record back to the capture"}
        # Unbroken from the last frame before the capture window up to now.
        First = max(Index for Index, Frame in enumerate(Trace) if Frame["t"] <= Since)
        Times = [Frame["t"] for Frame in Trace[First:]] + [Now]
        if max(Later - Earlier for Earlier, Later in zip(Times, Times[1:])) > CAPTURE_TRACE_GAP_S:
            return {"ok": False, "reason": "joint record interrupted since the capture"}
        if any(self._circular_raw_distance(Frame["joints"][Name][0], Raw[Name]) > CAPTURE_STILL_RAW
               for Frame in Trace if Frame["t"] >= Since for Name in MOTOR_NAMES):
            return {"ok": False, "reason": "arm moved since the capture"}
        Joints, Link = self.ArmFrames(Angles)
        Pose = {"ok": True, "joints": Joints, "servos_raw": Raw, "gripper_link": Link}
        Boxes = self.ArmLinkBoxes(Angles)
        if Boxes is not None:
            Pose["link_boxes"] = Boxes  # the arm itself, left out of the measured scene (SceneGeometry.Build)
        if Pinned:
            PinnedJoints, PinnedLink = self.ArmFrames(PinnedAngles)
            Pose["reference"] = {"servos_raw": {**Raw, **Pinned}, "joints": PinnedJoints, "gripper_link": PinnedLink}
        return Pose

    def state_snapshot(self) -> dict[str, Any]:
        # Nothing under the motor lock touches the disk or serialises much: the files the state names are read (or found
        # unchanged) before it, and the configuration key is written after it from what it was taken from (2026-10-19
        # control stall: 1719 ms waiting on a snapshot that read WorkspaceFrame.json under the lock).
        if not self.lock.HeldHere():
            WorkspaceFrameFile.Refresh()
            self.HandGuideCalibrationData()
        with self.lock:
            ik_angles = self._current_ik_angles()
            display_angles = self._display_angles(ik_angles)
            joint_positions = self._display_joints(
                forward_joint_positions(self.arm_geometry, ik_angles)
            )
            Configuration = self.ConfigurationInputs()
            # A route held after a joint left it and about to carry on (HoldRouteExit) still reads as that route moving.
            Resuming = self.RouteResumePending()
            State = {
                "type": "state",
                "servos": {
                    name: {
                        "feedback_ok": servo.FeedbackOk,
                        "moving": servo.command_raw is not None or self.MotionRoute is not None or Resuming is not None,
                        "present_raw": servo.present_raw,
                        "target_raw": servo.target_raw,
                        "gui_angle_raw": servo.gui_angle_raw,
                        "range_min": servo.range_min,
                        "range_max": servo.range_max,
                        "arc_inverted": servo.arc_inverted,
                        # Squeezing an object it closed on (HoldGrasp); target_raw follows the jaws.
                        "grasp_hold": servo.GraspHold,
                        # Measured outside its slider limits (hand-posed, or the limits moved): it holds there and
                        # only a commanded, checked move brings it back (audit H3, M8).
                        "outside_limits": not self._contains_raw(servo, servo.present_raw),
                    }
                    for name, servo in self.servos.items()
                },
                "home_raw": dict(self.home_preset),
                "cad_alignment": self.arm_geometry.get("CadAlignment"),
                "cad_source_commit": Cad.Model["SourceCommit"],
                "ik_solver_version": Cad.SolverVersion,
                "ik_solver_source": IkSolverSource,
                "workspace_offset": self.WorkspaceOffset(),
                "safety_version": SafetyVersion,
                # The bridge's code contract with the page (BridgeVersion.json): the page names a bridge running other code.
                "bridge_version": BridgeVersion,
                "scene_version": SceneVersion,
                "robot_reference_version": RobotReferenceVersion,
                "protection_version": ProtectionVersion,
                # Hand guiding (docs/HandGuide.md): on, its phase and roles, how the last session ended, the calibration.
                "hand_guide_version": HandGuideVersion,
                "hand_guide": self.HandGuideSnapshot(),
                "protection": {"enabled": True, "trip": self.ProtectionTrip, "telemetry": self.ProtectionTelemetry,
                               # Confirmed stalls and overloads no motion starts past until acknowledged (clear_fault) or the
                               # arm is reconnected: joint, cause, reason, where it stopped (present_raw, target_raw), at_s.
                               "acknowledge": [{Key: Value for Key, Value in Trip.items() if Key != "details"}
                                               for Trip in self.TripsToAcknowledge.values()],
                               "glitches": list(self.ProtectionGlitches),
                               "temperature_limit_c": ProtectionTemperatureC, "stall_seconds": ProtectionStallSeconds,
                               # A later frame trips while anything moves; a still arm is read again instead.
                               "heartbeat_version": HeartbeatVersion,
                               "heartbeat_limit_ms": round(ControlHeartbeatLimitS * 1000),
                               "control_delays": list(self.ControlDelays),
                               # Late or long control frames and what they waited for (NoteControlStall).
                               "control_stalls": list(self.ControlStalls)},
                # The measured scene the running route was certified against, if any (cleared when the route ends).
                "active_scene_id": (self.ActiveScene or {}).get("id"),
                # The USB serial link: "down" while the bridge reopens a lost port, drop and
                # recovery counts, and the latest drop in plain words (ServiceSerialLink).
                "serial_link": self.SerialLinkSnapshot(),
                "collision_version": Collision.Model["Version"],
                "route_planner_version": Collision.PlannerVersion,
                "route_executor_version": RouteExecutorVersion,
                "motion_tuning": dict(self.MotionTuning), "servo_tuning": self.ServoTuningSnapshot(),
                "speed_control_version": SpeedControlVersion,
                # send_ik takes gripper_raw: an opening the route makes while the arm moves.
                "gripper_with_tip_version": GripperWithTipVersion,
                # move_servo takes "grip" with a gripper close (GripStrength.py), and the level the gripper's
                # Torque_Limit is lowered for now ({"level", "torque_limit"}; None: full strength).
                "grip_strength_version": GripStrength.Version,
                "grip_strength": self.GripStrength,
                # The gripper's last load reading (SampleGripperLoad): a hint for the model, never a gate.
                "gripper_load": self.GripperLoad,
                # send_ik takes "until_contact" (ContactStop.py): a slow advance that ends, holding, where the arm meets
                # something that resists; and how the last one ended ({"contact", "target_cm", "tip_cm", "short_cm", ...}),
                # None once any other motion has started since.
                "contact_stop_version": ContactStop.Version,
                "contact_advance": self.ContactAdvance,
                # POST /ik/preplan plans a send_ik route ahead (PrePlanIk).
                "route_preplan_version": RoutePrePlanVersion,
                # POST /home/preplan plans Home's route ahead (PrePlanHome), for the arm it names.
                "home_preplan_version": HomePrePlanVersion,
                "motion_speed_maximum_multiplier": MotionSpeedMaximumMultiplier,
                "motion_speed_percent": self.MotionSpeedPercent,
                "minimum_tip_height_cm": None,
                "motion_route": ({"stage": self.MotionRoute["Index"] + 1, "stages": len(self.MotionRoute["Path"])}
                                 if self.MotionRoute is not None else
                                 {"stage": Resuming["Stage"], "stages": Resuming["Stages"], "held": True} if Resuming else None),
                "route_exit_version": RouteExitVersion,
                "hold_settle_version": HoldSettleVersion,
                # Hold goals past the target by the gravity feedforward and hold integral (GravityFeedforward, HoldIntegral):
                # per joint parked that way, its true target and the two parts of its goal's offset (raw steps).
                "gravity_ff_version": GravityFfVersion,
                "hold_offsets": {Name: {"target_raw": Each.HoldOffsetTarget, "ff_raw": Each.HoldFfRaw,
                                        "integral_raw": Each.HoldIntegralRaw, "frozen_error_raw": Each.HoldIntegralFrozen}
                                 for Name, Each in self.servos.items() if Each.HoldOffsetTarget is not None},
                # A clean "torque off" reading is re-asserted instead of coasting the arm (ReassertCleanTorqueOff).
                "torque_reassert_version": TorqueReassertVersion,
                "motion_timeout_ms": self.MotionTimeoutMs,
                "motion_fault": self.MotionFault,
                # The latest fault, trip or abort as recorded (RecordBridgeEvent), kept after a
                # Hold clears motion_fault: kind, reason, joint and the measured values.
                "last_bridge_event": self.LastBridgeEvent,
                # Less the steps of a route held and carried on (RouteResumeHidden): that is one motion to the page.
                "motion_epoch": self.MotionEpoch - self.RouteResumeHidden,
                "configuration_key": None,  # written after the lock (ConfigurationText)
                "torque": self.torque_enabled,
                "arm_connected": self.arm_connected,
                # {"at", "by"} after a Disconnect or Emergency Shutoff, until an explicit Connect: no page connects by
                # itself meanwhile (ConnectRefusal).
                "disconnected_on_purpose": dict(Intent) if (Intent := self.DisconnectIntent) else None,
                "status": self.status,
                "port": self.port,
                "target_cm": dict(self.target_cm),
                "wrist_pitch": self.target_wrist_pitch_deg,
                "elbow_mode": self.elbow_mode,
                "ik_angles": ik_angles,
                "display_angles": display_angles,
                "joint_positions": joint_positions,
                # Joint angle limits in the IK model frame (derived from the
                # slider ranges via the zero pose). The web app's green wrist
                # arc and wheel clamp test pitches against these, so "inside
                # the green" means the bridge will accept it.
                "ik_joint_limits": {name: [lo, hi] for name, (lo, hi) in self._ik_joint_limits().items()},
                "faults": list(self.faults.values()),
                "fault_events": self.fault_events[-5:],
                "control_age_ms": (
                    None if not self.last_refresh_s else round((time.monotonic() - self.last_refresh_s) * 1000.0)
                ),
            }
        State["configuration_key"] = ConfigurationText(Configuration)
        return State

    def CaptureCadReference(self, Confirmed: bool) -> dict[str, Any]:
        with self.lock:
            if self.HandGuide is not None:
                return {"ok": False, "error": "Hand guiding is on: press Hold here, then Coast, before recording alignment"}
            if not Confirmed:
                return {"ok": False, "error": "Match the physical arm to the displayed CAD reference pose first"}
            if self.CalibrationActive or any(Servo.command_raw is not None for Servo in self.servos.values()):
                return {"ok": False, "error": "Stop motion before recording CAD alignment"}
            if self.torque_enabled:
                return {"ok": False, "error": "Switch to Coast and support the arm before recording alignment"}
            if not self.arm_connected or not self._read_positions_locked():
                return {"ok": False, "error": "Connect the arm and obtain valid joint feedback first"}
            Alignment = copy.deepcopy(self.arm_geometry["CadAlignment"])
            Alignment["ReferenceRaw"] = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
            Alignment["UrdfAtReferenceDegrees"] = dict.fromkeys(MOTOR_NAMES, 0.0)
            Alignment["Verified"] = True
            Alignment["Version"] += 1
            Alignment["Note"] = "Operator recorded the official zero pose; independent Cartesian accuracy has not been measured."
            Alignment.pop("Placeholder", None)
            # This arm's own file (the primary arm's: CadAlignment.json, as before).
            AlignmentPath, BackupPath = self.CadAlignmentPath, self.CadAlignmentBackupPath
            AlignmentPath.parent.mkdir(parents=True, exist_ok=True)
            BackupPath.write_text(json.dumps(self.arm_geometry["CadAlignment"], indent=2) + "\n", encoding="utf-8")
            AlignmentPath.write_text(json.dumps(Alignment, indent=2) + "\n", encoding="utf-8")
            self.arm_geometry["CadAlignment"] = Alignment
            self.arm_dims = arm_ik_dimensions(self.arm_geometry)
            self._last_preview = None
            self.CalibrationPlans.clear()
            self.CalibrationPrepareToken = None
            self.MotionEpoch += 1
            for Servo in self.servos.values():
                Servo.gui_angle_raw = None
            self.target_cm = forward_tip_position(self.arm_geometry, self._current_ik_angles())
            self.target_wrist_pitch_deg = wrist_tip_pitch_degrees(self.arm_geometry, self._current_ik_angles())
            self.status = "CAD reference recorded; verify workspace coordinates before motion"
            return {"ok": True, "alignment": Alignment}

    def SetDisconnectIntent(self, OnPurpose: bool, Access: str = "local", Keep: bool = True) -> None:
        """Record (OnPurpose) or clear that the arm was disconnected on purpose. It takes no lock (one reference is
        swapped), so the /ws loop can call it while a connect holds the motor lock. Keep also writes it to disk; a
        coast passes Keep=False and calls KeepDisconnectIntent once the torque is off, so the disk never delays it."""
        self.DisconnectIntent = ({"at": time.strftime("%Y-%m-%dT%H:%M:%S"),
                                  "by": "this PC" if Access == "local" else "another device"} if OnPurpose else None)
        if Keep:
            self.KeepDisconnectIntent()

    def KeepDisconnectIntent(self) -> None:
        """Write the current intent to disk (IntentSink: only the running server has one); failures are printed."""
        if self.IntentSink is None:
            return
        with self.IntentLock:  # the newest value, read under the lock, is what ends up on disk
            try:
                self.IntentSink(self.DisconnectIntent)
            except Exception as Exc:
                print(f"[connect-intent] could not keep it on disk: {Exc}", file=sys.stderr)

    def ConnectRefusal(self, Message: dict[str, Any], Access: str = "local") -> str | None:
        """Why a connect must not run, or None (2026-10-07 audit 2 M2; Aaran's decision: nothing connects the arm or
        turns its torque on by itself from another device). Connect seeds Goal_Position, which energises the arm where
        it is. A page's own Connect click sends "explicit": true; its automatic connect on opening does not.

        Which arm is on the port decides too (ArmPorts, by its adapter's USB serial number, never the COM order; Aaran
        plugged both arms into one hub on 2026-11-17): a port that is another arm's is refused even on a click, since
        this arm's home, limits and zero pose must never drive another arm; an automatic connect connects only this
        arm's own adapter, so a port no arm claims, or one the bridge cannot identify, never connects by itself."""
        Port = str(Message.get("port", "") or "").strip()
        Identity = self.PortIdentity(Port) if Port else None
        Arms = ArmPorts.LoadArms()
        Own = ArmPorts.ArmLabel(self.ArmId, Arms)
        if Identity and Identity["arm"] not in (None, self.ArmId):
            Elsewhere = ArmPorts.PortForArm(self.ArmId)
            return (f"{Identity['port']} is the {ArmPorts.ArmLabel(Identity['arm'], Arms)} (USB serial "
                    f"{Identity['serial_number']}), not the {Own}: the {Own}'s calibration never drives another arm. "
                    + (f"The {Own} is on {Elsewhere}." if Elsewhere else f"The {Own}'s adapter is not plugged in."))
        if Message.get("explicit") is True:
            return None
        if Access != "local":
            return ("Another device connects the arm only when its Connect button is pressed: it never connects by "
                    "itself.")
        Intent = self.DisconnectIntent  # read once: SetDisconnectIntent swaps it without a lock
        if Intent:
            return (f"The arm was disconnected on purpose ({Intent['by']}, {Intent['at']}): "
                    "it connects again only when someone presses Connect.")
        if Identity is None or Identity["arm"] != self.ArmId:
            Expected = ArmPorts.ArmSerial(self.ArmId, Arms)
            if not Port:
                return f"Not connecting by itself: no port named. An automatic connect only connects the {Own}'s own adapter."
            Found = ("is not listed by Windows" if not Identity["listed"]
                     else "has a USB serial two adapters share" if Identity["ambiguous"]
                     else f"has USB serial {Identity['serial_number']}" if Identity["serial_number"] else "has no USB serial")
            return (f"Not connecting {Port} by itself: it is not the {Own}'s adapter (the {Own} is USB serial "
                    f"{Expected or 'unset in Arms.json'}; {Port} {Found}). An automatic connect only connects the {Own}'s "
                    f"own adapter: press Connect to connect {Port} anyway.")
        return None

    def PortIdentity(self, Port: str) -> dict[str, Any]:
        """Which arm's adapter is on Port now (ArmPorts.Identify: its USB serial number against Arms.json)."""
        return ArmPorts.Identify(Port)

    # ------------------------------------------------------------------
    # Hand guiding (docs/HandGuide.md)
    # ------------------------------------------------------------------

    def HandGuideNow(self) -> float:
        """The guide loop's clock: time.perf_counter (time.monotonic ticks every 15.6 ms on Windows, too coarse for the
        law's 40 ms speed estimate at 100 Hz). Tests set their own."""
        return time.perf_counter()

    def HandGuideCalibrationData(self, Cached: bool = False) -> dict | None:
        """The hand-guiding calibration (hand_guide_calibration.json), read again only when the file changed (its mtime
        or size). Cached: the last read, with no disk access (the state snapshot under the motor lock; it refreshes this
        before taking the lock); only a first use reads the file."""
        if Cached and self.HandGuideCalibrationCache is not None:
            return self.HandGuideCalibrationCache[1]
        try:
            Stat = self.HandGuideCalibrationPath.stat()
            Stamp = (Stat.st_mtime_ns, Stat.st_size)
        except OSError:
            self.HandGuideCalibrationCache = (None, None)  # no file: no calibration, until a stat finds one
            return None
        if self.HandGuideCalibrationCache is None or self.HandGuideCalibrationCache[0] != Stamp:
            self.HandGuideCalibrationCache = (Stamp, HandGuideCalibration.Load(self.HandGuideCalibrationPath))
        return self.HandGuideCalibrationCache[1]

    def HandGuideReferenceRaw(self) -> dict[str, int]:
        return {Name: int(Raw) for Name, Raw in self.arm_geometry["CadAlignment"]["ReferenceRaw"].items()}

    def HandGuideLimits(self, ReferenceRaw: dict[str, int]) -> dict[str, tuple[float, float]]:
        """Each joint's slider arc as URDF angles (rad), its two ends wrapped as the law wraps raw steps."""
        Out = {}
        for Name, Servo in self.servos.items():
            Ends = [((Raw - ReferenceRaw[Name] + 2048) % RESOLUTION - 2048) * HandGuide.STEP_RAD
                    for Raw in (Servo.range_min, Servo.range_max)]
            Out[Name] = (min(Ends), max(Ends))
        return Out

    def HandGuideFingerprint(self, Settings: dict[str, dict], ReferenceRaw: dict[str, int]) -> dict[str, Any]:
        """What a calibration was made with and must still hold: the zero pose and every servo's loop settings."""
        return {"CadAlignmentVersion": self.arm_geometry["CadAlignment"].get("Version"), "ReferenceRaw": ReferenceRaw,
                "Servos": {Name: {Key: Settings[Name][Key] for Key in ("firmware", "model", "p", "d", "i", "punch",
                                                                        "dead_zone", "offset", "mode")}
                           for Name in MOTOR_NAMES}}

    def HandGuideHeartbeat(self, Connection: str) -> None:
        """A page's hand-guiding heartbeat (every 0.5 s while it shows guiding); no lock: one dict entry is replaced."""
        self.HandGuideOwners[Connection] = self.HandGuideNow()

    def HandGuidePageClosed(self, Connection: str) -> None:
        """A page's connection closed. The owner's last heartbeat stays: the supervisor holds 3 s after it."""
        Session = self.HandGuide
        if Session is None or Session.Owner != Connection:
            self.HandGuideOwners.pop(Connection, None)

    def HandGuideReadiness(self, Message: dict[str, Any], Access: str, Connection: str | None, Mode: str):
        """Why a session may not start now (plain words), or None and what the start needs: the bus, every servo's
        fresh readings, status and settings, the fingerprint, the URDF zero pose and the slider arcs (URDF rad). Called
        with the lock; reads only."""
        What = "Hand guiding" if Mode == "guide" else "The hand-guiding calibration"
        if Message.get("explicit") is not True:
            return f"{What} starts only on its own button's click.", None
        if Access not in ("local", "password"):
            return f"{What} needs this PC or a device with the arm password.", None
        if not Connection:
            return f"{What} starts from Clancy's page (its live connection keeps it going).", None
        if not self.arm_connected or self.bus is None:
            return "Connect the arm first.", None
        if self.SerialLinkLost():
            return self.SerialLinkDownText(), None
        if self.ProtectionTrip or self.MotionFault:
            return (self.MotionFault or self.ProtectionTrip["reason"]) + ": resolve it and press Hold first.", None
        if not self.torque_enabled:
            return "Press Hold first: it starts from an arm that holds.", None
        if self.MotionInProgress() or self.RouteResumePending():  # (a prepared camera calibration is cancelled by the start, as by Stop and hold)
            return "Wait for the arm to stop moving (or press Stop and hold) first.", None
        if self.faults:
            return "A servo reports a fault: " + "; ".join(f"{F['servo']} {'/'.join(F['unload'] + F['warn'])}"
                                                          for F in self.faults.values()), None
        Outside = self.JointsOutsideLimits()
        if Outside:
            return (f"{', '.join(Name.replace('_', ' ') for Name in Outside)} {'is' if len(Outside) == 1 else 'are'} "
                    "outside the slider range: move it back in first."), None
        # still: every joint within HandGuideStillSteps over the last HandGuideStillS (the 30 Hz motion trace)
        Since = time.monotonic() - self.MotionTraceStart - HandGuideStillS  # (the motion trace's clock)
        Trace = [Frame for Frame in self.MotionTrace if Frame["t"] >= Since]
        if len(Trace) < HandGuideStillS * 20 or Trace[0]["t"] > Since + 0.1:
            return "Wait a moment: the arm has to hold still for half a second first.", None
        for Name in MOTOR_NAMES:
            Raws = [Frame["joints"][Name][0] for Frame in Trace]
            if max(self._circular_raw_distance(Raw, Raws[0]) for Raw in Raws) > HandGuideStillSteps:
                return f"Wait for the arm to hold still ({Name.replace('_', ' ')} is moving).", None
        Now = time.time()
        if any(Now - Record.get("at_s", 0.0) < HandGuideNoStallS for Record in (*self.ControlStalls, *self.ControlDelays)):
            return "The control loop paused in the last 10 s: try again in a few seconds.", None
        Bus = GuideBus(self.bus, MOTOR_NAMES)
        try:
            Present = Bus.ReadPresent()
            Status = Bus.ReadStatus()
            Settings = Bus.ReadSettings()
        except PortLostError:
            return "The USB serial link to the arm dropped.", None
        for Name in MOTOR_NAMES:
            Words = Name.replace("_", " ")
            if Present[Name] is None or Status[Name] is None or Settings[Name] is None:
                return f"{Words} did not answer: check its cable.", None
            if not Status[Name]["torque"]:
                return f"{Words} torque is off: press Hold first.", None
            if Status[Name]["lock"] != 1:
                return f"{Words} reads Lock {Status[Name]['lock']} (a restart?): press Coast, then Hold.", None
            if Settings[Name]["mode"] != OperatingMode.POSITION.value:
                return f"{Words} is not in position mode: wait for it to settle, or press Stop and hold.", None
            if not Settings[Name]["p"]:
                return f"{Words} reads a position gain of 0.", None
            if Present[Name]["status"] & sum(1 << Bit for Bit in FAULT_UNLOAD_BITS):
                return f"{Words} reports hardware status {Present[Name]['status']}.", None
        ReferenceRaw = self.HandGuideReferenceRaw()
        Alignment = self.arm_geometry["CadAlignment"]
        # The law reads every joint as wrap(raw - ReferenceRaw) x step (+ toward increasing raw): it must agree with the
        # bridge's own reading of the arm (CadKinematics), or the gravity model would push the wrong way.
        Angles = Cad.ToUrdf({Name: self._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in self.servos.items()},
                            Alignment)
        for Name in MOTOR_NAMES:
            Mine = ((self.servos[Name].present_raw - ReferenceRaw[Name] + 2048) % RESOLUTION - 2048) * HandGuide.STEP_RAD
            if abs((math.degrees(Mine - Angles[Name]) + 180.0) % 360.0 - 180.0) > 0.5:
                return (f"{Name.replace('_', ' ')} reads {math.degrees(Angles[Name]):.1f} deg in the CAD model but "
                        f"{math.degrees(Mine):.1f} deg as hand guiding reads it: its direction or zero changed."), None
        Limits = self.HandGuideLimits(ReferenceRaw)
        for Name in MOTOR_NAMES:
            # Its arc as one URDF interval: an arc across the URDF's +-180 deg would read as its own complement.
            Mine = ((self.servos[Name].present_raw - ReferenceRaw[Name] + 2048) % RESOLUTION - 2048) * HandGuide.STEP_RAD
            if not Limits[Name][0] - 0.01 <= Mine <= Limits[Name][1] + 0.01:
                return (f"{Name.replace('_', ' ')}'s slider range crosses the URDF's 180 deg: hand guiding cannot read its "
                        "limits."), None
        World = self.CollisionWorld(Scene=False)
        if World.MountReason:
            return World.MountReason, None
        return None, {"Bus": Bus, "Present": Present, "Status": Status, "Settings": Settings, "World": World,
                      "ReferenceRaw": ReferenceRaw, "Limits": Limits,
                      "Fingerprint": self.HandGuideFingerprint(Settings, ReferenceRaw)}

    def HandGuideStart(self, Message: dict[str, Any], Access: str = "local", Connection: str | None = None) -> tuple[bool, str]:
        """hand_guide {enable: true, explicit: true}: start hand guiding (docs/HandGuide.md 3.7); {enable: false}: Hold here."""
        Enable = Message.get("enable")
        with self.lock:
            if Enable is False:
                if self.HandGuide is None:
                    return True, "Hand guiding is already off"
                return self.EndHandGuide("preloaded", "Hold here: hand guiding ended, holding where it is")
            if Enable is not True:
                return False, "hand_guide needs enable: true or false"
            if self.HandGuide is not None:
                return self.HandGuide.Mode == "guide", ("Hand guiding is already on" if self.HandGuide.Mode == "guide"
                                                        else "The hand-guiding calibration is running")
            Refusal, Ready = self.HandGuideReadiness(Message, Access, Connection, "guide")
            if Refusal:
                return False, "Hand guiding not started: " + Refusal
            # The walls hold only from a clear pose: a start inside the collision guard band had none until it first
            # read clear (the law now holds such a start where it is; it is refused here first, with the reason).
            Band = self.HandGuideGuardBandIn(Ready["World"])
            if Band is not False:
                return False, ("Hand guiding not started: " + (
                    f"the arm is within {HandGuideGuardPadDeg:.0f} deg of the basket, the cart body, the camera head or the "
                    "rearward limit: move it clear first" if Band else "the collision check could not be run here"))
            Data = self.HandGuideCalibrationData()
            Problems = HandGuideCalibration.FingerprintProblems(Data, Ready["Fingerprint"])
            if Problems:
                return False, "Hand guiding not started: " + "; ".join(Problems)
            # A gripper squeezing an object keeps its squeeze (it is left out of the free joints): free, it would drop it.
            Gripping = self.servos[GRIPPER_NAME].GraspHold
            Free = tuple(Name for Name in HandGuide.FREE_JOINTS if not (Name == GRIPPER_NAME and Gripping))
            try:
                Law = HandGuideCalibration.BuildLaw(Data, Ready["Settings"], Ready["ReferenceRaw"], Ready["Limits"], Free)
            except (KeyError, TypeError, ValueError) as Exc:
                return False, f"Hand guiding not started: the calibration file is incomplete ({Exc}): calibrate again"
            Now = self.HandGuideNow()
            Readings = self.HandGuideReadings(Ready["Present"], Ready["Status"])
            HoldGoals = {Name: float(Ready["Status"][Name]["goal"]) for Name in HandGuide.COMP_JOINTS}
            Command = Law.begin(Now, Readings, HoldGoals)
            if Command.exit_kind:  # refused before any write
                return False, "Hand guiding not started: " + Command.reason.replace("start refused: ", "")
            Joints = (*HandGuide.COMP_JOINTS, *Free)
            Session = HandGuideSession("guide", Law, Ready["Bus"], Joints, Connection, Access, Now, HoldGoals,
                                       World=Ready["World"], Fingerprint=Ready["Fingerprint"], ReferenceRaw=Ready["ReferenceRaw"])
            # Every joint guided gets Acceleration 0 (no profile: the law's goals land as written) and Goal_Speed 0; the
            # free joints keep their hold goals until the start ends and they float.
            Writes = {Name: (Command.writes[Name]["goal"], Command.writes[Name]["limit"]) for Name in Command.writes}
            Writes.update({Name: (float(Ready["Status"][Name]["goal"]), 1000.0) for Name in Free})
            return self.HandGuideBegin(Session, Writes, "Hand guiding starts: keep your hands off the arm for 2 s")

    def HandGuideBegin(self, Session: HandGuideSession, Writes: dict[str, tuple[float, float]], Status: str) -> tuple[bool, str]:
        """Hand the joints of Session to the guide loop: cancel anything queued or planning, end the bridge's own hold
        corrections on them, write the first goals, start the loop. Called with the lock."""
        # Not beside another connected arm (2026-11-17, the safer default, Aaran's to decide): the guide loop and its
        # calibration sweeps never look at the other arm again once started, and the calibration moves by itself.
        Others = self.PeerArms()
        if Others:
            return False, (f"Hand guiding not started: the {Others[0].Label()} is connected. Hand guiding and its "
                           "calibration run with one arm connected only: disconnect the other first (support it).")
        # Starting, as every motion is before its last check: another arm checking now sees it (PeerMotionRefusal).
        Starting = object()
        self.MotionsStarting.add(Starting)
        try:
            with self.MotionStartGate():  # no depth-camera open starts until self.HandGuide is set (CameraMustWait)
                Refusal = self.MotionStartRefusal()
                if Refusal:
                    return False, "Hand guiding not started: " + Refusal
                self.MotionEpoch += 1
                BumpPreemptGeneration()
                self.CalibrationPlans.clear()
                self.CalibrationPrepareToken = None
                for Name in Session.Joints:
                    Servo = self.servos[Name]
                    Servo.Holding, Servo.homing, Servo.command_raw, Servo.command_speed = False, False, None, 0
                self.HandGuide = Session
        finally:
            self.MotionsStarting.discard(Starting)
        self.HandGuideOwners[Session.Owner] = Session.Since
        self.HandGuideRestoreSpeedAt = 0.0
        self.HandGuideCalibrationResult = None if Session.Mode == "calibrate" else self.HandGuideCalibrationResult
        if Session.Mode == "guide":
            Session.WallVerdict = (self.HandGuideGuardBand(Session), Session.Since)
        try:
            Session.Bus.WriteGoals(Writes, Acceleration=0)
        except PortLostError:
            self.HandGuidePortLost()
            return False, self.status
        Session.LastCycle = self.HandGuideNow()
        Session.Phase = Session.Law.phase if Session.Mode == "guide" else "sweep"
        self.RecordBridgeEvent("hand_guide", f"{'Hand guiding' if Session.Mode == 'guide' else 'Hand-guiding calibration'} on",
                               Details={"roles": self.HandGuideRoles(Session), "owner": Session.Owner,
                                        "access": Session.Access}, Diagnostic=True)
        self.status = Status
        if self.HandGuideThreaded:
            Session.Thread = threading.Thread(target=self.HandGuideLoop, args=(Session,), name="so101-hand-guide", daemon=True)
            Session.Thread.start()
        return True, self.status

    def HandGuideLoop(self, Session: HandGuideSession) -> None:
        """The guide loop's thread: HandGuideCycle every HandGuidePeriodS on deadline scheduling, raised priority."""
        try:
            if sys.platform == "win32":
                import ctypes
                Kernel = ctypes.WinDLL("kernel32", use_last_error=True)
                Kernel.GetCurrentThread.restype = ctypes.c_void_p
                Kernel.SetThreadPriority.argtypes = (ctypes.c_void_p, ctypes.c_int)
                Kernel.SetThreadPriority(Kernel.GetCurrentThread(), 2)  # THREAD_PRIORITY_HIGHEST
        except (OSError, AttributeError):
            pass
        Deadline = time.perf_counter()
        while not Session.Stop.is_set():
            with self.lock:
                if self.HandGuide is not Session:
                    return
                try:
                    self.HandGuideCycle()
                except Exception as Exc:
                    # A cycle that fails leaves nothing it can trust: limp (and the bridge's AutoCoast reads it back).
                    try:
                        self.EndHandGuide("coast", f"The hand-guiding loop failed: {Exc}: every joint goes limp")
                    except Exception as Again:
                        print(f"[hand-guide] cycle failed ({Exc}) and so did its coast ({Again})", file=sys.stderr)
                    return
            Deadline += HandGuidePeriodS
            Remaining = Deadline - time.perf_counter()
            if Remaining > 0:
                time.sleep(Remaining)
            else:
                Deadline = time.perf_counter()  # late: the law judges the gap; never catch up in a burst

    def HandGuideReadings(self, Present: dict[str, dict | None], Status: dict[str, dict | None] | None) -> dict[str, Any]:
        """GuideBus readings as the law's Reading per joint (torque and Lock only on the cycles that read them)."""
        Out = {}
        for Name in MOTOR_NAMES:
            R, S = Present.get(Name), (Status or {}).get(Name)
            if R is None:
                Out[Name] = HandGuide.Reading(ok=False)
                continue
            Out[Name] = HandGuide.Reading(ok=True, pos=float(R["pos"]), load=float(R["load"]), volts=float(R["volts"]),
                                          temp_c=float(R["temp_c"]), status=int(R["status"]),
                                          torque_on=None if S is None else bool(S["torque"]),
                                          lock=None if S is None else int(S["lock"]))
        return Out

    def HandGuideCycle(self) -> None:
        """One cycle of the guide loop, with the motor lock: one SYNC_READ of every servo (and every 4th cycle the torque
        and Lock read-back, or on the next cycle when the last one is suspect: one corrupted reply is not a restart), the
        law (or the calibration's sweep), one SYNC_WRITE of its goals. Every fault the law sees ends it limp
        (EndHandGuide "coast"); a lost USB link latches at once (HandGuidePortLost)."""
        Session = self.HandGuide
        if Session is None:
            return
        Now = self.HandGuideNow()
        Session.Cycle += 1
        try:
            Present = Session.Bus.ReadPresent()
            Status = (Session.Bus.ReadStatus() if Session.Cycle % HandGuideStatusEvery == 0 or Session.StatusRecheck
                      else None)
        except PortLostError:
            self.HandGuidePortLost()
            return
        for Name, Reading in Present.items():
            Servo = self.servos[Name]
            Servo.FeedbackOk = Reading is not None
            if Reading is not None:
                self.ProtectionTelemetry[Name] = {"temperature_c": int(Reading["temp_c"]), "at_s": time.time()}
        Session.Readings = Present
        if Session.Mode == "calibrate":
            self.HandGuideCalibrationCycle(Session, Now, Present, Status)
            return
        Verdict, At = Session.WallVerdict
        Command = Session.Law.step(Now, self.HandGuideReadings(Present, Status), wall_band=Verdict, wall_age=Now - At)
        Session.StatusRecheck = Session.Law.status_recheck
        # the measured pose from the readings the law took (a position it left out as implausible is not the arm's: it
        # would become the guard band's pose, the page's target and, at an exit, the hold's target)
        self.HandGuideTakePositions(Session, {Name: Session.Law.raw[Name] for Name in Session.Law.answering})
        self.HandGuideNotes(Session, Command)
        Session.Trace.append((round(Now - Session.Since, 3), Session.Law.phase,
                              {Name: [R["pos"], R["load"], R["speed"], R["volts"]] for Name, R in Present.items() if R is not None},
                              {Name: [round(W["goal"], 1), round(W["limit"])] for Name, W in Command.writes.items()}))
        if Command.exit_kind:
            Words = {"coast": "Hand guiding went limp: ", "anchor": "Hand guiding did not start, holding as before: "}
            self.EndHandGuide(Command.exit_kind, Words.get(Command.exit_kind, "Hand guiding ended: ") + Command.reason,
                              Command=Command)
            return
        try:
            if Command.writes:
                Session.Bus.WriteGoals({Name: (W["goal"], W["limit"]) for Name, W in Command.writes.items()})
            if Command.release:
                Session.Bus.Release(Command.release)
        except PortLostError:
            self.HandGuidePortLost()
            return
        Session.LastCycle = Now

    def HandGuideTakePositions(self, Session: HandGuideSession, Raw: dict[str, float]) -> None:
        """The servos' measured positions from the guide loop's accepted readings (as reported: HardwareRaw keeps the
        servo's own frame); a guided joint's page target follows it."""
        for Name, Value in Raw.items():
            Servo = self.servos[Name]
            Servo.present_raw, Servo.HardwareRaw = int(round(Value)) % RESOLUTION, int(round(Value))
            if Name in Session.Joints:
                Servo.target_raw = Servo.present_raw  # the page's target follows the guided arm

    def HandGuideNotes(self, Session: HandGuideSession, Command) -> None:
        """The law's events worth keeping: its phases, the start's probe, a warm servo (bridge events, and the page)."""
        Session.Phase = Session.Law.phase
        for Event in Command.events:
            if Event in ("ramp", "probe", "guide"):
                self.RecordBridgeEvent("hand_guide", f"Hand guiding phase: {Event}", Diagnostic=True)
            elif Event.startswith("probe:"):
                Joint = Event[6:].split(" ", 1)[0]
                Session.Notes.append(f"{Joint.replace('_', ' ')}: no friction help (it moved under the start's test)")
                self.RecordBridgeEvent("hand_guide", Event, Joint, Diagnostic=True)
            elif Event.startswith("warm:"):
                Joint = Event[5:]
                Session.Notes.append(f"{Joint.replace('_', ' ')} is at 50 C: it goes limp at 55 C. Support the arm or "
                                     "press Hold here")
                self.RecordBridgeEvent("hand_guide", f"{Joint} warm (50 C) while hand guiding", Joint, Diagnostic=True)
        del Session.Notes[:-6]

    def HandGuidePortLost(self) -> None:
        """The USB serial link dropped in a guide cycle. Guiding is a move in progress (MotionInProgress), so the link
        supervisor latches the drop at once: the servos keep their last goals while the port is gone, and every joint
        coasts the moment it is back (auto-coast-v1)."""
        self.ServiceSerialLink()
        if self.HandGuide is not None:
            self.EndHandGuide("coast", "USB serial link to the arm dropped while hand guiding: every joint goes limp")

    def HandGuideGuardBand(self, Session: HandGuideSession) -> bool | None:
        """Whether the measured pose, every joint padded by HandGuideGuardPadDeg, could touch the basket, the cart body,
        the camera head or the rearward limit (the law's guard band); None when it cannot be told (the law then coasts)."""
        return self.HandGuideGuardBandIn(Session.World)

    def HandGuideGuardBandIn(self, World) -> bool | None:
        """HandGuideGuardBand in this collision world (also at the entry, before a session exists)."""
        try:
            Angles = Collision.Np.array([self._ik_angle_from_raw(Servo, Servo.present_raw) for Servo in self.servos.values()])
            return World.IntervalReason(Angles - HandGuideGuardPadDeg, Angles + HandGuideGuardPadDeg) is not None
        except Exception:
            return None

    def HandGuideSupervise(self) -> None:
        """The 30 Hz control frame while a session runs. No bus traffic: the guide loop owns the bus. It watches the guide
        loop (gone, or no cycle for HandGuideHeartbeatS: limp) and the page that started it (silent for
        HandGuideOwnerGoneS: Hold here), judges the collision guard band, and keeps the motion trace and the status."""
        Session = self.HandGuide
        Now = self.HandGuideNow()
        if self.HandGuideThreaded and (Session.Thread is None or not Session.Thread.is_alive()):
            self.EndHandGuide("coast", "The hand-guiding loop stopped: every joint goes limp")
            return
        if Now - Session.LastCycle > HandGuideHeartbeatS:
            self.EndHandGuide("coast", f"The hand-guiding loop paused {(Now - Session.LastCycle) * 1000:.0f} ms: every "
                                       "joint goes limp")
            return
        if Session.Owner is not None and Now - self.HandGuideOwners.get(Session.Owner, 0.0) > HandGuideOwnerGoneS:
            Who = "this PC" if Session.Access == "local" else "another device"
            Reason = (f"{'Hand guiding' if Session.Mode == 'guide' else 'The hand-guiding calibration'} ended, holding "
                      f"where it is: the page that started it ({Who}) closed or went to sleep")
            self.RecordBridgeEvent("motion_abort", Reason)
            self.EndHandGuide("preloaded", Reason)
            return
        if Session.Mode == "guide":
            Session.WallVerdict = (self.HandGuideGuardBand(Session), Now)
        self.RecordMotionTrace()
        self.status = self.HandGuideStatus(Session)

    def HandGuideStatus(self, Session: HandGuideSession) -> str:
        if Session.Mode == "calibrate":
            Run = Session.Law
            Segment = Run.Segments[Run.Index] if 0 <= Run.Index < len(Run.Segments) else None
            return (f"Calibrating hand guiding: {Run.Progress() * 100:.0f} %"
                    + (f" ({Segment.Joint.replace('_', ' ')})" if Segment and Segment.Joint else "")
                    + "; keep clear of the arm. Stop and hold ends it, holding")
        if Session.Phase in ("preload", "ramp", "probe"):
            return "Hand guiding starts: keep your hands off the arm for 2 s"
        return ("Hand guiding: move the arm by hand; Hold here to stop. If anything goes wrong the arm goes limp: keep a "
                "hand on it")

    def HandGuideRoles(self, Session: HandGuideSession) -> dict[str, str]:
        if Session.Mode == "calibrate":
            return {Name: "sweep" for Name in MOTOR_NAMES}
        return {Name: "comp" if Name in HandGuide.COMP_JOINTS else "free" if Name in Session.Joints else "keep"
                for Name in MOTOR_NAMES}

    def EndHandGuide(self, Kind: str, Reason: str, Command=None, Release: bool = True) -> tuple[bool, str]:
        """End the session, if one runs. Kind:
        - "preloaded": Hold here (also Stop and hold, Hold, AI mode, the page gone): every joint held where it is, the
          shoulder, elbow and wrist preloaded with the model's effort, so nothing sags; during the start it is "anchor";
        - "anchor": a failed start: back to the entry hold goals (the arm was never handed over);
        - "coast": every fault: AutoCoast, every joint limp (read back, retried, latched with the reason);
        - "teardown": AutoCoast, emergency stop, Coast or disconnect end it, and their own torque-off follows.
        Both first send one Torque_Enable 0 to all six (GuideBus.Release, Lock stays 1): every joint limp at once, before
        the torque-off that follows, whose own stops (a Goal_Speed write energises these servos) leave alone a joint
        already off (StopSpeedsBeforeTorqueOff). Before, the floating joints were powered toward their stale goals at
        Torque_Limit up to 1000 for 10-25 ms first.
        The holding exits are one SYNC_WRITE (Acceleration 51, Goal_Speed 0, Torque_Limit 1000) read back, then the
        bridge's normal Hold; the profile speed follows HandGuideProfileRestoreS later."""
        with self.lock:
            Session = self.HandGuide
            if Session is None:
                return True, self.status
            if Kind == "preloaded" and Session.Mode == "guide" and Session.Law.phase in ("preload", "ramp", "probe"):
                Kind = "anchor"
            self.HandGuide = None
            self.EndStatusStreaks()
            Session.Stop.set()
            # the owner's heartbeat entry goes with its session (a heartbeat after this adds it again until that page closes)
            self.HandGuideOwners.pop(Session.Owner, None)
            if Kind in ("coast", "teardown") and Release:
                try:
                    Session.Bus.Release(MOTOR_NAMES)
                except PortLostError:
                    pass  # nothing reaches the servos: the coast is latched and sent when the link returns
            Now = self.HandGuideNow()
            self.HandGuideLast = {"kind": "coast" if Kind == "teardown" else Kind, "reason": Reason, "mode": Session.Mode,
                                  "at_s": round(time.time(), 3), "after_s": round(Now - Session.Since, 1)}
            self.HandGuideAccelerationDirty = True
            self.RecordBridgeEvent("hand_guide", f"{'Hand guiding' if Session.Mode == 'guide' else 'Hand-guiding calibration'}"
                                                 f" ended ({self.HandGuideLast['kind']}): {Reason}",
                                   Details={"after_s": self.HandGuideLast["after_s"], "cycles": Session.Cycle},
                                   Diagnostic=True)
            if Session.Mode == "guide" and Session.Trace and self.TimingSink is not None:
                try:  # never in the way of the exit below
                    self.TimingSink({"kind": "hand_guide_trace", "log": HAND_GUIDE_TRACE_LOG, "t": round(time.time(), 3),
                                     "ended": Kind, "reason": Reason, "fields": {"read": ["pos", "load", "speed", "volts"],
                                                                                 "wrote": ["goal", "limit"]},
                                     "cycles": list(Session.Trace)})
                except Exception as Exc:
                    print(f"[hand-guide] could not record its trace: {Exc}", file=sys.stderr)
            if Kind == "coast":
                return self.AutoCoast(Reason, Kind="motion_fault")
            if Kind == "teardown":
                return True, self.status
            try:
                Goals = self.HandGuideHoldGoals(Session, Kind, Reason, Command)
                Bad = list(Goals)
                for _ in range(2):
                    Session.Bus.WriteGoals({Name: (Goals[Name], 1000.0) for Name in Bad},
                                           Acceleration=NORMAL_ACCELERATION, GoalSpeed=0)
                    Back = Session.Bus.ReadStatus(Bad)
                    Bad = [Name for Name in Bad if Back[Name] is None or not Back[Name]["torque"]
                           or Back[Name]["goal"] != round(Goals[Name]) or Back[Name]["limit"] != 1000]
                    if not Bad:
                        break
            except PortLostError:
                # Nothing could be sent: the servos keep their guide goals. Latched like any drop while guiding.
                return self.AutoCoast(f"{Reason}; the USB serial link to the arm dropped before the hold was written",
                                      Kind="motion_fault")
            if Bad:
                return self.LatchMotionFault(f"{Reason}; Hold read-back mismatch after hand guiding: {', '.join(Bad)}",
                                             Joint=Bad[0])
            for Name in Goals:
                Servo = self.servos[Name]
                Servo.target_raw = Servo.present_raw
                Servo.Holding, Servo.homing, Servo.command_raw, Servo.command_speed = True, False, None, 0
            self.HandGuideRestoreSpeedAt = time.monotonic() + HandGuideProfileRestoreS  # (the control frame's clock)
            self.status = Reason
            return True, self.status

    def HandGuideHoldGoals(self, Session: HandGuideSession, Kind: str, Reason: str, Command=None) -> dict[str, float]:
        """The goals of a holding exit: the law's own (an exit it decided), else the law's exit from fresh readings; the
        calibration holds every joint where it is now, the lift, elbow and wrist with the URDF prior's gravity effort on
        top (CalibrationRun.HoldHere: the sweep's goal kept a blocked joint pushing into what blocked it). A fresh reading
        is used only where it is plausible; the measured pose (and so the hold's target) follows what was used."""
        Now = self.HandGuideNow()
        if Session.Mode == "calibrate":
            Run = Session.Law
            Goals = Run.HoldHere(Now, Session.Bus.ReadPresent())
            self.HandGuideTakePositions(Session, Run.HeldRaw)
            return {Name: float(Goal) for Name, Goal in Goals.items()}
        if Command is None or not Command.writes:
            Fresh = Session.Bus.ReadPresent()
            Command = HandGuide.Command()
            Session.Law._exit(Command, Kind, Reason, fresh={Name: R for Name, R in self.HandGuideReadings(Fresh, None).items()
                                                             if Name in Session.Joints}, t=Now)
        self.HandGuideTakePositions(Session, {Name: Raw for Name, Raw in Session.Law.held_raw.items() if Name in Session.Joints})
        return {Name: float(Write["goal"]) for Name, Write in Command.writes.items() if Name in Session.Joints}

    def HandGuideRestoreProfile(self) -> None:
        """HandGuideProfileRestoreS after a holding exit: the hold's profile speed, as _stop_slider_velocity_locked leaves it."""
        self.HandGuideRestoreSpeedAt = 0.0
        if not self.arm_connected or self.bus is None or not self.torque_enabled or self.MotionFault:
            return
        Speed = max(1, round(NORMAL_GOAL_SPEED * self.ActiveMotionSpeedPercent() / 100))
        for Name, Servo in self.servos.items():
            if Servo.command_raw is not None or Servo.GraspHold:
                continue
            try:
                self.bus.write("Goal_Speed", Name, Speed, normalize=False, num_retry=1)
            except Exception as Exc:
                self.RaiseIfSerialLinkLost(Exc)
                self.LatchMotionFault(f"{Name} hold profile write failed after hand guiding: {Exc}", Joint=Name,
                                      Details={"error": str(Exc)})
                return

    def HandGuideCalibrate(self, Message: dict[str, Any], Access: str = "local", Connection: str | None = None) -> tuple[bool, str]:
        """hand_guide_calibrate {explicit: true}: the sweeps of docs/HandGuide.md 5 from where the arm holds (each joint
        through a stretch of its range, its excursions collision-checked before anything moves), then the fit, which
        saves hand_guide_calibration.json only if every acceptance check passes. {enable: false} stops it, holding."""
        with self.lock:
            if Message.get("enable") is False:
                if self.HandGuide is None or self.HandGuide.Mode != "calibrate":
                    return True, "The hand-guiding calibration is not running"
                self.HandGuideCalibrationResult = {"ok": False, "error": "stopped", "at_s": round(time.time(), 3)}
                return self.EndHandGuide("preloaded", "Hand-guiding calibration stopped, holding where it is")
            if self.HandGuide is not None:
                return False, "Press Hold here first: hand guiding is on"
            Refusal, Ready = self.HandGuideReadiness(Message, Access, Connection, "calibrate")
            if Refusal:
                return False, "Hand-guiding calibration not started: " + Refusal
            if self.servos[GRIPPER_NAME].GraspHold:
                return False, "Hand-guiding calibration not started: the gripper holds an object: open it first"
            Present, Status = Ready["Present"], Ready["Status"]
            Volts = [Present[Name]["volts"] for Name in MOTOR_NAMES]
            Entry = HandGuide.GuideParams()
            if min(Volts) < Entry.volt_entry_min or max(Volts) - min(Volts) > Entry.volt_spread_max:
                return False, (f"Hand-guiding calibration not started: the servo supply reads {min(Volts):.1f}-{max(Volts):.1f} V "
                               f"(at least {Entry.volt_entry_min:.1f} V, within {Entry.volt_spread_max:.1f} V): check the 12 V "
                               "supply and its cable")
            Hot = [f"{Name.replace('_', ' ')} {Present[Name]['temp_c']:.0f} C" for Name in MOTOR_NAMES
                   if Present[Name]["temp_c"] >= Entry.temp_entry_max_c]
            if Hot:
                return False, f"Hand-guiding calibration not started: {', '.join(Hot)}: let it cool below 50 C"
            ReferenceRaw = Ready["ReferenceRaw"]
            PresentRad = {Name: ((Present[Name]["pos"] - ReferenceRaw[Name] + 2048) % RESOLUTION - 2048) * HandGuide.STEP_RAD
                          for Name in MOTOR_NAMES}
            Segments, Problems = HandGuideCalibration.PlanSweeps(PresentRad, Ready["Limits"], **self.HandGuidePlanOptions())
            if Problems:
                return False, "Hand-guiding calibration not started: " + "; ".join(Problems)
            # Every excursion collision-checked from where the arm holds, before anything moves.
            Start = {Name: Servo.present_raw for Name, Servo in self.servos.items()}
            for Joint, Ends in HandGuideCalibration.PlanExtremes(Segments).items():
                for Deg in Ends:
                    if not Deg:
                        continue
                    Target = {Joint: round(Start[Joint] + Deg * RESOLUTION / 360.0) % RESOLUTION}
                    Begin, Goal, Budget, Relief, Reach = self.EdgeCheckArguments(Start, Target, self.StartRelief(), Budget=64)
                    Why = Ready["World"].EdgeReason(Begin, Goal, Budget=Budget, Relief=Relief, Reach=Reach)
                    if Why:
                        return False, (f"Hand-guiding calibration not started: sweeping {Joint.replace('_', ' ')} {Deg:+.0f} deg "
                                       f"from here: {Why}. Move the arm to a clear, open pose first")
            HoldGoals = {Name: float(Status[Name]["goal"]) for Name in MOTOR_NAMES}
            Run = HandGuideCalibration.CalibrationRun(Segments, HoldGoals, {Name: float(Present[Name]["pos"]) for Name in MOTOR_NAMES},
                                                      ReferenceRaw=ReferenceRaw, Settings=Ready["Settings"])
            Session = HandGuideSession("calibrate", Run, Ready["Bus"], MOTOR_NAMES, Connection, Access, self.HandGuideNow(),
                                       HoldGoals, World=Ready["World"], Fingerprint=Ready["Fingerprint"],
                                       ReferenceRaw=ReferenceRaw)
            Minutes = Run.Total / 60.0
            return self.HandGuideBegin(Session, {Name: (Goal, 1000.0) for Name, Goal in HoldGoals.items()},
                                       f"Calibrating hand guiding (about {Minutes:.0f} min): keep clear of the arm")

    def HandGuidePlanOptions(self) -> dict[str, Any]:
        """PlanSweeps options (tests shorten the calibration here)."""
        return {}

    def HandGuideCalibrationCycle(self, Session: HandGuideSession, Now: float, Present: dict[str, dict | None],
                                  Status: dict[str, dict | None] | None) -> None:
        """One cycle of the calibration's sweeps. Faults as on a route: a firmware protection bit, the supply under
        7.0 V, a servo silent for 5 cycles or with its torque off (or Lock 0) unasked: limp, each once it is read twice in
        a row (one corrupted reply is not a fault; the status registers are read again on the next cycle); 55 C for over
        temp_exit_hold_s or a joint off its path: it stops, holding where it is. Done: the fit, saved only if accepted
        (HandGuideCalibrationResult says what it found)."""
        Run = Session.Law
        Answering = {Name: R for Name, R in Present.items() if R is not None}
        Session.Misses = 0 if len(Answering) == len(Present) else Session.Misses + 1
        if Session.Misses >= 5:
            Silent = [Name for Name, R in Present.items() if R is None]
            self.EndHandGuide("coast", f"Hand-guiding calibration: {', '.join(Silent)} stopped answering: every joint goes limp")
            return
        if len(Answering) < len(Present):
            Session.LastCycle = Now  # a missed reply or two: the servos keep their goals
            return
        Unload = sum(1 << Bit for Bit in FAULT_UNLOAD_BITS)
        Params = HandGuide.GuideParams()

        def Persists(Check: str, Name: str, Bad: bool) -> bool:
            Count = Session.Suspect.get((Check, Name), 0) + 1 if Bad else 0
            Session.Suspect[(Check, Name)] = Count
            return Count >= Params.persist_reads
        for Name, R in Answering.items():
            Words = Name.replace("_", " ")
            S = (Status or {}).get(Name)
            if Persists("status", Name, bool(R["status"] & Unload)):
                self.EndHandGuide("coast", f"Hand-guiding calibration: {Words} firmware protection ({R['status']}): every joint goes limp")
                return
            if S is not None and Persists("torque", Name, Name not in Run.Released and not S["torque"]):
                self.EndHandGuide("coast", f"Hand-guiding calibration: {Words} torque went off (a restart?): every joint goes limp")
                return
            if S is not None and Persists("lock", Name, S["lock"] == 0):
                self.EndHandGuide("coast", f"Hand-guiding calibration: {Words} restarted (its Lock register reads 0): every "
                                           "joint goes limp")
                return
            if Persists("volts", Name, R["volts"] < Params.volt_min):
                self.EndHandGuide("coast", f"Hand-guiding calibration: the supply fell to {R['volts']:.1f} V: every joint goes limp")
                return
            if R["temp_c"] >= Params.temp_exit_c:
                # Only a reading that lasts: one corrupted status packet read 57-62 C on a 27 C wrist (2026-10-10).
                if Now - Session.HotSince.setdefault(Name, Now) > Params.temp_exit_hold_s:
                    self.HandGuideCalibrationResult = {"ok": False, "error": f"{Words} reached {R['temp_c']:.0f} C", "at_s": round(time.time(), 3)}
                    self.EndHandGuide("preloaded", f"Hand-guiding calibration stopped, holding: {Words} reached {R['temp_c']:.0f} C "
                                                   f"for over {Params.temp_exit_hold_s * 1000:.0f} ms")
                    return
            else:
                Session.HotSince.pop(Name, None)
        Session.StatusRecheck = any(Count for (Check, _), Count in Session.Suspect.items() if Check in ("torque", "lock"))
        Command = Run.Step(Now, Answering)
        self.HandGuideTakePositions(Session, Run.Raw)
        if Command["error"]:
            self.HandGuideCalibrationResult = {"ok": False, "error": Command["error"], "at_s": round(time.time(), 3)}
            self.EndHandGuide("preloaded", "Hand-guiding calibration stopped, holding: " + Command["error"])
            return
        if Command["done"]:
            Data, Problems, Report = HandGuideCalibration.Fit(Run.Samples, Run.SpinDowns, Run.Volts, Session.Fingerprint,
                                                              Session.ReferenceRaw, Old=self.HandGuideCalibrationData())
            if Data is not None:
                try:
                    HandGuideCalibration.Save(self.HandGuideCalibrationPath, Data)
                except OSError as Exc:
                    Data, Problems = None, [f"could not save {self.HandGuideCalibrationPath.name}: {Exc}"]
            self.HandGuideCalibrationResult = {"ok": Data is not None, "problems": Problems, "report": Report,
                                               "at_s": round(time.time(), 3)}
            self.RecordBridgeEvent("hand_guide", "Hand-guiding calibration " + ("saved" if Data else "not accepted: " + "; ".join(Problems)),
                                   Details={"report": Report}, Diagnostic=True)
            self.EndHandGuide("preloaded", "Hand-guiding calibration " + ("finished and saved: hand guiding is ready" if Data else
                                                                          "finished but not accepted: " + "; ".join(Problems)))
            return
        try:
            if Command["writes"]:
                Session.Bus.WriteGoals(Command["writes"])
            if Command["release"]:
                Session.Bus.Release(Command["release"])
        except PortLostError:
            self.HandGuidePortLost()
            return
        Session.LastCycle = Now

    def ServoDump(self) -> dict[str, Any]:
        """Every servo's registers 0..70, read only (docs/HandGuide.md G2, for the first hardware session's step S1): one
        SYNC_READ, decoded by name, Present_Load with its sign in bit 10. Never writes; refused while a session owns the bus."""
        with self.lock:
            if not self.arm_connected or self.bus is None or self.SerialLinkLost():
                return {"ok": False, "error": "Connect the arm first"}
            if self.HandGuide is not None:
                return {"ok": False, "error": "Hand guiding owns the servo bus: press Hold here first"}
            try:
                Replies = GuideBus(self.bus, MOTOR_NAMES).SyncRead(0, 71, DeadlineS=0.05)
            except PortLostError as Exc:
                return {"ok": False, "error": str(Exc)}
        Out = {}
        for Name, Reply in Replies.items():
            if Reply is None:
                Out[Name] = None
                continue
            Error, Data = Reply
            Word = lambda At: Data[At] | (Data[At + 1] << 8)
            Named = {Register: (Data[At] if Length == 1 else Word(At)) for Register, (At, Length) in
                     sorted(CONTROL_TABLE.items(), key=lambda Item: Item[1][0]) if At + Length <= len(Data)}
            for Register in ("Goal_Position", "Present_Position", "Goal_Speed", "Present_Speed", "Present_Current"):
                Named[Register] = GuideBusDecode(Named[Register], 15)
            Named["Present_Load"] = GuideBusDecode(Named["Present_Load"], 10)
            Named.update(P=Data[21], D=Data[22], I=Data[23], Punch=Data[24], Dead_Zone_CW=Data[26], Dead_Zone_CCW=Data[27],
                         Firmware=f"{Data[0]}.{Data[1]}", Present_Voltage_V=Data[62] / 10.0)
            Out[Name] = {"error_byte": Error, "registers": Named, "raw": list(Data)}
        return {"ok": True, "servos": Out}

    def HandGuideSnapshot(self) -> dict[str, Any]:
        """The state's hand_guide: whether a session runs and how, how the last one ended, and the calibration."""
        Session = self.HandGuide
        Data = self.HandGuideCalibrationData(Cached=True)
        Out: dict[str, Any] = {"version": HandGuideVersion, "on": Session is not None and Session.Mode == "guide",
                               "calibrating": Session is not None and Session.Mode == "calibrate",
                               "last_exit": self.HandGuideLast, "calibrated": Data is not None,
                               "calibrated_at": (Data or {}).get("CalibratedAt"),
                               "coast_brakes": (Data or {}).get("CoastBrakes"),
                               # what the page shows of the last calibration (its full report is in bridge_events.jsonl)
                               "calibration_result": None if self.HandGuideCalibrationResult is None else {
                                   Key: self.HandGuideCalibrationResult.get(Key) for Key in ("ok", "problems", "error", "at_s")}}
        if Session is None:
            return Out
        Now = self.HandGuideNow()
        Out.update(phase=Session.Phase, since_s=round(Now - Session.Since, 1), roles=self.HandGuideRoles(Session),
                   owner="this PC" if Session.Access == "local" else "another device",
                   notes=list(Session.Notes))
        if Session.Mode == "calibrate":
            Out["progress"] = round(Session.Law.Progress(), 3)
            return Out
        Law = Session.Law
        Out["start_left_s"] = (round(max(0.0, Law.p.preload_s + Law.p.ramp_s + 2 * Law.p.probe_s + Law.p.probe_settle_s
                                         - (Now - Session.Since)), 1) if Law.phase in ("preload", "ramp", "probe") else 0.0)
        Out["free_states"] = dict(Law.fstate)
        Out["assist"] = {Name: {"on": bool(Law.ff_on.get(Name)),
                                **({"band_top_deg_s": round(math.degrees(Law.band_top(Name, Law.volts)), 1)}
                                   if Name in Law.fcfg else {})} for Name in Law.joints}
        return Out

    def handle_command(self, message: dict[str, Any], Access: str = "local", Connection: str | None = None) -> tuple[bool, str]:
        """Run one command. Access is who sent it (RemoteAccess: "local" for this PC and the bridge's own callers,
        "password" for another device): it decides whether a connect may be automatic. Connection: the page connection
        it came on (the /ws loop's id), which a hand-guiding session keeps as its owner."""
        # A command for another arm never runs on this one (the bridge routes by "arm": RouteArm).
        Arm = message.get("arm")
        if Arm is not None and Arm != self.ArmId:
            return False, f"That command is for the {Arm} arm, not the {self.Label()}: nothing sent"
        command = str(message.get("type", ""))
        if command == "stop_motion":
            return self.StopMotion()
        if command == "hand_guide":
            return self.HandGuideStart(message, Access, Connection or getattr(_CommandContext, "Connection", None))
        if command == "hand_guide_calibrate":
            return self.HandGuideCalibrate(message, Access, Connection or getattr(_CommandContext, "Connection", None))
        if command == "connect":
            Refusal = self.ConnectRefusal(message, Access)
            if Refusal:
                return False, Refusal
            Ok, Text = self.connect(str(message.get("port", "")))
            if Ok and message.get("explicit") is True and self.DisconnectIntent:
                self.SetDisconnectIntent(False, Access)
            if Ok and self.arm_connected and not self.SurveysAtConnect:
                self.ReadServoOffsets()  # read only: shown in Arm setup, and Hold waits while one is not 0 (HoldBlock)
            return Ok, Text
        if command == "disconnect":
            # First, so an automatic connect racing this one (another page seeing the arm go) is refused already; on
            # disk once the arm coasts.
            self.SetDisconnectIntent(True, Access, Keep=False)
            try:
                return self.disconnect(disable_torque=True)
            finally:
                self.KeepDisconnectIntent()
        if command == "set_motion_speed":
            return self.SetMotionSpeed(message.get("percent"))
        if command == "set_peer_coast":
            return SetPeerCoast(message.get("enabled"))
        if command == "set_motion_tuning":
            return self.SetMotionTuning(message.get("tuning"))
        if command == "set_servo_tuning":
            # It changes the servos' control loops (RAM only): from this PC only, never another device.
            if Access != "local":
                return False, "Servo tuning is set from the PC the arm is plugged into, not another device: nothing sent."
            return self.SetServoTuning(message.get("joints"), Restore=message.get("restore") is True)
        if command == "move_servo":
            return self.move_servo(str(message.get("name", "")), message.get("raw"), message.get("scene_id"),
                                   message.get("scene_required") is True, message.get("scene_carry"), message.get("grip"))
        if command == "toggle_torque":
            return self.toggle_torque(message.get("enable"))
        if command == "clear_fault":
            return self.AcknowledgeTrips()
        if command == "go_home":
            return self.go_home()
        if command == "set_home":
            return self.set_home()
        if command == "set_servo_limits":
            return self.set_servo_limits(message)
        if command == "set_gui_angle":
            return self.set_gui_angle(message)
        if command == "set_target":
            return self.set_target(message)
        if command == "send_ik":
            return self.send_ik(slow=bool(message.get("slow", False)), Target=message.get("target"), PlanId=message.get("plan_id"),
                                GripperRaw=message.get("gripper_raw"), SceneId=message.get("scene_id"),
                                SceneRequired=message.get("scene_required") is True, SceneCarry=message.get("scene_carry"),
                                UntilContact=message.get("until_contact") is True)
        if command == "toggle_elbow":
            return self.toggle_elbow()
        if command == "zero_servo_offsets":
            # It writes the servos' EEPROM while someone supports the arm by hand: from this PC only, never another device.
            if Access != "local":
                return False, (f"Zeroing the {self.Label()}'s servo offsets is done from the PC the arm is plugged into, "
                               "not another device: nothing sent.")
            return self.ZeroServoOffsets(message.get("confirm"))
        return False, f"Unknown command: {command}"


# The joints whose limits are mirrored, not shifted, when an arm on the other mount takes the primary arm's (MapArmLimits):
# the pan turns the other way round to face the same parts of the cart. The roll's excluded window is the build's (the
# same wrist and cable on both arms), so it shifts with the zero pose like the rest. Aaran's to confirm (2026-11-17).
MirroredLimitJoints = ("shoulder_pan",)


def _IdRuns(Ids: list[int]) -> str:
    """"1-3" for [1, 2, 3], "1, 3" for [1, 3]: servo IDs in a sentence (the page's lib/SecondArm.ts IdList)."""
    Sorted, Runs, Index = sorted(set(Ids)), [], 0
    while Index < len(Sorted):
        End = Index
        while End + 1 < len(Sorted) and Sorted[End + 1] == Sorted[End] + 1:
            End += 1
        Runs.append(f"{Sorted[Index]}-{Sorted[End]}" if End - Index >= 2 else ", ".join(str(Id) for Id in Sorted[Index:End + 1]))
        Index = End + 1
    return ", ".join(Runs)


def MapArmLimits(Limits: dict[str, Any], FromReference: dict[str, int], ToReference: dict[str, int],
                 Mirror: bool) -> dict[str, tuple[int, int, bool]]:
    """Another arm's joint limits (gui_limits.json motor_raw_limits) carried over to this arm through the two zero poses
    (CadAlignment ReferenceRaw): each limit keeps its angle from the zero pose, so the slider arcs cover the same joint
    angles on the same SO-101 build, and each keeps its arc's direction (arc_inverted), which the bridge's joint angles
    depend on (_ik_angle_from_track). Mirror: an arm on the other mount, its MirroredLimitJoints reflected about the zero
    pose. Joints without a limit or a reference are left out (the full range, as with no limits saved)."""
    Out = {}
    for Name in MOTOR_NAMES:
        Entry = Limits.get(Name) if isinstance(Limits, dict) else None
        From, To = (FromReference or {}).get(Name), (ToReference or {}).get(Name)
        if not isinstance(Entry, dict) or From is None or To is None:
            continue
        Low, High = _as_int(Entry.get("min"), 0) % RESOLUTION, _as_int(Entry.get("max"), RESOLUTION - 1) % RESOLUTION
        if Low == High:
            continue
        From, To = int(From) % RESOLUTION, int(To) % RESOLUTION
        if Mirror and Name in MirroredLimitJoints:
            # The arc from Low to High (offsets a..b from the zero pose) reflected is -b..-a, run the same way round.
            Low, High = (To - (High - From)) % RESOLUTION, (To - (Low - From)) % RESOLUTION
        else:
            Low, High = (Low + To - From) % RESOLUTION, (High + To - From) % RESOLUTION
        Out[Name] = (Low, High, bool(Entry.get("arc_inverted", False)))
    return Out


class SecondArmController(BridgeController):
    """Another arm on the cart (Arms.json; the left arm, plugged into the same USB hub on 2026-11-17): the primary arm's
    controller with its own serial bus, control loop, calibration files, protection, fault and trip state, taking only
    what joint-level work needs. The primary arm (the module's `controller`) is unchanged.

    - Its files are its own (Arms.json "Data", back end/Arms/<id>/): home_preset.json, gui_limits.json, CadAlignment.json
      (hand_guide_calibration.json too, unused). Until its gui_limits.json names a joint, that joint's limits are the
      primary arm's carried over through the two zero poses, the pan mirrored for the other mount (MapArmLimits).
    - Its mount (Arms.json "Mount", a CollisionModel.json mount: "Left") gives it its own basket, body and rearward
      checks; "MountVerified" says whether Aaran has confirmed it. Its routes are checked against the primary arm where
      it stands, and the primary's against it, and only one of them moves at a time (PeerMotionRefusal).
    - It connects only on its own adapter (found by USB serial when no port is named): from its setup's Connect (explicit,
      always), or joining the primary arm's connect ("with_primary": the page's Connect, or its automatic connect on this
      PC) only once its setup is done (SetupNeeds: its servos surveyed clean at a connect, kept in Survey.json, its zero
      pose, its mount) and the primary arm is connected. Never by itself otherwise, so an arm not set up is never energised
      by anything but its own Connect.
    - Commands: those in Commands. Cartesian moves, the camera, calibration, scenes and hand guiding are the primary's.
    - Nothing moves it (MotionCommands) until its zero pose is recorded (capture_cad_reference, coasting, posed as the
      CAD reference) and every servo's Position Correction (register 31) read 0 at connect, as on the primary since
      2026-09-12 (velocity mode ignores the register, so a nonzero one jumps at every mode switch). Home needs its own
      saved Home too. Coast, Stop, the emergency stop and the protection work from connect on; Hold too, once its offsets
      read 0 (HoldBlock: Hold's sag corrections switch a joint to velocity mode, which ignores register 31).
    """

    Commands = frozenset({"connect", "disconnect", "stop_motion", "toggle_torque", "clear_fault", "move_servo", "go_home",
                          "set_home", "set_servo_limits", "set_motion_speed", "capture_cad_reference", "confirm_mount",
                          "mount_touch", "zero_servo_offsets", "set_target", "toggle_elbow", "send_ik", "set_peer_coast"})
    MotionCommands = frozenset({"move_servo", "go_home", "send_ik"})
    SurveysAtConnect = True
    TipMoveOpensGripper = False   # its send_ik is a plain tip move (handle_command refuses gripper_raw)

    def __init__(self, ArmId: str, Entry: dict[str, Any]) -> None:
        self.DataFolder = BACKEND_ROOT / str(Entry.get("Data") or f"Arms/{ArmId}")
        # What its servos said at connect (the survey; None: not connected, or not read): each one's Position Correction
        # (register 31) and angle limit window (registers 9/11). A missing servo fails the connect itself
        # (FeetechMotorsBus._verify_motors names its ID), before anything is written.
        self.ServoOffsets: dict[str, int | None] | None = None
        self.ServoAngleLimits: dict[str, tuple[int, int] | None] | None = None
        self.MissingServoIds: list[int] = []
        # The last connect's survey, kept in its folder (Survey.json, KeepSurvey: when, the servos missing, each one's
        # Position Correction and angle limit window), so its setup is known before it connects again (SetupNeeds).
        # None: never surveyed on this machine.
        self.LastSurvey: dict[str, Any] | None = _load_json(self.DataFolder / "Survey.json") or None
        # Its mount: Arms.json "MountVerified", or Aaran's check kept in its folder (Mount.json, ConfirmMount).
        Record = _load_json(self.DataFolder / "Mount.json")
        self.MountVerified = bool(Entry.get("MountVerified", False)) or (
            Record.get("Verified") is True and Record.get("Mount") == str(Entry.get("Mount") or "Left"))
        # Its mount measured by touches (the bottle demo's touch calibration, MountTouch): the touches so far (kept in
        # MountTouches.json until cleared) and the last saved fit (MountFit.json; MountFitProblem says whether it holds).
        self.MountTouches: list[dict[str, Any]] = list(_load_json(self.DataFolder / "MountTouches.json").get("Touches") or [])
        self.MountFit: dict[str, Any] | None = _load_json(self.DataFolder / "MountFit.json") or None
        super().__init__(home_path=self.DataFolder / "home_preset.json", limits_path=self.DataFolder / "gui_limits.json",
                         geometry_path=DEFAULT_ARM_GEOMETRY, ArmId=ArmId,
                         AlignmentPath=self.DataFolder / "CadAlignment.json", Mount=str(Entry.get("Mount") or "Left"))
        self._Label = str(Entry.get("Label") or f"{ArmId} arm")
        self.HandGuideCalibrationPath = self.DataFolder / HandGuideCalibrationFile
        self.HomeSaved = self.home_path.is_file()
        self.status = f"{self._Label.capitalize()} not connected"

    # --- its own limits until it has a file of them

    def DerivedLimits(self) -> dict[str, tuple[int, int, bool]]:
        """The primary arm's limits through the two zero poses (MapArmLimits), mirrored when the mounts differ."""
        Primary = _load_json(DEFAULT_LIMITS).get("motor_raw_limits", {})
        PrimaryReference = _load_json(BACKEND_ROOT / "CadAlignment.json").get("ReferenceRaw") or {}
        PrimaryMount = WorkspaceFrameFile.Data().get("RobotFrame", {}).get("ControlledArm", "Right")
        return MapArmLimits(Primary, PrimaryReference, self.arm_geometry["CadAlignment"]["ReferenceRaw"],
                            Mirror=self.MountSide() != PrimaryMount)

    def OwnLimitNames(self) -> set[str]:
        Own = self.gui_limits.get("motor_raw_limits", {}) if isinstance(self.gui_limits, dict) else {}
        return {Name for Name, Entry in (Own.items() if isinstance(Own, dict) else ()) if isinstance(Entry, dict)}

    def _saved_limit(self, name: str) -> tuple[int, int, bool]:
        if name in self.OwnLimitNames():
            return super()._saved_limit(name)
        Derived = getattr(self, "_Derived", None)
        if Derived is None:
            Derived = self._Derived = self.DerivedLimits()
        return Derived.get(name) or super()._saved_limit(name)

    def _reload_persistent_data(self) -> None:
        self._Derived = self.DerivedLimits()
        super()._reload_persistent_data()

    # --- the desk frame (CLANCY DUAL, 2026-12-17: /run_route and /run_dual take both arms' waypoints in one frame)

    def DeskToModel(self, Display: dict[str, float]) -> dict[str, float]:
        """A display-frame point (the AI's desk frame: /point_to_object's, the primary arm's) in this arm's own model
        frame: through the primary arm's frame and this arm's mount, by its touch calibration while that holds, else by
        the CAD's mounts (SkillModelPoint). RouteRunner.DisplayToModel asks an arm that has this."""
        Point = SkillModelPoint(self, Display)
        if isinstance(Point, str):
            raise ValueError(Point)
        return Point

    def ModelToDesk(self, Model: dict[str, float]) -> dict[str, float]:
        """DeskToModel's inverse (MountCalibration.Apply undone: Left = Rz(yaw) (Right + shift) + offset)."""
        From, To = controller.MountSide(), self.MountSide()
        Shift = BottleDemo.MountShift(From, To)
        Point = np.array([float(Model[Axis]) for Axis in "xyz"], dtype=float)
        Fit = self.MountFit if From == "Right" and self.MountFitProblem() is None else None
        if Fit:
            Yaw = math.radians(Fit["yaw_deg"])
            Rotation = np.array([[math.cos(Yaw), -math.sin(Yaw), 0.0], [math.sin(Yaw), math.cos(Yaw), 0.0], [0.0, 0.0, 1.0]])
            Point = Rotation.T @ (Point - np.asarray(Fit["offset_cm"], dtype=float))
        Primary = Point - Shift
        Visual = controller.VisualPointFromModelPoint({Axis: float(Value) for Axis, Value in zip("xyz", Primary)})
        return {"x": -float(Visual["x"]), "y": float(Visual["y"]), "z": float(Visual["z"])}

    # --- what it takes, and what must hold first

    def MotionGate(self, Command: str) -> str | None:
        """Why Command may not move this arm yet, or None (the rest is MotionPreflight's, as on the primary). In order:
        its zero pose, its mount, then what its servos said at connect (the survey: models, Position Correction, angle
        limit registers). No disk access unless Command is go_home (its saved Home)."""
        Name = self.Label()
        if not self.ZeroPoseRecorded():
            return (f"The {Name} has no recorded zero pose yet, so its joint angles and collision checks mean nothing: Coast, "
                    "pose it as the CAD reference and record it (capture_cad_reference) first. No motion sent.")
        if not self.MountVerified:
            return (f"The {Name}'s mount is not confirmed: its collision checks (the basket, the body, the other arm) assume "
                    f"it stands on the cart's {self.MountSide()} mount, the mirror image of the right arm's. Check that, then "
                    "confirm it (confirm_mount). No motion sent.")
        if self.arm_connected:
            Offsets = self.ServoOffsets or {}
            Unread = [Joint for Joint in MOTOR_NAMES if Offsets.get(Joint) is None]
            if Unread:
                return (f"The {Name}'s Position Correction (servo register 31) could not be read on "
                        f"{', '.join(Joint.replace('_', ' ') for Joint in Unread)}: reconnect it. No motion sent.")
            Set = {Joint: Value for Joint, Value in Offsets.items() if Value}
            if Set:
                return (f"The {Name}'s servos have a nonzero Position Correction (register 31: "
                        + ", ".join(f"{Joint.replace('_', ' ')} {Value}" for Joint, Value in Set.items())
                        + "): the bridge streams moves in velocity mode, which ignores it, so every move would jump. Zero "
                        "them in its Arm setup first (zero_servo_offsets; the right arm's were zeroed on 2026-09-12, "
                        "servo_offset_zeroing_backup.json), then record the zero pose again. No motion sent.")
            Conflict = self.AngleLimitConflict()
            if Conflict:
                return Conflict
        if Command == "go_home" and not self.home_path.is_file():
            return f"The {Name} has no saved Home yet: pose it, press Set Home, then Home. No motion sent."
        return None

    def AngleLimitConflict(self, Windows: dict[str, tuple[int, int] | None] | None = None) -> str | None:
        """Why the servos' own angle limits (registers 9/11, read at connect; Windows: a kept survey's instead) and this
        arm's slider limits disagree, or None.
        A servo window that is cleared (0..4095, as the right arm's since 2026-09-11) limits nothing. Otherwise every step
        of the slider arc must lie inside it: a servo refuses a goal outside its window, and the bridge's own limits (the
        right arm's carried over, or this arm's own) would then not be the limits that hold. Refused, not guessed: either
        set this arm's limits inside the servo's window (set_servo_limits), or clear the servo's (Aaran's call)."""
        Windows = (self.ServoAngleLimits if Windows is None else Windows) or {}
        Problems = []
        for Joint, Servo in self.servos.items():
            Window = Windows.get(Joint)
            if Window is None:
                Problems.append(f"{Joint.replace('_', ' ')} not read")
                continue
            Low, High = Window
            if Low <= 0 and High >= RESOLUTION - 1:
                continue
            if Low >= High:
                Problems.append(f"{Joint.replace('_', ' ')} window {Low}..{High} is not a range")
                continue
            # The arc runs from range_min, Span steps up (or down when inverted); the window does not wrap, so the arc is
            # inside it exactly when it starts inside and ends inside without passing 0/4095.
            Start, Span = Servo.range_min % RESOLUTION, self._arc_span(Servo)
            End = Start - Span if Servo.arc_inverted else Start + Span
            if not (Low <= Start <= High and Low <= End <= High):
                Problems.append(f"{Joint.replace('_', ' ')} slider {Servo.range_min}..{Servo.range_max} leaves its servo's "
                                f"window {Low}..{High}")
        if not Problems:
            return None
        return (f"The {self.Label()}'s joint limits and its servos' own angle limits (registers 9/11) disagree: "
                + "; ".join(Problems) + ". Set its limits inside the servo windows, or clear the windows, first. No motion sent.")

    def MotionStartRefusal(self) -> str | None:
        """Every motion of this arm, whichever path starts it (a joint move, Home, a resumed route, Hold's corrections
        excepted: they keep it where it is), passes MotionPreflight, and so this gate too."""
        return self.MotionGate("move_servo") or super().MotionStartRefusal()

    def HomeGate(self) -> str | None:
        return self.MotionGate("go_home")

    # --- its one-time setup (Aaran, 2026-11-17: two arms are the page's default; the left joins the right's Connect)

    def KeepSurvey(self) -> None:
        """Keep what this connect found (Survey.json in its folder): the servos missing, else each one's Position
        Correction and angle limit window. Never under the motor lock; a write that fails is printed, and the survey is
        still kept in memory until the bridge restarts."""
        Windows = self.ServoAngleLimits or {}
        self.LastSurvey = {"At": time.strftime("%Y-%m-%dT%H:%M:%S"), "Missing": list(self.MissingServoIds),
                           "Offsets": {} if self.MissingServoIds else dict(self.ServoOffsets or {}),
                           "AngleLimits": {} if self.MissingServoIds else {
                               Joint: None if Window is None else list(Window) for Joint, Window in Windows.items()}}
        try:
            self.DataFolder.mkdir(parents=True, exist_ok=True)
            (self.DataFolder / "Survey.json").write_text(json.dumps(self.LastSurvey, indent=2) + "\n", encoding="utf-8")
        except OSError as Exc:
            print(f"[{self.ArmId}] could not keep its servo survey: {Exc}", file=sys.stderr)

    def SurveyProblem(self) -> tuple[str, str] | None:
        """Why its servos are not ready, (in a few words, in a sentence), or None: this connect's survey while it is
        connected and surveyed, else the last one kept (LastSurvey). Ready: every servo answered, every Position
        Correction read 0, every angle limit window inside its slider arc (AngleLimitConflict)."""
        if self.arm_connected and self.ServoOffsets is not None:
            Missing, Offsets, Windows = [], self.ServoOffsets, self.ServoAngleLimits or {}
        else:
            Survey = self.LastSurvey
            if not Survey:
                return ("servo survey",
                        "not surveyed yet: connect it once, from here, to read its servos (nothing moves)")
            Missing = [int(Id) for Id in Survey.get("Missing") or [] if isinstance(Id, int)]
            Offsets = Survey.get("Offsets") or {}
            Windows = {Joint: tuple(Window) if isinstance(Window, list) and len(Window) == 2 else None
                       for Joint, Window in (Survey.get("AngleLimits") or {}).items()}
        if Missing:
            Ids = _IdRuns(Missing)
            return (f"missing servo{'s' if len(Missing) > 1 else ''} {Ids}",
                    f"servo{'s' if len(Missing) > 1 else ''} {Ids} did not answer at its last connect: check the cable chain")
        Unread = [Joint for Joint in MOTOR_NAMES if not isinstance(Offsets.get(Joint), int)]
        if Unread:
            return ("servo offsets unread", "Position Correction (register 31) not read on "
                    + ", ".join(Joint.replace("_", " ") for Joint in Unread) + ": connect it again")
        Set = {Joint: Value for Joint, Value in Offsets.items() if Value}
        if Set:
            return ("servo offsets not 0", "Position Correction (register 31) not 0: "
                    + ", ".join(f"{Joint.replace('_', ' ')} {Value}" for Joint, Value in Set.items()) + ". Zero them first")
        if self.AngleLimitConflict(Windows):
            return ("servo angle limits", "its servos' angle limits (registers 9/11) leave its joint limits: set its limits "
                    "inside them, or clear them")
        return None

    def SurveyChecks(self) -> dict[str, dict[str, Any]]:
        """Each servo check on its own, for the page's Arm setup ({"ok": True, False or None (not known yet), "text"}):
        "servos" (all six answered), "offsets" (register 31 all 0) and "angle_limits" (registers 9/11 clear of its slider
        arcs). From this connect's survey while connected, else the last one kept (as SurveyProblem). No disk access."""
        if self.arm_connected and self.ServoOffsets is not None:
            Missing, Offsets, Windows, At = [], self.ServoOffsets, self.ServoAngleLimits or {}, self.OffsetsReadAt
        else:
            Survey = self.LastSurvey
            if not Survey:
                Later = {"ok": None, "text": "read at its first connect (from its setup; nothing moves)"}
                return {"servos": {"ok": None, "text": "not surveyed yet: connect it once, from its setup (nothing moves)"},
                        "offsets": dict(Later), "angle_limits": dict(Later)}
            Missing = [int(Id) for Id in Survey.get("Missing") or [] if isinstance(Id, int)]
            Offsets = Survey.get("Offsets") or {}
            Windows = {Joint: tuple(Window) if isinstance(Window, list) and len(Window) == 2 else None
                       for Joint, Window in (Survey.get("AngleLimits") or {}).items()}
            At = Survey.get("At")
        if Missing:
            Ids, Later = _IdRuns(Missing), {"ok": None, "text": "read once every servo answers"}
            return {"servos": {"ok": False, "text": f"servo{'s' if len(Missing) > 1 else ''} {Ids} did not answer at its last "
                               "connect: check the cable chain"}, "offsets": dict(Later), "angle_limits": dict(Later)}
        Unread = [Joint for Joint in MOTOR_NAMES if not isinstance(Offsets.get(Joint), int)]
        Set = {Joint: Value for Joint, Value in Offsets.items() if isinstance(Value, int) and Value}
        Conflict = self.AngleLimitConflict(Windows)
        return {"servos": {"ok": True, "text": f"all six answered{f' ({At})' if At else ''}"},
                "offsets": {"ok": False, "text": "not read on " + ", ".join(Joint.replace("_", " ") for Joint in Unread)
                            + ": connect it again"} if Unread
                else {"ok": False, "text": "not 0: " + ", ".join(f"{Joint.replace('_', ' ')} {Value}" for Joint, Value in Set.items())}
                if Set else {"ok": True, "text": "all 0"},
                "angle_limits": {"ok": False, "text": "its servos' angle limits (registers 9/11) leave its joint limits: set its "
                                 "limits inside them, or clear them"} if Conflict
                else {"ok": True, "text": "angle limits clear of its joint limits"}}

    def SetupNeeds(self) -> list[str]:
        """What its one-time setup still needs, in a few words each, in the order it is done (none: ready, and the page's
        Connect may take it along with the primary arm): its servos surveyed clean, its zero pose, its mount. Home is no
        part of it (Home needs it; connecting does not). No disk access."""
        Servos = self.SurveyProblem()
        return ([Servos[0]] if Servos else []) + ([] if self.ZeroPoseRecorded() else ["zero pose"]) + (
            [] if self.MountVerified else ["mount"])

    def ConfirmMount(self, Confirmed: bool) -> tuple[bool, str]:
        """Aaran checked that this arm stands on its CAD mount (Arms.json "Mount"): kept in its folder as Mount.json."""
        if not Confirmed:
            return False, (f"Confirm only after checking that the {self.Label()} stands on the cart's {self.MountSide()} "
                           "mount, the mirror image of the right arm's. Nothing saved.")
        Record = {"Mount": self.MountSide(), "Verified": True, "At": time.strftime("%Y-%m-%dT%H:%M:%S"), "Method": "operator check"}
        self.DataFolder.mkdir(parents=True, exist_ok=True)
        (self.DataFolder / "Mount.json").write_text(json.dumps(Record, indent=2) + "\n", encoding="utf-8")
        self.MountVerified = True
        return True, f"{self.Label().capitalize()} mount confirmed: {self.MountSide()}"

    # --- where it really stands: the touch calibration (the bottle demo's, MountCalibration.py)

    def MountFingerprint(self) -> dict[str, Any]:
        """What a touch calibration was measured with: both arms' zero poses (their CadAlignment ReferenceRaw), the tool
        point and this arm's mount. A fit measured with any other is stale (MountFitProblem). Off the lock: it may read
        the primary arm's CadAlignment.json again when that changed (PrimaryAlignmentFile)."""
        Primary = PrimaryAlignmentFile.Refresh().get("ReferenceRaw") or {}
        return {"Mount": self.MountSide(), "LeftReference": dict(self.arm_geometry.get("CadAlignment", {}).get("ReferenceRaw") or {}),
                "RightReference": dict(Primary), "ToolCm": [round(float(Value), 3) for Value in Cad.ToolOrigin[:3, 3]]}

    def MountFitProblem(self, Fingerprint: dict[str, Any] | None = None) -> str | None:
        """Why the saved touch calibration cannot place this arm for the bottle demo, or None: none saved, not usable
        (MountCalibration.Problem), or measured with another zero pose, tool point or mount than today's."""
        Fit = self.MountFit
        Name = self.Label()
        if not Fit:
            return (f"The {Name}'s mount is not touch-calibrated: touch its tip to the right arm's tip in 3 or more places "
                    "(its Arm setup, Mount: the wrench on its card in the top bar), then save the fit")
        if not Fit.get("ok"):
            return f"The {Name}'s saved touch calibration is not usable ({Fit.get('problem')}): touch again and save"
        Now = Fingerprint if Fingerprint is not None else self.MountFingerprint()
        Then = Fit.get("Fingerprint") or {}
        for Key, Why in (("Mount", "its mount changed"), ("LeftReference", f"the {Name}'s zero pose was recorded again"),
                         ("RightReference", "the right arm's zero pose was recorded again"),
                         ("ToolCm", "the gripper's tool point changed")):
            if Then.get(Key) != Now.get(Key):
                return f"The {Name}'s touch calibration is stale ({Why} since it was saved): touch again and save"
        return None

    def TouchTips(self) -> tuple[list[float], list[float]] | str:
        """Both arms' tool points now, each in its own model frame (([right xyz], [left xyz])), or why they cannot be read:
        the right arm connected beside this one, both with fresh feedback, recorded zero poses, standing still. Reads
        encoders only (each arm under its own lock, one after the other)."""
        Name = self.Label()
        Right = next((Peer for Peer in self.PeerArms() if Peer.MountSide() == "Right"), None)
        if not self.arm_connected:
            return f"Connect the {Name} first (its own Connect in its setup): nothing recorded"
        if Right is None:
            return "Connect the right arm too: a touch is both tips at one point. Nothing recorded"
        Tips = []
        for Arm in (Right, self):
            with Arm.lock:
                if not Arm.ZeroPoseRecorded():
                    return f"The {Arm.Label()} has no recorded zero pose: its tip is unknown. Nothing recorded"
                if Arm.SerialLinkLost() or not all(Servo.FeedbackOk for Servo in Arm.servos.values()):
                    return f"The {Arm.Label()}'s joint feedback is not fresh. Nothing recorded"
                if Arm.MotionInProgress() or Arm.RouteResumePending() or Arm.HandGuide is not None:
                    return f"The {Arm.Label()} is moving: record a touch with both arms still. Nothing recorded"
                Tip = forward_tip_position(Arm.arm_geometry, Arm._current_ik_angles())
                Tips.append([round(float(Tip[Axis]), 3) for Axis in ("x", "y", "z")])
        return Tips[0], Tips[1]

    def MountTouchStatus(self) -> dict[str, Any]:
        """The touches so far and their fit (MountCalibration.Fit, from 3 on), for the state and the replies."""
        Touches = list(self.MountTouches)
        Fit = MountCalibration.Fit(Touches, BottleDemo.MountShift("Right", self.MountSide())) if len(Touches) >= 1 else None
        return {"count": len(Touches), "fit": Fit}

    def MountTouch(self, Action: str) -> tuple[bool, str]:
        """The touch calibration's steps (MountCalibration.py): "record" both tips touching now (TouchTips), "undo" the
        last, "clear" them all, "save" their fit when it is usable (MountFit.json in its folder, with MountFingerprint).
        The touches are kept (MountTouches.json) until cleared, across a restart. Nothing moves: the arms are posed by
        hand (Coast) or jogged before each record."""
        Name = self.Label()
        if Action == "record":
            Tips = self.TouchTips()
            if isinstance(Tips, str):
                return False, Tips
            self.MountTouches.append({"right": Tips[0], "left": Tips[1], "at": time.strftime("%Y-%m-%dT%H:%M:%S")})
        elif Action == "undo":
            if not self.MountTouches:
                return False, "No touch to undo"
            self.MountTouches.pop()
        elif Action == "clear":
            self.MountTouches = []
        elif Action == "save":
            Status = self.MountTouchStatus()
            Fit = Status["fit"]
            if not Fit or not Fit.get("ok"):
                return False, f"Not saved: {(Fit or {}).get('problem') or 'no touches yet'}"
            Record = {**Fit, "At": time.strftime("%Y-%m-%dT%H:%M:%S"), "Touches": list(self.MountTouches),
                      "Fingerprint": self.MountFingerprint()}
            self.DataFolder.mkdir(parents=True, exist_ok=True)
            (self.DataFolder / "MountFit.json").write_text(json.dumps(Record, indent=2) + "\n", encoding="utf-8")
            self.MountFit = Record
            return True, (f"{Name.capitalize()} touch calibration saved: {Fit['count']} touches, {Fit['rms_cm']:.2f} cm rms, "
                          f"{float(np.linalg.norm(Fit['offset_cm'])):.1f} cm and {Fit['yaw_deg']:.1f} deg from the CAD mount")
        else:
            return False, f"Unknown touch calibration step {Action!r} (record, undo, clear or save): nothing done"
        try:
            self.DataFolder.mkdir(parents=True, exist_ok=True)
            (self.DataFolder / "MountTouches.json").write_text(json.dumps({"Touches": self.MountTouches}, indent=2) + "\n",
                                                               encoding="utf-8")
        except OSError as Exc:
            print(f"[mount touch] could not keep the touches: {Exc}", flush=True)
        Status = self.MountTouchStatus()
        Fit = Status["fit"]
        Text = f"{Status['count']} touch{'es' if Status['count'] != 1 else ''}"
        if Fit and Fit.get("rms_cm") is not None and Fit.get("problem") is None:
            Text += f": they fit to {Fit['rms_cm']:.2f} cm rms; save when spread over the work area"
        elif Fit:
            Text += f": {Fit['problem']}"
        return True, Text

    def ConnectRefusal(self, Message: dict[str, Any], Access: str = "local") -> str | None:
        """Why a connect must not run, or None. Its setup's own Connect ("explicit"), always (that is how it is set up);
        joining the primary arm's connect ("with_primary": the page's Connect, explicit, or its automatic connect, not),
        only once its setup is done (SetupNeeds) and the primary arm is connected, and an automatic one as the primary's
        own is (this PC only, not after a Disconnect, its own adapter: BridgeController.ConnectRefusal). Nothing else."""
        Name = self.Label()
        Joining = Message.get("with_primary") is True
        if Message.get("explicit") is not True and not Joining:
            return f"The {Name} connects only when its Connect button is pressed: it never connects by itself."
        if Joining:
            Needs = self.SetupNeeds()
            if Needs:
                return (f"The {Name} is not set up yet ({', '.join(Needs)}): it connects with the other arm only once it "
                        "is. Until then connect it from its setup (Settings, Calibration). Nothing connected.")
            if not any(Peer.arm_connected for Peer in self.PeerArms()):
                return f"The {Name} joins the other arm's connect: connect that arm first. Nothing connected."
        Guiding = next((Peer for Peer in self.PeerArms() if Peer.HandGuide is not None), None)
        if Guiding is not None:
            return (f"The {Guiding.Label()} is being hand-guided: connect the {Name} (which energises it where it stands) "
                    "once that ends.")
        Port = str(Message.get("port", "") or "").strip()
        Identity = self.PortIdentity(Port)
        if Identity["arm"] is None:
            Serial = ArmPorts.ArmSerial(self.ArmId)
            return (f"{Port or 'That port'} is not the {Name}'s adapter (USB serial {Serial or 'unset in Arms.json'}): the "
                    f"{Name} connects only on its own.")
        return super().ConnectRefusal(Message, Access)

    def connect(self, port: str) -> tuple[bool, str]:
        Ok, Text = super().connect(port)
        # The servo IDs its last connect found missing (FeetechMotorsBus._verify_motors: "Missing: shoulder_pan (id 1),
        # ..."): the page names them on the arm and in the 3D view.
        self.MissingServoIds = sorted({int(Id) for Id in re.findall(r"\(id (\d+)\)", Text.split("Wrong model:")[0])}
                                      ) if not Ok and "Missing:" in Text else []
        if self.MissingServoIds:
            self.KeepSurvey()  # its setup then says which (SetupNeeds), until a connect finds them all
        if not Ok or not self.arm_connected:
            return Ok, Text
        Result = self.SurveyServos()
        self.KeepSurvey()
        return Result

    def SurveyServos(self) -> tuple[bool, str]:
        """Read every servo's Position Correction and angle limit window, just connected (the survey; its moves wait on
        it: MotionGate). Nothing is written."""
        with self.lock:
            Offsets: dict[str, int | None] = {}
            Windows: dict[str, tuple[int, int] | None] = {}
            for Name in MOTOR_NAMES:
                try:
                    Offsets[Name] = int(self.bus.read("Position_Offset", Name, normalize=False, num_retry=1))
                except Exception:
                    Offsets[Name] = None
                try:
                    Windows[Name] = (int(self.bus.read("Min_Position_Limit", Name, normalize=False, num_retry=1)),
                                     int(self.bus.read("Max_Position_Limit", Name, normalize=False, num_retry=1)))
                except Exception:
                    Windows[Name] = None
            self.ServoOffsets, self.ServoAngleLimits = Offsets, Windows
            self.OffsetsReadAt = time.strftime("%Y-%m-%dT%H:%M:%S")
            Gate = self.MotionGate("move_servo")
            if Gate:
                self.status = f"{self.status}. Moves wait: {Gate}"
            return True, self.status

    def disconnect(self, disable_torque: bool = True) -> tuple[bool, str]:
        self.ServoOffsets = self.ServoAngleLimits = None
        return super().disconnect(disable_torque)

    def emergency_stop(self, Reason: str = "Emergency shutoff") -> tuple[bool, str]:
        Result = super().emergency_stop(Reason)
        if not self.arm_connected:
            self.ServoOffsets = self.ServoAngleLimits = None
        return Result

    def CaptureCadReference(self, Confirmed: bool) -> dict[str, Any]:
        self.DataFolder.mkdir(parents=True, exist_ok=True)
        Result = super().CaptureCadReference(Confirmed)
        if Result.get("ok"):
            with self.lock:
                self._reload_persistent_data()  # its derived limits follow the new zero pose
                self.status = (f"{self.Label().capitalize()} zero pose recorded; its joint limits follow it until "
                               "it has its own")
        return Result

    def handle_command(self, message: dict[str, Any], Access: str = "local", Connection: str | None = None) -> tuple[bool, str]:
        Command, Name = str(message.get("type", "")), self.Label()
        if message.get("arm") not in (None, self.ArmId):
            return False, f"That command is for the {message.get('arm')} arm, not the {Name}: nothing sent"
        if Command not in self.Commands:
            return False, (f"{Command.replace('_', ' ') or 'That command'} is not available on the {Name}: it takes joint "
                           "moves, Home, Hold, Coast and Stop. Nothing sent.")
        if Command == "connect" and not str(message.get("port", "") or "").strip():
            Port = ArmPorts.PortForArm(self.ArmId)
            if Port is None:
                return False, (f"The {Name}'s adapter (USB serial {ArmPorts.ArmSerial(self.ArmId) or 'unset in Arms.json'}) "
                               "is not plugged in")
            message = {**message, "port": Port}
        if Command == "move_servo" and (message.get("scene_id") or message.get("scene_required") or message.get("scene_carry")):
            return False, f"Measured scenes are the primary arm's: the {Name} moves its joints only. No motion sent."
        if Command == "send_ik":
            # A tip move to a target in its own frame, and nothing else: measured scenes, calibration plans, contact
            # advances and a gripper opening on the way are the primary arm's (ArmIkVersion).
            Extra = [Key for Key in ("scene_id", "scene_required", "scene_carry", "plan_id", "until_contact", "gripper_raw")
                     if message.get(Key) not in (None, False)]
            if Extra:
                return False, (f"The {Name} takes a plain tip move to a target ({', '.join(Extra)} are the right arm's). "
                               "No motion sent.")
            if not isinstance(message.get("target"), dict):
                return False, f"A move of the {Name} needs a target with x, y, z and wrist_pitch. No motion sent."
        if Command in self.MotionCommands:
            Gate = self.MotionGate(Command)
            if Gate:
                return False, Gate
        if Command in ("set_home", "set_servo_limits", "capture_cad_reference"):
            self.DataFolder.mkdir(parents=True, exist_ok=True)
        if Command == "capture_cad_reference":
            Result = self.CaptureCadReference(message.get("confirmed") is True)
            return bool(Result.get("ok")), str(Result.get("error") or self.status)
        if Command == "confirm_mount":
            return self.ConfirmMount(message.get("confirmed") is True)
        if Command == "mount_touch":
            return self.MountTouch(str(message.get("action", "")))
        Result = super().handle_command(message, Access, Connection)
        if Command == "set_home":
            self.HomeSaved = self.home_path.is_file()
        return Result

    def ArmState(self) -> dict[str, Any]:
        """What the page shows of this arm (the state's "arms"): connection, torque, status, faults and trips, each joint's
        reading and limits, and what its moves wait for. No disk access under the lock."""
        Gate = self.MotionGate("move_servo")
        HomeSaved = self.HomeSaved
        Own = self.OwnLimitNames()
        # Its one-time setup (SetupNeeds): what the page's Connect waits on before it takes this arm along.
        Servos, Needs = self.SurveyProblem(), self.SetupNeeds()
        Setup = {"ready": not Needs, "needs": Needs, "servos": None if Servos is None else Servos[1],
                 "surveyed_at": (self.LastSurvey or {}).get("At"), "checks": self.SurveyChecks()}
        # Its offsets the same way as the primary arm's (ArmSetupState): why Hold is refused, whether its zero pose is stale.
        Offsets = self.ArmSetupState()
        # The touch calibration (MountTouch): the touches so far and their fit, and the saved fit and whether it holds.
        Saved = self.MountFit
        Touch = {**self.MountTouchStatus(), "problem": self.MountFitProblem(),
                 "saved": None if not Saved else {Key: Saved.get(Key) for Key in ("ok", "yaw_deg", "offset_cm", "rms_cm",
                                                                                  "max_cm", "count", "At")}}
        with self.lock:
            Recorded = self.ZeroPoseRecorded()
            Resuming = self.RouteResumePending()
            Trip = self.ProtectionTrip
            # Its pose for the page's 3D view, in the CAD model's own joint angles (URDF degrees, through its own zero
            # pose): only while it is connected with a recorded zero pose and fresh feedback on every joint. Otherwise
            # where it stands is unknown, and the view draws it at rest, marked not live.
            Fresh = self.arm_connected and not self.SerialLinkLost() and all(Servo.FeedbackOk for Servo in self.servos.values())
            Alignment = self.arm_geometry.get("CadAlignment", {})
            UrdfDegrees = ({Name_: round(Alignment["UrdfAtReferenceDegrees"][Name_] + Alignment["Direction"][Name_]
                                         * self._ik_angle_from_raw(Servo, Servo.present_raw), 2)
                            for Name_, Servo in self.servos.items()} if Recorded and Fresh else None)
            return {
                "urdf_deg": UrdfDegrees, "missing_servos": list(self.MissingServoIds),
                "arm": self.ArmId, "label": self.Label(), "connected": self.arm_connected, "port": self.port,
                "torque": self.torque_enabled, "status": self.status, "motion_fault": self.MotionFault,
                "moving": self.MotionInProgress() or Resuming is not None,
                "motion_route": ({"stage": self.MotionRoute["Index"] + 1, "stages": len(self.MotionRoute["Path"])}
                                 if self.MotionRoute is not None else None),
                "motion_epoch": self.MotionEpoch - self.RouteResumeHidden,
                "protection": {"trip": None if Trip is None else {Key: Trip.get(Key) for Key in ("reason", "coast_confirmed", "at_s")},
                               "acknowledge": [{Key: Value for Key, Value in Each.items() if Key != "details"}
                                               for Each in self.TripsToAcknowledge.values()],
                               "telemetry": self.ProtectionTelemetry},
                "serial_link": "down" if self.SerialLinkLost() else "up",
                "servos": {Name_: {"present_raw": Servo.present_raw, "target_raw": Servo.target_raw,
                                   "range_min": Servo.range_min, "range_max": Servo.range_max,
                                   "arc_inverted": Servo.arc_inverted, "feedback_ok": Servo.FeedbackOk,
                                   "moving": Servo.command_raw is not None or Servo.homing,
                                   "angle_deg": round(self._ik_angle_from_raw(Servo, Servo.present_raw), 1) if Recorded else None,
                                   "limits": "own" if Name_ in Own else "derived"}
                           for Name_, Servo in self.servos.items()},
                "setup": Setup, "disconnected_on_purpose": self.DisconnectIntent is not None,
                "zero_pose": Recorded, "home_saved": HomeSaved, "servo_offsets": self.ServoOffsets,
                "offsets_read_at": Offsets["offsets_read_at"], "hold_block": Offsets["hold_block"],
                "zero_pose_stale": Offsets["zero_pose_stale"],
                "servo_angle_limits": None if self.ServoAngleLimits is None else {
                    Joint: None if Window is None else list(Window) for Joint, Window in self.ServoAngleLimits.items()},
                "mount": self.MountSide(), "mount_verified": self.MountVerified, "mount_touch": Touch,
                "motion_speed_percent": self.MotionSpeedPercent,
                # Why its moves wait, or None (the rest is checked when one is sent: Hold, faults, the other arm).
                "motion_gate": Gate,
                # Its Cartesian target (ArmIkVersion), in its own model frame: the staged target and elbow, its tip and
                # wrist pitch now (only while live with a recorded zero pose, as urdf_deg), and its IK joint limits.
                "ik": self.IkState(Recorded and Fresh),
            }

    def IkState(self, Live: bool) -> dict[str, Any]:
        """ArmState's "ik", called with the lock: geometry only, no servo is read."""
        Tip = Pitch = None
        if Live:
            Angles = {Name: self._ik_angle_from_raw(Servo, Servo.present_raw) for Name, Servo in self.servos.items()}
            Tip = {Axis: round(float(Value), 3) for Axis, Value in forward_tip_position(self.arm_geometry, Angles).items()}
            Pitch = round(float(wrist_tip_pitch_degrees(self.arm_geometry, Angles)), 2)
        return {"target_cm": {Axis: round(float(Value), 3) for Axis, Value in self.target_cm.items()},
                "wrist_pitch": round(float(self.target_wrist_pitch_deg), 2), "elbow_mode": self.elbow_mode,
                "tip_cm": Tip, "tip_pitch": Pitch,
                "joint_limits": {Name: [Low, High] for Name, (Low, High) in self._ik_joint_limits().items()}}

    def preview_ik(self, data: dict[str, Any]) -> dict[str, Any]:
        """The primary's preview, refused until its zero pose is recorded (its angles mean nothing before), with the
        solved pose in the CAD model's joint angles too ("urdf_deg", through its own zero pose) for the page's 3D view."""
        if not self.ZeroPoseRecorded():
            return {"ok": False, "status": f"The {self.Label()} has no recorded zero pose yet: its targets mean nothing "
                                           "until it has one (its Arm setup)."}
        Result = super().preview_ik(data)
        Alignment = self.arm_geometry.get("CadAlignment", {})
        if Result.get("ok") and isinstance(Result.get("angles"), dict):
            Result["urdf_deg"] = {Name: round(Alignment["UrdfAtReferenceDegrees"][Name] + Alignment["Direction"][Name]
                                              * float(Result["angles"][Name]), 2)
                                  for Name in MOTOR_NAMES if Name in Result["angles"]}
        Result["arm"] = self.ArmId
        return Result


controller = BridgeController()
# The other arms in Arms.json, each with its own controller and control loop (SecondArmController); the primary arm is
# `controller`, as it always was. Tests that patch `controller` see it in ArmControllers too.
SecondArms: dict[str, SecondArmController] = {
    Id: SecondArmController(Id, Entry) for Id, Entry in ArmPorts.LoadArms()["Arms"].items() if Id != controller.ArmId}


def ArmControllers() -> dict[str, BridgeController]:
    """Every arm's controller, the primary's first."""
    return {controller.ArmId: controller, **SecondArms}


def OtherArms(Arm: BridgeController) -> list[BridgeController]:
    return [Each for Each in ArmControllers().values() if Each is not Arm]


for _Arm in (controller, *SecondArms.values()):
    _Arm.PeerSource = (lambda Arm=_Arm: OtherArms(Arm))
if SecondArms:
    # The other arm's CAD (ArmSurface.npz, about 0.1 s) loaded now, off the control loop: its first hold check beside the
    # other arm (HoldReturnClear, in a control frame) would otherwise load it there.
    threading.Thread(target=ArmSurface.Parts, name="so101-arm-surface", daemon=True).start()


def RouteArm(Message: dict[str, Any]) -> BridgeController | None:
    """The controller a command is for: its "arm" (an Arms.json id), the primary arm when it names none; None for an
    arm the bridge does not have."""
    Arm = Message.get("arm") if isinstance(Message, dict) else None
    if Arm is None or Arm == controller.ArmId:
        return controller
    return SecondArms.get(str(Arm))


def ArmTag(Message: dict[str, Any]) -> dict[str, Any]:
    """{"arm": id} for a status reply to another arm's command (the page shows it on that arm's panel), else nothing."""
    Arm = Message.get("arm") if isinstance(Message, dict) else None
    return {} if Arm is None or Arm == controller.ArmId else {"arm": str(Arm)}


def SetPeerCoast(Enabled: Any) -> tuple[bool, str]:
    """The setting: coast the other arm for a close pass (PeerCoast.py), on or off; kept in PeerCoast.json. Turning it off
    ends no coast under way (each holds again when its move ends)."""
    if not isinstance(Enabled, bool):
        return False, "set_peer_coast needs enabled: true or false"
    PeerCoastSetting["Enabled"] = Enabled
    try:
        PeerCoastPath.write_text(json.dumps({"Enabled": Enabled}, indent=2) + "\n", encoding="utf-8")
    except OSError as Exc:
        return True, f"Coasting the other arm for a close pass is {'on' if Enabled else 'off'} (not saved: {Exc})"
    return True, f"Coasting the other arm for a close pass is {'on' if Enabled else 'off'}"


def PeerCoastState() -> dict[str, Any]:
    """The state's peer_coast: the setting, the CAD-exact check of the other arm, and each arm coasting for another's
    close pass (for which arm, how long)."""
    Coasting = {}
    for Arm in (controller, *SecondArms.values()):  # (a test double of the controller has neither ArmId nor PeerCoast)
        Coast = getattr(Arm, "PeerCoast", None)
        if Coast is not None:
            Coasting[Arm.ArmId] = {"for": Coast["By"].ArmId, "seconds": round(time.monotonic() - Coast["Since"], 1)}
    return {"enabled": bool(PeerCoastSetting["Enabled"]), "peer_check": ArmSurface.PeerCheckVersion, "coasting": Coasting}


def ArmsState() -> dict[str, Any]:
    """The state's "arms": every other arm's ArmState (the primary's is the state itself)."""
    return {Id: Arm.ArmState() for Id, Arm in SecondArms.items()}


def StateMessage() -> dict[str, Any]:
    """The state every page gets: the primary arm's, as always, plus "arms" (TwoArmVersion)."""
    State = controller.state_snapshot()
    # Each arm's setup the same way (ArmSetupVersion): the primary arm's offsets here, every other arm's in "arms".
    Setup = getattr(controller, "ArmSetupState", None)
    if callable(Setup):
        State["arm_setup"] = Setup()
        State["arm_setup_version"] = ArmSetupVersion
    if SecondArms:
        State["arms"] = ArmsState()
        State["two_arm_version"] = TwoArmVersion
        State["arm_ik_version"] = ArmIkVersion
        # Both arms at once, or one at a time (Arms.json "Motion"); a test double of the controller has no setting.
        Mode = getattr(controller, "TwoArmMotion", None)
        State["two_arm_motion"] = Mode() if callable(Mode) else "one-at-a-time"
        State["peer_coast"] = PeerCoastState()
        State["bottle_demo"] = DemoRunner.State()
    # The wave (WaveDemo.py): with one arm too (the right waves alone when the left is not ready).
    State["wave_demo"] = WaveRunner.State()
    # The Qwen + Skills framework (SkillRunner.py): where a skill run is, and whether skills may move the arm.
    State["skills"] = SkillRun.State()
    # What the skill policy was last sent (its words; the frame itself is GET /skills/view.jpg), or None.
    State["skills"]["view"] = SkillTargetView.LatestInfo()
    return State


def EmergencyStopAll() -> tuple[bool, str]:
    """The emergency stop: every arm coasts and disconnects, the primary first. Ok only when every arm's torque-off is
    confirmed (or it was not connected)."""
    DemoRunner.Cancel("the emergency stop")
    WaveRunner.Cancel("the emergency stop")
    SkillRun.Cancel("the emergency stop")
    Ok, Text = controller.emergency_stop()
    Texts = [Text]
    for Arm in SecondArms.values():
        if not Arm.arm_connected and Arm.ProtectionTrip is None:
            continue
        ArmOk, ArmText = Arm.emergency_stop()
        Ok = Ok and ArmOk
        Texts.append(f"{Arm.Label().capitalize()}: {ArmText}")
    return Ok, ". ".join(Texts)

# Stop, Hold, Coast, disconnect and emergency stop take the arm out of motion. They run at once, ahead of any queued
# command on any connection, and every command queued before them is dropped unrun: "Stop and hold" waited behind a
# route that was still planning, and the route started, then stopped (2026-10-07 audit M2). A queued Home or move
# must not start after the user pressed Coast or Stop.
_PreemptLock = threading.Lock()
_PreemptGeneration = 0


def Preempts(Message: dict[str, Any]) -> bool:
    """Whether a command takes the arm out of motion and so runs ahead of the queue. toggle_torque only with an
    explicit enable (the new page sends which button it showed): a bare toggle keeps its place in the queue, where
    it cannot overtake the command whose result it was meant to follow."""
    Command = Message.get("type")
    return Command in ("stop_motion", "disconnect", "emergency_stop") or (
        Command == "toggle_torque" and isinstance(Message.get("enable"), bool)) or (
        Command in ("hand_guide", "hand_guide_calibrate") and Message.get("enable") is False) or (
        Command in ("bottle_demo", "skill", "wave_demo") and Message.get("action") == "stop")


def BumpPreemptGeneration() -> int:
    """A preempting command arrived: every command queued before now is stale."""
    global _PreemptGeneration
    with _PreemptLock:
        _PreemptGeneration += 1
        return _PreemptGeneration


def PreemptGeneration() -> int:
    with _PreemptLock:
        return _PreemptGeneration


# The preempt generation a queued WebSocket command was sent under, for the thread that runs it (RunQueuedCommand):
# a motion checks it once more under the motor lock before its route starts, so a Stop that lands between the queue's
# own check and the motion's start still cancels it (the motion epoch alone would not: the Stop could move it first).
_CommandContext = threading.local()


def SceneHasObstacles(Snapshot) -> bool:
    """Whether a planning snapshot has a measured scene with obstacles bound (send_ik plans again without them)."""
    Scene = getattr(Snapshot, "ActiveScene", None)
    return bool(Scene and Scene.get("obstacles"))


def QueuedCommandStale() -> bool:
    """Whether the command this thread runs (from the /ws queue or POST /motion) arrived before a preempting command
    (never true outside one: the bridge's own callers)."""
    Generation = getattr(_CommandContext, "Generation", None)
    return Generation is not None and Generation != PreemptGeneration()


def RunArmCommand(Message: dict[str, Any], Access: str = "local") -> tuple[bool, str]:
    """Message on the arm it names (RouteArm), refused for an arm the bridge does not have. The bottle demo's commands
    go to its runner, and while it runs other commands wait for it (DemoRefusal); a preempting one ends it."""
    if Message.get("type") == "wave_demo":
        return WaveRunner.Command(Message)
    if Message.get("type") == "bottle_demo":
        if Message.get("action") != "stop" and WaveRunner.Busy():
            return False, "The wave is running: the bottle demo waits for it. Press Stop to end the wave first. Nothing sent"
        return DemoRunner.Command(Message)
    if Message.get("type") == "skill":
        return SkillCommand(Message, Access)
    if Preempts(Message):
        DemoRunner.Cancel(str(Message.get("type")).replace("_", " "))
        WaveRunner.Cancel(str(Message.get("type")).replace("_", " "))
        SkillRun.Cancel(str(Message.get("type")).replace("_", " "))
    Refusal = DemoRefusal(Message) or WaveRefusal(Message) or SkillRefusal(Message)
    if Refusal:
        return False, Refusal
    Arm = RouteArm(Message)
    if Arm is None:
        return False, f"No arm {Message.get('arm')!r} on this bridge (back end/Arms.json): nothing sent"
    Result = Arm.handle_command(Message, Access)
    # Stop and hold that names no arm (the page's own Stop, a program's) stops every arm: a Stop must not leave the other
    # arm moving. A Stop for one arm ("arm") stops that one.
    if Message.get("type") == "stop_motion" and Message.get("arm") is None:
        for Other in SecondArms.values():
            if Other.arm_connected and (Other.MotionInProgress() or Other.RouteResumePending() or Other.MotionsStarting):
                Ok, Text = Other.handle_command({**Message, "arm": Other.ArmId}, Access)
                Result = (Result[0] and Ok, f"{Result[1]}. {Other.Label().capitalize()}: {Text}")
    return Result


# THE BOTTLE DEMO (BottleDemoRun.py; Aaran 2026-11-17: "open the water bottle", the whole bounded sequence from one press,
# every step still checked, Stop and the emergency stop always work). While it runs, only these commands run beside it;
# any other is refused (a move sent then would race the demo's own). Stop, Hold, Coast, disconnect and the emergency stop
# end it (they bump the preempt generation, which its thread watches, and cancel it here).
DemoAllowedCommands = ("stop_motion", "emergency_stop", "disconnect", "toggle_torque", "clear_fault", "set_motion_speed",
                       "bottle_demo")


def DemoArms() -> tuple[BridgeController, BridgeController] | str:
    """(right, left): the arms on the cart's right and left mounts, or why the demo has not got both."""
    Sides = {Arm.MountSide(): Arm for Arm in ArmControllers().values()}
    if "Right" not in Sides or "Left" not in Sides:
        return "the bottle demo needs an arm on each mount (back end/Arms.json)"
    return Sides["Right"], Sides["Left"]


def DemoFit() -> dict[str, Any] | None:
    """The left mount's saved touch calibration while it is current (MountFitProblem), else None."""
    Arms = DemoArms()
    if isinstance(Arms, str):
        return None
    Left = Arms[1]
    Problem = getattr(Left, "MountFitProblem", None)
    return getattr(Left, "MountFit", None) if callable(Problem) and Problem() is None else None


def DemoNeeds() -> list[str]:
    """Why the bottle demo may not move now, in a few words each ([]: it may): both arms connected, holding, fault-free,
    zero poses recorded, neither guided nor calibrating, the left's setup done and its mount touch-calibrated."""
    Arms = DemoArms()
    if isinstance(Arms, str):
        return [Arms]
    Right, Left = Arms
    Needs = []
    for Arm in (Right, Left):
        Name = Arm.Label()
        if not Arm.arm_connected:
            Needs.append(f"connect the {Name}")
            continue
        if not Arm.torque_enabled:
            Needs.append(f"hold the {Name} (torque on)")
        if Arm.MotionFault or Arm.ProtectionTrip or Arm.TripsToAcknowledge:
            Needs.append(f"clear the {Name}'s fault")
        if not Arm.ZeroPoseRecorded():
            Needs.append(f"record the {Name}'s zero pose")
        if Arm.HandGuide is not None or Arm.CalibrationActive:
            Needs.append(f"end the {Name}'s hand guiding or calibration")
    Setup = Left.SetupNeeds() if callable(getattr(Left, "SetupNeeds", None)) else []
    if Setup:
        Needs.append(f"finish the {Left.Label()}'s setup ({', '.join(Setup)})")
    Problem = Left.MountFitProblem() if callable(getattr(Left, "MountFitProblem", None)) else "no touch calibration"
    if Problem:
        Needs.append(f"touch-calibrate the {Left.Label()}'s mount ({Problem})")
    return Needs


def DemoFingerprint() -> str | None:
    """What the demo's plan depends on: the fit, both arms' zero poses, Homes (the left waits at the right's, mirrored)
    and slider limits (planned again when it changes)."""
    Arms = DemoArms()
    if isinstance(Arms, str):
        return None
    Fit = DemoFit()
    return json.dumps({"fit": None if Fit is None else [Fit.get("At"), Fit.get("yaw_deg"), Fit.get("offset_cm")],
                       "arms": [{"zero": Arm.arm_geometry.get("CadAlignment", {}).get("ReferenceRaw"), "home": Arm.home_preset,
                                 "limits": {Name: [Servo.range_min, Servo.range_max, Servo.arc_inverted] for Name, Servo in Arm.servos.items()}}
                                for Arm in Arms]}, sort_keys=True, default=str)


def DemoEnter(Generation: int) -> None:
    """The runner's thread runs its moves as a queued command sent under Generation: a Stop since refuses the next one
    under the motor lock (QueuedCommandStale)."""
    _CommandContext.Generation = Generation
    _CommandContext.Connection = None


def DemoRefusal(Message: dict[str, Any]) -> str | None:
    """Why a command may not run beside the running bottle demo, or None."""
    if not DemoRunner.Busy():
        return None
    Command = Message.get("type")
    if Command in DemoAllowedCommands or (Command in ("hand_guide", "hand_guide_calibrate") and Message.get("enable") is False):
        return None
    return (f"The bottle demo is running ({DemoRunner.Status.Step or DemoRunner.Status.State}): {Command} waits for it. "
            "Press Stop to end the demo first. Nothing sent")


DemoRunner = BottleDemoRun.Runner(BottleDemoRun.Hooks(Arms=DemoArms, Needs=DemoNeeds, Fit=DemoFit, Generation=PreemptGeneration,
                                                      Enter=DemoEnter, Fingerprint=DemoFingerprint))


# THE WAVE (WaveDemo.py; 2026-11-30: a friendly "wave hello" from one button, every move still checked, Stop and the
# emergency stop always work). Each ready arm waves (the bottle demo's gates; the left arm not ready: the right waves
# alone and says why). While it runs, only these commands run beside it; any other is refused. Stop, Hold, Coast,
# disconnect and the emergency stop end it, as they end the bottle demo.
WaveAllowedCommands = DemoAllowedCommands[:-1] + ("wave_demo",)


def WaveArmProblem(Arm: BridgeController) -> str | None:
    """Why this arm cannot wave now, or None: the bottle demo's gates (DemoNeeds), each arm on its own, and its jaws not
    holding anything (opening them would drop it)."""
    Name = Arm.Label()
    if not Arm.arm_connected:
        return f"connect the {Name}"
    if not Arm.torque_enabled:
        return f"hold the {Name} (torque on)"
    if Arm.MotionFault or Arm.ProtectionTrip or Arm.TripsToAcknowledge:
        return f"clear the {Name}'s fault"
    if not Arm.ZeroPoseRecorded():
        return f"record the {Name}'s zero pose"
    if Arm.HandGuide is not None or Arm.CalibrationActive:
        return f"end the {Name}'s hand guiding or calibration"
    if Arm.MotionInProgress() or Arm.RouteResumePending():
        return f"wait for the {Name} to stop moving"
    if Arm.servos[GRIPPER_NAME].GraspHold:
        return f"the {Name} is holding something: put it down first"
    if Arm.MountSide() == "Left":
        Setup = Arm.SetupNeeds() if callable(getattr(Arm, "SetupNeeds", None)) else []
        if Setup:
            return f"finish the {Name}'s setup ({', '.join(Setup)})"
        Problem = Arm.MountFitProblem() if callable(getattr(Arm, "MountFitProblem", None)) else "no touch calibration"
        if Problem:
            return f"touch-calibrate the {Name}'s mount ({Problem})"
    return None


def WaveArms() -> tuple[list[BridgeController], list[str]]:
    """(the arms that may wave now, the right mount's first; why each other arm sits out)."""
    Sides = {Arm.MountSide(): Arm for Arm in ArmControllers().values()}
    Ready, Out = [], []
    for Side in ("Right", "Left"):
        Arm = Sides.get(Side)
        if Arm is None:
            continue
        Problem = WaveArmProblem(Arm)
        if Problem is None:
            Ready.append(Arm)
        else:
            Out.append(f"the {Arm.Label()} is not ready ({Problem})")
    return Ready, Out


def WaveBlocked() -> str | None:
    """Another task that drives the arms is under way, or None."""
    if DemoRunner.Busy():
        return "wait for the bottle demo"
    if SkillRun.Busy():
        return "wait for the skill run"
    return None


def WaveRefusal(Message: dict[str, Any]) -> str | None:
    """Why a command may not run beside the running wave, or None."""
    if not WaveRunner.Busy():
        return None
    Command = Message.get("type")
    if Command in WaveAllowedCommands or (Command in ("hand_guide", "hand_guide_calibrate") and Message.get("enable") is False):
        return None
    return (f"The wave is running ({WaveRunner.Status.Step or WaveRunner.Status.State}): {Command} waits for it. "
            "Press Stop to end the wave first. Nothing sent")


WaveRunner = WaveDemo.Runner(WaveDemo.Hooks(Arms=WaveArms, Generation=PreemptGeneration, Blocked=WaveBlocked, Enter=DemoEnter))


# THE QWEN + SKILLS FRAMEWORK (SkillRunner.py; Settings > AI framework, off by default; Aaran 2026-11-18). Qwen picks a
# skill and its target, the VLA (SkillPolicyServer.py, its own Python) proposes each action chunk, SkillPolicy.CheckChunk
# gates it, and only the arms' own checked commands move anything (waypoint routes at SkillPolicy.SpeedCapPercent, the
# jaws by move_servo). While a run is under way only these commands run beside it. Stop, Hold, Coast, disconnect and the
# emergency stop end it. Without Aaran's sign-off (SkillPolicy.SignOffPath, typed on this PC) it only runs dry.
# The VLA is the policy the start names (SkillPolicy.Policies: "smolvla" by default, or "pi05", each its own server and
# its own sign-off); everything else here is the same for both.
# Split reach (SkillReach.py; a start's "split_reach", on unless false, and "standoff_cm"): before a skill's chunks the
# runner has the arm's own IK take the hand to a pre-pose near the target System 2 placed in 3D, planned here (PrePlanIk)
# and sent as the arm's own send_ik command, the same checked tip move a page sends. SkillModelPoint puts the target in
# the arm's frame; SkillRecord keeps each skill's phase times.
SkillAllowedCommands = DemoAllowedCommands[:-1] + ("skill",)


def SkillArmProblem(Arm: BridgeController) -> str | None:
    """Why this connected arm cannot run a skill now, or None."""
    Name = Arm.Label()
    if not Arm.torque_enabled:
        return f"hold the {Name} (torque on)"
    if Arm.MotionFault or Arm.ProtectionTrip or Arm.TripsToAcknowledge:
        return f"clear the {Name}'s fault"
    if not Arm.ZeroPoseRecorded():
        return f"record the {Name}'s zero pose"
    if Arm.HandGuide is not None or Arm.CalibrationActive:
        return f"end the {Name}'s hand guiding or calibration"
    return None


def SkillArms() -> dict[str, BridgeController] | str:
    """{"right": controller, "left": controller}: the arms that can run a skill now (connected, holding, fault-free,
    zero pose recorded), by the mount they stand on: Qwen is offered only these. Aaran, 2026-11-18: a connected arm
    left limp (Coast) stays out of the skills instead of blocking them; the bridge's route checks still see it."""
    Arms = {Arm.MountSide().lower(): Arm for Arm in ArmControllers().values()
            if Arm.arm_connected and SkillArmProblem(Arm) is None}
    return Arms or "no arm is connected and holding"


def SkillNeeds() -> list[str]:
    """Why skills may not run now whichever policy is asked ([]: they may): at least one connected, holding, fault-free
    arm with its zero pose, no hand guiding or calibration (an arm that isn't ready is left out while another is; with
    none ready, every connected arm's reason), the camera, and the bottle demo not running. The policy's own server is
    SkillPolicyState's."""
    Needs = []
    Problems = [SkillArmProblem(Arm) for Arm in ArmControllers().values() if Arm.arm_connected]
    if not any(Problem is None for Problem in Problems):
        Needs.extend(Problem for Problem in Problems if Problem) if Problems else Needs.append("connect an arm")
    if not depth_camera.Connected:
        Needs.append("the depth camera")
    if DemoRunner.Busy():
        Needs.append("wait for the bottle demo")
    if WaveRunner.Busy():
        Needs.append("wait for the wave")
    return Needs


def SkillPolicyState(Policy: str) -> dict[str, Any]:
    """One skill policy's own state (SkillRunner.Hooks.Policy): why its server is not ready, whether its running
    checkpoint is a fine-tuned one, and whether Aaran signed off on exactly that policy and checkpoint."""
    Health, Why = SkillPolicy.Servers[Policy].Health()
    SignedOff, SignWhy = SkillPolicy.SignOffState(Policy, Health, Why)
    # "trained": None while the server is down (not known). "note": the server's own words for a checkpoint that is not
    # trained (the app shows them; "sign_off_why" is the same with what follows from it).
    Trained = SkillPolicy.PolicyTrained(Health, Policy)[0] if Health is not None else None
    return {"label": SkillPolicy.PolicyLabels[Policy], "needs": [] if Health is not None else [Why], "signed_off": SignedOff,
            "sign_off_why": SignWhy, "trained": Trained, "note": str((Health or {}).get("note") or ""), "model": (Health or {}).get("model"),
            "checkpoint_sha": (Health or {}).get("checkpoint_sha"), "url": SkillPolicy.PolicyUrls[Policy]}


def SkillFrame() -> dict[str, Any] | None:
    """The newest colour frame (as the camera encoded it) and when it came."""
    Got = depth_camera.WaitJpeg(0, 0.5)
    if Got is None:
        return None
    Seq, Jpeg = Got
    # The frame's own arrival time, not a pinned depth median (System 1 uses only the colour image; the median cost time
    # and the frame came out 2.0 s old on 2026-11-19). System 2 pins its own depth (SkillPlan).
    Arrived = getattr(depth_camera, "FrameTime", lambda _: None)(Seq)
    # "camera": what puts System 2's 3D target back in this frame (SkillTargetView draws it in for the policy).
    return {"seq": Seq, "jpeg": Jpeg, "time": Arrived if Arrived is not None else time.time(),
            "camera": {"model": calibration.camera_model(), "intrinsics": depth_camera.Intrinsics()}}


def SkillPlan(Task: str, Frame: dict[str, Any], History: list[str], Arms: list[str], Holding: dict[str, bool],
              Model: str) -> dict[str, Any]:
    """System 2 (SkillPlanner.Decide) on Frame, the points lifted with its own pinned depth; kept in the session record."""
    Chosen = SkillPlanner.ChooseModel(Model or SkillPlanner.DefaultModel)
    Pin = depth_camera.Depth(Frame["seq"])
    Decision = SkillPlanner.Decide(Task, SkillPlanner.DataUrl(Frame["jpeg"]), Pin, depth_camera.Intrinsics(), False,
                                   calibration.camera_model(), History, Arms, Holding, Chosen)
    try:
        SessionLog.Append("skills.jsonl", {"kind": "skill_plan", "task": Task, "depth_seq": Frame["seq"],
                                          **{Key: Decision.get(Key) for Key in ("model", "prompt", "reply", "skill", "arm", "object",
                                                                                 "subtask", "target", "place", "hand_back", "duration_ms")}})
    except Exception as Exc:  # the record must never stop a run
        print(f"[skills] could not record the plan: {Exc}", flush=True)
    return Decision


def SkillSignOffState(Policy: str = SkillPolicy.DefaultPolicy) -> tuple[bool, str]:
    Health, Why = SkillPolicy.Servers[Policy].Health()
    return SkillPolicy.SignOffState(Policy, Health, Why)


def SkillModelPoint(Arm: BridgeController, Display: dict[str, float]) -> dict[str, float] | str:
    """A display-frame point (the AI's frame: where System 2's depth put a target, cm) in Arm's own model frame, for split
    reach (SkillRunner.Hooks.ModelPoint), or why it cannot be placed there. The display frame is the primary arm's model
    frame with x mirrored and the origin moved (WorkspaceOffset). Another arm: through its mount, by its saved touch
    calibration while that holds (MountCalibration.Apply), else by the CAD's mounts (BottleDemo.MountShift, the offset
    every two-arm check takes between the arms)."""
    Primary = controller.ModelPointFromVisualPoint({"x": -float(Display["x"]), "y": float(Display["y"]), "z": float(Display["z"])})
    if Arm is controller:
        return Primary
    From, To = controller.MountSide(), Arm.MountSide()
    Mounts = Collision.Model["Mounts"]
    if From == To or From not in Mounts or To not in Mounts:
        return f"the {Arm.Label()}'s mount ({To}) is not known beside the {controller.Label()}'s ({From})"
    Shift = BottleDemo.MountShift(From, To)
    Point = np.array([Primary[Axis] for Axis in "xyz"], dtype=float)
    Problem = getattr(Arm, "MountFitProblem", None)
    Fit = Arm.MountFit if From == "Right" and callable(Problem) and Problem() is None else None
    Moved = MountCalibration.Apply(Fit, Point, Shift) if Fit else Point + Shift
    return {Axis: float(Value) for Axis, Value in zip("xyz", Moved)}


def SkillRecord(Entry: dict[str, Any]) -> None:
    """One skill's phases and times as it ends (SkillRunner.Timed: planning, the split reach, the settle, the policy's
    looks and chunks), so the real arm's timing can be set beside the simulation's: a line of the session record
    (recording/skills.jsonl, kind "skill_phases") and an event of the training-data episode being recorded, if one is
    (events.jsonl, type "skill_phases")."""
    SessionLog.Append("skills.jsonl", {"kind": "skill_phases", **Entry})
    try:
        DatasetLog.Event({"type": "skill_phases", **Entry})
    except Exception as Exc:  # the record must never stop a run
        print(f"[skills] could not add the skill's phases to the training-data episode: {Exc}", flush=True)


def SkillCommand(Message: dict[str, Any], Access: str) -> tuple[bool, str]:
    """{"type": "skill", "action": "start" | "stop" | "notes" | "sign_off" | "withdraw_sign_off", "policy"?: "smolvla" | "pi05", ...}.
    "notes" hands the running run's planner the user's queued messages (SkillRunner.Runner.TakeNotes); it moves nothing.
    The sign-off is taken from this PC only (Access "local"), typed, and tied to the named policy (SmolVLA when none is
    named) and its running checkpoint: it never covers the other policy."""
    Action = Message.get("action")
    if Action in ("sign_off", "withdraw_sign_off"):
        if Access != "local":
            return False, "The skill sign-off is given on this PC only: nothing changed"
        Policy = SkillPolicy.NormalizePolicy(Message.get("policy"))
        if Policy is None:
            return False, f"Unknown skill policy {Message.get('policy')!r} ({' or '.join(SkillPolicy.Policies)}): nothing changed"
        if Action == "withdraw_sign_off":
            return SkillPolicy.WithdrawSignOff(SkillPolicy.SignOffPathFor(Policy))
        Health, Why = SkillPolicy.Servers[Policy].Health(MaxAgeS=0, Wait=True)
        return SkillPolicy.TakeSignOff(Policy, Health, str(Message.get("phrase") or ""))
    if Action == "start" and DemoRunner.Busy():
        return False, "The bottle demo is running: a skill run waits for it. Nothing sent"
    if Action == "start" and WaveRunner.Busy():
        return False, "The wave is running: a skill run waits for it. Nothing sent"
    Ok, Text = SkillRun.Command(Message)
    if Ok and Action == "start":
        SkillTargetView.Forget()   # the app shows what this run's policy is sent, not the last run's
    return Ok, Text


def SkillRefusal(Message: dict[str, Any]) -> str | None:
    """Why a command may not run beside a skill run, or None."""
    if not SkillRun.Busy():
        return None
    Command = Message.get("type")
    if Command in SkillAllowedCommands or (Command in ("hand_guide", "hand_guide_calibrate") and Message.get("enable") is False):
        return None
    return (f"A skill run is under way ({SkillRun.Status.Skill or SkillRun.Status.State}): {Command} waits for it. "
            "Press Stop to end it first. Nothing sent")


SkillRun = SkillRunner.Runner(SkillRunner.Hooks(Arms=SkillArms, Needs=SkillNeeds, Frame=SkillFrame, Planner=SkillPlan,
                                                Generation=PreemptGeneration, Enter=DemoEnter, SignOff=SkillSignOffState,
                                                Policy=SkillPolicyState, SkillSets=SkillPolicy.SkillSets,
                                                ModelPoint=SkillModelPoint, Record=SkillRecord))


def RunQueuedCommand(Message: dict[str, Any], Generation: int, Access: str = "local",
                     Connection: str | None = None) -> tuple[bool, str]:
    """controller.handle_command for a command from the /ws queue or POST /motion, sent under preempt Generation by Access
    on Connection (the /ws loop's id; None for POST /motion). A command naming another arm goes to that arm's (RouteArm)."""
    _CommandContext.Generation = Generation
    _CommandContext.Connection = Connection  # handle_command reads it for hand guiding's owner
    try:
        return RunArmCommand(Message, Access)
    finally:
        _CommandContext.Generation = None
        _CommandContext.Connection = None


class ControlLoop:
    """Runs the closed-loop velocity controller at a fixed rate, always.

    It used to run only inside each WebSocket client's loop. With no client
    connected, or a client busy handling a command, a joint left in velocity
    mode kept its last speed until it hit a mechanical stop and the servo's
    overload protection dropped the arm. A dedicated thread removes that
    dependency; WebSocket clients now only receive state snapshots.
    """

    def __init__(self, target: BridgeController, period_s: float, Name: str = "so101-control-loop") -> None:
        self.target = target
        self.period_s = period_s
        self.Name = Name
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        # Where a late frame's stack dump goes (StallDumpFile); None: no dumps (offline imports and tests).
        self.StallDumps: Callable[[], Any] | None = None
        # When the stall dump was last armed (time.monotonic; 0: not since this loop started).
        self.LastArmed = 0.0

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name=self.Name, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)

    def _run(self) -> None:
        # Deadline scheduling with time.sleep: on Windows, Event.wait rounds up
        # to the ~15.6 ms system tick (30 Hz became 21 Hz), while time.sleep uses
        # a high-resolution timer on Python 3.11+.
        deadline = time.perf_counter()
        self.LastArmed = 0.0
        while not self._stop.is_set():
            self.ArmStallDump()
            try:
                self.target.refresh()
            except Exception as Exc:
                # The loop itself must never die: with it gone, a joint in velocity mode keeps its last speed and
                # nothing supervises it (2026-10-07 audit S4). A coast that fails too is tried again next frame.
                try:
                    if getattr(self.target, "torque_enabled", False):
                        self.target.AutoCoast(f"Motor control loop failed: {Exc}")
                except Exception as Again:
                    print(f"[control-loop] frame failed ({Exc}) and so did its coast ({Again}); retrying", file=sys.stderr)
            deadline += self.period_s
            remaining = deadline - time.perf_counter()
            if remaining > 0:
                time.sleep(remaining)
            else:
                deadline = time.perf_counter()  # fell behind: do not try to catch up in a burst
        try:
            faulthandler.cancel_dump_traceback_later()
        except Exception:
            pass

    def ArmStallDump(self) -> None:
        """Have every thread's stack written if no frame finishes within ControlStallDumpS from now.

        faulthandler's own watchdog thread writes it, so it works while another thread holds the interpreter
        lock, which no Python-level watchdog could see past (a cause the 2026-10-04 stall's record could not rule
        out). Re-armed every frame, so it fires only on a stall. A dump has no time of its own: the first arming
        after one writes a line under it, when the stall ended and how long no frame finished, to match it with
        its control_stall record in bridge_events.jsonl."""
        if self.StallDumps is None:
            return
        try:
            File = self.StallDumps()
            Now = time.monotonic()
            if File is not None and self.LastArmed and Now - self.LastArmed >= ControlStallDumpS:
                File.write(f"# {time.strftime('%Y-%m-%dT%H:%M:%S')}: the stack dump above; no control frame finished for "
                           f"{round((Now - self.LastArmed) * 1000)} ms (its control_stall record is in bridge_events.jsonl)\n")
                File.flush()
            self.LastArmed = Now
            if File is not None:
                faulthandler.dump_traceback_later(ControlStallDumpS, repeat=False, file=File)
        except Exception as Exc:
            print(f"[control-loop] stall dump not armed: {Exc}", file=sys.stderr)


class StallDumpFile:
    """captures/<date>/recording/control_stalls.log, opened per day for faulthandler (which needs an open file):
    a header line when it opens, faulthandler's stacks, and under each dump its time (ControlLoop.ArmStallDump)."""

    def __init__(self) -> None:
        self.Day: str | None = None
        self.File = None

    def __call__(self):
        Day = time.strftime("%Y-%m-%d")
        if Day != self.Day or self.File is None:
            if self.File is not None:
                try:
                    # A dump still armed on yesterday's file must not write to its closed (perhaps reused) descriptor.
                    faulthandler.cancel_dump_traceback_later()
                    self.File.close()
                except Exception:
                    pass
            Directory = SessionLog.RecordingDirectory(time.time())
            Directory.mkdir(parents=True, exist_ok=True)
            self.File = open(Directory / CONTROL_STALLS_LOG, "a", encoding="utf-8")
            self.File.write(f"# control-stall stack dumps (bridge pid {os.getpid()}), opened {time.strftime('%Y-%m-%dT%H:%M:%S')}: "
                            f"each dump is every thread's stack {ControlStallDumpS:g} s into a frame that had not finished\n")
            self.File.flush()
            self.Day = Day
        return self.File


def RunningAsServer() -> bool:
    """True in the real bridge, started as python -m uvicorn bridge_server:app (every launcher starts it so)."""
    Spec = getattr(sys.modules.get("__main__"), "__spec__", None)
    return bool(Spec is not None and str(getattr(Spec, "name", "")).startswith("uvicorn"))


def EnableCrashStacks(Destination: Path):
    """Have a native crash of this process (access violation, abort, fatal error) write every thread's stack to
    Destination (faulthandler.enable), after a header line naming this bridge's pid and start. Returns the open file,
    which faulthandler needs open for the life of the process, or None when it could not be opened (the bridge runs on
    without it)."""
    try:
        Destination.parent.mkdir(parents=True, exist_ok=True)
        File = open(Destination, "a", encoding="utf-8")
        File.write(f"# bridge pid {os.getpid()} started {time.strftime('%Y-%m-%dT%H:%M:%S')}: a native crash writes "
                   f"every thread's stack below this line\n")
        File.flush()
        faulthandler.enable(file=File, all_threads=True)
        return File
    except Exception as Exc:
        print(f"[bridge] crash stacks not enabled ({Destination}): {Exc}", file=sys.stderr)
        return None


control_loop = ControlLoop(controller, BRIDGE_FRAME_S)
# Each other arm's own control loop: its own bus, at the same rate, never waiting for the primary's lock (nor it for
# theirs). Only the primary's loop arms the stall dumps (faulthandler has one timer).
SecondLoops = {Id: ControlLoop(Arm, BRIDGE_FRAME_S, Name=f"so101-control-loop-{Id}") for Id, Arm in SecondArms.items()}
# The Orbbec depth camera belongs to the bridge (one process can stream it).
# SO101_DEPTH_CAMERA=0 leaves it closed, e.g. for another program to use it.
depth_camera = OrbbecCamera.DepthCamera()
# The wrist camera (C920 on the right hand, 2026-12-14): an extra close-up view for Qwen, read by an ffmpeg child process
# (WristCamera.py), so its open never holds this process's interpreter lock. It opens only once the head camera streams
# (or the head camera has failed again and again): the two share a USB hub, and every coordinate needs the head camera.
wrist_camera = WristCamera.WristCamera()
wrist_camera.MayOpen = lambda: depth_camera.FirstOpenDone.is_set() and (
    depth_camera.Connected or not depth_camera.Running or depth_camera.FailedOpens >= 3)
# Nothing recorded is deleted by itself (2026-11-17): low disk space is warned about instead, in /health and the log.
DiskWatch = DiskSpace.Watch(SessionLog.CapturesRoot())


def CameraMustWaitForArms() -> bool:
    """The camera's Quiet with every arm: no open while any arm moves or plans (an open freezes every control loop)."""
    return any(Arm.CameraMustWait() for Arm in ArmControllers().values())


# No camera open attempt (1-7 s with the interpreter lock held) while the arm needs the control loop or a motion is
# being checked and planned, and no motion starts while one runs (the open interlock: DepthCamera.OpenLock).
depth_camera.Quiet = CameraMustWaitForArms if SecondArms else controller.CameraMustWait
controller.Camera = depth_camera
for _Arm in SecondArms.values():
    _Arm.Camera = depth_camera


def StartupPending(Pool: Any, Camera: Any) -> str | None:
    """What the running server is still starting (BridgeController.WarmUp): the route check workers (RouteCheckPool,
    given up on after its StartSeconds) and the depth camera's first open; None once both ended, however they ended.
    No Pool (a sandbox that starts no workers): none to wait for."""
    Pending = [What for What, Done in (("route check workers", Pool is None or Pool.Started.is_set()),
                                       ("the depth camera", Camera.FirstOpenDone.is_set())) if not Done]
    return " and ".join(Pending) or None


def RaiseProcessPriority() -> str:
    """Run the bridge above normal work: the 30 Hz servo loop must not wait for the CPU.

    Measured 2026-09-28: with every core busy (a batch video analysis), status packets
    arrived after 37-180 ms (timeout 34 ms) and one read took 825 ms, next to the 750 ms
    heartbeat that coasts a moving arm. At High priority the same load gave no slow reads.
    """
    try:
        if sys.platform == "win32":
            import ctypes
            Kernel = ctypes.WinDLL("kernel32", use_last_error=True)
            Kernel.GetCurrentProcess.restype = ctypes.c_void_p  # a 64-bit pseudo handle
            Kernel.SetPriorityClass.argtypes = (ctypes.c_void_p, ctypes.c_uint32)
            if Kernel.SetPriorityClass(Kernel.GetCurrentProcess(), 0x00000080):  # HIGH_PRIORITY_CLASS
                return "high"
            return "normal"
        os.nice(-5)
        return "raised"
    except (OSError, AttributeError):
        return "normal"


@asynccontextmanager
async def _lifespan(_app: FastAPI):
    RaiseProcessPriority()
    # Only the running server keeps faults, trips and aborts on disk (AppendBridgeEvent), and stack dumps of
    # stalled control frames (StallDumpFile).
    controller.EventSink = AppendBridgeEvent
    controller.TimingSink = AppendBridgeEvent
    # Other devices refused or let in (RemoteAccess), and whether the arm was disconnected on purpose, kept on disk.
    RemoteAccess.EventSink = AppendBridgeEvent
    controller.DisconnectIntent = RemoteAccess.LoadIntent()
    controller.IntentSink = RemoteAccess.SaveIntent
    # Only the real bridge (python -m uvicorn), so the suites that run this lifespan never write bridge_crash.log. Kept
    # on the app so the file stays open (faulthandler writes to it at a crash).
    # SO101_CRASH_STACKS=0 turns it off (on Windows faulthandler also writes for an error exception a library catches
    # itself, e.g. a COM one: should bridge_crash.log fill with stacks while the bridge lives on, that is why).
    if RunningAsServer() and os.environ.get("SO101_CRASH_STACKS", "1") != "0":
        _app.state.CrashStacks = EnableCrashStacks(BRIDGE_CRASH_LOG)
    if ControlStallDumpsOn:
        control_loop.StallDumps = StallDumpFile()
    # The other arms record their faults and routes in the same file, each record naming its arm. They never connect by
    # themselves, so they keep no connect intent.
    for _Id, _Arm in SecondArms.items():
        _Arm.EventSink = _Arm.TimingSink = (lambda Record, Id=_Id: AppendBridgeEvent({**Record, "arm": Id}))
    # WorkspaceFrame.json is read here, off the motor lock, whenever it changes (JsonFileCache).
    threading.Thread(target=WatchFiles, name="so101-file-watch", daemon=True).start()
    control_loop.start()
    for _Loop in SecondLoops.values():
        _Loop.start()
    depth_camera.Start()
    wrist_camera.Start()
    DiskWatch.Start()
    if DatasetBridge.ShouldRun():
        DatasetLog.Start()
    # Planning's collision checks, side by side in their own processes (RouteCheckPool). Until they
    # answer, and if they never do, the bridge checks in process as before.
    Pool = RouteChecks.Start()
    # No motion until the check workers have started and the camera's first open has ended (StartupPending): each
    # freezes the control loop for seconds, which must not land inside a route. Commands are served only after this.
    controller.WarmUp = lambda: StartupPending(Pool, depth_camera)
    for _Arm in SecondArms.values():
        _Arm.WarmUp = controller.WarmUp
    try:
        yield
    finally:
        await asyncio.to_thread(EmergencyStopAll if SecondArms else controller.emergency_stop)
        for _Loop in SecondLoops.values():
            _Loop.stop()
        for _Arm in SecondArms.values():
            _Arm.EventSink = _Arm.TimingSink = None
        control_loop.stop()
        await asyncio.to_thread(DatasetLog.Stop)
        await asyncio.to_thread(depth_camera.Stop)
        await asyncio.to_thread(wrist_camera.Stop)
        await asyncio.to_thread(FlushBridgeEvents, 2.0)


app = FastAPI(title="SO-101 Backend Bridge", lifespan=_lifespan)
# Who may use the bridge (RemoteAccess): this PC as before; another device (LAN, Tailscale) only with the remote
# password; a web page from any other site never. Added first, so CORS (added next) wraps it and another device's page
# can read a refusal's reason.
app.add_middleware(RemoteAccess.Middleware)
app.add_middleware(
    CORSMiddleware,
    # Clancy's page on whatever host the bridge is reached by (127.0.0.1, a LAN or Tailscale address), on a dashboard
    # port. It used to admit only 192.168.x and 10.x pages (not the tailnet's 100.x); RemoteAccess decides who gets in.
    allow_origin_regex=RemoteAccess.CorsOriginPattern(),
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
    expose_headers=["X-Frame-Seq", "X-Depth-Range-Cm", "X-Frame-Age-S"],
)
# Training data from every session (DatasetRecorder.py, its routes in DatasetBridge.py): its own sampler and writer
# threads read the arms and the camera; the control loop never calls into it.
DatasetLog = DatasetBridge.Install(app, ArmControllers, depth_camera, lambda: {
    "camera_model": calibration.camera_model(), "bridge_version": BridgeVersion}, DiskWatch)
# The Qwen + Spatial framework's pointing stage (SpatialGrounding.py, POST /spatial/point): read only, called by the
# app in that framework alone; it moves nothing and changes no measured scene.
SpatialGrounding.Install(app, depth_camera, calibration.camera_model)


@app.get("/motion_trace")
def motion_trace() -> dict[str, Any]:
    """Recent control frames: command speeds and feedback at the control rate (diagnostics)."""
    with controller.lock:
        Frames = list(controller.MotionTrace)
    return {"ok": True, "frame_hz": round(1 / BRIDGE_FRAME_S), "frames": Frames}


@app.get("/servo/dump")
def ServoDump() -> dict[str, Any]:
    """Every servo's registers 0..70, read only (BridgeController.ServoDump)."""
    return controller.ServoDump()


@app.get("/bus/stats")
def BusStats() -> dict[str, Any]:
    """Servo bus transaction counts and recent failures, for diagnosing dropped status packets."""
    Stats = getattr(controller.bus, "BusStats", None)
    if Stats is None:
        return {"ok": False, "error": "Arm not connected."}
    return {"ok": True, **{K: V for K, V in Stats.items() if K != "recent_failures"},
            "max_ok_ms": round(Stats["max_ok_ms"], 1), "recent_failures": list(Stats["recent_failures"])}


@app.get("/health")
def health(request: Request = None) -> dict[str, Any]:  # request is None when called directly (tests)
    return {"service": "so101-backend-bridge", "ok": True, "safety_version": SafetyVersion,
            # How this caller got in (RemoteAccess: "local", "password" or "open") and whether other devices can.
            "access": request.scope.get(RemoteAccess.AccessKey) if request else None, "access_version": AccessVersion,
            "remote_access": "password" if RemoteAccess.PasswordSet() else "off",
            "bridge_version": BridgeVersion, "scene_version": SceneVersion, "robot_reference_version": RobotReferenceVersion,
            "protection_version": ProtectionVersion, "serial_link_version": SerialLinkVersion,
            "heartbeat_version": HeartbeatVersion, "hand_guide_version": HandGuideVersion,
            "speed_control_version": SpeedControlVersion,
            "grip_strength_version": GripStrength.Version, "grip_strength_levels": dict(GripStrength.Levels),
            "contact_stop_version": ContactStop.Version,
            "motion_speed_maximum_multiplier": MotionSpeedMaximumMultiplier,
            "collision_version": Collision.Model["Version"],
            "route_planner_version": Collision.PlannerVersion,
            "route_executor_version": RouteExecutorVersion, "route_exit_version": RouteExitVersion,
            "hold_settle_version": HoldSettleVersion, "torque_reassert_version": TorqueReassertVersion,
            "gravity_ff_version": GravityFfVersion, "gravity_feedforward": GravityFeedforward, "hold_integral": HoldIntegral,
            "minimum_tip_height_cm": None,
            "calibration_version": "archive-v2", "cad_version": "so101-urdf-v1",
            "depth_camera_version": DEPTH_CAMERA_VERSION,
            "cad_source_commit": Cad.Model["SourceCommit"], "ik_solver_version": Cad.SolverVersion,
            "ik_solver_source": IkSolverSource, "ik_solver_source_stale": IkSolverSourceStale(),
            "route_check_workers": RouteChecks.WorkerCount(),
            "two_arm_version": TwoArmVersion, "arms": list(ArmControllers()),
            # CLANCY QUICK's /run_route and CLANCY DUAL's /run_dual (the page asks for /run_dual only when this is here).
            "run_route_version": RouteRunner.Version, "run_dual_version": DualRoute.Version,
            # The drive the recordings are on: "low" and a "warning" below DiskSpace.WarnBelowBytes. Nothing is deleted.
            "disk": DiskWatch.Status()}


@app.post("/emergency-stop")
def EmergencyStop(request: Request = None) -> dict[str, Any]:  # request is None when called directly (tests)
    BumpPreemptGeneration()
    # A page's Emergency Shutoff (a browser sends an Origin) is a deliberate disconnect: no page connects again by
    # itself. A program's (the launcher's stop on Ctrl+C) is not one: the next start connects as it always did.
    Deliberate = request is not None and bool(request.headers.get("origin"))
    if Deliberate:
        controller.SetDisconnectIntent(True, request.scope.get(RemoteAccess.AccessKey, "local"), Keep=False)
    # Every arm (EmergencyStopAll): the page's one Emergency stop covers both.
    Ok, Message = EmergencyStopAll() if SecondArms else controller.emergency_stop()
    if Deliberate:
        controller.KeepDisconnectIntent()  # on disk only once the torque is off
    return {"ok": Ok, "error": None if Ok else Message, "message": Message}


@app.post("/motion")
def MotionCommand(Payload: dict[str, Any], request: Request = None) -> dict[str, Any]:  # request: None when called directly
    # The preempt generation this request arrived under, read first, as the /ws queue reads a command's: a Stop that
    # comes in while it waits (on the calibration archive below, which takes the motor lock and writes to disk, or on
    # the lock itself) cancels it before its route starts. An HTTP move that arrived before a Stop but read the motion
    # epoch after it used to start its route after the Stop (2026-10-08 safety review).
    Generation = BumpPreemptGeneration() if isinstance(Payload, dict) and Preempts(Payload) else PreemptGeneration()
    if Payload.get("plan_id"):
        try:
            SelfCalibration.RecordEvent("MotionRequest", {"request": Payload, "state": controller.state_snapshot()})
        except Exception as Exc:
            return {"ok": False, "error": f"Could not archive calibration motion: {Exc}", "state": controller.state_snapshot()}
    Ok, Message = RunQueuedCommand(Payload, Generation, request.scope.get(RemoteAccess.AccessKey, "password") if request else "local")
    Result = {"ok": Ok, "error": None if Ok else Message, "message": Message, "state": StateMessage()}
    if Payload.get("plan_id"):
        try:
            SelfCalibration.RecordEvent("MotionResult", Result)
        except Exception as Exc:
            Result.update(ok=False, error=f"Could not archive calibration motion result: {Exc}")
    return Result


def RouteRunnerArm(Name: str) -> BridgeController | None:
    """POST /run_route's arm: by mount ("right", "left") or by Arms.json id."""
    Sides = {Arm.MountSide().lower(): Arm for Arm in ArmControllers().values()}
    return Sides.get(Name.lower()) or RouteArm({"arm": Name})


def RouteRunnerBlocked() -> str | None:
    return "wait for the wave, the bottle demo or the skill run" if TaskUnderWay() else None


def RouteRunnerLeave() -> None:
    _CommandContext.Generation = None
    _CommandContext.Connection = None


RouteRunnerHooks = RouteRunner.Hooks(Arm=RouteRunnerArm, Generation=PreemptGeneration, Blocked=RouteRunnerBlocked,
                                     Enter=DemoEnter, Leave=RouteRunnerLeave)


@app.post("/run_route")
def RunRoute(Payload: dict[str, Any]) -> dict[str, Any]:
    """CLANCY QUICK (RouteRunner.py): the AI's whole pick route, checked as a whole, then run as one chain. A plain def:
    FastAPI runs it in its thread pool, off the event loop. Stop and the emergency stop end it (the preempt generation)."""
    return RouteRunner.Execute(Payload, RouteRunnerHooks, PreemptGeneration())


@app.post("/run_dual")
def RunDual(Payload: dict[str, Any]) -> dict[str, Any]:
    """CLANCY DUAL (DualRoute.py): both arms' waypoint lists as one task, each arm's list its own route run at the same
    time, with sync barriers between them; both checked before either moves, and one arm's early end stops the other.
    A plain def (FastAPI's thread pool). Stop and the emergency stop end both (the preempt generation)."""
    return DualRoute.Execute(Payload, RouteRunnerHooks, PreemptGeneration())


@app.post("/dual_measure")
def DualMeasure(Payload: dict[str, Any]) -> dict[str, Any]:
    """CLANCY DUAL (DualRoute.Measure): every target Qwen pointed at measured in one call (/point_to_object's measure
    once per target, the surface point under the pixel, and each arm's reach facts). Data only."""
    import PointToObject
    Model = calibration.camera_model()
    Pose = lambda Time: controller.CaptureArmPose(Time, RobotReference.ReferenceRaw(Model))

    def Under(Each: dict[str, Any]) -> dict[str, Any]:
        # The surface point under the pixel (as /depthcam/point), the pixel scaled from the image Qwen saw to the depth
        # frame; the capture's depth gone (the camera keeps about 1.5 s): the newest frame, as /point_to_object does.
        Pin = _depth_pin(Each) or depth_camera.Depth(None)
        Intrinsics = depth_camera.Intrinsics()
        if Pin is None or Intrinsics is None:
            return {"ok": False, "error": "no depth frame for that capture"}
        Height, Width = Pin["depth_mm"].shape[:2]
        Sx = Width / float(Each["image_width"]) if Each.get("image_width") else 1.0
        Sy = Height / float(Each["image_height"]) if Each.get("image_height") else 1.0
        Result = DepthGeometry.PointAtPixel(Pin["depth_mm"], float(Each["u"]) * Sx, float(Each["v"]) * Sy, Intrinsics,
                                            bool(Each.get("mirrored", False)))
        if Result.get("ok") and DepthGeometry.ModelUsesDepthCamera(Model, Intrinsics):
            X, Y, Z = DepthGeometry.CameraToDisplay(np.array(Result["camera_cm"]), Model)[0]
            Result["display_cm"] = {"x": round(float(X), 2), "y": round(float(Y), 2), "z": round(float(Z), 2)}
        return Result

    return DualRoute.Measure(Payload, RouteRunnerHooks,
                             lambda Each: PointToObject.Handle(Each, depth_camera, Model, Pose), Under)


@app.post("/press_down")
def PressDown(Payload: dict[str, Any]) -> dict[str, Any]:
    """PRESS DOWN (RouteRunner.py): the tool straight down until it touches the desk or the item, or max_cm (default 5),
    from where the arm stands or after moving to x, y, z, pitch. One press_down waypoint of /run_route, for manual tests."""
    return RouteRunner.PressDown(Payload, RouteRunnerHooks, PreemptGeneration())


@app.get("/ports")
def ports(detail: int = 0) -> Any:
    """The serial ports, the primary arm's adapter first, then the other arms', then the rest (ArmPorts.SortedDevices):
    an older page connects ports[0], and that is then the primary arm whatever COM number Windows gave it. detail=1:
    every port with its USB serial and the arm it is, and where each arm is now (ArmPorts.PortsReport)."""
    if detail:
        return ArmPorts.PortsReport()
    return ArmPorts.SortedDevices(ArmPorts.ListPorts())


@app.get("/notepad")
def get_notepad() -> dict[str, Any]:
    try:
        content = NOTEPAD_PATH.read_text(encoding="utf-8") if NOTEPAD_PATH.exists() else ""
    except OSError:
        content = ""
    return {"content": content}


@app.post("/notepad")
def set_notepad(payload: dict[str, Any]) -> dict[str, Any]:
    content = str(payload.get("content", ""))
    try:
        NOTEPAD_PATH.write_text(content, encoding="utf-8")
        return {"ok": True}
    except OSError as exc:
        return {"ok": False, "error": str(exc)}


@app.post("/cad/alignment")
def CaptureCadAlignment(Payload: dict[str, Any]) -> dict[str, Any]:
    return controller.CaptureCadReference(Payload.get("confirmed") is True)


@app.post("/ik/preview")
def ik_preview(payload: dict[str, Any]) -> dict[str, Any]:
    """The IK preview of the arm the payload names ("arm", ArmIkVersion; the primary arm when it names none)."""
    Arm = RouteArm(payload) if isinstance(payload, dict) else controller
    if Arm is None:
        return {"ok": False, "status": f"This bridge has no {payload.get('arm')} arm"}
    return Arm.preview_ik(payload)


@app.post("/home/preplan")
def HomePrePlan(Payload: dict[str, Any]) -> dict[str, Any]:
    """Plan the route a Home press would take now for the arm the payload names ("arm"; the primary arm when it names
    none), and keep it for that press (BridgeController.PrePlanHome): no motion, no write. In the server's thread pool,
    never the /ws queue, as /ik/preplan."""
    Arm = RouteArm(Payload) if isinstance(Payload, dict) else controller
    if Arm is None:
        return {"ok": False, "error": f"This bridge has no {Payload.get('arm')} arm"}
    return Arm.PrePlanHome()


@app.post("/ik/preplan")
def IkPrePlan(Payload: dict[str, Any]) -> dict[str, Any]:
    """Plan the route a send_ik with this message's target, gripper_raw and scene fields would take, and keep it for
    that send (BridgeController.PrePlanIk): no motion, no write. Runs in the server's thread pool, never the /ws queue,
    so it never delays a command; a send that arrives while it plans waits for it instead of planning again."""
    Target = Payload.get("target") if isinstance(Payload, dict) else None
    if not isinstance(Target, dict):
        return {"ok": False, "error": "A pre-plan needs a target with x, y and z"}
    return controller.PrePlanIk(Target, Payload.get("gripper_raw"), Payload.get("scene_id"),
                                Payload.get("scene_required") is True, Payload.get("scene_carry"))


# --- Camera-to-workspace calibration + calibrated object localization -------
# See calibration.py / object_locator.py. Coordinates flow through the bridge
# opaquely in the web app's AI frame (X left+, Y farther+, Z up+).

@app.get("/calibration/status")
def calibration_status() -> dict[str, Any]:
    return calibration.status()


@app.get("/surfaces")
def declared_surfaces() -> dict[str, Any]:
    """The supports besides the desk declared in DeclaredSurfaces.json (read again on every change), and what is wrong with the rest."""
    return {"surfaces": DeclaredSurfaces.Load(), "problems": DeclaredSurfaces.Problems(), "table_z_cm": DeclaredSurfaces.TableZCm}


@app.post("/calibration/probe")
def calibration_probe(payload: dict[str, Any]) -> dict[str, Any]:
    try:
        return calibration.add_probe_point(
            u=float(payload["u"]),
            v=float(payload["v"]),
            x=float(payload["x"]),
            y=float(payload["y"]),
            z=float(payload["z"]),
            image_size=payload.get("image_size"),
            mirrored=payload["mirrored"] if isinstance(payload.get("mirrored"), bool) else None,
        )
    except (KeyError, TypeError, ValueError) as exc:
        return {"ok": False, "error": f"Bad probe payload: {exc}"}


@app.post("/calibration/undo")
def calibration_undo() -> dict[str, Any]:
    return calibration.undo_probe_point()


@app.post("/calibration/clear")
def calibration_clear() -> dict[str, Any]:
    return calibration.clear_probe_points()


@app.post("/calibration/fit")
def calibration_fit() -> dict[str, Any]:
    return calibration.fit()


@app.get("/selfcal/poses")
def selfcal_poses(view: str = "Behind") -> dict[str, Any]:
    try:
        Result = controller.selfcal_poses("Facing" if view == "Facing" else "Behind")
        with controller.lock:
            Plans = copy.deepcopy(controller.CalibrationPlans)
        SelfCalibration.RecordEvent("Plan", {"result": Result, "motor_plans": Plans})
        return Result
    except Exception as Exc:
        return {"ok": False, "error": f"Could not save calibration plan: {Exc}"}


@app.post("/selfcal/prepare")
def PrepareCalibration() -> dict[str, Any]:
    Result = controller.PrepareCalibration()
    Result["archive_version"] = 2
    return Result


@app.post("/selfcal/reset")
def selfcal_reset() -> dict[str, Any]:
    try:
        with controller.lock:
            Context = {"initial_state": controller.state_snapshot(), "arm_geometry": copy.deepcopy(controller.arm_geometry),
                       "home_preset": dict(controller.home_preset), "workspace_frame": _load_json(BACKEND_ROOT / "WorkspaceFrame.json"),
                       "gui_limits": _load_json(DEFAULT_LIMITS), "previous_camera_calibration": _load_json(BACKEND_ROOT / "camera_calibration.json")}
        Result = SelfCalibration.ResetSession(Context)
        Result["archive_version"] = 2
        return Result
    except Exception as Exc:
        return {"ok": False, "error": f"Could not create the calibration archive: {Exc}"}


@app.post("/selfcal/observe")
def selfcal_observe(payload: dict[str, Any]) -> dict[str, Any]:
    images = payload.get("images")
    joints = payload.get("joints")
    pose_index = payload.get("pose_index")
    try:
        Metadata = {Key: Value for Key, Value in payload.items() if Key not in ("images", "joints")}
        if not (isinstance(images, list) and images and all(isinstance(Image, str) for Image in images)
                and isinstance(joints, list) and len(joints) >= 3):
            Metadata.update(capture_valid=False, capture_error="Camera frames or matching joint positions are missing.")
        Metadata["bridge_state_at_receive"] = controller.state_snapshot()
        DepthFrames, DepthIntrinsics = _depth_frames(payload.get("depth_seqs"))
        Metadata["depth_frames"] = 0 if DepthFrames is None else sum(Frame is not None for Frame in DepthFrames)
        return SelfCalibration.AddObservation(
            images, joints, bool(payload.get("mirrored", False)),
            int(pose_index) if isinstance(pose_index, (int, float)) else None,
            Method="red", Metadata=Metadata, DepthFrames=DepthFrames, DepthIntrinsics=DepthIntrinsics,
        )
    except Exception as Exc:
        return {"ok": False, "error": f"Could not record calibration observation: {Exc}"}


@app.post("/selfcal/check")
def selfcal_check(payload: dict[str, Any]) -> dict[str, Any]:
    """Look for the marker in live frames right now. No motion, no session change."""
    try:
        images = payload.get("images")
        if not (isinstance(images, list) and images and all(isinstance(i, str) for i in images)):
            return {"ok": False, "error": "Payload must include images: a list of data URLs."}
        InputArchive = SelfCalibration.RecordEvent("CheckInput", payload)
        DepthFrames, DepthIntrinsics = _depth_frames(payload.get("depth_seqs"))
        Result = SelfCalibration.CheckFrames(images, bool(payload.get("mirrored", False)),
                                             Hint=payload.get("hint"), Initialize=bool(payload.get("initialize", False)),
                                             DepthFrames=DepthFrames, DepthIntrinsics=DepthIntrinsics)
        SelfCalibration.RecordEvent("CheckResult", {"input_archive": InputArchive, "result": Result})
        return Result
    except Exception as exc:
        return {"ok": False, "error": f"Check failed: {type(exc).__name__}: {exc}"}


@app.post("/selfcal/solve")
def selfcal_solve(payload: dict[str, Any] | None = None) -> dict[str, Any]:
    table_z = (payload or {}).get("table_z")
    # "manual": fit the user's clicks (semi-automatic calibration, SelfCalClicks.py) instead of the red blobs.
    source = (payload or {}).get("source", "auto")
    if source not in ("auto", "manual"):
        return {"ok": False, "error": 'source must be "auto" or "manual".'}
    try:
        SelfCalibration.RecordEvent("SolveRequest", payload or {})
        report = SelfCalibration.Solve(TableZ=float(table_z) if table_z is not None else None, Save=False, Source=source)
    except Exception as exc:  # a solver crash must reach the UI, not a 500
        return {"ok": False, "computed": False, "saved": False,
                "error": f"Could not compute a calibration: the solver failed ({type(exc).__name__}: {exc}). "
                         "The current calibration is still in use."}
    try:
        # The full report, the camera model included, is archived before the camera is applied.
        SelfCalibration.RecordEvent("FitReport", report)
    except Exception as exc:
        if report.get("ok"):
            report.update(ok=False, saved=False, error=f"The calibration was computed but its fit report could not be archived "
                                                       f"({type(exc).__name__}: {exc}), so it was not saved. The current calibration "
                                                       "is still in use.")
        report.pop("model", None)
        return report
    if report.get("ok"):
        # Every computed camera is saved and applied, whatever its quality: its problems are warnings
        # (report["problems"], also in the model), and only the user rejects a calibration (/selfcal/reject).
        try:
            Saved = calibration.save_camera_model(report["model"], SelfCalibration.RunDirectory())
        except Exception as exc:  # the file it replaces could not be archived, or the new one not written
            report.update(ok=False, saved=False, error=f"The calibration was computed but could not be saved ({type(exc).__name__}: "
                                                       f"{exc}). The current calibration is still in use.")
        else:
            report.update(saved=True, can_reject=Saved["can_reject"], replaced_fitted_at=Saved["replaced_fitted_at"])
            try:
                SelfCalibration.RecordEvent("CameraSaved", {"model": report["model"], "quality_problems": report.get("problems", []),
                                                            "replaced_archive": Saved["replaced_archive"]})
            except Exception as Exc:
                report.setdefault("warnings", []).append(f"Camera saved, but its archive confirmation failed: {Exc}")
    report.pop("model", None)
    return report


@app.post("/selfcal/finish")
def FinishCalibration(payload: dict[str, Any]) -> dict[str, Any]:
    try:
        SelfCalibration.RecordEvent("Finish", {"outcome": payload, "state": controller.state_snapshot()})
        return {"ok": True}
    except Exception as Exc:
        return {"ok": False, "error": f"Could not archive the calibration outcome: {Exc}"}


@app.post("/selfcal/reject")
def RejectCalibration(payload: dict[str, Any] | None = None) -> dict[str, Any]:
    """Reject calibration: the user's explicit choice, the only way a calibration is ever rejected. The
    calibration the current one replaced is used again (calibration.reject_camera_model); fitted_at names the
    calibration the user was shown. Data only: nothing moves."""
    Payload = payload or {}
    FittedAt, Reason = Payload.get("fitted_at"), Payload.get("reason")
    if FittedAt is not None and not isinstance(FittedAt, str):
        return {"ok": False, "error": "fitted_at must be the fit time of the calibration to reject."}
    try:
        return calibration.reject_camera_model(FittedAt, str(Reason)[:200] if Reason else None)
    except Exception as Exc:
        return {"ok": False, "error": f"Could not reject the calibration: {type(Exc).__name__}: {Exc}"}


# --- Semi-automatic calibration: the user's clicks on each pose's frozen frame ----
# Data only: none of these moves the arm. Each click names the archived capture
# (/selfcal/observe's capture_archive) it was made on; see SelfCalClicks.py.

@app.get("/selfcal/clicks")
def SelfCalClickStatus() -> dict[str, Any]:
    return SelfCalClicks.Status()


@app.post("/selfcal/click")
def SelfCalClick(payload: dict[str, Any]) -> dict[str, Any]:
    try:
        return SelfCalClicks.AddClick(payload)
    except Exception as Exc:
        return {"ok": False, "error": f"Could not record the click: {type(Exc).__name__}: {Exc}"}


@app.post("/selfcal/click/undo")
def SelfCalClickUndo(payload: dict[str, Any] | None = None) -> dict[str, Any]:
    try:
        return SelfCalClicks.RemoveClick(payload or {})
    except Exception as Exc:
        return {"ok": False, "error": f"Could not undo the click: {type(Exc).__name__}: {Exc}"}


@app.post("/selfcal/click/skip")
def SelfCalClickSkip(payload: dict[str, Any]) -> dict[str, Any]:
    try:
        return SelfCalClicks.SkipPose(payload)
    except Exception as Exc:
        return {"ok": False, "error": f"Could not skip the pose: {type(Exc).__name__}: {Exc}"}


@app.post("/locate")
def locate(payload: dict[str, Any]) -> dict[str, Any]:
    image = payload.get("image")
    if not isinstance(image, str) or not image.startswith("data:"):
        return {"ok": False, "error": "Payload must include a data-URL image."}
    labels = payload.get("labels")
    if labels is not None and not (
        isinstance(labels, list) and all(isinstance(item, str) for item in labels)
    ):
        return {"ok": False, "error": "labels must be a list of strings."}
    # The task's object as the app parsed it, e.g. {"phrase": "black thing on the desk",
    # "label": "black thing"}: grounding confirms which measured object it is.
    task_object = payload.get("task_object")
    if task_object is not None:
        phrase, label = (task_object.get("phrase"), task_object.get("label")) if isinstance(task_object, dict) else (None, None)
        if not (isinstance(phrase, str) and phrase.strip() and len(phrase) <= TASK_OBJECT_PHRASE_MAX_CHARS
                and isinstance(label, str) and label.strip()):
            return {"ok": False, "error": f'task_object must be {{"phrase": text of 1-{TASK_OBJECT_PHRASE_MAX_CHARS} '
                                          'characters, "label": text}.'}
        task_object = {"phrase": phrase, "label": label}
    model = payload.get("model")
    # Every /locate revokes the measured scene before it looks. With a route certified against that scene running,
    # the route used to coast the arm mid-way (2026-10-07 audit H1); it would now stop and hold. Neither is wanted:
    # wait for the route (the page itself never looks while the arm moves; a second tab or client can).
    if controller.SceneBoundRouteActive():
        return {"ok": False, "error_code": "arm_moving",
                "error": "The arm is moving on a route checked against the current measured scene: wait for it to finish "
                         "(or press Stop and hold), then look again."}
    # A calibration fits one camera. A capture from the other camera (the
    # depth camera versus a webcam, both 1280x720) would map to wrong positions.
    saved_type = (calibration.camera_model() or {}).get("type")
    if saved_type and (saved_type == "pinhole_depth_v1") != (_sequence(payload.get("depth_seq")) is not None):
        return {"ok": False, "error": "The saved calibration belongs to the other camera. Recalibrate with the camera in use."}
    # A capture from the depth camera names its frame; measure objects in 3D. The
    # camera is checked on that same frame, before any model call (object_locator).
    depth = None
    seq = _sequence(payload.get("depth_seq"))
    pin = depth_camera.Depth(seq) if seq else None
    intrinsics = depth_camera.Intrinsics()
    if pin is not None and intrinsics is not None:
        depth = {"depth_mm": pin["depth_mm"], "intrinsics": intrinsics, "mirrored": bool(payload.get("mirrored", False)),
                 "seq": pin["seq"], "time": pin["time"]}
    # The arm's pose at the capture: the camera is checked against its tip tape (also at the
    # calibration's wrist roll, for the roll-aware check), and the arm is masked out of the measurements.
    arm = controller.CaptureArmPose(pin["time"], RobotReference.ReferenceRaw(calibration.camera_model())) if pin is not None else None
    mirrored = payload["mirrored"] if isinstance(payload.get("mirrored"), bool) else None
    return object_locator.locate_objects(image, labels, model if isinstance(model, str) else None, depth=depth,
                                         mirrored=mirrored, arm=arm, task_object=task_object)


# --- Orbbec depth camera ------------------------------------------------------
# The browser shows this camera by polling frame.jpg; each frame's X-Frame-Seq
# goes back with captures so depth lookups use the matching depth frame.

# v2: live depth overlay (/depthcam/overlay.png).
DEPTH_CAMERA_VERSION = "orbbec-v2"


def _sequence(value: Any) -> int | None:
    return int(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and value > 0 else None


def _depth_frames(seqs: Any) -> tuple[list[np.ndarray | None] | None, dict[str, Any] | None]:
    """Pinned depth frames for capture sequence numbers, None where unavailable."""
    intrinsics = depth_camera.Intrinsics()
    if not isinstance(seqs, list) or not seqs or intrinsics is None:
        return None, None
    frames = []
    for seq in seqs:
        pin = depth_camera.Depth(_sequence(seq)) if _sequence(seq) else None
        frames.append(pin["depth_mm"] if pin else None)
    return (frames if any(frame is not None for frame in frames) else None), intrinsics


def _depth_pin(payload: dict[str, Any]) -> dict[str, Any] | None:
    return depth_camera.Depth(_sequence(payload.get("seq")))


@app.get("/depthcam/status")
def depthcam_status() -> dict[str, Any]:
    status = depth_camera.Status()
    status["calibrated"] = DepthGeometry.ModelUsesDepthCamera(calibration.camera_model(), status["intrinsics"])
    status["version"] = DEPTH_CAMERA_VERSION
    return status


@app.get("/depthcam/frame.jpg")
def depthcam_frame(after: int = 0) -> Response:
    """Newest color frame newer than `after` (long-polls briefly); 204 when none arrived."""
    latest = depth_camera.WaitJpeg(after, 1.5)
    headers = {"Cache-Control": "no-store"}
    # A sequence below `after` means the client's number is from a previous bridge process:
    # serve the newest frame so its long-poll resyncs instead of waiting out the old count.
    if latest is None or latest[0] == after:
        return Response(status_code=204 if latest else 503, headers=headers)
    seq, jpeg = latest
    return Response(content=jpeg, media_type="image/jpeg", headers={**headers, "X-Frame-Seq": str(seq)})


# --- Wrist camera (C920 on the right gripper) -----------------------------------
# Evidence only (what is between the jaws, whether a grasp held): no endpoint measures or points in it.


@app.get("/wristcam/status")
def wristcam_status() -> dict[str, Any]:
    return wrist_camera.Status()


@app.get("/wristcam/frame.jpg")
def wristcam_frame(after: int = 0) -> Response:
    """Newest wrist frame newer than `after` (long-polls briefly; after=0: the newest at once). 503 when there is no
    fresh frame (no camera, or it stopped); X-Frame-Age-S says how old the frame is."""
    headers = {"Cache-Control": "no-store"}
    latest = wrist_camera.WaitJpeg(after, 1.5)
    if latest is None:
        return Response(status_code=503, headers=headers)
    seq, age, jpeg = latest
    if seq == after:
        return Response(status_code=204, headers=headers)
    return Response(content=jpeg, media_type="image/jpeg",
                    headers={**headers, "X-Frame-Seq": str(seq), "X-Frame-Age-S": f"{age:.3f}"})


@app.get("/skills/view.jpg")
def skills_view() -> Response:
    """What the skill policy (SmolVLA) was last sent: the camera frame with the target's box and crosshair drawn in
    (SkillTargetView.py; the raw frame when it could not be drawn). 204 before any. Its words are in the state's
    skills.view, whose seq says when to fetch this again."""
    headers = {"Cache-Control": "no-store"}
    newest = SkillTargetView.Latest()
    if newest is None or not newest["jpeg"]:
        return Response(status_code=204, headers=headers)
    return Response(content=newest["jpeg"], media_type="image/jpeg", headers={**headers, "X-View-Seq": str(newest["seq"])})


@app.get("/depthcam/overlay.png")
def depthcam_overlay(after: int = 0, near: float = 25.0, far: float = 150.0) -> Response:
    """Depth over the live view: the newest frame after `after`, colorized from
    `near` to `far` cm, transparent where there is no reading, half resolution.
    Unmirrored like the live view. Never pins a frame; 204 when none arrived."""
    headers = {"Cache-Control": "no-store"}
    latest = depth_camera.WaitDepth(after, 1.5)
    if latest is None or latest[0] == after:  # below `after`: a restarted bridge, resync as above
        return Response(status_code=204 if latest else 503, headers=headers)
    near, far = (near, far) if 0.0 <= near < far <= 2000.0 else (25.0, 150.0)
    return Response(content=OrbbecCamera.OverlayPng(latest[1], near, far), media_type="image/png",
                    headers={**headers, "X-Frame-Seq": str(latest[0]), "X-Depth-Range-Cm": f"{near:g},{far:g}"})


@app.post("/depthcam/depth")
def depthcam_depth(payload: dict[str, Any]) -> dict[str, Any]:
    """Colorized depth for a capture (same pixels and mirroring as the color image)."""
    pin = _depth_pin(payload)
    if pin is None:
        return {"ok": False, "error": "No depth frame for that capture."}
    image, stats = OrbbecCamera.ColorizeDepth(pin["depth_mm"], bool(payload.get("mirrored", False)))
    height, width = pin["depth_mm"].shape[:2]
    return {"ok": True, "seq": pin["seq"], "width": width, "height": height, "source": "orbbec",
            "depth_image": "data:image/png;base64," + base64.b64encode(image).decode("ascii"),
            "colormap": {"name": "turbo", "near_cm": stats["near_cm"], "far_cm": stats["far_cm"]},
            "depth_stats_cm": {Key: stats[Key] for Key in ("min_cm", "median_cm", "max_cm") if Key in stats},
            "valid_fraction": stats["valid_fraction"], "frames_merged": pin["frames"]}


@app.post("/depthcam/point")
def depthcam_point(payload: dict[str, Any]) -> dict[str, Any]:
    """3D point under one capture pixel: camera frame, and the AI frame when calibrated."""
    pin = _depth_pin(payload)
    intrinsics = depth_camera.Intrinsics()
    if pin is None or intrinsics is None:
        return {"ok": False, "error": "No depth frame for that capture."}
    try:
        result = DepthGeometry.PointAtPixel(pin["depth_mm"], float(payload["u"]), float(payload["v"]),
                                            intrinsics, bool(payload.get("mirrored", False)))
    except (KeyError, TypeError, ValueError) as exc:
        return {"ok": False, "error": f"Bad point payload: {exc}"}
    model = calibration.camera_model()
    if result.get("ok") and DepthGeometry.ModelUsesDepthCamera(model, intrinsics):
        x, y, z = DepthGeometry.CameraToDisplay(np.array(result["camera_cm"]), model)[0]
        result["display_cm"] = {"x": round(float(x), 2), "y": round(float(y), 2), "z": round(float(z), 2)}
    result["seq"] = pin["seq"]
    return result


@app.post("/point_to_object")
def point_to_object(payload: dict[str, Any]) -> dict[str, Any]:
    """Clancy Quick: the vision model's pixel on an object, snapped to the object's 3D shape (PointToObject.py). Data only."""
    import PointToObject
    model = calibration.camera_model()
    try:
        result = PointToObject.Handle(payload, depth_camera, model,
                                      lambda Time: controller.CaptureArmPose(Time, RobotReference.ReferenceRaw(model)))
    except Exception as exc:
        return {"ok": False, "reason": f"point_to_object failed: {type(exc).__name__}: {exc}", "in_basket": False}
    # The item's reach facts in the display frame (pan axis, distance, steepest usable wrist pitch): data for the AI.
    center = result.get("center_cm") if isinstance(result, dict) else None
    if result.get("ok") and center and not result.get("in_basket"):
        arm = RouteRunnerHooks.Arm(str(payload.get("arm") or "right")) if isinstance(payload, dict) else None
        if arm is not None:
            try:
                result["reach"] = RouteRunner.ReachFacts(arm, center, result.get("top_z_cm"))
            except Exception as exc:
                result["reach"] = {"error": f"{type(exc).__name__}: {exc}"}
    return result


@app.get("/depthcam/depth-at")
def depthcam_depth_at(u: float, v: float) -> dict[str, Any]:
    """Depth under one live-view pixel (unmirrored, like the live view) in the newest frame, for the
    hover readout. Never pins a frame, so hovering cannot evict the frames an AI capture is waiting on."""
    latest = depth_camera.WaitDepth(0, 0.0)
    intrinsics = depth_camera.Intrinsics()
    if latest is None or intrinsics is None:
        return {"ok": False, "error": "The depth camera is not streaming."}
    result = DepthGeometry.PointAtPixel(latest[1], u, v, intrinsics, False)
    model = calibration.camera_model()
    if result.get("ok") and DepthGeometry.ModelUsesDepthCamera(model, intrinsics):
        x, y, z = DepthGeometry.CameraToDisplay(np.array(result["camera_cm"]), model)[0]
        result["display_cm"] = {"x": round(float(x), 2), "y": round(float(y), 2), "z": round(float(z), 2)}
    result["seq"] = latest[0]
    return result


@app.get("/depthcam/check")
def depthcam_check() -> dict[str, Any]:
    """Fit the dominant plane in view; once calibrated, compare it with the table height.

    A calibration that disagrees with what the depth camera sees right now
    (camera bumped, table moved) shows up here as a height or tilt error.
    """
    pin = depth_camera.Depth()
    intrinsics = depth_camera.Intrinsics()
    if pin is None or intrinsics is None:
        return {"ok": False, "error": "The depth camera is not streaming."}
    model = calibration.camera_model()
    # camera_check: the drift check /locate runs (the desk plane against the calibration's
    # baseline, then the gripper tape; with no calibrated desk in view, the gripper tape through
    # every joint), with the same fields; camera_verdict says it in a word (CameraDrift.Verdict).
    # The other fields describe the dominant plane in view, kept for the tools that read them.
    jpeg = depth_camera.Jpeg(pin["seq"])
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR) if jpeg else None
    camera_check = CameraDrift.CheckCapture(pin["depth_mm"], intrinsics, model, pin["seq"], image,
                                            controller.CaptureArmPose(pin["time"], RobotReference.ReferenceRaw(model)))
    # A desk re-measured after a cart move is reported, never saved: only /locate writes the calibration.
    if CameraDrift.TakeRemeasuredReference(camera_check) is not None:
        camera_check["desk_saved"] = False
    # Nor is a verified capture's basket rim recorded here (RobotReference.RecordRim): only /locate records it.
    if RobotReference.TakeRimRecord(camera_check) is not None:
        camera_check["rim_recorded"] = False
    return DepthGeometry.CheckPlane(pin["depth_mm"], intrinsics, model) | {
        "seq": pin["seq"], "camera_verdict": CameraDrift.Verdict(camera_check), "camera_check": camera_check}


def CapturePath(Kind: str, Extension: str, Partners: tuple[str, ...] = (), Now: float | None = None) -> Path:
    """captures/<date>/HHMMSS_mmm_<kind>.<ext>, created empty and exclusively (with any partner files of the same
    name, a clip's .json): a second capture in the same millisecond gets HHMMSS_mmm-1_<kind> instead of overwriting
    the first, as the recorder's segments did (audit 2 M5). The clock is read once; the second and the milliseconds
    came from two reads before. The captures folder follows SO101_CAPTURES_ROOT, as the session record does (tests).
    These names are what the manual video prune matches (VideoRetention.py, Prune.py)."""
    Now = time.time() if Now is None else Now
    Day = SessionLog.CapturesRoot() / time.strftime("%Y-%m-%d", time.localtime(Now))
    Day.mkdir(parents=True, exist_ok=True)
    Base = time.strftime("%H%M%S", time.localtime(Now)) + f"_{int(Now * 1000) % 1000:03d}"
    for Count in range(1000):
        Stem = f"{Base}{f'-{Count}' if Count else ''}_{Kind}"
        Made: list[Path] = []
        try:
            for Name in (f"{Stem}.{Extension}", *(f"{Stem}.{Partner}" for Partner in Partners)):
                os.close(os.open(Day / Name, os.O_CREAT | os.O_EXCL | os.O_WRONLY))
                Made.append(Day / Name)
            return Day / f"{Stem}.{Extension}"
        except FileExistsError:
            for Path_ in Made:  # ours, made just above
                Path_.unlink(missing_ok=True)
    raise OSError(f"no free capture name for {Base}_{Kind} in {Day}")


@app.post("/captures/video")
async def save_capture_video(request: Request) -> dict[str, Any]:
    """Archive a task recording to captures/YYYY-MM-DD/HHMMSS_mmm_task.webm.

    The web app records the webcam with MediaRecorder for the life of an AI
    task and posts the raw .webm bytes here when the task ends. Query params
    (task, reason, duration_s, started_at) are written to a sidecar .json so the
    clip can be matched to what was asked. The AI never sees these clips. Like
    the session video they are kept for good (only Prune.py, by hand, removes any).
    """
    body = await request.body()
    if not body:
        return {"ok": False, "error": "Empty video body."}
    content_type = request.headers.get("content-type", "")
    ext = "webm" if "webm" in content_type else "mp4" if "mp4" in content_type else "bin"
    try:
        path = CapturePath("task", ext, ("json",))
        stem = path.stem
        day_dir = path.parent
        path.write_bytes(body)
        meta = {
            "task": request.query_params.get("task", ""),
            "reason": request.query_params.get("reason", ""),
            "duration_s": request.query_params.get("duration_s", ""),
            "started_at": request.query_params.get("started_at", ""),
            "bytes": len(body),
            "content_type": content_type,
        }
        (day_dir / f"{stem}.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        return {"ok": True, "path": str(path), "bytes": len(body)}
    except OSError as exc:
        return {"ok": False, "error": str(exc)}


@app.post("/captures")
def save_capture(payload: dict[str, Any]) -> dict[str, Any]:
    """Archive a workspace photo to captures/YYYY-MM-DD/HHMMSS_mmm_<kind>.jpg.

    The web app sends the same frame the AI sees. When `mirrored` is true (the
    capture was horizontally flipped to match the arm frame), it is flipped
    back before saving so the archive shows the desk in natural orientation.
    Beside it, HHMMSS_mmm_<kind>.json: every arm's joints and tool point at the
    capture (CaptureState.py; the page's joint reading taken with the frame,
    `arm_state`, for its arm), so training can ask where the gripper was.
    """
    image = payload.get("image")
    if not isinstance(image, str) or not image.startswith("data:"):
        return {"ok": False, "error": "Payload must include a data-URL image."}
    kind = str(payload.get("kind") or "capture")
    kind = "".join(ch for ch in kind if ch.isalnum() or ch in "-_")[:24] or "capture"
    try:
        _, b64 = image.split(",", 1)
        buffer = np.frombuffer(base64.b64decode(b64), dtype=np.uint8)
        decoded = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
        if decoded is None:
            return {"ok": False, "error": "Could not decode the image."}
        if bool(payload.get("mirrored")):
            decoded = cv2.flip(decoded, 1)
        path = CapturePath(kind, "jpg", Partners=("json",))
        cv2.imwrite(str(path), decoded, [cv2.IMWRITE_JPEG_QUALITY, 90])
        State = CaptureState.Write(path.with_suffix(".json"), ArmControllers(), payload.get("arm_state"), kind,
                                   bool(payload.get("mirrored")))
        return {"ok": True, "path": str(path), "state": str(path.with_suffix(".json")), "state_error": State.get("error")}
    except (ValueError, OSError, cv2.error) as exc:
        return {"ok": False, "error": str(exc)}


async def AuthenticateSocket(Socket: WebSocket) -> str | None:
    """Another device's /ws (RemoteAccess rule 3): its first message must be {"type": "auth", "password": ...}, sent
    within RemoteAccess.AuthWaitS, before it gets any state. Answers {"type": "access", "ok": ...} either way; returns
    "password", or None after closing it (4401 password missing or wrong, 4403 remote access off, 4429 locked out)."""
    Client, Key = RemoteAccess.ClientName(Socket.client.host if Socket.client else "",
                                          {Name.lower(): Value for Name, Value in Socket.headers.items()})
    Password = None
    try:
        Message = json.loads(await asyncio.wait_for(Socket.receive_text(), timeout=RemoteAccess.AuthWaitS))
        if isinstance(Message, dict) and Message.get("type") == "auth" and isinstance(Message.get("password"), str):
            Password = Message["password"]
    except WebSocketDisconnect:
        return None
    except (asyncio.TimeoutError, ValueError, KeyError, TypeError, RuntimeError):
        pass  # nothing usable came: refused below as a missing password
    Ok, Code = await asyncio.to_thread(RemoteAccess.CheckPassword, Password, Key)
    try:
        if Ok:
            RemoteAccess.Note("let in", Client, "password", "WebSocket /ws")
            await Socket.send_json({"type": "access", "ok": True, "access": "password", "text": "Arm password accepted"})
            return "password"
        RemoteAccess.Note("refused", Client, Code, "WebSocket /ws")
        await Socket.send_json({"type": "access", "ok": False, "access": Code, "text": RemoteAccess.Refusals[Code][1]})
        await Socket.close(code=RemoteAccess.CloseCodes[Code], reason=Code)
    except (WebSocketDisconnect, RuntimeError):
        pass
    return None


@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket) -> None:
    # Who this is (RemoteAccess.Middleware): this PC ("local"), another device that already gave the password in a
    # header ("password", programs), or another device's page, which gives it as its first message ("pending").
    Access = websocket.scope.get(RemoteAccess.AccessKey, "pending")
    await websocket.accept()
    if Access not in ("local", "password"):
        Access = await AuthenticateSocket(websocket)
        if Access is None:
            return
    # Commands run one at a time on their own task, answered in order, while this loop
    # keeps sending state. It used to wait for each command, so a client got no state
    # while its send_ik planned (7-9 s on 2026-09-28) and took the frozen, pre-motion
    # pose for "arrived".
    SendLock = asyncio.Lock()
    # This connection's id: a hand-guiding session it starts is its own, kept going by its heartbeats.
    ConnectionId = uuid.uuid4().hex

    async def Send(Message: dict[str, Any]) -> None:
        async with SendLock:
            await websocket.send_json(Message)

    async def RunCommands() -> None:
        while True:
            Generation, Message = await Commands.get()
            if Generation != PreemptGeneration():
                # Queued before a Stop, Hold, Coast, disconnect or emergency stop (from any connection): never run.
                await Send({"type": "status", "ok": False, "text": f"{str(Message.get('type', 'command')).replace('_', ' ')} not run: "
                                                                    "Stop, Hold or Coast was pressed after it was sent"})
                continue
            ok, text = await asyncio.to_thread(RunQueuedCommand, Message, Generation, Access, ConnectionId)
            await Send({"type": "status", "ok": ok, "text": text, **ArmTag(Message)})
            await Send(await asyncio.to_thread(StateMessage))

    Commands: asyncio.Queue = asyncio.Queue()
    await Send(await asyncio.to_thread(StateMessage))
    Worker = asyncio.create_task(RunCommands())
    try:
        while True:
            if Worker.done():
                Worker.result()  # the command task failed: end this connection as a failed command used to
            try:
                raw = await asyncio.wait_for(websocket.receive_text(), timeout=BRIDGE_FRAME_S)
            except asyncio.TimeoutError:
                # The control loop runs in its own thread (ControlLoop); this
                # client only needs the latest state.
                await Send(await asyncio.to_thread(StateMessage))
                continue

            try:
                message = json.loads(raw)
            except json.JSONDecodeError:
                await Send({"type": "status", "ok": False, "text": "Unreadable bridge command"})
                continue
            if not isinstance(message, dict):
                await Send({"type": "status", "ok": False, "text": "Bridge command must be an object"})
                continue
            # A page that sends its password anyway (another device, again), or this PC's: already in.
            if message.get("type") == "auth":
                await Send({"type": "access", "ok": True, "access": Access, "text": "Already let in"})
                continue
            # The page that started hand guiding says it is still there (every 0.5 s); no answer, no queue.
            if message.get("type") == "hand_guide_heartbeat":
                Beat = getattr(controller, "HandGuideHeartbeat", None)
                if Beat is not None:
                    Beat(ConnectionId)
                continue

            # Emergency stop never waits behind a queued or planning command. It is a deliberate disconnect: no page
            # connects the arm again by itself until someone presses Connect.
            if message.get("type") == "emergency_stop":
                BumpPreemptGeneration()
                controller.SetDisconnectIntent(True, Access, Keep=False)
                # Every arm, whichever arm's panel sent it (EmergencyStopAll).
                ok, text = await asyncio.to_thread(EmergencyStopAll if SecondArms else controller.emergency_stop)
                await Send({"type": "status", "ok": ok, "text": text})
                await Send(StateMessage())
                await asyncio.to_thread(controller.KeepDisconnectIntent)  # on disk only once the torque is off
                await websocket.close(code=1000, reason="Emergency shutoff")
                return
            # Nor do Stop, Hold, Coast and disconnect (Preempts): they run now, the commands queued before them are
            # dropped, and a route still planning ends at its next check (its snapshot sees the motion epoch move on).
            # The preempt generation is the bridge's: a Stop on one arm drops what was queued for the other too.
            if Preempts(message):
                BumpPreemptGeneration()
                ok, text = await asyncio.to_thread(RunArmCommand, message, Access)
                await Send({"type": "status", "ok": ok, "text": text, **ArmTag(message)})
                await Send(await asyncio.to_thread(StateMessage))
                continue

            Commands.put_nowait((PreemptGeneration(), message))
    except WebSocketDisconnect:
        return
    finally:
        Worker.cancel()
        Closed = getattr(controller, "HandGuidePageClosed", None)  # (test doubles of the controller have none)
        if Closed is not None:
            Closed(ConnectionId)
