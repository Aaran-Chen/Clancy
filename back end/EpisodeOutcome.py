"""Each training-data episode's outcome, labelled automatically from what the app and the bridge already detect.

Aaran collects no data by hand (2026-11-17: "the entire point of me using an LLM is to not do data collection"): no
demos, no labelling. So every episode's label comes from detection that already runs during normal use:
  - how the task ended (the app's task_end source, App.tsx EndAiTask / RecordTaskEnd): "app_done" is the app finishing
    a grab itself after the GRASP PLAN's lift with the jaws holding the object (lib/AppPlannedSteps.ts), the strongest
    success there is; a fault, a timeout, a step limit or a refusal is a failure; Stop, a new task or Manual mode is an
    interruption, judged neither way;
  - the re-home retries (lib/GraspRetry.ts DetectGraspFailure, recorded as grasp_retry events): every failed attempt
    with its kind (closed_on_nothing, lift_empty, object_moved, overshoot, no_progress), and "stopped" when the last
    retry failed too;
  - the bridge: the gripper's grasp hold (it closed on something and squeezes it) at the end, and motion faults or
    protection trips during the episode.
The optional thumbs up or down in Settings (DatasetRecorder.Feedback) is kept beside the label, never asked for, and
nothing depends on it: Label never reads it.

Label(...) -> {"label": "success" | "failure" | "interrupted" | "unknown" | "demo", "strength": "strong" | "weak" |
None, "why", "end_source", "end_reason", "failed_attempts", "failure_kinds", "rehomes", "evidence",
"by": "auto", "rules": RulesVersion}. Manual jogs and hand guiding are "demo" (no task to succeed at).
"""

from __future__ import annotations

from typing import Any

RulesVersion = "auto-label-v1"
# How a task ended (lib/AiTaskLoop.ts TaskEndSource), read as an outcome.
SuccessSources = {"app_done": "strong"}
ClaimedSources = {"model_done"}
FailureSources = {"motion_fault", "emergency_stop", "step_limit", "timeout", "error", "motion_timeout",
                  "motion_not_started", "camera_gate", "bridge_refused", "block", "not_ready", "empty_close"}
InterruptedSources = {"stop_task", "stop_and_hold", "new_task", "manual_mode", "disconnect", "context_reset",
                      "self_calibration", "configuration_change", "chain_interrupted", "arm_moving", "app"}
UnknownSources = {"model_ask", "model_no_motion"}


def _Type(Event: dict[str, Any]) -> str:
    return str(Event.get("type") or Event.get("event") or "")


def Label(Kind: str, Events: list[dict[str, Any]], EndReason: str | None = None,
          Bridge: dict[str, Any] | None = None) -> dict[str, Any]:
    """The automatic outcome of one episode. Events are the app's (POST /dataset/event: recordSessionEvent's records,
    "type" first) and the bridge's own; Bridge is what the bridge saw: {"grasp_hold_at_end": bool | None,
    "motion_faults": int, "protection_trips": int}."""
    Bridge = Bridge or {}
    Ends = [Event for Event in Events if _Type(Event) == "task_end"]
    End = Ends[-1] if Ends else {}
    Source = str(End.get("source") or "") or None
    Reason = End.get("reason") or EndReason
    Retries = [Event for Event in Events if _Type(Event) == "grasp_retry"]
    Failed = [Event for Event in Retries if Event.get("phase") in ("failed", "stopped")]
    Stopped = any(Event.get("phase") == "stopped" for Event in Retries)
    Rehomes = max([int(Event.get("rehomes") or 0) for Event in Retries] + [0])
    # The app's own "kind" (closed_on_nothing, ...); the session record (ai.jsonl) keeps it as event_kind, its "kind"
    # being the record's ("app").
    Kinds = [str(Event.get("event_kind") or Event.get("kind")) for Event in Failed
             if (Event.get("event_kind") or Event.get("kind")) not in (None, "", "app")]
    Held = Bridge.get("grasp_hold_at_end")
    Faults = int(Bridge.get("motion_faults") or 0) + int(Bridge.get("protection_trips") or 0)
    Evidence = {"grasp_hold_at_end": Held, "faults": Faults, "retry_stopped": Stopped,
                "proposals_approved": sum(1 for Event in Events if _Type(Event) == "approve"),
                "bridge_refusals": sum(1 for Event in Events if _Type(Event) in ("bridge_refused", "approve_refused"))}
    Out = {"end_source": Source, "end_reason": Reason, "failed_attempts": len(Failed), "failure_kinds": Kinds, "rehomes": Rehomes, "evidence": Evidence,
           "by": "auto", "rules": RulesVersion}

    def Result(Name: str, Strength: str | None, Why: str) -> dict[str, Any]:
        return {"label": Name, "strength": Strength, "why": Why, **Out}

    if Kind != "ai_task":
        return Result("demo", None, f"a {Kind.replace('_', ' ')} episode: motion without an AI task (no success to judge)")
    if Stopped:
        return Result("failure", "strong", f"every grasp retry failed ({', '.join(Kinds) or 'no kind recorded'})")
    if Source in SuccessSources:
        return Result("success", SuccessSources[Source], "the app finished the grasp: the lift is done with the jaws holding it")
    if Faults and Source not in InterruptedSources:
        return Result("failure", "strong", f"the bridge recorded {Faults} motion fault(s) or protection trip(s)")
    if Source in FailureSources:
        return Result("failure", "strong" if Source != "block" else "weak", f"the task ended by {Source.replace('_', ' ')}")
    if Source in ClaimedSources:
        if Held:
            return Result("success", "weak", "the AI reported the task done with the gripper holding an object")
        if Failed:
            return Result("success", "weak", f"the AI reported the task done after {len(Failed)} failed attempt(s)")
        return Result("success", "weak", "the AI reported the task done (no grasp evidence either way)")
    if Source in InterruptedSources:
        return Result("interrupted", None, f"the task was ended by {Source.replace('_', ' ')} before it finished")
    if Source in UnknownSources:
        return Result("unknown", None, "the AI asked for input or proposed no motion")
    if not Ends:
        return Result("unknown", None, f"no task end was recorded ({EndReason or 'the episode was cut'})")
    return Result("unknown", None, f"an end this version does not judge ({Source})")
