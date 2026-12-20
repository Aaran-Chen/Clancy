"""Full task check-ins as training rows, labelled automatically (TrainingCache/eval/compare-2026-12-03/results.md): every
recorded check-in whose last message gives a NEXT STEP TO COPY (the app's own planned motion) becomes one row with the
app's exact request (system prompt, history, the two images) and the reply the app asked for: task_status "continue"
with that motion_proposal copied. When the recorded reply already did that (TaskReplay.Agrees), it is kept as it was
(as one line of JSON); otherwise its action_line / response_to_user are replaced and the step is copied in.

Rows are 7-14k tokens, so they need cutoff_len about 12288 (round 1 used 2048): runs/pointer-27b-r2.yaml takes them only
if the memory probe (launch/probe-r2-long.cmd) fits under the VRAM cap. Earlier turns of the history are context only
(mask_history: true in the recipe), so a recorded ask in the history is never trained on.

Held out: ClancyData.Split's test days, 2026-12-02 and 2026-12-03 (the comparison replays those check-ins), and days
before 2026-11-01 (an older app prompt).

  python CheckinRows.py export --out <folder> [--captures <folder>] [--max-tokens 11800]
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Any

import ClancyData

Harness = Path(__file__).resolve().parents[2] / "TrainingCache" / "eval" / "compare-2026-12-03"
Tokenizer = Path(__file__).resolve().parents[2] / "TrainingCache" / "models" / "Qwen3.8-27B"
ExcludeDays = {"2026-12-02", "2026-12-03"}
FirstDay = "2026-11-01"
ImageTokens = 260   # a 1280x720 frame under image_max_pixels 262144: about 21 x 12 merged patches


def _Harness():
    sys.path.insert(0, str(Harness))
    import Common
    import TaskReplay
    return Common, TaskReplay


def Conversation(Request: dict[str, Any], Record: Path) -> tuple[list[dict[str, str]], list[str]] | None:
    """The app's messages as alternating ShareGPT turns ("<image>" where each image was), with the image files."""
    Turns: list[dict[str, str]] = []
    Images: list[str] = []
    for Message in Request.get("messages") or []:
        Role = Message.get("role")
        Text = str(Message.get("content") or "")
        for Image in Message.get("images") or []:
            if not (isinstance(Image, dict) and Image.get("image_file") and (Record / Image["image_file"]).is_file()):
                return None
            Images.append(str(Record / Image["image_file"]))
            Text = (Text + "\n" if Text else "") + "<image>"
        if Role not in ("system", "user", "assistant") or not Text:
            continue
        if Turns and Turns[-1]["role"] == Role:
            Turns[-1]["content"] += "\n" + Text
        else:
            Turns.append({"role": Role, "content": Text})
    Body = Turns[1:] if Turns and Turns[0]["role"] == "system" else Turns
    if not Body or Body[0]["role"] != "user" or Body[-1]["role"] != "user" or any(A["role"] == B["role"] for A, B in zip(Body, Body[1:])):
        return None
    return Turns, Images


def Target(Reply: str, Plan: dict[str, Any], Agrees: bool, Common) -> str:
    Parsed = Common.ParseReply(Reply)["parsed"] or {}
    if Agrees:
        return json.dumps(Parsed, ensure_ascii=False)
    Out = {"action_line": "Taking the app's next step", "response_to_user": "Taking the next step the app planned for the arm as it is now.",
           "task_status": "continue", "motion_proposal": Plan}
    if isinstance(Parsed.get("target_estimate_cm"), dict):
        Out["target_estimate_cm"] = Parsed["target_estimate_cm"]
    return json.dumps(Out, ensure_ascii=False)


def Rows(Root: Path, MaxTokens: int) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    Common, TaskReplay = _Harness()
    from transformers import AutoTokenizer
    Counter = AutoTokenizer.from_pretrained(str(Tokenizer))
    Out, Skipped = [], {"too_long": 0, "bad_turns": 0, "ask_step": 0}
    for Folder in sorted(Item for Item in Root.iterdir() if re.fullmatch(r"\d{4}-\d\d-\d\d", Item.name)):
        Day = Folder.name
        if Day < FirstDay or Day in ExcludeDays or ClancyData.Split(Day) == "test" or not (Folder / "recording" / "ai.jsonl").exists():
            continue
        for Row in Common.Checkins(Day):
            Request = Row["request"]
            Users = [Message["content"] for Message in Request["messages"] if Message["role"] == "user" and Message.get("content")]
            Plan = TaskReplay.PlannedStep(Users[-1]) if Users else None
            if not Plan:
                continue
            Reply = Row["reply"]["message"]["content"]
            Judged = TaskReplay.Judge(Row, Reply)
            Made = Conversation(Request, Folder / "recording")
            if Made is None:
                Skipped["bad_turns"] += 1
                continue
            Turns, Images = Made
            Answer = Target(Reply, Plan, bool(Judged.get("agrees")), Common)
            Tokens = sum(len(Counter(Turn["content"])["input_ids"]) for Turn in Turns) + len(Counter(Answer)["input_ids"]) + ImageTokens * len(Images) + 12 * len(Turns)
            if Tokens > MaxTokens:
                Skipped["too_long"] += 1
                continue
            Out.append({"messages": [*Turns, {"role": "assistant", "content": Answer}], "images": Images, "source": "clancy-checkins", "day": Day,
                        "time": Row.get("time"), "recorded_agrees": bool(Judged.get("agrees")), "tokens": Tokens})
    return Out, Skipped


def Export(Out: Path, Captures: Path | None, MaxTokens: int) -> dict[str, Any]:
    Out = Path(Out)
    Out.mkdir(parents=True, exist_ok=True)
    Made, Skipped = Rows(Path(Captures or ClancyData.CapturesRoot()), MaxTokens)
    with open(Out / "train.jsonl", "w", encoding="utf-8") as File:
        File.writelines(json.dumps(Row, ensure_ascii=False) + "\n" for Row in Made)
    Tokens = sorted(Row["tokens"] for Row in Made)
    Summary = {"out": str(Out), "rows": len(Made), "days": sorted({Row["day"] for Row in Made}), "recorded_agrees": sum(Row["recorded_agrees"] for Row in Made),
               "tokens_median": Tokens[len(Tokens) // 2] if Tokens else None, "tokens_max": Tokens[-1] if Tokens else None, "skipped": Skipped,
               "max_tokens": MaxTokens, "held_out": f"ClancyData.Split test days, {sorted(ExcludeDays)}, days before {FirstDay}"}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--out", type=Path, required=True)
    Make.add_argument("--captures", type=Path, default=None)
    Make.add_argument("--max-tokens", type=int, default=11800)
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Export(Args.out, Args.captures, Args.max_tokens), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
