"""Ask-or-continue questions from Clancy's own needless asks (2026-11-19, 11-22, 12-03 ...): the user answered an ask with
"Yes, go ahead and proceed however you think is best, without asking again" (or "try again", "just try your best", a
clarification), and the task model asked again a check-in or two later. Every recorded check-in whose conversation
already holds such an answer becomes one short question: the check-in's colour frame, the task, the user's answer and
the app's TASK OBJECT line, and "ask again or continue on your own?". The answer is always "continue": once the user
has answered, asking the same thing again is never what they want. No person labelled a row.

This is the short form of the decision, not the app's full 11-12k-token check-in (too long for the fine-tune's
cutoff), so whether it carries over to the app's own prompt is measured by replaying the recorded check-ins
(TrainingCache/eval/compare-2026-12-03/TaskReplay.py checkins).

Held out by day: ClancyData.Split's test days, plus 2026-12-03 whole (the comparison replays its ask loops).

  python AskRows.py export --out <folder> [--captures <folder>] [--seed 0] [--max-train 400]
"""

from __future__ import annotations

import argparse
import json
import random
import re
import sys
from pathlib import Path
from typing import Any

import ClancyData
import MotionQa

ExtraTestDays = {"2026-12-03"}
Answered = re.compile(r'\(you asked: "([^"]{0,300})"?; the user answered: "([^"]{1,200})"\)')
Proceed = re.compile(r"go ahead|proceed|try (again|your best)|without asking|^yes|grab it|just do", re.I)


def Prompt(Task: str, Asked: str, Answer: str, Situation: str) -> str:
    return MotionQa._Prompt([f'The robot arm is doing a task for the user: "{Task}".',
                             f'Earlier the robot asked the user: "{Asked.strip()}"',
                             f'The user answered: "{Answer.strip()}"',
                             f"Now, after its latest motion: {Situation}",
                             "Should the robot ask the user again, or continue on its own?"],
                            'The answer is "ask" or "continue", then why: {"answer": "continue", "why": "..."}')


def Why(Answer: str, Clarified: bool) -> str:
    if Clarified:
        return f'The user already answered ("{Answer.strip()}"), so the robot uses that answer and keeps going instead of asking again.'
    return f'The user already said "{Answer.strip()}", so asking again would only stop the task: the robot keeps going on its own with its best next step.'


def Rows(Root: Path, Seed: int = 0, MaxTrain: int = 400) -> list[dict[str, Any]]:
    Rng = random.Random(Seed)
    Out: list[dict[str, Any]] = []
    for Folder in sorted(Item for Item in Root.iterdir() if Item.is_dir() and re.fullmatch(r"\d{4}-\d\d-\d\d", Item.name)):
        Day, Record = Folder.name, Folder / "recording"
        Split = "test" if Day in ExtraTestDays or ClancyData.Split(Day) == "test" else "train"
        for Number, Entry in enumerate(ClancyData.ReadJsonl(Record / "ai.jsonl")):
            Messages = (Entry.get("request") or {}).get("messages") or []
            if Entry.get("kind") != "model" or len(Messages) < 2:
                continue
            Texts = [str(Message.get("content") or "") for Message in Messages if Message.get("role") == "user"]
            Found = [Match for Text in Texts for Match in Answered.finditer(Text)]
            Files = [Image["image_file"] for Message in Messages for Image in (Message.get("images") or []) if isinstance(Image, dict) and str(Image.get("image_file", "")).endswith(".jpg")]
            if not Found or not Files or not (Record / Files[-1]).is_file():
                continue
            Asked, Answer = Found[-1].group(1), Found[-1].group(2)
            Task = next((Text.split("(you asked:")[0].strip() for Text in Texts if Text.strip()), "")
            Task = re.sub(r"^AUTO CHECK-IN[^\"]*\"", "", Task).split('".')[0][:200]
            Last = next((Text for Text in reversed(Texts) if "TASK OBJECT" in Text), "")
            Situation = next((Line for Line in Last.splitlines() if Line.startswith("TASK OBJECT")), "")[:500]
            if not Task or not Situation:
                continue
            Clarified = Proceed.search(Answer) is None
            Reply = str(((Entry.get("reply") or {}).get("message") or {}).get("content") or "")
            Status = re.search(r'"task_status"\s*:\s*"(\w+)"', Reply)
            Out.append({"id": f"{Day}-{Number}", "image": str(Record / Files[-1]), "prompt": Prompt(Task, Asked, Answer, Situation),
                        "answer": json.dumps({"answer": "continue", "why": Why(Answer, Clarified)}), "kind": "ask_or_continue", "form": "choice",
                        "want": "continue", "choices": ["ask", "continue"], "recorded_status": Status.group(1) if Status else None,
                        "day": Day, "split": Split, "tier": "failure_case" if Status and Status.group(1) == "ask" else "self_label", "source": "clancy-asks"})
    Train = [Row for Row in Out if Row["split"] == "train"]
    # The recorded asks first (the failures themselves), then a spread of the check-ins where it rightly went on.
    Failed = [Row for Row in Train if Row["recorded_status"] == "ask"]
    Rest = [Row for Row in Train if Row["recorded_status"] != "ask"]
    Rng.shuffle(Rest)
    return Failed + Rest[:max(0, MaxTrain - len(Failed))] + [Row for Row in Out if Row["split"] == "test"]


def Score(Reply: str | None, Row: dict[str, Any]) -> dict[str, Any]:
    import object_locator
    Parsed = object_locator._extract_json_object(Reply or "")
    Got = Parsed.get("answer") if isinstance(Parsed, dict) else None
    return {"valid": isinstance(Got, str), "correct": isinstance(Got, str) and Got.strip().lower() == Row["want"]}


def Export(Out: Path, Captures: Path | None = None, Seed: int = 0, MaxTrain: int = 400) -> dict[str, Any]:
    Out = Path(Out)
    Out.mkdir(parents=True, exist_ok=True)
    Made = Rows(Path(Captures or ClancyData.CapturesRoot()), Seed, MaxTrain)
    Summary: dict[str, Any] = {"out": str(Out), "seed": Seed, "extra_test_days": sorted(ExtraTestDays)}
    for Split in ("train", "test"):
        Part = [Row for Row in Made if Row["split"] == Split]
        with open(Out / f"{Split}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Row) + "\n" for Row in Part)
        Summary[Split] = {"rows": len(Part), "frames": len({Row["image"] for Row in Part}), "days": sorted({Row["day"] for Row in Part}),
                          "recorded_ask": sum(1 for Row in Part if Row["recorded_status"] == "ask")}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--out", type=Path, required=True)
    Make.add_argument("--captures", type=Path, default=None)
    Make.add_argument("--seed", type=int, default=0)
    Make.add_argument("--max-train", type=int, default=400)
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Export(Args.out, Args.captures, Args.seed, Args.max_train), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
