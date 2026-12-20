"""Questions from the open SO-100/SO-101 LeRobot datasets the VLA work already downloaded (TrainingCache/vla/datasets,
all Apache-2.0), in MotionQa's row format and scored by MotionQa.Score (TrainingCache/ROUND2.md, part b). They are
teleoperated demonstrations that end in success, with no camera calibration, so only what the frames and the gripper
joint say by themselves is asked:

  progress    how far through the task this frame is (frame / episode length)
  task_done   the last frames (yes) against frames from the first half (no)
  next_step   "close the gripper" / "open the gripper", from a frame 0.4 s before the gripper joint closes or opens
  which_task  the episode's task among three of its dataset's (only for sets with three or more tasks)

One scene camera per row (up / overhead / top, never the wrist). Every tenth episode of a dataset is held out (test).
Reads the datasets only; writes rows and the decoded frames.

  python LeRobotQa.py export --out <folder> [--datasets <TrainingCache/vla/datasets>] [--per-dataset 250] [--seed 0]
"""

from __future__ import annotations

import argparse
import json
import random
import sys
from pathlib import Path
from typing import Any

import ClancyData  # noqa: F401  (puts back end on the path)
import MotionQa

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
Skip = ("clancy__routes", "SO-101-robot-learning__so101_pick_place")   # Clancy's own (MotionQa has it); 0 episodes in its metadata
SceneCameras = ("observation.images.up", "observation.images.overhead", "observation.images.top", "observation.images.general")
LeadS, EventDrop, EventWindowS, QuietS = 0.4, 12.0, 0.5, 1.5   # the gripper joint is 0-100: a change this big within the window is an event
Shares = {"progress": 0.4, "task_done": 0.2, "next_step": 0.25, "which_task": 0.15}


def TaskPrompt(Choices: list[str]) -> str:
    Listed = "; ".join(f'"{Choice}"' for Choice in Choices)
    return MotionQa._Prompt([f"The robot arm in the image is partway through one of these tasks: {Listed}.", "Which task is it doing?"],
                            'The answer is one of the tasks, word for word: {"answer": "task"}')


def Episodes(Folder: Path) -> list[dict[str, Any]]:
    import pandas as pd
    Files = sorted((Folder / "meta" / "episodes").rglob("*.parquet"))
    Frame = pd.concat([pd.read_parquet(File, columns=None) for File in Files]) if Files else None
    Out = []
    for Item in (Frame.to_dict("records") if Frame is not None else []):
        Camera = next((Name for Name in SceneCameras if f"videos/{Name}/from_timestamp" in Item and Item[f"videos/{Name}/chunk_index"] == Item[f"videos/{Name}/chunk_index"]), None)
        Tasks = [str(Task) for Task in (Item.get("tasks") if Item.get("tasks") is not None else [])]
        if Camera is None or not Tasks or int(Item["length"]) < 60:
            continue
        Out.append({"episode": int(Item["episode_index"]), "length": int(Item["length"]), "task": Tasks[0], "camera": Camera,
                    "chunk": int(Item[f"videos/{Camera}/chunk_index"]), "file": int(Item[f"videos/{Camera}/file_index"]),
                    "from_s": float(Item[f"videos/{Camera}/from_timestamp"]),
                    "data": (int(Item["data/chunk_index"]), int(Item["data/file_index"]), int(Item["dataset_from_index"]), int(Item["dataset_to_index"]))})
    return Out


def GripperEvents(Gripper: list[float], Fps: float) -> list[tuple[int, str]]:
    """(frame, "close the gripper" | "open the gripper") where the joint moves EventDrop within EventWindowS, one per move."""
    Window, Events, Last = max(1, int(EventWindowS * Fps)), [], -10 ** 9
    for Index in range(len(Gripper) - Window):
        Change = Gripper[Index + Window] - Gripper[Index]
        if abs(Change) >= EventDrop and Index - Last > QuietS * Fps:
            Events.append((Index, "close the gripper" if Change < 0 else "open the gripper"))
            Last = Index
    return Events


class Frames:
    """Decoded video frames written as JPEGs, one open video at a time."""

    def __init__(Self, Out: Path) -> None:
        Self.Out, Self.Path, Self.Video = Out, None, None
        Out.mkdir(parents=True, exist_ok=True)

    def Get(Self, Dataset: str, Folder: Path, Info: dict[str, Any], Episode: dict[str, Any], Frame: int) -> str | None:
        import cv2
        Target = Self.Out / f"{Dataset}-e{Episode['episode']:04d}-f{Frame:05d}.jpg"
        if Target.exists():
            return str(Target)
        File = Folder / Info["video_path"].format(video_key=Episode["camera"], chunk_index=Episode["chunk"], file_index=Episode["file"])
        if Self.Path != File:
            Self.Video, Self.Path = cv2.VideoCapture(str(File)), File
        Self.Video.set(cv2.CAP_PROP_POS_MSEC, (Episode["from_s"] + Frame / float(Info["fps"])) * 1000.0)
        Ok, Image = Self.Video.read()
        if not Ok or Image is None or Image.mean() < 3:
            return None
        cv2.imwrite(str(Target), Image, [cv2.IMWRITE_JPEG_QUALITY, 90])
        return str(Target)


def DatasetRows(Folder: Path, Store: Frames, PerDataset: int, Rng: random.Random) -> list[dict[str, Any]]:
    import pandas as pd
    Name = Folder.name
    Info = json.loads((Folder / "meta" / "info.json").read_text(encoding="utf-8"))
    Fps = float(Info["fps"])
    Every = Episodes(Folder)
    if not Every:
        return []
    AllTasks = sorted({Episode["task"] for Episode in Every})
    Rng.shuffle(Every)
    Rows: list[dict[str, Any]] = []
    Tables: dict[str, Any] = {}

    def Add(Episode: dict[str, Any], Frame: int, Kind: str, Prompt: str, Want: Any, Form: str, **Extra: Any) -> None:
        Image = Store.Get(Name, Folder, Info, Episode, Frame)
        if Image is None:
            return
        Rows.append({"id": f"{Name}-e{Episode['episode']}-f{Frame}-{Kind}", "image": Image, "prompt": Prompt, "answer": json.dumps({"answer": Want}),
                     "kind": Kind, "form": Form, "want": Want, "split": "test" if Episode["episode"] % 10 == 9 else "train", "tier": "open_dataset",
                     "source": "lerobot-community", "dataset": Name, "episode": Episode["episode"], "task": Episode["task"], **Extra})

    Wanted = {Kind: int(PerDataset * Share) for Kind, Share in Shares.items()}
    Counts = {Kind: 0 for Kind in Shares}
    for Round in range(6):   # several passes over the episodes, a few rows from each, until the dataset's share is met
        for Episode in Every:
            if all(Counts[Kind] >= Wanted[Kind] or (Kind == "which_task" and len(AllTasks) < 3) for Kind in Shares):
                break
            Length, Task = Episode["length"], Episode["task"]
            Before = len(Rows)
            if Counts["progress"] < Wanted["progress"]:
                Frame = Rng.randrange(int(0.03 * Length), int(0.97 * Length))
                Add(Episode, Frame, "progress", MotionQa.ProgressPrompt(Task), round(Frame / Length, 2), "fraction")
                Counts["progress"] += len(Rows) - Before
            Before = len(Rows)
            if Counts["task_done"] < Wanted["task_done"]:
                Done = Rng.random() < 0.5
                Frame = Length - 1 - Rng.randrange(0, max(1, int(0.03 * Length))) if Done else Rng.randrange(int(0.05 * Length), int(0.5 * Length))
                Add(Episode, Frame, "task_done", MotionQa.DonePrompt(Task), "yes" if Done else "no", "yesno")
                Counts["task_done"] += len(Rows) - Before
            Before = len(Rows)
            if Counts["next_step"] < Wanted["next_step"]:
                if "all" not in Tables:   # every data file of the dataset once: the episode metadata's file index is not always right
                    Tables["all"] = pd.concat([pd.read_parquet(File, columns=["observation.state", "episode_index"]) for File in sorted((Folder / "data").rglob("*.parquet"))])
                States = Tables["all"][Tables["all"]["episode_index"] == Episode["episode"]]["observation.state"]
                Events = GripperEvents([float(State[-1]) for State in States], Fps)
                if Events:
                    Number = Rng.randrange(len(Events))
                    Frame = Events[Number][0] - int(LeadS * Fps)
                    if Frame > 5:
                        Add(Episode, Frame, "next_step", MotionQa.StepPrompt(Task, [Step for _, Step in Events[:Number]]), Events[Number][1], "choice",
                            choices=list(MotionQa.Steps))
                Counts["next_step"] += len(Rows) - Before
            Before = len(Rows)
            if Counts["which_task"] < Wanted["which_task"] and len(AllTasks) >= 3:
                Choices = [Task, *Rng.sample([Other for Other in AllTasks if Other != Task], 2)]
                Rng.shuffle(Choices)
                Add(Episode, Rng.randrange(int(0.4 * Length), int(0.9 * Length)), "which_task", TaskPrompt(Choices), Task, "choice", choices=Choices)
                Counts["which_task"] += len(Rows) - Before
    return Rows


def Export(Out: Path, Datasets: Path | None = None, PerDataset: int = 250, Seed: int = 0, Say=print) -> dict[str, Any]:
    Out = Path(Out)
    Datasets = Path(Datasets or Cache / "vla" / "datasets")
    Store = Frames(Out / "frames")
    Rows: list[dict[str, Any]] = []
    for Folder in sorted(Item for Item in Datasets.iterdir() if Item.is_dir() and Item.name not in Skip and (Item / "meta" / "info.json").exists()):
        Made = DatasetRows(Folder, Store, PerDataset, random.Random(f"{Seed}-{Folder.name}"))
        Say(f"{Folder.name}: {len(Made)} rows")
        Rows += Made
    Summary: dict[str, Any] = {"out": str(Out), "datasets": str(Datasets), "per_dataset": PerDataset, "seed": Seed}
    for Split in ("train", "test"):
        Part = [Row for Row in Rows if Row["split"] == Split]
        with open(Out / f"{Split}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Row) + "\n" for Row in Part)
        Summary[Split] = {"rows": len(Part), "by_kind": {Kind: sum(1 for Row in Part if Row["kind"] == Kind) for Kind in Shares},
                          "by_dataset": {Name: sum(1 for Row in Part if Row["dataset"] == Name) for Name in sorted({Row["dataset"] for Row in Part})}}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2), encoding="utf-8")
    return Summary


def Main(Arguments: list[str] | None = None) -> int:
    Parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    Commands = Parser.add_subparsers(dest="command", required=True)
    Make = Commands.add_parser("export")
    Make.add_argument("--out", type=Path, required=True)
    Make.add_argument("--datasets", type=Path, default=None)
    Make.add_argument("--per-dataset", type=int, default=250)
    Make.add_argument("--seed", type=int, default=0)
    Args = Parser.parse_args(Arguments)
    print(json.dumps(Export(Args.out, Args.datasets, Args.per_dataset, Args.seed), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(Main())
