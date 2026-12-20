"""The Qwen4 round-1 training mix: round 2's short mix with its trash rows swapped for the v2 trash rows (12-03 and
12-04, the demo's truth; TrashRows.py export --table v2), plus round 2's long check-ins, in the multimodal message
format TrainQwen4.py reads (content parts: {"type": "image", "image": path} / {"type": "text", "text": ...}).

  python BuildQwen4Mix.py [--cache <TrainingCache>] [--trash-repeat 1]

Writes <cache>/exports/qwen4-r1/{short.jsonl, checkins.jsonl, summary.json}. No 2026-12-02 frame goes in (checked).
"""
import argparse
import json
import random
from pathlib import Path

Cache = Path(__file__).resolve().parents[2] / "TrainingCache"
TrashMarker = "clearing its desk of trash"


def Parts(Text, Images):
    """'<image>' markers in Text become image parts, in order."""
    Pieces = Text.split("<image>")
    if len(Pieces) - 1 != len(Images):
        raise ValueError(f"{len(Pieces) - 1} <image> markers for {len(Images)} images")
    Out = []
    for Index, Piece in enumerate(Pieces):
        if Index:
            Out.append({"type": "image", "image": Images[Index - 1]})
        if Piece:
            Out.append({"type": "text", "text": Piece})
    return Out


def Convert(Row, Kind):
    Images, Used, Messages = list(Row.get("images") or []), 0, []
    for Message in Row["messages"]:
        Count = Message["content"].count("<image>")
        if Message["role"] == "assistant":
            if Count:
                raise ValueError("image in an assistant turn")
            Messages.append({"role": "assistant", "content": Message["content"]})
            continue
        Messages.append({"role": Message["role"], "content": Parts(Message["content"], Images[Used:Used + Count])})
        Used += Count
    if Used != len(Images):
        raise ValueError(f"{len(Images) - Used} images not placed")
    return {"messages": Messages, "kind": Kind}


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--cache", type=Path, default=Cache)
    Parser.add_argument("--trash-repeat", type=int, default=1)
    Args = Parser.parse_args()
    Mix = Args.cache / "exports" / "round2-mix" / "export" / "llamafactory"
    Out = Args.cache / "exports" / "qwen4-r1"
    Out.mkdir(parents=True, exist_ok=True)
    Short = json.loads((Mix / "clancy_pointing_train.json").read_text(encoding="utf-8"))
    Kept = [Convert(Row, "r2-short") for Row in Short if TrashMarker not in Row["messages"][0]["content"]]
    Dropped = len(Short) - len(Kept)
    Trash = [json.loads(Line) for Line in (Args.cache / "r2-data" / "rows" / "clancy-trash-v2" / "train.jsonl").read_text(encoding="utf-8").splitlines() if Line.strip()]
    TrashRows = [{"messages": [{"role": "user", "content": [{"type": "image", "image": Row["image"]}, {"type": "text", "text": Row["prompt"]}]},
                               {"role": "assistant", "content": Row["answer"]}], "kind": "trash-v2"} for Row in Trash] * Args.trash_repeat
    Rows = Kept + TrashRows
    random.Random(0).shuffle(Rows)
    Checkins = [Convert(Row, "checkin") for Row in json.loads((Mix / "clancy_checkins_train.json").read_text(encoding="utf-8"))]
    for Name, Items in (("short", Rows), ("checkins", Checkins)):
        Bad = [Part["image"] for Row in Items for Message in Row["messages"] if isinstance(Message["content"], list)
               for Part in Message["content"] if Part["type"] == "image" and ("2026-12-02" in Part["image"] or not Path(Part["image"]).is_file())]
        if Bad:
            raise SystemExit(f"{Name}: {len(Bad)} images held out or missing, e.g. {Bad[:3]}")
        with open(Out / f"{Name}.jsonl", "w", encoding="utf-8") as File:
            File.writelines(json.dumps(Row) + "\n" for Row in Items)
    Summary = {"short": len(Rows), "r2_short_kept": len(Kept), "r2_trash_dropped": Dropped, "trash_v2": len(TrashRows), "checkins": len(Checkins)}
    (Out / "summary.json").write_text(json.dumps(Summary, indent=2))
    print(json.dumps(Summary, indent=2))


if __name__ == "__main__":
    Main()
