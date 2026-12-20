"""A/B of OLLAMA_NUM_PARALLEL on the app's Ollama (session 1, 127.0.0.1:11435): 1 slot (today) against 2.

Why (2026-12-04 step profile): each task step sends the bridge's /locate vision call(s) and then the controller's
check-in to the same model on the same Ollama. With one slot, the /locate prompt takes over the slot's KV cache, so the
check-in's ~12-18k-token prompt is restored from Ollama's prompt cache or prefilled again (recorded: ~11-12k of 18k
tokens cached, ~1.1-1.3 s prefill). With two slots the check-in's prefix may stay in its own slot.

What it does, with --go:
  1. Restarts the 11435 Ollama with its usual settings (OLLAMA_HOST=127.0.0.1:11435, OLLAMA_KEEP_ALIVE=2h), so both
     arms start from a fresh server, and replays a recorded stretch of task steps (the bridge's /locate calls and the
     app's model calls, in their recorded order, images from the recording): arm A.
  2. Restarts it with OLLAMA_NUM_PARALLEL=2 and replays the same stretch: arm B.
  3. Restarts it with its usual settings again (unless --keep-parallel).
  Each arm first replays --warmup steps unmeasured (the model load and a first cache fill), then --steps measured ones.
  It reports, per arm: the controller check-in's prefill time (prompt_eval_duration), its cached prompt tokens, its
  total time, the /locate calls' time, the model time per step (the step's /locate calls plus its check-in), and the
  GPU memory used with the model loaded (nvidia-smi and /api/ps).

Nothing here talks to the bridge or the arm. It DOES restart the Ollama the live app and bridge use: run it only
when the arm and the GPU are free (no task running, no one using the app). Without --go it is a dry run: it builds
the replay from the recording and finds the 11435 server's process, and sends nothing to Ollama.

  python "back end\\training\\AbOllamaParallel.py"                       (dry run)
  python "back end\\training\\AbOllamaParallel.py" --go                  (the A/B, about 5-10 min)
  python "back end\\training\\AbOllamaParallel.py" --go --date 2026-12-04 --since 15:40 --steps 12

Results: back end\\captures\\ollama_ab\\<timestamp>\\results.json (with each call's numbers) and the servers' logs.
"""
from __future__ import annotations

import argparse
import base64
import datetime
import json
import os
import statistics
import subprocess
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

Backend = Path(__file__).resolve().parents[1]
Host = "127.0.0.1:11435"
BaseUrl = f"http://{Host}"
OllamaExe = Path(os.environ.get("LOCALAPPDATA", r"C:\Users\Aaran\AppData\Local")) / "Programs" / "Ollama" / "ollama.exe"
# The settings the 11435 server runs with today (its cmd line, 2026-12-03 23:09), and the arm under test.
UsualEnv = {"OLLAMA_HOST": Host, "OLLAMA_DEBUG": "", "OLLAMA_KEEP_ALIVE": "2h"}
GroundingNumPredict = 4096  # object_locator.py GROUNDING_NUM_PREDICT


def Options() -> dict:
    return json.loads((Backend / "OllamaOptions.json").read_text(encoding="utf-8"))


# --- The replay ---------------------------------------------------------------------------------------------------

def ImageB64(Recording: Path, Ref) -> str:
    """A recorded image: {"image_file": "images/<sha>.jpg"} (or a data URL / bare base64 kept as it is)."""
    if isinstance(Ref, dict) and Ref.get("image_file"):
        return base64.b64encode((Recording / Ref["image_file"]).read_bytes()).decode("ascii")
    if isinstance(Ref, str):
        return Ref.split(",", 1)[-1]
    raise ValueError(f"unreadable recorded image: {str(Ref)[:80]}")


def ModelPayload(Recording: Path, Request: dict) -> dict:
    """The app's recorded /api/chat request, its images read back from the recording."""
    Messages = []
    for Message in Request.get("messages") or []:
        Copy = {Key: Value for Key, Value in Message.items() if Key != "images"}
        if Message.get("images"):
            Copy["images"] = [ImageB64(Recording, Ref) for Ref in Message["images"]]
        Messages.append(Copy)
    return {**{Key: Value for Key, Value in Request.items() if Key != "messages"}, "messages": Messages, "stream": False}


def GroundingPayload(Recording: Path, Row: dict, Opts: dict) -> dict:
    """The bridge's recorded /locate call, as object_locator._detect_parsed sends it (prompt, then the image)."""
    return {"model": Row["model"], "stream": False, "think": False, "keep_alive": Opts["keep_alive"],
            "options": {"num_ctx": Opts["num_ctx"], "num_batch": Opts["num_batch"], "temperature": Row.get("temperature", 0),
                        "num_predict": GroundingNumPredict},
            "messages": [{"role": "user", "content": Row["prompt"]},
                         {"role": "user", "content": "", "images": [ImageB64(Recording, Row["image"])]}]}


def IsCheckIn(Request: dict) -> bool:
    """A controller call (not the app's num_predict=1 cache warm, not a router or classification call)."""
    Opts = Request.get("options") or {}
    return Opts.get("num_predict") != 1 and len(Request.get("messages") or []) >= 3


def BuildReplay(Recording: Path, Since: str, Until: str | None, Steps: int, Warmup: int) -> list[dict]:
    """The recorded calls from Since (ISO time, UTC) in order, cut after Warmup + Steps check-ins. Each item:
    {Kind: "locate"|"checkin"|"warm"|"other", Time, Payload-builder inputs}. A step is the calls up to its check-in."""
    Opts = Options()
    Rows = []
    for Line in (Recording / "ai.jsonl").open(encoding="utf-8"):
        Row = json.loads(Line)
        if Row.get("kind") != "model" or not Row.get("request") or Row["time"] < Since or (Until and Row["time"] > Until):
            continue
        Request = Row["request"]
        Kind = "checkin" if IsCheckIn(Request) else "warm" if (Request.get("options") or {}).get("num_predict") == 1 else "other"
        Rows.append({"Kind": Kind, "Time": Row["time"], "Build": ("model", Request)})
    for Line in (Recording / "grounding.jsonl").open(encoding="utf-8"):
        Row = json.loads(Line)
        if Row.get("kind") not in ("single_call", "task_query", "locate") or not Row.get("image") or not Row.get("prompt"):
            continue
        if Row["time"] < Since or (Until and Row["time"] > Until):
            continue
        Rows.append({"Kind": "locate", "Time": Row["time"], "Build": ("grounding", Row), "LocateKind": Row["kind"]})
    Rows.sort(key=lambda Item: Item["Time"])
    Out, CheckIns = [], 0
    for Item in Rows:
        Out.append(Item)
        if Item["Kind"] == "checkin":
            CheckIns += 1
            if CheckIns >= Warmup + Steps:
                break
    Step = 0
    for Item in Out:
        Item["Step"] = Step
        Item["Measured"] = Step >= Warmup
        if Item["Kind"] == "checkin":
            Step += 1
    for Item in Out:
        Kind, Source = Item.pop("Build")
        Item["Payload"] = (lambda R=Recording, S=Source: ModelPayload(R, S)) if Kind == "model" \
            else (lambda R=Recording, S=Source, O=Opts: GroundingPayload(R, S, O))
    return Out


# --- Ollama -------------------------------------------------------------------------------------------------------

def Call(Path_: str, Payload: dict | None = None, Timeout: float = 300) -> dict:
    Data = None if Payload is None else json.dumps(Payload).encode("utf-8")
    Request = urllib.request.Request(BaseUrl + Path_, data=Data, headers={"Content-Type": "application/json"},
                                     method="GET" if Payload is None else "POST")
    with urllib.request.urlopen(Request, timeout=Timeout) as Response:
        return json.loads(Response.read().decode("utf-8"))


def ServeProcesses() -> list[dict]:
    """The 11435 server: `ollama.exe serve` whose launching cmd sets OLLAMA_HOST=127.0.0.1:11435, or that owns the port."""
    Script = ("$Procs = Get-CimInstance Win32_Process; $Port = (Get-NetTCPConnection -State Listen -LocalPort 11435 -ErrorAction SilentlyContinue).OwningProcess;"
              "$Procs | Where-Object { $_.Name -eq 'ollama.exe' -and $_.CommandLine -match ' serve' } | ForEach-Object {"
              " $P = $_; $Parent = $Procs | Where-Object { $_.ProcessId -eq $P.ParentProcessId };"
              " [pscustomobject]@{ Pid = $P.ProcessId; ParentPid = $P.ParentProcessId; Session = $P.SessionId; ParentCmd = $Parent.CommandLine;"
              " OwnsPort = [bool]($Port -contains $P.ProcessId) } } | ConvertTo-Json -Compress")
    Out = subprocess.run(["powershell", "-NoProfile", "-Command", Script], capture_output=True, text=True, timeout=60).stdout.strip()
    if not Out:
        return []
    Items = json.loads(Out)
    Items = Items if isinstance(Items, list) else [Items]
    return [Item for Item in Items if Item.get("OwnsPort") or Host in (Item.get("ParentCmd") or "")]


def StopServer() -> None:
    for Item in ServeProcesses():
        # /T: its model runners go with it.
        subprocess.run(["taskkill", "/PID", str(Item["Pid"]), "/T", "/F"], capture_output=True, text=True)
    Deadline = time.time() + 30
    while time.time() < Deadline:
        try:
            Call("/api/version", Timeout=2)
        except (urllib.error.URLError, ConnectionError, OSError):
            return
        time.sleep(0.5)
    raise RuntimeError("the 11435 Ollama is still answering after it was stopped")


def StartServer(Extra: dict, Log: Path) -> None:
    """Starts `ollama serve` on 11435 as the usual server is started (a detached cmd that sets the env), plus Extra."""
    Env = {**UsualEnv, **Extra}
    Sets = "&& ".join(f"set {Key}={Value}" for Key, Value in Env.items())
    Command = f'{Sets}&& "{OllamaExe}" serve >> "{Log}" 2>&1'
    Flags = 0x00000008 | 0x00000200  # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP: it outlives this script
    try:
        subprocess.Popen(["cmd.exe", "/d", "/c", Command], creationflags=Flags | 0x01000000)  # | CREATE_BREAKAWAY_FROM_JOB
    except OSError:
        subprocess.Popen(["cmd.exe", "/d", "/c", Command], creationflags=Flags)
    Deadline = time.time() + 60
    while time.time() < Deadline:
        try:
            Call("/api/version", Timeout=2)
            return
        except (urllib.error.URLError, ConnectionError, OSError):
            time.sleep(0.5)
    raise RuntimeError(f"the 11435 Ollama did not come up within 60 s (log: {Log})")


def GpuMemory() -> dict:
    try:
        Out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=20).stdout.strip().splitlines()[0]
        Used, Total = (int(Value) for Value in Out.split(","))
        Ps = Call("/api/ps", Timeout=10).get("models") or []
        return {"used_mib": Used, "total_mib": Total, "models": [{"name": Model.get("name"), "size_vram": Model.get("size_vram"),
                                                                   "context_length": Model.get("context_length")} for Model in Ps]}
    except Exception as Error:  # noqa: BLE001 (a report field, never a failure of the A/B)
        return {"error": str(Error)}


# --- One arm ------------------------------------------------------------------------------------------------------

def RunArm(Name: str, Replay: list[dict]) -> dict:
    Calls = []
    for Index, Item in enumerate(Replay):
        Payload = Item["Payload"]()
        Started = time.perf_counter()
        try:
            Reply = Call("/api/chat", Payload)
            Error = None
        except Exception as Failure:  # noqa: BLE001 (recorded, and the arm goes on)
            Reply, Error = {}, str(Failure)
        Wall = time.perf_counter() - Started
        Record = {"arm": Name, "index": Index, "step": Item["Step"], "measured": Item["Measured"], "kind": Item["Kind"],
                  "locate_kind": Item.get("LocateKind"), "recorded_time": Item["Time"], "wall_s": round(Wall, 3), "error": Error,
                  "prompt_eval_count": Reply.get("prompt_eval_count"), "prompt_eval_cached_count": Reply.get("prompt_eval_cached_count"),
                  "prefill_s": round((Reply.get("prompt_eval_duration") or 0) / 1e9, 3), "eval_count": Reply.get("eval_count"),
                  "decode_s": round((Reply.get("eval_duration") or 0) / 1e9, 3), "load_s": round((Reply.get("load_duration") or 0) / 1e9, 3),
                  "total_s": round((Reply.get("total_duration") or 0) / 1e9, 3)}
        Calls.append(Record)
        if Item["Kind"] in ("checkin", "locate"):
            print(f"  [{Name}] step {Item['Step']:>2} {Item['Kind']:<7} wall {Wall:5.2f} s  prefill {Record['prefill_s']:5.2f} s  "
                  f"prompt {Record['prompt_eval_count']} cached {Record['prompt_eval_cached_count']}{'  ERROR ' + Error if Error else ''}", flush=True)
    return {"arm": Name, "calls": Calls, "gpu": GpuMemory()}


def Summary(Arm: dict) -> dict:
    Measured = [Call_ for Call_ in Arm["calls"] if Call_["measured"] and not Call_["error"]]
    CheckIns = [Call_ for Call_ in Measured if Call_["kind"] == "checkin"]
    Locates = [Call_ for Call_ in Measured if Call_["kind"] == "locate"]
    Steps: dict[int, float] = {}
    for Call_ in Measured:
        if Call_["kind"] in ("checkin", "locate"):
            Steps[Call_["step"]] = Steps.get(Call_["step"], 0) + Call_["wall_s"]
    Med = lambda Values: round(statistics.median(Values), 3) if Values else None  # noqa: E731
    P90 = lambda Values: round(sorted(Values)[int(0.9 * (len(Values) - 1))], 3) if Values else None  # noqa: E731
    return {"arm": Arm["arm"], "checkins": len(CheckIns), "locates": len(Locates),
            "errors": sum(1 for Call_ in Arm["calls"] if Call_["error"]),
            "checkin_prefill_s": {"median": Med([C["prefill_s"] for C in CheckIns]), "p90": P90([C["prefill_s"] for C in CheckIns])},
            "checkin_cached_tokens_median": Med([C["prompt_eval_cached_count"] or 0 for C in CheckIns]),
            "checkin_prompt_tokens_median": Med([C["prompt_eval_count"] or 0 for C in CheckIns]),
            "checkin_wall_s": {"median": Med([C["wall_s"] for C in CheckIns]), "p90": P90([C["wall_s"] for C in CheckIns])},
            "locate_wall_s": {"median": Med([C["wall_s"] for C in Locates]), "p90": P90([C["wall_s"] for C in Locates])},
            "locate_prefill_s_median": Med([C["prefill_s"] for C in Locates]),
            "step_model_s": {"median": Med(list(Steps.values())), "p90": P90(list(Steps.values()))},
            "gpu": Arm["gpu"]}


def main() -> int:
    Parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    Parser.add_argument("--go", action="store_true", help="restart the 11435 Ollama and run the A/B (default: a dry run)")
    Parser.add_argument("--date", default="2026-12-04", help="the recording's day (back end/captures/<date>/recording)")
    Parser.add_argument("--since", default="15:40", help="UTC time of day the replay starts at (HH:MM)")
    Parser.add_argument("--until", default=None, help="UTC time of day it stops at (HH:MM)")
    Parser.add_argument("--steps", type=int, default=12, help="measured check-ins per arm")
    Parser.add_argument("--warmup", type=int, default=2, help="check-ins replayed unmeasured first, per arm")
    Parser.add_argument("--parallel", type=int, default=2, help="OLLAMA_NUM_PARALLEL of arm B")
    Parser.add_argument("--keep-parallel", action="store_true", help="leave the server on arm B's settings afterwards")
    Parser.add_argument("--captures", default=os.environ.get("SO101_REAL_CAPTURES", str(Backend / "captures")),
                        help="the captures folder (default: this back end's)")
    Args = Parser.parse_args()

    Recording = Path(Args.captures) / Args.date / "recording"
    Since = f"{Args.date}T{Args.since}"
    Until = f"{Args.date}T{Args.until}" if Args.until else None
    Replay = BuildReplay(Recording, Since, Until, Args.steps, Args.warmup)
    Counts = {Kind: sum(1 for Item in Replay if Item["Kind"] == Kind) for Kind in ("locate", "checkin", "warm", "other")}
    print(f"Replay from {Recording} since {Since}: {len(Replay)} calls {Counts}, "
          f"{sum(1 for Item in Replay if Item['Kind'] == 'checkin' and Item['Measured'])} measured check-ins.")
    if Counts["checkin"] < Args.warmup + 1:
        print("Too few check-ins in that stretch: pick another --date/--since.")
        return 2
    # Every payload builds (its images are on disk) before anything is restarted.
    Sizes = [len(json.dumps(Item["Payload"]())) for Item in Replay]
    print(f"Payloads build: {sum(Sizes) / 1e6:.1f} MB in all.")
    Servers = ServeProcesses()
    print("11435 server now:", json.dumps(Servers) if Servers else "none found")
    if not Args.go:
        print("Dry run: nothing was sent to Ollama and nothing was restarted. Add --go when the arm and the GPU are free.")
        return 0

    Out = Backend / "captures" / "ollama_ab" / datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    Out.mkdir(parents=True, exist_ok=True)
    Results: dict = {"replay": {"recording": str(Recording), "since": Since, "until": Until, "steps": Args.steps, "warmup": Args.warmup,
                                "counts": Counts}, "servers_before": Servers, "arms": []}
    Arms = [("A_parallel_default", {}), (f"B_parallel_{Args.parallel}", {"OLLAMA_NUM_PARALLEL": str(Args.parallel)})]
    try:
        for Name, Extra in Arms:
            print(f"Restarting the 11435 Ollama for {Name} {Extra or '(usual settings)'}", flush=True)
            StopServer()
            StartServer(Extra, Out / f"serve-{Name}.log")
            Results["arms"].append(RunArm(Name, Replay))
            (Out / "results.json").write_text(json.dumps(Results, indent=1), encoding="utf-8")
    finally:
        if not Args.keep_parallel:
            print("Restarting the 11435 Ollama with its usual settings", flush=True)
            StopServer()
            StartServer({}, Out / "serve-restored.log")
    Results["summary"] = [Summary(Arm) for Arm in Results["arms"]]
    (Out / "results.json").write_text(json.dumps(Results, indent=1), encoding="utf-8")
    for Row in Results["summary"]:
        print(json.dumps(Row))
    if len(Results["summary"]) == 2:
        A, B = Results["summary"]
        Delta = lambda Key: None if A[Key]["median"] is None or B[Key]["median"] is None else round(B[Key]["median"] - A[Key]["median"], 3)  # noqa: E731
        print(f"B - A (median): check-in prefill {Delta('checkin_prefill_s')} s, check-in wall {Delta('checkin_wall_s')} s, "
              f"locate wall {Delta('locate_wall_s')} s, step model time {Delta('step_model_s')} s. Results: {Out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
