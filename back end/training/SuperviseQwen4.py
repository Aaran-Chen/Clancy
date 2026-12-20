"""Self-healing supervisor for TrainQwen4.py, with the Ollama guard built in.

  * Starts the trainer (its arguments after --), logging to <log>. TrainQwen4.py resumes from its newest checkpoint.
  * Restarts it when it dies without printing "done", when no optimizer step lands for --stall-min minutes
    (after the first one; the first gets --first-min for loading), or when the last 5 steps average more than
    --slow-factor x the run's median time per token (thrashing). At most --restarts restarts.
  * Every minute: any model loaded in either Ollama (11435, the app's; 11434, the session-0 one) is unloaded, logged
    with the card's memory. Nothing is unloaded once the trainer has finished.
  * Writes <out>/supervisor.json (state, restarts, last step) for whoever is watching.

  python SuperviseQwen4.py --out <run dir> --log <log file> -- <TrainQwen4.py args>
"""
import argparse
import json
import statistics
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

Here = Path(__file__).resolve().parent
Hosts = ["http://127.0.0.1:11435", "http://127.0.0.1:11434"]


def Say(Log, Text):
    Line = time.strftime("[%Y-%m-%d %H:%M:%S] ") + "SUPERVISOR " + Text
    with open(Log, "a", encoding="utf-8") as File:
        File.write(Line + "\n")


def GpuUsed():
    try:
        return subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:
        return "?"


def Guard(Log):
    for Host in Hosts:
        try:
            with urllib.request.urlopen(Host + "/api/ps", timeout=5) as Response:
                Models = json.loads(Response.read()).get("models") or []
        except Exception:
            continue
        for Model in Models:
            Say(Log, f"OLLAMA GUARD: {Model.get('name')} loaded on {Host} ({Model.get('size_vram', 0) / 2**30:.1f} GiB), card {GpuUsed()} MiB: unloading")
            Body = json.dumps({"model": Model.get("name"), "keep_alive": 0}).encode()
            try:
                urllib.request.urlopen(urllib.request.Request(Host + "/api/generate", Body, {"Content-Type": "application/json"}), timeout=60).read()
            except Exception as Exc:
                Say(Log, f"  unload failed: {Exc}")


def Steps(Out):
    Path_ = Out / "steps.jsonl"
    if not Path_.exists():
        return []
    Rows = []
    for Line in Path_.read_text(encoding="utf-8").splitlines():
        try:
            Rows.append(json.loads(Line))
        except ValueError:
            pass
    return Rows


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--out", type=Path, required=True)
    Parser.add_argument("--log", type=Path, required=True)
    Parser.add_argument("--python", default=sys.executable)
    Parser.add_argument("--stall-min", type=float, default=20)
    Parser.add_argument("--first-min", type=float, default=60)
    Parser.add_argument("--slow-factor", type=float, default=6.0)   # long check-in rows cost ~3x the median ms/token
    Parser.add_argument("--restarts", type=int, default=6)
    Parser.add_argument("rest", nargs=argparse.REMAINDER)
    Args = Parser.parse_args()
    Rest = [A for A in Args.rest if A != "--"]
    Args.out.mkdir(parents=True, exist_ok=True)
    Restarts, State = 0, "starting"
    while True:
        Guard(Args.log)
        Say(Args.log, f"start trainer (restart {Restarts}): {' '.join(Rest)}")
        with open(Args.log, "a", encoding="utf-8") as LogFile:
            Child = subprocess.Popen([Args.python, "-u", str(Here / "TrainQwen4.py"), "--out", str(Args.out), *Rest],
                                     stdout=LogFile, stderr=subprocess.STDOUT)
        Began, Before = time.time(), len(Steps(Args.out))
        Reason = None
        while Child.poll() is None:
            time.sleep(60)
            Guard(Args.log)
            Rows = Steps(Args.out)
            New = len(Rows) - Before
            Last = Args.out / "steps.jsonl"
            Quiet = (time.time() - Last.stat().st_mtime) / 60 if Last.exists() and New > 0 else (time.time() - Began) / 60
            Limit = Args.stall_min if New > 0 else Args.first_min
            Times = [1000 * R["seconds"] / max(R.get("tokens") or 1, 1) for R in Rows if "seconds" in R]   # ms per token: check-in steps are long, not slow
            if Quiet > Limit:
                Reason = f"no step for {Quiet:.0f} min"
            elif New >= 10 and len(Times) >= 20:
                Median, Recent = statistics.median(Times), statistics.mean(Times[-5:])
                if Recent > Args.slow_factor * Median:
                    Reason = f"steps slowed to {Recent:.2f} ms/token (median {Median:.2f})"
            (Args.out / "supervisor.json").write_text(json.dumps({"state": "running", "restarts": Restarts, "last": Rows[-1] if Rows else None,
                                                                  "pid": Child.pid, "checked": time.strftime("%Y-%m-%dT%H:%M:%S")}))
            if Reason:
                Say(Args.log, f"WATCHDOG: {Reason}: killing the trainer")
                Child.kill()
                Child.wait()
                break
        Text = Args.log.read_text(encoding="utf-8", errors="replace")[-4000:]
        if Reason is None and Child.returncode == 0 and "] done" in Text:
            State = "done"
            break
        if Reason is None:
            Reason = f"trainer exited {Child.returncode}"
            Say(Args.log, f"WATCHDOG: {Reason}")
        Restarts += 1
        if Restarts > Args.restarts:
            State = f"gave up after {Args.restarts} restarts ({Reason})"
            break
        time.sleep(30)
    Say(Args.log, f"finished: {State}")
    (Args.out / "supervisor.json").write_text(json.dumps({"state": State, "restarts": Restarts, "last": (Steps(Args.out) or [None])[-1],
                                                          "checked": time.strftime("%Y-%m-%dT%H:%M:%S")}))


if __name__ == "__main__":
    Main()
