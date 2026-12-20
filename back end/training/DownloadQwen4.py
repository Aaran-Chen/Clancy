"""Self-healing download of a Hugging Face repo into TrainingCache\\models (Qwen4-35B-A3B by default).

A child process runs snapshot_download (it resumes partial files). This parent watches the folder size: when it has
not grown for STALL_S seconds, or the average speed over the last window drops under MIN_MBPS, it kills the child and
starts it again. It ends when a child exits cleanly and every file in the repo listing is on disk at its full size.

    python DownloadQwen4.py [repo] [local_dir] [allow_pattern ...]

Anonymous: no token, no sign-in (HF_TOKEN is cleared).
"""
import os
import subprocess
import sys
import time
from pathlib import Path

CACHE = Path(r"C:\Users\Aaran\Code\SO101-Inverse-Kinematics-GUI-main\TrainingCache")
REPO = sys.argv[1] if len(sys.argv) > 1 else "Qwen/Qwen4-35B-A3B"
DEST = Path(sys.argv[2]) if len(sys.argv) > 2 else CACHE / "models" / REPO.split("/")[-1]
PATTERNS = sys.argv[3:] or None
STALL_S = 240
WINDOW_S = 300
MIN_MBPS = 2.0

CHILD = r'''
import sys
from huggingface_hub import snapshot_download
repo, dest = sys.argv[1], sys.argv[2]
pats = sys.argv[3:] or None
snapshot_download(repo_id=repo, local_dir=dest, allow_patterns=pats, max_workers=8, token=False)
print("CHILD DONE", flush=True)
'''


def log(text):
    print(time.strftime("[%Y-%m-%d %H:%M:%S] ") + text, flush=True)


def folder_bytes(path):
    total = 0
    for root, _, files in os.walk(path):
        for name in files:
            try:
                total += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return total


def expected_files():
    from huggingface_hub import HfApi
    import fnmatch
    info = HfApi().model_info(REPO, files_metadata=True, token=False)
    out = {}
    for s in info.siblings:
        if PATTERNS and not any(fnmatch.fnmatch(s.rfilename, p) for p in PATTERNS):
            continue
        out[s.rfilename] = s.size
    return out


def complete(want):
    missing = []
    for name, size in want.items():
        p = DEST / name
        if not p.exists() or (size is not None and p.stat().st_size != size):
            missing.append(name)
    return missing


def main():
    env = dict(os.environ, HF_TOKEN="", HF_HUB_DISABLE_TELEMETRY="1", HF_HUB_DISABLE_IMPLICIT_TOKEN="1",
               PYTHONUNBUFFERED="1")
    env.pop("HF_HUB_OFFLINE", None)
    DEST.mkdir(parents=True, exist_ok=True)
    want = expected_files()
    total_want = sum(v or 0 for v in want.values())
    log(f"{REPO} -> {DEST}: {len(want)} files, {total_want / 1e9:.1f} GB")
    attempt = 0
    while True:
        missing = complete(want)
        if not missing:
            log("ALL FILES PRESENT at full size: done")
            return 0
        attempt += 1
        log(f"attempt {attempt}: {len(missing)} files missing or partial")
        child = subprocess.Popen([sys.executable, "-c", CHILD, REPO, str(DEST)] + (PATTERNS or []), env=env)
        history = [(time.time(), folder_bytes(DEST))]
        last_growth = time.time()
        while child.poll() is None:
            time.sleep(30)
            now, size = time.time(), folder_bytes(DEST)
            if size > history[-1][1]:
                last_growth = now
            history.append((now, size))
            history = [h for h in history if now - h[0] <= WINDOW_S + 31]
            span = now - history[0][0]
            mbps = (size - history[0][1]) / max(span, 1) / 1e6
            if int(now) % 300 < 30:
                log(f"{size / 1e9:.1f} / {total_want / 1e9:.1f} GB, {mbps:.1f} MB/s")
            stalled = now - last_growth > STALL_S
            slow = span >= WINDOW_S and mbps < MIN_MBPS and size < total_want * 0.999
            if stalled or slow:
                log(f"WATCHDOG: {'stalled' if stalled else f'slow {mbps:.2f} MB/s'}: restarting the download")
                child.kill()
                child.wait()
                break
        else:
            log(f"child exited {child.returncode}")
            if child.returncode != 0:
                time.sleep(20)
        time.sleep(5)


if __name__ == "__main__":
    sys.exit(main())
