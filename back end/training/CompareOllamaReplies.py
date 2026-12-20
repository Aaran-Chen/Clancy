"""Ask two or more Ollama models the same few questions (temperature 0, think off) and print the replies side by side:
a quick check that an imported GGUF loads and behaves (same as the base for a zero adapter, different for a real one).

  python CompareOllamaReplies.py --host http://127.0.0.1:11435 --models a b [--rows <llamafactory json> --n 3]
"""
import argparse
import base64
import json
import time
import urllib.request
from pathlib import Path

Texts = ["In one sentence: what is the capital of France, and what river runs through it?",
         "Count from 1 to 12 separated by commas, nothing else."]


def Ask(Host, Model, Prompt, Image=None, Json=False):
    Message = {"role": "user", "content": Prompt}
    if Image:
        Message["images"] = [base64.b64encode(Path(Image).read_bytes()).decode()]
    Body = {"model": Model, "messages": [Message], "stream": False, "think": False, "keep_alive": "60s",
            "options": {"temperature": 0, "num_predict": 200, "num_ctx": 8192}}
    if Json:
        Body["format"] = "json"
    Request = urllib.request.Request(Host + "/api/chat", json.dumps(Body).encode(), {"Content-Type": "application/json"})
    Started = time.time()
    with urllib.request.urlopen(Request, timeout=900) as Response:
        Reply = json.loads(Response.read())
    return Reply["message"]["content"].strip(), round(time.time() - Started, 1)


def Main():
    Parser = argparse.ArgumentParser()
    Parser.add_argument("--host", default="http://127.0.0.1:11435")
    Parser.add_argument("--models", nargs="+", required=True)
    Parser.add_argument("--rows", type=Path, default=None)
    Parser.add_argument("--n", type=int, default=3)
    Args = Parser.parse_args()
    Items = [(Text, None, False, None) for Text in Texts]
    if Args.rows:
        Rows = json.loads(Args.rows.read_text(encoding="utf-8"))
        for Row in Rows[: Args.n]:
            Prompt = Row["messages"][0]["content"].replace("<image>", "")
            Items.append((Prompt, Row["images"][0], True, Row["messages"][1]["content"]))
    for Model in Args.models:   # one model at a time: no swapping between calls
        print(f"=== {Model}", flush=True)
        for Prompt, Image, Json, Want in Items:
            Reply, Seconds = Ask(Args.host, Model, Prompt, Image, Json)
            print(f"[{Seconds}s] {Prompt[:60]!r} -> {Reply[:300]!r}" + (f"   (want {Want})" if Want else ""), flush=True)


if __name__ == "__main__":
    Main()
