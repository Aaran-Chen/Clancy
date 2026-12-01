"""llama.cpp's convert_hf_to_gguf.py for the Qwen3.5-family 27B (qwen35), with the tensor layout Ollama's qwen3.8:27b has.

Current llama.cpp fuses two pairs of tensors for qwen35 (attn_qkv + attn_gate -> attn_qkv_gate, ssm_beta + ssm_alpha
-> ssm_beta_alpha). The qwen3.8:27b blob Ollama 0.40.3 serves keeps them apart (attn_qkv, attn_gate, ssm_alpha,
ssm_beta), and an older runtime may not know the fused names, so this turns the fusing off and the GGUF comes out with
the same 866 tensor names as that blob. Everything else is the stock converter (the V-head reorder of the linear
attention included: checked against the blob's ssm_a, which is in the tiled order this converter writes).

Run (TrainingCache\\venv, CPU):
  python ConvertQwen35Gguf.py <merged HF folder> --outfile <x.gguf> --outtype bf16 [--llama-cpp <clone>] [other converter flags]
"""
import os
import sys
from pathlib import Path

Default = Path(__file__).resolve().parents[2] / "TrainingCache" / "llama.cpp"


def Main():
    Args = sys.argv[1:]
    LlamaCpp = Path(os.environ.get("LLAMA_CPP", Default))
    if "--llama-cpp" in Args:
        At = Args.index("--llama-cpp")
        LlamaCpp = Path(Args[At + 1])
        del Args[At:At + 2]
    Fused = "--fused" in Args          # keep llama.cpp's fused layout (only for a runtime that knows it)
    if Fused:
        Args.remove("--fused")
    if not (LlamaCpp / "convert_hf_to_gguf.py").is_file():
        raise SystemExit(f"no llama.cpp clone at {LlamaCpp} (set --llama-cpp or LLAMA_CPP)")
    os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
    sys.path.insert(0, str(LlamaCpp))
    sys.path.insert(1, str(LlamaCpp / "gguf-py"))
    from conversion import qwen
    if not Fused:
        for Name in dir(qwen):
            Class = getattr(qwen, Name)
            if isinstance(Class, type) and getattr(Class, "_SHARED_INPUT_MERGES", None):
                Class._SHARED_INPUT_MERGES = ()
    import convert_hf_to_gguf
    sys.argv = [str(LlamaCpp / "convert_hf_to_gguf.py"), *Args]
    convert_hf_to_gguf.main()


if __name__ == "__main__":
    Main()
