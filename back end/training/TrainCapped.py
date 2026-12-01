"""Runs LLaMA-Factory's train command with the CUDA caching allocator capped below the card's free memory.
Without the cap, PyTorch's cache grew past the 5090's 32 GB (shared with the desktop) and Windows paged the overflow to
system memory, tripling the step time (13 s -> 36 s at step 11). With a cap it frees cached blocks instead.
  python TrainCapped.py <recipe.yaml> [fraction]"""
import sys

if __name__ == "__main__":  # spawned dataset workers re-import this file: only the real start does anything
    import torch
    Fraction = float(sys.argv[2]) if len(sys.argv) > 2 else 0.82
    torch.cuda.set_per_process_memory_fraction(Fraction, 0)
    print(f"TrainCapped: CUDA memory capped at {Fraction} of {torch.cuda.get_device_properties(0).total_memory / 2**30:.1f} GiB", flush=True)
    from llamafactory.cli import main
    sys.argv = ["llamafactory-cli", "train", sys.argv[1]]
    main()