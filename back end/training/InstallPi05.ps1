# Installs the pi0.5 skill policy's stack and downloads its base checkpoint (Aaran 2026-11-21: pi0.5 beside SmolVLA).
#
# pi0.5 is LeRobot's own port (lerobot.policies.pi05, in the lerobot 0.7.0 that venv-vla already has), not openpi: its
# "pi" extra asks for the same transformers pin as SmolVLA's and only adds scipy and sentencepiece; the LoRA fine-tune
# adds peft. So it goes into TrainingCache\venv-vla itself, with every package already there held at its version
# (pip's constraints from a freeze taken first): on 2026-11-21 pip installed exactly peft 0.22.0, scipy 1.18.1,
# sentencepiece 0.2.3 and protobuf (for the tokenizer, below) and changed nothing else. If a later lerobot's pins ever disagree with venv-vla, pass -OwnVenv to
# build TrainingCache\venv-pi05 instead (torch cu128 first, as InstallVla.ps1) and start the pi0.5 server and runs with
# -Venv venv-pi05.
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\InstallPi05.ps1" [-Cache <TrainingCache folder>] [-OwnVenv] [-NoDownload]
#
# Then DownloadPi05.py fetches lerobot/pi05_base (about 14.5 GB, license "gemma", not gated) and the PaliGemma
# tokenizer (4.3 MB, Google's public bucket) into TrainingCache\vla\models. Nothing here logs in or accepts terms.
# Log: <Cache>\vla\logs\install-pi05.log (pip's own detail in pip-pi05.log, the download's in download-pi05.log).
param([string]$Cache = "", [switch]$OwnVenv, [switch]$NoDownload)
$ErrorActionPreference = "Continue"
$Here = $PSScriptRoot
if (-not $Cache) {
    # The checkout's TrainingCache, also when this runs from a worktree inside the checkout.
    $Dir = $Here
    while ($Dir -and -not (Test-Path (Join-Path $Dir "TrainingCache\vla"))) { $Dir = Split-Path -Parent $Dir }
    if (-not $Dir) { throw "No TrainingCache\vla above ${Here}: run InstallVla.ps1 first, or pass -Cache" }
    $Cache = Join-Path $Dir "TrainingCache"
}
$Vla = Join-Path $Cache "vla"
$Venv = Join-Path $Cache $(if ($OwnVenv) { "venv-pi05" } else { "venv-vla" })
$Python = Join-Path $Venv "Scripts\python.exe"
New-Item -ItemType Directory -Force (Join-Path $Vla "logs"), (Join-Path $Vla "pip-cache") | Out-Null
$Log = Join-Path $Vla "logs\install-pi05.log"
function Say($Text) { "$(Get-Date -Format s) $Text" | Out-File -FilePath $Log -Append -Encoding utf8; $Text }

Say "start (pid $PID, cache $Cache, venv $Venv)"
$Constraints = Join-Path $Vla "constraints-pi05.txt"
if ($OwnVenv) {
    if (-not (Test-Path $Python)) {
        & "C:\Users\Aaran\AppData\Local\Programs\Python\Python312\python.exe" -m venv $Venv
        Say "made the venv (exit $LASTEXITCODE)"
    }
    & $Python -m pip install "torch==2.11.0" "torchvision==0.26.0" --index-url https://download.pytorch.org/whl/cu128 `
        --cache-dir (Join-Path $Vla "pip-cache") --timeout 60 --retries 8 --log (Join-Path $Vla "logs\pip-pi05-torch.log") *> $null
    Say "torch step exit $LASTEXITCODE"
    "torch==2.11.0+cu128`ntorchvision==0.26.0+cu128" | Out-File -FilePath $Constraints -Encoding ascii
} else {
    if (-not (Test-Path $Python)) { throw "No $Python : run InstallVla.ps1 first (or pass -OwnVenv)" }
    # Everything venv-vla has now stays exactly as it is: SmolVLA's stack is not touched.
    (& $Python -m pip freeze --all 2>$null) | Where-Object { $_ -match "^[A-Za-z0-9_.\-]+==" } | Out-File -FilePath $Constraints -Encoding ascii
    Say "held $((Get-Content $Constraints).Count) installed packages at their versions ($Constraints)"
}
# protobuf: transformers reads the PaliGemma SentencePiece vocabulary (tokenizer.model) through it, once, to write the
# tokenizer folder (DownloadPi05.BuildTokenizer); without it that step cannot run.
& $Python -m pip install "lerobot[pi]==0.7.0" "peft>=0.18.0,<1.0.0" "protobuf>=5,<8" -c $Constraints --extra-index-url https://download.pytorch.org/whl/cu128 `
    --cache-dir (Join-Path $Vla "pip-cache") --timeout 60 --retries 8 --log (Join-Path $Vla "logs\pip-pi05.log") *> $null
Say "pip step exit $LASTEXITCODE"
$Check = & $Python -c "import torch, lerobot, transformers, peft, scipy, sentencepiece; from lerobot.policies.pi05.modeling_pi05 import PI05Policy; from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy; print('torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'lerobot', lerobot.__version__, 'transformers', transformers.__version__, 'peft', peft.__version__, 'scipy', scipy.__version__, 'sentencepiece', sentencepiece.__version__, '(pi05 and smolvla both import)')" 2>&1
Say "check: $Check"
$Broken = & $Python -m pip check 2>&1
Say "pip check: $Broken"
if (-not $NoDownload) {
    $Env:HF_HUB_OFFLINE = $null
    & $Python -u (Join-Path $Here "DownloadPi05.py") --cache $Cache 2>&1 | ForEach-Object { "$_" } |
        Out-File -FilePath (Join-Path $Vla "logs\download-pi05.log") -Append -Encoding utf8
    $Tail = (Get-Content (Join-Path $Vla "logs\download-pi05.log") -Tail 1)
    Say "download step: $Tail (detail in download-pi05.log)"
}
Say "done"
