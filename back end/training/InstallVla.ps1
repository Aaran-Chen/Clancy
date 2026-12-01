# Installs the VLA training stack (lerobot with SmolVLA's extras) into TrainingCache\venv-vla: its own venv, so it can
# never change the pointer run's packages (TrainingCache\venv) and never touches the bridge's Python.
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\InstallVla.ps1" [-Cache <TrainingCache folder>]
#
# Detached (it goes on when the shell that started it ends):
#   Start-Process powershell -ArgumentList '-NoProfile','-ExecutionPolicy','Bypass','-File','"back end\training\InstallVla.ps1"' -WindowStyle Hidden
#
# Log: <Cache>\vla\logs\install-vla.log (pip's own detail beside it: pip-torch.log, pip-lerobot2.log).
param([string]$Cache = (Join-Path (Split-Path -Parent (Split-Path -Parent $PSScriptRoot)) "TrainingCache"))
$ErrorActionPreference = "Continue"
$Vla = Join-Path $Cache "vla"
$Venv = Join-Path $Cache "venv-vla"
$Python = Join-Path $Venv "Scripts\python.exe"
New-Item -ItemType Directory -Force (Join-Path $Vla "logs"), (Join-Path $Vla "pip-cache") | Out-Null
$Log = Join-Path $Vla "logs\install-vla.log"
function Say($Text) { "$(Get-Date -Format s) $Text" | Out-File -FilePath $Log -Append -Encoding utf8 }

Say "start (pid $PID, cache $Cache)"
if (-not (Test-Path $Python)) {
    # The venv is made from the system Python; nothing is installed into that Python itself.
    & "C:\Users\Aaran\AppData\Local\Programs\Python\Python312\python.exe" -m venv $Venv
    Say "made the venv (exit $LASTEXITCODE)"
}
# 1. The CUDA build of torch first: the one the pointer run uses on this RTX 5090 (2.11.0+cu128). Left to itself, pip
#    took torch 2.15.0 from PyPI for lerobot 0.7.0, which on Windows is the CPU build (2026-11-18).
& $Python -m pip install "torch==2.11.0" "torchvision==0.26.0" --index-url https://download.pytorch.org/whl/cu128 `
    --cache-dir (Join-Path $Vla "pip-cache") --timeout 60 --retries 8 --log (Join-Path $Vla "logs\pip-torch.log") *> $null
Say "torch step exit $LASTEXITCODE"
# 2. lerobot with SmolVLA's extras, torch held where step 1 put it. If lerobot's own pins refuse that torch, this step
#    fails and says so in pip-lerobot2.log: pick the newest +cu128 torch its pins allow, and put it in both steps.
$Constraints = Join-Path $Vla "constraints.txt"
"torch==2.11.0+cu128`ntorchvision==0.26.0+cu128" | Out-File -FilePath $Constraints -Encoding ascii
& $Python -m pip install "lerobot[smolvla]==0.7.0" -c $Constraints --extra-index-url https://download.pytorch.org/whl/cu128 `
    --cache-dir (Join-Path $Vla "pip-cache") --timeout 60 --retries 8 --log (Join-Path $Vla "logs\pip-lerobot2.log") *> $null
Say "lerobot step exit $LASTEXITCODE"
# 3. What ended up installed. Nothing is moved to the GPU, so the pointer run's memory is left alone.
$Check = & $Python -c "import torch, lerobot, transformers; print('torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'lerobot', lerobot.__version__, 'transformers', transformers.__version__)" 2>&1
Say "check: $Check"
Say "done"
