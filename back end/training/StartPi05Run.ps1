# Starts the pi0.5 LoRA fine-tune (TrainPi05.py) as a DETACHED process: it goes on when the shell that started it ends.
# Its own log is <run>\train.log; its console goes to TrainingCache\vla\logs\train-pi05-<time>.log;
# TrainingCache\vla\STATUS-pi05.md (STATUS-pi05-smoke.md for -Smoke) says where it is (state, step, loss, ETA, the resume
# command) every minute.
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartPi05Run.ps1" -Smoke                      200 steps at batch 2 (9.4 GB of GPU)
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartPi05Run.ps1" -Minutes 240 -Batch 8       a full run
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartPi05Run.ps1" -Resume <run folder> -Minutes 60
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartPi05Run.ps1" -Stop
#
# It looks at the GPU first (nvidia-smi) and does NOT start when less than -NeedGb is free: it says who holds the memory
# (Ollama's llama-server, usually) and stops there. It never closes another program; free the GPU yourself (for Ollama:
# "ollama stop <model>"), or pass a smaller -Batch, or -Force to start anyway.
# -LoraVlm adapts PaliGemma too (TrainPi05.py): it needs most of the 32 GB, so the GPU has to be free of everything else.
param(
    [double]$Minutes = 240,
    [int]$Batch = 8,
    [int]$Steps = 20000,
    [int]$Workers = 12,
    [double]$CheckpointMinutes = 20,
    [int]$Rank = 32,
    [string]$Resume = "",
    [switch]$Smoke,
    [switch]$LoraVlm,
    [double]$NeedGb = 0,          # 0: what the run is expected to take (below)
    [switch]$Force,
    [switch]$Stop,
    [string]$Cache = "",
    [string]$Venv = "venv-vla"
)
$Here = $PSScriptRoot
if (-not $Cache) {
    # The checkout's TrainingCache, also when this runs from a worktree inside the checkout.
    $Dir = $Here
    while ($Dir -and -not (Test-Path (Join-Path $Dir "TrainingCache\vla\datasets"))) { $Dir = Split-Path -Parent $Dir }
    $Cache = Join-Path $Dir "TrainingCache"
}
$PidFile = Join-Path $Cache "vla\runs\current-pi05.pid"
if ($Stop) {
    if (Test-Path $PidFile) { Stop-Process -Id ([int](Get-Content $PidFile)) -Force -ErrorAction SilentlyContinue; Remove-Item $PidFile }
    "pi0.5 fine-tune stopped (its last checkpoint is in the run folder's LAST.txt; resume with -Resume <run folder>)"
    return
}
# What the run takes at its peak, measured 2026-11-21 on the RTX 5090 (the action expert's LoRA, gradient checkpointing):
# 9.4 GB at batch 2 and 10.9 GB at batch 8 (asked for here with some room); -LoraVlm sends the gradient through
# PaliGemma too (not measured: it is asked to have most of the card).
if (-not $NeedGb) { $NeedGb = $(if ($LoraVlm) { 26 } elseif ($Smoke -and -not $PSBoundParameters.ContainsKey("Batch")) { 11 } else { 10 + 0.5 * $Batch }) }
$Gpu = (& nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader,nounits 2>$null | Select-Object -First 1) -split ","
if ($Gpu.Count -eq 2) {
    $FreeGb = ([double]$Gpu[1] - [double]$Gpu[0]) / 1024
    if ($FreeGb -lt $NeedGb -and -not $Force) {
        $Holders = (& nvidia-smi --query-compute-apps=process_name --format=csv,noheader 2>$null | Where-Object { $_ -match "ollama|llama|python" } |
            ForEach-Object { Split-Path -Leaf $_.Trim() } | Sort-Object -Unique) -join ", "
        "NOT started: {0:N1} GB of GPU memory is free and this run needs about {1:N0} GB. Holding the GPU now: {2}. Free it yourself (Ollama: 'ollama stop <model>'), lower -Batch, or pass -Force. Nothing was closed." -f $FreeGb, $NeedGb, $(if ($Holders) { $Holders } else { "(nvidia-smi names no llama-server or python)" })
        exit 2
    }
    "GPU: {0:N1} GB free, about {1:N0} GB needed" -f $FreeGb, $NeedGb
}
$Python = Join-Path $Cache "$Venv\Scripts\python.exe"
$Logs = Join-Path $Cache "vla\logs"
New-Item -ItemType Directory -Force $Logs, (Join-Path $Cache "vla\runs") | Out-Null
$Stamp = Get-Date -Format "yyyyMMdd-HHmmss"
$Console = Join-Path $Logs "train-pi05-$Stamp.log"
$Arguments = @("-u", "`"$(Join-Path $Here 'TrainPi05.py')`"", "--rank", $Rank)
if ($Smoke) {
    # 200 steps at batch 2 unless said otherwise (-Smoke -Batch 8 -Steps 40 measures what a full run takes; its checkpoint
    # is still marked a smoke test's, so nothing serves it as a trained policy).
    $Arguments += @("--smoke")
    if ($PSBoundParameters.ContainsKey("Batch")) { $Arguments += @("--batch", $Batch) }
    if ($PSBoundParameters.ContainsKey("Steps")) { $Arguments += @("--steps", $Steps) }
    if ($PSBoundParameters.ContainsKey("Workers")) { $Arguments += @("--workers", $Workers) }
}
else { $Arguments += @("--minutes", $Minutes, "--batch", $Batch, "--steps", $Steps, "--workers", $Workers, "--checkpoint-minutes", $CheckpointMinutes) }
if ($LoraVlm) { $Arguments += @("--lora-vlm") }
if ($Resume) { $Arguments += @("--resume", "`"$Resume`"") }
$Env:HF_HUB_OFFLINE = "1"
$Env:TRANSFORMERS_OFFLINE = "1"
$Process = Start-Process -FilePath $Python -ArgumentList $Arguments -RedirectStandardOutput $Console -RedirectStandardError "$Console.err" -WindowStyle Hidden -PassThru
"$($Process.Id)" | Out-File -FilePath $PidFile -Encoding ascii
"Started TrainPi05.py (pid $($Process.Id)); console $Console; status $(Join-Path $Cache $(if ($Smoke) { 'vla\STATUS-pi05-smoke.md' } else { 'vla\STATUS-pi05.md' }))"
