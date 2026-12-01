# Starts the SmolVLA fine-tune (TrainSmolVla.py) as a DETACHED process: it goes on when the shell that started it ends.
# Its own log is <run>\train.log; its console goes to TrainingCache\vla\logs\train-<time>.log; TrainingCache\vla\STATUS.md
# says where it is (state, step, loss, ETA, the resume command) every minute.
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartSmolVlaRun.ps1" -Minutes 85 -Batch 32
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\training\StartSmolVlaRun.ps1" -Resume <run folder> -Minutes 60
#
# Run it only when the GPU is free for it (the pointer fine-tune owns it until then).
param(
    [double]$Minutes = 85,
    [int]$Batch = 32,
    [int]$Steps = 20000,
    [int]$Workers = 12,          # 12 ran fastest while training (2.6 steps/s at batch 32 against 2.2 with 20) and leaves RAM free
    [double]$CheckpointMinutes = 10,
    [string]$Resume = "",
    [string]$Cache = ""
)
$Here = $PSScriptRoot
if (-not $Cache) {
    # The checkout's TrainingCache, also when this runs from a worktree inside the checkout.
    $Dir = $Here
    while ($Dir -and -not (Test-Path (Join-Path $Dir "TrainingCache\vla\datasets"))) { $Dir = Split-Path -Parent $Dir }
    $Cache = Join-Path $Dir "TrainingCache"
}
$Python = Join-Path $Cache "venv-vla\Scripts\python.exe"
$Logs = Join-Path $Cache "vla\logs"
New-Item -ItemType Directory -Force $Logs, (Join-Path $Cache "vla\runs") | Out-Null
$Stamp = Get-Date -Format "yyyyMMdd-HHmmss"
$Console = Join-Path $Logs "train-$Stamp.log"
$Arguments = @("-u", "`"$(Join-Path $Here 'TrainSmolVla.py')`"", "--minutes", $Minutes, "--batch", $Batch, "--steps", $Steps, "--workers", $Workers, "--checkpoint-minutes", $CheckpointMinutes)
if ($Resume) { $Arguments += @("--resume", "`"$Resume`"") }
$Env:HF_HUB_OFFLINE = "1"
$Env:TRANSFORMERS_OFFLINE = "1"
$Process = Start-Process -FilePath $Python -ArgumentList $Arguments -RedirectStandardOutput $Console -RedirectStandardError "$Console.err" -WindowStyle Hidden -PassThru
"$($Process.Id)" | Out-File -FilePath (Join-Path $Cache "vla\runs\current.pid") -Encoding ascii
"Started TrainSmolVla.py (pid $($Process.Id)); console $Console; status $(Join-Path $Cache 'vla\STATUS.md')"
