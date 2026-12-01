# Starts a skill policy server (SkillPolicyServer.py: System 1 of Qwen + Skills) in its own Python
# (TrainingCache\venv-vla), detached, on 127.0.0.1 only. The bridge (SkillPolicy.VlaSkill) finds it there; Settings >
# AI framework shows it as ready. It moves nothing by itself: the bridge gates every chunk.
#
# One server per skill policy, each on its own port, so both can run at once:
#   -Policy smolvla (the default)  SmolVLA on 8766, for "Clancy + SmolVLA"
#   -Policy pi05                   pi0.5 on 8767, for "Clancy + pi0.5" (about 9 GB of GPU memory; it takes a minute or
#                                  two to load 14.5 GB of base weights). Until a fine-tuned run exists it loads the base
#                                  checkpoint, which the app shows as "not trained yet": dry runs only, no sign-off.
#
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1"                  the newest SmolVLA run
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1" -Checkpoint <run folder>
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1" -Policy pi05      the newest pi0.5 run, else the base
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1" -Policy pi05 -Checkpoint <run folder>
#   powershell -NoProfile -ExecutionPolicy Bypass -File "back end\StartSkillPolicyServer.ps1" [-Policy pi05] -Stop
#
# A new checkpoint needs Aaran's sign-off again (Settings > AI framework) before skills move the arm, and each policy
# has its own sign-off.
# SmolVLA: 5 denoising steps (not the checkpoint's 10): on 2026-11-18's held-out data both lower error (5.3 vs 5.8 units)
# and about half the time per chunk. pi0.5 keeps its own 10 until a run is scored.
param([string]$Checkpoint = "", [ValidateSet("smolvla", "pi05")][string]$Policy = "smolvla", [int]$Port = 0, [int]$NumSteps = -1,
      [switch]$Stop, [string]$Cache = "", [string]$Venv = "venv-vla")
$Here = $PSScriptRoot
if (-not $Cache) {
    $Dir = $Here
    while ($Dir -and -not (Test-Path (Join-Path $Dir "TrainingCache\vla\datasets"))) { $Dir = Split-Path -Parent $Dir }
    $Cache = Join-Path $Dir "TrainingCache"
}
$Pi = $Policy -eq "pi05"
if (-not $Port) { $Port = $(if ($Pi) { 8767 } else { 8766 }) }
if ($NumSteps -lt 0) { $NumSteps = $(if ($Pi) { 0 } else { 5 }) }
# SmolVLA's files keep the names they always had; pi0.5's carry its name.
$Name = $(if ($Pi) { "policy-server-pi05" } else { "policy-server" })
$PidFile = Join-Path $Cache "vla\logs\$Name.pid"
if ($Stop) {
    if (Test-Path $PidFile) { Stop-Process -Id ([int](Get-Content $PidFile)) -Force -ErrorAction SilentlyContinue; Remove-Item $PidFile }
    "Skill policy server ($Policy) stopped"
    return
}
if (-not $Checkpoint) {
    # The newest full run of this policy with a checkpoint (not a smoke test); for pi0.5, else the base checkpoint.
    $Prefix = $(if ($Pi) { "pi05-*" } else { "smolvla-*" })
    $Run = Get-ChildItem (Join-Path $Cache "vla\runs") -Directory -Filter $Prefix | Where-Object { $_.Name -notlike "*smoke*" -and (Test-Path (Join-Path $_.FullName "LAST.txt")) } |
        Sort-Object LastWriteTime -Descending | Select-Object -First 1
    if ($Run) { $Checkpoint = $Run.FullName }
    elseif ($Pi) {
        $Checkpoint = Join-Path $Cache "vla\models\lerobot__pi05_base"
        if (-not (Test-Path (Join-Path $Checkpoint "model.safetensors"))) { throw "No pi0.5 run and no base checkpoint in ${Checkpoint}: run back end\training\InstallPi05.ps1 first" }
    }
    else { throw "No trained run with a checkpoint in $(Join-Path $Cache 'vla\runs'): pass -Checkpoint" }
}
$Python = Join-Path $Cache "$Venv\Scripts\python.exe"
$Log = Join-Path $Cache "vla\logs\$Name.log"
$Env:HF_HUB_OFFLINE = "1"
$Env:TRANSFORMERS_OFFLINE = "1"
$Process = Start-Process -FilePath $Python -ArgumentList @("-u", "`"$(Join-Path $Here 'SkillPolicyServer.py')`"", "--policy", $Policy, "--checkpoint", "`"$Checkpoint`"", "--port", $Port, "--num-steps", $NumSteps) `
    -RedirectStandardOutput $Log -RedirectStandardError "$Log.err" -WindowStyle Hidden -PassThru
"$($Process.Id)" | Out-File -FilePath $PidFile -Encoding ascii
"Skill policy server ($Policy) starting (pid $($Process.Id)) on http://127.0.0.1:$Port with $Checkpoint; log $Log"
