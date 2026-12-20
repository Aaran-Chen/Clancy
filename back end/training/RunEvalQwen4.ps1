# Evaluate one Qwen4 model on the app's Ollama (11435) with round 2's harness, then unload it:
#   EvalRound2.py (held-out sets, 100 per set)  -> TrainingCache\eval\round2\<tag>-<set>.json
#   TaskReplay.py trash / checkins / latency     -> TrainingCache\eval\compare-2026-12-03\{trash,checkins,latency}-<tag>.json
# Same settings as results.md (TaskReplay: the app's request, temperature 0.2; sets: temperature 0, JSON mode).
#   EvalGroundingQwen4.py / EvalVisionQwen4.py      -> TrainingCache\eval\{grounding,vision}\*-<tag>.json
#   TaskReplay.py r1fail (clancy-qwen4-r1's live failure prompts of 12-04) -> compare-2026-12-03\r1fail-<tag>.json
#   powershell -ExecutionPolicy Bypass -File "back end\training\RunEvalQwen4.ps1" -Model clancy-qwen4-vision -Tag qwen4vision [-Parts grounding,vision,checkins,r1fail,trash,sets,latency]
param(
    [Parameter(Mandatory = $true)][string]$Model,
    [Parameter(Mandatory = $true)][string]$Tag,
    [string[]]$Parts = @("grounding", "vision", "checkins", "r1fail", "trash", "sets", "latency")
)
$ErrorActionPreference = "Continue"
$Parts = @($Parts | ForEach-Object { $_ -split "," } | Where-Object { $_ })   # -File passes "a,b" as one string
$Repo = Split-Path -Parent (Split-Path -Parent (Split-Path -Parent $MyInvocation.MyCommand.Path))
$Cmp = "$Repo\TrainingCache\eval\compare-2026-12-03"
$Tr = "$Repo\back end\training"
$Out = "$Repo\TrainingCache\eval\round2"
$Py = "C:\Users\Aaran\AppData\Local\Programs\Python\Python312\python.exe"
$Log = "$Out\run-eval-qwen4.txt"
$env:OLLAMA_BASE_URL = "http://127.0.0.1:11435"; $env:CLANCY_APP_MODEL = "qwen4:35b-a3b-q4_K_M"
$env:PYTHONIOENCODING = "utf-8"; $env:PYTHONUNBUFFERED = "1"
function Say($T) { $L = "[{0:HH:mm:ss}] {1}" -f (Get-Date), $T; Add-Content -Encoding utf8 $Log $L; Write-Host $L }
if ($Parts -contains "sets") { Say "$Model ($Tag): EvalRound2"; Push-Location $Tr; & $Py EvalRound2.py --model $Model --tag $Tag --per-set 100 *>> "$Out\log-$Tag-sets.txt"; Pop-Location }
# Grounding replay on the held-out 12-04 captures, and the held-out RefCOCO / Open Images recognition set.
if ($Parts -contains "grounding") { Say "$Model ($Tag): grounding replay"; Push-Location $Tr; & $Py EvalGroundingQwen4.py --model $Model --tag $Tag *> "$Repo\TrainingCache\logs\eval-grounding-$Tag.log"; Pop-Location }
if ($Parts -contains "vision") { Say "$Model ($Tag): held-out recognition"; Push-Location $Tr; & $Py EvalVisionQwen4.py --model $Model --tag $Tag *> "$Repo\TrainingCache\logs\eval-vision-$Tag.log"; Pop-Location }
Push-Location $Cmp
if ($Parts -contains "r1fail") { Say "$Model ($Tag): r1 failure prompts"; & $Py TaskReplay.py r1fail --model $Model --tag $Tag *> "log-$Tag-r1fail.txt" }
if ($Parts -contains "trash") { Say "$Model ($Tag): trash replay"; & $Py TaskReplay.py trash --model $Model --tag $Tag --runs 5 *> "log-$Tag-trash.txt" }
if ($Parts -contains "checkins") { Say "$Model ($Tag): check-in replay"; & $Py TaskReplay.py checkins --model $Model --tag $Tag --repeat-asks 3 *> "log-$Tag-checkins.txt" }
if ($Parts -contains "latency") { Say "$Model ($Tag): latency"; & $Py TaskReplay.py latency --model $Model --tag $Tag *> "log-$Tag-latency.txt" }
Say "$Model ($Tag): unloading"
& $Py -c "import Common; Common.Unload('$Model')"
Pop-Location
Say "$Model ($Tag): done"
