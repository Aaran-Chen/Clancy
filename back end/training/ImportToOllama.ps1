# Bring a fine-tuned pointer into Ollama as clancy-pointer:8b, then pick it in Settings > AI framework > Pointing model.
# NOT RUN by the agent that wrote it: it needs llamafactory (and, for the GGUF route, llama.cpp), and it loads models.
# Run it on the PC Rig after the training run, with Clancy idle:
#   powershell -File "back end\training\ImportToOllama.ps1" -Export <ExportPointingSft folder> [-Name clancy-pointer:8b] [-Route safetensors|gguf]
# Route "safetensors" (default): Ollama imports the merged model directly (ollama create --quantize), when its
# converter knows the architecture (check `ollama create --help` and Ollama's import docs for Qwen3-VL first).
# Route "gguf": llama.cpp converts it (the language model and the vision projector, mmproj) and quantizes it.
param(
    [Parameter(Mandatory = $true)][string]$Export,
    [string]$Name = "clancy-pointer:8b",
    [ValidateSet("safetensors", "gguf")][string]$Route = "safetensors",
    [string]$LlamaCpp = "$HOME\Code\llama.cpp",
    [string]$Quantize = "q4_K_M"
)
$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Merged = Join-Path $Export "runs\pointer-8b-merged"

# 1. Merge the LoRA into the base (BF16), with the export folder filled into the recipe.
$Recipe = Join-Path $Export "runs\merge_8b.yaml"
New-Item -ItemType Directory -Force (Split-Path $Recipe) | Out-Null
(Get-Content (Join-Path $Here "recipes\merge_8b.yaml") -Raw).Replace("<EXPORT>", $Export.Replace("\", "/")) | Set-Content -Encoding utf8 $Recipe
if (-not (Test-Path (Join-Path $Merged "config.json"))) { llamafactory-cli export $Recipe; if ($LASTEXITCODE) { throw "merge failed" } }

# 2. The Modelfile: the pointer answers in the stage's strict JSON, at temperature 0, like the stage asks.
$Modelfile = Join-Path $Export "runs\Modelfile"
$Template = Get-Content (Join-Path $Here "Modelfile.template") -Raw
if ($Route -eq "safetensors") {
    $Template.Replace("<FROM>", "FROM $Merged").Replace("<PROJECTOR>", "") | Set-Content -Encoding utf8 $Modelfile
    ollama create $Name --quantize $Quantize -f $Modelfile
} else {
    $Gguf = Join-Path $Export "runs\pointer-8b-f16.gguf"; $Mmproj = Join-Path $Export "runs\pointer-8b-mmproj-f16.gguf"
    $Small = Join-Path $Export "runs\pointer-8b-$Quantize.gguf"
    python (Join-Path $LlamaCpp "convert_hf_to_gguf.py") $Merged --outfile $Gguf --outtype f16
    python (Join-Path $LlamaCpp "convert_hf_to_gguf.py") $Merged --outfile $Mmproj --outtype f16 --mmproj
    & (Join-Path $LlamaCpp "build\bin\Release\llama-quantize.exe") $Gguf $Small $Quantize.ToUpper()
    $Template.Replace("<FROM>", "FROM $Small").Replace("<PROJECTOR>", "FROM $Mmproj") | Set-Content -Encoding utf8 $Modelfile
    ollama create $Name -f $Modelfile
}
if ($LASTEXITCODE) { throw "ollama create failed" }

# 3. A quick look, then the evaluation on the fixed test set (it loads the model: Clancy idle).
ollama show $Name
python (Join-Path $Here "EvalPointing.py") --replay $Name
Write-Host "Done. In the app: Settings > AI framework > Qwen + Spatial, Pointing model: $Name"
