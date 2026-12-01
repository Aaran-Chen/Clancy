# Bring a LoRA adapter trained on Qwen/Qwen3.8-27B into Ollama as clancy-pointer:27b, all on the CPU (the GPU can stay busy):
#   1. MergeLora.py      merge the adapter into the BF16 base, shard by shard  -> <Work>\merged   (~55 GB)
#   2. ConvertQwen35Gguf llama.cpp's converter, text model + MTP head, BF16     -> <Work>\bf16.gguf (~55 GB)
#   3. llama-quantize    Q4_K_M                                                -> <Work>\clancy-pointer-27b-Q4_K_M.gguf (~17 GB)
#   4. Modelfile         our GGUF + the projector blob qwen3.8:27b already uses (the vision side was frozen in training),
#                        qwen3.8:27b's RENDERER / PARSER / sampling, and the stage's temperature 0 (Modelfile.template)
#   5. ollama create clancy-pointer:27b (refused if that name exists, unless -Force), then ollama list
# Ollama 0.40.3 can't quantize a GGUF on create (only safetensors, to int4/int8/nvfp4/mxfp*) and rejects ADAPTER outright,
# hence llama-quantize and the full merge. Steps 1-3 never need Ollama; -SkipCreate stops before step 5.
# Run (PowerShell, from the repo root):
#   powershell -ExecutionPolicy Bypass -File "back end\training\ImportTo27b.ps1" -Adapter TrainingCache\runs\<run> [-Work TrainingCache\import\<run>] [-Force] [-SkipCreate] [-KeepIntermediates]
param(
    [Parameter(Mandatory = $true)][string]$Adapter,
    [string]$Name = "clancy-pointer:27b",
    [string]$Work = "",
    [string]$Cache = "",
    [string]$Projector = "$HOME\.ollama\models\blobs\sha256-ac3714bfdddeca31351f2752bf1a63f266f4df87c0b68c895e44945ca704448e",
    [int]$Workers = 3,
    [switch]$Force,
    [switch]$SkipCreate,
    [switch]$KeepIntermediates
)
$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
if (-not $Cache) { $Cache = Join-Path (Split-Path -Parent (Split-Path -Parent $Here)) "TrainingCache" }
$Cache = (Resolve-Path $Cache).Path
$Adapter = (Resolve-Path $Adapter).Path
if (-not $Work) { $Work = Join-Path $Cache ("import\" + (Split-Path -Leaf $Adapter)) }
$Work = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Work)   # absolute: the Modelfile's FROM needs it
$Python = Join-Path $Cache "venv\Scripts\python.exe"
$Base = Join-Path $Cache "models\Qwen3.8-27B"
$LlamaCpp = Join-Path $Cache "llama.cpp"
$Quantize = Join-Path $LlamaCpp "bin-win-cpu\llama-quantize.exe"
$Merged = Join-Path $Work "merged"
$Bf16 = Join-Path $Work "bf16.gguf"
$Q4 = Join-Path $Work "clancy-pointer-27b-Q4_K_M.gguf"
$Modelfile = Join-Path $Work "Modelfile"
$env:CUDA_VISIBLE_DEVICES = ""          # CPU only: the GPU may still be training
$env:PYTHONUTF8 = "1"
New-Item -ItemType Directory -Force $Work | Out-Null
$Log = Join-Path $Work "import.log"
function Say($Text) { $Line = "[{0:HH:mm:ss}] {1}" -f (Get-Date), $Text; Write-Host $Line; Add-Content -Encoding utf8 $Log $Line }
function Text($Item) { if ($Item -is [System.Management.Automation.ErrorRecord]) { $Item.Exception.Message } else { "$Item" } }   # native stderr lines as plain text
function Run($What, [scriptblock]$Block) {
    $Started = Get-Date; Say "$What ..."
    $Old = $ErrorActionPreference; $ErrorActionPreference = "Continue"   # native stderr (progress, logging) is not an error
    $global:LASTEXITCODE = 0
    & $Block
    $Code = $LASTEXITCODE; $ErrorActionPreference = $Old
    if ($Code) { throw "$What failed (exit $Code); see $Log" }
    Say ("$What done in {0:N0} s" -f ((Get-Date) - $Started).TotalSeconds)
}

# 0. Everything there before an hour of work starts.
foreach ($Need in @($Python, $Base, $Quantize, (Join-Path $LlamaCpp "convert_hf_to_gguf.py"), $Projector, (Join-Path $Adapter "adapter_model.safetensors"), (Join-Path $Adapter "adapter_config.json"))) {
    if (-not (Test-Path $Need)) { throw "missing: $Need" }
}
$Free = (Get-PSDrive (Split-Path -Qualifier $Work).TrimEnd(":")).Free / 1GB
if ($Free -lt 140) { throw ("only {0:N0} GB free on the drive of $Work; the route needs ~130 GB at its peak" -f $Free) }
$Ollama = Get-Command ollama -ErrorAction SilentlyContinue
if (-not $SkipCreate -and -not $Ollama) { throw "ollama is not on PATH (or use -SkipCreate)" }
if (-not $SkipCreate) {
    & ollama list | Out-Null
    if ($LASTEXITCODE) { throw "ollama isn't answering (start it, or use -SkipCreate to stop before ollama create)" }
    if (-not $Force -and (& ollama list | Select-String -SimpleMatch ($Name + " ") -Quiet)) { throw "$Name already exists in Ollama; pass -Force to replace it" }
}
Say "adapter $Adapter -> $Name, work folder $Work"
$Total = Get-Date

# 1. Merge (skipped when a finished merge of this adapter is already there).
$Report = Join-Path $Merged "merge_report.json"
$Done = (Test-Path $Report) -and ((Get-Content $Report -Raw | ConvertFrom-Json).adapter -eq $Adapter)
if (-not $Done) {
    if (Test-Path $Merged) { Remove-Item -Recurse -Force $Merged }
    Run "merge" { & $Python (Join-Path $Here "MergeLora.py") --base $Base --adapter $Adapter --out $Merged --workers $Workers 2>&1 | ForEach-Object { Text $_ } | Tee-Object -Append -FilePath $Log }
} else { Say "merge already done ($Report)" }

# 2. BF16 GGUF of the text model (and its MTP head), the tensor layout qwen3.8:27b has.
if (Test-Path $Bf16) { Remove-Item -Force $Bf16 }
Run "convert" { & $Python (Join-Path $Here "ConvertQwen35Gguf.py") --llama-cpp $LlamaCpp $Merged --outfile $Bf16 --outtype bf16 --model-name "clancy-pointer-27b" 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -notmatch "Writing:" } | Tee-Object -Append -FilePath $Log }

if (-not $KeepIntermediates) { Remove-Item -Recurse -Force $Merged; Say "removed the merged folder" }

# 3. Q4_K_M.
if (Test-Path $Q4) { Remove-Item -Force $Q4 }
Run "quantize" { & $Quantize $Bf16 $Q4 Q4_K_M ([Environment]::ProcessorCount) 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -match "llama_model_quantize_impl: (model size|quant size)|error|failed" } | Tee-Object -Append -FilePath $Log }
Run "check" { & $Python (Join-Path $Here "CheckQwen35Gguf.py") $Q4 2>&1 | ForEach-Object { Text $_ } | Tee-Object -Append -FilePath $Log }
if (-not $KeepIntermediates) { Remove-Item -Force $Bf16; Say "removed the BF16 GGUF" }

# 4. Modelfile: qwen3.8:27b's own (renderer, parser, sampling), the stage's defaults from Modelfile.template on top.
$Lines = @(
    "# $Name : $Adapter merged into Qwen3.8-27B, Q4_K_M; projector = qwen3.8:27b's (vision frozen in training)",
    "FROM $Q4",
    "FROM $Projector",
    "TEMPLATE {{ .Prompt }}",
    "RENDERER qwen3.8",
    "PARSER qwen3.5",
    "PARAMETER top_k 20",
    "PARAMETER top_p 0.95",
    "PARAMETER draft_num_predict 4",
    "PARAMETER min_p 0",
    "PARAMETER presence_penalty 0",
    "PARAMETER repeat_penalty 1"
)
$Lines += (Get-Content (Join-Path $Here "Modelfile.template") | Where-Object { $_ -match "^PARAMETER " })
Set-Content -Encoding ascii $Modelfile $Lines
Say "Modelfile: $Modelfile"
if ($SkipCreate) { Say ("stopped before ollama create (-SkipCreate); total {0:N0} s. Next: ollama create $Name -f `"$Modelfile`"" -f ((Get-Date) - $Total).TotalSeconds); exit 0 }

# 5. Into Ollama.
Run "ollama create" { & ollama create $Name -f $Modelfile 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -notmatch "copying file|^\s*$" } | Tee-Object -Append -FilePath $Log }
& ollama list | Tee-Object -Append -FilePath $Log
& ollama show $Name | Tee-Object -Append -FilePath $Log
Say ("all done in {0:N0} s. In the app: Settings > AI framework > Qwen + Spatial, Pointing model: $Name" -f ((Get-Date) - $Total).TotalSeconds)


