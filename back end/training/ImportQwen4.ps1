# Bring a Qwen4-35B-A3B LoRA adapter (TrainQwen4.py checkpoint) into Ollama, without the BF16 detour:
#   1. llama.cpp's convert_lora_to_gguf.py (TrainingCache\llama.cpp-latest, knows qwen4exp)  -> <Work>\lora.gguf (~100 MB)
#   2. MergeLoraIntoGguf.py: Ollama's own qwen4:35b-a3b-q4_K_M blob with the touched tensors rewritten (Q8_0)
#                                                                                           -> <Work>\<name>.gguf (~37 GB)
#   3. Modelfile: that GGUF + the base's projector blob (vision frozen in training), the base's TEMPLATE / RENDERER /
#      PARSER / PARAMETER lines
#   4. ollama create <Name> (refused if the name exists, unless -Force), on the Ollama at $env:OLLAMA_HOST
# Ollama 0.40.21 refuses ADAPTER ("LoRA adapters are no longer supported"), hence the merge.
# Run (PowerShell, from the repo root):
#   powershell -ExecutionPolicy Bypass -File "back end\training\ImportQwen4.ps1" -Adapter TrainingCache\runs\<run>\checkpoint-N [-Name clancy-qwen4-r1] [-Hosts 127.0.0.1:11435,127.0.0.1:11434] [-Force] [-SkipCreate]
param(
    [Parameter(Mandatory = $true)][string]$Adapter,
    [string]$Name = "clancy-qwen4-r1",
    [string]$BaseModel = "qwen4:35b-a3b-q4_K_M",
    [string[]]$Hosts = @("127.0.0.1:11435"),
    [string]$Work = "",
    [string]$Type = "Q8_0",
    [switch]$Force,
    [switch]$SkipCreate
)
$ErrorActionPreference = "Stop"
$Hosts = @($Hosts | ForEach-Object { $_ -split "," } | Where-Object { $_ })   # -File passes "a,b" as one string
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Cache = Join-Path (Split-Path -Parent (Split-Path -Parent $Here)) "TrainingCache"
$Adapter = (Resolve-Path $Adapter).Path
if (-not $Work) { $Work = Join-Path $Cache ("import\qwen4-" + (Split-Path -Leaf (Split-Path -Parent $Adapter)) + "-" + (Split-Path -Leaf $Adapter)) }
$Work = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Work)
$Python = Join-Path $Cache "venv-qwen4\Scripts\python.exe"
$LlamaCpp = Join-Path $Cache "llama.cpp-latest"
$CfgDir = Join-Path $Cache "models\Qwen4-35B-A3B-cfg"   # config.json only: convert_lora_to_gguf indexes base tensors when an index is present
New-Item -ItemType Directory -Force $Work, $CfgDir | Out-Null
Copy-Item -Force (Join-Path $Cache "models\Qwen4-35B-A3B\config.json") $CfgDir
$Log = Join-Path $Work "import.log"
function Say($Text) { $Line = "[{0:HH:mm:ss}] {1}" -f (Get-Date), $Text; Write-Host $Line; Add-Content -Encoding utf8 $Log $Line }
function Text($Item) { if ($Item -is [System.Management.Automation.ErrorRecord]) { $Item.Exception.Message } else { "$Item" } }
function Run($What, [scriptblock]$Block) {
    $Started = Get-Date; Say "$What ..."
    $Old = $ErrorActionPreference; $ErrorActionPreference = "Continue"
    $global:LASTEXITCODE = 0
    & $Block
    $Code = $LASTEXITCODE; $ErrorActionPreference = $Old
    if ($Code) { throw "$What failed (exit $Code); see $Log" }
    Say ("$What done in {0:N0} s" -f ((Get-Date) - $Started).TotalSeconds)
}
$env:PYTHONIOENCODING = "utf-8"; $env:CUDA_VISIBLE_DEVICES = ""
$env:OLLAMA_HOST = $Hosts[0]
$BaseFile = (& ollama show $BaseModel --modelfile | Select-String "^FROM " | ForEach-Object { $_.Line.Substring(5).Trim() })
if ($BaseFile.Count -ne 2) { throw "expected 2 FROM lines (model + projector) in $BaseModel's Modelfile, got $($BaseFile.Count)" }
$BaseGguf, $Projector = $BaseFile[0], $BaseFile[1]
$Directives = & ollama show $BaseModel --modelfile | Select-String "^(TEMPLATE|RENDERER|PARSER|PARAMETER) " | ForEach-Object { $_.Line }
Say "adapter $Adapter -> $Name; base $BaseModel ($BaseGguf); work $Work"

$Lora = Join-Path $Work "lora.gguf"
Run "convert LoRA" { & $Python (Join-Path $LlamaCpp "convert_lora_to_gguf.py") --base $CfgDir --outfile $Lora --outtype f16 $Adapter 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -notmatch "INFO:hf-to-gguf:blk|Writing:" } | Tee-Object -Append -FilePath $Log }
$Merged = Join-Path $Work "$Name.gguf"
$env:PYTHONPATH = Join-Path $LlamaCpp "gguf-py"
Run "merge into $BaseModel" { & $Python (Join-Path $Here "MergeLoraIntoGguf.py") --base $BaseGguf --lora $Lora --out $Merged --type $Type --name $Name 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -notmatch "Writing" } | Tee-Object -Append -FilePath $Log }
$Modelfile = Join-Path $Work "Modelfile"
Set-Content -Encoding ascii $Modelfile (@("# $Name : $Adapter merged into $BaseModel ($Type for the touched tensors)", "FROM $Merged", "FROM $Projector") + $Directives)
Say "Modelfile: $Modelfile"
if ($SkipCreate) { Say "stopped before ollama create (-SkipCreate)"; exit 0 }
$Created = $null
foreach ($H in $Hosts) {
    $env:OLLAMA_HOST = $H
    & ollama list | Out-Null
    if ($LASTEXITCODE) { Say "ollama on $H isn't answering: skipped"; continue }
    if ($Created -and (& ollama list | Select-String -SimpleMatch ($Name + ":latest") | Select-String -SimpleMatch $Created -Quiet)) { Say "$H shares the model store: $Name ($Created) already there"; continue }
    if (-not $Force -and (& ollama list | Select-String -SimpleMatch ($Name + ":latest ") -Quiet)) { throw "$Name already exists on $H; pass -Force to replace it" }
    Run "ollama create on $H" { & ollama create $Name -f $Modelfile 2>&1 | ForEach-Object { Text $_ } | Where-Object { "$_" -match "success|error|Error" } | Tee-Object -Append -FilePath $Log }
    & ollama show $Name | Tee-Object -Append -FilePath $Log | Out-Null
    $Created = ((& ollama list | Select-String -SimpleMatch ($Name + ":latest") | Select-Object -First 1).Line -split "\s+")[1]
}
Say "done: $Name"
