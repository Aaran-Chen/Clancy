$ErrorActionPreference = "Stop"
$AppRoot = Split-Path -Parent $PSScriptRoot
$RepoRoot = Split-Path -Parent $AppRoot
$BackendRoot = Join-Path $RepoRoot "back end"
$PythonPath = "python"
$CachePath = Join-Path $RepoRoot ".backend-python.txt"
if (Test-Path -LiteralPath $CachePath) { $PythonPath = (Get-Content -LiteralPath $CachePath -Raw).Trim() }
# The processes listening on port 8000: no remote end, a real owner. Not -State Listen: on 2026-10-30 two ghost
# sockets on 127.0.0.1:8000 (owner pid 0, a State outside the enum) made that filter return nothing, so the real bridge
# was never stopped, the new one failed to bind, and the old one passed every version check below. Not netstat either:
# run from a sandboxed shell it listed only the ghosts.
function PortOwners { @(Get-NetTCPConnection -LocalPort 8000 -ErrorAction SilentlyContinue | Where-Object { $_.RemotePort -eq 0 -and $_.OwningProcess -ne 0 } | ForEach-Object { [int]$_.OwningProcess } | Sort-Object -Unique) }
# Every running bridge: a Python process started as each launcher starts it (a shell whose command only mentions it is not one).
function Bridges { @(Get-CimInstance Win32_Process | Where-Object { $_.Name -match '^python' -and $_.CommandLine -match '-m\s+uvicorn\s+bridge_server:app\b' -and $_.CommandLine -match '--port\s+"?8000\b' }) }
# @(): a single CIM process has no .Count in Windows PowerShell 5.1, which would skip the stop below.
$Old = @(Bridges)
if (@(PortOwners | Where-Object { $_ -notin $Old.ProcessId }).Count) { throw "Port 8000 belongs to another application." }
if ($Old.Count) {
    $ReadState = @'
import asyncio, json, websockets
async def Read():
    async with websockets.connect('ws://127.0.0.1:8000/ws', open_timeout=3) as Socket:
        State = json.loads(await Socket.recv())
        if State.get('arm_connected') or State.get('torque'):
            raise RuntimeError('Disconnect the arm before restarting the bridge')
        print('disconnected')
asyncio.run(Read())
'@
    $ReadResult = $ReadState | & $PythonPath -
    if ($LASTEXITCODE -ne 0 -or $ReadResult -ne "disconnected") { throw "Bridge restart cancelled: arm is not confirmed disconnected." }
    # Confirmed disconnected, so terminating this bridge cannot leave a motor stream active. The whole tree: its
    # route-check workers (RouteCheckPool.py) are its children.
    foreach ($Process in $Old) { taskkill /T /F /PID $Process.ProcessId 2>&1 | Out-Null }
    for ($Attempt = 0; $Attempt -lt 20 -and @(Get-Process -Id $Old.ProcessId -ErrorAction SilentlyContinue).Count; $Attempt++) { Start-Sleep -Milliseconds 250 }
    if (@(Get-Process -Id $Old.ProcessId -ErrorAction SilentlyContinue).Count) { throw "The old bridge did not stop." }
}
# The code version the running bridge must report: the same file the bridge and the page read (back end/BridgeVersion.json).
# Every older version string below also matched a bridge running day-old code (2026-10-06), so this one is required too.
$ExpectedBridgeVersion = (Get-Content -LiteralPath (Join-Path $BackendRoot "BridgeVersion.json") -Raw | ConvertFrom-Json).Version
# Start-Process empties the logs it writes to: keep the stopped bridge's instead (every one; LogRotation.py).
try { & $PythonPath (Join-Path $BackendRoot "LogRotation.py") (Join-Path $AppRoot "api-output.log") (Join-Path $AppRoot "api-error.log") --always --cap-mb 20 --keep 3 | Out-Null } catch { }
# --no-proxy-headers: the bridge is behind no proxy, so the client address RemoteAccess.py sees is the real peer's
# (uvicorn's default rewrote a loopback client's from X-Forwarded-For).
$Bridge = Start-Process -PassThru -WindowStyle Hidden -FilePath $PythonPath `
    -ArgumentList @("-m", "uvicorn", "bridge_server:app", "--host", "0.0.0.0", "--port", "8000", "--no-proxy-headers") `
    -WorkingDirectory $BackendRoot `
    -RedirectStandardOutput (Join-Path $AppRoot "api-output.log") `
    -RedirectStandardError (Join-Path $AppRoot "api-error.log")
for ($Attempt = 0; $Attempt -lt 40; $Attempt++) {
    Start-Sleep -Milliseconds 250
    if ($Bridge.HasExited) { throw "Bridge exited. Check api-error.log." }
    $Health = $null
    try { $Health = Invoke-RestMethod -Uri "http://127.0.0.1:8000/health" -TimeoutSec 1 } catch { }
    if ($Health -and $Health.bridge_version -eq $ExpectedBridgeVersion -and $Health.safety_version -eq "hold-v4" -and $Health.access_version -eq "remote-password-v1" -and $Health.protection_version -eq "auto-coast-v2-confirmed" -and $Health.calibration_version -eq "archive-v2" -and $Health.cad_version -eq "so101-urdf-v1" -and $Health.ik_solver_version -eq "all-poses-v2" -and $Health.collision_version -eq "robot-body-cad-exact-v8" -and $Health.route_planner_version -eq "flyby-cad-exact-v8" -and $Health.speed_control_version -eq "throttle-v2" -and $Health.motion_speed_maximum_multiplier -eq 25) {
        # Only the new process counts: another bridge answering would pass the version checks too.
        if (@(PortOwners) -contains $Bridge.Id -and @(Bridges | Where-Object { $_.ProcessId -ne $Bridge.Id }).Count -eq 0) {
            Write-Output "Updated bridge loaded. Arm remains disconnected."
            exit 0
        }
        throw "Another bridge is serving port 8000, not the new one (pid $($Bridge.Id))."
    }
}
throw "Updated bridge did not become ready."
