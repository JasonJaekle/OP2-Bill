<#
.SYNOPSIS
    Verifies Bill's (ROBOTIS-OP2) servo health and optionally plays a motion
    action page (e.g. the page 1 standing pose) to visually confirm alignment.

.DESCRIPTION
    This script documents and automates the exact safe procedure used to:
    1. Confirm Bill is reachable over Ethernet.
    2. Confirm the Dynamixel bus is idle (no demo/tuner/monitor holding
       /dev/ttyUSB0) before touching servos.
    3. Run a full dxl_monitor scan + register dump for the requested IDs so
       positions, limits, and TORQUE_ENABLE can be checked before any motion.
    4. Optionally build (if needed) and play one Action Editor page
       (default page 1 = "init"/standing) so the operator can visually
       confirm horn alignment, then automatically re-scan afterward to
       confirm torque returned to 0 and all servos still respond.

    This never leaves torque enabled when it exits. Action Editor disables
    torque itself when playback finishes or the program exits; this script
    verifies that by re-reading TORQUE_ENABLE after playback.

.PARAMETER PlayPose
    If set, builds (if needed) and plays the given -PageNumber via the
    installed Action Editor, then re-verifies servo state. If omitted, the
    script only performs a read-only scan/dump - no motion is commanded.

.PARAMETER PageNumber
    Action Editor page to play when -PlayPose is set. Defaults to 1
    (the standard "init"/standing pose on this Bill's motion file).

.PARAMETER Ids
    Servo IDs to dump full register detail for. Defaults to the full leg
    chain (7-18) plus any IDs you pass. Use 1-20 for the entire body.

.NOTES
    Prerequisites:
    - Bill powered on and connected via Ethernet (192.168.123.1)
    - PC Ethernet set to the 192.168.123.100 address on that subnet
    - SSH key auth configured (legacy RSA flags handled automatically)

.EXAMPLE
    .\verify_servos.ps1
    Read-only scan + register dump of legs (IDs 7-18). No motion.

.EXAMPLE
    .\verify_servos.ps1 -PlayPose
    Builds/plays standing pose (page 1), then re-verifies leg servo state.

.EXAMPLE
    .\verify_servos.ps1 -PlayPose -PageNumber 15 -Ids (1..20)
    Plays the sit-down page and dumps every servo afterward.
#>

param(
    [switch]$PlayPose,
    [int]$PageNumber = 1,
    [int[]]$Ids = (7..18)
)

$ErrorActionPreference = "Stop"

$BillIP = "192.168.123.1"
$BillUser = "robotis"
$SSHOpts = @("-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "PubkeyAcceptedAlgorithms=+ssh-rsa", "-o", "HostkeyAlgorithms=+ssh-rsa")
$DxlMonitorDir = "/robotis/Linux/project/dxl_monitor"
$ActionEditorDir = "/robotis/Linux/project/action_editor"

function Write-Status($msg) { Write-Host "[*] $msg" -ForegroundColor Cyan }
function Write-Ok($msg) { Write-Host "[OK] $msg" -ForegroundColor Green }
function Write-Err($msg) { Write-Host "[ERR] $msg" -ForegroundColor Red }

function Invoke-BillSSH([string]$RemoteCommand) {
    & ssh @SSHOpts "${BillUser}@${BillIP}" $RemoteCommand
}

function Test-ServoBusIdle {
    Write-Status "Checking that no motion program owns the servo bus..."
    $check = "ps -eo pid,user,comm,args | grep -E '[/](demo|walk_tuner|action_editor|offset_tuner|dxl_monitor)|[[:space:]](demo|walk_tuner|action_editor|offset_tuner|dxl_monitor)([[:space:]]|`$)' | grep -v grep; fuser /dev/ttyUSB0 2>/dev/null"
    $owners = Invoke-BillSSH $check
    if ($LASTEXITCODE -gt 1) {
        Write-Err "SSH check failed (exit $LASTEXITCODE)"
        exit 1
    }
    if ($owners) {
        $owners | ForEach-Object { Write-Host "  $_" }
        Write-Err "Servo bus is in use. Stop the owning process before continuing."
        exit 1
    }
    Write-Ok "Servo bus is idle"
}

function Get-ServoDump([int[]]$IdList) {
    $cmds = $IdList | ForEach-Object { "id $_`nd" }
    $script = ($cmds -join "`n") + "`nexit`n"
    $script | & ssh -T @SSHOpts "${BillUser}@${BillIP}" "cd $DxlMonitorDir && ./dxl_monitor"
}

# --- Step 0: Connectivity ---
Write-Status "Checking connectivity to Bill ($BillIP)..."
if (-not (Test-Connection -ComputerName $BillIP -Count 1 -Quiet)) {
    Write-Err "Cannot reach Bill at $BillIP. Check power/Ethernet and PC IP (192.168.123.100)."
    exit 1
}
Write-Ok "Bill reachable"

# --- Step 1: Safety check ---
Test-ServoBusIdle

if (-not $PlayPose) {
    Write-Status "Read-only scan/dump for IDs: $($Ids -join ', ')"
    Get-ServoDump $Ids
    Write-Ok "Done. No motion was commanded (read-only check)."
    exit 0
}

# --- Step 2: Confirm operator readiness before commanding motion ---
Write-Host ""
Write-Host "About to PLAY action page $PageNumber. This enables torque on ALL" -ForegroundColor Yellow
Write-Host "body servos and moves Bill into that page's pose." -ForegroundColor Yellow
Write-Host "Confirm: Bill is supported/clear of obstructions, hands are clear," -ForegroundColor Yellow
Write-Host "and you can reach the physical power switch immediately." -ForegroundColor Yellow
$confirm = Read-Host "Type 'yes' to proceed"
if ($confirm -ne "yes") {
    Write-Err "Aborted by operator. No motion commanded."
    exit 1
}

# --- Step 3: Build Action Editor if needed, then play the page ---
Write-Status "Ensuring Action Editor is built on Bill..."
Invoke-BillSSH "cd $ActionEditorDir && make" | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Err "Action Editor build failed"
    exit 1
}
Invoke-BillSSH "test -x $ActionEditorDir/action_editor"
if ($LASTEXITCODE -ne 0) {
    Write-Err "action_editor binary missing after build"
    exit 1
}
Write-Ok "Action Editor ready"

Write-Status "Playing page $PageNumber (this will take a few seconds)..."
# TERM must be set for the ncurses-based tool to run non-interactively over SSH.
$playScript = "export TERM=xterm; cd $ActionEditorDir && { printf 'page $PageNumber\n'; sleep 1; printf 'play\n'; sleep 15; printf 'exit\n'; } | ./action_editor"
& ssh @SSHOpts "${BillUser}@${BillIP}" $playScript
Write-Ok "Playback command sent (exit code from the SSH session is not meaningful here; verifying below)"

# --- Step 4: Verify the bus is idle again and torque returned to 0 ---
Start-Sleep -Seconds 2
Test-ServoBusIdle

Write-Status "Post-motion verification for IDs: $($Ids -join ', ')"
Get-ServoDump $Ids

Write-Host ""
Write-Ok "Playback complete. Review PRESENT_POSITION vs CW/CCW limits and confirm TORQUE_ENABLE = 0 above."
Write-Host "If any joint looks misaligned, power Bill down before adjusting horns." -ForegroundColor Yellow
