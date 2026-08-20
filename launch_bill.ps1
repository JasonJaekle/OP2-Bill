<#
.SYNOPSIS
    Deploys and launches Bill (ROBOTIS-OP2) control system from the Windows PC.
    
.DESCRIPTION
    This script:
    1. Copies the latest server and camera streamer code to Bill via SCP
    2. Preserves Bill's calibrated servo offsets in /robotis/Data/config.ini
    3. Rebuilds the control server on Bill
    4. Kills any running demo/server, starts camera + server (in screen)
    5. Verifies port 5555 is reachable
    6. Launches the GUI on the PC

.NOTES
    Prerequisites:
    - Bill powered on and connected via Ethernet
    - PC Ethernet set to 192.168.123.1 subnet (192.168.123.100)
    - SSH key auth configured (legacy RSA flags handled automatically)
    - Python venv with opencv-python and pillow installed
#>

$ErrorActionPreference = "Stop"

# Configuration
$BillIPEthernet = "192.168.123.1"
$BillIPWifi = "192.168.50.107"
$BillUser = "robotis"
$BillPass = "111111"
$SSHOpts = @("-o", "PubkeyAcceptedAlgorithms=+ssh-rsa", "-o", "HostkeyAlgorithms=+ssh-rsa", "-o", "StrictHostKeyChecking=no")
$ProjectDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$VenvPython = Join-Path $ProjectDir ".venv\Scripts\python.exe"

# Files to deploy
$DeployFiles = @(
    "bill_control_server.cpp",
    "Makefile",
    "cam_stream.py",
    "start_services.sh"
)

function Write-Status($msg) { Write-Host "[*] $msg" -ForegroundColor Cyan }
function Write-Ok($msg) { Write-Host "[OK] $msg" -ForegroundColor Green }
function Write-Err($msg) { Write-Host "[ERR] $msg" -ForegroundColor Red }

# --- Step 0: Determine connection (Ethernet preferred, WiFi fallback) ---
Write-Status "Checking connectivity to Bill..."
$BillIP = $null

if (Test-Connection -ComputerName $BillIPEthernet -Count 1 -Quiet) {
    $BillIP = $BillIPEthernet
    Write-Ok "Bill reachable via Ethernet ($BillIP)"
} elseif (Test-Connection -ComputerName $BillIPWifi -Count 1 -Quiet) {
    $BillIP = $BillIPWifi
    Write-Host "[*] Ethernet not available, using WiFi ($BillIP)" -ForegroundColor Yellow
} else {
    Write-Err "Cannot reach Bill on Ethernet ($BillIPEthernet) or WiFi ($BillIPWifi)."
    Write-Err "Check that Bill is powered on and connected."
    exit 1
}

# --- Step 1: Deploy files via SCP ---
Write-Status "Deploying files to Bill..."
foreach ($file in $DeployFiles) {
    $localPath = Join-Path $ProjectDir $file
    if (-not (Test-Path $localPath)) {
        Write-Err "File not found: $localPath"
        exit 1
    }
    Write-Host "  Copying $file..."
    & scp @SSHOpts "$localPath" "${BillUser}@${BillIP}:~/bill_control/$file"
    if ($LASTEXITCODE -ne 0) {
        Write-Err "SCP failed for $file"
        exit 1
    }
}
Write-Ok "All files deployed"

# Deploy MP3 voice clips to Bill's audio directory
$mp3Dir = Join-Path $ProjectDir "mp3"
if (Test-Path $mp3Dir) {
    Write-Status "Deploying voice clips..."
    Get-ChildItem $mp3Dir -Filter "*.mp3" | ForEach-Object {
        Write-Host "  Copying $($_.Name)..."
        & scp @SSHOpts $_.FullName "${BillUser}@${BillIP}:/robotis/Data/mp3/$($_.Name)"
    }
    Write-Ok "Voice clips deployed"
}
# Also check for standalone mp3 files in project root
$introMp3 = Join-Path $ProjectDir "Introduction.mp3"
if (Test-Path $introMp3) {
    Write-Status "Deploying Introduction.mp3..."
    & scp @SSHOpts "$introMp3" "${BillUser}@${BillIP}:/robotis/Data/mp3/Introduction.mp3"
    Write-Ok "Introduction.mp3 deployed"
}

# Bill's config.ini contains robot-specific servo offsets. Never replace it with
# the PC copy, which only contains walking and head settings.
Write-Status "Verifying Bill's calibrated config.ini..."
& ssh @SSHOpts "${BillUser}@${BillIP}" "test -f /robotis/Data/config.ini"
if ($LASTEXITCODE -ne 0) {
    Write-Err "Bill's /robotis/Data/config.ini is missing."
    Write-Err "Restore the calibrated config before launching to avoid running without servo offsets."
    exit 1
}
Write-Ok "Bill's config.ini found; servo offsets will be preserved"

# --- Step 2: Build on Bill ---
Write-Status "Building bill_control on Bill..."
$buildOutput = & ssh @SSHOpts "${BillUser}@${BillIP}" "cd ~/bill_control && make clean && make 2>&1"
if ($LASTEXITCODE -ne 0) {
    Write-Err "Build failed:"
    $buildOutput | ForEach-Object { Write-Host "  $_" }
    exit 1
}
Write-Ok "Build successful"

# --- Step 3: Start services on Bill via start_services.sh ---
Write-Status "Starting services on Bill (kill demo, start server + camera)..."
$ErrorActionPreference = "Continue"
$startOutput = & ssh @SSHOpts "${BillUser}@${BillIP}" "echo $BillPass | sudo -S bash ~/bill_control/start_services.sh 2>&1"
$startExitCode = $LASTEXITCODE
$ErrorActionPreference = "Stop"
$startResult = $startOutput -join "`n"

# Parse server status
if ($startResult -match "SERVER_STATUS=OK") {
    Write-Ok "Control server started"
} else {
    Write-Err "Control server failed to start"
    $startOutput | ForEach-Object { Write-Host "  $_" -ForegroundColor Red }
    exit 1
}
if ($startResult -match "CAMERA_STATUS=OK") {
    Write-Ok "Camera streamer started"
} else {
    Write-Host "  [WARN] Camera streamer not running - camera may not be available" -ForegroundColor Yellow
}

# Verify port 5555 is reachable from this PC
Write-Status "Verifying server reachable on port 5555..."
$attempts = 0
$serverReady = $false
while ($attempts -lt 8 -and -not $serverReady) {
    Start-Sleep -Seconds 2
    $tcpTest = Test-NetConnection -ComputerName $BillIP -Port 5555 -InformationLevel Quiet -WarningAction SilentlyContinue 2>$null
    if ($tcpTest) { $serverReady = $true }
    $attempts++
}
if ($serverReady) {
    Write-Ok "Control server reachable on port 5555"
} else {
    Write-Err "Server process is running but port 5555 not reachable from this PC"
    Write-Host "  Check firewall or network. Server log:" -ForegroundColor Yellow
    & ssh @SSHOpts "${BillUser}@${BillIP}" "tail -30 /tmp/bill_control.log" 2>&1 | ForEach-Object { Write-Host "  $_" }
    exit 1
}

# --- Step 4: Launch GUI ---
Write-Status "Launching Bill Control GUI..."
if (-not (Test-Path $VenvPython)) {
    Write-Err "Python venv not found at $VenvPython"
    Write-Host "  Run: python -m venv .venv && .venv\Scripts\pip install opencv-python pillow"
    exit 1
}

$guiScript = Join-Path $ProjectDir "bill_gui.py"
Start-Process -FilePath $VenvPython -ArgumentList "`"$guiScript`"" -WorkingDirectory $ProjectDir

Write-Ok "GUI launched!"
Write-Host ""
Write-Host "=== Bill is ready ===" -ForegroundColor Green
Write-Host "  Camera stream: http://${BillIP}:8080/?action=stream"
Write-Host "  Control port:  ${BillIP}:5555"
Write-Host ""
Write-Host "To stop services on Bill:" -ForegroundColor Yellow
Write-Host "  ssh $($SSHOpts -join ' ') ${BillUser}@${BillIP} `"echo $BillPass | sudo -S bash -c 'killall bill_control; killall -9 python' 2>/dev/null`""
