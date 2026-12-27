param(
    [Parameter(Mandatory=$true)]
    [ValidateSet('tx','rx')]
    [string]$Role,
    [switch]$Check
)
$ErrorActionPreference = 'Stop'
try {
    $folder = Join-Path (Split-Path $PSScriptRoot -Parent) $Role
    $image = Join-Path $folder "ra08_$Role.bin"
    $flasher = Join-Path $PSScriptRoot 'flash_ra08.py'
    if (!(Test-Path -LiteralPath $image -PathType Leaf)) { throw 'Build both firmware files with build.py first. See README.md.' }
    $info = Get-Content -Raw -LiteralPath (Join-Path $folder 'firmware-manifest.json') | ConvertFrom-Json
    $sha = [Security.Cryptography.SHA256]::Create()
    try {
        $digest = [BitConverter]::ToString($sha.ComputeHash([IO.File]::ReadAllBytes($image))).Replace('-', '')
    } finally {
        $sha.Dispose()
    }
    if ($info.role -ne $Role -or $info.chip -ne 'ASR6601CB' -or $info.address -ne '0x08000000' -or
        $info.sha256 -ne $digest) {
        throw 'Firmware file or role mismatch.'
    }
    if (!(Test-Path -LiteralPath $flasher -PathType Leaf)) { throw 'Missing tools/flash_ra08.py.' }
    & python -B $flasher --help | Out-Null
    if ($LASTEXITCODE -ne 0) { throw 'Install Python 3 and run python -m pip install pyserial.' }
    $label = if ($Role -eq 'tx') { 'TX - TRANSMITTER' } else { 'RX - RECEIVER' }
    $peer = if ($Role -eq 'tx') { 'rx' } else { 'tx' }
    $other = Get-Content -Raw -LiteralPath (Join-Path (Split-Path $folder -Parent) "$peer/firmware-manifest.json") | ConvertFrom-Json
    if (!$info.pair -or $info.pair -ne $other.pair) { throw 'TX and RX firmware must be from the same build.' }
    $rx = if ($Role -eq 'rx') { $info } else { $other }
    if ($rx.relay_active -ne 'LOW') { throw 'Expected active LOW receiver firmware.' }
    Write-Host 'RX IO4 is ACTIVE LOW. HIGH = idle or link lost. LOW = relay energized.'
    Write-Host "Ra-08-Kit / $label / 433.92 MHz / Relay pair $($info.pair)" -ForegroundColor Cyan
    Write-Host "Image verified: ra08_$Role.bin ($($info.bytes) bytes)"
    if ($Check) { exit 0 }

    Write-Host 'Disconnect load power before flashing. TX sends ON at startup. RX drives IO4 LOW on reception.'
    Write-Host 'Attach a 433 MHz antenna. Close WebGUI and other serial monitors.'
    Write-Host 'Connect one Ra-08-Kit (410-525 MHz) using a USB data cable or UART0.'
    $ports = @([IO.Ports.SerialPort]::GetPortNames() | Where-Object { $_ -match '^COM[0-9]+$' } | Sort-Object -Unique)
    if (!$ports.Count) { throw 'No COM port found. Check the USB data cable and USB-serial driver, then try again.' }
    if ($ports.Count -eq 1) {
        $port = $ports[0]
    } else {
        & python -B $flasher --list-ports
        if ($LASTEXITCODE -ne 0) { throw 'Could not list COM ports.' }
        $port = (Read-Host 'Enter the board COM number (e.g. 5 or COM5)').Trim().ToUpperInvariant()
        if ($port -match '^[0-9]+$') { $port = "COM$port" }
        if ($port -notin $ports) { throw 'Select a COM port from the list.' }
    }
    Write-Host "Selected $port for $label" -ForegroundColor Yellow
    Write-Host 'Hold BOOT, press and release RST, then release BOOT.'
    $reply = Read-Host "Press ENTER to flash $port or type Q to cancel"
    if ($reply -ne '') { Write-Host 'Cancelled.'; exit 2 }
    & python -B $flasher --port $port --image $image
    if ($LASTEXITCODE -ne 0) { throw 'Flash failed. Check UART0, BOOT and COM selection. Close WebGUI before retrying.' }
    Write-Host "SUCCESS: $label verified. Press RST with BOOT released." -ForegroundColor Green
    exit 0
} catch {
    Write-Host "ERROR: $($_.Exception.Message)" -ForegroundColor Red
    exit 1
}
