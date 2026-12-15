# Launch the SymbIoT desktop app: Vite dev server plus the Tauri window.
#
# `npm run tauri dev` fails on this machine when Tauri tries to spawn
# `beforeDevCommand` ("Le systeme ne peut executer le programme specifie"), so
# start Vite directly and run the Tauri binary ourselves. From
# apps/symbiot-tauri, use `npm run app`.

$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$app = Join-Path $root "apps\symbiot-tauri"
$desktop = Join-Path $app "src-tauri"
$viteEntry = Join-Path $app "node_modules\vite\bin\vite.js"
$node = (Get-Command node -ErrorAction Stop).Source

if (-not (Test-Path $viteEntry)) {
    throw "Vite is not installed at $viteEntry. Run npm install in apps\symbiot-tauri first."
}

# Run from the app folder so the argument has no spaces: the vault path does,
# and Start-Process does not quote -ArgumentList entries.
$viteArgs = "node_modules\vite\bin\vite.js"

function Test-PortOpen {
    param([int]$Port)
    # Vite binds `localhost`, which on Windows is usually ::1 only, so try
    # both loopback addresses instead of assuming 127.0.0.1.
    foreach ($address in @([System.Net.IPAddress]::Loopback, [System.Net.IPAddress]::IPv6Loopback)) {
        $client = New-Object System.Net.Sockets.TcpClient($address.AddressFamily)
        try {
            $task = $client.ConnectAsync($address, $Port)
            if ($task.Wait(200) -and $client.Connected) {
                return $true
            }
        } catch {
        } finally {
            $client.Close()
        }
    }
    return $false
}

$vite = $null
try {
    if (Test-PortOpen -Port 1420) {
        Write-Host "Vite is already listening on http://localhost:1420, reusing it." -ForegroundColor Cyan
    } else {
        Write-Host "Starting Vite dev server..." -ForegroundColor Cyan
        $vite = Start-Process -FilePath $node -ArgumentList $viteArgs -WorkingDirectory $app -PassThru -NoNewWindow

        $deadline = (Get-Date).AddSeconds(40)
        while (-not (Test-PortOpen -Port 1420)) {
            $vite.Refresh()
            if ($vite.HasExited) {
                throw "Vite exited before listening on port 1420 (exit $($vite.ExitCode))."
            }
            if ((Get-Date) -gt $deadline) {
                throw "Timed out waiting for Vite on http://localhost:1420."
            }
            Start-Sleep -Milliseconds 150
        }
        Write-Host "Vite is ready at http://localhost:1420." -ForegroundColor Cyan
    }

    Write-Host "Starting the Tauri window..." -ForegroundColor Cyan
    $env:CARGO_BUILD_JOBS = "1"
    Push-Location $desktop
    try {
        & cargo run --no-default-features
        $code = $LASTEXITCODE
    } finally {
        Pop-Location
    }
    if ($code -ne 0) {
        exit $code
    }
} finally {
    if ($vite -ne $null -and -not $vite.HasExited) {
        Write-Host "Stopping the Vite dev server..." -ForegroundColor Cyan
        Stop-Process -Id $vite.Id -Force -ErrorAction SilentlyContinue
    }
}
