# SymbIoT gate. Run before every commit and at the end of every phase.
#
# Checks the engine crates and type-checks and unit-tests the app, but
# deliberately does not build the Tauri binary: `cargo test` on the four engine
# crates touches none of Tauri's dependency tree, which keeps this fast and keeps
# target/ small.

$ErrorActionPreference = "Stop"
Set-Location (Split-Path -Parent $PSScriptRoot)

function Invoke-Step {
    param([string]$Name, [scriptblock]$Body)
    Write-Host ""
    Write-Host "== $Name" -ForegroundColor Cyan
    # Native tools write progress and warnings to stderr. With
    # $ErrorActionPreference = "Stop" that becomes a terminating error, so the
    # step runs with Continue and the exit code is what decides pass or fail.
    $previous = $ErrorActionPreference
    $ErrorActionPreference = "Continue"
    try {
        & $Body
    } finally {
        $ErrorActionPreference = $previous
    }
    if ($LASTEXITCODE -ne 0) { throw "$Name failed (exit $LASTEXITCODE)" }
}

Invoke-Step "cargo test (engine)"   { cargo test -p symbiot-core -p symbiot-solver -p symbiot-avr -p symbiot-board }
Invoke-Step "cargo clippy (engine)" { cargo clippy -p symbiot-core -p symbiot-solver -p symbiot-avr -p symbiot-board -- -D warnings }
Invoke-Step "cargo check (tauri)"   { cargo check -p symbiot-tauri }

Push-Location "apps/symbiot-tauri"
try {
    Invoke-Step "tsc (app)" { & ".\node_modules\.bin\tsc.cmd" -p tsconfig.json }
    Invoke-Step "vitest (app)" { & ".\node_modules\.bin\vitest.cmd" run }
} finally {
    Pop-Location
}

Write-Host ""
Write-Host "OK" -ForegroundColor Green
