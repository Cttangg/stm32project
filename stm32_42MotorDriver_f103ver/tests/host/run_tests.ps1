$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP ("opencode_can_slave_proto_" + $PID + ".exe")

gcc -std=c11 -Wall -Wextra -Wno-unused-parameter -DMOTOR_CAN_TEST `
    -I "$PSScriptRoot/stubs" -I "$PSScriptRoot/../../Core/Lib" `
    "$PSScriptRoot/test_main.c" "$PSScriptRoot/stubs/stubs.c" `
    "$PSScriptRoot/../../Core/Lib/motor_pid.c" `
    "$PSScriptRoot/../../Core/Lib/motor_stepper.c" `
    "$PSScriptRoot/../../Core/Lib/mt6701.c" `
    "$PSScriptRoot/../../Core/Lib/tmc2209.c" `
    "$PSScriptRoot/../../Core/Lib/motor_can.c" `
    "$PSScriptRoot/../../Core/Lib/relay_control.c" `
    "$PSScriptRoot/../../Core/Lib/output_gpio.c" `
    "$PSScriptRoot/../../Core/Lib/motor_profile.c" `
    "$PSScriptRoot/../../Core/Lib/motor_feedback.c" `
    -o $exe

if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

try {
    & $exe
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
} finally {
    $resolved = [IO.Path]::GetFullPath($exe)
    $root = [IO.Path]::GetFullPath($env:TEMP) + [IO.Path]::DirectorySeparatorChar
    if ($resolved.StartsWith($root, [StringComparison]::OrdinalIgnoreCase)) {
        Remove-Item -LiteralPath $resolved -Force -ErrorAction SilentlyContinue
    }
}
