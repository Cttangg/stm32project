$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP ("opencode_xyz_motion_" + $PID + ".exe")

gcc -std=c11 -Wall -Wextra -Wno-unused-parameter `
    -I "$PSScriptRoot/../host/stubs" `
    -I "$PSScriptRoot/../../Core/Lib/can_bus" `
    -I "$PSScriptRoot/../../Core/Lib/motion" `
    "$PSScriptRoot/test_motion.c" "$PSScriptRoot/../host/stubs/port_stub.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_master.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_group.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/motor_profile.c" `
    "$PSScriptRoot/../../Core/Lib/motion/motion_manager.c" `
    "$PSScriptRoot/../../Core/Lib/motion/motion_params.c" `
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
