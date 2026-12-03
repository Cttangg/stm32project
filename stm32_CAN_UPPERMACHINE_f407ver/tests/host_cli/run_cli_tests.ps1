$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP ("opencode_real_cli_" + $PID + ".exe")

gcc -std=c11 -Wall -Wextra -Wno-unused-parameter `
    -I "$PSScriptRoot/stubs" -I "$PSScriptRoot/../host_uart/stubs" `
    -I "$PSScriptRoot/../host/stubs" -I "$PSScriptRoot/../../Core/Lib/can_bus" `
    -I "$PSScriptRoot/../../Core/Lib/vision" -I "$PSScriptRoot/../../Core/Lib/task" -I "$PSScriptRoot/../../Core/Lib/motion" -I "$PSScriptRoot/../../Core/Lib" `
    "$PSScriptRoot/test_cli.c" `
    "$PSScriptRoot/../host_uart/stubs/fake_hal_uart.c" `
    "$PSScriptRoot/../host/stubs/port_stub.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_cli.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_master.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/node_output.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_group.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/motor_profile.c" `
    "$PSScriptRoot/../../Core/Lib/motion/motion_manager.c" `
    "$PSScriptRoot/../../Core/Lib/motion/motion_params.c" `
    "$PSScriptRoot/../../Core/Lib/task/pick_config.c" `
    "$PSScriptRoot/../../Core/Lib/task/pick_task.c" `
    "$PSScriptRoot/../../Core/Lib/task/pick_magnet.c" `
    "$PSScriptRoot/../../Core/Lib/task/job_manager.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_protocol.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_link.c" `
    "$PSScriptRoot/../../Core/Lib/task/trajectory_generator.c" `
    "$PSScriptRoot/../../Core/Lib/uart.c" `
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
