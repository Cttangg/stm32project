$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP ("opencode_can_master_proto_" + $PID + ".exe")

gcc -std=c11 -Wall -Wextra -Wno-unused-parameter `
    -I "$PSScriptRoot/stubs" -I "$PSScriptRoot/../../Core/Lib/can_bus" `
    "$PSScriptRoot/test_master.c" "$PSScriptRoot/stubs/port_stub.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_master.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/node_output.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/can_group.c" `
    "$PSScriptRoot/../../Core/Lib/can_bus/motor_profile.c" `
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
