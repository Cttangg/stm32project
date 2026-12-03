$ErrorActionPreference = "Stop"
$exe = Join-Path $env:TEMP ("opencode_real_uart_" + $PID + ".exe")

gcc -std=c11 -Wall -Wextra -Wno-unused-parameter `
    -I "$PSScriptRoot/stubs" -I "$PSScriptRoot/../../Core/Lib" `
    "$PSScriptRoot/test_uart.c" "$PSScriptRoot/stubs/fake_hal_uart.c" `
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
