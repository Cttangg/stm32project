$ErrorActionPreference = 'Stop'
$exe = Join-Path $env:TEMP ("relay_outputs_" + $PID + ".exe")
try {
    foreach ($inv0 in @(0, 1)) {
        foreach ($inv1 in @(0, 1)) {
            gcc -std=c11 -Wall -Wextra -Werror `
                "-DRELAY_OUT0_INVERT=$inv0" "-DRELAY_OUT1_INVERT=$inv1" `
                -I "$PSScriptRoot/stubs" -I "$PSScriptRoot/../../Core/Lib" `
                "$PSScriptRoot/test_outputs.c" `
                "$PSScriptRoot/../../Core/Lib/output_gpio.c" `
                "$PSScriptRoot/../../Core/Lib/relay_control.c" -o $exe
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
            & $exe
            if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
        }
    }
} finally {
    Remove-Item -LiteralPath $exe -Force -ErrorAction SilentlyContinue
}
