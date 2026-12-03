$ErrorActionPreference='Stop'
$outputExe=Join-Path $env:TEMP ('node_output_'+$PID+'.exe')
gcc -std=c11 -Wall -Wextra -Werror -I "$PSScriptRoot/../host/stubs" `
    -I "$PSScriptRoot/../../Core/Lib/can_bus" -I "$PSScriptRoot/../../Core/Lib/task" `
    "$PSScriptRoot/test_output.c" "$PSScriptRoot/../../Core/Lib/can_bus/node_output.c" `
    "$PSScriptRoot/../../Core/Lib/task/pick_magnet.c" -o $outputExe
if($LASTEXITCODE){exit $LASTEXITCODE}
try {& $outputExe;if($LASTEXITCODE){exit $LASTEXITCODE}}
finally {Remove-Item -LiteralPath $outputExe -Force -ErrorAction SilentlyContinue}
