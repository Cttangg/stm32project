$ErrorActionPreference='Stop'
$pickExe=Join-Path $env:TEMP ('pick_flow_'+$PID+'.exe')
gcc -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter `
    -I "$PSScriptRoot/../host/stubs" -I "$PSScriptRoot/../../Core/Lib/can_bus" `
    -I "$PSScriptRoot/../../Core/Lib/motion" -I "$PSScriptRoot/../../Core/Lib/task" `
    "$PSScriptRoot/test_pick.c" "$PSScriptRoot/../../Core/Lib/task/pick_task.c" `
    "$PSScriptRoot/../../Core/Lib/task/pick_config.c" -o $pickExe
if($LASTEXITCODE){exit $LASTEXITCODE}
try {& $pickExe;if($LASTEXITCODE){exit $LASTEXITCODE}}
finally {
    $resolvedPick=[IO.Path]::GetFullPath($pickExe)
    $tempPick=[IO.Path]::GetFullPath($env:TEMP)+[IO.Path]::DirectorySeparatorChar
    if($resolvedPick.StartsWith($tempPick,[StringComparison]::OrdinalIgnoreCase)) {
        Remove-Item -LiteralPath $resolvedPick -ErrorAction SilentlyContinue
    }
}
