$ErrorActionPreference='Stop'
$visionExe=Join-Path $env:TEMP ('vision_protocol_'+$PID+'.exe')
gcc -std=c11 -Wall -Wextra -Werror -Wno-unused-parameter `
    -I "$PSScriptRoot/../host/stubs" -I "$PSScriptRoot/../../Core/Lib/can_bus" `
    -I "$PSScriptRoot/../../Core/Lib/motion" -I "$PSScriptRoot/../../Core/Lib/task" `
    -I "$PSScriptRoot/../../Core/Lib/vision" `
    "$PSScriptRoot/test_vision.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_protocol.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_link.c" `
    "$PSScriptRoot/../../Core/Lib/task/trajectory_generator.c" -o $visionExe
if($LASTEXITCODE) {exit $LASTEXITCODE}
try {& $visionExe; if($LASTEXITCODE){exit $LASTEXITCODE}}
finally {
    $visionResolved=[IO.Path]::GetFullPath($visionExe)
    $visionTemp=[IO.Path]::GetFullPath($env:TEMP)+[IO.Path]::DirectorySeparatorChar
    if($visionResolved.StartsWith($visionTemp,[StringComparison]::OrdinalIgnoreCase)) {
        Remove-Item -LiteralPath $visionResolved -ErrorAction SilentlyContinue
    }
}
