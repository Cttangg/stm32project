$ErrorActionPreference='Stop'
$jobExe=Join-Path $env:TEMP ('job_flow_'+$PID+'.exe')
gcc -std=c11 -Wall -Wextra -Werror -I "$PSScriptRoot/../host/stubs" `
    -I "$PSScriptRoot/../../Core/Lib/can_bus" -I "$PSScriptRoot/../../Core/Lib/task" `
    -I "$PSScriptRoot/../../Core/Lib/motion" -I "$PSScriptRoot/../../Core/Lib/vision" `
    "$PSScriptRoot/test_job.c" "$PSScriptRoot/../../Core/Lib/task/job_manager.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_protocol.c" `
    "$PSScriptRoot/../../Core/Lib/vision/vision_link.c" -o $jobExe
if($LASTEXITCODE){exit $LASTEXITCODE}
try {& $jobExe;if($LASTEXITCODE){exit $LASTEXITCODE}}
finally {Remove-Item -LiteralPath $jobExe -Force -ErrorAction SilentlyContinue}
