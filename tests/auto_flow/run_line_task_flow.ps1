param([ValidateSet('Red','Blue')][string]$Side = 'Red')
$ErrorActionPreference = 'Stop'
$projectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$gcc = 'D:\msys64\mingw64\bin\gcc.exe'
$testDir = Join-Path ([IO.Path]::GetTempPath()) ('rm_line_task_flow_' + [Guid]::NewGuid().ToString('N'))
$null = New-Item -ItemType Directory -Path $testDir
try
{
    $flags = @('-std=c11', '-Wall', '-Wextra', '-Werror', '-ffunction-sections', '-fdata-sections',
        "-I$projectRoot\application", "-I$projectRoot\components", "-I$projectRoot\bsp")
    $flags += "-DCHASSIS_TRIAL_BLUE_SIDE=$([int]($Side -eq 'Blue'))"
    $testCases = @(
        @{ Name = 'line_task_flow'; Sources = @((Join-Path $PSScriptRoot 'test_line_task_flow.c'),
            (Join-Path $projectRoot 'application\app_lap_trial.c'),
            (Join-Path $projectRoot 'application\app_line_tunnel.c')) },
        @{ Name = 'line_algorithms'; Sources = @((Join-Path $PSScriptRoot 'test_line_algorithms.c'),
            (Join-Path $projectRoot 'application\app_lap_trial.c'),
            (Join-Path $projectRoot 'application\app_line_merge.c'),
            (Join-Path $projectRoot 'components\line.c'),
            (Join-Path $projectRoot 'components\line_follow.c')) },
        @{ Name = 'line_route_start'; Sources = @((Join-Path $PSScriptRoot 'test_line_route_start.c'),
            (Join-Path $projectRoot 'application\app_line_route.c')) }
    )
    foreach ($testCase in $testCases)
    {
        $objects = @()
        foreach ($source in $testCase.Sources)
        {
            $object = Join-Path $testDir ($testCase.Name + '_' + [IO.Path]::GetFileNameWithoutExtension($source) + '.o')
            $objects += $object
            & $gcc @flags -c $source -o $object
            if ($LASTEXITCODE -ne 0) { throw "Host test compile failed: $source" }
        }
        $testExe = Join-Path $testDir ($testCase.Name + '.exe')
        & $gcc @objects '-Wl,--gc-sections' -lm -o $testExe
        if ($LASTEXITCODE -ne 0) { throw "Host test link failed: $($testCase.Name)" }
        & $testExe
        if ($LASTEXITCODE -ne 0) { throw "Host test failed: $($testCase.Name)" }
    }
}
finally
{
    if (Test-Path -LiteralPath $testDir)
    {
        $resolvedTestDir = (Resolve-Path -LiteralPath $testDir).Path
        $resolvedTempRoot = [IO.Path]::GetFullPath([IO.Path]::GetTempPath())
        if ($resolvedTestDir.StartsWith($resolvedTempRoot, [StringComparison]::OrdinalIgnoreCase))
        {
            Remove-Item -LiteralPath $resolvedTestDir -Recurse -Force
        }
    }
}
