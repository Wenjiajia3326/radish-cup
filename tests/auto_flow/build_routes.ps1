param([ValidateSet('Red','Blue')][string]$Side = 'Red')
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$bundle = 'C:/Users/jiajiawen/AppData/Local/stm32cube/bundles'
$cmake = "$bundle/cmake/4.3.1+st.1/bin/cmake.exe"
$env:PATH = "$bundle/gnu-tools-for-stm32/14.3.1+st.2/bin;$bundle/ninja/1.13.2+st.1/bin;$env:PATH"
$sideName = $Side.ToLowerInvariant()
$blueSide = [int]($Side -eq 'Blue')
$variant = "vision-$sideName"
$build = Join-Path $root "build/$variant"
$flags = "-DCHASSIS_TRIAL_BLUE_SIDE=$blueSide"
& $cmake -S $root -B $build -G Ninja "-DCMAKE_TOOLCHAIN_FILE=$root/cmake/gcc-arm-none-eabi.cmake" -DCMAKE_BUILD_TYPE=Debug "-DCMAKE_C_FLAGS=$flags"
if ($LASTEXITCODE -ne 0) { throw 'Configure failed' }
& $cmake --build $build --parallel 4
if ($LASTEXITCODE -ne 0) { throw 'Build failed' }
$null = New-Item -ItemType Directory -Force -Path "$root/build/Debug"
Copy-Item -LiteralPath "$build/rm.elf" -Destination "$root/build/Debug/vision_$sideName.elf"
