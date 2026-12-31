# Run from an x64 Developer PowerShell. Keep the new worktree and logs for inspection.
param([string]$OutputDir = (Join-Path $env:TEMP ("RobotMind-W0-" + [guid]::NewGuid().ToString("N"))))

$ErrorActionPreference = "Stop"
$run = (New-Item -ItemType Directory -Path $OutputDir).FullName
$source = Join-Path $run "src"
$tag = git -C $PSScriptRoot rev-parse "v0.1.0^{commit}"
if ($LASTEXITCODE -or $tag -ne "ab8473a2b4d360245ddbb06be7050e9d7ce8db91") { throw "Unexpected v0.1.0" }
git -C $PSScriptRoot worktree add --detach $source $tag
if ($LASTEXITCODE) { throw "Checkout failed" }

Push-Location $source
try {
    foreach ($mode in "Debug", "Release") {
        $dir = Join-Path $run $mode
        $options = @("-G", "Ninja", "-DCMAKE_BUILD_TYPE=$mode", "-DCMAKE_EXE_LINKER_FLAGS_DEBUG=/debug /INCREMENTAL:NO")
        cmake -S . -B $dir @options -DBUILD_TESTING=ON | Tee-Object "$run/$mode-configure.log"
        if ($LASTEXITCODE) { throw "$mode configure" }
        cmake --build $dir -j 3 | Tee-Object "$run/$mode-build.log"
        if ($LASTEXITCODE) { throw "$mode build" }
        ctest --test-dir $dir -j 2 --output-on-failure --no-tests=error --output-junit results.xml | Tee-Object "$run/$mode-test.log"
        if ($LASTEXITCODE) { throw "$mode tests" }
        cmake -S $PSScriptRoot -B "$run/probe-$mode" @options "-Dbaseline:PATH=$run"
        if ($LASTEXITCODE) { throw "$mode probe configure" }
        cmake --build "$run/probe-$mode" -j 2
        if ($LASTEXITCODE) { throw "$mode probe build" }
    }
    cmake "-Ddebug_dir=$run/Debug" "-Drelease_dir=$run/Release" "-Doutput=$run/report" -P tests/freezeAcceptance.cmake
    if ($LASTEXITCODE) { throw "Freeze" }
    python -B tests/acceptance/verify_freeze.py "$run/Debug" "$run/Release" "$run/controls"
    if ($LASTEXITCODE) { throw "Controls" }
    python -B "$PSScriptRoot/compare.py" $run "$run/incremental"
    if ($LASTEXITCODE) { throw "W0 comparison" }
    python -B "$PSScriptRoot/fixtures.py" "$run/frames"
    if ($LASTEXITCODE) { throw "W0 fixtures" }
    Write-Output "PASS W0 $run"
}
finally {
    Pop-Location
}
