param(
    [Parameter(Mandatory=$true)][string]$Compiler,
    [string]$BuildRoot=(Join-Path $env:TEMP ('direct-control-'+[guid]::NewGuid().ToString('N')))
)
$ErrorActionPreference='Stop'
$compilerPath=(Get-Item -LiteralPath $Compiler -ErrorAction Stop).FullName
$projectRoot=Split-Path $PSScriptRoot -Parent
New-Item -ItemType Directory -Path $BuildRoot -ErrorAction Stop | Out-Null
$archive=Join-Path $BuildRoot 'zig-ar.cmd'
$index=Join-Path $BuildRoot 'zig-ranlib.cmd'
[IO.File]::WriteAllText($archive,('@"'+$compilerPath+'" ar %*'+[Environment]::NewLine))
[IO.File]::WriteAllText($index,('@"'+$compilerPath+'" ranlib %*'+[Environment]::NewLine))
$compilerCmake=$compilerPath.Replace([char]92,[char]47)
$archiveCmake=$archive.Replace([char]92,[char]47)
$indexCmake=$index.Replace([char]92,[char]47)
& cmake -S $projectRoot -B $BuildRoot -G Ninja "-DCMAKE_CXX_COMPILER=$compilerCmake" '-DCMAKE_CXX_COMPILER_ARG1=c++' "-DCMAKE_AR=$archiveCmake" "-DCMAKE_RANLIB=$indexCmake" -DDIRECT_WITH_DM_SDK=OFF -DDIRECT_BUILD_CONTROL=ON -DDIRECT_BUILD_CONTROL_TESTS=ON -DDIRECT_WITH_H7_MOTOR_PROFILE=ON -DDIRECT_BUILD_MOTOR_TESTS=ON
if($LASTEXITCODE){throw '主机控制工程配置失败'}
& cmake --build $BuildRoot --target chassis_control_test chassis_safety_test jetson_control_replay motor_feedback_test -j4
if($LASTEXITCODE){throw '主机控制程序编译失败'}
& ctest --test-dir $BuildRoot --output-on-failure
if($LASTEXITCODE){throw '主机控制回归检查失败'}
Write-Output "主机模拟检查通过，构建目录：$BuildRoot"
