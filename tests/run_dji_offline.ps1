param(
    [Parameter(Mandatory=$true)][string]$Compiler,
    [Parameter(Mandatory=$true)][string]$SdkInclude,
    [string]$OutputRoot = (Join-Path $env:TEMP ('dji-offline-' + [Guid]::NewGuid().ToString('N')))
)
$ErrorActionPreference='Stop'
$projectRoot=Split-Path $PSScriptRoot -Parent
New-Item -ItemType Directory -Path $OutputRoot -ErrorAction Stop | Out-Null
# 英文临时目录构建主机模拟程序；不链接真实SDK库，不接USB。
$files=@('tools/dji_current_experiment.cpp','tools/dji_feedback_logger.cpp','tests/dji_sdk_mock.cpp','src/dm_can_receiver.cpp','include/dji_test_log.hpp','include/dm_can_receiver.hpp')
foreach($file in $files) { Copy-Item -LiteralPath (Join-Path $projectRoot $file) -Destination $OutputRoot }
Copy-Item -LiteralPath (Join-Path $SdkInclude 'dmcan.h') -Destination $OutputRoot
Push-Location $OutputRoot
try {
    & $Compiler c++ -std=c++17 -Wall -Wextra -Wpedantic -I . dji_current_experiment.cpp dji_sdk_mock.cpp -o dji_current_mock.exe
    if($LASTEXITCODE) { throw '电流实验模拟程序编译失败' }
    & $Compiler c++ -std=c++17 -Wall -Wextra -Wpedantic -I . dji_feedback_logger.cpp dm_can_receiver.cpp dji_sdk_mock.cpp -o dji_logger_mock.exe
    if($LASTEXITCODE) { throw '反馈记录模拟程序编译失败' }
    function Require($condition,[string]$message) { if(-not $condition) { throw $message } }
    function Run-Current([string]$name,[string]$id,[string]$current,[string]$scenario,[int]$expected) {
        if($scenario) { Set-Item -LiteralPath "Env:$scenario" -Value '1' }
        try {
            & .\dji_current_mock.exe $id $current 200 "$name.csv" > "$name.console.txt" 2>&1
            Require ($LASTEXITCODE -eq $expected) "$name 返回码错误"
            $rows=@(Import-Csv "$name.csv"); $tx=@($rows | Where-Object kind -eq T); $zero=@($rows | Where-Object kind -eq Z)
            if($expected -eq 0 -or $scenario -in @('DJI_MOCK_SIGNAL','DJI_MOCK_SEND_FAIL','DJI_MOCK_ERROR')) {
                Require ($tx.Count -gt 0 -and $zero.Count -eq 3) "$name 未提交电流或未执行三次归零"
                foreach($z in $zero) { for($i=0;$i -lt 8;$i++) { Require ($z."b$i" -eq '0') "$name 零电流帧不为零" } }
                foreach($t in $tx) {
                    Require ([long]$t.host_end_ns -ge [long]$t.host_begin_ns) "$name 发送时序倒置"
                    $slot=if($id -eq '202') {1} else {0}
                    for($i=0;$i -lt 8;$i++) { if([int][Math]::Floor($i/2) -ne $slot) { Require ($t."b$i" -eq '0') "$name 非目标槽位不为零" } }
                    $raw=([int]$t."b$($slot*2)" -shl 8) + [int]$t."b$($slot*2+1)"
                    Require ($raw -eq ([int]$current -band 65535)) "$name 电流编码错误"
                }
                $rx=@($rows | Where-Object kind -eq R)
                Require ($rx.Count -gt 0 -and $rx[0].rpm -eq '-100' -and $rx[0].current_raw -eq '-200') "$name 反馈有符号解析错误"
            } else { Require ($tx.Count -eq 0 -and $zero.Count -eq 0) "$name 启动失败仍发送了命令" }
            Write-Output "PASS $name"
        } finally { if($scenario) { Remove-Item -LiteralPath "Env:$scenario" } }
    }
    Run-Current 'id201-positive' '201' '200' '' 0
    $env:DJI_MOCK_ID202='1'
    try { Run-Current 'id202-negative' '202' '-200' '' 0 } finally { Remove-Item Env:DJI_MOCK_ID202 }
    Run-Current 'send-failure-zero' '201' '200' 'DJI_MOCK_SEND_FAIL' 1
    Run-Current 'signal-zero' '201' '200' 'DJI_MOCK_SIGNAL' 0
    Run-Current 'sdk-error-zero' '201' '200' 'DJI_MOCK_ERROR' 1
    Run-Current 'no-feedback' '201' '200' 'DJI_MOCK_NO_RX' 1
    Run-Current 'wrong-rate' '201' '200' 'DJI_MOCK_RATE_FAIL' 1
    Run-Current 'open-failure' '201' '200' 'DJI_MOCK_OPEN_FAIL' 1
    $before=(Get-FileHash 'id201-positive.csv').Hash
    & .\dji_current_mock.exe 201 200 10 id201-positive.csv > overwrite.console.txt 2>&1
    Require ($LASTEXITCODE -eq 2 -and (Get-FileHash 'id201-positive.csv').Hash -eq $before) '已有日志被覆盖'
    Write-Output 'PASS no-overwrite'
    & .\dji_current_mock.exe 201 16385 10 invalid.csv > invalid.console.txt 2>&1
    Require ($LASTEXITCODE -eq 2 -and -not (Test-Path invalid.csv)) '越界电流未拒绝'
    Write-Output 'PASS reject-current'
    & .\dji_logger_mock.exe 0 0 receive.csv 300 > receive.console.txt 2>&1
    Require ($LASTEXITCODE -eq 0) '反馈记录工具失败'
    $rows=@(Import-Csv receive.csv)
    Require ($rows.Count -gt 0 -and @($rows | Where-Object kind -ne R).Count -eq 0) '反馈工具日志异常'
    Write-Output 'PASS receive-only'
    $env:DJI_MOCK_CLASSIC='1'
    try {
        & .\dji_logger_mock.exe 0 0 classic.csv 300 > classic.console.txt 2>&1
        Require ($LASTEXITCODE -eq 0) '经典 CAN 1M 接收失败'
        $rows=@(Import-Csv classic.csv)
        Require ($rows.Count -gt 0 -and @($rows | Where-Object { $_.kind -ne 'R' -or $_.can_id -ne '513' -or $_.rpm -ne '-100' }).Count -eq 0) '经典 CAN 反馈内容错误'
        Write-Output 'PASS receive-classic-1m'
        $env:DJI_MOCK_RATE_FAIL='1'
        try {
            & .\dji_logger_mock.exe 0 0 classic-500k.csv 300 > classic-500k.console.txt 2>&1
            Require ($LASTEXITCODE -eq 1 -and @(Import-Csv classic-500k.csv).Count -eq 0) '未拒绝经典 CAN 500k 配置'
            Write-Output 'PASS reject-classic-500k'
        } finally { Remove-Item Env:DJI_MOCK_RATE_FAIL }
    } finally { Remove-Item Env:DJI_MOCK_CLASSIC }
    Write-Output "模拟测试完成，日志目录：$OutputRoot"
} finally { Pop-Location }
