param(
    [ValidateSet('cmsis-dap','stlink')][string]$Interface = 'cmsis-dap',
    [string]$OpenOcd = "$env:USERPROFILE/.eide/tools/openocd_7a1adfbec_mingw32/bin/openocd.exe"
)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path $PSScriptRoot -Parent
$identityPath = Join-Path $projectRoot 'build/H7_CAN_Silent/build_identity.json'
$hexPath = Join-Path $projectRoot 'build/H7_CAN_Silent/H7_CAN_Silent.hex'
if (!(Test-Path -LiteralPath $OpenOcd)) { throw 'OpenOCD not found; specify -OpenOcd.' }
$identity = Get-Content -LiteralPath $identityPath -Raw | ConvertFrom-Json
if ($identity.baseline.source_commit -ne '99ca4bd2b2756dd74ded6f472904a9819a726e39') { throw 'Unexpected firmware baseline.' }
$expected = $identity.artifacts.'H7_CAN_Silent.hex'
if ((Get-FileHash -LiteralPath $hexPath -Algorithm SHA256).Hash.ToLowerInvariant() -ne $expected) { throw 'HEX does not match audited build.' }
foreach ($entry in $identity.source_sha256.PSObject.Properties) {
    $sourcePath = Join-Path $projectRoot $entry.Name
    if ((Get-FileHash -LiteralPath $sourcePath -Algorithm SHA256).Hash.ToLowerInvariant() -ne $entry.Value) {
        throw "Source changed since audit: $($entry.Name). Rebuild first."
    }
}
# ASCII path for OpenOCD/Tcl. The copy is still checked against the audited HEX.
$flashCopy = Join-Path ([IO.Path]::GetTempPath()) "H7_CAN_Silent_$expected.hex"
Copy-Item -LiteralPath $hexPath -Destination $flashCopy -Force
if ((Get-FileHash -LiteralPath $flashCopy -Algorithm SHA256).Hash.ToLowerInvariant() -ne $expected) { throw 'Flash copy mismatch.' }
$tclPath = $flashCopy.Replace('\','/')
$logPath = Join-Path $projectRoot 'build/H7_CAN_Silent/flash.log'
# OpenOCD writes ordinary progress to stderr; Windows PowerShell 5 must not
# interpret those progress messages as terminating PowerShell exceptions.
$previousPreference = $ErrorActionPreference
try {
    $ErrorActionPreference = 'Continue'
    & $OpenOcd -f "interface/$Interface.cfg" -f target/stm32h7x.cfg -c "program {$tclPath} verify reset exit" 2>&1 | ForEach-Object { $_.ToString() } | Tee-Object -FilePath $logPath
    $flashExit = $LASTEXITCODE
} finally {
    $ErrorActionPreference = $previousPreference
}
if ($flashExit -ne 0) { throw 'OpenOCD flash or verify failed; inspect flash.log.' }
Write-Host 'Programming and verify completed. Check CAN traffic before Jetson enable.'
