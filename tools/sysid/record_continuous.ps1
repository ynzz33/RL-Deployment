param(
 [Parameter(Mandatory=$true)][string]$OutputDirectory,
 [string]$Port='COM77', [int]$Baud=2000000,
 [ValidateSet('GasSpring','Swing')][string]$Mode='GasSpring',
 [ValidateSet(6118,6120,6121,6131,6132,6133)][int]$GasLayout=6120,
 [int]$PostTriggerSeconds=900, [int]$WaitSeconds=600
)
$ErrorActionPreference='Stop'
Add-Type -TypeDefinition @'
using System;
public sealed class ContinuousCaptureScan {
 private byte[] tail=new byte[163]; private int tailN;
 public bool SawIdle,Triggered; public long ValidFrames;
 private readonly float ExpectedLayout;
 public ContinuousCaptureScan(float layout){ExpectedLayout=layout;}
 public float LastStrategy,LastPhase,LastReason,LastTarget,LastTrial;
 public void Push(byte[] data,int n) {
  byte[] b=new byte[tailN+n];Buffer.BlockCopy(tail,0,b,0,tailN);Buffer.BlockCopy(data,0,b,tailN,n);
  for(int i=0;i+164<=b.Length;i++) {
   if(b[i+160]!=0||b[i+161]!=0||b[i+162]!=128||b[i+163]!=127)continue;
   float layout=BitConverter.ToSingle(b,i+152);if(layout!=ExpectedLayout)continue;
   float lo=BitConverter.ToSingle(b,i+144),hi=BitConverter.ToSingle(b,i+148);
   if(!(lo>=0&&lo<=65535&&hi>=0&&hi<=65535))continue;
   uint crc=0xffffffffu;
   for(int j=0;j<160;j++){crc^=(uint)((j>=144&&j<152)?0:b[i+j]);for(int k=0;k<8;k++)crc=(crc>>1)^((crc&1)!=0?0xedb88320u:0u);}crc^=0xffffffffu;
   if(crc!=((uint)lo|((uint)hi<<16)))continue;
   ValidFrames++;LastStrategy=BitConverter.ToSingle(b,i+96);LastPhase=BitConverter.ToSingle(b,i+124);LastReason=BitConverter.ToSingle(b,i+128);LastTarget=BitConverter.ToSingle(b,i+112);LastTrial=BitConverter.ToSingle(b,i+132);
   if(LastStrategy==2||LastPhase==0)SawIdle=true;
   if(SawIdle&&LastStrategy==5&&LastPhase!=0)Triggered=true;
   i+=163;
  }
  tailN=Math.Min(163,b.Length);Buffer.BlockCopy(b,b.Length-tailN,tail,0,tailN);
 }
}
'@

New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
$layout=if($Mode -eq 'Swing' -and $GasLayout -ne 6132){6119}else{$GasLayout}
$file=Join-Path (Resolve-Path -LiteralPath $OutputDirectory) ('sysid'+$layout+'_'+(Get-Date -Format 'yyyyMMdd_HHmmssfff')+'.bin')
$stopFlag=$file+'.stop'
$scan=[ContinuousCaptureScan]::new([float]$layout)
$p=[IO.Ports.SerialPort]::new($Port,$Baud)
$p.DtrEnable=$false;$p.RtsEnable=$false;$p.ReadBufferSize=1048576
$stream=$null;$triggerAt=$null;$status='waiting'
try {
 $p.Open()
 $stream=[IO.File]::Open($file,[IO.FileMode]::CreateNew,[IO.FileAccess]::Write,[IO.FileShare]::ReadWrite)
 Write-Output ('RECORDING_WAITING_FOR_TRIGGER '+$file)
 $buffer=New-Object byte[] 65536;$timer=[Diagnostics.Stopwatch]::StartNew()
 while($true) {
  if(Test-Path -LiteralPath $stopFlag){$status='stopped';break}
  $n=$p.BytesToRead
  if($n -gt 0){$count=$p.Read($buffer,0,[Math]::Min($n,$buffer.Length));$stream.Write($buffer,0,$count);$scan.Push($buffer,$count)}else{Start-Sleep -Milliseconds 2}
  if($scan.Triggered -and $null -eq $triggerAt){$triggerAt=$timer.Elapsed.TotalSeconds;$status='triggered';Write-Output 'TRIGGER_DETECTED'}
  if($null -eq $triggerAt -and $timer.Elapsed.TotalSeconds -ge $WaitSeconds){$status='no_trigger_timeout';break}
  if($null -ne $triggerAt -and $timer.Elapsed.TotalSeconds-$triggerAt -ge $PostTriggerSeconds){$status='complete';break}
 }
} finally {
 if($stream){$stream.Flush();$stream.Dispose()}
 if($p.IsOpen){$p.Close()};$p.Dispose()
 [ordered]@{file=$file;layout=$layout;mode=$Mode;status=$status;valid_frames=$scan.ValidFrames;triggered=$scan.Triggered;last_trial=$scan.LastTrial;last_phase=$scan.LastPhase;last_reason=$scan.LastReason} | ConvertTo-Json | Set-Content -LiteralPath ([IO.Path]::ChangeExtension($file,'capture.json')) -Encoding UTF8
 Write-Output ('CAPTURE_CLOSED '+$file+' status='+$status)
}
