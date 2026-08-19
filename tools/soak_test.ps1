<#
.SYNOPSIS
  長時間稼働の安定性検証 (ソークテスト) を実行する。

.DESCRIPTION
  rsf_soak を指定時間動かし、メモリ・ハンドル・スレッド・CPU・フレームレートを
  一定間隔で記録する。実機がない場合は rsf_mock_sensor を同時に起動して代用でき、
  -RestartSensorEvery を付けると疑似センサを定期的に落として再接続処理も含めて
  長時間の挙動を確認できる。

  結果は 1 回の実行ごとに results\soak_<日時>\ に残る:
    soak.csv     サンプル 1 行 = 1 レコード (Excel / matplotlib で図にできる)
    soak.log     rsf_soak の標準出力と最終レポート
    mock.log     疑似センサの標準出力 (使った場合)
    summary.txt  最終レポートの写し

  rsf_soak の終了コードをそのまま返すので、CI のジョブとしても使える
  (0 = 全チェック合格、1 = いずれか不合格)。

.EXAMPLE
  # 疑似センサ相手に 8 時間、1 分ごとに記録
  .\tools\soak_test.ps1 -Duration 8h -Mock

.EXAMPLE
  # 実機相手に 24 時間
  .\tools\soak_test.ps1 -Duration 24h -SensorHost 192.168.0.100

.EXAMPLE
  # 12 時間、10 分ごとに疑似センサを落として再接続を繰り返させる
  .\tools\soak_test.ps1 -Duration 12h -Mock -RestartSensorEvery 600
#>

[CmdletBinding()]
param(
  # 実行時間。3600 / 90s / 30m / 8h / 2d のいずれの書き方でもよい。
  [string]$Duration = '1h',
  # 記録間隔 (秒)。24 時間なら 60、10 分の試運転なら 10 くらい。
  [int]$Interval = 60,
  [string]$SensorHost = '127.0.0.1',
  [int]$Port = 10940,
  # 疑似センサ rsf_mock_sensor を同時に起動する。
  [switch]$Mock,
  # 疑似センサの送信レート倍率。2.0 にすると実機の 2 倍の速さで劣化を早く見られる。
  [double]$MockRate = 1.0,
  [int]$MockPoints = 28800,
  # 疑似センサに N フレームに 1 回わざと CRC を壊させ、再同期を継続的に発生させる。
  [int]$DropCrc = 0,
  # 疑似センサを N 秒ごとに落として再起動する (0 = 落とさない)。再接続の検証用。
  [int]$RestartSensorEvery = 0,
  # 1 時間あたりに許容するメモリ増加 (MB) とハンドル増加。
  [double]$MaxGrowthMb = 1.0,
  [double]$MaxHandleGrowth = 1.0,
  # 接続中にこの秒数データが来なければストール扱い。
  [double]$StallTimeout = 5.0,
  [string]$Config = 'Release',
  [string]$BuildDir = '',
  [string]$OutDir = ''
)

$ErrorActionPreference = 'Stop'

$root = Split-Path -Parent $PSScriptRoot

# ******************** 実行ファイルの場所 ********************

function Find-Executable {
  param([string]$Name)

  $candidates = @()
  if ($BuildDir -ne '') {
    $candidates += (Join-Path $BuildDir "$Name.exe")
    $candidates += (Join-Path $BuildDir "$Config\$Name.exe")
  }
  $candidates += (Join-Path $root "build\$Config\$Name.exe")
  $candidates += (Join-Path $root "build\vs2022\$Config\$Name.exe")
  $candidates += (Join-Path $root "build\ninja-release\$Name.exe")
  $candidates += (Join-Path $root "build\$Name.exe")

  foreach ($candidate in $candidates) {
    if (Test-Path $candidate) { return (Resolve-Path $candidate).Path }
  }
  throw "$Name.exe が見つかりません。先に cmake --build build --config $Config を実行してください。"
}

$soakExe = Find-Executable 'rsf_soak'
$mockExe = $null
if ($Mock) { $mockExe = Find-Executable 'rsf_mock_sensor' }

# ******************** 出力先 ********************

if ($OutDir -eq '') {
  $stamp = Get-Date -Format 'yyyyMMdd_HHmmss'
  $OutDir = Join-Path $root "results\soak_$stamp"
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
$csvPath = Join-Path $OutDir 'soak.csv'
$soakLog = Join-Path $OutDir 'soak.log'
$mockLog = Join-Path $OutDir 'mock.log'
$summaryPath = Join-Path $OutDir 'summary.txt'

Write-Host "ソークテスト: $Duration / 記録間隔 $Interval 秒 / 出力 $OutDir" -ForegroundColor Cyan

# ******************** 疑似センサ ********************

$script:mockProcess = $null

# 待ち受けているのが本当に自分の起動した疑似センサかを確かめるために使う。
# Windows は SO_REUSEADDR を認めるので、他のプロセス (WSL の wslrelay など) が
# 同じポートで待っていても bind() は成功してしまい、接続だけがそちらに吸われる。
function Get-ListenerOwner {
  param([int]$PortNumber)
  try {
    return @(Get-NetTCPConnection -LocalPort $PortNumber -State Listen -ErrorAction Stop)
  } catch {
    return @()
  }
}

function Format-Owners {
  param($Connections)
  $names = foreach ($connection in $Connections) {
    try { "{0} (PID {1})" -f (Get-Process -Id $connection.OwningProcess).ProcessName, $connection.OwningProcess }
    catch { "PID {0}" -f $connection.OwningProcess }
  }
  return (($names | Select-Object -Unique) -join ", ")
}

function Start-Mock {
  if (-not $Mock) { return }

  $existing = Get-ListenerOwner -PortNumber $Port
  if ($existing.Count -gt 0) {
    throw ("ポート {0} は既に {1} が待ち受けています。-Port で別の番号を指定してください。" -f $Port, (Format-Owners $existing))
  }
  $arguments = @('--port', $Port, '--rate', $MockRate, '--points', $MockPoints)
  if ($DropCrc -gt 0) { $arguments += @('--drop-crc', $DropCrc) }
  $script:mockProcess = Start-Process -FilePath $mockExe -ArgumentList $arguments `
    -RedirectStandardOutput $mockLog -RedirectStandardError (Join-Path $OutDir 'mock.err.log') `
    -WindowStyle Hidden -PassThru
  Start-Sleep -Milliseconds 800

  $owner = Get-ListenerOwner -PortNumber $Port
  $mine = @($owner | Where-Object { $_.OwningProcess -eq $script:mockProcess.Id })
  if ($owner.Count -gt 0 -and $mine.Count -eq 0) {
    Stop-Mock
    throw ("ポート {0} を {1} に横取りされています。-Port で別の番号を指定してください。" -f $Port, (Format-Owners $owner))
  }
}

function Stop-Mock {
  if ($null -eq $script:mockProcess) { return }
  if (-not $script:mockProcess.HasExited) {
    try { Stop-Process -Id $script:mockProcess.Id -Force -ErrorAction Stop } catch {}
  }
  $script:mockProcess = $null
}

# 疑似センサのログは追記できないので、再起動のたびに退避してから作り直す。
function Restart-Mock {
  param([int]$Round)
  Stop-Mock
  if (Test-Path $mockLog) {
    Move-Item $mockLog (Join-Path $OutDir ("mock.{0:d3}.log" -f $Round)) -Force
  }
  Start-Sleep -Seconds 2
  Start-Mock
}

Start-Mock

# ******************** rsf_soak ********************

$soakArguments = @(
  '--host', $SensorHost,
  '--port', $Port,
  '--duration', $Duration,
  '--interval', $Interval,
  '--csv', $csvPath,
  '--stall-timeout', $StallTimeout,
  '--max-growth', $MaxGrowthMb,
  '--max-handle-growth', $MaxHandleGrowth
)

$soak = Start-Process -FilePath $soakExe -ArgumentList $soakArguments `
  -RedirectStandardOutput $soakLog -RedirectStandardError (Join-Path $OutDir 'soak.err.log') `
  -WindowStyle Hidden -PassThru

# ハンドルを一度掴んでおくと、終了後も .NET が ExitCode を保持してくれる。
$null = $soak.Handle

Write-Host "rsf_soak (PID $($soak.Id)) を起動しました。途中経過: Get-Content -Wait '$soakLog'"

# ******************** 監視ループ ********************

$nextRestart = $null
if ($Mock -and $RestartSensorEvery -gt 0) {
  $nextRestart = (Get-Date).AddSeconds($RestartSensorEvery)
}
$round = 0

try {
  while (-not $soak.HasExited) {
    Start-Sleep -Seconds 1
    if ($null -ne $nextRestart -and (Get-Date) -ge $nextRestart) {
      $round++
      Write-Host ("[{0}] 疑似センサを再起動します (#{1})" -f (Get-Date -Format 'HH:mm:ss'), $round) -ForegroundColor Yellow
      Restart-Mock -Round $round
      $nextRestart = (Get-Date).AddSeconds($RestartSensorEvery)
    }
    # 疑似センサが自分から落ちた場合も拾う (クライアント側の再接続が働くはず)。
    if ($Mock -and $null -ne $script:mockProcess -and $script:mockProcess.HasExited -and $null -eq $nextRestart) {
      Write-Warning '疑似センサが終了しました。再起動します。'
      $round++
      Restart-Mock -Round $round
    }
  }
} finally {
  if (-not $soak.HasExited) {
    try { Stop-Process -Id $soak.Id -ErrorAction Stop } catch {}
    $soak.WaitForExit(10000) | Out-Null
  }
  Stop-Mock
}

# ******************** 結果 ********************

$soak.WaitForExit()
$exitCode = $soak.ExitCode
if ($null -eq $exitCode) {
  # ExitCode が取れなかったときは、最終レポートの判定行を信じる。
  $exitCode = 1
  if ((Test-Path $soakLog) -and (Select-String -Path $soakLog -Pattern 'PASS' -SimpleMatch -Quiet)) { $exitCode = 0 }
}
$report = @()
if (Test-Path $soakLog) {
  $lines = Get-Content $soakLog
  $start = ($lines | Select-String -SimpleMatch '==== soak report ====' | Select-Object -Last 1)
  if ($null -ne $start) {
    $report = $lines[($start.LineNumber - 1)..($lines.Count - 1)]
  } else {
    $report = $lines | Select-Object -Last 20
  }
}
$report | Set-Content -Encoding utf8 $summaryPath
$report | ForEach-Object { Write-Host $_ }

Write-Host ''
if ($exitCode -eq 0) {
  Write-Host "PASS - 結果は $OutDir" -ForegroundColor Green
} else {
  Write-Host "FAIL (exit $exitCode) - 結果は $OutDir" -ForegroundColor Red
}
exit $exitCode
