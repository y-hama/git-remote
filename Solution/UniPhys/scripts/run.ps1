# UniPhys を起動してブラウザで開く。直下の run.bat から呼ばれる。使い方: run.bat [シーンファイル] [-Cpu] [-NoBrowser]
param([string]$Scene = "", [switch]$Cpu, [switch]$NoBrowser)
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

if (-not (Get-Command dotnet -ErrorAction SilentlyContinue) -or -not (dotnet --list-sdks | Select-String '^10\.')) {
    Write-Host "エラー: .NET 10 SDK が必要です（https://dotnet.microsoft.com/download）" -ForegroundColor Red
    exit 1
}
if (-not (Get-Command ffmpeg -ErrorAction SilentlyContinue)) {
    Write-Host "注意: FFmpeg が見つかりません。録画（M2 以降）で必要です。" -ForegroundColor Yellow
}
if ($Scene) { $Scene = (Resolve-Path $Scene).Path }
$root = Split-Path $PSScriptRoot
Set-Location $root

function Get-FreePort([int]$Port) {
    while ($true) {
        $listener = [System.Net.Sockets.TcpListener]::new([System.Net.IPAddress]::Loopback, $Port)
        try { $listener.Start(); return $Port } catch { $Port++ } finally { $listener.Stop() }
    }
}

function Wait-Port([int]$Port, $Process) {
    foreach ($i in 1..150) {
        $client = [System.Net.Sockets.TcpClient]::new()
        try { $client.Connect("127.0.0.1", $Port); return $true } catch { } finally { $client.Dispose() }
        if ($Process.HasExited) { return $false }
        Start-Sleep -Milliseconds 200
    }
    return $false
}

# Windows PowerShell 5.1 の Start-Process は空白を含む引数を囲まないため、自分で囲む。
function Start-Part([string]$Name, [string[]]$Arguments) {
    $all = @("src/UniPhys.$Name/bin/Release/net10.0/UniPhys.$Name.dll") + $Arguments
    $line = ($all | ForEach-Object { '"' + $_ + '"' }) -join ' '
    return Start-Process dotnet -ArgumentList $line -NoNewWindow -PassThru
}

Write-Host "ビルドしています…"
foreach ($project in "Backend", "Frontend") {
    dotnet build "src/UniPhys.$project" -c Release -v quiet --nologo
    if ($LASTEXITCODE -ne 0) { exit 1 }
}

$backend = $null; $frontend = $null
try {
    $backendPort = Get-FreePort 5210
    $frontendPort = Get-FreePort 5200
    $options = @("--port=$backendPort", "--contentRoot=$root/src/UniPhys.Backend", "--folder=$root/scenes", "--cpu=$($Cpu.IsPresent)")
    if ($Scene) { $options += "--scene=$Scene" }
    $backend = Start-Part "Backend" $options
    if (-not (Wait-Port $backendPort $backend)) { throw "計算プロセスを起動できません" }
    $frontend = Start-Part "Frontend" @("--port=$frontendPort", "--backend=http://127.0.0.1:$backendPort", "--contentRoot=$root/src/UniPhys.Frontend")
    if (-not (Wait-Port $frontendPort $frontend)) { throw "画面プロセスを起動できません" }
    $url = "http://localhost:$frontendPort"
    Write-Host "UniPhys: $url （終了するには Ctrl+C）"
    if (-not $NoBrowser) { Start-Process $url }
    # どちらかが終わったら、もう一方も終える。
    while (-not $backend.HasExited -and -not $frontend.HasExited) { Start-Sleep -Milliseconds 300 }
}
finally {
    foreach ($process in $backend, $frontend) {
        if ($process -and -not $process.HasExited) { Stop-Process -Id $process.Id -ErrorAction SilentlyContinue }
    }
}
