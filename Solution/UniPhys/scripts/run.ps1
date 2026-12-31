# ビルド済みの UniPhys を起動し、専用の画面で開く。ビルドはしない（build.bat で行う）。画面を閉じると、すべて終わる。直下の run.bat から呼ばれる。使い方: run.bat [シーンファイル] [-Cpu] [-NoBrowser]
# 画面を開かずに、デモの速さを測る: run.bat -Speed [シーンの名前の一部] [-Cpu]
# 同じデモをたくさん並べた時の速さを測る: run.bat -Many [シーンの名前の一部] [-Cpu]
# 速さと、GPU と CPU の結果の一致をまとめて測り、前回と比べる報告を作る: run.bat -Measure [all | シーンの名前の一部]（省くと代表のシーンだけを短く測る。scripts\measure.bat はビルドから行う）
param([string]$Scene = "", [switch]$Cpu, [switch]$NoBrowser, [switch]$Speed, [switch]$Many, [switch]$Measure, [switch]$Diagnose)
$ErrorActionPreference = "Stop"
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8

if (-not (Get-Command dotnet -ErrorAction SilentlyContinue) -or -not (dotnet --list-sdks | Select-String '^10\.')) {
    Write-Host "エラー: .NET 10 SDK が必要です（https://dotnet.microsoft.com/download）" -ForegroundColor Red
    exit 1
}
if (-not (Get-Command ffmpeg -ErrorAction SilentlyContinue)) {
    Write-Host "注意: FFmpeg が見つかりません。録画（M2 以降）で必要です。" -ForegroundColor Yellow
}
if ($Scene -and -not $Speed -and -not $Many -and -not $Measure) { $Scene = (Resolve-Path $Scene).Path }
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

# タブやアドレス欄の無い画面で開けるブラウザ。Edge は Windows に標準で入っている。
function Find-AppBrowser {
    if ($env:UNIPHYS_BROWSER) { return $env:UNIPHYS_BROWSER }
    foreach ($name in "Microsoft\Edge\Application\msedge.exe", "Google\Chrome\Application\chrome.exe") {
        foreach ($base in ${env:ProgramFiles(x86)}, $env:ProgramFiles, $env:LOCALAPPDATA) {
            if ($base -and (Test-Path (Join-Path $base $name))) { return Join-Path $base $name }
        }
    }
    return $null
}

function Format-Arguments([string[]]$Arguments) { return ($Arguments | ForEach-Object { '"' + $_ + '"' }) -join ' ' }

# Windows PowerShell 5.1 の Start-Process は空白を含む引数を囲まないため、自分で囲む。
function Start-Part([string]$Name, [string[]]$Arguments) {
    $line = Format-Arguments (@("src/UniPhys.$Name/bin/Release/net10.0/UniPhys.$Name.dll") + $Arguments)
    $process = Start-Process dotnet -ArgumentList $line -NoNewWindow -PassThru
    $null = $process.Handle   # 先に取っておかないと、終わった後に ExitCode を読めない。
    return $process
}

# ビルドが済むと、プロジェクトごとに印のファイルの時刻が新しくなる。
$stamps = foreach ($project in "Backend", "Frontend") { Get-Item "src/UniPhys.$project/bin/Release/net10.0/built.stamp" -ErrorAction SilentlyContinue }
if (@($stamps).Count -lt 2) {
    Write-Host "エラー: まだビルドされていません。先に build.bat を実行してください。" -ForegroundColor Red
    exit 1
}
$built = ($stamps | Sort-Object LastWriteTimeUtc)[0].LastWriteTimeUtc
$changed = Get-ChildItem src, config -Recurse -File |
    Where-Object { $_.LastWriteTimeUtc -gt $built -and $_.FullName -notmatch '[\\/](bin|obj)[\\/]|\.user$' } | Select-Object -First 1
if ($changed) {
    Write-Host "注意: 前回のビルドの後に、ソースが変わっています。新しい内容を使うには、この画面を閉じて build.bat を実行してください。" -ForegroundColor Yellow
    if (-not [Console]::IsInputRedirected) { $null = Read-Host "前回ビルドしたまま起動するには、Enter を押してください" }
}

if ($Diagnose) {
    $report = Join-Path ([Environment]::GetFolderPath("LocalApplicationData")) "UniPhys\diagnose.txt"
    New-Item -ItemType Directory -Force (Split-Path $report) | Out-Null
    Remove-Item $report -ErrorAction SilentlyContinue
    & dotnet "src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll" "--contentRoot=$root/src/UniPhys.Backend" "--folder=$root/scenes" "--cpu=$($Cpu.IsPresent)" "--diagnose=$Scene" "--out=$report"
    $result = $LASTEXITCODE
    if (Test-Path $report) { Start-Process notepad.exe $report }
    exit $result
}

if ($Measure) {
    $folder = Join-Path ([Environment]::GetFolderPath("LocalApplicationData")) "UniPhys\measure\$(Get-Date -Format 'yyyy-MM-dd_HH-mm-ss')"
    & dotnet "src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll" "--contentRoot=$root/src/UniPhys.Backend" "--folder=$root/scenes" "--cpu=$($Cpu.IsPresent)" "--measure=$Scene" "--out=$folder"
    $result = $LASTEXITCODE
    $report = Join-Path $folder "report.html"
    if (Test-Path $report) {
        Start-Process $report
        Start-Process explorer.exe "/select,`"$report`""
    }
    exit $result
}

if ($Speed -or $Many) {
    & dotnet "src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll" "--contentRoot=$root/src/UniPhys.Backend" "--folder=$root/scenes" "--cpu=$($Cpu.IsPresent)" "--$(if ($Many) { 'many' } else { 'speed' })=$Scene"
    $result = $LASTEXITCODE
    # 表を人に渡しやすいように、できたファイルを選んだ状態でフォルダを開く。
    $table = Join-Path ([Environment]::GetFolderPath("LocalApplicationData")) "UniPhys\$(if ($Many) { 'many' } else { 'speed' }).md"
    if ($result -eq 0 -and (Test-Path $table)) { Start-Process explorer.exe "/select,`"$table`"" }
    exit $result
}

$backend = $null; $frontend = $null; $window = $null
try {
    $backendPort = Get-FreePort 5210
    $frontendPort = Get-FreePort 5200
    $options = @("--port=$backendPort", "--contentRoot=$root/src/UniPhys.Backend", "--folder=$root/scenes", "--cpu=$($Cpu.IsPresent)")
    if ($Scene) { $options += "--scene=$Scene" }
    $backend = Start-Part "Backend" $options
    if (-not (Wait-Port $backendPort $backend)) { throw "計算プロセスを起動できません" }
    $browser = if ($NoBrowser) { $null } else { Find-AppBrowser }
    $frontend = Start-Part "Frontend" @("--port=$frontendPort", "--exit-with-window=$([bool]$browser)", "--backend=http://127.0.0.1:$backendPort", "--contentRoot=$root/src/UniPhys.Frontend")
    if (-not (Wait-Port $frontendPort $frontend)) { throw "画面プロセスを起動できません" }
    $url = "http://localhost:$frontendPort"
    if ($browser) {
        Write-Host "UniPhys を開きました。画面を閉じると、このコンソールも終わります。（$url）"
        # 専用のプロファイルを使い、普段のブラウザの画面や設定と混ざらないようにする。
        $profileFolder = Join-Path ([Environment]::GetFolderPath("LocalApplicationData")) "UniPhys/browser"
        $window = Start-Process $browser -PassThru -ArgumentList (Format-Arguments @("--app=$url", "--user-data-dir=$profileFolder", "--no-first-run", "--no-default-browser-check", "--disable-background-mode"))
        $null = $window.Handle
        $opened = Get-Date
    }
    else {
        Write-Host "UniPhys: $url （終了するには Ctrl+C）"
        if (-not $NoBrowser) { Start-Process $url }
    }
    # どちらかが終わったら、もう一方も終える。
    while (-not $backend.HasExited -and -not $frontend.HasExited) {
        Start-Sleep -Milliseconds 300
        # 閉じた通知が届かないままブラウザが終わった時の備え。すぐ終わった場合は、開いている別のブラウザに任せただけなので数えない。
        if ($window -and $window.HasExited) {
            if ($window.ExitCode -eq 0 -and ((Get-Date) - $opened).TotalSeconds -gt 10) {
                try { Invoke-WebRequest "$url/closing" -Method Post -Headers @{ Origin = $url } -UseBasicParsing | Out-Null } catch { }
            }
            $window = $null
        }
    }
    if ($backend.HasExited -and $backend.ExitCode -ne 0) { throw "計算プロセスが異常終了しました" }
    if ($frontend.HasExited -and $frontend.ExitCode -ne 0) { throw "画面プロセスが異常終了しました" }
}
finally {
    foreach ($process in $backend, $frontend) {
        if ($process -and -not $process.HasExited) { Stop-Process -Id $process.Id -ErrorAction SilentlyContinue }
    }
    # 「終了」を選んだのに画面が残っている時は、閉じる。
    if ($window -and -not $window.HasExited) { $null = $window.CloseMainWindow() }
}
