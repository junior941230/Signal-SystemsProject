# 一鍵建立 / 更新本專案的 Python 環境
# 用法：在專案資料夾執行  .\setup_env.ps1   或直接雙擊 setup_env.bat
#
#   .\setup_env.ps1              自動選擇：有 uv 就用 uv，沒有就用 conda
#   .\setup_env.ps1 -Tool uv     指定用 uv   （依 pyproject.toml / uv.lock，裝在專案的 .venv）
#   .\setup_env.ps1 -Tool conda  指定用 conda（依 environment.yml，建立名為 lesson10 的 conda 環境）
#
# 優先用 uv：uv.lock 鎖定了每個套件的確切版本，每台電腦裝出來的環境都一樣，速度也快很多。
param(
    [ValidateSet('auto', 'uv', 'conda')]
    [string]$Tool = 'auto'
)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot

# 已知的錯誤：印出紅字說明後結束（不顯示 PowerShell 的錯誤堆疊）
function Stop-Setup([string]$Message) {
    Write-Host ''
    Write-Host $Message -ForegroundColor Red
    exit 1
}

# 依 PATH 和常見安裝位置找執行檔，找不到回傳 $null
function Find-Tool([string]$Name, [string[]]$Candidates) {
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return $Candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}

# 建好環境後用來驗證的 Python 指令：匯入所有用到的套件並印出版本
$checkCode = "import sys, numpy, scipy, matplotlib, serial, PySide6, pyqtgraph; " +
    "print('Python', sys.version.split()[0]); " +
    "print('numpy', numpy.__version__, '| scipy', scipy.__version__, '| matplotlib', matplotlib.__version__, '| pyserial', serial.__version__); " +
    "print('PySide6', PySide6.__version__, '| pyqtgraph', pyqtgraph.__version__)"

# ===== 1. 決定用 uv 還是 conda =====
$uv = Find-Tool 'uv' @(
    "$env:USERPROFILE\.local\bin\uv.exe",       # uv 官方安裝腳本的預設位置
    "$env:USERPROFILE\.cargo\bin\uv.exe")
$conda = Find-Tool 'conda' @(foreach ($root in "$env:USERPROFILE", "$env:LOCALAPPDATA", 'C:\ProgramData') {
        foreach ($name in 'anaconda3', 'miniconda3', 'miniforge3') { Join-Path $root "$name\Scripts\conda.exe" }
    })

if ($Tool -eq 'auto') {
    if ($uv) { $Tool = 'uv' } elseif ($conda) { $Tool = 'conda' }
    else {
        Stop-Setup ("找不到 uv 也找不到 conda，請先安裝其中一個再執行：`n" +
            "  uv（建議）：在 PowerShell 執行  irm https://astral.sh/uv/install.ps1 | iex`n" +
            "  conda    ：安裝 Miniconda / Anaconda / Miniforge")
    }
}

# ===== 2a. uv：依 pyproject.toml / uv.lock 建立 .venv =====
if ($Tool -eq 'uv') {
    if (-not $uv) { Stop-Setup '指定用 uv，但找不到 uv。安裝方式：irm https://astral.sh/uv/install.ps1 | iex' }
    if (-not (Test-Path (Join-Path $PSScriptRoot 'pyproject.toml'))) { Stop-Setup '找不到 pyproject.toml' }
    Write-Host "使用 uv：$uv"
    Write-Host '依 pyproject.toml / uv.lock 建立或更新 .venv（需要時 uv 會自動下載 Python）…'
    # uv sync：讓 .venv 剛好符合 uv.lock（缺的裝上、多的移除）
    & $uv sync
    if ($LASTEXITCODE -ne 0) { Stop-Setup "uv sync 失敗（exit code $LASTEXITCODE）" }

    Write-Host '驗證套件…'
    & $uv run --no-sync python -c $checkCode
    if ($LASTEXITCODE -ne 0) { Stop-Setup '套件匯入失敗' }

    Write-Host ''
    Write-Host '完成！執行 UI：' -ForegroundColor Green
    Write-Host '  uv run python pulse_ui.py --demo     （不接 Arduino，用模擬訊號）' -ForegroundColor Green
    Write-Host '  uv run python pulse_ui.py            （開視窗後選序列埠）' -ForegroundColor Green
    exit 0
}

# ===== 2b. conda：依 environment.yml 建立 conda 環境 =====
if (-not $conda) { Stop-Setup '指定用 conda，但找不到 conda。請先安裝 Miniconda / Anaconda / Miniforge。' }
$envFile = Join-Path $PSScriptRoot 'environment.yml'
if (-not (Test-Path $envFile)) { Stop-Setup "找不到 environment.yml：$envFile" }
Write-Host "使用 conda：$conda"

# 從 environment.yml 讀環境名稱
$nameLine = Select-String -Path $envFile -Pattern '^name:\s*(\S+)' | Select-Object -First 1
if (-not $nameLine) { Stop-Setup 'environment.yml 裡沒有 name: 欄位' }
$envName = $nameLine.Matches[0].Groups[1].Value

# 已存在就更新，不存在就建立
$existing = (& $conda env list --json | ConvertFrom-Json).envs | ForEach-Object { Split-Path $_ -Leaf }
if ($existing -contains $envName) {
    Write-Host "環境 $envName 已存在，依 environment.yml 更新…"
    & $conda env update -n $envName -f $envFile --prune
} else {
    Write-Host "建立環境 $envName …"
    # 不加 -y：conda env create 本來就不會詢問，舊版 conda 也不認得這個參數
    & $conda env create -f $envFile
}
if ($LASTEXITCODE -ne 0) { Stop-Setup "conda 執行失敗（exit code $LASTEXITCODE）" }

Write-Host '驗證套件…'
& $conda run -n $envName python -c $checkCode
if ($LASTEXITCODE -ne 0) { Stop-Setup '套件匯入失敗' }

Write-Host ''
Write-Host '完成！執行 UI：' -ForegroundColor Green
Write-Host "  conda activate $envName" -ForegroundColor Green
Write-Host '  python pulse_ui.py --demo     （不接 Arduino，用模擬訊號）' -ForegroundColor Green
exit 0
