# 一鍵建立 / 更新本專案的 conda 環境（依 environment.yml）
# 用法：在專案資料夾執行  .\setup_env.ps1   或直接雙擊 setup_env.bat
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot

$envFile = Join-Path $PSScriptRoot 'environment.yml'
if (-not (Test-Path $envFile)) { throw "找不到 environment.yml：$envFile" }

# 1. 找 conda：先看 PATH，再看常見安裝位置
$conda = (Get-Command conda -ErrorAction SilentlyContinue).Source
if (-not $conda) {
    $candidates = foreach ($root in "$env:USERPROFILE", "$env:LOCALAPPDATA", 'C:\ProgramData') {
        foreach ($name in 'anaconda3', 'miniconda3', 'miniforge3') {
            Join-Path $root "$name\Scripts\conda.exe"
        }
    }
    $conda = $candidates | Where-Object { Test-Path $_ } | Select-Object -First 1
}
if (-not $conda) {
    throw '找不到 conda。請先安裝 Miniconda / Anaconda / Miniforge 後再執行。'
}
Write-Host "使用 conda：$conda"

# 2. 從 environment.yml 讀環境名稱
$envName = (Select-String -Path $envFile -Pattern '^name:\s*(\S+)').Matches[0].Groups[1].Value
if (-not $envName) { throw 'environment.yml 裡沒有 name: 欄位' }

# 3. 已存在就更新，不存在就建立
$existing = (& $conda env list --json | ConvertFrom-Json).envs | ForEach-Object { Split-Path $_ -Leaf }
if ($existing -contains $envName) {
    Write-Host "環境 $envName 已存在，依 environment.yml 更新…"
    & $conda env update -n $envName -f $envFile --prune
} else {
    Write-Host "建立環境 $envName …"
    & $conda env create -f $envFile -y
}
if ($LASTEXITCODE -ne 0) { throw "conda 執行失敗（exit code $LASTEXITCODE）" }

# 4. 驗證套件可匯入
Write-Host '驗證套件…'
& $conda run -n $envName python -c "import sys, numpy, scipy, matplotlib, serial; print('Python', sys.version.split()[0]); print('numpy', numpy.__version__, '| scipy', scipy.__version__, '| matplotlib', matplotlib.__version__, '| pyserial', serial.__version__)"
if ($LASTEXITCODE -ne 0) { throw '套件匯入失敗' }

Write-Host ''
Write-Host "完成！使用方式：conda activate $envName" -ForegroundColor Green
