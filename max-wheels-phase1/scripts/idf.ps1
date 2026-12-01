# Chạy idf.py với ESP-IDF 5.5.2 trên ổ D:, không cần mở "ESP-IDF terminal".
# Ví dụ:  powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 build
#         powershell -ExecutionPolicy Bypass -File scripts\idf.ps1 -p COM5 flash
param([Parameter(ValueFromRemainingArguments = $true)][string[]]$IdfArgs)

# Không dùng 'Stop': PowerShell 5.1 coi stderr của activate.py/idf.py là lỗi và dừng script.
$ErrorActionPreference = 'Continue'
# Biến đặt bằng setx chưa tới cửa sổ đang mở (VS Code giữ môi trường cũ) -> đọc thẳng từ registry User.
foreach ($n in 'MAX_IDF_PATH', 'MAX_IDF_TOOLS', 'MAX_IDF_PYTHON', 'PIP_CACHE_DIR', 'CCACHE_DIR') {
    if (-not (Get-Item "env:$n" -ErrorAction SilentlyContinue)) {
        $v = [Environment]::GetEnvironmentVariable($n, 'User')
        if ($v) { Set-Item "env:$n" $v }
    }
}
$IdfPath   = if ($env:MAX_IDF_PATH)   { $env:MAX_IDF_PATH }   else { 'D:\esp\v5.5.2\esp-idf' }
$ToolsPath = if ($env:MAX_IDF_TOOLS) { $env:MAX_IDF_TOOLS } else { 'D:\.espressif' }

if ($env:IDF_PATH -ne $IdfPath -or -not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
    $env:IDF_TOOLS_PATH = $ToolsPath
    # Python 3.14 của hệ thống làm export.ps1 đi tìm venv py3.14 không tồn tại -> ưu tiên Python 3.11 của IDF.
    # Bộ cài Windows có sẵn idf-python/idf-git; cài thủ công thì đặt MAX_IDF_PYTHON (vd. D:\Python311). Xem INSTALL.md.
    $prepend = @($env:MAX_IDF_PYTHON) + @(Get-ChildItem "$ToolsPath\tools\idf-python\*" -Directory -ErrorAction SilentlyContinue |
        Sort-Object Name -Descending | Select-Object -First 1 -ExpandProperty FullName) +
        @(Get-ChildItem "$ToolsPath\tools\idf-git\*\cmd" -Directory -ErrorAction SilentlyContinue |
        Sort-Object FullName -Descending | Select-Object -First 1 -ExpandProperty FullName)
    $prepend = $prepend | Where-Object { $_ -and (Test-Path $_) }
    if ($prepend) { $env:PATH = (($prepend -join ';') + ';' + $env:PATH) }
    $log = Join-Path $env:TEMP 'max_idf_export.log'
    . (Join-Path $IdfPath 'export.ps1') *> $log
    if (-not (Get-Command idf.py -ErrorAction SilentlyContinue)) {
        Get-Content $log -Tail 20
        throw "Kích hoạt ESP-IDF thất bại (log: $log)"
    }
}

Set-Location (Split-Path $PSScriptRoot -Parent)
if (-not $IdfArgs -or $IdfArgs.Count -eq 0) { $IdfArgs = @('build') }
idf.py @IdfArgs
exit $LASTEXITCODE
