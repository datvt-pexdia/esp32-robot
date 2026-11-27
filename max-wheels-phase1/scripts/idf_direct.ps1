# Chạy idf.py không qua export.ps1 (dự phòng khi export.ps1 treo, ví dụ xtensa-esp-elf-gdb --version không trả về).
# Tự đặt IDF_PATH, PATH tới python venv, cmake, ninja, ccache, toolchain xtensa và esp-rom-elfs.
#   powershell -ExecutionPolicy Bypass -File scripts\idf_direct.ps1 [-C ..\max-ir-test] build
#   powershell -ExecutionPolicy Bypass -File scripts\idf_direct.ps1 -C ..\max-ir-test -p COM12 flash
param(
    [string]$C = '',
    [Parameter(ValueFromRemainingArguments = $true)][string[]]$Rest
)
$ErrorActionPreference = 'Continue'
$IdfPath = 'D:\esp\v5.5.2\esp-idf'
$Tools = 'D:\.espressif\tools'
$Venv = 'D:\.espressif\python_env\idf5.5_py3.11_env'

$env:IDF_PATH = $IdfPath
$env:IDF_TOOLS_PATH = 'D:\.espressif'
$env:IDF_PYTHON_ENV_PATH = $Venv
$env:ESP_ROM_ELF_DIR = "$Tools\esp-rom-elfs\20241011\"
$env:PATH = @(
    "$Venv\Scripts",
    "$Tools\xtensa-esp-elf\esp-14.2.0_20251107\xtensa-esp-elf\bin",
    "$Tools\cmake\3.30.2\bin",
    "$Tools\ninja\1.12.1",
    "$Tools\ccache\4.11.2\ccache-4.11.2-windows-x86_64",
    "$Tools\idf-exe\1.0.3",
    "$IdfPath\tools",
    $env:PATH
) -join ';'

$root = Split-Path -Parent $PSScriptRoot
$project = if ($C) { Resolve-Path (Join-Path $root $C) } else { $root }
Set-Location $project
& "$Venv\Scripts\python.exe" "$IdfPath\tools\idf.py" @Rest
exit $LASTEXITCODE
