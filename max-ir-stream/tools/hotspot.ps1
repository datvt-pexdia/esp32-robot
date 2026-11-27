# Bật Mobile Hotspot của Windows (2.4 GHz) cho robot MAX, theo tên/mật khẩu trong ..\hotspot_credentials.txt.
#   powershell -ExecutionPolicy Bypass -File tools\hotspot.ps1          # bật
#   powershell -ExecutionPolicy Bypass -File tools\hotspot.ps1 -Off     # tắt
# Windows tự tắt hotspot khi không có thiết bị nào kết nối một lúc, hoặc sau khi khởi động lại máy: chạy lại script này.
param([switch]$Off)
Add-Type -AssemblyName System.Runtime.WindowsRuntime
$null = [Windows.Networking.Connectivity.NetworkInformation, Windows.Networking.Connectivity, ContentType = WindowsRuntime]
$null = [Windows.Networking.NetworkOperators.NetworkOperatorTetheringManager, Windows.Networking.NetworkOperators, ContentType = WindowsRuntime]
$asTaskGen = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object { $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncOperation`1' })[0]
$asTaskAct = ([System.WindowsRuntimeSystemExtensions].GetMethods() | Where-Object { $_.Name -eq 'AsTask' -and $_.GetParameters().Count -eq 1 -and $_.GetParameters()[0].ParameterType.Name -eq 'IAsyncAction' })[0]
$resultType = [Windows.Networking.NetworkOperators.NetworkOperatorTetheringOperationResult]

$profile = [Windows.Networking.Connectivity.NetworkInformation]::GetInternetConnectionProfile()
if (-not $profile) { Write-Output "Không có kết nối Internet để chia sẻ (Windows cần một kết nối để bật Mobile Hotspot)."; exit 1 }
$tm = [Windows.Networking.NetworkOperators.NetworkOperatorTetheringManager]::CreateFromConnectionProfile($profile)

if ($Off) {
    $t = $asTaskGen.MakeGenericMethod($resultType).Invoke($null, @($tm.StopTetheringAsync())); $t.Wait(30000) | Out-Null
    Write-Output ("tắt hotspot: " + $t.Result.Status); exit 0
}

$credFile = Join-Path (Split-Path -Parent $PSScriptRoot) 'hotspot_credentials.txt'
$kv = @{}
Get-Content $credFile -Encoding UTF8 | Where-Object { $_ -match '^(\w+)=(.*)$' } | ForEach-Object { $kv[$Matches[1]] = $Matches[2] }
$c = $tm.GetCurrentAccessPointConfiguration()
if ($c.Ssid -ne $kv['ssid'] -or $c.Passphrase -ne $kv['password']) {
    $c.Ssid = $kv['ssid']; $c.Passphrase = $kv['password']
    try { $c.Band = [Windows.Networking.NetworkOperators.TetheringWiFiBand]::TwoPointFourGigahertz } catch {}
    $t = $asTaskAct.Invoke($null, @($tm.ConfigureAccessPointAsync($c))); $t.Wait(15000) | Out-Null
}
if ($tm.TetheringOperationalState -ne 'On') {
    $t = $asTaskGen.MakeGenericMethod($resultType).Invoke($null, @($tm.StartTetheringAsync())); $t.Wait(30000) | Out-Null
    Write-Output ("bật hotspot: " + $t.Result.Status + " " + $t.Result.AdditionalErrorMessage)
}
Write-Output ("hotspot " + $kv['ssid'] + ": " + $tm.TetheringOperationalState + ", thiết bị đang kết nối: " + $tm.ClientCount)
