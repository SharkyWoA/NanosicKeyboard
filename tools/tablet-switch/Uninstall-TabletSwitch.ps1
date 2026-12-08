[CmdletBinding()]
param(
    [string]$InstallDir = 'C:\Tools\ShengTabletSwitch',
    [string]$ShortcutName = '平板模式切换.lnk'
)

$ErrorActionPreference = 'Continue'
Get-Process -Name 'ShengTabletSwitch' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
Unregister-ScheduledTask -TaskName 'ShengTabletSwitch' -Confirm:$false -ErrorAction SilentlyContinue

foreach ($dir in @([Environment]::GetFolderPath('Desktop'), [Environment]::GetFolderPath('CommonDesktopDirectory'))) {
    if ($dir) {
        $lnk = Join-Path $dir $ShortcutName
        if (Test-Path $lnk) { Remove-Item -Force $lnk -ErrorAction SilentlyContinue }
    }
}

if (Test-Path $InstallDir) {
    Remove-Item -Recurse -Force $InstallDir -ErrorAction SilentlyContinue
}
Remove-Item -Path 'HKCU:\Software\ShengTabletSwitch' -Recurse -Force -ErrorAction SilentlyContinue
Write-Host "[OK] ShengTabletSwitch uninstalled cleanly."
