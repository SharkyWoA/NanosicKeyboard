<#
.SYNOPSIS
    Installs ShengTabletSwitch, creates a zero-UAC AtLogOn Scheduled Task,
    and places a one-click Desktop shortcut directly on the user's Desktop.
#>
[CmdletBinding()]
param(
    [string]$SourceExe = (Join-Path $PSScriptRoot 'build\ShengTabletSwitch.exe'),
    [string]$InstallDir = 'C:\Tools\ShengTabletSwitch',
    [string]$ShortcutName = '平板模式切换.lnk',
    [switch]$AllUsers,
    [switch]$NoStart
)

$ErrorActionPreference = 'Stop'

if (-not (Test-Path $SourceExe)) {
    $fallback = Join-Path $PSScriptRoot 'ShengTabletSwitch.exe'
    if (Test-Path $fallback) {
        $SourceExe = $fallback
    } else {
        throw "ShengTabletSwitch.exe not found at '$SourceExe'. Build it first with build.sh."
    }
}

New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null
$TargetExe = Join-Path $InstallDir 'ShengTabletSwitch.exe'

Get-Process -Name 'ShengTabletSwitch' -ErrorAction SilentlyContinue | Stop-Process -Force -ErrorAction SilentlyContinue
Start-Sleep -Milliseconds 300
Copy-Item -Force $SourceExe $TargetExe

# Register zero-UAC highest-privilege AtLogOn Scheduled Task (runs on battery too)
$act = New-ScheduledTaskAction -Execute $TargetExe -Argument '--silent'
if ($AllUsers) {
    $trg = New-ScheduledTaskTrigger -AtLogOn
    $pri = New-ScheduledTaskPrincipal -GroupId 'BUILTIN\Users' -RunLevel Highest
} else {
    $trg = New-ScheduledTaskTrigger -AtLogOn -User $env:USERNAME
    $pri = New-ScheduledTaskPrincipal -UserId $env:USERNAME -LogonType Interactive -RunLevel Highest
}
$set = New-ScheduledTaskSettingsSet `
    -AllowStartIfOnBatteries `
    -DontStopIfGoingOnBatteries `
    -ExecutionTimeLimit (New-TimeSpan -Seconds 0) `
    -MultipleInstances IgnoreNew

Register-ScheduledTask -TaskName 'ShengTabletSwitch' -Action $act -Trigger $trg -Settings $set -Principal $pri -Force | Out-Null

# Create Desktop shortcut directly on the user's Desktop (or Public Desktop with -AllUsers)
$desktopDir = if ($AllUsers) {
    [Environment]::GetFolderPath('CommonDesktopDirectory')
} else {
    [Environment]::GetFolderPath('Desktop')
}
$lnkPath = Join-Path $desktopDir $ShortcutName
$wsh = New-Object -ComObject WScript.Shell
$sc = $wsh.CreateShortcut($lnkPath)
$sc.TargetPath = $TargetExe
$sc.Arguments = '--toggle'
$sc.WorkingDirectory = $InstallDir
$sc.IconLocation = "$TargetExe,0"
$sc.Description = 'Xiaomi Pad 6S Pro Tablet/Desktop Mode Toggle & Icon Spacing Fixer'
$sc.Save()

if (-not $NoStart) {
    Start-ScheduledTask -TaskName 'ShengTabletSwitch'
}

Write-Host "[OK] Installed: $TargetExe"
Write-Host "[OK] Desktop shortcut: $lnkPath"
Write-Host "[OK] Scheduled Task 'ShengTabletSwitch' registered (AtLogOn, Highest, zero-UAC)."
