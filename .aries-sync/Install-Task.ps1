param(
    [ValidateRange(1, 60)][int]$Minutes = 5,
    [switch]$IncludeNewFiles
)
$ErrorActionPreference = 'Stop'
$Repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$Sync = Join-Path $PSScriptRoot 'Sync.ps1'
$TaskName = 'ARIES-Flight-Controller-Sync'
if (-not (Test-Path -LiteralPath $Sync -PathType Leaf)) { throw 'Sync.ps1 was not found.' }
if (Get-ScheduledTask -TaskName $TaskName -ErrorAction SilentlyContinue) {
    throw ('Task already exists: ' + $TaskName + '. Manage it in Task Scheduler rather than overwriting it.')
}
if ($IncludeNewFiles) {
    $answer = Read-Host 'This public repository will automatically publish new nonignored files. Review .gitignore and type YES to enable'
    if ($answer -cne 'YES') { throw 'Cancelled. No task created.' }
}
$psExe = Join-Path $env:SystemRoot 'System32\WindowsPowerShell\v1.0\powershell.exe'
$arguments = '-NoProfile -NonInteractive -File "' + $Sync + '"'
if ($IncludeNewFiles) { $arguments += ' -IncludeNewFiles' }
$action = New-ScheduledTaskAction -Execute $psExe -Argument $arguments -WorkingDirectory $Repo
$trigger = New-ScheduledTaskTrigger -Once -At (Get-Date).AddMinutes(1) -RepetitionInterval (New-TimeSpan -Minutes $Minutes)
$principal = New-ScheduledTaskPrincipal -UserId ([System.Security.Principal.WindowsIdentity]::GetCurrent().Name) -LogonType Interactive -RunLevel Limited
$settings = New-ScheduledTaskSettingsSet -StartWhenAvailable -MultipleInstances IgnoreNew -ExecutionTimeLimit (New-TimeSpan -Minutes 15)
Register-ScheduledTask -TaskName $TaskName -Action $action -Trigger $trigger -Principal $principal -Settings $settings -Description 'Synchronize the ARIES development branch with GitHub while the user is signed in.' | Out-Null
Write-Host ('Installed ' + $TaskName + '. Check Task Scheduler and .git\aries-sync.log after the first run.')
