param(
    [Parameter(Mandatory = $true)][string]$ProjectPath
)
$ErrorActionPreference = 'Stop'
$Repo = (Resolve-Path -LiteralPath $ProjectPath).Path
$Remote = 'https://github.com/Harshitk340/Indigenous-Flight-Controller.git'
$Branch = 'development'

function Run-Git {
    param([string[]]$Arguments)
    & git -C $Repo @Arguments
    if ($LASTEXITCODE -ne 0) { throw ('Git failed: ' + ($Arguments -join ' ')) }
}

Get-Command git -ErrorAction Stop | Out-Null
if (-not (Test-Path -LiteralPath $Repo -PathType Container)) {
    throw 'ProjectPath must be an existing directory.'
}
# Never reinitialize an existing repository or a folder inside another repository.
$inside = & git -C $Repo rev-parse --is-inside-work-tree 2>$null
if ($LASTEXITCODE -eq 0 -or (Test-Path -LiteralPath (Join-Path $Repo '.git'))) {
    throw 'An existing Git repository was detected. Stop and inspect git status and git remote -v; no files were changed.'
}

Run-Git -Arguments @('init', '-b', $Branch)
Run-Git -Arguments @('remote', 'add', 'origin', $Remote)
Run-Git -Arguments @('fetch', 'origin', $Branch)
# Only change the index and branch pointer, never overwrite the working directory.
Run-Git -Arguments @('reset', '--mixed', ('origin/' + $Branch))
Run-Git -Arguments @('branch', '--set-upstream-to=origin/development', $Branch)

# Populate repository files only if the corresponding local file does not exist.
$paths = @(Run-Git -Arguments @('-c', 'core.quotepath=false', 'ls-tree', '-r', '--name-only', 'HEAD'))
foreach ($path in $paths) {
    $target = Join-Path $Repo $path
    if (Test-Path -LiteralPath $target) {
        Write-Host ('Preserved existing local path: ' + $path)
        continue
    }
    Run-Git -Arguments @('restore', '--source=HEAD', '--worktree', '--', $path)
}

Write-Host ''
Write-Host 'Repository connected. No local files have been uploaded.'
Write-Host 'Review the status and any differences in .gitignore before the first manual commit.'
Run-Git -Arguments @('status', '--short')
