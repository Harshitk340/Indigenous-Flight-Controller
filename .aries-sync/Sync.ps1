param([switch]$IncludeNewFiles)
$ErrorActionPreference = 'Stop'
$Repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$Branch = 'development'
$AllowedRemote = '^(https://github\.com/|git@github\.com:)Harshitk340/Indigenous-Flight-Controller(\.git)?$'
$env:GIT_TERMINAL_PROMPT = '0'
$env:GCM_INTERACTIVE = 'Never'

function Run-Git {
    param([string[]]$Arguments)
    & git -C $Repo @Arguments
    if ($LASTEXITCODE -ne 0) { throw ('Git failed: ' + ($Arguments -join ' ')) }
}

$lock = $null
$transcribing = $false
$exitCode = 0

try {
    Get-Command git -ErrorAction Stop | Out-Null
    $gitDir = (Run-Git -Arguments @('rev-parse', '--absolute-git-dir')).Trim()
    $top = (Run-Git -Arguments @('rev-parse', '--show-toplevel')).Trim()
    if ((Resolve-Path -LiteralPath $top).Path -ne $Repo) { throw 'Incorrect repository root.' }
    $lock = [System.IO.File]::Open((Join-Path $gitDir 'aries-sync.lock'), 'OpenOrCreate', 'ReadWrite', 'None')
    $log = Join-Path $gitDir 'aries-sync.log'
    if ((Test-Path -LiteralPath $log) -and (Get-Item -LiteralPath $log).Length -gt 5MB) {
        Move-Item -LiteralPath $log -Destination ($log + '.previous') -Force
    }
    Start-Transcript -Path $log -Append | Out-Null
    $transcribing = $true

    $current = (Run-Git -Arguments @('branch', '--show-current')).Trim()
    if ($current -ne $Branch) { throw 'Sync runs only on development. Switch branches manually.' }
    $remote = (Run-Git -Arguments @('remote', 'get-url', 'origin')).Trim()
    $pushRemote = (Run-Git -Arguments @('remote', 'get-url', '--push', 'origin')).Trim()
    if ($remote -notmatch $AllowedRemote -or $pushRemote -notmatch $AllowedRemote) {
        throw 'Refusing to use an unexpected fetch or push origin.'
    }
    foreach ($state in @('MERGE_HEAD', 'rebase-merge', 'rebase-apply', 'CHERRY_PICK_HEAD', 'REVERT_HEAD', 'sequencer', 'BISECT_LOG')) {
        if (Test-Path -LiteralPath (Join-Path $gitDir $state)) {
            throw 'A Git operation is already in progress. Resolve it manually before sync.'
        }
    }
    if (@(Run-Git -Arguments @('ls-files', '-u')).Count -gt 0) {
        throw 'There are unresolved conflicts. Resolve them manually.'
    }

    # Fetch before attempting to publish; a network/authentication error stops safely.
    Run-Git -Arguments @('fetch', 'origin', $Branch)

    # Default: tracked modifications/deletions and explicitly staged new files.
    # New nonignored files are included only if the user enabled the switch.
    if ($IncludeNewFiles) {
        Run-Git -Arguments @('add', '-A', '--', '.')
    } else {
        Run-Git -Arguments @('add', '-u', '--', '.')
    }

    & git -C $Repo diff --cached --quiet --exit-code
    $changed = $LASTEXITCODE
    if ($changed -gt 1) { throw 'Unable to inspect staged changes.' }

    if ($changed -eq 1) {
        # Check staged filenames and object sizes, not only working-copy sizes.
        $names = @(Run-Git -Arguments @('-c', 'core.quotepath=false', 'diff', '--cached', '--name-only', '--diff-filter=ACMR'))
        foreach ($name in $names) {
            if ($name -match '(?i)(^|/)(\.env(\..+)?|secrets|private|credentials|id_rsa|id_ed25519)(/|$)' -and $name -notmatch '(?i)(^|/)\.env\.example$') {
                throw 'Potentially private file is staged. Review manually; nothing was pushed.'
            }
            if ($name -match '(?i)(\.(pem|key|pfx|p12|jks|keystore)$|secrets\.(h|hpp)$)') {
                throw 'Potential credential file is staged. Review manually; nothing was pushed.'
            }
            $bytes = [int64](Run-Git -Arguments @('cat-file', '-s', (':' + $name)))
            if ($bytes -gt 95MB) { throw 'A staged file exceeds 95 MiB. Use an appropriate large-file workflow.' }
        }

        # A limited guard against common accidental credentials; it is not a complete scanner.
        $secretPattern = '-----BEGIN ([A-Z ]+ )?PRIVATE KEY-----|gh[pousr]_[A-Za-z0-9]{20,}|github_pat_[A-Za-z0-9_]{20,}|AKIA[0-9A-Z]{16}|sk-[A-Za-z0-9_-]{20,}'
        $addedLines = @(Run-Git -Arguments @('diff', '--cached', '--no-color', '--no-ext-diff', '--unified=0') |
            Where-Object { $_ -match '^\+(?!\+\+)' -and $_ -match $secretPattern })
        if ($addedLines.Count -gt 0) { throw 'Possible embedded credentials detected. Review staged content manually; nothing was pushed.' }

        $message = 'PC sync: ' + (Get-Date -Format 'yyyy-MM-dd HH:mm:ss')
        Run-Git -Arguments @('commit', '-m', $message)
    }

    # Rebase only on this branch. If a conflict occurs, abort this rebase and preserve the local commit.
    & git -C $Repo rebase ('origin/' + $Branch)
    if ($LASTEXITCODE -ne 0) {
        if ((Test-Path -LiteralPath (Join-Path $gitDir 'rebase-merge')) -or
            (Test-Path -LiteralPath (Join-Path $gitDir 'rebase-apply'))) {
            & git -C $Repo rebase --abort
            if ($LASTEXITCODE -ne 0) {
                throw 'Rebase could not be aborted; resolve it manually. No push attempted.'
            }
        }
        throw 'Remote and local changes could not be reconciled. Local changes remain on development; resolve manually.'
    }

    # A normal fast-forward push; never force and never push main.
    Run-Git -Arguments @('push', 'origin', $Branch)
    Write-Host ('Sync finished at ' + (Get-Date))
} catch {
    $exitCode = 1
    Write-Host ('SYNC STOPPED: ' + $_.Exception.Message)
} finally {
    if ($transcribing) { Stop-Transcript | Out-Null }
    if ($null -ne $lock) { $lock.Dispose() }
}
exit $exitCode
