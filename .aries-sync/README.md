# Windows PC synchronization

This setup uses Git for Windows and Windows PowerShell, and keeps ongoing changes on the development branch. Only files within the dedicated flight-controller Git working directory are eligible. The GitHub repository is public.

## Before setup

1. Back up your existing project folder.
2. Install Git for Windows and configure your Git identity. Sign in to GitHub through Git Credential Manager during the first manual push.
3. Review the project for restricted material and personal data. Review the repository's .gitignore and combine it with any pre-existing local .gitignore. The ignore rules and limited secret detection cannot guarantee that every secret is excluded.
4. If your project already contains a Git repository, do not reinitialize it; inspect its remote, branch, and history first.

## Connect an existing non-Git project folder

Download and inspect Initialize-Local.ps1, then run it from Windows PowerShell with -ProjectPath pointing to your project folder. It preserves existing files, restores missing setup files, and does not upload anything. If setup reports an error, stop and inspect the Git status instead of rerunning initialization blindly.

After initialization, manually review what will be published. Then stage the intended project files and commit/push from PowerShell:

    git status --short
    git add -A
    git diff --cached --stat
    git diff --cached
    git commit -m "Import reviewed flight controller project"
    git push -u origin development

Do not publish if any private material is staged. If a file has been staged unintentionally, unstage it, update .gitignore, and check again.

## Enable recurring synchronization

After a successful manual push, run .aries-sync/Install-Task.ps1 from the project folder. It defaults to every 5 minutes. By default, only tracked files and intentionally staged new files are uploaded; use -IncludeNewFiles to explicitly opt into automatic publication of all new nonignored files. The automatic task uses the current Windows user (not administrator) and runs while that user is signed in and the PC is awake, GitHub is reachable and credentials are available. PowerShell execution policy must permit the verified scripts; do not disable security controls broadly.

The sync script fetches remote commits, commits staged local work, rebases onto origin/development, and uses a normal push. It stops on conflicts or detected secret patterns, and never force-pushes. Changes may be published without being tested; development is not a flight-ready branch.

Check Task Scheduler (ARIES-Flight-Controller-Sync) and .git/aries-sync.log for status. Run Sync.ps1 manually to test it. To pause, disable the scheduled task in Task Scheduler. To change the interval, delete that named task and reinstall it with the desired -Minutes value.

## ChatGPT

Use the connected GitHub repository on development for each flight-controller task and have ChatGPT commit the completed changes. The local task pulls those commits. Unrelated chats and local files outside the working directory are not monitored.
