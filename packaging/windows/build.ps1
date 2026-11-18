# Build Perceptx Studio as a Windows app from this git checkout.
#   packaging\windows\build.cmd            build / rebuild (safe to run again)
#   packaging\windows\build.cmd -Remove    take the shortcuts away (keeps the checkout and data)
# What it makes:
#   studio\.venv\                               the app's own Python with its packages
#   Start Menu\Programs\Perceptx Studio\        Perceptx Studio, Simulation, Stop, Update shortcuts
#   Desktop\Perceptx Studio.lnk
#   studio\perceptx-studio.cmd                  command: start | stop | update | status | open
param([switch]$Remove)
$ErrorActionPreference = "Stop"

$Repo   = (Resolve-Path (Join-Path $PSScriptRoot "..\..")).Path
$Studio = Join-Path $Repo "studio"
$Venv   = Join-Path $Studio ".venv"
$Menu   = Join-Path ([Environment]::GetFolderPath("Programs")) "Perceptx Studio"
$DeskLnk = Join-Path ([Environment]::GetFolderPath("Desktop")) "Perceptx Studio.lnk"
$Icon   = Join-Path $PSScriptRoot "perceptx-studio.ico"

if ($Remove) {
    Remove-Item -Recurse -Force $Menu -ErrorAction SilentlyContinue
    Remove-Item -Force $DeskLnk -ErrorAction SilentlyContinue
    Write-Host "Removed the shortcuts. The checkout, studio\.venv and studio\data are kept."
    exit 0
}

function Find-Python {
    $ErrorActionPreference = "Continue"   # `py -3.x` writes to stderr when that version is missing
    foreach ($c in @(@("py", "-3.12"), @("py", "-3.11"), @("py", "-3.10"), @("python"))) {
        $exe = $c[0]; $pa = @($c | Select-Object -Skip 1)
        if (Get-Command $exe -ErrorAction SilentlyContinue) {
            try {
                & $exe @pa -c "import sys; sys.exit(0 if (3,10) <= sys.version_info[:2] <= (3,12) else 1)" 2>$null | Out-Null
                if ($LASTEXITCODE -eq 0) { return ,$c }
            } catch { }
        }
    }
    return $null
}

$py = Find-Python
if (-not $py) {
    Write-Host "Python 3.10, 3.11 or 3.12 is needed. Install it with:"
    Write-Host "  winget install Python.Python.3.12"
    Write-Host "then open a new terminal and run this again."
    exit 1
}
if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    Write-Host "git not found. Install it with:  winget install Git.Git"
    exit 1
}

Write-Host "==> Python environment: $Venv"
$vpy = Join-Path $Venv "Scripts\python.exe"
if (-not (Test-Path $vpy)) {
    $exe = $py[0]; $pargs = @($py | Select-Object -Skip 1)
    & $exe @pargs -m venv $Venv
    if ($LASTEXITCODE -ne 0) { throw "could not create the virtual environment" }
}
& $vpy -m pip install --disable-pip-version-check -q --upgrade pip
Write-Host "==> Installing Python packages (first time takes a few minutes)"
& $vpy -m pip install --disable-pip-version-check -q -r (Join-Path $Studio "requirements.txt")
if ($LASTEXITCODE -ne 0) { throw "pip install failed" }
(Get-FileHash -Algorithm SHA256 (Join-Path $Studio "requirements.txt")).Hash.ToLower() |
    Set-Content -NoNewline -Encoding ascii (Join-Path $Venv "requirements.sha256")

Write-Host "==> Command: $Studio\perceptx-studio.cmd"
$cmdFile = Join-Path $Studio "perceptx-studio.cmd"
"@echo off`r`n`"$vpy`" `"$Studio\launcher.py`" %*`r`n" | Set-Content -NoNewline -Encoding ascii $cmdFile

Write-Host "==> Shortcuts"
$vpyw = Join-Path $Venv "Scripts\pythonw.exe"
$launcher = Join-Path $Studio "launcher.py"
New-Item -ItemType Directory -Force $Menu | Out-Null
$shell = New-Object -ComObject WScript.Shell
function New-Shortcut($path, $target, $arguments, $desc) {
    $s = $shell.CreateShortcut($path)
    $s.TargetPath = $target
    $s.Arguments = $arguments
    $s.WorkingDirectory = $Studio
    $s.IconLocation = "$Icon,0"
    $s.Description = $desc
    $s.Save()
}
New-Shortcut (Join-Path $Menu "Perceptx Studio.lnk") $vpyw "`"$launcher`" start" "Mission control for Perceptx robots"
New-Shortcut (Join-Path $Menu "Perceptx Studio (simulation).lnk") $vpyw "`"$launcher`" start -- --sim" "Start Studio with the simulated robot"
New-Shortcut (Join-Path $Menu "Stop Perceptx Studio.lnk") $vpyw "`"$launcher`" stop" "Stop the Studio server"
New-Shortcut (Join-Path $Menu "Update Perceptx Studio.lnk") $vpy "`"$launcher`" update" "Pull the latest main from git"
New-Shortcut $DeskLnk $vpyw "`"$launcher`" start" "Mission control for Perceptx robots"

Write-Host "==> Checking the server imports"
Push-Location $Studio
& $vpy -c "import perceptx_studio.server"
$ok = $LASTEXITCODE
Pop-Location
if ($ok -ne 0) { throw "the server does not import; see the error above" }
Write-Host "ok"

Write-Host ""
Write-Host "Done. Open 'Perceptx Studio' from the Start Menu or the Desktop."
Write-Host "The first start asks Windows Firewall to allow Python on private networks: allow it, so the robot and phone can connect."
