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

# Keep the app's Python to itself: a PYTHONPATH (ROS, conda, other tools) or `pip --user` packages would
# shadow or clash with the app's versions.
Remove-Item Env:PYTHONPATH, Env:PYTHONHOME, Env:VIRTUAL_ENV -ErrorAction SilentlyContinue
$env:PYTHONNOUSERSITE = "1"
$env:PIP_DISABLE_PIP_VERSION_CHECK = "1"

function Refresh-Path {
    $env:Path = [Environment]::GetEnvironmentVariable("Path", "Machine") + ";" +
                [Environment]::GetEnvironmentVariable("Path", "User")
}
function Install-WithWinget($id, $what) {
    if (-not (Get-Command winget -ErrorAction SilentlyContinue)) {
        Write-Host "$what is missing and winget is not available. Install $what, then run this again."
        exit 1
    }
    Write-Host "==> Installing $what ($id)"
    winget install --id $id -e --silent --accept-package-agreements --accept-source-agreements
    if ($LASTEXITCODE -ne 0) { throw "winget could not install $what" }
    Refresh-Path
}

$py = Find-Python
if (-not $py) {
    Install-WithWinget "Python.Python.3.12" "Python 3.12"
    $py = Find-Python
    if (-not $py) {
        Write-Host "Python was installed but this terminal cannot see it yet: open a new terminal and run this again."
        exit 1
    }
}
if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
    Install-WithWinget "Git.Git" "Git"
    if (-not (Get-Command git -ErrorAction SilentlyContinue)) {
        Write-Host "Git was installed but this terminal cannot see it yet: open a new terminal and run this again."
        exit 1
    }
}

Write-Host "==> Python environment: $Venv"
$vpy = Join-Path $Venv "Scripts\python.exe"
if (Test-Path $vpy) {
    $healthy = $false
    try { & $vpy -c "import sys" 2>$null | Out-Null; $healthy = ($LASTEXITCODE -eq 0) } catch { }
    if (-not $healthy) {
        Write-Host "    the existing environment is broken (Python changed?): recreating it"
        Remove-Item -Recurse -Force $Venv
    }
}
if (-not (Test-Path $vpy)) {
    $exe = $py[0]; $pargs = @($py | Select-Object -Skip 1)
    & $exe @pargs -m venv $Venv
    if ($LASTEXITCODE -ne 0) { throw "could not create the virtual environment" }
}
$reqs = Join-Path $Studio "requirements.txt"
& $vpy -m pip install -q --upgrade pip
Write-Host "==> Installing Python packages (first time takes a few minutes)"
& $vpy -m pip install -q --upgrade --upgrade-strategy only-if-needed -r $reqs
if ($LASTEXITCODE -ne 0) { throw "pip install failed" }
Write-Host "==> Checking package versions"
& $vpy -m pip check
if ($LASTEXITCODE -ne 0) {
    Write-Host "    version clash: reinstalling the app's packages"
    & $vpy -m pip install -q --force-reinstall -r $reqs
    & $vpy -m pip check
    if ($LASTEXITCODE -ne 0) { throw "packages still clash (see above)" }
}
(Get-FileHash -Algorithm SHA256 (Join-Path $Studio "requirements.txt")).Hash.ToLower() |
    Set-Content -NoNewline -Encoding ascii (Join-Path $Venv "requirements.sha256")

Write-Host "==> Command: $Studio\perceptx-studio.cmd"
$cmdFile = Join-Path $Studio "perceptx-studio.cmd"
"@echo off`r`nset PYTHONPATH=`r`nset PYTHONHOME=`r`nset PYTHONNOUSERSITE=1`r`n`"$vpy`" `"$Studio\launcher.py`" %*`r`n" | Set-Content -NoNewline -Encoding ascii $cmdFile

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
& $vpy -c "import perceptx_studio.server, mujoco, numpy, scipy, matplotlib, websockets, yaml, cryptography"
$ok = $LASTEXITCODE
Pop-Location
if ($ok -ne 0) { throw "the server does not import; see the error above" }
Write-Host "ok"

Write-Host ""
Write-Host "Done. Open 'Perceptx Studio' from the Start Menu or the Desktop."
Write-Host "The first start asks Windows Firewall to allow Python on private networks: allow it, so the robot and phone can connect."
