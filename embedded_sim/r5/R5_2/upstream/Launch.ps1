param([double]$PauseAt=0)
$ErrorActionPreference='Stop'
try {
 if($env:R4_VIEWER_PYTHON){$viewerPython=$env:R4_VIEWER_PYTHON}
 elseif(Test-Path -LiteralPath (Join-Path $PSScriptRoot '.venv\Scripts\python.exe')){$viewerPython=Join-Path $PSScriptRoot '.venv\Scripts\python.exe'}
 else {$viewerPython=(Get-Command python.exe -ErrorAction Stop).Source}
 $env:PYTHONIOENCODING='utf-8'
 & $viewerPython -B -c "import sys,numpy,mujoco,glfw; assert sys.version_info[:2]==(3,12),'Use Python 3.12'; assert mujoco.__version__=='3.1.1','Use MuJoCo 3.1.1'; assert glfw.__version__=='2.10.0','Use GLFW 2.10.0'"
 if($LASTEXITCODE -ne 0){throw 'Install Python 3.12 and demo/requirements.txt. See README; set R4_VIEWER_PYTHON if needed.'}
 Push-Location -LiteralPath $PSScriptRoot
 try { & $viewerPython -B -u -m demo.gui --pause-at $PauseAt; $result=$LASTEXITCODE } finally { Pop-Location }
 exit $result
}catch{Write-Host $_.Exception.Message -ForegroundColor Red;exit 1}
