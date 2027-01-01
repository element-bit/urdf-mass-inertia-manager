@echo off
cd /d "%~dp0"
set "PY=.venv-gui\Scripts\python.exe"
if not exist "%PY%" (
  py -3.12 -m venv .venv-gui 2>nul || python -m venv .venv-gui
)
"%PY%" -c "import streamlit, urdf_mim" 2>nul || "%PY%" -m pip install -e . || goto :fail
"%PY%" -m urdf_mim.ui.launch
goto :eof
:fail
echo Setup failed. Install Python 3.12, delete the .venv-gui folder and try again.
pause
