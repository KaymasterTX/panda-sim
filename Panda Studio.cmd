@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
set "PY=python"
if exist ".venv\Scripts\python.exe" set "PY=.venv\Scripts\python.exe"
"%PY%" -B "play\panda_studio.py" %*
set "RC=%ERRORLEVEL%"
popd
if not "%RC%"=="0" (
  echo Check your Python installation and requirements.txt. See README.md.
  pause
)
exit /b %RC%
