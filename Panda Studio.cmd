@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
set "PY=python"
if exist ".venv\Scripts\python.exe" set "PY=.venv\Scripts\python.exe"
if not exist "runtime\python.exe" goto run
set "PY=runtime\python.exe"
"%PY%" -B -X utf8 -c "import ctypes; ctypes.WinDLL('msvcp140.dll'); ctypes.WinDLL('msvcp140_atomic_wait.dll')" 2>nul
if errorlevel 1 goto missing
set "MUJOCO_GL=glfw"
set "PYGLFW_LIBRARY="
:run
"%PY%" -B -X utf8 "play\panda_studio.py" %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" echo See README.md and make sure the ZIP was fully extracted.
goto finish
:missing
set "RC=1"
echo Check Microsoft Visual C++ x64 Runtime ^(MSVCP140^) and unzip all files.
echo https://learn.microsoft.com/cpp/windows/latest-supported-vc-redist
:finish
popd
if not "%RC%"=="0" if /I not "%~1"=="--test" pause
exit /b %RC%
