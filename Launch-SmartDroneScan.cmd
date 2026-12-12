@echo off
setlocal DisableDelayedExpansion

if exist "%~dp0.venv\Scripts\python.exe" (
    "%~dp0.venv\Scripts\python.exe" -B "%~dp0serve_workbench.py" --launch %*
    goto finish
)

where.exe py.exe >nul 2>nul
if errorlevel 1 goto find_python
py -0p 2>nul | findstr.exe /r /c:"3\.1[1-9]" /c:"3\.[2-9][0-9]" >nul
if errorlevel 1 goto find_python
py -3 -B "%~dp0serve_workbench.py" --launch %*
goto finish

:find_python
set "SMARTDRONESCAN_PYTHON="
for /f "delims=" %%P in ('where.exe python.exe 2^>nul') do if /i not "%%P"=="%LOCALAPPDATA%\Microsoft\WindowsApps\python.exe" if not defined SMARTDRONESCAN_PYTHON set "SMARTDRONESCAN_PYTHON=%%P"
if not defined SMARTDRONESCAN_PYTHON goto missing_python
"%SMARTDRONESCAN_PYTHON%" -c "import sys; sys.exit(sys.version_info < (3, 11))"
if errorlevel 1 goto missing_python
"%SMARTDRONESCAN_PYTHON%" -B "%~dp0serve_workbench.py" --launch %*

:finish
set "SMARTDRONESCAN_LAUNCH_STATUS=%errorlevel%"
if not "%SMARTDRONESCAN_LAUNCH_STATUS%"=="0" pause
exit /b %SMARTDRONESCAN_LAUNCH_STATUS%

:missing_python
echo SmartDroneScan requires an installed Python 3.11 or later.
pause
exit /b 1
