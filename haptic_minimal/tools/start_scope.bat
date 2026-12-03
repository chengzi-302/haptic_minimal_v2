@echo off
setlocal
set "scope_python=python"
for %%I in ("%~dp0.venv\Scripts\python.exe" "%~dp0..\.venv\Scripts\python.exe" "%~dp0..\..\.venv\Scripts\python.exe" "%~dp0..\..\..\.venv\Scripts\python.exe") do (
    if exist "%%~fI" (
        set "scope_python=%%~fI"
        goto run_scope
    )
)

:run_scope
"%scope_python%" "%~dp0torque_angle_scope.py"
set "scope_result=%errorlevel%"
if "%scope_result%"=="0" exit /b 0
echo.
echo The scope exited with error %scope_result%. Check the message above.
echo If Python packages are missing, run:
echo   "%scope_python%" -m pip install -r "%~dp0requirements.txt"
pause
exit /b %scope_result%
