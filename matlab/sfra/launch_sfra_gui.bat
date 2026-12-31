@echo off
rem Launch F28335 SFRA MATLAB GUI directly from CLI without opening MATLAB Desktop; auto-exits on window close.
cd /d "%~dp0"
where matlab >nul 2>nul
if errorlevel 1 (
    echo [ERROR] "matlab" was not found in PATH.
    echo Please add your MATLAB bin directory to Windows PATH, e.g. D:\apps\matlab\bin
    pause
    exit /b 1
)
start "" matlab -nosplash -nodesktop -minimize -r "sfra_gui(true)"
