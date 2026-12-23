@echo off
setlocal
cd /d "%~dp0"
echo Dirt RS - 1920 x 1080 - 1800 frames
start "" /wait "%~dp0dirt_rs.exe" --bench
if errorlevel 1 (
  if exist dirt_rs-error.txt type dirt_rs-error.txt
  pause
  exit /b 1
)
type benchmark.txt
pause
