@echo off
setlocal
cd /d "%~dp0"
if exist .tools\cargo\bin\cargo.exe (
  set "CARGO_HOME=%CD%\.tools\cargo"
  set "RUSTUP_HOME=%CD%\.tools\rustup"
  set "PATH=%CD%\.tools\cargo\bin;%PATH%"
)
cargo.exe %*
exit /b %errorlevel%
