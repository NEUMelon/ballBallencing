@echo off
setlocal
pushd "%~dp0host" || exit /b 1
set "PY=%USERPROFILE%\.conda\envs\hello\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B -X utf8 -u run.py --web %*
set "RC=%ERRORLEVEL%"
popd
if not "%RC%"=="0" if /I not "%~1"=="--check" pause
exit /b %RC%
