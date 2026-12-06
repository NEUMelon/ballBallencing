@echo off
setlocal
cd /d "%~dp0"
if not defined PYTHON_EXE set "PYTHON_EXE=python"
set "PY=%PYTHON_EXE%"
call build.cmd || exit /b 1
"%PY%" -X utf8 verify.py || exit /b 1
"%PY%" -X utf8 host_test.py || exit /b 1
"%PY%" -X utf8 bench.py --task all || exit /b 1
