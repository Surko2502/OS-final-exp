@echo off
title xv6 in WSL
wsl -d Ubuntu-24.04 --cd "%~dp0." -- make qemu CPUS=1
echo.
echo xv6 exited.
pause
