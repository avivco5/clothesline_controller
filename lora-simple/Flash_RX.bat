@echo off
setlocal
title Ra-08-Kit rx - 433.92 MHz
set "check="
if /i "%~1"=="--check" set "check=-Check"
powershell.exe -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0tools\flash.ps1" -Role rx %check%
set "result=%errorlevel%"
if not defined check pause
exit /b %result%
