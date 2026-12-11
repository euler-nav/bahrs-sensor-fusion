@echo off

REM @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

REM Runs a Matlab/Octave test script from SensorFusionTestTool and fails if the script throws an error.
REM Usage: Octave_Script_Test.bat <scriptName without extension>
REM Requires the Release build of the Visual Studio solution (the scripts call the test executables).


setlocal

set SCRIPT_NAME=%~1
set SCRIPT_FOLDER=%~dp0..\02_Projects\SensorFusionTestTool

if "%SCRIPT_NAME%"=="" (
  echo Usage: %~nx0 ^<scriptName^>
  exit /b 2
)

:: Note that octave-cli.exe shall be in system path
:: The scripts are expected to be started from their own folder; figures are kept invisible for headless CI agents
pushd "%SCRIPT_FOLDER%"
if errorlevel 1 exit /b 1

octave-cli.exe --no-gui --norc --eval "set(0, 'defaultfigurevisible', 'off'); try, %SCRIPT_NAME%; catch err, disp(err.message); for k = 1:numel(err.stack), printf('  at %%s (line %%d)\n', err.stack(k).name, err.stack(k).line); end, exit(1); end, exit(0);"
set OCTAVE_EXIT_CODE=%ERRORLEVEL%

popd

endlocal & exit /b %OCTAVE_EXIT_CODE%
