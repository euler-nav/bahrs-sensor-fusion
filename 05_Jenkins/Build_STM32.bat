@echo off

REM @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.


setlocal

set STM32_CUBE_HEADLESS_BAT_PATH="C:\ST\STM32CubeIDE_1.18.0\STM32CubeIDE\headless-build.bat"
set PROJECT_PATH_REL=02_Projects\BahrsSensorFusionSTM32
set BUILD_VARIANT=%1

if "%BUILD_VARIANT%"=="" (
  echo Usage: %~nx0 Debug^|Release
  endlocal & exit /b 1
)

set OUTPUT_PATH_REL=%PROJECT_PATH_REL%\%BUILD_VARIANT%

:: The headless build returns 0 when the configuration does not exist, so remove
:: stale archives first and require a freshly built one afterwards.
if exist "%OUTPUT_PATH_REL%\*.a" del /q /f "%OUTPUT_PATH_REL%\*.a"

if exist "%OUTPUT_PATH_REL%\*.a" (
  echo ERROR: Failed to remove stale static library from %OUTPUT_PATH_REL%
  endlocal & exit /b 1
)

call %STM32_CUBE_HEADLESS_BAT_PATH% -import "%PROJECT_PATH_REL%" -cleanBuild BahrsSensorFusionLibrarySTM32/%BUILD_VARIANT% -data "%CD%/tmp_workspace"
set BUILD_EXIT_CODE=%ERRORLEVEL%

if not "%BUILD_EXIT_CODE%"=="0" goto :done

if not exist "%OUTPUT_PATH_REL%\*.a" (
  echo ERROR: No static library was built in %OUTPUT_PATH_REL%
  set BUILD_EXIT_CODE=1
)

:done
endlocal & exit /b %BUILD_EXIT_CODE%