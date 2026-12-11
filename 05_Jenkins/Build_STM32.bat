@echo off

REM @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.


setlocal

set STM32_CUBE_HEADLESS_BAT_PATH="C:\ST\STM32CubeIDE_1.18.0\STM32CubeIDE\headless-build.bat"
set PROJECT_PATH_REL="02_Projects\BahrsSensorFusionSTM32"
set BUILD_VARIANT=%1

%STM32_CUBE_HEADLESS_BAT_PATH% -import %PROJECT_PATH_REL% -cleanBuild BahrsSensorFusionLibrarySTM32/%BUILD_VARIANT% -data "%CD%/tmp_workspace"

endlocal