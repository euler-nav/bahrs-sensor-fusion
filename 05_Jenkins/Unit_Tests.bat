@echo off

REM @copyright Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.


setlocal

set UT_EXECUTABLE_BUILD_PLATFORM_FOLDER="02_Projects\BahrsSensorFusionVS\x64"
set UT_EXECUTABLE_NAME=BahrsSensorFusionLibraryUT.exe
set BUILD_VARIANT=%1

%UT_EXECUTABLE_BUILD_PLATFORM_FOLDER%\%BUILD_VARIANT%\%UT_EXECUTABLE_NAME%

endlocal & exit /b %ERRORLEVEL%