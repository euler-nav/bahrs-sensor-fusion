# EULER-NAV BAHRS sensor fusion library

Sensor fusion library of the [EULER-NAV BAHRS](https://euler-nav.com/bahrs), a baro-inertial attitude and heading reference system. It is part of the BAHRS firmware, which lives in the [BAHRS repository](https://github.com/euler-nav/bahrs-oss). This repository holds the library source code, its unit tests and the simulation tools.

The library provides:

- BAHRS filter (attitude, height, vertical speed) in two variants, `NBahrsV2` and `NBahrsV3`
- magnetic heading filter
- IMU, barometer, attitude, magnetic heading and vertical channel monitors

The BAHRS has three redundant sensors of each kind, so the filters and monitors run as three instances. The public API is in [01_Library/api](01_Library/api); see its headers for the call sequence and conventions. The code targets embedded use: no dynamic allocation on runtime paths, no exceptions or RTTI. [Eigen](99_3rd_party/eigen-3.4.0) is used for linear algebra.

## Get the repository

```bat
git clone --recurse-submodules https://github.com/euler-nav/bahrs-sensor-fusion.git
```

If you cloned without `--recurse-submodules`, run `git submodule update --init --recursive`. Binary `.mat` files are stored with Git LFS.

## Build and test (Windows)

Requirements: Visual Studio Community 2022 (Desktop development with C++), with `MSBuild.exe` on `PATH` for the scripts.

From the repository root:

```bat
05_Jenkins\Build_VS.bat Debug
05_Jenkins\Unit_Tests.bat Debug
```

`Debug` and `Release` are available. `Unit_Tests.bat` only runs the test executable, so build first. Alternatively, open [BahrsSensorFusionVS.sln](02_Projects/BahrsSensorFusionVS/BahrsSensorFusionVS.sln) in Visual Studio.

In Windows builds the monitors write debug CSV files (`*_monitor_debug_output*.csv`) to the current working directory. This output is compiled out of the embedded build.

The embedded build is a STM32CubeIDE 1.18.0 project, [BahrsSensorFusionSTM32](02_Projects/BahrsSensorFusionSTM32). From the command line: `05_Jenkins\Build_STM32.bat Debug` (adjust the CubeIDE path inside the script if needed).

## Simulate and evaluate

The Octave/MATLAB scripts in [SensorFusionTestTool](02_Projects/SensorFusionTestTool) generate simulated sensor data, run the test executables built from the Visual Studio solution, and plot the results. The scripts expect the **Release** build (`02_Projects\BahrsSensorFusionVS\x64\Release`). Good starting points:

- `script_testBahrsFilter.m` - BAHRS filter
- `script_bahrsSystemSimulation.m` - full system simulation
- `script_testImuMonitor.m`, `script_testBarometerMonitor.m` - monitors

The scripts compile the `WriteInputFile` MEX function from `WriteInputFile.c` on first use to speed up writing the simulated sensor data. If compilation fails, they fall back to a slower MATLAB/Octave implementation.

## Documentation

Architecture documentation (arc42) is in [00_Documentation](00_Documentation/README.md), which also explains how to generate it locally. Coordinate frames, rotation conventions and units are described in the [cross-cutting concepts](00_Documentation/doc_pages/page_cross_cutting_concerns.md) page.

## Repository guide

- [01_Library](01_Library) - public headers (`api`) and implementation (`src`)
- [02_Projects](02_Projects) - Visual Studio solution, STM32CubeIDE project, simulation scripts
- [05_Jenkins](05_Jenkins) - build and test scripts
- [99_3rd_party](99_3rd_party) - third-party dependencies

## Support

Need help? Reach out to *info@euler-nav.com*.

## License

The library is distributed under the [Apache License 2.0](LICENSE.txt). Third-party components have their own licenses; see [NOTICES.md](NOTICES.md).
