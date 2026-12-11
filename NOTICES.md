# Third-Party Notices

This repository includes third-party software. Each component stays under its
own license, so keep the license and copyright notices when redistributing it.
The license of this repository itself is in `LICENSE.txt`.

## Bundled components

- **Eigen 3.4.0**: MPL-2.0 (a few files carry BSD or other permissive notices).
  Copyright (C) the Eigen authors. See `99_3rd_party/eigen-3.4.0/COPYING.*`.
  Define `EIGEN_MPL2_ONLY` to make the build fail if any non-MPL2 (LGPL) code
  is included.
- **GoogleTest 1.12.1** (including GoogleMock): BSD-3-Clause.
  Copyright 2008, Google Inc. See `99_3rd_party/googletest-release-1.12.1/LICENSE`.
  Precompiled static libraries (`gtest*.lib`, `gmock*.lib`) are stored under
  `99_3rd_party/googletest-release-1.12.1/googletest/bin/`.
- **fast-cpp-csv-parser**: BSD-3-Clause. Copyright (c) 2015, ben-strasser.
  See `99_3rd_party/fast-cpp-csv-parser/LICENSE`. Upstream:
  <https://github.com/ben-strasser/fast-cpp-csv-parser>.
- **m_IGRF 2.0** (Matlab IGRF implementation and coefficient files):
  BSD-3-Clause. Copyright (c) 2016, Drew Compston.
  See `99_3rd_party/m_IGRF-2.0/license.txt`. The coefficient files
  (`datfiles/*.dat`) are derived from the International Geomagnetic Reference
  Field (IGRF) model published by IAGA.
- **Open Aided Navigation**: MIT. Copyright 2020 Fedor Baklanov.
  See `99_3rd_party/open-aided-navigation/LICENSE.txt`. Included as a Git
  submodule (<https://github.com/fedorbaklanov/open-aided-navigation.git>).

## Documentation tools

The following tools are used only to generate the documentation. They are not
linked into the library.

- **Doxygen 1.9.6** (`99_3rd_party/doxygen/`): GPL-2.0-or-later.
  Copyright (C) Dimitri van Heesch. The license text and the corresponding
  source code (`doxygen-1.9.6-source.zip`) are in the same folder, see
  `99_3rd_party/doxygen/README.md`. The folder also contains `libclang.dll`
  (LLVM 13.0.0, Apache-2.0 with LLVM exceptions, license text included).
- **MathJax 3**: Apache-2.0. Not bundled. Doxygen's generated HTML loads it
  from a CDN at view time (`MATHJAX_RELPATH` is empty in
  `00_Documentation/Doxyfile`).
- **PlantUML**: referenced by `PLANTUML_JAR_PATH` in
  `00_Documentation/Doxyfile` (`99_3rd_party/plantuml`) but not part of this
  repository. Obtain it separately if needed (GPL-3.0-or-later and other
  licenses available, see <https://plantuml.com/>).
