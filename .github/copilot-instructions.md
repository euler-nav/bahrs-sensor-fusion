# Repository Instructions

## Context

This repository contains the sensor fusion library used in EULER-NAV systems.

- `01_Library/api`: public headers required by integrators.
- `01_Library/src`: private headers and implementation files.
- `02_Projects/BahrsSensorFusionSTM32`: STM32CubeIDE project for embedded builds.
- `02_Projects/BahrsSensorFusionVS`: Visual Studio solution for desktop builds, unit tests, and simulation-facing work.
- `02_Projects/SensorFusionTestTool`: Matlab/Octave scripts for simulation, resimulation, and result evaluation.
- `05_Jenkins`: CI entry scripts used by `Jenkinsfile`.

Treat the current code as the source of truth when implementation and documentation diverge, unless the user explicitly says otherwise. If you discover a mismatch, preserve behavior first and then either update the docs or call out the discrepancy.

## Architecture Expectations

The public API is split into filter and monitor modules. The main modules currently exposed in `01_Library/api` are:

- BAHRS filter
- IMU monitor
- barometer monitor
- attitude monitor
- vertical channel monitor
- magnetic heading filter

The BAHRS API currently exposes two variants side by side: `NBahrsV2` and `NBahrsV3`. Treat both as active code paths unless the user explicitly scopes work to one variant.

BAHRS and monitor code commonly follows a triple-redundant pattern: three sensor inputs, three filter instances, and monitor outputs routed through virtual BAHRS sensor IDs. Preserve that structure unless the user explicitly asks for an architecture change.

Keep public API declarations in `01_Library/api` and implementation details in `01_Library/src`. Do not expose private implementation types unless the task explicitly requires an API change.

For BAHRS work, preserve the existing execution pattern unless the user requests a redesign:

1. `SetInput(...)`
2. `PrepareInputs()`
3. `Step(...)`
4. `CompleteEpoch()`
5. `GetOutput()`

Several APIs state that input preparation or buffering may need to run inside a caller-managed critical section. Do not weaken those assumptions silently.

Coordinate-frame and rotation conventions matter. The current architecture documentation explicitly defines NED-based aerospace Euler angles and 3-1-2 Euler angles in `00_Documentation/doc_pages/page_cross_cutting_concerns.md`. Preserve existing frame, sign, quaternion, and timestamp conventions. Timestamps are commonly in microseconds.

## Embedded C++ Constraints

Assume this code must remain suitable for embedded STM32 targets.

- Avoid dynamic allocation on runtime paths unless the user explicitly approves it.
- Avoid exceptions and RTTI.
- Prefer deterministic, conservative implementations over clever abstractions.
- Be cautious with Eigen-heavy changes in hot paths.
- Preserve hard real-time behavior and predictable execution cost.
- Keep heap use, hidden temporaries, and unnecessary copies under control.

When changing numerics or filter logic, prefer small localized edits and verify the effect with the narrowest available tests before broadening scope.

## Coding Rules

Follow `Coding_guidelines_for_C_and_C_plus_plus.md`.

Non-negotiable rules commonly relevant in this repo:

- Use spaces, never tabs.
- Use 2-space indentation.
- Put braces on separate lines, except existing allowed patterns such as initialization lists.
- Use camelCase names.
- Public functions and public methods start with a capital letter.
- Private and protected methods start with a lowercase letter.
- Class names start with `C`.
- Struct names start with `S`.
- Struct members remain public.
- Enum names start with `E`.
- Enum class members do not use a trailing underscore.
- Class member variables end with `_`.
- Respect the repository's typed variable-prefix convention. Common prefixes include `f` for float, `u` for unsigned integer, `b` for bool, `o` for object/struct, `e` for enum, `p` for pointer, `r` for reference, `k` for const, and `s` for static; use the full documented prefix order from `Coding_guidelines_for_C_and_C_plus_plus.md` when introducing new names.
- File names use camelCase.
- Prefer include guards in `UPPER_SNAKE_CASE` form, matching the existing repository style.
- Do not use C-style casts in C++.
- Do not rely on implicit integer-to-bool or bool-to-integer conversions.

Match the local style of the touched file. Avoid opportunistic refactors and formatting-only churn.

## Validation Workflow

For non-trivial changes, prefer this validation order when relevant:

1. Build the Visual Studio solution.
2. Run unit tests.
3. Run Matlab/Octave simulation or evaluation scripts for algorithmic changes.
4. Run the STM32 build when the change affects embedded integration, toolchain compatibility, or target-specific code paths.

Repository build entry points:

- `05_Jenkins/Build_VS.bat Debug|Release`
- `05_Jenkins/Unit_Tests.bat Debug|Release`
- `05_Jenkins/Build_STM32.bat Debug|Release`

`05_Jenkins/Unit_Tests.bat` only launches the already-built unit-test executable. When adding or modifying unit tests, build the Visual Studio solution or at least the unit-test project first; do not treat that script as a compile step.

CI currently runs STM32 Debug/Release, VS Debug/Release, and unit tests in both configurations. Keep changes compatible with that workflow.

When modifying library behavior, add or update focused GoogleTest coverage in `02_Projects/BahrsSensorFusionVS/BahrsSensorFusionLibraryUT` if a suitable test target exists. If the change affects estimator behavior, monitor logic, fault detection, or output metrics, also consider the simulation harness in `02_Projects/SensorFusionTestTool`.

When unit tests need access to internal state, prefer adding a `friend` test class in the private header and using small fixture accessors; avoid `#define private public` or similar hacks.

Use independent oracles; do not reimplement the algorithm under test inside the test itself. For DSP and filter code, Octave (`pkg load signal`) is the reference tool available in this repo. Pre-compute golden values externally and embed them as constants; document the script used so the values can be regenerated.

When a function under test has distinct behavioral branches (for example an initialization path and a steady-state path), cover each branch in a separate focused test rather than a single test with conditional logic. Combined tests with internal branching obscure which case actually failed and can silently leave one branch untested.

When a spec item is intentionally not asserted in a test — for example because it falls outside the stated contract or is behaviorally irrelevant — document the reasoning explicitly in the test comment. Silent gaps invite incorrect review findings and future regression of the reasoning itself.

`CButterworthLowPassFilter2UT.cpp` is the reference implementation of these unit-test practices in this repo.

## Documentation Guidance

The documentation under `00_Documentation/doc_pages` follows arc42, but many sections are currently placeholders. Do not invent architecture details just to fill gaps. Base explanations on verified code behavior, existing comments, CI scripts, and the cross-cutting concepts page.

If you make a change that clarifies or alters behavior, update the most relevant documentation page when the required intent is clear. Otherwise, leave a precise note for follow-up instead of writing speculative documentation.

For new specification-style comments, including unit-test design notes, match the local documentation style of the touched file. In newer files that already use `///` comments, do not reintroduce legacy `/** ... */` blocks.

`CButterworthLowPassFilter2.h` is the reference example of header-level class and function specification in this repo, covering argument checks, behavioral cases, and formula documentation.

## Review Guidance

When reviewing or proposing changes in this repo:

- look first for behavioral regressions in estimation, monitoring, timing, and validity handling
- check that sensor IDs, coordinate conventions, and units remain consistent
- check that public and private boundaries stay clean
- check that desktop-only helpers remain guarded where appropriate, for example `_MSC_VER` debug output helpers
- check that validation covers both algorithmic correctness and embedded constraints

If requirements are unclear, ask. Prefer a short targeted question over silently encoding a wrong navigation or sensor assumption.