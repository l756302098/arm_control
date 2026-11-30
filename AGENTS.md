# Repository Guidelines

## Project Structure & Module Organization

`src/aubo_math.cpp` contains the `aubo_math` command-line program; `src/aubo_math-bak.cpp` is a backup and is not built. `config/` contains example YAML inputs. `include/` is reserved for project headers and is currently empty. `aubo_sdk/` contains bundled vendor headers, shared libraries, CMake package files, and documentation. Keep project changes in `src/`, `include/`, or `config/`; avoid editing the bundled SDK unless updating that dependency deliberately.

## Build, Run, and Install

The project requires CMake 3.16 or newer, a C++17 compiler, Eigen3, and the bundled Aubo SDK libraries. Run commands from the repository root:

```bash
cmake -S . -B build
cmake --build build
./build/aubo_math --help
cmake --install build
```

The install command defaults to `build/install`; set `-DCMAKE_INSTALL_PREFIX=/path` during configuration to change it. If the loader cannot find `libaubo_sdk.so`, set `LD_LIBRARY_PATH="$PWD/aubo_sdk/lib:$LD_LIBRARY_PATH"` before running the executable. See `README.md` for pose argument examples.

## Coding Style & Naming Conventions

Use C++17 and follow the repository's `.clang-format` settings for new or modified project code. Format a file with `clang-format -i src/aubo_math.cpp`; do not apply formatting recursively to `aubo_sdk/`. Preserve the existing two-space indentation in nearby code. Use descriptive camelCase function and variable names, matching `examplePoseTrans` and `printVec`; use lowercase snake_case for new source filenames. Keep command-line option names aligned with the documented flags in `README.md`.

## Testing Guidelines

No test framework, test directory, or CTest target is configured. After changing code, build the executable and run `./build/aubo_math --help` plus a representative pose calculation from `README.md`. Check numerical output and reported error when changing transform logic. If adding automated tests, register them in `CMakeLists.txt` so they run with `ctest --test-dir build --output-on-failure`.

## Commits & Pull Requests

The checkout's `.git` link does not resolve, so repository commit history and its message convention are unavailable. Use short, imperative commit subjects such as `Fix TCP offset calculation`. In pull requests, describe the behavior changed, list build and manual test commands, and include sample input and output for numerical changes. Link a relevant issue when one exists.
