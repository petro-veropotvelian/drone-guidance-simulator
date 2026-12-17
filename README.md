# Drone Guidance & Autopilot Simulator (C++20)

A C++20 drone mission simulator and autopilot that evolved step by step —
from a single-file prototype to a modular, multithreaded, hardware-driving,
MAVLink-streaming system — culminating in an independent research project
comparing two target-pursuit/guidance algorithms across 150 automated test
runs.

Built while completing an applied "C++ for Military Tech" course; shared
publicly with the course's permission. Course-provided grading checkers and
infrastructure are intentionally excluded — everything here is original
implementation work.

## The story, stage by stage

| Stage | What it added |
| --- | --- |
| [`homework_07`](homework_07) | First pass at a layered architecture: `IBallisticSolver`, `ITargetProvider`, `IConfigLoader` interfaces, Factory/Strategy patterns |
| [`homework_08`](homework_08) | Project structure and STL-container-based data flow hardened; `drone_core` split out as a static library |
| [`homework_09`](homework_09) | Refactor pass: removed a DIP violation from `ITargetProvider`, separated ballistic computation from route geometry via a `BallisticResult` DTO |
| [`homework_10`](homework_10) | Ported to a genuine three-thread model (target provider / physics / mission), proportional turn control, quadratic target-position prediction |
| [`homework_11`](homework_11) | Left the simulator behind: autopilot drives **real hardware** over UART + GPIO (libgpiod), framed binary protocol with CRC-16/CCITT-FALSE, talking to an external checker process on a Raspberry Pi |
| [`homework_15`](homework_15) | Automated posting of simulator results to the course server over HTTP (`cpp-httplib`), with bounded retry logic and an end-of-run report |
| [`homework_17`](homework_17) | Added MAVLink 2 telemetry over UDP (heartbeat, position/attitude, command-ack-with-retry) alongside the UART link, visualized live in QGroundControl |
| [`Course_Project`](Course_Project) | **Independent research project** — baseline vs. an enhanced guidance algorithm (least-squares trajectory prediction + validation-gated pursuit), evaluated on 150 automated runs. See its own [README](Course_Project/README.md) for the full write-up (in Ukrainian) |

Each stage builds on the previous one's `drone_core` library; interfaces and
responsibilities were repeatedly refactored as the design pressure from later
homeworks (multithreading, real I/O, telemetry) exposed weaknesses in the
earlier ones.

## Course project — the flagship

The course project asks: does explicitly validating a predicted target
trajectory before committing to an attack run actually improve accuracy over
a simpler "always pursue the nearest target" baseline? Two algorithms were
implemented on a shared simulation core and run across 15 target scenarios ×
5 initial-condition sets (150 runs total), comparing hit rate, miss distance,
and mission duration. Full methodology, results, and discussion are in
[`Course_Project/README.md`](Course_Project/README.md).

## Build & run

Requires CMake ≥ 3.20, Ninja, and a C++20 compiler (developed against
gcc-13).

```bash
cmake --preset debug
cmake --build --preset debug
ctest --preset debug --output-on-failure
```

`homework_11` and `homework_17` additionally link against `libgpiod`
(`sudo apt install libgpiod-dev`) and drive real GPIO/UART lines — without
that library, or off real hardware, those two targets are skipped with a
CMake warning, but everything else still builds and tests normally.

A cross-compile preset for Raspberry Pi / other aarch64 SBCs is available:

```bash
cmake --preset aarch64-debug
cmake --build --preset aarch64-debug
```

A devcontainer (`.devcontainer/`) and a matching GitHub Actions workflow
(`.github/workflows/build.yml`) reproduce this exact toolchain locally and in
CI.

## License

MIT - see [LICENSE](LICENSE).

## Note on commit history

This repository was migrated from a private repository. The commit dates
approximate the period of the actual work on the project (June-September 2026,
as part of the "C++ for Military Tech" course) and are not exact timestamps
