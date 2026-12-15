# Repository Guidelines

## Project Structure & Module Organization

This is an embedded C project for the Seekfree STC32G144K platform. Application code lives in `project/user` and `project/code`: `main.c` owns startup and the main loop, while modules such as `car_control.c`, `image.c`, `laser_mark.c`, and `photo_target.c` hold feature logic with matching headers. Vendor and board support code lives under `libraries/`, split into `zf_common`, `zf_driver`, `zf_device`, and `zf_components`. Keil/MDK project files are in `project/mdk`; generated build outputs are under `project/mdk/out_file` and should not be edited manually.

## Build, Test, and Development Commands

Open `project/mdk/seekfree.uvproj` in Keil uVision and build the `SEEKFREE` target. Build logs are written in `project/mdk/`, and firmware artifacts such as `SEEKFREE.hex` are generated in `project/mdk/out_file`.

Useful local commands:

```powershell
rg "CAR_HARDWARE_TEST|CAR_ASSISTANT_ENABLE" project libraries
```

Use `rg` for code search. The MDK cleanup batch in `project/mdk` removes temporary files; run it only when uVision is closed.

## Coding Style & Naming Conventions

Follow the existing C style: 4-space indentation, braces on their own line for functions and control blocks, and explicit fixed-width project types such as `uint8`, `uint16`, `int16`, and `uint32`. Use lowercase snake_case for functions and variables (`car_control_update`, `target_control_ms`) and uppercase macros for configuration and hardware constants (`CAR_SERVO_MID`, `WIFI_SPI_TARGET_IP`). Keep module APIs in matching `.h` files and make file-local helpers `static`.

## Testing Guidelines

There is no host-side unit test framework in this repository. Validate changes by building the MDK target and, for behavior changes, testing on the car or bench stand. Use guarded feature macros for risky hardware checks, for example `CAR_HARDWARE_TEST`, `LASER_MARK_TEST_ENABLE`, and `PHOTO_TARGET_CONTROL_ENABLE`. Keep bench-test settings disabled before sharing general-purpose code.

## Commit & Pull Request Guidelines

This checkout does not include Git history, so use concise imperative commit messages such as `Tune servo limits` or `Fix target reverse timing`. Pull requests should describe the hardware tested, the MDK build result, changed calibration values, and any runtime mode macros that were enabled during validation. Include screenshots or log snippets when changing camera, WiFi assistant, or target-detection behavior.

## Configuration & Safety Notes

Treat WiFi credentials, target IPs, servo limits, motor directions, and laser enable flags as hardware-specific configuration. Do not change them casually, and call out every calibration change in review. Never enable laser or motor test modes without confirming the car is physically safe to power.
