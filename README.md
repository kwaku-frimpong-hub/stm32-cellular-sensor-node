# STM32 Cellular Sensor Node

An embedded C project for a low-power agricultural IoT sensor that reports soil moisture over a cellular network.

## Architecture

Soil moisture sensor (ADC) → STM32 → UART/AT commands → LTE-M/NB-IoT modem → telemetry endpoint.

## Hardware and tools

- STM32 Cortex-M development board, LTE-M/NB-IoT modem and compatible SIM/antenna
- Capacitive soil-moisture sensor, multimeter or current-measurement tool
- C, STM32CubeIDE, UART serial terminal and Git

## Host-side starter

`starter.c` provides a portable, runnable example of bounded ADC-to-moisture conversion, simple network-registration response parsing, retry/backoff logic and JSON telemetry creation. The platform functions mock ADC, modem, telemetry and sleep behavior so development can begin before hardware is connected. The sample intentionally simulates one failed registration check followed by a successful check.

Compile and run from the repository root:

```sh
cc -std=c11 -Wall -Wextra -Werror -pedantic starter.c -o /tmp/sensor-starter
/tmp/sensor-starter
```

The program runs sanity assertions and prints simulated modem commands and telemetry. This is a host demonstration only, not a hardware-verified firmware implementation. The actual modem, network, sensor calibration and low-power behavior still need testing on the target board.

## Milestones

- [ ] Bring up STM32, read and calibrate the sensor over ADC.
- [ ] Build a UART AT-command parser with timeouts and modem status handling.
- [ ] Register on the cellular network and send timestamped sensor readings.
- [ ] Recover from modem/network failures using bounded retries and backoff.
- [ ] Implement periodic sleep/wake cycles and compare measured current consumption before and after optimization.
- [ ] Document wiring, test results and a demonstration video.

## Acceptance criteria

Reliable telemetry, successful recovery from a disconnected network, and measured sleep/active current.

## References

- [STM32 cellular software](https://www.st.com/en/embedded-software/x-cube-cellular.html)
