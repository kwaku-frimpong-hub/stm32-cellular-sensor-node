# STM32 Cellular Sensor Node

An embedded C project for a low-power agricultural IoT sensor that reports soil moisture over a cellular network.

## Architecture

Soil moisture sensor (ADC) → STM32 → UART/AT commands → LTE-M/NB-IoT modem → telemetry endpoint.

## Hardware and tools

- STM32 Cortex-M development board, LTE-M/NB-IoT modem and compatible SIM/antenna
- Capacitive soil-moisture sensor, multimeter or current-measurement tool
- C, STM32CubeIDE, UART serial terminal and Git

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
