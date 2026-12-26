# STM32 Cellular Sensor Node

An embedded C agricultural IoT sensor that samples soil moisture, transmits it over LTE-M/NB-IoT using a Quectel BG95 modem, and sleeps between reports. Portable application logic is separated from STM32 hardware I/O; no host mocks are included in device firmware.

**Status:** portable firmware logic implemented and tested with host-side scripted modem tests. Both the application core and the STM32 HAL reference port were cross-compiled for Cortex-M4 using Arm GCC 12.2 and actual STM32L476/CMSIS HAL headers; the resulting ARM objects were also relocatably linked with the STM32L4 HAL and system sources. A full board-specific ELF link/flash, physical hardware, live SIM/network/broker and current consumption have not been verified here; follow the device test checklist below.

## Architecture

```text
Soil moisture sensor (ADC1 PA0)
            |
       NUCLEO-L476RG
  8-sample mean + calibration
            |
  USART1 TX/RX — interrupt RX ring
            |
     Quectel BG95 + SIM/antenna
            |
      LTE-M / NB-IoT
            |
  MQTT broker (QoS 1) -> subscriber/storage/dashboard
```

One reporting cycle: sample ADC eight times → calibrate percentage → initialize radio and SIM → wait for LTE registration → establish PDP context → open MQTT session → publish JSON → wait for matching QoS 1 acknowledgement → close MQTT/PDP → minimum modem functionality → RTC-timed STOP2 sleep → wake and repeat.

The modem driver uses bounded command and URC parsing, explicit response deadlines, fixed-size buffers, and unique MQTT packet IDs. On error the application cleans up the session, retries once after ten seconds, then doubles the sleep interval on cycle failure. No infinite busy-retry loop. The same sequence number is reused on retry; QoS 1 can deliver duplicates, so subscribers should deduplicate when appropriate.

### Files

| File | Purpose |
| --- | --- |
| `sensor_node.h` | Portable configuration, I/O interface and application API |
| `starter.c` | ADC scaling, AT parser, network/PDP/MQTT state, telemetry, retries |
| `stm32_port.h`, `stm32_port.c` | Actual HAL ADC, interrupt UART, RTC/STOP2 implementation |
| `test_sensor.c` | Scripted, deterministic host modem and failure tests |
| `Makefile` | Strict host build and test commands |

The portable code is intentionally named `starter.c` to replace the earlier prototype. It is the real application core and links directly into both the host tests and device firmware.

## Reference hardware and wiring

- ST NUCLEO-L476RG (STM32L476RG Cortex-M4).
- BG95 development/evaluation board exposing main UART, with suitable power regulator, SIM and LTE antenna. The module must support your carrier's LTE-M/NB-IoT bands and MQTT AT commands. USB serial access alone is useful for bring-up but not a direct STM32 UART connection.
- Capacitive soil-moisture sensor rated for 3.3 V operation and analog output constrained to 0–VDDA.
- Stable dedicated modem power supply with adequate burst-current rating, digital multimeter or current/power analyzer, USB cable for ST-LINK and debug log.

| Nucleo signal | Other device | Notes |
| --- | --- | --- |
| PA0 / Arduino A0 (ADC1 IN5) | Sensor analog output | Confirm voltage does not exceed VDDA |
| 3V3 | Compatible sensor VCC | Check your sensor's ratings |
| GND | Sensor GND, modem board GND | Shared ground |
| PA9 / D8, USART1 TX | Modem UART RX | Cross TX to RX, level shift if needed |
| PA10 / D2, USART1 RX | Modem UART TX | Cross RX to TX, level shift if needed |
| PA2/PA3 (USART2) | ST-LINK virtual COM port | Debug only; no external modem connection |

**Important:** verify the modem board's actual UART voltage before connecting. A bare BG95 main UART uses 1.8 V signaling; a 3.3 V Nucleo must use appropriate level translation unless the carrier board already includes it. Do not feed a bare modem from the Nucleo 3.3 V pin, and do not assume every BG95 evaluation board accepts the same supply voltage. Follow the specific carrier board's power, antenna and PWRKEY instructions. Apply antenna and SIM before modem power-up. Ensure the modem enters command mode (power-on manually via the carrier board as required).

## Configure and build the actual STM32 firmware

1. Install STM32CubeIDE with STM32CubeL4 firmware package. Create a new STM32 Project using Board Selector → NUCLEO-L476RG and generate HAL initialization code. Retain the generated startup assembly, linker script, HAL drivers and interrupts.
2. Keep ST-LINK/SWD available (SYS Debug Serial Wire). In CubeMX configure:
   - **ADC1:** PA0 ADC1_IN5, single-ended; 12-bit, right alignment, one rank, software trigger, single conversion, continuous mode disabled, no DMA, long sampling time (e.g. 247.5 cycles for a high-impedance sensor).
   - **USART1:** asynchronous, PA9/PA10, 115200 baud (match modem), 8 data bits, no parity, 1 stop bit, no hardware flow control. Enable USART1 global interrupt. The port owns its RX-complete and error callbacks.
   - **USART2:** asynchronous at 115200 8N1 using PA2/PA3, connected to ST-LINK virtual COM. No flow control. Optional debug UART argument may be NULL.
   - **RTC:** activate clock and calendar, use populated LSE 32.768 kHz (if present) or LSI (approximate seconds). Configure prescalers for 1 Hz (e.g. 127 and 255 for LSE), enable WakeUp event and RTC wake-up interrupt in NVIC. The application sets the timer interval at runtime and owns its wake callback. If using LSI, choose synchronous divider appropriate to measured clock frequency.
   - **Clock:** choose your normal clock profile (e.g. MSI/PLL at 80 MHz). Keep generated `SystemClock_Config()` callable after STOP2; leave SysTick as HAL timebase. Disable other unneeded wake interrupt sources while validating sleep.
3. Generate code. Copy `starter.c` and `stm32_port.c` into generated `Core/Src/`, and `sensor_node.h`, `stm32_port.h` into `Core/Inc/`. Do **not** copy `test_sensor.c` into the device build. Confirm the generated IRQ handlers call `HAL_UART_IRQHandler(&huart1)` and `HAL_RTCEx_WakeUpTimerIRQHandler(&hrtc)` respectively.
4. Configure the modem APN and broker by editing macros at the top of `stm32_port.c` or setting equivalent preprocessor definitions. Required: `SENSOR_APN`, `SENSOR_MQTT_HOST`, `SENSOR_MQTT_PORT`, a unique `SENSOR_CLIENT_ID`, and `SENSOR_TOPIC`. The shipped APN and hostname are placeholders and halt firmware rather than attempting an external connection. Update dry/wet ADC calibration values and report interval in `sensor_stm32_run()`.
5. In generated `main.c` add the header in the user include region:

   ```c
   /* USER CODE BEGIN Includes */
   #include "stm32_port.h"
   /* USER CODE END Includes */
   ```

   After generated peripheral initialization, invoke the application once in the user code block:

   ```c
   /* USER CODE BEGIN 2 */
   sensor_stm32_run(&huart1, &hadc1, &hrtc, &huart2, SystemClock_Config);
   /* USER CODE END 2 */
   ```

   The function runs the sampling loop and STOP2 wake cycle. It returns only on initialization/configuration failure. If existing code overrides the HAL UART/RTC callbacks, merge the relevant handlers rather than defining them twice. Ensure HAL RTC, ADC, UART and PWR support are enabled in the generated project.
6. Build in STM32CubeIDE (Project → Build Project); resolve any CubeL4-version or board-revision differences in generated configuration, select the ST-LINK debug/run configuration, and flash the board. Open the ST-LINK COM port at 115200 8N1 for result logs.

### Broker configuration

The implementation uses BG95 TCP context 1, MQTT client 0, fixed-length `QMTPUB` (QoS 1) and either plain lab MQTT or a pre-provisioned modem SSL context.

- Use a broker you control reachable from the SIM's APN/network. For a first lab test, use a private cellular/APN network and unauthenticated MQTT restricted to your test environment. Default `SENSOR_TLS_CONTEXT=-1` is cleartext, not safe for sensitive data or a public production broker. Never expose an unauthenticated broker to the Internet.
- For a real deployment, provision and verify the modem's SSL context (server certificate validation using trusted CA, hostname verification/SNI where supported, correct modem time, and client authentication if required), set `SENSOR_TLS_CONTEXT` to that context index and use the broker's TLS port. Configuration/credential provisioning is intentionally outside this repository; do not commit keys or SIM credentials. This reference supports an unauthenticated or certificate-provisioned broker; username/password MQTT and APN authentication need extension for networks that require them.
- Use only a compatible BG95 firmware revision that supports the AT command forms in the references. For example, confirm `AT+QMTPUB=?` supports a fixed-length payload before testing.

On the broker network, subscribe with Mosquitto clients. Adjust host and topic to your own configuration:

```sh
mosquitto_sub -h YOUR_PRIVATE_BROKER -p 1883 -t 'lab/soil/stm32-soil-001' -q 1 -v
```

A sample payload (illustrative, not measured hardware output):

```json
{"seq":1,"adc_raw":1830,"moisture_pct":65}
```

Use the receiving service to assign a UTC receipt timestamp. The STM32 sequence counter starts again after reset; it is not a permanent event identifier. This implementation deliberately avoids pretending its RTC is synchronized to UTC.

## Portable build and tests

Run without MCU, modem or network:

```sh
make test
make sanitize      # GCC/Clang ASan and UBSan, if installed
make clean
```

Equivalent:
```sh
cc -std=c11 -Wall -Wextra -Werror -pedantic -O2 starter.c test_sensor.c -o /tmp/sensor-tests
/tmp/sensor-tests
```

Tests cover calibration endpoints, reversed calibration, clamping, configuration injection rejection, failed then successful registration, roaming, stale PDP cleanup, asynchronous URC ordering, overlong line rejection, MQTT failure, incorrect message ID, publish prompt timeout, locked SIM, ADC error, bounded retry/backoff and tick-counter wraparound. Strict compilation and all host assertions passed; ASan/UBSan tests passed with leak checking disabled because the test sandbox does not support LeakSanitizer. These are scripted tests, not evidence that a physical modem has accepted the commands.

## Target compilation verification

Both application source files compile cleanly as Cortex-M4 Thumb ARM EABI5 object files with Arm GCC 12.2 (Zephyr SDK 0.17.2), the STM32L476 device definition and ST HAL/CMSIS headers fetched by the Zephyr STM32 module. To reproduce the compile-only check, set these paths to your STM32 CubeL4/Zephyr HAL tree and CMSIS installation:

```sh
# Adjust paths for your installation.
HAL_DIR=/path/to/stm32cube/stm32l4xx
CMSIS_DIR=/path/to/CMSIS/Core/Include
ARM_CC=arm-none-eabi-gcc

for src in starter.c stm32_port.c; do
  "$ARM_CC" -std=c11 -Wall -Wextra -Werror -mcpu=cortex-m4 \
    -mthumb -mfloat-abi=soft -ffunction-sections -fdata-sections \
    -DSTM32L476xx -DUSE_HAL_DRIVER \
    -I"$HAL_DIR/drivers/include" -I"$HAL_DIR/soc" -I"$CMSIS_DIR" \
    -c "$src" -o "/tmp/${src%.c}.o"
done
```

With a native CubeL4 distribution, adapt its HAL/device header directory names and include the generated project directory containing `stm32l4xx_hal_conf.h`. The two objects also linked together with the actual STM32L4 ADC, UART, RTC, PWR, RCC, GPIO, Cortex, DMA, Flash, HAL core and system objects. Only normal C runtime/compiler/syscall symbols remained outside that relocatable link; those are resolved by the generated board project's startup/linker/runtime files. This is target source/API/linkage verification, not a fully linked board image or physical device test.

## Device test checklist

- [ ] With modem disconnected, verify ADC raw counts in dry and wet conditions; update calibration values.
- [ ] Verify STM32 PA9/PA10 UART loopback or modem AT/OK using compatible level shifting; check the terminal baud rate.
- [ ] Verify SIM/APN and antenna; registration status 1 (home) or 5 (roaming). Configure LTE-M/NB-IoT RAT/bands in the modem per carrier if needed; the application does not force a RAT or change operator settings.
- [ ] Observe PDP context activation and an assigned address. Then confirm MQTT open/connect and QoS 1 publish to the chosen broker with the subscriber above.
- [ ] Disconnect network or block broker temporarily, confirm bounded retries and successful reporting once restored; verify duplicate-handling at the subscriber.
- [ ] Confirm STM32 reaches STOP2 and wakes using the RTC. Measure active and sleep currents (including modem and sensor supply). Record wake interval, time to registration and energy per report; compare against an always-on baseline.
- [ ] Record wiring photos, modem firmware version, hardware test logs and demonstration video; keep private identifiers out of public commits.

### Troubleshooting

| Symptom | Check |
| --- | --- |
| No AT response | Modem power/PWRKEY, common ground, TX/RX crossover, 1.8/3.3 V translation, UART baud and command mode, USART1 interrupt |
| CPIN/SIM error | SIM installed, supported, PIN unlocked through approved SIM setup; no PIN stored by firmware |
| Registration timeout | Active data plan, regional band/RAT, carrier coverage, antenna, SIM restrictions and signal |
| PDP failure | APN, packet context credentials and carrier network support |
| MQTT open/connect failure | DNS/routing, port, firewall, broker access rules, modem MQTT support, TLS provisioning and time |
| Publish no ACK | Broker still connected, fixed-length publish support, payload/prompt behavior, correct packet ID |
| Stops waking or wrong interval | RTC clock and prescalers, RTC IRQ, wake-up event and handler; check that generated SystemClock_Config restores PLL; debugger/buttons/other IRQs can wake STOP2 early |
| High standby current | Separate MCU/modem/sensor measurements; ST-LINK, board LEDs and regulator current affect Nucleo measurement. CFUN=0 is not deep modem PSM. |

## Known limitations

- The BG95 firmware version, SIM/operator support, exact carrier wiring and physical measurements remain to be tested. The CubeIDE HAL application skeleton must be generated locally; ARM object compilation and the relocatable HAL linkage passed, but no complete target ELF build or flash is claimed by this repository.
- This is a telemetry application, not an always-connected gateway. It closes the data connection each cycle, has at-least-once delivery semantics, and does not persist unsent readings through power loss. Production resilience could add flash queuing, watchdog, modem reset control, hardware flow control, MQTT authentication, and a persistent event identifier.
- The sleep logic uses STM32 STOP2 with RTC wake and places the modem in minimum functionality between reports; optimizing modem PSM/eDRX or physically gating modem power is a separate hardware-specific measurement task. RTC accuracy depends on its clock.

## Vendor documentation

- [STM32L476RG microcontroller](https://www.st.com/en/microcontrollers-microprocessors/stm32l476rg.html)
- [ST Nucleo-64 user manual UM1724 (pinout)](https://www.st.com/resource/en/user_manual/dm00105823-stm32-nucleo64-boards-mb1136-stmicroelectronics.pdf)
- [ST UART configuration and HAL examples](https://wiki.st.com/stm32mcu/wiki/Getting_started_with_UART)
- [ST ADC configuration](https://wiki.st.com/stm32mcu/wiki/Getting_started_with_ADC)
- [ST application note on STM32L4 low-power modes (AN4746)](https://www.st.com/resource/en/application_note/dm00216518-optimizing-power-and-performance-with-stm32l4-series-microcontrollers-stmicroelectronics.pdf)
- [Quectel BG95 series product and documentation](https://www.quectel.com/product/lpwa-bg95-cat-m1-cat-nb2-egprs-series/)
- [Quectel BG95/BG77/BG600L AT commands manual](https://quectel.com/content/uploads/2021/03/Quectel_BG95BG77BG600L_Series_AT_Commands_Manual_V2.0-2.pdf)
- [Quectel TCP/IP application note](https://quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_TCPIP_Application_Note_V1.1-1-4.pdf)
- [Quectel MQTT application note](https://www.quectel.com/content/uploads/2024/02/Quectel_BG95BG77BG600L_Series_MQTT_Application_Note_V1.1-2.pdf)
