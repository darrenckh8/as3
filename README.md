# ESP32-S3 FPGA PWM Motor Controller

This project uses an ESP32-S3 as a WiFi web dashboard and UART bridge for an FPGA motor-control design.

The ESP32-S3 serves a local web UI, sends PWM settings to the FPGA over UART, and receives motor speed plus enable status back from the FPGA. The FPGA generates the actual PWM output, measures tachometer pulses, and gates the PWM output with a hardware `enable_in` signal.

## Project Layout

```text
.
|-- app.ino              # ESP32-S3 Arduino sketch and web dashboard
`-- pwmtest/
    |-- pwmtest.v        # FPGA top module
    |-- uart.v           # UART RX/TX modules
    |-- tb.v             # Simple simulation testbench
    |-- pwmtest.qpf      # Quartus project file
    `-- pwmtest.qsf      # Quartus assignments and pin constraints
```

## Hardware Wiring

ESP32-S3 to FPGA UART:

```text
ESP32 GPIO 17 TX -> FPGA rx
ESP32 GPIO 18 RX <- FPGA tx
ESP32 GND        -> FPGA GND
```

FPGA-side motor/control signals:

```text
FPGA pwm_out   -> motor driver PWM input
FPGA tach_in   <- motor tach / hall / encoder pulse signal
FPGA enable_in <- external enable-high signal
```

Current Quartus pin assignments in `pwmtest/pwmtest.qsf`:

```text
clk       -> PIN_R8
pwm_out   -> PIN_R12
tx        -> PIN_R11
rx        -> PIN_T10
tach_in   -> PIN_T11
enable_in -> PIN_J14
```

Check that these match your board wiring before programming the FPGA.

## ESP32-S3 Web Dashboard

The ESP32 sketch is in `app.ino`.

Set your router WiFi credentials near the top of the file:

```cpp
const char *WIFI_SSID = "YOUR_WIFI_SSID";
const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
```

If credentials are missing or the router connection fails, the ESP32 starts its own fallback access point:

```text
SSID: ESP32S3-Motor
PASS: 12345678
URL:  http://192.168.4.1
```

When connected to your router, open the IP address printed in Serial Monitor.

The dashboard lets you send:

```text
PWM frequency
PWM duty
```

It displays:

```text
Motor RPM
FPGA enable input status
Last UART TX/RX line
Network mode and dashboard IP
```

## UART Protocol

ESP32-S3 sends newline-terminated commands to the FPGA:

```text
PWM <frequency_hz> <duty_percent_x10>
```

Example:

```text
PWM 20000 350
```

This means:

```text
frequency = 20000 Hz
duty      = 35.0%
```

The FPGA receives and stores the PWM frequency/duty. The actual `pwm_out` signal is only driven when `enable_in` is high. If `enable_in` is low, the PWM settings persist but `pwm_out` is forced low.

The FPGA sends speed and enable status back to the ESP32:

```text
RPM 00190 EN 1
```

The ESP32 parser also accepts:

```text
RPM <rpm>
SPEED <rpm>
MOTOR_SPEED <rpm>
ENABLE <0-or-1>
EN <0-or-1>
```

## FPGA Behavior

The top module is `pwmtest` in `pwmtest/pwmtest.v`.

Important parameters:

```verilog
CLK_FREQ              = 50000000
UART_BAUD             = 115200
DEFAULT_PWM_FREQ      = 1000
MAX_PWM_FREQ          = 40000
RPM_SAMPLE_TICKS      = 25000000  // 0.5 seconds at 50 MHz
TACH_PULSES_PER_REV   = 20
TACH_MIN_GAP_TICKS    = 400000    // 8 ms at 50 MHz
```

The FPGA:

- Receives `PWM <freq> <duty_x10>` over UART.
- Generates PWM using the stored settings.
- Forces `pwm_out` low unless `enable_in` is high.
- Counts filtered rising edges on `tach_in`.
- Sends an RPM status line every 0.5 seconds.

## Build And Upload

ESP32-S3:

1. Open `app.ino` in Arduino IDE.
2. Install/select the ESP32 board package.
3. Select your ESP32-S3 board and port.
4. Set WiFi credentials if you want router mode.
5. Upload.
6. Open Serial Monitor at `115200` baud.

FPGA:

1. Open `pwmtest/pwmtest.qpf` in Quartus.
2. Confirm pin assignments in `pwmtest.qsf`.
3. Compile the project.
4. Program the FPGA.

## Notes

- UART is `115200 8N1`.
- The ESP32 sends commands on `Serial1`.
- The fallback AP is AP-only mode for stability.
- Verify voltage levels between ESP32 and FPGA before connecting UART or control signals.
- Generated Quartus folders such as `db/`, `incremental_db/`, `output_files/`, and `simulation/` are build artifacts.
