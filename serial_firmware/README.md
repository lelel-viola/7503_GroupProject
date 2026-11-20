# serial_firmware — the chassis without micro-ROS

An ESP-IDF application for the Micro-ROS board (ESP32-S3) that speaks a tiny
ASCII protocol on UART0 instead of XRCE-DDS. It reuses the same driver
components as `../chassis_firmware` (motor, encoder, servo, car_motion), so the
wheel constants and pin map are shared:

* `MOTOR_WHEEL_DIA 65.0`, `MOTOR_WHEEL_CIRCLE 204.2`, `MOTOR_ENCODER_CIRCLE 1040`
* `ROBOT_APB 0.1615` (half wheelbase 0.082 + half track 0.0795)
* encoder H1..H4 = `6/7, 47/48, 11/12, 1/2`, PWM M1..M4 = `4/5, 15/16, 9/10, 13/14`
* lift servo S1 = GPIO 8, S2 = GPIO 21

## Why not micro-ROS

`micro_ros_espidf_component` builds `libmicroros` from source (colcon plus a
dozen GitHub repositories). On this network that is hours, and the chassis only
needs "velocity in / velocity out / one servo". A 60-line codec replaces the
whole middleware. `../chassis_firmware` is kept untouched for reference and if
somebody later wants the XRCE path back.

## Protocol

ASCII lines, 921600 8N1, `\n` terminated, UART0 on GPIO43 (TX) / GPIO44 (RX):

| direction | line | meaning |
| --- | --- | --- |
| Pi → ESP | `V <vx> <vy> <wz>` | body velocity, m/s m/s rad/s; 300 ms without a new line → stop |
| Pi → ESP | `S <angle>` | lift servo S1, degrees (-90..100) |
| Pi → ESP | `Z` | brake now |
| Pi → ESP | `D` | echo the last command and the four wheel targets |
| Pi → ESP | `E` | raw quadrature counts (`E c1 c2 c3 c4 I i1 i2 i3 i4`, PCNT + ISR) |
| Pi → ESP | `W <motor> <speed>` | drive one wheel only (trim / bench test) |
| Pi → ESP | `C` | pin scout: spin the wheels at 15 % and report which GPIOs toggle |
| ESP → Pi | `O <vx> <vy> <wz>` | measured body velocity, 25 Hz |
| ESP → Pi | `L <angle>` | servo angle when it changes |
| ESP → Pi | `B <version>` | boot banner |
| ESP → Pi | `P <pin> <edges>` / `PE` | pin-scout results |

Logs go to the native USB-Serial/JTAG console (`sdkconfig.defaults`), so UART0
carries nothing but the protocol above.

## Build and flash

```bash
export IDF_TARGET=esp32s3        # set-target alone is not enough: CMake still looks for xtensa-esp32-elf-gcc
. ~/esp/esp-idf/export.sh
idf.py build
idf.py -p /dev/esp32 -b 460800 flash
```

`/dev/esp32` is the udev symlink for the on-board CP2102
(`10c4:ea60`, rule in `../docs/SERIAL.md`). The factory image is backed up
outside the repo (`esp32_factory_4m.bin`, 4 MiB); restore it with
`esptool.py -p /dev/esp32 write_flash 0x0 esp32_factory_4m.bin`.

## One gotcha worth remembering

The encoder lines need **internal pull-ups**. `pcnt_new_channel()` only sets the
GPIO as an input; with this board's weak/open-drain encoder outputs the counter
stays at 0 forever and the PID just saturates (wheels spin, odometry is dead).
`enc_isr_init()` in `main/main.c` enables the pull-ups on all eight encoder pins
— that alone makes the PCNT counters run.

## Pi side

`../pi_stack/src/robot_bringup/scripts/serial_base.py` is the ROS 2 driver:
`/cmd_vel → V`, `O → /odom_raw`, `/lift_cmd → S` + `/lift_state`. Start it with

```bash
ros2 launch robot_bringup robot_bringup.launch.py serial_port:=/dev/esp32
```
