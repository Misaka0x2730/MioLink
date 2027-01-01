# MioLink

This project is a port of the [Black Magic Probe project](https://github.com/blackmagic-debug/blackmagic) to Raspberry Pi RP2040 (2 Cortex-M0+ cores) and RP2350 (2 Cortex-M33 cores) MCUs.  
The project is a USB debugger that supports a lot of ARM Cortex target processors ([see supported device list here](https://black-magic.org/supported-targets.html)) via SWD and JTAG interfaces.  
It also supports debug output via Serial Wire Output (SWO) and RTT. Additionally, the device has an extra UART serial port that can be accessed through a second Virtual COM port.  
This README contains only the basic information: information about the hardware, how to build the firmware and flash the probe.  
Detailed instructions on how to use the debugger, how to configure SWO, RTT and etc. you can find on [the project's wiki](https://github.com/Misaka0x2730/MioLink/wiki).  
Note: SWO shares the TDO pin with JTAG and with the optional "UART on TDI/TDO" mode, so `monitor swo enable` is refused up front with `SWO not enabled: ...` while JTAG is active or `monitor uart_on_tdi_tdo enable` is in effect, without enabling trace or printing `Trace enabled for BMP serial ...`.

# Table of Content
- [Hardware](#hardware)
  - [General information](#general-information)
  - [Pinout](#pinout)
    - [MioLink and MioLink_Pico pinout](#miolink-and-miolink_pico-pinout)
      - [Target connector pinout](#target-connector-pinout)
      - [UART connector pinout](#uart-connector-pinout)
    - [Pico / Pico W / Pico 2 / Pico 2 W pinout](#pico--pico-w--pico-2--pico-2-w-pinout)
  - [Connecting target to probe](#connecting-target-to-probe)
    - [Information about the Vtref pin (pin 1)](#information-about-the-vtref-pin-pin-1)
      - [Maximum output current of the Vtref pin (pin 1)](#maximum-output-current-of-the-vtref-pin-pin-1)
    - [JTAG pins description](#jtag-pins-description)
    - [SWD pins description](#swd-pins-description)
- [Building and flashing the probe](#building-and-flashing-the-probe)
  - [Requirements](#requirements)
  - [Board selection](#board-selection)
  - [Build on Windows](#build-on-windows)
    - [Install all requirements and clone the repository](#install-all-requirements-and-clone-the-repository)
    - [Build debug image](#build-debug-image)
    - [Build release image](#build-release-image)
  - [Build on Ubuntu](#build-on-ubuntu)
    - [Install all requirements and clone the repository](#install-all-requirements-and-clone-the-repository-1)
    - [Build debug image](#build-debug-image-1)
    - [Build release image](#build-release-image-1)
  - [Build on Mac OS](#build-on-mac-os)
    - [Install all requirements and clone the repository](#install-all-requirements-and-clone-the-repository-2)
    - [Build debug image](#build-debug-image-2)
    - [Build release image](#build-release-image-2)
  - [Prebuilt firmware](#prebuilt-firmware)
  - [How to flash the probe](#how-to-flash-the-probe)

# Hardware
## General information
The main board for this device is *MioLink* ([rev. A](https://github.com/Misaka0x2730/MioLink/blob/main/hardware/MioLink/revA/MioLink_revA.pdf)/[rev. B](https://github.com/Misaka0x2730/MioLink/blob/main/hardware/MioLink/revB/MioLink_revB.pdf)): RP2040 + 16Mbit (2MiB) QSPI Flash memory (W25Q16).  
MioLink rev. A is the original test prototype and will not be released. Keep target power disabled on this board. Disregard any 75 mA rating in earlier drawings.
You can find information about their differences [here](https://github.com/Misaka0x2730/MioLink/wiki/MioLink-revisions-comparsion).  
[MioLink_Pico](https://github.com/Misaka0x2730/MioLink/blob/main/hardware/MioLink_Pico/revA/MioLink_Pico_revA.pdf) is a breakout board for Pico and Pico W featuring a power switch and voltage converters.  
Standard Pico and Pico W boards are also supported.  
Pico 2 and Pico 2 W (RP2350), as well as other Pico SDK boards with a compatible pinout (e.g. `weact_studio_rp2040_2mb`), are also supported.  
For RP2040 boards (MioLink rev. A/B, MioLink_Pico, Pico, Pico W) the device type is determined at runtime, so a single firmware image is shared between them.  
Runtime auto-detection is not available for RP2350 boards (Pico 2, Pico 2 W) or for other Pico SDK boards built by name; these require a board-specific firmware image built with the corresponding `-DPICO_BOARD=<board>` option.  
[MioLink_adapter](https://github.com/Misaka0x2730/MioLink/blob/main/hardware/MioLink_adapter/revA/MioLink_adapter_revA.pdf) is an adapter that allows you to connect the probe with target boards that have different types of connectors.  
You can find all hardware CAD files (designed in KiCad) [here](https://github.com/Misaka0x2730/MioLink/tree/main/hardware).  

The adapter is passive. Connect only one probe. J3 pins 7 and 8 share VTref with the other headers and J9 pin 1. J3 pins 9 and 10 share +5 V with J5 pin 19. Check voltage sources and output directions before fitting jumpers. For UART over TDI/TDO on a MioLink connected to J1 or J2 in SWD mode, link J8 pins 3-4 and 11-12. J9 carries VTref, probe TX, probe RX and GND in that order.

## Pinout
### MioLink and MioLink_Pico pinout
#### Target connector pinout
*MioLink* and *MioLink_Pico* use the standard ARM 10-pin 0.1" connector and has additional 4-pin 0.1" UART connector:  
![image](https://github.com/user-attachments/assets/98218707-b79a-4d30-ae67-68f5ac11d38c)

Pin | Name  | Description              | Pin | Name          | Description
:--:|:-----:|:------------------------:|:---:|:-------------:|:-----------------------------------------------------------------------:
1   | VTref | Target reference voltage | 2   | SWDIO/TMS     | SWD Data input/output / JTAG Test mode select
3   | GND   | Ground                   | 4   | SWDCLK/TCK    | SWD Clock / JTAG Test clock
5   | GND   | Ground                   | 6   | SWO/TDO/RX    | SWO Trace output / JTAG Test data output / UART Probe RX (Target TX)
7   | NC    | Not connected            | 8   | TDI/TX        | Leave open for SWD / JTAG Test data input / UART Probe TX (Target RX)
9   | GND   | Ground                   | 10  | RESET         | Reset pin

For SWD without UART over TDI/TDO, leave pin 8 open on the target. On both boards the level shifter drives it whenever both supplies are present. Connecting a target output here can cause contention.

#### UART connector pinout:

Pin | Name | Description                    | Pin | Name  | Description
:--:|:----:|:------------------------------:|:---:|:-----:|:------------------------:
1   | RX   | UART Probe RX (UART Target TX) | 2   | VTref | Target reference voltage
3   | TX   | UART Probe TX (UART Target RX) | 4   | GND   | Ground

The debug connector (pin 1) and UART connector (pin 2) share the same VTref rail. Connect both to the same target voltage domain. Leave probe power output disabled when the target has its own supply.

### Pico / Pico W / Pico 2 / Pico 2 W pinout

These boards connect directly to 3.3 V GPIOs. Use an external level shifter for targets with incompatible logic levels. Pin 36 is a power output. Leave it disconnected when the target supplies its own power.

![image](https://github.com/user-attachments/assets/6acd1bba-45c8-459c-bf57-7183418560bd)

Pin       | Name       | Description
:--------:|:----------:|:------------------------------------------------------------------------:
10 (GP7)  | RESET      | Reset pin
11 (GP8)  | TX         | UART Probe TX (UART Target RX)
12 (GP9)  | RX         | UART Probe RX (UART Target TX)
13        | GND        | Ground
14 (GP10) | SWDCLK/TCK | SWD Clock / JTAG Test clock
15 (GP11) | SWDIO/TMS  | SWD Data input/output / JTAG Test mode select
16 (GP12) | TDI/TX     | Leave open for SWD / JTAG Test data input / UART Probe TX (Target RX)
17 (GP13) | SWO/TDO/RX | SWO Trace output / JTAG Test data output / UART Probe RX (Target TX)
36        | 3V3        | 3.3V output from Pico

## Connecting target to probe
### Information about the Vtref pin (pin 1)
On *MioLink* and *MioLink_Pico*, VTref powers the target side of the level shifters. Connect it to the target logic supply (1.65 V to 5.5 V).

* With an **external supply**, keep the probe power output disabled. Always use an external supply on *MioLink rev. A*.
* For **probe power** on *MioLink rev. B* and *MioLink_Pico*, first confirm that the target accepts 3.3 V and has no other supply. Applying 3.3 V to a lower-voltage target can damage it. Use `monitor tpwr enable` to supply 3.3 V through VTref and `monitor tpwr disable` to switch it off. It defaults to off after reset.

Pico and Pico W are also able to provide 3.3V power for target through 3V3(OUT) pin (pin 36), but it is recommended to keep the load on this pin less than 300mA, for more information see chapter 2.1, page 8 in [Pico datasheet](https://datasheets.raspberrypi.com/pico/pico-datasheet.pdf) and chapter 2.1, page 9 in [Pico W datasheet](https://datasheets.raspberrypi.com/picow/pico-w-datasheet.pdf).  

To **measure VTref**, the rev. B and MioLink_Pico dividers feed half of VTref into the ADC buffer. Their production BOM specifies [UMW LMV321IDCKR](https://jlcpcb.com/partdetail/3559801-LMV321IDCKR/C3029047) with [rail-to-rail inputs](https://www.umw-ic.com/static/pdf/9ece9d842010727310c0a4fb09d222b8.pdf). Other LMV321 variants can have a narrower input range. Check the fitted amplifier and verify high readings with a meter.

Practical maximum SWD/JTAG clock rate is up to ~15 MHz on level-shifted boards (*MioLink*, *MioLink_Pico*) and up to `clk_sys / 8` (~18.75 MHz at 150 MHz on RP2350, or ~15.6 MHz at 125 MHz / ~25 MHz at 200 MHz on RP2040 depending on `clk_sys` and wiring) on direct-wired Pico / Pico 2 boards.

#### Maximum output current of the Vtref pin (pin 1):

Allow margin below the switch threshold for startup current and the probe circuitry. The estimated thresholds below use [TPS2553 equations 1 to 3](https://www.ti.com/lit/ds/symlink/tps2553.pdf#page=17) with 1% resistor tolerance. The available continuous load also depends on the supply and temperature.

Board | Power limits
:----:|:----------:
MioLink rev. A | External VTref only. The original PCB ties U4 ILIM to GND, so target power is disabled in this image.
MioLink rev. B | R15 = 75 kOhm. Switch threshold about 353 mA (311 to 401 mA).
MioLink_Pico | R9 = 133 kOhm. Switch threshold about 202 mA (174 to 234 mA).
Pico or Pico W | ~300 mA from 3V3 pin,  see recommendations in  Pico and Pico W datasheets.

When the probe supplies 3.3 V, it checks that a fresh averaged VTref sample is in the range 2.6 to 4.0 V after startup. While the output is enabled, the application timer switches it off if 150 ms elapse without a new valid in-range measurement. The switch fault input is monitored separately. These broad limits detect gross faults. They do not specify output accuracy or replace hardware protection. With the output disabled, an external reference is measured independently of these limits. A stale ADC reading is reported as `FAULT!`.

### JTAG pins description

Pin | Description
:----:|:----------:
Vtref | Target reference voltage
GND   | Ground
TMS   | Test mode select
TCK   | Test clock
TDO   | Test data output
TDI   | Test data input
RESET | Optional reset pin

### SWD pins description

Pin    | Description
:-----:|:----------:
Vtref  | Target reference voltage
GND    | Ground
SWDIO  | Data input/output
SWDCLK | Clock signal
RESET  | Optional reset pin

# Building and flashing the probe
## Requirements
The following tools are required to build this project:
- git
- make
- Python
- cmake
- gcc
- arm-none-eabi-gcc

Use one build directory per configuration. Set `-DCMAKE_BUILD_TYPE=Debug` or `-DCMAKE_BUILD_TYPE=Release` when configuring Ninja or Unix Makefiles. For Ninja Multi-Config, select exactly one configuration with `-DCMAKE_CONFIGURATION_TYPES=Debug` or `-DCMAKE_CONFIGURATION_TYPES=Release`. The linker script, default core count and debug features are selected at configure time.

CMake uses Git to apply the [Black Magic patches](../firmware/patches/blackmagic) to copies of the affected sources in the build directory. The submodule stays unchanged. The patch set was tested with Black Magic `v2.0.0-761-g43e74a19`. After updating Black Magic, reconfigure and rebuild to check the full patch set before flashing.

## Board selection
The firmware is built with the `-DPICO_BOARD=<board>` option passed to `cmake`, which selects the target board.  
By default, `-DPICO_BOARD=auto_rp2040` is used: a single firmware image is built that detects the board at runtime (MioLink rev. A/B, MioLink_Pico, Pico, or Pico W) using hardware strap pins and CYW43/ADC probing.  
If you want an image limited to a single board, pass `-DPICO_BOARD=<board>` with a specific board name. The dedicated `miolink` and `miolink_pico` builds still check the family and revision straps. A mismatch leaves the target pins inactive and identifies the probe as `unknown board`.

Note for Pico/Pico W with the `auto_rp2040` image: GP14 and GP15 are the MioLink hardware revision straps, so leave them unconnected. A Pico with GP14 pulled low by external circuitry cannot be told apart from a MioLink board and will be detected as one; use the `pico`/`pico_w` image in that case.

The following board options are available:

Board | Description
:--------------:|:----------:
`auto_rp2040` | Default. Runtime board detection for RP2040 boards (MioLink rev. A/B, MioLink_Pico, Pico, Pico W) with a single firmware.
`miolink` | MioLink (rev. A and rev. B).
`miolink_pico` | MioLink_Pico breakout board.
`pico` | Raspberry Pi Pico (RP2040).
`pico_w` | Raspberry Pi Pico W (RP2040).
`pico2` | Raspberry Pi Pico 2 (RP2350).
`pico2_w` | Raspberry Pi Pico 2 W (RP2350).

Another Pico SDK board with a compatible pinout (e.g. `weact_studio_rp2040_2mb`, `weact_studio_rp2040_16mb`, `waveshare_rp2040_zero`, `waveshare_rp2040_plus_4mb`) can also be passed by name. Check that GP7 through GP13 are available for the Pico probe pinout above. On a named non-Wi-Fi SDK board, activity and bootloader indication use GP25 only if the SDK board header assigns its default LED to GP25.

### Platform monitor commands
While RTT is enabled, the second virtual COM port carries the RTT terminal. Physical UART RX bytes are discarded during that time. Run `monitor rtt disable` to resume UART reception.

Decoded SWO also uses the second port for output. The probe mutes physical UART RX during decoding and rejects attempts to enable both decoded SWO and RTT. UART TX remains available during decoding. Raw SWO uses a separate vendor endpoint and can run alongside RTT. Drain any previously received terminal data on the host when changing modes.

Monitor commands accept up to 64 tokens including the command name. When a handler reports failure, the probe prints `Failed` and returns `E01` for the GDB remote command. Scripts that expect a failed scan or an unsuccessful `rtt detect` must handle this error before retrying.

#### Target RTT input

Attach to the target, run `monitor rtt channel` to select automatic routing, then `monitor rtt enable` and `continue`. Open the second serial port with DTR asserted. The target must initialize RTT and call `SEGGER_RTT_Read(0, ...)` to consume input. The probe polls while the target runs. At a stop, `monitor rtt detect` requests an immediate poll and `monitor rtt cblock` shows the last valid snapshot.

Discovery requires a configured Up 0 or Down 0 ring. A preliminary header with empty descriptors is skipped. When two complete control blocks are present, restrict discovery to the active one with `monitor rtt ram START END` (hexadecimal addresses, exclusive end). Use `monitor rtt ram` to restore the full search.

The control block, including its full descriptor table, and each selected ring must fit in the RAM regions reported by the driver or explicitly specified with `monitor rtt ram START END`. Adjacent regions can be combined. If the driver omits a RAM bank, the explicit range must also include the identifier because it limits the search. Specify only known RAM. A ring overlapping the control block is rejected. Run `monitor rtt detect` after changing the channel selection and retry after an I/O error before sending input.

CDC 1 routes Up 0 and Down 0. Manual BMP channel numbers count **all** allocated Up descriptors first. For three Up slots, use `monitor rtt channel 0 3` for both directions. With that layout `monitor rtt channel 0` selects only the output. Check the first `in` row for other layouts. Finish selecting channels before sending input. A channel change during discovery or a detected control block replacement discards pending input.

With a detected Down 0 channel, `monitor rtt send TOKEN` queues one token of 1 to 64 bytes without a line ending. At a breakpoint, use `monitor rtt detect` to poll, then resume execution so the target can read the message. An unavailable channel or insufficient space for the whole token plus one pending USB packet produces a failure message. Use CDC 1 for binary data, spaces and line endings.

A successful `monitor rtt detect` requires a completed poll without I/O errors. After an error, retry detection before reading `monitor rtt cblock`. If the probe reports `rtt lost`, re-enable RTT first. Synchronize binary tests on a target-generated marker to exclude earlier UART data already buffered on the host.

In skip mode overflow can remove bytes from the middle of a stream. Compare the change in `monitor uart_stats` with the byte count and checksum computed on the target. For bulk tests use blocking mode on the target's Down descriptor, keep reading on the target, and allow the host write to wait. A completed host write alone does not confirm delivery. For commands with side effects, have the target acknowledge complete messages.

#### Flash programming

Use the full command `monitor erase_mass` for a complete erase. For a range use `monitor erase_range ADDRESS COUNT` with a byte count. Erase operations affect whole sectors. Check the memory map before programming. The generic three-byte SPI implementation rejects devices larger than 16 MiB.

An error in a flash packet or a disconnect discards pending writes. Erased sectors and writes already sent to the controller cannot be rolled back. After an interrupted programming session, erase and reload the affected sectors and verify the image.

#### GDB resume commands

The server implements all-stop `vCont` with actions `c`, `C`, `s` and `S` for the single reported thread. Signal variants resume or step without injecting an OS signal. An explicit resume address in a legacy `c`, `C`, `s` or `S` packet is supported on Cortex-M. For other cores, set the program counter with the debugger before resuming.

Use the Cortex-M register numbers and widths from `target.xml` for individual `p` and `P` packets. The bulk register file remains packed. For Arm semihosting `SYS_HEAPINFO`, pass the address of a pointer to a writable four-word block in R1.

#### SWO restart

If a raw SWO restart reports a pending vendor IN transfer, read the remaining trace data on the host and retry `monitor swo enable`. The previous capture has already stopped.

In addition to standard Black Magic Probe `monitor` commands (`version`, `swd_scan`, `jtag_scan`, `frequency`, `tpwr`, `swo`, `rtt`, `morse`, `reset`, `tdi_low_reset`), MioLink provides the following platform commands:

Command | Description
:------:|:-----------
`monitor uart_on_tdi_tdo [enable\|disable]` | Route target UART over TDI (TX) and TDO (RX) in SWD mode instead of the dedicated UART pins.
`monitor uart_stats` | Print cumulative RX overrun, break/parity/framing error (IRQ mode only, below 38400 baud), and USB drop counts for Target UART and SWO, plus RTT down-channel (`skipped on overflow`, `unconfirmed after descriptor change`) and up-channel (`startup or timeout drops`) counters.
`monitor rtos_heapinfo` | Print FreeRTOS heap and newlib (`malloc`/`sbrk`) heap headroom.
`monitor rtos_tasksinfo` | Print active FreeRTOS tasks and their minimum free stack high-water marks.

Example (runtime detection, default):
```raw
cmake -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=auto_rp2040 ..
```

Example (specific board):
```raw
cmake -DCMAKE_BUILD_TYPE=Release -DPICO_BOARD=weact_studio_rp2040_2mb ..
```

## Build on Windows
The simplest way to build the firmware under Windows environment is to use MinGW64.

### Install all requirements and clone the repository
1. Download and install [MSYS2](https://www.msys2.org/);
2. Run mingw64;
3. Upgrade packets, MinGW64 will be restarted:  ```pacman -Syu```
4. Install all requirements:  ```pacman -S git mingw-w64-x86_64-python mingw-w64-x86_64-make mingw-w64-x86_64-cmake mingw-w64-x86_64-arm-none-eabi-gcc mingw-w64-x86_64-gcc```
5. Clone this project with submodules:  ```git clone --recurse-submodules https://github.com/Misaka0x2730/MioLink.git```
6. Change current dir:  ```cd MioLink/firmware```

### Build debug image:
1. Create working directory:  ```mkdir debug```
2. Go to working directory:  ```cd debug```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Debug -G "MinGW Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

### Build release image:
1. Create working directory:  ```mkdir release```
2. Go to working directory:  ```cd release```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Release -G "MinGW Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

## Build on Ubuntu
### Install all requirements and clone the repository
1. Download and install all requirements:
```
cd /opt
sudo wget "https://developer.arm.com/-/media/Files/downloads/gnu/14.2.rel1/binrel/arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi.tar.xz"
sudo tar -xf arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi.tar.xz
sudo rm arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi.tar.xz
export PATH="$PATH":/opt/arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi/bin
sudo apt-get install git python3 cmake build-essential
```
Note: ```export PATH``` will set the path environment variable only for the current session.  
If you want to set PATH permanently, you need to add ```export PATH="$PATH":/opt/arm-gnu-toolchain-14.2.rel1-x86_64-arm-none-eabi/bin``` to your ```~/.profile``` or ```~/.bashrc```.

2. Clone this project with submodules into home directory:
```
cd ~
git clone --recurse-submodules https://github.com/Misaka0x2730/MioLink.git
```
3. Change current dir:  ```cd MioLink/firmware```

### Build debug image:
1. Create working directory:  ```mkdir debug```
2. Go to working directory:  ```cd debug```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Debug -G "Unix Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

### Build release image:
1. Create working directory:  ```mkdir release```
2. Go to working directory:  ```cd release```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Release -G "Unix Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

## Build on Mac OS
### Install all requirements and clone the repository
1. Open the terminal and run `xcode-select --install` to install Xcode Command Line Tools (includes `gcc` and `make`);
2. Download and install [CMake](https://cmake.org/download/) for your system;
3. Download and install [Arm GNU Toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads) for your system;
4. Download and install [Python 3](https://www.python.org/downloads/macos/);
5. Clone this project with submodules:
```
git clone --recurse-submodules https://github.com/Misaka0x2730/MioLink.git
```
6. Change current dir:  ```cd MioLink/firmware```

### Build debug image:
1. Create working directory:  ```mkdir debug```
2. Go to working directory:  ```cd debug```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Debug -G "Unix Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

### Build release image:
1. Create working directory:  ```mkdir release```
2. Go to working directory:  ```cd release```
3. Run cmake:  ```cmake -DCMAKE_BUILD_TYPE=Release -G "Unix Makefiles" ..```
4. Build image:  ```cmake --build .```
5. Use ```MioLink.uf2``` to flash device via factory USB-MSC bootloader.

## Prebuilt firmware
Each tagged release on the [Releases page](https://github.com/Misaka0x2730/MioLink/releases) contains one `.uf2` file per board, named `MioLink_<version>_<board>.uf2` (rolling `development` builds ship both Debug and Release images named `MioLink_<sha>_<board>-<debug|release>.uf2`):

Board | File
:--------------:|:----------:
MioLink rev. A/B, MioLink_Pico, Pico, Pico W | `MioLink_<version>_auto_rp2040.uf2`
Pico 2 | `MioLink_<version>_pico2.uf2`
Pico 2 W | `MioLink_<version>_pico2_w.uf2`
Other Pico SDK boards | the file with the board name, for example `MioLink_<version>_weact_studio_rp2040_2mb.uf2`

## How to flash the probe
### Method 1: Factory USB mass-storage bootloader (BOOT / BOOTSEL button)
1. Disconnect USB cable;
2. Press BOOT (BOOTSEL on Pico / Pico W / Pico 2 / Pico 2 W) button;
3. Connect USB cable to PC;
4. Release BOOT (BOOTSEL) button;
5. Drag-and-Drop the `.uf2` file (```MioLink.uf2``` from your own build, or the release file for your board) to mass storage device;
6. The device will be flashed and rebooted automatically, after which it is ready for use.

### Method 2: Buttonless update via USB DFU Runtime + `picotool`
When MioLink firmware is already running on the probe, it exposes a USB DFU Runtime interface (`1d50:6018`) that reboots into the RP2040/RP2350 ROM USB bootloader without pressing BOOTSEL:
```sh
dfu-util -d 1d50:6018 --detach
picotool load -v -x MioLink.uf2
```
