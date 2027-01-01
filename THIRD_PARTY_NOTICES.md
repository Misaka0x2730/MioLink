# Third-Party Software Notices and Licenses

MioLink uses the components listed below. On Pico W and Pico 2 W, it uses
the CYW43 driver and radio firmware to control the on-board LED.

## 1. MioLink Application Code

- License: GNU General Public License v3.0 or later (`GPL-3.0-or-later`)
- See repository root [`LICENSE`](LICENSE).

## 2. Black Magic Debug (`firmware/external/blackmagic`)

- License: GNU General Public License v3.0 or later (`GPL-3.0-or-later`), with selected
  auxiliary files (such as `rtt.c`) under MIT / BSD permissive terms.
- Copyright (C) Black Sphere Technologies Ltd. and Black Magic Debug contributors.

## 3. FreeRTOS Kernel (`firmware/external/FreeRTOS-Kernel`)

- License: MIT License
- Copyright (C) Amazon.com, Inc. or its affiliates.

## 4. TinyUSB (`firmware/external/tinyusb`)

- License: MIT License
- Copyright (C) Ha Thach (tinyusb.org) and contributors.

## 5. Raspberry Pi Pico SDK (`firmware/external/pico-sdk`)

- License: BSD 3-Clause License
- Copyright (C) Raspberry Pi (Trading) Ltd. / Raspberry Pi Ltd.

## 6. SEGGER RTT & SystemView (`firmware/external/SEGGER`, Debug builds only)

- Included only in single-core Debug builds when `CONFIG_ENABLE_SEGGER_RTT=ON` or
  `CONFIG_ENABLE_SEGGER_SYSVIEW=ON`. Release builds omit SEGGER sources.
- License: SEGGER Microcontroller GmbH open-source / BSD-style license (see
  `firmware/external/SEGGER/` headers).

## 7. CYW43 driver

MioLink uses the [George Robotics CYW43 driver v2.0.0](https://github.com/georgerobotics/cyw43-driver/tree/v2.0.0)
from `firmware/external/cyw43-driver`. The `auto_rp2040`, `pico_w` and `pico2_w`
builds include the driver and the radio data below when
`MIOLINK_ENABLE_CYW43_LED=ON` (default). Set `-DMIOLINK_ENABLE_CYW43_LED=OFF`
to omit both and disable the on-board LED on Pico W and Pico 2 W.

### Driver license

```text
The MIT License (MIT)

Copyright (C) 2019-2026 George Robotics Pty Ltd

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
THE SOFTWARE.
```

### CYW43439 radio firmware and configuration

The driver loads the following data from its
[firmware directory](https://github.com/georgerobotics/cyw43-driver/tree/v2.0.0/firmware)
onto the Infineon CYW43439 chip.

- `w43439A0_7_95_49_00_combined.h` contains the Wi-Fi firmware and regulatory (CLM) data.
- `wifi_nvram_43439.h` contains the NVRAM configuration. Copyright Broadcom Corporation.
