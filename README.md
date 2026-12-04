This repo contains the firmware for our STSPIN32G4 motor driver boards. 

## Development

### Prerequisites 

You will need to install the following software:

- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) - for building, flashing, and debugging the firmware
- [STM32CubeMX](https://www.st.com/en/development-tools/stm32cubemx.html) - for MCU/peripheral configuration and generating firmware code
- [MCSDK](https://www.st.com/en/embedded-software/x-cube-mcsdk.html) - Motor Control SDK with firmware + tools that our project uses
  - Unfortunately, this is SDK is only available for Windows. You can still build and flash our firmware without it, but you won't be able to use CubeMX and MC Workbench to edit the project config or generate code.
  - MCSDK includes a program called [Motor Control Workbench](https://wiki.st.com/stm32mcu/wiki/STM32MotorControl:STM32_MC_Workbench) for configuring MCSDK motor control parameters and generating a CubeMX-compatible project with all the motor control firmware code.

### Projects

The motor control firmware (MDv6_Firmware) is an [STM32Cube](https://www.st.com/content/st_com/en/stm32-mcu-developer-zone.html) project generated with the [MCSDK](https://www.st.com/en/embedded-software/x-cube-mcsdk.html). We also have a custom bootloader (MDv6_Bootloader) that we can use to flash and run firmware over CAN.

The MDv6_Firmware project has multiple build configurations:

- `Standalone`, for directly flashing the firmware to the MD
- `BootloaderApp`, for building a binary that can be flashed over CAN and run via our bootloader

`BootloaderApp` binaries are built automatically as part of our CI workflows and are available in [Releases](https://github.com/UBC-Thunderbots/MDv6.5_Firmware/releases).

The bootloader can be directly flashed onto the MD. For convenience, the bootloader project provides a [`blhost.py`](MDv6_Bootloader/blhost.py) Python script for communicating with the bootloader over CAN and flashing firmware binaries.

## Motor Control Interface

The firmware implements an interface for communicating with the MD boards over a CAN bus. This CAN interface uses a simple message protocol for controlling the motor and receiving motor status.

- Each MD is assigned a unique pair of CAN IDs, one for receiving and one for transmitting messages.

- Messages are 8 bytes long. For messages sent to the MD (commands), the first byte is an opcode indicating the type of command. For messages sent by the MD (responses), the first byte is a response type ID. The remaining bytes of the message comprise the payload associated with the command/response. Each command/response has its own specific payload layout (please see implementation in [`interface.c`](MDv6_Firmware/Src/interface.c)).

- Examples of commands available include `SET_TARGET_SPEED`, `SET_TARGET_TORQUE`, `SET_RESPONSE_TYPE`, etc.

- The MD will send a response message with the currently configured response type whenever it receives a command. The MD will not send unprompted messages on its own. If you just want to get a response from the MD, you can send a `NO_OP` command.
