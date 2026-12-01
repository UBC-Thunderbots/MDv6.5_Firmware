# MDv6.5 Firmware — CAN Interface & Project Overview

Firmware for the **UBC Thunderbots Motor Driver (MDv6.5)** built on the **STM32G431VBTx** and **ST Motor Control SDK (`MCSDK_v6.4.1-Full`)** with Field-Oriented Control (FOC) and a **Classic CAN (FDCAN1)** command/telemetry interface.

---

## Project Structure

| Path | Description |
| :--- | :--- |
| `Official_MD65_Proj/` | STM32CubeIDE / CubeMX (`Official_MD65_Proj.ioc`) and ST Motor Control Workbench (`Official_MD65_Proj.stwb6`) firmware project |
| `Official_MD65_Proj/Inc/interface.h` | CAN IDs, opcodes, response types, fault codes, and interface prototypes |
| `Official_MD65_Proj/STM32CubeIDE/Application/User/interface.c` | CAN filter setup, polling loop, command handlers, and telemetry response builders |
| `Official_MD65_Proj/Src/main.c` | Peripheral/clock init (`170 MHz` SYSCLK), `Interface_Init()`, startup motor test sequence, and main `Interface_Poll()` loop |
| `Official_MD65_Proj/Src/stm32g4xx_hal_msp.c` | `FDCAN1` MSP clock (`PCLK1`) and GPIO (`PA11`/`PA12`) configuration |
| `tools/` | Python host utilities (`can_listen.py`, `can_led_test.py`, `can_flash.py`, `motor_ui.py`) |
| `references/` | Reference `interface.c` / `interface.h` files |
| `SPI_interface.md` | Legacy SPI `interface.c` reference |

---

## CAN Interface

### Hardware & Bus Configuration

Configured in `MX_FDCAN1_Init()` (`Official_MD65_Proj/Src/main.c`) and `HAL_FDCAN_MspInit()` (`Official_MD65_Proj/Src/stm32g4xx_hal_msp.c`):

| Parameter | Value |
| :--- | :--- |
| Peripheral | `FDCAN1` |
| Pins | `PA11` (`FDCAN1_RX`), `PA12` (`FDCAN1_TX`) — `GPIO_AF9_FDCAN1` |
| Clock Source | `RCC_FDCANCLKSOURCE_PCLK1` (`170 MHz`, `ClockDivider = FDCAN_CLOCK_DIV1`) |
| Frame Format | Classic CAN (`FDCAN_FRAME_CLASSIC`, BRS off) |
| Operating Mode | Normal (`FDCAN_MODE_NORMAL`), Auto-retransmission enabled, TX FIFO mode |
| Nominal Bitrate | **1 Mbps** (`Prescaler = 10`, `TimeSeg1 = 12`, `TimeSeg2 = 4`, `SJW = 4` → 17 TQ/bit) |
| Identifier Type | Standard 11-bit ID (`FDCAN_STANDARD_ID`) |
| Data Length | 8 bytes (`MSG_DATA_LENGTH = 8`, `FDCAN_DLC_BYTES_8`) |

### CAN IDs & Hardware Filtering

Defined in `Official_MD65_Proj/Inc/interface.h`:

```c
#define MD_ID           1
#define CAN_RX_ID       (0x100 + MD_ID)  // 0x101 (Host -> Motor Driver)
#define CAN_TX_ID       (0x200 + MD_ID)  // 0x201 (Motor Driver -> Host)
```

In `Interface_Init()`, `FDCAN1` configures a single dual exact-ID filter (`FDCAN_FILTER_DUAL`) for `CAN_RX_ID` routed to `RX FIFO 0`. All non-matching standard/extended frames and remote frames are rejected (`FDCAN_REJECT`, `FDCAN_REJECT_REMOTE`).

### Runtime Flow

`Interface_Poll()` is called continuously in the `main()` `while (1)` loop:

1. Checks `HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0`.
2. Reads the 8-byte frame via `HAL_FDCAN_GetRxMessage()`.
3. Toggles the status LED (`GPIOC`, `GPIO_PIN_13`).
4. Dispatches the command based on `rxData[0]` (`Opcode_t`).
5. Immediately calls `configureResponse()` → `sendResponse()` to transmit an 8-byte telemetry frame on `CAN_TX_ID` using the active `response_type` (defaults to `SPEED_AND_FAULTS`).

> **Note:** In `Official_MD65_Proj/Src/main.c`, `main()` currently runs a startup closed-loop speed test (`1000 RPM` ramp, then `MC_StopMotor1()`) before entering the `Interface_Poll()` loop.

---

### RX Command Protocol (`CAN_RX_ID`: `0x100 + MD_ID`)

All multi-byte integers (`int16_t`) are **big-endian** (MSB first).

```text
+-----------+--------+--------+--------+--------+--------+--------+--------+
| rxData[0] |  [1]   |  [2]   |  [3]   |  [4]   |  [5]   |  [6]   |  [7]   |
+-----------+--------+--------+--------+--------+--------+--------+--------+
|  OPCODE   |            4-Byte Command Payload          |  Unused (0x00)  |
+-----------+--------------------------------------------+-----------------+
```

| Opcode | Name | `rxData[1]` | `rxData[2..3]` | `rxData[3..4]` | Behavior |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0x00` | `NO_OP` | — | — | — | No state change; replies with current telemetry |
| `0x01` | `SET_TARGET_SPEED` | Enable (`0` = stop, non-zero = start) | `Target Speed` (`int16_t`, RPM) | — | Calls `MC_ProgramSpeedRampMotor1_F((float)speed, 0)` and `setMotorEnabled(rx[1] != 0)` |
| `0x02` | `SET_TARGET_TORQUE` | Enable (`0` = stop, non-zero = start) | `Target Torque` (`int16_t`) | — | Calls `MC_ProgramTorqueRampMotor1(torque, 0)` and `setMotorEnabled(rx[1] != 0)` |
| `0x03` | `SET_RESPONSE_TYPE` | `ResponseType_t` | — | — | Sets the telemetry type returned on this and subsequent replies |
| `0x04` | `SET_PID_TORQUE_KP_KI` | `Kp` MSB (`rx[1]`), LSB (`rx[2]`) | — | `Ki` MSB (`rx[3]`), LSB (`rx[4]`) | Updates `PIDIqHandle_M1` `Kp` and `Ki` (`int16_t`) |
| `0x05` | `SET_PID_FLUX_KP_KI` | `Kp` MSB (`rx[1]`), LSB (`rx[2]`) | — | `Ki` MSB (`rx[3]`), LSB (`rx[4]`) | Updates `PIDIdHandle_M1` `Kp` and `Ki` (`int16_t`) |
| `0x06` | `SET_PID_SPEED_KP_KI` | `Kp` MSB (`rx[1]`), LSB (`rx[2]`) | — | `Ki` MSB (`rx[3]`), LSB (`rx[4]`) | Updates `PIDSpeedHandle_M1` `Kp` and `Ki` (`int16_t`) |
| `0x07` | `CLEAR_FAULTS` | — | — | — | Acknowledges/clears latched motor faults via `MC_AcknowledgeFaultMotor1()` |

*(For `0x04`–`0x06`, `Kp` occupies `rxData[1..2]` and `Ki` occupies `rxData[3..4]`.)*

---

### TX Telemetry Protocol (`CAN_TX_ID`: `0x200 + MD_ID`)

Every valid/received command on `CAN_RX_ID` triggers one 8-byte response on `CAN_TX_ID`. Both `Val1` and `Val2` are **big-endian `int16_t`**.

```text
+---------------+--------+--------+--------+--------+--------+--------+--------+
|   txData[0]   |  [1]   |  [2]   |  [3]   |  [4]   |  [5]   |  [6]   |  [7]   |
+---------------+--------+--------+--------+--------+--------+--------+--------+
| response_type | Val1 H | Val1 L | Val2 H | Val2 L |       0x00 (Unused)      |
+---------------+--------+--------+--------+--------+--------------------------+
```

| Value | `ResponseType_t` | `Val1` (`txData[1..2]`) | `Val2` (`txData[3..4]`) | Source Calls |
| :--- | :--- | :--- | :--- | :--- |
| `0x01` | `SPEED_AND_FAULTS` *(default)* | Measured Speed (RPM) | Occurred Faults (`FaultCode_t`) | `MC_GetAverageMecSpeedMotor1_F()`, `MC_GetOccurredFaultsMotor1()` |
| `0x02` | `IQ_AND_ID` | `Iq` | `Id` | `MC_GetIqdMotor1()` |
| `0x03` | `VQ_AND_VD` | `Vq` | `Vd` | `MC_GetVqdMotor1()` |
| `0x04` | `PHASE_CURRENT_AND_VOLTAGE` | Phase Current Amplitude | Phase Voltage Amplitude | `MC_GetPhaseCurrentAmplitudeMotor1()`, `MC_GetPhaseVoltageAmplitudeMotor1()` |
| `0x05` | `IQ_AND_IQ_REF` | `Iq` | `Iq` Reference | `MC_GetIqdMotor1()`, `MC_GetIqdrefMotor1()` |
| `0x06` | `ID_AND_ID_REF` | `Id` | `Id` Reference | `MC_GetIqdMotor1()`, `MC_GetIqdrefMotor1()` |
| `0x07` | `SPEED_AND_SPEED_REF` | Measured Speed (RPM) | Reference Speed (RPM) | `MC_GetAverageMecSpeedMotor1_F()`, `MC_GetMecSpeedReferenceMotor1_F()` |

### Fault Codes (`FaultCode_t`)

Reported in `Val2` when `response_type == SPEED_AND_FAULTS` (ST MC SDK fault bitmask):

| Bitmask | Name |
| :--- | :--- |
| `0x0000` | `NO_FAULT` |
| `0x0001` | `DURATION` |
| `0x0002` | `OVER_VOLT` |
| `0x0004` | `UNDER_VOLT` |
| `0x0008` | `OVER_TEMP` |
| `0x0010` | `START_UP` |
| `0x0020` | `SPEED_FDBK` |
| `0x0040` | `OVER_CURR` |
| `0x0080` | `SW_ERROR` |
| `0x0100` | `SAMPLE_FAULT` |
| `0x0200` | `OVERCURR_SW` |
| `0x0400` | `DP_FAULT` |

---

## Host Tools (`tools/`)

All scripts use `python-can` with `slcan` (e.g., a CANable USB-to-CAN adapter):

- **`tools/can_listen.py`** — Listens on the CAN bus at `1 Mbps` and prints received frames (e.g. `python3 tools/can_listen.py <serial_port>`).
- **`tools/can_led_test.py`** — Periodically sends `0x01 0x00 ...` to `0x101` at `1 Mbps` to verify CAN RX and LED (`PC13`) toggling.
- **`tools/can_flash.py`** — STM32 CAN bootloader host tool (`flash <file.bin>` / `boot` using IDs `0x100`–`0x103`).
- **`tools/motor_ui.py`** — Tkinter speed dial UI (currently configured for `0x200` at `500 kbps` on `COM5` for a separate duty-cycle app).
