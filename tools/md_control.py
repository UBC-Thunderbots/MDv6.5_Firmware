#!/usr/bin/env python3
"""MD6.5 Motor Driver Control Tool.

Interactive tool for sending commands and reading responses from
multiple motor drivers over CAN bus.

CAN IDs (per motor driver):
  TX to MD:   0x100 + MD_ID  (e.g. MD1=0x101, MD2=0x102, MD3=0x103, MD4=0x104)
  RX from MD: 0x200 + MD_ID  (e.g. MD1=0x201, MD2=0x202, MD3=0x203, MD4=0x204)
  Reboot:     0x7F0 (broadcast, all MDs)

Commands send sequentially: MD1 send+recv, then MD2 send+recv, etc.
No two messages are ever in flight at the same time.
"""
import argparse
import struct
import sys
import time

try:
    import can
except ImportError:
    print("Error: python-can is required. Install it with:")
    print("  pip install python-can")
    sys.exit(1)

CAN_REBOOT_ID = 0x7F0

# Opcodes
NO_OP              = 0x00
SET_TARGET_SPEED   = 0x01
SET_TARGET_TORQUE  = 0x02
SET_RESPONSE_TYPE  = 0x03
SET_PID_TORQUE_KP_KI = 0x04
SET_PID_FLUX_KP_KI   = 0x05
SET_PID_SPEED_KP_KI  = 0x06

# Response types
RESPONSE_NAMES = {
    0x01: "SPEED_AND_FAULTS",
    0x02: "IQ_AND_ID",
    0x03: "VQ_AND_VD",
    0x04: "PHASE_CURRENT_AND_VOLTAGE",
    0x05: "IQ_AND_IQ_REF",
    0x06: "ID_AND_ID_REF",
    0x07: "SPEED_AND_SPEED_REF",
}

# Fault codes (bitmask)
FAULT_NAMES = {
    0x0001: "DURATION",
    0x0002: "OVER_VOLT",
    0x0004: "UNDER_VOLT",
    0x0008: "OVER_TEMP",
    0x0010: "START_UP",
    0x0020: "SPEED_FDBK",
    0x0040: "OVER_CURR",
    0x0080: "SW_ERROR",
    0x0100: "SAMPLE_FAULT",
    0x0200: "OVERCURR_SW",
    0x0400: "DP_FAULT",
}


def decode_faults(fault_code):
    if fault_code == 0:
        return "NONE"
    faults = []
    for bit, name in FAULT_NAMES.items():
        if fault_code & bit:
            faults.append(name)
    return " | ".join(faults)


def decode_response(data):
    rtype = data[0]
    val1 = struct.unpack(">h", bytes(data[1:3]))[0]
    val2 = struct.unpack(">h", bytes(data[3:5]))[0]
    name = RESPONSE_NAMES.get(rtype, f"UNKNOWN(0x{rtype:02X})")

    if rtype == 0x01:
        return f"[{name}] speed={val1} RPM, faults={decode_faults(val2)} (0x{val2:04X})"
    elif rtype == 0x02:
        return f"[{name}] Iq={val1}, Id={val2}"
    elif rtype == 0x03:
        return f"[{name}] Vq={val1}, Vd={val2}"
    elif rtype == 0x04:
        return f"[{name}] phase_current={val1}, phase_voltage={val2}"
    elif rtype == 0x05:
        return f"[{name}] Iq={val1}, Iq_ref={val2}"
    elif rtype == 0x06:
        return f"[{name}] Id={val1}, Id_ref={val2}"
    elif rtype == 0x07:
        return f"[{name}] speed={val1} RPM, speed_ref={val2} RPM"
    else:
        return f"[{name}] val1={val1}, val2={val2}"


def send_to_md(bus, md_id, data, timeout=0.5):
    """Send data to a specific MD and wait for its response."""
    tx_id = 0x100 + md_id
    rx_id = 0x200 + md_id
    msg = can.Message(arbitration_id=tx_id, data=data, is_extended_id=False)
    bus.send(msg)
    resp = bus.recv(timeout=timeout)
    if resp and resp.arbitration_id == rx_id:
        return resp.data
    return None


def send_to_all(bus, targets, data, label=""):
    """Send data to each target MD sequentially, print responses."""
    for md_id in targets:
        resp = send_to_md(bus, md_id, data)
        if resp:
            print(f"  MD{md_id}: {decode_response(resp)}")
        else:
            print(f"  MD{md_id}: no response")


def parse_targets(parts, start_idx, active_mds):
    """Parse optional MD targets from command parts. Returns list of MD IDs.
    If no targets specified, returns all active MDs."""
    targets = []
    for p in parts[start_idx:]:
        try:
            md = int(p)
            if md in active_mds:
                targets.append(md)
            else:
                print(f"  MD{md} is not active (active: {active_mds})")
        except ValueError:
            break
    return targets if targets else list(active_mds)


def cmd_interactive(bus, active_mds):
    md_str = ",".join(str(m) for m in active_mds)
    print("=" * 60)
    print(f"  MD6.5 Motor Driver - Multi-MD Control (active: {md_str})")
    print("=" * 60)
    print()
    print("Commands (append MD IDs to target specific boards):")
    print("  speed <rpm> [on|off] [1 2 3 4]  - Set target speed")
    print("  torque <val> [on|off] [1 2 3 4]  - Set target torque")
    print("  stop [1 2 3 4]                   - Stop motor")
    print("  poll [hz] [1 2 3 4]              - Poll responses")
    print("  rtype <1-7> [1 2 3 4]            - Set response type")
    print("  pid <torque|flux|speed> <kp> <ki> [1 2 3 4]")
    print("  noop [1 2 3 4]                   - Send NO_OP, read response")
    print("  stress [1 2 3 4]                 - Ramp 0->300->0 RPM fast stress test")
    print("  ramp [1 2 3 4]                   - Ramp 0->800->0 RPM over 10s each")
    print("  reboot                           - Reboot all MDs to bootloader")
    print("  raw <b0> ... <b7> [1 2 3 4]      - Send raw hex bytes")
    print("  quit                             - Exit")
    print()
    print("Examples:")
    print("  speed 500          -> all MDs spin at 500 RPM")
    print("  speed 500 1 3      -> MD1 and MD3 spin at 500 RPM")
    print("  stop 2             -> stop MD2 only")
    print("  noop               -> query all MDs")
    print()

    while True:
        try:
            line = input("md> ").strip()
        except (EOFError, KeyboardInterrupt):
            print("\nBye.")
            break

        if not line:
            continue

        parts = line.split()
        cmd = parts[0].lower()

        try:
            if cmd in ("quit", "q", "exit"):
                break

            elif cmd == "speed":
                if len(parts) < 2:
                    print("Usage: speed <rpm> [on|off] [1 2 3 4]")
                    continue
                speed = int(parts[1])
                enable = 1
                target_start = 2
                if len(parts) >= 3 and parts[2].lower() == "off":
                    enable = 0
                    target_start = 3
                elif len(parts) >= 3 and parts[2].lower() == "on":
                    target_start = 3
                targets = parse_targets(parts, target_start, active_mds)
                data = [SET_TARGET_SPEED, enable, (speed >> 8) & 0xFF, speed & 0xFF, 0, 0, 0, 0]
                print(f"  speed={speed}, enable={enable} -> MD{','.join(str(t) for t in targets)}")
                send_to_all(bus, targets, data)

            elif cmd == "torque":
                if len(parts) < 2:
                    print("Usage: torque <val> [on|off] [1 2 3 4]")
                    continue
                torque = int(parts[1])
                enable = 1
                target_start = 2
                if len(parts) >= 3 and parts[2].lower() == "off":
                    enable = 0
                    target_start = 3
                elif len(parts) >= 3 and parts[2].lower() == "on":
                    target_start = 3
                targets = parse_targets(parts, target_start, active_mds)
                data = [SET_TARGET_TORQUE, enable, (torque >> 8) & 0xFF, torque & 0xFF, 0, 0, 0, 0]
                print(f"  torque={torque}, enable={enable} -> MD{','.join(str(t) for t in targets)}")
                send_to_all(bus, targets, data)

            elif cmd == "stop":
                targets = parse_targets(parts, 1, active_mds)
                data = [SET_TARGET_SPEED, 0, 0, 0, 0, 0, 0, 0]
                print(f"  Stopping MD{','.join(str(t) for t in targets)}")
                send_to_all(bus, targets, data)

            elif cmd == "poll":
                rate = 10.0
                target_start = 1
                if len(parts) > 1:
                    try:
                        rate = float(parts[1])
                        target_start = 2
                    except ValueError:
                        pass
                targets = parse_targets(parts, target_start, active_mds)
                interval = 1.0 / rate
                noop_data = [NO_OP, 0, 0, 0, 0, 0, 0, 0]
                print(f"  Polling MD{','.join(str(t) for t in targets)} at {rate}Hz. Ctrl+C to stop.\n")
                try:
                    while True:
                        lines = []
                        for md_id in targets:
                            resp = send_to_md(bus, md_id, noop_data, timeout=0.2)
                            if resp:
                                lines.append(f"MD{md_id}: {decode_response(resp)}")
                            else:
                                lines.append(f"MD{md_id}: no response")
                        # Clear and reprint
                        sys.stdout.write(f"\r  {'  |  '.join(lines)}    ")
                        sys.stdout.flush()
                        time.sleep(interval)
                except KeyboardInterrupt:
                    print("\n  Stopped.")

            elif cmd == "rtype":
                if len(parts) < 2:
                    print("Usage: rtype <1-7> [1 2 3 4]")
                    for k, v in RESPONSE_NAMES.items():
                        print(f"  {k}: {v}")
                    continue
                rtype = int(parts[1])
                targets = parse_targets(parts, 2, active_mds)
                data = [SET_RESPONSE_TYPE, rtype, 0, 0, 0, 0, 0, 0]
                name = RESPONSE_NAMES.get(rtype, "UNKNOWN")
                print(f"  Response type -> {rtype} ({name}) for MD{','.join(str(t) for t in targets)}")
                send_to_all(bus, targets, data)

            elif cmd == "pid":
                if len(parts) < 4:
                    print("Usage: pid <torque|flux|speed> <kp> <ki> [1 2 3 4]")
                    continue
                loop_map = {"torque": SET_PID_TORQUE_KP_KI, "flux": SET_PID_FLUX_KP_KI, "speed": SET_PID_SPEED_KP_KI}
                loop = parts[1].lower()
                if loop not in loop_map:
                    print("  Loop must be: torque, flux, or speed")
                    continue
                kp = int(parts[2])
                ki = int(parts[3])
                targets = parse_targets(parts, 4, active_mds)
                opcode = loop_map[loop]
                data = [opcode, (kp >> 8) & 0xFF, kp & 0xFF, (ki >> 8) & 0xFF, ki & 0xFF, 0, 0, 0]
                print(f"  {loop} PID: Kp={kp}, Ki={ki} -> MD{','.join(str(t) for t in targets)}")
                send_to_all(bus, targets, data)

            elif cmd == "noop":
                targets = parse_targets(parts, 1, active_mds)
                data = [NO_OP, 0, 0, 0, 0, 0, 0, 0]
                send_to_all(bus, targets, data)

            elif cmd == "reboot":
                msg = can.Message(arbitration_id=CAN_REBOOT_ID, data=[0]*8, is_extended_id=False)
                bus.send(msg)
                time.sleep(1.0)
                print("  Reboot sent to all MDs.")
                break

            elif cmd == "raw":
                if len(parts) < 2:
                    print("Usage: raw <b0> <b1> ... <b7> [1 2 3 4]")
                    continue
                # Parse hex bytes until we hit a non-hex value or run out
                raw = []
                target_start = 1
                for i, p in enumerate(parts[1:], start=1):
                    try:
                        val = int(p, 16)
                        if val > 0xFF:
                            target_start = i
                            break
                        raw.append(val)
                        target_start = i + 1
                    except ValueError:
                        target_start = i
                        break
                    if len(raw) >= 8:
                        target_start = i + 1
                        break
                raw += [0] * (8 - len(raw))
                targets = parse_targets(parts, target_start, active_mds)
                print(f"  Sending: {' '.join(f'{b:02X}' for b in raw)} -> MD{','.join(str(t) for t in targets)}")
                for md_id in targets:
                    resp = send_to_md(bus, md_id, raw)
                    if resp:
                        print(f"  MD{md_id}: {' '.join(f'{b:02X}' for b in resp)}  {decode_response(resp)}")
                    else:
                        print(f"  MD{md_id}: no response")

            elif cmd == "stress":
                targets = parse_targets(parts, 1, active_mds)
                max_rpm = 300
                steps = 300
                interval = 1.0 / steps  # ~3.33ms per step
                t_str = ",".join(str(t) for t in targets)
                print(f"  Stress test: 0->{max_rpm}->0 RPM, {steps} steps/sec, MDs: {t_str}")
                print(f"  Ctrl+C to stop.")
                # Enable motors on all targets first
                for md_id in targets:
                    data = [SET_TARGET_SPEED, 1, 0, 0, 0, 0, 0, 0]
                    send_to_md(bus, md_id, data, timeout=0.1)
                cycles = 0
                total_sent = 0
                total_ok = 0
                t_start = time.time()
                try:
                    while True:
                        # Ramp up: 1 to max_rpm
                        for step in range(1, steps + 1):
                            t_step = time.time()
                            rpm = step
                            data = [SET_TARGET_SPEED, 1, (rpm >> 8) & 0xFF, rpm & 0xFF, 0, 0, 0, 0]
                            for md_id in targets:
                                resp = send_to_md(bus, md_id, data, timeout=0.005)
                                total_sent += 1
                                if resp:
                                    total_ok += 1
                            elapsed = time.time() - t_step
                            remaining = interval - elapsed
                            if remaining > 0:
                                time.sleep(remaining)
                        # Ramp down: max_rpm-1 to 0
                        for step in range(steps - 1, -1, -1):
                            t_step = time.time()
                            rpm = step
                            data = [SET_TARGET_SPEED, 1, (rpm >> 8) & 0xFF, rpm & 0xFF, 0, 0, 0, 0]
                            for md_id in targets:
                                resp = send_to_md(bus, md_id, data, timeout=0.005)
                                total_sent += 1
                                if resp:
                                    total_ok += 1
                            elapsed = time.time() - t_step
                            remaining = interval - elapsed
                            if remaining > 0:
                                time.sleep(remaining)
                        cycles += 1
                        t_elapsed = time.time() - t_start
                        rate = total_sent / t_elapsed if t_elapsed > 0 else 0
                        print(f"\r  Cycle {cycles} | {total_sent} sent | {total_ok} ok | "
                              f"{total_sent - total_ok} missed | {rate:.0f} msg/s    ", end="", flush=True)
                except KeyboardInterrupt:
                    t_elapsed = time.time() - t_start
                    rate = total_sent / t_elapsed if t_elapsed > 0 else 0
                    print(f"\n  Stopped. {cycles} cycles, {total_sent} sent, {total_ok} ok, "
                          f"{total_sent - total_ok} missed, {rate:.0f} msg/s avg")
                    # Stop all motors — flush any stale RX data first, then retry
                    print("  Stopping motors...")
                    time.sleep(0.05)
                    # Drain any stale responses from the bus
                    while bus.recv(timeout=0.01):
                        pass
                    for md_id in targets:
                        for attempt in range(3):
                            try:
                                data = [SET_TARGET_SPEED, 0, 0, 0, 0, 0, 0, 0]
                                resp = send_to_md(bus, md_id, data, timeout=0.2)
                                if resp:
                                    print(f"    MD{md_id}: stopped")
                                    break
                            except Exception:
                                time.sleep(0.05)
                        else:
                            print(f"    MD{md_id}: stop may have failed!")
                    print("  Done.")

            elif cmd == "ramp":
                targets = parse_targets(parts, 1, active_mds)
                max_rpm = 800
                ramp_secs = 10
                msg_hz = 300
                interval = 1.0 / msg_hz
                rpm_per_sec = max_rpm / ramp_secs  # 80 RPM/sec
                t_str = ",".join(str(t) for t in targets)
                print(f"  Ramp test: 0->{max_rpm}->{0} RPM, {ramp_secs}s each, {msg_hz}Hz, MDs: {t_str}")
                print(f"  Ctrl+C to stop.")
                # Enable motors
                for md_id in targets:
                    data = [SET_TARGET_SPEED, 1, 0, 0, 0, 0, 0, 0]
                    send_to_md(bus, md_id, data, timeout=0.1)
                cycles = 0
                total_sent = 0
                total_ok = 0
                t_start = time.time()
                try:
                    while True:
                        # Ramp up: 10 seconds, each second same RPM at 300Hz
                        for sec in range(1, ramp_secs + 1):
                            rpm = int(sec * rpm_per_sec)
                            data = [SET_TARGET_SPEED, 1, (rpm >> 8) & 0xFF, rpm & 0xFF, 0, 0, 0, 0]
                            for msg in range(msg_hz):
                                t_step = time.time()
                                for md_id in targets:
                                    resp = send_to_md(bus, md_id, data, timeout=0.005)
                                    total_sent += 1
                                    if resp:
                                        total_ok += 1
                                elapsed = time.time() - t_step
                                remaining = interval - elapsed
                                if remaining > 0:
                                    time.sleep(remaining)
                            t_elapsed = time.time() - t_start
                            rate = total_sent / t_elapsed if t_elapsed > 0 else 0
                            print(f"\r  UP {rpm:4d} RPM | {total_sent} sent | {total_ok} ok | "
                                  f"{total_sent - total_ok} missed | {rate:.0f} msg/s    ", end="", flush=True)
                        # Ramp down: 10 seconds
                        for sec in range(ramp_secs - 1, -1, -1):
                            rpm = int(sec * rpm_per_sec)
                            data = [SET_TARGET_SPEED, 1, (rpm >> 8) & 0xFF, rpm & 0xFF, 0, 0, 0, 0]
                            for msg in range(msg_hz):
                                t_step = time.time()
                                for md_id in targets:
                                    resp = send_to_md(bus, md_id, data, timeout=0.005)
                                    total_sent += 1
                                    if resp:
                                        total_ok += 1
                                elapsed = time.time() - t_step
                                remaining = interval - elapsed
                                if remaining > 0:
                                    time.sleep(remaining)
                            t_elapsed = time.time() - t_start
                            rate = total_sent / t_elapsed if t_elapsed > 0 else 0
                            print(f"\r  DN {rpm:4d} RPM | {total_sent} sent | {total_ok} ok | "
                                  f"{total_sent - total_ok} missed | {rate:.0f} msg/s    ", end="", flush=True)
                        cycles += 1
                except KeyboardInterrupt:
                    t_elapsed = time.time() - t_start
                    rate = total_sent / t_elapsed if t_elapsed > 0 else 0
                    print(f"\n  Stopped. {cycles} cycles, {total_sent} sent, {total_ok} ok, "
                          f"{total_sent - total_ok} missed, {rate:.0f} msg/s avg")
                    print("  Stopping motors...")
                    time.sleep(0.05)
                    while bus.recv(timeout=0.01):
                        pass
                    for md_id in targets:
                        for attempt in range(3):
                            try:
                                data = [SET_TARGET_SPEED, 0, 0, 0, 0, 0, 0, 0]
                                resp = send_to_md(bus, md_id, data, timeout=0.2)
                                if resp:
                                    print(f"    MD{md_id}: stopped")
                                    break
                            except Exception:
                                time.sleep(0.05)
                        else:
                            print(f"    MD{md_id}: stop may have failed!")
                    print("  Done.")

            elif cmd in ("help", "?"):
                print("  speed <rpm> [on|off] [1 2 3 4]  - Set target speed")
                print("  torque <val> [on|off] [1 2 3 4]  - Set target torque")
                print("  stop [1 2 3 4]                   - Stop motor")
                print("  poll [hz] [1 2 3 4]              - Poll responses")
                print("  rtype <1-7> [1 2 3 4]            - Set response type")
                print("  pid <torque|flux|speed> <kp> <ki> [1 2 3 4]")
                print("  noop [1 2 3 4]                   - Send NO_OP")
                print("  stress [1 2 3 4]                 - Ramp 0->300->0 RPM fast stress test")
                print("  ramp [1 2 3 4]                   - Ramp 0->800->0 RPM over 10s each")
                print("  reboot                           - Reboot all MDs")
                print("  raw <b0> ... <b7> [1 2 3 4]      - Send raw hex bytes")
                print("  quit                             - Exit")
                print()
                print("  Omit MD IDs to target all active boards.")

            else:
                print(f"  Unknown command: {cmd}. Type 'help' for commands.")

        except ValueError as e:
            print(f"  Error: {e}")
        except can.CanError as e:
            print(f"  CAN error: {e}")


def main():
    ap = argparse.ArgumentParser(description="MD6.5 Multi-MD Motor Driver Control Tool")

    ap.add_argument("-i", "--interface", default="slcan",
                    help="python-can interface (default: slcan)")
    ap.add_argument("-c", "--channel", default="/dev/cu.usbmodem387C386630361",
                    help="CAN channel/device")
    ap.add_argument("-b", "--bitrate", type=int, default=1000000,
                    help="CAN bitrate (default: 1000000)")
    ap.add_argument("-m", "--mds", type=str, default="1,2,3,4",
                    help="Active MD IDs, comma-separated (default: 1,2,3,4)")

    args = ap.parse_args()

    active_mds = []
    for s in args.mds.split(","):
        s = s.strip()
        if s:
            md = int(s)
            if 1 <= md <= 4:
                active_mds.append(md)
            else:
                sys.exit(f"Error: MD ID must be 1-4, got {md}")
    if not active_mds:
        sys.exit("Error: no active MDs specified")

    md_str = ",".join(str(m) for m in active_mds)
    print(f"Active MDs: {md_str}")
    for md in active_mds:
        print(f"  MD{md}: TX=0x{0x100+md:03X}  RX=0x{0x200+md:03X}")

    try:
        bus = can.Bus(interface=args.interface, channel=args.channel, bitrate=args.bitrate)
    except Exception as e:
        sys.exit(f"Error opening CAN bus: {e}")

    try:
        cmd_interactive(bus, active_mds)
    finally:
        bus.shutdown()


if __name__ == "__main__":
    main()
