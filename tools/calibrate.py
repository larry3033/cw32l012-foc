"""Measure fundamental V/I in the rotating field frame for motor model calibration.

Usage: python tools/calibrate.py --rpm 100
Target must stay below the HFI-to-observer handoff speed (< 343 RPM for 7 pp).
"""
import argparse
import os
import struct
import sys
import time

from pyocd.core.helpers import ConnectHelper

import onboard_check as oc
import hfi_run as hr


def rd_f32(target, addr):
    return struct.unpack("<f", struct.pack("<I", target.read32(addr)))[0]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rpm", type=float, default=100.0)
    args = ap.parse_args()
    project_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    oc.load_symbols(os.path.join(project_dir, "build", "gcc", "foc_test.elf"))
    base = oc.ADDR["s_foc"]
    target_w = args.rpm * 7.0 * 2.0 * 3.141592653589793 / 60.0

    with ConnectHelper.session_with_chosen_probe(options=hr.OPTIONS) as session:
        target = session.target
        target.reset_and_halt()
        target.resume()
        time.sleep(0.8)
        target.write_memory(base + hr.FOC["target_rpm"],
                            struct.unpack("<I", struct.pack("<f", args.rpm))[0],
                            transfer_size=32)
        started = False
        for _ in range(20):
            target.write8(oc.ADDR["g_start_request"], 1)
            time.sleep(0.03)
            if target.read8(base + hr.FOC["state"]) != 0:
                started = True
                break
            time.sleep(0.02)
        if not started:
            print("ERROR: start refused")
            return 1
        # Wait for HFI_RUN at the target field speed.
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            state = target.read8(base + hr.FOC["state"])
            raw = target.read_memory_block32(base, 67)
            words = raw if isinstance(raw, (list, tuple)) else list(raw)
            omega = struct.unpack("<f", struct.pack("<I", words[hr.FOC["omega"] // 4]))[0]
            if state == 7 and abs(omega - target_w) < 1.0:
                break
            time.sleep(0.05)
        time.sleep(0.6)
        target.write8(oc.ADDR["g_cal_enable"], 1)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 6.0:
            if target.read8(oc.ADDR["g_cal_done"]) != 0:
                break
            time.sleep(0.01)
        done = target.read8(oc.ADDR["g_cal_done"])
        vd = rd_f32(target, oc.ADDR["g_cal_vd"])
        vq = rd_f32(target, oc.ADDR["g_cal_vq"])
        id_ = rd_f32(target, oc.ADDR["g_cal_id"])
        iq = rd_f32(target, oc.ADDR["g_cal_iq"])
        omega_c = rd_f32(target, oc.ADDR["g_cal_omega"])
        count = target.read32(oc.ADDR["g_cal_count"])
        print(f"rpm={args.rpm:.0f} done={done} count={count} "
              f"omega={omega_c / (2*3.141592653589793):.2f}Hz "
              f"vd={vd:.4f}V vq={vq:.4f}V id={id_*1000:.1f}mA iq={iq*1000:.1f}mA")
        if abs(id_) > 0.05:
            print(f"R_from_vd={vd/id_:.3f}ohm")
        target.write8(oc.ADDR["g_cal_enable"], 0)
        target.reset_and_halt()
        target.resume()
        time.sleep(0.4)
    return 0


if __name__ == "__main__":
    sys.exit(main())
