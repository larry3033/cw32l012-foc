"""Bench run of the HFI build over SWD (PWLink/CMSIS-DAP).

Resets the target, sets the mechanical speed target, triggers the SWD start
hook and samples the FOC structure. By default the motor is stopped by reset
at the end; pass --keep to leave it running (reset exits, PWM stays off).
"""
import argparse
import os
import struct
import sys
import time

from pyocd.core.helpers import ConnectHelper

import onboard_check as oc

OPTIONS = {
    "pack": ["pack/WHXY.CW32L012_DFP.1.0.2.pack"],
    "target_override": "cw32l012c8",
    "connect_mode": "halt",
    "frequency": 1_000_000,
}

# foc_t byte offsets (user/src/foc.c)
FOC = {
    "ia": 0, "ib": 4, "ic": 8, "id": 28, "iq": 32, "vbus": 36,
    "vd": 40, "vq": 44,
    "theta": 64, "omega": 68, "theta_hfi": 84, "omega_hfi": 92,
    "hfi_conf": 104, "hfi_scale": 108, "hfi_samples": 124,
    "hfi_settle_windows": 128, "hfi_lock_windows": 129, "hfi_has_axis": 130,
    "hfi_ref_valid": 131,
    "flux_mag": 148, "emag": 152, "theta_flux": 132, "omega_flux": 136,
    "flux_a": 140, "flux_b": 144, "emf_a": 156, "emf_b": 160,
    "theta_src": 176, "omega_src": 180,
    "va_prev": 228, "vb_prev": 232,
    "blend_committed": 204, "omega_ref_ramp": 220,
    "flux_v_clipped": 172,
    "id_ref": 208, "iq_ref": 212, "target_rpm": 216, "omega_ref_ramp": 220,
    "pwm_clipped": 244, "tick": 248, "state_tick": 252, "loss_tick": 256,
    "state": 264, "fault": 265, "observer_ok": 266,
}
STATE_NAMES = ["IDLE", "ALIGN", "IF_RAMP", "BLEND", "RUN", "FAULT",
               "HFI_CHECK", "HFI_RUN"]
FAULT_NAMES = ["NONE", "OVERCURRENT", "VBUS", "FLUX_LOST", "STARTUP_TIMEOUT",
               "ADC_INIT", "ADC_TIMING", "ADC_RANGE", "BOARD"]
POLE_PAIRS = 7


def rd32(target, addr):
    return struct.unpack("<I", target.read_memory_block32(addr, 1).tobytes())[0]


def rd_float(buf, off):
    return struct.unpack_from("<f", buf, off)[0]


def rd_u32(buf, off):
    return struct.unpack_from("<I", buf, off)[0]


def snapshot(target, base):
    words = target.read_memory_block32(base, 67)
    raw = struct.pack("<67I", *words)
    byte_fields = (124, 128, 129, 130, 131, 172, 204, 244, 264, 265, 266)
    u32_fields = (248, 252, 256)
    s = {k: rd_float(raw, v) for k, v in FOC.items()
         if v not in byte_fields and v not in u32_fields}
    for k in ("hfi_samples", "tick", "state_tick", "loss_tick"):
        s[k] = rd_u32(raw, FOC[k])
    for k in ("hfi_settle_windows", "hfi_lock_windows", "hfi_has_axis",
              "hfi_ref_valid", "flux_v_clipped", "pwm_clipped",
              "blend_committed", "state", "fault", "observer_ok"):
        s[k] = raw[FOC[k]]
    s["dt_us"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["s_dt"])), 0) * 1e6
    s["cyc_step"] = target.read32(oc.ADDR["g_cyc_step"])
    for k in ("g_hfi_dbg_win", "g_hfi_dbg_rst_ref", "g_hfi_dbg_rst_clip",
              "g_hfi_dbg_capfail", "g_hfi_dbg_lockfail", "g_hfi_dbg_checkfail"):
        s[k] = target.read32(oc.ADDR[k])
    s["g_hfi_dbg_err"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["g_hfi_dbg_err"])), 0)
    s["g_hfi_dbg_cap_err"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["g_hfi_dbg_cap_err"])), 0)
    s["g_flux_vdc_a"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["g_flux_vdc_a"])), 0)
    s["g_flux_vdc_b"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["g_flux_vdc_b"])), 0)
    s["g_flux_phase_err"] = rd_float(struct.pack("<I", target.read32(oc.ADDR["g_flux_phase_err"])), 0)
    return s


def fmt(s):
    st = s["state"]
    fl = s["fault"]
    ehz = s["omega"] / 6.283185307
    rpm = ehz * 60.0 / POLE_PAIRS
    return (f"st={st}({STATE_NAMES[st] if st < 8 else '?'}) "
            f"flt={fl}({FAULT_NAMES[fl] if fl < 9 else '?'}) "
            f"ok={s['observer_ok']} lock={s['hfi_lock_windows']}/{s['hfi_settle_windows']} "
            f"conf={s['hfi_conf'] * 1000:.1f}mA scale={s['hfi_scale']:.2f} "
            f"ref={s['hfi_ref_valid']} clip={s['flux_v_clipped']}/{s['pwm_clipped']} "
            f"loss={s['loss_tick']} "
            f"th={s['theta'] * 57.2958:.0f}deg th_hfi={s['theta_hfi'] * 57.2958:.0f}deg "
            f"rpm_cmd={s['target_rpm']:.0f} rpm_est={rpm:.1f} "
            f"omega_hfi={s['omega_hfi'] / 6.283185307:.1f}Hz "
            f"vbus={s['vbus']:.2f}V ia={s['ia'] * 1000:.0f}mA "
            f"ib={s['ib'] * 1000:.0f}mA id={s['id'] * 1000:.0f}mA "
            f"iq={s['iq'] * 1000:.0f}mA idref={s['id_ref'] * 1000:.0f}mA "
            f"iqref={s['iq_ref'] * 1000:.0f}mA psi={s['flux_mag'] * 1e6:.0f}uWb "
            f"vd={s['vd']:.2f}vq={s['vq']:.2f} "
            f"tf={s['theta_flux'] * 57.2958:.0f}deg "
            f"wf={s['omega_flux'] / 6.283185307:.1f}Hz "
            f"emag={s['emag'] * 1000:.0f}mV "
            f"fa={s['flux_a'] * 1000:.0f}fb={s['flux_b'] * 1000:.0f}mWb "
            f"va={s['va_prev']:.2f}vb={s['vb_prev']:.2f}V "
            f"ea={s['emf_a'] * 1000:.0f}eb={s['emf_b'] * 1000:.0f}mV "
            f"vdc={s['g_flux_vdc_a'] * 1000:.0f}/{s['g_flux_vdc_b'] * 1000:.0f}mV "
            f"pherr={s['g_flux_phase_err'] * 57.2958:.0f}deg "
            f"src={s['theta_src'] * 57.2958:.0f}deg/{s['omega_src'] / 6.283185307:.1f}Hz "
            f"com={s['blend_committed']} wref={s['omega_ref_ramp'] / 6.283185307:.1f}Hz "
            f"dt={s['dt_us']:.0f}us step={s['cyc_step'] / 96.0:.0f}us "
            f"tick={s['tick']} stick={s['state_tick']} "
            f"hfi[win={s['g_hfi_dbg_win']} ref={s['g_hfi_dbg_rst_ref']} "
            f"clip={s['g_hfi_dbg_rst_clip']} cap={s['g_hfi_dbg_capfail']} "
            f"lk={s['g_hfi_dbg_lockfail']} chk={s['g_hfi_dbg_checkfail']} "
            f"err={s['g_hfi_dbg_err'] * 57.2958:.0f}deg "
            f"caperr={s['g_hfi_dbg_cap_err'] * 57.2958:.0f}deg]")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rpm", type=float, default=100.0,
                    help="mechanical target RPM (default 100, stays in HFI_RUN)")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--period", type=float, default=0.2)
    ap.add_argument("--poll", type=float, default=0.02,
                    help="SWD read interval during the run; 0 disables reads until the end")
    ap.add_argument("--no-reset", action="store_true",
                    help="do not reset the target before starting")
    ap.add_argument("--keep", action="store_true",
                    help="leave the motor running when the script exits")
    args = ap.parse_args()

    project_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    oc.load_symbols(os.path.join(project_dir, "build", "gcc", "foc_test.elf"))
    base = oc.ADDR["s_foc"]

    with ConnectHelper.session_with_chosen_probe(options=OPTIONS) as session:
        target = session.target
        print(f"target={target.part_number}")

        if not args.no_reset:
            target.reset_and_halt()
            target.resume()
            time.sleep(0.6)

        before = snapshot(target, base)
        print("before: " + fmt(before))
        if before["fault"] != 0:
            print("ERROR: fault already latched, reset first")
            return 1
        if before["state"] != 0:
            print("ERROR: target is not IDLE, reset first")
            return 1

        # Set the mechanical speed target while idle.
        target.write_memory(base + FOC["target_rpm"],
                            struct.unpack("<I", struct.pack("<f", args.rpm))[0],
                            transfer_size=32)
        started = False
        for _ in range(20):
            target.write8(oc.ADDR["g_start_request"], 1)
            time.sleep(0.03)
            if target.read8(base + FOC["state"]) != 0:
                started = True
                break
            time.sleep(0.02)
        if not started:
            print("ERROR: start was refused; "
                  f"adc_cal={target.read8(oc.ADDR['s_adc_calibrated'])} "
                  f"good_ms={target.read8(oc.ADDR['s_adc_good_ms'])} "
                  f"state={target.read8(base + FOC['state'])}")
            return 1

        t0 = time.monotonic()
        if args.poll <= 0.0:
            time.sleep(args.seconds)
            s = snapshot(target, base)
            print(f"t={time.monotonic() - t0:5.2f} " + fmt(s))
            print(f"start_req={target.read8(oc.ADDR['g_start_request'])}")
            final = s
            if s["fault"] != 0:
                print(f"FAULT: {FAULT_NAMES[s['fault']]}")
            if not args.keep:
                target.reset_and_halt()
                target.resume()
                time.sleep(0.6)
                print("after stop/reset: " + fmt(snapshot(target, base)))
            return 0
        last_print = -1.0
        final = None
        while time.monotonic() - t0 < args.seconds:
            s = snapshot(target, base)
            final = s
            now = time.monotonic() - t0
            if now - last_print >= args.period:
                last_print = now
                print(f"t={now:5.2f} " + fmt(s))
            if s["fault"] != 0:
                print(f"FAULT at t={now:.2f}: {FAULT_NAMES[s['fault']]}")
                break
            time.sleep(args.poll)

        if final is not None:
            print("final: " + fmt(final))

        if args.keep:
            print("leaving target running (--keep)")
        else:
            # Reset to guarantee the bridge is off, then let it boot to IDLE.
            target.reset_and_halt()
            target.resume()
            time.sleep(0.6)
            idle = snapshot(target, base)
            print("after stop/reset: " + fmt(idle))
    return 0


if __name__ == "__main__":
    sys.exit(main())
