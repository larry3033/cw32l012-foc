"""On-board post-flash verification over SWD (runs inside the 5 s SWD window).

Reads the math self-test globals, ADC calibration/sampling counters and the
internal FOC state after a reset, then triggers the passive probe path.
Does NOT start PWM.
"""
import struct
import time
import os

from pyocd.core.helpers import ConnectHelper
from elftools.elf.elffile import ELFFile

OPTIONS = {
    "pack": ["pack/WHXY.CW32L012_DFP.1.0.2.pack"],
    "target_override": "cw32l012c8",
    "connect_mode": "halt",
    "frequency": 1_000_000,
}

# Fallback symbol addresses (GCC 15.2.1 build). Normally resolved from the ELF.
ADDR = {
    "g_math_sin": 0x2000024C,
    "g_math_cos": 0x20000248,
    "g_math_atan2": 0x20000244,
    "g_math_sqrt": 0x20000240,
    "g_probe_request": 0x200000B0,
    "g_probe_ia": 0x200000AC,
    "g_probe_ib": 0x200000A8,
    "g_probe_raw_a": 0x200000A2,
    "g_probe_raw_b": 0x200000A0,
    "g_probe_bdtr": 0x200000A4,
    "g_dbg_start": 0x200000C0,
    "g_dbg_fault": 0x200000B8,
    "g_start_request": 0x200001FC,
    "g_cyc_step": 0x20000088,
    "g_cyc_svpwm": 0x2000008C,
    "g_cyc_pi": 0x20000090,
    "g_cyc_park": 0x20000094,
    "g_cyc_switch": 0x20000098,
    "s_dt": 0x2000009C,
    "g_hfi_dbg_win": 0x20000000,
    "g_hfi_dbg_rst_ref": 0x20000000,
    "g_hfi_dbg_rst_clip": 0x20000000,
    "g_hfi_dbg_capfail": 0x20000000,
    "g_hfi_dbg_lockfail": 0x20000000,
    "g_hfi_dbg_checkfail": 0x20000000,
    "g_hfi_dbg_err": 0x20000000,
    "g_hfi_dbg_th": 0x20000000,
    "g_hfi_dbg_pred": 0x20000000,
    "g_hfi_dbg_cap_err": 0x20000000,
    "g_flux_vdc_a": 0x20000000,
    "g_flux_vdc_b": 0x20000000,
    "g_flux_phase_err": 0x20000000,
    "g_cal_enable": 0x20000000,
    "g_cal_done": 0x20000000,
    "g_cal_count": 0x20000000,
    "g_cal_vd": 0x20000000,
    "g_cal_vq": 0x20000000,
    "g_cal_id": 0x20000000,
    "g_cal_iq": 0x20000000,
    "g_cal_omega": 0x20000000,
    "s_ia_off_q8": 0x200000D0,
    "s_ib_off_q8": 0x200000CC,
    "s_adc_calibrated": 0x200000E8,
    "s_adc_bad_ms": 0x200000E9,
    "s_adc_good_ms": 0x200000EA,
    "s_adc_eos_per_ms": 0x200000EB,
    "s_adc_eos": 0x200000F0,
    "s_foc": 0x200000F8,
}


def load_symbols(elf_path):
    """Resolve the watched symbols from the linked ELF so layout changes are tracked."""
    if not os.path.exists(elf_path):
        print(f"warning: {elf_path} not found, using fallback addresses")
        return
    with open(elf_path, "rb") as f:
        elf = ELFFile(f)
        symtab = elf.get_section_by_name(".symtab")
        if symtab is None:
            return
        found = {}
        for sym in symtab.iter_symbols():
            if sym.name in ADDR and sym["st_value"]:
                found[sym.name] = sym["st_value"]
        missing = [k for k in ADDR if k not in found]
        if missing:
            raise RuntimeError(f"symbols missing from {elf_path}: {missing}")
        ADDR.update(found)

# foc_t offsets (user/src/foc.c)
FOC_OFF = {
    "ia": 0,
    "ib": 4,
    "ic": 8,
    "vbus": 36,
    "theta": 64,
    "omega": 68,
    "hfi_conf": 104,
    "flux_mag": 148,
    "target_rpm": 216,
    "tick": 248,
    "state": 264,
    "fault": 265,
    "observer_ok": 266,
}

STATE_NAMES = ["IDLE", "ALIGN", "IF_RAMP", "BLEND", "RUN", "FAULT",
               "HFI_CHECK", "HFI_RUN"]
FAULT_NAMES = ["NONE", "OVERCURRENT", "VBUS", "FLUX_LOST", "STARTUP_TIMEOUT",
               "ADC_INIT", "ADC_TIMING", "ADC_RANGE", "BOARD"]


def f32(target, addr):
    return struct.unpack("<f", struct.pack("<I", target.read32(addr)))[0]


def u32(target, addr):
    return target.read32(addr)


def u8(target, addr):
    return target.read8(addr)


def dump(target, label):
    print(f"\n--- {label} ---")
    sin = f32(target, ADDR["g_math_sin"])
    cos = f32(target, ADDR["g_math_cos"])
    atan2 = f32(target, ADDR["g_math_atan2"])
    sqrt = f32(target, ADDR["g_math_sqrt"])
    print(f"math: sin={sin:.4f} cos={cos:.4f} atan2={atan2:.4f} sqrt={sqrt:.4f}")
    print(f"adc: calibrated={u8(target, ADDR['s_adc_calibrated'])} "
          f"eos/ms={u8(target, ADDR['s_adc_eos_per_ms'])} "
          f"good_ms={u8(target, ADDR['s_adc_good_ms'])} "
          f"bad_ms={u8(target, ADDR['s_adc_bad_ms'])} "
          f"eos={u32(target, ADDR['s_adc_eos'])}")
    print(f"offsets: ia_off={target.read32(ADDR['s_ia_off_q8']) / 256.0:.1f} "
          f"ib_off={target.read32(ADDR['s_ib_off_q8']) / 256.0:.1f}")
    base = ADDR["s_foc"]
    state = u8(target, base + FOC_OFF["state"])
    fault = u8(target, base + FOC_OFF["fault"])
    print(f"foc: state={state}({STATE_NAMES[state] if state < 8 else '?'}) "
          f"fault={fault}({FAULT_NAMES[fault] if fault < 9 else '?'}) "
          f"obs_ok={u8(target, base + FOC_OFF['observer_ok'])} "
          f"tick={u32(target, base + FOC_OFF['tick'])}")
    print(f"foc: vbus={f32(target, base + FOC_OFF['vbus']):.2f}V "
          f"ia={f32(target, base + FOC_OFF['ia']) * 1000:.1f}mA "
          f"ib={f32(target, base + FOC_OFF['ib']) * 1000:.1f}mA "
          f"target={f32(target, base + FOC_OFF['target_rpm']):.1f}rpm")
    print(f"dbg: start={u32(target, ADDR['g_dbg_start'])} "
          f"fault={u32(target, ADDR['g_dbg_fault'])}")


def main():
    project_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    load_symbols(os.path.join(project_dir, "build", "gcc", "foc_test.elf"))
    t0 = time.monotonic()
    with ConnectHelper.session_with_chosen_probe(options=OPTIONS) as session:
        target = session.target
        print(f"target={target.part_number} probe attached at t={time.monotonic()-t0:.2f}s")
        target.reset_and_halt()
        target.resume()
        # Sample early, then once the firmware is fully initialised.
        for delay, label in ((0.6, "t=0.6s"), (1.5, "t=1.5s"), (3.0, "t=3.0s")):
            while time.monotonic() - t0 < delay:
                time.sleep(0.02)
            dump(target, label)

        # Passive probe: ask the firmware to latch the latest current samples.
        target.write32(ADDR["g_probe_request"], 1)
        time.sleep(0.15)
        print("\n--- passive probe (PWM off) ---")
        print(f"probe: ia={f32(target, ADDR['g_probe_ia']) * 1000:.1f}mA "
              f"ib={f32(target, ADDR['g_probe_ib']) * 1000:.1f}mA "
              f"raw_a={target.read16(ADDR['g_probe_raw_a'])} "
              f"raw_b={target.read16(ADDR['g_probe_raw_b'])} "
              f"bdtr=0x{u32(target, ADDR['g_probe_bdtr']):08X}")
        print(f"elapsed={time.monotonic()-t0:.2f}s (SWD must stay inside ~5 s)")


if __name__ == "__main__":
    main()
