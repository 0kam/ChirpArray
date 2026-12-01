"""BLE advertising sensitivity at 12 V; engineering assumptions, not measurements.

Run: python3 docs/simulations/standby-20260909/simulate_ble_standby.py
The original RTC-only model is reused. See ../../spresense-ble-power-review-20260909.md.
"""

import csv
import math
from pathlib import Path

from simulate_standby import CASES, metrics

BATTERY_V = 12
BLE_V = 3.3
ETA = .85  # Incremental transfer efficiency, excluding separately added IQ.
AON_BUCK_IQ_UA = 4
AON_INPUT_MARGIN_UA = 2
AON_LOGIC_UA = 2  # Level conversion, wake control, intermittent sensing budget.
RTC_UA = .05
RADIO_CASES = {
    "low": (2, 6),     # idle uA, additional charge per advertising event uC
    "base": (3, 12),
    "high": (6, 24),
}


def radio_current(interval_s, case="base"):
    if not math.isfinite(interval_s) or interval_s <= 0:
        raise ValueError("Advertising interval must be positive and finite")
    idle, charge = RADIO_CASES[case]
    return idle + charge / interval_s


def powers(ble_ua):
    """mW at the battery; both A variants use the same added AON buck as B_buck."""
    if not math.isfinite(ble_ua) or ble_ua < 0:
        raise ValueError("BLE current must be nonnegative and finite")
    aon = (BATTERY_V * (AON_BUCK_IQ_UA + AON_INPUT_MARGIN_UA)
           + BLE_V * (ble_ua + AON_LOGIC_UA) / ETA) / 1000
    base = CASES["base"]
    # B replaces the old .5 + .2 uA control/isolation budget with 2 uA.
    ldo_extra = ble_ua + AON_LOGIC_UA - base["control"] - base["isolation"]
    return {
        "A_stock": metrics("A_stock", base)["power_mw"] + aon,
        "A_no_led": metrics("A_no_led", base)["power_mw"] + aon,
        "B_ldo": metrics("B_rtc_off", base)["power_mw"] + BATTERY_V * ldo_extra / 1000,
        "B_buck": BATTERY_V * (base["protection"] + base["buck_off"]) / 1000
                  + aon + BLE_V * RTC_UA / ETA / 1000,
    }


def self_check():
    assert radio_current(1) == 15
    p0, p1 = powers(0), powers(100)
    assert math.isclose(p1["B_ldo"] - p0["B_ldo"], 1.2)
    assert math.isclose(p1["B_buck"] - p0["B_buck"], .33 / ETA)
    assert math.isclose(p0["A_no_led"] - p0["B_buck"],
                        p1["A_no_led"] - p1["B_buck"])
    assert powers(radio_current(.1))["B_ldo"] > powers(radio_current(1))["B_ldo"]
    # A shared 3.3 V rail must not count B's removed LDO/preload a second time.
    assert p0["B_buck"] < metrics("B_rtc_off", CASES["base"])["power_mw"]


def main():
    self_check()
    out = Path(__file__).resolve().parent
    rows = []
    table = ["| 接続待受の広告間隔 | BLE側平均電流の仮定 | A 主基板そのまま | A LED除去 | B 従来LDO | B 常時電源を降圧DC-DCへ変更 |",
             "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for interval in (5, 2, 1, .1):
        for case in RADIO_CASES:
            current = radio_current(interval, case)
            rows.append(dict(interval_s=interval, radio_case=case, ble_ua=current,
                             **{k+"_mw": v for k, v in powers(current).items()}))
        p = powers(radio_current(interval))
        table.append(f"| {interval:g}秒 | {radio_current(interval):g} µA | "
                     + " | ".join(f"{v:.3f} mW" for v in p.values()) + " |")
    with (out / "ble-results.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    (out / "ble-table.md").write_text("\n".join(table) + "\n")
    print("Self-check: PASS")
    print("\n".join(table))


if __name__ == "__main__":
    main()
