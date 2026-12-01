"""Static standby power budget, not SPICE or measured hardware performance.

Run with stdlib: python3 simulate_standby.py
Plot: uv run --with matplotlib python simulate_standby.py --plot
All model currents are uA, powers are uW, voltages are V. See assumptions.md.
"""

import argparse
import csv
import json
import math
from pathlib import Path


CASES = {
    "low": dict(main_no_led=50, led_vf=3.0, modified_main=5, eta=0.95,
                buck_on=10, buck_off=1, protection=0.1, extension=0.1,
                rtc=0.045, ldo=5, control=0.1, isolation=0.02),
    "base": dict(main_no_led=80, led_vf=2.7, modified_main=6, eta=0.85,
                 buck_on=12, buck_off=2, protection=1, extension=0.5,
                 rtc=0.05, ldo=5, control=0.5, isolation=0.2),
    "high": dict(main_no_led=150, led_vf=2.4, modified_main=12, eta=0.65,
                 buck_on=20, buck_off=5, protection=5, extension=3,
                 rtc=0.4, ldo=15, control=4, isolation=2),
}
MODES = {
    "A_stock": "A 主基板そのまま・CN1給電",
    "A_no_led": "A 電源LEDのみ除去",
    "A_modified": "A 省電力改造済みの参考ケース",
    "B_rtc_off": "B 外付けRTC・本体全体OFF",
}
MAIN_V = 3.7
RTC_V = 3.3
LED_OHM = 4700
FB_BOTTOM_OHM = 102000
RTC_PRELOAD_OHM = 316000  # >=10 uA at 3.3 V, allowing voltage/resistor tolerance.


def breakdown(mode, c, battery_v=12.0, bms_ua=0.0):
    """Return battery-side uA by contribution; eta excludes separately added IQ."""
    if (mode not in MODES or not math.isfinite(battery_v) or battery_v <= 0
            or not math.isfinite(bms_ua) or bms_ua < 0):
        raise ValueError("Invalid mode, battery voltage, or BMS current")
    if not 0 < c["eta"] <= 1 or any(v < 0 for v in c.values()):
        raise ValueError("Invalid model parameters")
    b = {"common_protection": c["protection"],
         "off_5v_converter": c["buck_off"], "bms": bms_ua}
    if mode.startswith("A_"):
        main = c["modified_main"] if mode == "A_modified" else c["main_no_led"]
        led = max(0.0, MAIN_V - c["led_vf"]) / LED_OHM * 1e6
        factor = MAIN_V / (battery_v * c["eta"])
        b.update(main_without_led=main * factor,
                 power_led=led * factor if mode == "A_stock" else 0,
                 on_3v7_converter=c["buck_on"],
                 feedback_divider=(0.8 / FB_BOTTOM_OHM * 1e6) * factor,
                 extension_residual=c["extension"] * factor)
    else:
        # LDO input current equals output current + regulator ground current.
        # Do NOT multiply output current by 3.3/12 as if this were a buck.
        b.update(rtc=c["rtc"], rtc_ldo=c["ldo"],
                 preload=RTC_V / RTC_PRELOAD_OHM * 1e6,
                 wake_hold_control=c["control"], io_isolation=c["isolation"])
    return b


def metrics(mode, c, battery_v=12, bms_ua=0):
    contributions = breakdown(mode, c, battery_v, bms_ua)
    current = sum(contributions.values())
    power = current * battery_v
    return dict(current_ua=current, power_mw=power / 1000,
                charge_30d_mah=current * 720 / 1000,
                energy_30d_wh=power * 720 / 1e6,
                charge_365d_ah=current * 8760 / 1e6,
                battery20ah_30d_percent=current * 720 / 1e6 / 20 * 100,
                breakdown_battery_ua=contributions)


def self_check():
    zero = {k: 0 for k in CASES["base"]}
    zero.update(main_no_led=100, eta=1, led_vf=MAIN_V)
    b = breakdown("A_stock", zero)
    assert math.isclose(b["main_without_led"] * 12, MAIN_V * 100)
    b = breakdown("B_rtc_off", zero)
    assert math.isclose(b["preload"], RTC_V / RTC_PRELOAD_OHM * 1e6)
    assert RTC_V * .98 / (RTC_PRELOAD_OHM * 1.01) * 1e6 >= 10
    for mode in MODES:
        m0 = metrics(mode, CASES["base"])
        m1 = metrics(mode, CASES["base"], bms_ua=100)
        assert math.isclose(m1["power_mw"] - m0["power_mw"], 1.2)
        assert math.isclose(m0["charge_365d_ah"], m0["current_ua"] * .00876)
    assert (metrics("A_stock", CASES["base"])["power_mw"]
            > metrics("A_no_led", CASES["base"])["power_mw"]
            > metrics("A_modified", CASES["base"])["power_mw"])
    # Zero MCU load still leaves converter IQ / divider / off-rail overhead.
    zero["main_no_led"] = 0
    assert sum(breakdown("A_stock", zero).values()) > 0


def plot(out, results, battery_v, bms_ua):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager

    fonts = {f.name for f in font_manager.fontManager.ttflist}
    for name in ("Hiragino Sans", "Hiragino Kaku Gothic ProN", "Arial Unicode MS"):
        if name in fonts:
            plt.rcParams["font.family"] = name
            break
    plt.rcParams.update({"font.size": 11, "axes.spines.top": False,
                         "axes.spines.right": False, "axes.unicode_minus": False})
    fig, (ax, bx) = plt.subplots(1, 2, figsize=(13.2, 4.9), gridspec_kw={"width_ratios": [1.08, 1]})
    for i, mode in enumerate(MODES):
        vals = [results[mode][x]["power_mw"] for x in ("low", "base", "high")]
        ax.barh(i, vals[1], color="#d7d7d7" if i < 3 else "#565656", edgecolor="black", height=.54)
        ax.errorbar(vals[1], i, xerr=[[vals[1]-vals[0]], [vals[2]-vals[1]]],
                    fmt="none", color="black", capsize=5)
        ax.text(vals[2]+.06, i, f'{vals[1]:.3f}', va="center", fontsize=11)
    ax.set_yticks(range(4), ["A そのまま", "A LED除去", "A 省電力改造", "B 外付けRTC"])
    ax.invert_yaxis()
    ax.set_xlim(0, max(results[m]["high"]["power_mw"] for m in MODES)*1.18)
    ax.set_xlabel("電池側の待機電力 [mW]")
    ax.set_title("棒：基準ケース／線：仮定を変えた計算範囲", fontsize=11)
    ax.grid(axis="x", alpha=.2)
    ax.set_axisbelow(True)
    x = list(range(0, 301, 5))
    for mode, style, label in [("A_stock", "-", "A そのまま"),
                               ("A_no_led", "--", "A LED除去"),
                               ("B_rtc_off", "-.", "B 外付けRTC")]:
        y = [metrics(mode, CASES["base"], battery_v, v)["power_mw"] for v in x]
        bx.plot(x, y, style, label=label, color="black", linewidth=1.7)
    bx.set_xlabel("仮定する電池BMSの消費電流 [µA]")
    bx.set_ylabel("BMS込みの待機電力 [mW]")
    bx.set_title("BMSの消費が大きいと、削減率は小さくなる", fontsize=11)
    bx.set_xlim(0, 300)
    bx.set_ylim(bottom=0)
    bx.grid(alpha=.2)
    bx.legend(frameon=False)
    fig.suptitle(f"Spresense 待機電力の静的モデル · {battery_v:g} V入力", fontsize=15)
    fig.text(.5, .015, "実測・SPICE結果ではありません。範囲は保証値・信頼区間ではありません。左図BMS = "
             f"{bms_ua:g} µA。BはRTC電源の最小負荷対策を含みます。", ha="center", fontsize=10)
    fig.tight_layout(rect=[0, .045, 1, .93])
    fig.savefig(out / "standby-comparison.png", dpi=180)
    fig.savefig(out / "standby-comparison.svg")
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--battery-voltage", type=float, default=12)
    parser.add_argument("--bms-ua", type=float, default=0)
    parser.add_argument("--plot", action="store_true")
    parser.add_argument("--output-dir", type=Path, default=Path(__file__).resolve().parent)
    args = parser.parse_args()
    if (not 9 <= args.battery_voltage <= 16 or not math.isfinite(args.bms_ua)
            or args.bms_ua < 0):
        parser.error("Battery range is 9–16 V; BMS current must be nonnegative")
    self_check()
    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    results = {m: {k: metrics(m, c, args.battery_voltage, args.bms_ua)
                   for k, c in CASES.items()} for m in MODES}
    (out / "results.json").write_text(json.dumps(dict(
        model="static engineering scenarios, not measured or statistical confidence bounds",
        battery_voltage=args.battery_voltage, bms_ua=args.bms_ua,
        cases=CASES, constants=dict(main_v=MAIN_V, rtc_v=RTC_V, led_ohm=LED_OHM,
        feedback_bottom_ohm=FB_BOTTOM_OHM, rtc_preload_ohm=RTC_PRELOAD_OHM),
        results=results), ensure_ascii=False, indent=2) + "\n")
    with (out / "results.csv").open("w", encoding="utf-8-sig", newline="") as f:
        columns = ["scenario", "case", "current_ua", "power_mw", "charge_30d_mah",
                   "energy_30d_wh", "charge_365d_ah", "battery20ah_30d_percent"]
        w = csv.DictWriter(f, fieldnames=columns)
        w.writeheader()
        for m, cases in results.items():
            for c, values in cases.items():
                w.writerow(dict(scenario=m, case=c, **{k:values[k] for k in columns[2:]}))
    table = ["| ケース | 電池側電流 [µA] | 待機電力 [mW] | 計算範囲 [mW] | 30日待機 [mAh] | 365日待機 [Ah] |",
             "| --- | ---: | ---: | ---: | ---: | ---: |"]
    for m, label in MODES.items():
        r, lo, hi = (results[m][x] for x in ("base", "low", "high"))
        table.append(f"| {label} | {r['current_ua']:.1f} | {r['power_mw']:.3f} | "
                     f"{lo['power_mw']:.3f}–{hi['power_mw']:.3f} | {r['charge_30d_mah']:.1f} | {r['charge_365d_ah']:.3f} |")
    (out / "table.md").write_text("\n".join(table) + "\n")
    # Include a supply-voltage sensitivity table without silently varying assumptions.
    with (out / "voltage-sweep.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f); w.writerow(["battery_v", "scenario", "current_ua", "power_mw"])
        for v in (9, 10, 11, 12, 12.8, 13, 14, 14.6, 15, 16):
            for m in MODES:
                r = metrics(m, CASES["base"], v, args.bms_ua)
                w.writerow([v, m, r["current_ua"], r["power_mw"]])
    if args.plot:
        plot(out, results, args.battery_voltage, args.bms_ua)
    print("Self-check: PASS")
    print("\n".join(table))


if __name__ == "__main__":
    main()
