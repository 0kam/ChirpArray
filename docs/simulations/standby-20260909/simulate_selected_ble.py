"""Selected B + MDBT42Q + LT8606 standby budget, not circuit/RF simulation.

Run from any directory with Python 3; no external dependencies.
Historical A/B comparison files remain unchanged.
"""

import csv
import math
from pathlib import Path

from simulate_ble_standby import radio_current

ROOT = Path(__file__).resolve().parents[3]
OUT = Path(__file__).resolve().parent
VOUT = 3.3  # Budget uses rounded rail; feedback calculation is separately shown.
FB_TOP = 1_000_000
FB_BOTTOM = 309_000
FB_REF = .778
FB_VOUT = FB_REF * (1 + FB_TOP / FB_BOTTOM)
FB_UA = FB_VOUT / (FB_TOP + FB_BOTTOM) * 1e6

# Values below are mixed datasheet values and engineering allowances.
# The stress scenario is sensitivity analysis, NOT a guaranteed worst-case bound.
CASES = {
    "base": dict(radio="base", eta=.85, protection=1, main_off=2, buck_iq=1.7,
                 input_margin=2, latch=.9, supervisor=.15, rtc=.05,
                 translator=1.5, output_margin=.5),
    "stress": dict(radio="high", eta=.65, protection=10, main_off=5, buck_iq=12,
                   input_margin=5, latch=.9, supervisor=.5, rtc=.1,
                   translator=3, output_margin=3),
}


def budget(interval_s, battery_v=12, case="base"):
    if not math.isfinite(battery_v) or not 9 <= battery_v <= 16:
        raise ValueError("Battery voltage must be within design range 9..16 V")
    cfg = CASES[case]
    ble_ua = radio_current(interval_s, cfg["radio"])
    # Nominal clamp only; low-current zener knee remains an uncertainty.
    gate_clamp_ua = max(battery_v - 12, 0) / 1_000_000 * 1e6
    input_ua = gate_clamp_ua + sum(cfg[k] for k in ("protection", "main_off", "buck_iq", "input_margin"))
    output_ua = ble_ua + FB_UA + sum(cfg[k] for k in (
        "latch", "supervisor", "rtc", "translator", "output_margin"))
    power_mw = (battery_v * input_ua + VOUT * output_ua / cfg["eta"]) / 1000
    return dict(case=case, battery_v=battery_v, advertising_interval_s=interval_s,
                ble_ua=ble_ua, gate_clamp_ua=gate_clamp_ua,
                input_overhead_ua=input_ua, aon_output_ua=output_ua,
                power_mw=power_mw, battery_ua=power_mw * 1000 / battery_v,
                energy_wh_per_30d=power_mw * 24 * 30 / 1000)


def self_check():
    assert math.isclose(FB_VOUT, 3.295799352750809)
    assert math.isclose(FB_UA, FB_REF / FB_BOTTOM * 1e6)
    a, b = budget(1), budget(2)
    # Doubling the interval halves event charge per second; fixed loads cancel.
    assert math.isclose(a["power_mw"] - b["power_mw"], 3.3 * 6 / .85 / 1000)
    assert a["input_overhead_ua"] == 6.7
    assert budget(1, 16)["gate_clamp_ua"] == 4
    assert math.isclose(budget(1, 16)["input_overhead_ua"], 10.7)
    assert budget(1, case="stress")["power_mw"] > a["power_mw"]
    assert math.isclose(a["battery_ua"] * 12 / 1000, a["power_mw"])
    for interval, voltage in [(0, 12), (float("nan"), 12), (1, 8), (1, float("inf"))]:
        try:
            budget(interval, voltage)
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid model input accepted")


def main():
    self_check()
    rows = [budget(t, v, c) for c in CASES for v in (9, 12, 14.6, 16) for t in (.1, 1, 2)]
    with (OUT / "selected-ble-results.csv").open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    table = ["| 広告間隔 | 基準電力 | 12 V入力電流 | 大きめの仮定での電力 |",
             "| --- | ---: | ---: | ---: |"]
    for t in (.1, 1, 2):
        a, b = budget(t), budget(t, case="stress")
        table.append(f'| {t:g}秒 | {a["power_mw"]:.3f} mW | {a["battery_ua"]:.2f} µA | {b["power_mw"]:.3f} mW |')
    report = """# 選定したBLE・電源回路の待機電力

2026-09-09。B案＋MDBT42Q-512KV2＋LT8606の**静的電力収支モデル**。実測、SPICE、Nordic OPPによる無線イベント計算ではない。部品の代表値・一部上限値・設計上の割当を組み合わせており、完成品の保証値ではない。

前提：12 V入力、主電源OFF、USB・SWD未接続、BLE未接続で接続可能広告を継続。基本広告間隔1秒。設定操作や接続維持中の平均電力は含めない。

TABLE

1秒の基準は約0.161 mW、12 V換算約13.4 µA。30日間の電子回路の待機エネルギーは約0.116 Wh。電池BMS・自己放電、録音と起動、SD確認、接続・再送、Flashへの保存を含まないため、電池寿命の日数へ直接換算しない。初版の室温測定目標は、同条件で25 µA以下（0.3 mW以下）とする。

## 基準モデルの内訳

| 項目 | 入力側 µA | 3.3 V側 µA | 根拠と扱い |
| --- | ---: | ---: | --- |
| 逆接保護・TVS等の漏れ余裕 | 1 | — | 選定素子の仮の割当。高温特性・ツェナー低電流域は未計算 |
| D102＋R103のクランプ電流 | 0 | — | max(Vin−12 V, 0)/1 MΩの公称近似。16 Vでは4 µA追加 |
| 停止中TPS62932 | 2 | — | 既存比較と同じ停止電流の割当 |
| LT8606非スイッチングIQ | 1.7 | — | メーカー代表値 |
| 充電維持・その他入力余裕 | 2 | — | 固定IQ以外の仮の割当 |
| LT8606帰還抵抗 | — | FB_CURRENT | 1 MΩ＋309 kΩ、基準0.778 Vから計算 |
| MDBT42Q、広告1秒 | — | 15 | idle 3 µA＋広告イベント12 µC/1秒という仮定 |
| 電源保持SN74AUP1G74 | — | 0.9 | ICC上限値を予算として使用 |
| TPS3839 | — | 0.15 | メーカー代表値 |
| RV-3028 | — | 0.05 | RTC保持の設計値、通信時を除く |
| TXU0202 | — | 1.5 | VCCB=0、VCCA=5.5 V試験条件の−40〜85℃上限を使用 |
| その他出力側余裕 | — | 0.5 | GPIO・放電MOSゲート等の漏れ用の仮の割当 |

`I_clamp[µA] = max(Vin − 12, 0)`（R103=1 MΩ、公称12 Vクランプ近似）

`P[mW] = Vin × (6.7 + I_clamp) / 1000 + 3.3 × (I_BLE + I_FB + 3.1) / η / 1000`

ここで電流はµA、η=0.85は**IQを別に加算したうえでの負荷電力の変換効率の仮定**。データシートの無負荷総入力電流2.5〜3 µAをさらに加算しない。非スイッチングIQ、帰還負荷、維持動作の割当を分け、実測後に置き換える。極軽負荷でこのηになることは未確認。

「大きめの仮定」はη=0.65、入力側は保護10＋停止中5＋LT8606 IQ12＋余裕5=32 µAに同じI_clampを加算、BLEはidle 6 µA＋24 µC/イベント。出力側は帰還分＋保持0.9＋監視0.5＋RTC0.1＋変換3＋余裕3 µAとした感度分析。全素子・温度・基板漏れを網羅した最大値ではなく、この範囲内になる保証もない。

## 成立条件と測定

- UART OE=LOW、BLE TX=LOW、BLE UART停止、RTC割込み解除、CLKOUT停止、不要なGPIOプルとLEDなし。
- U17のDATA/CLKはパルス後LOW。MAIN_RUN=0なのでU101 ENの100 kΩにも電流が流れない。ON時にはこのプルダウンが約33 µAを消費するが待機表には含めない。
- Q1/Q2の放電で1V8_IOが100 mV未満になること。USB接続や外部信号による逆給電があれば条件不成立。
- DC-DCがBurst Mode、nRF内部DC-DCと外付けLF水晶が動作していること。設定失敗・RC発振の校正・追加ログ等の消費は表に含めない。
- 9/12/14.6/16 VでAON単体とシステム全体を測る。電池入力保護の漏れ、5 V停止電流、広告前後の波形を分ける。高温・結露による基板漏れも別に評価する。

再計算：`python3 docs/simulations/standby-20260909/simulate_selected_ble.py`。生成元は[スクリプト](../../docs/simulations/standby-20260909/simulate_selected_ble.py)、全24条件は[CSV](../../docs/simulations/standby-20260909/selected-ble-results.csv)。電圧掃引にはD102の公称クランプ電流を追加した。BZT52H-C12の12 V規格はµA域の保証ではなく、実際の膝電圧・漏れで12 V以下にも電流が流れる。その他は固定仮定であり、温度依存の物理モデルではない。

出典：[LT8606](https://www.analog.com/media/en/technical-documentation/data-sheets/lt8606-8606b.pdf)、[TPS62932](https://www.ti.com/lit/ds/symlink/tps62932.pdf)、[SN74AUP1G74](https://www.ti.com/lit/ds/symlink/sn74aup1g74.pdf)、[TPS3839](https://www.ti.com/lit/ds/symlink/tps3839.pdf)、[TXU0202](https://www.ti.com/lit/ds/symlink/txu0202.pdf)。BLEの電荷仮定は[以前の比較](../../docs/spresense-ble-power-review-20260909.md)と同じ。
""".replace("TABLE", "\n".join(table)).replace("FB_CURRENT", f"{FB_UA:.3f}")
    # Keep summary numbers derived from this model, not manually rounded constants.
    base = budget(1)
    report = report.replace("約0.161 mW", f'約{base["power_mw"]:.3f} mW')
    report = report.replace("約13.4 µA", f'約{base["battery_ua"]:.1f} µA')
    report = report.replace("約0.116 Wh", f'約{base["energy_wh_per_30d"]:.3f} Wh')
    (ROOT / "hardware/rev-a/power-control-budget.md").write_text(report, encoding="utf-8")
    print("\n".join(table))
    print("Self-check passed; generated selected-ble-results.csv and power-control-budget.md")


if __name__ == "__main__":
    main()
