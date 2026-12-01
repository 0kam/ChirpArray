# A16のBLE書き込み接続

2026-09-24。J5を専用ポゴパッドからHarwin M50-3600542へ変更する。これは基板側の接続経路の修正であり、BLEファーム完成・書き込み実証を意味しない。

## 接続

J5は2列×5、1.27 mm。基板上面の1番マークを基準に、左列が1/3/5/7/9、右列が2/4/6/8/10。

| ピン | 接続 |
|---|---|
| 1 | 3V3_AON / VTREF（電圧参照） |
| 2 | SWDIO |
| 3、5、9 | GND |
| 4 | SWCLK |
| 6 | NC / SWO未使用 |
| 7 | NC。ただし金属ピンは存在する |
| 8 | NC / TDI未使用 |
| 10 | BLE_RESET_N |

PWR12から給電し、VTREFはプローブが検出する。プローブの給電出力を3V3_AONへ並列接続しない。未書込み時のMAIN_RUNは既存のプル抵抗とラッチでOFFとする設計。初回はSpresenseを取り外し、主電源OFFの状態でBLE部分を確認する。

## 市販器具

- nRF52832と3.3 V SWDに対応するSEGGER J-Linkと、適合する20極→10極変換器。候補は[Adafruit 2094](https://www.adafruit.com/product/2094)または[SEGGER 50-Mil 10-Pin Patch Adapter](https://www.segger.com/products/debug-probes/j-link/accessories/adapters/segger-50-mil-10-pin-patch-adapter/)。後者は配線変更が可能なため、初回に上表との導通を確認する。
- 両端2×5・1.27 mmの完成ケーブル。候補は[Adafruit 1675（150 mm）](https://www.adafruit.com/product/1675)。**10穴すべてが開いた品を選ぶ。7番穴を塞いだ9ピン用ケーブルは挿さらない。** 圧着・ポゴ治具製作は不要。実際の納入ケーブルの嵌合は未検証。
- 非シュラウド型のため逆差し防止機構はない。無通電で1番同士・GND同士を確認してから給電する。J5周囲には拡張した基板右側の空間を確保した。

## 受領後の検証

1. J5の1/3間で3V3_AONを確認する。SWDの電源基準は1.8 Vではない。
2. [J-Link Commander](https://kb.segger.com/J-Link_Commander)でデバイス`NRF52832_XXAA`、SWD、最初は1000 kHzを指定し、接続とデバイス識別を確認する。未接続時にerase/recoverを自動実行しない。
3. 初回試験ファームはMAIN_RUNをOFFに保つ。型番、RAM/Flash容量、LFクロック設定、リセット端子設定を確認し、発注版に対応する成果物だけを書き込む。接続成功と適合ファーム完成は別判定。
4. `LoadFile`の書き込み・照合ログを保存し、電源再投入後のBLE起動、RTC通信、MAIN_RUNの安全な初期値を確認する。HEX/ELFのアドレスを尊重し、未確定のBIN開始アドレスを決め打ちしない。

ランドは[Harwin図面](Harwin-M50-360-drawing.pdf)に合わせ、2.62×0.80 mm、列のランド中心±1.94 mm、ピン間1.27 mm。部品高さは公称4.68 mm、寸法公差を足した上限5.13 mm。ケーブル装着時は別に高さを確保する。

JLCの掲載はEconomic/Standard、MSL1、2026-09-24確認時125個。新しいMPNの実装向き・保持治具・追加料金は最終プレビュー/見積り未確認。掲載情報だけでH3の製造承認を閉じない。
