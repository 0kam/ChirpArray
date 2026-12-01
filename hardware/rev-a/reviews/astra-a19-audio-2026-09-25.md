# AstraによるA19音声S/N重点レビュー

2026-09-25。前回の[回路・製造レビュー](astra-a19-2026-09-25.md)ではS/Nを独立に再計算していなかったため、追加で実BOM・回路・メーカー資料を照合した。A19固定版は変更していない。数値は**20 Hz～20 kHz、A特性、代表値を用いたモデル**であり、初期16 kHz録音の実測S/Nではない。

## 結果

R8=1 kΩの追加による信号損失は、OPA376の代表入力容量を使うモデルで24 kHzにおいてPUI/CMC 0.000199 dB、EM272 0.000319 dB。独立した周波数積分で、PUI/CMCの外付け電子回路雑音は1.04500 µVrms(A)、R8単独は0.44228 µV、R8追加による回路雑音差は+0.85723 dBと再現した。Sony ADCの0 dB時代表雑音10.062 µVrms(A)を同じモデルへ加えると差は+0.008309 dB。これらは[既存計算](../cad/ldo-enable-candidate/reports/input-resistor-budget.json)の検算値で、電源・筐体・ケーブル雑音は含まない。[OPA376仕様](https://www.ti.com/lit/ds/symlink/opa376.pdf)、[Sony ADC仕様](https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf)。

| マイク | 公称マイクS/N | A19＋ADC 0 dBのモデルS/N | 94 dB SPL基準の等価雑音音圧 |
|---|---:|---:|---:|
| PUI AOM-5024L-HD-R | 80 dBA | 74.19 dBA | 19.81 dBA SPL |
| CMC-6035-130T | 70 dBA | 57.28 dBA | 36.72 dBA SPL |
| EM272J | 80 dBA | 70.81 dBA | 23.19 dBA SPL |

公称感度はPUI −24、CMC −42、EM272 −28 dBV/Pa。[PUI](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[CMC](https://www.sameskydevices.com/product/resource/cmc-6035-130t.pdf)、[EM272](https://primomic.com/pdf/EM272J.pdf)。マイクのA特性自己雑音を1 kHz利得で換算した近似なので、16 kHz収録の総S/Nを示さない。**ADC 0 dBを常用設定として固定すると、特に低感度のCMCではマイク本来のS/Nを大きく失う可能性がある。**

内部利得を増すとADC出力雑音一定という仮定ではS/Nは改善する一方、公称クリップ音圧は同じdBだけ下がる。例としてPUIは0 dBで74.19 dBA／108.44 dB SPL、+15 dBで79.52 dBA／93.44 dB SPL。+15 dBでは94 dB SPL基準音自体がクリップするため、79.52 dBAは達成値ではない。ADC入力換算雑音が利得に対して一定ならS/N改善もない。初回0 dBから0/6/9/12/15 dBの入力換算雑音とクリップ率を実測して設定を選ぶ。[既存利得資料](../manufacturing/low-loss-candidate/analog-noise-and-gain.md)。

## 優先して測る経路

1. **EM272のマイク給電：** 5V_AN→UA3=TPS22918→R1=100 Ω/C5=47 µF→RL1=3.9 kΩで、UA2の低雑音LDOはOPA用でありマイクバイアスには入らない。理想RCだけでは100 Hz電源リップル減衰は公称47 µFで9.88 dB、実効23.5 µFで5.02 dB、実効10 µFで1.45 dB。C5の実効容量下限、5V_ANのリップル、マイクの電源感度が未確定なので録音S/N悪化量は出せない。5V_AN・BIAS_FILTER・PCMのPSDをSD書込み/BLE通信の有無で比較する。
2. **IM73のPCM16化：** [IM73仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)の73 dBAと−26 dBFS/Paから公称自己雑音は約−99 dBFS。理想PCM16量子化床はフルスケール正弦波基準約−98.1 dBFSで近い。同一帯域の独立白色雑音と仮定した例では合成S/N約69.5 dBだが、SRC前後の語長・ゲイン・丸め・ディザ・8 kHz内のマイク雑音が不明なため実機予測ではない。高語長取得を基準にPCM16との差分PSDを測り、最終丸め前の利得とヘッドルームを確認する。保存後の増幅では失われた分解能は戻らない。
3. **ベント・ケーブル・共通GND：** ベントの型番と挿入損失は未確定。マイク単体80 dBAを筐体後の値とは扱えない。AOUTはOPA＋100 Ω駆動だが単端なのでGND差が雑音になる。カプセルからOPA前は高インピーダンスでRF・誘導・振動を確認する。4ch/8chの単一ch加振、他ch無入力、SD/BLE負荷ありのPSD・相互相関を記録する。

20 Hz～8 kHzの外付け電子回路雑音モデルはPUI/CMC 0.85587 µVrms(A)、EM272 0.86308 µV。ただしADC・マイクの雑音スペクトル、SRCの丸めを含まないので、16 kHz録音の総S/Nは未確定。今回の独立計算で新たな確定的回路不具合は見つからなかった。先のPDM U10停止しきい値不整合は引き続き製造前の修正事項。
