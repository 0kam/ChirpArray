# Rev.A 全6基板の配線 — A-routing-11

2026-09-21。**主基板、電源、PDM、アナログ3種のすべてで未配線・全項目DRC違反・回路図不一致0件。** 製造レビューは継続中で、見積り用データは製造承認済みではない。[発注進捗](../order-progress.md)と[製造資料](../manufacturing/README.md)を参照。電源・SD通信・録音同期の実機確認は未実施。

| 対象 | 外形 / 層 | 配線区間＋ビア | 未配線 |
| --- | --- | ---: | ---: |
| carrier | 90×80 mm / 4 | 2497 | 0 |
| PWR12 | 50×38 mm / 4 | 351 | 0 |
| PDM-mic | 18×18 mm / 2 | 38 | 0 |
| A-PUI | 32×24 mm / 2 | 305 | 0 |
| A-CMC | 32×24 mm / 2 | 290 | 0 |
| A-EM272 | 32×24 mm / 2 | 291 | 0 |

A-routing-6で、主基板のPDM8口、マイク電源、クロック/データ、切替U11、アナログ4chと全GNDを配線した。アナログ3基板のバイアス、プリアンプ、出力も接続した。全物理パッドを銅箔接続で照合し、重複番号の端子も個別に確認した。保存PCBを変えず、メモリ上でPDMのCLKを切ると断線を検出する[検査自体の試験](reports/all-copper-negative-check.json)も通過した。In1のGND専用面、BLE/GNSS禁止域、当時はSDの29ネット・405配線/ビアを維持した。A-routing-7では予備プルアップの削除により353配線/ビアになった。配線接続の完了は、アナログ保護や信号品質の承認を意味しない。

PDM子基板のCD1はIM73D122のS/N規定条件に合わせて1 µFへ変更。信号ランドの銅箔とマスク、GNDリングの6分割ペースト窓も見直した。PCBAのプロファイル・印刷条件の受入れ確認は残る。

## 主基板の電源・制御とSD回路

[編集用PCB](carrier.kicad_pcb) / [プロジェクト](carrier.kicad_pro) / [全基板の検査](reports/routing-checks.json) / [ネイティブDRC](reports/carrier-routing-drc.json)。保存済みKiCad PCBが配線・配置の正本。外形90×80 mm、コネクター、固定穴は維持した。A-routing-7で予備プルアップR10〜14を回路図・PCBから削除。A-routing-9の現在は配線区間とビアの合計2491個、In1のGNDベタ1面。以降の電源・SD経路の記録はA-routing-5までの配線を引き継いだもの。

![主基板の全配線](preview/pcb/carrier.png)

各層：[表面SVG](preview/pcb/carrier.svg) / [In1・GND](preview/pcb/carrier-in1.png) / [In2](preview/pcb/carrier-in2.png) / [裏面](preview/pcb/carrier-back.png)。すべて表面からの透視で、未配線のラッツネストは非表示。

### A-routing-5で追加した電源・BLE／RTC配線

- J2の5V_EXT → LM66100 U2 → 5V_SYS → Spresense J1.2/.4を接続。C150/C151の1 µF、Q1/Q2と放電抵抗R150/R151も配線した。J1.79は引き続き本体の1.8 V出力として使用し、外部から給電しない。マイク電源U9/U10などへの分配はA-routing-6で完了した。
- J4の3V3_AONをMDBT42Q U14、RV-3028 U15、TXU0202 U16、電源保持U17、POR U18へ分配。U16の1.8 V側は1V8_IOに接続し、BLE_LINK_EN、双方向UARTを配線した。停止中の逆給電・漏れ電流は銅箔接続だけでは評価できない。
- RTCのI²C・割込み・プルアップ・VBACKUP、ラッチのDATA/CLK・MAIN_RUN/MAIN_OFF・POR、BLEの独立リセットとSWDを接続。初期化・電源保持・復帰を動作させるファームウェアはまだない。
- C140〜149周辺のバイパス、Y1/C143/C144、L14を近接配置。BLEのDCC/DEC4/LC_MIDと32.768 kHz水晶2ネットは表面のみ、ビアなし。総線分長はDCC 3.449 mm、DEC4 4.784 mm、LC_MID 3.027 mm、XL1 6.029 mm、XL2 6.278 mm。水晶負荷容量・浮遊容量・発振余裕の実機評価は残る。
- 制御信号は0.18 mm、信号ビアは外径/穴径0.50/0.25 mm。主電源幹線は0.8 mmで、追加した幹線接続ビア2本は0.65/0.25 mm。細ピッチ端子の引き出しは0.18〜0.35 mmで、J1の2端子は共通幹線から分岐する。In1は引き続きGND専用、ベタ領域1個。全4層の図を確認し、BLE/GNSS禁止域と穴のある部品下の制約を維持した。

レイアウトの根拠は[Raytac MDBT42Q仕様書 p.10, 13, 30](https://www.raytac.com/upload/download_files/38a8a4a0aff945d8484507d60058109b.pdf)、[TI LM66100 §9/10](https://www.ti.com/lit/ds/symlink/lm66100.pdf)、[TI TXU0202 §10/11](https://www.ti.com/lit/ds/symlink/txu0202.pdf)。アンテナ禁止域、GND、局所バイパスを参照した独自配置で、メーカー評価基板と同じ性能を保証するものではない。UARTも立上り時間で信号品質が決まるため、低い通信速度だけではリンギングを除外できない。層変更時の帰路と追加GNDビアの最適化は全体配線後に再評価する。

`check_pcb_placement.py`の`aon_checks()`で26ネット全端子、5V_SYS/1V8_IOの指定境界、GND36端子を実銅箔接続で確認。メモリ上でMAIN_RUNを1区間除くと、J4.3/U14.27/U17.5の断線を検出した。保存PCBは不変。[断線検出試験](reports/aon-connectivity-negative-check.json)。前回のSD関連29ネット・405配線/ビアのUUID・座標・幅・層は一致し、SDの端子接続と経路長も再検証した。

### 主電源の銅箔抵抗

下表は保存PCBの指定経路から、後述の `R = ρ(T) × Σ(length / width / thickness)` で計算した**往路銅箔だけ**の比較。各経路を1 Aとした感度分析で、実負荷の予測や許容電流の認定ではない。出力側はJ1.2へ全電流が流れる単独枝を計算し、J1.4との分流効果を含めていない。

| 経路 | 線分長 | 最小幅 | 電圧降下：外/内35/35 µm・20℃ | 35/18 µm・80℃ | 25/18 µm・80℃ |
| --- | ---: | ---: | ---: | ---: | ---: |
| J2 → U2 VIN | 59.413 mm | 0.25 mm | 39.959 mV | 57.742 mV | 73.954 mV |
| U2 VOUT → J1.2 | 69.244 mm | 0.18 mm | 48.772 mV | 60.272 mV | 84.381 mV |

両経路の銅箔だけでも1 Aの比較条件で約89〜158 mVとなり、U2・コネクター・ビア・GND帰路の降下はさらに別に加わる。許容できるとは未判定。最終積層、銅厚、負荷電流、USB併用、J1両端子の接触抵抗を決め、Spresense入力端で最低電圧と突入・過渡を実測する。通電前には[立上げ手順](../manufacturing/bring-up.md)に従い、電源単体から検証する。

### 前回までのSD接続（A-routing-4）

- J1のCLK/CMD/DAT0〜3 → U5/U6 TMUX1574 → U7 TXS02612 → SDソケットJ3。U7を180°回転し、カード側の端子をソケットへ向けた。
- SD_IO_EN_NはJ1.31、U5/U6、R9を接続。SD_DETECT_ENはJ1.45、U8、R7を接続。CD_RAW_NはJ3.9/U8/R6、SD_CD_NはU8/J1.82/R8を接続し、C9とプルアップの1V8_IO、GNDも配線した。
- A-routing-4時点ではDNPのR10〜14へ分岐を配線した。A-routing-7で部品・分岐とも削除し、U7の内部プルアップを使う構成へ整理した。
- 前回の3V3_SD/1V8_SD、SD_CARD_PWR/SD_A_PWR、U3 VOS・U4 QODへの接続を維持。U7周辺の電源/GND引き出しを更新し、3V3_SDの裏面分配をIn2へ移した。
- 今回はU2の入力・バイパスと本体5 V供給を追加した。SDの電源・信号経路と起動停止順は維持した。

`check_pcb_placement.py`はSD関連29ネットの全パッド、5V_SYS/1V8_IOの指定接続範囲、SD周辺GND37パッドをKiCadの実銅箔接続探索で検査する。GND37には同番号SHの4パッドを含む。単なるネット名の一致ではない。メモリ上でSD_CLKの1区間を外すとJ1.83↔U6.7の断線を検出し、保存済みPCBを変更しないことも確認した。[断線検出試験](reports/sd-connectivity-negative-check.json)

### 配線長と評価上の制限

以下は保存済みCADのパッド中心間の線分長。IC内部、ビアの縦方向、パッド内の電流分布を含まない。主経路はA-routing-6から変更なし。右端は削除済みの旧DNP分岐長を履歴として示す。

| 信号 | J1→U5/U6 | U5/U6→U7 | U7→J3 | 主経路合計 | 削除済みの旧DNP分岐 |
| --- | ---: | ---: | ---: | ---: | ---: |
| CLK | 40.055 mm | 8.600 mm | 3.468 mm | 52.123 mm | なし |
| CMD | 37.863 mm | 13.775 mm | 6.935 mm | 58.572 mm | 14.838 mm |
| DAT0 | 23.703 mm | 20.305 mm | 5.521 mm | 49.529 mm | 19.552 mm |
| DAT1 | 27.755 mm | 12.414 mm | 10.280 mm | 50.448 mm | 21.655 mm |
| DAT2 | 33.725 mm | 17.270 mm | 4.151 mm | 55.147 mm | 12.113 mm |
| DAT3 | 33.347 mm | 14.739 mm | 3.903 mm | 51.989 mm | 14.911 mm |

信号幅0.16 mm、追加ビアは外径/穴径0.50/0.25 mm。CLKのカード側は表面のみ、CMD/DAT1のカード側は2本のビアを使う。ビア数の全結果は検査JSONに記録した。In1はGND専用で、信号/電源配線なし、塗りつぶし領域は1個。BLE/GNSS禁止域、SDソケットのビア禁止域を維持し、ビア穴とSMDパッド外接矩形の重なりは0件。

**A-routing-7でDNP抵抗5個と分岐を削除した。** TXS02612はCMD/DATに内部プルアップを持つため、初期DNPだった外部抵抗の機能を失わずに予備ランドを廃止できる。カード側6信号の全配線/ビアがU7→J3の主経路上にあり、経路外の配線が0件であることを検査した。主経路の長さはタイミング保証ではない。現在の主経路を等長にしただけでは、TXS02612の方向別遅延、TMUXの容量、カード/パッド/分岐の負荷は評価できない。正式積層、インピーダンス、層変更時のGND帰路、リンギング、最大SDクロックでのセットアップ/ホールドと連続書込みを未検証。48 kHzは録音サンプリング周波数で、SDバスクロックではない。

短い配線・分岐/ビア削減・連続GND面の指針は[TI TMUX1574 §11](https://www.ti.com/lit/ds/symlink/tmux1574.pdf)、内部プルアップ・方向別タイミングは[TI TXS02612](https://www.ti.com/lit/gpn/txs02612)を参照。実装案の特性がメーカー評価条件を満たすことは未確認。

SD電源の局所経路は前回から維持：C3→U3 VIN 1.707 mm/最小0.25 mm、U3 SW→L3 1.471 mm/0.25 mm、C4→U3 VOS 5.155 mm/0.20 mm。SW/VSET/CTは表面のみでビアなし。VOSを出力コンデンサーから接続し、U4 QODをVOUTへ接続する。GNDベタとステッチングの全体最適化は後続配線で再検討する。

### SD電源手順の訂正（2026-09-20）

前回の`recording-review.md`と本書は、起動を「3.3 V先行」、停止を「1.8 V先行」と誤記していた。元の`circuits.md`とメーカー推奨に合わせ、以下へ統一した。

1. 起動：CD通知無効・信号隔離の状態で、**SD_A_PWRをONして1V8_SDを安定化 → SD_CARD_PWRをONして3V3_SDを安定化 → 隔離解除 → CD通知**。
2. 停止：書込み完了・アンマウント → CD通知無効 → 信号隔離 → **3V3_SDを停止・放電 → 1V8_SDを停止**。主電源を切るのはその後。

[TXS02612 p.15](https://www.ti.com/lit/gpn/txs02612)はVCCAを先に立ち上げ、SEL確定後にVCCBを入れる推奨。U7のVCCA/VCCB1は同じ1V8_SDで同時に立ち上がる構成を維持した。TIは[同時立上りを許容し、B側先行時のグリッチに注意](https://e2e.ti.com/support/logic-group/logic/f/logic-forum/1469104/txs02612-can-vcca-and-vccb0-b1-be-power-up-at-the-same-time)としている。[停止は逆順というTI回答](https://e2e.ti.com/support/logic/f/logic-forum/812489/txs02612-power-off-sequence)も参照。これは推奨順序であり、逆順なら必ず破損するという意味ではない。SELはGND固定。**制御ファームと実機での手順実行は未検証。**

U3放電はVIN>0.7 Vで有効、過熱停止では無効という条件があるため、主電源先行断での完全放電は保証しない。[TPS62840 §8.3.7](https://www.ti.com/lit/ds/symlink/tps62840.pdf)。U4 QODも含め、突然の電池断、USB併用、カード装着時の残留電圧・逆給電・高温漏れ、再認識、書込み耐性は実機評価に残す。

## PWR12電源基板

[編集用PCB](PWR12.kicad_pcb) / [プロジェクト](PWR12.kicad_pro) / [ネイティブDRC](reports/PWR12-routing-drc.json)。34部品・86端子、157配線区間・54ビア・4面のGNDベタ。外形・穴・コネクター位置と回路の部品値は維持し、入力コンデンサー、帰還、インダクター、保護部品などの配置を修正した。PDMのランド変更とは独立した電源基板の記録。

![電源基板の表面](preview/pcb/PWR12.png)

各層：[表面SVG](preview/pcb/PWR12.svg) / [In1・GND面](preview/pcb/PWR12-in1.png) / [In2・電源配線](preview/pcb/PWR12-in2.png) / [裏面・制御/帰還配線](preview/pcb/PWR12-back.png)。いずれも表面からの透視で、裏返した実物の向きではない。

### 配線方針と確認

- U101 TPS62932のC103、U102 LT8606のC121をVIN/GNDへ近接配置。U101のC103→VINは1.874 mm、SW→L101は2.617 mm。これらは実PCBの線分長で、パッド内部を含まない。
- SW/BSTはすべて表面配線とし、ビアを使わない。インダクターと入出力コンデンサーも表面に置いた。部品直下のIn1はGND専用で、信号・電源配線なし。全4層のGNDベタは各1個の連続した銅箔領域になっている。ビア等のクリアランス穴は存在する。
- 5 V幹線は1.2 mm、AON出力の内層幹線は0.6 mm、VIN分配の内層は1.0 mm。ICの0.5 mmピッチ付近は0.20〜0.25 mmで引き出し、電力経路は外側で拡幅した。帰還検出線は出力コンデンサー側から別に取り、負荷電流の経路と分けた。
- LT8606の露出パッドはGNDへ直結し、パッド周囲の5本のビアを通して内層/裏面へ接続。全体のGNDビアは40本。ビア穴がSMDパッドの外接矩形に重ならないことを追加検査した。露出パッド内の穴埋めビアを前提にしない配置であり、はんだ量・ボイド率や熱抵抗の保証ではない。

根拠：[TI TPS6293xのレイアウト指針p.40–41](https://www.ti.com/lit/ds/symlink/tps62932.pdf)、[ADI LT8606のレイアウト/放熱指針p.18](https://www.analog.com/media/en/technical-documentation/data-sheets/lt8606-8606b.pdf)。両社の電流ループ・帰還・接地の指針を参照した独自配置であり、メーカー評価基板と同一の性能を保証しない。TIは2層・両面2 ozの例を示しているが、本案は4層で、銅厚/積層は未確定。

### 配線抵抗の計算

`R = ρ20 × [1 + α(T−20)] × Σ(length / (width × thickness))`

ρ20=1.724×10⁻⁸ Ωm、α=0.00393/Kを仮定し、保存済みPCBの線分長・幅から算出した。以下は**銅箔の往路だけ**のDC比較で、部品・パッド・ビア・コネクター・GND帰路・高周波損失を含まない。温度は与えた条件であり、温度上昇の計算結果ではない。

| 経路 | 線分長 | 比較電流 | 電圧降下：外/内35/35 µm・20℃ | 35/18 µm・80℃ | 25/18 µm・80℃ |
| --- | ---: | ---: | ---: | ---: | ---: |
| L101出力→J102の5 V | 11.327 mm | 1 A | 4.649 mV | 5.746 mV | 8.044 mV |
| C103→U101 VIN | 1.874 mm | 1 A | 3.692 mV | 4.563 mV | 6.388 mV |
| U101 SW→L101 | 2.617 mm | 1 A | 3.183 mV | 3.933 mV | 5.506 mV |
| C127→J103の3.3 V | 31.089 mm | 0.1 A | 2.620 mV | 6.138 mV | 6.204 mV |

銅厚は感度分析の仮定で、発注先の最小仕上がり厚を保証していない。VIN/SWに与えた1 Aは比較用DCであり、実際のパルス電流を表さない。IC・インダクター損失、筐体内温度、電源ループの寄生インダクタンスを含む評価は未実施。5 V・1 AおよびAON・100 mAは引き続き**設計目標**。

計算と形状検査は`check_pcb_placement.py`の`power_checks()`、結果は[検査JSONのPWR12_layout_checks](reports/routing-checks.json)。測定対象の配線が変わると検査が停止し、経路の再確認を要求する。

## PDM子基板

![表面の配線とGND](preview/pcb/PDM-mic.png)

![裏面の配線とGND、表面からの透視](preview/pcb/PDM-mic-back.png)

図の赤/青は銅箔、白い隙間はクリアランス。裏面図は左右反転していない。灰色の部品輪郭・注記は確認用で、製造シルクと同じではない。

- CD1を(5.2,5.8)、RD0を(7.0,8.4)、ともに180°へ移動。VDD→CD1は2.175 mm、DATA→100 Ωは2.035 mmの表面配線に短縮した。CD1はA-routing-6で1 µFへ変更した（p.7のS/N規定条件）。近接配置と約100 ΩのDATA終端は[Infineon仕様書p.10](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)を参照。
- CLKは表面のみ9.061 mm、DATAは抵抗後11.250 mm。DATAの交差区間だけ裏面4.7 mmと2本のビアを使う。長さはCAD上の線分合計で、パッド内部・ビア縦方向・ケーブルを含まない。
- 信号幅0.20 mm、電源の幹線0.25 mm、GNDの明示配線0.30 mm。ビア外径/穴径0.60/0.30 mm。表裏GNDベタと15本のGNDビアを設け、信号交差付近にも表裏の接続を置いた。GNDパッドは直結で、リフロー条件はPCBA確認事項。
- 音孔NPTH径0.8 mmと、裏面6×6 mmのベント/ガスケット用銅箔禁止域を維持。そこにビアを置かず、裏面実装部品も追加していない。
- 配線は公称1.6 mmの2層基板での初期案。CLKとDATAの短い交差、音孔周辺のGND欠損を含め、リターン経路の高周波特性・波形は未測定。等長配線やインピーダンス整合の保証値を付けていない。

## アナログ入力の判断

**RA1〜4は33 kΩの暫定値を維持。低雑音化を目的とした1〜4.7 kΩへの置換は、保護回路を再設計してから行う。** 33 kΩが最終承認されたという意味ではない。アナログ保護部品の値は変更していない。

入力減衰と抵抗雑音の比較、電源断の時間スケールを[録音系レビュー](recording-review.md)と[再計算結果](reports/recording-estimates.json)に追加した。特にU11を切り離した状態でも、理想クランプの導通時間は約171〜197 msとなる例があり、BAT54SのVF測定条件300 µsより長い。300 µsは許容導通時間ではなく、長い導通だけを不適合理由にはしない。低温VF、レール注入、ADC入力限界の遵守が未確認である。[単独試験の条件](../manufacturing/bring-up.md)に整理した。


## SD予備プルアップ分岐の除去 — A-routing-7

R10〜14の5部品・10端子と、信号分岐43配線/ビアを削除した。信号側の削除線分長は合計80.3183 mm。旧表のJ3からの枝長には主経路と共通の部分があるため、その合計とは一致しない。3V3_SDの不要な指状配線・ビア・重複区間10個も削除し、必要な内層電源経路を1区間で接続した。主基板の配線/ビアは2277→2225、全基板の部品/端子は228/846→223/836。

CMD/DATの内蔵プルアップはLOW時40 kΩ、HIGH時4 kΩ、未選択側70 kΩ（[TI仕様p.4](https://www.ti.com/lit/ds/symlink/txs02612.pdf#page=4)）。CLKに外部プルアップは追加しない。カード側だけでなく全基板のパッド接続、13枚のERC、全6基板の全項目DRCと回路図照合を再実行し、違反は0件。削除後のSD回路図・主基板表面図を目視した。

[削除対象と主経路保持の記録](reports/sd-stub-removal.json)、[余分な分岐を検出する試験](reports/sd-stub-negative-check.json)。後者はメモリ上でCLKへ1.414 mmの枝を追加してチェックが失敗することを確認したもので、保存PCBは変更しない。Gerber/ドリル/BOM/CPLも再生成した。SD最大クロックでの波形・連続書込みは試作後に検証する。

## 検証と次工程

6基板223部品・836端子のネットを回路図XMLと再照合。回路図不一致0件、全項目DRC違反0件。無視した検査・DRC除外はなし。PDMは未配線0件、21配線区間・17ビア・2面のGNDベタ。初期配置は`reports/placement-checks.json`、PDMのみの段階は[A-routing-1](reports/routing-checks-a-routing-1.json)、PWR12までの段階は[A-routing-2](reports/routing-checks-a-routing-2.json)として保持した。SD電源までの段階は[A-routing-3](reports/routing-checks-a-routing-3.json)として保持した。SD信号までの段階は[A-routing-4](reports/routing-checks-a-routing-4.json)として保持した。電源・BLE/RTCまでの[A-routing-5](reports/routing-checks-a-routing-5.json)、全配線完了時の[A-routing-6](reports/routing-checks-a-routing-6.json)も保存した。現在は全6基板の未配線0件。

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_pcb_placement.py
python3 hardware/rev-a/cad/calculate_recording_frontend.py
```

既存の配置検査を配線段階へ拡張した。保存済みのベタを検査するため、銅箔を変更した場合はKiCadでベタを再計算して保存してから実行する。`build_pcb_placement.py --overwrite`は配線を消して初期配置に戻すため、以後の編集には使わない。`placement.csv`は今回の移動後の値。

SDの予備抵抗分岐は除去済み。次は帰路・積層条件、アナログ入力保護、部品調達と実装条件を製造前に確認する。配線は完了したが、突然電池断と低温を含むアナログ保護の製造判断は残る。

PWR12は正式積層・銅厚、MLCC実効容量、負荷急変、起動停止、温度上昇、電源雑音と録音への影響、入力保護/BMSとの協調を確認する。TVSの26 Vクランプと30 V定格部品の余裕、1 Aヒューズと実電池の故障電流の整合は未解決のまま。高温漏れを含む待機電力も未実測。PDMも音孔のマスク/ペースト窓、PCBA用パネル・フィデューシャル、調達/実装在庫、ベント組立と20 cmハーネスの波形確認が残る。Gerber/ドリル/BOM/CPLは見積り用として出力済み。最終実装条件・部品照合・配置プレビューを完了するまで発注用へ昇格しない。

## 電池断監視・マイク遮断回路 — A-routing-8

U103・R104/R105/R106・C109をPWR12へ、U19・C25・R19/R20をcarrierへ追加。MCUのMIC_PATH_EN_NはU19へ入力し、INPUT_OKがLOWならU11のMIC_SWITCH_EN_NをHIGHへ強制する。J103/J4の4番はINPUT_OKへ変更した。旧MCU要求配線81区間/ビアを引き直し、既存のゼロ長ACP_MICC区間1本を削除した。

全232部品・862端子、14回路図のERC、全6基板の全項目DRC・回路図照合・物理パッド接続が0件。追加ネットの端子集合とハーネス両端も検査する。J4.4をメモリ上だけGNDへ戻すと検出する[負例検査](reports/input-guard-negative-check.json)も通過し、保存PCBは不変。SDカードの主経路は変更していない。保存PCBは正本で、配置ジェネレーターを上書き実行しない。

これは静的接続の確認。保持容量、入力突入、復帰時の再接続、温度を含む入力保護は未確定。[計算と限界](power-fail-proposal.md)を参照。製造承認は保留する。

### LM66100逆流遮断の修正（A-routing-8内）

U2 pin 3 CEをGNDからVOUT=5V_SYSへ変更した。TI LM66100 §8.3.2 / Figure 13の逆流遮断はこの接続を必要とし、旧CE=GNDは負入力保護の構成である。従来の「GND接続で逆流を抑える」という説明を訂正した。[メーカー仕様](https://www.ti.com/lit/ds/symlink/lm66100.pdf#page=9)。U2.2−U2.3のGND配線1区間を削除し、U2.3−U2.6を表面で配線。新規部品は追加していない。

全6基板のDRC・接続・回路図照合を再実行。U2.3を5V_SYS境界検査へ追加し、メーカー端子監査表にもU2の6端子を追加した（計200行）。遮断しきい値と応答遅延を持つため、逆流ゼロや急短絡時の保持電圧を保証した意味ではない。保持容量設計は別途継続する。

## 電源復帰時の再接続をラッチで制限 — A-routing-9

U20 SN74AUP1G74DCUR、U21 SN74AUP1G17DBVR、U22 SN74AUP1G14DBVRと100 nF×3を追加した。INPUT_OKをU21で整形してU20の非同期CLRへ接続し、U20.Q=MIC_POWER_ARMEDをU19.Cへ送る。MCU要求のHIGH→LOWをU22でクロック立上りへ変換する。電源異常が解消しただけではQをセットしない。詳しい動作・タイミング上の制限は[電池断対策](power-fail-proposal.md)を参照。

carrierは132部品、配線区間＋ビア2491個。旧INPUT_OKの41区間/ビアを外し、U21へ配線し直した。同一ネットの近接ビア2組は統合し、最終DRCは全項目0件。基板外形、他5基板、設計ルールを維持。全238部品・886端子の回路図照合、全物理パッドの銅箔接続、配置・禁止域・SMD上のビア穴の検査を通過した。[検証記録](reports/routing-checks.json)、[変更記録](reports/recovery-latch-integration.json)、[論理検査](reports/mic-recovery-check.json)。A-routing-8の接続検査は[履歴](reports/routing-checks-a-routing-8.json)へ保存した。

回路図とPCBの表面図を目視確認済み。これは復帰時の安定論理とCAD整合の確認で、電源ランプ・短いパルス・CLR/CLK競合・音声DVDDの保持は未評価。保持コンデンサーは未追加。新しいGPIOによる異常通知も追加していない。

## 保持バンクの追加 — A-routing-10

PWR12へC130〜139（22 µF×10）、R107（330 Ω）、D103（STPS3L40UF）を追加。50×38 mm、51部品・354配線区間/ビア。VIN_RESERVEは0.8 mm、VIN_PROTECTEDへの追加配線は1.0 mm、ビアは外径0.65/穴径0.25 mm。D103はメーカー推奨1.20×2.07 mmランド・中心間4.64 mm、pin1=KをVIN_PROTECTEDへ接続。

全250部品・910端子、全6基板で未配線・全項目DRC・回路図不一致0件。回路図とPCB表面を目視確認。他5基板と既存ルールは保持。[変更記録](reports/reserve-bank-integration.json)、[A-routing-9履歴](reports/routing-checks-a-routing-9.json)。保持・漏れ・低温は未実測。[計算と評価計画](reserve-bank-review.md)。

## A-routing-11：在庫に基づく代替反映

2026-09-21。13種類を更新。U19をTI推奨SC70ランドへ変更、R108を追加し、L101/L102をメーカー推奨ランドへ変更。L101中心は(35.625,15)mm。251部品・912端子を再照合し、全6基板でERC/DRC/未配線/回路図不一致0件、全銅箔接続を確認。製造と実動作は未承認。[部品・電源計算の詳細](../manufacturing/substitution-review.md)。
