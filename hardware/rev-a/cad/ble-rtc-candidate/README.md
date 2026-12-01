# E73＋PCF85063：回路・配置検討版

2026-09-24追記：[公開後の再発注条件](../../manufacturing/public-orderability.md)を追加。利用者による個別交渉を前提にしないため、以下の5.8 mm突出配置は確定案とせず、外形・配置を再検討する。まだCAD変更は行っていない。

2026-09-23、A12-study。**回路図と配置の成立性を確認した段階。未配線409件があり、製造・見積り投入用ではない。** 正本A-routing-11-RTC-QAの配線済みCAD・製造ZIPは引き続き比較基準として保持する。

## 今回の結果

| 検査 | 結果 |
| --- | --- |
| carrierの9ページ、KiCad 10.0.5 ERC | 違反0 |
| 129部品・608端子 | シンボルとランドの端子番号集合、抽出ネットを照合 |
| 変更対象以外の設計ネット | 保存済み正本と一致 |
| 配置DRC・回路図との等価性 | 配置違反0・不一致0。検査項目の除外なし |
| 配線 | **未実施・未配線409件**。配置検討用コピーから旧配線を外して評価 |
| PCBA・無線認証適用条件・実機電流 | 未確定 |

[回路図](carrier.kicad_sch)、[PCB配置](carrier.kicad_pcb)、[制御回路の閲覧図](preview/carrier-control.svg)、[配置検査](reports/placement-checks.json)、[回路検査](reports/schematic-checks.json)。全項目DRCの生データは[こちら](reports/carrier-drc.json)。未配線を含めた製造用DRC合格とは呼ばない。

![配置検討図](preview/placement.png)

## 外形とアンテナ

E73の中心は(19,8.55) mm。17.5×28.7 mmの本体はX=10.25〜27.75、Y=−5.8〜22.9 mm。基板上端をY=0とし、**アンテナ側が5.8 mm突出**する。基板90×80 mmを維持した場合、BLE本体と基板だけの公称占有寸法は90×85.8 mm。他部品の突出、SD/USBやコネクターの挿抜、ケーブル、ねじ、公差の余裕は別に必要。

Ebyteのアンテナ配置指針は、基板外へ出して三方に5 mm以上の空きを取る構成を推奨している。今回の外側予約域はX=5.25〜32.75、Y=−10.8〜−0.5 mm。電池、電源基板、配線束、金属筐体を重ねない。樹脂筐体での通信性能も実測する。既存のSpresense/GNSS禁止域と全マイク端子位置は維持し、制御端子J4・SWD J5等を移動した。

44個のランドは基板内にある。端のGNDランドは銅箔端が基板端から0.38 mm、公称基板ルール0.25 mm以上。モジュールの公差・実装公差・面付け支持条件を保証した値ではない。KiCad標準E73ランドの番号・ピッチをメーカー上面図と照合し、検討用ランドを2.2×0.9 mm（下辺は90°）、端面中心配置へ変更。内側/外側各1.1 mm、コーナーの異ネット間隔は最小0.20 mm。メーカーのモジュール電極は1.5×0.8 mmであり、今回の基板ランドは独自案としてPCBA確認が必要。

参照：[E73マニュアルv1.6、本文p.4の寸法・p.5–6](https://www.cdebyte.com/pdf-down.aspx?id=2984)、[Ebyteのアンテナ配置図](https://www.ebyte.com/pdf-down/2484.html)。[JLCの治具説明](https://jlcpcb.com/help/article/uses-for-fixtures-and-pallets-during-smt-soldering)は基板外へ突出する部品で搬送が不安定になる場合の治具を説明しているが、本案への適用・追加費用は未回答。外形維持より実装費が高くなる場合は、上辺の延長とアンテナ下の切り欠き構成を比較する。

## 回路変更

| 参照 | 変更 |
| --- | --- |
| U14 | MDBT42Q-512KV2 → E73-2G4M04S1B / C411306。nRF52832とGPIO機能を維持 |
| U15 | RV-3028-C7 → PCF85063ATT/AJ / C165608、TSSOP-8 |
| Y1 | ABS07-32.768KHZ-7-TをBLE側からRTC OSCI/OSCOへ移動 |
| C143/C144 | BLE外付け水晶用9.1 pF×2を削除 |
| R149 | 旧RTC VBACKUP用10 kΩを削除。旧VBACKUPネットとPWR_FLAGも削除 |
| L14/L15/C142 | 10 µH＋15 nH＋1 µFを維持し、E73 DCC=13、DEC4=12へ接続 |

Ebyte公開[回路図](https://www.ebyte.com/pdf-down/2316.html)には、32.768 kHz水晶と12 pF×2、DEC1/DEC3/DEC4の100 nFが描かれ、DEC2の容量はNC、DC-DC用インダクターはない。したがってDEC1/2/3外部端子はNC、DC-DC用LCを外付けする案とした。[NordicのQFAA DC-DC参照回路](https://docs.nordicsemi.com/r/bundle/ps_nrf52832/page/ref_circuitry.html)の10 µH・15 nH・1 µFも照合した。公開図は複数型番共通で版番表示がないため、供給品のHW版との一致を確認する。内蔵LF水晶の具体的な精度・CLの保証値は未取得で、BLEスタックのLFCLK精度を推測で固定しない。

E73のGPIO：SCL/SDA=6/7、RTC INT=21、UART TX/RX=22/23、電源保持DATA/CLK=26/27、MAIN_RUN/リンク許可=28/29、RESET/SWCLK/SWDIO=36/37/38、VCC=16、GND=0/1/2/15/42/43。モジュール番号であり、nRFチップのパッケージ番号ではない。全44端子の番号は0〜43。

RTC：1=OSCI、2=OSCO、3=INT、4=VSS、5=SDA、6=SCL、7=CLKOUT(NC)、8=VDD。すべて常時3.3 V領域。既存の主電源保持・POR独立・UART隔離・SD停止順序は変更しない。

## RTCの水晶・ファームウェア条件

[Abracon ABS07仕様](https://abracon.com/Resonators/ABS07.pdf)より、7-TはCL=7 pF、25℃±20 ppm、ESR最大70 kΩ、−40〜85℃、初年度経年±3 ppm。[NXP Rev.7.3](https://www.nxp.com/docs/en/data-sheet/PCF85063A.pdf)のRs上限100 kΩ以内で、CAP_SEL=0の内蔵負荷容量7 pFを使用する。外付け負荷コンデンサーは追加しない。ただしIC内蔵負荷容量のばらつき、PCB寄生容量、駆動レベル、発振立上り・低温特性は実測に残る。NXPはESR70 kΩでは60 kΩ条件より消費電流が数nA増え、立上りも少し遅くなると説明している。

ファーム実装時の必須事項：

- I2Cの7ビットアドレスは0x51。0xA2/0xA3はR/Wを含むバイトであり、そのまま7ビットAPIへ渡さない。
- 起動時にOSフラグを確認し、時刻無効ならGNSSまたはスマートフォンから取得。BLE再起動のたびにRTCをソフトリセットしない。
- Control_1のCAP_SEL=0、EXT_TEST=0、通常動作でSTOP=0。Control_2のCOF=111でCLKOUTを停止し、アラーム設定/解除時も保持する。AF等のフラグの書込意味を守る。
- 日付と翌回起床予定を保存し、RTC補正前に決めた起床予定を意図せず変更しない。RTCの月/年を含まないアラーム比較だけで長期予定全体を表現しない。
- 温度・個体差を測定しOffsetレジスターの校正を使えるようにする。25℃で水晶誤差20 ppmだけなら1.728秒/日だが、野外での誤差上限ではない。例えば0℃、二次温度係数−0.036 ppm/℃²、折返し25℃なら温度だけで約−22.5 ppmを加える。時刻補正間隔の検証が必要。

このRTCは録音開始予定の時計であり、アナログ4ch/デジタル8chのサンプル同期を改善する変更ではない。BLEファームウェアとRTCドライバーは未実装。

## 調達・見積りへの引継ぎ

9月23日10時台JST、公開詳細ページを再確認した。[BLE C411306](https://jlcpcb.com/partdetail/Chengdu_Ebyte_ElecTech-E732G4M04S1B/C411306)はIn Stock 157、Available Order Qty 122、1個単価6.1835 USD。[RTC C165608](https://jlcpcb.com/partdetail/C165608)はIn Stock 5,567、Available Order Qty 5,496、1個単価0.8086 USD。どちらも案件への割当・予約ではない。各5個とすると約34.96 USDだが、ロス・段取り・実装・治具・送料税を含まない。旧132.55 USDは数量と調達条件が違い、差額を確定節約額にしない。9.1 pF専用品目と15個分の実装点数（5台合計）を減らせるが、段取り費削減額はJLC回答待ち。

待機モデルのRTC置換分は既存計算の約+0.66 µW。新BLE全体の広告・接続電流を含む測定値ではなく、7 pF水晶のESR差等も含めて実測する。

[JLCへの追加確認文](../../manufacturing/jlc-ble-rtc-followup-20260923.md)に、購入前の実装割当/見積り、5.8 mm突出の工程・費用、供給BLEのHW版と認証表示をまとめた。認証書210-159740だけで自作ファームを含む完成品の適合を断定しない。

次はこれらの工程・供給条件を確認し、採用配置の配線、全銅箔接続検査、BOM/CPL/Gerber更新、新版主基板の実装見積りを行う。他5基板を含む申請用全体見積りは未完成。

## 再生成

このディレクトリーは生成される検討版。直接配線した後に再生成すると、その配線を失う。正本には触れない。

```sh
python3 hardware/rev-a/cad/build_ble_rtc_candidate.py
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/place_ble_rtc_candidate.py
```

シンボル・ランドの一部はKiCadライブラリー由来。[ライセンス](../LICENSE-KICAD-LIBRARY.txt)を参照。
