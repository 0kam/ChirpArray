# Rev.A 常時BLE・RTC・主電源制御

**2026-09-21 A-routing-11更新：** U103=TPS3808EG01DBVRQ1、R104=1MΩ(25ppm)+R108=909kΩ(50ppm)、R105=100kΩ、R107=3522330RFT。L101=FXL0530-100-M、L102=VLS3015CX-6R8M-1。以下の旧型番・旧計算の履歴より、[最新代替レビュー](manufacturing/substitution-review.md)とCADを優先する。

2026-09-20。ユーザー選択を反映した **B案＋MDBT42Q-512KV2＋低消費DC-DC** の接続仕様。全回路のKiCad化に続き、PWR12と主基板の電源・BLE／RTC制御を配線した。対象26ネットと電源境界の銅箔接続、全6基板の未配線以外のDRC・回路図整合を確認。[配線図・検証・残件](cad/routing-review.md)を参照。主基板のマイク系配線は完了。電池断の保持バンクはA-routing-10へ反映済み。実機確認、BLEファームウェアは未完了。製造用データではない。

待機中はBLEとRTCだけを給電し、スマートフォンから接続して設定と保存済み状態を扱う。録音・SD確認が必要なときだけSpresenseを起動する。48 kHzでのch間同期は未確認のまま、別の評価課題として残す。

## 1. 採用する部品と電源

| 基板・参照 | 部品 | 役割 |
| --- | --- | --- |
| PWR12 U102 | **LT8606EMSE#TRPBF** | 保護後の電池から常時3.3 V。42 V対応、Burst Modeで使用 |
| PWR12 U101 | TPS62932DRLR（既選定） | 録音時の5 V。ENのVINプルアップを廃止 |
| carrier U14 | **MDBT42Q-512KV2** | 常時BLE、設定保存、RTC・電源制御 |
| carrier U15 | RV-3028-C7 | 時刻・予定起床。水晶内蔵 |
| carrier U16 | TXU0202DCUR | BLE 3.3 VとSpresense 1.8 VのUART変換・OFF時隔離 |
| carrier U17 | SN74AUP1G74DCUR | 主電源ON/OFFを保持するDフリップフロップ |
| carrier U18 | TPS3839K33DBZR | 常時電源のPOR。2.93 Vしきい値、約200 msの復帰遅延 |
| carrier Q1/Q2 | AO3400A | 主電源停止時の5 V・1.8 V放電 |

比較時のTPS62901は入力上限17 Vで、16 Vまで使う電池入力に余裕が小さいため、常時電源をLT8606へ変更した。**LT8606Bへの自動代替は不可**。選定したMSOP品はSYNCをGNDへ接続する。システム全体の設計入力は引き続き9〜16 Vであり、LT8606の42 V定格を基板全体の定格とはしない。[ADIデータシート](https://www.analog.com/media/en/technical-documentation/data-sheets/lt8606-8606b.pdf)

```mermaid
flowchart LR
  BAT[9〜16 V電池] --> PROT[ヒューズ・逆接保護・TVS]
  PROT --> AON[LT8606\n3V3_AON 常時ON]
  PROT --> MAIN[TPS62932\n5 V 切替]
  AON --> BLE[MDBT42Q-512KV2]
  AON --> RTC[RV-3028-C7]
  AON --> POR[TPS3839]
  AON --> FF[SN74AUP1G74\n電源状態保持]
  RTC -->|INT / I2C| BLE
  POR -->|初期クリア| FF
  BLE -->|DATA / CLK| FF
  FF -->|MAIN_RUN| MAIN
  MAIN --> REV[LM66100]
  REV --> SPR[Spresense・SD・マイク]
  BLE <-->|3.3 V UART| ISO[TXU0202]
  ISO <-->|1.8 V UART| SPR
  FF -->|MAIN_OFF| DIS[5 V・1.8 V放電]
```

## 2. LT8606の接続初期値

端子番号は**MSE、10ピンMSOP＋露出パッド**用。全接続は[電源制御端子表](power-control-nets.csv)を正とし、下記は回路レビュー用の説明。PWR12の既存回路と同じ保護後入力`VIN_PROTECTED`から分岐する。

| Pin | 接続 |
| --- | --- |
| 1 BST | 100 nFでpin 2 SWへ |
| 2 SW | L102 6.8 µHを経て3V3_AON |
| 3 INTVCC | 1 µFでGND。外部負荷には使わない |
| 4 RT | 18.2 kΩでGND、約2 MHz |
| 5 SYNC | GND、Burst Mode |
| 6 FB | 3V3_AONから1 MΩ、GNDへ309 kΩ。上側に並列10 pF |
| 7 TR/SS | 10 nFでGND |
| 8 PG | NC。観測パッド・プルアップなし |
| 9 VIN、10 EN/UV | VIN_PROTECTED。ENを常時有効にする |
| 11 EP | GND。放熱・電流帰路として接続 |

帰還基準0.778 Vから公称出力は **3.2958 V**、分圧電流は **2.518 µA**。1 MΩ/309 kΩは0.1%を初期指定。L102はメーカー例の6.8 µHを採り、Coilcraft **XFL3010-682MEC**を候補とする。入力10 µF/50 V＋100 nF/50 V、出力22 µF/25 V＋100 nFを初期値とし、DCバイアス後の出力容量10 µF以上を確認する。BLE直近にも10 µF＋100 nF。3.3 V系の設計負荷枠は100 mAとし、広告バーストと起動時の電圧降下を測る。[Coilcraft部品仕様](https://www.coilcraft.com/en-us/products/power/high-voltage-inductors/xfl/xfl3010/xfl3010-682/)

PWR12 U101 pin 2 ENは`MAIN_RUN`へ変更し、**U101直近で100 kΩをGNDへ接続**する。EN→VINの100 kΩは実装しない。制御ハーネス未接続では主電源OFF。常時点灯LEDと常時電源の最低負荷抵抗は追加しない。

## 3. BLEモジュールとRTC

| U14端子 | SoC信号 | 割当 |
| --- | --- | --- |
| 3 / 4 | P0.26 / P0.27 | RTC_SCL / RTC_SDA、各4.7 kΩで3V3_AONへ |
| 19 | P0.06 | RTC_INT_N、1 MΩで3V3_AONへ |
| 20 / 21 | P0.07 / P0.08 | BLE_TX / BLE_RX |
| 25 / 26 | P0.11 / P0.12 | BLE_RUN_DATA / BLE_RUN_CLK、各100 kΩでGNDへ |
| 27 | P0.13 | MAIN_RUNの読み戻し |
| 28 | P0.14 | BLE_LINK_EN、100 kΩでGNDへ |
| 35 / 36 / 37 | RESET / SWCLK / SWDIO | SWD端子。RESETは100 kΩで3V3_AONへ |
| 13 / 14 | XL1 / XL2 | 外付け32.768 kHz水晶 |
| 11 | VDD | 3V3_AON |
| 1 / 12 / 24 / 39 | GND | GND |

外付けLF水晶は **ABS07-32.768KHZ-7-T**（CL=7 pF、ESR最大70 kΩ）を候補とし、負荷容量は各**9.1 pF**を初期値にする。Nordicの目安`Cext=2*CL−Cpcb−Cpin`とLFXOの`Cpcb+Cpin≈5 pF`から、2×7−5=9 pFを基準にした。Raytac参考回路の12 pFを、異なる負荷容量の水晶へそのまま流用しない。モジュール内配線も含む実際の寄生容量、発振始動、温度特性を確認して調整する。RTCの水晶とは別部品。[Abracon仕様・型番規則](https://abracon.com/Resonators/ABS07.pdf)、[Nordic負荷容量の設計式](https://devzone.nordicsemi.com/guides/hardware-design-test-and-measuring/b/nrf5x/posts/general-pcb-design-guidelines-for-nrf52-series)、[nRF52832クロック仕様](https://docs.nordicsemi.com/r/bundle/ps_nrf52832/page/clock.html)

内部DC-DCを使うため、U14 pin 10 DCCから**10 µH→15 nH→pin 9 DEC4**と接続し、DEC4に外付け1 µFを置く。メーカー資料p.30のL2/L3/C14に相当する。モジュール内のDEC4用1 µFとは別に指定された外付け部品である。L14はMurata **LQM18DN100M70L**（10 µH、0603）、L15は**LQG15HS15NJ02D**（15 nH、0402）を選定。[今回の部品・ランド照合記録](cad/README.md)を参照。出荷時テストコードはLDOモードなので、SWDで実装するファームウェアがDC-DCと外部LF水晶を有効化する。

pin 38/40/41はアンテナ近傍のため高速信号に割り当てない。未使用GPIOは入力バッファ切離し・プルなしを基本にする。pin 15 P0.02は電池測定用の予約のみで、ADC分圧回路は未設計。アンテナは基板端へ置き、メーカー指定の全層銅箔禁止域と周辺離隔を守る。電池、金属ねじ、SD、マイク入力から離す。[Raytac仕様・参考回路p.30](https://www.raytac.com/upload/download_files/38a8a4a0aff945d8484507d60058109b.pdf)

U15 RTCはpin 7 VDD=3V3_AON、5=GND、3=SCL、4=SDA、2=INT_N。pin 6 VBACKUPは**10 kΩを経てGND**、8 EVI=GND、1 CLKOUT=NC。VDDに100 nF。CLKOUTと不要な割込み、バックアップ切替・トリクル充電を無効化し、INTはイベントを読んでから解除する。日付アラームの分単位設定と秒単位タイマーを区別して予定を実装する。電池を外すと時刻保持を失うため、時刻無効フラグを確認してスマートフォンまたはGNSSから設定する。RTCは音声8chの同期クロックではない。[Micro Crystalアプリケーションマニュアル](https://www.microcrystal.com/fileadmin/Media/Products/RTC/App.Manual/RV-3028-C7_App-Manual.pdf)

## 4. 録音中の電源をBLE再起動から守る

U17のpin 8 VCC=3V3_AON、4=GND、7 PRE_N=3V3_AON、6 CLR_N=U18 RESET出力、2 D=BLE_RUN_DATA、1 CLK=BLE_RUN_CLK、5 Q=MAIN_RUN、3 Q_N=MAIN_OFF。100 nFを近接配置する。

U18はpin 1=GND、2=RESET出力、3=3V3_AON、VDDに100 nF。**RESET出力はU17のCLR_Nだけへ接続し、BLEのSWD RESETと結ばない。** 電池投入・常時電源低下では主電源をOFFへ初期化し、BLEだけのウォッチドッグ／ソフトリセットでは録音を維持する。電池自体の停電を安全終了できる回路ではない。[TIフリップフロップ](https://www.ti.com/lit/ds/symlink/sn74aup1g74.pdf)、[TI監視IC](https://www.ti.com/lit/ds/symlink/tps3839.pdf)

| 操作 | D / CLK | 結果 |
| --- | --- | --- |
| 電池投入・3.3 V低下 | CLR_N=0 | Q=0、主電源OFF |
| 主電源ON要求 | D=1としてCLKに立上りパルス | Q=1を保持。その後CLK=0、D=0へ戻す |
| BLEだけをリセット | D/CLKがプルダウンで0 | 新しい立上りがなくQを保持 |
| 正常終了ACK受信後 | D=0としてCLKに立上りパルス | Q=0、主電源OFF |

BLE起動時は、出力ラッチをLOWへ設定してからGPIO出力を有効化し、MAIN_RUNを先に読む。Q=1なら本体と再接続して状態を確認する。起動処理で無条件にQをクリアしない。DをHIGHのままにすると100 kΩで33 µA流れるため、ONパルス後はLOWへ戻す。

Q1/Q2はG=MAIN_OFF、S=GND。Q1のDは470 Ω/0.125 W以上を経て5V_SYS、Q2のDは1 kΩ/0.125 W以上を経て1V8_IOへ接続する。AO3400AのSOT23端子は1=G、2=S、3=D。MAIN_RUN=0の間だけ放電し、待機中の1V8_IOは**100 mV未満**を実測条件とする。ゲートの常時プルダウンは置かない。[AOSデータシート](https://www.aosmd.com/res/data_sheets/AO3400A.pdf)

再投入まで最低500 msを暫定的に確保し、実際には全容量・漏れ込みの降下波形で決める。USBが主基板へ給電している間は本体OFFにならない。5.25 Vが残っても470 Ωの損失は約59 mWであり、保守時の放電抵抗負荷を許容する。USB接続は待機電力測定から除外する。

## 5. UARTの変換と逆給電抑止

SpresenseのB-to-B **J1-49=UART2_TX、J1-51=UART2_RX**を使う。既存PWM/SPI4制御ピンと競合させない。Arduinoパッケージ3.4.7では`Serial2`、初期115200 baud、8N1、RTS/CTSなし。3.3 V信号をSpresenseへ直結しない。[Sony端子表](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/Pin/Spresense_pin_function_en.pdf)

| U16 TXU0202 pin | 接続 |
| --- | --- |
| 1 B2 | SPR_UART2_TX、J1-49 |
| 2 GND | GND |
| 3 VCCA | 3V3_AON、100 nF |
| 4 A2Y | BLE_RX、U14-21。1 MΩでGNDへ |
| 5 A1 | BLE_TX、U14-20 |
| 6 OE | BLE_LINK_EN、U14-28。100 kΩでGNDへ |
| 7 VCCB | 1V8_IO、100 nF |
| 8 B1Y | SPR_UART2_RX、J1-51。100 kΩで1V8_IOへ |

待機時はUARTを停止し、BLE_TX=LOW、OE=LOW。起動後に本体側電源の安定を待ち、TXをUARTのアイドルHIGHにしてOEを有効化する。OFF側電源が浮くと変換器の消費が増えるため、OEだけに依存せず上記放電を使う。Ioffは漏れゼロの保証ではない。待機予算ではVCCB=0 V条件のVCCA電流上限1.5 µA（−40〜85℃のデータシート条件）を採用する。[TI TXU0202](https://www.ti.com/lit/ds/symlink/txu0202.pdf)

## 6. ハーネスと書込み端子

既存J102↔J2はPH 2極の5 V電源。追加のPWR12 **J103↔carrier J4**は、両側 **B4B-PH-K-S(LF)(SN)**、相手PHR-4、1→1ハーネスとする。

| PH 4極pin | 信号 | 向き |
| --- | --- | --- |
| 1 | 3V3_AON | PWR12→carrier |
| 2 | GND | 共通 |
| 3 | MAIN_RUN | carrier→PWR12 |
| 4 | INPUT_OK | PWR12→carrier、A-routing-8でGNDから変更 |

PHは2 mmピッチ。4極GHのマイク端子とは別系列。端子番号はJST図面のNo.1マークで照合する。[JST PHカタログ](https://order.jst-mfg.com/InternetShop/app/pdf_show.php?kbn=1&key=ePH.pdf)

J5は6個のSWDポゴパッド：1=VTREF(3V3_AON)、2=SWDIO、3=GND、4=SWCLK、5=BLE_RESET_N、6=GND。**独自の6パッド配列であり、ARM標準10極配列ではない**。VTREFはデバッガーの電圧参照入力で、外部給電端子にしない。電池／AONを給電してからSWDを接続し、電源OFF時のデバッグ信号による逆給電を防ぐ。

## 7. ファームウェアに渡す状態と手順

| 状態 | MAIN_RUN | UART OE | BLEで扱う情報 |
| --- | ---: | ---: | --- |
| 待機 | 0 | 0 | 設定、RTC、次回予定、前回結果と更新日時 |
| 起動中 | 1 | 安定後1 | 起動中であること。SD残量はまだ更新しない |
| 録音中 | 1 | 1 | 本体から受信した状態、更新日時 |
| 終了処理中 | 1 | 1 | 処理中。完了ACK前には電源を切らない |
| BLE再起動後 | 読み戻す | 再接続時1 | 状態不明から再取得。録音を勝手に停止しない |

予定の原本はBLE側に版番号付きで保存する。設定変更は保存が完了してから応答し、本体OFFでもRTCを再設定できるようにする。本体へは起動時に時刻・設定版・録音予定を渡す。BLE接続だけで主電源をONにしない。

停止は、既存[circuits.mdのSD終了手順](circuits.md#7-制御gpioと状態)を完了してから本体が`READY_TO_POWER_OFF`を送る。本体は以後SDへ書き込まない。BLEは次回予定を保存・RTC設定後、UARTの受信完了を確認しOEをLOW、TXをLOWにしてラッチをOFFへ更新する。ACKのタイムアウトだけでは電源を強制遮断せず、主電源を保持してエラーを通知する。電池低下・故障時の強制停止方針は別途決める。

GATTは設定・状態・操作を分け、変更操作はボンディング済み接続を前提にする。初期広告間隔は1秒、待機中も接続可能。接続し続ける場合の電力は広告待受の表とは別に評価する。スマートフォン用UIと両MCUのファームウェアはまだ実装していない。

## 8. 電力計算と次工程

[選定部品での待機電力](power-control-budget.md)と[計算スクリプト](../../docs/simulations/standby-20260909/simulate_selected_ble.py)を参照。以前のTPS62901による0.174 mWは比較履歴として残し、本回路の予測値に流用しない。

上記端子表とPWR12の既存回路をCADへ入力し、この範囲の受動部品型番・フットプリント、F101/D101/D102の型番を選定した。[CADと検証結果](cad/README.md)を参照。JLC登録はMDBT42Q=C2828282、TXU0202=C5186957を確認。LT8606EMSE#TRPBFはLCSC C673947に登録があるが、JLCの当該注文での調達可否・在庫は未確認。モジュール・小型IC・水晶はPCBAを基本とする。[MDBT42Q登録](https://jlcpcb.com/partdetail/RAYTAC-MDBT42Q512KV2/C2828282)、[TXU0202登録](https://jlcpcb.com/partdetail/TEXASINSTRUMENTS-TXU0202DCUR/C5186957)、[LT8606登録](https://www.lcsc.com/product-detail/C673947.html)

試作では、AON単体の軽負荷効率・広告時電力、主電源OFF中の各電圧、BLEリセット中の録音継続、正常終了とSD破損、USB保守時の電源経路を測る。Burst ModeやBLE送信がアナログ録音へ混入する可能性もあるため、無線ON/OFFとDC-DC動作条件を揃えて雑音・スペクトルを比較する。
