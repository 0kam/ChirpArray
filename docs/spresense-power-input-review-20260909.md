# Spresenseの1.8 V直接給電と待機電力の再検討

2026-09-09。公式回路図・ピン表・電源管理資料、部品メーカー資料、改造を実施した本人の報告を確認した。実機への給電・改造・消費電流測定は行っていない。

最新方針: **B案＋MDBT42Q-512KV2＋LT8606の常時電源を採用**し、[接続仕様](../hardware/rev-a/power-control.md)とBOMへ反映した。[BLE込みの比較履歴](spresense-ble-power-review-20260909.md)も参照。以下はBLE追加前の給電経路の調査記録。

追記: [内蔵RTC／外付けRTCの待機電力モデル](simulations/standby-20260909/assumptions.md)を作成した。12 V電池側の基準ケースでは、主基板無改造のCN1案が約1.49 mW、外付けRTCで全体OFFにする案が約0.23 mW。部品仕様と仮定による計算であり、実測値ではない。

## 結論

**既製Spresenseの1.8 V端子へ外部給電する方法は、Rev.Aでは採用しない。** この端子はPMICの出力であり、主電源入力ではない。通常のDeep SleepはCXD5602の電源を切ってPMIC側のRTCを維持するため、1.8 Vを外から維持すること自体が省電力になるとはいえない。

一方、**CN1に3.7〜4.0 Vを供給して5 V→4 VのLDOを迂回する案には検討価値がある**。ただし電源LEDや電池側ロードスイッチなどの消費は残る。以前の「直接給電」の話がこの方法を指していた可能性はあるが、今回の調査では元の話を特定できていない。

主基板の細かい改造を避けて待機電力をさらに下げるなら、外付けRTCを残してSpresense全体の電源を停止する構成を比較候補とする。ここでは方式比較までとし、既存のBOM・接続ピン表を未検証の回路へ置き換えない。

## 1. 1.8 Vはどの電源か

| メインボード端子 | 公式ピン表の分類 | 意味 |
| --- | --- | --- |
| JP1 pin 11 | Power / O / 1.8 V | PMICが生成する1.8V_SPR_IOの出力 |
| JP2 pin 2 | Power / O / 1.8 V | 同じ1.8 V電源の出力 |
| B-to-B CN4 pin 79 | Power / O / 1.8 V | 同じ1.8 V電源の出力。Rev.Aの1V8_IO |
| CN1 | 電池電源入力 | 推奨動作範囲3.6〜4.4 V |

公式回路図p.5では、CXD5247のLX_IOからL5を介した降圧出力が1.8V_SPR_IOになっている。コア用の別電源、音声用電源、起動／リセット制御も存在する。したがって1.8 Vだけを加えて既製ボード全体を代替給電することはできる前提にしない。外部レギュレーターへの置換には、既設出力の隔離と全電源シーケンスの再設計が必要になる。[Sony回路図p.5](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/CXD5602PWBMAIN1/schematics/CXD5602PWBMAIN1_schematics_en.pdf)、[Sonyピン機能表](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/Pin/Spresense_pin_function_en.pdf)

SonyのDeep Sleep仕様ではCXD5602のコア・I/O電源を停止し、CXD5247の省電力状態でRTCを維持する。1.8 V出力への外部給電はこの停止と競合する。SDKの「数µA」という説明は基板設計依存の値であり、LEDなどを含む市販メインボード全体の保証値ではない。[Sony SDK電源管理](https://developer.spresense.sony-semicon.com/development-guides/?lang=en&page=sdk_developer_guide)

現行スケッチは[LowPower.deepSleep(sleep_sec)](../Arduino/timelapse_recorder/timelapse_recorder.ino:695)を呼んでいる。「Deep Sleepを使う」だけの変更で残留電力が解決するとは考えない。

## 2. 直接給電で変わる経路

以下は主な給電経路を簡略化した図。PMICのVINなど、すべての枝線を表す回路図ではない。

```mermaid
flowchart LR
  V5[5 V入力] --> LDO[IC5 RP115L401D\n4 V LDO]
  VB[CN1入力\n3.6〜4.4 V] --> LS[IC8 TCK112G\nロードスイッチ]
  LDO --> AP[ACP_PWR]
  LS --> AP
  AP --> LED[電源LEDとR21]
  AP --> PMIC[CXD5247\n音声・電源・RTC]
  PMIC --> IO[1.8 V出力]
  PMIC --> CORE[コアなどの電源]
```

IC5のRP115シリーズは無負荷時の自己消費が代表110 µA。5 V給電時には、この自己消費だけで約0.55 mWに相当する。さらに負荷電流に対するLDO損失が加わる。CN1給電なら、この5 V→4 V経路を主給電経路から外せる。[Nisshinbo RP115仕様](https://www.nisshinbo-microdevices.co.jp/en/products/ldo-linear-regulator/spec/?product=rp115)

ただしCN1側のTCK112GにもON時の自己消費があり、仕様ではVIN=3.3 Vで代表48 µA、VIN=5.0 Vで69 µA。これはSpresenseがSleepでも、スイッチ自体がONなら残る。3.7 Vでの実機値は未測定。電源LED、リセット周辺、PMICなども別に数える。**CN1へ接続し直すだけで数µAになるわけではない。** [Toshiba TCK111G/TCK112G p.4](https://toshiba-semicon-storage.com/info/TCK111G_datasheet_en_20241029.pdf?did=147341&prodName=TCK111G)

SonyはCN1の推奨動作電圧を3.6〜4.4 Vとし、この給電中はメイン／拡張ボードのmicroUSB電源を併用しないよう記載している。Rev.Aで比較する場合も、既存のB-to-B 5 V接続との排他を設ける必要がある。B-to-B pin 76/78のACP_VSYSはPMIC側の別ネットなので、CN1の代わりとして安易に使用しない。[Sony外部給電の説明](https://developer.spresense.sony-semicon.com/development-guides/?lang=en&page=hw_docs_lte)、[Sony回路図](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/CXD5602PWBMAIN1/schematics/CXD5602PWBMAIN1_schematics_en.pdf)

## 3. 数µAまで減らした報告の条件

2019年の実験者本人の報告には、電源LEDの抵抗R21を外し、USB側D1と電池側IC8を処理してCN1給電に専用化し、さらにリセット周辺のR28とC76を外した結果が記載されている。中間段階で20〜25 µA、最終段階で5〜6 µAという報告で、**1.8 V給電の報告ではない**。[実験者の一次報告](https://ja.stackoverflow.com/questions/55366/sony-spresense-deep-sleep%E3%81%A7%E3%81%AE%E9%9B%BB%E5%8A%9B)

これはメーカー保証値でも、今回の機材で再現した値でもない。IC8は微細なWCSPで、加工対象はSonyの既製メインボードになる。JLCPCBに新規拡張基板のPCBAを依頼するだけでは、この改造は実施されない。USB給電や自動リセットの使い方も変わるため、Rev.Aの標準手順には含めない。

## 4. ChirpArrayへの適用比較

| 方式 | 待機電力への効果 | 追加対応 | 今回の扱い |
| --- | --- | --- | --- |
| 外部1.8 Vを既存端子へ供給 | PMIC出力・Sleep動作と競合。削減根拠なし | 既設電源の隔離と多電源シーケンス再設計 | 採用しない |
| 現行Rev.Aの5 V給電＋SD／マイク遮断 | 拡張側の待機負荷を停止。主基板の固定消費は残る | 既存設計の実装・評価 | 標準案を維持 |
| CN1へ3.7〜4.0 V給電 | 5 V→4 V LDOを迂回。LED・IC8等は残る | 主基板用電源と周辺5 Vを分離し、USB／5 V給電を排他化 | 比較候補 |
| CN1給電＋主基板改造 | 部品由来の固定消費も削減。過去に数µAの報告 | LED／電源／リセット周辺の加工 | 希望時に検討する上級案 |
| 外付けRTC＋Spresense全体OFF | 主基板上の常時負荷もまとめて停止できる | 常時給電RTC、電源保持と遮断、時刻復元、信号隔離 | 改造を避ける省電力案として優先比較 |

CN1案でも、SDの3.3 VやEM272J用の公称5 Vなどは必要。12 V→1.8 Vの電源1個に置き換えられる構成にはならない。現行の5V_SYSを主基板用と周辺用に分ける変更が必要になる。

全体OFF案ではSpresense内部RTCを維持できないため、外部RTCから起床・時刻復元を行う。USB給電が残ると本体を停止できず、RTCのI2Cや割り込み線からの逆給電も防ぐ必要がある。常時給電部のレギュレーター・保持回路・プルアップまで含めて比較する。RTC単体の電流だけを完成機の待機電流として使わない。通常Deep Sleepも再起動を伴うので、起動エネルギーを丸ごと「全体OFFだけの追加損失」として数えない。[Sony Sleep／RTC仕様](https://developer.spresense.sony-semicon.com/development-guides/?lang=en&page=arduino_developer_guide)

## 5. 設計に反映すること

- 現行の1V8_IOはSpresenseからの出力として扱う。外部1.8 Vと接続するジャンパーは追加しない。
- 前回の拡張側20 µA目標と、主基板を含む待機電力を明確に分ける。SDを切った後にも主基板の固定消費が残ることを追記する。
- 調査時点ではCN1案と全体OFF案を比較し、120行の接続表と主要BOMは従来5 V案を示していた。その後B案を選び、現在は本体5 Vの切替と常時BLEを加えた136行の接続表へ更新した。
- 評価時はUSBを外し、SD／マイクOFF条件を揃え、12 V電池側のmWで比較する。5 V側のµAと3.7 V側のµAをそのまま比較しない。待機だけでなく1回の録音開始・終了に要するエネルギーも含める。

同期試験の保留は継続する。本メモは電源構成の机上検討であり、今すぐ追加実験の準備を求めるものではない。
