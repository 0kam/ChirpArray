# A16 ファームとハードの境界仕様（実装前）

2026-09-24。E73＋PCF85063Aを用いるA16専用。主基板100×94 mm、PDMはU23受信バッファを経由し、J5は10極SWD端子へ変更した。実装済みファームではない。**H1の電源断保護は未解決**で、以下の手順だけで保護成立を保証しない。[現在の修正状況](README.md)と[元の発注前レビュー](../public-order-candidate/final-review-20260924.md)を参照。

## GPIO割当

Spresense側はArduino D番号。D13はスイッチ入力で、OUTPUTにするとSW1の電源/GNDと競合し得る。D3/5/6/9のPWM、D10–13のSPI4等の代替機能を有効にしない。

| GPIO | 信号 | 起動時・停止時 |
|---|---|---|
| D13 | MIC_MODE | INPUT、LOW=ANA/HIGH=PDM。主電源OFFでのみSW1を切替 |
| D12 | MIC_PATH_EN_N | HIGHでU11を隔離 |
| D11 | PDM_PWR | LOW |
| D10 | AN_PWR | LOW |
| D9 | SD_IO_EN_N | HIGHでSD信号を隔離 |
| D6 | SD_A_PWR | LOW |
| D5 | SD_CARD_PWR | LOW |
| D3 | SD_DETECT_EN | LOWで「カードなし」 |
| D1/D0 | UART2 TX/RX | Serial2、BLEとの制御用。デバッグ出力を混ぜない |

E73の**モジュール端子番号**とnRFの**P0番号**を混同しない。

| 信号 | E73端子 | nRF52832 |
|---|---:|---|
| RTC SCL/SDA | 6 / 7 | P0.26 / P0.27 |
| RTC INT_N | 21 | P0.06、入力・割込み |
| UART TX/RX | 22 / 23 | P0.07 / P0.08 |
| RUN DATA/CLK | 26 / 27 | P0.11 / P0.12、U17を操作 |
| MAIN_RUN読取 | 28 | P0.13、入力。ラッチ出力と競合するOUTPUTにしない |
| UARTリンク許可 | 29 | P0.14、初期LOW |
| RESET_N | 36 | P0.21。リセットピン利用はUICR設定を確認 |
| SWCLK/SWDIO | 37 / 38 | 専用SWD |

## BLE起動と主電源

1. 3V3_AONはPWR12から常時供給。初回はSWDで書き込み・読戻し確認。A16のJ5は1=VTREF、2=SWDIO、3=GND、4=SWCLK、5=GND、6=NC、7=NC（物理ピンあり）、8=NC、9=GND、10=RESET。A13/A15の6極ポゴ配列と混同しない。外部給電端子として扱わない。
2. BLE初期化前にRUN CLKをLOW、UARTリンク許可をLOWにする。MAIN_RUNを入力として読取り、BLEのウォッチドッグ再起動で録音中のラッチを誤ってクリアしない。
3. RTCを読み、電源断/発振停止フラグと時刻を検証。時刻不明ならBLEで通知し、古い時刻で予定録音を黙って実行しない。RTCの電源は電池取り外しで失われる。専用バックアップ電池は搭載しない。
4. MAIN_RUN変更はRUN DATAを設定後、CLKの立上りでU17へ記憶させる。主電源ON後はSpresenseの準備応答を待つ。UART受信側初期化と電源安定化後にリンクを許可する。
5. 主電源OFFはSpresenseから安全終了の応答を受けて実施。タイムアウトによる強制断はデータ保全を保証しない別状態として扱う。
6. BLEはSystem ONのイベント待ちで広告・接続を維持する。LFCLK源と精度は採用モジュール版に合わせる。LFXOが確認できない段階の立上げでは校正付きLFRCを選ぶ案を残す。外部DC-DC部品の実装確認前にDCDC設定だけ有効化しない。

## RTC

PCF85063Aの7 bit I2Cアドレスは0x51。採用水晶は7 pFなのでCAP_SEL=0。CLKOUTは未使用で無効化する。Second_alarmを含む必要フィールドを設定し、使わない比較フィールドを無効化する。割込みフラグを処理し、INT_Nが解除されたことを確認して次のイベントを待つ。RTC補正後には予定時刻を再計算する。

I2CとINTは3.3 V AON領域でBLEが担当する。Spresenseの1.8 V GPIOへ直接つながない。RTCが秒単位でも録音開始にはコールドブート・SD認識・マイク整定時間があるため、希望開始時刻より前に起動する。[NXP一次資料](https://www.nxp.com/docs/en/data-sheet/PCF85063A.pdf)。

## SD電源

起動：CD通知OFF、信号隔離 → 1V8_SD ON・安定 → 3V3_SD ON・安定 → SD信号接続 → CD通知ON → マウント成立確認 → 実ファイルの読み書き確認。

停止：新規書込み禁止 → 音声残データ回収 → ヘッダー更新・flush/close → アンマウント完了 → CD通知OFF・ドライバー終了完了 → 信号隔離 → 3V3_SD OFF → 1V8_SD OFF。API失敗時は正常終了と報告しない。固定delayだけでアンマウントやドライバー終了成功を代用しない。

Arduino 3.4.7のSDHCI.cpp:58–76はstatを待つだけ。公開NuttXのcxd56_sdcard.cではCD割込み→work queue→board_sdcard_enable/disable→SDHCI initialize/finalizeがある。短いCDの往復はwork_cancelで前の処理を取り消し得るため、再投入前に終了を確認する。実機でcold bootと反復切断の両方を試験する。

初期評価は毎回主電源を切るB案を優先し、同一起動中のSDだけの連続再投入は追加の反復試験で承認する。SDの中に必須起動ファームを置く場合も、電源とCD通知の前後関係を崩さない。

## 音声

- U11隔離のまま、マイク種別に応じたmapを**毎回**設定する。PDMは5〜12、ANAは1〜4と未使用ch無効。setRecorderModeのis_digital=falseだけではmap復帰を確認できない。
- 初期保存仕様は**16 kHz・8ch・PCM16**。SDKの全デジタルmapは64fs/8ch、通常のハード取り込みは48 kHzなので、48→16 kHzのSRCを使う。SRCバイナリを用意し、SD認識後に読み込む。DMIC_CLKは引き続き3.072 MHz想定で実測し、保存レートだけを理由に1.024 MHzと仮定しない。[根拠・検証条件](../cost-dfm-candidate/connector-and-16khz-review.md)。
- setRecorderMode/initRecorderと音声電源・バイアス整定を完了してからU11を接続。保持バンクの充電待ち1秒を含む。PDMの安定時間は電源とCLK両方が成立してから数え、録音冒頭の無効データを捨てる。
- ANAの初期条件は1倍、Spresense 0 dB。A15はR7=0 ΩのPCBAで1倍となりJP1の手作業は不要。旧A13はJP1開放で4.01倍なので、同じ組立条件と扱わない。A15ではJP1を開くだけでは4.01倍に戻らずR7の交換が必要。
- 正常停止：stopRecorderと回収 → MIC_PATH_EN_N=HIGH → 遮断成立 → AN/PDM_PWR=LOW → setReadyMode → end。初期化失敗や再設定時も先にU11を隔離する。
- INPUT_OK復帰だけではU20の故障ラッチを解除しない。電源と音声の正常確認後に新しい要求HIGH→LOWで再許可。現在はSpresense/BLEへ故障履歴を直接通知する配線がない。無音を正常録音と誤認しない監視も必要。

保存データは256,000 B/s、0.9216 GB/時（PCM本体、10進表記）。ただしSRC前の入力メモリを1/3へ縮小しない。以下の48 kHz値はハード取り込み側の予算として保持する。

8ch×48 kHz×16 bitの既定フレーム12,288 Bは通常の入力プール16,384 Bに収まる。MEMORY_UTIL_TINYは同条件の根拠にしない。24 bitは別途プール・DMA格納幅・WAV形式を確認する。**SDK v3.4.7のLPCM入力検査は16 kHzで24/32 bitを拒否するため、16 kHz・PCM24を既存APIの対応仕様に含めない。** 16 kHz・8ch・16 bitは同入力検査で許容され、SRCへch数8を渡す。実DSP動作や同期の確認とは区別する。[Sonyソース L578–588、L1611–1670](https://github.com/sonydevworld/spresense/blob/v3.4.7/sdk/modules/audio/objects/media_recorder/media_recorder_obj.cpp#L1611)。既定FIFOの約0.213秒は上限目安なので、短い平均書込み時間だけでSDを合格にしない。バッファ逼迫・drop・タイムスタンプを記録し、FAT32上限前に分割する。

## 初回ファームで実証する最小範囲

BLE/RTC/SWD/主電源ラッチ、SD電源とCD、GPIO初期値、U11の起動停止順序、PDM 16 kHz/8ch/PCM16の一定量の取得とSRCを含む同期評価まで（アナログ4chも別評価）を先に検証する。設定アプリ、OTA、圧縮、追加DSPはこの成立確認より後。実機波形、連続データ数、全chの相関を記録し、API成功だけを合格証拠にしない。

本書は既存SDKと回路の静的レビューから定めた実装条件であり、H1/H2の未解決の電気的保証をソフトウェア仕様へ移し替えるものではない。
