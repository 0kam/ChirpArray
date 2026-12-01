# ChirpArray Rev.A — 回路設計仕様

> **最新レビュー版は[A20：PDM電源停止修正](manufacturing/pdm-enable-candidate/README.md)（2026-09-25）。** A19の低損失アナログ回路を維持し、PDM電源ENの論理電圧を修正。主基板100×94 mm、表面実装のみ。ベントはAudioMoth用GAW334交換品を別途購入する。A20の検査・製造ファイルを正とし、以下のA16以前の構成・型番・外形は設計履歴として扱う。未発注、実録音性能は未測定。

> **マイク比較試作の方針更新：** IM73の発注前クロック実測を必須から外し、代替マイクも含めて試作する。[追加計画](manufacturing/pdm-comparison-candidate/README.md)。クロックは受領後評価へ移行し、入力保護や製造データの残件とは分ける。

> **最新の修正候補：[A16の修正状況](manufacturing/input-review-candidate/README.md)。** PDM受信バッファ・10極SWD・ビア間隔を修正。全6基板の静的検証は合格。入力の電源断保護・クロック等は未解決のため、仕様確定と最終レビューへの移行は保留。下記A15/A13の記録は履歴。

> **2026-09-24 コスト・DFM候補：[A15-COST-DFM](cad/cost-dfm-candidate/README.md)。** A13を保存し、Basic抵抗化・子基板の標準径ビア化・パッド接触ビアの修正を別候補で検証。[費用試算と残項目](manufacturing/cost-dfm-candidate/review.md)。未発注、A15全体の再見積り未完了、H1/H2/H3等の保留は継続。

> **初期録音目標を16 kHz・8ch（PCM16）へ変更。** PH/VHコネクタは費用比較の結果PCBAを維持する。[コネクタ費用と16 kHzの検証](manufacturing/cost-dfm-candidate/connector-and-16khz-review.md)。内部48 kHz取り込みとIM73波形確認は継続。

> **現在の注文候補は[A13](cad/public-order-candidate/README.md)：E73＋PCF85063A。2026-09-24の[発注前レビュー](manufacturing/public-order-candidate/final-review-20260924.md)は保留判定。** 以下は主にA-routing-11以前の仕様履歴であり、BLE/RTC型番・GPIO・外形をA13へ流用しない。A13の制御は[ファーム境界仕様](manufacturing/public-order-candidate/firmware-hardware-contract.md)を参照。

> **2026-09-21更新：A-routing-11-RTC-QA。全6基板・251部品・912端子の配線が完了し、未配線・全項目DRC違反・回路図不一致は0件。RTCを調達可能なTA-QAへ変更。未発注。** 最新の価格・調達条件は[見積り記録](manufacturing/quote-status.md)を参照。


更新: 2026-09-20。**JLCPCBへの初回試作発注をゴールに作業中。全6基板の配線・静的検証は完了し、製造・調達・見積りの確認へ進んだ。** 未実測の待機電流、録音同期、電源過渡、アナログ保護の温度依存性は試作評価で扱う。最新の製造可否は[発注進捗](order-progress.md)を参照。

**B案（外付けRTC＋本体OFF）を採用し、MDBT42Q-512KV2と低消費DC-DCを常時給電する。** 待機中もスマートフォンから接続可能とし、録音・SD確認が必要なときに本体を起動する。[電源制御仕様](power-control.md)にLT8606、RTC、電源状態保持、UART隔離の接続を定義し、BOMと端子表へ反映した。BLE機能・待機電力は未実測。

Spresenseの1.8 V端子はPMIC出力のため外部給電に使わない。本体へは切替可能な5 Vを供給する。経緯は[給電方式の比較](../../docs/spresense-power-input-review-20260909.md)と[BLE追加前後の比較](../../docs/spresense-ble-power-review-20260909.md)、今回の予測値は[選定部品での待機電力](power-control-budget.md)を参照。

## 現在のゴールと開発順序

今回のゴールは**JLCPCBへの試作基板発注**。PDM8ch、アナログ4ch、SD、BLE/RTC、全GNDとマイク子基板3種を配線し、6基板すべてで未配線・全項目DRC違反・回路図不一致0件を確認した。各ネットの全物理パッドも銅箔接続で照合している。次に実装ランド、製造データ、部品調達、数量別費用を確認して注文内容を確定する。

48 kHz同期の追加実験はユーザーの指示により保留中。原因は未確定であり、定位性能の確認は試作後へ戻す。試作発注と、無人野外運用や量産への承認を区別する。

成果物:

- [主基板の電源・BLE／RTC・SDと子基板の配線](cad/routing-review.md): KiCad PCB、各層のGND・配線図、配線抵抗、全基板の検査と残件。
- [初期PCB配置](cad/placement-review.md): 6基板の寸法・KiCad PCB・配置図、未配線を含むDRC結果。

- [全KiCad回路図](cad/README.md): 6プロジェクト・14枚、受動部品を含むCAD部品表、ERC・接続照合結果。
- [録音系レビュー](cad/recording-review.md): SD、PDM、アナログ保護・雑音の計算、OFF時経路、製造前に残る確認。
- 本書: 初版の構成、電源・信号仕様、製造条件、設計上の残件。
- [回路接続仕様](circuits.md): 主要ICの接続、マイクアダプター、起動・停止手順。
- [接続ピン表](interfaces.csv): Spresenseの使用ピン、制御GPIO、マイク端子の割当。
- [主要部品BOM](bom-major.csv): 基板ごとの数量、正式型番、調達確認の範囲。抵抗・コンデンサーまで揃えた発注用BOMではない。
- [常時電源・BLE制御](power-control.md)と[追加回路の端子表](power-control-nets.csv): 部品端子、受動部品初期値、起動・終了条件。
- [資料の検証記録](verification.md): ピン表・BOMの照合結果と、まだ検証していない範囲。

次の工程は、**実装・製造データ・調達のレビューと見積り**。アナログ保護については、Spresenseを接続する前の単体試験と温度・電源断評価を含めた立上げ手順を具体化する。発注対象はその評価に使う初回試作で、未検証性能を保証しない。

## 初版で採る構成

| 項目 | Rev.Aの設計方針 |
| --- | --- |
| CPU・音声取り込み | 既存Spresenseメインボードを継続使用 |
| BLE設定・状態確認 | 待機中も接続可能。MDBT42Q-512KV2を常時給電し、本体OFFでも設定と前回の状態を扱う |
| 録音 | PDM8chまたはアナログ4ch。最大48 kHz。まずPCM16で立ち上げ、PCM24も評価対象にする |
| 切替 | 電源OFF時に1個のANA/PDMスライドスイッチで選択。回路の4ch切替とファームウェアのモード判定を同じ信号にする |
| マイク交換 | PDMは6極×8口、アナログは4極×4口。JST GHのハーネスで交換。カプセル固有の電源・負荷・増幅はアダプター側 |
| ケーブル | 同じケース内、数〜20 cm。PDMは2本ごとのDATA共有とクロック分配 |
| SD | native SDIO 4 bitを維持。3.3 V電源、変換器側1.8 V電源、6本の信号経路、挿入通知を制御 |
| 電源 | 録音基板には安定化5 V（入力4.75〜5.25 V）を入力。12 V LiFePO4用の別電源基板で切替5 Vと常時3.3 Vを生成 |
| 12 V電源基板の設計範囲 | 9〜16 V入力、5 V・1 Aを初版の定格目標。4直列LiFePO4の一般的な充電電圧を想定するが、実際の電池/BMS条件は試験前に確認 |
| PCB | 初期配置は主基板90×80 mm・4層、電源50×38 mm・4層。FR-4、1.6 mm。従来の小型化目標から拡大した検討案で、最終寸法ではない |
| 実装 | 主基板のB-to-B、QFN、MEMS小基板はPCBA。ECMカプセル・ベント・ハーネスは後工程 |

この段階で16/24 bitの最終採用や録音スケジュールを決める必要はない。電源とSDの設計余裕は8ch・48 kHz・24 bitも念頭に置くが、対応ファームウェアと実機性能は別途確認する。

8ch・48 kHzの音声データ量はPCM16で0.768 MB/s、PCM24を3 byte/sampleで保存する場合は1.152 MB/s。5分ファイルでは約230.4 MB／345.6 MBとなる。アナログ4chは各々半分。SDの平均速度だけでなく、書込みが一時停止する時間とFIFO容量を評価する。これはヘッダーを除く計算値であり、カードや現行ファームウェアの性能保証ではない。

```mermaid
flowchart LR
  BAT[12 V LiFePO4] --> PWR[別電源基板\nTPS62932\n切替5 V / 1 A目標]
  BAT --> AON[LT8606\n常時3.3 V]
  AON --> BLE[MDBT42Q-512KV2 + RTC]
  BLE --> HOLD[電源保持回路]
  HOLD --> PWR
  BLE <-->|UART隔離・電圧変換| CPU
  PWR --> OR[LM66100\n逆流防止]
  OR --> V5[5V_SYS]
  V5 --> CPU[Spresense\n既存メインボード]
  V5 --> SDP[TPS62840\n3.3V_SD 切替]
  CPU --> SIO[6線隔離\nTMUX1574 ×2]
  SIO --> LV[TXS02612\n1.8 / 3.3 V変換]
  LV --> SD[microSD]
  SDP --> SD
  SDP --> LV
  CPU --> AL[TPS22918\n1.8V_SD 切替]
  AL --> SIO
  AL --> LV
  V5 --> AP[TPS22918\nアナログ電源切替]
  AP --> AM[交換式アナログ\n4本＋アダプター]
  V5 --> DP[TPS7A2018\nPDM電源切替]
  DP --> DM[交換式PDM\n8本]
  CPU --> CK[クロック分配\nSN74LVC2G125 ×2]
  CK --> DM
  AM --> MX[4ch経路切替\nTMUX1574]
  DM --> MX
  MX --> CPU
  SW[ANA/PDMスイッチ] -.-> MX
  SW -.-> CPU
```

## 部品をこの構成にした理由

**SDはSonyと同じTXS02612を残し、その手前を隔離する。** TXS02612はSDIO用だが、片側の電源を切ったときの挙動を汎用の電源OFF保護と同一視しない。MCUからの6信号をTMUX1574で切り離し、変換器の1.8 Vとカード側3.3 Vを両方停止する。カード側プルアップの給電元も停止側へ置く。[Sony標準回路](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/CXD5602PWBEXT1/schematics/CXD5602PWBEXT1_schematics_en.pdf)、[TI TXS02612](https://www.ti.com/lit/ds/symlink/txs02612.pdf)、[TIの電源OFF時の説明](https://e2e.ti.com/support/logic/f/logic-forum/350361/sd-card-hot-swapping-solution)

TMUX1574は1.8 Vの制御信号を受けられ、アナログ／デジタル両方を通せる4回路SPDT。マイク経路切替にも使う。電源OFF時の信号許容範囲は0〜3.6 Vであり、「何Vの信号でも保護できる」部品ではない。SD側はこの範囲内で使用する。[TI TMUX1574](https://www.ti.com/lit/ds/symlink/tmux1574.pdf)

**12 V→5 VはTPS62932、SD用5 V→3.3 VはTPS62840。** 前者は30 V対応で入力電圧の余裕を取り、後者は停止時の自己消費を抑える。マイク用電源にはスイッチとLDOを用い、PDM用の1.8 Vをマイク8本分まとめて生成する。マイク電源をSpresenseの出力端子だけに依存させない。[TPS62932](https://www.ti.com/lit/ds/symlink/tps62932.pdf)、[TPS62840](https://www.ti.com/lit/ds/symlink/tps62840.pdf)、[TPS22918](https://www.ti.com/lit/ds/symlink/tps22918.pdf)、[TPS7A20](https://www.ti.com/lit/ds/symlink/tps7a20.pdf)

**アナログはカプセル＋交換アダプターを単位にする。** PUI、CMC、EM272Jを、それぞれ適切なバイアス条件で同じ4極端子へ接続する。OPA376による1倍／約4倍の増幅もアダプター側で選べるようにする。1倍でもバッファとして働き、20 cm配線を低い出力インピーダンスで駆動できる。電流と雑音の比較のため、増幅段を実装しないパッシブ版も比較仕様として定義する。今回の完成CADは3種類とも増幅版とし、パッシブ版は含めない。[OPA376](https://www.ti.com/lit/ds/symlink/opa376.pdf)

## マイク端子の規格

コネクタ番号はメーカー図面の端子番号で定義する。見た目の左右やケーブルの色から番号を推定しない。完成ハーネスは1→1の導通を検査する。

| PDM: JST BM06B-GHS-TBT / GHR-06V-S | 信号 |
| --- | --- |
| 1 | 1.8V_PDM |
| 2 | GND |
| 3 | CLK（ペア別に分配、各枝に直列抵抗） |
| 4 | GND |
| 5 | DATA（2本で1バスを共有） |
| 6 | LR_SEL（奇数口GND、偶数口1.8V_PDM） |

| アナログ: JST BM04B-GHS-TBT / GHR-04V-S | 信号 |
| --- | --- |
| 1 | GND |
| 2 | AOUT（DC結合出力、主基板側でAC結合） |
| 3 | GND |
| 4 | 5V_AN（公称5 Vの停止可能な補助電源） |

PDM小基板・アナログアダプターの両端も同じ規格にする。GHは1.25 mmピッチのロック付き系列。圧着済みハーネスを使い、微細な端子を手作業で半田付けする運用にしない。[JST GH仕様・図面](https://www.jst-mfg.com/product/index.php?series=105)

「好きなマイクを挿せる」は、この電気仕様に合わせたアダプターで実現する。PDM端子は1.8 VのPDM専用。3.3 V PDMには適切なアダプター、差動アナログには単端変換が必要。I2S、USB、XLRファンタム電源は別インターフェースとなる。

AOUTは0〜3.3 V内、通常は約1.65 VのDCバイアス、初回評価信号は0.2 Vpp以下から開始する。任意のライン出力を直結しない。アダプターは本体の給電を使い、本体OFF中に外部から信号・電源を加えない。

## 電源の設計目標

| 対象 | 初版の目標・設計枠 |
| --- | --- |
| 5 V電源 | 1 Aを負荷・温度試験する。電源IC自体の2 A定格を完成基板の定格とはしない |
| SD 3.3 V | 連続500 mA、立上りを含むピークが750 mAを超えないカードを初版の選定条件にする |
| PDM 1.8 V | 8本＋クロック分配用、50 mAの設計枠 |
| アナログ補助電源 | 4口合計50 mA、1口10 mAをアダプター設計枠とする |
| 常時3.3 V | BLE・RTC・保持回路用。100 mAを設計負荷枠とする |
| 待機 | BLE接続可能広告1秒間隔、本体・SD・マイクOFF。12 V入力で25 µA以下を初版の室温目標とする。BMS・USB・接続中通信は別枠 |

待機値は**未実測の目標**。ICの代表値だけを足した保証値ではない。常時DC-DCの軽負荷効率、広告、RTC、OFF時漏れ、電池BMSを分けて測る。温度で増える漏れも確認する。容量20 Ahから運用日数を確定するのは録音率・実測電力が揃ってから。

B案ではSpresense本体の給電も停止して、電源LED、5 V→4 V LDO、リセット周辺の固定消費を止める。USB保守給電中は全体OFFにならない。

PDMのクロック分配は、電源OFF時のIoffが明示されたSN74LVC2G125DCTRを2個使う。Ioffはゼロ電流保証ではないため、停止時には上流クロックもLOW／Hi-Zにする。[TI SN74LVC2G125](https://www.ti.com/lit/ds/symlink/sn74lvc2g125.pdf)

PDM電源は独立して停止できる5 V→1.8 VのLDO構成なので、IM73D122×8本の代表電流7.84 mAに対し、マイク消費は約14.1 mW、LDO入力は約39.2 mW、差の約25.1 mWは損失となる（クロック回路・LDO自己消費を除く）。Rev.Aでは停止時の遮断と動作確認を優先し、録音時の電力最小化にはこの損失の削減余地がある。待機時間が長い運用と連続録音では改善の優先度が変わるため、試作の電力測定で判断する。

外部電源動作ではSD・マイクの電流を主基板の100極コネクタへ往復させず、拡張基板上の5V_SYSから直接分岐する。USBだけをつないだ場合は、まず書き込み・診断用途とする。8ch録音の初期試験は外部5 V電源を接続し、USB側・B-to-B端子の電流制限を越えない条件で行う。B-to-Bの5 Vは2端子を使い、各端子の定格0.3 Aを超えない。[Hirose DF40仕様](https://www.hirose.com/en/product/p/CL0684-4151-0-58)

## 回路図・配線で守る条件

1. Sony側のB-to-Bは100極・3 mm嵌合高。DF40HC(3.0)-100DS-0.4V(58)を採用候補とする。公式資料の(51)品と、メーカーの嵌合相手・端子図面を照合済みだが、CADでは全100端子とパッド番号を照合した。固定穴・中心・向きは[初期配置](cad/placement-review.md)で照合した。実際の嵌合、公差、3 mmスペーサーは未検証。
2. Spresenseのメインボードは50.0×20.6 mm。B-to-B位置、4個の固定点、USBの抜き差し空間、GNSSアンテナ周辺の禁止領域は公式DXF/寸法図に従う。目測で固定穴を配置しない。[Sony寸法図](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/CXD5602PWBMAIN1/board_dimensions/CXD5602PWBMAIN1_board_dimensions_en.pdf)、[設計ガイド](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/main_board_addon_board/en_design_guidelines.pdf)
3. 主基板4層はL1信号・部品、L2連続GND、L3電源・低速信号、L4信号・GNDを基本とする。SDクロックやPDMの下でGNDを分断しない。電源スイッチング部とアナログ入力を離す。
4. 一般信号の線幅／間隔は0.15 mm以上、機械穴viaは0.30 mm／ランド0.60 mmを初期値にする。電源線は電流・銅厚に応じて太くする。0.4 mmピッチ端子のランドはメーカー指定を優先し、一般則で変形しない。
5. SDの6線は短くまとめ、カード側に長いテスト枝を作らない。直列抵抗の追加はTXS系の動作と合わせて判断する。PDMクロックの各ケーブル枝には初期33 Ω、小基板DATA出力には初期100 Ωを用意し、実測で調整する。
6. マイク経路の4組は抵抗・容量・配線を揃える。接続点、AC結合前後、電源、クロックを測定できるパッドを置く。
7. PDM小基板は初期配置18×18 mm、アナログアダプターは32×24 mm。音孔・マイクランドはメーカー図面から起こす。ベント、音道、ガスケット、実際のアレイ外形は筐体工程で確定する。

JLCPCBのPCBA公開条件で0.4 mmピッチは対象範囲に入るが、これだけで100極コネクタの実装可否や小基板の単品実装を保証しない。小基板はパネル化、捨て基板、フィデューシャルを含む見積もりにする。[JLCPCB製造能力](https://jlcpcb.com/capabilities/Capabilities%2C/)、[PCBA能力](https://jlcpcb.com/capabilities/pcb-assembly-capabilities)

## 調達と実装の扱い

主要BOMの数量は基板1枚あたり（ベントは音孔あたり）。PDM8chは小基板を8枚、アナログ4chはアダプターを4枚使う。A-PUI／A-CMC／A-EM272は排他的な実装違いで、3種類のマイクやバイアス部品を同じ位置へ同時に実装しない。D-IM72は初回標準から外した比較候補。ケーブル・圧着端子・受動部品・取付ねじを含む全購入表はCADと筐体設計後に作成する。

暫定BOMは**部品登録／仕様確認**と**PCBA在庫確認**を分けた。JLCPCBの「JLCPCB Assembly」名義の登録や数セントの表示は部品そのものの販売価格とは限らず、Hirose純正コネクタの在庫として数えない。DF40のHirose名義LCSC登録はC6932320、JLC側の別登録C9900007647は実装サービスの登録として区別する。[LCSC](https://www.lcsc.com/product-detail/C6932320.html)、[JLC側登録](https://jlcpcb.com/partdetail/C9900007647)

TPS62932DRLR、TPS22918DBVR、GH6極コネクタはJLCのメーカー名義登録を確認した。他の部品もLCSC登録または正規調達からのConsignment/Global Sourcingを使える構成とする。今は発注・在庫確保・見積もり依頼は行っていない。

MEMSマイクはリフロー条件・ステンシル・音孔の扱いを指定し、音孔への吸着、エアブロー、超音波洗浄を避ける。ECMカプセルは後付け、音響ベントと接着材はリフロー後に取り付ける。PUI＋ベント、CMC防水比較、EM272J低雑音比較という選定を維持する。[IM73D122実装条件](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)

## CAD工程と試作後に残す項目

| 段階 | 残件 | 完了の判定 |
| --- | --- | --- |
| 回路図 | 保護素子とAC結合部の過渡電圧、SDの立上り・放電、全IC端子と受動部品の確定 | データシート照合、回路レビュー、ERC。未接続・電源競合を説明できる |
| 回路図 | GPIOグループ設定、SD挿入通知とautomountの連携 | 使用するボードパッケージ版でソフトウェア経路を照合。既存`SD.begin()`だけで再初期化できると仮定しない |
| PCB | 外形、B-to-Bと固定点、GNSS禁止領域、0.4 mmランド | メーカー図面との寸法照合、配置・配線、DRC |
| 製造前 | 部品の正式サフィックス、PCBA在庫、パネルと実装条件 | BOM/CPL/Gerberの同一リビジョン照合と製造側の確認 |
| 試作後 | SD停止・復帰、漏れ、突入、長時間書込み | 電源OFF時の逆給電なし、100回の停止・復帰、選定カードで連続記録とデータ照合 |
| 試作後 | 4ch/8chのノイズ・位相・同期 | 同一入力・ch識別・長時間記録を評価。現行48 kHz問題の再調査をここで実施 |
| 筐体後 | ベント・水滴・音道の影響 | 乾燥／濡れ／回復時の感度とch間位相を比較 |

同期試験を保留したことは「同期問題が解決した」という意味ではない。回路と配線の開発は先へ進め、定位用途の合格は実測後に判断する。

2026-09-20の製造前レビューで、Sony音声DVDDと拡張1V8_IOが別ネットであることを確認した。アナログ/PDMの電源停止時保護・隔離は[追加レビュー](cad/audio-power-domain-review.md)を参照。配線検査の合格のみで発注承認に進めない。
