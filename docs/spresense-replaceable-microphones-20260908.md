# Spresense拡張基板：交換式マイクとJLCPCB製造の仕様案

更新日: 2026-09-08。部品の仕様・公開登録情報を確認した選定案。回路図、基板配線、実機適合性、PCBA見積もりは未確定。

**現在の設計基準は[Rev.A回路設計仕様](../hardware/rev-a/README.md)。** 主要部品、電源構成、コネクタ・GPIO割当、停止／復帰手順は同資料とBOMへ具体化した。同期の追加実験はユーザーの指示で保留し、CAD設計を先に進める。本書はマイク選定の根拠を残す。

## 1. 決定済みの方針

- Spresenseメインボードを利用し、専用拡張基板を作る。
- PDMデジタルマイク8ch／アナログマイク4chを切り替える。
- SDカードはスリープ時に電源と信号経由の給電を遮断する。
- マイクは交換可能とする。主基板に特定のマイクを固定しない。
- マイクと本体は同じケース内に配置し、ケーブルは数～20 cm程度。
- アナログの標準候補はPUI AOM-5024L-HD-R＋音響ベント、防水比較用はCMC-6035-130T、低雑音比較用はPrimo EM272J。この3候補の位置付けはユーザー確認済み。実機評価による採用確定はこれから行う。
- JLCPCBでPCBを製造する。微細な部品はPCBAの利用を基本に検討する。
- 対象は鳥・環境音で、初版の最大サンプルレートは48 kHzとする（ユーザー確認済み）。16 kHzも評価条件に含める。PCMビット数は未確定。
- 電源は小型化を希望する一方、12 V蓄電池のみの運用も候補。現行では12 V・20 AhのLiFePO4をよく使用している。初版の電源部と入力電圧範囲は、この両方を踏まえて決める。
- 標準拡張ボードの48 kHz・アナログ4ch録音は、ユーザーの実験ではch間の同調が崩れ、定位に使用できなかった。原因は未確定。追加実験は保留し、基板開発を続ける。

## 2. 推奨する構成

**主基板＋交換式マイク小基板＋短いケーブル**とする。マイク小基板ごとに部品のフットプリントを変え、主基板側のコネクタ規格を共通にする。異なる型番を交換しても主基板を作り直す必要がない。

```mermaid
flowchart LR
  M1[交換式PDMマイク小基板 8枚] -->|各 数～20 cm| D[PDM入力コネクタ 8口]
  M2[アナログマイク・接続アダプター 最大4個] --> A[アナログ入力コネクタ 4口]
  D --> X[入力経路・電源の切り替え]
  A --> X
  X --> S[Spresenseメインボード]
  S --> SD[電源遮断付きmicroSD]
```

推奨マイクは標準小基板の実装候補であり、使える型番の限定ではない。既製マイクモジュールにも接続できるよう、ピン配列を公開し、2.54 mmピッチへの変換アダプターも用意できる構成とする。

### PDM側

- 8個のコネクタを設け、1個につき1マイクを接続する。Spresense側では2chずつ4本のDATA線にまとめる。
- 電源・信号レベルは1.8 Vを基準とする。3.3 V出力のモジュールは、必要な電源・レベル変換を備えたアダプターを介する。
- Rev.AはJST GH6極を採用し、1=VDD、2=GND、3=CLK、4=GND、5=DATA、6=LR_SELとする。[接続ピン表](../hardware/rev-a/interfaces.csv)
- 小基板のLR_SELを本体から指定し、同じ小基板をどのチャンネルにも挿せるようにする。市販モジュールのL/R固定ジャンパーとは競合させない。
- デジタルマイクにはPDMとI2Sがある。この8ch接続口はPDM用。I2S、USB、アナログのマイクを同じ端子に直結できる規格ではない。
- 20 cmであっても信号品質の保証は実測で行う。クロック分配バッファ、直列抵抗、GNDとの配線、8本同時接続時の負荷を検討する。クロックを止めたマイクや電源OFFのマイクへの回り込み給電も防ぐ。
- 交換は本体電源OFFで行う。ホットプラグ対応は初版に含めない。

### アナログ側

- 4口を設け、ECM、アナログMEMS、適合する外部プリアンプの出力をアダプター経由で接続できるようにする。
- アナログ用の電源・バイアスは、PDMの1.8 V電源と分離する。従来の2.0 Vに加え、PUI用3.0 V、EM419N用3.3 Vなどを交換アダプターで扱う。EM272Jの標準条件での評価用5 Vも検討するが、マイク電源とともに停止できる構成にする。
- ECM用の負荷抵抗とバイアスON/OFF、アナログMEMS用の独立電源を扱える構成にする。型番ごとの負荷抵抗や差動→単端変換は交換側に持たせると拡張しやすい。
- マイクへ供給する電圧と、Spresenseの入力へ印加できる信号範囲は別に扱う。AC結合・必要な減衰や増幅を設ける。
- XLRのファンタム電源、USBマイク、任意のラインレベルを直結する汎用オーディオインターフェースまでは初版の対象にしない。

Spresenseの内蔵音声入力はアナログ4chまたはデジタル8ch。全chを同じ方式に切り替える構成を採る。[Sonyハードウェアガイド](https://developer.spresense.sony-semicon.com/development-guides/?lang=ja&page=hw_docs)

## 3. PDMマイクの選定

**高感度・低雑音を優先する初回評価はIM73D122、省電力との比較はIM72D128V、調達上の代替候補はIM69D128S**とする。

下表の感度は1 kHz・94 dB SPLでのdBFS。電流は主に1.8 V・PDMクロック3.072 MHzの代表値で、ケーブル負荷やSpresense・SD・電源回路を含まない。自己雑音換算は`94 - SNR`による入力換算値で、実機測定値ではない。

| 用途 | 製品名 / 正式発注型番 | 感度 | SNR | 自己雑音換算 | 電流/本 | 耐水・防塵 |
| --- | --- | --- | --- | --- | --- | --- |
| 初回の第一候補 | IM73D122 / IM73D122V01XTMA1 | -26 dBFS | 73 dB(A) | 21 dB(A) | 980 µA | 部品単体IP57 |
| 省電力の比較候補 | IM72D128V / IM72D128VV01XTMA1 | -36 dBFS | 71.5 dB(A) | 22.5 dB(A) | 430 µA | 部品単体IP57 |
| 代替候補 | IM69D128S / IM69D128SV01XTMA1 | -37 dBFS | 69 dB(A) | 25 dB(A) | 520 µA | 部品単体IP57 |

仕様出典: [IM73D122](https://www.infineon.com/part/IM73D122)、[IM72D128V](https://www.infineon.com/ja/part/IM72D128V)、[IM69D128S](https://www.infineon.com/part/IM69D128S)。

IM73D122はIM69D128Sより同じ音圧に対して11 dB大きいデジタル出力が得られ、自己雑音換算も4 dB低い。後処理でゲインを上げてもマイク自体のSNRは改善しないため、小さな鳴き声には感度と自己雑音を両方評価する。

一方、8本のマイクだけの電流は、IM73D122が7.84 mA、IM72D128Vが3.44 mA、IM69D128Sが4.16 mA。1.8 Vではそれぞれ約14.1／6.2／7.5 mWとなる。IM72D128VはIM73D122に対してSNR差が1.5 dBで、マイク部分の消費電力は半分以下になる。ただし出力感度は10 dB低く、録音形式と後段処理を含めて比較する必要がある。

**IM72D128Vと従来のIM72D128は別製品。** 430 µAの製品を発注する型番は`IM72D128VV01XTMA1`で、`IM72D128V01XTMA1`と取り違えない。[メーカーの新製品案内](https://www.infineon.com/technology-news/2025/INFPSS202509-145)

### Spresenseへの適合確認

3候補とも1.8 V動作とPDM出力を備えるため、電気的な候補として適合する。ただしSpresenseとの8ch実機動作は未検証。PDMクロック周波数・デューティ比・エッジ・DATA有効時間を確認して採用を確定する。

IM73D122は3.072 MHzで73 dB(A)、1.536 MHzでは71 dB(A)。低消費モードのSNRを高性能モードの値と混同しない。IM72D128Vの高性能クロック帯は最大3.4 MHzであり、96/192 kHz録音を希望する場合は音声帯域・PDMクロックを含めて再検討する。[IM73D122データシート](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)、[IM72D128Vデータシート](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im72d128v-datasheet-en.pdf)

小基板はマイクの近傍にメーカー推奨のデカップリングを実装する。入力の切り替え時はSpresenseのマイク種別・ゲイン設定も切り替える。微小音評価では24 bit WAVを候補にし、実際の録音API設定とファイル形式を確認する。

## 4. アナログマイクの候補

現行CME-1538-100LB（58 dBA）を基準に再比較した結果、**PUI AOM-5024L-HD-Rを初回の第一候補、Primo EM272Jを80 dB級の比較候補**とする。電源・電流・国内向け調達・PCBA条件の詳細は[アナログマイク比較](analog-microphone-comparison-20260908.md)にまとめた。

| 型番 | 感度（0 dB = 1 V/Pa） | SNR | メーカー掲載の電源条件 | 用途 |
| --- | --- | --- | --- | --- |
| AOM-5024L-HD-R | -24 dBV/Pa | 80 dBA | 3.0 V | 高感度・低雑音。初回評価の第一候補 |
| EM272J | -28 dBV/Pa | 80 dBA | 標準5.0 V、動作3～10 V | 低雑音の比較候補。3.3 V時の性能は別評価 |
| EM419N | -29 dBV/Pa | 75 dB | 3.3 V | 小型・高感度。AudioMothの外付けマイクにも使用 |
| EM419NM1 | -32 dBV/Pa | 75 dB | 1.8 V | 低電圧で使う交換候補 |
| EM413 | -40 dBV/Pa | 74 dBA | 2.0 V | 最大110 µA。省電力ECM候補 |
| IM73A135 | -38 dBV/Pa、差動 | 73 dBA | 通常モード代表2.75 V | 部品単体IP57。差動変換アダプターを検討。3.3 V直結不可 |
| CMC-6035-130T | -42 dBV/Pa | 70 dBA | 2.0 V | IP67。防水ECMの交換候補 |

出典: [PUI仕様](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[Primoの電源・負荷抵抗仕様](https://primomic.com/products/)、[EM272J詳細仕様](https://www.primocorp.co.jp/product-corp/fileview/11/EM272J.pdf)、[IM73A135仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73a135-datasheet-en.pdf)、[CMC-6035-130T仕様](https://www.sameskydevices.com/product/audio/microphones/electret-condenser-microphones/cmc-6035-130t)。

アナログのdBV/PaとPDMのdBFSは直接比較しない。また、アナログ機ではSpresenseのADC・入力アンプの雑音が加わるため、マイク単体のSNRがそのまま録音システムのSNRになるわけではない。PUI・Primoの上記ECMは屋外でベント付き構造を前提にする。CMC-6035-130TのIP67も筐体全体の防水保証ではない。ECMのはんだパッドはリフロー対応を意味せず、カプセルを後工程で接続する構成を基本に検討する。

## 5. 防水と音響ベント

InfineonのIP57表記はマイク部品の耐性であり、主基板・コネクタ・筐体まで防水になったという意味ではない。IM73D122の水没試験は1 m・30分の一時浸漬後、取り出して2時間後に評価する条件。水滴が付着したまま通常の周波数特性で録音できることや、浸水中に録音できることの保証ではない。[IM73D122データシート・Product validation](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)

ケース内のマイク小基板は、次の音の経路を想定する。

`外気 → 交換可能なベントまたは保護メッシュ → 短い音道とガスケット → PCBの音孔 → MEMSマイク`

AudioMothの現行ケースには**GORE GAW334**が使われている。旧ケースはPorelle製だったが、開発者は現行品への変更を説明している。[Open Acoustic Devicesの説明](https://www.openacousticdevices.info/group/support-forum/discussion?page=eyJhdHRyaWJ1dGVzIjp7InBrIjoiI3Byb3RvUmVwb3NpdG9yeS1mZWVkLWl0ZW1zI2NiYTdlOTFiLTRhZTUtNDllNy1hMTYzLTMxYTUwZjUzMjY4OCIsImdzaV9zazEiOiIxOTcwLTAxLTAxIzE3Njk0MzY2MTEiLCJzayI6ImUyMGU3NDIzLTkxZGMtNGJjYi05YmI3LTg5ZGZlN2Y5NTcxYSIsImdzaV9wazEiOiIjcHJvdG9SZXBvc2l0b3J5LWZlZWQtaXRlbXMjY2JhN2U5MWItNGFlNS00OWU3LWExNjMtMzFhNTBmNTMyNjg4In19)、[現行AudioMoth製品情報](https://www.openacousticdevices.info/audiomoth)。

最初からベントを取り付けられる座面を確保し、IP57マイク＋保護メッシュと、IP57マイク＋GAW334を比較できるようにする。ベントは音の減衰や周波数・位相特性に影響するため、最終的な筐体で評価する。ベントや音孔・ガスケットの寸法は8本でそろえ、交換後に同じ位置へ戻せる構造にする。コネクタはケース内の乾いた側に置く。

## 6. JLCPCBでの調達・実装

公開情報を確認した範囲を以下に区別する。部品番号の登録は、即納在庫やPCBAの受注確定を意味しない。

| マイク | 登録情報 | 今回確認できたこと |
| --- | --- | --- |
| IM73D122V01XTMA1 | JLCPCB / LCSC C5563886 | JLCPCBのExtended部品として掲載。実装に使える在庫数・最終単価は未確認 |
| IM72D128VV01XTMA1 | LCSC C36405960 | LCSC掲載、検索時点で在庫0の表示。JLCPCBの直接利用可否は未確認 |
| IM69D128SV01XTMA1 | LCSC C6276231 | LCSC中国サイトに掲載。JLCPCBの実装用在庫数は未確認 |

出典: [JLCPCB IM73D122](https://jlcpcb.com/partdetail/6481928-IM73D122V01XTMA1/C5563886)、[LCSC IM72D128V](https://www.lcsc.com/product-detail/C36405960.html)、[LCSC掲載在庫表](https://www.lcsc.com/category/54.html?brand=330)、[LCSC IM69D128S](https://item.szlcsc.com/7222438.html)。IM72D128Vは[Mouser日本向けページ](https://www.mouser.jp/ja/ProductDetail/Infineon-Technologies/IM72D128VV01XTMA1?qs=sGAEpiMZZMsjQEIlrQmtZZtk3cP1onP%2FYerj5rq1wdsN6h7Qd1epTw%3D%3D)でも在庫0を確認した。販売先全体の在庫を網羅した調査ではない。

JLCPCBには公開部品庫のほか、Pre-order、Global Sourcing、Consignment、New Parts Requestがある。必要部品が標準在庫になくても、これらの経路で調達・実装できるか確認する。今回はアカウント操作、見積もり依頼の送信、購入、発注を行っていない。[JLCPCB調達方法](https://jlcpcb.com/help/article/pcba-parts-sourcing-instruction)

主基板のB-to-Bコネクタ、電源IC、SDレベル変換、小基板のMEMSマイクはPCBAを優先する。音響ベントとガスケットはリフロー後の筐体組み立てで取り付ける。ロック付きケーブルは既製の圧着済み品または組み立て済みハーネスを使い、ユーザーによる微細な半田付けを避ける。

MEMSマイクについてはメーカー指定の音孔・ステンシル・部品方向を使い、音孔への吸着・エアブロー・超音波洗浄を避ける。これらはメーカーの組み立て条件であり、JLCPCBが実施可能と確認済みという意味ではない。IP57でも製造時の取り扱い制限は残る。[IM73D122データシート・Reflow soldering and board assembly](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)

製造注記の草案（未送信）:

> MEMS microphone assembly: follow the manufacturer's current footprint, stencil, reflow and handling instructions. Keep the acoustic port clear of solder, flux, adhesive and coating. Do not apply vacuum pickup at the acoustic port, air-blow cleaning or ultrasonic cleaning. Use an appropriate no-clean assembly process and protect the port during depanelization. Confirm the proposed manufacturing process before production. Acoustic vents and gaskets are fitted after reflow.

上記はメーカー条件に基づく作業指示案。実装可否や音響検査の提供範囲は製造見積もり時に確認する。通常の電気検査のみでマイクの感度・自己雑音が保証されたとは扱わない。

## 7. 初回試作の進め方

1. 主基板のPDM8口／アナログ4口と、マイク小基板の共通コネクタ規格を回路図に落とす。マイク依存部品と電源条件は交換側で吸収する。
2. IM73D122を載せる小基板を初回の音響評価用として設計する。IM72D128Vは同じ接続規格の別実装候補とし、調達可能になった時点で比較する。
3. まず2本、次に8本で動作確認する。20 cmの配線と全マイク接続時に、波形、データ欠落、電源OFF時の漏れを測る。
4. 8ch・48 kHzの同期、個体間感度・位相、起動ごとの時間差の再現性を評価する。定位評価では原則として8本とも同一型番・同一動作モードでそろえる。
5. ベントと最終筐体を付けた状態で、乾燥時・水滴付着時・乾燥回復後の音響特性を比較する。
6. 録音・SD書き込み・待機の電力を電池端で測る。部品単体の電流値と完成機の寿命を区別する。

コネクタ・ピン割当、入力電源回路はRev.A仕様へ具体化した。未確定事項は、48 kHz同調不良の原因と対策、保護素子など一部部品、実配置後の基板外形、最終PCMビット数、使用SDカード、PCBA調達条件。回路図とPCBの検証前には、製造用Gerber/BOM/CPL完成とはしない。

## 8. マイク候補合意後の設計順序

今回合意した3種類はアナログ4ch側の候補。8ch側はPDMを使用する。アナログ8chを必要とする場合は外付けADCなど構成の再検討が必要になるため、現行設計の対応範囲と区別する。[Sonyの音声入力仕様](https://www.sony-semicon.com/en/products/spresense/index.html)

| 順序 | 次に決めること | 判断の目的・当面の進め方 |
| --- | --- | --- |
| 保留 | 標準拡張ボードでの48 kHz・4ch同調不良の原因 | 受領WAVの構造整合は確認済み、原因は未確定。追加実験は試作後の評価に回し、基板開発を継続する。[調査メモ](spresense-48khz-sync-investigation-20260908.md) |
| 1 | PCMビット数、録音スケジュール、必要運用日数 | 最大48 kHzは合意済み。24 bitは微小音評価の候補で、対応設定・連続記録を実機確認する。録音率からSD容量と平均消費電力を決める |
| 2 | 基板への入力電圧、電源部、待機電流の目標 | 現行12 V・20 Ah LiFePO4を使いつつ小型電源への移行も可能にする。録音基板と電源部を分ける案を優先して検討し、電池種・充電回路を録音基板へ固定するかは必要性から決める |
| 3 | 録音／待機／起動時の電源状態とSDの停止・復帰手順 | SD、マイク、レベル変換・クロック回路の給電を整理し、RTCなど必要な部分を維持する。電源OFF時の信号経由の給電も防ぐ |
| 4 | 共通コネクタ、マイク別バイアス、アナログ／PDM切替方式 | 誤挿入しにくい別形状のコネクタと圧着済みケーブルを候補にする。初版は電源OFFで物理切替し、ソフト設定を一致させる案。ソフトによる自動経路切替は必要性を判断して決める |
| 5 | マイク配置、ケース外形、ベントの取付寸法 | 大きさの異なるECMとMEMSで交換時も音響位置を再現する。音道・ガスケット・ベント座面と、主基板の固定穴を先に決める |
| 6 | 最小評価構成、検査点、PCBA範囲 | PUIの少数ch評価と、PDM8ch・20 cm配線での同期・信号品質評価を行う。電流測定点、SD信号・マイク電源のテスト点を回路図に設け、結果を初回PCBへ反映する |

### 容量・消費電力の前提

8ch・48 kHz・24 bitを3 byte/sampleのPCMで保存する場合、音声データは約1.152 MB/s、約4.15 GB/録音時間、5分ファイルで約346 MB（10進表記、ヘッダー等を除く）。同じ条件のアナログ4chでは半分になる。保存可能日数は録音率と使用可能なSD容量で決まり、常時録音と間欠録音を分けて見積もる。

電池寿命は、電池側で測った録音電力・待機電力・起動終了処理のエネルギーから見積もる。DC-DCの自己消費、GNSS同期、LED、USB関連回路も含める。現行スケッチのタイムラプス用setupは`setRTC()`を呼び、その中でGNSSを起動している。時刻精度の要件に応じて同期頻度・待ち時間を検討する。コードはこの段階では変更していない。

### SD遮断の回路とファームウェアを一緒に決める

停止時は、録音データの排出・WAVヘッダー確定・ファイルとファイルシステムの同期を済ませ、カードへの書き込み完了を確認する。その後にバスを停止・隔離してSD電源を遮断する。復帰時は電源の安定とインターフェースの再初期化を確認してからマウント・録音を開始する。具体的なAPIと順序はSpresenseドライバの制約に合わせて確定する。

現行スケッチはDSPファイルを`/mnt/sd0/BIN`から読み込む設定なので、その構成を維持する場合は音声初期化までにSDが使える必要がある。プルアップ抵抗の給電先、変換ICのpowered-off protection、GPIOの起動初期状態まで確認する。ロードスイッチだけで回り込み給電を防げるとは限らない。[TIの電源OFF時の信号保護解説](https://www.ti.com/document-viewer/lit/html/scda015)

### 基板配置前に確認する音響条件

既存READMEでは定位検証済みの録音条件は16 kHz。ユーザーは標準拡張ボードの48 kHz・アナログ4chで同調不良を実際に観測したと説明している。原因は未確定。新基板では、ch間遅延、起動を繰り返した際の遅延再現性、SD書き込み中の欠落を検証する。8本に増やすだけで既存の問題が解消したとは判断しない。

既存の直径8 cmという配置は暫定とし、対象周波数・定位手法・必要精度から再検討する。半波長条件は位相差の曖昧さを見る一つの基準で、あらゆる定位手法の絶対的な上限ではない。ケースとベントを付けた状態で評価し、同一アレイのマイクは型番・動作条件を揃える。

直近の設計成果物は[Rev.A設計資料](../hardware/rev-a/README.md)にまとめた。ブロック図、回路接続仕様、電源状態表、接続ピン表、主要BOMを基にCAD回路図へ進む。同期の追加実験、ケース・音孔の最終寸法は後続工程で扱う。
