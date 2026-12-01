# Rev.A 回路接続仕様

更新2026-09-09。設計レビュー用。[全6プロジェクトの初期回路図](cad/README.md)はKiCad・ERC・静的接続確認まで完了。アナログ保護の温度/過渡、PCB、実機での電気的検証は未完了。

2026-09-09更新: B案＋MDBT42Q-512KV2＋LT8606常時電源を採用。[常時BLE・電源保持・UART隔離の接続仕様](power-control.md)と[部品端子表](power-control-nets.csv)を追加した。以下のU101 ENと終了手順も同構成に更新した。

## 1. 電源基板 PWR12

入力はJ101（1=12V_BAT、2=GND）、出力はJ102（1=5V_EXT、2=GND）。12 V側はJST B2P-VH(LF)(SN)、5 V側はB2B-PH-K-S(LF)(SN)を使う。主基板J2も後者で1=5V_EXT、2=GND。初版は充電回路を載せず、保護付き電池から給電する。[JST VH](https://www.jst-mfg.com/product/pdf/eng/eVH.pdf)、[JST PH](https://www.jst-mfg.com/product/index.php?search_product=B2B-PH-K-S&type=1)

```mermaid
flowchart LR
  J101[12V_BAT\nJST VH 2極] --> F101[1 Aヒューズ]
  F101 --> Q101[逆接保護 P-MOS]
  Q101 --> U101[TPS62932DRLR\n500 kHz / PFM]
  U101 --> L101[10 µH]
  L101 --> COUT[出力コンデンサー]
  COUT --> J102[5V_EXT\nJST PH 2極]
```

保護後入力VIN_PROTECTEDからU102=LT8606の常時3.3 Vも生成する。追加J103↔carrier J4で3V3_AON/GND/MAIN_RUN/GNDを接続する。[追加電源回路](power-control.md#2-lt8606の接続初期値)を参照。

U101の接続初期値:

| Pin | 信号 | 接続 |
| --- | --- | --- |
| 1 | RT | 開放、500 kHzの設定。メーカー指定の設定方法を維持 |
| 2 | EN | MAIN_RUN。U101直近のR120=100 kΩでGNDへ。VINへのプルアップは実装しない。制御未接続時OFF |
| 3 | VIN | 逆接保護後、10 µF×2＋100 nFを近接配置 |
| 4 | GND | 連続GND。入力バイパスとの高周波ループを短くする |
| 5 | SW | L101へ |
| 6 | BST | SWとの間に100 nF |
| 7 | SS | GNDへ33 nF、初期ソフトスタート約5 ms |
| 8 | FB | 出力から536 kΩ、GNDへ102 kΩ（各0.1%推奨）。公称約5.004 V |

L101はSPM5030T-100M-HZ（10 µH）を候補とする。5 V・1 A、VIN=16 V、500 kHzの理想計算で電流リップル約0.69 App、ピーク約1.34 A。インダクターの代表定格2.6 Aより低いが、Lが−20%の場合は約0.86 App／1.43 Aとなる。温度、電流制限時・短絡時の飽和はPCB・試作段階の評価に残す。出力は22 µF×2＋100 nFから開始し、5 Vバイアス時の実効容量を確認する。[TPS62932設計例](https://www.ti.com/lit/ds/symlink/tps62932.pdf)、[TDKインダクター](https://product.tdk.com/en/search/inductor/inductor/smd/info?part_no=SPM5030T-100M-HZ)

帰還抵抗はTI例の10倍にして常時分圧電流を約7.84 µAへ抑える案。入力漏れ・周辺ノイズへの感度が上がるため、測定で不安定なら53.6 kΩ／10.2 kΩへ戻す。高抵抗化した状態の安定性を確認済みとはしない。

逆接保護Q101はAO3407Aを候補とし、**Dを電池側、Sを保護後側**にする。Gは1 MΩを介してGND、G-S間には12 Vクランプ用ツェナーを置く。正負電圧時のボディダイオード向きを回路図で検査する。F101はLittelfuse 0451001.MRL（1 A）、D101はLittelfuse SMBJ16A、D102はNexperia BZT52H-C12,115を選定した。D101のKはQ101の後段VIN_PROTECTED、AはGNDへ接続し、逆接でTVSが順方向導通する経路を作らない。ヒューズの突入・故障電流協調と配線込みの過渡電圧は未検証。[部品仕様と残件](cad/README.md)を参照。[AO3407A](https://www.aosmd.com/res/data_sheets/AO3407A.pdf)

## 2. 5 Vの受け入れ

主基板J2からの5V_EXT（4.75〜5.25 V）をU2=LM66100DCKRへ入れ、OUTを5V_SYSへ接続。CEはVOUTと同じ5V_SYS、STは初版未使用（A-routing-8でCEの誤ったGND接続を修正）。5V_SYSはSpresense J1のpin 2/4へ接続し、SD／マイクへの電源はこの基板内で分岐する。USB側へはSonyメインボード既設のダイオード経路を利用する。LM66100は外部電源側への逆流を抑える。[LM66100](https://www.ti.com/lit/ds/symlink/lm66100.pdf)

B-to-B pin 76/78のACP_VSYSには5 Vや12 Vを接続しない。pin 1/3の3.3V_AUは本設計のSD電源として使用せず、必要なら電圧観測パッドだけを置く。pin 79の1.8 VはMCU側ロジック基準として使い、外部の1.8 V電源と並列接続しない。

## 3. microSDの遮断回路

ネット名:

- `1V8_IO`: Spresense J1-79。
- `1V8_SD`: U4=TPS22918で1V8_IOを切替。ONはSD_A_PWR。QODをVOUTへ接続、CTは初期1 nF。
- `3V3_SD`: U3=TPS62840で5V_SYSから生成。ENはSD_CARD_PWR。VSETは267 kΩで3.3 V、MODE/STOPはGND。L3=DFE201612E-2R2M=P2の2.2 µH、入力C3=10 µF、出力C4=22 µF。実効容量と過渡電流を確認。
- `SD_IO_EN_N`: U5/U6のアクティブLOWイネーブル。1V8_IOへ100 kΩでプルアップし、起動中は隔離。

U5/U6=TMUX1574PWRはVDD=1V8_SD。SELはGND。各D端子をSpresense側、SxA端子をU7=TXS02612側に接続する。SxBは未接続。使わない2回路の端子も未接続とする。

| 信号 | J1 | 隔離用スイッチ | U7 TXS02612 A側 | カード側B0 | microSD端子 |
| --- | ---: | --- | ---: | ---: | ---: |
| DAT0 | 87 | U5 D1→S1A | 6 | 18 | 7 |
| DAT1 | 89 | U5 D2→S2A | 7 | 16 | 8 |
| DAT2 | 91 | U5 D3→S3A | 1 | 23 | 1 |
| DAT3 | 93 | U5 D4→S4A | 3 | 22 | 2 |
| CMD | 85 | U6 D1→S1A | 4 | 20 | 3 |
| CLK | 83 | U6 D2→S2A | 9 | 19 | 5 |

U7のVCCA pin 5は1V8_SD、VCCB0 pin 21は3V3_SD、VCCB1 pin 17は1V8_SDへ接続する。SEL pin 24はGNDに固定してB0を使用し、SpresenseのAP_CLKからは切り離す。GND pin 2/11と露出パッドはGNDへ。各電源に100 nF。未使用B1信号はNC。カードVDD pin 4=3V3_SD、VSS pin 6=GND。[TXS02612端子図](https://www.ti.com/lit/ds/symlink/txs02612.pdf)

カードCMD/DATはTXS02612内蔵のプルアップを使用する。A-routing-7で予備外部抵抗R10〜14と長い分岐を削除した。内蔵抵抗はLOW時40 kΩ、HIGH時4 kΩ、未選択側70 kΩ（[TI仕様p.4](https://www.ti.com/lit/ds/symlink/txs02612.pdf#page=4)）。CLKにプルアップを付けない。カード電源と変換器の電源を止める際は、**まず信号の隔離を成立させる**。

ソケットJ3=DM3AT-SF-PEJM5の検出接点は、メーカー図面で未挿入時OPEN、挿入時CLOSEDと確認した。検出接点AをGND、Bを`CD_RAW_N`とし、1V8_IOへ1 MΩでプルアップする。カード信号8端子と検出接点A/Bを混同しない。U8=SN74AUP1G126DBVRのAへ接続し、OE=`SD_DETECT_EN`（100 kΩでGND）、YをJ1-82へ接続。Y側は1V8_IOへ100 kΩ。未挿入と電源停止中はHIGH、カード挿入・電源投入後の通知時だけLOWが届く。CADでは9番=CD-B、10番=CD-Aに対応し、SHパッドをGNDへ接続した。[Hirose DM3カタログp.3](https://www.hirose.com/product/download/?distributor=mouser&lang=en&num=DM3AT-SF-PEJM5&type=catalogue)、[TI検出バッファ](https://www.ti.com/lit/ds/symlink/sn74aup1g126.pdf)

現行Arduinoパッケージ3.4.7の`SDClass::begin()`は`/mnt/sd0/`の存在を最大2秒待つ実装で、電源再投入や再マウントを直接実行しない。[ローカルSDHCI.cpp](/Users/okamoto/Library/Arduino15/packages/SPRESENSE/hardware/spresense/3.4.7/libraries/SDHCI/src/SDHCI.cpp:58)

NuttX上流のSpresense実装はCDをLOW=挿入と扱い、両エッジ検出とautomountへの通知を備える。ただし上流masterは当該Arduinoバイナリーのソース版を証明しないため、実際に使用する版で同じ経路を確認する。[NuttX上流ソース](https://github.com/apache/nuttx/blob/master/boards/arm/cxd56xx/spresense/src/cxd56_sdcard.c)

## 4. アナログ／PDMの経路切替

**2026-09-20製造前レビュー：J1.79の1V8_IOは音声ICのDVDD（1.8V_ACP）と別ネット。U11有効中に音声電源だけが落ちる条件を現行クランプだけでは保護保証できない。[音声電源の確認と対策残件](cad/audio-power-domain-review.md)を参照。**

U11=TMUX1574PWRを用いる。VDD=1V8_IO、GND=GND。SEL=`MIC_MODE`、EN=`MIC_SWITCH_EN_N`（R20で1V8_IOへ100 kΩ）。MIC_MODEはSW1=C&K JS102011SAQNの2番共通へ接続し、1番GND=ANA、3番1V8_IO=PDM。Spresenseも同じネットを入力で読む。内部プルダウンがあるので、接点開放時の基準はANAとなる。

| 回路 | D（Spresense側） | SxA（ANA） | SxB（PDM） |
| --- | --- | --- | --- |
| 1 | J1-5 / ACP_MICA | JA1のAC結合後 | JD1/JD2のDATA |
| 2 | J1-7 / ACP_MICB | JA2のAC結合後 | JD3/JD4のDATA |
| 3 | J1-9 / ACP_MICC | JA3のAC結合後 | JD5/JD6のDATA |
| 4 | J1-11 / ACP_MICD | JA4のAC結合後 | JD7/JD8のDATA |

JA各口のAOUTは、33 kΩの直列抵抗と1 µFのAC結合を経由してSxAへ。結合後のANA_INからGNDへ1 MΩ、DA1〜4=BAT54S,215を1番GND・2番1V8_IO・3番ANA_INで接続する。これは過渡電流を抑える初期保護候補で、**低温・長い過渡・漏れ・電源レールへの注入は未評価。保護成立を保証した製造用回路ではない。** 選定根拠と雑音・減衰は[録音系レビュー](cad/recording-review.md)を参照。デジタルのSxB経路にはAC結合コンデンサーを入れない。

外部アナログ信号のDCを切って、CXD5247自身の入力バイアスを使う。Sony資料の代表条件AVDD_MIC=1.8 Vでは、入力DC=0.9 V、0 dBゲインでフルスケールは0.9 Vpp、入力インピーダンスは50 kΩ。動作時の設定を確認して入力上限を決める。33 kΩ・100 Ω・50 kΩ∥1 MΩ・1 µFの一次モデルでは下限1.9717 Hz、通過帯域−4.5839 dBとなる。全アダプター・保護素子・入力インピーダンスを含む位相は実測する。[CXD5247技術資料p.35](https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf)

J1-13/15のMICBIASは使わず、外部電源から適切なバイアスを供給する。ソフトウェア側で未使用BIASを停止できるかは音声設定と合わせて確認する。

## 5. PDM8chとマイク小基板

U10=TPS7A2018PDBVRで5V_SYSから1V8_PDMを生成、EN=`PDM_PWR`、入力1 µF・出力4.7 µF。U12/U13=SN74LVC2G125DCTRも1V8_PDMで動作させ、合計4入力にJ1-20のACP_CLK_DMICを接続する。各出力はペア2本へ分岐し、各枝の根元に33 Ω。各ICはpin 8=VDD、4=GND、2/5=入力、6/3=出力、1/7=アクティブLOW OE。OEはGNDに固定し、電源で停止する。各ICに100 nF、クロック入力共通ネットに100 kΩ pulldownを置く。

このバッファはIoffによる電源OFF時の保護を備える。データシートのVCC=0 V、入力または出力5.5 VでのIoff上限は±10 µAで、漏れゼロを保証しない。待機電流を抑えるため、電源を切る前に上流クロックを停止しLOW／Hi-Zにする。

| DATAバス | 接続口 | LR=GND | LR=1V8_PDM |
| --- | --- | --- | --- |
| A | JD1、JD2 | JD1 | JD2 |
| B | JD3、JD4 | JD3 | JD4 |
| C | JD5、JD6 | JD5 | JD6 |
| D | JD7、JD8 | JD7 | JD8 |

初回小基板はIM73D122V01XTMA1。1=DATA、2=VDD、3=CLOCK、4=LR、5=GND。VDD直近1 µF（CD1、2026-09-20更新）。DATAは100 Ωを経てコネクタへ。LRはコネクタ指定に従い、異なるL/R固定ジャンパーと競合させない。メーカー仕様ではLR=GNDが立下りでDATAを駆動、LR=VDDが立上りで駆動する。WAV内のch番号はSony側のマッピングも含むため、試作時のch識別で確定する。[IM73D122 p.10–11](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)

3.072 MHzの半周期は約162.8 ns。IM73D122のDATA有効までの最大100 nsに、分配バッファ、往復配線、受信側setupを加えて評価する。20 cm配線とバッファを含む余裕はまだ実測していない。CLKのデューティ、overshoot、DATAのHi-Z切替を8本接続時に確認する。[SN74LVC2G125](https://www.ti.com/lit/ds/symlink/sn74lvc2g125.pdf)

小基板の音孔・ランドはIM73D122の図面に基づく初期案を作成した。6分割ステンシル窓は近似形状のため、マスクと併せてPCBA準備時に正式化する。IM72D128Vは同じケーブル規格で別小基板を作る候補で、フットプリント互換を仮定しない。

## 6. アナログ交換アダプター

同じECMアダプター回路の部品違いとして3構成を定義する。

| 実装 | マイク | バイアス源 | RL |
| --- | --- | --- | --- |
| A-PUI | AOM-5024L-HD-R | TPS7A2030PDBVR、3.0 V | 2.2 kΩ |
| A-CMC | CMC-6035-130T | TPS7A0220PDBVR、2.0 V | 2.2 kΩ |
| A-EM272 | EM272J | 5V_ANをRCで平滑化 | 3.9 kΩ |

RLはECMの電源負荷抵抗であり、マイク端子の電圧がそのまま上表の電圧になるという意味ではない。EM272Jの5V_ANは外部5 V電源の誤差・配線降下を含む公称値。5 V標準条件との比較ではアダプター上の電圧を測って記録する。[PUI](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[CMC](https://www.sameskydevices.com/product/audio/microphones/electret-condenser-microphones/cmc-6035-130t)、[Primo](https://www.primocorp.co.jp/product-corp/fileview/11/EM272J.pdf)

CMC用の2.0 Vには、正式発注型番を確認できたTPS7A0220PDBVRを使う。TPS7A20の2.0 V品があると推定して型番を作らない。TPS7A02は省電力用であり、PUI用TPS7A20と同等の低雑音電源とは扱わない。RC後のバイアス雑音を測り、CMCの自己雑音比較を制限する場合は低雑音電源へ変更する。[TPS7A02](https://www.ti.com/lit/ds/symlink/tps7a02.pdf)

```mermaid
flowchart LR
  V[5V_AN] --> B[型番別バイアス\nRC平滑化]
  B --> RL[RL]
  RL --> ECM[ECMの＋端子]
  ECM --> C[入力AC結合 1 µF]
  C --> AMP[OPA376\n1倍 / 約4倍]
  AMP --> R[100 Ω 出力抵抗]
  R --> OUT[AOUT\n4極コネクタ]
  V --> L[TPS7A2033\n3.3 V]
  L --> AMP
  L --> REF[VREF 1.65 V\n10k / 10k＋47 µF]
  REF -.-> AMP
```

増幅版の初期値:

- OPA376AIDBVR、3.3 V動作。電源用TPS7A2033PDBVRをマイクバイアスと分ける。
- アダプター内LDOのENは5V_ANへ接続する。各LDOに入力／出力1 µF以上を近接配置し、後段RCの47 µFだけで代用しない。OPA376の電源にも近接100 nFを置く。
- 非反転入力は1 µFでAC結合し、100 kΩでVREFへバイアス。
- 反転入力からVREFへ10 kΩ、出力から反転入力へ30.1 kΩ。ゲイン約4.01（約12.1 dB）。帰還抵抗を短絡する2極ジャンパーで1倍にする。
- VREFは10 kΩ/10 kΩと47 µFで作る。バイアス源の雑音と立上りを含め、初期は電源投入後2秒の整定時間を確保する。実測で短縮する。
- マイクバイアスには100 Ω＋47 µFを初期RC値として設ける。直流電流による電圧低下とコンデンサーの実効容量を測定する。
- AOUTは100 Ωを介してケーブルへ。通常DCは約1.65 V。出力振幅はSpresense入力の上限を超えないよう設定する。

初期設定は**アダプター1倍、Spresenseゲイン0 dB**。小音量評価で4倍を試す。PUIの感度−24 dBV/Paでは94 dB SPLで約63 mVrms、4倍で約253 mVrmsとなる。前述の0.9 Vpp（約318 mVrms）に近いため、大きな音への余裕は小さくなる。従来スケッチの10 dBゲインを無条件に重ねない。OPA376の追加電流は代表760 µA/本。[OPA376](https://www.ti.com/lit/ds/symlink/opa376.pdf)

パッシブ版はOPA376・その電源を実装せず、カプセル出力をAOUTへ接続する。ただしAOUTのDC上限0〜3.3 Vを満たす構成に限る。特にEM272Jはバイアス／個体電流によって直流値が変わるため、増幅版を標準とし、パッシブ互換を自動的に認めない。

## 7. 制御GPIOと状態

端子はSpresenseメインボード直結の1.8 V。既存Arduino Uno形状の3.3/5 V I/Oと混同しない。別機能に使う場合は割当を変更する。

| 制御名 | Arduino | B-to-B | 起動・待機の既定値 |
| --- | --- | ---: | --- |
| SD_A_PWR | D6 / PWM0 | 39 | LOW、100 kΩ pulldown |
| SD_CARD_PWR | D5 / PWM1 | 41 | LOW、100 kΩ pulldown |
| SD_IO_EN_N | D9 / PWM2 | 31 | HIGH、100 kΩ pullup to 1V8_IO |
| SD_DETECT_EN | D3 / PWM3 | 45 | LOW、100 kΩ pulldown |
| AN_PWR | D10 / SPI4_CS_X | 29 | LOW、100 kΩ pulldown |
| PDM_PWR | D11 / SPI4_MOSI | 27 | LOW、100 kΩ pulldown |
| MIC_PATH_EN_N | D12 / SPI4_MISO | 25 | HIGH、100 kΩ pullup to 1V8_IO |
| MIC_MODE | D13 / SPI4_SCK | 23 | 入力、スイッチでANA=0 / PDM=1 |

PWM0〜3とSPI4グループをGPIOとして専有する。SPI4やPWM/I2C1を後から有効にしない。SDは専用SDIO、音声は内蔵マイク経路を使い、制御線をI2Sピンへ割り当てない。使用SDKのpinModeとグループ設定を実装時に確認する。[Sonyピン機能表](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/Pin/Spresense_pin_function_en.pdf)

| 状態 | SD_A | SD_CARD | SD_IO_EN_N | SD_DETECT | AN | PDM | MIC_PATH_EN_N |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 起動直後・待機 | 0 | 0 | 1 | 0 | 0 | 0 | 1 |
| SD電源準備 | 1 | 1 | 1 | 0 | 0 | 0 | 1 |
| SD接続 | 1 | 1 | 0 | 1 | 0 | 0 | 1 |
| アナログ録音 | 1 | 1 | 0 | 1 | 1 | 0 | 0 |
| PDM録音 | 1 | 1 | 0 | 1 | 0 | 1 | 0 |

起動手順:

1. GPIOの出力ラッチを安全値にしてから出力にする。MIC_MODEを読む。
2. SD_A_PWRをON。初期5 ms待ち、1V8_SDを安定させる。
3. SD_CARD_PWRをON。初期20 ms待つ。立上り時間は実機で確認する。
4. SD_IO_EN_NをLOWへ。初期1 ms待ち、SD_DETECT_ENをHIGHにして挿入を通知する。
5. automount成立を期限付きで待つ。`SD.begin()`の成否、ファイル作成・読み出しを確認する。失敗時は回数を制限して停止・再投入する。
6. MIC_PATH_EN_N=HIGHを維持して選択したマイク電源だけを投入する。`setRecorderMode()`と`initRecorder()`の成功、音声電源・バイアスの整定を確認してからMIC_PATH_EN_NをLOWへ。接続後の過渡が収まってから録音する。必要なDSPバイナリーはSD準備後に読む。APIエラー時は経路を有効化しない。

停止手順:

1. 録音停止、残データ排出、WAVヘッダー確定、全ファイルの同期・クローズ。書込み要求量ではなく実書込み量とエラーを確認する。
2. **`setReadyMode()`より先にMIC_PATH_EN_NをHIGHにしてU11を隔離する。** 遮断の成立後、AN/PDM電源をOFFにし、`setReadyMode()`、`end()`の順で音声を終了する。`setReadyMode()`内部で音声DVDDが停止するため、戻ってからの隔離では遅い。PDMクロックはSDKの音声終了に任せ、動作中に音声ピンをGPIOへ変更しない。各APIの失敗・異常終了でも経路の隔離を保持する。[SDKの確認根拠](cad/audio-power-domain-review.md#sdkで確認した通常停止の境界)を参照。
3. ファイルシステムを正常にunmountし、ブロックデバイスの書込み完了を確認する。ライブラリが提供するAPIとNuttXのAPIを実装時に決める。
4. SD_DETECT_ENをLOWにして取り外しを通知。ドライバーの停止完了を待つ。
5. SD_IO_EN_NをHIGH。SD_CARD_PWRをOFF、放電後にSD_A_PWRをOFF。
6. BLEへREADY_TO_POWER_OFFを通知し、以後SDへの書込みを禁止する。BLE側が次回RTC予定を設定し、UART隔離後に保持回路のMAIN_RUNをLOWへ更新して本体5 Vを停止する。ACKが得られない場合は主電源を保持しエラーを扱う。[制御側手順](power-control.md#7-ファームウェアに渡す状態と手順)を参照。

GPIOの初期値、主基板1.8 VのOFF後の放電、各段の完了待ちは実機確認項目。固定delayだけで書込み終了を保証しない。

初期CADのJP1は開放ランドで、組立時にはんだを盛って閉じ、1倍にする。4.01倍ははんだを除去して選択する。PCB銅箔を切断する方式ではない。

## 電池断監視とマイク強制隔離（A-routing-9）

PWR12のU103=TPS3808EG01DBVRを3V3_AONで動かし、R104=1.91 MΩ / R105=100 kΩでVIN_PROTECTEDを監視する。公称下降しきい値は8.1405 V。MR/CTはNC、RESETはR106=100 kΩでプルアップしてINPUT_OKとする。J103↔J4の4番をINPUT_OKへ変更したため、旧版のGND配線と混在させない。

A-routing-9ではINPUT_OKをU21 SN74AUP1G17で整形し、U20 SN74AUP1G74のCLRへ接続する。異常LOWでQ=MIC_POWER_ARMEDを0へクリアし、U19 SN74AUP1G97はU11のMIC_SWITCH_EN_NをHIGHへ強制する。電圧復帰だけではQは変化しない。MCU要求MIC_PATH_EN_NをHIGHに維持して電源・音声初期化を完了し、LOWへ変えるとU22 SN74AUP1G14がクロック立上りを生成してQ=1となる。通常停止では従来通り要求を先にHIGHへ戻す。全ロジックは1V8_IOで動作し、R17は要求の100 kΩプルアップ、R19はINPUT_OKの330 kΩプルダウン。C25〜28/C109は100 nFバイパス。

異常状態を通知する新しいGPIOはない。再許可ファームは未実装で、要求をLOWのままにして自動復帰する運用は禁止。実効保持容量、突入、復帰タイミング、低温クランプは未確定のため、[計算と適用範囲](cad/power-fail-proposal.md)に従い製造保留を続ける。

A-routing-10保持バンク：R107=330 Ω（CRCW2512330RFKEGHP）はVIN_PROTECTED→VIN_RESERVE、C130〜139=22 µF/25 VはVIN_RESERVE→GND、D103=STPS3L40UFはK/pin1=VIN_PROTECTED、A/pin2=VIN_RESERVE。起動・異常復帰時はマイク接続前に1秒待つ。ファームは未実装。[計算と限界](cad/reserve-bank-review.md)。
