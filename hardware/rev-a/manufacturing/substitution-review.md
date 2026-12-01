# 不足部品の代替レビュー — A-routing-11

**2026-09-21更新：RTCをRV-3028-C7 TA-QA（C3304278、Mouser 428-203603-MG01）へ変更。JLC外部調達カートで6個23.45 USD、BLE7個と手数料込み132.55 USD。再表示でも在庫あり、未予約・未発注。主基板オンラインBOMもQAへ更新済み。詳細は[最新見積り](quote-status.md)。以下のQC維持方針は変更前の履歴。**


**2026-09-21 11時台更新：オンライン6案件をA-routing-11と整合させて再照合済み。BLE/RTC以外の不足13種類は解消。主基板以外5基板は見積り画面に到達し、小計971.54 USD（主基板・送料・税等別）。** [最新状況](quote-status.md)。以下の「オンライン旧版・再投入待ち」はこの更新前の経緯。

2026-09-21。ユーザー指定によりBLEとRTCは維持し、それ以外の不足・未照合13種類を修正した。回路図、PCB、BOM、CPL、Gerberの対象改版はA-routing-11。**JLCの既存オンライン案件はA-routing-10であり、この改版のアップロード・実装配置確認・最終見積りは未完了。注文・予約・支払いは行っていない。**

## BLE・RTCの在庫確認について

以前の記録はJLC/LCSCへの部品登録と仕様の確認であり、採用時に実装用在庫数量を確認した証拠はなかった。`power-control.md`、`bom-major.csv`、`procurement-notes.md`にもPCBA調達未確認と記載されている。「在庫品から選定済み」と説明していたなら確認不足であり、採用後に売り切れたと断定しない。

MDBT42Q-512KV2（C2828282）とRV-3028-C7-32.768kHz-1ppm-TA-QC（C3019759）は現行品を維持する。直近実装画面はいずれも在庫0。取り寄せ・支給等の調達方法と納期は未確定で、別モジュールやBLE内蔵RTCへ無断で変更しない。

## 採用した変更

在庫は2026-09-21にログイン済みJLCPCB実装画面で完全型番検索し、JLCPCB Stock列を確認した値。未予約であり、見積り成立・実装ロス分の引当を保証しない。

| 旧型番 | 新型番 | JLC番号 / 閲覧時在庫 | 設計への反映 |
| --- | --- | --- | --- |
| BM04B-GHS-TBT | BM04B-GHS-TBT(LF)(SN) | C161692 / 32,407 | 同一GH 4極の完全型番 |
| BM06B-GHS-TBT | BM06B-GHS-TBT(LF)(SN) | C189892 / 4,823 | 同一GH 6極の完全型番 |
| DF40HC(3.0)-100DS-0.4V(58) | DF40HC(3.0)-100DS-0.4V(51) | C424649 / 7,873 | 同一形状、リール数量違い |
| LT8606EMSE#TRPBF | LT8606EMSE#PBF | C580294 / 34 | 同一MSOP・電気仕様、梱包違い |
| RC0603FR-0733KL | AC0603FR-0733KL | C138282 / 48,372 | 0603、33kΩ、1%、100ppm/℃、0.1W、75V |
| CL10C9R1CB8NNNC | CC0603CRNPO9BN9R1 | C513588 / 4,807 | 0603、9.1pF±0.25pF、50V、C0G |
| CL32B476MPJNNNE | CC1210MKX7R6BB476 | C5185456 / 487 | 1210、47µF±20%、10V、X7R。アナログC5/C7のみ |
| CRCW2512330RFKEGHP | 3522330RFT | C4041241 / 51 | 2512、330Ω±1%、100ppm/℃、3W@70℃ |
| SN74AUP1G97DBVR | SN74AUP1G97DCKR | C2682139 / 2,995 | 同機能、SC70-6へ変更。TI推奨ランドで局所配線修正 |
| RT0603BRD071M91L | R104:RT0603BRD071ML＋R108:RT0603BRE07909KL | C326730 / 68,636、C3014193 / 471 | 1MΩ＋909kΩ、各0.1%。R108と中間ネットを追加 |
| SPM5030T-100M-HZ | FXL0530-100-M | C177248 / 294,960 | 10µHを維持、Cjiang推奨ランドへ変更・位置調整 |
| XFL3010-682MEC | VLS3015CX-6R8M-1 | C3222329 / 2,005 | 6.8µHを維持、TDK推奨ランドへ変更 |
| TPS3808EG01DBVR | TPS3808EG01DBVRQ1 | C33829012 / 83 | 同E系列のQ1品、DBVのピン配列・遅延上限を維持 |

D101は元指定のLittelfuse SMBJ16Aを維持し、C151254を明示した。JLC自動照合の別メーカー品を同一品扱いしない。

## 電源保護の再計算

R104の旧1.91MΩ型番はYAGEO RT0603の0.1%・25ppm/℃規定範囲を超えていたため、単なる欠品として扱わず修正した。R104=1MΩ/25ppm、R108=909kΩ/50ppmの直列、R105=100kΩ/25ppmとする。

`Vtrip = 0.405 × (1 + 1.909M / 100k) = 8.13645 V`

旧公称8.1405Vとの差は−4.05mV。上側TCR上限を抵抗値で加重した36.90ppm/℃として再計算した。既存モデルの25℃からの温度差60℃、初期公差0.1%、監視しきい値±2%、SENSE漏れ±25nAを含む。−40℃までの全温度範囲を検証したモデルではない。

Q1品も5%過駆動時の検出遅延30µs代表/50µs最大、SENSEしきい値0.405V±2%、最大ヒステリシス2.5%、消費電流0.6µA代表/1.5µA最大、CT開放12/20/28msを確認した。旧TPS3808G01への逆置換は採用しない。既存の75µs隔離時間配分に対し、変更後の保持時間モデルは**79.70µs**。容量劣化・ダイオード降下等の設計配分に基づく計算値で、保証最小値や実測ではない。

TE抵抗の初期充電損失は16V条件で約0.788W。3W@70℃、155℃で0Wとする線形ディレーティング比較では85℃で約2.47W。ただし実基板の温度上昇・充電反復・短絡は未検証。

## ランドと電源部品の確認範囲

- U19：TI DCK0006A図面4214835/Dの推奨ランドを使用。0.9×0.4mmパッド、列中心間2.2mm、ピッチ0.65mm。既存ビアを避けて接続し、メーカー図面に対する寸法アサーションを追加。
- L101：FXL0530の推奨ランドは内側間隔2.2mm、外側6.0mm、縦2.5mm。10µH±20%、DCR125mΩ最大、Isat3.5A/Irms3.2Aは25℃の代表値。最大外形5.75×5.4×3.0mm、絶対電圧30V。TVSクランプに重畳する過渡と高温時の電流は実機確認が必要。
- L102：VLS3015CXの推奨ランドは1×3mmパッド、内側間隔1mm。6.8µH±20%、DCR185mΩ最大、30%インダクタンス低下時1.07A、40℃温度上昇時1.5A。動作温度上限105℃には自己発熱を含む。LT8606の電流制限最大1.15Aより1.07Aが小さいため、短絡時の非飽和は保証しない。通常負荷の電流余裕と故障時の耐性は別に評価する。
- 47µF：アナログのバイアス/VREF用のみで、電池断保持用22µF群は変更していない。新部品の実効容量/DCバイアス曲線・漏れ・音響マイクロフォニック雑音・実装高さは未確定。公称容量一致だけで整定時間や雑音性能を同等と断定しない。
- 9.1pF：公称値を維持。組み立て後のLF水晶発振・周波数確認は残る。

これらは初回試作の候補をCADへ反映したもので、電源効率・待機電流・低雑音性・実装適合の実測承認ではない。

## 検証・見積り境界

6基板の全項目DRC・未配線・回路図不一致を、隔離コピーで0件と確認してから反映した。ERC、全銅箔接続、251部品/912端子、部品属性・座標・独立接続表、メーカー推奨ランド寸法、保持時間と復帰論理を検査する。最新の機械可読結果は `cad/reports/checks.json` と `routing-checks.json`、見積りファイルのハッシュは `quote/manifest.json` を正とする。除外や欠品部品の未実装指定で検査を通していない。

既存オンライン6案件は旧版の履歴。特にcarrier/PWR12は銅箔とCPLが変わるため、BOMだけの入れ替えは不可。Gerber・BOM・CPL一式を同じA-routing-11へ更新してから再照合する。BLE/RTCの調達、部品配置・極性、製造条件、実装ロス、PDM40/50枚条件と全額を確定するまでは製造承認しない。

## メーカー資料

- [JST GH](https://www.jst-mfg.com/product/pdf/eng/eGH.pdf)、[Hirose DF40](https://www.hirose.com/product/p/CL0684-4151-0-51)
- [ADI LT8606](https://www.analog.com/media/en/technical-documentation/data-sheets/LT8606-8606B.pdf)
- [TI TPS3808E-Q1](https://www.ti.com/lit/ds/symlink/tps3808e-q1.pdf)、[TI SN74AUP1G97](https://www.ti.com/lit/ds/symlink/sn74aup1g97.pdf)
- [YAGEO 33kΩ](https://yageogroup.com/component-documentation/download/specsheet/AC0603FR-0733KL)、[9.1pF](https://yageogroup.com/download/specsheet/CC0603CRNPO9BN9R1)、[RT抵抗範囲/TCR](https://yageogroup.com/content/datasheet/asset/file/PYU-RT_1-TO-0-01_ROHS_L)、[高容量X7R](https://yageogroup.com/content/datasheet/asset/file/UPY-GPHC_X7R_6_3V-TO-250V)
- [TE 3522330RFT](https://www.te.com/en/product-3-2176231-7.html)
- [Cjiangメーカー資料・LCSCミラーp3–4](https://atta.szlcsc.com/upload/public/pdf/source/20230516/4BF6F9C76E81720F52A39ED5FFFA18B4.pdf)
- [TDK VLS3015CX-1](https://product.tdk.com/system/files/dam/doc/product/inductor/inductor/smd/catalog/inductor_commercial_power_vls3015cx-1_en.pdf)
