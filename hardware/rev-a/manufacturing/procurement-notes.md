# 部品の発注型番と調達照合

**2026-09-21更新：RTCをRV-3028-C7 TA-QA（C3304278、Mouser 428-203603-MG01）へ変更。JLC外部調達カートで6個23.45 USD、BLE7個と手数料込み132.55 USD。再表示でも在庫あり、未予約・未発注。主基板オンラインBOMもQAへ更新済み。詳細は[最新見積り](quote-status.md)。以下のQC維持方針は変更前の履歴。**


**2026-09-21現在：A-routing-11の13種類の代替は全6案件でオンライン照合済み。BLE・RTCは型番を維持し、Global Sourcingの見積り用カートで手数料込み123.97 USDを確認。ただし最終再確認でRTCが購入不可に変化し、123.97 USDは参考履歴。未発注・未予約。最新の数量・価格・制約は[見積り記録](quote-status.md)を参照。以下はA-routing-10までの登録照合履歴。**

2026-09-20。登録照合を行った部品のみを見積りBOMのLCSC欄へ反映した。在庫確保、価格、実装承認、リール/ロットの確認は別工程。検索結果の「在庫あり」を注文時の引当済み数量とは扱わない。

**履歴：A-routing-10の見積りBOMへ18種類の供給元番号を反映。** 下記の9種類を追加照合した。IM73D122はJLCPCB実装用登録も確認し、他8種類はLCSC登録を確認した。実基板の実装受入れ・部品確保の確認ではない。以下の9種類/10種類という記述は追加前の履歴。

| 追加照合した正式型番 | LCSC番号 | メーカー / パッケージ |
| --- | --- | --- |
| CL32B226KAJNNNE | [C309062](https://www.lcsc.com/product-detail/C309062.html) | Samsung / 1210、22 µF、25 V、X7R |
| CRCW2512330RFKEGHP | [C1710497](https://www.lcsc.com/product-detail/C1710497.html) | Vishay / 2512、330 Ω、1%、1.5 W |
| STPS3L40UF | [C167446](https://www.lcsc.com/product-detail/C167446.html) | ST / SMB Flat（DO-221AA） |
| TPS3808EG01DBVR | [C33144197](https://www.lcsc.com/product-detail/C33144197.html) | TI / SOT-23-6 |
| SN74AUP1G74DCUR | [C140267](https://www.lcsc.com/product-detail/C140267.html) | TI / VSSOP-8、0.5 mm |
| SN74AUP1G97DBVR | [C2682138](https://www.lcsc.com/product-detail/C2682138.html) | TI / SOT-23-6 |
| SN74AUP1G17DBVR | [C183012](https://www.lcsc.com/product-detail/C183012.html) | TI / SOT-23-5 |
| SN74AUP1G14DBVR | [C2682131](https://www.lcsc.com/product-detail/C2682131.html) | TI / SOT-23-5 |
| IM73D122V01XTMA1 | [C5563886](https://jlcpcb.com/partdetail/C5563886) | Infineon / 4×3×1.2 mm、SMT実装登録 |

C167445は同じシリーズのSTPS3L40S（SMC）であり、採用したUFの番号ではない。データシートが共通でも流用しない。STPS3L40UF-MS、SN74AUP1G74DCUR-JSMなど別メーカー品も除外した。[照合記録](../cad/reports/parts-registration-a-routing-10.json)。今回の製造パッケージ変更はBOMの供給元番号のみ。PCB・Gerber/ドリル・CPL・回路図は変更していない。

| 部品 | 照合した登録 | 状態 |
| --- | --- | --- |
| RV-3028-C7-32.768kHz-1ppm-TA-QC | [C3019759](https://jlcpcb.com/partdetail/C3019759) | 注文型番を具体化。回路図/PCBのMPN・主要BOM・見積りBOMへ反映 |
| BM04B-GHS-TBT | [C20089142](https://jlcpcb.com/partdetail/JST-BM04B_GHSTBT/C20089142) | JST製4極・縦型GH |
| BM06B-GHS-TBT | [C20089153](https://jlcpcb.com/partdetail/JST-BM06B_GHSTBT/C20089153) | JST製6極・縦型GH |
| LT8606EMSE#TRPBF | [C673947](https://www.lcsc.com/product-detail/C673947.html) | ADI、MSOP-10。LCSC登録でありJLC入庫の確認ではない |
| TPS62932DRLR | [C3032935](https://jlcpcb.com/partdetail/TexasInstruments-TPS62932DRLR/C3032935) | TI、SOT-583-8 |
| TPS62840DLCR | [C2071859](https://www.lcsc.com/product-detail/C2071859.html) | TI、VSON-HR-8。LCSC登録 |
| LM66100DCKR | [C2869734](https://jlcpcb.com/partdetail/TexasInstruments-LM66100DCKR/C2869734) | TI、SC70-6 |

RTCのTAは−40〜85℃、QCはCommercial Grade、±1 ppmは25℃の精度。全温度で±1 ppmという意味ではない。メーカーは仕様別20xxxx-MG01/MG03の梱包識別も使用するため、発注時に現物ラベルと販売側型番の対応を確認する。根拠：[Micro Crystal 注文体系](https://www.microcrystal.com/fileadmin/Media/Products/RTC/Datasheet/RV-3028-C7.pdf)。CADの表示名は短いRV-3028-C7を維持し、隠しMPNフィールドを完全型番にした。

初期の公開検索ではIM73D122V01XTMA1のJLC登録を確認できなかった（後続のサイト内検索でC5563886を確認、上記参照）。不在・廃番と断定せず、ログイン後のBOM検索またはGlobal Sourcingで確認する。IM72などへ自動代替しない。LT8606は5個の表示が検索取得結果に含まれたが取得時点が古く、仮の5基板分に実装ロスを加えた必要数を確保できる証拠には使わない。

全部品の数量と保留は[調達表](procurement-review.csv)。製造数量はまだ仮定で、実装ロスを含まない。現時点の見積りBOMで登録番号を設定したのは9種類のMPN。残りは空欄であり、オンライン照合で正規メーカー・正式型番・パッケージを確認して追加する。

A-routing-10の全250部品からPCB機能4点を除く246参照を再集計した。調達表は製造パッケージ出力時に更新し、追加部品の反映漏れを防ぐ。仮数量におけるCL32B226KAJNNNEは既存分20個＋保持バンク50個＝70個、R107/D103は各5個（実装ロス別）。[照合結果](../cad/reports/procurement-check-a-routing-10.json)。数量・在庫・PCBA承認は未確定。

調達表の供給元コード候補は10種類、見積りBOMへ反映済みは9種類。差分はSDソケットDM3AT-SF-PEJM5の候補C114218で、登録照合済みと混同しない。追加検索でCL32B226KAJNNNEの[LCSC C309062](https://www.lcsc.com/product-detail/C309062.html)についてメーカー・型番・1210/22 µF/25 V/X7Rの一致を確認した。公開ページの在庫表示はJLCの実装用引当ではなく、今回BOMへの供給元コード反映は保留。CRCW2512330RFKEGHPとSTPS3L40UFの正確なJLC登録は未確定で、類似品や関連商品のコードを流用しない。

IM73D122のJLCPCBページは在庫1,473個、注文可能1,148個、30個以上3.1494 USD/個と表示した。仮の40個では部品代125.976 USD（約126 USD）で、実装ロス・他部品・基板・実装・送料・税は含まない。LCSCの同じ番号は供給不可表示であり、両サービスの在庫を同一視しない。JLCの一般登録はSMT/Economic・Standard対応、難易度High、MSL1。音孔・ペースト窓・温度プロファイルの実基板審査は残る。価格・数量は2026-09-20閲覧時の表示で、予約済み在庫でも正式見積りでもない。

JLCのBOM Toolも試したが、Upload Your BOM操作でログインへ遷移したため未アップロード。Global Sourcingへ進む前に、まずC5563886を通常部品ライブラリーから照合する。
