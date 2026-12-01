# Rev.A 録音ボードのKiCad回路図

現在の標準注文向け作業は独立した[A13候補](public-order-candidate/README.md)で進めている。以下の旧版CAD・検証記録とは分けて扱う。

2026-09-21、A-routing-11-RTC-QA。**全6基板の配線が完了し、未配線・全項目DRC違反・回路図不一致は0件。** 251部品・912端子を回路図と照合し、同一番号の複数パッドを含む実銅箔の接続も確認した。外形はcarrier 90×80 mm、PWR12 50×38 mm、PDM 18×18 mm、アナログ32×24 mm。

2026-09-23：[E73＋PCF85063の回路・配置検討版](ble-rtc-candidate/README.md)を追加した。これは未配線の別案で、上記の配線済み正本・検証結果とは区別する。アンテナ5.8 mm突出の実装条件を確認してから配線と見積り改版へ進む。

[配線と検証結果](routing-review.md)、[発注進捗](../order-progress.md)、[見積り用製造データ](../manufacturing/README.md)を参照。製造レビュー・部品調達・実装確認は継続中で、発注していない。アナログ入力保護、電源・信号品質、待機電流、48 kHzのch間同期は実機未確認。定位への使用可否も未判定。[初期配置の履歴](placement-review.md)は別に保持する。

| KiCadプロジェクト | 内容 | 閲覧用 |
| --- | --- | --- |
| [carrier](carrier.kicad_pro) | 目次＋制御、Spresense、SD電源、SDバス、マイク切替、ANA入力、PDM8口の計8枚 | [目次](preview/carrier.svg) / [SD](preview/carrier-sd_bus.png) / [PDM](preview/carrier-pdm.png) |
| [PWR12](PWR12.kicad_pro) | 電池保護、切替5 V、常時3.3 V、ハーネス | [SVG](preview/PWR12.svg) / [PNG](preview/PWR12.png) |
| [PDM-mic](PDM-mic.kicad_pro) | IM73D122V01、100 Ω DATA直列抵抗、6極端子 | [SVG](preview/PDM-mic.svg) / [PNG](preview/PDM-mic.png) |
| [A-PUI](A-PUI.kicad_pro) | AOM-5024L-HD-R、3.0 Vバイアス、OPA376 | [SVG](preview/A-PUI.svg) / [PNG](preview/A-PUI.png) |
| [A-CMC](A-CMC.kicad_pro) | CMC-6035-130T、2.0 Vバイアス、OPA376 | [SVG](preview/A-CMC.svg) / [PNG](preview/A-CMC.png) |
| [A-EM272](A-EM272.kicad_pro) | EM272J、5 Vバイアス、OPA376 | [SVG](preview/A-EM272.svg) / [PNG](preview/A-EM272.png) |

`carrier.kicad_pro`から階層回路図を開く。同じcarrier内の全ページはグローバルラベルで接続する。旧XMAIN1は廃止して実体J1の100端子へ置き換えた。J1.79はSpresenseからの1.8 V出力で、外部給電端子ではない。異なる基板間の同名ネットは自動接続されず、J102↔J2、J103↔J4、JD↔JD0、JA↔JA0の1:1ケーブルで結ぶ。アナログ3図は排他的な構成で、1台に3種類を必ず実装する意味ではない。

[マイク強制隔離シート](preview/carrier-mic_guard.png)を追加。INPUT_OKとMCU要求の論理、監視ICの分圧、変更した制御ケーブルの詳細は[電池断保護](power-fail-proposal.md)を参照。

不足品13種類の変更を反映した。[代替レビュー](../manufacturing/substitution-review.md)。BLEは維持。RTCはユーザーの指示でTA-QAへ変更し、Mouser経由の購入可能なカート表示を確認。入庫・実装引当は未完了。古いPNGプレビューは改版前の参考図であり、最新SVG・CAD・製造パッケージを優先する。

## 検証結果

KiCad **10.0.5**、6プロジェクト・14枚すべてERC違反0件。エラー・警告の除外は使っていない。

- 抽出XMLネットリスト**912端子**が設計表と一致。NCは単独ネットかつno-connect指定を検査。
- 外部接続表**154端子**、既存電源制御表**169端子**、メーカー機能・接続の独立照合表**220行**、主要BOM**88参照**を確認。
- 251行のCAD部品表で、全シンボルの端子番号集合とフットプリントのパッド番号集合が一致。
- 8口のCLK分配、2口1組のDATA、LRのGND/1.8 V固定、クランプ極性を検査。
- 従来13枚に加え、変更したPWR12と新設マイク遮断シートをSVG/PNGで確認。最新改版の専用フットプリント12点をKiCad自身で読み込み、SVG出力を確認。

[自動結果](reports/checks.json)、[全端子表](recording-nets.csv)、[CAD部品表](recording-bom.csv)、[メーカー端子照合表](../recording-pin-audit.csv)、[録音系レビュー・計算・残件](recording-review.md)。全端子表931行には19個のPWR_FLAGを含む。CAD部品表にはPCB上の機能4点（SWDパッド1組・ゲインジャンパー3点）を含み、6つの基板定義を合算した行数である。JLC投入用の数量表・CPLではない。

旧`scope-bom.csv`・`scope-nets.csv`は電源/制御部のみのA-control-1履歴。現在の検査と部品選定には`recording-*.csv`を使う。

今回選定したSW1、L3、アナログクランプと入力減衰は[録音系レビュー](recording-review.md)に記載した。以下は引き継いだ電源/制御部の部品・ランド・OFF経路の記録。

## 電源・制御部で具体化した部品

| 参照 | 選定 | 確認した内容 |
| --- | --- | --- |
| F101 | Littelfuse 0451001.MRL | 1 A、2410。32 VDCで遮断容量300 A。実電池の故障電流・突入との協調は未検証 |
| D101 | Littelfuse SMBJ16A | 16 Vスタンドオフ。指定10/1000 µs波形で23.1 A時26 Vクランプ |
| D102 | Nexperia BZT52H-C12,115 | SOD123F、12 V級。K=Q101のS、A=G。µA域の膝電圧・漏れは実測が必要 |
| L14 | Murata LQM18DN100M70L | 10 µH、0603、DCR最大1.365 Ω、SRF 32 MHz。L変化による電流100 mA、温度上昇による電流300 mA |
| L15 | Murata LQG15HS15NJ02D | 15 nH、0402。Nordic nRF5用のメーカー推奨部品、DCR最大0.32 Ω |

根拠：[Littelfuse 451仕様書](https://datasheet.lcsc.com/datasheet/pdf/00c9748756ca418792b5b22a2bd74996.pdf?productCode=C3099)、[SMBJ16A](https://www.littelfuse.com/products/overvoltage-protection/tvs-diodes/surface-mount/smbj/smbj16a)、[Nexperiaツェナー](https://assets.nexperia.com/documents/data-sheet/BZT52H_SER.pdf)、[Murata LQM18仕様書](https://my.avnet.com/wcm/connect/7e476f0a-d1f5-4d37-ad38-612333eb6b16/Murata-LQM18DN_%2BM70-Series-EN-Datasheet.pdf?CACHE=NONE&CVID=oMwScgS&ContentCache=NONE&MOD=AJPERES)、[Murata nRF5推奨部品](https://www.murata.com/-/media/webrenewal/support/referencedesign/nrf/200416-referencedesign-nordic-nrf5-flyer.ashx?la=en)。ミラー上のPDFもメーカー作成資料を参照した。

抵抗は原則Yageo RC0603・1%、U101/U102帰還抵抗はRT0603・0.1%、放電抵抗R150/R151は0805・0.125 Wとした。コンデンサーはSamsungのX7Rを基本に、100 nF/10 nF/33 nFは0603・50 V、1 µFは0603・10 V、10 µFは1206・50 V、22 µFは1210・25 V。10 pFと9.1 pFはC0G。正式型番候補は対象BOMに記載した。容量は公称値であり、実効容量やJLCの実装在庫を保証しない。[Samsung 100 nF](https://product.samsungsem.com/mlcc/CL10B104KB8NNN.do)、[10 µF](https://product.samsungsem.com/mlcc/CL31B106KBHNNN.do)、[10 nF](https://product.samsungsem.com/mlcc/CL10B103KB8NNN.do)、[10 pF](https://product.samsungsem.com/mlcc/CL10C100JB8NNN.do)。

RTCはRV-3028-C7-32.768KHZ-1PPM-TA-QA（C3304278、203603-MG01）へ変更した。TA=-40〜85℃、QA=AEC-Q200、25℃で±1 ppm。回路図の表示名はRV-3028-C7、MPNフィールドは注文型番。リール/ロット、在庫と実装可否は注文時に確認する。別のRTCへの自動代替はしない。

## ランドと端子の照合

| 部品 | 確認した寸法・番号 | 採用ランド |
| --- | --- | --- |
| LT8606 MSE | 3×3 mm、0.5 mmピッチ、EP=pin 11、1.68×1.88 mm | KiCad MSOP-10-1EP。信号パッド1.45×0.30 mmはライブラリの拡張ランドで、メーカー推奨図の寸法そのものではない |
| MDBT42Q | 10×16 mm、41端子、左右と底辺の番号順、2つの内側パッド | KiCad Raytac_MDBT42Q。KV2端子図と照合 |
| RV-3028-C7 | 3.2×1.5 mm、8端子、0.9 mmピッチ、底面図から表面の番号順へ変換 | KiCad C7。0.95×0.65 mmパッドはメーカー推奨0.8×0.5 mmより大きい。ピッチとパッド重なりを確認し、最終ステンシル条件はPCBA時に確認 |
| TXU0202 / SN74AUP1G74 | DCU 8端子、0.5 mmピッチ、各IC固有の端子機能 | KiCad VSSOP-8_2.3x2mm_P0.5mm |
| TPS62932 / TPS3839 / LM66100 | DRL 8端子 / DBZ 3端子 / DCK 6端子 | KiCad SOT-583 / SOT-23 / SC-70-6。パッド数・番号とピン機能を照合 |
| L101 SPM5030T | **1.5×2.2 mmパッド、内側間隔2.7 mm、中心±2.1 mm** | 専用ランドを作成。製品表のA/B/Cだけで縦横を推定せず推奨図p.3で確認 |
| L102 XFL3010 | **1.0×2.9 mmパッド、中心間2.03 mm** | 専用ランドを作成。start leadをpad 1としてSWへ接続する向き。最終CPLでは巻線始端マークを照合 |
| J5 SWD | 2列×3段、2.54 mmピッチ、直径1.5 mm | 独自の銅箔パッド。ペーストなし。ARM 10極とは非互換 |

ランド資料：[LT8606 p.21](https://www.analog.com/media/en/technical-documentation/data-sheets/lt8606-8606b.pdf)、[Raytac p.6–8・30](https://www.raytac.com/upload/download_files/38a8a4a0aff945d8484507d60058109b.pdf)、[RTC p.107](https://www.microcrystal.com/fileadmin/Media/Products/RTC/App.Manual/RV-3028-C7_App-Manual.pdf)、[TDK SPM5030-HZ p.3](https://product.tdk.com/system/files/dam/doc/product/inductor/inductor/smd/catalog/inductor_automotive_power_spm5030-hz_en.pdf)、[Coilcraft 2026-03-10版p.1](https://www.coilcraft.com/getmedia/0118859e-f2e2-4063-93cf-e50ed636ea4e/xfl3010.pdf)。TDKのランド画像は同じ寸法を持つ2021版メーカー資料をミラーから取得し、現行カタログの数値と突き合わせた。

アンテナ禁止域と2Dの配置確認は[PCB配置レビュー](placement-review.md)へ進めた。PWR12のGND・放熱ビア・電源配線は[配線レビュー](routing-review.md)に具体化した。熱・電気特性の実測、部品高さ・筐体との干渉は残る。パッド番号の一致やDRC結果だけを製造可能性の判定に使わない。

## OFF時の経路レビュー

| 状態・経路 | 回路上の結果 | 実機に残す確認 |
| --- | --- | --- |
| 電池投入 | U18→U17 CLRでMAIN_RUN=0。U101 ENはローカル100 kΩでLOW | AON立上り・POR有効になる前後の誤起動 |
| BLE再起動 | CLRはBLE RESETと独立。DATA/CLKはLOWへ戻り、保持状態を維持 | GPIO再設定時の不要CLKエッジ、録音継続 |
| 本体OFF、BLE広告 | U16のB電源は停止側1.8 V、OE=LOW。3.3 Vを本体へ直結しない | 1V8_IO<100 mV、UART経由の漏れと広告時波形 |
| 停止後の残留電圧 | MAIN_OFFでQ1/Q2をON、470 Ω/1 kΩを通して放電 | 主基板と録音部を含む全容量で停止時間を決める |
| USB・SWD保守 | USB給電中は完全OFFにならない。SWD VTREFは電圧参照のみ | 外部デバッガーからの逆給電、二重給電経路 |
| 電池逆接 | Q101 D=電池側、S=保護後側。TVSはQ101の後段 | 実装極性と逆接時漏れ |

放電抵抗は5.25 Vが残る場合でもR150損失58.6 mWで0.125 W定格以内。500 msの再投入待ちは暫定値で、漏れなしの単純RC近似でも5.25→0.1 Vに許容される容量は約269 µF、1.8→0.1 Vでは約173 µFに限られる。全容量や電源ICの挙動を含めた保証ではない。

F101の遮断容量は指定試験条件の値。20 Ah電池の故障電流・BMS・ケーブル抵抗、入力コンデンサーへの突入、TVSとの協調は未確定。SMBJ16Aの26 VクランプはTPS62932/AO3407Aの30 V定格に対し余裕が小さく、配線のオーバーシュートを含めて評価する。持続過電圧を切る回路ではない。

待機予測は[電力表](../power-control-budget.md)に反映。D102＋R103の公称クランプ電流を追加し、16 Vでは4 µA増加、12 V基準の約0.160 mWは維持した。µA域のツェナー特性は12 V公称モデルからずれるため、予測を実測値と扱わない。

## 再検査と次工程

リポジトリ直下から実行する。Python標準ライブラリとインストール済みKiCadを使い、追加のPython依存関係は不要。

```sh
python3 hardware/rev-a/cad/check_control_cad.py
python3 hardware/rev-a/cad/calculate_recording_frontend.py
```

`build_recording_schematics.py`は全回路の生成スクリプトで、実行すると回路図・シンボル・専用ランド・CAD部品表を上書きする。`build_control_schematics.py`は共通実装と旧制御部の定義を保持し、単独実行による全回路の上書きを防止している。KiCad上で直接編集した後は不用意に再生成せず、設計表と検査の期待値も変更内容に合わせて更新する。CLIと標準ライブラリのパスはこのMacのKiCad配置を初期値としている。閲覧用PNGはSVGから白背景で生成した補助成果物。

初期外形・穴・コネクター・アンテナ禁止域とPCB配置は[別記録](placement-review.md)にまとめた。次はアナログ保護の温度/過渡、SD分岐と帰路、マイクのステンシル、JLCの正式型番と実装在庫、Gerber/CPLの製造確認を進める。BLEファームウェア、電源の安定性・温度・保護動作、無線による録音雑音、SD復帰、8ch同期は実機評価として残る。

シンボルの一部はKiCad 10.0.5同梱ライブラリから取得し、参照名変更・継承展開を行った。元の著作者はKiCad library contributors。配布ライブラリの条件は[KiCad Libraries License](https://www.kicad.org/libraries/license/)と同梱の`LICENSE-KICAD-LIBRARY.txt`を参照。これはプロジェクト全体のライセンス変更を意味しない。
