# JLCPCB試作見積り・製造準備

**2026-09-22：JLCから手順案内を受領したが、全体額は未回答。部品購入前の完全見積りと支払い前審査の条件を追加確認済み。購入・発注はしない。** [取得状況](approval-quote-status.md)、[返信記録](jlc-reply-20260922.md)。

**2026-09-21更新：RTCをRV-3028-C7 TA-QA（C3304278、Mouser 428-203603-MG01）へ変更。JLC外部調達カートで6個23.45 USD、BLE7個と手数料込み132.55 USD。再表示でも在庫あり、未予約・未発注。主基板オンラインBOMもQAへ更新済み。詳細は[最新見積り](quote-status.md)。以下のQC維持方針は変更前の履歴。**


**2026-09-21 11時台更新：オンライン6案件をA-routing-11と整合させて再照合済み。BLE/RTC以外の不足13種類は解消。主基板以外5基板は見積り画面に到達し、小計971.54 USD（主基板・送料・税等別）。** [最新状況](quote-status.md)。以下の「オンライン旧版・再投入待ち」はこの更新前の経緯。

**2026-09-21：ローカル見積りファイルは不足品13種類を変更したA-routing-11。オンライン案件は旧版で、再アップロード・照合待ち。BLE/RTCは維持し調達未解決。** [変更一覧](substitution-review.md)。

2026-09-21。**見積り用。発注・支払いはまだ行っていない。** [工程表](../order-progress.md)の製造・調達項目を解決するまで、`quote/*_QUOTE_ONLY.zip`を製造承認済みと扱わない。

現在のデータはA-routing-11。PWR12へ保持用コンデンサー10個、充電抵抗、放電ダイオードを追加した。制御ケーブル4番はA-routing-8からINPUT_OK。全基板のERC/DRC・接続照合後に見積りデータを再出力。PCBA実装点数はcarrier 129点、PWR12 48点。JLC画面へは最新版ZIPを再投入する。

**試作の制限事項：通常停止順序は確定し、保持回路と再接続ラッチはCADへ反映済み。突然断の過渡・復帰タイミング・低温クランプ・漏れの検証が未完了。現行クランプだけでは音声側停止時の入力保護を保証できない。[根拠と必要対策](../cad/audio-power-domain-review.md)。**

[初回試作の回路レビュー判断](prototype-release-review.md)：全6基板を評価用試作として発注準備する。Spresenseを外したアナログ保護試験を先に行う。U11の負入力時の遮断は保証されず、アナログ接続許可と屋外運用の判断は未完了。以下の製造・調達条件が未完了のため、現時点では製造承認済みではない。

対象は48 kHz・交換式PDM8ch / アナログ4ch、SDと本体の電源遮断、常時BLE/RTCを評価するRev.A初回試作。未測定のS/N、同期、待機電流、防水性能を保証する量産品ではない。

## ファイルと照合

JLCの自動照合では別列のManufacturer Part Numberだけでは正式型番が優先されず、Commentが「33」の抵抗にバリスタ、インダクターに別サイズの候補が表示された。2026-09-20に全6基板のBOM生成を修正し、Commentにも正式MPNを出力する。元の値・設計型番はrecording-bom.csvで維持する。再取込後もメーカー・型番・パッケージと在庫を確認し、サイトの「confirmed」だけで製造承認しない。

`quote/<board>_QUOTE_ONLY.zip`には銅箔・マスク・シルク・外形GerberとPTH/NPTHドリルを含む。`quote/<board>/BOM.csv`と`CPL.csv`は表面SMT用。手付けコネクター、外付けECMカプセル、DNP、PCB上の機能は`manual-and-omitted.csv`へ分ける。ゲイン用JP1は部品ではなく、組立時にはんだで閉じて1倍から開始する。マイクカプセルをSMT吸着位置として登録しない。

原点は基板左下、mm、右向きX・上向きY、上面から見た反時計回り角度。KiCadの配置出力と`placement.csv`を照合する。**JLC部品モデルの0°方向や吸着中心との一致はオンライン配置プレビューで別途確認する。** 特にJ1、J3、JST GH、SW1、MDBT42Q、IM73D122、極性部品を確認する。BOMとCPLの部品集合は同一。`manifest.json`は元PCB・回路図・DRC条件を含むプロジェクト/ルールファイル・ZIP/BOM/CPLのSHA-256と静的検査結果を記録する。

[生成スクリプト](../cad/export_quote_package.py)は6基板の全項目DRCと回路図照合を再実行してから出力し、違反があれば停止する。全6基板のZIP整合性、元PCB/BOM/CPLとのハッシュ一致、PTH/NPTHドリルの同梱を確認済み。PDMの[ペースト窓](../cad/preview/pcb/PDM-mic-paste.png)と[マスク開口](../cad/preview/pcb/PDM-mic-mask.png)をKiCad出力で目視した。これはGerberの独立レビューやPCBA受入れ確認の代わりではない。静的検査は動作試験の代わりではない。

[ハーネス表・ケーブル側部品・組立検査](harnesses.md)を別途用意した。PCBの実装BOMにはケーブル部品を含めない。

[GerbViewでの製造画像概要レビュー](gerber-review.md)を実施し、全6基板のZIPとPDMのF.Pasteを独立表示した。[実装図6種類](assembly/README.md)も追加。部品番号・極性は実装図で確認し、外観が似たアナログ3種類は受領時に識別する。JLC側の製造・配置・面付け確認は残る。

## 仮の見積条件

| 基板 | 単体寸法 | 層 | 仮の製造/実装枚数 |
| --- | --- | --- | --- |
| carrier | 90×80 mm | 4 | 5 / 5 |
| PWR12 | 50×38 mm | 4 | 5 / 5 |
| PDM-mic | 18×18 mm | 2 | 40 / 40 |
| A-PUI | 32×24 mm | 2 | 5 / 5 |
| A-CMC | 32×24 mm | 2 | 5 / 5 |
| A-EM272 | 32×24 mm | 2 | 5 / 5 |

数量・予算はユーザー回答待ち。4層/2層とも厚さ1.6 mm、FR-4、緑マスク/白シルク、ENIG、外層1 oz、4層の内層0.5 ozを見積りの比較条件にする。最小ビア穴は0.25 mm。マイクの音孔0.8 mmはNPTHで、塞がない。音孔直近に注文番号・Vカット・タブを置かない。

これは単板CAD。PCBAの搬送レール、工具穴、全体フィデューシャルはJLC側の面付け案と照合する。特に小基板をStandard PCBAへ出す場合は最小パネル寸法への対応が必要。未確定の面付けで個数を水増ししない。パネル枚数と実際の基板枚数を見積書へ両方記録する。

## 実装依頼に含める条件

- 片面SMT実装。各基板のDNP/手付け品一覧に従い、自動代替はしない。正式型番と同等品の承認を分ける。
- IM73D122は底面音孔。ペースト・洗浄液・粉塵を入れない。超音波洗浄・音孔への高圧エアは不可。メーカーの吸着・リフロー条件を確認し、実際の温度プロファイルについてPCBA側の適合を確認する。
- IM73D122のCD1は1 µF。信号パッド露出0.75×0.45 mm、GNDリングのマスク/ペースト内外半径0.60/1.00 mm、6個の曲線窓。メーカー図13を基にした製造調整であり、ステンシル厚・印刷量・はんだ流入防止を確認する。
- BLEアンテナ付近、SpresenseのGNSSアンテナ領域に、金属・治具・追加銅箔を入れない。
- L101/L102の向き、ダイオード/保護FET、ICのpin 1、J1の表裏、SDソケットの検出端子を組立図と照合する。
- PUI/CMC/EM272カプセルは筐体へ固定し、MA1の＋/−へ手付け。マイクの防水と、音響ベントを含む筐体全体の防水を混同しない。

## 調達と注文時の残件

MDBT42Q-512KV2のC2828282、Hirose J1のLCSC C6932320は登録候補。**在庫確保やJLC実装対応を確認した意味ではない。** RTCは完全注文型番へ更新済み。IM73D122はJLC C5563886の同一型番・SMT登録と在庫表示を確認済み。Hirose J1とLT8606を含め、実際の引当と基板の実装審査を進める。[追加の型番照合記録](procurement-notes.md)。BOM中の空欄LCSC番号は未照合で、任意の互換品を選んではならない。

部品調達がGlobal Sourcingになる場合は、JLC倉庫への入庫後に組立注文へ使える。部品を自宅へ買ってから送る方式と混同しない。BOM照合・配置プレビュー、面付け、PCBA審査、送料/税、配送先、最終合計を確定してから注文する。調達不可の部品を勝手に未実装へ落とさない。

メーカー/サービスの参照資料（2026-09-20確認）：[JLC BOM仕様](https://jlcpcb.com/help/article/bill-of-materials-for-pcb-assembly)、[CPL仕様](https://jlcpcb.com/help/article/pick-place-file-for-pcb-assembly)、[PCBA能力](https://jlcpcb.com/capabilities/pcb-assembly-capabilities)、[Global Sourcing](https://jlcpcb.com/help/article/how-to-use-jlcpcb-global-sourcing-parts-service)、[部品照合ルール](https://jlcpcb.com/help/article/component-matching-guidelines-for-pcba-orders)、[IM73D122仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)。
