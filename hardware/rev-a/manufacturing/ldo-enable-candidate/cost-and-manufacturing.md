# A19 製造条件と費用差（発注見積りではない）

2026-09-24。A18からの正味差は[実BOM照合](../../cad/ldo-enable-candidate/reports/cost-delta.json)で固定した。A19の[assembly-delta.json](../../cad/ldo-enable-candidate/reports/assembly-delta.json)にあるcarrierの「136→143」はA16から累積した比較であり、**直前A18からは139→143**が正しい。古い保存カートの1,359.28 USDをA19の総額と扱わない。

| 基板 | A18→A19実装点数 | A19で増えた部品 | 基板内で新たなLCSC型番 |
|---|---:|---|---|
| carrier | 139→143 | U25、C32、R26、R27 | なし（既存型番を共用） |
| PWR12 | 52→52 | なし | なし |
| PDM-mic | 4→4 | なし | なし |
| A-PUI / A-CMC | 各20→22 | R8、R9 | C21190（Basic候補） |
| A-EM272 | 17→20 | R8、UA3、C3 | C21190とC131941（UA3はcarrierのU9と同型番） |
| PDM-MP34 | 5点の比較基板 | A18から変更なし | 別案件 |

全7基板は表面のみの実装。主基板100×94 mm、PWR12は50×38 mm、マイク基板は32×24 mm又は18×18 mmで120×120 mmの希望内。CADではERC/DRC/未配線/回路図一致が0、独立した銅箔接続とビア穴対SMDパッド開口の非接触、Top-only配置を検査した。PWR12の旧来の0.08 mm近接は報告に残し、A19で新たなpad-on-viaは作っていない。[CAD検査](../../cad/ldo-enable-candidate/reports/candidate-checks.json)、[銅箔検査](../../cad/ldo-enable-candidate/reports/public-copper-checks.json)。MP34比較基板の検査は[別報告](../../cad/pdm-comparison-candidate/reports/mp34-checks.json)。

前回の保存カートは既に6案件ともEconomic/Topだったので、Standard→Economicへの追加値引きは計上しない。A19でもEconomic/Topを第一候補とする。ただしマイク音孔、BLEモジュール、底面端子、MSL、リフロー温度、PTHコネクターの工程適合はJLCの最新版で再確認する。コネクターの手はんだ化は前回の[費用比較](../cost-dfm-candidate/connector-and-16khz-review.md)で5セット全体の粗い削減上限約10 USD（別手配費を引く前）だったため採用せず、PCBAに含める。

R8のC21190、U25周辺、UA3は既存プロジェクトBOM内の型番を再利用する。これでも**別基板案件では型番ごとの準備料金が発生し得る**。Basic/Extended区分、在庫、最低購入数量、余剰購入、実装点数、PTH手付け料金を見積り画面で最終照合する。現在のファイルにはJLC Part #を全実装部品に記載したが、在庫の引当や単価の確定を意味しない。前回のEconomic/Basic検討は[費用・DFM資料](../cost-dfm-candidate/review.md)。

Claudeの設計レビュー後、同じ版の7つのGerber/BOM/CPLでJLCの配置画面と工程条件を確認し、日本3058506向けの送料・税を含む円建て全体見積りを取り直す。工場の回転確認、見積り保存、注文、支払いはこのレビュー資料に含めない。
