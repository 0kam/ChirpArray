# A21比較試作候補：Claude A20レビュー反映

2026-09-25。7基板のGerber ZIP・BOM・CPL-REVIEW・回路図PDF・外形/配置SVGをこのフォルダーに出力した。CAD原本は`../../cad/claude-response-candidate/`（6基板）と`../../cad/claude-response-mp34/`（代替マイク）。[対応判断](../../reviews/a21-claude-disposition.md)を必ず併読する。

変更はEM272のR1=330 Ω、E73アンテナ禁止領域の基板端への延長、100 nF 38点のBasic C14663化、MP34のCD2部品名修正。carrierは100×94 mmのまま、全基板片面実装。A20の固定済みファイルは改変していない。

`review-manifest.json`と`review-freeze.sha256`が出力と入力の照合対象。`order_ready=false`であり、ZIPをそのまま注文しない。JLCではENIG、DFMのビア近接、IM73/MP34の音孔、MP34のMSL3/Standard工程、最新在庫、回転を含む部品配置、送料税込み円見積りを確認する。CPLの回転・工場受付は未承認。実機でのクロック・雑音・停止波形も未確認。

INPUT_OKの約8.14 Vは9 Vの設計入力下限より低く、4S LiFePO4/BMSの停止余裕も未確認。比較試作は制御可能な電源で評価し、野外の電池運用には早期警告と正常停止の追加設計を要する。
