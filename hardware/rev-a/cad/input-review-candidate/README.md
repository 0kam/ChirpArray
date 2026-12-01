# A16-INPUT-REVIEW

2026-09-24。A15を保存して作成した修正候補。**配線済み・静的検証合格、製造承認はHOLD。** 現在の修正内容と未解決事項は[修正状況](../../manufacturing/input-review-candidate/README.md)を参照。

- `carrier.kicad_pro`：主基板100×94 mm。U23による4本のPDM DATA受信、10極SWD J5、C29/C30、R21〜24を追加。表面実装136部品。
- `PWR12.kicad_pro`：部品・回路・配置を維持し、C101付近のビア1か所のみ調整。
- `PDM-mic`、`A-PUI`、`A-CMC`、`A-EM272`：A15のPCBを保持。
- `recording-bom.csv` / `recording-nets.csv`：実回路図・PCBと照合した設計BOMと端子表。
- `BOM-candidate/`：全6基板のBOM/CPL。新J5/U23はKiCad回転値で、JLCプレビュー未承認。製造データとして送信していない。
- `reports/input-review-checks.json`：ERC/DRC・接続・DFM・寸法・BOM/CPL・ハッシュ。
- `reports/change-record.json`：A15の保存確認と改訂差分。
- `reports/via-clearance-changes.json`：実際に採用したビア移動。
- `reports/pdm-receiver-budget.json`：条件付きDC/タイミング計算。実機合格記録ではない。

検査はKiCad同梱Pythonでリポジトリーのルートから実行する。

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_input_review.py --native
python3 hardware/rev-a/cad/calculate_pdm_receiver.py
```

`../build_input_review_candidate.py`は未配線の初期候補を作るスクリプトで、最終配線の再現コマンドではない。既存候補を上書きしない。最終形はこのフォルダーのKiCadファイルとハッシュを正とする。`carrier.dsn/.ses`は配線作業用の中間データで、最終形の復元や製造には使わない。

H1、H2b、H3、初回ファーム実証、最終調達/価格の判定は開いたまま。H2aはユーザー判断で試作後の比較評価へ移し、発注前実測を必須にしない。Gerber、発注用ZIP、Claudeへの送信は未実施。
