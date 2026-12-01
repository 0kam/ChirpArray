# A17-POWER-GUARD — 設計比較履歴、不採用

2026-09-24。ユーザーが録音性能を優先し、追加減衰約9.1 dBを許容しないため本案は不採用。以下はA16を保存して作った比較案の履歴。全6基板の配線と静的検証は完了。**アナログDCバイアス負荷と高ゲイン時の余裕が未解決のため、製造承認・主基板採用はHOLD。**

[変更内容・計算・採用しない理由・ファーム条件](../../manufacturing/power-guard-candidate/README.md)を先に読むこと。元のA16の課題を修正済みと扱わない。

- carrier：120×94 mm、表面実装164部品。
- PWR12：50×50 mm、表面実装62部品、22 µF×20保持容量。
- その他4子基板：A16から変更なし。
- `BOM-candidate/`：ネットリストから照合したBOMと配置表。新部品のJLC回転未承認、ファイル名の`UNCONFIRMED`を外して発注へ流用しない。
- `reports/power-guard-checks.json`：ERC/DRC、全端子、銅箔、DFM、BOM/CPL、SHA256。
- `reports/power-guard-budget.json`：仮定付き比較計算。実機合格記録ではない。

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_power_guard.py --native
python3 hardware/rev-a/cad/calculate_power_guard.py
```

`build_power_guard_candidate.py`は未配線の初期配置用。最終形はこのフォルダーのネイティブCADと検査ハッシュを正とする。DSNは作業途中のエクスポートで、復元用・発注用ではない。Gerber/発注ZIPは作成していない。
