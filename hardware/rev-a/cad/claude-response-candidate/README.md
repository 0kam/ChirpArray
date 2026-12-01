# A20 PDM電源停止回路

2026-09-25。[A19](../ldo-enable-candidate/README.md)から主基板のPDM電源制御だけを修正する候補。主基板の外形は100×94 mm、4層、表面のみ実装。ほかの5基板はA19の回路を継承し、MP34は既存の[比較基板](../pdm-comparison-candidate/)を別に含める。

追加部品はU26/C33/R28。D11とR16を`PDM_PWR_REQ`、U26出力とU10 ENとR28を`PDM_PWR`とする。SN74AUP1G126の1.65～1.95 V動作、EN負荷配分1 µA、120 kΩ抵抗±2%のモデルで、HIGH最低1.55 V、LOW最高0.1 Vを計算する。ENのHIGH判定には保守的に1.1 Vを使い、LOW条件0.3 Vに対する余裕は0.2 V。これは電源整定後の条件であり、任意の電源過渡・全リーク条件の保証ではない。

R28により、IO完全OFF時のU26 Ioff最大0.6 µAとEN漏れ配分1 µAを仮定したEN電圧は0.196 V以下。LDO内蔵プルダウン500 kΩの代表値を停止保証の根拠にしない。D11入力側のR16=100 kΩは維持する。

`check_pdm_enable_candidate.py`は既存のKiCad ERC/DRC/回路図一致・全物理銅箔・DFM検査を再利用し、新規部品の外形内配置と正確な制御端子を検査する。BOM/CPLは同じCADから生成し、A19からの追加が3点・新型番0であることを照合する。最新結果は[検査JSON](reports/candidate-checks.json)、[銅箔](reports/public-copper-checks.json)、[電圧配分](reports/pdm-enable-budget.json)、[費用差分](reports/cost-delta.json)。

製造データとレビュー範囲は[製造フォルダー](../../manufacturing/pdm-enable-candidate/README.md)を参照。静的PASSを実録音性能のPASSに読み替えない。
