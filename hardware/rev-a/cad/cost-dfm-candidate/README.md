# A15-COST-DFM：コスト・実装性の修正候補

2026-09-24。A13を保持した全6基板の別候補。アナログ3種にはA14-GAINの初期利得1倍を取り込んだ。**発注不可：入力保護H1・IM73クロック実測H2・最終工程/配置確認H3等の保留は継続。**

- 初期録音目標はPDM 16 kHz・8ch・PCM16。内部48 kHz取り込み＋SRCを前提とし、IM73クロック実測は継続。
- 全6基板の表面のみの実装を維持。最大基板90×94 mm、サイズ変更なし。
- 一般厚膜抵抗11型番、基板別22部品表行をJLC掲載Basicへ変更。抵抗値・1%許容差を保持。0603は100 mW/75 V、0805は125 mW/150 V、掲載温度係数±100 ppm/℃。精密RT抵抗、電源IC、MLCC容量/耐圧は保持。新しい部品での雑音実測と在庫割当は未実施。
- A14由来のR7=0 Ω（C21189、Basic）は3基板で保持。JP1を開くだけで旧4.01倍には戻らない。
- carrier J2/J4、PWR12 J101/J102/J103はPCBA用BOM/CPLに復帰。5セット25個の手はんだ化は費用効果が小さいため不採用。旧購入候補は `reports/rejected-manual-connector-comparison.csv` に比較記録として退避し、追加購入対象にしない。[検証結果](../../manufacturing/cost-dfm-candidate/connector-and-16khz-review.md)。
- GH、DF40、microSD、BLE、MEMSマイク、ICと受動部品はPCBAに残す。既存CPLの位置・回転補正を継承。部品位置・基板輪郭・Spresense嵌合位置は変更なし。
- PWR12のC131/C133に接するGNDビアをy=20.00→20.20 mmへ移動。
- アナログ3基板の計69ビアを外径0.60/穴0.30 mmへ変更。パッドから離すためビアと接続配線の端点を局所調整。変更一覧は `reports/change-record.json`。PDMは元から0.60/0.30 mm。carrier/PWR12の小径ビアは維持。

全6基板のネイティブERC・DRC・未配線・回路図不一致は0件。ERCは元の4規則の除外を継承、DRCの規則緩和/個別除外の追加はない。既存の全ネット接続、SD電源、入力ガード、保持電源、Spresense接点位置検査も通過。これは実機動作や工場工程の承認ではない。

545個のビアについて、実装パッドのマスク開口外接矩形とドリル穴の接触/重なりを検査。修正前のPWR12の2接触が0になった。アナログ3種の最小離隔は0.107/0.107/0.110 mm、PDMは0.175 mm。carrier/PWR12の最小値は0.075 mmで、0.10 mm未満の近接は25/2組残る。工場のマスク拡大量・位置精度を含めた保証ではないため、両基板のPlugged指定を維持し、最終製造データ確認で穴の露出がないことを確認する。Tentedフラグだけを根拠に工程承認しない。

`BOM-candidate/`は再見積り用の部品表と配置表。**A15のGerberはまだ出力/送信していない。A13のGerberや既存カートと混在させない。** 加工条件・価格試算・工程上の残項目は[コスト・DFM報告](../../manufacturing/cost-dfm-candidate/review.md)。

再検証（KiCad付属Python、リポジトリのルートから）:

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_cost_dfm.py --native
```

`build_cost_dfm_candidate.py`はA13/A14からの初回作成専用で、既存の候補を上書きしない。初回作成後に上記検査を実行する。根拠となる入力ファイルのSHA-256も照合する。
