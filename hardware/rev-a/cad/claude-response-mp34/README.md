# A17-MP34-EVAL — MP34DT06JTR比較子基板

18×18 mm、2層、Top実装5部品、8ビア。GH6極と取付穴は既存IM73子基板に合わせ、マイク専用ランドはST DS12698 Rev3 Fig12の上面図から作成した。上面音孔なのでPCBの音穴はない。

[比較試作の条件](../../manufacturing/pdm-comparison-candidate/README.md)、[回路図](../../manufacturing/pdm-comparison-candidate/PDM-MP34-schematic.pdf)、[配置図](../../manufacturing/pdm-comparison-candidate/PDM-MP34-top.pdf)。

ERC/DRC/未配線/回路図不一致0、ネットリスト/設計端子表/PCB/ランド寸法/銅箔/部品表を照合。穴とパッドマスク開口の接触0、最小間隔0.400 mm。[検査記録](reports/mp34-checks.json)。

**実機未検証、製造承認はHOLD。** 受信AXCとの仕様上のDC雑音余裕0 Vは残る。MP34は生産終了品で比較専用。Standard実装、MSL3、上面音孔を避ける吸着・ペースト・回転・工場損耗数・最終見積りは未確認。BOMは候補、CPLは未承認のKiCad回転値。

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_mp34_candidate.py --native
```

生成スクリプトは初期配置用。最終形は配線済みCADとハッシュを正とする。DSN/SESは中間データで発注用ではない。JLCへのアップロード、Gerber/発注ZIP作成、注文は未実施。
