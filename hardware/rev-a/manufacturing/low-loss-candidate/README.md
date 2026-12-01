# A18レビュー資料（作成中）

**設計比較用。採用未確定・製造承認なし。**

- [現在のCADと残件](../../cad/low-loss-candidate/README.md)
- [ファームとハードの境界仕様](firmware-hardware-contract.md)
- [ローカルBOM/CPL](../../cad/low-loss-candidate/BOM-candidate/)
- [部品差分](../../cad/low-loss-candidate/reports/assembly-delta.json)
- [ダイオード未実装と放電抵抗の判断](analog-protection-decision.md)
- [アナログ雑音予算・利得とSDKの対応](analog-noise-and-gain.md)
- [PDM受信の負荷・タイミング・試作判定](pdm-receiver-decision.md)
- [部品変更と実装費の影響](cost-impact.md)
- [通常停止を成立させるLDO制御変更案（CAD未反映）](../../cad/normal-shutdown-control-study.md)
- [レビュー依頼文の下書き](claude-review-request.md)
- [出力ファイルと元データのハッシュ](review-manifest.json)

## 出力済みの7基板

各フォルダーに回路図PDF、表面配置SVG、Gerber/ドリルZIP、BOM、レビュー用CPLを出力した。CPLの工場回転照合は未完了。ZIP整合、元PCBと検査記録のハッシュ、BOM/CPLの部品集合、DNP除外を照合した。

| 基板 | 回路図 | 表面配置 | 実装数 |
|---|---|---|---:|
| 主基板 | [PDF](carrier/schematic.pdf) | [SVG](carrier/top.svg) | 139 |
| 12 V電源 | [PDF](PWR12/schematic.pdf) | [SVG](PWR12/top.svg) | 52 |
| IM73 | [PDF](PDM-mic/schematic.pdf) | [SVG](PDM-mic/top.svg) | 4 |
| PUI | [PDF](A-PUI/schematic.pdf) | [SVG](A-PUI/top.svg) | 20 |
| CMC | [PDF](A-CMC/schematic.pdf) | [SVG](A-CMC/top.svg) | 20 |
| EM272 | [PDF](A-EM272/schematic.pdf) | [SVG](A-EM272/top.svg) | 17 |
| MP34比較用 | [PDF](PDM-MP34/schematic.pdf) | [SVG](PDM-MP34/top.svg) | 5 |

生成：`python3 hardware/rev-a/cad/export_low_loss_review.py`。先にA18とMP34のnative検証器を実行する。出力はローカルのみ、JLCへの送信なし。

これはレビュー資料の途中スナップショット。採用版固定、電気的残件の解消、費用差の確定、全資料を含む最終ハッシュ一覧は未完了。現時点のファイルを発注パッケージとして使わない。
