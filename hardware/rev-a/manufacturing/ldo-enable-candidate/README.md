# A19 試作設計・Claudeレビュー資料

2026-09-24。録音性能を優先した7基板の**選定済み試作設計**。[選定判断](design-decision.md)。JLCの部品配置・発注準備・実機性能は未承認。注文・支払い・外部送信はしていない。

| 基板 | 実装点数 | 主な役割 |
|---|---:|---|
| carrier | 143 | Spresense、BLE/RTC、音声切替、SD制御、音声電源制御 |
| PWR12 | 52 | 12 V蓄電池入力と低待機電源 |
| PDM-mic | 4 | IM73デジタルマイク |
| A-PUI | 22 | PUIアナログマイク比較 |
| A-CMC | 22 | 防水CMCアナログマイク比較 |
| A-EM272 | 20 | 低雑音EM272J比較 |
| PDM-MP34 | 5 | MP34デジタルマイク比較専用 |

各フォルダーに回路図PDF、Top SVG、GerberとドリルのZIP、ステンシルGerber、BOM.csv、CPL-REVIEW.csvを置いた。全資料の照合値は [review-manifest.json](review-manifest.json) と [review-freeze.sha256](review-freeze.sha256)。ソースCAD、論理端子表、検査報告と計算は [A19 CAD](../../cad/ldo-enable-candidate/README.md)。

主基板と3種のアナログ子基板はA18から変更した。アナログGH4の3番は従来のGNDからAN_LDO_ENへ変更しており、旧版との混在は禁止。PUI/CMCの47 µFバイアスには10 kΩの放電経路を追加した。EM272は既存型番TPS22918を追加し、アンプと同時にマイク給電を切る。録音中の9.1 dB追加減衰案は採用していない。

6基板はKiCad ERC/DRC/未配線/回路図一致が0で、独立した銅箔接続・パッドとビア穴の接触・片面実装の照合を通過した。MP34比較基板は別検査報告のPASSを継承した。これは電気的な動作保証ではない。

通常停止の[暫定16.001秒配分](normal-stop-review.md)、[ADCの直流位置・雑音・利得](analog-operating-window.md)、[ファームに必要な制御](firmware-hardware-contract.md)、[製造・費用差](cost-and-manufacturing.md)を同じ版へまとめた。実クロック、逆給電波形、録音同期・雑音・待機電力は試作後に測る。JLC配置回転、最新在庫・実装料金・送料・税・円換算見積りはClaudeレビュー後に更新する。[レビュー依頼文](claude-review-request.md)は送信していない。
