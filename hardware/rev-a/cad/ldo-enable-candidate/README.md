# A19：通常停止の制御を分離した試作候補

2026-09-24。**Claudeレビュー用の試作設計として選定。製造・実機性能は未承認。** A18を上書きしない別版。[選定判断](../../manufacturing/ldo-enable-candidate/design-decision.md)。

録音感度を優先し、9.1 dB減衰する保護は採用しない。IM73とMP34の比較、初期16 kHz/8ch、アナログ4ch切替、待機中BLE、主電源/SD遮断という仕様は維持する。MP34のCADは引き続き `../pdm-comparison-candidate/` にあり、このフォルダーの6基板と合わせて対象は7基板。

## A18から変更した箇所

| 対象 | 変更 | 目的 |
|---|---|---|
| 主基板 J1-73 / D8 | AN_LDO_EN_REQへ割当 | LDO停止と5V_AN遮断を別々に制御 |
| 主基板 U25/C32 | SN74AUP1G126DBVRと100 nFを追加 | GPIOのLOW電圧をLDOの停止入力条件に合わせる |
| 主基板 R26/R27 | 出力直列1 kΩと、バッファ入力の100 kΩプルダウン | ケーブル側電流の制限と入力の初期状態 |
| JA1〜4 / 子基板JA0 | 3番をGNDからAN_LDO_ENへ変更 | 既存の4極GHとストレート完成ケーブルで制御信号を渡す |
| アナログ子基板 UA2/UA3 | INは5V_AN、ENのみAN_LDO_EN | 入力電源を保ったままLDO出力を停止 |
| アナログ子基板 R8 | R2のバイアス分岐の後、OPA376の+入力直前に1 kΩを追加 | 通常の電源遷移時に入力へ流れる電流を制限 |
| PUI/CMC子基板 R9 | BIAS_FILTERからGNDへ既存型番の10 kΩを追加 | マイク未装着でも47 µFのバイアス用コンデンサーを放電 |
| EM272子基板 UA3/C3 | 5V_ANとR1の間にTPS22918と入力1 µFを追加 | アンプ停止と同時にマイク給電を切り、C5をQODで放電 |

ケーブル1番GND・2番AOUT・4番5V_ANは維持する。**A18以前のアナログ子基板とは混在不可。** 旧子基板の3番GNDが新しいENをLOWへ固定する。逆の組合せでも新しい子基板が起動しない。版表示・配布用接続表の更新は最終出力時の必須項目。

追加型番は、主基板に既存のU8、100 nF、1 kΩ、100 kΩと共通。子基板のR8は主基板と同じ1 kΩ、PUI/CMCのR9は子基板に既存の10 kΩを使用する。型番共用は在庫・実装費の最新オンライン確認を意味しない。

## 電気的判断

GPIO直結は不採用。CXD5602のVOL保証値0.4 Vは、TPS7A20/TPS7A02のEN LOW条件0.3 V以下を満たさない。負荷が軽いから実際は0 V近くになる、という推定で合格にはしない。U25を介した構成では、共通IO電源1.65〜1.95 V・EN合計8 µAの設計配分で、HIGH側約0.442 V、LOW側約0.192 Vの余裕になる。8 µAは保守的に置いた配分であり、全電圧・全過渡のメーカー保証値ではない。[計算](reports/enable-budget.json)

R8は100 kΩバイアス抵抗よりアンプ側にあるので、新たな1 kΩ/100 kΩ分圧は作らない。OPA入力容量を19.5 pFとした比較では、24 kHzまでの追加損失は約0.00032 dB以下。ただし13 pF/6.5 pFという代表値からの比較で、寄生容量を含む最大保証ではない。

R8の熱雑音は約4.06 nV/√Hz（25℃）。PUI/CMCの出力抵抗を2.2 kΩとした20 Hz〜20 kHz・A特性のモデルでは、電子回路雑音が約0.947→1.045 µVrms（+0.857 dB）。ADC利得0 dBの代表雑音を含む比較は+0.00831 dB。マイク自己雑音、非ゼロADC利得、1/f雑音等を含む実機S/Nを保証しない。[計算](reports/input-resistor-budget.json)

OPA入力過渡電流の配分は、入力初期値0〜3.6 V・マイク側0〜5.5 Vの単一電源遷移、R8下限980 Ωから9.286 mA以下。TIは電源レールを超える入力を10 mA以下へ制限する方法を示している。この電流制限だけでアンプ電源への逆給電や停止時間の確認が完了したとはしない。

PUI/CMCのR9により、マイク未装着でもC5は放電する。公称の追加バイアス電流はPUI約0.297 mA、CMC約0.198 mA。R1=100 Ωによる無負荷時の追加電圧低下はそれぞれ約30/20 mV。容量+20%・X7R温度+15%、抵抗+2%を配分した受動モデルでは、ENをLOWにして10秒後のC5/C4残圧は最大約1.3 µV。これはバイアス節点だけの計算で、OPAからの逆給電、LDO全過渡、5V_ANの放電時間を証明しない。[計算](reports/bias-discharge-budget.json)

EM272にはR9を置かない。UA3=TPS22918のONをAN_LDO_ENと共通にし、マイク給電をアンプと同時に止める。UA3のQODは出力へ直結し、C5はR1=100 Ωを通って放電する。VIN=5 VにおけるQOD抵抗上限30 Ω、C5上限64.86 µFの配分では時定数約8.56 ms、0.1秒後の残圧約47 µV。これは指定VINでの計算であり、全電源過渡の保証ではない。[TPS22918](https://www.ti.com/lit/ds/symlink/tps22918.pdf)。[Primoの仕様書](https://primomic.com/pdf/EM272J.pdf)の感度条件は5 V・3.9 kΩで、スイッチのON抵抗上限79 mΩによる最大0.6 mAでの追加電圧低下は約0.047 mV。録音感度への影響は小さい設計だが実測S/Nは未確認。

## 検査と残件

現在のCAD検査結果は [candidate-checks.json](reports/candidate-checks.json)。ERCの継承除外4項目は変更せず、項目名を報告へ残す。DRCの除外追加は行わない。回路図・論理端子表・PCB全パッドの一致、追加部品の外形内配置、パッド開口とビア穴の距離を検査する。自動配線ソフトの終了表示をKiCad DRCの代わりにしない。

2026-09-24の配線更新後、このフォルダーの全6基板でERC・DRC・未配線・回路図不一致は0。独立した銅箔検査も通過した。主基板のIn1.CuはGND専用層とし、新規制御信号は他の層へ配線した。追加部品は外形内にあり、ビア穴とパッド開口の接触はない。MP34比較基板は今回の6基板検査には含まない。

ローカルのBOM/CPLを生成し、A18との差を [cost-delta.json](reports/cost-delta.json) に記録した。主基板は139→143点、PUI/CMCは各2点、EM272は3点増える。主基板に新しい部品型番は増えず、子基板の追加抵抗・EM272のスイッチとコンデンサーは既存の型番を共用する。ただし最新の在庫・区分・金額は未照合。新規部品のCPL回転はJLC画面での承認前である。これらの静的検査を、以下の電気的残件の解消や製造承認とは扱わない。

選定版に残るレビュー・試作条件：

1. [通常停止レビュー](../../manufacturing/ldo-enable-candidate/normal-stop-review.md)の暫定16.001秒配分をファームへ実装し、受領後にレール・逆給電・マイクバイアスを測定する。計算はLDO/OPAの全波形保証ではない。
2. [アナログ入力条件](../../manufacturing/ldo-enable-candidate/analog-operating-window.md)のDC位置・内部利得と実S/Nを試作で測定する。Sonyの50 kΩ代表AC値を保証済みDC抵抗に読み替えない。
3. [ファーム契約](../../manufacturing/ldo-enable-candidate/firmware-hardware-contract.md)に従い、BLE/RTC/SDと16 kHz・8ch SRC、アナログ4ch同期を実装・検証する。
4. 工場のCPL回転・Economic工程・在庫・日本向け円建て総額はClaudeレビュー後に最新画面で照合する。[製造条件](../../manufacturing/ldo-enable-candidate/cost-and-manufacturing.md)。

A18の製造ZIPやレビュー依頼文をA19の出力として使わない。注文、支払い、外部送信はしていない。

## 一次資料

- [CXD5602GG p.21](https://www.sony-semicon.com/files/62/pdf/p-28_CXD5602GG_technical_manual.pdf)：GPIO DC条件。
- [SN74AUP1G126](https://www.ti.com/lit/ds/symlink/sn74aup1g126.pdf)：入力条件、20 µA負荷時の出力条件、入力遷移条件。
- [OPA376 §7.3.5](https://www.ti.com/lit/ds/symlink/opa376.pdf)：入力電流制限と抵抗の熱雑音。
- [TPS7A20](https://www.ti.com/lit/ds/symlink/tps7a20.pdf) / [TPS7A02](https://www.ti.com/lit/ds/symlink/tps7a02.pdf)：EN条件、放電、逆電流の注意。
