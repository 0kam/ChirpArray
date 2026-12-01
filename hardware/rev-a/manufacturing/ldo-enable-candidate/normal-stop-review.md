# A19 通常停止の設計レビュー

2026-09-24。**通常停止の暫定設計配分：16.001秒。採用判断は設計全体の照合後。** 部品値とメーカー仕様を分けた計算であり、実機の最大停止時間を保証しない。

## 停止順序と閉じた経路

1. 録音を止めて音声データを回収する。5V_SYSと1V8_IOを維持し、MIC_PATH_EN_NをHIGHにしてU11を隔離、U24でANA_INをGNDへ接続する。U24を省略すると結合容量の電荷によってANA_INが−0.749 Vとなる反例があり、TMUX1574の−0.5 V下限に反する。[計算](../low-loss-candidate/analog-protection-decision.md)。
2. AN_PWRはONのまま、D8をLOWにする。U25がAN_LDO_ENをLOWへ駆動し、アナログ子基板のUA2/UA3を停止する。定常値のEN LOW上限は割当負荷8 µAで約0.108 V、データシート条件の0.3 V以下。GPIO直結案はLOW保証0.4 Vなので不採用。[論理計算](../../cad/ldo-enable-candidate/reports/enable-budget.json)。
3. PUI/CMCではR9=10 kΩがマイク未装着時にもC5=47 µFを放電する。容量公差+20%、温度+15%、抵抗+2%の受動配分で最長時定数は約0.683秒。10秒後の上限モデルはPUI約1.3 µV、CMC約0.87 µV。R9による無負荷バイアス低下は約30/20 mV、録音中の追加電流は約0.30/0.20 mA。[計算](../../cad/ldo-enable-candidate/reports/bias-discharge-budget.json)。この値はLDOの全過渡・マイク感度変化の保証ではない。
4. EM272はUA3=TPS22918のONをAN_LDO_ENと共通にする。UA3のQODを出力へ直結し、C5をR1=100 Ω経由で放電する。VIN=5 VでのQOD抵抗上限30 ΩとC5上限64.86 µFから、受動時定数は約8.56 ms。ON抵抗上限79 mΩによる公称0.6 mA時の追加給電降下は約0.047 mV。R9は置かず、[EM272Jの5 V・3.9 kΩ感度試験条件](https://primomic.com/pdf/EM272J.pdf)への影響を抑える。[TPS22918](https://www.ti.com/lit/ds/symlink/tps22918.pdf)、[計算](../../cad/ldo-enable-candidate/reports/bias-discharge-budget.json)。
5. UA2の出力にはC2/C8とR4+R5経由の受動放電経路、VREFにはR5経由の経路がある。U11を隔離しU24がANA_INをGNDへ接続した後、CA/CBにも受動放電経路がある。旧版の「アンプが駆動を止めた後」の5秒計算を、ENをLOWにした瞬間からの保証時間には転用しない。

## 時間配分と根拠

| 段階 | 維持する電源・操作 | 設計配分 |
|---|---|---:|
| 入力隔離 | 5V_SYS・1V8_IO・5V_AN維持、U11隔離/U24短絡 | 1 ms |
| マイク停止 | AN_LDO_EN=LOW、AN_PWR=HIGHのまま | 10 s |
| アナログ残圧 | LDO/マイクの能動駆動が停止した条件で、受動放電 | 5 s |
| 5V_AN放電 | AN_PWR=LOW、5V_SYS/1V8_IOは維持 | 1 s |

PUI/CMCのC5残圧は最長時定数約0.683秒を置いた10秒後に最大1.3 µV。EM272のC5は指定VIN=5 Vで0.1秒後に約47 µV。続く受動5秒は全節点の開始値を5.5 Vとした保守的なRC配分で、最大残圧はAMP_INの**6.33 mV**。5V_ANへ直結する容量は、アナログ子基板4枚を含め上限11.385 µF、U9の指定VIN=5 VにおけるQOD上限30 ΩとR25上限1020 Ωから時定数11.95 ms。詳細と回路照合は[停止計算](../../cad/ldo-enable-candidate/reports/stop-sequence-budget.json)。

この5秒の開始条件は「LDOとマイクの能動駆動が停止し、アンプ入力への継続給電がないこと」。EN LOWからのLDO全温度・全負荷の停止時間とアンプ過渡はデータシートの最大値だけで合成できない。**16.001秒はファームの初期待ち時間で、保証済み最大時間ではない。** 起動時も隔離状態で5V_AN→AN_LDO_ENの順に有効化し、マイク/アンプが整定してから入力を接続する。

## まだ閉じていない電気的条件

- EM272もUA3で同時停止する。C6経由でOPA376の入力保護へ流れ得る単一遷移電流はR8下限980 Ωと9.1 V配分から9.286 mA以下。これはOPA376の10 mA条件内で、TPS7A20が短時間について推奨する定格300 mAの5%＝15 mAよりも小さい。後者はLDOにこの電流が全て戻るとした保守比較であり、持続時間・電源レールの電圧・反復波形まで保証しない。[入力・雑音計算](../../cad/ldo-enable-candidate/reports/input-resistor-budget.json)、[OPA376](https://www.ti.com/lit/ds/symlink/opa376.pdf)、[TPS7A20](https://www.ti.com/lit/ds/symlink/tps7a20.pdf)。
- UA2とPUI/CMCのUA3の内蔵放電はEN LOWで働くが、データシートの150/60 Ωは代表値。主基板5V_ANを切る前に出力が十分低いことを、これらの数値だけで全温度保証しない。EM272のUA3は別のTPS22918で、QOD抵抗上限30 ΩにはVIN=5 Vという指定条件がある。[TPS7A20](https://www.ti.com/lit/ds/symlink/tps7a20.pdf)、[TPS7A02](https://www.ti.com/lit/ds/symlink/tps7a02.pdf)。
- AN_LDO_ENがLOWにならない、マイクが外部から駆動される、又はU11/U24が指示通りにならない場合は上記配分の対象外。ソフトで正常停止と報告しない。5V_AN遮断後に残るC6、OPA、ADC結合容量を含む全過渡波形は試作時に測定する。

## 次の判定

ファームに上の順序と待ち時間を反映する。試作後はC2・C5・C7・5V_AN・ANA_INを測り、**AN_PWRを下げる前に3V3_AMPとマイクバイアスが各10 mV未満**であること、OPA入力/3V3レールの逆給電で定格超過しないことを合格条件とする。通常停止で定格違反が見つかれば、量産設計前に回路を修正する。
