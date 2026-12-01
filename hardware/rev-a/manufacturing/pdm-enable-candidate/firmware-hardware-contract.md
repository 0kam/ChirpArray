# A20 ファームとハードの境界仕様

2026-09-25。アナログ起動・停止、SD、BLE/RTC/SWDは[A19契約](../ldo-enable-candidate/firmware-hardware-contract.md)を継承する。A20では次のPDM電源制御を優先して適用する。ファーム実装と実機検証は未完了。

| 端子・回路 | A20での役割 |
|---|---|
| D11 / J1-27 | `PDM_PWR_REQ`。push-pull LOWを初期値とする。 |
| R16 / 100 kΩ | U26の入力をGNDへ引く。 |
| U26 / SN74AUP1G126DBVR | 1V8_IOで動作し、D11を受けて`PDM_PWR`を駆動。OEは1V8_IO。 |
| R28 / 120 kΩ | U10 ENをGNDへ引く。U26無給電時の漏れ電流も配分する。 |
| C33 / 100 nF | U26の電源デカップリング。 |
| U10 / TPS7A2018PDBVR | `PDM_PWR`で1V8_PDMを起動停止する。 |

PDM起動は5V_SYS/1V8_IOが安定し、D12=HIGHで入力が隔離された状態から行う。D11=LOWを明示的に設定し、その後HIGHで給電する。1V8_PDMとクロック成立後のマイク起動時間を確保してから接続・取得する。録音中のD11は一定HIGHとし、PWM制御しない。

通常停止は録音停止要求・残サンプル回収→D12=HIGHで隔離→D11=LOW→1V8_PDM放電の確認→音声終了とSD停止→主電源OFFの順。LOWを出す間は1V8_IOと5V_SYSを維持する。D11を入力へ戻すことを正常停止命令の代わりにしない。APIの戻り値だけで放電・同期・データ連続性の合格にしない。

[電圧配分](../../cad/pdm-enable-candidate/reports/pdm-enable-budget.json)は定常条件の計算である。D11の入力遷移200 ns/V以下、5V_SYS維持中のEN<0.3 V、1V8_PDMの放電波形、冷間/温間起動、録音切替、異常終了を試作後に測定する。IO電源が中間電圧を通る全過渡の出力状態は保証済みではない。

音声設定は16 kHz・8ch・PCM16から開始する。SRC前の48 kHz取得量を基準にバッファを設計する。24 bit比較・デジタル前段利得は別実装と検証が必要で、簡易APIの利得引数を全8ch共通のデジタル利得と仮定しない。[音声設計判断](audio-design-decision.md)。
