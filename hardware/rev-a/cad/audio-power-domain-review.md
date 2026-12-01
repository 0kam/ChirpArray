# 音声電源とマイク入力保護の再確認

> 現在の初回試作判断は[製造前レビュー](../manufacturing/prototype-release-review.md)を参照。全6基板の評価用試作として発注準備を進めるが、Spresenseへのアナログ接続と屋外使用は未承認。以下の保護性能・過渡・温度の未確認事項は解消していない。

2026-09-20。**製造前の未解決事項。拡張端子の1V8_IOを、音声ICのDVDDと同じ電源として扱えない。** 電圧の公称値が同じでも停止条件が異なる。全基板のERC/DRC・配線接続が正常であることは、この問題を検証しない。

## Sony回路図から確認した接続

Sony公開の[CXD5602PWBMAIN1回路図](https://github.com/sonydevworld/spresense-hw-design-files/blob/master/CXD5602PWBMAIN1/schematics/CXD5602PWBMAIN1_schematics_en.pdf)の4・5・7枚目を目視した。

| ネット | 回路図上の接続 | 本基板との関係 |
| --- | --- | --- |
| 1.8V_SPR_IO | IC4のDDC_IO、L5/C65の出力。CN4の79番へ | carrier J1.79=1V8_IO。U11のVDD、DA1〜4の上側クランプへ接続 |
| 1.8V_ACP | IC4 SW_18_OUT2、C30、IC4 DVDD(D12)へ | B-to-B 100端子の電源端子としては出ていない |
| AVDD_MIC | マイクアナログ電源。R11はXX=未実装で、1.8V_ACPとの直結を前提にしない | ADC内部バイアスと起動停止を、外部1V8_IOだけから推定しない |

5枚目でSW_18_IN1/IN2の共通元と1.8V_SPR_IO、SW_18_OUT2と1.8V_ACPを確認した。これは同じ元電源を持つスイッチ後の別ネットであり、常に独立した最小/最大電圧を取るという意味でもない。実物の基板版と回路図の対応も立上げ時に確認する。

[CXD5247技術資料p.25](https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf#page=25)ではMICA〜MICDの絶対最大入力は−0.3 V〜DVDD+0.3 V。基準はDVDDであり、拡張端子の1.8 Vではない。p.35の50 kΩは代表入力インピーダンス、DCバイアスはAVDD_MIC/2で、停止時のDC等価抵抗を保証しない。

## 現行回路で成立を確認すべき条件

上側ダイオードが仮にVFで制限すると、クランプ候補電圧は `V_IO + VF`。ADC上限に対して必要な条件は `V_IO − V_DVDD <= 0.3 − VF`。VF=0.24 Vを仮定しても電源差は60 mV以下が必要になる。これはダイオードの動的特性・配線インダクタンスを除く必要条件であり、十分条件ではない。

DVDDが0 V、V_IOが1.8 Vという停止状態では、上側クランプはADCの0.3 V上限を守らない。**実際にその瞬間に過電圧が発生したという測定結果ではないが、回路上のクランプ先だけで保護成立とする根拠はない。** U11が有効なら、アナログのAC結合過渡や、独立した1V8_PDMで動くデジタルマイクのHIGHがCXD側へ伝わり得る。

- 正常起動：音声側DVDD/AVDD_MICと内部バイアスの準備を完了し、入力が落ち着いてからU11を有効にする。単にMAIN_RUN=1、またはJ1.79=1.8 Vという判定では不足する。
- 正常停止：U11を先に無効にし、マイク電源を停止する。その後にSDKの音声電源停止へ進む。`setReadyMode()`内部で音声DVDDが落ちることを下記で確認した。クロック停止だけを先に呼ぶ曖昧な手順にはしない。
- 電池突然断：GPIO手順が実行されるとは仮定しない。DVDD、1V8_IO、1V8_PDM、U11のEN、ACP_MICを同時に評価し、DVDDの低下前に隔離が成立する根拠が必要。既存の100 kΩプルアップだけでは順序の保証にならない。
- 音声機能だけの停止・再初期化・異常終了も試験に含める。本体全体のOFF/ONだけでは網羅できない。

## SDKで確認した通常停止の境界

**U11を隔離する時点は`setReadyMode()`の呼出し前。`end()`直前やsetReadyModeの復帰後では遅い。** Arduino Spresense 3.4.7のAudioClass、Sony公開SDK v3.4.7、対応NuttX submodule、手元のリリース済みライブラリーの逆アセンブルを照合した。録音のみで出力側が無効、処理が成功する経路は次の通り。

1. `AudioClass::setReadyMode()`は`AUDCMD_SETREADYSTATUS`を送信し、処理完了を待つ（ローカル`Audio.cpp:479–514`）。
2. AudioManagerの`setRdyOnRecorder()`はFrontendとRecorderへ非同期の終了要求を送り、`cmpltOnRecorder()`が両方の完了を確認して`deactivateRecorder()`を呼ぶ。[Sony SDKソース](https://github.com/sonydevworld/spresense/blob/v3.4.7/sdk/modules/audio/manager/audio_manager.cpp#L2108)
3. `deactivateRecorder()` → `powerOffBaseBand(BB_POWER_INPUT)` → `cxd56_audio_dis_input()`。入出力とも無効になれば`cxd56_audio_poweroff()`へ進む。[同ソースの電源処理](https://github.com/sonydevworld/spresense/blob/v3.4.7/sdk/modules/audio/manager/audio_manager.cpp#L4182)
4. `cxd56_audio_poweroff()` → `cxd56_audio_analog_poweroff()` → `board_aca_power_control(CXD5247_AVDD | CXD5247_DVDD, false)`。デジタルマイクの設定でも、採用ビルドには`CONFIG_CXD56_AUDIO_ANALOG_CXD5247=1`があり、単にアナログマイクを使わないという理由ではこの経路を除外できない。[ドライバー](https://github.com/SPRESENSE/nuttx/blob/a98b7ce090a0db5aa36c0feced496592735c5c57/boards/arm/cxd56xx/drivers/audio/cxd56_audio_analog.c#L131)
5. `board_aca_power_control()`がCXD5247リセットをLOWにし、AVDD、DVDDの順に`board_power_control(..., false)`を呼ぶ。`POWER_AUDIO_DVDD=PMIC_LSW(2)`。[ボード処理](https://github.com/SPRESENSE/nuttx/blob/a98b7ce090a0db5aa36c0feced496592735c5c57/boards/arm/cxd56xx/common/src/cxd56_audio.c#L180)

ローカルの版表示は`SDK3.4.7-bb9c667`。公開タグのソース全体がこのビルドと同一であるとは断定せず、`libmodules.a`のdeactivateRecorder/powerOffBaseBand、`libdrivers.a`のpoweroff/analog_poweroff、`libboard.a`のboard_aca_power_controlの呼出しと引数を別途確認した。版・SHA256・確認した呼出しは[監査記録](reports/audio-sdk-power-audit.json)へ保存した。逆アセンブルは静的な呼出しの確認であり、実機の電圧・遅延の測定ではない。

通常の手順は、録音停止と残データ回収 → **MIC_PATH_EN_N=HIGH** → U11遮断成立 → AN/PDM電源OFF → `setReadyMode()` → `end()`。マイク電源を切った後のクロック停止はSDKに任せ、ACP_CLK_DMICを途中でGPIOへ奪わない。API失敗時や再初期化時もU11を隔離してから終了処理に入る。録音停止要求自体が失敗したときは録音の完全性を保証せず、まず入力を隔離する。GPIO立上りとU11の最大OFF遅延に基づく待ち時間は、回路改訂時に決める。

起動はU11隔離を保って`setRecorderMode()`/`initRecorder()`を完了し、音声バイアスと外部マイクの整定後に接続する。`setRecorderMode()`は内部で電源ONと入力有効化を要求するが、API成功だけを外部回路の過渡収束の証明にしない。

既存`Arduino/timelapse_recorder/timelapse_recorder.ino:595–596`はsetReadyMode/endを呼ぶが、Rev.A用U11隔離を実装済みとする根拠にはならない。今回、既存録音スケッチの変更・ビルド・書込みは行っていない。

この確認で通常停止のソフト順序は確定した。**突然の電池断、音声回路の予期しない電圧低下、低温のクランプ性能は未解決**であり、製造保留を解除する確認ではない。

## 負過渡のモデルを分ける

[計算スクリプト](calculate_recording_frontend.py)へ、初期コンデンサー電圧を保存する瞬時ステップ計算を追加した。Rs=RA+100 Ω、RB=1 MΩ。**以下のADC接続ケースは50 kΩをDC抵抗と仮定した感度分析で、Sonyが保証する内部モデルではない。** 1.65 Vはアダプターの静止出力の仮定。ダイオードなしの値と理想VF=0.24 Vでの値を分けた。

| 状態 | ダイオードなしの直後電圧 | 理想下側クランプ電流 |
| --- | ---: | ---: |
| AOUTだけ1.65→0 V、ADCバイアス0.9 V維持 | −0.1163 V | 0 µA |
| AOUTとバイアスが同時に0 V、50 kΩは残る仮定 | −0.4677 V | 11.66 µA |
| AOUTとADCがOFF、ADC入力が開放になる仮定 | −0.7675 V | 16.46 µA |
| U11を事前隔離し、1.65 VまでCAが充電済み | −1.5971 V | 42.36 µA |
| 同じ隔離状態で3.3 Vまで充電済み | −3.1943 V | 92.21 µA |

理想クランプが導通する行の電圧は−0.24 Vに固定されるが、それは入力した仮定でありBAT54Sの保護性能の証明ではない。隔離済みの行はU11入力側の計算で、ADCに同電圧が加わるという意味ではない。瞬時ステップの初期振幅は理想Cの値では変わらず、容量はその後の回復時間を変える。

ADCバイアス維持の同一仮定で、RA=1/4.7/10/33 kΩの無クランプ直後電圧は、それぞれ−0.7556/−0.6418/−0.5041/−0.1163 V。雑音を減らすためのRA低抵抗化は、負過渡の抑制との交換条件がある。33 kΩは現段階で維持し、単純な低抵抗化は行わない。

## 対策候補の判断

| 候補 | 得られる効果 | 現時点の判断 |
| --- | --- | --- |
| 現行BAT54S＋33 kΩとソフト順序 | 過渡電流を制限し、正常停止時に隔離可能 | 試験用候補。低温VF・突然断・DVDDとの追従は未確認 |
| 負電圧対応スイッチへの交換 | スイッチ自身の負過渡耐性を改善 | ADCの保護を自動では解決しない。導通中は負入力も通るため単独対策として不採用 |
| 電源監視によるU11強制隔離 | MCU処理に依存しない停止経路を追加可能 | 検出最大遅延＋遮断最大遅延と電源保持時間を比較する必要。1V8_IOだけの監視では音声電源だけの停止を検出できない |
| 音声DVDDへ直接クランプ | 上側の基準電源を合わせる | B-to-Bには直接出ておらず、本体への追加配線や改造が必要。現時点で採用していない。負側・注入電流の課題も残る |
| 低電圧バッファを追加 | ADC手前の信号を別段で制限する余地 | 雑音、停止時出力、電源注入を追加評価する必要。通常動作のrail-to-rail仕様だけで安全とはしない |

例：[TMUX4827](https://www.ti.com/product/TMUX4827)は負入力と電源OFF時の隔離に対応するが、正常ON時には負電圧を通す。これを追加するだけでADCクランプの代用にはならない。

**結論：アナログ保護の製造判断は保留し、音声電源との連動を含めて再設計・確認する。** 同期実験を再開したという意味ではない。全温度・異常断を「実測済み」とせず、未解決の回路条件を残したままGerberを製造承認へ昇格しない。

[電池断監視回路と計算](power-fail-proposal.md)をA-routing-8へ反映した。TPS3808EG01＋SN74AUP1G97、公称8.1405 V検出。保持容量は実効68 µFを候補とするが未実装。12 V待機電流は追加容量の漏れを除き約22.21 µAの混合モデル。監視回路・配線・ハーネス変更は完了し、保持部品・突入・INPUT_OK復帰条件・低温クランプは残件。

A-routing-9でU20の故障ラッチとU21/U22の波形整形を追加し、INPUT_OK復帰だけの再接続を禁止した。保持容量は[22 µF×10個の抵抗充電案](reserve-bank-review.md)へ検討を進めたが未実装。CAD整合と安定論理の検査は合格、過渡・保持・低温クランプは未完了。

A-routing-10では保持バンクC130〜139、R107、D103もCADへ反映済み。現在の部品・計算は[保持回路レビュー](reserve-bank-review.md)を参照する。1 A負荷・割当損失を含む保持時間は79.70 µsで、比較予算75 µsに対する解析値。過渡・低温・漏れの実測保証ではない。A-routing-8/9の「未実装」は当時の履歴であり、現在の状態ではない。
