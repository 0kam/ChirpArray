# A19 アナログ入力の直流位置・損失・利得

2026-09-24。採用する**試作回路の設計根拠**。実際のS/N・DCオフセット・最大音圧は未測定。

マイク側はPUI、CMC、EM272Jの交換基板で、いずれもC6=1 µFによりカプセルのDCバイアスを切り、OPA376の+入力をR2=100 kΩでVREFへ置く。OPAはR7=0 Ωの1倍、AOUTから主基板のCA/CB=各1 µF、RA=1 kΩ、U11を経てSonyのアナログADCへ入る。録音中はU24がOFF、DA1～4は未実装。**ADC入力へ外部DCバイアスは掛けていない。** [Sony CXD5247の公表値](https://www.sony-semicon.com/files/62/pdf/p-28_CXD5247GF_technical_manual_rev1p3.pdf#page=35)はMICxのDC電圧をAVDD_MIC/2（1.8 V時約0.9 V）、フルスケール入力をAVDD_MIC/2 Vppの代表値としている。入力インピーダンス50 kΩも代表値で、外付け容量の漏れによるDCずれを評価するための保証済みDC抵抗値ではない。

公称1 kHzの受動損失はA18の[低損失計算](../../cad/low-loss-input-study.md)で、PUI/CMC約0.386 dB、EM272約0.529 dB。A19のR8=1 kΩはR2分岐よりアンプ側に挿入するため100 kΩとの新しい直流分圧を作らず、OPA代表入力容量19.5 pFだけを置く計算で24 kHzでも**追加0.00032 dB以下**。[A19の計算](../../cad/ldo-enable-candidate/reports/input-resistor-budget.json)は寄生容量・漏れ・カプセル個体差を含まず、実機減衰の保証値ではない。R9はPUI/CMCのBIAS_FILTERにあり、C5=47 µFで録音帯域のAC接地点となる。主な作用はバイアス電流約0.30/0.20 mAの追加で、音声経路への抵抗分圧を作る位置ではない。

外付け電子回路のA特性20 Hz～20 kHz雑音はA18モデル約0.947 µVrms（PUI/CMC、ADC端）から、R8追加のモデルで約1.045 µVrmsへ増える。外付け回路単独では+0.857 dBだが、Sony公表の0 dB時ADC代表S/N 90 dBAを加えた同じモデルでは+0.0083 dB。**これを実際の録音S/Nや16 kHz保存時のS/Nと呼ばない。** 非ゼロ内部利得、LDO雑音、マイク自己雑音の周波数特性、SD/BLE混入は未包含。[A18雑音と利得](../low-loss-candidate/analog-noise-and-gain.md)、[A19差分](../../cad/ldo-enable-candidate/reports/input-resistor-budget.json)。

初回は4ch共通0 dBでADC波形とDC位置を測る。各カプセルで0/6/9/12/15 dBを比較し、PCMクリップ率、音圧対波形、入力換算雑音、4ch利得・位相差を記録する。Sonyの0.9 Vppは代表フルスケールであり、全温度の保証済みクリップ電圧ではない。DA未実装、コンデンサー漏れ、スイッチ漏れ、ADC内部DC経路によりDC位置がずれる可能性は[A18感度表](../low-loss-candidate/analog-noise-and-gain.md#結合コンデンサーの漏れとdc位置の感度分析)に残す。初期試作の測定で実用ヘッドルームが不足すれば、同じファイルの出力レベル・内部利得・必要に応じた抵抗値を見直す。

保護の対象は通常の起動停止時の過渡。U11の隔離とU24の短絡を維持し、OPA入力R8を1 kΩにした。電池の突然断、外部マイク線への異常電圧、静電気の全条件をこの仕様で保証しない。録音中の約9.1 dB追加減衰を生むA17案は不採用。
