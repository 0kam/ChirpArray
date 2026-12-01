# A19音声S/Nレビューの追加確認（2026-09-25）

追記：本確認後、ユーザーはAudioMoth用GAW334交換品の別途購入を指定した。[ベント選定](../acoustic-vent-selection.md)へ反映済み。以下の「ベント未選定」は確認時点の記録。U10 ENの修正結果は[A20](../manufacturing/pdm-enable-candidate/README.md)を参照。

対象は[Astraの音声レビュー](astra-a19-audio-2026-09-25.md)とA19固定版。343ファイルのSHA-256照合は失敗0件。固定版の回路・製造データは変更していない。以下の「確認」は資料・回路接続で確かめた範囲であり、録音品質の実測を意味しない。

| 論点 | 資料とCADから確認できたこと | 残る判断 |
|---|---|---|
| アナログ入力R8 | 1 kΩ追加によるAstraの理想モデル差は24 kHzで信号損失最大0.00032 dB、20 Hz～20 kHzの外付け電子回路雑音+約0.84～0.86 dB。ADC 0 dBの代表雑音を加えた同モデルの差は約0.0083 dB。 | 電源・EMI・ケーブル・実機ADC利得で変わる。9.1 dB信号減衰はA19には入っていない。 |
| EM272Jのバイアス | [A19ネット表](../cad/ldo-enable-candidate/recording-nets.csv)と[BOM](../manufacturing/ldo-enable-candidate/A-EM272/BOM.csv)で、`5V_AN → UA3(TPS22918) → R1(100 Ω) → C5(47 µF) / RL1(3.9 kΩ) → マイク`。UA2の3.3 V LDOはアンプ用。5V_AN自身も5V_SYSからのスイッチ出力。 | Primoの[EM272J仕様](https://primomic.com/pdf/EM272J.pdf)には電源変動の出力への結合率・PSRRがない。録音S/Nやハム量は計算で確定できない。 |
| C5の有効容量 | C5はYageo `CC1210MKX7R6BB476`、公称47 µF・10 V・X7R・±20%。[メーカー汎用資料](https://yageogroup.com/content/datasheet/asset/file/UPY-GPHC_X7R_6_3V-TO-250V)はこの品番の5 V印加時の実効容量を与えない。 | 47/23.5/10 µFでの100 Hz理想RC減衰9.9/5.0/1.5 dBは感度分析であり、実部品の保証値ではない。5V_AN、BIAS_FILTER、録音PCMの同時測定が必要。 |
| 降圧・電源雑音 | PWR12の主5 VはTPS62932降圧段。TIの[製品資料](https://www.ti.com/product/TPS62932)は軽負荷時PFM動作を示す。5V_ANおよびEM272バイアスに専用低雑音LDOはない。 | 500 kHz設定だけで可聴帯リップルがないとは言えない。実負荷とSD/BLE動作時の波形・スペクトルが必要。 |
| IM73のPCM16 | Sony Arduino 3.4.7 の`AudioClass::initRecorder`短縮呼出しは16 bitを既定にし、`initMicFrontend`にもそのbit長を渡す。公開SDKの[既存確認](../manufacturing/public-order-candidate/firmware-hardware-contract.md)では16 kHz・24/32 bit LPCMは入力検査で拒否される。16 kHz・8ch・PCM16は初期仕様。 | [IM73仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73d122-datasheet-en.pdf)の73 dBAと−26 dBFS/Paから得た自己雑音約−99 dBFSと、理想PCM16の量子化床約−98.1 dBFSは帯域・重み・丸め条件が違う。Astraの69.5 dB例は**実機S/N予測ではない**。同条件の16 kHz・8ch・PCM24を標準APIで比較する試験計画は成立しない。 |
| デジタル利得 | Sony Arduino 3.4.7 `libraries/Audio/Audio.cpp` の`init_mic_gain`はデジタル/アナログ選択とch別利得を未対応と記し、送る利得値は最初の4chだけ、残り4chは0。 | 簡易APIの利得指定で8ch PDMの最終PCM16丸め前に利得を掛けられるとは主張できない。SDK/DSP内部の順序・語長は未確認。録音後の増幅は量子化を改善しない。 |
| ベント | [AudioMothメーカー](https://www.openacousticdevices.info/audiomoth)は防水ケースにGore GAW334を使用。[Gore製品資料](https://www.gore.com/sites/default/files/resources/pdf/2025-09/gore-acoustic-vents-portfolio-datasheet-en.pdf)のGAW334代表値は1 kHz挿入損失1.6 mm内径で1.4 dB、S/N差2.9 dB。[設計ガイド](https://www.gore.com/sites/default/files/resources/pdf/2025-08/gore-acoustic-design-guide-tech-en.pdf)は内径1/1.6/2 mmで8.0/1.4/0.6 dBと示す。いずれも背面空洞長1 mm・開口径1 mmの試験条件。 | [本計画BOM](../bom-major.csv)のVENTは型番・寸法未定。Gore代表値を本筐体の音響特性へ転記できない。特に1 mm内径は大きな損失。筐体の音道、取付、濡れた後の応答を設計・測定する。 |
| PDM U10停止 | [既報](astra-a19-2026-09-25.md)の通り、D11 LOW保証上限0.4 VはTPS7A20のEN停止しきい値0.3 Vより高い。 | 5V_SYS維持中のPDM電源停止は仕様保証できず、製造版では回路修正が必要。これだけから音声S/N悪化は断定しない。 |

## 判定

現時点では、**A19の音声S/Nを実機で確認済みとは言えない**。回路上のR8追加は感度を実質的に落とさないと計算できる一方、最終的な低雑音性能を支配し得るのはADC利得、EM272の電源結合、PCM16処理、ベントと筐体である。これらの定量値は計測前に保証できない。特にベントは筐体部品として未選定であり、S/Nを優先するなら寸法付きの候補を先に決める。

基板側の確定的な修正対象はU10 ENのLOW保証不整合。別改版で修正して再レビューし、A19固定版は比較基準として保持する。組立後は静かな環境で全chの無入力PSD・94 dB SPL校正信号・クリップ点を測り、SD書込み/BLE通信有無、ベント有無、16 kHz/8chの欠落・位相を比較する。ここまで測って初めて録音S/Nと定位性能を合格判定する。
