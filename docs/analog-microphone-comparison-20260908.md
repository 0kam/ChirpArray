# Spresense交換式アナログマイクの比較

調査日: 2026-09-08。メーカー資料と国内向け販売ページを確認した候補選定。実機測定・購入・製造発注は未実施。

選定方針はユーザー確認済み: **PUI AOM-5024L-HD-R＋音響ベントを標準候補、CMC-6035-130Tを防水比較用、Primo EM272Jを低雑音比較用**とする。他候補は要求が変わった場合の参考として残す。

## 結論

**低雑音・高感度・少量調達のしやすさから、初回評価はPUI Audio AOM-5024L-HD-Rを第一候補とする。** 公称S/Nは80 dB、現行CME-1538-100LBより22 dB高い。Primo EM272Jも80 dB級の比較候補。小型ならEM419N、防水を優先するならCMC-6035-130T、省電力ならEM413を比較する。

主基板は特定マイクに固定せず、型番別のバイアス回路を持つ交換アダプターで接続する。Spresense内蔵入力のアナログ4ch／PDM8chという方針は継続する。[全体仕様案](spresense-replaceable-microphones-20260908.md)

## 比較の読み方

現行品はREADMEの記載に合わせて **CME-1538-100LB** を比較基準にした。メーカー公称値はS/N 58 dBA、感度−38 dBV/Pa、標準電源2 V、IP67。[Same Sky製品仕様](https://www.sameskydevices.com/product/audio/microphones/electret-condenser-microphones/cme-1538-100lb)

1 Pa＝約94 dB SPLを基準とするA特性S/Nでは、入力換算自己雑音の目安は `94 − S/N`。58 dBなら36 dBA、80 dBなら14 dBAで、公称差は22 dBになる。これはマイク単体の仕様からの換算で、録音機全体や屋外での改善実測値ではない。A特性の総合値だけでは鳥・昆虫の対象帯域の雑音分布は分からない。

感度は「同じ音圧でどれだけ大きな電圧が出るか」で、0に近い負の値ほど高感度。ゲインを上げてもマイク自体のS/Nは改善しない。アナログのdBV/PaとPDMのdBFSは直接比較しない。[PUIのS/N・感度解説](https://puiaudio.com/wp-content/uploads/2022/08/ChoosingTheRightMicrophone.pdf)

## 候補一覧

いずれも無指向性。感度は1 kHz・1 Paの公称値。自己雑音は上記の換算値。電流は1本当たりで、**最大値・代表値・単なる掲載値を混同しない**。電源回路、外付けアンプ、Spresense、SDの消費は含まない。

| 型番／メーカー | S/N、公称差 | 自己雑音換算 | 感度 dBV/Pa | 評価用電源・電流 | サイズ目安 | 防水・評価上の位置付け |
| --- | --- | --- | --- | --- | --- | --- |
| CME-1538-100LB / Same Sky（現行） | 58 dBA、基準 | 36 dBA | −38 ±3 | 2 V・500 µA掲載 | φ4 mm | IP67。比較基準 |
| **AOM-5024L-HD-R / PUI Audio** | **80 dBA、+22 dB** | **14 dBA** | **−24 ±3** | 3 V・500 µA掲載 | φ9.7 mm | IP等級なし。高感度・低雑音の第一候補 |
| **EM272J / Primo** | **80 dBA typ.、+22 dB** | **14 dBA** | −28 ±3 | 5 V・600 µA max. | φ10 mm | IP等級未確認。低雑音の比較候補 |
| EM419N / Primo | 75 dBA typ.、+17 dB | 19 dBA | −29 ±3 | 3.3 V・400 µA max. | φ5.8 mm | IP等級未確認。小型・高感度 |
| EM419NM1 / Primo | 75 dBA、+17 dB | 19 dBA | −32 ±3 | 1.8 V・350 µA max. | φ5.8 mm | IP等級未確認。低電圧・高感度 |
| **EM413 / Primo** | 74 dBA typ.、+16 dB | 20 dBA | −40 ±3 | 2 V・110 µA max. | φ5.8 mm | IP等級未確認。ECMの省電力候補 |
| IM73A135 / Infineon | 73 dBA typ.、+15 dB | 21 dBA | −38 ±1、差動 | 2.75 V・170 µA typ. | 4×3 mm | 部品単体IP57。低消費アナログMEMS |
| **CMC-6035-130T / Same Sky** | 70 dBA typ.、+12 dB | 24 dBA | −42 ±3 | 2 V・500 µA typ. | φ6 mm | **IP67**。防水ECMの交換候補 |

仕様出典: [PUI AOM-5024L-HD-R](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[EM272J](https://www.primocorp.co.jp/product-corp/fileview/11/EM272J.pdf)、[EM419N](https://www.primocorp.co.jp/product-corp/fileview/48/EM419N.pdf)、[EM419NM1](https://www.primocorp.co.jp/product-corp/fileview/49/EM419NM1)、[EM413](https://www.primocorp.co.jp/product-corp/fileview/51/EM413)、[IM73A135](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73a135-datasheet-en.pdf)、[CMC-6035-130Tメーカー資料・TME配布](https://www.tme.eu/Document/b765fd68a4384bdbd2dc78a7c7d764bf/cmc-6035-130t.pdf)。ECMのIP記載がないものはベントを使う設計前提であり、防水性能を推定していない。

## 選定理由と電源条件

### 第一候補: AOM-5024L-HD-R

現行より感度が14 dB高く、同じ音圧で出力電圧は約5倍になる。微小音に対して後段アンプ・ADCの雑音を相対的に抑えやすい。初回は仕様条件に合わせて**低雑音の3.0 V電源、負荷抵抗2.2 kΩ**で評価する。動作範囲は1～10 Vだが、3 Vから2 Vへの低下で感度が3 dB低下する記載があり、2 Vでも同じS/Nを保証する資料とは扱わない。

最大入力は110 dB SPL（THD<3%）。高感度なので近距離の大音量や衝撃音のクリップも確認し、Spresenseのゲインを現行設定のまま流用しない。単体のIP等級はなく、ベント・ガスケットを用いる。[メーカー仕様](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[製品ページ](https://puiaudio.com/product/microphones/aom-5024l-hd-r)

### 80 dB級の比較: EM272J

標準条件は**5 V・負荷抵抗3.9 kΩ**。3～10 Vで動作し、3 Vでの感度低下は5 V比で3 dB以内なので、5 V専用ではない。ただし80 dB級の性能比較は最初に5 Vで行い、3.3 V時の感度・雑音・クリップを別に測る。5 V生成が必要な構成なら、昇圧器の雑音と待機時停止を考慮する。最大入力122 dB SPLの記載はあるが、PUIと歪率条件を揃えた比較値ではない。[メーカー仕様](https://www.primocorp.co.jp/product-corp/fileview/11/EM272J.pdf)

### 小型と低電圧: EM419N / EM419NM1

EM419Nは3.3 V・4.7 kΩ、EM419NM1は1.8 V・3.3 kΩが公表条件。同じ75 dB級でも電源と感度が違う。数～20 cmの交換アダプターで両方を扱える構成にする。EM419NはAudioMothの外付けマイクにも使われ、完成品ではGORE GAW334ベントと組み合わせている。[Primo負荷抵抗一覧](https://primomic.com/products/)、[AudioMoth外付けマイク](https://www.openacousticdevices.info/product-page/audiomoth-external-microphone)

### 省電力: EM413

2 V・負荷抵抗15 kΩで、最大110 µA。4本でマイクのバイアス電源が負担する電力は最大約0.88 mW（電源損失・後段を除く）。感度は現行より2 dB低いが、マイク単体の自己雑音換算は16 dB低い。後段アンプ・ADCの雑音が十分小さい場合に有力。現行の2.2 kΩ負荷へそのまま交換しても仕様条件にはならない。[メーカー仕様](https://www.primocorp.co.jp/product-corp/fileview/51/EM413)、[Primo負荷抵抗一覧](https://primomic.com/products/)

### 防水ECM: CMC-6035-130T

現行同様のIP67で、公称S/Nを12 dB改善できる候補。2 V・2.2 kΩで評価しやすい一方、感度は現行より4 dB低いので、後段の雑音・ゲインも評価する。低雑音最優先の80 dB級ECMと比べると、自己雑音換算には10 dB差がある。[メーカー仕様](https://www.tme.eu/Document/b765fd68a4384bdbd2dc78a7c7d764bf/cmc-6035-130t.pdf)

### 防水アナログMEMS: IM73A135

正式発注型番は`IM73A135V01XTSA1`。通常モードは2.3～3.0 V、代表2.75 Vで73 dBA・170 µA。低消費モードは1.52～1.8 V、代表1.6 Vで71 dBA・70 µA。**3.3 Vを直接供給しない。** 差動出力をSpresense用に変換するアダプターの雑音・電流も加算する。片側出力だけを使って差動時の仕様をそのまま引用しない。[メーカー仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im73a135-datasheet-en.pdf)

部品単体IP57は、筐体全体の防水や水滴付着中の音響性能を保証しない。今回の用途ではMEMSも交換小基板に載せる。

## 調達とJLCPCB実装

以下は2026-09-08に取得した国内向けページの表示。価格は1個時・税別、送料を含まない。検索スニペットと直接開いたページの在庫が違う場合は、直接開いたページを優先した。国内向け通販での取扱いであり、国内倉庫在庫とは限らない。

| 型番 | 少量調達の表示 | 製造への反映 |
| --- | --- | --- |
| AOM-5024L-HD-R | [DigiKey Japan](https://www.digikey.jp/ja/products/detail/pui-audio-inc/AOM-5024L-HD-R/7898328): 13,293個、762円 | [JLCPCB C3273706](https://jlcpcb.com/partdetail/PUI_Audio_Inc-AOM_5024L_HDR/C3273706)登録あり。実装在庫・工程は未確定 |
| EM272J | [DigiKey Japan](https://www.digikey.jp/ja/products/detail/primo-company-limited/EM272J/25870265): 0個、2,886円 | 比較候補として維持。国内メーカー・販売代理店の少量対応と納期は未確認 |
| EM419N | [DigiKey Japan](https://www.digikey.jp/ja/products/detail/primo-company-limited/EM419N/25870801): 238個、1,371円 | ECMをケーブル付きアダプターに接続 |
| CMC-6035-130T | [DigiKey Japan](https://www.digikey.jp/ja/products/detail/same-sky-formerly-cui-devices/CMC-6035-130T/7784322): 196個、569円 | [LCSC C3273908](https://item.szlcsc.com/3836805.html)登録あり。PCBA実装条件は未確定 |
| IM73A135V01XTSA1 | [Mouser Japan](https://www.mouser.jp/en/ProductDetail/Infineon-Technologies/IM73A135V01XTSA1?qs=DRkmTr78QARiyz5PjKWiIA%3D%3D): 5,274個、465.1円 | MEMS小基板はPCBA向き。JLCPCBでの調達・実装受注は未確定 |

EM413にも[DigiKey取扱い](https://www.digikey.com/en/products/detail/primo-company-limited/EM413/25874806)がある。EM419NM1の少量在庫、Primo各品のJLCPCB直接実装用在庫は未確定。Primoは[公式ページでDigiKeyと国内代理店を案内](https://www.primocorp.co.jp/en/for-corp/)している。

**ECMの「はんだパッド」は、リフロー対応を意味しない。** PUIやSame Skyの今回のECM資料は手はんだの条件を示している。JLCPCBの商品属性にSMDと出ても、MEMSと同じリフロー工程で一括実装できるとは判断しない。主基板とアダプターの抵抗・電源IC・コネクタをPCBAで作り、ECMカプセルは後工程でケーブル接続・筐体固定する案が扱いやすい。必要ならこの後工程を含めた実装を見積もる。[PUI取扱条件](https://puiaudio.com/file/specs-AOM-5024L-HD-R.pdf)、[Same Sky手はんだ条件](https://www.tme.eu/Document/b765fd68a4384bdbd2dc78a7c7d764bf/cmc-6035-130t.pdf)

関連品`AOM-5024L-HD-F-R`も確認した。公式ページと公式図面はLead Wire表記だが、図面はパッド形状を示し、DigiKeyははんだパッドと記載する。帯域表記にも食い違いがあるため、「配線済みでそのまま挿せる」とは扱わず、購入する現物の端末仕様を確認する。今回は仕様が明確な`AOM-5024L-HD-R`を主候補とした。[公式ページ](https://puiaudio.com/product/microphones/aom-5024l-hd-f-r)、[公式図面](https://api.puiaudio.com/filename/AOM-5024L-HD-F-R.pdf)、[販売ページ](https://www.digikey.jp/ja/products/detail/pui-audio-inc/AOM-5024L-HD-F-R/12152286)

## 優先しない候補

- **TDK ICS-40730**: 74 dBA・285 µAで性能は良いが、TDK日本サイトは新規設計非推奨、InvenSenseサイトはEOLと表示。新規基板の標準実装には選ばない。[TDK製品情報](https://product.tdk.com/ja/search/sw_piezo/mic/mems-mic/info?part_no=ICS-40730)、[InvenSense製品情報](https://www.invensense.tdk.com/en-us/products/microphone/ics-40730)
- **Primo EM273**: 80 dB級だが−37 dBV/Pa、3線接続で大音圧対応を重視。今回は高感度を重視してEM272Jを先に評価する。[Primo公式一覧](https://www.primocorp.co.jp/en/for-corp/)

## 回路設計と比較測定への反映

1. アナログ共通口は、電源と音声入力を分離できるアダプター方式にする。型番別のバイアス電圧・負荷抵抗を交換側で設定し、主基板入力はAC結合と適切な信号レベルに揃える。初回PUI用は3.0 V・2.2 kΩ。5 VはEM272J標準条件の比較用に検討し、常時動作させない。
2. 最初の比較は現行CME、PUI AOM、CMC防水品を各2本程度。Primo EM272Jは調達後に80 dB級同士を比較する。小型・省電力を優先する場合にEM419N／EM413も追加する。これは試作案で、注文は行っていない。
3. 同一音源・位置・ケーブル長で感度を校正し、同じ入力音圧に換算して雑音を比較する。固定ゲインを使い、AGCで微小音やch間差を変化させない。
4. 音響的に静かな環境で自己雑音を測る。通常の室内録音には環境音が含まれ、14 dBAの単体自己雑音を測定できたとは限らない。48 kHzでA特性と対象帯域別の雑音スペクトルを評価し、16 kHz録音の帯域制限とデータシートの広帯域S/Nを混同しない。
5. マイクを外した開放入力ではなく、適切な等価ソースインピーダンス・バイアス条件で後段アンプ／ADCの入力換算雑音も測る。追加プリアンプの要否はこの結果で決める。
6. SD書き込み、電源回路動作中の周期ノイズ、近距離音でのクリップ、ベント装着前後の周波数・位相を比較する。定位に使うchは型番・電源・ベント形状を揃え、交換後に感度・極性・位相を再校正する。
7. マイク電源とバイアスも録音終了後に遮断し、電源OFFの回路への回り込み給電を防ぐ。録音中の数mWの差とスリープ電流を別々に測り、最終的には電池側で消費を評価する。
