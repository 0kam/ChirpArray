# PDM比較試作計画（追加方針採用・未発注）

2026-09-24更新。ユーザーが、事前にクロックを測定できないため代替マイクも含めて試作発注する方針を選択した。**発注前のIM73クロック実測は必須条件から外す。** IM73を残し、MP34DT06JTRを追加子基板の第一候補にする。**MP34専用の回路図・配線済みPCB・候補BOM/CPLを作成し、独立した静的検証を通過した。Gerber・発注ZIP・JLCアップロード・実装承認・追加総額は未完了。** 主基板の接続はA16を基準とし、A17保護比較案にも同じPDM端子を維持した。保存カートは変更していない。

## 作成した比較基板

[KiCadと検査方法](../../cad/pdm-comparison-candidate/README.md)、[回路図](PDM-MP34-schematic.pdf)、[表面図](PDM-MP34-top.pdf)。18×18 mm・2層・Top実装5部品。GH6極の1=1.8 V、2=GND、3=CLK、4=GND、5=DATA、6=LRを維持。MP34、1 µF、100 nF、DATA直列100 Ωを実装する。

メーカーの上面/下面図を照合し、ST DS12698 Rev3 Fig12の専用ランドを作成。上面音孔のため基板音穴は設けない。音孔を塞ぐ洗浄・塗布・吸着を避ける工程確認が必要。公式ST文書の[Arduino配布コピー](https://content.arduino.cc/assets/MP34DT06J.pdf)も図面照合に使用した。

ERC/DRC/未配線/回路図不一致0。全パッドと論理ネット、物理銅箔、信号ランド座標/寸法、BOMを照合。全8ビアの穴とSMDマスク開口の接触0、最小間隔0.400 mm。全実装Top、表裏tent指定。[結果とハッシュ](../../cad/pdm-comparison-candidate/reports/mp34-checks.json)。既存IM73の合格を流用した結果ではない。

新CPLはKiCadの生の回転値で、JLCプレビュー未承認。GPIO設定、実機の電圧・タイミング・同期・音響特性を検証済みとはしない。MP34の生産終了、AXCとのDC雑音余裕0 Vという制約は残る。

## 比較構成と数量計画

既存IM73の8ch一式に対して、別型番を8ch＋予備2枚の計10枚だけ追加する。比較用に全5セット分を追加しない。既存GH6極、ケーブル、主基板側の接続規格を共通化する。マイク単体のランド互換は前提にせず、型番専用の子基板にする。

主評価は16 kHz・8ch・PCM16。同じ型番8個で揃え、同一位置/方向・ケーブル長・入力条件で交換比較する。左右共用DATAの一組へ異種マイクを混在させる構成は初回評価にしない。マイク固有の遅延・感度差と、配線/録音経路の同期不良を切り分ける。

## 選定結果

| 候補 | 雑音性能・クロック | 調達/実装 | 判断 |
|---|---|---|---|
| IM73D122 | S/N 73 dBA、3.072 MHzでduty 48–52% | 既存設計・見積りあり | 低雑音の主候補を維持。波形確認は試作後へ移行 |
| MP34DT06JTR / C503097 | S/N 64 dBA、1.2–3.25 MHz、duty 40–60%、感度−26 dBFS | JLC実画面：在庫3,552、発注可能数3,498、10個以上1.8047 USD/個、**Standard Only**、SMT、MSL3 | 比較試作用の第一候補。ただしメーカー生産終了。公開版の標準には不採用。Economic化の節約対象にもならない |
| CMM-4030DB-26154L-TR | S/N 65 dBA、1.3–4.8 MHz、duty 40–60%、感度−26 dBFS、IP定格なし | 新製品として販売、DigiKey掲載在庫1,895個・10個14.50 USD（検索取得時点）。JLCの完全型番検索は0件 | 継続採用向けの電気的候補。ただし「JLC通常発注だけで届く」条件は未成立。部品持込み/個別問い合わせ前提の標準品にはしない |

MP34の在庫/価格/Standard限定は2026-09-24のJLC部品詳細を直接確認したもの。予約・購入はしていない。在庫があることと、製造を継続していることを区別する。旧検討時にはMP34の寿命状態を確認できていなかったため、今回の生産終了情報を優先する。

MP34の**マイク10個だけで18.047 USD≒2,888円**（160円/USD）。基板・コネクタ・受動部品・工場損耗予備・Standard実装/準備費・税送料を含まない。完成子基板10枚の追加総額は未見積り。比較用子基板を独立案件にすれば、既存6基板全体をStandardへ変更する必要はない。現行26万円の申請目安に追加費が含まれているとは扱わない。

### 今回優先しない候補

- IM69D130：3.072 MHzでは同じ48–52%条件で、クロック条件を緩める目的に合わない。メーカーは新規設計非推奨。
- ICS-41351：メーカーがNRND/EOLを記載し、現行データシートのduty条件も単純な40–60%代替ではない。
- IM69D128S：duty 45–55%で、Sonyの40–60%全域を受ける候補ではない。
- CMM-4030DT-26165-TR / C3171804：duty 40–60%だが最大クロックが3.072 MHzで発振誤差の余裕がない。JLC実画面では在庫0/Pre-order、パッケージ未記載・Wave Soldering表示もあり、通常発注の確実性で選ばない。

## 比較で確認すること

1. 最長20 cm配線と8個接続時のCLK duty・立上り/立下り・電圧、およびDATAのsetup/holdと左右切替を実測。40–60%許容でも主基板からマイク端までの歪みを無視しない。
2. マイク電源とCXD5247音声DVDD間のDC論理余裕、OFF時の逆給電を確認。MP34への交換だけで既存H1/H2を閉じない。
3. 無音時の入力換算雑音と弱い鳥声、周波数特性、飽和を同じ録音条件で比較。MP34はカタログS/NがIM73より9 dB低い。16 kHzへの帯域制限後の差は実測する。
4. 共通音源による8ch相対遅延、長時間のサンプル数・drop・ドリフト、SRC後の同期を記録する。
5. 録音時のマイク電流と装置全体の電流を測る。カタログ電流の試験クロックが異なるため、値をそのまま3.072 MHzの実測比較とはしない。
6. MP34は上面音孔、IM73は下面音孔なので、音孔位置とガスケット/音響ベントを専用設計する。防水性能はマイク単体と筐体全体を区別し、同等のベント条件で音響性能を再評価する。

MP34試作の費用対効果と、公開版の継続調達候補は別に判断する。比較試作を発注計画へ含める方針は採用済み。10枚は設計側の数量計画で、完成子基板のCADは静的検証済みだが、工程・最終金額はまだ確定していない。注文・支払いの実施や、公開版の標準採用を意味しない。

## A16受信段との追加照合

MP34のクロックduty許容40–60%はSonyの出力規定と合う。ただしDATA出力保証はHIGH≥0.65×Vdd、LOW≤0.35×Vdd（1 mA条件）で、A16のAXC入力しきい値0.65/0.35と一致するだけであり、仕様の端点を比べた雑音余裕は0 V。IM73用に計算した88 mVをMP34へ流用しない。受信条件と配線負荷は実機で確認し、クロック条件が合うことだけでシステム互換を保証しない。STのTdv最大105 ns、100 pFの条件も用いてsetup/holdを別途評価する。

今回のメーカー再確認ではMP34DT05-Aも生産終了のため、公開標準の長期供給対策としては置き換えない。MP34DT06Jの在庫・価格・Standard限定は上記の同日照合記録を参照し、発注直前に再照合する。

## 出典

- [ST MP34DT06Jの生産終了表示](https://www.st.com/en/mems-and-sensors/mp34dt06j.html)、[STデータシート](https://www.st.com/resource/en/datasheet/mp34dt06j.pdf)
- [JLC MP34DT06JTR / C503097](https://jlcpcb.com/partdetail/STMicroelectronics-MP34DT06JTR/C503097)
- [Same Sky CMM-4030DB-26154L-TR仕様](https://www.sameskydevices.com/product/resource/cmm-4030db-26154l-tr.pdf)、[日本語製品情報](https://jp.sameskydevices.com/product/audio/microphones/mems-microphones/cmm-4030db-26154l-tr)
- [DigiKey CMM調達情報](https://www.digikey.com/en/products/detail/same-sky-formerly-cui-devices/CMM-4030DB-26154L-TR/29271551)、[JLC完全型番検索](https://jlcpcb.com/parts/componentSearch?searchTxt=CMM-4030DB-26154L-TR)
- [IM69D130仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im69d130-datasheet-en.pdf)、[製品寿命](https://www.infineon.com/part/IM69D130)
- [ICS-41351製品情報](https://invensense.tdk.com/products/digital/ics-41351/)、[データシートv1.4](https://product.tdk.com/system/files/dam/doc/product/sw_piezo/mic/mems-mic/data_sheet/ds-000157-ics-41351-v1.4.pdf)
- [IM69D128S仕様](https://www.infineon.com/assets/row/public/documents/24/49/infineon-im69d128s-datasheet-en.pdf)
- [CMM-4030DT-26165-TR仕様](https://www.sameskydevices.com/product/resource/cmm-4030dt-26165-tr.pdf)、[JLC登録](https://jlcpcb.com/partdetail/CUIDevices-CMM_4030DT_26165TR/C3171804)

- [ST MP34DT05-Aの生産終了表示](https://www.st.com/en/mems-and-sensors/mp34dt05-a.html)
