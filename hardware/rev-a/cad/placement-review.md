# Rev.A 初期PCB配置 — A-placement-1

**2026-09-20追記:** 本文の598件・228部品は初期配置時の履歴。現在は[全6基板を配線し、SD予備抵抗分岐を削除](routing-review.md)したA-routing-10で、未配線0件・250部品。リンク先のPCB・各基板図・`placement.csv`は現在の状態を示す。下の初期一覧画像と`placement-checks.json`は履歴として保持した。再検査スクリプトは配線段階へ拡張し、現在は`routing-checks.json`を出力する。

2026-09-09。**6基板の外形・部品配置・実ネットを作成。未配線598件が残り、製造用ではない。** その他のDRC違反と回路図との不一致は0件。これは公称寸法による2D確認で、実物の嵌合・高さ公差・筐体・電気特性の合格を意味しない。アナログ保護の温度/過渡と48 kHz同期は未確認。

![初期配置の一覧](preview/pcb/placement-overview.png)

## 編集可能な成果物

| 基板 | 初期外形 | 層数 | 回路部品 | 未配線 | KiCad / 閲覧図 |
| --- | --- | ---: | ---: | ---: | --- |
| carrier | 90×80 mm | 4 | 127 | 396 | [PCB](carrier.kicad_pcb) / [SVG](preview/pcb/carrier.svg) / [PNG](preview/pcb/carrier.png) |
| PWR12 | 50×38 mm | 4 | 34 | 66 | [PCB](PWR12.kicad_pcb) / [SVG](preview/pcb/PWR12.svg) / [PNG](preview/pcb/PWR12.png) |
| PDM-mic | 18×18 mm | 2 | 4 | 11 | [PCB](PDM-mic.kicad_pcb) / [表面](preview/pcb/PDM-mic.png) / [裏面・表面からの透視](preview/pcb/PDM-mic-back.png) |
| A-PUI | 32×24 mm | 2 | 22 | 44 | [PCB](A-PUI.kicad_pcb) / [PNG](preview/pcb/A-PUI.png) |
| A-CMC | 32×24 mm | 2 | 22 | 44 | [PCB](A-CMC.kicad_pcb) / [PNG](preview/pcb/A-CMC.png) |
| A-EM272 | 32×24 mm | 2 | 19 | 37 | [PCB](A-EM272.kicad_pcb) / [PNG](preview/pcb/A-EM272.png) |

合計228部品は6設計を合算した値で、DNP5個とPCB機能4点を含む。別途、銅なし固定穴20個を追加した。8ch PDMの実機では同じPDM-micを8枚使用する。全実装部品は表面。アナログ3種類は外形・端子・固定穴を共通にし、EM272版はUA3とC3/C4を実装しない別回路になっている。

**従来の60×50 mm目標に対し、carrierは面積2.4倍の初期配置。最小寸法を達成したものではない。** 100ピン周辺のSpresense占有域、8個の6極GHと4個の4極GH、BLE禁止域を分離し、配線変更の余白を残した。電源の旧30×25 mm、PDMの旧12×18 mm、アナログの旧25×20 mmも今回の初期外形に更新した。小型化の次の判断材料は、筐体内寸・ハーネスの曲げ空間・配線後の空き面積。基板外形だけで完成品サイズを判断しない。

## Spresenseとの接続・固定

座標はcarrier表面から見た左上を(0,0)、右を+X、下を+Yとする。Sony公式寸法図を画像で確認し、公式DXFの100ランド列とも照合した。DXFは下から見た鏡像に反転せず、表面からの透視座標として扱う。

| 対象 | carrier上の公称座標・寸法 |
| --- | --- |
| Spresense占有域 | 左上(7,30)、20.6×50 mm。USB側が下辺 |
| J1中心 | (11.9,59.1)、KiCad角度+90°、表面 |
| J1端のパッド | 1=(13.44,68.9)、2=(10.36,68.9)、99=(13.44,49.3)、100=(10.36,49.3) |
| Spresense固定穴H5〜H8 | (9,32)、(25.6,32)、(9,78)、(25.6,78)。carrier側NPTH径2.1 mm |
| carrier外周固定穴H1〜H4 | (3,6.5)、(87,6.5)、(87.5,78)、(3,77)。NPTH径2.2 mm |
| 嵌合高 | DF40の公称3.0 mm。スペーサー長も3.0 mmを基準に選定・実測 |

Sony DXFのコネクター中心は左下基準(4.9,20.9)。したがってcarrier上では(7+4.9,30+50−20.9)=(11.9,59.1)。プラグとレセプタクルのはんだランド端は同じ寸法ではないため、ランド先端を直接重ねて中心を決めていない。

Spresenseの下はJ1と支持穴以外の部品を置かない。PCBにはパッド禁止領域を分割して登録し、検査コードでは部品courtyard全体が占有域に入らないことも確認する。下辺のUSBとSDの操作空間はDwgs.Userに示した暫定予約で、ケーブル実寸の保証ではない。SDは下辺から挿抜する。

Sony本体の穴は径2 mmなので、Spresense支持部は**M1.6・樹脂スペーサーを優先**する。周辺の金属を避けるため、特にGNSS側H5/H6には金属ねじを前提にしない。固定穴のcourtyard径4 mmは、選ぶねじ頭・スペーサーの外径上限の設計案。市販金具の寸法として確定していない。嵌合公差、基板反り、実ねじと高さの測定後に固定する。

根拠：[Sony寸法図](https://github.com/sonydevworld/spresense-hw-design-files/blob/4c12b9d1164641708699f168da94a9fb41533ed1/CXD5602PWBMAIN1/board_dimensions/CXD5602PWBMAIN1_board_dimensions_ja.pdf)、[裏面DXF](https://github.com/sonydevworld/spresense-hw-design-files/blob/4c12b9d1164641708699f168da94a9fb41533ed1/CXD5602PWBMAIN1/dxf/CXD5602PWBMAIN1_side_b.dxf)。参照コミットを固定し、[寸法抽出記録](reports/mechanical-sources.json)にハッシュと数値を保存した。

## BLE・GNSS・音孔の禁止領域

MDBT42Qは上辺に配置し、アンテナ下の帯を**全4銅箔層で配線・ビア・パッド・銅箔ベタ禁止**にした。部品本体上端はY=0.3 mm、アンテナ帯はY=0〜4.1 mm。基板の全幅に広げた禁止域であり、Raytac図の横幅を最小限だけ確保したものではない。金属筐体、電池、配線束、電源基板もこのアンテナ付近に重ねない。モジュール接地部は次工程で連続GNDと接地ビアを設ける。[Raytac仕様書p.10–11](https://www.raytac.com/upload/download_files/38a8a4a0aff945d8484507d60058109b.pdf)

標準KiCadランドの給電部直下の表面禁止域が、自身のNCパッド40/41にも重なっていた。専用コピー`Raytac_MDBT42Q_RevA`では、その小領域だけパッドを許可し、配線・ビア・ベタの禁止を維持した。別の独立検査で、そこに存在するパッドが**U14.40/41だけで、両方NC**であることを確認する。アンテナ帯の全層禁止は緩めていない。改変元はKiCad library contributors、ライセンスは[同梱文書](LICENSE-KICAD-LIBRARY.txt)。

GNSS側の上辺周辺は、支持穴を除き全層の銅箔禁止域を暫定設定した。これはSonyが今回の新しいcarrier外形について性能保証した距離ではない。受信感度と筐体内の金属配置は実機で確認する。

PDM-micは表面にMEMSを実装し、裏面から集音する。音孔は(9,4.32)、NPTH径0.8 mm。全層の音孔内には配線・ビア・ベタを禁止し、裏面には6×6 mmのベント/ガスケット用予約域を確保した。NPTHそのものをDRC違反にしないようパッド禁止フラグは用いず、裏面部品なし・音孔座標/径・MEMSランドを別検査する。GNDリングや6分割ペースト窓は従来の初期案で、ステンシルの確定・ベントの音響評価は残る。アナログのカプセルとベントは筐体側で保持し、MA1へ短いリード線で接続する。

## 配線へ引き継ぐ条件

主基板と電源基板は4層・1.6 mm、マイク基板は2層・1.6 mmを初期案とした。4層では表面部品/信号、In1連続GND、In2電源/低速信号、裏面信号を基本とする。**銅箔ベタ・放熱ビア・信号配線はまだない。** JLCの具体的な積層、誘電体厚、銅厚は未選定で、インピーダンス計算を完了していない。

初期DRCは銅箔クリアランス/最小線幅0.127 mm、銅箔−外形0.25 mm、穴間隔0.25 mm。標準配線幅0.2 mm、ビア0.6/0.3 mmを出発点とし、5 V・1 A経路には電流/温度から計算した別の幅を割り当てる。0.15 mmのパッド間隔を持つVSSOPに対し、既定0.2 mmのネットクラスを放置していない。これらは1 oz外層を想定した設計値で、発注条件の承認ではない。[JLCPCB能力表](https://jlcpcb.com/capabilities/pcb-capabilities/)

次の配線は、電源の入力コンデンサー・スイッチノード・出力インダクターと帰還回路を優先し、その後SD、PDM、アナログを進める。PDMの33 Ωはバッファ側、100 ΩはMEMS側に置いた。8ch同期は配線を等長にするだけでは保証できず、ファームウェア/AFE/録音データの確認が別途必要。

アナログの33 kΩ保護は−4.58 dBの減衰と抵抗雑音を生む暫定回路。最終配線前に温度・長い過渡・突然電池断の保護条件を詰める。部品交換の可能性があるため、この区画を製造確定として扱わない。[計算と残件](recording-review.md)

## 検証と再開方法

[配置検査結果](reports/placement-checks.json)、[実配置座標228行](placement.csv)。検査は保存済みPCBの846端子を回路図XMLと比較し、全6基板のネイティブDRCと回路図等価性、穴/コネクター座標、銅箔層数、禁止域、実装面を確認する。DRC除外はなく、既定で無視される検査も警告以上へ変更した。未配線598件を消したり除外したりしていない。閲覧図はKiCad自身のSVG出力を元に作成した。

```sh
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 hardware/rev-a/cad/check_pcb_placement.py
python3 hardware/rev-a/cad/check_control_cad.py
```

`build_pcb_placement.py`は生成用。既存PCBがある場合は停止し、明示した`--overwrite`でだけ全6基板を再生成する。KiCadで直接修正した後には実行せず、実PCB・配置表・独立検査の期待値を変更内容に合わせて更新する。回路図とPCBはUUIDで関連付けられており、KiCadの「回路図から基板を更新」を使用できる構成。実操作後にも再照合する。

次工程に残るものは、保護回路の確定、配線とGND/放熱設計、小型化、部品/ケーブル高さ、公差を含む嵌合、筐体/ベント、パネルと実装用フィデューシャル、PCBAの部品調達、Gerber/CPL、実機測定。現時点で発注ファイルは作っていない。
