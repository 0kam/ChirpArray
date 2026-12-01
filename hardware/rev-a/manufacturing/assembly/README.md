# A-routing-10 実装図

2026-09-20。上面から見た部品配置。PDF/SVGは拡大可能で、印刷倍率は寸法測定に使わない。銅箔・回路・CPLの変更はない。BOM、CPL、`manual-and-omitted.csv`と併用する。JLCの部品モデル回転角はオンラインで別途照合する。

| 基板 | PDF | SVG |
| --- | --- | --- |
| 主基板 | [carrier](carrier-top.pdf) | [carrier](carrier-top.svg) |
| 電源 | [PWR12](PWR12-top.pdf) | [PWR12](PWR12-top.svg) |
| PDM | [PDM-mic](PDM-mic-top.pdf) | [PDM-mic](PDM-mic-top.svg) |
| PUI | [A-PUI](A-PUI-top.pdf) | [A-PUI](A-PUI-top.svg) |
| CMC | [A-CMC](A-CMC-top.pdf) | [A-CMC](A-CMC-top.svg) |
| EM272 | [A-EM272](A-EM272-top.pdf) | [A-EM272](A-EM272-top.svg) |

部品番号を見やすくするため、F.Fabと外形を表示し、全パッド番号の重ね描きは省いた。黒塗りの穴はドリルの表示であり、穴を塞ぐ指定ではない。PWR12のD101表記だけは一時コピー上で記号の下へ移動した。製造元のPCBは変更していない。

## 向きと手付け

- PWR12のD101、D103は、この上面図の左側がカソード（pad 1）。D103の縦線はF.Fabにのみあり、現物シルクにはない。部品の帯と図を照合する。D103はSTPS3L40UF / C167446。SMCのSTPS3L40S / C167445を代用しない。
- J101は図の左穴がpin 1＝12V_BAT、右穴がGND。J102は左から5V_EXT、GND。J103は左から3V3_AON、GND、MAIN_RUN、INPUT_OK。これら3個はSMT発注から除外した手付け品。ケーブル側から見た番号は[ハーネス表](../harnesses.md)で確認する。
- carrierのJ1は上面図の長いコネクター。pin 1は右列の下端側。上下反転・裏面実装をしない。Spresenseは裸基板の検査が終わるまで取り付けない。
- UD1の小さい点はpin 1側、大きい黒丸は底面音孔の位置。音孔はNPTH 0.8 mm。基板の裏側から集音し、接着剤・洗浄液・ペーストを入れない。
- アナログ3基板のMA1は左の角形ランドが＋、右が−。カプセルは筐体へ固定して配線する。JP1はSMT部品ではなく、初期評価でははんだで閉じて1倍から開始する。
- 基板名と改版のシルクがないため、受領時に各袋へ基板名・A-routing-10・個体番号を記載し、組立前に現物の空き部分へ同じ識別を付ける。PUI/CMCは部品配置が同じなので外観だけで判定しない。記載・ラベルで音孔、ベント接着面、接点、BLE/GNSSアンテナ領域を覆わない。

## 再生成と確認

`cad/export_quote_package.py`の`export_assembly()`でPDF/SVGを生成する。添付PNGは各PDFをPopplerで1600 pxへ描画した目視用。全6ページを確認した。細かい参照番号はPDF/SVGを拡大して読む。

[製造画像レビュー](../gerber-review.md)と[立上げ手順](../bring-up.md)に従う。この実装図は通電許可やPCBA受入れ承認を意味しない。
