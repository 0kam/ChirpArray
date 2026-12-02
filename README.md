# `ChirpArray`: a low-cost, easy-to-build microphone array for long-term ecoacoustic monitoring 
[![DOI](https://zenodo.org/badge/819257287.svg)](https://doi.org/10.5281/zenodo.14227066)
## Overview
`ChirpArray` is a microphone array for outdoor recording projects.  
It utilizes Sony's Spresense microcontroller as a processing module.
See https://doi.org/10.1111/2041-210X.14474 for more detail. Please also read the localization limitations below before building or using the array.

![](Figures/overview.jpg)

## Important limitations for sound-source localization
Before using `ChirpArray` for localization, please note the following limitations:

- **Sampling rate and channel synchronization:** 4-channel recording is possible at 48 kHz, but the channels may not be synchronized well enough for localization. Localization performance has only been confirmed up to 16 kHz.
- **Spatial-aliasing limit of the 8 cm microphone layout:** The largest spacing, between opposite microphones, is 0.08 m. Using the half-wavelength criterion (`d <= lambda / 2`) and a sound speed of 343 m/s at 20 C gives `f_alias = 343 / (2 * 0.08) = 2,143.75 Hz`. Therefore, about **2.14 kHz** is a conservative theoretical upper limit when phase differences from all microphone pairs are used. For reference, adjacent microphones are 0.0566 m apart, giving a corresponding limit of about 3.03 kHz.

## Features
- **Up to 4ch recording:**  
    `ChirpArray` has 4 microphones to enable sound source localization. Localization has been confirmed up to 16 kHz recording; 48 kHz 4-channel recordings may not have channel synchronization sufficient for localization.
- **Flexible recording setting and scheduling:**  
    Plenty of options for various research projects:
    * Sampling rate (16 kHz ~ 192 kHz)
    * Channels of recording (monaural, stereo, 4 channels)
    * Audio codec (WAV or MP3)
    * Recording schedule (see below) 
- **Low power consumption:**  
    `ChirpArray` can run with a 12 W solar power system due to Spresense's low power features.
- **Automated time correction using on-board GNSS**
- **Low cost:**  
    The whole system with solar power system costs about $200.
- **Easy to reproduce:**  
    All parts are available online.  
    No professional skills are required to assemble `ChirpArray`.

## Parts list
### `ChirpArray`  
| product name | product type | manufacture | price | quantity |
| --- | --- | --- | --- | --- |
| Spresense Main Board | Main processing board | SONY | ¥6000 | 1 |
| Spresense Extension Board | Extension board for microphone inputs | SONY | ¥4000 | 1 |
| CME-1538-100LB | Analogue microphone | CUI Devices | ¥500 | 4 |
| 2.2 kΩ carbon resister | general resister |  | Under ¥10 | 4 |
| Stripboard (36 mm x 24 mm) | general stripboard |  | Under ¥100 | 1 |
| pin header (2 x 8) | general pin header |  | Under ¥50 | 1 |
| micro SD Card (512GB) | general micro SD card |  | ¥10000 | 1 |

### *Optional:* Parts Example for Solar Powered Applications
| product name | product type | manufacture | price | quantity |
| --- | --- | --- | --- | --- |
| SY-M12W-12 | Solar Panel (12 W) | SANYOOO solar | ¥2500 | 1 |
| SA-BA10 | Solar Charge Controller | DENRYO | ¥4000 | 1 |
| WP7.2-12 | Battery (12 V, 7,2 Ah) | Kung Long Batteries Industrial | ¥3000 | 1 |

### *Optional* recommended off-the-shelf waterproof box
[Takachi BCAP151509G](https://www.takachi-el.co.jp/assets/attachments/images/BCAP151509G.pdf) (¥1,600)

## Hardware Assembling

### Water-proof enclosures
First, choose a case to house the Spresense. While we have published 3D models of cases that can be printed with a 3D printer, you can also use commercially available waterproof boxes for outdoor installations. If you opt for a commercially available case, select one with enough space to accommodate the Spresense Extension Board (at least 90mm x 90mm x 30mm). Commercially available cases tend to offer better waterproofing, so if you're installing the device near a pond or in a high-humidity environment, it might be better to go with a commercially available case.
![](Figures/cases.jpg)

The 8-channel A21 recorder has a separate [printable enclosure with interchangeable flat and two-height microphone layouts](3Dprintables/a21_field_case/README.md).
For the BCAP151509G box, the current design is the [8-channel microphone tower](3Dprintables/proposals/merged/README.md): a printed tower on the standing box with externally replaceable IM73D122 mic cassettes, self-indexing alignment (no hand-set angles), printed threaded mount and silicone-only seals, a board tray for the main and PWR12 boards, and a step-by-step [assembly guide](3Dprintables/proposals/merged/ASSEMBLY.md). Planar (A) and four-level 3D (B) layouts are available; test-fit parts have been printed, full assembly and field tests are pending.

### Placing microphones
Next, arrange each microphone at equal intervals around the circumference of an 8cm diameter circle. Note that the conservative spatial-aliasing limit of this layout is about 2.14 kHz when all microphone pairs are used; see [Important limitations for sound-source localization](#important-limitations-for-sound-source-localization) for the calculation. If you are using a printable case, attach the microphones as shown in the picture below, and route the wires inside the case. Seal the wire entry points with adhesive. If you are using a commercially available case, drill holes in the case to attach the microphones directly. We also provide a 3D model for a microphone mounting plate, which you can print and use with any cases (in `3Dprintables/off_the_shelf_cases/MicrophoneAdaptor.stl`). To avoid rain damage, please install the microphones on the underside of the case.

<img src = "Figures/mic2.jpg" width=300><img src = "Figures/mic1.jpg" width=300>

### Wiring microphones
Finally, wire the microphones. I recommend reading [the official tutorial](https://developer.sony.com/spresense/tutorials-sample-projects/spresense-tutorials/using-multiple-microphone-inputs-with-spresense) and [the hardware documentation](https://developer.sony.com/spresense/development-guides/hw_docs_en.html#_how_to_use_microphones) as well.
1. Attatch Sony Spresense to the Spresense Extension Board  
    See [here](https://developer.sony.com/develop/spresense/docs/introduction_en.html#_how_to_attach_the_spresense_extension_board_and_the_spresense_main_board) for more details.
2. Wire the microphones and bias resisters.
![](Figures/wiring.jpg)
The pin assignment of the Spresense Extension Board is shown as below. Follow the "Analogue" microphone placement and wire each microphone.  Make sure that each microphone is connected to the correct location.
![](https://developer.sony.com/spresense/development-guides/images/HW_Mic_placement_E.png)
>https://developer.sony.com/spresense/development-guides/images/HW_Mic_placement_E.png

### *3D models*
The 3D models were designed using Onshape and free to use and modify. See [the Onshape document](https://cad.onshape.com/documents/03e8f32e7241855707f43321/w/463fb24775ae6009ebde1d43/e/08f62e0ab2deafdc8f3bd898?renderMode=0&uiState=667e794788fb99170249fb00).

## Software Installation
1. Installing ArduinoIDE   
2. Setting up your Sony Spresense   

>For Step1. and 2., please refer to the [official tutorial](https://developer.sony.com/spresense/development-guides/arduino_set_up_en.html).

3. Setting recording options  
See [the Arduino Sketch](Arduino/timelapse_recorder/timelapse_recorder.ino) for more detail.    
You can set recording schedule, channels of recordings, sampling rate, and audio codec.

### GNSS RTC synchronization

Time-lapse mode corrects the RTC between recordings. The daily reception timeout is **180 seconds** (`daily_sync_timeout_ms = 180000`). It uses the following rules:

- **Power-on or invalid RTC:** wait for a fresh GNSS fix before recording starts. This initial acquisition has no timeout; the 180-second limit applies only to daily correction. A successful initial synchronization counts for that local date.
- **Deep-sleep wakeup or watchdog reset with a valid RTC:** reuse the RTC without waiting for GNSS before recording.
- **Daily attempt:** after closing a recording file, use the first gap with at least **185 seconds before the next scheduled wakeup** (180 seconds for reception plus `sync_cleanup_seconds = 5`). The wakeup remains `boot_to_record_delay = 15` seconds before recording, so this requires at least **200 seconds before the next recording start**. A valid fix ends the wait early.
- **Insufficient time:** defer to a later gap without consuming that day's attempt. If no suitable gap occurs that day, no daily correction is attempted.
- **Reception failure or timeout:** keep the existing RTC and next recording slot. The attempt counts for that day; retry on the next eligible local date, not repeatedly on the same day. Dates use `MY_TIMEZONE_IN_SECONDS` (JST by default), including for overnight recording schedules.
- **State across sleep/restarts:** `RTC_SYNC.DAT` on the SD card stores the last attempted date. If the file cannot be read or written, skip daily correction and print a serial message.

A fresh GNSS 2D/3D fix is required and fractional seconds are preserved. Corrections that would cross the previous recording start or the next wakeup guard are rejected. After correction, the sleep duration is recalculated against the already selected next recording slot. GNSS is stopped and ended after the attempt. Continuous mode does not use GNSS correction.

Run `python3 Arduino/tests/test_daily_rtc_sync.py` to check timeout, insufficient-gap, date-rollover, repeated-attempt, SD-error, and forward/backward correction behavior with simulated hardware. The sketch compiles with Spresense Arduino core 3.4.7 (MainCore, 1024 KB). GNSS acquisition/cleanup time, recording continuity, and timing differences between physical units still require hardware validation; RTC correction does not guarantee sample-level synchronization.

## How can I choose batteries and micro-SD cards?
![](Figures/consumption.png)

## How to cite
 Okamoto, R., & Oguma, H. (2025). ChirpArray: A low-cost, easy-to-construct microphone array for long-term ecoacoustic monitoring. Methods in Ecology and Evolution, 16, 302–308. https://doi.org/10.1111/2041-210X.14474 

```
@article{https://doi.org/10.1111/2041-210X.14474,
author = {Okamoto, Ryotaro and Oguma, Hiroyuki},
title = {ChirpArray: A low-cost, easy-to-construct microphone array for long-term ecoacoustic monitoring},
journal = {Methods in Ecology and Evolution},
volume = {16},
number = {2},
pages = {302-308},
keywords = {automated recording unit, ecoacoustics, microphone array},
doi = {https://doi.org/10.1111/2041-210X.14474},
url = {https://besjournals.onlinelibrary.wiley.com/doi/abs/10.1111/2041-210X.14474},
eprint = {https://besjournals.onlinelibrary.wiley.com/doi/pdf/10.1111/2041-210X.14474},
abstract = {Abstract Advances in passive acoustic monitoring (PAM) have highlighted the importance of recording devices and audio recognition techniques in ecosystem monitoring. This study introduces ChirpArray, a cost-effective and easily assembled microphone array for long-term ecoacoustic monitoring of outdoor ecosystems. The ChirpArray system features a four-channel microphone array that estimates sound source directions, aids in identifying individual animals and provides a detailed behavioural analysis. Unlike previous microphone arrays, ChirpArray is low-cost, low-power and waterproof, making it ideal for extended-field monitoring. It is a fully open source and is constructed from readily available materials, ensuring broad accessibility for applications ranging from local citizen projects to large-scale landscape recordings. This study details the power, storage consumption and localization performance of ChirpArray. Current measurements show that a small solar-power set-up can continuously operate the system. Localization tests using loudspeakers have yielded promising results. ChirpArray is a compact, energy-efficient microphone array designed for long-term outdoor recording, offering considerable advantages in ecoacoustic monitoring. Its exceptionally low power consumption allows for efficient and flexible deployment, making it an ideal solution for extended-field monitoring and large-scale landscape recordings.},
year = {2025}
}
```
