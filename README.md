# Blue-Noise-Detector

Arduino sensor firmware · **Version 0.1.0**

The main sketch runs on the Seeed Studio XIAO nRF52840 Sense. Pair it with the [Blue-Noise-Server Qt application](https://github.com/karlgoes/Blue-Noise-Server/tree/v0.1.0) to switch between time series and microphone spectrum data over Bluetooth Low Energy (BLE).

## Changes in 0.1.0

- Added a BLE control to switch output modes without reflashing the board. The board starts in Time series mode and returns to it after disconnection.
- Added a 4,096-point Hann-windowed FFT for the microphone. The spectrum covers 0–16,000 Hz with approximately 10.17 Hz between FFT bins. The firmware calculates the exact 16,000 Hz endpoint separately.
- Added frame IDs and bin offsets so the receiver can detect missing spectrum fragments. Spaced FFT notifications 60 ms apart to reduce packet loss on Windows.
- Preserved the existing time series CSV fields, A-weighted microphone levels, USB serial control and six-axis IMU readings.

## Build and run

1. Open [PDM_IMU.ino](PDM_IMU/PDM_IMU.ino) in Arduino IDE. Keep [AudioFFT.h](PDM_IMU/AudioFFT.h) in the same folder.
2. Select **Seeed nRF52 mbed-enabled Boards → XIAO nRF52840 Sense**. The tested board core is Seeeduino mbed 2.9.3. The sketch uses ArduinoBLE, LSM6DS3, Wire and PDM.
3. Upload the sketch, then select **XIAO-PDM-IMU** in the Qt application and connect.

| Mode | Microphone sample rate | Output |
| --- | ---: | --- |
| Time series | 16,000 Hz | 20 reports per second with IMU readings and microphone levels |
| Frequency Spectrum | About 41,667 Hz | 1,574 microphone levels per frame in 0.5 dBFS steps |

FFT mode suspends IMU reports. Spectrum levels are relative to digital full scale. Measuring absolute sound pressure requires acoustic calibration.

## Other sketches

[IMU_Capture](IMU_Capture) and [PDMSerialPlotter](PDMSerialPlotter) are standalone sketches for testing individual sensors.
