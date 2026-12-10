# Wiring

Pin assignments come from [`firmware/main/app_config.h`](../firmware/main/app_config.h); change them there.
All signal levels at the ESP32 are 3.3 V.

## Signal connections

| Module | Module pin | ESP32 pin | Notes |
|---|---|---|---|
| A7682S LTE | RXD | GPIO17 (UART1 TX) | Check the breakout's UART level (1.8 V on some boards → level shifter) |
| A7682S LTE | TXD | GPIO16 (UART1 RX) | |
| A7682S LTE | DTR | not wired (`MODEM_DTR_PIN -1`) | GPIO14 if modem sleep is wanted |
| BZ-251 GPS | RX | GPIO26 (UART2 TX) | Needed only for UBX power commands |
| BZ-251 GPS | TX | GPIO25 (UART2 RX) | 38400 baud (auto-detected by the driver) |
| LIS3DSH | SDA / SCL | GPIO21 / GPIO22 | I2C 100 kHz, address 0x1E (0x1D if SDO to GND) |
| LIS3DSH | INT1 | GPIO34 | Input-only RTC pin: deep-sleep wake (ext1) |
| RC522 | MISO / MOSI / SCK / SDA(CS) | GPIO19 / 23 / 18 / 5 | SPI3 (VSPI), 3.3 V supply only |
| RC522 | RST | GPIO27 | Held low in sleep = hard power-down |
| PC817 output | collector | GPIO4 | Emitter to GND; ignition ON pulls GPIO4 low (ext0 wake) |
| Relay CH1 (cut) | IN1 | GPIO33 | Active low; use the **NC** contact in series with the ignition/starter line |
| Relay CH2 (siren) | IN2 | GPIO32 | Active low; NO contact switches 12 V to the siren |
| Status LED | anode | GPIO15 → 330 Ω | Cathode to GND |
| BOOT button | | GPIO0 | Hold 3 s: WiFi OTA mode |

## Power

```
Battery 12 V ─ fuse 2 A ─ SS54 (reverse polarity) ─┬─ TVS SMBJ20A to GND (overvoltage clamp)
                                                   ├─ XL4015 buck → 5 V ─┬─ ESP32 DevKit VIN
                                                   │                     ├─ BZ-251 VCC
                                                   │                     └─ TP4056 IN (18650 backup charger)
                                                   ├─ buck → ~4.0 V, ≥ 2 A, 1000 µF + 100 nF at the pins ─ A7682S VBAT
                                                   └─ relay COM / siren 12 V
Ignition 12 V ─ R (current limit) ─ PC817 LED ─ GND(vehicle)
```

A7682S draws ~2 A peaks during LTE transmit bursts: short, thick supply wires and the
bulk capacitor next to the module prevent brown-outs (the dashboard shows a modem
reboot counter if it happens). All grounds are common.

The diagram above is the power design reported in progress report 1; confirm it
against the assembled board before using it as documentation.
