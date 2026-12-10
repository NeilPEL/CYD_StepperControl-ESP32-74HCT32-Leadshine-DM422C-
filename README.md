# Stepper or Possible MagLoop Control — ESP32 CYD Stepper Controller & Pendant

Touchscreen and Wi-Fi web pendant controller for a **Leadshine DM422C** (and compatible `OPTO`-input digital stepper drivers) built around the **2-USB ESP32-2432S028 ("Cheap Yellow Display" / CYD)** and a **piggybacked 74HCT32** 5V line driver.

Note - the DM stepper driver needs ENA, PULSE and DIR. There are not enough free IO connections on a standard CYD so you need to manually cut the IO22 connection on P3 (this is doubled up anyway - it exists on the other connector) and then make a manual wire add to IO26 on the ESP32 castellated pin directly to the leg of P3 AFTER the cut track, so that gives you a JS adaptor connection "direct" to IO26 

Also - the reason for using a piggybacked pair of 74HCT32 is that one device cannot drive enough current to switch the Leadshine opto isolator. A better solution would be to use a commercial level shifter or another "74" logic device that can cope with the current pull. 

![System Wiring Schematic](docs/wiring_schematic.svg)

---

## Features

- **240×320 Portrait Touchscreen UI (`LovyanGFX`):**
  - **Continuous Run:** `CW`, `CCW`, `STOP`, and nonlinear speed adjustment (`5%–100%`).
  - **Hold-to-Jog:** Momentary `FWD` / `BWD` jog buttons with dedicated jog speed control.
  - **Precision Angle Move:** Configurable degree increments (`5°–3600°`) with `FWD` / `BWD` execution.
  - **Shaft Lock / Release:** Toggles driver `ENA` (`LOCKED` / `FREE`) with real-time status indicator.
- **Responsive Web Pendant (`http://motorcontrol.local`):**
  - Mirrors all touchscreen controls over Wi-Fi for remote tuning from a phone or tablet.
  - Scans up to three configured Wi-Fi networks (`WifiCreds nets[]`) at boot and falls back cleanly to offline touchscreen mode if none are available.
- **Hardware-Timed Step Generation:**
  - Uses a 1 MHz ESP32 hardware timer interrupt (`onStepTimer`) for jitter-free step pulses up to `2.77 kHz` (`MIN_HALF_PERIOD_US = 180`).

---

## Bill of Materials (BOM)

| Qty | Component | Specification / Notes |
| :-: | :--- | :--- |
| 1 | **ESP32-2432S028 (2-USB CYD)** | ST7789 240×320 TFT + XPT2046 resistive touch (Type-C + Micro-USB variant) |
| 2 | **74HCT32** (14-pin DIP) | Stacked/piggybacked pin-for-pin to double output drive current (~8–10 mA) for optocoupler inputs *(or 1× `74ACT32` drop-in replacement)* |
| 1 | **Leadshine DM422C** | Digital stepper driver (`OPTO`, `PUL`, `DIR`, `ENA` Common Anode interface) |
| 1 | **5V DC Buck Converter** | Powers CYD (`P5 -> VIN`), 74HCT32 (`Pin 14`), and Leadshine `OPTO` (`+5V`) |
| 1 | **12V–24V DC Motor PSU** | Main stepper motor power supply (`+V` / `GND` on DM422C; 24V recommended for higher top RPM) |
| 2 | **4-Pin JST-SH / 1.25mm Harnesses** | Plugs into CYD `CN1` and `P3` edge connectors |
| 1 | **30 AWG Insulated Jumper Wire** | Connects ESP32 `GPIO 26` to the isolated `P3` Pin 3 pad |

---

## Hardware Modification: Isolating `P3` Pin 3 for `GPIO 26`

On the 2-USB `ESP32-2432S028`, `GPIO 22` is routed in parallel to both **`CN1`** and **`P3`**. To carry three independent control signals (`PUL`, `DIR`, `ENA`) over the stock JST edge connectors without loose flying wires:

1. **Unplug all power and USB cables.**
2. **Cut the `IO22` trace on `P3`:** Locate `P3` Pin 3 (3rd pin from the left on `P3`, directly below resistor `R16`). Make two parallel scores ~1 mm apart across the surface copper trace between the via and the `P3` solder pad, and lift out the tiny copper sliver.
   - *Verify:* Multimeter continuity between `CN1 -> IO22` and `P3 -> Pin 3` must read **open circuit** (no beep).
   - *Caution:* Do **not** cut `IO21` on `P3`, which feeds the LCD backlight transistor.
3. **Bridge `GPIO 26` to `P3` Pin 3:** Solder a short 30 AWG insulated jumper wire from **ESP32 Pin 11 (`GPIO 26`)** to the isolated **`P3` Pin 3** solder pad. Secure the wire flat against the PCB with Kapton tape or a dot of hot glue.
   - *Verify:* Multimeter continuity beeps between ESP32 `GPIO 26` and the `P3` Pin 3 JST contact, with no shorts to adjacent pins.

---

## Complete Wiring Map

### 1. CYD Edge Connectors & 5V Rail $
ightarrow$ Piggybacked 74HCT32

![74HCT32 Pinout Diagram](docs/74hct32_pinout.svg)

| Signal / Rail | Source | 74HCT32 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **Step Pulse (`PUL`)** | **CYD `P3` $
ightarrow$ Pin 3** *(bridged to `GPIO 26`)* | **Pin 1** (`1A`) | Matches `PUL_PIN = 26` in firmware |
| **Direction (`DIR`)** | **CYD `CN1` $
ightarrow$ `IO22`** | **Pin 4** (`2A`) | 3.3V logic input |
| **Enable (`ENA`)** | **CYD `CN1` $
ightarrow$ `IO27`** | **Pin 9** (`3A`) | 3.3V logic input |
| **+5V Supply (`VCC`)** | **5V Buck Converter `+5V`** *(shared with CYD `P5 -> VIN`)* | **Pin 14** (`VCC`) | Powers 5V logic outputs |
| **Common Ground** | **5V Buck Converter `GND`** *(shared with CYD `P5 -> GND`)* | **Pin 7** (`GND`) | Shared logic ground reference |
| **Unused Gate Inputs** | **74HCT32 `Pin 7` (`GND`)** | **Pins 2, 5, 10, 12, 13** | Ties `1B, 2B, 3B, 4A, 4B` to `0V` so gates act as non-inverting buffers |
| **Unused Gate Output** | **Pin 11** (`4Y`) | *Leave open* | Never tie an active output pin to `GND` or `+5V` |

### 2. Piggybacked 74HCT32 $
ightarrow$ Leadshine DM422C (Common Anode)

| Signal / Rail | Source | DM422C Terminal | Notes |
| :--- | :--- | :--- | :--- |
| **Optocoupler Anode** | **5V Buck Converter `+5V`** | **`OPTO`** | Common `+5V` supply for all internal optocoupler LEDs |
| **Step Pulse (`PUL`)** | **74HCT32 `Pin 3` (`1Y`)** | **`PUL`** | 5V pulse train |
| **Direction (`DIR`)** | **74HCT32 `Pin 6` (`2Y`)** | **`DIR`** | `0V` = CW, `5V` = CCW *(swap coil pair `A+/A-` to reverse)* |
| **Enable (`ENA`)** | **74HCT32 `Pin 8` (`3Y`)** | **`ENA`** | `HIGH` (`5V`) = Shaft Locked (`LOCKED`); `LOW` (`0V`) = Shaft Released (`FREE`) |

---

## Firmware Setup (`Arduino IDE`)

1. Install the **`LovyanGFX`** library via Arduino Library Manager (`v1.3.1` or newer).
2. Select board **`ESP32 Dev Module`** (`CPUFreq: 240MHz`, `Flash Size: 4MB`, `Partition Scheme: Default`).
3. Open `firmware/MagLoopControl/MagLoopControl.ino` and enter up to three Wi-Fi credentials in `nets[]`:
   ```cpp
   const WifiCreds nets[] = {
     { "YOUR_SSID_1", "YOUR_PASS_1" },
     { "YOUR_SSID_2", "YOUR_PASS_2" },
     { "YOUR_SSID_3", "YOUR_PASS_3" }
   };
   ```
4. **Power Safety Rule:** Unplug external `+5V` from CYD `P5 -> VIN` before connecting a USB cable to your PC for flashing.

---

## Additional Documentation

- [Production Build & Commissioning Checklist](docs/build_checklist.md)
- [System Wiring Schematic (SVG)](docs/wiring_schematic.svg)
- [74HCT32 Piggyback Pinout Diagram (SVG)](docs/74hct32_pinout.svg)
