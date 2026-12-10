# Production Build & Commissioning Checklist

Use this checklist when assembling and testing additional **MagLoopControl** units.

---

## 1. CYD Board Modification (`ESP32-2432S028` 2-USB)
- [ ] **Trace Isolation:** Cut `IO22` trace on `P3` Pin 3 (below `R16`) and remove copper sliver.
- [ ] **Isolation Check:** Multimeter continuity test between `CN1 -> IO22` and `P3 -> Pin 3` confirms **no continuity** (open circuit).
- [ ] **Backlight Check:** Confirm `P3 -> IO21` trace was **not** disturbed.
- [ ] **Jumper Install:** Solder 30 AWG insulated jumper wire from **ESP32 Pin 11 (`GPIO 26`)** to isolated **`P3` Pin 3** pad.
- [ ] **Jumper Continuity & Short Check:** Multimeter beeps between ESP32 `GPIO 26` and `P3` Pin 3 JST pin; zero continuity to neighboring ESP32 pins or `CN1 -> IO22`.
- [ ] **Strain Relief:** Tack jumper wire flat against PCB with Kapton tape or hot glue.

---

## 2. 74HCT32 Line Driver Assembly
- [ ] **Orientation Check:** Align both 74HCT32 DIP-14 ICs with half-moon notches facing the exact same direction.
- [ ] **Piggyback Solder:** Solder all 14 pins pin-for-pin cleanly; inspect with magnifier to verify zero solder bridges between adjacent legs.
- [ ] **Ground Ties:** Confirm `Pins 2, 5, 10, 12, 13` are tied to `Pin 7` (`GND`).
- [ ] **Open Output:** Confirm `Pin 11` (`4Y`) is left unconnected.
- [ ] **Power Pins:** Confirm `+5V` goes to `Pin 14` (`VCC`) and common `GND` goes to `Pin 7`.

---

## 3. Firmware Flash (USB Only — External 5V Disconnected!)
- [ ] Disconnect external 5V buck converter from CYD `P5` before plugging in USB.
- [ ] Verify `PUL_PIN = 26`, `DIR_PIN = 22`, `ENA_PIN = 27`, `cfg.pin_bl = 21`, `cfg.x_min = 3800`, `cfg.x_max = 200`, and `ENA_PIN` idle state `HIGH`.
- [ ] Flash `firmware/MagLoopControl/MagLoopControl.ino` and verify portrait UI renders crisply with `LOCKED` badge at top-right.

---

## 4. Leadshine DM422C & Live Bench Verification
- [ ] Verify DM422C DIP switches match `STEPS_PER_REV = 1600` and motor phase current rating.
- [ ] Verify `+5V` is connected to DM422C **`OPTO`** terminal.
- [ ] Verify `74HCT32 Pin 3` $ightarrow$ `PUL`, `Pin 6` $ightarrow$ `DIR`, `Pin 8` $ightarrow$ `ENA`.
- [ ] **Power-Up Test:** Apply 5V logic power and 12V–24V motor power. Confirm green power LED on DM422C is solid and motor shaft resists manual rotation (`LOCKED`).
- [ ] **Release / Engage Test:** Tap **`RELEASE SHAFT`** on CYD; verify badge flips to `FREE` and motor shaft spins freely by hand. Tap **`ENGAGE SHAFT`** to re-lock.
- [ ] **Motion & Direction Test:** Tap **`CW`**, **`CCW`**, **`STOP`**, and hold **`JOG FWD` / `BWD`**. If `CW` rotates counter-clockwise for the mechanical assembly, swap motor coil pair `A+` and `A-`.
