# Maglev with a Luenberger observer + discrete LQR

A 20 mm steel ball held 10 mm under a hand-wound coil. The Hall sensor under the coil sees the ball
**and the coil's own field**. A PID that reads the Hall voltage as "position" gets fooled and drops the ball.
A state observer with the full output model y = a_x*x + a_i*i recovers the true gap.

## Simulation result (`sim/maglev_design.m`, nonlinear plant, 2 mV sensor noise, 2 kHz control)
| | Observer + LQR | Raw Hall as position |
|---|---|---|
| Stable | yes | **no** (ball hits the coil in < 0.1 s) |
| Gap RMS error after a 2 mm step | 0.005-0.006 mm (simulated, random noise seed) | n/a |
| Recovers from a 150 mN tap | yes, < 0.1 s | n/a |

![response](docs/maglev_response.png)

The plant numbers (R, L, hold current, Hall sensitivities) are **placeholders until the bench identification**.

## Hardware: driver board (`hardware/maglev_driver`, KiCad 9)
95 x 60 mm, 2 layers, hand-solderable (0805 / SOT-23 / through-hole), JLCPCB standard rules
(0.2 mm min track and clearance, 0.3 mm min drill). DRC: 0 errors. Fabrication files are in `hardware/maglev_driver/fab/`
(`maglev_driver_JLCPCB_gerbers.zip`, BOM, schematic PDF).

| Block | Parts | Why |
|---|---|---|
| Input | barrel jack, MF-RG300 PTC fuse, 1N5822 crowbar, 470 uF | a reversed adapter blows the PTC instead of the board |
| Logic supply | RECOM R-78E5.0-0.5 (switching, 7805 footprint) | 12 V -> 5 V for the ESP32 without the 1.7 W a linear regulator would burn |
| Coil driver | ESP32 GPIO25 -> TC4427 gate driver (12 V) -> IRLZ44N, 1N5822 flyback | 3.3 V logic gives the MOSFET only a partial turn-on; the TC4427 drives the gate to 12 V and switches cleanly at 20 kHz |
| Current sense | 0.05 ohm 2512 shunt in the coil loop + INA180A1 (x20) -> 1.0 V/A on GPIO39 | the shunt sits on the 12 V side inside the flyback loop, so it reads coil current in both PWM states; Kelvin-routed sense lines |
| Hall input | JST-XH 3-pin, SS49E on a filtered 3.3 V rail, 470 ohm / 22 nF to GPIO36 | ratiometric to the ESP32 rail, output centred at 1.65 V inside the ADC range; RC removes 20 kHz PWM pickup |
| Bring-up | test points GND, GATE, COIL_N, HALL, ISENSE; power LED | scope probing without clipping onto parts |

![driver pcb](docs/driver_pcb.png)

ESP32 link (J3, 1x6 header): `5V  GND  3V3  PWM(GPIO25)  HALL(GPIO36)  ISNS(GPIO39)`.

## Firmware (`firmware/Maglev_Controller`, ESP32 Arduino core 3.x)
Compiles for `esp32:esp32:esp32` (324 kB flash, 20 kB RAM). Serial 921600:

| Command | Use |
|---|---|
| `STEP <V>` | no ball: steps the coil and prints Hall change + measured current -> a_i |
| `RAW` | 50 samples of Hall volts and coil amps -> a_x (coil off, ball on spacers) and lift-off current |
| `ID` | ball held at 10 mm, coil at V0: stores the Hall offset |
| `ON` / `OFF` | levitate / stop; trips off if the ball is lost for 50 ms or the coil passes 3 A |
| `REF <mm>` | move the set point, + = up |

## Bench identification
1. Measure coil R with a multimeter and L with an LCR meter (or L = R*tau from the current rise on a scope at TP3/ISENSE).
2. Hold the ball at 8, 10 and 12 mm with spacers, raise `STEP <V>` until it just lifts, and note the current.
3. With no ball, run `STEP 1`, `STEP 2`, `STEP 3`, `STEP 4` -> a_i. With the coil off, hold the ball at 8/10/12 mm and run `RAW` -> a_x.
4. Put the numbers in the BENCH block of `sim/identify_plant.m` and run it. It writes `sim/plant_params.m`.
5. Run `sim/maglev_design.m`: it uses the measured plant, re-plots `docs/maglev_response.png` and regenerates
   `firmware/Maglev_Controller/maglev_gains.h`. Flash, run `ID`, then `ON`.
