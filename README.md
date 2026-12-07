# Maglev with a Luenberger observer + discrete LQR

A 20 mm steel ball held 10 mm under a hand-wound coil. The Hall sensor under the coil sees the ball
**and the coil's own field**. A PID that reads the Hall voltage as "position" gets fooled and drops the ball.
A state observer with the full output model y = a_x*x + a_i*i recovers the true gap.

Portfolio summary: [docs/portfolio_card.md](docs/portfolio_card.md)

## Simulation results (simulated, placeholder plant)
> **Simulated only.** All numbers below come from `sim/maglev_design.m` on a nonlinear model with **placeholder** plant
> values (R = 4 ohm, L = 30 mH, hold current 0.80 A at 10 mm, a_x = -120 V/m, a_i = 0.35 V/A). No hardware has been
> built yet; the bench identification will replace these values and this section.

Setup: nonlinear plant (m x'' = m g - C (i/x)^2, L i' = V - R i), RK4 at 50 kHz, 2 kHz discrete controller,
one-direction PWM (0-12 V), 2 mV Hall noise, ball released 1 mm low, 150 mN tap at 0.5 s, 2 mm step up at 1.0 s.
Run in MATLAB (plot below) and cross-checked in GNU Octave 8 with the control package: same poles, gains equal to float precision.

![response](docs/maglev_response.png)

| | Observer + LQR | Raw Hall used as position |
|---|---|---|
| Stays levitated | **yes** | **no**: the ball hits the coil after 0.05 s and the loop never recovers |
| Gap RMS error, 0.5-1 s after the step | 0.005 mm | n/a |
| Tap (150 mN, 20 ms) | 0.6 mm peak deviation, back in < 0.1 s | n/a |
| 2 mm step: undershoot / settling (2 %) | 117 % (min gap 5.7 mm) / 216 ms | n/a |
| Coil current peak / time at the 0 V limit | 1.65 A / 60 ms | n/a |

**Poles** (open loop: +44.3, -44.3, -133.3 rad/s; one unstable, as expected for magnetic levitation)

| Loop | z (Ts = 0.5 ms) | s-plane equivalent |
|---|---|---|
| State feedback + integrator | 0.910 +/- 0.046j, 0.949, 0.987 | wn 213 rad/s (zeta 0.88), 105 rad/s, 26 rad/s (integrator, tau 39 ms) |
| Observer (steady-state Kalman) | 0.006, 0.946 +/- 0.009j | 10 000 rad/s, 114 rad/s (zeta 0.99) |

**Gains** (`firmware/Maglev_Controller/maglev_gains.h`): K = [-8958 V/m, -112.5 V s/m, 10.52 V/A, -1.367e5 V/(m s)],
L = [-0.0084, -0.783, 0.0818].

**Robustness** (controller designed on the nominal plant, true plant parameter scaled one at a time;
grid 0.8x, 0.85x, 0.9x, 0.95x, 1.1x, 1.25x, 1.5x, 1.75x, 2x; pass = ball stays between 1.5 and 29 mm and settles on target):

| True plant vs model | Hold + tap only | 2 mm step | 2 mm step, ramped over 100 ms |
|---|---|---|---|
| Force constant C | 0.8x to 1.5x | 0.8x to 1.5x | 0.8x to 1.5x |
| Inductance L | 0.8x to 1.5x | 0.8x to 1.1x | 0.8x to 1.5x |
| Hall a_i (coil field) | 0.8x to 2x | 0.9x to 1.75x | 0.8x to 1.75x |
| Hall a_x (ball field) | 0.8x to 1.75x | 0.85x to 1.25x | 0.85x to 1.25x |

**What this says**
- The observer is the point of the project: with the same controller, reading the Hall voltage as position loses the ball.
- Regulation is robust; **large reference steps are not**. The 2 mm step drives the coil to 0 V for 60 ms and
  undershoots by 117 %, which cuts the tolerated a_x and L error. Ramping the reference over 100 ms brings the undershoot
  to 17 % and restores the L and a_i margins. Planned: ramp `REF` in firmware.
- a_i and a_x need to be measured to about +/-10 % before the first levitation attempt; R and ball mass matter little.
- The slow observer poles (0.946) are slower than the fastest controller poles (0.910). It works because it is a
  noise-weighted (Kalman) design; if the bench Hall noise is lower than 2 mV, speed the observer up.

## PCB: driver board (`pcb/kicad`, KiCad 9)
95 x 60 mm, 2 layers, hand-solderable (0805 / SOT-23 / through-hole), JLCPCB standard rules
(0.2 mm min track and clearance, 0.3 mm min drill). DRC: 0 errors. Fabrication files are in `pcb/kicad/fab/`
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

## Bench identification (not done yet)
1. Measure coil R with a multimeter and L with an LCR meter (or L = R*tau from the current rise on a scope at TP3/ISENSE).
2. Hold the ball at 8, 10 and 12 mm with spacers, raise `STEP <V>` until it just lifts, and note the current.
3. With no ball, run `STEP 1`, `STEP 2`, `STEP 3`, `STEP 4` -> a_i. With the coil off, hold the ball at 8/10/12 mm and run `RAW` -> a_x.
4. Put the numbers in the BENCH block of `sim/identify_plant.m` and run it. It writes `sim/plant_params.m`.
5. Run `sim/maglev_design.m`: it uses the measured plant, re-plots `docs/maglev_response.png` and regenerates
   `firmware/Maglev_Controller/maglev_gains.h`. Flash, run `ID`, then `ON`.
