# Maglev with a state observer — portfolio card

**Status: simulated (placeholder plant). Driver PCB designed, not yet built.**

![response](maglev_response.png)

**Problem.** A Hall sensor under the coil sees the levitated ball *and* the coil's own field. A controller that treats
the Hall voltage as the ball position is fooled by its own current and loses the ball.

**Approach.** Modelled the coil-ball system (nonlinear force law, coil RL dynamics, Hall output y = a_x x + a_i i),
linearised at a 10 mm gap and designed a discrete LQR with integral action plus a steady-state Kalman (Luenberger) observer
that uses the full output model to separate ball position from coil field. 2 kHz loop on an ESP32.

**Simulated results (placeholder plant, nonlinear model, 2 mV sensor noise):**
- Observer + LQR holds the ball; the same controller fed raw Hall-as-position fails in 0.05 s.
- 0.005 mm RMS gap error in steady state; recovers from a 150 mN tap in under 0.1 s.
- Robust to 0.8x-1.5x error in force constant and inductance; Hall coefficients need about +/-10 %.
- Found that 2 mm reference steps saturate the coil drive (117 % undershoot); a 100 ms reference ramp cuts it to 17 %.

**Hardware.** 95 x 60 mm two-layer driver board (KiCad 9, JLCPCB rules, DRC clean): TC4427-driven IRLZ44N at 20 kHz,
Kelvin-sensed 0.05 ohm shunt with INA180 current amplifier, filtered Hall input, reverse-polarity protection.
ESP32 firmware with bench-identification commands and ball-lost / overcurrent trips.

**Tools.** MATLAB / Octave (Control System Toolbox), KiCad 9, ESP32 Arduino core 3.x.

**Next.** Build the coil and board, identify R, L, C, a_i, a_x on the bench, regenerate gains, levitate, and replace
these simulated numbers with measured ones.

Repo: github.com/Kirupo/maglev-observer
