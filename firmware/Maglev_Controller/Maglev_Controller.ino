/*
  Maglev controller: observer-based discrete LQR with integral action, 2 kHz on an ESP32.
  Gains come from sim/maglev_design.m -> maglev_gains.h (regenerate after bench identification).

  Hardware: hardware/maglev_driver (KiCad), connector J3 -> ESP32 DevKit
    J3.1 5V   -> VIN        J3.4 PWM   <- GPIO25  (TC4427 -> IRLZ44N, 20 kHz)
    J3.2 GND  -> GND        J3.5 HALL  -> GPIO36  (SS49E on 3V3A, RC 470R/22nF)
    J3.3 3V3  -> 3V3        J3.6 ISNS  -> GPIO39  (INA180A1 x20 on 0.05R: 1.0 V/A)

  Serial 921600, line commands:
    ID         hold the ball at X0 by hand, coil at V0: records the Hall offset HALL_Y0
    STEP <V>   no ball: steps the coil to <V> for 0.5 s and prints Hall + current (bench a_i)
    RAW        prints 50 raw samples: Hall V, coil A (bench a_x with coil off)
    ON / OFF   start / stop levitation
    REF <mm>   gap reference offset, + = ball moves up
  Log while ON (100 Hz, CSV): gap_mm_est, i_est_A, i_meas_A, Vcmd
*/
#include "maglev_gains.h"

#define PIN_HALL   36
#define PIN_ISENSE 39
#define PIN_PWM    25
#define PWM_BITS   11            // 2048 steps at 20 kHz
#define ISENSE_V_PER_A 1.0f      // 0.05 ohm * INA180A1 gain 20
#define I_TRIP     3.0f          // A, shut down above this
#define GAP_TRIP   0.006f        // m, |estimated gap error| that means the ball is lost

hw_timer_t *tmr; volatile bool tick = false;
void IRAM_ATTR onTimer() { tick = true; }

float hallY0 = 0;              // Hall voltage at X0, I0 (from "ID"); not "y0", which is a math.h function
float xh[3] = {0, 0, 0};       // observer state: dx, dv, di (deviations from X0, 0, I0)
float zi = 0, xref = 0;        // integral state, reference offset from X0 (m)
float Vcmd = 0; bool on = false;
uint16_t lostCount = 0;

float hallVolts() {            // 4-sample average, ADC1 with factory calibration
  uint32_t s = 0; for (int i = 0; i < 4; i++) s += analogReadMilliVolts(PIN_HALL);
  return s / 4000.0f;
}
float coilAmps() { return analogReadMilliVolts(PIN_ISENSE) / 1000.0f / ISENSE_V_PER_A; }

void setCoil(float V) {
  V = constrain(V, 0.0f, VS);
  ledcWrite(PIN_PWM, (uint32_t)(V / VS * ((1 << PWM_BITS) - 1)));
}

void stopCoil(const char *why) {
  on = false; setCoil(0); Vcmd = 0;
  if (why) Serial.printf("OFF: %s\n", why);
}

void controlStep() {
  float y = hallVolts() - hallY0;
  float u = Vcmd - V0;
  // predictor-corrector observer: xh+ = Ad xh + Bd u + Lo (y - C(Ad xh + Bd u))
  float xp[3];
  for (int r = 0; r < 3; r++) { xp[r] = BD[r] * u; for (int c = 0; c < 3; c++) xp[r] += AD[r * 3 + c] * xh[c]; }
  float yp = AX * xp[0] + AI * xp[2];
  for (int r = 0; r < 3; r++) xh[r] = xp[r] + LO[r] * (y - yp);
  zi += (xh[0] - xref) * TS;
  zi = constrain(zi, -0.02f, 0.02f);                          // anti-windup
  float e[4] = {xh[0] - xref, xh[1], xh[2], zi};
  float v = V0; for (int k = 0; k < 4; k++) v -= KLQR[k] * e[k];
  Vcmd = constrain(v, 0.0f, VS);
  setCoil(Vcmd);
  // protection: estimated gap off by more than GAP_TRIP for 50 ms -> ball lost
  lostCount = (fabsf(xh[0]) > GAP_TRIP) ? lostCount + 1 : 0;
  if (lostCount > 100) stopCoil("ball lost");
}

void setup() {
  Serial.begin(921600);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_HALL, ADC_11db);
  analogSetPinAttenuation(PIN_ISENSE, ADC_11db);
  ledcAttach(PIN_PWM, 20000, PWM_BITS); setCoil(0);
  tmr = timerBegin(1000000); timerAttachInterrupt(tmr, &onTimer); timerAlarm(tmr, (uint64_t)(TS * 1e6f), true, 0);
  Serial.println("Maglev ready: ID, STEP <V>, RAW, ON, OFF, REF <mm>");
}

void loop() {
  if (Serial.available()) {
    String c = Serial.readStringUntil('\n'); c.trim(); c.toUpperCase();
    if (c == "ID") {
      setCoil(V0); delay(300); float s = 0; for (int i = 0; i < 200; i++) { s += hallVolts(); delay(2); }
      hallY0 = s / 200; Serial.printf("HALL_Y0=%.4f V at V0=%.2f V, I=%.3f A\n", hallY0, V0, coilAmps()); setCoil(0);
    } else if (c.startsWith("STEP ")) {
      float v = c.substring(5).toFloat();
      float h0 = hallVolts(); setCoil(v); delay(500);
      Serial.printf("STEP %.2f V: dHall=%.4f V, I=%.3f A\n", v, hallVolts() - h0, coilAmps()); setCoil(0);
    } else if (c == "RAW") {
      for (int i = 0; i < 50; i++) { Serial.printf("%.4f,%.3f\n", hallVolts(), coilAmps()); delay(20); }
    } else if (c == "ON") { for (float &v : xh) v = 0; zi = 0; lostCount = 0; Vcmd = V0; on = true; }
    else if (c == "OFF") stopCoil(nullptr);
    else if (c.startsWith("REF ")) xref = -c.substring(4).toFloat() * 1e-3f;
  }
  if (!tick) return; tick = false;
  if (on) controlStep();
  static uint16_t n = 0;
  if (on && ++n >= 20) {                                       // 100 Hz log + overcurrent check
    n = 0; float im = coilAmps();
    if (im > I_TRIP) { stopCoil("overcurrent"); return; }
    Serial.printf("%.3f,%.3f,%.3f,%.2f\n", 1e3f * (X0 + xh[0]), xh[2] + I0, im, Vcmd);
  }
}
