// Host-side test suite for PIDEasy-Improved.
//
// Builds and runs on a desktop compiler against a fake millis() clock, so the
// controller can be regression-tested without flashing a board. See README.md
// in this directory for how to run it.

#include <cstdio>
#include <cmath>
#include <limits>
#include "PIDEasy.h"

// Backing store for the fake clock declared in the Arduino.h stub.
uint32_t fake_clock_us = 0;

static int failures = 0;
static int checks = 0;

static void check(const char* name, bool ok, const char* detail = "") {
  checks++;
  printf("%-52s %s %s\n", name, ok ? "PASS" : "FAIL", detail);
  if (!ok) failures++;
}

static bool near(float a, float b, float tol = 1e-4f) { return fabsf(a - b) <= tol; }

static void section(const char* title) { printf("\n-- %s\n", title); }

// ---------------------------------------------------------------------------
// Runtime gain changes
// ---------------------------------------------------------------------------
static void test_tunings() {
  section("setTunings / gain getters");

  PID p(1.0f, 2.0f, 3.0f);
  check("getKp/getKi/getKd return constructor gains",
        near(p.getKp(), 1.0f) && near(p.getKi(), 2.0f) && near(p.getKd(), 3.0f));

  p.setTunings(4.0f, 5.0f, 6.0f);
  check("setTunings updates all three gains",
        near(p.getKp(), 4.0f) && near(p.getKi(), 5.0f) && near(p.getKd(), 6.0f));

  // The I-term must survive a gain change without the output jumping, so
  // mode switches stay bumpless.
  PID q(0.0f, 1.0f, 0.0f);
  q.computeMs(10.0f, 1000);                     // I-term = 10
  const float before = q.getI();
  q.setTunings(0.0f, 2.0f, 0.0f);               // ki doubles
  const float after = q.computeMs(0.0f, 1000);  // zero error: output unchanged
  check("setTunings is bumpless (ki change keeps the output)",
        near(before, 10.0f) && near(after, 10.0f));
  q.computeMs(1.0f, 1000);                      // new ki applies to new error only
  check("new ki applies to future error only", near(q.getI(), 12.0f));

  q.setTunings(0.0f, 0.0f, 0.0f);
  const float off = q.computeMs(5.0f, 1000);
  check("setTunings with ki = 0 clears the I-term", near(q.getI(), 0.0f) && near(off, 0.0f));
}

// ---------------------------------------------------------------------------
// Per-term telemetry
// ---------------------------------------------------------------------------
static void test_telemetry() {
  section("getP / getI / getD / getOutput");

  PID p(2.0f, 1.0f, 0.5f);
  p.setConstrain(-1000.0f, 1000.0f);
  const float out = p.computeMs(4.0f, 1000);    // dt = 1 s, integral = 4, d = 0
  check("getP == kp*error", near(p.getP(), 8.0f));
  check("getI == ki*integral", near(p.getI(), 4.0f));
  check("getD == 0 on first sample", near(p.getD(), 0.0f));
  check("P+I+D == returned output", near(p.getP() + p.getI() + p.getD(), out));
  check("getOutput matches last return", near(p.getOutput(), out));

  const float out2 = p.computeMs(6.0f, 1000);   // d = (6-4)/1 = 2, kd*d = 1.0
  check("getD tracks derivative on later samples", near(p.getD(), 1.0f));
  check("getOutput updates each call", near(p.getOutput(), out2));

  p.reset();
  check("reset clears telemetry",
        near(p.getP(), 0.0f) && near(p.getI(), 0.0f) &&
        near(p.getD(), 0.0f) && near(p.getOutput(), 0.0f));
}

// ---------------------------------------------------------------------------
// Anti-windup: output-unit integral limit
// ---------------------------------------------------------------------------
static void test_integral_limit() {
  section("setIntegralLimit");

  PID p(0.0f, 0.01f, 0.0f);
  p.setWindUP(-10000.0f, 10000.0f);    // deliberately loose
  p.setIntegralLimit(-50.0f, 50.0f);   // I may contribute at most +/-50
  p.setConstrain(-255.0f, 255.0f);
  p.setConditionalIntegration(false);  // isolate the clamp
  for (int i = 0; i < 500; i++) p.computeMs(100.0f, 100);
  check("integral limit caps I-term in output units", near(p.getI(), 50.0f, 1e-3f));

  // The whole point: the limit must not shift when ki is retuned.
  p.setTunings(0.0f, 0.05f, 0.0f);
  for (int i = 0; i < 500; i++) p.computeMs(100.0f, 100);
  check("integral limit survives a ki change", near(p.getI(), 50.0f, 1e-3f));

  p.setIntegralLimit(0.0f, 0.0f);      // disable -> falls back to windup
  for (int i = 0; i < 500; i++) p.computeMs(100.0f, 100);
  check("setIntegralLimit(0,0) disables the limit", p.getI() > 100.0f);

  PID s(0.0f, 0.01f, 0.0f);
  s.setWindUP(-10000.0f, 10000.0f);    // must not be the binding limit here
  s.setIntegralLimit(60.0f, -60.0f);   // swapped on purpose
  s.setConditionalIntegration(false);
  // 60 / ki = 6000 raw, and each step adds 10, so this needs > 600 steps.
  for (int i = 0; i < 1000; i++) s.computeMs(100.0f, 100);
  check("setIntegralLimit swaps reversed arguments", near(s.getI(), 60.0f, 1e-3f));

  // Both limits are enforced; the tighter one wins. A windup of +/-255 raw,
  // with ki = 0.01, caps the I-term at 2.55 regardless of a looser integral
  // limit.
  PID t(0.0f, 0.01f, 0.0f);
  t.setWindUP(-255.0f, 255.0f);
  t.setIntegralLimit(-60.0f, 60.0f);   // 6000 raw, looser than the windup
  t.setConditionalIntegration(false);
  for (int i = 0; i < 500; i++) t.computeMs(100.0f, 100);
  check("windup limit still applies when tighter", near(t.getI(), 2.55f, 1e-3f));

  // Default: no raw windup clamp, so a small ki is not silently capped at
  // ki * 255. The I-term is bounded by the width of the output range instead.
  PID u(0.0f, 0.05f, 0.0f);
  u.setConditionalIntegration(false);
  for (int i = 0; i < 60000; i++) u.computeMs(20.0f, 10);   // 0.01 per step
  check("small ki is not capped by a default windup", u.getI() > 100.0f);
  check("I-term bounded by the output range width", near(u.getI(), 510.0f, 1e-2f));
  u.setConstrain(-100.0f, 100.0f);
  u.computeMs(0.0f, 10);                                    // no new integration
  check("narrowing the output range re-clamps the I-term", near(u.getI(), 200.0f));

  // One-sided output range: the I-term must still be able to go negative
  // to trim a feedforward that overshoots.
  PID f(0.0f, 1.0f, 0.0f);
  f.setConstrain(0.0f, 255.0f);
  f.setFeedforward(1.0f, 0.0f);
  for (int i = 0; i < 100; i++) f.updateMs(100.0f, 110.0f, 10);  // 10 too fast
  check("one-sided range: I-term can go negative", f.getI() < -9.0f);

  PID limits(0.0f, -2.0f, 0.0f);
  limits.setConstrain(-5, 5);               // width 10
  limits.setWindUP(1, 4);                   // output units [-8, -2]
  limits.setIntegral(100);
  check("negative ki reverses raw windup endpoints", limits.computeSeconds(0, 1) == -2);
  limits.setIntegralLimit(20, 30);          // disjoint, applied last in 1.2.0
  limits.computeSeconds(0, 1);
  check("disjoint clamps retain legacy precedence", limits.getI() == 20);
  limits.setIntegralLimit(0, 0);
  limits.setTunings(0, 3, 0);               // [3, 12] clipped by width to [3, 10]
  limits.setIntegral(100);
  limits.computeSeconds(0, 1);
  check("retuning refreshes the effective integral limits", limits.getI() == 10);

  PID preload(0, 0, 0);
  preload.setIntegral(12);
  preload.setDampingFactor(0.5f);
  preload.computeMs(1, 10);
  check("zero ki still damps a preloaded integral", preload.computeMs(-1, 10) == 6);
  preload.setIntegralLimit(7, 10);
  preload.resetIntegral();
  check("zero ki reapplies a one-sided limit after resetIntegral", preload.computeMs(-1, 10) == 7);
}

// ---------------------------------------------------------------------------
// Anti-windup: conditional integration
// ---------------------------------------------------------------------------
static void test_conditional_integration() {
  section("setConditionalIntegration");

  const float e_hi = 100.0f, e_lo = -5.0f;

  PID with(2.0f, 1.0f, 0.0f);
  with.setConstrain(-255.0f, 255.0f);
  PID without(2.0f, 1.0f, 0.0f);
  without.setConstrain(-255.0f, 255.0f);
  without.setConditionalIntegration(false);

  for (int i = 0; i < 100; i++) { with.computeMs(e_hi, 50); without.computeMs(e_hi, 50); }
  check("conditional integration holds the integral down", with.getI() < without.getI());

  // Flip the error and count cycles until the output actually reverses.
  int recover_with = -1, recover_without = -1;
  for (int i = 0; i < 500; i++) {
    const float a = with.computeMs(e_lo, 50);
    const float b = without.computeMs(e_lo, 50);
    if (recover_with < 0 && a < 0.0f) recover_with = i;
    if (recover_without < 0 && b < 0.0f) recover_without = i;
  }
  // -1 means it never recovered inside the window, i.e. the worst case.
  char buf[96];
  snprintf(buf, sizeof buf, "(%d vs %s cycles)", recover_with,
           recover_without < 0 ? "never" : "sooner-check");
  check("saturated output recovers sooner with it on",
        recover_with >= 0 && (recover_without < 0 || recover_with < recover_without), buf);

  // Integration that unwinds saturation must never be blocked.
  PID q(0.0f, 1.0f, 0.0f);
  q.setConstrain(-10.0f, 10.0f);
  for (int i = 0; i < 50; i++) q.computeMs(5.0f, 100);   // saturate high
  const float pinned = q.getI();
  q.computeMs(-5.0f, 100);                               // error flips: must integrate
  check("integration still allowed when it unwinds saturation", q.getI() < pinned);
}

// ---------------------------------------------------------------------------
// dt measurement, cap and resume
// ---------------------------------------------------------------------------
static void test_dt_and_resume() {
  section("compute(error) dt measurement / resume");

  PID p(0.0f, 1.0f, 1.0f);
  p.setConstrain(-10000.0f, 10000.0f);

  setMillis(1000);
  p.compute(5.0f);              // first call initializes the timer
  advanceMillis(50);            // 50 ms, inside the 100 ms default cap
  p.compute(5.0f);
  const float i_before = p.getI();

  advanceMillis(5000);          // 5 s gap -> resume sample
  p.compute(5.0f);
  check("resume sample skips the integral step", near(p.getI(), i_before));
  check("resume sample zeroes the derivative", near(p.getD(), 0.0f));

  advanceMillis(50);            // back to a normal cycle
  p.compute(5.0f);
  check("integration resumes on the next normal sample", p.getI() > i_before);

  // Cap disabled -> a long gap integrates the whole interval again.
  PID q(0.0f, 1.0f, 0.0f);
  q.setConstrain(-10000.0f, 10000.0f);
  q.setMaxDeltaTime(0);
  setMillis(0);    q.compute(1.0f);
  setMillis(5000); q.compute(1.0f);
  check("setMaxDeltaTime(0) disables the cap", q.getI() > 4.0f);

  // micros() rollover (every ~71 minutes) must not produce a huge dt. The
  // stub clock is 32 bits wide, so this wraps even on a 64-bit host.
  PID r(0.0f, 1.0f, 0.0f);
  r.setConstrain(-10000.0f, 10000.0f);
  r.setMaxDeltaTime(0);
  setMicros(0xFFFFFFFFUL - 20000UL);
  r.compute(1.0f);
  advanceMicros(40000);         // wraps past zero
  r.compute(1.0f);
  check("micros() rollover yields a sane dt", near(r.getI(), 0.040f, 1e-4f) &&
        near(r.getDeltaTime(), 0.040f, 1e-6f));

  // Diagnostics: a slow loop (over the cap) shows up in wasResumed().
  PID d(0.0f, 1.0f, 0.0f);
  setMillis(0);  d.compute(1.0f);
  check("first sample reports a resume", d.wasResumed());
  setMillis(20); d.compute(1.0f);
  check("normal sample reports its dt", !d.wasResumed() && near(d.getDeltaTime(), 0.020f, 1e-6f));
  d.setMaxDeltaTime(100);
  setMillis(140); d.compute(1.0f);
  check("over-cap gap reports a resume", d.wasResumed() && near(d.getDeltaTime(), 0.100f, 1e-6f));

  advanceMicros(100000);
  d.compute(1);
  check("gap exactly at the cap integrates", !d.wasResumed());
  advanceMicros(100001);
  d.compute(1);
  check("one microsecond over the cap resumes", d.wasResumed());
  d.setMaxDeltaTime(UINT32_MAX / 1000UL + 1);
  advanceMicros(UINT32_MAX);
  d.compute(1);
  check("a cap wider than the clock never wraps", !d.wasResumed());

  // Default cap is 500 ms: a slow 120 ms maze loop must still integrate.
  PID m(0.0f, 1.0f, 0.0f);
  setMillis(0); m.compute(5.0f);
  for (int i = 1; i <= 50; i++) { setMillis(i * 120UL); m.compute(5.0f); }
  check("120 ms loop integrates under the default cap", near(m.getI(), 30.0f, 1e-2f));

  // compute(error) resolves sub-millisecond loop periods with micros().
  PID j(0.0f, 0.0f, 1.0f);
  j.setConstrain(-1e6f, 1e6f);
  setMicros(0); j.compute(0.0f);
  float lo = 1e9f, hi = -1e9f;
  for (int i = 1; i <= 200; i++) {
    setMicros(i * 1500UL);                 // 1.5 ms loop, true rate 100/s
    j.compute(100.0f * i * 0.0015f);
    if (j.getD() < lo) lo = j.getD();
    if (j.getD() > hi) hi = j.getD();
  }
  char buf[64];
  snprintf(buf, sizeof buf, "(D %.2f .. %.2f)", lo, hi);
  check("1.5 ms loop derivative is not quantized", lo > 99.0f && hi < 101.0f, buf);

  setMillis(0);                 // leave the clock tidy for later tests
}

// ---------------------------------------------------------------------------
// Setpoint / measurement API
// ---------------------------------------------------------------------------
static void test_update() {
  section("update(setpoint, measurement)");

  // A heading target step must not kick the D-term.
  PID p(2.0f, 0.0f, 0.5f);
  p.setConstrain(-1e6f, 1e6f);
  p.updateMs(0.0f, 0.0f, 10);
  p.updateMs(90.0f, 0.0f, 10);
  check("setpoint step gives no derivative kick", near(p.getD(), 0.0f));
  check("error is setpoint - measurement", near(p.getP(), 180.0f));

  PID e(2.0f, 0.0f, 0.5f);
  e.setConstrain(-1e6f, 1e6f);
  e.computeMs(0.0f, 10);
  e.computeMs(90.0f, 10);
  check("compute(error) still kicks (for comparison)", near(e.getD(), 4500.0f, 1e-1f));

  // With a fixed setpoint, the measurement derivative matches the error one.
  PID a(0.0f, 0.0f, 1.0f), b(0.0f, 0.0f, 1.0f);
  a.setConstrain(-1e6f, 1e6f);
  b.setConstrain(-1e6f, 1e6f);
  a.updateMs(10.0f, 0.0f, 10);  b.computeMs(10.0f, 10);
  a.updateMs(10.0f, 2.0f, 10);  b.computeMs(8.0f, 10);
  check("fixed setpoint: same D as compute(error)", near(a.getD(), b.getD()) && near(a.getD(), -200.0f));

  // Internal timer is shared with compute(error).
  PID t(0.0f, 1.0f, 0.0f);
  setMillis(0);  t.update(1.0f, 0.0f);
  setMillis(50); t.update(1.0f, 0.0f);
  check("update() uses the internal timer", near(t.getI(), 0.050f, 1e-4f));

  PID z(1.0f, 0.0f, 0.0f);
  z.updateMs(5.0f, 0.0f, 10);
  check("updateMs with dt = 0 holds", near(z.updateMs(50.0f, 0.0f, 0), 5.0f));
  check("NaN measurement holds", near(z.updateMs(5.0f, nanf(""), 10), 5.0f));

  const float largest = std::numeric_limits<float>::max();
  advanceMillis(20);
  check("overflowing setpoint error holds output", near(t.update(largest, -largest), 0.050f));
  advanceMillis(20);
  t.update(1, 0);
  check("rejected setpoint error preserves elapsed time", near(t.getDeltaTime(), 0.040f));

  PID mixed(0, 0, 1);
  mixed.computeSeconds(10, 1);
  check("compute to update clears derivative history", mixed.updateSeconds(0, 2, 1) == 0);
  check("derivative resumes on the same source", mixed.updateSeconds(0, 5, 1) == -3);
  check("update to compute clears derivative history", mixed.computeSeconds(10, 1) == 0);

  PID u(0.0f, 1.0f, 0.0f);
  u.updateUs(1.0f, 0.0f, 250);
  check("updateUs integrates microseconds", near(u.getI(), 0.00025f, 1e-7f));
  PID c(0.0f, 1.0f, 0.0f);
  c.computeUs(1.0f, 250);
  check("computeUs integrates microseconds", near(c.getI(), 0.00025f, 1e-7f) &&
        near(c.computeUs(9.0f, 0), c.getOutput()));

  setMillis(0);
}

// ---------------------------------------------------------------------------
// Competition helpers
// ---------------------------------------------------------------------------
static void test_continuous_input() {
  section("setContinuousInput");

  // Heading 350 -> target 10 is +20 degrees, not -340.
  PID p(1.0f, 0.0f, 0.0f);
  p.setContinuousInput(0.0f, 360.0f);
  check("350 -> 10 degrees turns +20", near(p.updateMs(10.0f, 350.0f, 10), 20.0f));
  check("10 -> 350 degrees turns -20", near(p.updateMs(350.0f, 10.0f, 10), -20.0f));

  PID e(1.0f, 0.0f, 0.0f);
  e.setContinuousInput(-180.0f, 180.0f);
  check("compute(error) wraps the error too", near(e.computeMs(-340.0f, 10), 20.0f));
  check("many turns still wrap", near(e.computeMs(3600.0f + 30.0f, 10), 30.0f, 1e-2f));
  check("large headings retain the modulo remainder", e.computeMs(4294967296.0f, 10) == -104);
  check("both half-turn ties choose the negative direction",
        e.computeMs(180, 10) == -180 && e.computeMs(-180, 10) == -180);
  const float below_half = std::nextafter(180.0f, 0.0f);
  check("just below a half turn keeps its direction", e.computeMs(below_half, 10) == below_half);
  const float tiny = std::numeric_limits<float>::denorm_min();
  e.setContinuousInput(0, 3 * tiny);
  check("subnormal circular range wraps a finite input", e.computeMs(2 * tiny, 10) == -tiny);

  // The derivative across the wrap point is the short way round.
  PID d(0.0f, 0.0f, 1.0f);
  d.setConstrain(-1e6f, 1e6f);
  d.setContinuousInput(-180.0f, 180.0f);
  d.updateMs(0.0f, 179.0f, 10);
  d.updateMs(0.0f, -179.0f, 10);         // measurement moved +2 degrees
  check("derivative across 180/-180 is the short way", near(d.getD(), -200.0f, 1e-2f));
  const float large = std::ldexp(1.0f, 127);
  d.computeSeconds(-large, 1);
  check("circular derivative survives an overflowing difference", d.computeSeconds(large, 1) == -104);

  PID off(1.0f, 0.0f, 0.0f);
  off.setConstrain(-1000.0f, 1000.0f);
  off.setContinuousInput(0.0f, 360.0f);
  off.disableContinuousInput();
  check("disableContinuousInput restores raw error", near(off.updateMs(10.0f, 350.0f, 10), -340.0f));
}

// Simple first-order yaw plant. Exercise the whole turn through north,
// using both fresh rate feedback and position-only samples. The gains
// and noise are test fixtures, not tuning recommendations.
static void test_simulated_turns() {
  section("Closed-loop maze turns");
  for (int direction = -1; direction <= 1; direction += 2) {
    for (int measured = 0; measured <= 1; ++measured) {
      PID turn(4.0f, 0, 0.2f);
      turn.setContinuousInput(0, 360);
      turn.setDerivativeTimeConstant(0.02f);
      turn.setConstrain(-150, 150);
      turn.setTolerance(1, 5, 100);
      double heading = -45.0 * direction, velocity = 0;
      const float target = direction > 0 ? 45 : 315;
      bool finished = false;
      for (int n = 0; n < 400; ++n) {
        const unsigned long dt = (n % 2) ? 12000 : 8000;
        const float noise = (n % 3 - 1) * 0.03f;
        const float angle = (float)std::fmod(heading + 360 + noise, 360.0);
        const float command = measured
            ? turn.updateWithRateUs(target, angle, (float)velocity + 5 * noise, dt)
            : turn.updateUs(target, angle, dt);
        if (!std::isfinite(command) || std::fabs(command) > 150) break;
        if (turn.atSetpoint()) {
          finished = std::fabs(heading - 45 * direction) <= 1 && std::fabs(velocity) <= 5;
          break;
        }
        const double seconds = (n % 2) ? 0.008 : 0.012; // until next sample
        const double next = command + (velocity - command) * std::exp(-seconds / 0.06);
        heading += command * seconds + 0.06 * (velocity - next);
        velocity = next;
      }
      check(measured ? "90 degree turn using gyro rate" : "90 degree turn using heading",
            finished, direction > 0 ? "CW" : "CCW");
    }
  }
}

static void test_fixed_and_filters() {
  section("Fixed period, exponential D and trapezoidal integration");
  PID p(0, 0, 1);
  check("unconfigured fixed loop holds", p.computeFixed(1) == 0 && !p.sampleAccepted());
  p.setSamplePeriodUs(10000);
  p.setExponentialDerivative(0.075f);
  p.computeFixed(0);
  for (int i = 1; i <= 20; ++i) p.computeFixed(i);
  const double analytic = 100 * (1 - std::exp(-0.2 / 0.075));
  check("fixed exact filter matches analytic ramp", near(p.getD(), analytic, 0.00005f));
  p.reset();
  p.updateUs(0, 0, 1);
  p.updateUs(0, -5, 50000);
  p.updateUs(0, -20, 150000);
  check("jittered filter matches same analytic ramp", near(p.getD(), analytic, 0.00005f));
  p.setSamplePeriodUs(50000);
  p.reset();
  p.updateWithRateFixed(0, 0, 0);
  p.updateWithRateFixed(0, 10, -100);
  check("period change refreshes measured-rate coefficient",
        near(p.getD(), 100 * (1 - std::exp(-0.05 / 0.075))));
  p.setDerivativeTimeConstant(0.05f);
  p.reset();
  p.updateFixed(0, 0);
  p.updateFixed(0, 1);
  check("switch to cached backward Euler", near(p.getD(), -10));
  p.setSmoothingDerivative(0.25f);
  p.updateFixed(0, 2);
  check("switch to cached fixed smoothing", near(p.getD(), -17.5f));
  p.setExponentialDerivative(0);
  p.computeWithErrorRateFixed(181, -20);
  check("direct error rate retains its sign", p.getD() == -20);
  p.setTunings(1, 0, 1);
  p.reset();
  check("directed half turn preserves +181 branch",
        p.computeWithErrorRate(181, -20) == 161 && p.wasResumed());
  check("directed turn can also take timestamps",
        p.computeWithErrorRateUs(-181, 20, 50000) == -161);
  p.setSamplePeriodUs(0);
  check("disabled fixed calls hold previous command",
        p.updateFixed(0, 1) == -161 && !p.sampleAccepted());
  p.reset();
  p.setExponentialDerivative(10);
  p.computeUs(0, 1);
  p.computeUs(1, 1);
  check("small dt/tau retains derivative input", near(p.getD(), 0.1f, 1e-6f));

  PID i(0, 1, 0);
  i.setSamplePeriodUs(10000);
  i.setIntegrator(PID::Integrator::Trapezoidal);
  i.computeFixed(0);
  for (int n = 1; n <= 100; ++n) i.computeFixed(n);
  check("linear ramp integrates to exact triangle area", near(i.getI(), 50));
  i.setTunings(0, 2, 0);
  check("retuning refreshes fixed integral gain", near(i.computeFixed(0), 51));
  i.resetIntegral();
  i.computeFixed(20);
  check("first interval after reset uses current error", near(i.getI(), 0.4f));
  i.computeFixed(NAN);
  i.computeFixed(10);
  check("invalid samples interrupt trapezoid history", near(i.getI(), 0.6f));
  i.updateFixed(0, 0);
  check("no trapezoid across a source switch", near(i.getI(), 0.6f));
  i.setIntegrator(PID::Integrator::Rectangular);
  i.computeFixed(10);
  check("rectangular integration remains selectable", near(i.getI(), 0.8f));
  i.setTolerance(12, -1, 100);
  for (int n = 0; n < 10; ++n) i.computeFixed(1);
  check("fixed settle timer waits for ten intervals", !i.atSetpoint());
  i.computeFixed(1);
  check("fixed settle timer completes exactly", i.atSetpoint());
}

static void test_tracking() {
  section("Actuator tracking");
  PID p(0, 1, 0);
  p.setSamplePeriodUs(100000);
  p.setOutputRampRate(10);
  p.setTrackingTimeConstant(0.1f);
  check("ramp holds first command", near(p.computeFixed(100), 1) &&
        near(p.getRawOutput(), 10) && near(p.getI(), 10));
  check("mixer replaces internal correction once", p.trackAppliedOutput(0.5f) &&
        !p.trackAppliedOutput(0.25f));
  p.setOutputRampRate(0);
  check("tracking uses final residual exactly once",
        near(p.computeFixed(0), 0.5f + 9.5f * std::exp(-1.0)));
  p.computeUs(0, 0);
  check("held calls cannot consume stale feedback", !p.sampleAccepted() &&
        !p.trackAppliedOutput(0));
  p.reset();
  p.setConstrain(-5, 5);
  p.computeMs(100, 100);
  check("raw request remains available after saturation", near(p.getRawOutput(), 10) &&
        near(p.getOutput(), 5));
  p.computeMs(0, 100);
  check("back-calculation includes internal limits", near(p.getI(), 5 + 5 * std::exp(-1.0)));
  p.setTrackingTimeConstant(0);
  p.reset();
  p.computeFixed(100);
  check("tracking off restores conditional mode", near(p.getI(), 5) &&
        !p.trackAppliedOutput(1));
  p.setTrackingTimeConstant(0.01f);
  p.setOutputRampRate(10);
  p.setConstrain(-255, 255);
  p.reset();
  for (int n = 0; n < 10; ++n) p.computeFixed(100);
  check("ramp tracking prevents stored acceleration", near(p.computeFixed(0), 10, 0.001f));
  p.resetIntegral();
  check("reset discards pending tracking", !p.trackAppliedOutput(0));
  p.setTunings(1, 0, 0);
  p.computeFixed(1);
  check("disabled integral cannot learn a tracking bias", !p.trackAppliedOutput(-3));
}

static void test_corridor() {
  section("Delayed wall measurements, open junction and reacquisition");
  // Linearized differential drive. x is lateral displacement in mm,
  // yaw is in radians. The offset plus lookahead supplies the wall slope.
  for (int side = -1; side <= 1; side += 2) {
    PID wall(1.5f, 0.06f, 1.2f), bno(1.2f, 0, 0.9f);
    wall.setConstrain(-110, 110);
    wall.setIntegralLimit(-15, 15);
    wall.setExponentialDerivative(0.075f);
    wall.setIntegrator(PID::Integrator::Trapezoidal);
    wall.setMaxDeltaTime(200);
    bno.setDerivativeTimeConstant(0.075f);
    double x = side * 25.0, yaw = 0, delayed = x, peak = 0;
    float trim = 0;
    bool bounded = true, reacquired = false;
    setMillis(0);
    for (int n = 0; n < 240; ++n) {
      advanceMillis(50);
      const bool visible = n < 50 || n >= 80;
      const float gyro = bno.compute(float(-yaw * 57.29578)) * 13 / 110;
      if (n == 50) { wall.reset(); trim = 0; }
      if (n == 65) yaw += side * 0.06; // disturbance in the opening
      if (visible && n % 5 != 1 && n % 5 != 2) {
        trim = wall.compute(float(-delayed + 0.2 * (n % 3 - 1))) * 9 / 110;
        if (n == 80) reacquired = wall.wasResumed() && wall.getD() == 0;
      }
      delayed = x + 125 * yaw; // one frame of sensor latency
      const double steering = visible ? 0.85 * trim + 0.15 * gyro : gyro;
      yaw += 0.05 * steering * 0.18;
      x += 0.05 * 180 * yaw;
      peak = std::fmax(peak, std::fabs(x));
      bounded = bounded && std::isfinite(x) && std::fabs(wall.getI()) <= 15;
    }
    check("wall returns without D kick", reacquired);
    check("corridor recovery stays bounded and recentres",
          bounded && peak < 40 && std::fabs(x) < 3 && std::fabs(yaw) < 0.02);
  }
  setMillis(0);
}

static void test_maze_control() {
  section("Maze heading, rate feedback and wall following");

  PID turn(2, 0, 0.5f);
  turn.setContinuousInput(0, 360);
  turn.setTolerance(2, 10, 100);
  turn.setDerivativeTimeConstant(0.02f);
  turn.updateWithRateUs(1, 359, 400, 10000);
  check("heading wraps but rate does not", turn.getP() == 4 && turn.getD() == -200);
  turn.updateWithRateUs(1, 0, 100, 10000);
  check("rate is filtered once, with no position spike", near(turn.getD(), -150));
  turn.updateWithRateUs(90, 0, 300, 10000);
  check("target step does not kick measured D", near(turn.getD(), -150));
  turn.updateUs(90, 0, 10000);
  check("switch back to position primes D", turn.getD() == 0);
  turn.updateWithRateUs(0, 0, -40, 10000);
  check("switch to rate uses fresh sensor immediately", turn.getD() == 20);
  const float held = turn.getOutput();
  check("zero time holds measured rate", turn.updateWithRateUs(0, 0, 20, 0) == held);

  PID bno;
  bno.setTolerance(1, 5, 100);
  setMicros(UINT32_MAX - 50000);
  bno.updateWithRate(0, 0, 20);
  advanceMillis(150);
  bno.updateWithRate(0, 0, 0);
  check("no credit for preceding fast turn, even with kd=0", !bno.atSetpoint());
  for (int i = 0; i < 49; ++i) {
    advanceMicros(2000);
    bno.updateWithRate(0, 0, 0);
  }
  check("98 ms is too short", !bno.atSetpoint());
  advanceMicros(2000);
  bno.updateWithRate(0, 0, 0);
  check("100 ms exactly at 500 Hz", bno.atSetpoint());
  bno.updateWithRate(0, 0, NAN);
  check("missing rate breaks settling", !bno.atSetpoint());
  advanceMillis(120);
  bno.updateWithRate(0, 0, 0);
  check("first good sample restarts settling", !bno.atSetpoint());
  advanceMillis(100);
  bno.updateWithRate(0, 0, 0);
  check("settles again after fresh data", bno.atSetpoint());
  advanceMillis(501);
  bno.updateWithRate(0, 0, 0);
  check("gap invalidates a completed turn", !bno.atSetpoint());

  PID heading;
  heading.setTolerance(1, 5, 0);
  heading.updateUs(90, 90, 10000);
  check("first inferred rate is unknown", !heading.atSetpoint());
  heading.updateUs(90, 90, 10000);
  check("second stationary reading confirms rate", heading.atSetpoint());
  heading.updateUs(90, NAN, 10000);
  check("missing heading breaks settling", !heading.atSetpoint());

  PID wall(0, 10, 0);
  wall.setConstrain(-100, 100);
  for (int ms = 1; ms <= 100; ms *= 10) {
    wall.reset();
    for (int t = 0; t < 1000; t += ms) wall.computeMs(60, ms);
    check("positive saturation uses all headroom", wall.getI() == 100);
    for (int t = 0; t < 1000; t += ms) wall.computeMs(-60, ms);
    check("negative saturation uses all headroom", wall.getI() == -100);
  }
  wall.setTunings(2, 10, 0);
  wall.reset();
  wall.computeMs(60, 100);
  check("P saturation creates no opposing integral", wall.getI() == 0);
  wall.computeMs(40, 100);
  check("partial step accounts for P", wall.getI() == 20);
  wall.setTunings(2, -1, 0);
  wall.computeMs(60, 100);
  check("negative ki unwinds even while saturated", near(wall.getI(), 14));
  wall.setConditionalIntegration(false);
  wall.computeMs(-60, 100);
  check("disabled anti-windup retains full step", near(wall.getI(), 20));

  PID slow;
  slow.setTolerance(1, -1, 5000000);
  slow.computeSeconds(0, 1);
  slow.computeSeconds(0, 4999);
  check("long settle interval exceeds a 32-bit microsecond clock", !slow.atSetpoint());
  slow.computeSeconds(0, 1);
  check("long settle interval completes", slow.atSetpoint());

  PID mixed(0, 1, 0);
  mixed.compute(100);
  advanceMillis(10);
  mixed.computeMs(100, 10);
  advanceMillis(10);
  mixed.compute(100);
  check("return to internal timing primes clock", mixed.wasResumed() && near(mixed.getI(), 1));
  advanceMillis(10);
  check("no duplicated time after re-priming", near(mixed.compute(100), 2));
  setMillis(0);
}

static void test_precision() {
  section("Numerical precision and recovery");
  PID p(0, 0.01f, 0);
  p.setIntegral(200);
  for (int n = 0; n < 100000; ++n) p.computeUs(0.1f, 1000);
  check("sub-ULP wall trim survives accumulation", near(p.getI(), 200.1f, 0.000016f));
  p.resetIntegral();
  check("reset clears rounding residue", p.computeUs(0, 1000) == 0);
  p.setIntegral(200);
  p.computeUs(0.1f, 1000);
  p.setIntegral(0);
  check("preload clears rounding residue", p.computeUs(0, 1000) == 0);

  PID d(0, 0, 1);
  d.setDerivativeTimeConstant(0.02f);
  d.computeUs(0, 1);
  d.computeUs(1, 1);
  check("short dt agrees with double backward Euler", near(d.getD(), (float)(1.0 / 0.020001), 1e-5f));
  d.setDerivativeTimeConstant(NAN);
  d.computeUs(1, 10000);
  check("invalid tau preserves filter", near(d.getD(), (float)(1.0 / 0.020001 * 2 / 3)));
  PID guarded(1, 1, 1);
  guarded.setTunings(10, NAN, 0);
  check("invalid tuning leaves all gains unchanged", guarded.getKp() == 1 &&
        guarded.getKi() == 1 && guarded.getKd() == 1);
  guarded.computeUs(1, 1000);
  const float before = guarded.getOutput();
  guarded.computeUs(std::numeric_limits<float>::max(), 1);
  check("overflow holds output and state", guarded.getOutput() == before &&
        near(guarded.computeUs(1, 1000), 1.002f));
}

static void test_tolerance() {
  section("setTolerance / atSetpoint");

  PID p(1.0f, 0.0f, 0.0f);
  check("atSetpoint false before setTolerance", !p.atSetpoint());
  p.setTolerance(2.0f, -1.0f, 100);
  p.updateMs(90.0f, 80.0f, 10);
  check("outside the error band", !p.atSetpoint());
  for (int i = 0; i < 10; i++) p.updateMs(90.0f, 89.0f, 10);  // 90 ms since entry
  check("inside but not settled long enough", !p.atSetpoint());
  p.updateMs(90.0f, 89.0f, 10);                               // 100 ms
  check("settled after settleMs", p.atSetpoint());
  p.updateMs(90.0f, 85.0f, 10);
  check("leaving the band resets the settle time", !p.atSetpoint());
  p.updateMs(90.0f, 89.0f, 10);
  check("settle time restarts from zero", !p.atSetpoint());

  // Rate tolerance: still sweeping through the target is not "done".
  PID r(1.0f, 0.0f, 0.0f);
  r.setTolerance(2.0f, 10.0f, 0);
  r.updateMs(90.0f, 88.5f, 10);
  r.updateMs(90.0f, 89.5f, 10);          // moving at 100 deg/s
  check("fast sweep through the target is not atSetpoint", !r.atSetpoint());
  r.updateMs(90.0f, 89.55f, 10);         // 5 deg/s
  check("slow inside the band is atSetpoint", r.atSetpoint());

  r.reset();
  check("reset clears atSetpoint", !r.atSetpoint());
}

static void test_feedforward_and_shaping() {
  section("setFeedforward / setMinOutput / setOutputRampRate");

  PID f(0.0f, 0.0f, 0.0f);
  f.setFeedforward(0.5f, 20.0f);
  check("feedforward kF*sp + kS*sign(sp)", near(f.updateMs(100.0f, 100.0f, 10), 70.0f) &&
        near(f.getF(), 70.0f));
  check("kS follows the setpoint sign", near(f.updateMs(-100.0f, -100.0f, 10), -70.0f));
  check("zero setpoint gives zero feedforward", near(f.updateMs(0.0f, 0.0f, 10), 0.0f));
  check("feedforward does not apply to compute()", near(f.computeMs(0.0f, 10), 0.0f));
  f.setFeedforward(0, 0);
  check("disabling feedforward takes effect on the next update", f.updateMs(100, 100, 10) == 0);

  // Minimum output lifts small outputs, but not inside the tolerance band.
  PID m(1.0f, 0.0f, 0.0f);
  m.setMinOutput(40.0f);
  check("small output lifted to minOutput", near(m.computeMs(5.0f, 10), 40.0f));
  check("negative small output lifted too", near(m.computeMs(-5.0f, 10), -40.0f));
  check("large output unchanged", near(m.computeMs(100.0f, 10), 100.0f));
  check("zero output stays zero", near(m.computeMs(0.0f, 10), 0.0f));
  m.setTolerance(2.0f);
  check("no lift inside the tolerance band", near(m.computeMs(1.5f, 10), 1.5f));
  check("lift outside the tolerance band", near(m.computeMs(3.0f, 10), 40.0f));

  // Ramp: 1000 units/s at 10 ms -> 10 per sample.
  PID r(1.0f, 0.0f, 0.0f);
  r.setOutputRampRate(1000.0f);
  check("ramp limits the first step", near(r.computeMs(255.0f, 10), 10.0f));
  check("ramp limits each step", near(r.computeMs(255.0f, 10), 20.0f));
  for (int i = 0; i < 30; i++) r.computeMs(255.0f, 10);
  check("ramp reaches the target", near(r.getOutput(), 255.0f));
  check("ramp limits going down too", near(r.computeMs(-255.0f, 10), 245.0f));
  r.reset();
  setMillis(0);
  check("first internally timed sample after reset soft-starts at 0",
        near(r.compute(255.0f), 0.0f));
  setMillis(10);
  check("then ramps with measured dt", near(r.compute(255.0f), 10.0f, 1e-3f));
  setMillis(0);
}

static void test_seconds_and_integral_helpers() {
  section("computeSeconds / resetIntegral / setIntegral");

  PID s(0.0f, 1.0f, 0.0f);
  check("computeSeconds takes float seconds", near(s.computeSeconds(10.0f, 0.02f), 0.2f));
  check("computeSeconds dt <= 0 holds", near(s.computeSeconds(10.0f, 0.0f), 0.2f) &&
        near(s.computeSeconds(10.0f, -1.0f), 0.2f) &&
        near(s.computeSeconds(10.0f, nanf("")), 0.2f));
  PID u(0.0f, 1.0f, 0.0f);
  check("updateSeconds takes float seconds", near(u.updateSeconds(10.0f, 0.0f, 0.02f), 0.2f));

  PID p(0.0f, 1.0f, 1.0f);
  p.setConstrain(-1000.0f, 1000.0f);
  p.computeMs(10.0f, 1000);
  p.resetIntegral();
  p.computeMs(10.0f, 1000);              // derivative history kept: d = 0
  check("resetIntegral clears only the I-term", near(p.getI(), 10.0f) && near(p.getD(), 0.0f));

  PID h(0.0f, 1.0f, 0.0f);
  h.setIntegral(80.0f);
  check("setIntegral preloads the I-term", near(h.computeMs(0.0f, 10), 80.0f));
  h.setIntegralLimit(-50.0f, 50.0f);
  h.setIntegral(80.0f);
  check("setIntegral respects the integral limit", near(h.computeMs(0.0f, 10), 50.0f));
}

// ---------------------------------------------------------------------------
// Robustness: non-finite input, sub-millisecond loops
// ---------------------------------------------------------------------------
static void test_robustness() {
  section("non-finite error / sub-millisecond loop");

  // A line position computed as 0/0 (all sensors white) must not latch NaN
  // into the integral and kill the controller for the rest of the run.
  const float nan_error = nanf("");
  const float inf_error = INFINITY;
  PID p(1.0f, 1.0f, 1.0f);
  p.setConstrain(-1000.0f, 1000.0f);
  p.computeMs(5.0f, 10);
  const float held = p.computeMs(5.0f, 10);
  check("NaN error holds the last output", near(p.computeMs(nan_error, 10), held));
  check("infinite error holds the last output", near(p.computeMs(inf_error, 10), held));
  const float after = p.computeMs(5.0f, 10);
  check("controller keeps working after NaN / inf", after == after && near(after, held + 0.05f, 1e-3f));

  // NaN through the millis() path must not consume elapsed time.
  PID q(0.0f, 1.0f, 0.0f);
  q.setConstrain(-1000.0f, 1000.0f);
  setMillis(0);  q.compute(1.0f);
  setMillis(20); q.compute(nan_error);
  setMillis(40); q.compute(1.0f);
  check("NaN sample does not swallow elapsed time", near(q.getI(), 0.040f, 1e-4f));

  // Four calls per millisecond: the I-term must integrate real time, not
  // one forced millisecond per call.
  PID r(0.0f, 1.0f, 0.0f);
  r.setConstrain(-1000.0f, 1000.0f);
  setMillis(0);
  r.compute(1.0f);
  for (unsigned long ms = 1; ms <= 1000; ms++) {
    setMillis(ms);
    for (int k = 0; k < 4; k++) r.compute(1.0f);
  }
  char buf[64];
  snprintf(buf, sizeof buf, "(I = %.3f)", r.getI());
  check("4 kHz loop integrates real time, not per call", near(r.getI(), 1.0f, 1e-3f), buf);

  // The first compute(error) call has no elapsed time to integrate.
  PID s(0.0f, 1.0f, 0.0f);
  setMillis(0);
  s.compute(10.0f);
  check("first compute(error) does not integrate", near(s.getI(), 0.0f));

  setMillis(0);
}

// ---------------------------------------------------------------------------
// Derivative filtering: fixed coefficient vs time constant
// ---------------------------------------------------------------------------

// Drive a constant error ramp (true derivative == rate) for a fixed amount of
// WALL-CLOCK time, split into `steps` samples of dt_ms each, and return the
// filtered derivative that came out. kd = 1, so getD() is that derivative.
static float filtered_after(unsigned long dt_ms, int steps, bool tau_mode, float param) {
  PID p(0.0f, 0.0f, 1.0f);
  p.setConstrain(-1e6f, 1e6f);
  if (tau_mode) p.setDerivativeTimeConstant(param);
  else          p.setSmoothingDerivative(param);

  const float dt = dt_ms / 1000.0f;
  const float rate = 100.0f;              // true derivative of the ramp
  float error = 0.0f;
  p.computeMs(error, dt_ms);              // prime: first sample forces d = 0
  for (int i = 0; i < steps; i++) {
    error += rate * dt;
    p.computeMs(error, dt_ms);
  }
  return p.getD();
}

static void test_derivative_filter() {
  section("setDerivativeTimeConstant");

  // Same 200 ms of wall clock, two different loop rates.
  const float fixed_fast = filtered_after(10, 20, false, 0.9f);
  const float fixed_slow = filtered_after(50, 4,  false, 0.9f);
  const float tau_fast   = filtered_after(10, 20, true,  0.1f);
  const float tau_slow   = filtered_after(50, 4,  true,  0.1f);

  char buf[128];
  snprintf(buf, sizeof buf, "(%.1f vs %.1f)", fixed_fast, fixed_slow);
  check("fixed coefficient IS loop-rate dependent (the bug)",
        fabsf(fixed_fast - fixed_slow) > 0.3f * fixed_fast, buf);

  snprintf(buf, sizeof buf, "(%.1f vs %.1f)", tau_fast, tau_slow);
  check("time constant reduces loop-rate dependence",
        fabsf(tau_fast - tau_slow) < 0.10f * tau_fast, buf);

  // Both should approach the analytic 1 - exp(-t/tau) = 86.5% of the ramp rate.
  const float expected = 100.0f * (1.0f - expf(-0.200f / 0.100f));
  snprintf(buf, sizeof buf, "(expected ~%.1f)", expected);
  check("tau filter tracks the analytic step response",
        fabsf(tau_fast - expected) < 0.10f * expected, buf);

  // tau = 0 disables filtering: output is the raw derivative.
  PID p(0.0f, 0.0f, 1.0f);
  p.setConstrain(-1e6f, 1e6f);
  p.setDerivativeTimeConstant(0.0f);
  p.computeMs(0.0f, 100);
  p.computeMs(10.0f, 100);                // raw derivative = 10 / 0.1 = 100
  check("setDerivativeTimeConstant(0) disables filtering", near(p.getD(), 100.0f, 1e-2f));

  // The two modes are mutually exclusive, last call wins, in both directions.
  PID q(0.0f, 0.0f, 1.0f);
  q.setConstrain(-1e6f, 1e6f);
  q.setDerivativeTimeConstant(0.5f);
  q.setSmoothingDerivative(0.0f);         // back to fixed, no smoothing
  q.computeMs(0.0f, 100);
  q.computeMs(10.0f, 100);
  check("setSmoothingDerivative overrides tau mode", near(q.getD(), 100.0f, 1e-2f));

  PID r(0.0f, 0.0f, 1.0f);
  r.setConstrain(-1e6f, 1e6f);
  r.setSmoothingDerivative(0.9f);
  r.setDerivativeTimeConstant(0.0f);      // tau 0 clears the fixed value too
  r.computeMs(0.0f, 100);
  r.computeMs(10.0f, 100);
  check("setDerivativeTimeConstant(0) overrides fixed smoothing",
        near(r.getD(), 100.0f, 1e-2f));
}

// ---------------------------------------------------------------------------
// Backwards compatibility with 1.0.x behavior
// ---------------------------------------------------------------------------
static void test_backwards_compatibility() {
  section("backwards compatibility");

  PID p(1.0f, 0.0f, 0.0f);
  // Deprecated, but it must keep working for existing sketches.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  check("compute(error, dt) seconds overload unchanged", near(p.compute(10.0f, 2UL), 10.0f));
  PID p2(0.0f, 1.0f, 0.0f);
  p2.compute(10.0f, 0UL);                // 0 still counts as 1 second
#pragma GCC diagnostic pop
  check("compute(error, 0) still treats dt as 1 s", near(p2.getI(), 10.0f));

  PID q(0.0f, 1.0f, 0.0f);
  check("computeMs still integrates in ms", near(q.computeMs(10.0f, 500), 5.0f));
  check("computeMs zero still advances by 1 ms", near(q.computeMs(10, 0), 5.01f));

  PID r(1.0f, 0.0f, 0.0f);
  r.setConstrain(-5.0f, 5.0f);
  check("output constrain still applied", near(r.computeMs(100.0f, 100), 5.0f));

  PID s(0.0f, 1.0f, 0.0f);
  s.setDampingFactor(0.5f);
  s.computeMs(10.0f, 1000);              // integral = 10
  s.computeMs(-2.0f, 1000);              // sign flip: (10 - 2) * 0.5 = 4
  check("sign-change damping unchanged", near(s.getI(), 4.0f));

  PID t(0.0f, 0.0f, 1.0f);
  t.setConstrain(-1e6f, 1e6f);
  t.setSmoothingDerivate(0.5f);          // misspelled legacy alias
  t.computeMs(0.0f, 100);
  t.computeMs(10.0f, 100);
  check("setSmoothingDerivate alias still works", near(t.getD(), 50.0f, 1e-2f));

  PID u(1.0f, 0.0f, 0.0f);
  u.setConstrain(10.0f, -10.0f);         // swapped on purpose
  check("setConstrain swaps reversed arguments", near(u.computeMs(100.0f, 100), 10.0f));
}

// ---------------------------------------------------------------------------
// API shape
// ---------------------------------------------------------------------------
static float read_terms(const PIDEasy& pid) {
  // Must compile: the getters are const.
  return pid.getP() + pid.getI() + pid.getD() + pid.getF() + pid.getOutput() +
         pid.getKp() + pid.getKi() + pid.getKd() + pid.getDeltaTime() +
         (pid.wasResumed() ? 1.0f : 0.0f) + (pid.atSetpoint() ? 1.0f : 0.0f);
}

static void test_api() {
  section("API shape");

  PIDEasy p(1.0f, 0.0f, 0.0f);
  p.computeMs(3.0f, 10);
  // P 3 + output 3 + Kp 1 + dt 0.01; everything else is 0.
  check("getters work through a const reference", near(read_terms(p), 7.01f));
  PID& alias = p;                        // PID is an alias for PIDEasy
  check("PID alias names the same class", near(alias.getOutput(), 3.0f));
}

int main() {
  printf("PIDEasy-Improved host test suite\n");

  test_tunings();
  test_telemetry();
  test_integral_limit();
  test_conditional_integration();
  test_dt_and_resume();
  test_robustness();
  test_update();
  test_continuous_input();
  test_tolerance();
  test_maze_control();
  test_fixed_and_filters();
  test_tracking();
  test_corridor();
  test_simulated_turns();
  test_precision();
  test_feedforward_and_shaping();
  test_seconds_and_integral_helpers();
  test_derivative_filter();
  test_backwards_compatibility();
  test_api();

  printf("\n%s — %d checks, %d failure%s\n",
         failures ? "FAILURES" : "ALL PASS", checks, failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
