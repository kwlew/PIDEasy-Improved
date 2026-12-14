#include "PIDEasy.h"
#include <math.h>
#include <string.h>

// Internal helper: false for NaN and +/-infinity, i.e. an IEEE 754 float
// whose exponent bits are all ones. An integer test is much cheaper than
// float arithmetic on boards without an FPU, and avoids relying on
// isfinite(), which is a macro on some cores and a std:: function on others.
static bool isFiniteFloat(float x) {
  uint32_t bits;
  memcpy(&bits, &x, sizeof bits);
  return (bits & 0x7F800000UL) != 0x7F800000UL;
}

// Constructor to initialize the PID controller.
PIDEasy::PIDEasy(const float kp, const float ki, const float kd) {
  fixed = {};
  tracking_tau = tracking_weight = raw_output = 0.0f;
  integrator = Integrator::Rectangular;
  exponential_filter = accepted = tracking_pending = integral_history = false;
  this->kp = isFiniteFloat(kp) ? kp : 0.0f;
  this->ki = isFiniteFloat(ki) ? ki : 0.0f;
  this->kd = isFiniteFloat(kd) ? kd : 0.0f;
  previous_error = 0.0f;
  previous_input = 0.0f;
  previous_derivative = 0.0f;
  i_term = 0.0f;
  i_correction = 0.0f;
  // No raw windup clamp by default: the I-term is bounded by the width of
  // the output range instead, which does not silently shrink when ki is small.
  min_windup = 0.0f;
  max_windup = 0.0f;
  windup_enabled = false;
  min_integral_out = 0.0f;
  max_integral_out = 0.0f;
  setConstrain(-255.0f, 255.0f); // derives the initial I-term bounds
  conditional_integration = true;
  derivative_filter = 0.0f; // no smoothing by default
  use_tau_filter = false;
  dampingFactor = 1.0f;
  last_p = 0.0f;
  last_i = 0.0f;
  last_d = 0.0f;
  last_output = 0.0f;
  last_dt = 0.0f;
  last_resumed = false;
  previous_source = SOURCE_NONE;
  continuous_range = 0.0f;
  continuous_enabled = false;
  error_tolerance = 0.0f;
  rate_tolerance = -1.0f;
  settle_us = 0;
  tolerance_enabled = false;
  in_tolerance = false;
  settled_us = 0;
  kf = 0.0f;
  ks = 0.0f;
  feedforward_enabled = false;
  last_f = 0.0f;
  min_output = 0.0f;
  ramp_rate = 0.0f;
  lastMicros = 0;
  hasLastMicros = false;
  setMaxDeltaTime(500); // gaps longer than this are treated as a resume
}

// Internal helper: constrain float between min and max
static float constrainFloat(float x, float a, float b) {
  if (x < a) return a;
  if (x > b) return b;
  return x;
}

// Clamp the I-term. It never needs to move the output by more than the
// width of the output range, so that is always enforced. The bound is
// symmetric so that, with a one-sided range such as (0, 255), the I-term can
// still go negative to trim a feedforward that overshoots. The raw windup
// clamp (scaled by ki into output units) and the output-unit integral limit
// apply on top when enabled.
void PIDEasy::refreshIntegralLimits() {
  tracking_pending = false;
  const float width = max_constrain - min_constrain;
  // Composing ordered clamps is equivalent to clamping once between the
  // images of the two endpoints. This also preserves the legacy order when
  // one-sided limits are disjoint (both endpoints map to the same value).
  integral_min = width >= 0.0f ? -width : -INFINITY;
  integral_max = width >= 0.0f ? width : INFINITY;
  if (windup_enabled && ki != 0.0f) {
    float lo = ki * min_windup;
    float hi = ki * max_windup;
    if (lo > hi) { const float tmp = lo; lo = hi; hi = tmp; } // negative ki
    integral_min = constrainFloat(integral_min, lo, hi);
    integral_max = constrainFloat(integral_max, lo, hi);
  }
  if (min_integral_out != 0.0f || max_integral_out != 0.0f) {
    integral_min = constrainFloat(integral_min, min_integral_out, max_integral_out);
    integral_max = constrainFloat(integral_max, min_integral_out, max_integral_out);
  }
  if (i_term <= integral_min || i_term >= integral_max) i_correction = 0.0f;
  i_term = constrainFloat(i_term, integral_min, integral_max);
  integral_step_needed = ki != 0.0f || integral_min > 0.0f || integral_max < 0.0f;
}

// Wrap x into [-range/2, range/2). Most heading errors and sample-to-sample
// changes already fit. Use a remainder for large inputs to avoid losing the
// low bits when subtracting a rounded product of range and revolution count.
float PIDEasy::wrap(float x) {
  if (fabsf(x) < continuous_range * 0.5f) return x;
  if (fabsf(x) >= continuous_range) x = fmodf(x, continuous_range);
  const float magnitude = fabsf(x);
  const float other_way = continuous_range - magnitude;
  // Comparing the two distances also handles a subnormal range whose exact
  // half is unrepresentable. At a tie the negative direction wins.
  if (x > 0.0f && magnitude >= other_way) return -other_way;
  if (x < 0.0f && magnitude > other_way) return other_way;
  return x;
}

// Fraction of a first-order response completed during one sample.
// expm1 avoids cancellation at high sample rates. Classic AVR libc lacks it.
static float responseWeight(float dt, float tau) {
  const float x = dt / tau;
#if defined(__AVR__)
  if (x < 0.1f) {
    return x * (1.0f - x * (0.5f - x * (1.0f/6 - x * (1.0f/24 - x/120))));
  }
  return 1.0f - expf(-x);
#else
  return -expm1f(-x);
#endif
}

void PIDEasy::refreshFixed() {
  if (!fixed.period_us) return;
  const float dt = fixed.dt;
  fixed.ki_dt = ki * dt;
  fixed.ramp_step = ramp_rate * dt;
  fixed.tracking_weight = tracking_tau > 0 ? responseWeight(dt, tracking_tau) : 0;
  if (exponential_filter) {
    fixed.rate_weight = responseWeight(dt, derivative_filter);
    fixed.delta_weight = fixed.rate_weight / dt;
    fixed.retained = 1.0f - fixed.rate_weight;
  } else if (use_tau_filter) {
    fixed.delta_weight = 1.0f / (derivative_filter + dt);
    fixed.rate_weight = dt * fixed.delta_weight;
    fixed.retained = derivative_filter * fixed.delta_weight;
  } else {
    fixed.retained = derivative_filter;
    fixed.rate_weight = 1.0f - derivative_filter;
    fixed.delta_weight = fixed.rate_weight / dt;
  }
}

void PIDEasy::setSamplePeriodUs(uint32_t periodUs) {
  fixed.period_us = periodUs;
  fixed.dt = periodUs * 1e-6f;
  refreshFixed();
}

float PIDEasy::computeWithErrorRate(float error, float errorRate) {
  return step(error, errorRate, SOURCE_RATE, 0.0f, Timing::Clock, 0.0f);
}

float PIDEasy::computeWithErrorRateUs(float error, float errorRate, unsigned long dt_us) {
  if (!dt_us) return holdSample();
  return step(error, errorRate, SOURCE_RATE, dt_us * 1e-6f, Timing::Explicit, 0.0f);
}

float PIDEasy::computeWithErrorRateFixed(float error, float errorRate) {
  if (!fixed.period_us) return holdSample();
  return step(error, errorRate, SOURCE_RATE, fixed.dt, Timing::Fixed, 0.0f);
}

float PIDEasy::computeFixed(float error) {
  if (!fixed.period_us) return holdSample();
  return step(error, error, SOURCE_ERROR, fixed.dt, Timing::Fixed, 0.0f);
}

float PIDEasy::updateFixed(float setpoint, float measurement) {
  if (!fixed.period_us) return holdSample();
  return updateInternal(setpoint, measurement, fixed.dt, Timing::Fixed, SOURCE_MEASUREMENT, -measurement);
}

float PIDEasy::updateWithRateFixed(float setpoint, float measurement, float rate) {
  if (!fixed.period_us) return holdSample();
  return updateInternal(setpoint, measurement, fixed.dt, Timing::Fixed, SOURCE_RATE, -rate);
}

void PIDEasy::setIntegrator(Integrator method) {
  integrator = method;
}

void PIDEasy::setExponentialDerivative(float tauSeconds) {
  if (!isFiniteFloat(tauSeconds)) return;
  exponential_filter = tauSeconds > 0.0f;
  use_tau_filter = false;
  derivative_filter = exponential_filter ? tauSeconds : 0.0f;
  refreshFixed();
}

void PIDEasy::setTrackingTimeConstant(float tauSeconds) {
  if (!isFiniteFloat(tauSeconds)) return;
  tracking_tau = tauSeconds > 0.0f ? tauSeconds : 0.0f;
  tracking_pending = false;
  refreshFixed();
}

// Always recompute from the same sampled I. A final mixer report replaces
// the internal tracking correction, even if the first correction hit a limit.
void PIDEasy::applyTracking(float applied) {
  const float adjusted = last_i + tracking_weight * (applied - raw_output);
  if (isFiniteFloat(adjusted)) {
    i_term = constrainFloat(adjusted, integral_min, integral_max);
    i_correction = 0.0f;
  }
}

bool PIDEasy::trackAppliedOutput(float applied) {
  if (!tracking_pending || !isFiniteFloat(applied)) return false;
  tracking_pending = false;
  if (applied != last_output) applyTracking(applied);
  return true;
}

bool PIDEasy::sampleAccepted() const { return accepted; }
float PIDEasy::getRawOutput() const { return raw_output; }

// Shared implementation for every compute / update variant. dt is in seconds.
float PIDEasy::step(float error, float dInput, DerivativeSource source,
                    float dt, Timing timing, float feedforward) {
  // A non-finite input (e.g. a line position computed as 0/0 when every
  // sensor reads white) would otherwise latch NaN into the integral and
  // disable the controller until reset(). Hold the last output instead.
  // For update*(), a non-finite operand or an overflowing subtraction also
  // produces a non-finite error. Check before consuming any elapsed time.
  const bool measured_rate = source == SOURCE_RATE;
  if (!isFiniteFloat(error) || (measured_rate && !isFiniteFloat(dInput))) {
    return rejectSample();
  }
  bool resume = false;
  uint32_t now = 0;
  const bool timed = timing == Timing::Clock;
  if (timed && !measureTime(&dt, &resume, &now)) return holdSample();
  const bool cached = timing == Timing::Fixed;
  const bool history = !resume && previous_source == source;

  if (continuous_enabled) error = wrap(error);

  const bool damp = !resume && dampingFactor != 1.0f &&
      ((error > 0 && previous_error < 0) || (error < 0 && previous_error > 0));
  const bool integrate = integral_step_needed && !resume;
  float candidate = i_term;
  float correction = i_correction;
  if (integrate) {
    // Kahan summation retains increments smaller than one float spacing.
    float area_error = error;
    if (integrator == Integrator::Trapezoidal && history && integral_history) {
      area_error = 0.5f * previous_error + 0.5f * error;
    }
    const float area = cached ? fixed.ki_dt * area_error : (ki * area_error) * dt;
    const float increment = area - correction;
    candidate = i_term + increment;
    if (!isFiniteFloat(candidate)) return rejectSample();
    correction = (candidate - i_term) - increment;
    if (candidate < integral_min || candidate > integral_max) {
      candidate = constrainFloat(candidate, integral_min, integral_max);
      correction = 0.0f;
    }
  }
  if (damp) {
    candidate *= dampingFactor;
    correction *= dampingFactor;
  }

  const bool check_rate = tolerance_enabled && rate_tolerance >= 0.0f;
  float derivative = 0.0f;
  if (kd != 0.0f || check_rate) {
    // A measured rate is already a velocity. Seed its filter from the
    // sensor on acquisition instead of assuming the robot is stationary.
    if (!history) {
      if (measured_rate) derivative = dInput;
    } else {
      float delta = measured_rate ? dInput : dInput - previous_input;
      if (!measured_rate && continuous_enabled) {
        if (!isFiniteFloat(delta)) delta = wrap(dInput) - wrap(previous_input);
        delta = wrap(delta);
      }
      if (cached || exponential_filter) {
        const float weight = cached ? fixed.rate_weight : responseWeight(dt, derivative_filter);
        const float input_weight = measured_rate ? weight :
            (cached ? fixed.delta_weight : weight / dt);
        const float retained = cached ? fixed.retained : 1.0f - weight;
        derivative = retained * previous_derivative + input_weight * delta;
      } else if (use_tau_filter) {
        // Backward Euler with one division and no large raw delta/dt.
        const float change = measured_rate ? delta * dt : delta;
        derivative = (change + derivative_filter * previous_derivative)
                     / (derivative_filter + dt);
      } else {
        derivative = measured_rate ? delta : delta / dt;
        if (derivative_filter != 0.0f) {
          derivative += derivative_filter * (previous_derivative - derivative);
        }
      }
    }
    if (!isFiniteFloat(derivative)) return rejectSample();
  }

  const float p_term = kp * error;
  const float d_term = kd * derivative;
  const float pdf = p_term + d_term + feedforward;
  float output = pdf + candidate;
  if (!isFiniteFloat(output)) return rejectSample();

  // Clamp only the outward part of the proposed step. If P+D+F already
  // saturates the actuator, never manufacture an opposite integral bias.
  if (integrate && tracking_tau == 0 && conditional_integration &&
      (output > max_constrain || output < min_constrain)) {
    const float baseline = damp ? i_term * dampingFactor : i_term;
    if (output > max_constrain && candidate > baseline) {
      candidate = constrainFloat(max_constrain - pdf, baseline, candidate);
      correction = 0.0f;
    } else if (output < min_constrain && candidate < baseline) {
      candidate = constrainFloat(min_constrain - pdf, candidate, baseline);
      correction = 0.0f;
    }
    output = pdf + candidate;
  }

  // Commit only after the complete calculation succeeded. An explicit
  // interval invalidates the internal clock so it cannot be counted twice.
  accepted = true;
  integral_history = true;
  raw_output = output;
  hasLastMicros = timed;
  i_term = candidate;
  i_correction = correction;
  previous_error = error;
  previous_input = dInput;
  previous_derivative = derivative;
  previous_source = source;

  last_p = p_term;
  last_i = i_term;
  last_d = d_term;
  last_f = feedforward;

  // Only time between two qualifying observations counts. A synthesized
  // zero derivative on acquisition is not evidence of a stopped robot.
  const bool error_inside = tolerance_enabled && fabsf(error) <= error_tolerance;
  if (tolerance_enabled) {
    const bool inside = error_inside && (!check_rate ||
        ((history || measured_rate) && fabsf(derivative) <= rate_tolerance));
    if (!inside || !in_tolerance || !history) {
      settled_us = 0;
    } else if (settled_us < settle_us) {
      if (cached) {
        settled_us += fixed.period_us;
      } else if (timed) {
        settled_us += (uint32_t)(now - lastMicros);
      } else {
        // Round explicit seconds to microseconds once per interval. Use
        // native 32-bit conversion for normal control periods.
        const float us = dt * 1e6f;
        if (us < 8388608.0f) {
          settled_us += (uint32_t)(us + 0.5f);
        } else if (dt >= 4294968.0f) {
          // Longer than any 32-bit millisecond settle target.
          settled_us = settle_us;
        } else {
          // Above 2^23 us the float already has no fractional bits.
          // Split whole seconds to avoid a 64-bit float conversion.
          const uint32_t seconds = (uint32_t)dt;
          settled_us += (uint64_t)seconds * 1000000ULL
                        + (uint32_t)((dt - seconds) * 1e6f + 0.5f);
        }
      }
    }
    in_tolerance = inside;
  }

  if (timed) lastMicros = now;

  // Deadband compensation: lift small outputs to the level where the motor
  // actually moves, but not inside the tolerance band, where doing so would
  // make the robot hunt back and forth across the target.
  if (min_output > 0.0f && output != 0.0f && !error_inside &&
      fabsf(output) < min_output) {
    output = (output > 0.0f) ? min_output : -min_output;
  }

  // Slew-rate limit relative to the previous returned output.
  if (ramp_rate > 0.0f) {
    const float max_change = cached ? fixed.ramp_step : ramp_rate * dt;
    output = constrainFloat(output, last_output - max_change, last_output + max_change);
  }

  last_output = constrainFloat(output, min_constrain, max_constrain);
  last_dt = dt;
  last_resumed = resume;
  tracking_pending = tracking_tau > 0 && ki != 0 && !resume;
  if (tracking_pending) {
    tracking_weight = cached ? fixed.tracking_weight : responseWeight(dt, tracking_tau);
    if (last_output != raw_output) applyTracking(last_output);
  }

  return last_output;
}

float PIDEasy::holdSample() {
  accepted = tracking_pending = false;
  return last_output;
}

float PIDEasy::rejectSample() {
  integral_history = false;
  in_tolerance = false;
  settled_us = 0;
  return holdSample();
}

// Measure the time since the previous internally timed call with micros().
// Timestamps are kept as 32-bit values, as micros() is on every Arduino core,
// so the unsigned subtraction wraps correctly across the ~71 minute rollover
// even where unsigned long is 64 bits wide.
bool PIDEasy::measureTime(float* dt, bool* resume, uint32_t* now) const {
  *now = (uint32_t)micros();
  if (!hasLastMicros) {
    // No time has elapsed yet, so there is nothing to integrate or
    // differentiate: treat the first sample as a resume.
    *dt = 0.0f;
    *resume = true;
    return true;
  }

  const uint32_t elapsed_us = *now - lastMicros;
  // Called again before the clock ticked: no measurable time has passed.
  if (elapsed_us == 0) return false;

  // A pause longer than the cap (e.g. robot stopped to signal a victim)
  // makes the integral and derivative for this sample meaningless, so
  // treat it as a resume rather than accumulating one giant step.
  if (elapsed_us > max_dt_us) {
    // Use the original millisecond conversion for the reported resume dt.
    *dt = (max_dt_us / 1000UL) * 0.001f;
    *resume = true;
  } else {
    *dt = elapsed_us * 1e-6f;
    *resume = false;
  }
  return true;
}

// Compute with dt specified in milliseconds.
// dt_ms == 0 is treated as 1 ms, as in earlier releases.
float PIDEasy::computeMs(float error, unsigned long dt_ms) {
  const float dt = (dt_ms == 0) ? 0.001f : (dt_ms * 0.001f);
  return step(error, error, SOURCE_ERROR, dt, Timing::Explicit, 0.0f);
}

// Compute with dt specified in microseconds. dt_us == 0 holds.
float PIDEasy::computeUs(float error, unsigned long dt_us) {
  if (dt_us == 0) return holdSample();
  return step(error, error, SOURCE_ERROR, dt_us * 1e-6f, Timing::Explicit, 0.0f);
}

// Backwards-compatible compute: dt provided in seconds (original behavior).
float PIDEasy::compute(const float error, const unsigned long dt) {
  // Guard: if dt_seconds is zero, use 1 second as original library did.
  const unsigned long dt_sec_nonzero = (dt == 0) ? 1 : dt;
  // Convert seconds to milliseconds and call computeMs
  const unsigned long dt_ms = dt_sec_nonzero * 1000UL;
  return computeMs(error, dt_ms);
}

// Compute using micros() to determine dt. First call initializes internal timer.
float PIDEasy::compute(const float error) {
  return step(error, error, SOURCE_ERROR, 0.0f, Timing::Clock, 0.0f);
}

// Compute with dt as float seconds. dt <= 0 or NaN holds.
float PIDEasy::computeSeconds(float error, float dt_s) {
  if (!(dt_s > 0.0f) || !isFiniteFloat(dt_s)) return holdSample();
  return step(error, error, SOURCE_ERROR, dt_s, Timing::Explicit, 0.0f);
}

// Setpoint / measurement variants: the derivative is taken of -measurement,
// which equals the derivative of the error whenever the setpoint is constant
// but ignores setpoint steps.
float PIDEasy::updateInternal(float setpoint, float measurement, float dt, Timing timing,
                              DerivativeSource source, float dInput) {
  float feedforward = 0.0f;
  if (feedforward_enabled) {
    const float sign = (setpoint > 0.0f) ? 1.0f : ((setpoint < 0.0f) ? -1.0f : 0.0f);
    feedforward = kf * setpoint + ks * sign;
  }
  return step(setpoint - measurement, dInput, source, dt, timing, feedforward);
}

float PIDEasy::update(const float setpoint, const float measurement) {
  return updateInternal(setpoint, measurement, 0.0f, Timing::Clock, SOURCE_MEASUREMENT, -measurement);
}

float PIDEasy::updateMs(const float setpoint, const float measurement, const unsigned long dt_ms) {
  if (dt_ms == 0) return holdSample();
  return updateInternal(setpoint, measurement, dt_ms * 0.001f, Timing::Explicit, SOURCE_MEASUREMENT, -measurement);
}

float PIDEasy::updateUs(const float setpoint, const float measurement, const unsigned long dt_us) {
  if (dt_us == 0) return holdSample();
  return updateInternal(setpoint, measurement, dt_us * 1e-6f, Timing::Explicit, SOURCE_MEASUREMENT, -measurement);
}

float PIDEasy::updateSeconds(const float setpoint, const float measurement, const float dt_s) {
  if (!(dt_s > 0.0f) || !isFiniteFloat(dt_s)) return holdSample();
  return updateInternal(setpoint, measurement, dt_s, Timing::Explicit, SOURCE_MEASUREMENT, -measurement);
}

float PIDEasy::updateWithRate(float setpoint, float measurement, float rate) {
  return updateInternal(setpoint, measurement, 0.0f, Timing::Clock, SOURCE_RATE, -rate);
}

float PIDEasy::updateWithRateUs(float setpoint, float measurement, float rate,
                               unsigned long dt_us) {
  if (dt_us == 0) return holdSample();
  return updateInternal(setpoint, measurement, dt_us * 1e-6f, Timing::Explicit, SOURCE_RATE, -rate);
}

// Change the gains at runtime. Internal state (I-term, derivative history,
// timer) is deliberately preserved so mode switches stay bumpless.
void PIDEasy::setTunings(const float kp, const float ki, const float kd) {
  if (!isFiniteFloat(kp) || !isFiniteFloat(ki) || !isFiniteFloat(kd)) return;
  this->kp = kp;
  this->ki = ki;
  this->kd = kd;
  // With ki == 0 the integral is switched off, so an I-term frozen from the
  // previous mode would only be a hidden constant offset.
  if (ki == 0.0f) resetIntegral();
  refreshFixed();
  // The raw windup clamp is scaled by ki, so re-apply the limits.
  refreshIntegralLimits();
}

float PIDEasy::getKp() const { return this->kp; }

float PIDEasy::getKi() const { return this->ki; }

float PIDEasy::getKd() const { return this->kd; }

// Set the minimum and maximum output of the PID controller.
// Arguments are swapped automatically if given in the wrong order.
void PIDEasy::setConstrain(float min, float max) {
  if (!isFiniteFloat(min) || !isFiniteFloat(max)) return;
  if (min > max) { const float tmp = min; min = max; max = tmp; }
  this->min_constrain = min;
  this->max_constrain = max;
  // The I-term is bounded by the width of the output range.
  refreshIntegralLimits();
}

// Reset the PID controller's internal state.
void PIDEasy::reset() {
  raw_output = 0.0f;
  accepted = tracking_pending = integral_history = false;
  previous_error = 0.0f;
  previous_input = 0.0f;
  previous_derivative = 0.0f;
  i_term = 0.0f;
  i_correction = 0.0f;
  previous_source = SOURCE_NONE;
  hasLastMicros = false;
  lastMicros = 0;
  last_p = 0.0f;
  last_i = 0.0f;
  last_d = 0.0f;
  last_output = 0.0f;
  last_f = 0.0f;
  last_dt = 0.0f;
  last_resumed = false;
  in_tolerance = false;
  settled_us = 0;
}

// Clear only the I-term.
void PIDEasy::resetIntegral() {
  tracking_pending = integral_history = false;
  i_term = 0.0f;
  i_correction = 0.0f;
}

// Preload the I-term in output units, within the integral limits.
void PIDEasy::setIntegral(float value) {
  if (!isFiniteFloat(value)) return;
  tracking_pending = integral_history = false;
  i_correction = 0.0f;
  i_term = constrainFloat(value, integral_min, integral_max);
}

// Set the smoothing factor for the derivative term to reduce noise sensitivity.
// Expect sD in [0..1]. Values near 1 use more of the previous derivative (more smoothing).
void PIDEasy::setSmoothingDerivative(float sD) {
  if (!isFiniteFloat(sD)) return;
  if (sD < 0.0f) sD = 0.0f;
  if (sD > 1.0f) sD = 1.0f;
  this->derivative_filter = sD;
  use_tau_filter = exponential_filter = false;
  refreshFixed();
}

// Backwards-compatible alias for setSmoothingDerivative().
void PIDEasy::setSmoothingDerivate(float sD) {
  setSmoothingDerivative(sD);
}

// The backward-Euler smoothing coefficient adapts to the measured dt.
// 0 (or negative) turns derivative filtering off entirely.
void PIDEasy::setDerivativeTimeConstant(float tauSeconds) {
  if (!isFiniteFloat(tauSeconds)) return;
  exponential_filter = false;
  use_tau_filter = tauSeconds > 0.0f;
  derivative_filter = use_tau_filter ? tauSeconds : 0.0f;
  refreshFixed();
}

// Clamp the raw integral (error x seconds) to [min, max]. Enabling it is
// permanent for the object; it is applied as ki * limit on the I-term.
// Arguments are swapped automatically if given in the wrong order.
void PIDEasy::setWindUP(float min, float max) {
  if (!isFiniteFloat(min) || !isFiniteFloat(max)) return;
  if (min > max) { const float tmp = min; min = max; max = tmp; }
  this->min_windup = min;
  this->max_windup = max;
  this->windup_enabled = true;
  refreshIntegralLimits();
}

// Limit the integral's contribution to the output (ki * integral) rather than
// the raw integral, so the limit does not change meaning when ki is retuned.
// Arguments are swapped automatically if given in the wrong order.
// (0, 0) disables the limit.
void PIDEasy::setIntegralLimit(float min, float max) {
  if (!isFiniteFloat(min) || !isFiniteFloat(max)) return;
  if (min > max) { const float tmp = min; min = max; max = tmp; }
  this->min_integral_out = min;
  this->max_integral_out = max;
  refreshIntegralLimits();
}

// Enable or disable conditional integration (enabled by default).
void PIDEasy::setConditionalIntegration(bool enabled) {
  this->conditional_integration = enabled;
}

// Set the damping factor for the integral term when the error changes sign.
// Clamped to [0..1]: values above 1 would amplify the integral at every
// zero crossing and values below 0 would flip its sign.
void PIDEasy::setDampingFactor(float dF) {
  if (!isFiniteFloat(dF)) return;
  if (dF < 0.0f) dF = 0.0f;
  if (dF > 1.0f) dF = 1.0f;
  this->dampingFactor = dF;
}

// Wrap the error (and derivative) into half of the given circular range.
// Arguments are swapped automatically; a zero-width range disables wrapping.
void PIDEasy::setContinuousInput(float min, float max) {
  if (!isFiniteFloat(min) || !isFiniteFloat(max)) return;
  if (min > max) { const float tmp = min; min = max; max = tmp; }
  this->continuous_range = max - min;
  this->continuous_enabled = (max > min) && isFiniteFloat(continuous_range);
}

void PIDEasy::disableContinuousInput() {
  this->continuous_enabled = false;
}

// Tolerance used by atSetpoint(). A negative rateTolerance is not checked.
void PIDEasy::setTolerance(float errorTolerance, float rateTolerance, unsigned long settleMs) {
  if (!isFiniteFloat(errorTolerance) || !isFiniteFloat(rateTolerance)) return;
  this->error_tolerance = fabsf(errorTolerance);
  this->rate_tolerance = rateTolerance;
  const uint32_t duration = settleMs > UINT32_MAX ? UINT32_MAX : (uint32_t)settleMs;
  this->settle_us = (uint64_t)duration * 1000ULL;
  this->tolerance_enabled = true;
  this->in_tolerance = false;
  this->settled_us = 0;
}

bool PIDEasy::atSetpoint() const {
  return tolerance_enabled && in_tolerance && settled_us >= settle_us;
}

// Feedforward for update*(): kF * setpoint + kS * sign(setpoint).
void PIDEasy::setFeedforward(float kF, float kS) {
  if (!isFiniteFloat(kF) || !isFiniteFloat(kS)) return;
  this->kf = kF;
  this->ks = kS;
  this->feedforward_enabled = kF != 0.0f || kS != 0.0f;
}

// Minimum nonzero output magnitude (motor deadband). 0 disables.
void PIDEasy::setMinOutput(float minOutput) {
  if (!isFiniteFloat(minOutput)) return;
  this->min_output = (minOutput > 0.0f) ? minOutput : 0.0f;
}

// Maximum output change per second. 0 disables.
void PIDEasy::setOutputRampRate(float unitsPerSecond) {
  if (!isFiniteFloat(unitsPerSecond)) return;
  this->ramp_rate = (unitsPerSecond > 0.0f) ? unitsPerSecond : 0.0f;
  refreshFixed();
}

// Longest gap that still counts as a normal cycle for the internally timed
// variants. 0 disables the cap.
void PIDEasy::setMaxDeltaTime(unsigned long maxDtMs) {
  // No 32-bit elapsed time can exceed the sentinel. Convert only once,
  // including on hosts where unsigned long is wider than the board clock.
  max_dt_us = (maxDtMs == 0 || maxDtMs > UINT32_MAX / 1000UL)
      ? UINT32_MAX : maxDtMs * 1000UL;
}

// Per-term contributions from the last compute call, for tuning telemetry.
float PIDEasy::getP() const { return this->last_p; }

float PIDEasy::getI() const { return this->last_i; }

float PIDEasy::getD() const { return this->last_d; }

float PIDEasy::getOutput() const { return this->last_output; }

float PIDEasy::getF() const { return this->last_f; }

// Timing diagnostics for the last sample that ran.
float PIDEasy::getDeltaTime() const { return this->last_dt; }

bool PIDEasy::wasResumed() const { return this->last_resumed; }
