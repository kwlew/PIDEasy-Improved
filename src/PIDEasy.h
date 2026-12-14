#ifndef PIDEASY_H
#define PIDEASY_H

#include <Arduino.h>
#include <stdint.h>

#if defined(__GNUC__)
#define PIDEASY_DEPRECATED(msg) __attribute__((deprecated(msg)))
#else
#define PIDEASY_DEPRECATED(msg)
#endif

// The class was called PID before 1.2.0, and PID remains an alias for it (see
// the end of this file). PID_v1 and other libraries also define a class
// called PID; to use one of them in the same sketch, put
//   #define PIDEASY_NO_PID_ALIAS
// before #include <PIDEasy.h> and use the name PIDEasy.
class PIDEasy {
  public:
    // Constructor: Kp, Ki, Kd
    PIDEasy(float kp = 0.0, float ki = 0.0, float kd = 0.0);

    // (original library used seconds). Use this to avoid breaking existing sketches.
    // dt is a whole number of seconds and 0 counts as 1 s, so any dt from a
    // real robot loop is wrong here. Use computeMs() or computeSeconds().
    PIDEASY_DEPRECATED("dt is whole seconds; use computeMs() or computeSeconds()")
    float compute(float error, unsigned long dt);

    // Pass `dt` in seconds as a float (e.g. 0.02 for a 20 ms loop).
    // Non-positive or non-finite dt holds the output and clears sampleAccepted().
    float computeSeconds(float error, float dt_s);

    // New Variant: pass `dt` in milliseconds.
    float computeMs(float error, unsigned long dt_ms);

    // Pass `dt` in microseconds, for loops too fast for millisecond timing.
    // dt_us == 0 means no time has passed: the last output is returned and
    // sampleAccepted() returns false.
    float computeUs(float error, unsigned long dt_us);

    // Measures dt internally with micros(). The first call only starts the
    // timer; see setMaxDeltaTime() for how long pauses are handled.
    float compute(float error);

    // Setpoint / measurement variants. The error is setpoint - measurement,
    // but the derivative is taken on the measurement alone, so changing the
    // setpoint (a new turn target, a new wall distance) does not produce a
    // derivative kick. Same timing rules as the matching compute*() call;
    // dt == 0 returns the last output unchanged.
    float update(float setpoint, float measurement);
    float updateMs(float setpoint, float measurement, unsigned long dt_ms);
    float updateUs(float setpoint, float measurement, unsigned long dt_us);
    float updateSeconds(float setpoint, float measurement, float dt_s);

    // Supply the measured velocity in measurement units/s, positive when
    // measurement increases. D uses -rate immediately, even on the first
    // sample. Only the position error wraps. Call once per fresh sensor pair.
    float updateWithRate(float setpoint, float measurement, float rate);
    float updateWithRateUs(float setpoint, float measurement, float rate,
                           unsigned long dt_us);

    // Keep an externally unwrapped error (for directed turns). Supply
    // d(error)/dt, e.g. -yawRate for a stationary heading target.
    float computeWithErrorRate(float error, float errorRate);
    float computeWithErrorRateUs(float error, float errorRate, unsigned long dt_us);
    float computeWithErrorRateFixed(float error, float errorRate);

    // Configure the caller-scheduled period. Zero disables fixed calls.
    // These calls never read the clock. Reset after missed sensor frames.
    void setSamplePeriodUs(uint32_t periodUs);
    float computeFixed(float error);
    float updateFixed(float setpoint, float measurement);
    float updateWithRateFixed(float setpoint, float measurement, float rate);

    enum class Integrator : uint8_t { Rectangular, Trapezoidal };
    void setIntegrator(Integrator method);

    // Exact first-order response to a constant slope over each interval.
    // Replaces either smoothing setting. Zero disables filtering.
    void setExponentialDerivative(float tauSeconds);

    // Positive tau selects back-calculation instead of conditional integration.
    // Tracks ramp and hard limits automatically. Zero restores the previous
    // conditional setting. Report mixer clipping once after each valid step.
    void setTrackingTimeConstant(float tauSeconds);
    bool trackAppliedOutput(float applied);
    bool sampleAccepted() const;
    float getRawOutput() const;

    void reset();

    // Clear only the I-term, keeping the derivative history and timer.
    void resetIntegral();

    // Preload the I-term, in output units (e.g. the output a lift needs to
    // hold its weight). Clamped by the integral limits.
    void setIntegral(float value);

    // Change the gains at runtime without losing the integral or the
    // derivative/timer history. Useful when a robot switches modes
    // (line follow / gap / turn) and each mode needs different tuning.
    // The I-term is stored in output units, so changing ki does not make
    // the output jump. Setting ki to 0 clears the I-term.
    void setTunings(float kp, float ki, float kd);

    float getKp() const;
    float getKi() const;
    float getKd() const;

    // Clamp the raw integral (error x seconds) to [min, max]. Its effect on
    // the output is ki * limit, so it changes whenever ki is retuned; prefer
    // setIntegralLimit(). Off by default: the I-term is always kept within
    // +/- the width of the setConstrain() range, which with conditional
    // integration is enough for most robots.
    void setWindUP(float min, float max);

    // Limit the integral's *contribution to the output* (ki * integral)
    // instead of the raw integral, so the limit keeps its meaning when ki
    // is retuned. Applied on top of setWindUP().
    // Pass (0, 0) to disable and fall back to setWindUP() alone.
    void setIntegralLimit(float min, float max);

    // Conditional integration (on by default): keep the part of a step
    // that fits before saturation. Block further outward integration.
    void setConditionalIntegration(bool enabled);

    void setConstrain(float min, float max);

    void setSmoothingDerivative(float sD);

    // Backwards-compatible alias for setSmoothingDerivative().
    void setSmoothingDerivate(float sD);

    // Low-pass the derivative using a time constant in SECONDS instead of a
    // fixed coefficient. The coefficient is recomputed from the measured dt
    // on every call to adapt to loop jitter. Prefer this over
    // setSmoothingDerivative() on a robot whose loop rate is not steady.
    // Pass 0 to turn derivative filtering off. Mutually exclusive with
    // setSmoothingDerivative() — whichever was called last wins.
    void setDerivativeTimeConstant(float tauSeconds);

    void setDampingFactor(float dF);

    // Treat the input as circular, e.g. a gyro heading in degrees with
    // (-180, 180) or (0, 360). The error is wrapped into half a turn either
    // way, so going from 350 to 10 degrees turns 20 degrees, not 340. Also
    // applies to inferred rates. The range is max - min; only its size
    // matters. disableContinuousInput() turns it off (the default).
    void setContinuousInput(float min, float max);
    void disableContinuousInput();

    // Define "on target" for atSetpoint(). errorTolerance is in error
    // units; rateTolerance is in error units per second and is checked
    // against the filtered derivative (pass a negative value to ignore it);
    // settleMs is how long both must hold continuously. For example, a
    // turn is finished at setTolerance(2.0, 10.0, 100): within 2 degrees,
    // turning slower than 10 deg/s, for 100 ms.
    void setTolerance(float errorTolerance, float rateTolerance = -1.0f,
                      unsigned long settleMs = 0);

    // Timing starts at the first qualifying sample. A gap over the internal
    // timer cap or an invalid measurement breaks the streak. Always false
    // until setTolerance() has been called, and after reset().
    bool atSetpoint() const;

    // Feedforward for the setpoint / measurement variants (update*()):
    // adds kF * setpoint + kS * sign(setpoint) to the output. For motor
    // speed control, kF is roughly (output per unit of speed) and kS is the
    // output needed to overcome static friction. No effect on compute*(),
    // which has no setpoint. Pass (0, 0) to disable (the default).
    void setFeedforward(float kF, float kS = 0.0f);

    // Motors often do not move below some output (PWM ~30-50). Raise any
    // nonzero output smaller than minOutput to +/-minOutput, except while
    // the error is inside setTolerance()'s errorTolerance, so the robot does
    // not hunt around the target. Pair it with setTolerance(). 0 disables.
    void setMinOutput(float minOutput);

    // Limit how fast the output may change, in output units per second
    // (e.g. 1000 lets a 255 PWM output go from 0 to full in ~0.26 s).
    // Prevents wheel slip, tipping, and brown-out resets from motor inrush.
    // Also soft-starts from 0 after reset(). 0 disables (the default).
    void setOutputRampRate(float unitsPerSecond);

    // Longest gap between compute(error) / update() calls that still counts
    // as a normal loop cycle (milliseconds). A longer gap (e.g. a stop to
    // signal a victim) is treated as a resume: that one sample skips the
    // integral and inferred derivative. Default 500 ms. Pass 0 to disable.
    void setMaxDeltaTime(unsigned long maxDtMs);

    // Last computed contribution of each term, for tuning telemetry.
    // getP() + getI() + getD() + getF() is the output before
    // setMinOutput(), setOutputRampRate() and the constrain clamp;
    // getOutput() is the value actually returned by the last compute*().
    float getP() const;
    float getI() const;
    float getD() const;
    float getOutput() const;
    // Feedforward contribution of the last update*() call.
    float getF() const;

    // Timing diagnostics for the last sample that ran. getDeltaTime() is the
    // dt it used, in seconds; wasResumed() is true when it was treated as a
    // resume (first sample, or a gap longer than setMaxDeltaTime()). If
    // wasResumed() is true on every loop, the loop is slower than the cap
    // and the I and D terms never act.
    float getDeltaTime() const;
    bool wasResumed() const;

  private:
    // Where the derivative is taken from.
    enum DerivativeSource { SOURCE_ERROR, SOURCE_MEASUREMENT, SOURCE_RATE, SOURCE_NONE };

    enum class Timing : uint8_t { Clock, Explicit, Fixed };

    // Shared implementation. dt is in seconds. `dInput` is the quantity the
    // derivative is taken of, or the negated measured rate. When
    // timing is Clock, read the internal clock after validating the error.
    float step(float error, float dInput, DerivativeSource source,
               float dt, Timing timing, float feedforward);

    // Feedforward and error for the setpoint / measurement variants.
    float updateInternal(float setpoint, float measurement, float dt, Timing timing,
                         DerivativeSource source, float dInput);

    // Wrap a difference into half the continuous range either way.
    float wrap(float x);

    // Measure elapsed time with micros(). Returns false when no time has
    // passed since the previous call, in which case the caller holds.
    bool measureTime(float* dt, bool* resume, uint32_t* now) const;
    float rejectSample();

    // Combine the configured clamps and apply them to the current I-term.
    void refreshIntegralLimits();

    void refreshFixed();
    float holdSample();
    void applyTracking(float applied);

    // Group by alignment to avoid padding between one-byte flags.
    uint64_t settled_us, settle_us;
    uint32_t lastMicros, max_dt_us;

    float kp, ki, kd;
    float previous_error, previous_input, previous_derivative;
    float i_term;       // sum of ki * error * dt in output units
    float i_correction; // rounding error carried into the next integral step
    float min_windup, max_windup;
    float min_integral_out, max_integral_out;
    float integral_min, integral_max;
    float derivative_filter; // fixed coefficient or tau in seconds
    float min_constrain, max_constrain;
    float last_p, last_i, last_d, last_f, last_output, last_dt;
    float dampingFactor, continuous_range;
    float error_tolerance, rate_tolerance;
    float kf, ks, min_output, ramp_rate;
    struct FixedCoefficients {
      uint32_t period_us;
      float dt, ki_dt, retained, rate_weight, delta_weight, ramp_step, tracking_weight;
    } fixed;
    float tracking_tau, tracking_weight, raw_output;
    Integrator integrator;
    bool exponential_filter, accepted, tracking_pending, integral_history;

    uint8_t previous_source; // a DerivativeSource
    bool hasLastMicros, last_resumed;
    bool windup_enabled, feedforward_enabled, conditional_integration;
    // Also enforce one-sided limits that exclude zero when ki is zero.
    bool integral_step_needed;
    bool use_tau_filter, continuous_enabled;
    bool tolerance_enabled, in_tolerance;
};

#ifndef PIDEASY_NO_PID_ALIAS
typedef PIDEasy PID;
#endif

#endif
