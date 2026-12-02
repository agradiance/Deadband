/**
 * @brief Motor-response model with a measured deadband (breakaway threshold).
 *
 * @details Replaces the original ideal linear model (speed proportional to PWM,
 * through zero, identical for both motors), which the deadband experiment
 * showed to be wrong for the physical robot:
 *   - a wheel at rest does not move until |PWM| reaches a threshold (PWM50);
 *   - once moving, speed follows a straight line that would reach zero at a
 *     much lower PWM (P0), so the wheel jumps from 0 to a finite speed;
 *   - the threshold differs between left/right and forward/reverse.
 *
 * Source: deadband experiment of 21 Nov 2026 (data/session_20261121_114106.csv),
 * analysed in deadband_analysis.ipynb. Values are for the robot ON THE GROUND,
 * from test 14 (both wheels driven together, forward and reverse), which is the
 * closest tested condition to driving straight raster lines.
 *   PWM50 : PWM where half of trials started moving from rest (logistic fit)
 *   P0    : PWM where the fitted running-speed line reaches zero
 *   gain  : running speed per PWM above P0
 *
 * Unit conversion: 1 encoder count = 2*pi*16 mm / 358.3 = 0.2806 mm, so
 * gain[mm/ms per PWM] = gain[counts/s per PWM] * 0.2806 / 1000.
 *
 * Limitations (see report):
 *   - Speeds were measured up to PWM 50 only; above that the line is extrapolated.
 *   - The PWM at which a MOVING wheel stalls was not measured, so by default a
 *     wheel stops at the same threshold at which it starts (no hysteresis).
 *   - The ground threshold varied by about +/-2 PWM between runs (tests 10 vs 17).
 *   - Wheel acceleration (about 80 ms) is not modelled: speed changes instantly.
 */
class MotorsModel_c {
  /** @brief Millimetres travelled per encoder count (16 mm wheel, 358.3 counts/rev). */
  final float MM_PER_COUNT = TWO_PI * 16.0 / 358.3;

  /** @brief false: a moving wheel stops at PWM50 (measured, default).
   *         true:  a moving wheel keeps going down to P0 (assumed hysteresis). */
  boolean stopAtRunningLineZero = false;

  /** @brief true: each start uses PWM50 plus random scatter (the measured
   *         'spread'), reproducing the zone where a wheel only sometimes starts.
   *         false: a fixed threshold (deterministic, easier to compare runs). */
  boolean randomStartThreshold = false;

  //                                   PWM50   spread   gain(counts/s per PWM)   P0
  MotorModel_c left = new MotorModel_c(
    new MotorDirectionParams_c(22.00, 0.41, 12.98, 12.22),   // left forward  (test 14)
    new MotorDirectionParams_c(21.20, 0.90, 14.63, 11.65));  // left reverse  (test 14)
  MotorModel_c right = new MotorModel_c(
    new MotorDirectionParams_c(28.08, 1.94, 14.58, 16.80),   // right forward (test 14)
    new MotorDirectionParams_c(24.60, 1.09, 15.02, 14.16));  // right reverse (test 14)

  /** @brief Stores requested left and right PWM values after limiting them. */
  void setPWM(float leftPwm, float rightPwm) {
    left.setPWM(leftPwm);
    right.setPWM(rightPwm);
  }

  /** @brief Updates both wheel speeds for the current PWM. */
  void update() {
    left.update(MM_PER_COUNT, stopAtRunningLineZero, randomStartThreshold);
    right.update(MM_PER_COUNT, stopAtRunningLineZero, randomStartThreshold);
  }
}

/** @brief Measured parameters for one motor in one direction. */
class MotorDirectionParams_c {
  final float pwm50;          // start threshold from rest
  final float spread;         // logistic spread of the start threshold (PWM)
  final float gainCountsPerSecPerPwm;
  final float p0;             // PWM where the running-speed line reaches zero

  MotorDirectionParams_c(float pwm50In, float spreadIn, float gainIn, float p0In) {
    pwm50 = pwm50In;
    spread = spreadIn;
    gainCountsPerSecPerPwm = gainIn;
    p0 = p0In;
  }
}

/** @brief Response model for one motor: stopped/moving state with a deadband. */
class MotorModel_c {
  final MotorDirectionParams_c forward;
  final MotorDirectionParams_c reverse;

  float pwm = 0;
  float speedMmPerMs = 0;

  /** @brief 0 = stopped, +1 = moving forward, -1 = moving reverse. */
  int movingDirection = 0;
  /** @brief Start threshold for the next start attempt (re-drawn after each stop). */
  float startThreshold = -1;
  /** @brief Direction the current start threshold was drawn for. */
  int thresholdDirection = 0;

  MotorModel_c(MotorDirectionParams_c forwardIn, MotorDirectionParams_c reverseIn) {
    forward = forwardIn;
    reverse = reverseIn;
  }

  /** @brief Limits and stores a requested PWM value in [-200, +200]. */
  void setPWM(float value) { pwm = constrain(value, -200, 200); }

  /**
   * @brief Updates the wheel speed from the requested PWM.
   * @param mmPerCount Wheel travel per encoder count, in mm.
   * @param stopAtP0 If true a moving wheel only stops below P0, else below PWM50.
   * @param randomStart If true the start threshold scatters by the measured spread.
   */
  void update(float mmPerCount, boolean stopAtP0, boolean randomStart) {
    int requestedDirection = pwm > 0 ? 1 : (pwm < 0 ? -1 : 0);
    float magnitude = abs(pwm);

    // A reversal (or zero PWM) always stops the wheel first.
    if (movingDirection != 0 && requestedDirection != movingDirection) stop();

    MotorDirectionParams_c p = requestedDirection >= 0 ? forward : reverse;

    if (movingDirection == 0) {
      if (requestedDirection != 0) {
        if (startThreshold < 0 || thresholdDirection != requestedDirection) {
          thresholdDirection = requestedDirection;
          startThreshold = randomStart
            ? p.pwm50 + p.spread * logisticSample()
            : p.pwm50;
        }
        if (magnitude >= startThreshold) movingDirection = requestedDirection;
      }
    } else {
      float stopThreshold = stopAtP0 ? p.p0 : p.pwm50;
      if (magnitude < stopThreshold) stop();
    }

    if (movingDirection == 0) {
      speedMmPerMs = 0;
    } else {
      float countsPerSec = p.gainCountsPerSecPerPwm * max(0, magnitude - p.p0);
      speedMmPerMs = movingDirection * countsPerSec * mmPerCount / 1000.0;
    }
  }

  void stop() {
    movingDirection = 0;
    startThreshold = -1;   // draw a fresh threshold for the next start
    thresholdDirection = 0;
  }

  /** @brief Sample from a standard logistic distribution (matches the fitted curve). */
  float logisticSample() {
    float u = constrain(random(1), 0.000001f, 0.999999f);
    return log(u / (1 - u));
  }
}
