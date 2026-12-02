#include "HardwareSerial.h"
#include "Controller.h"

const unsigned long Controller_c::UPDATE_INTERVAL_MS;
const unsigned long Controller_c::TELEMETRY_INTERVAL_MS;
const unsigned long Controller_c::RECOVERY_TIMEOUT_MS;
const uint16_t Controller_c::LINE_THRESHOLD;
constexpr float Controller_c::BASE_PWM;
constexpr float Controller_c::LINE_FOLLOW_GAIN;
constexpr float Controller_c::RECOVERY_LEFT_PWM;
constexpr float Controller_c::RECOVERY_RIGHT_PWM;
constexpr float Controller_c::PIVOT_PWM;  // alongside your other definitions

// ===========================================================================
// Deadband experiment settings: edit these
// ===========================================================================
//
// Motor configurations. Each test drives the motors with
//   left = left_mult * PWM,  right = right_mult * PWM.
struct DbConfig_t {
  int8_t left_mult;
  int8_t right_mult;
  const char *name;
};
static const DbConfig_t DB_CONFIGS[9] = {
  {  0,  0, "unused" },
  { +1,  0, "left fwd" },             // 1
  { -1,  0, "left rev" },             // 2
  {  0, +1, "right fwd" },            // 3
  {  0, -1, "right rev" },            // 4
  { +1, +1, "both fwd" },             // 5
  { -1, -1, "both rev" },             // 6
  { +1, -1, "spin L fwd R rev" },     // 7
  { -1, +1, "spin L rev R fwd" },     // 8
};

// Cases: the physical set-up of the robot. The robot cannot sense this; the
// sequence below tells you when to flip it (flashing yellow LED).
static const char *DB_CASE_NAMES[2] = { "upside down (wheels free)", "on the ground" };

// The test sequence, one test per button press.
//   case_id: 0 = upside down, 1 = on the ground
//   cfg_a:   configuration to test
//   cfg_b:   0 = none; otherwise trials alternate cfg_a, cfg_b, cfg_a, ...
//            (used on the ground so "both fwd"/"both rev" shuffle back and
//            forth on the spot instead of driving away)
// The last test of each case repeats config 1 to measure battery drift.
struct DbTest_t {
  uint8_t case_id;
  uint8_t cfg_a;
  uint8_t cfg_b;
};
static const DbTest_t DB_TESTS[] = {
  // ---- Case 0: upside down ----
  { 0, 1, 0 }, { 0, 2, 0 }, { 0, 3, 0 }, { 0, 4, 0 },
  { 0, 5, 0 }, { 0, 6, 0 }, { 0, 7, 0 }, { 0, 8, 0 },
  { 0, 1, 0 },                          // battery-drift repeat
  // ---- Case 1: on the ground ----
  { 1, 1, 0 }, { 1, 2, 0 }, { 1, 3, 0 }, { 1, 4, 0 },
  { 1, 5, 6 },                          // both fwd / both rev, interleaved
  { 1, 7, 0 }, { 1, 8, 0 },
  { 1, 1, 0 },                          // battery-drift repeat
};
static const int DB_N_TESTS = sizeof(DB_TESTS) / sizeof(DB_TESTS[0]);

// Coarse sweep: DB_COARSE_MIN to at least DB_COARSE_MAX in steps of
// DB_COARSE_STEP. If any driven wheel has not moved in every trial by then,
// the sweep keeps going (same step) up to DB_COARSE_LIMIT.
static const int DB_COARSE_MIN = 0, DB_COARSE_MAX = 50, DB_COARSE_STEP = 5;
static const int DB_COARSE_LIMIT = 100;
static const int DB_COARSE_TRIALS = 2;   // per configuration, per PWM

// Fine sweep: step 1 from the highest all-still coarse PWM to the first
// all-moving coarse PWM (covering every driven wheel in the test).
static const int DB_FINE_STEP = 1;
static const int DB_FINE_TRIALS = 2;     // per configuration, per PWM

// Timing (ms). update() runs every 10 ms, so DB_DT = 10 samples every cycle.
static const unsigned long DB_T_START = 3000;  // hands-off delay after a button press
static const unsigned long DB_T_REST = 1000;   // minimum rest between trials
static const unsigned long DB_T_STILL = 300;   // encoders unchanged this long before a trial
static const unsigned long DB_T_RUN = 1000;    // motor on time per trial
static const unsigned long DB_DT = 10;         // sample interval
static const int DB_SAMPLES = DB_T_RUN / DB_DT; // 100 samples per trial
static const unsigned long DB_T_BTN_RELEASE = 400; // button released this long before a press counts
static const unsigned long DB_T_FLASH = 250;   // flashing-yellow half period

// On-board "moving" rule, used ONLY to choose the fine-sweep range: a wheel
// is moving in a trial if it advanced at least this many counts during the
// second half of T_run. All raw counts are logged for the real analysis.
static const int32_t DB_MOVE_COUNTS = 3;

// LED colours and brightness.
static const uint8_t DB_LED_BRIGHTNESS = 50;
// Green = test running, yellow = waiting for button, flashing yellow = flip
// the robot then press, red = experiment complete.

// Experiment states.
static const int DB_ST_START = 0;   // first button press (handled in update()) just happened
static const int DB_ST_WAIT  = 1;   // waiting for a button press
static const int DB_ST_DELAY = 2;   // hands-off delay after a press
static const int DB_ST_REST  = 3;   // motors off between trials
static const int DB_ST_RUN   = 4;   // motor(s) on, sampling
static const int DB_ST_DONE  = 5;   // all tests complete

Controller_c::Controller_c()
  : update_timer(UPDATE_INTERVAL_MS),
    telemetry_timer(TELEMETRY_INTERVAL_MS) {
  reset();
}

void Controller_c::reset() {
  signal = 0;
  mode = WAITING;
  recovery_start_ms = 0;
  last_error = 0;
  last_side = 1;

  // Rastering
  raster_state = R_INIT;
  raster_row = 0;
  last_surface_ts = 0;

  // Deadband experiment
  db_state = DB_ST_START;
  db_test = 0;
  db_header_sent = false;
  db_led_r = db_led_g = db_led_b = 1;   // force the first LED update
  db_btn_armed = false;
  db_flash_on = false;
  db_delay_timer.setIntervalMS(DB_T_START);
  db_rest_timer.setIntervalMS(DB_T_REST);
  db_still_timer.setIntervalMS(DB_T_STILL);
  db_sample_timer.setIntervalMS(DB_DT);
  db_btn_timer.setIntervalMS(DB_T_BTN_RELEASE);
  db_flash_timer.setIntervalMS(DB_T_FLASH);
}

// ===========================================================================
// Deadband experiment
// ===========================================================================

// Sends one line to USB serial (if connected) and to the WiFi client.
void Controller_c::dbReport(RobotWifiAP_c &server, const char *line) {
  if (Serial) Serial.print(line);
  server.printf("%s", line);
}

// Sets the LED only when the colour changes (setLED does real work each call).
void Controller_c::dbLED(Robot_c &robot, uint8_t r, uint8_t g, uint8_t b) {
  if (r == db_led_r && g == db_led_g && b == db_led_b) return;
  robot.setLED(r, g, b, DB_LED_BRIGHTNESS);
  db_led_r = r;
  db_led_g = g;
  db_led_b = b;
}

void Controller_c::dbIndicateWaiting(Robot_c &robot) {
  dbLED(robot, 255, 160, 0);   // yellow
}

// Enters the wait state and announces the next test.
void Controller_c::dbEnterWait(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {
  char line[160];
  const DbTest_t &t = DB_TESTS[db_test];
  bool flip = (db_test > 0 && DB_TESTS[db_test - 1].case_id != t.case_id);
  if (flip) {
    snprintf(line, sizeof(line), "# FLIP THE ROBOT: next tests are %s\n", DB_CASE_NAMES[t.case_id]);
    dbReport(server, line);
  }
  if (t.cfg_b == 0) {
    snprintf(line, sizeof(line), "# next: test %d/%d, case %d (%s), config %d (%s). Press button.\n",
             db_test + 1, DB_N_TESTS, t.case_id, DB_CASE_NAMES[t.case_id],
             t.cfg_a, DB_CONFIGS[t.cfg_a].name);
  } else {
    snprintf(line, sizeof(line), "# next: test %d/%d, case %d (%s), configs %d+%d (%s / %s, interleaved). Press button.\n",
             db_test + 1, DB_N_TESTS, t.case_id, DB_CASE_NAMES[t.case_id],
             t.cfg_a, t.cfg_b, DB_CONFIGS[t.cfg_a].name, DB_CONFIGS[t.cfg_b].name);
  }
  dbReport(server, line);
  db_btn_armed = false;
  db_btn_timer.resetTimer(now);
  db_flash_timer.resetTimer(now);
  db_flash_on = true;
  db_state = DB_ST_WAIT;
}

// Clears the sweep bookkeeping for the current test and starts its first rest.
void Controller_c::dbBeginTest(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {
  char line[120];
  snprintf(line, sizeof(line), "# start: test %d/%d\n", db_test + 1, DB_N_TESTS);
  dbReport(server, line);
  db_stage = 0;
  db_pwm = DB_COARSE_MIN;
  db_run = 1;
  for (int a = 0; a < 2; a++) {
    for (int w = 0; w < 2; w++) {
      db_moves[a][w] = 0;
      db_lo[a][w] = DB_COARSE_MIN;
      db_hi[a][w] = -1;
    }
  }
  db_rest_timer.resetTimer(now);
  db_still_timer.resetTimer(now);
  db_rest_l = robot.getLeftEncoderCount();
  db_rest_r = robot.getRightEncoderCount();
  db_state = DB_ST_REST;
}

// Applies the PWM for the next trial run.
void Controller_c::dbStartTrial(Robot_c &robot, unsigned long now) {
  const DbTest_t &t = DB_TESTS[db_test];
  // With two configurations, odd runs use cfg_a and even runs use cfg_b.
  db_cfg = (t.cfg_b != 0 && db_run % 2 == 0) ? t.cfg_b : t.cfg_a;
  db_lcmd = DB_CONFIGS[db_cfg].left_mult * db_pwm;
  db_rcmd = DB_CONFIGS[db_cfg].right_mult * db_pwm;
  robot.setMotorPWM((float)db_lcmd, (float)db_rcmd);
  db_sample = 0;
  db_trial_start_ms = now;
  db_sample_timer.resetTimer(now);
  db_state = DB_ST_RUN;
}

// Called when every trial at the current PWM is finished.
void Controller_c::dbEndOfPwm(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {
  const DbTest_t &t = DB_TESTS[db_test];
  int n_cfg = (t.cfg_b != 0) ? 2 : 1;
  int trials = (db_stage == 0) ? DB_COARSE_TRIALS : DB_FINE_TRIALS;
  char line[160];

  if (db_stage == 0) {
    // Update each driven wheel's coarse bracket, then decide whether to go on.
    bool all_found = true;
    for (int a = 0; a < n_cfg; a++) {
      int cfg = (a == 0) ? t.cfg_a : t.cfg_b;
      for (int w = 0; w < 2; w++) {
        int mult = (w == 0) ? DB_CONFIGS[cfg].left_mult : DB_CONFIGS[cfg].right_mult;
        if (mult == 0) continue;
        if (db_hi[a][w] < 0) {
          if (db_moves[a][w] == 0) db_lo[a][w] = db_pwm;
          if (db_moves[a][w] == trials) db_hi[a][w] = db_pwm;
        }
        if (db_hi[a][w] < 0) all_found = false;
      }
    }
    for (int a = 0; a < 2; a++) db_moves[a][0] = db_moves[a][1] = 0;
    db_run = 1;

    bool keep_going = (db_pwm < DB_COARSE_MAX) || (!all_found && db_pwm < DB_COARSE_LIMIT);
    if (keep_going) {
      db_pwm += DB_COARSE_STEP;
      return;
    }

    // Coarse sweep finished: report each driven wheel and set the fine range.
    db_fine_lo = 10000;
    db_fine_hi = -1;
    for (int a = 0; a < n_cfg; a++) {
      int cfg = (a == 0) ? t.cfg_a : t.cfg_b;
      for (int w = 0; w < 2; w++) {
        int mult = (w == 0) ? DB_CONFIGS[cfg].left_mult : DB_CONFIGS[cfg].right_mult;
        if (mult == 0) continue;
        if (db_hi[a][w] >= 0) {
          snprintf(line, sizeof(line), "# test %d config %d %s wheel: coarse still at %d, all moving from %d\n",
                   db_test + 1, cfg, (w == 0) ? "left" : "right", db_lo[a][w], db_hi[a][w]);
          if (db_lo[a][w] < db_fine_lo) db_fine_lo = db_lo[a][w];
          if (db_hi[a][w] > db_fine_hi) db_fine_hi = db_hi[a][w];
        } else {
          snprintf(line, sizeof(line), "# test %d config %d %s wheel: not moving in every trial by PWM %d\n",
                   db_test + 1, cfg, (w == 0) ? "left" : "right", db_pwm);
        }
        dbReport(server, line);
      }
    }
    if (db_fine_hi < 0) {
      dbReport(server, "# no consistent motion found: fine sweep skipped\n");
      dbEndOfTest(robot, server, now);
      return;
    }
    snprintf(line, sizeof(line), "# test %d fine sweep: PWM %d..%d\n", db_test + 1, db_fine_lo, db_fine_hi);
    dbReport(server, line);
    db_stage = 1;
    db_pwm = db_fine_lo;
    return;
  }

  // Fine sweep.
  for (int a = 0; a < 2; a++) db_moves[a][0] = db_moves[a][1] = 0;
  db_run = 1;
  db_pwm += DB_FINE_STEP;
  if (db_pwm > db_fine_hi) dbEndOfTest(robot, server, now);
}

// Moves on to the next test, or finishes the experiment.
void Controller_c::dbEndOfTest(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {
  robot.setMotorPWM(0, 0);
  char line[80];
  snprintf(line, sizeof(line), "# end: test %d/%d\n", db_test + 1, DB_N_TESTS);
  dbReport(server, line);
  db_test++;
  if (db_test >= DB_N_TESTS) {
    dbReport(server, "# deadband experiment complete\n");
    robot.playTone(880, 300);
    db_state = DB_ST_DONE;
    return;
  }
  robot.playTone(660, 120);
  dbEnterWait(robot, server, now);
}

void Controller_c::testDeadband(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {

  if (!db_header_sent) {
    char line[200];
    snprintf(line, sizeof(line),
             "# deadband experiment: tests=%d T_start=%lu T_rest=%lu T_still=%lu T_run=%lu dt=%lu move_counts=%ld\n",
             DB_N_TESTS, DB_T_START, DB_T_REST, DB_T_STILL, DB_T_RUN, DB_DT, (long)DB_MOVE_COUNTS);
    dbReport(server, line);
    snprintf(line, sizeof(line),
             "# coarse %d..%d step %d (extend to %d) x%d trials; fine step %d x%d trials\n",
             DB_COARSE_MIN, DB_COARSE_MAX, DB_COARSE_STEP, DB_COARSE_LIMIT, DB_COARSE_TRIALS,
             DB_FINE_STEP, DB_FINE_TRIALS);
    dbReport(server, line);
    dbReport(server, "tag,test,case,config,stage,pwm,trial,sample,t_ms,left_cmd,right_cmd,left_count,right_count\n");
    db_header_sent = true;
  }

  int32_t l = robot.getLeftEncoderCount();
  int32_t r = robot.getRightEncoderCount();

  switch (db_state) {

    // ---- the first button press was taken by update() -------------------
    case DB_ST_START: {
      const DbTest_t &t = DB_TESTS[0];
      char line[160];
      snprintf(line, sizeof(line), "# test 1/%d, case %d (%s), config %d (%s)\n",
               DB_N_TESTS, t.case_id, DB_CASE_NAMES[t.case_id], t.cfg_a, DB_CONFIGS[t.cfg_a].name);
      dbReport(server, line);
      db_delay_timer.resetTimer(now);
      db_state = DB_ST_DELAY;
      return;
    }

    // ---- waiting for a button press: yellow, or flashing yellow to flip --
    case DB_ST_WAIT: {
      robot.setMotorPWM(0, 0);
      bool flip = (db_test > 0 && DB_TESTS[db_test - 1].case_id != DB_TESTS[db_test].case_id);
      if (flip) {
        if (db_flash_timer.isReady(now)) {
          db_flash_timer.resetTimer(now);
          db_flash_on = !db_flash_on;
        }
        if (db_flash_on) dbLED(robot, 255, 160, 0);
        else dbLED(robot, 0, 0, 0);
      } else {
        dbLED(robot, 255, 160, 0);
      }

      // isButtonPressed() repeats while held, so only accept a press after
      // the button has been released for DB_T_BTN_RELEASE.
      if (robot.isButtonPressed()) {
        if (db_btn_armed) {
          db_delay_timer.resetTimer(now);
          db_state = DB_ST_DELAY;
        } else {
          db_btn_timer.resetTimer(now);
        }
      } else if (db_btn_timer.isReady(now)) {
        db_btn_armed = true;
      }
      return;
    }

    // ---- hands-off delay after a press -----------------------------------
    case DB_ST_DELAY:
      robot.setMotorPWM(0, 0);
      dbLED(robot, 0, 255, 0);   // green: test running
      if (db_delay_timer.isReady(now)) dbBeginTest(robot, server, now);
      return;

    // ---- rest: motors off until rested and both encoders are still -------
    case DB_ST_REST:
      robot.setMotorPWM(0, 0);
      dbLED(robot, 0, 255, 0);
      if (l != db_rest_l || r != db_rest_r) {   // still coasting
        db_rest_l = l;
        db_rest_r = r;
        db_still_timer.resetTimer(now);
      }
      if (db_rest_timer.isReady(now) && db_still_timer.isReady(now)) {
        dbStartTrial(robot, now);
      }
      return;

    // ---- trial: one sample every DB_DT -----------------------------------
    case DB_ST_RUN: {
      if (!db_sample_timer.isReady(now)) return;
      db_sample_timer.resetTimer(now);
      db_sample++;

      const DbTest_t &t = DB_TESTS[db_test];
      int n_cfg = (t.cfg_b != 0) ? 2 : 1;
      int trial = (n_cfg == 2) ? (db_run + 1) / 2 : db_run;

      char line[160];
      snprintf(line, sizeof(line), "deadband,%d,%d,%d,%d,%d,%d,%d,%lu,%d,%d,%ld,%ld\n",
               db_test + 1, t.case_id, db_cfg, db_stage, db_pwm, trial, db_sample,
               now - db_trial_start_ms, db_lcmd, db_rcmd, (long)l, (long)r);
      dbReport(server, line);

      if (db_sample == DB_SAMPLES / 2) {
        db_mid_l = l;
        db_mid_r = r;
      }
      if (db_sample < DB_SAMPLES) return;

      // Trial finished: stop, and judge each driven wheel.
      robot.setMotorPWM(0, 0);
      int a = (db_cfg == t.cfg_a) ? 0 : 1;
      int32_t dl = l - db_mid_l;
      int32_t dr = r - db_mid_r;
      if (dl < 0) dl = -dl;
      if (dr < 0) dr = -dr;
      if (DB_CONFIGS[db_cfg].left_mult != 0 && dl >= DB_MOVE_COUNTS) db_moves[a][0]++;
      if (DB_CONFIGS[db_cfg].right_mult != 0 && dr >= DB_MOVE_COUNTS) db_moves[a][1]++;

      db_rest_timer.resetTimer(now);
      db_still_timer.resetTimer(now);
      db_rest_l = l;
      db_rest_r = r;
      db_state = DB_ST_REST;

      int trials = (db_stage == 0) ? DB_COARSE_TRIALS : DB_FINE_TRIALS;
      db_run++;
      if (db_run > trials * n_cfg) dbEndOfPwm(robot, server, now);
      return;
    }

    // ---- all tests complete: red ------------------------------------------
    case DB_ST_DONE:
    default:
      robot.setMotorPWM(0, 0);
      dbLED(robot, 255, 0, 0);
      return;
  }
}

uint8_t Controller_c::getSignal() const {
  return signal;
}

void Controller_c::setSignal(uint8_t requested_signal) {
  if (requested_signal == 0) {
    reset();
    return;
  }

  if (signal == 0) {
    signal = 1;
    mode = FOLLOWING_LINE;
    recovery_start_ms = 0;
  }
}

void Controller_c::update(Robot_c &robot, RobotWifiAP_c &server) {

  // Get the current count of milliseconds since the StampC3 was powered on.
  unsigned long now = robot.getMillis();

  // Check if our TaskTimer_c for the general controller update indicates
  // that it is the correct time to operate.  Note, we give the TaskTimer_c
  // the current count in milliseconds.
  // We do this because we don't want to query the robot faster than at 10ms
  // intervals.
  if (!update_timer.isReady(now)) {

    // TaskTimer_c says it is not ready, so we simply end this call to
    // the controller here by calling return.
    return;
  }

  // The TaskTimer_c was ready, so we now reset the TaskTimer_c so it
  // begins counting again.  We now run the remaining controller code.
  update_timer.resetTimer(now);

  // Ask the robot for latest information on surface reflectance sensors.
  robot.getSurfaceSensors();

  // Ask the robot for the latest encoder information, and then use this
  // to update the odometry on board the StampC3 (see OdometryModel.h).
  if (robot.getEncoders()) {
    odometry.update(robot.getLeftEncoderCount(), robot.getRightEncoderCount());
  }

  // Pose estimation from the Pololu 3Pi robot itself.
  robot.getPose();

  // While waiting, a button press sets signal to 1 and starts the physical
  // robot's line follower, even without Processing connected. The transmitted
  // signal also starts an armed Digital Twin live comparison. This is a start
  // control, not a start/stop toggle; further presses are ignored while signal is 1.
  if (signal == 0) {
    dbIndicateWaiting(robot);   // deadband experiment: yellow = press to start
    if (robot.isButtonPressed()) {
      setSignal(1);
    }
  }

  // The user has started the demonstration, so we run the line following
  // controller code.
  if (signal == 1) {
    // runLineFollower(robot, now);
    // runPathFollower
    testDeadband(robot, server, now);
    // runPathFollower(robot, now);
    // testRaster(robot, server, now);
  }

  // Use another TaskTimer_c to limit how often we transmit telemetry data
  // on WiFi and Serial.
  if (telemetry_timer.isReady(now)) {
    telemetry_timer.resetTimer(now);
    // publishTelemetry(robot, server, now);
  }
}

bool Controller_c::lineDetected(const Robot_c &robot) const {
  // Note: only using the central sensor to detect a line.
  if (robot.surface.reading[2] >= LINE_THRESHOLD) {
    return true;
  }

  return false;
}

bool Controller_c::pathDetected(const Robot_c &robot) const {
  // Note: only using the central sensor to detect a line.
  bool ok =
    (robot.surface.reading[1] >= LINE_THRESHOLD && robot.surface.reading[2] >= LINE_THRESHOLD) || robot.surface.reading[2] >= LINE_THRESHOLD || (robot.surface.reading[3] >= LINE_THRESHOLD && robot.surface.reading[2] >= LINE_THRESHOLD);

  if (robot.surface.reading[2] >= LINE_THRESHOLD) {
    return true;
  }

  return false;
}

void Controller_c::testRaster(Robot_c &robot, RobotWifiAP_c &server, unsigned long now) {
  if (raster_state == R_DONE)
    return;

  robot.getMotionStatus();

  // Log first, so every fresh sample is tagged with the state it was taken in.
  logRasterSample(robot, server);

  // Initial kick-off
  if (raster_state == R_INIT) {
    if (robot.motion_status.state == MOTION_STATUS_IDLE) {
      // Use your calibrated values here
      // robot.setMotionHelperGeometry(15.8f, 15.8f, 85.0f);
      robot.setMotionHelperGeometry(32.0f / 2, 32.0f / 2, 84.0f);
      raster_row = 0;
      raster_state = R_FORWARD;
      robot.startMoveDistance(RASTER_LENGTH_MM);
    }
    return;
  }

  // Only act when the current motion has finished
  if (robot.motion_status.state != MOTION_STATUS_COMPLETE)
    return;

  // Alternate turn direction every row: +PI/2 (left) on even rows, -PI/2 (right) on odd rows
  float turn = (raster_row % 2 == 0) ? (PI / 2.0f) : (-PI / 2.0f);

  switch (raster_state) {
    case R_FORWARD:
      if (raster_row >= RASTER_ROWS - 1) {  // last row: no more lanes
        robot.setMotorPWM(0, 0);
        setSignal(0);
        raster_state = R_DONE;
        return;
      }
      raster_state = R_TURN_A;
      robot.startRotateAngle(turn);
      break;

    case R_TURN_A:
      raster_state = R_SHIFT;
      robot.startMoveDistance(RASTER_LANE_MM);
      break;

    case R_SHIFT:
      raster_state = R_TURN_B;
      robot.startRotateAngle(turn);
      break;

    case R_TURN_B:
      raster_row++;
      raster_state = R_FORWARD;
      robot.startMoveDistance(RASTER_LENGTH_MM);
      break;
  }
}


void Controller_c::logRasterSample(Robot_c &robot, RobotWifiAP_c &server) {
  if (robot.surface.timestamp_us == last_surface_ts) return;  // cached, already logged
  last_surface_ts = robot.surface.timestamp_us;

  // test_name, row, state, timestamp_us, x, y, theta, r0..r4
  server.printf("raster,%d,%d,%lu,%.2f,%.2f,%.4f,%u,%u,%u,%u,%u\n",
                raster_row, raster_state,
                (unsigned long)robot.surface.timestamp_us,
                odometry.pose.x, odometry.pose.y, odometry.pose.theta,
                robot.surface.reading[0], robot.surface.reading[1], robot.surface.reading[2],
                robot.surface.reading[3], robot.surface.reading[4]);
}

void Controller_c::printTest(Robot_c &robot) {
  Serial.print(robot.surface.reading[0]);
  Serial.print(",");
  Serial.print(robot.surface.reading[1]);
  Serial.print(",");
  Serial.print(robot.surface.reading[2]);
  Serial.print(",");
  Serial.print(robot.surface.reading[3]);
  Serial.print(",");
  Serial.print(robot.surface.reading[4]);
  Serial.print("\n");
}

void Controller_c::runLineFollower(Robot_c &robot, unsigned long now) {
  bool line_detected = lineDetected(robot);

  if (print_test_timer.isReady(now)) {
    printTest(robot);
    print_test_timer.resetTimer();
  }

  if (!line_detected && mode == FOLLOWING_LINE) {
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
  }

  if (mode == SEARCHING_FOR_LINE) {
    if (line_detected) {
      mode = FOLLOWING_LINE;
    } else if (now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }
  }

  if (mode == STOPPED) {
    robot.setMotorPWM(0, 0);
    return;
  }

  if (mode == SEARCHING_FOR_LINE) {
    // robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);

    robot.setMotorPWM(RECOVERY_RIGHT_PWM, RECOVERY_LEFT_PWM);
    return;
  }

  float error = (float)robot.surface.reading[1] - (float)robot.surface.reading[3];
  // float error = (float)robot.surface.reading[3] - (float)robot.surface.reading[1];
  float turn = error * LINE_FOLLOW_GAIN;

  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
  // robot.setMotorPWM(BASE_PWM + turn, BASE_PWM - turn);
}

void Controller_c::runPathFollower(Robot_c &robot, unsigned long now) {
  // Lateral offset of each sensor from the robot centreline, in mm (+ = left).
  // Estimated from the bottom-view picture; adjust if you measure them.
  static const float X_MM[5] = { +31.0f, +8.0f, 0.0f, -7.0f, -28.0f };

  float r[5];
  bool on[5];
  float sum = 0;
  for (int i = 0; i < 5; i++) {
    r[i] = (float)robot.surface.reading[i];
    on[i] = r[i] >= LINE_THRESHOLD;
    sum += r[i];
  }
  bool any_line = on[0] || on[1] || on[2] || on[3] || on[4];
  bool centre_on = on[1] || on[2] || on[3];

  if (print_test_timer.isReady(now)) {
    printTest(robot);
    print_test_timer.resetTimer(now);
  }

  // ---- state transitions -------------------------------------------------
  if (!any_line && mode == FOLLOWING_LINE) {
    mode = SEARCHING_FOR_LINE;
    recovery_start_ms = now;
  }
  if (mode == SEARCHING_FOR_LINE) {
    if (any_line) {
      mode = FOLLOWING_LINE;
    } else if (now - recovery_start_ms >= RECOVERY_TIMEOUT_MS) {
      mode = STOPPED;
    }
  }

  if (mode == STOPPED) {
    robot.setMotorPWM(0, 0);
    return;
  }

  // ---- lost: pivot towards where the line was last seen ------------------
  if (mode == SEARCHING_FOR_LINE) {
    if (last_side > 0)
      robot.setMotorPWM(-PIVOT_PWM, PIVOT_PWM);  // spin left
    else
      robot.setMotorPWM(PIVOT_PWM, -PIVOT_PWM);  // spin right
    return;
  }

  // ---- sharp corners: middle trio has run out of line, outer sensor sees it
  if (!centre_on && on[0] && !on[4]) {
    last_side = +1;
    robot.setMotorPWM(-PIVOT_PWM, PIVOT_PWM);  // pivot left
    return;
  }
  if (!centre_on && on[4] && !on[0]) {
    last_side = -1;
    robot.setMotorPWM(PIVOT_PWM, -PIVOT_PWM);  // pivot right
    return;
  }

  // ---- normal following: weighted centroid in mm -------------------------
  float error = 0;
  for (int i = 0; i < 5; i++)
    error += X_MM[i] * r[i];
  error /= sum;  // roughly -28 .. +31 mm, + = line on left

  last_error = error;
  if (error > 3.0f)
    last_side = +1;
  else if (error < -3.0f)
    last_side = -1;

  float turn = error * LINE_FOLLOW_GAIN;  // PWM per mm
  robot.setMotorPWM(BASE_PWM - turn, BASE_PWM + turn);
}

void Controller_c::publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms) {
  server.printf(
    "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
    timestamp_ms,
    odometry.pose.x,
    odometry.pose.y,
    odometry.pose.theta,
    robot.getLeftMotorPWM(),
    robot.getRightMotorPWM(),
    (long)robot.getLeftEncoderCount(),
    (long)robot.getRightEncoderCount(),
    robot.surface.reading[0],
    robot.surface.reading[1],
    robot.surface.reading[2],
    robot.surface.reading[3],
    robot.surface.reading[4],
    signal);
  if (Serial) {  // If serial is connected
    Serial.printf(
      "%lu,%.2f,%.2f,%.5f,%d,%d,%ld,%ld,%u,%u,%u,%u,%u,%u\n",
      timestamp_ms,
      odometry.pose.x,
      odometry.pose.y,
      odometry.pose.theta,
      robot.getLeftMotorPWM(),
      robot.getRightMotorPWM(),
      (long)robot.getLeftEncoderCount(),
      (long)robot.getRightEncoderCount(),
      robot.surface.reading[0],
      robot.surface.reading[1],
      robot.surface.reading[2],
      robot.surface.reading[3],
      robot.surface.reading[4],
      signal);
  }
}


// ===========================================================================
// REFERENCE ONLY: restored from an earlier version of this project
// (earlier exercise code). Not called from update().
// Fixed 28 Nov 2026: the speed helpers now return mm/s, m/s and rad/s,
// take elapsed time in milliseconds, and measureWheelSpeed() prints normally.
// ===========================================================================

// 1 count = pi * 32 mm / 358.3 = 0.281 mm of wheel travel.
// (Previously used a diameter of 0.032, i.e. metres, so it returned m/count.)
float Controller_c::getSpeedMMPerCount(){
  return PI * WHEEL_DIAMETER_MM / COUNTS_PER_REV;
}

// counts over elapsed_ms -> mm/s.
// (Previously took whole seconds as a long, which rounds 10 ms down to 0.)
float Controller_c::getSpeedMMPerSeconds(int delta_counts, float elapsed_ms){
  return elapsed_ms > 0 ? delta_counts * getSpeedMMPerCount() * 1000.0f / elapsed_ms : 0;
}

// counts over elapsed_ms -> m/s.
float Controller_c::getSpeedMPerSeconds(int delta_counts, float elapsed_ms){
  return getSpeedMMPerSeconds(delta_counts, elapsed_ms) / 1000.0f;
}

// 1 count = 2*pi / 358.3 rad of wheel rotation.
float Controller_c::getSpeedRadPerCount(){
  return TWO_PI / COUNTS_PER_REV;
}

// counts over elapsed_ms -> rad/s.
float Controller_c::getSpeedRadPerSeconds(int delta_counts, float elapsed_ms){
  return elapsed_ms > 0 ? delta_counts * getSpeedRadPerCount() * 1000.0f / elapsed_ms : 0;
}

// Ramps both motors up by 5 PWM every ~110 ms (11 calls) to MAX_PWM, then
// switches to "decrease": the command becomes -(MAX_PWM - pwm_all), i.e. a
// ramp in REVERSE from 0 towards -200, after which the motors stop and the
// signal resets.
void Controller_c::motorStartStopTest(Robot_c &robot, unsigned long now) {

  //
  pwm_count++;

  if (pwm_count > 10) {
    pwm_count = 0;

    if (speed_mode == SpeedMode::stopped) {
      pwm_all = 0;
    }
    if (speed_mode == SpeedMode::constant) {
      pwm_all += 0;
    }
    if (speed_mode == SpeedMode::decrease) {
      pwm_all = std::max<int>(0, pwm_all - 5);
    }
    if (speed_mode == SpeedMode::increase) {
      pwm_all = std::min<int>(MAX_PWM, pwm_all + 5);
    }

    if (pwm_all == 0 && speed_mode != SpeedMode::decrease && speed_mode != SpeedMode::increase) {
      speed_mode = SpeedMode::increase;
    } else if (pwm_all == MAX_PWM && speed_mode != SpeedMode::decrease) {
      speed_mode = SpeedMode::decrease;
    }
  }

  if (speed_mode == SpeedMode::decrease && pwm_all == 0) {
    robot.setMotorPWM(0, 0);
    setSignal(0);
    call_count = 0;
    speed_mode = SpeedMode::constant;

  } else {
    float pwm{ pwm_all };
    if (speed_mode == SpeedMode::decrease) {
      pwm = -(MAX_PWM - pwm_all);
    }
    robot.setMotorPWM(pwm, pwm);
  }


  // if(call_count>300){
  //   // set the motors off
  //   robot.setMotorPWM(0, 0);
  //   setSignal(0);
  //   call_count = 0;
  // }else{
  //   // Increase the count of how many times this
  //   // test function has been called.
  //   call_count++;

  //   // Set the motors on
  //   // robot.setMotorPWM(RECOVERY_LEFT_PWM, RECOVERY_RIGHT_PWM);
  //   robot.setMotorPWM(pwm_all, pwm_all);
  // }
  return;
}

// Measures the left wheel speed every speed_timer interval (100 ms) and prints
// "speed_mm_s,delta_counts,delta_ms" over USB serial.
// (Previously: counts/ms, a 7.2 s interval, and print(x, 3), which prints
// whole numbers in base 3.)
void Controller_c::measureWheelSpeed(Robot_c &robot, unsigned long now) {
  if (!speed_timer.isReady(now)) return;
  // STEP 1: Get the current snapshot of "now"
  int32_t current_count = robot.getLeftEncoderCount();
  unsigned long current_time = now;  // 'now' is passed into the function

  // First call: no previous snapshot yet, so just remember this one.
  if (last_time_ms == 0) {
    last_count_left = current_count;
    last_time_ms = current_time;
    speed_timer.resetTimer(now);
    return;
  }

  // STEP 2: Calculate the differences (Current - Past)
  int32_t delta_encoder = current_count - last_count_left;
  unsigned long delta_time = current_time - last_time_ms;

  // STEP 3: Calculate the Speed (Distance / Time), in mm/s
  speed_left = getSpeedMMPerSeconds(delta_encoder, (float)delta_time);

  // STEP 4: Save current values so they become the "past values" next time.
  last_count_left = current_count;
  last_time_ms = current_time;
  speed_timer.resetTimer(now); //reset speed timer

  // Report: speed in mm/s (2 decimal places), count change, time change in ms
  Serial.print(speed_left, 2);
  Serial.print(",");
  Serial.print(delta_encoder);
  Serial.print(",");
  Serial.print(delta_time);
  Serial.print("\n");
}
