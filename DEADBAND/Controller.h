#ifndef CONTROLLER_H
#define CONTROLLER_H

#include "Robot.h"
#include "RobotWifiAP.h"
#include "TaskTimer.h"
#include "OdometryModel.h"
#include <algorithm>   // std::max / std::min (reference functions)

/** @brief Ramp direction used by the reference motorStartStopTest(). */
enum class SpeedMode {
  increase, decrease, constant, stopped
};

/**
 * @brief Supplies the nominal line-following controller for the StampC3 example.
 *
 * Controller_c owns the controller state, while Robot_c owns the latest hardware
 * snapshot and RobotWifiAP_c owns optional telemetry transport. Students may read
 * or replace this controller, but should treat its constants as a demonstrator
 * baseline rather than a calibration of every physical robot.
 */
class Controller_c {
  
  public:
    /** @brief Editable local encoder-to-pose model; inspect odometry.pose.
     * @note Controller mode resets do not reset this estimate. Use
     * odometry.reset(...) explicitly to start a new physical trial.
     */
    OdometryModel_c odometry;

    /** @brief Fastest interval between controller and I2C acquisition cycles. */
    static const unsigned long UPDATE_INTERVAL_MS = 10;
    /** @brief Interval between telemetry records in milliseconds. */
    static const unsigned long TELEMETRY_INTERVAL_MS = 50;
    /** @brief Maximum line-search duration before the controller stops. */
    static const unsigned long RECOVERY_TIMEOUT_MS = 5000;
    /** @brief Surface-reading threshold used to decide whether a line is present. */
    static const uint16_t LINE_THRESHOLD = 1400;
    /** @brief Nominal forward PWM bias for line following. */
    static constexpr float BASE_PWM = 45.0f;
    /** @brief Proportional gain applied to the DN2-minus-DN4 surface error. */
    static constexpr float LINE_FOLLOW_GAIN = 0.01f;
    /** @brief Left PWM used during the one-direction line-search rotation. */
    static constexpr float RECOVERY_LEFT_PWM = -35.0f;
    /** @brief Right PWM used during the one-direction line-search rotation. */
    static constexpr float RECOVERY_RIGHT_PWM = 35.0f;

    // --- Deadband experiment state ---
    // A sequence of tests (see DB_TESTS in Controller.cpp). Each test is one
    // motor configuration in one case (upside down / on the ground), and is
    // started by a button press. Each test does a coarse sweep to locate the
    // onset of motion, then a fine sweep (step 1) across that region.
    int  db_state;            // DB_ST_* state of the experiment
    int  db_test;             // index of the current test in DB_TESTS
    int  db_stage;            // 0 = coarse sweep, 1 = fine sweep
    int  db_pwm;              // PWM magnitude currently being tested
    int  db_run;              // trial run at this PWM, 1..(trials x configs)
    int  db_sample;           // sample within the current trial
    int  db_cfg;              // configuration (1..8) of the current trial
    int  db_lcmd, db_rcmd;    // signed PWM sent to each motor this trial
    unsigned long db_trial_start_ms;  // when the current trial's PWM was applied
    int32_t db_rest_l, db_rest_r;     // counts seen during rest (stillness check)
    int32_t db_mid_l, db_mid_r;       // counts halfway through the trial
    // Per [config slot a/b][wheel L/R]:
    int  db_moves[2][2];      // trials judged moving at the current PWM
    int  db_lo[2][2];         // coarse: highest PWM where no trial moved
    int  db_hi[2][2];         // coarse: first PWM where every trial moved (-1 = not yet)
    int  db_fine_lo, db_fine_hi;
    bool db_btn_armed;        // button released since entering the wait state
    bool db_flash_on;         // flashing-yellow phase
    bool db_header_sent;
    uint8_t db_led_r, db_led_g, db_led_b;  // last LED colour sent

    // Timers (all driven with the controller's `now`).
    TaskTimer_c db_delay_timer;    // hands-off delay after a button press
    TaskTimer_c db_rest_timer;     // minimum rest between trials
    TaskTimer_c db_still_timer;    // restarted whenever an encoder changes during rest
    TaskTimer_c db_sample_timer;   // sample interval during a trial
    TaskTimer_c db_btn_timer;      // button must be released this long to re-arm
    TaskTimer_c db_flash_timer;    // flashing-yellow toggle

    void dbEnterWait(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);
    void dbBeginTest(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);
    void dbStartTrial(Robot_c &robot, unsigned long now);
    void dbEndOfPwm(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);
    void dbEndOfTest(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);
    void dbLED(Robot_c &robot, uint8_t r, uint8_t g, uint8_t b);
    void dbReport(RobotWifiAP_c &server, const char *line);
    /** @brief Shows the waiting colour before the first button press. */
    void dbIndicateWaiting(Robot_c &robot);
    void testDeadband(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);


    // Rastering
    static constexpr int   RASTER_ROWS = 6;
    static constexpr float RASTER_LENGTH_MM = 300.0f;   // length of each pass
    static constexpr float RASTER_LANE_MM = 30.0f;      // lane spacing, <= sensor array width

    // State IDs
    static constexpr int R_INIT = 0, R_FORWARD = 1, R_TURN_A = 2, R_SHIFT = 3, R_TURN_B = 4, R_DONE = 5;

    float  last_error = 0;
    int8_t last_side  = 1;                       // +1 = line last seen on left
    static constexpr float PIVOT_PWM = 25.0f;    // tune

    // Rastering
    int  raster_state;       // which phase of the sweep we are in
    int  raster_row;         // current row index
    uint32_t last_surface_ts;   // to avoid logging cached readings twice

    /** @brief Creates a controller in its waiting state. */
    Controller_c();

    /** @brief Clears signal and mode state, returning the controller to waiting.
     * @note This does not reset the task timers or the local odometry estimate.
     * It sends no motor command: returning to waiting does not stop the motors.
     * Send robot.setMotorPWM(0, 0) separately and check the command result.
     */
    void reset();

    /**
     * @brief Returns whether the controller has received its start signal.
     * @return Zero while waiting; one after the button or caller starts it.
     */
    uint8_t getSignal() const;

    /**
     * @brief Starts the controller or resets it to waiting.
     * @param requested_signal Zero resets to waiting without sending a motor stop;
     * a non-zero value starts line following only if the current signal is zero.
     * @note The signal remains one after a line-search timeout. Reset to zero
     * before requesting another start; a repeated non-zero value has no effect.
     */
    void setSignal(uint8_t requested_signal);

    /**
     * @brief Runs one time-controlled acquisition, control, and telemetry cycle.
     * @param robot Hardware-facing interface and cached measurement snapshot.
     * @param server Optional WiFi/TCP telemetry transport.
     * @note Each accepted update cycle attempts to refresh sensors, encoders,
     * and the middleware pose. Failed reads retain their previous cached values;
     * local odometry is updated only after a successful encoder read. The method
     * returns early between update intervals.
     */
    void update(Robot_c &robot, RobotWifiAP_c &server);
    void printTest(Robot_c &robot);

    // Rastering
    void testRaster(Robot_c &robot, RobotWifiAP_c &server, unsigned long now);
    void logRasterSample(Robot_c &robot, RobotWifiAP_c &server);

  private:
    /** @brief Internal modes used by the nominal line-following demonstration. */
    enum Mode {
      WAITING,
      FOLLOWING_LINE,
      SEARCHING_FOR_LINE,
      STOPPED
    };

    uint8_t signal;
    Mode mode;
    TaskTimer_c update_timer;
    TaskTimer_c print_test_timer{TaskTimer_c(3000)};
    TaskTimer_c telemetry_timer;
    unsigned long recovery_start_ms;

    /** @brief Returns whether cached DN3 is at or above LINE_THRESHOLD. */
    bool lineDetected(const Robot_c &robot) const;
    bool pathDetected(const Robot_c &robot) const;

    /** @brief Applies the nominal controller behaviour for the current mode. */
    void runLineFollower(Robot_c &robot, unsigned long now);
    void runPathFollower(Robot_c &robot, unsigned long now);

    /**
     * @brief Sends the current controller and robot snapshot as one CSV record.
     * @note Controller.cpp writes these 14 columns, in order: timestamp_ms,
     * x, y, theta, left_pwm, right_pwm, left_count, right_count,
     * DN1, DN2, DN3, DN4, DN5, signal. These labels are not sent as a header.
     * x and y are in mm and theta is in radians, from the local Euler estimate,
     * not robot.pose from I2C. PWM values are cached requests, not measured output.
     * The timestamp is the controller-cycle start time; it does not guarantee
     * that every cached reading was successfully refreshed in that cycle.
     */
    void publishTelemetry(Robot_c &robot, RobotWifiAP_c &server, unsigned long timestamp_ms);

    // =====================================================================
    // REFERENCE ONLY (restored from an earlier version of this project,
    // the earlier exercise code). These are NOT called from update(), so they
    // do not affect the deadband experiment. To use one, call it from
    // update() in place of testDeadband(robot, server, now).
    // =====================================================================
    TaskTimer_c speed_timer{TaskTimer_c(100)};   // speed window: 100 ms (1 count = 2.8 mm/s)
    int call_count{0};
    int pwm_count{0};
    SpeedMode speed_mode{SpeedMode::constant};
    float pwm_all{0.0f};
    unsigned long last_time_ms{0};
    int32_t last_count_left{0};
    float speed_left{0};          // left wheel speed in mm/s
    static constexpr float MAX_PWM = 200.0f;
    static constexpr float WHEEL_DIAMETER_MM = 32.0f;   // 16 mm radius
    static constexpr float COUNTS_PER_REV = 358.3f;     // encoder counts per wheel revolution

    /** @brief Wheel travel per encoder count, in mm (about 0.281). */
    float getSpeedMMPerCount();
    /** @brief Wheel speed in mm/s from a count change over elapsed_ms milliseconds. */
    float getSpeedMMPerSeconds(int delta_counts, float elapsed_ms);
    /** @brief Wheel speed in m/s from a count change over elapsed_ms milliseconds. */
    float getSpeedMPerSeconds(int delta_counts, float elapsed_ms);
    /** @brief Wheel rotation per encoder count, in radians. */
    float getSpeedRadPerCount();
    /** @brief Wheel speed in rad/s from a count change over elapsed_ms milliseconds. */
    float getSpeedRadPerSeconds(int delta_counts, float elapsed_ms);
    /** @brief Ramps both motors 0 -> 200 PWM, then ramps in reverse, then stops. */
    void motorStartStopTest(Robot_c &robot, unsigned long now);
    /** @brief Prints left wheel speed (mm/s), count change and dt every 100 ms. */
    void measureWheelSpeed(Robot_c &robot, unsigned long now);
};

#endif
