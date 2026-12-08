#ifndef CONFIG_H
#define CONFIG_H

// Every tuning constant, grouped by behavior. What each mechanism does and
// why is explained in the README section named in each header.

// ---- Run --------------------------------------------------------------------
#define CONTROL_PERIOD_MS       20UL      // IR read + FSM/steering update
#define US_READ_MS              60UL      // ultrasonic read (the sensor's cycle)
#define RUN_TIME_MS             60000UL   // fans off after this

// ---- Calibration --------------------------------------------------------------
#define STEER_TRIM_DEG          -3.0f     // servo angle that drives straight
#define STEER_SERVO_SIGN        (+1.0f)   // +1: positive servo angle turns the nose right
#define STEER_YAW_SIGN          (+1.0f)   // +1: yaw increases turning left (CCW)
#define SERVO_MAX_DEG           80.0f     // mechanical limit either side of center
#define IMU_OFFSET_X_M          (-0.07f)  // IMU position ahead of the center of mass (m)
#define STEER_AY_LEFT_SIGN      (+1.0f)   // +1: the IMU's Y axis points left

// ---- Fans: per leg (README: Slope) -------------------------------------------
// Duty cycle in percent. Legs alternate uphill and downhill.
#define FSM_FIRST_LEG_WITH_SLOPE          0    // 1 = the first leg goes downhill
#define FSM_LIFT_AGAINST_SLOPE_PERCENT    90   // uphill leg
#define FSM_THRUST_AGAINST_SLOPE_PERCENT  58
#define FSM_LIFT_WITH_SLOPE_PERCENT       75   // downhill leg
#define FSM_THRUST_WITH_SLOPE_PERCENT     18
#define FSM_TURN_LIFT_PERCENT             75   // Rotate, after an uphill leg
#define FSM_TURN_THRUST_PERCENT           70
#define FSM_TURN_AFTER_DOWNHILL_LIFT_PERCENT    68   // Rotate, after a downhill leg
#define FSM_TURN_AFTER_DOWNHILL_THRUST_PERCENT  70
#define FSM_ADVANCE_THRUST_PERCENT        50   // Advance (uphill lift)

// ---- Sensors ------------------------------------------------------------------
#define IR_SAMPLES              5         // median of this many ADC reads (odd)
#define IR_EMA_ALPHA            0.3f      // moving average per read: higher = faster
#define IR_MIN_CM               8.0f      // shorter: too close, the sensor folds back
#define IR_MAX_CM               85.0f     // longer: open (no wall in range)
#define IR_CLOSE_CM             50.0f     // the wall beside the craft, not past it
#define IR_CLOSE_HYST_CM        5.0f      // IR balance starts under 45, stops over 55
#define US_MAX_CM               60        // farthest ultrasonic reading waited for
#define IMU_RATE_ALPHA          0.3f      // yaw-rate smoothing per 100 Hz sample

// ---- Going straight (README: Going straight) ----------------------------------
#define STEER_KP_IR             60.0f     // deg per unit of IR error
#define STEER_KD_IR             25.0f     // deg per unit/s of IR error
#define STEER_LAT_RATE_TAU_S    0.2f      // smoothing on that rate (s)
#define STEER_KD_YAW_RATE       0.30f     // deg per deg/s of yaw rate
#define STEER_KP_HEADING        1.0f      // deg per deg of heading error
#define STEER_MAX_DEG           45.0f     // servo limit going straight
#define STEER_IR_MAX_OFF_DEG    20.0f     // further off the leg: heading hold only

#define STEER_WALL_CM           25.0f     // wall follow: distance to keep
#define STEER_KP_WALL           1.5f      // deg per cm off STEER_WALL_CM
#define STEER_KD_WALL           1.0f      // deg per cm/s toward the wall
#define STEER_FAR_WALL_MAX_DEG  15.0f     // cap when following a far outer wall

#define STEER_ANCHOR_ERR        0.05f     // leg heading anchor: |IR error| under this,
#define STEER_ANCHOR_LAT_RATE   0.10f     //   IR error changing slower than this per s,
#define STEER_ANCHOR_YAW_RATE   10.0f     //   and turning slower than this (deg/s)
#define STEER_ANCHOR_MIN_MS     300UL     //   for this long
#define STEER_ANCHOR_TAU_S      1.0f      // how fast the anchor follows the yaw (s)
#define STEER_ANCHOR_MAX_DEG    15.0f     // max anchor offset from the gyro heading

// ---- Outer-wall hit (README: Going straight) ----------------------------------
#define STEER_HIT_IR_CM         12.0f     // outer IR at or under this...
#define STEER_HIT_JOLT_G        0.30f     // ...and a sideways jolt of this,
#define STEER_HIT_PAIR_MS       300UL     // ...within this of each other
#define STEER_HIT_ROTATE_DEG    45.0f     // counts from this far before Rotate ends
#define STEER_HIT_WINDOW_MS     4000UL    // ...until this far into the new leg
#define STEER_HIT_PUSH_CM       12.0f     // after a hit: push off walls closer than this

// ---- Finding the opening (README: Finding the opening) -------------------------
#define FSM_OPEN_SUM_CM         15.0f     // L + R rise over its average that means an opening
#define FSM_SUM_ALPHA           0.02f     // running average per tick (~1 s)
#define FSM_OPEN_MAX_OFF_DEG    30.0f     // ignore openings further off the leg
#define FSM_MOVE_MIN_MS         1500UL    // both walls in view this long first
#define FSM_CONFIRM_MS          40UL      // a condition must hold this long (2 ticks)

// ---- The U-turn (README: The U-turn) --------------------------------------------
#define FSM_BRAKE_MS            500UL     // Brake: fans off to land at the opening
#define FSM_ADVANCE_CM          20.0f     // Advance if the outer IR reads over this
#define FSM_ADVANCE_TIMEOUT_MS  3000UL

#define STEER_KP_TURN           1.5f      // deg per deg of heading error
#define STEER_KD_TURN           1.2f      // deg per deg/s of yaw rate
#define STEER_TURN_MAX_DEG      52.0f     // servo limit while turning
#define FSM_STOP_LEAD_DEG       10.0f     // cut the fans this early; the spin coasts on
#define FSM_TURN_DONE_DEG       15.0f     // or: this close to 180...
#define FSM_TURN_DONE_RATE      40.0f     // ...and turning slower than this (deg/s)
#define FSM_TURN_TIMEOUT_MS     5000UL
#define FSM_STOP_MS             400UL     // Stop: fans off so the next leg starts from rest

#define FSM_CROSS_CHECK_DEG     135.0f    // one outer IR check this far into the turn:
#define FSM_CROSS_CHECK_CM      48.0f     //   over this: short, Stop then Cross
#define FSM_EARLY_STOP_CM       50.0f     //   under this: near the outer wall, Stop now
#define FSM_CROSS_ANGLE_DEG     60.0f     // Cross: heading toward the outer wall
#define FSM_CROSS_DONE_CM       45.0f     // Cross: turn back at this outer IR reading
#define FSM_CROSS_TIMEOUT_MS    5000UL

// ---- Bars (README: Bars) --------------------------------------------------------
#define US_BAR_HEIGHT_CM        50        // ultrasonic at or under this: the overhead bar
#define FSM_UNDER_BAR_READINGS  2         // ...this many readings in a row
#define FSM_UNDER_BAR_MS        3500UL    // fans off under the bar
#define FSM_BAR_JOLT_G          0.40f     // backward jolt that means a floor bar
#define FSM_BAR_LIFT_PERCENT    100       // fans over a floor bar
#define FSM_BAR_THRUST_PERCENT  100
#define FSM_BAR_LIFT_MS         2000UL

#endif
