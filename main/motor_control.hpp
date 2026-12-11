#pragma once

#include <stdint.h>

class Display;
class MotorDriver;

namespace wallter::control {

struct Context {
    Display *display{};
    MotorDriver *motors{};
    int num_motors{};
    int master_motor_index{};

    uint32_t *target_ticks{};   // kept for calibration/logging only
    float *target_angles{};     // target angle in degrees for each index
    int max_angles{};
    uint32_t *target_idx{};

    // Usable target index range (inclusive). These are logical indexes into target_ticks.
    int min_target_idx{0};
    int max_target_idx{0};

    // Per-direction max speed (0 = use compile-time MASTER_MAX).
    uint8_t max_extend_speed{0};
    uint8_t max_retract_speed{0};
    // Minimum motor speed (0 = use compile-time MINSPEED).
    uint8_t min_speed{0};

    // Which end of travel homing drives to: false = fully extended, true = fully retracted.
    bool home_retracted{false};

    // DANGER: when set, encoder feedback is ignored. Every motor gets the same
    // command and nothing keeps them level; the angle is the only feedback.
    bool ignore_motor_feedback{false};
};

void init(const Context &ctx);

// Motion/command state
void set_command(int cmd);
int command();

// Core periodic work
void iterate();
void print_state(uint32_t print_rate_ms);
void error_check_motor_positions();

// Homing sequence used by startup & calibration
void run_homing_blocking(uint32_t timeout_ms);

// Button-driven target selection logic (expects edge-like events)
void handle_buttons(bool extend_event, bool retract_event);

// Updates usable angle limits at runtime.
void update_limits(int min_target_idx, int max_target_idx);

// Updates per-direction max speeds at runtime (0 = compile-time default).
void update_speeds(uint8_t extend_speed, uint8_t retract_speed, uint8_t min_speed);

// Helpers used by the UI loop
uint8_t compute_progress_percent(int32_t current_pos, int32_t start_pos, int32_t target_pos);
int32_t master_position();
int32_t progress_start_ticks();
float master_angle_deg();
float progress_start_angle_deg();

// Resets used during setup/self-test
void reset_tick_counters(uint32_t m, bool all);
void reset_motor_positions();
void reset_idle_timer();

// Selects which end of travel homing drives to. Takes effect on the next homing run.
void set_home_retracted(bool retracted);
// Direction of the current (or most recent) homing run: true = retracting.
bool homing_retracts();

// After a start without homing the target index does not describe where the
// wall is. Call this so the next button press from standstill picks the first
// target above/below the measured angle instead of stepping the index.
void select_next_target_from_angle();

// Manual drive: run all motors out (dir > 0) or in (dir < 0) with the same
// command, ignoring the encoders and the angle targets. Must be called again
// at least every kJogHoldMs or the motors stop (dead-man). Ignored while
// levelling, and unavailable in the 25 degree profile.
void jog(int dir);

// DANGER: disables encoder-based synchronisation between motors.
void set_ignore_motor_feedback(bool ignore);

// Fatal error handler (never returns)
void panicf(const char *fmt, ...);

} // namespace wallter::control
