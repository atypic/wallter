#include "motor_control.hpp"

#include "app_config.hpp"

#include "accel.hpp"
#include "commands.hpp"
#include "display.hpp"
#include "motordriver.hpp"
#include "buttons.hpp"
#include "inputs.hpp"
#include "travel_limit.hpp"

#include "esp_log.h"
#include "esp_timer.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

namespace wallter::control {

static const char *TAG = "motor_ctl";

static Context g_ctx;

static int g_current_cmd = wallter::CMD_STOP;
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
static bool g_angle_sample_valid = false;
#endif
static bool g_accel_phase = false;
static uint64_t g_delta_acc_ms = 0;

static int32_t g_progress_start_ticks = 0;
static float g_progress_start_angle_deg = 0.0f;
static uint64_t g_last_error_check_ms = 0;
static uint64_t g_last_print_ms = 0;
static uint64_t g_last_command_change_ms = 0;
static int g_consecutive_stall[NUM_MOTORS] = {0};
static int32_t g_last_steps_in[NUM_MOTORS] = {0};
static int32_t g_last_steps_out[NUM_MOTORS] = {0};

// Cross-coupled position sync (level-keeping): both motors are capped at the
// configured speed and only ever slowed. Whichever motor is ahead is throttled
// toward the lagging one; nothing is ever driven faster than the cap, so the
// retract brownout limit is respected. Slew limiting keeps PWM changes gentle
// so the near-instant actuators don't get harsh step commands.
static constexpr int32_t kSyncGain          = 4;   // PWM reduction per tick of lead
static constexpr int32_t kSyncDeadbandTicks = 4;   // ignore small mismatches
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
static constexpr int32_t kSlewPerIter       = 1;   // PWM change per 20 ms loop
#else
static constexpr int32_t kSlewPerIter       = 12;  // max |PWM| change per iteration
#endif
static int32_t g_applied_speed[NUM_MOTORS]  = {0}; // last commanded signed speed


// Follow safety: only let follower motors move once the master has produced
// at least one encoder edge in the current command.
static bool g_master_moved_since_cmd = false;
static uint32_t g_master_last_si = 0;
static uint32_t g_master_last_so = 0;

// Homing completion tracking.
// Normally encoder-based: each motor is driven toward the configured home end
// until its encoder has produced no ticks for kHomeStallMs, then that motor is
// stopped; homing is complete when every motor has stalled. The angle is not
// consulted. Only when motor feedback is ignored (DANGER setting) does homing
// fall back to the angle: drive until it has been stable (within
// kHomeAngleStableDeg) for kHomeStableMs. A small minimum runtime prevents
// instant completion before the motors have had a chance to start moving.
static uint64_t g_home_start_ms = 0;
static uint64_t g_home_stable_since_ms = 0;
static float    g_home_stable_anchor_deg = 0.0f;
static bool     g_homing_retracts = false;  // direction latched when homing starts
static bool     g_home_by_encoders = true;  // completion method latched when homing starts
static bool     g_home_motor_done[NUM_MOTORS] = {false};

// Set after a start without homing: the next move from standstill chooses its
// target from the measured angle. A target this close counts as already reached.
static bool g_pick_target_from_angle = false;
static constexpr float kAtTargetToleranceDeg = 1.0f;

// Manual drive dead-man: motors stop unless jog() is called again within this time.
static constexpr uint32_t kJogHoldMs = 700;
static uint64_t g_jog_deadline_ms = 0;

static inline bool is_jog(int cmd) {
    return cmd == wallter::CMD_JOG_OUT || cmd == wallter::CMD_JOG_IN;
}

static constexpr uint32_t kHomeMinRuntimeMs   = 500;     // ignore the first 0.5 s
static constexpr uint32_t kHomeStableMs       = 5000;    // 5 s of "no movement"
static constexpr float    kHomeAngleStableDeg = 0.5f;    // tolerance window (°)
static constexpr uint32_t kHomeStallMs        = 800;     // no encoder ticks for this long = at the stop

// Approach taper: within kApproachWindowDeg of the target, scale speed linearly
// from the configured max down to kCreepSpeed so the platform creeps onto the
// target angle and lands dead-on instead of overshooting.
static constexpr float    kApproachWindowDeg = 1.0f;
static constexpr uint32_t kCreepSpeed        = 150;

static inline uint64_t now_ms() {
    return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

static inline bool throttle(uint64_t &last_ms, uint32_t period_ms) {
    uint64_t n = now_ms();
    if (last_ms == 0) {
        last_ms = n;
        return true;
    }
    if ((n - last_ms) < (uint64_t)period_ms) {
        return false;
    }
    last_ms = n;
    return true;
}

static void reset_home_tracking() {
    // Latch the direction for this homing run so a settings change cannot reverse it mid-run.
    g_homing_retracts = g_ctx.home_retracted;
    g_home_by_encoders = !g_ctx.ignore_motor_feedback;
    for (int m = 0; m < NUM_MOTORS; ++m) g_home_motor_done[m] = false;
    uint64_t n = now_ms();
    g_home_start_ms = n;
    g_home_stable_since_ms = n;
    g_home_stable_anchor_deg = wallter::accel::read_angle_deg();
}

void reset_idle_timer() {
    for (int i = 0; i < g_ctx.num_motors; ++i) {
        g_ctx.motors[i].resetIdle();
    }
}

void reset_tick_counters(uint32_t m, bool all) {
    (void)m;
    wallter::inputs::reset_encoder_counts();
    if (all) {
        for (int j = 0; j < g_ctx.num_motors; j++) {
            g_ctx.motors[j].resetSteps(true);
        }
    } else if ((int)m < g_ctx.num_motors) {
        g_ctx.motors[m].resetSteps(true);
    }
}

void reset_motor_positions() {
    for (int i = 0; i < g_ctx.num_motors; i++) {
        g_ctx.motors[i].setPosition(0);
    }
}

uint8_t compute_progress_percent(int32_t current_pos, int32_t start_pos, int32_t target_pos) {
    if (target_pos == start_pos) {
        return 100;
    }
    int64_t num = (int64_t)current_pos - (int64_t)start_pos;
    int64_t den = (int64_t)target_pos - (int64_t)start_pos;
    if (den == 0) {
        return 0;
    }
    if ((den > 0 && current_pos >= target_pos) || (den < 0 && current_pos <= target_pos)) {
        return 100;
    }
    int32_t pct = (int32_t)((num * 100 + (den > 0 ? den / 2 : -den / 2)) / den);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return (uint8_t)pct;
}

void panicf(const char *fmt, ...) {
    char buf[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    for (int i = 0; i < g_ctx.num_motors; i++) {
        g_ctx.motors[i].setSpeed(0);
    }

    // Use the manual view buffer so the message survives periodic LCD reinits.
    g_ctx.display->update_manual_view_raw("PANIC:", buf);
    g_ctx.display->set_view(LCD_MANUAL_VIEW);

    uint64_t end_ms = now_ms() + 2000ULL;
    while (now_ms() < end_ms) {
        g_ctx.display->refresh();
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGE(TAG, "panic: %s", buf);
    while (1) {
        g_ctx.display->refresh();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void init(const Context &ctx) {
    g_ctx = ctx;

    // Sanitize limits.
    if (g_ctx.min_target_idx < 0) g_ctx.min_target_idx = 0;
    if (g_ctx.max_target_idx <= 0 || g_ctx.max_target_idx >= g_ctx.max_angles) {
        g_ctx.max_target_idx = g_ctx.max_angles - 1;
    }
    if (g_ctx.min_target_idx > g_ctx.max_target_idx) {
        g_ctx.min_target_idx = 0;
        g_ctx.max_target_idx = g_ctx.max_angles - 1;
    }

    // Baselines for stall detection.
    for (int i = 0; i < g_ctx.num_motors; ++i) {
        g_consecutive_stall[i] = 0;
        g_last_steps_in[i] = g_ctx.motors[i].getStepsIn();
        g_last_steps_out[i] = g_ctx.motors[i].getStepsOut();
    }

    g_master_last_si = g_ctx.motors[g_ctx.master_motor_index].getStepsIn();
    g_master_last_so = g_ctx.motors[g_ctx.master_motor_index].getStepsOut();
    g_master_moved_since_cmd = false;

    g_current_cmd = wallter::CMD_STOP;
    g_accel_phase = false;
    g_delta_acc_ms = 0;
    g_progress_start_ticks = g_ctx.motors[g_ctx.master_motor_index].getPosition();
    g_progress_start_angle_deg = wallter::accel::read_angle_deg();
    g_last_command_change_ms = now_ms();

}

int command() {
    return g_current_cmd;
}

int32_t master_position() {
    return g_ctx.motors[g_ctx.master_motor_index].getPosition();
}

int32_t progress_start_ticks() {
    return g_progress_start_ticks;
}

float master_angle_deg() {
    return wallter::accel::read_angle_deg();
}

float progress_start_angle_deg() {
    return g_progress_start_angle_deg;
}

void set_command(int cmd) {
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
    if (cmd == wallter::CMD_HOME) return;
    if (cmd == wallter::CMD_STOP) {
        for (int m = 0; m < g_ctx.num_motors; ++m) {
            g_ctx.motors[m].setSpeed(0);
            g_applied_speed[m] = 0;
        }
    }
#endif
    if (g_current_cmd == cmd) {
        return;
    }

    g_current_cmd = cmd;
    g_last_command_change_ms = now_ms();

    g_ctx.display->refresh();

    if (cmd == wallter::CMD_HOME) {
        reset_home_tracking();
        // Homing ends at a known target, so the index is meaningful again.
        g_pick_target_from_angle = false;
        // Force homing view while homing.
        g_ctx.display->update_homing_view();
        g_ctx.display->set_view(LCD_HOMING_VIEW);
    }

    if (is_jog(cmd)) {
        // After manual drive the target index no longer says where the wall is.
        g_pick_target_from_angle = true;
    }

    if (cmd == wallter::CMD_EXTEND || cmd == wallter::CMD_RETRACT || cmd == wallter::CMD_HOME || is_jog(cmd)) {
        g_ctx.display->set_refresh_rate(1.0f);
        reset_idle_timer();
        for (int i = 0; i < g_ctx.num_motors; ++i) {
            g_ctx.motors[i].resetIdle();
        }
        for (int j = 0; j < g_ctx.num_motors; ++j) {
            g_ctx.motors[j].resetSteps(true);
        }
        for (int j = 0; j < g_ctx.num_motors; ++j) {
            g_applied_speed[j] = 0;
            if (j != g_ctx.master_motor_index) g_ctx.motors[j].pidReset();
        }
        g_master_last_si = g_ctx.motors[g_ctx.master_motor_index].getStepsIn();
        g_master_last_so = g_ctx.motors[g_ctx.master_motor_index].getStepsOut();
        g_master_moved_since_cmd = false;
        g_progress_start_ticks = g_ctx.motors[g_ctx.master_motor_index].getPosition();
        g_progress_start_angle_deg = wallter::accel::read_angle_deg();

        if (cmd == wallter::CMD_HOME) {
            // Baseline homing completion detection after step counters are reset.
            reset_home_tracking();
        }
    } else if (cmd == wallter::CMD_STOP) {
        // Keep the LCD reasonably responsive even when stopped.
        // A very slow refresh here can leave the display showing "Homing..." for a long time
        // after motors stop.
        g_ctx.display->set_refresh_rate(1.0f);
        g_progress_start_ticks = g_ctx.motors[g_ctx.master_motor_index].getPosition();
        g_progress_start_angle_deg = wallter::accel::read_angle_deg();
        for (int i = 0; i < g_ctx.num_motors; ++i) {
            g_ctx.motors[i].resetIdle();
        }
        g_master_moved_since_cmd = false;
    }
}

static int32_t get_master_motor_speed() {
    float target_deg = g_ctx.target_angles[*g_ctx.target_idx];

    // v2.0.7: direct-drive. Use the configured max speed verbatim — no
    // acceleration ramp, no follower headroom subtraction.
    uint32_t max_speed = (uint32_t)MAXSPEED;
    const bool homing_out = (g_current_cmd == wallter::CMD_HOME) && !g_homing_retracts;
    if (g_current_cmd == wallter::CMD_EXTEND || g_current_cmd == wallter::CMD_JOG_OUT || homing_out) {
        if (g_ctx.max_extend_speed > 0) max_speed = (uint32_t)g_ctx.max_extend_speed;
    } else if (g_current_cmd == wallter::CMD_RETRACT || g_current_cmd == wallter::CMD_JOG_IN ||
               g_current_cmd == wallter::CMD_HOME) {
        if (g_ctx.max_retract_speed > 0) max_speed = (uint32_t)g_ctx.max_retract_speed;
    }

    g_accel_phase = false;
    uint32_t return_speed = (g_current_cmd == wallter::CMD_STOP) ? 0U : max_speed;

    bool target_reached = false;
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
    float current_deg = wallter::accel::last_sample().calibrated_deg;
#else
    float current_deg = wallter::accel::read_angle_deg();
#endif

    if (is_jog(g_current_cmd)) {
        // Manual drive has no target; it runs until released or the dead-man expires.
        if (now_ms() > g_jog_deadline_ms) {
            ESP_LOGI(TAG, "Manual drive released; stopping");
            set_command(wallter::CMD_STOP);
            return 0;
        }
        return (g_current_cmd == wallter::CMD_JOG_IN) ? -(int32_t)return_speed : (int32_t)return_speed;
    }

    if (g_current_cmd == wallter::CMD_HOME) {
        uint64_t n = now_ms();

        bool home_complete = false;
        if (g_home_by_encoders) {
            // Encoder-based completion: a motor whose encoder has been silent
            // for kHomeStallMs is assumed to be at its stop. iterate() cuts
            // the drive to each motor as it finishes.
            bool all_done = true;
            const bool armed = (n - g_home_start_ms) >= (uint64_t)kHomeMinRuntimeMs;
            for (int m = 0; m < g_ctx.num_motors; ++m) {
                if (armed && !g_home_motor_done[m] &&
                    g_ctx.motors[m].getIdleDurationMs() >= kHomeStallMs) {
                    g_home_motor_done[m] = true;
                    ESP_LOGI(TAG, "Homing: motor %d stopped moving after %llu ms; assuming it is home",
                             m, (unsigned long long)(n - g_home_start_ms));
                }
                all_done = all_done && g_home_motor_done[m];
            }
            if (all_done) {
                ESP_LOGI(TAG, "Home complete (fully %s) by encoder stall after %llu ms, angle=%.2f",
                         g_homing_retracts ? "retracted" : "extended",
                         (unsigned long long)(n - g_home_start_ms), (double)current_deg);
                home_complete = true;
            }
        } else {
            // Angle-based completion (motor feedback ignored): keep driving until
            // the accelerometer angle has stayed within +/- kHomeAngleStableDeg of
            // an anchor for kHomeStableMs. The anchor is re-armed any time the
            // angle drifts outside the window.
            float fabs_diff = current_deg - g_home_stable_anchor_deg;
            if (fabs_diff < 0.0f) fabs_diff = -fabs_diff;
            if (fabs_diff > kHomeAngleStableDeg) {
                g_home_stable_anchor_deg = current_deg;
                g_home_stable_since_ms = n;
            }
            if ((n - g_home_start_ms) >= (uint64_t)kHomeMinRuntimeMs &&
                (n - g_home_stable_since_ms) >= (uint64_t)kHomeStableMs) {
                ESP_LOGI(TAG, "Home complete (fully %s) by angle stability: angle=%.2f anchor=%.2f stable_for=%llu ms",
                         g_homing_retracts ? "retracted" : "extended", (double)current_deg, (double)g_home_stable_anchor_deg,
                         (unsigned long long)(n - g_home_stable_since_ms));
                home_complete = true;
            }
        }

        if (home_complete) {
            reset_tick_counters(0, true);
            reset_motor_positions();
            g_ctx.display->set_next_view(LCD_TARGET_VIEW);
            g_ctx.display->set_view(LCD_TARGET_VIEW);
            target_reached = true;
        }
    } else if (g_current_cmd == wallter::CMD_RETRACT) {
        if (current_deg <= target_deg) {
            target_reached = true;
        }
    } else if (g_current_cmd == wallter::CMD_EXTEND) {
        if (current_deg >= target_deg) {
            ESP_LOGI(TAG, "Target reached angle=%.1f target=%.1f", (double)current_deg, (double)target_deg);
            target_reached = true;
        }
    }

    // Creep onto the target: taper speed within the approach window so we land
    // accurately. Homing has no angle target, so it is excluded.
    if (!target_reached &&
        (g_current_cmd == wallter::CMD_EXTEND || g_current_cmd == wallter::CMD_RETRACT)) {
        float dist = target_deg - current_deg;
        if (dist < 0.0f) dist = -dist;
        if (dist < kApproachWindowDeg) {
            float frac = dist / kApproachWindowDeg; // 0 at target, 1 at window edge
            uint32_t creep = (kCreepSpeed < return_speed) ? kCreepSpeed : return_speed;
            return_speed = creep + (uint32_t)((float)(return_speed - creep) * frac);
        }
    }

    if (target_reached) {
        return_speed = 0;
        ESP_LOGI(TAG, "Stopping motors as target reached");
        set_command(wallter::CMD_STOP);
        g_accel_phase = false;
    }

    if (g_current_cmd == wallter::CMD_RETRACT) {
        return -(int32_t)return_speed;
    }
    if (g_current_cmd == wallter::CMD_HOME) {
        // Homing drives into the configured end stop.
        return g_homing_retracts ? -(int32_t)return_speed : (int32_t)return_speed;
    }
    return (int32_t)return_speed;
}

void iterate() {
    // Update accelerometer filter once per iteration before any angle reads.
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
    g_angle_sample_valid = wallter::accel::update();
    auto sample = wallter::accel::last_sample();
    if (g_current_cmd != wallter::CMD_STOP &&
        (!g_angle_sample_valid || !wallter::travel_limit::allows_motion(sample.sensor_deg, sample.calibrated_deg))) {
        set_command(wallter::CMD_STOP);
        ESP_LOGW(TAG, "Motion stopped by angle limit: valid=%d sensor=%.2f calibrated=%.2f",
                 (int)g_angle_sample_valid, (double)sample.sensor_deg, (double)sample.calibrated_deg);
    }
#else
    wallter::accel::update();
#endif

    // Pull PCNT hardware counts into MotorDriver step/position counters.
    wallter::inputs::poll_encoder_counts();

    // Update master movement latch from encoder steps.
    {
        uint32_t si = g_ctx.motors[g_ctx.master_motor_index].getStepsIn();
        uint32_t so = g_ctx.motors[g_ctx.master_motor_index].getStepsOut();
        if (si != g_master_last_si || so != g_master_last_so) {
            g_master_moved_since_cmd = true;
            g_master_last_si = si;
            g_master_last_so = so;
        }
    }

    // Compute master speed (handles target detection + STOP transitions).
    int32_t master_speed = get_master_motor_speed();

    // STOP / target-reached: cut immediately, no slewing.
    if (master_speed == 0) {
        for (int m = 0; m < g_ctx.num_motors; ++m) {
            g_ctx.motors[m].setSpeed(0);
            g_applied_speed[m] = 0;
        }
        return;
    }

    const int32_t dir = (master_speed < 0) ? -1 : 1;
    const int32_t cap = (master_speed < 0) ? -master_speed : master_speed;
    const bool reverse = (dir < 0);

    // Homing drives straight into the hard stop; sync would stall it. With
    // encoder-based homing each motor is cut as soon as it has stalled.
    if (g_current_cmd == wallter::CMD_HOME) {
        for (int m = 0; m < g_ctx.num_motors; ++m) {
            int32_t spd = (g_home_by_encoders && g_home_motor_done[m]) ? 0 : master_speed;
            g_ctx.motors[m].setSpeed(spd);
            g_applied_speed[m] = spd;
        }
        return;
    }

    // Manual drive: same direct command to every motor, encoders ignored.
    if (is_jog(g_current_cmd)) {
        for (int m = 0; m < g_ctx.num_motors; ++m) {
            g_ctx.motors[m].setSpeed(master_speed);
            g_applied_speed[m] = master_speed;
        }
        return;
    }

    auto progress = [&](int m) -> int32_t {
        return (int32_t)(reverse ? g_ctx.motors[m].getStepsIn()
                                 : g_ctx.motors[m].getStepsOut());
    };
    auto reduce = [&](int32_t lead) -> int32_t {
        if (lead <= kSyncDeadbandTicks) return 0;
        int32_t r = kSyncGain * (lead - kSyncDeadbandTicks);
        return (r > cap) ? cap : r;
    };
    auto apply = [&](int m, int32_t target_mag) {
        int32_t target = dir * target_mag;
        int32_t d = target - g_applied_speed[m];
        if (d > kSlewPerIter) d = kSlewPerIter;
        else if (d < -kSlewPerIter) d = -kSlewPerIter;
        int32_t next = g_applied_speed[m] + d;
        g_ctx.motors[m].setSpeed(next);
        g_applied_speed[m] = next;
    };

    // DANGER mode: encoder feedback is ignored, so there is no level-keeping.
    // All motors get the same slew-limited command; only the angle stops the move.
    if (g_ctx.ignore_motor_feedback) {
        for (int m = 0; m < g_ctx.num_motors; ++m) apply(m, cap);
        return;
    }

    const int32_t master_prog = progress(g_ctx.master_motor_index);

    // Master is slowed by the worst follower lag so it waits for a trailing motor.
    int32_t worst_lag = 0;
    for (int m = 0; m < g_ctx.num_motors; ++m) {
        if (m == g_ctx.master_motor_index) continue;
        int32_t lag = master_prog - progress(m);
        if (lag > worst_lag) worst_lag = lag;
    }
    apply(g_ctx.master_motor_index, cap - reduce(worst_lag));

    // Each follower is slowed by how far it leads the master.
    for (int m = 0; m < g_ctx.num_motors; ++m) {
        if (m == g_ctx.master_motor_index) continue;
        int32_t lead = progress(m) - master_prog;
        apply(m, cap - reduce(lead));
    }
}

void run_homing_blocking(uint32_t timeout_ms) {
    g_ctx.display->update_homing_view();
    g_ctx.display->set_view(LCD_HOMING_VIEW);
    g_ctx.display->trigger_refresh();

    reset_idle_timer();
    set_command(wallter::CMD_HOME);

    (void)timeout_ms;
    while (g_current_cmd != wallter::CMD_STOP) {
        iterate();
        g_ctx.display->refresh();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void print_state(uint32_t print_rate_ms) {
    if (g_current_cmd == wallter::CMD_STOP) {
        return;
    }
    if (!throttle(g_last_print_ms, print_rate_ms)) {
        return;
    }

    static uint32_t last_si0 = 0, last_si1 = 0;
    static uint32_t last_so0 = 0, last_so1 = 0;

    uint32_t tgt = g_ctx.target_ticks[*g_ctx.target_idx];
    int32_t pos0 = g_ctx.motors[0].getPosition();
    int32_t pos1 = g_ctx.motors[1].getPosition();
    uint32_t so0 = g_ctx.motors[0].getStepsOut();
    uint32_t so1 = g_ctx.motors[1].getStepsOut();
    uint32_t si0 = g_ctx.motors[0].getStepsIn();
    uint32_t si1 = g_ctx.motors[1].getStepsIn();
    uint32_t idle0 = g_ctx.motors[0].getIdleDurationMs();
    uint32_t idle1 = g_ctx.motors[1].getIdleDurationMs();
    int32_t spd0 = g_ctx.motors[0].getSpeed();
    int32_t spd1 = g_ctx.motors[1].getSpeed();
    MotorDirection dir0 = g_ctx.motors[0].getDirection();
    MotorDirection dir1 = g_ctx.motors[1].getDirection();

    // Detect "both directions at once" within a single print window.
    // This should never happen if direction classification is stable.
    uint32_t dsi0 = (si0 >= last_si0) ? (si0 - last_si0) : 0;
    uint32_t dso0 = (so0 >= last_so0) ? (so0 - last_so0) : 0;
    uint32_t dsi1 = (si1 >= last_si1) ? (si1 - last_si1) : 0;
    uint32_t dso1 = (so1 >= last_so1) ? (so1 - last_so1) : 0;
    last_si0 = si0;
    last_so0 = so0;
    last_si1 = si1;
    last_so1 = so1;
    if ((dsi0 > 0 && dso0 > 0) || (dsi1 > 0 && dso1 > 0)) {
        ESP_LOGW(TAG,
                 "Encoder dir anomaly: dsi0=%lu dso0=%lu dsi1=%lu dso1=%lu cmd=%d dir0=%d dir1=%d",
                 (unsigned long)dsi0,
                 (unsigned long)dso0,
                 (unsigned long)dsi1,
                 (unsigned long)dso1,
                 (int)g_current_cmd,
                 (int)dir0,
                 (int)dir1);
    }

    float angle = wallter::accel::read_angle_deg();
    float tgt_deg = g_ctx.target_angles[*g_ctx.target_idx];
    ESP_LOGI(TAG,
             "CMD:%d tgtIdx:%u tgtTicks:%u tgtDeg:%.1f angle:%.1f pos:[%ld %ld] spd:[%ld %ld] dir:[%d %d] stepsOut:[%lu %lu] stepsIn:[%lu %lu] idleMs:[%u %u]",
             (int)g_current_cmd,
             (unsigned)*g_ctx.target_idx,
             (unsigned)tgt,
             (double)tgt_deg,
             (double)angle,
             (long)pos0,
             (long)pos1,
             (long)spd0,
             (long)spd1,
             (int)dir0,
             (int)dir1,
             (unsigned long)so0,
             (unsigned long)so1,
             (unsigned long)si0,
             (unsigned long)si1,
             (unsigned)idle0,
             (unsigned)idle1);
}

void error_check_motor_positions() {
    if (g_current_cmd == wallter::CMD_STOP || g_current_cmd == wallter::CMD_HOME) {
        return;
    }
    if (g_accel_phase) {
        return;
    }

    uint64_t n = now_ms();
    if ((n - g_last_command_change_ms) < 800ULL) {
        return;
    }

    if (!throttle(g_last_error_check_ms, 1000)) {
        return;
    }

    for (int i = 0; i < g_ctx.num_motors; i++) {
        int32_t si = g_ctx.motors[i].getStepsIn();
        int32_t so = g_ctx.motors[i].getStepsOut();
        int32_t dsi = si - g_last_steps_in[i];
        int32_t dso = so - g_last_steps_out[i];
        g_last_steps_in[i] = si;
        g_last_steps_out[i] = so;

        int32_t pos = g_ctx.motors[i].getPosition();
        if (g_current_cmd == wallter::CMD_RETRACT && pos <= 1800) {
            g_consecutive_stall[i] = 0;
            continue;
        }

        bool moved_expected = false;
        // With our step accounting: EXTEND increments stepsOut, RETRACT increments stepsIn.
        if (g_current_cmd == wallter::CMD_RETRACT) moved_expected = (dsi > 0);
        else if (g_current_cmd == wallter::CMD_EXTEND) moved_expected = (dso > 0);

        bool ok;
        if (!moved_expected || g_accel_phase) {
            ok = g_ctx.motors[i].errorCheck(si, so, /*min_delta=*/1, /*window_ms=*/800);
        } else {
            ok = true;
        }

        if (!ok) {
            g_consecutive_stall[i]++;
            ESP_LOGE(TAG,
                     "MotorDriver: Stall candidate: dir=%d dsi=%ld dso=%ld si=%ld so=%ld pos=%ld",
                     (g_current_cmd == wallter::CMD_RETRACT) ? 1 : -1,
                     (long)dsi,
                     (long)dso,
                     (long)si,
                     (long)so,
                     (long)pos);
        } else {
            g_consecutive_stall[i] = 0;
        }

        if (g_consecutive_stall[i] >= 2) {
            ESP_LOGE(TAG,
                     "Stall: motor %d pos=%ld si=%ld so=%ld dsi=%ld dso=%ld",
                     i,
                     (long)pos,
                     (long)si,
                     (long)so,
                     (long)dsi,
                     (long)dso);

            // Safety: stop instead of hard-panicking so we can keep debugging in the field.
            for (int m = 0; m < g_ctx.num_motors; ++m) {
                g_ctx.motors[m].setSpeed(0);
                g_ctx.motors[m].pidReset();
            }
            set_command(wallter::CMD_STOP);
            char msg[32];
            snprintf(msg, sizeof(msg), "M%d NO ENCODER", i);
            g_ctx.display->show_short_message(const_cast<char *>("ERROR:"), msg, 2500);
            g_consecutive_stall[i] = 0;
            return;
        }
    }
}

void handle_buttons(bool extend_event, bool retract_event) {
    if (g_current_cmd == wallter::CMD_HOME) {
        return;
    }

    int new_idx;
    float current_deg = wallter::accel::read_angle_deg();
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
    if (extend_event == retract_event || !g_angle_sample_valid) return;
    auto sample = wallter::accel::last_sample();
    if (!wallter::travel_limit::allows_motion(sample.sensor_deg, sample.calibrated_deg)) return;
    current_deg = sample.calibrated_deg;

    if (g_current_cmd == wallter::CMD_STOP) {
        // Select from the measured angle on the first move, without a homing reference.
        int step = extend_event ? 1 : -1;
        new_idx = extend_event ? g_ctx.min_target_idx : g_ctx.max_target_idx;
        while (new_idx >= g_ctx.min_target_idx && new_idx <= g_ctx.max_target_idx &&
               step * (g_ctx.target_angles[new_idx] - current_deg) <= 0.1f) {
            new_idx += step;
        }
        if (new_idx < g_ctx.min_target_idx || new_idx > g_ctx.max_target_idx) return;
    } else
#endif
    if (g_pick_target_from_angle && g_current_cmd == wallter::CMD_STOP) {
        // First move after a start without homing: go to the first target
        // above (extend) or below (retract) where the wall actually is.
        if (extend_event == retract_event) return;
        int step = extend_event ? 1 : -1;
        new_idx = extend_event ? g_ctx.min_target_idx : g_ctx.max_target_idx;
        while (new_idx >= g_ctx.min_target_idx && new_idx <= g_ctx.max_target_idx &&
               (float)step * (g_ctx.target_angles[new_idx] - current_deg) <= kAtTargetToleranceDeg) {
            new_idx += step;
        }
        if (new_idx < g_ctx.min_target_idx || new_idx > g_ctx.max_target_idx) {
            ESP_LOGW(TAG, "No target %s %.1f°; ignoring.", extend_event ? "above" : "below", (double)current_deg);
            return;
        }
        g_pick_target_from_angle = false;
    } else {
        new_idx = compute_next_target_index(extend_event,
                                             retract_event,
                                             (int)*g_ctx.target_idx,
                                             g_ctx.max_angles,
                                             g_ctx.min_target_idx,
                                             g_ctx.max_target_idx);
        if (new_idx == (int)*g_ctx.target_idx) return;
    }
    if (new_idx < 0 || new_idx >= g_ctx.max_angles) {
        ESP_LOGW(TAG, "Out of range; ignoring.");
        return;
    }

    float new_target_deg = g_ctx.target_angles[new_idx];
    // Scale to fixed-point integers so decide_command_for_target can compare them.
    int32_t pos_x10 = (int32_t)(current_deg * 10.0f);
    uint32_t tgt_x10 = (uint32_t)(new_target_deg * 10.0f);

    // Accept target changes even if it requires reversing direction.
    // This avoids getting "stuck" extending at a high target if the user decides to retract.
    *g_ctx.target_idx = (uint32_t)new_idx;
    // Rebaseline progress to the current angle so the bar reflects travel toward
    // the new target, even when the direction (command) is unchanged.
    g_progress_start_angle_deg = current_deg;
    g_progress_start_ticks = g_ctx.motors[g_ctx.master_motor_index].getPosition();
    // A 0° target is reached by homing only when home is the retracted end;
    // otherwise homing would drive away from it.
    int decided = decide_command_for_target(pos_x10,
                                           tgt_x10,
                                           wallter::CMD_STOP,
                                           wallter::CMD_EXTEND,
                                           wallter::CMD_RETRACT,
                                           g_ctx.home_retracted ? wallter::CMD_HOME : wallter::CMD_RETRACT);
    set_command(decided);
    g_ctx.display->trigger_refresh();
}

void update_limits(int min_target_idx, int max_target_idx) {
    if (min_target_idx < 0) min_target_idx = 0;
    if (max_target_idx < 0) max_target_idx = 0;
    if (max_target_idx >= g_ctx.max_angles) max_target_idx = g_ctx.max_angles - 1;
    if (min_target_idx > max_target_idx) {
        min_target_idx = 0;
        max_target_idx = g_ctx.max_angles - 1;
    }

    g_ctx.min_target_idx = min_target_idx;
    g_ctx.max_target_idx = max_target_idx;

    if ((int)*g_ctx.target_idx < g_ctx.min_target_idx) *g_ctx.target_idx = (uint32_t)g_ctx.min_target_idx;
    if ((int)*g_ctx.target_idx > g_ctx.max_target_idx) *g_ctx.target_idx = (uint32_t)g_ctx.max_target_idx;
}

void set_home_retracted(bool retracted) {
    // May be called from the BLE task. Only the stored preference changes here;
    // a homing run already in progress keeps the direction it latched at start.
    g_ctx.home_retracted = retracted;
}

void jog(int dir) {
#if CONFIG_WALLTER_TRAVEL_LIMIT_25
    (void)dir;  // manual drive would bypass the angle targets of this profile
#else
    if (dir == 0 || g_current_cmd == wallter::CMD_HOME) return;
    g_jog_deadline_ms = now_ms() + kJogHoldMs;
    set_command(dir > 0 ? wallter::CMD_JOG_OUT : wallter::CMD_JOG_IN);
#endif
}

void select_next_target_from_angle() {
    g_pick_target_from_angle = true;
}

void set_ignore_motor_feedback(bool ignore) {
    if (g_ctx.ignore_motor_feedback != ignore) {
        ESP_LOGW(TAG, "Motor feedback %s", ignore ? "IGNORED: motors are not synchronised" : "in use");
    }
    g_ctx.ignore_motor_feedback = ignore;
}

bool homing_retracts() {
    return g_homing_retracts;
}

void update_speeds(uint8_t extend_speed, uint8_t retract_speed, uint8_t min_spd) {
    g_ctx.max_extend_speed = extend_speed;
    g_ctx.max_retract_speed = retract_speed;
    g_ctx.min_speed = min_spd;
}

} // namespace wallter::control
