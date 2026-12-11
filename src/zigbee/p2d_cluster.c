#include "p2d_cluster.h"
#include "cluster_common.h"
#include "consts.h"
#include "device_config/nvm_items.h"
#include "hal/nvm.h"
#include "hal/printf_selector.h"
#include "hal/tasks.h"
#include "hal/timer.h"
#include "hal/zigbee.h"

#include <stddef.h>

#define P2D_LEVEL_EXECUTE_IF_OFF    0x01

// ---------------------------------------------------------------------------
// forward declarations
// ---------------------------------------------------------------------------

static hal_zigbee_cmd_result_t
p2d_onoff_cb_trampoline(uint8_t endpoint, uint16_t cluster_id, uint8_t command_id,
                        void *cmd_payload, uint16_t cmd_payload_len);
static hal_zigbee_cmd_result_t
p2d_level_cb_trampoline(uint8_t endpoint, uint16_t cluster_id, uint8_t command_id,
                        void *cmd_payload, uint16_t cmd_payload_len);

static void p2d_hold_stop(zigbee_p2d_cluster *cluster);
static void p2d_set_onoff(zigbee_p2d_cluster *cluster, uint8_t target_on);
static void p2d_on_button_press(zigbee_p2d_cluster *cluster);
static void p2d_on_button_release(zigbee_p2d_cluster *cluster);

static void p2d_store_nv(zigbee_p2d_cluster *cluster);
static void p2d_load_nv(zigbee_p2d_cluster *cluster);
static void p2d_report_state(zigbee_p2d_cluster *cluster);

zigbee_p2d_cluster *p2d_cluster_by_endpoint[10];

// ---------------------------------------------------------------------------
// small helpers
// ---------------------------------------------------------------------------

static uint8_t clamp_level(zigbee_p2d_cluster *c, int32_t level) {
    if (level < (int32_t)c->min_level) {
        return c->min_level;
    }
    if (level > 254) {
        return 254;
    }
    return (uint8_t)level;
}

// milliseconds of ramp needed to change the level by `delta_level` steps.
static uint32_t ramp_ms_for_delta(zigbee_p2d_cluster *c, uint8_t delta_level) {
    return (uint32_t)delta_level * c->max_dim_time_ms / 254;
}

// level change produced by holding the ramp for `ramp_ms` milliseconds.
// Saturates at 254: a hold longer than a full sweep just parks the driver at
// the end of travel, it does not wrap around.
static uint8_t level_delta_for_ramp(zigbee_p2d_cluster *c, uint32_t ramp_ms) {
    uint32_t delta = ramp_ms * 254 / c->max_dim_time_ms;

    if (delta > 254) {
        delta = 254;
    }
    return (uint8_t)delta;
}

// Longest the relay may stay closed for a single hold. Never shorter than a
// full sweep, so legitimate dimming is never cut short.
static uint32_t p2d_hold_limit_ms(zigbee_p2d_cluster *c) {
    uint32_t full_sweep = (uint32_t)c->time_before_dim_ms + c->max_dim_time_ms + 500;

    return c->max_hold_ms > full_sweep ? c->max_hold_ms : full_sweep;
}

static uint8_t opposite_dir(uint8_t dir) {
    return dir == ZCL_LEVEL_MOVE_UP ? ZCL_LEVEL_MOVE_DOWN : ZCL_LEVEL_MOVE_UP;
}

// ---------------------------------------------------------------------------
// pulse / ramp sequencer
//
// A sequence is a short list of {relay level, delay} steps that are played out
// with the task scheduler. While a sequence runs `busy` is set and further
// remote commands are ignored (mirrors the old Node-RED `blockNewCmd`). A
// local button press cancels a running sequence and takes over the relay.
// ---------------------------------------------------------------------------

// Single interpreter for a finished relay press, shared by holds and sequence
// steps. `started_off` is the tracked state when the press began, so the result
// never depends on what happened in between.
static void p2d_apply_press(zigbee_p2d_cluster *cluster, uint32_t held,
                            uint8_t started_off) {
    if (held <= cluster->time_before_dim_ms) {
        cluster->on_off = started_off;   // short press -> toggle
        return;
    }
    uint32_t ramp  = held - cluster->time_before_dim_ms;
    uint8_t  delta = level_delta_for_ramp(cluster, ramp);
    uint8_t  used_dir;

    if (started_off) {
        // From off, the driver switches on and ramps up from the minimum.
        cluster->on_off        = 1;
        cluster->current_level = clamp_level(cluster, cluster->min_level + delta);
        used_dir = ZCL_LEVEL_MOVE_UP;
    } else {
        used_dir = cluster->next_dir;
        int32_t nl = used_dir == ZCL_LEVEL_MOVE_UP
                       ? (int32_t)cluster->current_level + delta
                       : (int32_t)cluster->current_level - delta;
        cluster->current_level = clamp_level(cluster, nl);
    }
    cluster->next_dir = opposite_dir(used_dir);
}

static void p2d_seq_finalize(zigbee_p2d_cluster *cluster) {
    relay_off(cluster->relay);
    cluster->on_off        = cluster->pending_on_off;
    cluster->current_level = cluster->pending_level;
    cluster->next_dir      = cluster->pending_next_dir;
    cluster->busy          = 0;
    cluster->level_options = 0;
    p2d_report_state(cluster);
    p2d_store_nv(cluster);
}

static void p2d_seq_run_step(void *arg) {
    zigbee_p2d_cluster *cluster = (zigbee_p2d_cluster *)arg;

    if (cluster->step_idx >= cluster->step_count) {
        p2d_seq_finalize(cluster);
        return;
    }

    p2d_seq_step_t *step = &cluster->steps[cluster->step_idx];
    if (step->level) {
        if (!cluster->seq_pressing) {
            cluster->seq_pressing    = 1;
            cluster->press_from_off  = !cluster->on_off;
            cluster->hold_started_at = hal_millis();
        }
        relay_on(cluster->relay);
    } else {
        relay_off(cluster->relay);
        if (cluster->seq_pressing) {
            cluster->seq_pressing = 0;
            p2d_apply_press(cluster, hal_millis() - cluster->hold_started_at,
                            cluster->press_from_off);
        }
    }
    cluster->step_idx++;

    cluster->seq_task.handler = p2d_seq_run_step;
    cluster->seq_task.arg     = cluster;
    hal_tasks_schedule(&cluster->seq_task, step->delay_ms);
}

static void p2d_seq_start(zigbee_p2d_cluster *cluster, uint8_t on_off,
                          uint8_t level, uint8_t next_dir) {
    cluster->pending_on_off   = on_off;
    cluster->pending_level    = level;
    cluster->pending_next_dir = next_dir;
    cluster->step_idx         = 0;
    cluster->seq_pressing     = 0;
    cluster->busy             = 1;
    cluster->level_options    = P2D_LEVEL_EXECUTE_IF_OFF;
    p2d_seq_run_step(cluster);
}

static void p2d_cancel_sequence(zigbee_p2d_cluster *cluster) {
    if (!cluster->busy) {
        return;
    }
    hal_tasks_unschedule(&cluster->seq_task);
    cluster->busy          = 0;
    cluster->level_options = 0;
    if (cluster->seq_pressing) {
        // Aborted mid-press: release the relay and account for what the driver
        // did so far, so the tracked state stays correct.
        relay_off(cluster->relay);
        cluster->seq_pressing = 0;
        p2d_apply_press(cluster, hal_millis() - cluster->hold_started_at,
                        cluster->press_from_off);
    }
    p2d_report_state(cluster);
    p2d_store_nv(cluster);
}

// ---------------------------------------------------------------------------
// remote command handling
// ---------------------------------------------------------------------------

// On/Off: a state change is a single toggle pulse. Redundant commands (already
// in the requested state) are suppressed so we don't accidentally toggle the
// driver the wrong way.
static void p2d_set_onoff(zigbee_p2d_cluster *cluster, uint8_t target_on) {
    // An on/off command always wins over an in-progress hold: treat it as an
    // implicit STOP so a lost STOP can never lock the light out of control.
    if (cluster->hold_active) {
        p2d_hold_stop(cluster);
    }
    if (cluster->busy) {
        return;
    }
    if (target_on == cluster->on_off) {
        return;
    }
    cluster->steps[0]   = (p2d_seq_step_t){ 1, cluster->pulse_ms };
    cluster->steps[1]   = (p2d_seq_step_t){ 0, 0 };
    cluster->step_count = 2;
    // Level and direction are preserved; the driver remembers brightness.
    p2d_seq_start(cluster, target_on, cluster->current_level, cluster->next_dir);
}

// Level Control: move to an absolute target level (optionally turning on).
static void p2d_move_to_level(zigbee_p2d_cluster *cluster, uint8_t target,
                              uint8_t with_on_off) {
    if (cluster->hold_active) {
        p2d_hold_stop(cluster);   // implicit STOP, see p2d_set_onoff
    }
    if (cluster->busy) {
        return;
    }

    if (target == 0) {
        if (with_on_off) {
            p2d_set_onoff(cluster, 0);
        }
        return;
    }
    target = clamp_level(cluster, target);

    // --- light currently OFF ---
    if (!cluster->on_off) {
        if (!with_on_off) {
            // MoveToLevel without OnOff does not switch the light on; just
            // remember the requested level for the next power-on.
            cluster->current_level = target;
            p2d_report_state(cluster);
            p2d_store_nv(cluster);
            return;
        }
        // A hold from the off state turns the driver on and ramps UP from the
        // minimum, so a single hold gets us to `target`.
        uint32_t ramp = ramp_ms_for_delta(cluster, target - cluster->min_level);
        cluster->steps[0] =
            (p2d_seq_step_t){ 1, cluster->time_before_dim_ms + ramp };
        cluster->steps[1]   = (p2d_seq_step_t){ 0, 0 };
        cluster->step_count = 2;
        p2d_seq_start(cluster, 1, target, ZCL_LEVEL_MOVE_DOWN);
        return;
    }

    // --- light currently ON ---
    if (target == cluster->current_level) {
        p2d_report_state(cluster);
        return;
    }

    uint8_t needed_dir =
        target < cluster->current_level ? ZCL_LEVEL_MOVE_DOWN : ZCL_LEVEL_MOVE_UP;
    uint8_t delta = target > cluster->current_level
                              ? target - cluster->current_level
                              : cluster->current_level - target;
    uint32_t ramp         = ramp_ms_for_delta(cluster, delta);
    uint8_t  end_next_dir = opposite_dir(needed_dir);

    if (needed_dir == cluster->next_dir) {
        // Direction already correct: one hold does it.
        cluster->steps[0] =
            (p2d_seq_step_t){ 1, cluster->time_before_dim_ms + ramp };
        cluster->steps[1]   = (p2d_seq_step_t){ 0, 0 };
        cluster->step_count = 2;
    } else {
        // Wrong direction: do a tiny hold to consume the current direction and
        // flip it, then the real ramp. (Same trick as the old Node-RED flow.)
        // The throwaway hold ramps `flip_pulse_ms` the wrong way, so extend the
        // real ramp by the same amount to still land on `target`.
        cluster->steps[0] =
            (p2d_seq_step_t){ 1, cluster->time_before_dim_ms + cluster->flip_pulse_ms };
        cluster->steps[1] = (p2d_seq_step_t){ 0, cluster->flip_pulse_ms };
        cluster->steps[2] =
            (p2d_seq_step_t){ 1, cluster->time_before_dim_ms + ramp + cluster->flip_pulse_ms };
        cluster->steps[3]   = (p2d_seq_step_t){ 0, 0 };
        cluster->step_count = 4;
    }
    p2d_seq_start(cluster, 1, target, end_next_dir);
}

// Level Control: relative step.
static void p2d_step_level(zigbee_p2d_cluster *cluster, uint8_t step_mode,
                           uint8_t step_size, uint8_t with_on_off) {
    int32_t base   = cluster->on_off ? cluster->current_level : cluster->min_level;
    int32_t target = step_mode == ZCL_LEVEL_MOVE_UP ? base + step_size
                                                    : base - step_size;

    if (target < cluster->min_level) {
        target = cluster->min_level;
    }
    if (target > 254) {
        target = 254;
    }
    p2d_move_to_level(cluster, (uint8_t)target, with_on_off);
}

// ---------------------------------------------------------------------------
// hold handling (local wall button, or Level MOVE/STOP from a bound remote)
//
// The relay simply follows the hold: closed while held, open on release. When
// released we interpret the gesture exactly the way the driver does, so our
// tracked state stays in sync:
//   - hold <= time_before_dim  -> the driver toggled on/off
//   - longer hold              -> the driver ramped; apply the delta
// ---------------------------------------------------------------------------

// Safety net: if the STOP command never arrives (lost packet, remote went
// away, missed button release), release the relay anyway. Without this the
// relay would stay closed indefinitely and only a power cycle would clear it.
static void p2d_hold_watchdog(void *arg) {
    zigbee_p2d_cluster *cluster = (zigbee_p2d_cluster *)arg;

    if (!cluster->hold_active) {
        return;
    }
    printf("p2d: hold watchdog fired, releasing relay\r\n");
    p2d_hold_stop(cluster);
}

static void p2d_hold_start(zigbee_p2d_cluster *cluster) {
    if (cluster->hold_active) {
        // Repeated MOVE without a STOP in between: the driver has been ramping
        // since the first one, so keep the original timestamp and watchdog.
        return;
    }
    p2d_cancel_sequence(cluster);
    cluster->hold_active     = 1;
    cluster->level_options   = P2D_LEVEL_EXECUTE_IF_OFF;
    cluster->press_from_off  = !cluster->on_off;
    cluster->hold_started_at = hal_millis();
    // The SDK drops Level commands (incl. Stop with options) while OnOff is
    // false. The driver switches on during a hold anyway; p2d_hold_stop
    // recomputes the final state from press_from_off.
    cluster->on_off = 1;
    relay_on(cluster->relay);

    cluster->hold_task.handler = p2d_hold_watchdog;
    cluster->hold_task.arg     = cluster;
    hal_tasks_schedule(&cluster->hold_task, p2d_hold_limit_ms(cluster));
}

static void p2d_hold_stop(zigbee_p2d_cluster *cluster) {
    if (!cluster->hold_active) {
        return;
    }
    hal_tasks_unschedule(&cluster->hold_task);
    relay_off(cluster->relay);
    cluster->hold_active   = 0;
    cluster->level_options = 0;

    uint32_t held  = hal_millis() - cluster->hold_started_at;
    uint32_t limit = p2d_hold_limit_ms(cluster);
    if (held > limit) {
        held = limit;   // watchdog release: the driver stopped at end of travel
    }

    p2d_apply_press(cluster, held, cluster->press_from_off);

    p2d_report_state(cluster);
    p2d_store_nv(cluster);
}

// ---------------------------------------------------------------------------
// Zigbee command trampolines
// ---------------------------------------------------------------------------

static hal_zigbee_cmd_result_t
p2d_onoff_cb_trampoline(uint8_t endpoint, uint16_t cluster_id, uint8_t command_id,
                        void *cmd_payload, uint16_t cmd_payload_len) {
    (void)cluster_id;
    (void)cmd_payload;
    (void)cmd_payload_len;
    zigbee_p2d_cluster *cluster = p2d_cluster_by_endpoint[endpoint];
    if (cluster == NULL) {
        return HAL_ZIGBEE_CMD_SKIPPED;
    }

    switch (command_id) {
    case ZCL_CMD_ONOFF_ON:
    case ZCL_CMD_ON_WITH_RECALL_GLOBAL_SCENE:
        p2d_set_onoff(cluster, 1);
        break;
    case ZCL_CMD_ONOFF_OFF:
    case ZCL_CMD_OFF_WITH_EFFECT:
        p2d_set_onoff(cluster, 0);
        break;
    case ZCL_CMD_ONOFF_TOGGLE:
        p2d_set_onoff(cluster, !cluster->on_off);
        break;
    default:
        return HAL_ZIGBEE_CMD_SKIPPED;
    }
    return HAL_ZIGBEE_CMD_PROCESSED;
}

static hal_zigbee_cmd_result_t
p2d_level_cb_trampoline(uint8_t endpoint, uint16_t cluster_id, uint8_t command_id,
                        void *cmd_payload, uint16_t cmd_payload_len) {
    (void)cluster_id;
    zigbee_p2d_cluster *cluster = p2d_cluster_by_endpoint[endpoint];
    if (cluster == NULL) {
        return HAL_ZIGBEE_CMD_SKIPPED;
    }
    uint8_t *p = (uint8_t *)cmd_payload;

#ifdef HAL_TELINK
    // ExecuteIfOff is temporarily set for STOP; preserve the SDK's normal
    // off-state filtering for the other plain Level Control commands.
    if (!cluster->on_off && (cluster->hold_active || cluster->busy) &&
        command_id <= ZCL_CMD_LEVEL_STEP) {
        uint16_t offset = command_id == ZCL_CMD_LEVEL_MOVE_TO_LEVEL ? 3 :
                          command_id == ZCL_CMD_LEVEL_MOVE ? 2 : 4;
        if (p == NULL || cmd_payload_len < offset + 2 ||
            p[offset] == 0 || (p[offset] & p[offset + 1]) != P2D_LEVEL_EXECUTE_IF_OFF) {
            return HAL_ZIGBEE_CMD_PROCESSED;
        }
    }
#endif

    switch (command_id) {
    case ZCL_CMD_LEVEL_MOVE_TO_LEVEL:
    case ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF:
        if (p == NULL || cmd_payload_len < 1) {
            return HAL_ZIGBEE_MALFORMED_COMMAND;
        }
        p2d_move_to_level(cluster, p[0],
                          command_id == ZCL_CMD_LEVEL_MOVE_TO_LEVEL_WITH_ON_OFF);
        break;

    case ZCL_CMD_LEVEL_MOVE:
    case ZCL_CMD_LEVEL_MOVE_WITH_ON_OFF:
        // Start ramping; the STOP (or release) ends it. Direction is decided by
        // the driver, so we only need to hold the relay.
        p2d_hold_start(cluster);
        break;

    case ZCL_CMD_LEVEL_STEP:
    case ZCL_CMD_LEVEL_STEP_WITH_ON_OFF:
        if (p == NULL || cmd_payload_len < 2) {
            return HAL_ZIGBEE_MALFORMED_COMMAND;
        }
        p2d_step_level(cluster, p[0], p[1],
                       command_id == ZCL_CMD_LEVEL_STEP_WITH_ON_OFF);
        break;

    case ZCL_CMD_LEVEL_STOP:
    case ZCL_CMD_LEVEL_STOP_WITH_ON_OFF:
        p2d_hold_stop(cluster);
        p2d_cancel_sequence(cluster);
        break;

    default:
        return HAL_ZIGBEE_CMD_SKIPPED;
    }
    return HAL_ZIGBEE_CMD_PROCESSED;
}

// ---------------------------------------------------------------------------
// reporting + NV
// ---------------------------------------------------------------------------

static void p2d_report_state(zigbee_p2d_cluster *cluster) {
    hal_zigbee_notify_attribute_changed(cluster->endpoint, ZCL_CLUSTER_ON_OFF,
                                        ZCL_ATTR_ONOFF);
    hal_zigbee_notify_attribute_changed(cluster->endpoint,
                                        ZCL_CLUSTER_LEVEL_CONTROL,
                                        ZCL_ATTR_LEVEL_CURRENT_LEVEL);
}

typedef struct {
    uint8_t  on_off;
    uint8_t  current_level;
    uint8_t  next_dir;
    uint8_t  startup_mode;
    uint16_t pulse_ms;
    uint16_t time_before_dim_ms;
    uint16_t max_dim_time_ms;
    uint16_t flip_pulse_ms;
    uint8_t  min_level;
    uint16_t max_hold_ms;
} p2d_nv_config_t;

static p2d_nv_config_t p2d_nv_buffer;

static void p2d_store_nv(zigbee_p2d_cluster *cluster) {
    p2d_nv_buffer.on_off             = cluster->on_off;
    p2d_nv_buffer.current_level      = cluster->current_level;
    p2d_nv_buffer.next_dir           = cluster->next_dir;
    p2d_nv_buffer.startup_mode       = cluster->startup_mode;
    p2d_nv_buffer.pulse_ms           = cluster->pulse_ms;
    p2d_nv_buffer.time_before_dim_ms = cluster->time_before_dim_ms;
    p2d_nv_buffer.max_dim_time_ms    = cluster->max_dim_time_ms;
    p2d_nv_buffer.flip_pulse_ms      = cluster->flip_pulse_ms;
    p2d_nv_buffer.min_level          = cluster->min_level;
    p2d_nv_buffer.max_hold_ms        = cluster->max_hold_ms;
    hal_nvm_write(NV_ITEM_P2D_CLUSTER_DATA(cluster->p2d_idx),
                  sizeof(p2d_nv_config_t), (uint8_t *)&p2d_nv_buffer);
}

static void p2d_load_nv(zigbee_p2d_cluster *cluster) {
    hal_nvm_status_t st =
        hal_nvm_read(NV_ITEM_P2D_CLUSTER_DATA(cluster->p2d_idx),
                     sizeof(p2d_nv_config_t), (uint8_t *)&p2d_nv_buffer);

    if (st != HAL_NVM_SUCCESS) {
        return;
    }
    cluster->on_off             = p2d_nv_buffer.on_off;
    cluster->current_level      = p2d_nv_buffer.current_level;
    cluster->next_dir           = p2d_nv_buffer.next_dir;
    cluster->startup_mode       = p2d_nv_buffer.startup_mode;
    cluster->pulse_ms           = p2d_nv_buffer.pulse_ms;
    cluster->time_before_dim_ms = p2d_nv_buffer.time_before_dim_ms;
    cluster->max_dim_time_ms    = p2d_nv_buffer.max_dim_time_ms;
    cluster->flip_pulse_ms      = p2d_nv_buffer.flip_pulse_ms;
    cluster->min_level          = p2d_nv_buffer.min_level;
    cluster->max_hold_ms        = p2d_nv_buffer.max_hold_ms;
    if (cluster->max_hold_ms == 0) {
        cluster->max_hold_ms = 7000;
    }
    if (cluster->current_level < cluster->min_level) {
        cluster->current_level = cluster->min_level;
    }
}

// ---------------------------------------------------------------------------
// attribute writes from the network (config changes)
// ---------------------------------------------------------------------------

uint8_t p2d_is_p2d_endpoint(uint8_t endpoint) {
    return p2d_cluster_by_endpoint[endpoint] != NULL ? 1 : 0;
}

void p2d_cluster_callback_attr_write_trampoline(uint8_t endpoint,
                                                uint16_t attribute_id) {
    (void)attribute_id;
    zigbee_p2d_cluster *cluster = p2d_cluster_by_endpoint[endpoint];
    if (cluster == NULL) {
        return;
    }
    // Clamp to sane floors. The Z2M UI enforces its own limits, but a raw ZCL
    // write can bypass them, and pulse_ms=0 or time_before_dim_ms=0 would make
    // the light unusable.
    if (cluster->min_level < 1) {
        cluster->min_level = 1;
    }
    if (cluster->pulse_ms < 20) {
        cluster->pulse_ms = 20;
    }
    if (cluster->time_before_dim_ms < 100) {
        cluster->time_before_dim_ms = 100;
    }
    if (cluster->max_dim_time_ms < 500) {
        cluster->max_dim_time_ms = 500;
    }
    if (cluster->flip_pulse_ms < 20) {
        cluster->flip_pulse_ms = 20;
    }
    if (cluster->max_hold_ms < 1000) {
        cluster->max_hold_ms = 1000;
    }
    p2d_store_nv(cluster);
}

// ---------------------------------------------------------------------------
// startup behaviour
//
// The push2dim driver keeps its own on/off state across a power cut and
// restores it when mains returns - the relay is only a momentary push input,
// so unlike a plain relay we cannot simply "not close" it to stay off. To
// honour a startup_mode of OFF/ON we have to actively send a toggle pulse once
// the driver has booted.
// ---------------------------------------------------------------------------

// Give the LED driver time to power up before pushing its input, otherwise the
// pulse is sent while it is still booting and gets ignored.
#define P2D_STARTUP_DELAY_MS    2500

static void p2d_apply_startup(void *arg) {
    zigbee_p2d_cluster *cluster = (zigbee_p2d_cluster *)arg;

    // If the user is already interacting (wall button held, or a command is
    // being executed), their action reflects fresher intent than the stored
    // startup mode - skip rather than interrupt the gesture.
    if (cluster->hold_active || cluster->busy) {
        return;
    }

    switch (cluster->startup_mode) {
    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_OFF:
        // Driver came back in its previous state; pulse it off if needed.
        p2d_set_onoff(cluster, 0);
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_ON:
        p2d_set_onoff(cluster, 1);
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TOGGLE:
        p2d_set_onoff(cluster, !cluster->on_off);
        break;

    case ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS:
    default:
        // Nothing to do: the driver already restored the previous state, and
        // our tracked state was restored from NV to match.
        break;
    }
}

// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------

static void p2d_on_button_press(zigbee_p2d_cluster *cluster) {
    p2d_hold_start(cluster);
}

static void p2d_on_button_release(zigbee_p2d_cluster *cluster) {
    p2d_hold_stop(cluster);
}

void p2d_cluster_add_to_endpoint(zigbee_p2d_cluster *cluster,
                                 hal_zigbee_endpoint *endpoint) {
    p2d_cluster_by_endpoint[endpoint->endpoint] = cluster;
    cluster->endpoint = endpoint->endpoint;

    // defaults (overridden by NV if present)
    cluster->on_off        = 0;
    cluster->current_level = 254;
    cluster->level_options = 0;
    cluster->next_dir      = ZCL_LEVEL_MOVE_DOWN;
    cluster->startup_mode  = ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS;
    if (cluster->pulse_ms == 0) {
        cluster->pulse_ms = 75;
    }
    if (cluster->time_before_dim_ms == 0) {
        cluster->time_before_dim_ms = 1000;
    }
    if (cluster->max_dim_time_ms == 0) {
        cluster->max_dim_time_ms = 3000;
    }
    if (cluster->flip_pulse_ms == 0) {
        cluster->flip_pulse_ms = 100;
    }
    if (cluster->min_level == 0) {
        cluster->min_level = 1;
    }
    if (cluster->max_hold_ms == 0) {
        cluster->max_hold_ms = 7000;
    }

    p2d_load_nv(cluster);

    cluster->busy        = 0;
    cluster->hold_active = 0;
    hal_tasks_init(&cluster->seq_task);
    cluster->seq_task.arg = cluster;
    hal_tasks_init(&cluster->hold_task);
    cluster->hold_task.arg = cluster;
    hal_tasks_init(&cluster->startup_task);
    cluster->startup_task.arg = cluster;

    if (cluster->startup_mode != ZCL_START_UP_ONOFF_SET_ONOFF_TO_PREVIOUS) {
        cluster->startup_task.handler = p2d_apply_startup;
        hal_tasks_schedule(&cluster->startup_task, P2D_STARTUP_DELAY_MS);
    }

    // The relay is driven directly by this module; no relay-cluster callback.
    cluster->relay->on_change      = NULL;
    cluster->relay->callback_param = NULL;

    if (cluster->button != NULL) {
        cluster->button->on_press =
            (ev_button_callback_t)p2d_on_button_press;
        cluster->button->on_release =
            (ev_button_callback_t)p2d_on_button_release;
        cluster->button->on_long_press  = NULL;
        cluster->button->callback_param = cluster;
    }

    // ---- On/Off cluster (server) ----
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 0, ZCL_ATTR_ONOFF,
                         ZCL_DATA_TYPE_BOOLEAN, ATTR_READONLY, cluster->on_off);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 1, ZCL_ATTR_START_UP_ONOFF,
                         ZCL_DATA_TYPE_ENUM8, ATTR_WRITABLE,
                         cluster->startup_mode);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 2, ZCL_ATTR_P2D_PULSE_MS,
                         ZCL_DATA_TYPE_UINT16, ATTR_WRITABLE, cluster->pulse_ms);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 3,
                         ZCL_ATTR_P2D_TIME_BEFORE_DIM_MS, ZCL_DATA_TYPE_UINT16,
                         ATTR_WRITABLE, cluster->time_before_dim_ms);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 4,
                         ZCL_ATTR_P2D_MAX_DIM_TIME_MS, ZCL_DATA_TYPE_UINT16,
                         ATTR_WRITABLE, cluster->max_dim_time_ms);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 5, ZCL_ATTR_P2D_FLIP_PULSE_MS,
                         ZCL_DATA_TYPE_UINT16, ATTR_WRITABLE,
                         cluster->flip_pulse_ms);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 6, ZCL_ATTR_P2D_MIN_LEVEL,
                         ZCL_DATA_TYPE_UINT8, ATTR_WRITABLE, cluster->min_level);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 7, ZCL_ATTR_P2D_NEXT_DIR,
                         ZCL_DATA_TYPE_ENUM8, ATTR_WRITABLE, cluster->next_dir);
    SETUP_ATTR_FOR_TABLE(cluster->onoff_attr_infos, 8, ZCL_ATTR_P2D_MAX_HOLD_MS,
                         ZCL_DATA_TYPE_UINT16, ATTR_WRITABLE, cluster->max_hold_ms);

    endpoint->clusters[endpoint->cluster_count].cluster_id      = ZCL_CLUSTER_ON_OFF;
    endpoint->clusters[endpoint->cluster_count].attribute_count = 9;
    endpoint->clusters[endpoint->cluster_count].attributes      =
        cluster->onoff_attr_infos;
    endpoint->clusters[endpoint->cluster_count].is_server    = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback = p2d_onoff_cb_trampoline;
    endpoint->cluster_count++;

    // ---- Level Control cluster (server) ----
    SETUP_ATTR_FOR_TABLE(cluster->level_attr_infos, 0,
                         ZCL_ATTR_LEVEL_CURRENT_LEVEL, ZCL_DATA_TYPE_UINT8,
                         ATTR_READONLY, cluster->current_level);
    // Keep plain STOP deliverable while a hold started from the off state.
    SETUP_ATTR_FOR_TABLE(cluster->level_attr_infos, 1, ZCL_ATTR_LEVEL_OPTIONS,
                         ZCL_DATA_TYPE_BITMAP8, ATTR_READONLY, cluster->level_options);

    endpoint->clusters[endpoint->cluster_count].cluster_id =
        ZCL_CLUSTER_LEVEL_CONTROL;
    endpoint->clusters[endpoint->cluster_count].attribute_count = 2;
    endpoint->clusters[endpoint->cluster_count].attributes      =
        cluster->level_attr_infos;
    endpoint->clusters[endpoint->cluster_count].is_server    = 1;
    endpoint->clusters[endpoint->cluster_count].cmd_callback = p2d_level_cb_trampoline;
    endpoint->cluster_count++;
}
