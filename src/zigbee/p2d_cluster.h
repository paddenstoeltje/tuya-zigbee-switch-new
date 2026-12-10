#ifndef _P2D_CLUSTER_H_
#define _P2D_CLUSTER_H_

//
// Push-2-Dim light cluster.
//
// Drives a single monostable relay pin whose output is wired to the push
// input of a "push to dim" LED driver (e.g. Niko / Avatto push2dim armatures).
//
//   - A short pulse (default 75 ms) toggles the driver on/off.
//   - Holding the relay closed makes the driver ramp its brightness. The ramp
//     only starts after `time_before_dim_ms` of continuous closure, and a full
//     0..254 sweep takes `max_dim_time_ms`. The ramp direction alternates
//     between consecutive holds, so the firmware keeps track of the next
//     direction itself (the driver gives no feedback).
//
// The cluster exposes a normal Zigbee dimmable light:
//   - On/Off      (0x0006) with the OnOff attribute (0x0000)
//   - Level Ctrl  (0x0008) with CurrentLevel        (0x0000)
// plus manufacturer-specific timing attributes on the On/Off cluster so every
// setting is configurable over Zigbee (see consts.h, 0xff10..0xff15).
//

#include "base_components/button.h"
#include "base_components/relay.h"
#include "hal/tasks.h"
#include "hal/zigbee.h"
#include <stdint.h>

#define P2D_MAX_SEQ_STEPS    4

typedef struct {
    uint8_t  level;       // relay drive level for this step (1 = closed)
    uint32_t delay_ms;    // how long to stay in this step before the next
} p2d_seq_step_t;

typedef struct {
    uint8_t              endpoint;
    uint8_t              p2d_idx;
    relay_t *            relay;
    button_t *           button; // optional local wall push button (may be NULL)

    // ---- Zigbee-visible attributes (live storage) ----
    uint8_t              on_off;             // On/Off      0x0006 / 0x0000
    uint8_t              current_level;      // LevelCtrl   0x0008 / 0x0000  (1..254)
    uint8_t              level_options;      // LevelCtrl   0x0008 / 0x000f
    uint8_t              startup_mode;       // On/Off      0x0006 / 0x4003
    uint16_t             pulse_ms;           // 0xff10  on/off toggle pulse length
    uint16_t             time_before_dim_ms; // 0xff11  hold time before ramp starts
    uint16_t             max_dim_time_ms;    // 0xff12  full 0..254 sweep duration
    uint16_t             flip_pulse_ms;      // 0xff13  tiny hold used to flip direction
    uint8_t              min_level;          // 0xff14  lowest reachable level (>=1)
    uint8_t              next_dir;           // 0xff15  next ramp direction (0=up,1=down)
    uint16_t             max_hold_ms;        // 0xff16  max continuous relay closure

    hal_zigbee_attribute onoff_attr_infos[9];
    hal_zigbee_attribute level_attr_infos[2];

    // ---- runtime state (not exposed) ----
    uint8_t              busy;    // a generated pulse/ramp sequence is running
    p2d_seq_step_t       steps[P2D_MAX_SEQ_STEPS];
    uint8_t              step_count;
    uint8_t              step_idx;
    hal_task_t           seq_task;
    uint8_t              pending_on_off;
    uint8_t              pending_level;
    uint8_t              pending_next_dir;

    uint8_t              hold_active;      // relay is being held (local button / MOVE)
    uint8_t              seq_pressing;     // a sequence step currently holds the relay
    uint8_t              press_from_off;   // tracked state when the press began
    uint32_t             hold_started_at;
    hal_task_t           hold_task;        // watchdog that force-releases a stuck hold
    hal_task_t           startup_task;     // applies startup_mode shortly after boot
} zigbee_p2d_cluster;

void p2d_cluster_add_to_endpoint(zigbee_p2d_cluster *cluster,
                                 hal_zigbee_endpoint *endpoint);

// Called by the global attribute-write dispatcher when a config attribute is
// written over Zigbee.
void p2d_cluster_callback_attr_write_trampoline(uint8_t endpoint,
                                                uint16_t attribute_id);

// True if the given endpoint hosts a push2dim light (used by the global
// attribute dispatcher to disambiguate the shared On/Off cluster).
uint8_t p2d_is_p2d_endpoint(uint8_t endpoint);

#endif
