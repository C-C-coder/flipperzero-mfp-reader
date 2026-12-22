#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_serial.h>
#include <gui/gui.h>
#include <gui/view_port.h>
#include <input/input.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/*
 * WiFi/BT Fox Hunt - an RSSI homing aid (bar + tone + vibration, same idea
 * as the Sub-GHz "Fox Hunt" app) for a single, named WiFi access point,
 * WiFi client device (phone/laptop/...), or Bluetooth LE device, driven
 * over the GPIO UART by an attached ESP32 running Marauder firmware -
 * same link (pins 13/14, 115200 8N1) and the same "list -a"/"list -b"/
 * "list -d" command set as the WiFi Bug Sweep app ("list -d" needs a
 * firmware new enough to support it; added alongside this app).
 *
 * Picking a target (any of the three types) works the same way for all of
 * them: repeat the scanall/stopscan/list-a-or-list-d (WiFi APs or WiFi
 * client devices - a client device is only ever noticed as a side effect
 * of that very same AP scan) or stopscan/recon-ble/stopscan/list-b
 * (Bluetooth) cycle used by WiFi Bug Sweep, and show the whole list so one
 * entry can be picked.
 *
 * Homing a WiFi AP or a Bluetooth device is different: once locked onto
 * one, this switches to Marauder's own native "foxhunt" command - a
 * continuous RSSI stream tuned to just that one AP's channel/BSSID or
 * that one BLE device's address, updated on every matching frame/
 * advertisement it overhears (not just a WiFi AP's own beacons), rather
 * than repeating the whole-spectrum/whole-recon scan above and reading
 * back a single, possibly-missed snapshot once per multi-second cycle.
 * The latter is both slow and, since 5 GHz indoor WiFi signals in
 * particular fade sharply with multipath over very short distances, prone
 * to a single noisy sample reading as "no signal" or as
 * farther-but-stronger-than-closer - foxhunt's many-samples-per-second
 * stream averages that out and keeps the radio locked continuously
 * instead of hopping through ~50 WiFi channels or repeating a multi-phase
 * BLE recon cycle. WiFi-client-device homing still uses the repeating
 * scan/list cycle (no equivalent always-on stream is wired up for that
 * yet here), so its updates stay noticeably slower/choppier than the
 * Sub-GHz Fox Hunt's continuous feed.
 *
 * Flow: pick a target type (Left/Right: WiFi AP <-> WiFi device <-> BT)
 * and let it scan once; Up/Down to move the cursor over found APs/
 * devices, OK to lock onto one and start homing. In homing, OK toggles
 * the tone/vibration on/off (both always optional - the dB readout and
 * bar always show); Back returns to the picker (to choose a different
 * target); holding Back exits the app from anywhere.
 *
 * Caveat inherited from WiFi Bug Sweep: "list -b" (BLE) exposes a
 * device's advertised name and RSSI, not its address, so two different
 * unnamed devices both show up as "(kein Name)" in the picker list -
 * distinguishable by their index/RSSI (each still gets its own row and
 * can be locked onto correctly), just not by a readable name. Named
 * devices (most beacons/trackers/headphones) are unaffected.
 *
 * Also BLE-specific: Marauder's internal BLE device table is capped: once
 * full, it silently evicts the oldest not-yet-selected device and reuses
 * its list index for whatever shows up next. Since Picking now scans
 * continuously in the background (see below), a longer time spent
 * deciding in the picker raises the odds of this happening before OK is
 * pressed. fh_process_line() re-syncs each row's name whenever its index
 * is reported with a different name, so the picker (and whatever gets
 * locked on OK) always matches Marauder's current idea of what is at
 * that index - without this, homing could end up silently tracking a
 * different, unrelated device with RSSI that has nothing to do with the
 * real target's distance.
 */

#define FH_UART_BAUD 115200
#define FH_LINE_MAX 160

#define FH_SCAN_MS 2500
#define FH_STOP_GAP_MS 300
#define FH_CYCLE_GAP_MS 1500

#define FH_PICK_MAX 8
#define FH_PICK_VISIBLE 3

/* Fixed RSSI->bar/tone/vibration mapping. Unlike the Sub-GHz Fox Hunt
 * (which calibrates a zero point, since ambient noise floor varies hugely
 * by frequency/location), WiFi/BT RSSI in dBm is already a familiar,
 * comparable scale on its own - no per-session calibration needed. */
#define FH_RSSI_MIN (-95)
#define FH_RSSI_MAX (-35)

#define FH_DISPLAY_EMA_K 0.6f
/* If the target hasn't shown up in any completed scan cycle for this long,
 * treat it as out of range rather than showing a stale reading - a bit
 * more than 2 full cycles (worst case: Bluetooth's 4-phase cycle is about
 * 2500+300+300+1500 =~ 4.6s). */
#define FH_LOST_MS 11000

#define FH_TONE_MIN_HZ 280.0f
#define FH_TONE_MAX_HZ 1800.0f
#define FH_TONE_VOLUME 0.35f

#define FH_VIBRO_MAX_MS 1400 /* pulse interval far / at the edge of range */
#define FH_VIBRO_MIN_MS 150 /* pulse interval right on top of the target */

typedef enum {
    FhTargetWifi = 0,
    FhTargetBt = 1,
    FhTargetDevice = 2, /* WiFi client devices (phones/laptops/...), not APs */
} FhTargetType;
#define FH_TARGET_TYPE_COUNT 3

typedef enum {
    FhStagePicking = 0,
    FhStageHoming = 1,
} FhStage;

typedef struct {
    char id[24];
    int16_t rssi;
    /* Marauder's AP-list (WiFi) or ble_devices-list (Bluetooth/Device)
     * index for this specific radio/device - for WiFi, one per BSSID/
     * band (a router broadcasting the same SSID on 2.4 and 5 GHz shows up
     * as two distinct indices with the same name). Present for all three
     * target types (the "list -d" and "list -b" formats share the same
     * "[idx][RSSI:n] ..." layout), but only used for matching in WiFi/BT
     * - Device mode keys by name (its MAC text) instead, since stations
     * are only ever identified by MAC, not by this list's index. */
    int32_t idx;
    uint8_t channel; /* WiFi only; 0 for Bluetooth/Device entries */
} FhPickEntry;

typedef enum {
    FhWorkerEvtStop = 1 << 0,
    FhWorkerEvtRxDone = 1 << 1,
} FhWorkerEvtFlags;
#define FH_WORKER_ALL_EVENTS (FhWorkerEvtStop | FhWorkerEvtRxDone)

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;

    FuriHalSerialHandle* serial;
    FuriStreamBuffer* rx_stream;
    FuriThread* rx_thread;
    volatile bool running;

    char fw_version[20];

    FhTargetType target_type;
    FhStage stage;
    uint8_t scan_phase;
    bool picking_done; /* first pick-list scan cycle has reported back at least once (scanning then keeps repeating in the background to grow/refresh the list) */
    uint32_t next_tick;

    uint8_t pick_count;
    uint8_t pick_cursor;
    FhPickEntry pick_entries[FH_PICK_MAX];

    char target_id[24];
    int32_t target_idx; /* WiFi/BT: the specific list index locked onto; unused for Device */
    bool have_rssi; /* at least one reading seen since locking onto target */
    uint32_t target_last_seen_tick;
    float current_rssi; /* EMA-smoothed dBm */

    bool audio_enabled;
    uint32_t last_vibro_ms;
} FhApp;

/* ---------- UART plumbing (identical pattern to WiFi Bug Sweep) ---------- */

static FuriThreadId fh_rx_thread_id = NULL;

static void fh_uart_irq_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* context) {
    FhApp* app = context;
    if(event == FuriHalSerialRxEventData) {
        uint8_t data = furi_hal_serial_async_rx(handle);
        furi_stream_buffer_send(app->rx_stream, &data, 1, 0);
        if(fh_rx_thread_id) furi_thread_flags_set(fh_rx_thread_id, FhWorkerEvtRxDone);
    }
}

static void fh_send_cmd(FhApp* app, const char* cmd) {
    if(!app->serial) return;
    furi_hal_serial_tx(app->serial, (const uint8_t*)cmd, strlen(cmd));
    furi_hal_serial_tx(app->serial, (const uint8_t*)"\n", 1);
}

/* ---------- line parsing (same formats/edge-cases as WiFi Bug Sweep) ---------- */

static bool fh_parse_name_and_rssi(
    const char* rest,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out) {
    char buf[80];
    strncpy(buf, rest, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char* toks[10];
    int n = 0;
    char* tok = strtok(buf, " ");
    while(tok && n < 10) {
        toks[n++] = tok;
        tok = strtok(NULL, " ");
    }
    if(n == 0) return false;
    int rssi_idx = n - 1;
    if(strcmp(toks[rssi_idx], "(selected)") == 0) rssi_idx--;
    if(rssi_idx < 0) return false;
    char* endp = NULL;
    long rssi_val = strtol(toks[rssi_idx], &endp, 10);
    if(endp == toks[rssi_idx] || *endp != '\0' || rssi_val > 0 || rssi_val < -127) return false;

    name_out[0] = '\0';
    size_t used = 0;
    for(int i = 0; i < rssi_idx; i++) {
        size_t tlen = strlen(toks[i]);
        if(used + tlen + (i > 0 ? 1 : 0) + 1 > name_out_size) break;
        if(i > 0) name_out[used++] = ' ';
        memcpy(&name_out[used], toks[i], tlen);
        used += tlen;
    }
    name_out[used] = '\0';
    if(name_out[0] == '\0') {
        strncpy(name_out, "(verstecktes SSID)", name_out_size - 1);
        name_out[name_out_size - 1] = '\0';
    }

    *rssi_out = (int16_t)rssi_val;
    return true;
}

/* "[<idx>][CH:<channel>] <essid> <rssi>[ (selected)]" */
static bool fh_parse_list_ap_line(
    const char* line,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out,
    int32_t* idx_out,
    uint8_t* channel_out) {
    if(line[0] != '[') return false;
    char* endp = NULL;
    long idx = strtol(&line[1], &endp, 10);
    if(endp == &line[1] || *endp != ']' || idx < 0 || idx > 255) return false;

    const char* ch_start = strstr(endp, "[CH:");
    if(!ch_start) return false;
    long channel = strtol(ch_start + 4, &endp, 10);
    if(endp == ch_start + 4 || *endp != ']' || channel < 0 || channel > 255) return false;
    const char* p = endp + 1;
    while(*p == ' ') p++;
    if(*p == '\0') return false;

    if(!fh_parse_name_and_rssi(p, name_out, name_out_size, rssi_out)) return false;
    *idx_out = (int32_t)idx;
    *channel_out = (uint8_t)channel;
    return true;
}

/* "[<idx>][RSSI:<rssi>] <name>" */
static bool fh_parse_list_ble_line(
    const char* line,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out,
    int32_t* idx_out) {
    if(line[0] != '[') return false;
    char* endp = NULL;
    long idx = strtol(&line[1], &endp, 10);
    if(endp == &line[1] || *endp != ']' || idx < 0 || idx > 255) return false;

    const char* p = strstr(endp, "[RSSI:");
    if(!p) return false;
    p += strlen("[RSSI:");
    long rssi = strtol(p, &endp, 10);
    if(endp == p || *endp != ']' || rssi > 0 || rssi < -127) return false;
    *rssi_out = (int16_t)rssi;
    *idx_out = (int32_t)idx;

    p = endp + 1;
    while(*p == ' ') p++;
    if(*p == '\0') {
        strncpy(name_out, "(kein Name)", name_out_size - 1);
        name_out[name_out_size - 1] = '\0';
    } else {
        strncpy(name_out, p, name_out_size - 1);
        name_out[name_out_size - 1] = '\0';
    }
    return true;
}

/* "<name, possibly empty> RSSI: <rssi>" - Marauder's native "foxhunt"
 * continuous stream, already filtered server-side to the one locked
 * target, so unlike the list-a/list-b formats there is no index/name to
 * match here - any successfully parsed line is a fresh reading. Matches
 * the LAST " RSSI: " occurrence so a name that happened to contain the
 * literal substring couldn't throw off parsing (not realistic for a real
 * SSID, just defensive). */
static bool
    fh_parse_sigstren_line(const char* line, int16_t* rssi_out) {
    static const char marker[] = " RSSI: ";
    const char* p = strstr(line, marker);
    if(!p) return false;
    const char* next;
    while((next = strstr(p + 1, marker)) != NULL) p = next;

    char* endp = NULL;
    long rssi = strtol(p + strlen(marker), &endp, 10);
    if(endp == p + strlen(marker) || *endp != '\0' || rssi > 0 || rssi < -127) return false;
    *rssi_out = (int16_t)rssi;
    return true;
}

static void fh_process_line(FhApp* app, const char* line) {
    if(strncmp(line, "Version: ", 9) == 0) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->fw_version, line + 9, sizeof(app->fw_version) - 1);
        app->fw_version[sizeof(app->fw_version) - 1] = '\0';
        furi_mutex_release(app->mutex);
        return;
    }

    if((app->target_type == FhTargetWifi || app->target_type == FhTargetBt) &&
       app->stage == FhStageHoming) {
        int16_t rssi;
        if(!fh_parse_sigstren_line(line, &rssi)) return;
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        uint32_t now = furi_get_tick();
        if(!app->have_rssi) {
            app->current_rssi = (float)rssi;
            app->have_rssi = true;
        } else {
            app->current_rssi += ((float)rssi - app->current_rssi) * FH_DISPLAY_EMA_K;
        }
        app->target_last_seen_tick = now;
        furi_mutex_release(app->mutex);
        return;
    }

    char name[24];
    int16_t rssi;
    int32_t idx = -1;
    uint8_t channel = 0;
    bool is_wifi = app->target_type == FhTargetWifi;
    bool ok = is_wifi ? fh_parse_list_ap_line(line, name, sizeof(name), &rssi, &idx, &channel) :
                         fh_parse_list_ble_line(line, name, sizeof(name), &rssi, &idx);
    if(!ok) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    if(app->stage == FhStagePicking) {
        /* Key on Marauder's own list index, never on name alone - a
         * router broadcasting the same SSID on 2.4 and 5 GHz (or several
         * APs with the same name) prints as several distinct indices with
         * identical text, and two different unnamed Bluetooth devices
         * both print as "(kein Name)" - merging those into one row by
         * name would hide all but the last one seen each cycle, and
         * locking onto "the name" during Homing would then flap between
         * unrelated radios'/devices' RSSI every cycle (which is exactly
         * the wildly-varying-signal/occasional-"no signal" symptom WiFi
         * AP homing had). Device mode has no such index (a station is
         * only ever identified by its MAC), so it stays keyed by name
         * (its MAC text) as before - MACs are unique on their own. */
        bool keyed_by_idx = is_wifi || app->target_type == FhTargetBt;
        bool found = false;
        for(uint8_t i = 0; i < app->pick_count; i++) {
            bool same = keyed_by_idx ? app->pick_entries[i].idx == idx :
                                        strcmp(app->pick_entries[i].id, name) == 0;
            if(same) {
                if(keyed_by_idx && strcmp(app->pick_entries[i].id, name) != 0) {
                    /* Marauder's BLE device table is capped (64/128
                     * entries); once full it evicts the oldest
                     * not-yet-locked device and reuses that same list
                     * index for whatever shows up next, so an idx can
                     * quietly start referring to a completely different
                     * physical device while Picking keeps running in
                     * the background. Re-sync the name here so the
                     * picker (and whatever idx gets locked on OK) always
                     * reflects whichever device Marauder currently has
                     * at that index - otherwise the row could still
                     * read e.g. "65\" QLED" while secretly tracking some
                     * unrelated nearby phone/earbuds that drifted into
                     * the same slot, which homes in on RSSI that has
                     * nothing to do with the real target's distance.
                     * Not a concern for WiFi: access_points never evicts
                     * (memoryGuardedAdd only ever appends or refuses). */
                    strncpy(app->pick_entries[i].id, name, sizeof(app->pick_entries[i].id) - 1);
                    app->pick_entries[i].id[sizeof(app->pick_entries[i].id) - 1] = '\0';
                }
                app->pick_entries[i].rssi = rssi;
                app->pick_entries[i].channel = channel;
                found = true;
                break;
            }
        }
        if(!found && app->pick_count < FH_PICK_MAX) {
            FhPickEntry* e = &app->pick_entries[app->pick_count];
            strncpy(e->id, name, sizeof(e->id) - 1);
            e->id[sizeof(e->id) - 1] = '\0';
            e->rssi = rssi;
            e->idx = idx;
            e->channel = channel;
            app->pick_count++;
        }
    } else if(strcmp(name, app->target_id) == 0) {
        /* Only Device mode (stays on the scan/list cycle) ever reaches
         * here in Homing - WiFi and BT Homing return earlier above via
         * the sigstren stream. */
        uint32_t now = furi_get_tick();
        if(!app->have_rssi) {
            app->current_rssi = (float)rssi;
            app->have_rssi = true;
        } else {
            app->current_rssi += ((float)rssi - app->current_rssi) * FH_DISPLAY_EMA_K;
        }
        app->target_last_seen_tick = now;
    }
    furi_mutex_release(app->mutex);
}

static int32_t fh_rx_worker(void* context) {
    FhApp* app = context;
    char line[FH_LINE_MAX];
    size_t line_len = 0;
    uint8_t buf[64];

    while(1) {
        uint32_t events =
            furi_thread_flags_wait(FH_WORKER_ALL_EVENTS, FuriFlagWaitAny, FuriWaitForever);
        if(events & FhWorkerEvtStop) break;
        if(!(events & FhWorkerEvtRxDone)) continue;

        size_t len;
        while((len = furi_stream_buffer_receive(app->rx_stream, buf, sizeof(buf), 0)) > 0) {
            for(size_t i = 0; i < len; i++) {
                char c = (char)buf[i];
                if(c == '\n' || c == '\r') {
                    if(line_len > 0) {
                        line[line_len] = '\0';
                        fh_process_line(app, line);
                        line_len = 0;
                    }
                } else if(line_len + 1 < sizeof(line)) {
                    line[line_len++] = c;
                }
            }
        }
    }
    return 0;
}

/* ---------- scan-cycle state machine (called from the main loop) ---------- */

static void fh_restart_scan(FhApp* app) {
    fh_send_cmd(app, "stopscan");
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->scan_phase = 0;
    app->picking_done = false;
    furi_mutex_release(app->mutex);
    app->next_tick = furi_get_tick();
}

static void fh_enter_picking(FhApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->stage = FhStagePicking;
    app->pick_count = 0;
    app->pick_cursor = 0;
    memset(app->pick_entries, 0, sizeof(app->pick_entries));
    app->have_rssi = false;
    furi_mutex_release(app->mutex);
    fh_restart_scan(app);
}

static void fh_run_cycle(FhApp* app) {
    uint32_t now = furi_get_tick();
    if(now < app->next_tick) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    bool picking = app->stage == FhStagePicking;
    FhTargetType type = app->target_type;
    uint8_t phase = app->scan_phase;
    int32_t target_idx = app->target_idx;
    furi_mutex_release(app->mutex);

    if(!picking && (type == FhTargetWifi || type == FhTargetBt)) {
        /* Homing a WiFi AP or a Bluetooth device: entering Homing already
         * sent "stopscan" (via fh_restart_scan), which both halts
         * whatever scan mode was running and resets scan_phase/next_tick
         * to fire immediately - give Marauder one gap to actually act on
         * it (foxhunt is silently ignored while a scan is still active),
         * then start the native continuous stream once and go quiet;
         * fh_process_line feeds every subsequent "<name> RSSI: <n>" line
         * straight into the display from here on, no further commands
         * needed until Back leaves Homing (which sends its own
         * "stopscan"). Device mode has no such stream wired up yet, so it
         * still falls through to the scan/list cycle below. */
        switch(phase) {
        case 0:
            app->scan_phase = 1;
            app->next_tick = now + furi_ms_to_ticks(FH_STOP_GAP_MS);
            break;
        case 1: {
            char cmd[32];
            snprintf(
                cmd, sizeof(cmd), "foxhunt -%c %ld", type == FhTargetWifi ? 'w' : 'b', (long)target_idx);
            fh_send_cmd(app, cmd);
            app->scan_phase = 2;
            break;
        }
        default:
            break;
        }
        return;
    }

    /* Picking now keeps re-scanning in a loop (same gap as Homing) rather
     * than stopping after one single cycle: WiFi's ~50-channel sweep in
     * FH_SCAN_MS often doesn't dwell long enough on every channel to
     * catch a beacon on the first pass (worse for 5 GHz, and for Device
     * mode, which only sees a station once it has talked to an
     * already-known AP), so a one-shot scan would frequently come back
     * empty or thin and need a manual re-trigger. Bluetooth's single
     * omnidirectional recon window is more reliable on the first try, but
     * keeps refreshing/growing the list here too rather than freezing it
     * - harmless, and keeps newly-appeared devices visible. */
    uint32_t gap_ms = FH_CYCLE_GAP_MS;

    if(type == FhTargetWifi || type == FhTargetDevice) {
        /* Client devices are discovered as a side effect of the very same
         * "scanall" AP/STA sniffing WiFi mode already uses - a station is
         * only ever noticed because it talked to an already-known AP
         * during that scan. Only the final readout command differs. */
        switch(phase) {
        case 0:
            fh_send_cmd(app, "scanall");
            app->scan_phase = 1;
            app->next_tick = now + furi_ms_to_ticks(FH_SCAN_MS);
            break;
        case 1:
            fh_send_cmd(app, "stopscan");
            app->scan_phase = 2;
            app->next_tick = now + furi_ms_to_ticks(FH_STOP_GAP_MS);
            break;
        default:
            fh_send_cmd(app, type == FhTargetWifi ? "list -a" : "list -d");
            app->scan_phase = 0;
            app->next_tick = now + furi_ms_to_ticks(gap_ms);
            if(picking) app->picking_done = true;
            break;
        }
    } else {
        switch(phase) {
        case 0:
            fh_send_cmd(app, "stopscan");
            app->scan_phase = 1;
            app->next_tick = now + furi_ms_to_ticks(FH_STOP_GAP_MS);
            break;
        case 1:
            fh_send_cmd(app, "recon ble");
            app->scan_phase = 2;
            app->next_tick = now + furi_ms_to_ticks(FH_SCAN_MS);
            break;
        case 2:
            fh_send_cmd(app, "stopscan");
            app->scan_phase = 3;
            app->next_tick = now + furi_ms_to_ticks(FH_STOP_GAP_MS);
            break;
        default:
            fh_send_cmd(app, "list -b");
            app->scan_phase = 0;
            app->next_tick = now + furi_ms_to_ticks(gap_ms);
            if(picking) app->picking_done = true;
            break;
        }
    }
}

/* ---------- UI ---------- */

static void fh_draw_bar(Canvas* canvas, int x, int y, int w, int h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int fill = (int)((w - 2) * frac);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
}

static void fh_draw_callback(Canvas* canvas, void* context) {
    FhApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    FhTargetType target_type = app->target_type;
    FhStage stage = app->stage;
    bool picking_done = app->picking_done;
    uint8_t pick_count = app->pick_count;
    uint8_t pick_cursor = app->pick_cursor;
    FhPickEntry pick_entries[FH_PICK_MAX];
    memcpy(pick_entries, app->pick_entries, sizeof(pick_entries));
    char target_id[24];
    strncpy(target_id, app->target_id, sizeof(target_id));
    target_id[sizeof(target_id) - 1] = '\0';
    bool have_rssi = app->have_rssi;
    float current_rssi = app->current_rssi;
    uint32_t last_seen = app->target_last_seen_tick;
    bool audio_enabled = app->audio_enabled;
    char fw_version[20];
    strncpy(fw_version, app->fw_version, sizeof(fw_version));
    fw_version[sizeof(fw_version) - 1] = '\0';
    furi_mutex_release(app->mutex);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "Fox Hunt");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(
        canvas,
        126,
        10,
        AlignRight,
        AlignBottom,
        target_type == FhTargetWifi ? "WiFi" : (target_type == FhTargetBt ? "BT" : "Geraete"));
    canvas_draw_line(canvas, 0, 12, 127, 12);
    /* Only while picking - in Homing this would sit right on top of the
     * locked-on target's name line just below it (same vertical band,
     * one left-aligned and long enough to collide with this one being
     * right-aligned), which is the overlapping-text glitch seen before. */
    if(fw_version[0] != '\0' && stage == FhStagePicking) {
        char fw_line[40];
        snprintf(fw_line, sizeof(fw_line), "Marauder %s", fw_version);
        canvas_draw_str_aligned(canvas, 126, 20, AlignRight, AlignBottom, fw_line);
    }

    if(stage == FhStagePicking) {
        if(pick_count == 0) {
            /* Scanning repeats continuously in the background now (see
             * fh_run_cycle) rather than stopping after one cycle, so
             * there is no dead end here needing a manual retry - just
             * keep saying so until something turns up. */
            canvas_draw_str(canvas, 2, 31, picking_done ? "Noch nichts gefunden..." : "Suche...");
            canvas_draw_str(canvas, 2, 63, "</>: WiFi/BT/Geraete");
        } else {
            uint8_t window_start =
                (pick_cursor >= FH_PICK_VISIBLE) ? pick_cursor - (FH_PICK_VISIBLE - 1) : 0;
            int row = 0;
            for(uint8_t i = window_start; i < pick_count && row < FH_PICK_VISIBLE; i++, row++) {
                char line[64];
                /* Show the channel for WiFi entries - the same SSID can
                 * appear twice (2.4 GHz and 5 GHz radios of one router),
                 * and this is the only way to tell those rows apart and
                 * deliberately pick one. */
                if(target_type == FhTargetWifi) {
                    snprintf(
                        line,
                        sizeof(line),
                        "%c%s CH%u %ddBm",
                        i == pick_cursor ? '>' : ' ',
                        pick_entries[i].id,
                        pick_entries[i].channel,
                        pick_entries[i].rssi);
                } else {
                    snprintf(
                        line,
                        sizeof(line),
                        "%c%s %ddBm",
                        i == pick_cursor ? '>' : ' ',
                        pick_entries[i].id,
                        pick_entries[i].rssi);
                }
                canvas_draw_str(canvas, 2, 31 + row * 9, line);
            }
            canvas_draw_line(canvas, 0, 53, 127, 53);
            canvas_draw_str(canvas, 2, 63, "Hoch/Runter OK:Start");
        }
    } else {
        /* Homing */
        char line[32];
        canvas_draw_str(canvas, 2, 24, target_id);

        uint32_t now = furi_get_tick();
        bool lost = !have_rssi || (now - last_seen) > furi_ms_to_ticks(FH_LOST_MS);

        if(lost) {
            canvas_draw_str(canvas, 2, 38, "Kein Signal");
            fh_draw_bar(canvas, 2, 44, 124, 10, 0.0f);
        } else {
            float frac =
                (current_rssi - (float)FH_RSSI_MIN) / (float)(FH_RSSI_MAX - FH_RSSI_MIN);
            fh_draw_bar(canvas, 2, 44, 124, 10, frac);

            snprintf(line, sizeof(line), "%ddBm", (int)current_rssi);
            canvas_draw_str(canvas, 2, 38, line);

            uint32_t age_s = (now - last_seen) / furi_ms_to_ticks(1000);
            snprintf(line, sizeof(line), "vor %lus", (unsigned long)age_s);
            canvas_draw_str_aligned(canvas, 126, 38, AlignRight, AlignBottom, line);
        }

        /* y=57 (6px above the baseline of the text below) was too tight -
         * FontSecondary's glyphs reach high enough above their baseline
         * that the line cut straight through "Zurueck:Liste OK:Ton an/
         * aus". Matches the Picking-stage divider's spacing (10px clear
         * above its own bottom-row text) instead of colliding with it. */
        canvas_draw_line(canvas, 0, 54, 127, 54);
        canvas_draw_str(
            canvas, 2, 63, audio_enabled ? "Zurueck:Liste OK:Ton aus" : "Zurueck:Liste OK:Ton an");
    }
}

static void fh_input_callback(InputEvent* input_event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, input_event, FuriWaitForever);
}

/* ---------- Lifecycle ---------- */

static FhApp* fh_app_alloc(void) {
    FhApp* app = malloc(sizeof(FhApp));
    memset(app, 0, sizeof(FhApp));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);
    app->audio_enabled = true;

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, fh_draw_callback, app);
    view_port_input_callback_set(app->view_port, fh_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    app->rx_stream = furi_stream_buffer_alloc(2048, 1);
    app->rx_thread = furi_thread_alloc_ex("FhUartRx", 2048, fh_rx_worker, app);
    furi_thread_start(app->rx_thread);
    fh_rx_thread_id = furi_thread_get_id(app->rx_thread);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, FH_UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, fh_uart_irq_cb, app, false);
    }

    return app;
}

static void fh_app_free(FhApp* app) {
    if(app->serial) {
        fh_send_cmd(app, "stopscan");
        furi_delay_ms(50);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
    }

    furi_thread_flags_set(fh_rx_thread_id, FhWorkerEvtStop);
    furi_thread_join(app->rx_thread);
    furi_thread_free(app->rx_thread);
    furi_stream_buffer_free(app->rx_stream);

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

    if(furi_hal_speaker_is_mine()) {
        furi_hal_speaker_stop();
        furi_hal_speaker_release();
    }

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);
    free(app);
}

int32_t wifi_bt_foxhunt_app_entry(void* p) {
    UNUSED(p);
    FhApp* app = fh_app_alloc();

    app->running = true;
    fh_enter_picking(app);
    fh_send_cmd(app, "info");

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        if(!app->serial) {
            /* nothing to do without a link - still let Back exit */
        } else {
            fh_run_cycle(app);
        }

        /* Audio feedback: tone frequency + vibration pulse rate both track
         * the latest smoothed reading. Updated every loop tick (not just on
         * new UART data) so the tone keeps sounding steadily between the
         * multi-second scan-cycle updates, same as a held note. */
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        FhStage stage = app->stage;
        bool have_rssi = app->have_rssi;
        float current_rssi = app->current_rssi;
        uint32_t last_seen = app->target_last_seen_tick;
        bool audio_enabled = app->audio_enabled;
        furi_mutex_release(app->mutex);

        uint32_t now = furi_get_tick();
        bool lost = !have_rssi || (now - last_seen) > furi_ms_to_ticks(FH_LOST_MS);
        bool homing_active = stage == FhStageHoming && !lost;

        float frac = 0.0f;
        if(homing_active) {
            frac = (current_rssi - (float)FH_RSSI_MIN) / (float)(FH_RSSI_MAX - FH_RSSI_MIN);
            if(frac < 0.0f) frac = 0.0f;
            if(frac > 1.0f) frac = 1.0f;
        }

        if(homing_active && audio_enabled) {
            float tone = FH_TONE_MIN_HZ + (FH_TONE_MAX_HZ - FH_TONE_MIN_HZ) * frac;
            if(furi_hal_speaker_is_mine() || furi_hal_speaker_acquire(10)) {
                furi_hal_speaker_start(tone, FH_TONE_VOLUME);
            }
            uint32_t interval =
                FH_VIBRO_MAX_MS - (uint32_t)((FH_VIBRO_MAX_MS - FH_VIBRO_MIN_MS) * frac);
            if(now - app->last_vibro_ms > interval) {
                app->last_vibro_ms = now;
                notification_message(app->notifications, &sequence_single_vibro);
            }
        } else if(furi_hal_speaker_is_mine()) {
            furi_hal_speaker_stop();
            furi_hal_speaker_release();
        }

        if(furi_message_queue_get(app->input_queue, &event, 80) == FuriStatusOk) {
            if(event.type == InputTypeLong && event.key == InputKeyBack) {
                exit_loop = true;
            } else if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    if(app->stage == FhStageHoming) {
                        fh_enter_picking(app);
                    } else {
                        exit_loop = true;
                    }
                } else if(event.key == InputKeyOk && app->stage == FhStageHoming) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    app->audio_enabled = !app->audio_enabled;
                    furi_mutex_release(app->mutex);
                } else if(event.key == InputKeyOk && app->stage == FhStagePicking) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    bool have_entries = app->pick_count > 0;
                    if(have_entries) {
                        strncpy(
                            app->target_id,
                            app->pick_entries[app->pick_cursor].id,
                            sizeof(app->target_id) - 1);
                        app->target_id[sizeof(app->target_id) - 1] = '\0';
                        app->target_idx = app->pick_entries[app->pick_cursor].idx;
                        app->stage = FhStageHoming;
                        app->have_rssi = false;
                    }
                    furi_mutex_release(app->mutex);
                    if(have_entries) {
                        fh_restart_scan(app);
                    } else if(app->picking_done) {
                        /* Nothing found yet: scanning already repeats on
                         * its own, but let OK force an immediate retry
                         * instead of waiting out the current gap. */
                        fh_restart_scan(app);
                    }
                } else if(
                    event.key == InputKeyUp && app->stage == FhStagePicking &&
                    app->pick_count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->pick_cursor > 0) app->pick_cursor--;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyDown && app->stage == FhStagePicking &&
                    app->pick_count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->pick_cursor + 1 < app->pick_count) app->pick_cursor++;
                    furi_mutex_release(app->mutex);
                } else if(
                    (event.key == InputKeyLeft || event.key == InputKeyRight) &&
                    app->stage == FhStagePicking) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(event.key == InputKeyRight) {
                        app->target_type = (FhTargetType)((app->target_type + 1) % FH_TARGET_TYPE_COUNT);
                    } else {
                        app->target_type = (FhTargetType)((app->target_type + FH_TARGET_TYPE_COUNT - 1) %
                                                            FH_TARGET_TYPE_COUNT);
                    }
                    furi_mutex_release(app->mutex);
                    fh_enter_picking(app);
                }
            }
        }

        view_port_update(app->view_port);
    }

    app->running = false;
    fh_app_free(app);
    return 0;
}
