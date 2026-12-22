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
#include <ctype.h>

/*
 * WiFi Bug Sweep - the 2.4/5 GHz sibling of the Sub-GHz Bug Sweep app.
 *
 * The Flipper has no WiFi/BT radio of its own, so this talks over the GPIO
 * UART (pins 13/14, 115200 8N1 - the same pair every "dev board" style GPIO
 * module for the Flipper uses) to an attached ESP32 running Marauder
 * firmware. Confirmed against the user's own board: hardware ESP32-C5,
 * Marauder v1.10.1, native 2.4 GHz + 5 GHz dual-band.
 *
 * Four modes, cycled with Left/Right:
 *
 *  - WiFi:       drives periodic "scanall" / "stopscan" / "list -a" cycles.
 *                Marauder's own "list -a" (CommandLine.cpp, LIST_AP_CMD,
 *                the "-a" branch) prints one line per known access point as
 *                "[<index>][CH:<channel>] <essid> <rssi>" (optionally
 *                followed by " (selected)") - this is parsed directly, keyed
 *                by ESSID. Like the Sub-GHz Bug Sweep, OK re-learns the
 *                current set of APs as the known baseline; anything NOT in
 *                that baseline that keeps reappearing over several cycles is
 *                flagged - i.e. a WiFi transmitter that showed up after you
 *                learned the room and stuck around (a planted AP/camera),
 *                not just "any router".
 *
 *  - Drohne:     drives Marauder's own built-in Remote ID detector
 *                ("remoteid scan" once, then "remoteid list" every couple of
 *                seconds). Any drone broadcasting Remote ID is itself the
 *                alert - no baseline needed. Marauder's own serial format for
 *                "remoteid list" is "<index> <rssi> <id> [<distance>km]" per
 *                line, which is parsed directly.
 *
 *  - Bewegung:   drives Marauder's own CSI-based WiFi motion sensor
 *                ("csimotion"). Runs "scanall"/"stopscan"/"list -a" like
 *                WiFi mode, but shows the parsed APs as a scrollable pick
 *                list instead (Up/Down to move, OK to pick) - the bracketed
 *                index "list -a" prints for an AP IS the same "AP index"
 *                csi_motion_obj.start() wants (both read the same
 *                access_points list), so "csimotion start <n>" is sent with
 *                the exact index that was shown, not a guess. From there the
 *                ESP32 does all the work and streams a status line on its
 *                own roughly once a second: "CSI motion | state=... |
 *                motion=... | reliability=... | ... | calibration=...%% |
 *                ..." - parsed for the "state"/"motion"/"reliability"/
 *                "calibration" fields (exact field names and format
 *                confirmed against Marauder's own CsiMotionMonitor.cpp). The
 *                first ~30s are always "CALIBRATING" and the board must be
 *                kept still during that window, same as in the official
 *                companion app. OK then sends "csimotion recalibrate" to
 *                reset the baseline (e.g. after moving the board/furniture).
 *
 *  - Bluetooth:  same idea as WiFi mode but for BLE: "stopscan" / "recon ble"
 *                / "stopscan" / "list -b" cycles. The extra "stopscan"
 *                right before "recon ble" is required, not cosmetic -
 *                Marauder's own RECON_CMD handler refuses to start Recon at
 *                all while wifi_scan_obj.scanning() is still true (prints
 *                "Stop the current scan before starting Recon" and does
 *                nothing), so without a settle gap first, "recon ble" can
 *                silently no-op forever. Marauder's "list -b" (the "-b"
 *                branch of LIST_AP_CMD) prints "[<index>][RSSI:<rssi>]
 *                <name>" per seen BLE device - parsed directly, keyed by
 *                name. Caveat: unlike "list -a", "list -b" does not expose
 *                a BLE address, only the advertised name and RSSI, so two
 *                different unnamed devices can't be told apart and will
 *                collapse into one entry; named devices (most
 *                beacons/trackers/headphones) work fine. Also needs the
 *                ESP32 firmware build to have Bluetooth compiled in
 *                (HAS_BT) - confirmed present in the "MARAUDER_C5"/
 *                "XIAO_ESP32_C5" board profiles in Marauder's own
 *                configs.h.
 */

#define WBS_UART_BAUD 115200
#define WBS_LINE_MAX 160
#define WBS_MAX_ENTRIES 20
#define WBS_STALE_MS 15000
#define WBS_KNOWN_HITS 3
#define WBS_ALARM_PULSE_MS 900

#define WBS_WIFI_SCAN_MS 2500
#define WBS_WIFI_STOP_GAP_MS 300
#define WBS_WIFI_CYCLE_GAP_MS 1500
#define WBS_DRONE_LIST_MS 2000
#define WBS_MOTION_IDLE_MS 60000
#define WBS_MOTION_PICK_MS 4000
#define WBS_PICK_MAX 8
#define WBS_PICK_VISIBLE 3
#define WBS_VISIBLE_ROWS 3

/* Content area starts below the title/firmware-version header block (which
 * occupies y=0..~20) and ends above the footer separator at y=53. Rows used
 * to start at y=24 with an 11px pitch, which visually clashed with the
 * firmware-version line baseline at y=20 - its glyphs (ascenders included)
 * reach up to roughly that same y=24 top edge of the first row. Starting
 * further down with a slightly tighter pitch keeps every row clear of it
 * while still leaving 3 rows (or the AP picker's 3 visible rows) comfortably
 * inside the content area. */
#define WBS_CONTENT_Y0 31
#define WBS_CONTENT_ROW_H 9
#define WBS_CONTENT_Y1 (WBS_CONTENT_Y0 + 14) /* second line of a two-line message */

typedef enum {
    WbsModeWifi = 0,
    WbsModeDrone = 1,
    WbsModeMotion = 2,
    WbsModeBluetooth = 3,
} WbsMode;
#define WBS_MODE_COUNT 4

/* Bewegung (CSI motion) sub-phases, kept in app->phase while mode ==
 * WbsModeMotion: 0 = scanning, 1 = stopping, 2 = requesting "list -a",
 * 3 = scan done, waiting for the user to pick one with Up/Down + OK,
 * 4 = csimotion running on the chosen AP. */
#define WBS_MOTION_PHASE_PICK_WAIT 3
#define WBS_MOTION_PHASE_RUNNING 4

typedef struct {
    char id[24];
    char extra[16];
    int16_t rssi;
    uint32_t last_tick;
    uint32_t hits; /* also reused, for Bewegung's picker entries only, to
                    * hold the real Marauder AP index parsed from
                    * "list -a" - that's the number "csimotion start"
                    * needs, so no separate field for it. */
    bool known;
    bool alarm;
    bool used;
} WbsEntry;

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

    WbsMode mode;
    WbsEntry entries[WBS_MAX_ENTRIES];
    bool any_alarm;
    uint32_t last_pulse_tick;

    uint32_t next_tick;
    uint8_t phase;

    char status[24];
    char fw_version[20]; /* from the ESP32's own "info" response, e.g.
                          * "v1.10.1" - shown in the title bar so it's
                          * always visible which Marauder build is
                          * actually running (several commands/formats in
                          * this file differ across Marauder versions). */

    /* Bewegung (CSI motion) mode: AP picker (phase 0-3), then a single
     * fused sensor reading once csimotion is running (phase 4) */
    uint8_t pick_count;
    uint8_t pick_cursor;
    WbsEntry pick_entries[WBS_PICK_MAX];

    char motion_state[12];
    uint8_t motion_score;
    uint8_t motion_reliability;
    uint8_t motion_calib;
    uint8_t motion_rate; /* CSI samples/sec actually received (diagnostic) */
    uint8_t motion_channel; /* WiFi channel csimotion is actually tuned to */
    bool motion_alarm;

    /* Maintenance: long-press Back sends "update -s" (SD-card firmware
     * update) to the ESP32 instead of exiting the app - a deliberate
     * gesture so it can't happen by accident. sd_update_sent latches so
     * the confirmation banner stays up even though the ESP32 goes dark
     * mid-flash and stops answering "info". */
    bool sd_update_sent;
    uint32_t sd_update_sent_tick;
} WifiBugsweepApp;

/* ---------- UART plumbing (furi_hal_serial, same HAL every GPIO companion
 * app for the Flipper uses - the standard way to talk to a dev board) ---- */

typedef enum {
    WbsWorkerEvtStop = (1 << 0),
    WbsWorkerEvtRxDone = (1 << 1),
} WbsWorkerEvtFlags;
#define WBS_WORKER_ALL_EVENTS (WbsWorkerEvtStop | WbsWorkerEvtRxDone)

static FuriThreadId wbs_rx_thread_id = NULL;

static void wbs_uart_irq_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* context) {
    WifiBugsweepApp* app = context;
    if(event == FuriHalSerialRxEventData) {
        uint8_t data = furi_hal_serial_async_rx(handle);
        furi_stream_buffer_send(app->rx_stream, &data, 1, 0);
        if(wbs_rx_thread_id) furi_thread_flags_set(wbs_rx_thread_id, WbsWorkerEvtRxDone);
    }
}

static void wbs_send_cmd(WifiBugsweepApp* app, const char* cmd) {
    if(!app->serial) return;
    furi_hal_serial_tx(app->serial, (const uint8_t*)cmd, strlen(cmd));
    furi_hal_serial_tx(app->serial, (const uint8_t*)"\n", 1);
}

/* ---------- line parsing ---------- */

/* "key=value | ..." field extraction for Marauder's "CSI motion | state=...
 * | motion=... | reliability=... | ... | calibration=...%% | ..." status
 * line (CsiMotionMonitor::printStatus). Values are bounded by the next
 * '|' rather than whitespace, since state=LOW DATA itself contains a
 * space. */
static void wbs_extract_field(const char* line, const char* key, char* out, size_t out_size) {
    out[0] = '\0';
    const char* p = strstr(line, key);
    if(!p) return;
    p += strlen(key);
    size_t n = 0;
    while(p[n] != '\0' && p[n] != '|' && n + 1 < out_size) n++;
    while(n > 0 && p[n - 1] == ' ') n--;
    memcpy(out, p, n);
    out[n] = '\0';
}

static uint8_t wbs_extract_u8(const char* line, const char* key) {
    const char* p = strstr(line, key);
    if(!p) return 0;
    int val = atoi(p + strlen(key));
    if(val < 0) val = 0;
    if(val > 255) val = 255;
    return (uint8_t)val;
}

/* Shared tail-parsing for both "list -a" and similar bracketed-list lines:
 * 'rest' is everything after the "] " prefix, i.e. "<name...> <rssi>[
 * (selected)]" - split on spaces, the last token is "(selected)" or the
 * rssi, the one before a lingering "(selected)" is the rssi, and
 * everything before that is the name (rejoined, since an ESSID/BLE name
 * can itself contain spaces). */
static bool wbs_parse_name_and_rssi(
    const char* rest,
    int idx,
    int* idx_out,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out) {
    /* This runs on the UART RX worker thread, which only has a small
     * (2KB) stack - keep these local buffers small. A WiFi SSID is at
     * most 32 bytes (802.11 spec), so "<essid> <rssi> (selected)" never
     * gets anywhere near 80 bytes, and an SSID practically never
     * tokenizes into more than a handful of space-separated words. */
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

    *idx_out = idx;
    *rssi_out = (int16_t)rssi_val;
    return true;
}

/* Marauder's "list -a" line: "[<idx>][CH:<channel>] <essid> <rssi>[
 * (selected)]" (CommandLine.cpp, LIST_AP_CMD, the "-a" branch). The index
 * in brackets is the AP's real position in Marauder's own access_points
 * list - the exact number csimotion/other AP-index commands expect. */
static bool wbs_parse_list_ap_line(
    const char* line,
    int* idx_out,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out) {
    if(line[0] != '[') return false;
    char* endp = NULL;
    long idx = strtol(&line[1], &endp, 10);
    if(endp == &line[1] || *endp != ']' || idx < 0 || idx > 255) return false;

    const char* p = strstr(endp, "[CH:");
    if(!p) return false;
    p = strchr(p, ']');
    if(!p) return false;
    p++;
    while(*p == ' ') p++;
    if(*p == '\0') return false;

    return wbs_parse_name_and_rssi(p, idx, idx_out, name_out, name_out_size, rssi_out);
}

/* Marauder's "list -b" line: "[<idx>][RSSI:<rssi>] <name>" (CommandLine.cpp,
 * LIST_AP_CMD, the "-b" branch, BLE devices found via "recon ble"). No BLE
 * address is printed here, only name + RSSI. */
static bool wbs_parse_list_ble_line(
    const char* line,
    char* name_out,
    size_t name_out_size,
    int16_t* rssi_out) {
    if(line[0] != '[') return false;
    const char* p = strstr(line, "[RSSI:");
    if(!p) return false;
    p += strlen("[RSSI:");
    char* endp = NULL;
    long rssi = strtol(p, &endp, 10);
    if(endp == p || *endp != ']' || rssi > 0 || rssi < -127) return false;
    *rssi_out = (int16_t)rssi;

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

static WbsEntry* wbs_find_or_alloc(WifiBugsweepApp* app, const char* id) {
    WbsEntry* oldest = NULL;
    for(int i = 0; i < WBS_MAX_ENTRIES; i++) {
        WbsEntry* e = &app->entries[i];
        if(e->used && strcmp(e->id, id) == 0) return e;
        if(!e->used) return e;
        if(!oldest || e->last_tick < oldest->last_tick) oldest = e;
    }
    return oldest;
}

static void wbs_process_line(WifiBugsweepApp* app, const char* line) {
    uint32_t now = furi_get_tick();

    /* Marauder's "info" command prints a "Version: v1.xx.y" line
     * (lang_var.h, text4_21 = "Version: ") - grab it once, in every mode,
     * so the running firmware version is always visible on screen. Several
     * commands/formats this app relies on (CSI motion, "list -b", even
     * whether "scanap" exists at all) changed between Marauder versions. */
    if(strncmp(line, "Version: ", 9) == 0) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->fw_version, line + 9, sizeof(app->fw_version) - 1);
        app->fw_version[sizeof(app->fw_version) - 1] = '\0';
        furi_mutex_release(app->mutex);
        return;
    }

    if(app->mode == WbsModeMotion) {
        int idx;
        char essid[24];
        int16_t rssi;
        if(wbs_parse_list_ap_line(line, &idx, essid, sizeof(essid), &rssi)) {
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            if(app->pick_count < WBS_PICK_MAX) {
                WbsEntry* e = &app->pick_entries[app->pick_count];
                strncpy(e->id, essid, sizeof(e->id) - 1);
                e->id[sizeof(e->id) - 1] = '\0';
                e->rssi = rssi;
                e->hits = (uint32_t)idx;
                e->used = true;
                app->pick_count++;
            }
            furi_mutex_release(app->mutex);
            return;
        }

        if(!strstr(line, "CSI motion")) return;
        char state[12];
        wbs_extract_field(line, "state=", state, sizeof(state));
        if(state[0] == '\0') return;
        uint8_t motion = wbs_extract_u8(line, "motion=");
        uint8_t reliability = wbs_extract_u8(line, "reliability=");
        uint8_t calib = wbs_extract_u8(line, "calibration=");
        /* Diagnostics only - not shown anywhere else - to tell "zero CSI
         * frames ever arrive" (rate stays 0, likely wrong band/channel or
         * a CSI-driver problem) apart from "frames arrive but too few/
         * unreliable for the model's thresholds" (rate > 0, still LOW
         * DATA/POSSIBLE). "channel=" also tells 2.4 vs 5 GHz (>14 = 5GHz)
         * for the AP actually picked, which the picker list itself never
         * shows. */
        uint8_t rate = wbs_extract_u8(line, "rate=");
        uint8_t channel = wbs_extract_u8(line, "channel=");

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->motion_state, state, sizeof(app->motion_state) - 1);
        app->motion_state[sizeof(app->motion_state) - 1] = '\0';
        app->motion_score = motion;
        app->motion_reliability = reliability;
        app->motion_calib = calib;
        app->motion_rate = rate;
        app->motion_channel = channel;
        /* MOTION requires 2 consecutive high-confidence samples on the
         * firmware side already (its own hysteresis) - treat it, and only
         * it, as the alert; POSSIBLE/STILL/CALIBRATING stay silent. */
        app->motion_alarm = (strcmp(state, "MOTION") == 0);
        furi_mutex_release(app->mutex);
        return;
    }

    if(app->mode == WbsModeDrone) {
        /* "<idx> <rssi> <id> [<dist>km]" straight from Marauder's own
         * remoteIdLabel() - parse positionally. */
        int idx;
        char rest[WBS_LINE_MAX];
        if(sscanf(line, "%d %[^\n]", &idx, rest) != 2) return;
        char* tok = strtok(rest, " ");
        if(!tok) return;
        /* first token of 'rest' must be the rssi (a negative number) */
        char* endp = NULL;
        long rssi_val = strtol(tok, &endp, 10);
        if(endp == tok || rssi_val > 0 || rssi_val < -127) return;
        char* id_tok = strtok(NULL, " ");
        if(!id_tok) return;

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        WbsEntry* e = wbs_find_or_alloc(app, id_tok);
        if(e) {
            if(!e->used || strcmp(e->id, id_tok) != 0) {
                strncpy(e->id, id_tok, sizeof(e->id) - 1);
                e->id[sizeof(e->id) - 1] = '\0';
                e->hits = 0;
                e->extra[0] = '\0';
            }
            e->used = true;
            e->rssi = (int16_t)rssi_val;
            e->last_tick = now;
            e->hits++;
            e->known = false;
            e->alarm = true; /* any drone Remote ID hit is itself the alert */
            char* dist_tok = strtok(NULL, " ");
            if(dist_tok) {
                strncpy(e->extra, dist_tok, sizeof(e->extra) - 1);
                e->extra[sizeof(e->extra) - 1] = '\0';
            }
        }
        furi_mutex_release(app->mutex);
        return;
    }

    char name[24];
    int16_t rssi = -100;
    bool ok;
    if(app->mode == WbsModeBluetooth) {
        ok = wbs_parse_list_ble_line(line, name, sizeof(name), &rssi);
    } else {
        int idx;
        ok = wbs_parse_list_ap_line(line, &idx, name, sizeof(name), &rssi);
    }
    if(!ok) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    WbsEntry* e = wbs_find_or_alloc(app, name);
    if(e) {
        bool is_new = !e->used || strcmp(e->id, name) != 0;
        if(is_new) {
            strncpy(e->id, name, sizeof(e->id) - 1);
            e->id[sizeof(e->id) - 1] = '\0';
            e->hits = 0;
            e->known = false;
            e->extra[0] = '\0';
        }
        e->used = true;
        e->rssi = rssi;
        e->last_tick = now;
        e->hits++;
        if(!e->known && e->hits >= WBS_KNOWN_HITS) e->alarm = true;
    }
    furi_mutex_release(app->mutex);
}

static int32_t wbs_rx_worker(void* context) {
    WifiBugsweepApp* app = context;
    char line[WBS_LINE_MAX];
    size_t line_len = 0;
    uint8_t buf[64];

    while(1) {
        uint32_t events =
            furi_thread_flags_wait(WBS_WORKER_ALL_EVENTS, FuriFlagWaitAny, FuriWaitForever);
        if(events & WbsWorkerEvtStop) break;
        if(!(events & WbsWorkerEvtRxDone)) continue;

        size_t len;
        while((len = furi_stream_buffer_receive(app->rx_stream, buf, sizeof(buf), 0)) > 0) {
            for(size_t i = 0; i < len; i++) {
                char c = (char)buf[i];
                if(c == '\n' || c == '\r') {
                    if(line_len > 0) {
                        line[line_len] = '\0';
                        wbs_process_line(app, line);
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

static void wbs_clear_entries(WifiBugsweepApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    memset(app->entries, 0, sizeof(app->entries));
    app->any_alarm = false;
    furi_mutex_release(app->mutex);
}

static void wbs_learn_baseline(WifiBugsweepApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    for(int i = 0; i < WBS_MAX_ENTRIES; i++) {
        if(app->entries[i].used) {
            app->entries[i].known = true;
            app->entries[i].alarm = false;
            app->entries[i].hits = 0;
        }
    }
    app->any_alarm = false;
    furi_mutex_release(app->mutex);
}

static void wbs_prune_and_check(WifiBugsweepApp* app) {
    uint32_t now = furi_get_tick();
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    bool any = false;
    for(int i = 0; i < WBS_MAX_ENTRIES; i++) {
        WbsEntry* e = &app->entries[i];
        if(!e->used) continue;
        if(now - e->last_tick > furi_ms_to_ticks(WBS_STALE_MS)) {
            memset(e, 0, sizeof(*e));
            continue;
        }
        if(e->alarm) any = true;
    }
    if(app->motion_alarm) any = true;
    app->any_alarm = any;
    furi_mutex_release(app->mutex);
}

static void wbs_enter_mode(WifiBugsweepApp* app, WbsMode mode) {
    wbs_send_cmd(app, "stopscan");
    wbs_clear_entries(app);
    app->mode = mode;
    app->phase = 0;
    app->next_tick = furi_get_tick();

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->pick_count = 0;
    app->pick_cursor = 0;
    memset(app->pick_entries, 0, sizeof(app->pick_entries));
    app->motion_state[0] = '\0';
    app->motion_score = 0;
    app->motion_reliability = 0;
    app->motion_calib = 0;
    app->motion_rate = 0;
    app->motion_channel = 0;
    app->motion_alarm = false;
    furi_mutex_release(app->mutex);

    const char* label = mode == WbsModeWifi      ? "WLAN" :
                         mode == WbsModeDrone     ? "Drohne" :
                         mode == WbsModeMotion    ? "Bewegung" :
                                                     "Bluetooth";
    snprintf(app->status, sizeof(app->status), "%s", label);
}

static void wbs_run_cycle(WifiBugsweepApp* app) {
    uint32_t now = furi_get_tick();
    if(now < app->next_tick) return;

    if(app->mode == WbsModeWifi) {
        switch(app->phase) {
        case 0:
            wbs_send_cmd(app, "scanall");
            app->phase = 1;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_SCAN_MS);
            break;
        case 1:
            wbs_send_cmd(app, "stopscan");
            app->phase = 2;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_STOP_GAP_MS);
            break;
        default:
            wbs_send_cmd(app, "list -a");
            app->phase = 0;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_CYCLE_GAP_MS);
            break;
        }
    } else if(app->mode == WbsModeDrone) {
        if(app->phase == 0) {
            wbs_send_cmd(app, "remoteid scan");
            app->phase = 1;
            app->next_tick = now + furi_ms_to_ticks(WBS_DRONE_LIST_MS);
        } else {
            wbs_send_cmd(app, "remoteid list");
            app->next_tick = now + furi_ms_to_ticks(WBS_DRONE_LIST_MS);
        }
    } else if(app->mode == WbsModeBluetooth) {
        /* Marauder's "recon ble" (unlike "scanall") refuses to start at all
         * while it still thinks any scan is active - CommandLine.cpp's
         * RECON_CMD handler checks "if (wifi_scan_obj.scanning())" and, if
         * so, just prints "Stop the current scan before starting Recon"
         * and does nothing, silently, forever. So always force a
         * "stopscan" and give the ESP32 a moment to actually settle
         * *immediately* before every "recon ble", not just once when the
         * mode is first entered. */
        switch(app->phase) {
        case 0:
            wbs_send_cmd(app, "stopscan");
            app->phase = 1;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_STOP_GAP_MS);
            break;
        case 1:
            wbs_send_cmd(app, "recon ble");
            app->phase = 2;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_SCAN_MS);
            break;
        case 2:
            wbs_send_cmd(app, "stopscan");
            app->phase = 3;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_STOP_GAP_MS);
            break;
        default:
            wbs_send_cmd(app, "list -b");
            app->phase = 0;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_CYCLE_GAP_MS);
            break;
        }
    } else {
        /* Bewegung: scan for APs, let the user pick one with Up/Down + OK
         * (handled in the input loop, which sends "csimotion start
         * <picked index>" and advances to WBS_MOTION_PHASE_RUNNING), then
         * nothing more to send - the ESP32 streams its own status line
         * about once a second on its own for as long as csimotion runs. */
        switch(app->phase) {
        case 0:
            wbs_send_cmd(app, "scanall");
            app->phase = 1;
            app->next_tick = now + furi_ms_to_ticks(WBS_MOTION_PICK_MS);
            break;
        case 1:
            wbs_send_cmd(app, "stopscan");
            app->phase = 2;
            app->next_tick = now + furi_ms_to_ticks(WBS_WIFI_STOP_GAP_MS);
            break;
        case 2:
            wbs_send_cmd(app, "list -a");
            app->phase = WBS_MOTION_PHASE_PICK_WAIT;
            app->next_tick = now + furi_ms_to_ticks(WBS_MOTION_IDLE_MS);
            break;
        default:
            /* WBS_MOTION_PHASE_PICK_WAIT: waiting on the user.
             * WBS_MOTION_PHASE_RUNNING: csimotion already running, the
             * ESP32 streams status on its own. Nothing to do either way. */
            app->next_tick = now + furi_ms_to_ticks(WBS_MOTION_IDLE_MS);
            break;
        }
    }
}

/* ---------- UI ---------- */

static void wbs_draw_callback(Canvas* canvas, void* context) {
    WifiBugsweepApp* app = context;

    /* This runs on the GUI service's own (small, shared) stack, not the
     * app's thread - so no full-array stack copies here (that overflowed
     * it once already). Hold the mutex for the whole draw instead and read
     * app->entries/app->pick_entries by index; only tiny scalars get
     * copied out. */
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    WbsMode mode = app->mode;
    uint8_t phase = app->phase;
    char status[24];
    strncpy(status, app->status, sizeof(status));
    char motion_state[12];
    strncpy(motion_state, app->motion_state, sizeof(motion_state));
    motion_state[sizeof(motion_state) - 1] = '\0';
    uint8_t motion_score = app->motion_score;
    uint8_t motion_reliability = app->motion_reliability;
    uint8_t motion_calib = app->motion_calib;
    uint8_t motion_rate = app->motion_rate;
    uint8_t motion_channel = app->motion_channel;
    uint8_t pick_count = app->pick_count;
    uint8_t pick_cursor = app->pick_cursor;
    char fw_version[20];
    strncpy(fw_version, app->fw_version, sizeof(fw_version));
    fw_version[sizeof(fw_version) - 1] = '\0';
    bool sd_update_sent = app->sd_update_sent;

    canvas_clear(canvas);

    if(sd_update_sent) {
        /* Dedicated full screen once "update -s" has gone out - the ESP32
         * stops answering "info" mid-flash, so the normal UI below would
         * just show stale data. Nothing more to do here but wait. */
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str(canvas, 2, 12, "SD-Update gesendet");
        canvas_set_font(canvas, FontSecondary);
        canvas_draw_str(canvas, 2, 28, "ESP32 flasht von");
        canvas_draw_str(canvas, 2, 38, "SD: /update.bin");
        canvas_draw_str(canvas, 2, 52, "Warten, nicht trennen!");
        canvas_draw_str(canvas, 2, 63, "Danach: Flipper trennen");
        furi_mutex_release(app->mutex);
        return;
    }
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "WiFi Bug Sweep");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, 126, 10, AlignRight, AlignBottom, status);
    canvas_draw_line(canvas, 0, 12, 127, 12);
    if(fw_version[0] != '\0') {
        char fw_line[40];
        snprintf(fw_line, sizeof(fw_line), "Marauder %s", fw_version);
        canvas_draw_str_aligned(canvas, 126, 20, AlignRight, AlignBottom, fw_line);
    }

    if(mode == WbsModeMotion && phase < WBS_MOTION_PHASE_PICK_WAIT) {
        canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, "Suche APs...");
    } else if(mode == WbsModeMotion && phase == WBS_MOTION_PHASE_PICK_WAIT) {
        if(pick_count == 0) {
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, "Kein AP gefunden");
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y1, "OK: nochmal scannen");
        } else {
            uint8_t window_start =
                (pick_cursor >= WBS_PICK_VISIBLE) ? pick_cursor - (WBS_PICK_VISIBLE - 1) : 0;
            int row = 0;
            for(uint8_t i = window_start; i < pick_count && row < WBS_PICK_VISIBLE; i++, row++) {
                char line[64];
                snprintf(
                    line,
                    sizeof(line),
                    "%c%s %ddBm",
                    i == pick_cursor ? '>' : ' ',
                    app->pick_entries[i].id,
                    app->pick_entries[i].rssi);
                canvas_draw_str(canvas, 2, WBS_CONTENT_Y0 + row * WBS_CONTENT_ROW_H, line);
            }
        }
    } else if(mode == WbsModeMotion) {
        char line1[32];
        if(motion_state[0] == '\0') {
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, "Starte...");
        } else if(strcmp(motion_state, "CALIBRATING") == 0) {
            snprintf(line1, sizeof(line1), "Kalibriere: %u%%", motion_calib);
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, line1);
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y1, "Board still halten!");
        } else {
            const char* label = strcmp(motion_state, "MOTION") == 0     ? "BEWEGUNG!" :
                                 strcmp(motion_state, "POSSIBLE") == 0  ? "evtl. Bewegung" :
                                 strcmp(motion_state, "STILL") == 0     ? "Ruhig" :
                                 strcmp(motion_state, "LOW DATA") == 0  ? "zu wenig Daten" :
                                                                          motion_state;
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, label);
            snprintf(line1, sizeof(line1), "M:%u R:%u", motion_score, motion_reliability);
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0 + WBS_CONTENT_ROW_H, line1);
            /* Diagnostic row: Rate is CSI samples/sec actually captured
             * (0 here, persistently, is the tell that nothing is being
             * received at all - wrong band/channel or a CSI capture
             * problem - vs. a nonzero-but-too-low rate, which points at
             * the model's thresholds instead). Ch is the channel csimotion
             * is actually tuned to (>14 = 5 GHz), which the AP picker list
             * above never shows. */
            char line2[32];
            snprintf(line2, sizeof(line2), "Rate:%u Ch:%u", motion_rate, motion_channel);
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0 + 2 * WBS_CONTENT_ROW_H, line2);
        }
    } else {
        int row = 0;
        int shown = 0;
        for(int i = 0; i < WBS_MAX_ENTRIES && shown < WBS_VISIBLE_ROWS; i++) {
            if(!app->entries[i].used) continue;
            char line[64];
            if(mode == WbsModeDrone) {
                snprintf(
                    line,
                    sizeof(line),
                    "%s %ddBm%s%s",
                    app->entries[i].id,
                    app->entries[i].rssi,
                    app->entries[i].extra[0] ? " " : "",
                    app->entries[i].extra);
            } else {
                snprintf(
                    line,
                    sizeof(line),
                    "%s %ddBm %s",
                    app->entries[i].id,
                    app->entries[i].rssi,
                    app->entries[i].known ? "" : (app->entries[i].alarm ? "NEU!" : "..."));
            }
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0 + row * WBS_CONTENT_ROW_H, line);
            row++;
            shown++;
        }

        if(shown == 0) {
            canvas_draw_str(canvas, 2, WBS_CONTENT_Y0, "Suche...");
        }
    }

    canvas_draw_line(canvas, 0, 53, 127, 53);
    if(mode == WbsModeWifi || mode == WbsModeBluetooth) {
        canvas_draw_str(canvas, 2, 63, "OK:lernen </>:Modus");
    } else if(mode == WbsModeMotion && phase == WBS_MOTION_PHASE_PICK_WAIT) {
        canvas_draw_str(
            canvas, 2, 63, pick_count > 0 ? "Hoch/Runter OK:Start" : "OK:nochmal </>:Modus");
    } else if(mode == WbsModeMotion && phase >= WBS_MOTION_PHASE_RUNNING) {
        canvas_draw_str(canvas, 2, 63, "OK:Rekalib. </>:Modus");
    } else {
        canvas_draw_str(canvas, 2, 63, "</>: Modus wechseln");
    }

    furi_mutex_release(app->mutex);
}

static void wbs_input_callback(InputEvent* input_event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, input_event, FuriWaitForever);
}

int32_t wifi_bugsweep_app_entry(void* p) {
    UNUSED(p);

    WifiBugsweepApp* app = malloc(sizeof(WifiBugsweepApp));
    memset(app, 0, sizeof(WifiBugsweepApp));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, wbs_draw_callback, app);
    view_port_input_callback_set(app->view_port, wbs_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    app->rx_stream = furi_stream_buffer_alloc(2048, 1);
    /* 1024 was too tight once wbs_process_line started calling into the
     * "list -a"/"list -b" parsers a few frames deep (that combination is
     * what crashed with "MPU fault, possibly stack overflow" in WLAN and
     * Bewegung mode) - give this thread real headroom. */
    app->rx_thread = furi_thread_alloc_ex("WbsUartRx", 2048, wbs_rx_worker, app);
    furi_thread_start(app->rx_thread);
    wbs_rx_thread_id = furi_thread_get_id(app->rx_thread);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, WBS_UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, wbs_uart_irq_cb, app, false);
    }

    app->running = true;
    wbs_enter_mode(app, WbsModeWifi);
    wbs_send_cmd(app, "info");

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        if(furi_message_queue_get(app->input_queue, &event, 100) == FuriStatusOk) {
            if(event.type == InputTypeLong && event.key == InputKeyBack) {
                /* Deliberate long-press: trigger the ESP32's own SD-card
                 * firmware update (Marauder's "update -s" CLI command,
                 * confirmed present since v1.10.1) instead of exiting.
                 * Requires an "update.bin" already on the inserted SD
                 * card - this just tells the chip to go look for it. */
                wbs_send_cmd(app, "update -s");
                furi_mutex_acquire(app->mutex, FuriWaitForever);
                app->sd_update_sent = true;
                app->sd_update_sent_tick = furi_get_tick();
                furi_mutex_release(app->mutex);
            } else if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    exit_loop = true;
                } else if(
                    event.key == InputKeyOk &&
                    (app->mode == WbsModeWifi || app->mode == WbsModeBluetooth)) {
                    wbs_learn_baseline(app);
                } else if(
                    event.key == InputKeyOk && app->mode == WbsModeMotion &&
                    app->phase == WBS_MOTION_PHASE_PICK_WAIT) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    uint32_t chosen_idx = app->pick_entries[app->pick_cursor].hits;
                    uint8_t count = app->pick_count;
                    furi_mutex_release(app->mutex);
                    if(count > 0) {
                        char cmd[32];
                        snprintf(cmd, sizeof(cmd), "csimotion start %lu", (unsigned long)chosen_idx);
                        wbs_send_cmd(app, cmd);
                        app->phase = WBS_MOTION_PHASE_RUNNING;
                        app->next_tick = furi_get_tick() + furi_ms_to_ticks(WBS_MOTION_IDLE_MS);
                    } else {
                        /* nothing found - scan again from scratch */
                        wbs_enter_mode(app, WbsModeMotion);
                    }
                } else if(
                    event.key == InputKeyOk && app->mode == WbsModeMotion &&
                    app->phase >= WBS_MOTION_PHASE_RUNNING) {
                    wbs_send_cmd(app, "csimotion recalibrate");
                } else if(
                    event.key == InputKeyUp && app->mode == WbsModeMotion &&
                    app->phase == WBS_MOTION_PHASE_PICK_WAIT) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->pick_cursor > 0) app->pick_cursor--;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyDown && app->mode == WbsModeMotion &&
                    app->phase == WBS_MOTION_PHASE_PICK_WAIT) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->pick_cursor + 1 < app->pick_count) app->pick_cursor++;
                    furi_mutex_release(app->mutex);
                } else if(event.key == InputKeyLeft || event.key == InputKeyRight) {
                    wbs_enter_mode(app, (WbsMode)((app->mode + 1) % WBS_MODE_COUNT));
                }
            }
        }

        if(!app->serial) {
            snprintf(app->status, sizeof(app->status), "kein UART");
        } else {
            wbs_run_cycle(app);
        }
        wbs_prune_and_check(app);

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        bool alarm_now = app->any_alarm;
        furi_mutex_release(app->mutex);

        if(alarm_now) {
            uint32_t now = furi_get_tick();
            if(now - app->last_pulse_tick >= furi_ms_to_ticks(WBS_ALARM_PULSE_MS)) {
                notification_message(app->notifications, &sequence_double_vibro);
                notification_message(app->notifications, &sequence_blink_red_100);
                app->last_pulse_tick = now;
            }
        }

        view_port_update(app->view_port);
    }

    if(app->serial) {
        wbs_send_cmd(app, "stopscan");
        furi_delay_ms(50);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
    }

    furi_thread_flags_set(wbs_rx_thread_id, WbsWorkerEvtStop);
    furi_thread_join(app->rx_thread);
    furi_thread_free(app->rx_thread);
    furi_stream_buffer_free(app->rx_stream);

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);

    free(app);
    return 0;
}
