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
 * Three modes, cycled with Left/Right:
 *
 *  - WiFi:     drives periodic "scanap" / "stopscan" / "list -a" cycles and
 *              watches the serial text for access-point lines. Like the
 *              Sub-GHz Bug Sweep, OK re-learns the current set of access
 *              points as the known baseline; anything NOT in that baseline
 *              that keeps reappearing over several cycles is flagged - i.e.
 *              a WiFi transmitter that showed up after you learned the room
 *              and stuck around (a planted AP/camera), not just "any router".
 *
 *  - Drohne:   drives Marauder's own built-in Remote ID detector
 *              ("remoteid scan" once, then "remoteid list" every couple of
 *              seconds). Any drone broadcasting Remote ID is itself the
 *              alert - no baseline needed. Marauder's own serial format for
 *              "remoteid list" is "<index> <rssi> <id> [<distance>km]" per
 *              line, which is parsed directly.
 *
 *  - Bewegung: drives Marauder's own CSI-based WiFi motion sensor
 *              ("csimotion"). First runs "scanap"/"stopscan" for a few
 *              seconds and shows every AP it saw (BSSID + RSSI) as a
 *              scrollable list - Up/Down moves the cursor, OK picks one and
 *              sends "csimotion start <n>". The list position "n" is not
 *              guessed: Marauder assigns each genuinely-new AP the next
 *              index in its internal list in the exact order its "new AP"
 *              line appears on serial, so the position we display an AP at
 *              in our own list (built from that same serial stream, in the
 *              same order) is the same index the firmware itself uses.
 *              From there the ESP32 does all the work and streams a status
 *              line on its own roughly once a second: "CSI motion |
 *              state=... | motion=... | reliability=... | ... |
 *              calibration=...%% | ..." - this is parsed for the
 *              "state"/"motion"/"reliability"/"calibration" fields (exact
 *              field names and format confirmed against Marauder's own
 *              CsiMotionMonitor.cpp). The first ~30s are always
 *              "CALIBRATING" and the board must be kept still during that
 *              window, same as in the official companion app. OK then
 *              sends "csimotion recalibrate" to reset the baseline (e.g.
 *              after moving the board or furniture).
 *
 * The WiFi-side exact wording of "list -a" could not be confirmed against
 * the firmware source from here, so that path also falls back to a
 * generic scan for a bare MAC address (xx:xx:xx:xx:xx:xx, used everywhere
 * in Marauder's own output) plus a nearby RSSI-looking number on the same
 * line - that keeps working even if the exact command text differs.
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
#define WBS_PICK_VISIBLE 4

typedef enum { WbsModeWifi = 0, WbsModeDrone = 1, WbsModeMotion = 2 } WbsMode;
#define WBS_MODE_COUNT 3

/* Bewegung (CSI motion) sub-phases, kept in app->phase while mode ==
 * WbsModeMotion: 0/1 = scanning for APs, 2 = scan done, waiting for the
 * user to pick one with Up/Down + OK, 3 = csimotion running on the chosen
 * AP. */
#define WBS_MOTION_PHASE_PICK_WAIT 2
#define WBS_MOTION_PHASE_RUNNING 3

typedef struct {
    char id[24];
    char extra[16];
    int16_t rssi;
    uint32_t last_tick;
    uint32_t hits;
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

    /* Bewegung (CSI motion) mode: AP picker (phase 0-2), then a single
     * fused sensor reading once csimotion is running (phase 3) */
    bool picking;
    uint8_t pick_count;
    uint8_t pick_cursor;
    WbsEntry pick_entries[WBS_PICK_MAX];

    char motion_state[12];
    uint8_t motion_score;
    uint8_t motion_reliability;
    uint8_t motion_calib;
    bool motion_alarm;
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

static bool wbs_looks_like_mac(const char* s) {
    /* xx:xx:xx:xx:xx:xx - exactly 17 chars, hex/colon in the right spots */
    for(int i = 0; i < 17; i++) {
        char c = s[i];
        if((i % 3) == 2) {
            if(c != ':') return false;
        } else {
            if(!isxdigit((unsigned char)c)) return false;
        }
    }
    char after = s[17];
    return after == '\0' || after == ' ' || after == ',' || after == '\r' || after == '\n' ||
           after == '\t';
}

static bool wbs_find_mac(const char* line, char* out, size_t out_size) {
    size_t len = strlen(line);
    if(len < 17) return false;
    for(size_t i = 0; i + 17 <= len; i++) {
        if(wbs_looks_like_mac(&line[i])) {
            size_t n = out_size - 1 < 17 ? out_size - 1 : 17;
            memcpy(out, &line[i], n);
            out[n] = '\0';
            return true;
        }
    }
    return false;
}

static bool wbs_find_rssi(const char* line, int16_t* out) {
    size_t len = strlen(line);
    for(size_t i = 0; i < len; i++) {
        if(line[i] != '-') continue;
        /* must not be the dash inside a MAC/time stamp: reject if the
         * previous char is a hex digit or colon */
        if(i > 0) {
            char prev = line[i - 1];
            if(isxdigit((unsigned char)prev) || prev == ':') continue;
        }
        size_t j = i + 1;
        while(j < len && isdigit((unsigned char)line[j])) j++;
        size_t digits = j - (i + 1);
        if(digits >= 1 && digits <= 3) {
            /* token must end at a boundary (space, comma, end, 'd' of dBm) */
            char after = j < len ? line[j] : '\0';
            if(after == '\0' || after == ' ' || after == ',' || after == 'd' || after == '\r' ||
               after == '\n') {
                char buf[6] = {0};
                memcpy(buf, &line[i], digits + 1 > 5 ? 5 : digits + 1);
                int val = atoi(buf);
                if(val <= -10 && val >= -127) {
                    *out = (int16_t)val;
                    return true;
                }
            }
        }
    }
    return false;
}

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

    if(app->mode == WbsModeMotion) {
        if(app->picking) {
            /* AP picker: same generic MAC+RSSI scan as WiFi mode. Marauder
             * assigns each genuinely-new AP the next index in
             * access_points, in the exact order its "new AP" line is
             * printed - so the order we see these lines in IS the AP
             * index csimotion later wants, as long as we don't skip or
             * double-count any. */
            char mac[20];
            if(!wbs_find_mac(line, mac, sizeof(mac))) return;
            int16_t rssi = -100;
            wbs_find_rssi(line, &rssi);

            furi_mutex_acquire(app->mutex, FuriWaitForever);
            if(app->pick_count < WBS_PICK_MAX) {
                bool dup = false;
                for(int i = 0; i < app->pick_count; i++) {
                    if(strcmp(app->pick_entries[i].id, mac) == 0) {
                        dup = true;
                        break;
                    }
                }
                if(!dup) {
                    WbsEntry* e = &app->pick_entries[app->pick_count];
                    strncpy(e->id, mac, sizeof(e->id) - 1);
                    e->id[sizeof(e->id) - 1] = '\0';
                    e->rssi = rssi;
                    e->used = true;
                    app->pick_count++;
                }
            }
            furi_mutex_release(app->mutex);
            return;
        }

        /* not picking anymore: only react to the CSI motion status line */
        if(!strstr(line, "CSI motion")) return;
        char state[12];
        wbs_extract_field(line, "state=", state, sizeof(state));
        if(state[0] == '\0') return;
        uint8_t motion = wbs_extract_u8(line, "motion=");
        uint8_t reliability = wbs_extract_u8(line, "reliability=");
        uint8_t calib = wbs_extract_u8(line, "calibration=");

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->motion_state, state, sizeof(app->motion_state) - 1);
        app->motion_state[sizeof(app->motion_state) - 1] = '\0';
        app->motion_score = motion;
        app->motion_reliability = reliability;
        app->motion_calib = calib;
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

    /* WiFi mode: generic MAC + nearby RSSI scan, format-tolerant. */
    char mac[20];
    if(!wbs_find_mac(line, mac, sizeof(mac))) return;
    int16_t rssi = -100;
    wbs_find_rssi(line, &rssi);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    WbsEntry* e = wbs_find_or_alloc(app, mac);
    if(e) {
        bool is_new = !e->used || strcmp(e->id, mac) != 0;
        if(is_new) {
            strncpy(e->id, mac, sizeof(e->id) - 1);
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
    app->picking = false;
    app->pick_count = 0;
    app->pick_cursor = 0;
    memset(app->pick_entries, 0, sizeof(app->pick_entries));
    app->motion_state[0] = '\0';
    app->motion_score = 0;
    app->motion_reliability = 0;
    app->motion_calib = 0;
    app->motion_alarm = false;
    furi_mutex_release(app->mutex);

    const char* label = mode == WbsModeWifi ? "WLAN" : mode == WbsModeDrone ? "Drohne" : "Bewegung";
    snprintf(app->status, sizeof(app->status), "%s", label);
}

static void wbs_run_cycle(WifiBugsweepApp* app) {
    uint32_t now = furi_get_tick();
    if(now < app->next_tick) return;

    if(app->mode == WbsModeWifi) {
        switch(app->phase) {
        case 0:
            wbs_send_cmd(app, "scanap");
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
    } else {
        /* Bewegung: scan for APs, let the user pick one with Up/Down + OK
         * (handled in the input loop, which sends "csimotion start
         * <picked index>" and advances to WBS_MOTION_PHASE_RUNNING), then
         * nothing more to send - the ESP32 streams its own status line
         * about once a second on its own for as long as csimotion runs. */
        switch(app->phase) {
        case 0:
            wbs_send_cmd(app, "scanap");
            app->picking = true;
            app->phase = 1;
            app->next_tick = now + furi_ms_to_ticks(WBS_MOTION_PICK_MS);
            break;
        case 1:
            wbs_send_cmd(app, "stopscan");
            app->picking = false;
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
     * it once already: WBS_MAX_ENTRIES=20 + WBS_PICK_MAX=8 WbsEntry
     * structs on the stack at once is close to 2KB). Hold the mutex for
     * the whole draw instead and read app->entries/app->pick_entries by
     * index; only tiny scalars get copied out. */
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
    uint8_t pick_count = app->pick_count;
    uint8_t pick_cursor = app->pick_cursor;

    canvas_clear(canvas);
    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "WiFi Bug Sweep");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(canvas, 126, 10, AlignRight, AlignBottom, status);
    canvas_draw_line(canvas, 0, 12, 127, 12);

    if(mode == WbsModeMotion && phase < WBS_MOTION_PHASE_PICK_WAIT) {
        canvas_draw_str(canvas, 2, 26, "Suche APs...");
    } else if(mode == WbsModeMotion && phase == WBS_MOTION_PHASE_PICK_WAIT) {
        if(pick_count == 0) {
            canvas_draw_str(canvas, 2, 26, "Kein AP gefunden");
            canvas_draw_str(canvas, 2, 40, "OK: nochmal scannen");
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
                canvas_draw_str(canvas, 2, 24 + row * 11, line);
            }
        }
    } else if(mode == WbsModeMotion) {
        char line1[32];
        if(motion_state[0] == '\0') {
            canvas_draw_str(canvas, 2, 26, "Starte...");
        } else if(strcmp(motion_state, "CALIBRATING") == 0) {
            snprintf(line1, sizeof(line1), "Kalibriere: %u%%", motion_calib);
            canvas_draw_str(canvas, 2, 26, line1);
            canvas_draw_str(canvas, 2, 40, "Board still halten!");
        } else {
            const char* label = strcmp(motion_state, "MOTION") == 0     ? "BEWEGUNG!" :
                                 strcmp(motion_state, "POSSIBLE") == 0  ? "evtl. Bewegung" :
                                 strcmp(motion_state, "STILL") == 0     ? "Ruhig" :
                                 strcmp(motion_state, "LOW DATA") == 0  ? "zu wenig Daten" :
                                                                          motion_state;
            canvas_draw_str(canvas, 2, 26, label);
            snprintf(line1, sizeof(line1), "M:%u R:%u", motion_score, motion_reliability);
            canvas_draw_str(canvas, 2, 40, line1);
        }
    } else {
        int row = 0;
        int shown = 0;
        for(int i = 0; i < WBS_MAX_ENTRIES && shown < 4; i++) {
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
            canvas_draw_str(canvas, 2, 24 + row * 11, line);
            row++;
            shown++;
        }

        if(shown == 0) {
            canvas_draw_str(canvas, 2, 30, "Suche...");
        }
    }

    canvas_draw_line(canvas, 0, 53, 127, 53);
    if(mode == WbsModeWifi) {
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
    app->rx_thread = furi_thread_alloc_ex("WbsUartRx", 1024, wbs_rx_worker, app);
    furi_thread_start(app->rx_thread);
    wbs_rx_thread_id = furi_thread_get_id(app->rx_thread);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, WBS_UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, wbs_uart_irq_cb, app, false);
    }

    app->running = true;
    wbs_enter_mode(app, WbsModeWifi);

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        if(furi_message_queue_get(app->input_queue, &event, 100) == FuriStatusOk) {
            if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    exit_loop = true;
                } else if(event.key == InputKeyOk && app->mode == WbsModeWifi) {
                    wbs_learn_baseline(app);
                } else if(
                    event.key == InputKeyOk && app->mode == WbsModeMotion &&
                    app->phase == WBS_MOTION_PHASE_PICK_WAIT) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    uint8_t chosen = app->pick_cursor;
                    uint8_t count = app->pick_count;
                    furi_mutex_release(app->mutex);
                    if(count > 0) {
                        char cmd[32];
                        snprintf(cmd, sizeof(cmd), "csimotion start %u", chosen);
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
