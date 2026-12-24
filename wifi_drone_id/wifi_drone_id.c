#include <furi.h>
#include <furi_hal.h>
#include <furi_hal_serial.h>
#include <furi_hal_rtc.h>
#include <gui/gui.h>
#include <gui/view_port.h>
#include <input/input.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <storage/storage.h>

#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/*
 * Drone ID Peiler - passively displays the live telemetry that drones
 * registered under Remote ID rules (US ASTM F3411 / EU 2019/945) broadcast
 * on their own, over WiFi beacon/NAN frames or Bluetooth LE advertisements:
 * the drone's own self-reported GPS position, altitude, height above
 * ground, horizontal speed, heading, and (where present) its operator's/
 * pilot's own GPS position - the same information a dedicated Remote-ID
 * receiver ("DroneScanner"/AeroScope-style box) shows on a map, just as
 * plain numbers here since the Flipper has no map.
 *
 * This is a receive-only app: it never transmits anything related to the
 * drone or operator, just reads what the drone is already legally required
 * to broadcast.
 *
 * Marauder's own firmware already fully decodes Remote ID (see
 * RemoteIdDecoder/RemoteIdModel/WiFiScanRemoteId.h) and, once "remoteid
 * scan" is running, Serial.println()s one throttled (max 1/s per device)
 * CSV line per tracked drone in the form:
 *
 *   RID,<ms>,<uasId-or-mac>,<operatorId>,<transportMask>,<channel>,<rssi>,
 *   <packetCount>,<rateHz>,<active|lost>,<lostCount>,<reacquiredCount>,
 *   <lastLostMs>,<lastReacquiredMs>,<lat>,<lon>,<altGeoM>,<altGeoValid>,
 *   <heightM>,<heightValid>,<speedMps>,<speedValid>,<directionDeg>,
 *   <directionValid>,<opLat>,<opLon>,<authType>,<authPage>,<authLastPage>,
 *   <authLength>,<authTimestamp>
 *
 * No firmware change was needed for that - that line was already being
 * printed (originally meant for the SD-card log), just never consumed by
 * any Flipper app yet.
 *
 * Remote ID only ever covers a drone that actually broadcasts it - US/EU
 * rules cover most new consumer drones, but plenty of older, toy-grade,
 * home-built, or deliberately non-compliant ones send nothing of the kind,
 * and stay completely invisible to the logic above. There is no signal
 * that reliably says "this is a drone" for those; this app's second mode
 * ("Drohne ohne Kennung?") is only a heuristic, reusing the same WiFi
 * AP-scan/RSSI-homing cycle as the WiFi/BT Fox Hunt app and flagging any
 * SSID that contains a well-known drone-brand keyword (DJI, Mavic, Tello,
 * Parrot, ...) as "D?" - a hint, never a confirmation. Every other nearby
 * WiFi AP (an unknown router, a neighbour's hotspot, a phone's hotspot...)
 * looks identical to this app and shows up unflagged in the very same
 * list; it is still pickable and peilbar by hand if it still seems
 * suspicious (sudden appearance, moving signal strength, odd channel...).
 * Only WiFi is covered here, not Bluetooth - most actual RC/video links
 * are not standard BLE advertisements the way a beacon/tracker is, so a
 * BT scan here would mostly just relabel ordinary nearby devices as
 * "maybe a drone" with no real basis; use the existing WiFi/BT Fox Hunt
 * app's BT mode for that instead if needed.
 *
 * Flow: Left/Right switches between the two modes (only while on the
 * respective list, not while a detail/homing screen is open). In Remote ID
 * mode: a list of all currently-seen drones (id + RSSI), Up/Down to move
 * the cursor, OK to open a detail screen with that drone's full telemetry.
 * In "Drohne ohne Kennung?" mode: a list of nearby WiFi APs (same as Fox
 * Hunt's WiFi picker, flagged entries marked "D?"), OK locks onto one and
 * switches to an RSSI bar/tone/vibration homing screen (Marauder's native
 * "foxhunt" stream), OK again there toggles tone/vibration on/off. Back
 * returns to the respective list; holding Back exits the app from
 * anywhere.
 *
 * Every confirmed Remote ID detection is also logged automatically to
 * /ext/apps_data/wifi_drone_id/drone_log.csv (timestamp, id, position,
 * altitude, height, speed, heading, operator/pilot position if sent,
 * RSSI) - no button press needed, so an overflight is documented even if
 * nobody is watching the screen at the time. A small "LOG" indicator in
 * the top-right of the Remote ID screen confirms the SD card/log file is
 * available. The "Drohne ohne Kennung?" mode is deliberately never
 * logged - its "D?" flag is only a name-keyword guess (see below), and
 * writing a guess into the same file as confirmed telemetry would make it
 * look like a documented fact.
 */

#define DRONE_UART_BAUD 115200
#define DRONE_LINE_MAX 220

#define DRONE_MAX 8
#define DRONE_VISIBLE 3
/* RID lines are throttled server-side to at most one per second per
 * device; a drone not heard from for a few missed windows in a row is
 * shown as "lost" (kept in the list - it may well reappear), not removed. */
#define DRONE_LOST_MS 6000

/* Auto-log every confirmed Remote ID detection to a CSV file on the SD
 * card, so an overflight is documented (timestamp, telemetry, operator
 * position/id if sent) without needing to watch the screen - e.g. as
 * evidence for an unauthorised-overflight report. Only Remote ID
 * detections are logged, never the "Drohne ohne Kennung?" heuristic mode -
 * that mode's "D?" flag is only a name-keyword guess (see the comment
 * below), and writing it into an evidence log next to real telemetry
 * would make an unconfirmed guess look like a documented fact. Logged once
 * when a drone is first seen and then at most every DRONE_LOG_INTERVAL_MS
 * while it stays visible (not on every single throttled "RID," line - that
 * would be once a second per drone, far more than needed for a flight
 * record and harder on the SD card for no benefit). */
#define DRONE_LOG_FOLDER "/ext/apps_data/wifi_drone_id"
#define DRONE_LOG_PATH DRONE_LOG_FOLDER "/drone_log.csv"
#define DRONE_LOG_INTERVAL_MS 5000
#define DRONE_LOG_HEADER \
    "Zeit;ID;Lat;Lon;Alt_m;Hoehe_m;Tempo_kmh;Kurs_deg;Pilot_Lat;Pilot_Lon;RSSI_dBm\n"

/* ---------- "Drohne ohne Kennung?" (unregistered-drone heuristic) mode ---------- */

#define AP_SCAN_MS 2500
#define AP_STOP_GAP_MS 300
#define AP_CYCLE_GAP_MS 1500
#define AP_MAX 8
#define AP_VISIBLE 3

/* Same fixed RSSI->bar/tone/vibration mapping as the WiFi/BT Fox Hunt app -
 * WiFi RSSI in dBm is already a familiar, comparable scale on its own, no
 * per-session calibration needed. */
#define AP_RSSI_MIN (-95)
#define AP_RSSI_MAX (-35)
#define AP_DISPLAY_EMA_K 0.6f
#define AP_LOST_MS 11000

#define AP_TONE_MIN_HZ 280.0f
#define AP_TONE_MAX_HZ 1800.0f
#define AP_TONE_VOLUME 0.35f
#define AP_VIBRO_MAX_MS 1400
#define AP_VIBRO_MIN_MS 150

static const char* const DRONE_BRAND_KEYWORDS[] = {
    "DJI",    "MAVIC",  "PHANTOM", "TELLO",  "SPARK",  "FPV",   "PARROT", "ANAFI",
    "BEBOP",  "AUTEL",  "EVO",     "SKYDIO", "YUNEEC", "HUBSAN", "SYMA",  "DRONE",
    "UAV",    "RYZE",   "MINI2",   "MINI3",  "MINI4",  "AIR2S",
};
#define DRONE_BRAND_KEYWORD_COUNT (sizeof(DRONE_BRAND_KEYWORDS) / sizeof(DRONE_BRAND_KEYWORDS[0]))

/* Case-insensitive substring match against the keyword list above - a
 * hint only, see the file-level comment. */
static bool drone_name_looks_suspect(const char* name) {
    char upper[24];
    size_t i = 0;
    for(; name[i] != '\0' && i < sizeof(upper) - 1; i++) upper[i] = (char)toupper((unsigned char)name[i]);
    upper[i] = '\0';
    for(size_t k = 0; k < DRONE_BRAND_KEYWORD_COUNT; k++) {
        if(strstr(upper, DRONE_BRAND_KEYWORDS[k]) != NULL) return true;
    }
    return false;
}

typedef struct {
    char id[24]; /* UAS id if broadcast, else the source MAC as hex text */
    int16_t rssi;

    bool have_location;
    float lat;
    float lon;

    bool alt_valid;
    float alt_m; /* geodetic altitude */
    bool height_valid;
    float height_m; /* height above ground/takeoff, if broadcast */

    bool speed_valid;
    float speed_mps;
    bool dir_valid;
    uint16_t dir_deg;

    bool have_operator_location;
    float op_lat;
    float op_lon;

    uint32_t last_seen_tick;
    uint32_t last_logged_tick; /* 0 until first logged */
} DroneEntry;

typedef struct {
    char id[24];
    int16_t rssi;
    int32_t idx; /* Marauder's access_points list index for this BSSID/band */
    uint8_t channel;
    bool suspect;
} ApPickEntry;

typedef enum {
    DroneModeRemoteId = 0,
    DroneModeUnregistered = 1,
} DroneMode;

typedef enum {
    DroneStageList = 0,
    DroneStageDetail = 1,
} DroneStage;

typedef enum {
    ApStageScanning = 0,
    ApStageHoming = 1,
} ApStage;

typedef enum {
    DroneWorkerEvtStop = 1 << 0,
    DroneWorkerEvtRxDone = 1 << 1,
} DroneWorkerEvtFlags;
#define DRONE_WORKER_ALL_EVENTS (DroneWorkerEvtStop | DroneWorkerEvtRxDone)

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;

    FuriHalSerialHandle* serial;
    FuriStreamBuffer* rx_stream;
    FuriThread* rx_thread;

    Storage* storage;
    File* log_file;
    bool log_file_ok; /* only ever touched from the RX worker thread, see drone_log_write() */

    char fw_version[20];

    DroneMode mode;

    /* Remote ID mode */
    DroneStage stage;
    uint8_t count;
    uint8_t cursor;
    DroneEntry entries[DRONE_MAX];
    int8_t detail_index; /* which entries[] slot the detail screen shows */

    /* "Drohne ohne Kennung?" mode */
    ApStage ap_stage;
    uint8_t ap_scan_phase;
    bool ap_scan_done;
    uint32_t ap_next_tick;
    uint8_t ap_count;
    uint8_t ap_cursor;
    ApPickEntry ap_entries[AP_MAX];
    char ap_target_id[24];
    int32_t ap_target_idx;
    bool ap_have_rssi;
    float ap_current_rssi;
    uint32_t ap_target_last_seen_tick;
    bool ap_audio_enabled;
    uint32_t ap_last_vibro_ms;
} DroneApp;

/* ---------- UART plumbing (same pattern as the other GPIO apps) ---------- */

static FuriThreadId drone_rx_thread_id = NULL;

static void drone_uart_irq_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* context) {
    DroneApp* app = context;
    if(event == FuriHalSerialRxEventData) {
        uint8_t data = furi_hal_serial_async_rx(handle);
        furi_stream_buffer_send(app->rx_stream, &data, 1, 0);
        if(drone_rx_thread_id) furi_thread_flags_set(drone_rx_thread_id, DroneWorkerEvtRxDone);
    }
}

static void drone_send_cmd(DroneApp* app, const char* cmd) {
    if(!app->serial) return;
    furi_hal_serial_tx(app->serial, (const uint8_t*)cmd, strlen(cmd));
    furi_hal_serial_tx(app->serial, (const uint8_t*)"\n", 1);
}

/* Splits (in place) on ',' without collapsing empty fields - unlike
 * strtok(), which treats consecutive delimiters as one and would silently
 * shift every field after an empty one (operatorId, lat/lon before a
 * first fix, ...) out of position. Returns the field count; out[i] points
 * into line itself. */
static int drone_split_csv(char* line, char* out[], int max_fields) {
    int n = 0;
    out[n++] = line;
    for(char* p = line; *p != '\0' && n < max_fields; p++) {
        if(*p == ',') {
            *p = '\0';
            out[n++] = p + 1;
        }
    }
    return n;
}

/* ---------- "Drohne ohne Kennung?" line parsing (same formats as WiFi/BT Fox Hunt) ---------- */

static bool ap_parse_name_and_rssi(const char* rest, char* name_out, size_t name_out_size, int16_t* rssi_out) {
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
static bool ap_parse_list_ap_line(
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

    if(!ap_parse_name_and_rssi(p, name_out, name_out_size, rssi_out)) return false;
    *idx_out = (int32_t)idx;
    *channel_out = (uint8_t)channel;
    return true;
}

/* "<name, possibly empty> RSSI: <rssi>" - Marauder's native "foxhunt"
 * continuous stream, already filtered server-side to the one locked
 * target. Matches the LAST " RSSI: " occurrence so a name containing
 * that literal substring couldn't throw off parsing. */
static bool ap_parse_sigstren_line(const char* line, int16_t* rssi_out) {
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

/* "RID,<ms>,<id>,<operatorId>,<transportMask>,<channel>,<rssi>,<packetCount>,
 *     <rateHz>,<active|lost>,<lostCount>,<reacquiredCount>,<lastLostMs>,
 *     <lastReacquiredMs>,<lat>,<lon>,<altGeoM>,<altGeoValid>,<heightM>,
 *     <heightValid>,<speedMps>,<speedValid>,<directionDeg>,<directionValid>,
 *     <opLat>,<opLon>,... (auth fields, unused here)" - see WiFiScanRemoteId.h
 *     logRemoteIdRecord() for the exact field order this mirrors. */
static void drone_process_rid_line(DroneApp* app, const char* line_in) {
    if(strncmp(line_in, "RID,", 4) != 0) return;

    char buf[DRONE_LINE_MAX];
    strncpy(buf, line_in, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char* f[32];
    int n = drone_split_csv(buf, f, 32);
    /* Need at least through field 25 (opLon, index 25). */
    if(n < 26) return;

    const char* id = f[2];
    if(id[0] == '\0') return;

    long rssi = strtol(f[6], NULL, 10);
    float lat = strtof(f[14], NULL);
    float lon = strtof(f[15], NULL);
    float alt_m = strtof(f[16], NULL);
    bool alt_valid = strtol(f[17], NULL, 10) != 0;
    float height_m = strtof(f[18], NULL);
    bool height_valid = strtol(f[19], NULL, 10) != 0;
    float speed_mps = strtof(f[20], NULL);
    bool speed_valid = strtol(f[21], NULL, 10) != 0;
    long dir_deg = strtol(f[22], NULL, 10);
    bool dir_valid = strtol(f[23], NULL, 10) != 0;
    float op_lat = strtof(f[24], NULL);
    float op_lon = strtof(f[25], NULL);

    bool have_location = (lat != 0.0f) || (lon != 0.0f);
    bool have_operator_location = (op_lat != 0.0f) || (op_lon != 0.0f);

    bool should_log = false;
    DroneEntry log_snapshot;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    int slot = -1;
    for(uint8_t i = 0; i < app->count; i++) {
        if(strcmp(app->entries[i].id, id) == 0) {
            slot = i;
            break;
        }
    }
    if(slot < 0 && app->count < DRONE_MAX) {
        slot = app->count++;
        memset(&app->entries[slot], 0, sizeof(app->entries[slot]));
        strncpy(app->entries[slot].id, id, sizeof(app->entries[slot].id) - 1);
        app->entries[slot].id[sizeof(app->entries[slot].id) - 1] = '\0';
    }
    if(slot >= 0) {
        DroneEntry* e = &app->entries[slot];
        e->rssi = (int16_t)rssi;
        if(have_location) {
            e->have_location = true;
            e->lat = lat;
            e->lon = lon;
        }
        if(alt_valid) {
            e->alt_valid = true;
            e->alt_m = alt_m;
        }
        if(height_valid) {
            e->height_valid = true;
            e->height_m = height_m;
        }
        if(speed_valid) {
            e->speed_valid = true;
            e->speed_mps = speed_mps;
        }
        if(dir_valid) {
            e->dir_valid = true;
            e->dir_deg = (uint16_t)dir_deg;
        }
        if(have_operator_location) {
            e->have_operator_location = true;
            e->op_lat = op_lat;
            e->op_lon = op_lon;
        }
        e->last_seen_tick = furi_get_tick();

        if(e->last_logged_tick == 0 ||
           (e->last_seen_tick - e->last_logged_tick) >= furi_ms_to_ticks(DRONE_LOG_INTERVAL_MS)) {
            e->last_logged_tick = e->last_seen_tick;
            should_log = true;
            log_snapshot = *e;
        }
    }
    furi_mutex_release(app->mutex);

    /* Done outside the mutex - SD-card writes can take a while and must
     * never block the UI/input thread, which also needs app->mutex. */
    if(should_log) drone_log_write(app, &log_snapshot);
}

/* Only ever called from the RX worker thread (see drone_process_rid_line
 * below), after the app mutex has already been released - no locking
 * needed here, and SD-card I/O never blocks the UI/input thread. */
static void drone_log_write(DroneApp* app, const DroneEntry* e) {
    if(!app->log_file_ok) return;

    FuriHalRtcDateTime dt;
    furi_hal_rtc_get_datetime(&dt);

    char lat_s[16] = "";
    char lon_s[16] = "";
    if(e->have_location) {
        snprintf(lat_s, sizeof(lat_s), "%.7f", (double)e->lat);
        snprintf(lon_s, sizeof(lon_s), "%.7f", (double)e->lon);
    }
    char alt_s[12] = "";
    if(e->alt_valid) snprintf(alt_s, sizeof(alt_s), "%.1f", (double)e->alt_m);
    char height_s[12] = "";
    if(e->height_valid) snprintf(height_s, sizeof(height_s), "%.1f", (double)e->height_m);
    char speed_s[12] = "";
    if(e->speed_valid) snprintf(speed_s, sizeof(speed_s), "%.1f", (double)(e->speed_mps * 3.6f));
    char dir_s[8] = "";
    if(e->dir_valid) snprintf(dir_s, sizeof(dir_s), "%u", e->dir_deg);
    char op_lat_s[16] = "";
    char op_lon_s[16] = "";
    if(e->have_operator_location) {
        snprintf(op_lat_s, sizeof(op_lat_s), "%.7f", (double)e->op_lat);
        snprintf(op_lon_s, sizeof(op_lon_s), "%.7f", (double)e->op_lon);
    }

    char line[200];
    int len = snprintf(
        line,
        sizeof(line),
        "%04u-%02u-%02u %02u:%02u:%02u;%s;%s;%s;%s;%s;%s;%s;%s;%s;%d\n",
        dt.year,
        dt.month,
        dt.day,
        dt.hour,
        dt.minute,
        dt.second,
        e->id,
        lat_s,
        lon_s,
        alt_s,
        height_s,
        speed_s,
        dir_s,
        op_lat_s,
        op_lon_s,
        e->rssi);
    if(len <= 0) return;
    size_t write_len = (size_t)len < sizeof(line) ? (size_t)len : sizeof(line) - 1;
    storage_file_write(app->log_file, line, write_len);
}

static void drone_process_ap_line(DroneApp* app, const char* line_in, ApStage ap_stage) {
    if(ap_stage == ApStageHoming) {
        int16_t rssi;
        if(!ap_parse_sigstren_line(line_in, &rssi)) return;
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        uint32_t now = furi_get_tick();
        if(!app->ap_have_rssi) {
            app->ap_current_rssi = (float)rssi;
            app->ap_have_rssi = true;
        } else {
            app->ap_current_rssi += ((float)rssi - app->ap_current_rssi) * AP_DISPLAY_EMA_K;
        }
        app->ap_target_last_seen_tick = now;
        furi_mutex_release(app->mutex);
        return;
    }

    char name[24];
    int16_t rssi;
    int32_t idx = -1;
    uint8_t channel = 0;
    if(!ap_parse_list_ap_line(line_in, name, sizeof(name), &rssi, &idx, &channel)) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    bool found = false;
    for(uint8_t i = 0; i < app->ap_count; i++) {
        if(app->ap_entries[i].idx == idx) {
            strncpy(app->ap_entries[i].id, name, sizeof(app->ap_entries[i].id) - 1);
            app->ap_entries[i].id[sizeof(app->ap_entries[i].id) - 1] = '\0';
            app->ap_entries[i].rssi = rssi;
            app->ap_entries[i].channel = channel;
            app->ap_entries[i].suspect = drone_name_looks_suspect(name);
            found = true;
            break;
        }
    }
    if(!found && app->ap_count < AP_MAX) {
        ApPickEntry* e = &app->ap_entries[app->ap_count];
        strncpy(e->id, name, sizeof(e->id) - 1);
        e->id[sizeof(e->id) - 1] = '\0';
        e->rssi = rssi;
        e->idx = idx;
        e->channel = channel;
        e->suspect = drone_name_looks_suspect(name);
        app->ap_count++;
    }
    furi_mutex_release(app->mutex);
}

static void drone_process_line(DroneApp* app, const char* line) {
    if(strncmp(line, "Version: ", 9) == 0) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->fw_version, line + 9, sizeof(app->fw_version) - 1);
        app->fw_version[sizeof(app->fw_version) - 1] = '\0';
        furi_mutex_release(app->mutex);
        return;
    }

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    DroneMode mode = app->mode;
    ApStage ap_stage = app->ap_stage;
    furi_mutex_release(app->mutex);

    if(mode == DroneModeUnregistered) {
        drone_process_ap_line(app, line, ap_stage);
    } else {
        drone_process_rid_line(app, line);
    }
}

static int32_t drone_rx_worker(void* context) {
    DroneApp* app = context;
    char line[DRONE_LINE_MAX];
    size_t line_len = 0;
    uint8_t buf[64];

    while(1) {
        uint32_t events =
            furi_thread_flags_wait(DRONE_WORKER_ALL_EVENTS, FuriFlagWaitAny, FuriWaitForever);
        if(events & DroneWorkerEvtStop) break;
        if(!(events & DroneWorkerEvtRxDone)) continue;

        size_t len;
        while((len = furi_stream_buffer_receive(app->rx_stream, buf, sizeof(buf), 0)) > 0) {
            for(size_t i = 0; i < len; i++) {
                char c = (char)buf[i];
                if(c == '\n' || c == '\r') {
                    if(line_len > 0) {
                        line[line_len] = '\0';
                        drone_process_line(app, line);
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

/* ---------- "Drohne ohne Kennung?" scan/homing cycle (mirrors WiFi/BT Fox Hunt's WiFi mode) ---------- */

static void ap_restart_scan(DroneApp* app) {
    drone_send_cmd(app, "stopscan");
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->ap_scan_phase = 0;
    app->ap_scan_done = false;
    furi_mutex_release(app->mutex);
    app->ap_next_tick = furi_get_tick();
}

static void ap_enter_scanning(DroneApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->ap_stage = ApStageScanning;
    app->ap_count = 0;
    app->ap_cursor = 0;
    memset(app->ap_entries, 0, sizeof(app->ap_entries));
    app->ap_have_rssi = false;
    furi_mutex_release(app->mutex);
    ap_restart_scan(app);
}

static void ap_run_cycle(DroneApp* app) {
    uint32_t now = furi_get_tick();
    if(now < app->ap_next_tick) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    bool scanning = app->ap_stage == ApStageScanning;
    uint8_t phase = app->ap_scan_phase;
    int32_t target_idx = app->ap_target_idx;
    furi_mutex_release(app->mutex);

    if(!scanning) {
        /* Homing: entering it already sent "stopscan" (via
         * ap_restart_scan) - give Marauder one gap to act on that, then
         * start the native continuous stream once and go quiet;
         * drone_process_ap_line feeds every subsequent "<name> RSSI: <n>"
         * line straight into the display from here on. */
        switch(phase) {
        case 0:
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            app->ap_scan_phase = 1;
            furi_mutex_release(app->mutex);
            app->ap_next_tick = now + furi_ms_to_ticks(AP_STOP_GAP_MS);
            break;
        case 1: {
            char cmd[32];
            snprintf(cmd, sizeof(cmd), "foxhunt -w %ld", (long)target_idx);
            drone_send_cmd(app, cmd);
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            app->ap_scan_phase = 2;
            furi_mutex_release(app->mutex);
            break;
        }
        default:
            break;
        }
        return;
    }

    switch(phase) {
    case 0:
        drone_send_cmd(app, "scanall");
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        app->ap_scan_phase = 1;
        furi_mutex_release(app->mutex);
        app->ap_next_tick = now + furi_ms_to_ticks(AP_SCAN_MS);
        break;
    case 1:
        drone_send_cmd(app, "stopscan");
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        app->ap_scan_phase = 2;
        furi_mutex_release(app->mutex);
        app->ap_next_tick = now + furi_ms_to_ticks(AP_STOP_GAP_MS);
        break;
    default:
        drone_send_cmd(app, "list -a");
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        app->ap_scan_phase = 0;
        app->ap_scan_done = true;
        furi_mutex_release(app->mutex);
        app->ap_next_tick = now + furi_ms_to_ticks(AP_CYCLE_GAP_MS);
        break;
    }
}

/* ---------- mode switching ---------- */

static void drone_enter_mode(DroneApp* app, DroneMode new_mode) {
    drone_send_cmd(app, "stopscan");
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->mode = new_mode;
    furi_mutex_release(app->mutex);

    if(new_mode == DroneModeRemoteId) {
        drone_send_cmd(app, "remoteid scan");
    } else {
        ap_enter_scanning(app);
    }
}

/* ---------- UI ---------- */

static void drone_draw_bar(Canvas* canvas, int x, int y, int w, int h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int fill = (int)((w - 2) * frac);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
}

static void drone_draw_remoteid(Canvas* canvas, DroneApp* app, uint32_t now) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    DroneStage stage = app->stage;
    uint8_t count = app->count;
    uint8_t cursor = app->cursor;
    DroneEntry entries[DRONE_MAX];
    memcpy(entries, app->entries, sizeof(entries));
    int8_t detail_index = app->detail_index;
    char fw_version[20];
    strncpy(fw_version, app->fw_version, sizeof(fw_version));
    fw_version[sizeof(fw_version) - 1] = '\0';
    furi_mutex_release(app->mutex);

    if(stage == DroneStageList) {
        if(count == 0) {
            canvas_draw_str(canvas, 2, 26, "Suche nach Drohnen...");
            canvas_draw_str(canvas, 2, 37, "(Remote-ID-Funk,");
            canvas_draw_str(canvas, 2, 47, "WLAN/BT, passiv)");
            if(fw_version[0] != '\0') {
                char fw_line[40];
                snprintf(fw_line, sizeof(fw_line), "Marauder %s", fw_version);
                canvas_draw_str_aligned(canvas, 126, 62, AlignRight, AlignBottom, fw_line);
            }
        } else {
            uint8_t window_start = (cursor >= DRONE_VISIBLE) ? cursor - (DRONE_VISIBLE - 1) : 0;
            int row = 0;
            for(uint8_t i = window_start; i < count && row < DRONE_VISIBLE; i++, row++) {
                const DroneEntry* e = &entries[i];
                bool lost = (now - e->last_seen_tick) > furi_ms_to_ticks(DRONE_LOST_MS);
                char line[64];
                snprintf(
                    line,
                    sizeof(line),
                    "%c%.16s %ddBm%s",
                    i == cursor ? '>' : ' ',
                    e->id,
                    e->rssi,
                    lost ? "*" : "");
                canvas_draw_str(canvas, 2, 24 + row * 11, line);
            }
            canvas_draw_line(canvas, 0, 59, 127, 59);
            canvas_draw_str(canvas, 2, 63, "Hoch/Runter OK:Details");
        }
    } else {
        /* Detail */
        const DroneEntry* e =
            (detail_index >= 0 && detail_index < (int8_t)count) ? &entries[detail_index] : NULL;
        if(e == NULL) {
            canvas_draw_str(canvas, 2, 26, "Keine Daten");
        } else {
            bool lost = (now - e->last_seen_tick) > furi_ms_to_ticks(DRONE_LOST_MS);
            char line[48];

            canvas_draw_str(canvas, 2, 23, e->id);

            snprintf(line, sizeof(line), "RSSI: %ddBm%s", e->rssi, lost ? " (verloren)" : "");
            canvas_draw_str(canvas, 2, 32, line);

            if(e->alt_valid || e->height_valid) {
                if(e->alt_valid && e->height_valid) {
                    snprintf(
                        line, sizeof(line), "Alt:%dm Hoehe:%dm", (int)e->alt_m, (int)e->height_m);
                } else if(e->alt_valid) {
                    snprintf(line, sizeof(line), "Alt: %dm", (int)e->alt_m);
                } else {
                    snprintf(line, sizeof(line), "Hoehe: %dm", (int)e->height_m);
                }
            } else {
                snprintf(line, sizeof(line), "Alt/Hoehe: unbekannt");
            }
            canvas_draw_str(canvas, 2, 41, line);

            if(e->speed_valid || e->dir_valid) {
                if(e->speed_valid && e->dir_valid) {
                    snprintf(
                        line,
                        sizeof(line),
                        "Tempo:%dkm/h Kurs:%u" "\xC2\xB0",
                        (int)(e->speed_mps * 3.6f),
                        e->dir_deg);
                } else if(e->speed_valid) {
                    snprintf(line, sizeof(line), "Tempo: %d km/h", (int)(e->speed_mps * 3.6f));
                } else {
                    snprintf(line, sizeof(line), "Kurs: %u" "\xC2\xB0", e->dir_deg);
                }
            } else {
                snprintf(line, sizeof(line), "Tempo/Kurs: unbekannt");
            }
            canvas_draw_str(canvas, 2, 50, line);

            if(e->have_location) {
                snprintf(line, sizeof(line), "Pos: %.4f %.4f", (double)e->lat, (double)e->lon);
            } else {
                snprintf(line, sizeof(line), "Pos: unbekannt");
            }
            canvas_draw_str(canvas, 2, 59, line);
        }
        canvas_draw_str_aligned(canvas, 126, 63, AlignRight, AlignBottom, "Zurueck:Liste");
    }
}

static void drone_draw_unregistered(Canvas* canvas, DroneApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    ApStage ap_stage = app->ap_stage;
    bool ap_scan_done = app->ap_scan_done;
    uint8_t ap_count = app->ap_count;
    uint8_t ap_cursor = app->ap_cursor;
    ApPickEntry ap_entries[AP_MAX];
    memcpy(ap_entries, app->ap_entries, sizeof(ap_entries));
    char ap_target_id[24];
    strncpy(ap_target_id, app->ap_target_id, sizeof(ap_target_id));
    ap_target_id[sizeof(ap_target_id) - 1] = '\0';
    bool have_rssi = app->ap_have_rssi;
    float current_rssi = app->ap_current_rssi;
    uint32_t last_seen = app->ap_target_last_seen_tick;
    bool audio_enabled = app->ap_audio_enabled;
    furi_mutex_release(app->mutex);

    if(ap_stage == ApStageScanning) {
        if(ap_count == 0) {
            canvas_draw_str(canvas, 2, 31, ap_scan_done ? "Noch nichts gefunden..." : "Suche...");
            canvas_draw_str(canvas, 2, 48, "WLAN-Geraete in der Naehe,");
            canvas_draw_str(canvas, 2, 58, "D? = Markenname-Verdacht");
        } else {
            uint8_t window_start = (ap_cursor >= AP_VISIBLE) ? ap_cursor - (AP_VISIBLE - 1) : 0;
            int row = 0;
            for(uint8_t i = window_start; i < ap_count && row < AP_VISIBLE; i++, row++) {
                const ApPickEntry* e = &ap_entries[i];
                char line[64];
                snprintf(
                    line,
                    sizeof(line),
                    "%c%s CH%u %ddBm%s",
                    i == ap_cursor ? '>' : ' ',
                    e->id,
                    e->channel,
                    e->rssi,
                    e->suspect ? " D?" : "");
                canvas_draw_str(canvas, 2, 31 + row * 9, line);
            }
            canvas_draw_line(canvas, 0, 53, 127, 53);
            canvas_draw_str(canvas, 2, 63, "Hoch/Runter OK:Peilen");
        }
    } else {
        /* Homing */
        char line[32];
        canvas_draw_str(canvas, 2, 24, ap_target_id);

        uint32_t now = furi_get_tick();
        bool lost = !have_rssi || (now - last_seen) > furi_ms_to_ticks(AP_LOST_MS);

        if(lost) {
            canvas_draw_str(canvas, 2, 38, "Kein Signal");
            drone_draw_bar(canvas, 2, 44, 124, 10, 0.0f);
        } else {
            float frac = (current_rssi - (float)AP_RSSI_MIN) / (float)(AP_RSSI_MAX - AP_RSSI_MIN);
            drone_draw_bar(canvas, 2, 44, 124, 10, frac);

            snprintf(line, sizeof(line), "%ddBm", (int)current_rssi);
            canvas_draw_str(canvas, 2, 38, line);

            uint32_t age_s = (now - last_seen) / furi_ms_to_ticks(1000);
            snprintf(line, sizeof(line), "vor %lus", (unsigned long)age_s);
            canvas_draw_str_aligned(canvas, 126, 38, AlignRight, AlignBottom, line);
        }

        canvas_draw_line(canvas, 0, 54, 127, 54);
        canvas_draw_str(
            canvas, 2, 63, audio_enabled ? "Zurueck:Liste OK:Ton aus" : "Zurueck:Liste OK:Ton an");
    }
}

static void drone_draw_callback(Canvas* canvas, void* context) {
    DroneApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    DroneMode mode = app->mode;
    furi_mutex_release(app->mutex);

    uint32_t now = furi_get_tick();

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, mode == DroneModeRemoteId ? "Drone ID Peiler" : "Ohne Kennung?");
    canvas_set_font(canvas, FontSecondary);
    /* log_file_ok is only ever set once during startup and never changed
     * afterwards, so reading it here without the mutex is safe. */
    if(mode == DroneModeRemoteId && app->log_file_ok) {
        canvas_draw_str_aligned(canvas, 126, 10, AlignRight, AlignBottom, "LOG");
    }
    canvas_draw_line(canvas, 0, 12, 127, 12);

    if(mode == DroneModeRemoteId) {
        drone_draw_remoteid(canvas, app, now);
    } else {
        drone_draw_unregistered(canvas, app);
    }
}

static void drone_input_callback(InputEvent* input_event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, input_event, FuriWaitForever);
}

/* ---------- Lifecycle ---------- */

static DroneApp* drone_app_alloc(void) {
    DroneApp* app = malloc(sizeof(DroneApp));
    memset(app, 0, sizeof(DroneApp));
    app->detail_index = -1;
    app->ap_audio_enabled = true;

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, drone_draw_callback, app);
    view_port_input_callback_set(app->view_port, drone_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    /* Set up before the RX worker thread starts (it's the only thread that
     * ever touches log_file/log_file_ok afterwards, see drone_log_write). */
    app->storage = furi_record_open(RECORD_STORAGE);
    storage_simply_mkdir(app->storage, DRONE_LOG_FOLDER);
    app->log_file = storage_file_alloc(app->storage);
    if(storage_file_open(app->log_file, DRONE_LOG_PATH, FSAM_WRITE, FSOM_OPEN_APPEND)) {
        app->log_file_ok = true;
        if(storage_file_size(app->log_file) == 0) {
            storage_file_write(app->log_file, DRONE_LOG_HEADER, strlen(DRONE_LOG_HEADER));
        }
    }

    app->rx_stream = furi_stream_buffer_alloc(2048, 1);
    app->rx_thread = furi_thread_alloc_ex("DroneUartRx", 2048, drone_rx_worker, app);
    furi_thread_start(app->rx_thread);
    drone_rx_thread_id = furi_thread_get_id(app->rx_thread);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, DRONE_UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, drone_uart_irq_cb, app, false);
    }

    return app;
}

static void drone_app_free(DroneApp* app) {
    if(app->serial) {
        drone_send_cmd(app, "stopscan");
        furi_delay_ms(50);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
    }

    furi_thread_flags_set(drone_rx_thread_id, DroneWorkerEvtStop);
    furi_thread_join(app->rx_thread);
    furi_thread_free(app->rx_thread);
    furi_stream_buffer_free(app->rx_stream);

    /* Only safe now that the RX worker thread (the sole writer) has
     * stopped for good. */
    if(app->log_file) {
        storage_file_close(app->log_file);
        storage_file_free(app->log_file);
    }
    if(app->storage) furi_record_close(RECORD_STORAGE);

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

int32_t wifi_drone_id_app_entry(void* p) {
    UNUSED(p);
    DroneApp* app = drone_app_alloc();

    drone_send_cmd(app, "info");
    /* Starts REMOTE_ID_SCAN_ALL - a single, continuously-running scan mode
     * (own WiFi/BLE channel hopping inside Marauder, no cycling needed from
     * here) that keeps streaming "RID,..." lines for every tracked drone on
     * its own, throttled to at most 1/s per device. */
    drone_send_cmd(app, "remoteid scan");

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        DroneMode mode = app->mode;
        furi_mutex_release(app->mutex);

        if(mode == DroneModeUnregistered) {
            ap_run_cycle(app);
        }

        /* Audio feedback for the "Drohne ohne Kennung?" homing screen -
         * tone frequency + vibration pulse rate both track the latest
         * smoothed reading, refreshed every loop tick so the tone keeps
         * sounding steadily between the multi-second scan-cycle updates. */
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        ApStage ap_stage = app->ap_stage;
        bool ap_have_rssi = app->ap_have_rssi;
        float ap_current_rssi = app->ap_current_rssi;
        uint32_t ap_last_seen = app->ap_target_last_seen_tick;
        bool ap_audio_enabled = app->ap_audio_enabled;
        furi_mutex_release(app->mutex);

        uint32_t now = furi_get_tick();
        bool ap_lost = !ap_have_rssi || (now - ap_last_seen) > furi_ms_to_ticks(AP_LOST_MS);
        bool ap_homing_active = mode == DroneModeUnregistered && ap_stage == ApStageHoming && !ap_lost;

        float frac = 0.0f;
        if(ap_homing_active) {
            frac = (ap_current_rssi - (float)AP_RSSI_MIN) / (float)(AP_RSSI_MAX - AP_RSSI_MIN);
            if(frac < 0.0f) frac = 0.0f;
            if(frac > 1.0f) frac = 1.0f;
        }

        if(ap_homing_active && ap_audio_enabled) {
            float tone = AP_TONE_MIN_HZ + (AP_TONE_MAX_HZ - AP_TONE_MIN_HZ) * frac;
            if(furi_hal_speaker_is_mine() || furi_hal_speaker_acquire(10)) {
                furi_hal_speaker_start(tone, AP_TONE_VOLUME);
            }
            uint32_t interval = AP_VIBRO_MAX_MS - (uint32_t)((AP_VIBRO_MAX_MS - AP_VIBRO_MIN_MS) * frac);
            if(now - app->ap_last_vibro_ms > interval) {
                app->ap_last_vibro_ms = now;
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
                furi_mutex_acquire(app->mutex, FuriWaitForever);
                DroneStage stage = app->stage;
                ApStage cur_ap_stage = app->ap_stage;
                furi_mutex_release(app->mutex);

                bool on_top_list = (mode == DroneModeRemoteId && stage == DroneStageList) ||
                                    (mode == DroneModeUnregistered && cur_ap_stage == ApStageScanning);

                if(event.key == InputKeyBack) {
                    if(mode == DroneModeRemoteId && stage == DroneStageDetail) {
                        furi_mutex_acquire(app->mutex, FuriWaitForever);
                        app->stage = DroneStageList;
                        furi_mutex_release(app->mutex);
                    } else if(mode == DroneModeUnregistered && cur_ap_stage == ApStageHoming) {
                        furi_mutex_acquire(app->mutex, FuriWaitForever);
                        app->ap_stage = ApStageScanning;
                        furi_mutex_release(app->mutex);
                        ap_restart_scan(app);
                    } else {
                        exit_loop = true;
                    }
                } else if(event.key == InputKeyOk && mode == DroneModeRemoteId &&
                          stage == DroneStageList) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    bool have_entries = app->count > 0;
                    if(have_entries) {
                        app->detail_index = (int8_t)app->cursor;
                        app->stage = DroneStageDetail;
                    }
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyOk && mode == DroneModeUnregistered &&
                    cur_ap_stage == ApStageScanning) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    bool have_entries = app->ap_count > 0;
                    if(have_entries) {
                        strncpy(
                            app->ap_target_id,
                            app->ap_entries[app->ap_cursor].id,
                            sizeof(app->ap_target_id) - 1);
                        app->ap_target_id[sizeof(app->ap_target_id) - 1] = '\0';
                        app->ap_target_idx = app->ap_entries[app->ap_cursor].idx;
                        app->ap_stage = ApStageHoming;
                        app->ap_have_rssi = false;
                    }
                    furi_mutex_release(app->mutex);
                    if(have_entries) ap_restart_scan(app);
                } else if(
                    event.key == InputKeyOk && mode == DroneModeUnregistered &&
                    cur_ap_stage == ApStageHoming) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    app->ap_audio_enabled = !app->ap_audio_enabled;
                    furi_mutex_release(app->mutex);
                } else if(event.key == InputKeyUp && mode == DroneModeRemoteId &&
                          stage == DroneStageList && app->count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->cursor > 0) app->cursor--;
                    furi_mutex_release(app->mutex);
                } else if(event.key == InputKeyDown && mode == DroneModeRemoteId &&
                          stage == DroneStageList && app->count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->cursor + 1 < app->count) app->cursor++;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyUp && mode == DroneModeUnregistered &&
                    cur_ap_stage == ApStageScanning && app->ap_count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->ap_cursor > 0) app->ap_cursor--;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyDown && mode == DroneModeUnregistered &&
                    cur_ap_stage == ApStageScanning && app->ap_count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->ap_cursor + 1 < app->ap_count) app->ap_cursor++;
                    furi_mutex_release(app->mutex);
                } else if(
                    (event.key == InputKeyLeft || event.key == InputKeyRight) && on_top_list) {
                    drone_enter_mode(
                        app, mode == DroneModeRemoteId ? DroneModeUnregistered : DroneModeRemoteId);
                }
            }
        }

        view_port_update(app->view_port);
    }

    drone_app_free(app);
    return 0;
}
