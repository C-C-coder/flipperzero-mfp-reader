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
 * No firmware change was needed for this app - that line was already being
 * printed (originally meant for the SD-card log), just never consumed by
 * any Flipper app yet. This app only needs to start the scan ("remoteid
 * scan", which also brings up the BLE side via setupRemoteIdBle()), split
 * each RID line on commas (NOT strtok - operatorId/lat/lon etc. can be
 * empty, and strtok silently collapses consecutive delimiters, which would
 * shift every following field's index), and keep the latest snapshot per
 * drone (keyed by the id string, which is the UAS id when broadcast, or
 * otherwise the source MAC as hex text).
 *
 * Flow: a list of all currently-seen drones (id + RSSI), Up/Down to move
 * the cursor, OK to open a detail screen with that drone's full telemetry;
 * Back returns to the list; holding Back exits.
 */

#define DRONE_UART_BAUD 115200
#define DRONE_LINE_MAX 220

#define DRONE_MAX 8
#define DRONE_VISIBLE 3
/* RID lines are throttled server-side to at most one per second per
 * device; a drone not heard from for a few missed windows in a row is
 * shown as "lost" (kept in the list - it may well reappear), not removed. */
#define DRONE_LOST_MS 6000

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
} DroneEntry;

typedef enum {
    DroneStageList = 0,
    DroneStageDetail = 1,
} DroneStage;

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

    char fw_version[20];

    DroneStage stage;
    uint8_t count;
    uint8_t cursor;
    DroneEntry entries[DRONE_MAX];
    int8_t detail_index; /* which entries[] slot the detail screen shows */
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

/* "RID,<ms>,<id>,<operatorId>,<transportMask>,<channel>,<rssi>,<packetCount>,
 *     <rateHz>,<active|lost>,<lostCount>,<reacquiredCount>,<lastLostMs>,
 *     <lastReacquiredMs>,<lat>,<lon>,<altGeoM>,<altGeoValid>,<heightM>,
 *     <heightValid>,<speedMps>,<speedValid>,<directionDeg>,<directionValid>,
 *     <opLat>,<opLon>,... (auth fields, unused here)" - see WiFiScanRemoteId.h
 *     logRemoteIdRecord() for the exact field order this mirrors. */
static void drone_process_line(DroneApp* app, const char* line_in) {
    if(strncmp(line_in, "Version: ", 9) == 0) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        strncpy(app->fw_version, line_in + 9, sizeof(app->fw_version) - 1);
        app->fw_version[sizeof(app->fw_version) - 1] = '\0';
        furi_mutex_release(app->mutex);
        return;
    }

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
    }
    furi_mutex_release(app->mutex);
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

/* ---------- UI ---------- */

static void drone_draw_callback(Canvas* canvas, void* context) {
    DroneApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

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

    uint32_t now = furi_get_tick();

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "Drone ID Peiler");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_line(canvas, 0, 12, 127, 12);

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
            uint8_t window_start =
                (cursor >= DRONE_VISIBLE) ? cursor - (DRONE_VISIBLE - 1) : 0;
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

            snprintf(
                line,
                sizeof(line),
                "RSSI: %ddBm%s",
                e->rssi,
                lost ? " (verloren)" : "");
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

static void drone_input_callback(InputEvent* input_event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, input_event, FuriWaitForever);
}

/* ---------- Lifecycle ---------- */

static DroneApp* drone_app_alloc(void) {
    DroneApp* app = malloc(sizeof(DroneApp));
    memset(app, 0, sizeof(DroneApp));
    app->detail_index = -1;

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, drone_draw_callback, app);
    view_port_input_callback_set(app->view_port, drone_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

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

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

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
        if(furi_message_queue_get(app->input_queue, &event, 100) == FuriStatusOk) {
            if(event.type == InputTypeLong && event.key == InputKeyBack) {
                exit_loop = true;
            } else if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    if(app->stage == DroneStageDetail) {
                        furi_mutex_acquire(app->mutex, FuriWaitForever);
                        app->stage = DroneStageList;
                        furi_mutex_release(app->mutex);
                    } else {
                        exit_loop = true;
                    }
                } else if(
                    event.key == InputKeyOk && app->stage == DroneStageList && app->count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    app->detail_index = (int8_t)app->cursor;
                    app->stage = DroneStageDetail;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyUp && app->stage == DroneStageList &&
                    app->count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->cursor > 0) app->cursor--;
                    furi_mutex_release(app->mutex);
                } else if(
                    event.key == InputKeyDown && app->stage == DroneStageList &&
                    app->count > 0) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    if(app->cursor + 1 < app->count) app->cursor++;
                    furi_mutex_release(app->mutex);
                }
            }
        }

        view_port_update(app->view_port);
    }

    drone_app_free(app);
    return 0;
}
