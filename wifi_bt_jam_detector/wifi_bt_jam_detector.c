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
 * WiFi/BT Jam Detector - the same idea as the Sub-GHz "Jam Detector" (learn
 * a quiet baseline, alarm on a sustained departure from it), but for the
 * 2.4/5 GHz WiFi and Bluetooth radios on an attached ESP32 running
 * Marauder, over the same GPIO UART link as WiFi Bug Sweep and WiFi/BT Fox
 * Hunt (pins 13/14, 115200 8N1).
 *
 * There is no direct equivalent of the Sub-GHz CC1101's "RSSI register,
 * regardless of whether anything decodes" on the WiFi/BT side here - the
 * ESP32 only reports RSSI tied to a frame it actually captured and decoded.
 * So instead of a noise-floor level, this tracks an EVENT RATE per second
 * and alarms when that rate sits well above its own learned-while-quiet
 * baseline for a sustained stretch - the same "sustained departure from
 * normal", just measured in frames/advertisements per second rather than
 * dBm:
 *
 *   - WiFi mode sends Marauder's "sniffdeauth", which reports every
 *     deauthentication/disassociation management frame it overhears while
 *     hopping all the channels this board's radio supports (2.4 GHz
 *     1-14 and, since this is the dual-band ESP32-C5, 5 GHz as well) -
 *     but only once Marauder's "ChanHop" setting is turned on, which it
 *     is NOT by default (it otherwise just parks on one channel and
 *     silently never hops), so this app explicitly turns it on every time
 *     it enters WiFi mode. A healthy network produces only the occasional
 *     deauth/disassoc frame (a device actually disconnecting); a flood -
 *     the classic "WiFi jammer" - produces a continuous stream of them.
 *     Split into a 2.4 GHz and a 5 GHz row so a flood aimed at only one
 *     band doesn't get diluted into the other's quiet baseline.
 *   - Bluetooth mode sends "sniffbt" (general BLE advertisement sniff).
 *     Marauder only prints a line for each NEWLY-seen device, which would
 *     miss a flood of repeat advertisements from one fixed spoofed MAC -
 *     so the firmware has been extended to also print a once-a-second
 *     "BTRATE: <n>" line counting every advertisement the controller
 *     handed over, before any such de-duplication, and that is the number
 *     this app tracks as advertisements/second. Ordinary BLE devices
 *     nearby already advertise fairly often (more so in a smart-home-
 *     dense house), so this baseline is expected to be nonzero - the
 *     alarm margin scales with it rather than using a near-zero absolute
 *     threshold like WiFi.
 *
 * This is receive-only sniffing, same as the Sub-GHz Jam Detector: it
 * never transmits, so it can't be used to attack anything itself.
 */

#define JAM_UART_BAUD 115200
#define JAM_LINE_MAX 160

#define JAM_WINDOW_MS 1000
#define JAM_STOP_GAP_MS 200

#define JAM_BASELINE_EMA_K 0.05f
#define JAM_DISPLAY_EMA_K 0.5f

/* A single ~1s sample is far too noisy to use directly as "the" baseline,
 * especially for Bluetooth: ordinary ambient advertisement rate jumps
 * around a lot second to second (how many nearby devices happen to be
 * mid-advertisement), so locking the baseline to whatever the very first
 * second happened to show caused false alarms before any attack ran.
 * Instead, average JAM_LEARN_WINDOWS consecutive seconds (no alarm
 * evaluation during that time) into the initial baseline. */
#define JAM_LEARN_WINDOWS 8

/* Consecutive over-threshold/under-threshold windows (~1s each) needed to
 * raise/clear an alarm - a few seconds of sustained flooding, not one
 * noisy second. */
#define JAM_STREAK_ON 4
#define JAM_STREAK_OFF 4

#define JAM_ALARM_PULSE_MS 900

typedef enum {
    JamModeWifi = 0,
    JamModeBt = 1,
} JamMode;
#define JAM_MODE_COUNT 2
#define JAM_CHANNEL_MAX 2

typedef struct {
    char label[12];
    float baseline; /* events/sec, EMA (once learned), only drifts while quiet */
    float current; /* events/sec, EMA, for display smoothing */
    bool baseline_ready;
    uint8_t learn_count; /* windows averaged into baseline so far, towards JAM_LEARN_WINDOWS */
    uint8_t alarm_streak;
    bool alarm_active;
    uint32_t window_count; /* events seen in the window currently filling up -
        written by the UART RX thread, read/reset by the main loop, both
        under app->mutex */
} JamChannel;

typedef enum {
    JamWorkerEvtStop = 1 << 0,
    JamWorkerEvtRxDone = 1 << 1,
} JamWorkerEvtFlags;
#define JAM_WORKER_ALL_EVENTS (JamWorkerEvtStop | JamWorkerEvtRxDone)

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;

    FuriHalSerialHandle* serial;
    FuriStreamBuffer* rx_stream;
    FuriThread* rx_thread;

    JamMode mode;
    uint8_t channel_count;
    JamChannel channels[JAM_CHANNEL_MAX];
    uint32_t window_start_tick;

    volatile bool any_alarm;
    uint32_t last_alarm_pulse_ms;
} JamApp;

/* ---------- UART plumbing (same pattern as WiFi/BT Fox Hunt) ---------- */

static FuriThreadId jam_rx_thread_id = NULL;

static void jam_uart_irq_cb(FuriHalSerialHandle* handle, FuriHalSerialRxEvent event, void* context) {
    JamApp* app = context;
    if(event == FuriHalSerialRxEventData) {
        uint8_t data = furi_hal_serial_async_rx(handle);
        furi_stream_buffer_send(app->rx_stream, &data, 1, 0);
        if(jam_rx_thread_id) furi_thread_flags_set(jam_rx_thread_id, JamWorkerEvtRxDone);
    }
}

static void jam_send_cmd(JamApp* app, const char* cmd) {
    if(!app->serial) return;
    furi_hal_serial_tx(app->serial, (const uint8_t*)cmd, strlen(cmd));
    furi_hal_serial_tx(app->serial, (const uint8_t*)"\n", 1);
}

/* ---------- line parsing ---------- */

/* "sniffdeauth" prints one line per deauth/disassoc frame:
 * "<rssi> Ch: <channel> <src mac> -> <dst mac>". We only need to notice
 * the line and read the channel, to bucket it into the right row. */
static void jam_process_wifi_line(JamApp* app, const char* line) {
    const char* p = strstr(line, " Ch: ");
    if(!p) return;
    char* endp = NULL;
    long channel = strtol(p + 5, &endp, 10);
    if(endp == p + 5 || channel <= 0) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint8_t idx = (channel <= 14) ? 0 : 1;
    if(idx < app->channel_count) app->channels[idx].window_count++;
    furi_mutex_release(app->mutex);
}

/* "sniffbt" starts BT_SCAN_ALL, which prints one "<rssi> Device: <name or
 * mac>" line per NEWLY-seen device - but repeat advertisements from an
 * already-known device (including a flood of them from one fixed MAC) are
 * filtered out before that print, both in the BLE controller's own
 * duplicate cache and in Marauder's "already seen" device list, so that
 * line alone would miss a same-MAC flood entirely and only catch a
 * MAC-rotating one. Firmware has been extended to also print a once-a-
 * second "BTRATE: <n>" line counting every advertisement the controller
 * handed to the app, before any such filtering - that is the real
 * advertisement rate, and what we track here. */
static void jam_process_bt_line(JamApp* app, const char* line) {
    const char* p = strstr(line, "BTRATE: ");
    if(!p) return;
    char* endp = NULL;
    long count = strtol(p + 8, &endp, 10);
    if(endp == p + 8 || count < 0) return;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    if(app->channel_count > 0) app->channels[0].window_count += (uint32_t)count;
    furi_mutex_release(app->mutex);
}

static void jam_process_line(JamApp* app, const char* line) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    JamMode mode = app->mode;
    furi_mutex_release(app->mutex);

    if(mode == JamModeWifi)
        jam_process_wifi_line(app, line);
    else
        jam_process_bt_line(app, line);
}

static int32_t jam_rx_worker(void* context) {
    JamApp* app = context;
    char line[JAM_LINE_MAX];
    size_t line_len = 0;
    uint8_t buf[64];

    while(1) {
        uint32_t events =
            furi_thread_flags_wait(JAM_WORKER_ALL_EVENTS, FuriFlagWaitAny, FuriWaitForever);
        if(events & JamWorkerEvtStop) break;
        if(!(events & JamWorkerEvtRxDone)) continue;

        size_t len;
        while((len = furi_stream_buffer_receive(app->rx_stream, buf, sizeof(buf), 0)) > 0) {
            for(size_t i = 0; i < len; i++) {
                char c = (char)buf[i];
                if(c == '\n' || c == '\r') {
                    if(line_len > 0) {
                        line[line_len] = '\0';
                        jam_process_line(app, line);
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

/* ---------- mode switching / baseline reset ---------- */

static void jam_reset_channel(JamChannel* ch, const char* label) {
    strncpy(ch->label, label, sizeof(ch->label) - 1);
    ch->label[sizeof(ch->label) - 1] = '\0';
    ch->baseline = 0.0f;
    ch->current = 0.0f;
    ch->baseline_ready = false;
    ch->learn_count = 0;
    ch->alarm_streak = 0;
    ch->alarm_active = false;
    ch->window_count = 0;
}

static void jam_enter_mode(JamApp* app, JamMode mode) {
    jam_send_cmd(app, "stopscan");
    furi_delay_ms(JAM_STOP_GAP_MS);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    app->mode = mode;
    if(mode == JamModeWifi) {
        app->channel_count = 2;
        jam_reset_channel(&app->channels[0], "2.4 GHz");
        jam_reset_channel(&app->channels[1], "5 GHz");
    } else {
        app->channel_count = 1;
        jam_reset_channel(&app->channels[0], "Bluetooth");
    }
    app->any_alarm = false;
    app->window_start_tick = furi_get_tick();
    furi_mutex_release(app->mutex);

    if(mode == JamModeWifi) {
        /* "sniffdeauth" only actually hops across channels (needed to see
         * both bands on this chip) while Marauder's own "ChanHop" setting
         * is on - and it ships OFF by default, in which case the sniff
         * silently parks on a single channel forever. Turn it on before
         * every WiFi-mode start so this app isn't blind to anything not on
         * whatever channel happened to be set. This is a persisted device
         * setting, not just for this session, but channel hopping while
         * sniffing is the behaviour every other mode here already assumes. */
        jam_send_cmd(app, "settings -s ChanHop enable");
        furi_delay_ms(100);
        jam_send_cmd(app, "sniffdeauth");
    } else {
        jam_send_cmd(app, "sniffbt");
    }
}

/* ---------- per-second window evaluation (baseline/alarm logic, same
 * shape as the Sub-GHz Jam Detector but driven by an event rate rather
 * than an RSSI level) ---------- */

static void jam_evaluate_window(JamApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    JamMode mode = app->mode;
    bool any_alarm = false;

    for(uint8_t i = 0; i < app->channel_count; i++) {
        JamChannel* ch = &app->channels[i];
        float rate = (float)ch->window_count;
        ch->window_count = 0;

        if(!ch->baseline_ready) {
            /* Average several seconds into the baseline before trusting it
             * at all - a single noisy sample (especially for Bluetooth,
             * where the ambient rate swings a lot second to second) could
             * otherwise lock in an unrealistically low baseline and alarm
             * on perfectly normal background traffic a second later. */
            ch->learn_count++;
            ch->baseline += (rate - ch->baseline) / (float)ch->learn_count;
            ch->current = ch->baseline;
            if(ch->learn_count >= JAM_LEARN_WINDOWS) ch->baseline_ready = true;
        } else {
            ch->current += (rate - ch->current) * JAM_DISPLAY_EMA_K;

            /* WiFi deauth/disassoc frames are rare on a healthy network
             * (baseline sits near 0), so a small absolute margin is
             * enough. Bluetooth advertisement rate is normally nonzero
             * and varies with how many BLE devices are nearby, so its
             * margin scales with the learned baseline instead - with
             * enough slack to clear the kind of burst the learning phase
             * above would have already averaged into the baseline. */
            float threshold =
                (mode == JamModeWifi) ? (ch->baseline + 4.0f) : (ch->baseline * 3.0f + 10.0f);
            bool over = rate > threshold;
            if(over) {
                if(ch->alarm_streak < 255) ch->alarm_streak++;
            } else {
                if(ch->alarm_streak > 0) ch->alarm_streak--;
                ch->baseline += (rate - ch->baseline) * JAM_BASELINE_EMA_K;
            }

            if(!ch->alarm_active && ch->alarm_streak >= JAM_STREAK_ON) {
                ch->alarm_active = true;
            } else if(ch->alarm_active && ch->alarm_streak == 0) {
                ch->alarm_active = false;
            }
        }

        if(ch->alarm_active) any_alarm = true;
    }

    app->any_alarm = any_alarm;
    furi_mutex_release(app->mutex);
}

/* ---------- GUI ---------- */

static void jam_draw_bar(Canvas* canvas, int x, int y, int w, int h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int fill = (int)((w - 2) * frac);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
}

static void jam_draw_callback(Canvas* canvas, void* context) {
    JamApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    JamMode mode = app->mode;
    uint8_t channel_count = app->channel_count;
    JamChannel channels[JAM_CHANNEL_MAX];
    memcpy(channels, app->channels, sizeof(channels));
    bool any_alarm = app->any_alarm;
    furi_mutex_release(app->mutex);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "Jam Detector");
    canvas_set_font(canvas, FontSecondary);
    canvas_draw_str_aligned(
        canvas, 126, 10, AlignRight, AlignBottom, mode == JamModeWifi ? "WiFi" : "BT");
    canvas_draw_line(canvas, 0, 12, 127, 12);

    /* Generous, fixed row spacing - at most 2 rows here, plenty of room
     * before the footer, unlike the homing-screen divider glitch found
     * earlier this session. */
    const int row_start_y = 24;
    const int row_height = 15;
    const int bar_offset = 3;
    const int bar_height = 4;

    int y = row_start_y;
    for(uint8_t i = 0; i < channel_count; i++) {
        JamChannel* ch = &channels[i];
        char line[32];

        if(!ch->baseline_ready) {
            snprintf(line, sizeof(line), "%s: lerne...", ch->label);
            canvas_draw_str(canvas, 2, y, line);
        } else {
            snprintf(
                line, sizeof(line), "%s%s", ch->label, ch->alarm_active ? " !" : "");
            canvas_draw_str(canvas, 2, y, line);

            char rate_str[16];
            snprintf(rate_str, sizeof(rate_str), "%d/s", (int)(ch->current + 0.5f));
            canvas_draw_str_aligned(canvas, 126, y, AlignRight, AlignBottom, rate_str);

            /* Bar spans 0 up to a generous ceiling above the alarm
             * threshold, so the threshold sits a bit before the end
             * rather than right at the edge. */
            float ceiling = (mode == JamModeWifi) ? (ch->baseline + 4.0f + 8.0f) :
                                                     (ch->baseline * 2.5f + 6.0f + 10.0f);
            if(ceiling < 1.0f) ceiling = 1.0f;
            float frac = ch->current / ceiling;
            jam_draw_bar(canvas, 2, y + bar_offset, 124, bar_height, frac);
        }
        y += row_height;
    }

    int footer_top_y = y + 2;

    if(any_alarm) {
        canvas_set_color(canvas, ColorBlack);
        canvas_draw_box(canvas, 0, footer_top_y, 128, 64 - footer_top_y);
        canvas_set_color(canvas, ColorWhite);
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str(canvas, 4, 63, "STOERUNG ERKANNT");
        canvas_set_color(canvas, ColorBlack);
    } else {
        canvas_draw_str(canvas, 2, 63, "</>:Modus OK:neu lernen");
    }
}

static void jam_input_callback(InputEvent* event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, event, FuriWaitForever);
}

/* ---------- Lifecycle ---------- */

static JamApp* jam_app_alloc(void) {
    JamApp* app = malloc(sizeof(JamApp));
    memset(app, 0, sizeof(JamApp));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, jam_draw_callback, app);
    view_port_input_callback_set(app->view_port, jam_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    app->rx_stream = furi_stream_buffer_alloc(2048, 1);
    app->rx_thread = furi_thread_alloc_ex("JamUartRx", 2048, jam_rx_worker, app);
    furi_thread_start(app->rx_thread);
    jam_rx_thread_id = furi_thread_get_id(app->rx_thread);

    app->serial = furi_hal_serial_control_acquire(FuriHalSerialIdUsart);
    if(app->serial) {
        furi_hal_serial_init(app->serial, JAM_UART_BAUD);
        furi_hal_serial_async_rx_start(app->serial, jam_uart_irq_cb, app, false);
    }

    return app;
}

static void jam_app_free(JamApp* app) {
    if(app->serial) {
        jam_send_cmd(app, "stopscan");
        furi_delay_ms(50);
        furi_hal_serial_deinit(app->serial);
        furi_hal_serial_control_release(app->serial);
    }

    furi_thread_flags_set(jam_rx_thread_id, JamWorkerEvtStop);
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

int32_t wifi_bt_jam_detector_app_entry(void* p) {
    UNUSED(p);
    JamApp* app = jam_app_alloc();

    if(app->serial) jam_enter_mode(app, JamModeWifi);

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        if(app->serial) {
            uint32_t now = furi_get_tick();
            furi_mutex_acquire(app->mutex, FuriWaitForever);
            uint32_t window_start = app->window_start_tick;
            furi_mutex_release(app->mutex);

            if(now - window_start >= furi_ms_to_ticks(JAM_WINDOW_MS)) {
                furi_mutex_acquire(app->mutex, FuriWaitForever);
                app->window_start_tick = now;
                furi_mutex_release(app->mutex);
                jam_evaluate_window(app);
                view_port_update(app->view_port);
            }
        }

        if(app->any_alarm) {
            uint32_t now = furi_get_tick();
            if(now - app->last_alarm_pulse_ms > JAM_ALARM_PULSE_MS) {
                app->last_alarm_pulse_ms = now;
                notification_message(app->notifications, &sequence_double_vibro);
                notification_message(app->notifications, &sequence_blink_red_100);
            }
        }

        if(furi_message_queue_get(app->input_queue, &event, 50) == FuriStatusOk) {
            if(event.type == InputTypeShort || event.type == InputTypeLong) {
                if(event.key == InputKeyBack) {
                    exit_loop = true;
                } else if(event.key == InputKeyOk) {
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    for(uint8_t i = 0; i < app->channel_count; i++) {
                        app->channels[i].baseline = 0.0f;
                        app->channels[i].current = 0.0f;
                        app->channels[i].baseline_ready = false;
                        app->channels[i].learn_count = 0;
                        app->channels[i].alarm_streak = 0;
                        app->channels[i].alarm_active = false;
                        app->channels[i].window_count = 0;
                    }
                    app->any_alarm = false;
                    furi_mutex_release(app->mutex);
                } else if(event.key == InputKeyLeft || event.key == InputKeyRight) {
                    if(app->serial) {
                        JamMode next = (app->mode == JamModeWifi) ? JamModeBt : JamModeWifi;
                        jam_enter_mode(app, next);
                    }
                }
            }
        }
    }

    jam_app_free(app);
    return 0;
}
