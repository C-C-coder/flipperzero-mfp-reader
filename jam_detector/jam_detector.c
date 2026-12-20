/*
 * Jam Detector — passive Sub-GHz interference/jamming monitor.
 *
 * Uses the Flipper's internal CC1101 radio only (no GPIO add-ons). It
 * cycles through a small, fixed list of frequencies that matter in the
 * EU (common remotes, the SRD860 band, and the 869.525 MHz alarm/LoRa
 * band Meshtastic uses), learns a slow-moving "quiet floor" RSSI per
 * frequency, and raises an alarm (vibration + blinking screen) when a
 * frequency sits well above its own learned floor for a sustained
 * stretch of time — i.e. continuous noise, not just an ordinary short
 * remote-control transmission.
 *
 * This is receive-only: it never transmits and never decodes traffic,
 * so it can't be used to jam anything itself or to read the content of
 * anyone's transmissions. It only measures how loud each band is.
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <notification/notification_messages.h>

#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>

#define TAG "JamDetector"

/* ---- Channel list ----
 * Kept short on purpose: each extra frequency means less dwell time
 * (and so a slower, noisier baseline) for every other one. */
typedef struct {
    uint32_t freq_hz;
    const char* label;
} JamChannelDef;

static const JamChannelDef jam_channel_defs[] = {
    {433920000, "433.92"},
    {868350000, "868.35"},
    {869525000, "869.525"},
};
#define JAM_CHANNEL_COUNT (sizeof(jam_channel_defs) / sizeof(jam_channel_defs[0]))

/* How far above its own learned floor a channel has to sit to count
 * towards an alarm. Chosen well above ordinary AGC/thermal jitter
 * (a few dB) so a passing car-key or garage-remote blip doesn't
 * trigger it by itself — those are brief, this requires sustained. */
#define JAM_ALARM_MARGIN_DB     20.0f
/* Consecutive over-threshold visits needed to declare an alarm, and
 * to clear it again. At ~3 channels and ~45ms per visit, ~10 visits
 * is roughly a second and a half of continuous elevated RSSI. */
#define JAM_ALARM_STREAK_ON     10
#define JAM_ALARM_STREAK_OFF    15
/* Baseline only adapts while a channel is quiet, and slowly — so a
 * long jam never gets "learned" as the new normal floor. */
#define JAM_BASELINE_EMA_K      0.02f
/* Faster smoothing just for the displayed number, so the bar graph
 * doesn't jitter wildly sample to sample. */
#define JAM_DISPLAY_EMA_K       0.5f

#define JAM_RSSI_SAMPLES_PER_VISIT 5
#define JAM_SAMPLE_DELAY_MS        4
#define JAM_SETTLE_DELAY_MS        12
#define JAM_ALARM_PULSE_MS         900

typedef struct {
    float baseline;
    float current;
    bool baseline_ready;
    uint8_t alarm_streak;
    bool alarm_active;
} JamChannelState;

typedef enum {
    JamEventExit,
} JamCustomEvent;

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;
    FuriThread* worker_thread;
    volatile bool running;

    JamChannelState channels[JAM_CHANNEL_COUNT];
    volatile bool any_alarm;
    uint32_t last_alarm_pulse_ms;
} JamDetectorApp;

/* ---- Worker thread: owns the radio, never touched from the GUI ---- */

static int32_t jam_detector_worker(void* context) {
    JamDetectorApp* app = context;

    subghz_devices_init();
    const SubGhzDevice* device = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);
    furi_check(device);

    subghz_devices_begin(device);
    subghz_devices_reset(device);
    subghz_devices_load_preset(device, FuriHalSubGhzPresetOok650Async, NULL);

    while(app->running) {
        bool cycle_alarm = false;

        for(size_t i = 0; i < JAM_CHANNEL_COUNT && app->running; i++) {
            subghz_devices_idle(device);
            subghz_devices_set_frequency(device, jam_channel_defs[i].freq_hz);
            subghz_devices_set_rx(device);
            furi_delay_ms(JAM_SETTLE_DELAY_MS);

            float sum = 0.0f;
            for(int s = 0; s < JAM_RSSI_SAMPLES_PER_VISIT; s++) {
                sum += subghz_devices_get_rssi(device);
                furi_delay_ms(JAM_SAMPLE_DELAY_MS);
            }
            float rssi = sum / JAM_RSSI_SAMPLES_PER_VISIT;

            furi_mutex_acquire(app->mutex, FuriWaitForever);
            JamChannelState* ch = &app->channels[i];

            if(!ch->baseline_ready) {
                ch->baseline = rssi;
                ch->current = rssi;
                ch->baseline_ready = true;
            } else {
                ch->current += (rssi - ch->current) * JAM_DISPLAY_EMA_K;

                bool over = (rssi > ch->baseline + JAM_ALARM_MARGIN_DB);
                if(over) {
                    if(ch->alarm_streak < 255) ch->alarm_streak++;
                } else {
                    if(ch->alarm_streak > 0) ch->alarm_streak--;
                    /* Only drift the floor while this channel is quiet. */
                    ch->baseline += (rssi - ch->baseline) * JAM_BASELINE_EMA_K;
                }

                if(!ch->alarm_active && ch->alarm_streak >= JAM_ALARM_STREAK_ON) {
                    ch->alarm_active = true;
                } else if(ch->alarm_active && ch->alarm_streak == 0) {
                    ch->alarm_active = false;
                }
            }

            if(ch->alarm_active) cycle_alarm = true;
            furi_mutex_release(app->mutex);
        }

        app->any_alarm = cycle_alarm;
        view_port_update(app->view_port);
    }

    subghz_devices_idle(device);
    subghz_devices_reset(device);
    subghz_devices_sleep(device);
    subghz_devices_end(device);
    subghz_devices_deinit();
    return 0;
}

/* ---- GUI ---- */

static void jam_detector_draw_bar(Canvas* canvas, int x, int y, int w, int h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int fill = (int)((w - 2) * frac);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
}

static void jam_detector_draw_callback(Canvas* canvas, void* context) {
    JamDetectorApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "Jam Detector");
    canvas_set_font(canvas, FontSecondary);

    furi_mutex_acquire(app->mutex, FuriWaitForever);

    /* 3 rows (label+dB line, bar line) have to fit between the title and
     * the footer without overlapping either - keep this tight but with a
     * clear gap, rather than relying on a fixed per-row height that may
     * not actually leave room once a 3rd/4th channel is added. */
    const int row_start_y = 20;
    const int row_height = 13;
    const int bar_offset = 2; /* gap below the text baseline before the bar starts */
    const int bar_height = 3; /* kept thin on purpose: with FontSecondary's
        ~7-8px ascent, the next row's label text starts rising right after
        this row's baseline+bar, so a tall bar would run into it */
    /* y of the bottom edge of the last channel's bar, plus a 2px gap
     * before the footer. */
    const int footer_top_y = (int)(
        row_start_y + (JAM_CHANNEL_COUNT - 1) * row_height + bar_offset + bar_height + 2);

    int y = row_start_y;
    for(size_t i = 0; i < JAM_CHANNEL_COUNT; i++) {
        JamChannelState* ch = &app->channels[i];
        char line[40];

        if(!ch->baseline_ready) {
            snprintf(line, sizeof(line), "%s: lerne...", jam_channel_defs[i].label);
            canvas_draw_str(canvas, 2, y, line);
        } else {
            snprintf(
                line,
                sizeof(line),
                "%s%s",
                jam_channel_defs[i].label,
                ch->alarm_active ? " !" : "");
            canvas_draw_str(canvas, 2, y, line);

            char db[16];
            snprintf(db, sizeof(db), "%+ddB", (int)(ch->current - ch->baseline));
            canvas_draw_str(canvas, 92, y, db);

            /* Bar spans from baseline-10dB (empty) to baseline+margin+10dB
             * (full), so the alarm threshold sits at roughly 2/3 across. */
            float span = JAM_ALARM_MARGIN_DB + 20.0f;
            float frac = (ch->current - (ch->baseline - 10.0f)) / span;
            jam_detector_draw_bar(canvas, 2, y + bar_offset, 100, bar_height, frac);
        }
        y += row_height;
    }

    bool alarm = app->any_alarm;
    furi_mutex_release(app->mutex);

    if(alarm) {
        canvas_set_color(canvas, ColorBlack);
        canvas_draw_box(canvas, 0, footer_top_y, 128, 64 - footer_top_y);
        canvas_set_color(canvas, ColorWhite);
        canvas_set_font(canvas, FontPrimary);
        canvas_draw_str(canvas, 4, 63, "STOERUNG ERKANNT");
        canvas_set_color(canvas, ColorBlack);
    } else {
        canvas_draw_str(canvas, 2, 63, "Zurueck: Ende  OK: neu lernen");
    }
}

static void jam_detector_input_callback(InputEvent* event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, event, FuriWaitForever);
}

/* ---- Lifecycle ---- */

static JamDetectorApp* jam_detector_app_alloc(void) {
    JamDetectorApp* app = malloc(sizeof(JamDetectorApp));
    memset(app, 0, sizeof(JamDetectorApp));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, jam_detector_draw_callback, app);
    view_port_input_callback_set(app->view_port, jam_detector_input_callback, app->input_queue);

    app->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    return app;
}

static void jam_detector_app_free(JamDetectorApp* app) {
    gui_remove_view_port(app->gui, app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    view_port_free(app->view_port);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);
    free(app);
}

int32_t jam_detector_app_entry(void* p) {
    UNUSED(p);
    JamDetectorApp* app = jam_detector_app_alloc();

    app->running = true;
    app->worker_thread = furi_thread_alloc_ex("JamDetectorWorker", 2048, jam_detector_worker, app);
    furi_thread_start(app->worker_thread);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    InputEvent event;
    bool exit = false;
    while(!exit) {
        /* Drive the periodic alarm vibration/blink from the UI loop
         * (not the worker, which must stay focused on radio timing). */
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
                    exit = true;
                } else if(event.key == InputKeyOk) {
                    /* Re-learn all baselines from scratch, e.g. after
                     * moving to a new spot. */
                    furi_mutex_acquire(app->mutex, FuriWaitForever);
                    for(size_t i = 0; i < JAM_CHANNEL_COUNT; i++) {
                        app->channels[i].baseline_ready = false;
                        app->channels[i].alarm_streak = 0;
                        app->channels[i].alarm_active = false;
                    }
                    furi_mutex_release(app->mutex);
                }
            }
        }
    }

    app->running = false;
    furi_thread_join(app->worker_thread);
    furi_thread_free(app->worker_thread);

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

    jam_detector_app_free(app);
    return 0;
}
