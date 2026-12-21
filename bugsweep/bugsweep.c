#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <gui/view_port.h>
#include <input/input.h>
#include <notification/notification.h>
#include <notification/notification_messages.h>
#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>

#include <stdlib.h>
#include <string.h>
#include <stdio.h>

/*
 * Bug Sweep - extension of the Jam Detector idea.
 *
 * Instead of watching a handful of known frequencies, this sweeps the
 * ENTIRE usable Sub-GHz range of the internal CC1101 (all three bands the
 * hardware actually supports), learns a quiet-room noise floor per
 * channel, and flags any channel that stays noticeably louder than its
 * own baseline across several consecutive full sweeps. A short, isolated
 * blip (someone's garage remote, a key fob) decays away again; a
 * continuously-transmitting device (an audio/video bug, an unexpected
 * sender) keeps tripping the same channel sweep after sweep and gets
 * flagged.
 *
 * Internal CC1101 range only: this can find a Sub-GHz transmitter, not a
 * WiFi/Bluetooth one (phones, most modern WiFi cameras, BLE trackers are
 * all outside these bands).
 *
 * Frequencies are generated ONLY from the pure-arithmetic, margin-padded
 * band table below - exactly the same approach used to fix the Fox Hunt
 * and Spectrum Analyzer crashes, i.e. subghz_devices_is_frequency_valid()
 * is never called, because on this firmware it crashes (furi_crash())
 * instead of returning false for an out-of-band value. By construction
 * every generated channel here already sits safely inside a valid band.
 */

#define BUGSWEEP_BAND_EDGE_MARGIN_HZ 20000u
#define BUGSWEEP_STEP_HZ 200000u

#define BUGSWEEP_SETTLE_DELAY_MS 12
#define BUGSWEEP_BASELINE_EMA_K 0.02f
#define BUGSWEEP_ALARM_MARGIN_DB 18.0f
#define BUGSWEEP_ALARM_STREAK_ON 3
#define BUGSWEEP_ALARM_PULSE_MS 900
#define BUGSWEEP_MAX_FLAGGED_SHOWN 2

typedef struct {
    uint32_t lo;
    uint32_t hi;
} BugsweepBand;

static const BugsweepBand bugsweep_bands[] = {
    {281000000u + BUGSWEEP_BAND_EDGE_MARGIN_HZ, 361000000u - BUGSWEEP_BAND_EDGE_MARGIN_HZ},
    {378000000u + BUGSWEEP_BAND_EDGE_MARGIN_HZ, 481000000u - BUGSWEEP_BAND_EDGE_MARGIN_HZ},
    {749000000u + BUGSWEEP_BAND_EDGE_MARGIN_HZ, 962000000u - BUGSWEEP_BAND_EDGE_MARGIN_HZ},
};
#define BUGSWEEP_BAND_COUNT (sizeof(bugsweep_bands) / sizeof(bugsweep_bands[0]))

typedef struct {
    uint32_t freq_hz;
    float baseline;
    bool baseline_ready;
    uint8_t streak;
    bool alarm;
    float last_margin_db;
} BugsweepChannel;

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;
    FuriThread* worker_thread;
    volatile bool running;

    const SubGhzDevice* device;

    BugsweepChannel* channels;
    uint32_t channel_count;
    uint32_t current_index;
    uint32_t sweeps_done;

    uint32_t flagged_freqs[BUGSWEEP_MAX_FLAGGED_SHOWN];
    float flagged_margin_db[BUGSWEEP_MAX_FLAGGED_SHOWN];
    uint32_t flagged_count;
    bool any_alarm;

    uint32_t last_pulse_tick;
} BugsweepApp;

static uint32_t bugsweep_count_channels(void) {
    uint32_t count = 0;
    for(size_t i = 0; i < BUGSWEEP_BAND_COUNT; i++) {
        uint32_t lo = bugsweep_bands[i].lo;
        uint32_t hi = bugsweep_bands[i].hi;
        count += (hi - lo) / BUGSWEEP_STEP_HZ + 1;
    }
    return count;
}

static void bugsweep_build_channels(BugsweepChannel* channels, uint32_t count) {
    uint32_t idx = 0;
    for(size_t i = 0; i < BUGSWEEP_BAND_COUNT && idx < count; i++) {
        uint32_t lo = bugsweep_bands[i].lo;
        uint32_t hi = bugsweep_bands[i].hi;
        for(uint32_t f = lo; f <= hi && idx < count; f += BUGSWEEP_STEP_HZ) {
            channels[idx].freq_hz = f;
            channels[idx].baseline = 0.0f;
            channels[idx].baseline_ready = false;
            channels[idx].streak = 0;
            channels[idx].alarm = false;
            channels[idx].last_margin_db = 0.0f;
            idx++;
        }
    }
}

static void bugsweep_reset_learning(BugsweepApp* app) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    for(uint32_t i = 0; i < app->channel_count; i++) {
        app->channels[i].baseline_ready = false;
        app->channels[i].streak = 0;
        app->channels[i].alarm = false;
        app->channels[i].last_margin_db = 0.0f;
    }
    app->flagged_count = 0;
    app->any_alarm = false;
    app->sweeps_done = 0;
    furi_mutex_release(app->mutex);
}

static int32_t bugsweep_worker(void* context) {
    BugsweepApp* app = context;

    subghz_devices_begin(app->device);
    subghz_devices_reset(app->device);
    subghz_devices_load_preset(app->device, FuriHalSubGhzPresetOok650Async, NULL);

    while(app->running) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        uint32_t index = app->current_index;
        furi_mutex_release(app->mutex);

        BugsweepChannel* ch = &app->channels[index];
        uint32_t freq_hz = ch->freq_hz;

        subghz_devices_idle(app->device);
        subghz_devices_set_frequency(app->device, freq_hz);
        subghz_devices_set_rx(app->device);
        furi_delay_ms(BUGSWEEP_SETTLE_DELAY_MS);

        float rssi = subghz_devices_get_rssi(app->device);

        furi_mutex_acquire(app->mutex, FuriWaitForever);

        bool hit = ch->baseline_ready && (rssi > ch->baseline + BUGSWEEP_ALARM_MARGIN_DB);

        if(hit) {
            ch->last_margin_db = rssi - ch->baseline;
            if(ch->streak < BUGSWEEP_ALARM_STREAK_ON) ch->streak++;
        } else {
            if(ch->streak > 0) ch->streak--;
            if(!ch->baseline_ready) {
                ch->baseline = rssi;
                ch->baseline_ready = true;
            } else {
                ch->baseline += (rssi - ch->baseline) * BUGSWEEP_BASELINE_EMA_K;
            }
        }

        bool was_alarm = ch->alarm;
        if(ch->streak >= BUGSWEEP_ALARM_STREAK_ON) {
            ch->alarm = true;
        } else if(ch->streak == 0) {
            ch->alarm = false;
        }
        bool new_alarm = ch->alarm && !was_alarm;

        uint32_t next_index = index + 1;
        bool sweep_wrapped = false;
        if(next_index >= app->channel_count) {
            next_index = 0;
            sweep_wrapped = true;
        }
        app->current_index = next_index;
        if(sweep_wrapped) app->sweeps_done++;

        uint32_t flagged_count = 0;
        for(uint32_t i = 0; i < app->channel_count && flagged_count < BUGSWEEP_MAX_FLAGGED_SHOWN; i++) {
            if(app->channels[i].alarm) {
                app->flagged_freqs[flagged_count] = app->channels[i].freq_hz;
                app->flagged_margin_db[flagged_count] = app->channels[i].last_margin_db;
                flagged_count++;
            }
        }
        app->flagged_count = flagged_count;
        app->any_alarm = flagged_count > 0;

        furi_mutex_release(app->mutex);

        if(new_alarm) {
            notification_message(app->notifications, &sequence_double_vibro);
            notification_message(app->notifications, &sequence_blink_red_100);
        }

        view_port_update(app->view_port);
    }

    subghz_devices_idle(app->device);
    subghz_devices_reset(app->device);
    subghz_devices_sleep(app->device);
    subghz_devices_end(app->device);

    return 0;
}

static void bugsweep_draw_bar(Canvas* canvas, int32_t x, int32_t y, int32_t w, int32_t h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int32_t fill = (int32_t)((float)(w - 2) * frac);
    if(fill > 0) {
        canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
    }
}

static void bugsweep_format_mhz(uint32_t freq_hz, char* out, size_t out_size) {
    uint32_t mhz_whole = freq_hz / 1000000u;
    uint32_t mhz_hundredths = (freq_hz / 10000u) % 100u;
    snprintf(out, out_size, "%lu.%02lu", (unsigned long)mhz_whole, (unsigned long)mhz_hundredths);
}

static void bugsweep_draw_callback(Canvas* canvas, void* context) {
    BugsweepApp* app = context;

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint32_t freq_hz = app->channels[app->current_index].freq_hz;
    uint32_t index = app->current_index;
    uint32_t total = app->channel_count;
    uint32_t sweeps = app->sweeps_done;
    uint32_t flagged_count = app->flagged_count;
    uint32_t flagged_freqs[BUGSWEEP_MAX_FLAGGED_SHOWN];
    float flagged_margin[BUGSWEEP_MAX_FLAGGED_SHOWN];
    for(uint32_t i = 0; i < flagged_count; i++) {
        flagged_freqs[i] = app->flagged_freqs[i];
        flagged_margin[i] = app->flagged_margin_db[i];
    }
    furi_mutex_release(app->mutex);

    canvas_clear(canvas);

    canvas_set_font(canvas, FontPrimary);
    canvas_draw_str(canvas, 2, 10, "Bug Sweep");

    canvas_set_font(canvas, FontSecondary);

    char freq_str[16];
    bugsweep_format_mhz(freq_hz, freq_str, sizeof(freq_str));
    char line1[32];
    snprintf(line1, sizeof(line1), "%s MHz", freq_str);
    canvas_draw_str(canvas, 2, 22, line1);

    char sweep_str[24];
    snprintf(sweep_str, sizeof(sweep_str), "Durchlauf %lu", (unsigned long)sweeps);
    canvas_draw_str(canvas, 68, 22, sweep_str);

    float frac = total > 0 ? (float)index / (float)total : 0.0f;
    bugsweep_draw_bar(canvas, 2, 27, 124, 6, frac);

    canvas_draw_line(canvas, 0, 37, 128, 37);

    if(flagged_count == 0) {
        canvas_draw_str(canvas, 2, 48, "Keine Auffaelligkeiten");
        canvas_draw_str(canvas, 2, 60, "OK: neu lernen  Zurueck: Ende");
    } else {
        for(uint32_t i = 0; i < flagged_count; i++) {
            char f_str[16];
            bugsweep_format_mhz(flagged_freqs[i], f_str, sizeof(f_str));
            char line[32];
            snprintf(
                line,
                sizeof(line),
                "%s MHz  +%ddB",
                f_str,
                (int)flagged_margin[i]);
            canvas_draw_str(canvas, 2, 48 + 12 * (int)i, line);
        }
    }
}

static void bugsweep_input_callback(InputEvent* input_event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, input_event, FuriWaitForever);
}

int32_t bugsweep_app_entry(void* p) {
    UNUSED(p);

    BugsweepApp* app = malloc(sizeof(BugsweepApp));
    memset(app, 0, sizeof(BugsweepApp));

    app->channel_count = bugsweep_count_channels();
    app->channels = malloc(sizeof(BugsweepChannel) * app->channel_count);
    bugsweep_build_channels(app->channels, app->channel_count);

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->gui = furi_record_open(RECORD_GUI);
    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, bugsweep_draw_callback, app);
    view_port_input_callback_set(app->view_port, bugsweep_input_callback, app->input_queue);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    subghz_devices_init();
    app->device = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);

    app->running = true;
    app->last_pulse_tick = furi_get_tick();
    app->worker_thread = furi_thread_alloc_ex("BugsweepWorker", 2048, bugsweep_worker, app);
    furi_thread_start(app->worker_thread);

    bool exit_loop = false;
    InputEvent event;
    while(!exit_loop) {
        if(furi_message_queue_get(app->input_queue, &event, 100) == FuriStatusOk) {
            if(event.type == InputTypeShort) {
                if(event.key == InputKeyBack) {
                    exit_loop = true;
                } else if(event.key == InputKeyOk) {
                    bugsweep_reset_learning(app);
                    view_port_update(app->view_port);
                }
            }
        }

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        bool alarm_now = app->any_alarm;
        furi_mutex_release(app->mutex);

        if(alarm_now) {
            uint32_t now = furi_get_tick();
            if(now - app->last_pulse_tick >= furi_ms_to_ticks(BUGSWEEP_ALARM_PULSE_MS)) {
                notification_message(app->notifications, &sequence_double_vibro);
                notification_message(app->notifications, &sequence_blink_red_100);
                app->last_pulse_tick = now;
            }
        }
    }

    app->running = false;
    furi_thread_join(app->worker_thread);
    furi_thread_free(app->worker_thread);

    subghz_devices_deinit();

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

    gui_remove_view_port(app->gui, app->view_port);
    view_port_free(app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);

    free(app->channels);
    free(app);

    return 0;
}
