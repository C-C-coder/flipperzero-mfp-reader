/*
 * Fox Hunt — manual-frequency RSSI homing aid.
 *
 * Tune to a frequency by hand, then "calibrate" where you're standing
 * (OK button) to zero the display there. As you move, the bar, the
 * pitch of a continuous tone and the rate of a vibration pulse all
 * rise the stronger the signal gets relative to that zero point -
 * i.e. warmer/colder feedback, like a classic ARDF fox-hunt receiver.
 *
 * Internal CC1101 only, receive-only: it never transmits. The internal
 * antenna has no directionality, so this gets you "closer/further",
 * not a compass bearing - for a rough direction, shield the Flipper
 * with your body and rotate; the direction where the signal dips most
 * is roughly opposite the source (manual body-nulling, a standard
 * ARDF technique with an omnidirectional antenna).
 */

#include <furi.h>
#include <furi_hal.h>
#include <gui/gui.h>
#include <input/input.h>
#include <notification/notification_messages.h>

#include <lib/subghz/devices/devices.h>
#include <lib/subghz/devices/cc1101_int/cc1101_int_interconnect.h>

#define TAG "FoxHunt"

#define FOXHUNT_FREQ_DEFAULT     433920000
#define FOXHUNT_STEP_FINE_HZ     10000 /* Left/Right */
#define FOXHUNT_STEP_COARSE_HZ   1000000 /* Up/Down */

/* Bar/tone/vibration all reach "full" this many dB above the
 * calibrated zero point. */
#define FOXHUNT_RANGE_DB         40.0f

#define FOXHUNT_DISPLAY_EMA_K    0.4f
#define FOXHUNT_RSSI_PERIOD_MS   30

#define FOXHUNT_TONE_MIN_HZ      280.0f
#define FOXHUNT_TONE_MAX_HZ      1800.0f
#define FOXHUNT_TONE_VOLUME      0.35f

#define FOXHUNT_VIBRO_MAX_MS     1400 /* pulse interval far / at zero */
#define FOXHUNT_VIBRO_MIN_MS     150 /* pulse interval right on top of it */

typedef struct {
    Gui* gui;
    ViewPort* view_port;
    FuriMessageQueue* input_queue;
    NotificationApp* notifications;
    FuriMutex* mutex;
    FuriThread* worker_thread;
    volatile bool running;

    const SubGhzDevice* device;

    uint32_t freq_hz;
    bool ref_set;
    float ref_level;
    float current; /* smoothed RSSI, dBm */

    bool audio_enabled;
    uint32_t last_vibro_ms;
} FoxHuntApp;

/* ---- Worker thread: owns RX, retunes whenever app->freq_hz changes ---- */

static int32_t foxhunt_worker(void* context) {
    FoxHuntApp* app = context;
    const SubGhzDevice* device = app->device;

    subghz_devices_begin(device);
    subghz_devices_reset(device);
    subghz_devices_load_preset(device, FuriHalSubGhzPresetOok650Async, NULL);

    uint32_t tuned_freq = 0;

    while(app->running) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        uint32_t want_freq = app->freq_hz;
        furi_mutex_release(app->mutex);

        if(want_freq != tuned_freq) {
            subghz_devices_idle(device);
            subghz_devices_set_frequency(device, want_freq);
            subghz_devices_set_rx(device);
            tuned_freq = want_freq;
            furi_delay_ms(15);
        }

        float rssi = subghz_devices_get_rssi(device);

        furi_mutex_acquire(app->mutex, FuriWaitForever);
        app->current += (rssi - app->current) * FOXHUNT_DISPLAY_EMA_K;
        float current = app->current;
        float ref_level = app->ref_level;
        bool ref_set = app->ref_set;
        bool audio_enabled = app->audio_enabled;
        furi_mutex_release(app->mutex);

        float frac = 0.0f;
        if(ref_set) {
            frac = (current - ref_level) / FOXHUNT_RANGE_DB;
            if(frac < 0.0f) frac = 0.0f;
            if(frac > 1.0f) frac = 1.0f;
        }

        if(ref_set && audio_enabled) {
            float tone = FOXHUNT_TONE_MIN_HZ + (FOXHUNT_TONE_MAX_HZ - FOXHUNT_TONE_MIN_HZ) * frac;
            if(furi_hal_speaker_is_mine() || furi_hal_speaker_acquire(10)) {
                furi_hal_speaker_start(tone, FOXHUNT_TONE_VOLUME);
            }
        } else {
            if(furi_hal_speaker_is_mine()) {
                furi_hal_speaker_stop();
                furi_hal_speaker_release();
            }
        }

        view_port_update(app->view_port);
        furi_delay_ms(FOXHUNT_RSSI_PERIOD_MS);
    }

    if(furi_hal_speaker_is_mine()) {
        furi_hal_speaker_stop();
        furi_hal_speaker_release();
    }

    subghz_devices_idle(device);
    subghz_devices_reset(device);
    subghz_devices_sleep(device);
    subghz_devices_end(device);
    return 0;
}

/* ---- GUI ---- */

static void foxhunt_draw_bar(Canvas* canvas, int x, int y, int w, int h, float frac) {
    if(frac < 0.0f) frac = 0.0f;
    if(frac > 1.0f) frac = 1.0f;
    canvas_draw_frame(canvas, x, y, w, h);
    int fill = (int)((w - 2) * frac);
    if(fill > 0) canvas_draw_box(canvas, x + 1, y + 1, fill, h - 2);
}

static void foxhunt_draw_callback(Canvas* canvas, void* context) {
    FoxHuntApp* app = context;
    canvas_clear(canvas);
    canvas_set_color(canvas, ColorBlack);

    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint32_t freq_hz = app->freq_hz;
    bool ref_set = app->ref_set;
    float current = app->current;
    float ref_level = app->ref_level;
    bool audio_enabled = app->audio_enabled;
    furi_mutex_release(app->mutex);

    canvas_set_font(canvas, FontPrimary);
    char title[24];
    snprintf(title, sizeof(title), "Fox Hunt%s", audio_enabled ? "" : " (leise)");
    canvas_draw_str(canvas, 2, 10, title);

    /* Pure integer formatting - the firmware build rejects any float/double
     * arithmetic reaching a variadic function (-Werror=double-promotion),
     * since the F7's FPU is single-precision only. */
    char freq_str[24];
    uint32_t mhz_whole = freq_hz / 1000000u;
    uint32_t mhz_hundredths = (freq_hz / 10000u) % 100u;
    snprintf(
        freq_str,
        sizeof(freq_str),
        "%lu.%02lu MHz",
        (unsigned long)mhz_whole,
        (unsigned long)mhz_hundredths);
    canvas_draw_str(canvas, 2, 26, freq_str);

    canvas_set_font(canvas, FontSecondary);

    if(!ref_set) {
        canvas_draw_str(canvas, 2, 42, "OK = hier kalibrieren (Nullpunkt)");
        canvas_draw_str(canvas, 2, 54, "Pfeiltasten: Frequenz wechseln");
    } else {
        float span = FOXHUNT_RANGE_DB;
        float frac = (current - ref_level) / span;
        foxhunt_draw_bar(canvas, 2, 36, 124, 10, frac);

        char line[32];
        snprintf(line, sizeof(line), "%+ddB seit Kalib.", (int)(current - ref_level));
        canvas_draw_str(canvas, 2, 58, line);

        char dbm[16];
        snprintf(dbm, sizeof(dbm), "%ddBm", (int)current);
        canvas_draw_str(canvas, 96, 58, dbm);
    }
}

static void foxhunt_input_callback(InputEvent* event, void* context) {
    FuriMessageQueue* queue = context;
    furi_message_queue_put(queue, event, FuriWaitForever);
}

/* ---- Lifecycle ---- */

static FoxHuntApp* foxhunt_app_alloc(void) {
    FoxHuntApp* app = malloc(sizeof(FoxHuntApp));
    memset(app, 0, sizeof(FoxHuntApp));

    app->mutex = furi_mutex_alloc(FuriMutexTypeNormal);
    app->input_queue = furi_message_queue_alloc(8, sizeof(InputEvent));
    app->notifications = furi_record_open(RECORD_NOTIFICATION);

    app->freq_hz = FOXHUNT_FREQ_DEFAULT;
    app->audio_enabled = true;

    app->view_port = view_port_alloc();
    view_port_draw_callback_set(app->view_port, foxhunt_draw_callback, app);
    view_port_input_callback_set(app->view_port, foxhunt_input_callback, app->input_queue);

    app->gui = furi_record_open(RECORD_GUI);
    gui_add_view_port(app->gui, app->view_port, GuiLayerFullscreen);

    return app;
}

static void foxhunt_app_free(FoxHuntApp* app) {
    gui_remove_view_port(app->gui, app->view_port);
    furi_record_close(RECORD_GUI);
    furi_record_close(RECORD_NOTIFICATION);
    view_port_free(app->view_port);
    furi_message_queue_free(app->input_queue);
    furi_mutex_free(app->mutex);
    free(app);
}

/* The CC1101/RF-switch combination on the Flipper only covers these three
 * bands (matches furi_hal_subghz_is_frequency_valid). IMPORTANT: that HAL
 * function - and subghz_devices_is_frequency_valid() built on top of it -
 * does NOT just return false for an out-of-band value, it calls
 * furi_crash() and reboots the whole device. So this check is done
 * entirely in plain arithmetic here, before anything ever gets near the
 * radio HAL, rather than by asking the HAL "is this valid?".
 *
 * The CC1101's PLL can only be programmed in steps of
 * 26 MHz / 2^16 =~ 396.73 Hz. Both furi_hal_subghz_set_frequency() and the
 * band-range check downstream of it operate on the *quantized* frequency
 * the chip actually ends up programmed to, not the value that was asked
 * for - and that quantization always rounds towards zero, so it can land
 * up to ~400 Hz on the wrong side of a band edge. Asking for exactly
 * 378,000,000 Hz can therefore get silently re-quantized to ~377,999,755 Hz
 * and crash, even though 378,000,000 itself is "in range". A margin well
 * above that ~400 Hz of slack keeps every value we ever hand to the radio
 * comfortably clear of all six edges, in both directions. */
#define FOXHUNT_BAND_EDGE_MARGIN_HZ 20000u

typedef struct {
    uint32_t lo;
    uint32_t hi;
} FoxhuntBand;

/* Already shrunk by the margin above - any value inside [lo,hi] is safe to
 * hand to the radio as-is. Ascending order matters for the gap-jump logic
 * below. */
static const FoxhuntBand foxhunt_bands[] = {
    {281000000u + FOXHUNT_BAND_EDGE_MARGIN_HZ, 361000000u - FOXHUNT_BAND_EDGE_MARGIN_HZ},
    {378000000u + FOXHUNT_BAND_EDGE_MARGIN_HZ, 481000000u - FOXHUNT_BAND_EDGE_MARGIN_HZ},
    {749000000u + FOXHUNT_BAND_EDGE_MARGIN_HZ, 962000000u - FOXHUNT_BAND_EDGE_MARGIN_HZ},
};
#define FOXHUNT_BAND_COUNT (sizeof(foxhunt_bands) / sizeof(foxhunt_bands[0]))

static bool foxhunt_frequency_in_valid_band(uint32_t freq) {
    for(size_t i = 0; i < FOXHUNT_BAND_COUNT; i++) {
        if(freq >= foxhunt_bands[i].lo && freq <= foxhunt_bands[i].hi) return true;
    }
    return false;
}

/* The gaps between the three bands are tens to hundreds of MHz wide - far
 * more than one fine/coarse step - so stepping off the end of a band would
 * otherwise just get silently rejected forever, stuck right at the edge.
 * Instead, when a step would land in a gap (or beyond the very first/last
 * band), jump straight to the near edge of the next reachable band in that
 * direction. Returns false if there is no further band that way (already
 * at the very top/bottom of the whole range). */
static bool foxhunt_next_band_edge(uint32_t freq, int32_t direction, uint32_t* out) {
    if(direction > 0) {
        for(size_t i = 0; i < FOXHUNT_BAND_COUNT; i++) {
            if(foxhunt_bands[i].lo > freq) {
                *out = foxhunt_bands[i].lo;
                return true;
            }
        }
    } else {
        for(size_t i = FOXHUNT_BAND_COUNT; i > 0; i--) {
            if(foxhunt_bands[i - 1].hi < freq) {
                *out = foxhunt_bands[i - 1].hi;
                return true;
            }
        }
    }
    return false;
}

static void foxhunt_try_step(FoxHuntApp* app, int32_t delta_hz) {
    furi_mutex_acquire(app->mutex, FuriWaitForever);
    uint32_t current = app->freq_hz;
    furi_mutex_release(app->mutex);

    uint32_t candidate = current + delta_hz;
    bool have_candidate = foxhunt_frequency_in_valid_band(candidate);

    if(!have_candidate) {
        /* Off the end of the current band (into a gap, or past the very
         * top/bottom) - jump to the next reachable band's near edge
         * instead of just getting stuck. */
        have_candidate = foxhunt_next_band_edge(current, delta_hz, &candidate);
    }

    if(have_candidate) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        app->freq_hz = candidate;
        app->ref_set = false; /* noise floor is frequency-specific */
        furi_mutex_release(app->mutex);
    }
}

int32_t foxhunt_app_entry(void* p) {
    UNUSED(p);
    FoxHuntApp* app = foxhunt_app_alloc();

    subghz_devices_init();
    app->device = subghz_devices_get_by_name(SUBGHZ_DEVICE_CC1101_INT_NAME);
    furi_check(app->device);

    app->running = true;
    app->worker_thread = furi_thread_alloc_ex("FoxHuntWorker", 2048, foxhunt_worker, app);
    furi_thread_start(app->worker_thread);

    notification_message(app->notifications, &sequence_display_backlight_enforce_on);

    InputEvent event;
    bool exit = false;
    while(!exit) {
        furi_mutex_acquire(app->mutex, FuriWaitForever);
        bool ref_set = app->ref_set;
        float current = app->current;
        float ref_level = app->ref_level;
        bool audio_enabled = app->audio_enabled;
        furi_mutex_release(app->mutex);

        if(ref_set && audio_enabled) {
            float frac = (current - ref_level) / FOXHUNT_RANGE_DB;
            if(frac < 0.0f) frac = 0.0f;
            if(frac > 1.0f) frac = 1.0f;
            uint32_t interval =
                FOXHUNT_VIBRO_MAX_MS - (uint32_t)((FOXHUNT_VIBRO_MAX_MS - FOXHUNT_VIBRO_MIN_MS) * frac);
            uint32_t now = furi_get_tick();
            if(now - app->last_vibro_ms > interval) {
                app->last_vibro_ms = now;
                notification_message(app->notifications, &sequence_single_vibro);
            }
        }

        if(furi_message_queue_get(app->input_queue, &event, 30) == FuriStatusOk) {
            if(event.type == InputTypeShort || event.type == InputTypeRepeat) {
                switch(event.key) {
                case InputKeyLeft:
                    foxhunt_try_step(app, -FOXHUNT_STEP_FINE_HZ);
                    break;
                case InputKeyRight:
                    foxhunt_try_step(app, FOXHUNT_STEP_FINE_HZ);
                    break;
                case InputKeyUp:
                    foxhunt_try_step(app, FOXHUNT_STEP_COARSE_HZ);
                    break;
                case InputKeyDown:
                    foxhunt_try_step(app, -FOXHUNT_STEP_COARSE_HZ);
                    break;
                case InputKeyOk:
                    if(event.type == InputTypeShort) {
                        furi_mutex_acquire(app->mutex, FuriWaitForever);
                        app->ref_level = app->current;
                        app->ref_set = true;
                        furi_mutex_release(app->mutex);
                    }
                    break;
                case InputKeyBack:
                    exit = true;
                    break;
                default:
                    break;
                }
            } else if(event.type == InputTypeLong && event.key == InputKeyOk) {
                furi_mutex_acquire(app->mutex, FuriWaitForever);
                app->audio_enabled = !app->audio_enabled;
                furi_mutex_release(app->mutex);
            } else if(event.type == InputTypeLong && event.key == InputKeyBack) {
                exit = true;
            }
        }
    }

    app->running = false;
    furi_thread_join(app->worker_thread);
    furi_thread_free(app->worker_thread);

    subghz_devices_deinit();

    notification_message(app->notifications, &sequence_display_backlight_enforce_auto);

    foxhunt_app_free(app);
    return 0;
}
