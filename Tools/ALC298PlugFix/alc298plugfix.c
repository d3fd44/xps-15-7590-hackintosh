/*
 * alc298plugfix.c — Pure userspace, event-driven Realtek ALC298 combo-jack daemon
 *                   for Dell XPS 15 7590 (macOS Tahoe / SimpleHDA + AppleALC).
 *
 * Talks directly to AppleALC's built-in ALCUserClientProvider (requires alcverbs=1 / alc-verbs=1).
 * Zero kexts required. Zero polling when idle (0.0 wakeups/sec via CoreAudio + IOKit events).
 *
 * What it fixes on Dell XPS 15 7590 (Realtek ALC298, rev 0x00100103, layout-id 16):
 *   1. Restores NID 0x18 pin control to 0x24 (IN_EN | VREF_80) + headphone amp COEFs + EAPD
 *      whenever headphones are plugged in or audio/mic streaming starts after AppleHDA idle D3,
 *      while letting AFG 0x01 sleep peacefully in D3 whenever audio is idle.
 *   2. Runs the Linux patch_realtek.c 0x10ec0298 CTIA-vs-TRS headset detection on plug/boot/wake:
 *        - 4-pole TRRS CTIA headset -> full headphone output + working headset mic (Line In).
 *        - 3-pole TRS headphones    -> clean TRS stereo output (mic bias off).
 *        - Unplugged                -> clean unplugged COEF state + speaker EAPD enabled.
 *   3. Caps NID 0x18 hardware mic boost at +20 dB (step 2 instead of +30 dB step 3) to reduce hiss.
 *   4. Re-synchronizes cleanly on wake from sleep via IORegisterForSystemPower and automatically
 *      re-attaches if coreaudiod restarts.
 */

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>

#include <dispatch/dispatch.h>
#include <CoreFoundation/CoreFoundation.h>
#include <CoreAudio/CoreAudio.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/IOPMLib.h>

#define MAX_TRACKED_DEVS   16
#define FALLBACK_POLL_NS   (1000ULL * NSEC_PER_MSEC)

static uint8_t g_mic_boost_cap = 0x02; /* +20 dB (steps: 0=0dB, 1=+10dB, 2=+20dB, 3=+30dB) */

static dispatch_queue_t      g_queue           = NULL;
static io_connect_t          g_conn            = 0;
static io_connect_t          g_root_port       = 0;
static IONotificationPortRef g_pwr_notify_port = NULL;
static io_object_t           g_pwr_notifier    = 0;
static dispatch_source_t     g_fallback_timer  = NULL;
static dispatch_source_t     g_sigterm_src     = NULL;
static dispatch_source_t     g_sigint_src      = NULL;

static int      g_last_plugged = -1; /* -1 = unknown, 0 = unplugged, 1 = plugged */
static bool     g_is_ctia      = false;
static bool     g_sleeping     = false;
static bool     g_verbose      = false;
static uint64_t g_routing_gen  = 0;
static uint64_t g_stream_gen   = 0;
static uint64_t g_rebind_gen   = 0;
static uint64_t g_wake_gen     = 0;

typedef struct {
    AudioDeviceID dev_id;
    bool          is_input;
    bool          has_gone;
    bool          has_out_ssrc;
    bool          has_out_jack;
    bool          has_in_ssrc;
    bool          has_in_jack;
    bool          has_in_vol_m;
    bool          has_in_vol_1;
    bool          has_in_vol_2;
} TrackedDevice;

static TrackedDevice g_devs[MAX_TRACKED_DEVS];
static size_t        g_dev_count     = 0;
static bool          g_sys_listeners = false;

static void log_msg(const char *fmt, ...) {
    if (!g_verbose) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    fflush(stderr);
    va_end(ap);
}

/* ---------- ALCUserClientProvider (HDA verbs) ---------- */

static void close_alc(void) {
    if (g_conn) {
        IOServiceClose(g_conn);
        g_conn = 0;
    }
}

static bool ensure_alc_connected(void) {
    if (g_conn) return true;
    io_service_t svc = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("ALCUserClientProvider"));
    if (!svc) return false;
    kern_return_t kr = IOServiceOpen(svc, mach_task_self(), 0, &g_conn);
    IOObjectRelease(svc);
    if (kr != KERN_SUCCESS) {
        g_conn = 0;
        return false;
    }
    return true;
}

static uint32_t send_verb(uint16_t nid, uint16_t verb, uint16_t param) {
    if (!ensure_alc_connected()) return 0xFFFFFFFF;
    uint64_t in[3] = { nid, verb, param };
    uint64_t out = 0;
    uint32_t out_cnt = 1;
    kern_return_t kr = IOConnectCallScalarMethod(g_conn, 0, in, 3, &out, &out_cnt);
    if (kr != KERN_SUCCESS) {
        close_alc();
        return 0xFFFFFFFF;
    }
    return (uint32_t)out;
}

static uint16_t read_coef(uint16_t idx) {
    send_verb(0x20, 0x500, idx);
    return (uint16_t)(send_verb(0x20, 0xC00, 0) & 0xFFFF);
}

static void write_coef(uint16_t idx, uint16_t val) {
    send_verb(0x20, 0x500, idx);
    /* IOHDACodecDevice::executeVerb shifts verb << 8 | (param & 0xFF) */
    send_verb(0x20, (uint16_t)(0x400 | ((val >> 8) & 0xFF)), (uint16_t)(val & 0xFF));
}

static void update_coef(uint16_t idx, uint16_t mask, uint16_t val) {
    uint16_t cur = read_coef(idx);
    uint16_t nxt = (uint16_t)((cur & ~mask) | (val & mask));
    if (nxt != cur) {
        write_coef(idx, nxt);
    }
}

/* ---------- ALC298 Codec State Machine ---------- */

static void apply_unplugged(void) {
    /* Linux patch_realtek.c 0x10ec0298 alc_headset_mode_unplugged */
    update_coef(0x19, 0x1300, 0x0300);
    update_coef(0x4f, 0xfcc0, 0xc400);
    update_coef(0x50, 0x2000, 0x2000);
    update_coef(0x56, 0x0006, 0x0006);
    update_coef(0x66, 0x0008, 0x0000);
    update_coef(0x67, 0x2000, 0x0000);
    send_verb(0x17, 0x70c, 0x02); /* Internal speaker EAPD enable */
    g_is_ctia = false;
    log_msg("alc298plugfix: state -> UNPLUGGED (speakers active)");
}

static void cap_mic_boost(void) {
    if (!g_is_ctia) return;
    uint32_t boost18 = send_verb(0x18, 0xB20, 0x00);
    if (boost18 != 0xFFFFFFFF && (boost18 & 0x7F) > g_mic_boost_cap) {
        send_verb(0x18, 0x370, g_mic_boost_cap); /* SET_AMP_GAIN_MUTE: Input L+R idx 0 */
        log_msg("alc298plugfix: capped NID 0x18 mic boost %u -> %u", boost18 & 0x7F, g_mic_boost_cap);
    }
}

static void maintain_plugged_pins(void) {
    if (g_sleeping || g_last_plugged != 1) return;

    uint32_t pin18 = send_verb(0x18, 0xF07, 0);
    if (pin18 != 0xFFFFFFFF && (pin18 & 0xFF) != 0x24) {
        send_verb(0x18, 0x705, 0x00); /* D0 */
        send_verb(0x18, 0x707, 0x24); /* IN_EN | VREF_80 */
        /* Re-assert COEFs in case codec reset across D3/wake */
        update_coef(0x50, 0x2000, 0x2000);
        update_coef(0x56, 0x0006, 0x0006);
        update_coef(0x66, 0x0008, 0x0000);
        update_coef(0x67, 0x2000, 0x0000);
        update_coef(0x8e, 0x0070, 0x0020);
        if (g_is_ctia) {
            update_coef(0x19, 0x1300, 0x1300);
            update_coef(0x4f, 0xfcc0, 0xd400);
        } else {
            update_coef(0x19, 0x1300, 0x0300);
            update_coef(0x4f, 0xfcc0, 0xc400);
        }
        log_msg("alc298plugfix: restored NID 0x18 pin 0x%02x -> 0x24", pin18 & 0xFF);
    }

    uint32_t eapd21 = send_verb(0x21, 0xF0C, 0);
    if (eapd21 != 0xFFFFFFFF && (eapd21 & 0x02) == 0) {
        send_verb(0x21, 0x70c, 0x02); /* Headphone EAPD enable */
    }

    cap_mic_boost();
}

static void apply_plugged_full(void) {
    /* Briefly wake AFG + NID 0x18 so hardware CTIA impedance check has VREF_80 */
    send_verb(0x01, 0x705, 0x00);
    send_verb(0x21, 0x70c, 0x02);
    send_verb(0x18, 0x705, 0x00);
    send_verb(0x18, 0x707, 0x24);

    /* Ensure headphone output amp bits stay enabled */
    update_coef(0x50, 0x2000, 0x2000);
    update_coef(0x56, 0x0006, 0x0006);
    update_coef(0x66, 0x0008, 0x0000);
    update_coef(0x67, 0x2000, 0x0000);

    /* Linux patch_realtek.c 0x10ec0298 alc_determine_headset_type */
    update_coef(0x19, 0x1300, 0x1300);
    uint16_t c50 = read_coef(0x50);
    update_coef(0x8e, 0x0070, (c50 & (1 << 12)) ? 0x0020 : 0x0010);
    update_coef(0x4f, 0xfcc0, 0xd400);
    usleep(300000);

    uint16_t det = read_coef(0x50);
    if ((det & 0x0070) == 0x0070) {
        /* 4-pole TRRS CTIA headset detected: keep CTIA active + headphone amp full on */
        g_is_ctia = true;
        send_verb(0x18, 0x370, g_mic_boost_cap);
        log_msg("alc298plugfix: state -> PLUGGED (CTIA headset + mic, c50=0x%04x)", det);
    } else {
        /* 3-pole TRS headphones: exit check-type mode cleanly */
        g_is_ctia = false;
        update_coef(0x4f, 0xfcc0, 0xc400);
        update_coef(0x19, 0x1300, 0x0300);
        log_msg("alc298plugfix: state -> PLUGGED (TRS headphones, c50=0x%04x)", det);
    }
    maintain_plugged_pins();
}

static void sync_jack_state(bool force_reinit) {
    if (g_sleeping) return;
    uint32_t sns21 = send_verb(0x21, 0xF09, 0);
    if (sns21 == 0xFFFFFFFF) return;

    int plugged = (sns21 & 0x80000000U) ? 1 : 0;
    if (force_reinit || plugged != g_last_plugged) {
        g_last_plugged = plugged;
        if (plugged) {
            apply_plugged_full();
        } else {
            apply_unplugged();
        }
    } else if (plugged) {
        maintain_plugged_pins();
    }
}

/* ---------- Scheduled One-Shot Helpers (all run on g_queue) ---------- */

static void stream_followup_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_stream_gen || g_sleeping) return;
    if (g_last_plugged == 1) {
        maintain_plugged_pins();
    }
}

static void routing_followup_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_routing_gen || g_sleeping) return;
    if (g_last_plugged == 1) {
        maintain_plugged_pins();
    }
}

static void routing_debounced_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_routing_gen || g_sleeping) return;
    sync_jack_state(false);
    if (g_last_plugged == 1) {
        dispatch_after_f(
            dispatch_time(DISPATCH_TIME_NOW, (int64_t)(500ULL * NSEC_PER_MSEC)),
            g_queue,
            (void *)(uintptr_t)gen,
            routing_followup_cb
        );
    }
}

static void handle_routing_event_q(void *ctx) {
    (void)ctx;
    if (g_sleeping) return;
    uint64_t gen = ++g_routing_gen;
    dispatch_after_f(
        dispatch_time(DISPATCH_TIME_NOW, (int64_t)(150ULL * NSEC_PER_MSEC)),
        g_queue,
        (void *)(uintptr_t)gen,
        routing_debounced_cb
    );
}

static void handle_stream_start_q(void *ctx) {
    (void)ctx;
    if (g_sleeping) return;
    if (g_last_plugged == -1) {
        sync_jack_state(true);
    } else if (g_last_plugged == 1) {
        maintain_plugged_pins();
    } else {
        return;
    }

    uint64_t gen = ++g_stream_gen;
    dispatch_after_f(
        dispatch_time(DISPATCH_TIME_NOW, (int64_t)(150ULL * NSEC_PER_MSEC)),
        g_queue,
        (void *)(uintptr_t)gen,
        stream_followup_cb
    );
    dispatch_after_f(
        dispatch_time(DISPATCH_TIME_NOW, (int64_t)(500ULL * NSEC_PER_MSEC)),
        g_queue,
        (void *)(uintptr_t)gen,
        stream_followup_cb
    );
}

static void handle_input_vol_q(void *ctx) {
    (void)ctx;
    if (g_sleeping || g_last_plugged != 1 || !g_is_ctia) return;
    cap_mic_boost();
}

/* ---------- Fallback Poll Timer (only used if CoreAudio unavailable) ---------- */

static void stop_fallback_timer(void) {
    if (g_fallback_timer) {
        dispatch_source_cancel(g_fallback_timer);
        dispatch_release(g_fallback_timer);
        g_fallback_timer = NULL;
    }
}

static void start_fallback_timer(void) {
    if (g_fallback_timer) return;
    log_msg("alc298plugfix: CoreAudio unavailable; starting 1s fallback poll timer");
    g_fallback_timer = dispatch_source_create(DISPATCH_SOURCE_TYPE_TIMER, 0, 0, g_queue);
    dispatch_source_set_timer(
        g_fallback_timer,
        dispatch_time(DISPATCH_TIME_NOW, (int64_t)FALLBACK_POLL_NS),
        FALLBACK_POLL_NS,
        200ULL * NSEC_PER_MSEC
    );
    dispatch_source_set_event_handler_f(g_fallback_timer, (dispatch_function_t)handle_routing_event_q);
    dispatch_resume(g_fallback_timer);
}

/* ---------- CoreAudio Event Listeners (0 wakeups/sec when idle) ---------- */

static OSStatus device_prop_cb(
    AudioObjectID obj,
    UInt32 naddr,
    const AudioObjectPropertyAddress *addrs,
    void *ctx
) {
    (void)ctx;
    bool routing_changed = false;
    bool stream_started  = false;
    bool input_vol       = false;

    for (UInt32 i = 0; i < naddr; i++) {
        AudioObjectPropertySelector sel = addrs[i].mSelector;
        if (sel == kAudioDevicePropertyJackIsConnected || sel == kAudioDevicePropertyDataSource) {
            routing_changed = true;
        } else if (sel == kAudioDevicePropertyDeviceIsRunningSomewhere) {
            UInt32 running = 0;
            UInt32 sz = sizeof(running);
            if (AudioObjectGetPropertyData(obj, &addrs[i], 0, NULL, &sz, &running) == noErr && running != 0) {
                stream_started = true;
            }
        } else if (sel == kAudioDevicePropertyVolumeScalar && addrs[i].mScope == kAudioObjectPropertyScopeInput) {
            input_vol = true;
        }
    }

    if (routing_changed) {
        dispatch_async_f(g_queue, NULL, handle_routing_event_q);
    }
    if (stream_started) {
        dispatch_async_f(g_queue, NULL, handle_stream_start_q);
    }
    if (input_vol) {
        dispatch_async_f(g_queue, NULL, handle_input_vol_q);
    }
    return noErr;
}

static void detach_device_listeners(void) {
    for (size_t i = 0; i < g_dev_count; i++) {
        TrackedDevice *d = &g_devs[i];
        AudioObjectPropertyAddress a;
        if (d->has_gone) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyDeviceIsRunningSomewhere, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_out_ssrc) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_out_jack) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyJackIsConnected, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_in_ssrc) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeInput, kAudioObjectPropertyElementMain };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_in_jack) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyJackIsConnected, kAudioObjectPropertyScopeInput, kAudioObjectPropertyElementMain };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_in_vol_m) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 0 };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_in_vol_1) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 1 };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
        if (d->has_in_vol_2) {
            a = (AudioObjectPropertyAddress){ kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 2 };
            AudioObjectRemovePropertyListener(d->dev_id, &a, device_prop_cb, NULL);
        }
    }
    g_dev_count = 0;
}

static bool try_listen(AudioDeviceID id, AudioObjectPropertySelector sel, AudioObjectPropertyScope scope, AudioObjectPropertyElement elem) {
    AudioObjectPropertyAddress a = { sel, scope, elem };
    if (!AudioObjectHasProperty(id, &a)) return false;
    return AudioObjectAddPropertyListener(id, &a, device_prop_cb, NULL) == noErr;
}

static size_t attach_hda_device_listeners(void) {
    detach_device_listeners();

    AudioObjectPropertyAddress devs_addr = {
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = 0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &devs_addr, 0, NULL, &sz) != noErr || sz == 0) {
        return 0;
    }

    UInt32 cnt = sz / sizeof(AudioDeviceID);
    AudioDeviceID *devs = calloc(cnt, sizeof(AudioDeviceID));
    if (!devs) return 0;

    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &devs_addr, 0, NULL, &sz, devs) != noErr) {
        free(devs);
        return 0;
    }

    for (UInt32 i = 0; i < cnt && g_dev_count < MAX_TRACKED_DEVS; i++) {
        CFStringRef uid = NULL;
        UInt32 usz = sizeof(uid);
        AudioObjectPropertyAddress uid_addr = {
            kAudioDevicePropertyDeviceUID,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        if (AudioObjectGetPropertyData(devs[i], &uid_addr, 0, NULL, &usz, &uid) != noErr || !uid) {
            continue;
        }
        char ubuf[256] = {0};
        bool ok = CFStringGetCString(uid, ubuf, sizeof(ubuf), kCFStringEncodingUTF8);
        CFRelease(uid);
        if (!ok || strstr(ubuf, "AppleHDAEngine") == NULL) {
            continue;
        }

        TrackedDevice td;
        memset(&td, 0, sizeof(td));
        td.dev_id       = devs[i];
        td.is_input     = (strstr(ubuf, "AppleHDAEngineInput") != NULL);
        td.has_gone     = try_listen(devs[i], kAudioDevicePropertyDeviceIsRunningSomewhere, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain);
        td.has_out_ssrc = try_listen(devs[i], kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain);
        td.has_out_jack = try_listen(devs[i], kAudioDevicePropertyJackIsConnected, kAudioObjectPropertyScopeOutput, kAudioObjectPropertyElementMain);
        td.has_in_ssrc  = try_listen(devs[i], kAudioDevicePropertyDataSource, kAudioObjectPropertyScopeInput, kAudioObjectPropertyElementMain);
        td.has_in_jack  = try_listen(devs[i], kAudioDevicePropertyJackIsConnected, kAudioObjectPropertyScopeInput, kAudioObjectPropertyElementMain);
        if (td.is_input) {
            td.has_in_vol_m = try_listen(devs[i], kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 0);
            td.has_in_vol_1 = try_listen(devs[i], kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 1);
            td.has_in_vol_2 = try_listen(devs[i], kAudioDevicePropertyVolumeScalar, kAudioObjectPropertyScopeInput, 2);
        }

        if (td.has_gone || td.has_out_ssrc || td.has_out_jack || td.has_in_ssrc || td.has_in_jack) {
            g_devs[g_dev_count++] = td;
            log_msg("alc298plugfix: listening on %s (id=%u)", ubuf, (unsigned)devs[i]);
        }
    }

    free(devs);
    return g_dev_count;
}

static void rebind_coreaudio_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_rebind_gen) return;
    size_t n = attach_hda_device_listeners();
    if (n > 0) {
        stop_fallback_timer();
        sync_jack_state(false);
    } else {
        start_fallback_timer();
    }
}

static void schedule_rebind_q(void *ctx) {
    (void)ctx;
    uint64_t gen = ++g_rebind_gen;
    dispatch_after_f(
        dispatch_time(DISPATCH_TIME_NOW, (int64_t)(300ULL * NSEC_PER_MSEC)),
        g_queue,
        (void *)(uintptr_t)gen,
        rebind_coreaudio_cb
    );
}

static OSStatus sys_prop_cb(
    AudioObjectID obj,
    UInt32 naddr,
    const AudioObjectPropertyAddress *addrs,
    void *ctx
) {
    (void)obj;
    (void)naddr;
    (void)addrs;
    (void)ctx;
    dispatch_async_f(g_queue, NULL, schedule_rebind_q);
    return noErr;
}

static void setup_coreaudio_listeners(void) {
    /* Let CoreAudio dispatch HAL callbacks on its own internal thread */
    CFRunLoopRef null_rl = NULL;
    AudioObjectPropertyAddress rl_addr = {
        kAudioHardwarePropertyRunLoop,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectSetPropertyData(kAudioObjectSystemObject, &rl_addr, 0, NULL, sizeof(null_rl), &null_rl);

    AudioObjectPropertyAddress devs_addr = {
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectPropertyAddress srst_addr = {
        kAudioHardwarePropertyServiceRestarted,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    if (!g_sys_listeners) {
        AudioObjectAddPropertyListener(kAudioObjectSystemObject, &devs_addr, sys_prop_cb, NULL);
        AudioObjectAddPropertyListener(kAudioObjectSystemObject, &srst_addr, sys_prop_cb, NULL);
        g_sys_listeners = true;
    }

    size_t n = 0;
    for (int attempt = 0; attempt < 30; attempt++) {
        n = attach_hda_device_listeners();
        if (n > 0) break;
        sleep(1);
    }

    if (n > 0) {
        log_msg("alc298plugfix: event-driven mode active (%zu HDA engines, 0 idle wakeups/s)", n);
    } else {
        start_fallback_timer();
    }
}

static void teardown_coreaudio_listeners(void) {
    detach_device_listeners();
    if (g_sys_listeners) {
        AudioObjectPropertyAddress devs_addr = {
            kAudioHardwarePropertyDevices,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        AudioObjectPropertyAddress srst_addr = {
            kAudioHardwarePropertyServiceRestarted,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        AudioObjectRemovePropertyListener(kAudioObjectSystemObject, &devs_addr, sys_prop_cb, NULL);
        AudioObjectRemovePropertyListener(kAudioObjectSystemObject, &srst_addr, sys_prop_cb, NULL);
        g_sys_listeners = false;
    }
}

/* ---------- Sleep / Wake Notifications (run on g_queue) ---------- */

static void wake_sync_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_wake_gen || g_sleeping) return;
    sync_jack_state(true);
}

static void wake_verify_cb(void *ctx) {
    uint64_t gen = (uint64_t)(uintptr_t)ctx;
    if (gen != g_wake_gen || g_sleeping) return;
    if (g_last_plugged == 1) {
        maintain_plugged_pins();
    }
}

static void power_cb(void *refcon, io_service_t service, natural_t msg_type, void *msg_arg) {
    (void)refcon;
    (void)service;
    switch (msg_type) {
        case kIOMessageCanSystemSleep:
            IOAllowPowerChange(g_root_port, (long)msg_arg);
            break;
        case kIOMessageSystemWillSleep:
            g_sleeping = true;
            IOAllowPowerChange(g_root_port, (long)msg_arg);
            break;
        case kIOMessageSystemHasPoweredOn: {
            g_sleeping = false;
            uint64_t gen = ++g_wake_gen;
            log_msg("alc298plugfix: wake detected, scheduling codec re-sync");
            dispatch_after_f(
                dispatch_time(DISPATCH_TIME_NOW, (int64_t)(1500ULL * NSEC_PER_MSEC)),
                g_queue,
                (void *)(uintptr_t)gen,
                wake_sync_cb
            );
            dispatch_after_f(
                dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3000ULL * NSEC_PER_MSEC)),
                g_queue,
                (void *)(uintptr_t)gen,
                wake_verify_cb
            );
            break;
        }
        default:
            break;
    }
}

/* ---------- Signals & Diagnostics ---------- */

static void shutdown_cb(void *ctx) {
    (void)ctx;
    stop_fallback_timer();
    teardown_coreaudio_listeners();
    if (g_pwr_notifier) IODeregisterForSystemPower(&g_pwr_notifier);
    if (g_pwr_notify_port) IONotificationPortDestroy(g_pwr_notify_port);
    if (g_root_port) IOServiceClose(g_root_port);
    close_alc();
    exit(0);
}

static void print_status(void) {
    if (!ensure_alc_connected()) {
        fprintf(stderr, "Error: cannot open ALCUserClientProvider (is alcverbs=1 active?)\n");
        exit(1);
    }
    uint32_t sns21 = send_verb(0x21, 0xF09, 0);
    printf("Jack 0x21 : %s (sns=0x%08x, pin=0x%02x, eapd=0x%02x, unsol=0x%02x)\n",
           (sns21 & 0x80000000U) ? "PLUGGED" : "UNPLUGGED",
           sns21, send_verb(0x21, 0xF07, 0), send_verb(0x21, 0xF0C, 0), send_verb(0x21, 0xF08, 0));
    printf("Mic  0x18 : pwr=0x%02x pin=0x%02x sns=0x%08x boost=%u\n",
           send_verb(0x18, 0xF05, 0), send_verb(0x18, 0xF07, 0),
           send_verb(0x18, 0xF09, 0), send_verb(0x18, 0xB20, 0x00) & 0x7F);
    printf("Spk  0x17 : pwr=0x%02x pin=0x%02x eapd=0x%02x\n",
           send_verb(0x17, 0xF05, 0), send_verb(0x17, 0xF07, 0), send_verb(0x17, 0xF0C, 0));
    printf("COEFs     : 4f=%04x 50=%04x 56=%04x 66=%04x 67=%04x 19=%04x 8e=%04x\n",
           read_coef(0x4f), read_coef(0x50), read_coef(0x56), read_coef(0x66),
           read_coef(0x67), read_coef(0x19), read_coef(0x8e));
    close_alc();
}

static void daemon_startup_q(void *ctx) {
    (void)ctx;

    /* Wait up to 30s at boot for AppleALC / SimpleHDA to publish ALCUserClientProvider */
    for (int attempt = 0; attempt < 30 && !ensure_alc_connected(); attempt++) {
        sleep(1);
    }

    sync_jack_state(true);

    /* Register for system sleep/wake notifications on g_queue */
    g_root_port = IORegisterForSystemPower(NULL, &g_pwr_notify_port, power_cb, &g_pwr_notifier);
    if (g_root_port && g_pwr_notify_port) {
        IONotificationPortSetDispatchQueue(g_pwr_notify_port, g_queue);
    }

    /* Register event-driven CoreAudio HAL listeners (zero idle wakeups) */
    setup_coreaudio_listeners();
}

int main(int argc, char **argv) {
    bool run_once = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--status") == 0) {
            print_status();
            return 0;
        } else if (strcmp(argv[i], "--once") == 0) {
            run_once = true;
            g_verbose = true;
        } else if (strcmp(argv[i], "--verbose") == 0 || strcmp(argv[i], "-v") == 0) {
            g_verbose = true;
        } else if (strcmp(argv[i], "--mic-boost") == 0 && i + 1 < argc) {
            long b = strtol(argv[++i], NULL, 0);
            if (b >= 0 && b <= 3) g_mic_boost_cap = (uint8_t)b;
        }
    }

    if (run_once) {
        sync_jack_state(true);
        print_status();
        return 0;
    }

    g_queue = dispatch_queue_create("com.xps7590.alc298plugfix", DISPATCH_QUEUE_SERIAL);

    signal(SIGTERM, SIG_IGN);
    signal(SIGINT, SIG_IGN);

    g_sigterm_src = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGTERM, 0, g_queue);
    dispatch_source_set_event_handler_f(g_sigterm_src, shutdown_cb);
    dispatch_resume(g_sigterm_src);

    g_sigint_src = dispatch_source_create(DISPATCH_SOURCE_TYPE_SIGNAL, SIGINT, 0, g_queue);
    dispatch_source_set_event_handler_f(g_sigint_src, shutdown_cb);
    dispatch_resume(g_sigint_src);

    dispatch_async_f(g_queue, NULL, daemon_startup_q);

    dispatch_main();
    return 0;
}
