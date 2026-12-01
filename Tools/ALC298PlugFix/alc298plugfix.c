/*
 * alc298plugfix.c — Pure userspace Realtek ALC298 combo-jack daemon for Dell XPS 15 7590.
 *
 * Talks directly to AppleALC's built-in ALCUserClientProvider (requires alcverbs=1 / alc-verbs=1).
 * Zero kexts required — completely safe on macOS Tahoe (SimpleHDA + AppleALC).
 *
 * What it fixes on Dell XPS 15 7590 (Realtek ALC298, rev 0x00100103, layout-id 16):
 *   1. Keeps NID 0x18 pin control at 0x24 (IN_EN | VREF_80) while headphones are plugged in,
 *      preventing macOS AppleHDA's idle power-down / replug from cutting off headphone audio.
 *   2. Runs the Linux patch_realtek.c 0x10ec0298 CTIA-vs-TRS headset detection on plug/boot/wake:
 *        - 4-pole TRRS CTIA headset -> full headphone output + working headset mic (Line In).
 *        - 3-pole TRS headphones    -> clean TRS stereo output (mic bias off).
 *        - Unplugged                -> clean unplugged COEF state + speaker EAPD enabled.
 *   3. Caps NID 0x18 hardware mic boost at +20 dB (step 2 instead of +30 dB step 3) to reduce hiss.
 *   4. Re-synchronizes cleanly on wake from sleep via IORegisterForSystemPower.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/IOPMLib.h>

#define POLL_INTERVAL_SEC 0.25

static uint8_t g_mic_boost_cap = 0x02; /* +20 dB (steps: 0=0dB, 1=+10dB, 2=+20dB, 3=+30dB) */

static io_connect_t g_conn = 0;
static io_connect_t g_root_port = 0;
static IONotificationPortRef g_pwr_notify_port = NULL;
static io_object_t g_pwr_notifier = 0;
static CFRunLoopRef g_runloop = NULL;

static int  g_last_plugged = -1; /* -1 = unknown, 0 = unplugged, 1 = plugged */
static bool g_is_ctia = false;
static bool g_sleeping = false;
static bool g_verbose = false;

static void log_msg(const char *fmt, ...) {
    if (!g_verbose) return;
    va_list ap;
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    fflush(stderr);
    va_end(ap);
}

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

static void maintain_plugged_pins(void) {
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

    if (g_is_ctia) {
        /* Cap NID 0x18 input boost to reduce background noise on inline headset mics */
        uint32_t boost18 = send_verb(0x18, 0xB20, 0x00);
        if (boost18 != 0xFFFFFFFF && (boost18 & 0x7F) > g_mic_boost_cap) {
            send_verb(0x18, 0x370, g_mic_boost_cap); /* SET_AMP_GAIN_MUTE: Input L+R idx 0 */
        }
    }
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
        if (!force_reinit && g_last_plugged != -1) {
            /* Short debounce on hot-plug/unplug for AppleHDA routing to settle */
            usleep(150000);
            sns21 = send_verb(0x21, 0xF09, 0);
            if (sns21 == 0xFFFFFFFF) return;
            plugged = (sns21 & 0x80000000U) ? 1 : 0;
        }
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

static void poll_timer_cb(CFRunLoopTimerRef timer, void *info) {
    (void)timer;
    (void)info;
    sync_jack_state(false);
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
        case kIOMessageSystemHasPoweredOn:
            g_sleeping = false;
            log_msg("alc298plugfix: wake detected, re-syncing codec after delay");
            usleep(1500000);
            sync_jack_state(true);
            break;
        default:
            break;
    }
}

static void handle_signal(int sig) {
    (void)sig;
    if (g_runloop) CFRunLoopStop(g_runloop);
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

    signal(SIGTERM, handle_signal);
    signal(SIGINT, handle_signal);

    /* Wait up to 30s at boot for AppleALC / SimpleHDA to publish ALCUserClientProvider */
    for (int attempt = 0; attempt < 30 && !ensure_alc_connected(); attempt++) {
        sleep(1);
    }

    sync_jack_state(true);

    g_runloop = CFRunLoopGetCurrent();

    /* Register for system sleep/wake notifications */
    g_root_port = IORegisterForSystemPower(NULL, &g_pwr_notify_port, power_cb, &g_pwr_notifier);
    if (g_root_port && g_pwr_notify_port) {
        CFRunLoopAddSource(g_runloop, IONotificationPortGetRunLoopSource(g_pwr_notify_port), kCFRunLoopCommonModes);
    }

    CFRunLoopTimerRef timer = CFRunLoopTimerCreate(
        kCFAllocatorDefault,
        CFAbsoluteTimeGetCurrent() + POLL_INTERVAL_SEC,
        POLL_INTERVAL_SEC,
        0, 0,
        poll_timer_cb,
        NULL
    );
    CFRunLoopAddTimer(g_runloop, timer, kCFRunLoopCommonModes);

    CFRunLoopRun();

    CFRunLoopTimerInvalidate(timer);
    CFRelease(timer);
    if (g_pwr_notifier) IODeregisterForSystemPower(&g_pwr_notifier);
    if (g_pwr_notify_port) IONotificationPortDestroy(g_pwr_notify_port);
    if (g_root_port) IOServiceClose(g_root_port);
    close_alc();
    return 0;
}
