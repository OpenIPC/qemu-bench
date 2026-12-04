/*
 * Maxim DS18B20 1-Wire thermometer on a GPIO line, as XmDs18b20.ko reads
 * it (OpenIPC/opennovatek drivers/na51103/docs/board-peripherals.md,
 * "DS18B20 temperature sensor"): one sensor, Skip ROM addressing.
 *
 * GPIO input "dq" is what the SoC drives onto the line (low, or released:
 * high through the board's pull-up); output "dq-drive" is the sensor's
 * part, low while it pulls the line down.  The sensor times the master's
 * low pulses on QEMU's virtual clock:
 *
 *   - low for 480 us or more, then released: a reset; the sensor answers
 *     with a presence pulse (low for up to 400 us);
 *   - a shorter low pulse is a time slot.  In a write slot a low under
 *     45 us is a 1, longer a 0: halfway between the 6 us and 60 us a
 *     bit-banging master means, as the time its code takes around each
 *     edge (some 10 us under TCG, more on a busy host) adds to both.  In
 *     a read slot the sensor sends a 0 by holding the line low from the
 *     falling edge until max(24 us, 3 x the master's pulse) after the
 *     master lets go -- the master samples a fixed time after that, and a
 *     guest slowed by its host is slow at both.
 *
 * A pulse the sensor holds ends early at the master's next falling edge,
 * so a long hold never spills into the next slot.  With "sample-hold" (the
 * board wires input "sample" to the GPIO controller's read strobe of the
 * line's bank) a presence pulse or a read 0 lasts until the master samples
 * the line instead -- its first read of the pin after letting go -- however
 * long it takes to get there: a vCPU the host has descheduled, or a slow
 * one, still finds it.
 *
 * Host scheduling ("sched", auto: on unless -icount or qtest).  Without
 * -icount the virtual clock is the host's, and a master bit-banging with
 * udelay() is timed by it: a vCPU thread the host takes off its CPU in the
 * middle of a slot comes back to find its pulse stretched (a write 1 read
 * as a 0, or as a reset) or its sample point long past (a read 0 already
 * released).  So the sensor also watches the thread that moves the line:
 *
 *   - a low pulse is measured less the time the thread waited for a host
 *     CPU meanwhile (its run-queue wait, /proc's schedstat run_delay): a
 *     master that sleeps through a reset still makes a reset, one that was
 *     descheduled does not;
 *   - a write pulse that had such a wait and is still short may be a 0
 *     whose udelay() was cut short by the jump of the clock: the high time
 *     after it decides, at the next falling edge (a 1's recovery is the
 *     long part of its slot, a 0's the short one).
 *
 * The master's other stalls -- waiting for the BQL, say -- are not seen
 * as such: a write pulse stretched past 45 us reads as a 0.  A slot
 * stretched past 480 us in the middle of a transaction is left open (with
 * sample-hold) until the master shows what it was: while the sensor
 * replies, a sample within 30 us of letting go is a read slot's, a later
 * one a reset's presence check (the presence pulse starts then, before the
 * read); otherwise any sample is a presence check; and a next slot within
 * 300 us is a write slot's (its recovery giving the bit).  Out of the idle
 * state it is a reset at once.  What is left (a write 1 stretched past
 * 45 us) the scratchpad's CRC catches, and the driver reads again.
 *
 * "sched-file" reads "<cpu ns> <wait ns>" from a file instead (tests);
 * "trace" logs each pulse, decision and release.  Commands: Read ROM
 * (0x33), Skip ROM (0xCC), Match ROM (0x55, any code), Convert T (0x44,
 * done at once: reads as 1), Read Scratchpad (0xBE), Write Scratchpad
 * (0x4E, TH TL config), Read Power Supply (0xB4: external).  The
 * scratchpad holds +85 degC until the first conversion, then
 * "millicelsius" (default 25000) at the configured resolution, with its
 * CRC-8 (x^8 + x^5 + x^4 + 1).
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qapi/error.h"
#include "exec/icount.h"
#include "hw/irq.h"
#include "hw/qdev-properties.h"
#include "hw/qdev-properties-system.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/qtest.h"

#define TYPE_DS18B20 "ds18b20"
OBJECT_DECLARE_SIMPLE_TYPE(Ds18b20State, DS18B20)

#define OW_RESET_NS         (480 * 1000)
#define OW_WRITE0_NS        (45 * 1000)
#define OW_CUT_NS           (25 * 1000)     /* a 1, even after a stall */
#define OW_PDH_NS           (30 * 1000)     /* a reset's sample comes later */
#define OW_RESET_GAP_NS     (300 * 1000)    /* a reset's high lasts longer */
#define OW_PRESENCE_NS      (400 * 1000)
#define OW_READ0_NS         (24 * 1000)
#define OW_STALL_NS         (15 * 1000)     /* a run-queue wait that counts */
#define OW_RECOVERY_NS      (30 * 1000)     /* a write 1's high is longer */

/* Where the line's master thread is, in time: see "Host scheduling" */
typedef struct OwTime {
    int64_t v;                  /* the virtual clock */
    int64_t wait;               /* its run-queue wait so far */
    int tid;                    /* the thread (0: not measured) */
} OwTime;

enum {
    OW_IDLE,            /* waiting for a reset */
    OW_ROM_CMD,         /* receiving the ROM command */
    OW_MATCH,           /* receiving the 8 bytes of a Match ROM */
    OW_FUNC_CMD,        /* receiving the function command */
    OW_WRITE_SCRATCH,   /* receiving TH, TL, config */
    OW_SEND,            /* sending tx[] */
    OW_BUSY,            /* read slots after Convert T: done, 1s */
};

struct Ds18b20State {
    SysBusDevice parent_obj;
    qemu_irq out;
    QEMUTimer *release;

    int32_t millicelsius;
    uint64_t rom;
    OnOffAuto sched;
    char *sched_file;
    bool trace;                 /* log every edge */
    bool host_sched;            /* watch the master's thread */
    int sched_fd, sched_tid;    /* its schedstat, for that thread */

    bool sample_hold;           /* holds end at the master's sample */
    OwTime fell, rose;          /* the master's last edges */
    bool pend_write;            /* a write bit, decided at the next fall */
    int64_t pend_low;           /* its low, less the waits */
    bool until_sample;          /* the hold ends at the next sample */
    bool pend_reset;            /* a long low: a reset, or a stalled slot */

    uint8_t scratch[9];
    bool master_low;
    bool pulling;
    bool read0;                 /* holding a read slot's 0 */
    uint8_t state;
    uint8_t byte, nbits, nbytes;
    uint8_t tx[9];
    uint8_t tx_len, tx_pos;
};

static uint8_t ds18b20_crc8(const uint8_t *p, int n)
{
    uint8_t crc = 0;
    int i, b;

    for (i = 0; i < n; i++) {
        crc ^= p[i];
        for (b = 0; b < 8; b++) {
            crc = crc & 1 ? (crc >> 1) ^ 0x8C : crc >> 1;
        }
    }
    return crc;
}

/* "<cpu ns> <wait ns> ..." from fd: the schedstat layout */
static bool ds18b20_sched_read(int fd, int64_t *cpu, int64_t *wait)
{
    char buf[96];
    ssize_t n = pread(fd, buf, sizeof(buf) - 1, 0);
    long long c, w;

    if (n <= 0) {
        return false;
    }
    buf[n] = 0;
    if (sscanf(buf, "%lld %lld", &c, &w) != 2) {
        return false;
    }
    *cpu = c;
    *wait = w;
    return true;
}

/* Now, and where the calling thread (the master's) is in its waits */
static void ds18b20_now(Ds18b20State *s, OwTime *t)
{
    int64_t cpu;
    int tid;

    t->v = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    t->tid = 0;
    t->wait = 0;
    if (!s->host_sched) {
        return;
    }
    tid = s->sched_file ? 1 : qemu_get_thread_id();
    if (tid != s->sched_tid) {
        g_autofree char *path = s->sched_file ? g_strdup(s->sched_file) :
            g_strdup_printf("/proc/self/task/%d/schedstat", tid);

        if (s->sched_fd >= 0) {
            close(s->sched_fd);
        }
        s->sched_fd = open(path, O_RDONLY | O_CLOEXEC);
        s->sched_tid = tid;
    }
    if (s->sched_fd >= 0 && ds18b20_sched_read(s->sched_fd, &cpu, &t->wait)) {
        t->tid = tid;
    }
}

/* How long the master waited for a CPU from a to b; -1: not known */
static int64_t ds18b20_waited(const OwTime *a, const OwTime *b)
{
    if (!a->tid || a->tid != b->tid) {
        return -1;
    }
    return MAX(b->wait - a->wait, 0);
}

static void ds18b20_pull(Ds18b20State *s, bool low, int64_t ns)
{
    s->pulling = low;
    s->until_sample = false;
    qemu_set_irq(s->out, !low);
    if (low) {
        timer_mod(s->release, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    } else {
        timer_del(s->release);
    }
}

/* A presence pulse or a read 0 after the master let go: until it samples */
static void ds18b20_hold(Ds18b20State *s, int64_t ns)
{
    if (s->sample_hold) {
        timer_del(s->release);
        s->until_sample = true;
    } else {
        timer_mod(s->release, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    }
}

static void ds18b20_release(void *opaque)
{
    Ds18b20State *s = opaque;

    if (s->trace) {
        qemu_log("ds18b20: released at %" PRId64 " ns\n",
                 qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    ds18b20_pull(s, false, 0);
}

static void ds18b20_scratch_crc(Ds18b20State *s)
{
    s->scratch[8] = ds18b20_crc8(s->scratch, 8);
}

static void ds18b20_convert(Ds18b20State *s)
{
    int bits = 9 + ((s->scratch[4] >> 5) & 3);
    int16_t raw = (int16_t)((int64_t)s->millicelsius * 16 / 1000);

    raw &= ~((1 << (12 - bits)) - 1);       /* undefined low bits: 0 */
    s->scratch[0] = raw & 0xFF;
    s->scratch[1] = (raw >> 8) & 0xFF;
    ds18b20_scratch_crc(s);
}

static void ds18b20_send(Ds18b20State *s, const uint8_t *p, int n)
{
    memcpy(s->tx, p, n);
    s->tx_len = n;
    s->tx_pos = 0;
    s->nbits = 0;
    s->state = OW_SEND;
}

/* a whole byte from the master */
static void ds18b20_byte(Ds18b20State *s, uint8_t b)
{
    uint8_t rom[8];
    int i;

    switch (s->state) {
    case OW_ROM_CMD:
        switch (b) {
        case 0xCC:
            s->state = OW_FUNC_CMD;
            break;
        case 0x55:
            s->state = OW_MATCH;
            s->nbytes = 0;
            break;
        case 0x33:
            for (i = 0; i < 8; i++) {
                rom[i] = s->rom >> (8 * i);
            }
            ds18b20_send(s, rom, 8);
            break;
        default:
            s->state = OW_IDLE;
            break;
        }
        break;
    case OW_MATCH:
        if (++s->nbytes == 8) {
            s->state = OW_FUNC_CMD;
        }
        break;
    case OW_FUNC_CMD:
        switch (b) {
        case 0x44:
            ds18b20_convert(s);
            s->state = OW_BUSY;
            break;
        case 0xBE:
            ds18b20_send(s, s->scratch, 9);
            break;
        case 0x4E:
            s->state = OW_WRITE_SCRATCH;
            s->nbytes = 0;
            break;
        case 0xB4:
            s->state = OW_BUSY;         /* external power: reads 1 */
            break;
        default:
            s->state = OW_IDLE;
            break;
        }
        break;
    case OW_WRITE_SCRATCH:
        s->scratch[2 + s->nbytes] = s->nbytes == 2 ? (b & 0x60) | 0x1F : b;
        if (++s->nbytes == 3) {
            ds18b20_scratch_crc(s);
            s->state = OW_IDLE;
        }
        break;
    }
}

static bool ds18b20_receiving(Ds18b20State *s)
{
    return s->state == OW_ROM_CMD || s->state == OW_MATCH ||
           s->state == OW_FUNC_CMD || s->state == OW_WRITE_SCRATCH;
}

static void ds18b20_fall(Ds18b20State *s)
{
    if (s->pulling) {
        ds18b20_pull(s, false, 0);      /* the master takes over the line */
    }
    if (s->state == OW_SEND) {
        int bit = (s->tx[s->tx_pos] >> s->nbits) & 1;

        if (!bit) {
            /* held until the master lets go, then see ds18b20_rise() */
            ds18b20_pull(s, true, OW_RESET_NS);
            if (s->sample_hold) {
                timer_del(s->release);  /* until the master samples */
            }
            s->read0 = true;
        }
        if (++s->nbits == 8) {
            s->nbits = 0;
            if (++s->tx_pos == s->tx_len) {
                s->state = OW_IDLE;
            }
        }
    }
}

static void ds18b20_bit_in(Ds18b20State *s, bool bit)
{
    s->byte |= bit << s->nbits;
    if (++s->nbits == 8) {
        uint8_t b = s->byte;

        s->byte = 0;
        s->nbits = 0;
        ds18b20_byte(s, b);
    }
}

/*
 * A write bit a stall left open at the rise, at the next falling edge: a
 * 1's recovery is the long part of its slot, a 0's the short one.
 */
static void ds18b20_decide(Ds18b20State *s)
{
    int64_t waited = ds18b20_waited(&s->rose, &s->fell);
    int64_t high = s->fell.v - s->rose.v - MAX(waited, 0);
    bool bit = high >= OW_RECOVERY_NS;

    if (s->trace) {
        qemu_log("ds18b20: write bit %d (low %" PRId64 " ns stalled, high %"
                 PRId64 " ns)\n", bit, s->pend_low, high);
    }
    s->pend_write = false;
    ds18b20_bit_in(s, bit);
}

/* A reset: the ROM command next, and the presence pulse when asked */
static void ds18b20_do_reset(Ds18b20State *s, bool presence)
{
    s->pend_write = false;
    s->pend_reset = false;
    s->state = OW_ROM_CMD;
    s->byte = 0;
    s->nbits = 0;
    if (presence) {
        ds18b20_pull(s, true, OW_PRESENCE_NS);
        ds18b20_hold(s, OW_PRESENCE_NS);
    }
}

static void ds18b20_rise(Ds18b20State *s, int64_t low_ns, int64_t waited)
{
    /* the pulse as the master meant it: less its waits for a host CPU */
    int64_t meant = low_ns - MAX(waited, 0);
    /*
     * A low that long out of the idle state is a reset; in the middle of
     * a transaction it may also be a slot the master was stalled in (for
     * QEMU's lock, say), which a master sampling the line tells: soon
     * after letting go in a read slot, after its presence wait (60 us and
     * more) after a reset.  So with sample-hold the sensor waits for that
     * sample to decide (ds18b20_sample()), or for the next slot.
     */
    bool unsure = meant >= OW_RESET_NS && s->sample_hold &&
                  s->state != OW_IDLE;

    if (s->read0) {
        /*
         * A read slot's 0: the master samples a fixed time after letting
         * go, as long again as its pulse took at least (a slow guest is
         * slow at both), so hold the line max(24 us, 3 x its pulse) more
         * (or until it samples, see ds18b20_hold()).  Low is what a
         * reset's presence pulse wants too.
         */
        s->read0 = false;
        s->pend_reset = unsure;
        if (s->pulling) {
            ds18b20_hold(s, MAX(OW_READ0_NS, 3 * meant));
        }
        if (!unsure && meant >= OW_RESET_NS) {
            ds18b20_do_reset(s, true);
        }
        return;
    }
    if (unsure) {
        s->pend_reset = true;
        return;
    }
    if (meant >= OW_RESET_NS) {
        ds18b20_do_reset(s, true);
        return;
    }
    if (ds18b20_receiving(s)) {
        if (waited > OW_STALL_NS && meant < OW_CUT_NS) {
            s->pend_write = true;       /* see ds18b20_decide() */
            s->pend_low = meant;
        } else {
            ds18b20_bit_in(s, meant < OW_WRITE0_NS);
        }
    }
}

/*
 * The master reads the line's GPIO bank: level 1 just before the read (the
 * line can still change), 0 after it.  An open long low is decided here;
 * a hold that waited for the sample ends after it.
 */
static void ds18b20_sample(void *opaque, int n, int level)
{
    Ds18b20State *s = opaque;
    OwTime now;

    if (s->master_low) {
        return;
    }
    if (level && s->pend_reset) {
        int64_t waited;

        ds18b20_now(s, &now);
        waited = ds18b20_waited(&s->rose, &now);
        s->pend_reset = false;
        /* only a read slot samples early, and only in a reply */
        if ((s->state != OW_SEND && s->state != OW_BUSY) ||
            now.v - s->rose.v - MAX(waited, 0) >= OW_PDH_NS) {
            if (s->trace) {
                qemu_log("ds18b20: a reset, its presence sampled\n");
            }
            if (s->pulling) {
                ds18b20_do_reset(s, false);     /* already low */
                ds18b20_hold(s, OW_PRESENCE_NS);
            } else {
                ds18b20_do_reset(s, true);
            }
        }
        return;
    }
    if (!level && s->until_sample) {
        if (s->trace) {
            qemu_log("ds18b20: sampled at %" PRId64 " ns\n",
                     qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
        }
        ds18b20_pull(s, false, 0);
    }
}

/* An open long low, at the next slot: a reset only if a long gap followed */
static void ds18b20_unsure_fall(Ds18b20State *s)
{
    int64_t waited = ds18b20_waited(&s->rose, &s->fell);
    int64_t high = s->fell.v - s->rose.v - MAX(waited, 0);

    s->pend_reset = false;
    if (high >= OW_RESET_GAP_NS) {
        ds18b20_do_reset(s, false);
    } else if (ds18b20_receiving(s)) {
        ds18b20_bit_in(s, high >= OW_RECOVERY_NS);  /* a stalled write */
    }
}

static void ds18b20_dq(void *opaque, int n, int level)
{
    Ds18b20State *s = opaque;

    if (!level == s->master_low) {
        return;
    }
    s->master_low = !level;
    if (s->master_low) {
        ds18b20_now(s, &s->fell);
        if (s->pend_write) {
            ds18b20_decide(s);
        }
        if (s->pend_reset) {
            ds18b20_unsure_fall(s);
        }
        ds18b20_fall(s);
    } else {
        ds18b20_now(s, &s->rose);
        if (s->trace) {
            qemu_log("ds18b20: low %" PRId64 " ns, waited %" PRId64
                     " ns, state %u bit %u of %u\n", s->rose.v - s->fell.v,
                     ds18b20_waited(&s->fell, &s->rose), s->state, s->nbits,
                     s->tx_pos);
        }
        ds18b20_rise(s, s->rose.v - s->fell.v,
                     ds18b20_waited(&s->fell, &s->rose));
    }
}

static void ds18b20_reset(DeviceState *dev)
{
    Ds18b20State *s = DS18B20(dev);

    s->scratch[0] = 0x50;               /* +85 degC */
    s->scratch[1] = 0x05;
    s->scratch[2] = 0x4B;               /* TH, TL */
    s->scratch[3] = 0x46;
    s->scratch[4] = 0x7F;               /* 12 bits */
    s->scratch[5] = 0xFF;
    s->scratch[6] = 0x0C;
    s->scratch[7] = 0x10;
    ds18b20_scratch_crc(s);
    s->state = OW_IDLE;
    s->master_low = false;
    s->read0 = false;
    s->pend_write = false;
    s->until_sample = false;
    s->pend_reset = false;
    s->byte = s->nbits = 0;
    memset(&s->fell, 0, sizeof(s->fell));
    memset(&s->rose, 0, sizeof(s->rose));
    ds18b20_pull(s, false, 0);
}

static void ds18b20_realize(DeviceState *dev, Error **errp)
{
    Ds18b20State *s = DS18B20(dev);
    uint8_t rom[8];
    int i;

    /* family 0x28, the serial number, its CRC */
    s->rom = (s->rom & 0x00FFFFFFFFFFFF00ULL) | 0x28;
    for (i = 0; i < 7; i++) {
        rom[i] = s->rom >> (8 * i);
    }
    s->rom |= (uint64_t)ds18b20_crc8(rom, 7) << 56;

    /* the virtual clock is the host's: watch the master's thread */
    s->host_sched = s->sched == ON_OFF_AUTO_ON ||
                    (s->sched == ON_OFF_AUTO_AUTO && !qtest_enabled() &&
                     !icount_enabled());
#ifndef CONFIG_LINUX
    if (s->host_sched && !s->sched_file) {
        if (s->sched == ON_OFF_AUTO_ON) {
            error_setg(errp, "ds18b20: sched=on needs Linux's schedstat");
            return;
        }
        s->host_sched = false;
    }
#endif
}

static void ds18b20_unrealize(DeviceState *dev)
{
    Ds18b20State *s = DS18B20(dev);

    if (s->sched_fd >= 0) {
        close(s->sched_fd);
        s->sched_fd = -1;
    }
}

static void ds18b20_init(Object *obj)
{
    Ds18b20State *s = DS18B20(obj);

    qdev_init_gpio_in_named(DEVICE(obj), ds18b20_dq, "dq", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->out, "dq-drive", 1);
    qdev_init_gpio_in_named(DEVICE(obj), ds18b20_sample, "sample", 1);
    s->release = timer_new_ns(QEMU_CLOCK_VIRTUAL, ds18b20_release, s);
    s->sched_fd = -1;
}

static const Property ds18b20_properties[] = {
    DEFINE_PROP_INT32("millicelsius", Ds18b20State, millicelsius, 25000),
    DEFINE_PROP_UINT64("rom", Ds18b20State, rom, 0x0000000004B1C200ULL),
    DEFINE_PROP_ON_OFF_AUTO("sched", Ds18b20State, sched, ON_OFF_AUTO_AUTO),
    DEFINE_PROP_STRING("sched-file", Ds18b20State, sched_file),
    DEFINE_PROP_BOOL("trace", Ds18b20State, trace, false),
    DEFINE_PROP_BOOL("sample-hold", Ds18b20State, sample_hold, false),
};

static const VMStateDescription ds18b20_vmstate = {
    .name = TYPE_DS18B20,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(release, Ds18b20State),
        VMSTATE_UINT8_ARRAY(scratch, Ds18b20State, 9),
        VMSTATE_BOOL(master_low, Ds18b20State),
        VMSTATE_BOOL(pulling, Ds18b20State),
        VMSTATE_BOOL(read0, Ds18b20State),
        VMSTATE_INT64(fell.v, Ds18b20State),
        VMSTATE_INT64(rose.v, Ds18b20State),
        VMSTATE_BOOL(pend_write, Ds18b20State),
        VMSTATE_INT64(pend_low, Ds18b20State),
        VMSTATE_BOOL(until_sample, Ds18b20State),
        VMSTATE_BOOL(pend_reset, Ds18b20State),
        VMSTATE_UINT8(state, Ds18b20State),
        VMSTATE_UINT8(byte, Ds18b20State),
        VMSTATE_UINT8(nbits, Ds18b20State),
        VMSTATE_UINT8(nbytes, Ds18b20State),
        VMSTATE_UINT8_ARRAY(tx, Ds18b20State, 9),
        VMSTATE_UINT8(tx_len, Ds18b20State),
        VMSTATE_UINT8(tx_pos, Ds18b20State),
        VMSTATE_END_OF_LIST()
    }
};

static void ds18b20_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = ds18b20_realize;
    dc->unrealize = ds18b20_unrealize;
    dc->desc = "Maxim DS18B20 1-Wire thermometer";
    dc->vmsd = &ds18b20_vmstate;
    device_class_set_legacy_reset(dc, ds18b20_reset);
    device_class_set_props(dc, ds18b20_properties);
}

static const TypeInfo ds18b20_info = {
    .name = TYPE_DS18B20,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(Ds18b20State),
    .instance_init = ds18b20_init,
    .class_init = ds18b20_class_init,
};

static void ds18b20_register_types(void)
{
    type_register_static(&ds18b20_info);
}

type_init(ds18b20_register_types)
