/*
 * SigmaStar infinity6e and Mercury6 IPU: the mailbox ("CCIF") between the
 * CPU and the RISC-V core that runs the neural network unit, and what that
 * core's firmware does with the requests.
 *
 * Read from a stock camera's mi_ipu.ko and mhal.ko (MHAL_IPU_Init,
 * hal_ccif_*), offsets from 0x18000000:
 *
 *   0x410000  bit n written: doorbell n to the RISC-V
 *   0x410008  bit 0 while the RISC-V has not taken the last request.  The
 *             driver sends for one channel while another waits, and gives
 *             up after 10000 reads of a 1
 *   0x410010  bit n written: clears doorbell n to the CPU
 *   0x410014  doorbells to the CPU, the interrupt (INT 85)
 *   0x410018  request, ten words: [0] channel, bits 15:8 not 0;
 *             [1] command, bits 31:16 the bytes of data; [2-9] data
 *   0x410040  reply, the same; data word 0 is its status, 0 for success
 *   0x42004C  1 written: the RISC-V starts, and rings doorbell 0 with an
 *             all-zero packet once its firmware is up
 *   0x621020, 0x621120  shutdown: 2 written, bit 0 read back when done;
 *             Mercury6 has them at 0x611020, 0x611120
 *
 *   0x624114, 0x624118, 0x62411C
 *             the firmware's data as the RISC-V sees it, first and last byte,
 *             and what to add for its address in DRAM; Mercury6 has them at
 *             0x614114 on
 *
 * The firmware, a TensorFlow Lite interpreter, is not run.  Its requests, from
 * the library and the live requests of a stock SSC30KQ camera (addresses are
 * the bus's: the CPU's less 0x20000000):
 *
 *   7  before the others, use not known
 *   6  version: [0] a buffer, [1] its size.  Gets the 32 digits by which the
 *      library knows a firmware of its own interface, "-" and the firmware's
 *      version, whose major number later libraries compare.  Both are taken
 *      from the firmware's data; without them every request is refused
 *   4  the firmware's place in DRAM and a log buffer
 *   0  a channel for a network: [1] the file, [2] where to describe its
 *      tensors (see ipu_describe()), [3] and [4] memory to work in
 *   1  the channel's end
 *   2  run it: [0] a block with the addresses of inputs and outputs
 *
 * Requests are taken at once and answered in turn, each reply once the CPU has
 * cleared the doorbell of the one before.  sstar-sim-net.c runs the network on
 * a thread of its own, and the reply waits for it; it ends when the machine
 * stops, too, while its outputs can still go into the RAM that is saved.  A network it cannot run is refused, as is every request when no
 * firmware was found: the driver would wait 20 s for a reply, and an
 * application that loads a detection network before it starts its streams
 * would never get to them.  Networks are not migrated.
 *
 * Ifliegen has no such core: the CPU drives the unit itself (its mi_ipu,
 * ipu_v2).  sstar-ifl-ipu is that register space, storage but for the two
 * core control blocks, at 0x1000000 and 0x1800000:
 *
 *   0x24  bit 0 written: a job starts, reads 0
 *   0x68  the decoder's state, 1 idle
 *   0x6C  interrupts: bit 0 a job is done, bit 6 a task was ended
 *   0x70  their masks, 0x74 clears them
 *   0xD0  bit 0 written: end the task, reads 0 once it has
 *
 * A job is reported done with nothing computed, so its outputs are what the
 * driver left in the buffer and a detector sees nothing.
 *
 * Copyright (c) 2026 OpenIPC.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/irq.h"
#include "hw/misc/sstar-riu.h"
#include "hw/misc/sstar-sim-net.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "migration/vmstate.h"
#include "qom/object.h"
#include "system/runstate.h"

#define TYPE_SSTAR_I6E_IPU "sstar-i6e-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarI6eIpuState, SSTAR_I6E_IPU)

#define IPU_SIZE        0x800000
#define PKT_WORDS       10

#define R_TO_RISCV      0x410000
#define R_BUSY          0x410008
#define R_CPU_CLEAR     0x410010
#define R_CPU_STATUS    0x410014
#define R_REQUEST       0x410018
#define R_REPLY         0x410040
#define R_RUN           0x42004C
#define R_STOP0         0x621020
#define R_STOP1         0x621120
#define R_M6_STOP0      0x611020
#define R_M6_STOP1      0x611120

#define R_FW_FIRST      0x624114
#define R_FW_LAST       0x624118
#define R_FW_OFFSET     0x62411C
#define R_M6_FW_FIRST   0x614114
#define R_M6_FW_LAST    0x614118
#define R_M6_FW_OFFSET  0x61411C

#define IPU_BOOT_NS     SCALE_MS
#define IPU_REPLY_NS    (50 * SCALE_US)
#define IPU_REFUSED     1       /* [assumed: any status but 0 and 0x400] */
/* at this age of a job the machine waits for the network */
#define IPU_DEADLINE_NS (1000 * SCALE_MS)

enum { CMD_CREATE = 0, CMD_DESTROY = 1, CMD_INVOKE = 2, CMD_PARAMETERS = 4,
       CMD_VERSION = 6, CMD_FIRST = 7 };

#define RISCV_ADDR      0x1FFFFFFF      /* an address without its segment */
#define FILE_MAX        (32 * MiB)
#define FILE_STEP       (4 * KiB)
#define CHANNELS        48              /* MI_IPU_MAX_CHN_NUM */
#define QUEUE           CHANNELS        /* a channel waits for its reply */
#define HASH_DIGITS     32
#define HASH_LOOK       0x1000          /* how far into the firmware's data */

/* The tensors' description, and the block of a run */
#define DESC_TENSOR     320
#define DESC_TENSOR_OLD 328
#define DESC_SIDE       61              /* inputs, then as many outputs */
#define DESC_NAME       256
#define DESC_INT16      2
/* the interface whose library steps by DESC_TENSOR_OLD, a stock SSC359G's */
#define OLD_INTERFACE   "579e2d5fa321b41c4f00ea5d76ec9fc8-"
#define DESC_ALIGN      8               /* elements of an output's row */
#define RUN_BYTES       1984
#define RUN_OUTPUTS     992

typedef struct IpuChannel {
    SstarSimNet *net;
    uint8_t *in;                /* the last picture, */
    uint8_t *next;              /* the one to run */
    bool ran;                   /* the outputs are those of @in */
} IpuChannel;

struct SstarI6eIpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t request[PKT_WORDS];        /* the mailbox */
    uint32_t queue[QUEUE][PKT_WORDS];   /* taken, the first in progress */
    uint32_t queued;
    uint32_t reply[PKT_WORDS];
    uint32_t firmware[3];       /* R_FW_FIRST on */
    uint32_t status;
    bool running;
    bool booting;
    bool known;                 /* the firmware's digits were found */
    bool m6;                    /* named through Mercury6's registers */
    unsigned desc_tensor;       /* a tensor's entry, 0 if not known */

    IpuChannel channel[CHANNELS];
    /* the run of the request, on a thread until it is joined */
    IpuChannel *job;
    hwaddr out[DESC_SIDE];
    QemuThread thread;
    bool threaded;
    bool cancel;                /* atomic */
    bool finished;              /* atomic */
    bool ended;                 /* its guest time is over, the thread is not */
    QEMUBH *bh;
    uint32_t job_us;
    bool trace;
};

/* The buffers are behind the MIU's MMU */
static bool ipu_dma(uint32_t miu, void *buf, size_t len, bool write)
{
    if (sstar_miu_rw(miu, buf, len, write) != MEMTX_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-ipu: no memory at 0x%08x\n",
                      miu);
        return false;
    }
    return true;
}

/*
 * "digits-version", as the firmware prints it, or NULL.  The two are strings
 * near the start of its data, the version in front.
 */
static char *ipu_firmware_version(SstarI6eIpuState *s)
{
    uint32_t first = s->firmware[0], last = s->firmware[1];
    g_autofree char *buf = NULL;
    size_t n, i, from, run = 0;

    if (!first || last <= first) {
        return NULL;
    }
    n = MIN((size_t)last - first + 1, HASH_LOOK);
    buf = g_malloc(n);
    if (!ipu_dma((first & RISCV_ADDR) + s->firmware[2], buf, n, false)) {
        return NULL;
    }
    for (i = 0; i < n; i++) {
        if (g_ascii_isxdigit(buf[i])) {
            run++;
        } else if (run == HASH_DIGITS && !buf[i] && i > run &&
                   !buf[i - run - 1]) {
            from = i - run - 1;
            /* the digits are aligned to a word: up to three more zeros */
            while (from && !buf[from - 1] && i - run - from < 4) {
                from--;
            }
            while (from && g_ascii_isprint(buf[from - 1])) {
                from--;
            }
            return g_strdup_printf("%s-%s", buf + i - run, buf + from);
        } else {
            run = 0;
        }
    }
    return NULL;
}

static void ipu_channel_free(IpuChannel *c)
{
    sstar_sim_net_free(c->net);
    g_free(c->in);
    g_free(c->next);
    memset(c, 0, sizeof(*c));
}

/* Ends the thread; its outputs are whole unless it was cancelled */
static void ipu_join(SstarI6eIpuState *s)
{
    if (s->threaded) {
        qemu_thread_join(&s->thread);
        s->threaded = false;
    }
}

static void ipu_stop(SstarI6eIpuState *s)
{
    int i;

    timer_del(&s->timer);
    qatomic_set(&s->cancel, true);
    ipu_join(s);
    s->job = NULL;
    s->queued = 0;
    s->running = s->booting = s->ended = s->known = false;
    for (i = 0; i < CHANNELS; i++) {
        ipu_channel_free(&s->channel[i]);
    }
}

static size_t ipu_row(const SstarSimTensor *t)
{
    return t->dim[t->nd - 1];
}

/*
 * 320 bytes a tensor: +0 the rank, +4 the bytes from one row to the next, +8
 * the buffer's, +12 the type, +16 whether the library gives the application
 * floats, +20 the scale, +24 the zero point, +32 the shape, +64 the name.
 * An older interface has 328, the same and eight more at the end, use not
 * known.  Mercury6 is known with that one only, and a wrong length makes its
 * driver stop the kernel, so any other there has its networks refused.
 *
 * For floats a buffer has twice the size, and the elements go into its upper
 * half, whose address is the one in a run's block; the library converts them
 * from there.  The two applications seen decode only floats.  Where the file
 * says so is not known: every output is described so.
 */
static void ipu_describe_tensor(uint8_t *d, const SstarSimTensor *t, bool out)
{
    size_t row = out ? QEMU_ALIGN_UP(ipu_row(t), DESC_ALIGN) : ipu_row(t);
    size_t bytes = t->count / ipu_row(t) * row * t->bytes;
    union { float f; uint32_t u; } scale = { .f = t->scale };
    int i;

    stl_le_p(d, t->nd);
    stl_le_p(d + 4, row * t->bytes);
    stl_le_p(d + 8, out ? 2 * bytes : bytes);
    stl_le_p(d + 12, out ? DESC_INT16 : 0);
    stl_le_p(d + 16, out);
    stl_le_p(d + 20, scale.u);
    stq_le_p(d + 24, t->zero);
    for (i = 0; i < t->nd; i++) {
        stl_le_p(d + 32 + 4 * i, t->dim[i]);
    }
    pstrcpy((char *)d + 64, DESC_NAME, t->name);
}

static bool ipu_describe(SstarSimNet *net, uint32_t to, unsigned step)
{
    size_t bytes = 8 + 2 * DESC_SIDE * step;
    g_autofree uint8_t *d = g_malloc0(bytes);
    int n = sstar_sim_net_outputs(net), i;

    stl_le_p(d, 1);
    stl_le_p(d + 4, n);
    ipu_describe_tensor(d + 8, sstar_sim_net_input(net), false);
    for (i = 0; i < n; i++) {
        ipu_describe_tensor(d + 8 + (DESC_SIDE + i) * step,
                            sstar_sim_net_output(net, i), true);
    }
    return ipu_dma(to, d, bytes, true);
}

static bool ipu_create(SstarI6eIpuState *s, IpuChannel *c,
                       const uint32_t *arg)
{
    g_autofree uint8_t *file = NULL;
    const char *why = NULL;
    size_t len, step;
    int i;

    ipu_channel_free(c);
    /* the request does not have the file's length: up to the mapping's end */
    file = g_malloc(FILE_MAX);
    for (len = 0; len < FILE_MAX; len += step) {
        /* no step across two pages, of which one may be missing */
        step = MIN(FILE_STEP - (arg[1] + len) % FILE_STEP, FILE_MAX - len);
        if (sstar_miu_missed((uint64_t)arg[1] + len) ||
            !ipu_dma(arg[1] + len, file + len, step, false)) {
            break;
        }
    }
    c->net = sstar_sim_net_new(file, len, SSTAR_SIM_I6E, &why);
    for (i = 0; c->net && i < sstar_sim_net_outputs(c->net); i++) {
        const SstarSimTensor *t = sstar_sim_net_output(c->net, i);

        if (t->bytes != 2 || !t->nd) {
            why = "an output that is not int16";
        }
    }
    if (why) {
        qemu_log_mask(LOG_UNIMP,
                      "sstar-i6e-ipu: this network is not run: %s\n", why);
    }
    if (why || !ipu_describe(c->net, arg[2], s->desc_tensor)) {
        ipu_channel_free(c);
        return false;
    }
    c->in = g_malloc(sstar_sim_net_input_bytes(c->net));
    c->next = g_malloc(sstar_sim_net_input_bytes(c->net));
    return true;
}

static void *ipu_run(void *opaque)
{
    SstarI6eIpuState *s = opaque;

    sstar_sim_net_run(s->job->net, s->job->in, &s->cancel);
    qatomic_store_release(&s->finished, true);
    qemu_bh_schedule(s->bh);
    return NULL;
}

/*
 * The block: +0 the channel, +8 the number of inputs, +16 theirs; +992 the
 * number of outputs, +1000 theirs, 16 bytes each and the address first.
 */
static bool ipu_invoke(SstarI6eIpuState *s, IpuChannel *c, uint32_t block)
{
    uint8_t b[RUN_BYTES];
    size_t len;
    int n, i;

    if (!c->net || !ipu_dma(block, b, sizeof(b), false)) {
        return false;
    }
    n = sstar_sim_net_outputs(c->net);
    len = sstar_sim_net_input_bytes(c->net);
    if (ldl_le_p(b + 8) != 1 || ldl_le_p(b + RUN_OUTPUTS) != n) {
        qemu_log_mask(LOG_GUEST_ERROR, "sstar-i6e-ipu: %u inputs, %u outputs "
                      "for a network of 1 and %d\n", ldl_le_p(b + 8),
                      ldl_le_p(b + RUN_OUTPUTS), n);
        return false;
    }
    if (!ipu_dma(ldl_le_p(b + 16), c->next, len, false)) {
        return false;
    }
    for (i = 0; i < n; i++) {
        s->out[i] = ldl_le_p(b + RUN_OUTPUTS + 8 + 16 * i);
    }
    s->job = c;
    s->ended = false;
    /* the same picture has the same outputs */
    if (!c->ran || memcmp(c->in, c->next, len)) {
        uint8_t *in = c->in;

        c->in = c->next;
        c->next = in;
        c->ran = false;
        s->cancel = s->finished = false;
        s->threaded = true;
        qemu_thread_create(&s->thread, "sstar-ipu", ipu_run, s,
                           QEMU_THREAD_JOINABLE);
    }
    return true;
}

static bool ipu_write_outputs(SstarI6eIpuState *s)
{
    SstarSimNet *net = s->job->net;
    bool ok = true;
    int i;

    for (i = 0; i < sstar_sim_net_outputs(net); i++) {
        const SstarSimTensor *t = sstar_sim_net_output(net, i);
        size_t row = ipu_row(t), step = QEMU_ALIGN_UP(row, DESC_ALIGN);
        size_t bytes = t->count / row * step * 2, k;
        g_autofree uint8_t *buf = g_malloc0(bytes);

        for (k = 0; k < t->count; k++) {
            stw_le_p(buf + 2 * (k / row * step + k % row), t->data[k]);
        }
        ok &= ipu_dma(s->out[i], buf, bytes, true);
    }
    return ok;
}

/* Starts on the first request, unless the CPU has yet to take a reply */
static void ipu_next(SstarI6eIpuState *s)
{
    if (s->queued && !(s->status & 1)) {
        timer_mod(&s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + IPU_REPLY_NS);
    }
}

static void ipu_reply(SstarI6eIpuState *s, bool ok)
{
    const uint32_t *request = s->queue[0];

    if (!ok) {
        qemu_log_mask(LOG_UNIMP, "sstar-i6e-ipu: channel %u command %u "
                      "refused\n", request[0] & 0xFF, request[1] & 0xFF);
    }
    if (s->trace) {
        qemu_log("sstar-i6e-ipu: %" PRId64 " ms channel %u command %u: %s\n",
                 qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL), request[0] & 0xFF,
                 request[1] & 0xFF, ok ? "done" : "refused");
    }
    memset(s->reply, 0, sizeof(s->reply));
    s->reply[0] = request[0];
    s->reply[1] = (request[1] & 0xFFFF) | 4 << 16;
    s->reply[2] = ok ? 0 : IPU_REFUSED;
    s->queued--;
    memmove(s->queue[0], s->queue[1], s->queued * sizeof(s->queue[0]));
    s->status |= 1;
    qemu_set_irq(s->irq, 1);
}

static void ipu_job_end(SstarI6eIpuState *s)
{
    bool ok;

    timer_del(&s->timer);
    /* at the deadline this waits for the network */
    ipu_join(s);
    s->job->ran = true;
    ok = ipu_write_outputs(s);
    s->job = NULL;
    s->ended = false;
    ipu_reply(s, ok);
}

static void ipu_thread_done(void *opaque)
{
    SstarI6eIpuState *s = opaque;

    /* that job may have been stopped, and another begun, since */
    if (s->job && s->ended && qatomic_load_acquire(&s->finished)) {
        ipu_job_end(s);
    }
}

/* Answers the first request, or starts the run that will */
static void ipu_request(SstarI6eIpuState *s)
{
    const uint32_t *arg = s->queue[0] + 2;
    unsigned n = s->queue[0][0] & 0xFF, cmd = s->queue[0][1] & 0xFF;
    IpuChannel *c = n < CHANNELS ? &s->channel[n] : NULL;
    g_autofree char *version = NULL;
    size_t len;

    if (!s->known || cmd == CMD_VERSION) {
        version = ipu_firmware_version(s);
        s->known = version;
        s->desc_tensor = version && g_str_has_prefix(version, OLD_INTERFACE) ?
                         DESC_TENSOR_OLD : s->m6 ? 0 : DESC_TENSOR;
        if (version && !s->desc_tensor) {
            qemu_log_mask(LOG_UNIMP, "sstar-i6e-ipu: interface %s is not "
                          "known, its networks are refused\n", version);
        }
    }
    if (!s->known) {
        ipu_reply(s, false);
        return;
    }
    switch (cmd) {
    case CMD_FIRST:
    case CMD_PARAMETERS:
        ipu_reply(s, true);
        break;
    case CMD_VERSION:
        len = strlen(version) + 1;
        ipu_reply(s, len <= arg[1] && ipu_dma(arg[0], version, len, true));
        break;
    case CMD_CREATE:
        ipu_reply(s, c && s->desc_tensor && ipu_create(s, c, arg));
        break;
    case CMD_DESTROY:
        if (c) {
            ipu_channel_free(c);
        }
        ipu_reply(s, c);
        break;
    case CMD_INVOKE:
        if (c && ipu_invoke(s, c, arg[0])) {
            timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 (int64_t)s->job_us * SCALE_US);
        } else {
            ipu_reply(s, false);
        }
        break;
    default:
        ipu_reply(s, false);
        break;
    }
}

static void ipu_event(void *opaque)
{
    SstarI6eIpuState *s = opaque;

    if (s->booting) {
        s->booting = false;
        s->running = true;
        memset(s->reply, 0, sizeof(s->reply));
        s->status |= 1;
        qemu_set_irq(s->irq, 1);
    } else if (!s->job) {
        if (s->queued) {
            ipu_request(s);
        }
    } else if (s->threaded && !s->ended &&
               !qatomic_load_acquire(&s->finished)) {
        /* the network's thread ends the job, or the deadline does */
        s->ended = true;
        timer_mod(&s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                             IPU_DEADLINE_NS);
    } else {
        ipu_job_end(s);
    }
}

static uint64_t ipu_read(void *opaque, hwaddr off, unsigned size)
{
    SstarI6eIpuState *s = opaque;

    if (off >= R_REQUEST && off < R_REQUEST + 4 * PKT_WORDS) {
        return s->request[(off - R_REQUEST) / 4];
    }
    if (off >= R_REPLY && off < R_REPLY + 4 * PKT_WORDS) {
        return s->reply[(off - R_REPLY) / 4];
    }
    switch (off) {
    case R_BUSY:
        return s->queued == QUEUE;
    case R_CPU_STATUS:
        return s->status;
    case R_STOP0:
    case R_STOP1:
    case R_M6_STOP0:
    case R_M6_STOP1:
        return !s->running;
    }
    return 0;
}

static void ipu_write(void *opaque, hwaddr off, uint64_t val, unsigned size)
{
    SstarI6eIpuState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    bool taken;

    if (off >= R_REQUEST && off < R_REQUEST + 4 * PKT_WORDS) {
        s->request[(off - R_REQUEST) / 4] = val;
        return;
    }
    switch (off) {
    case R_FW_FIRST:
    case R_FW_LAST:
    case R_FW_OFFSET:
        s->firmware[(off - R_FW_FIRST) / 4] = val;
        s->m6 = false;
        break;
    case R_M6_FW_FIRST:
    case R_M6_FW_LAST:
    case R_M6_FW_OFFSET:
        s->firmware[(off - R_M6_FW_FIRST) / 4] = val;
        s->m6 = true;
        break;
    case R_TO_RISCV:
        if ((val & 1) && s->running && s->queued < QUEUE) {
            memcpy(s->queue[s->queued++], s->request, sizeof(s->request));
            if (s->queued == 1) {
                ipu_next(s);
            }
        }
        break;
    case R_CPU_CLEAR:
        taken = s->status & val & 1;
        s->status &= ~val;
        qemu_set_irq(s->irq, !!s->status);
        if (taken) {
            ipu_next(s);
        }
        break;
    case R_RUN:
        if ((val & 1) && !s->running) {
            s->booting = true;
            timer_mod(&s->timer, now + IPU_BOOT_NS);
        }
        break;
    case R_STOP0:
    case R_STOP1:
    case R_M6_STOP0:
    case R_M6_STOP1:
        if (val & 2) {
            ipu_stop(s);
        }
        break;
    }
}

static const MemoryRegionOps ipu_ops = {
    .read = ipu_read,
    .write = ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ipu_reset(DeviceState *dev)
{
    SstarI6eIpuState *s = SSTAR_I6E_IPU(dev);

    ipu_stop(s);
    memset(s->request, 0, sizeof(s->request));
    memset(s->reply, 0, sizeof(s->reply));
    memset(s->firmware, 0, sizeof(s->firmware));
    s->status = 0;
    qemu_set_irq(s->irq, 0);
}

static void ipu_init(Object *obj)
{
    SstarI6eIpuState *s = SSTAR_I6E_IPU(obj);

    memory_region_init_io(&s->iomem, obj, &ipu_ops, s, TYPE_SSTAR_I6E_IPU,
                          IPU_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, ipu_event, s);
}

/*
 * A run is not part of a saved state.  It ends here and not in a pre_save,
 * which comes after RAM and perhaps the interrupt controller were saved.
 */
static void ipu_vm_state(void *opaque, bool running, RunState state)
{
    SstarI6eIpuState *s = opaque;

    if (!running && s->job) {
        ipu_job_end(s);
    }
}

static void ipu_realize(DeviceState *dev, Error **errp)
{
    SstarI6eIpuState *s = SSTAR_I6E_IPU(dev);

    qemu_add_vm_change_state_handler(ipu_vm_state, s);
    s->bh = qemu_bh_new_guarded(ipu_thread_done, s,
                                &dev->mem_reentrancy_guard);
}

static int ipu_post_load(void *opaque, int version_id)
{
    SstarI6eIpuState *s = opaque;

    return s->queued > QUEUE ? -EINVAL : 0;
}

static const Property ipu_props[] = {
    /* a run's time, unless the network takes longer [assumed] */
    DEFINE_PROP_UINT32("job-us", SstarI6eIpuState, job_us, 30000),
    DEFINE_PROP_BOOL("trace", SstarI6eIpuState, trace, false),
};

static const VMStateDescription vmstate_ipu = {
    .name = TYPE_SSTAR_I6E_IPU,
    .version_id = 3,
    .minimum_version_id = 2,
    .post_load = ipu_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, SstarI6eIpuState),
        VMSTATE_UINT32_ARRAY(request, SstarI6eIpuState, PKT_WORDS),
        VMSTATE_UINT32_2DARRAY(queue, SstarI6eIpuState, QUEUE, PKT_WORDS),
        VMSTATE_UINT32(queued, SstarI6eIpuState),
        VMSTATE_UINT32_ARRAY(reply, SstarI6eIpuState, PKT_WORDS),
        VMSTATE_UINT32_ARRAY(firmware, SstarI6eIpuState, 3),
        VMSTATE_UINT32(status, SstarI6eIpuState),
        VMSTATE_BOOL(running, SstarI6eIpuState),
        VMSTATE_BOOL(booting, SstarI6eIpuState),
        VMSTATE_BOOL_V(m6, SstarI6eIpuState, 3),
        VMSTATE_END_OF_LIST()
    }
};

static void ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->desc = "SigmaStar infinity6e/Mercury6 IPU mailbox";
    dc->realize = ipu_realize;
    dc->vmsd = &vmstate_ipu;
    device_class_set_props(dc, ipu_props);
    device_class_set_legacy_reset(dc, ipu_reset);
}

static const TypeInfo ipu_info = {
    .name = TYPE_SSTAR_I6E_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarI6eIpuState),
    .instance_init = ipu_init,
    .class_init = ipu_class_init,
};

#define TYPE_SSTAR_IFL_IPU "sstar-ifl-ipu"
OBJECT_DECLARE_SIMPLE_TYPE(SstarIflIpuState, SSTAR_IFL_IPU)

#define IFL_SIZE        0x1C00000
#define IFL_CORES       2
#define IFL_CORE(n)     (0x1000000 + (n) * 0x800000)
#define IFL_CTRL_STATE  0x4068          /* the other decoder's, from the core */
#define IFL_CCTRL_SIZE  0x1000
#define IFL_TRIGGER     0x24
#define IFL_STATE       0x68
#define IFL_IDLE        1
#define IFL_IRQ_STATUS  0x6C
#define IFL_IRQ_MASK    0x70
#define IFL_IRQ_CLEAR   0x74
#define IFL_JOB_DONE    (1u << 0)
#define IFL_END_DONE    (1u << 6)
#define IFL_END_TASK    0xD0

typedef struct IflIpuCore {
    MemoryRegion iomem;
    qemu_irq irq;
    QEMUTimer timer;
    uint32_t regs[IFL_CCTRL_SIZE / 4];
} IflIpuCore;

struct SstarIflIpuState {
    SysBusDevice parent_obj;

    MemoryRegion space;
    IflIpuCore core[IFL_CORES];
    uint32_t job_us;
};

static void ifl_ipu_update(IflIpuCore *c)
{
    qemu_set_irq(c->irq, !!(c->regs[IFL_IRQ_STATUS / 4] &
                            ~c->regs[IFL_IRQ_MASK / 4]));
}

static void ifl_ipu_done(void *opaque)
{
    IflIpuCore *c = opaque;

    c->regs[IFL_IRQ_STATUS / 4] |= IFL_JOB_DONE;
    ifl_ipu_update(c);
}

static uint64_t ifl_ipu_read(void *opaque, hwaddr off, unsigned size)
{
    IflIpuCore *c = opaque;

    return off == IFL_STATE ? IFL_IDLE : c->regs[off / 4];
}

static void ifl_ipu_write(void *opaque, hwaddr off, uint64_t val,
                          unsigned size)
{
    IflIpuCore *c = opaque;

    switch (off) {
    case IFL_IRQ_STATUS:
        return;
    case IFL_IRQ_CLEAR:
        c->regs[IFL_IRQ_STATUS / 4] &= ~val;
        ifl_ipu_update(c);
        return;
    case IFL_TRIGGER:
        if (val & 1) {
            SstarIflIpuState *s = SSTAR_IFL_IPU(c->iomem.owner);

            timer_mod(&c->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                 (int64_t)s->job_us * SCALE_US);
        }
        val &= ~1;
        break;
    case IFL_END_TASK:
        if (val & 1) {
            timer_del(&c->timer);
            c->regs[IFL_IRQ_STATUS / 4] |= IFL_END_DONE;
        }
        val &= ~1;
        break;
    }
    c->regs[off / 4] = val;
    ifl_ipu_update(c);
}

static const MemoryRegionOps ifl_ipu_ops = {
    .read = ifl_ipu_read,
    .write = ifl_ipu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl.min_access_size = 4,
    .impl.max_access_size = 4,
};

static void ifl_ipu_reset(DeviceState *dev)
{
    SstarIflIpuState *s = SSTAR_IFL_IPU(dev);
    uint8_t *space = memory_region_get_ram_ptr(&s->space);
    int n;

    for (n = 0; n < IFL_CORES; n++) {
        IflIpuCore *c = &s->core[n];

        timer_del(&c->timer);
        memset(c->regs, 0, sizeof(c->regs));
        c->regs[IFL_IRQ_MASK / 4] = UINT32_MAX;
        qemu_set_irq(c->irq, 0);
        stl_le_p(space + IFL_CORE(n) + IFL_CTRL_STATE, IFL_IDLE);
    }
}

static void ifl_ipu_realize(DeviceState *dev, Error **errp)
{
    SstarIflIpuState *s = SSTAR_IFL_IPU(dev);
    int n;

    if (!memory_region_init_ram(&s->space, OBJECT(dev), "sstar-ifl-ipu",
                                IFL_SIZE, errp)) {
        return;
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->space);
    for (n = 0; n < IFL_CORES; n++) {
        IflIpuCore *c = &s->core[n];

        memory_region_init_io(&c->iomem, OBJECT(dev), &ifl_ipu_ops, c,
                              "sstar-ifl-ipu-core", IFL_CCTRL_SIZE);
        memory_region_add_subregion(&s->space, IFL_CORE(n), &c->iomem);
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &c->irq);
        timer_init_ns(&c->timer, QEMU_CLOCK_VIRTUAL, ifl_ipu_done, c);
    }
}

static const Property ifl_ipu_props[] = {
    DEFINE_PROP_UINT32("job-us", SstarIflIpuState, job_us, 5000),
};

static const VMStateDescription vmstate_ifl_core = {
    .name = "sstar-ifl-ipu-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(timer, IflIpuCore),
        VMSTATE_UINT32_ARRAY(regs, IflIpuCore, IFL_CCTRL_SIZE / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_ifl_ipu = {
    .name = TYPE_SSTAR_IFL_IPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(core, SstarIflIpuState, IFL_CORES, 1,
                             vmstate_ifl_core, IflIpuCore),
        VMSTATE_END_OF_LIST()
    }
};

static void ifl_ipu_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->desc = "SigmaStar Ifliegen IPU registers";
    dc->realize = ifl_ipu_realize;
    dc->vmsd = &vmstate_ifl_ipu;
    device_class_set_props(dc, ifl_ipu_props);
    device_class_set_legacy_reset(dc, ifl_ipu_reset);
}

static const TypeInfo ifl_ipu_info = {
    .name = TYPE_SSTAR_IFL_IPU,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(SstarIflIpuState),
    .class_init = ifl_ipu_class_init,
};

static void ipu_register_types(void)
{
    type_register_static(&ipu_info);
    type_register_static(&ifl_ipu_info);
}
type_init(ipu_register_types)
